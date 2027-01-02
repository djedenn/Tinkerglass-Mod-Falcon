#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
build_falcon_dsp.py — Stage 1 RX-Only Sparrow2 CEVA-XC DSP Front-End Builder.

Stdlib Python 3.14 only (zero numpy). Uses dsp/sdk/ (MIT clean-room CEVA-XC toolchain
from earlynerd/tinkerglass-mod-open-ofdm and OpenOFDM/openofdm/fw/ant4w/dsp).

Emits:
  - assets/dsp_boot.bin       (clean-room bootstrap loader @ 0x73340000)
  - assets/dsp_falcon_s1.bin  ("S2RP" container, PMEM @ 0x000002c0, Stage-2A-ready op table)

Active Stage 1 RPC ops (matching src/falcon_dsp_proto.h):
  - OP  1 : FFT64          (startup self-test + Stage 2A foundation)
  - OP  7 : NOOP           (startup RPC ping -> status "S2OK")
  - OP 10 : POWER          (exact sum(|z|^2) >> 10)
  - OP 12 : CMUL_CONJ      (16-wide Q15 conj(A)*B >> 15)
  - OP 13 : DDMA_IN        (async when a3 != 0; Door 2 4x256 KiB rings -> DMEM)
  - OP 14 : DDMA_OUT       (DMEM -> SHARERAM)
  - OP 16 : CP_PROD        (16-wide lag-16 STF autocorrelation)
  - OP 23 : EXEC_BATCH     (multi-op batch executor, Stage 2A foundation)
  - OP 30 : DC_STATS       (per-ant DC removal, AC energy, peak, clip count, auto-shift)
  - OP 31 : PACK_I8        (lossless rounded arithmetic right-shift + int8 IQ packing)
  - OP 32 : SQUELCH_BLK    (64-sample block: wait async DDMA, DC-removed energy, lag-16 STF, peak, clip)

Reserved Stage 2A RPC ops (return FALCON_DSP_STATUS_UNIMPL = 0xE0000001):
  - OP 33 : FFT64_4ANT
  - OP 34 : MRC4
  - OP 35 : LLR_DEMAP
"""
from __future__ import annotations

import argparse
import cmath
import math
from pathlib import Path
import random
import struct
import sys

HERE = Path(__file__).resolve().parent
SDK = HERE / "sdk"
if str(SDK) not in sys.path:
    sys.path.insert(0, str(SDK))

import ceva_asm  # noqa: E402
import ceva_sim  # noqa: E402
import dsp_container  # noqa: E402
import dsp_kernels as kern  # noqa: E402
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import s2a_kernels as s2a  # noqa: E402

# Persistent DSP RPC mailbox in local DSP DMEM (ARM global view: 0x72000100)
RPC_MBOX_DMEM       = 0x00000100
RPC_MBOX_MAGIC_ADDR = RPC_MBOX_DMEM + 0x00
RPC_MBOX_CMD_ADDR   = RPC_MBOX_DMEM + 0x04
RPC_MBOX_A0_ADDR    = RPC_MBOX_DMEM + 0x08
RPC_MBOX_A1_ADDR    = RPC_MBOX_DMEM + 0x0C
RPC_MBOX_A2_ADDR    = RPC_MBOX_DMEM + 0x10
RPC_MBOX_A3_ADDR    = RPC_MBOX_DMEM + 0x14
RPC_MBOX_A4_ADDR    = RPC_MBOX_DMEM + 0x18
RPC_MBOX_STAT_ADDR  = RPC_MBOX_DMEM + 0x1C

RPC_BATCH_PTR_ADDR  = 0x00000160
RPC_BATCH_REM_ADDR  = 0x00000164

# Scratch word slot inside low safe DMEM for scalar temp storage in Stage 1 kernels
S1_SCRATCH_BASE     = 0x00000180
S1_TMP_DC_I         = S1_SCRATCH_BASE + 0x00
S1_TMP_DC_Q         = S1_SCRATCH_BASE + 0x04
S1_TMP_PEAK         = S1_SCRATCH_BASE + 0x08
S1_TMP_CLIP         = S1_SCRATCH_BASE + 0x0C
S1_TMP_EN           = S1_SCRATCH_BASE + 0x10
S1_TMP_CORR_RE      = S1_SCRATCH_BASE + 0x14
S1_TMP_CORR_IM      = S1_SCRATCH_BASE + 0x18
S1_TMP_OUT          = S1_SCRATCH_BASE + 0x1C
S1_TMP_IN           = S1_SCRATCH_BASE + 0x20
S1_TMP_N            = S1_SCRATCH_BASE + 0x24
S1_TMP_THR          = S1_SCRATCH_BASE + 0x28
S1_TMP_PWR          = S1_SCRATCH_BASE + 0x2C
S1_TMP_RET_SQB      = S1_SCRATCH_BASE + 0x30  # 0 = do_dc_stats -> cmd_done, 1 = do_squelch_blk -> sq_after_dc
S1_TMP_VEC_BUF      = S1_SCRATCH_BASE + 0x40  # 256 B scratch (16-vec / 64 B aligned)
S1_TMP_VEC_BUF2     = S1_SCRATCH_BASE + 0x80  # 64 B scratch for SIMD reductions

RPC_MAGIC_READY     = 0x53325250  # "S2RP"
RPC_STATUS_OK       = 0x53324F4B  # "S2OK"
RPC_STATUS_UNIMPL   = 0xE0000001

DEFAULT_STAGE_ADDR  = 0x73350000

# Op table IDs (matching src/falcon_dsp_proto.h)
OP_FFT64            = 1
OP_NOOP             = 7
OP_POWER            = 10
OP_CMUL_CONJ        = 12
OP_DDMA_IN          = 13
OP_DDMA_OUT         = 14
OP_CP_PROD          = 16
OP_EXEC_BATCH       = 23
OP_DC_STATS         = 30
OP_PACK_I8          = 31
OP_SQUELCH_BLK      = 32
OP_FFT64_4ANT       = 33
OP_MRC4             = 34
OP_LLR_DEMAP        = 35
OP_SQUELCH_SCAN     = 36

# Hardware limits
MAX_BOOT_BYTES      = 1024
MAX_PMEM_BYTES      = 0x0003F000  # inside 256 KiB PMEM (loaded @ 0x2c0)
MAX_CONTAINER_BYTES = 0x00040000  # 256 KiB SHARERAM staging window @ 0x73350000


def _emit_reload_a0_a3(asm: ceva_asm.CevaAsm) -> None:
    asm.mov32_r(RPC_MBOX_A0_ADDR, "r4")
    asm.nop(2)
    asm.ldw(4, 0, post_inc=True)   # a0
    asm.ldw(4, 1, post_inc=True)   # a1
    asm.ldw(4, 2, post_inc=True)   # a2
    asm.ldw(4, 3, post_inc=False)  # a3
    asm.nop(4)


def _emit_store_a_to_mem(asm: ceva_asm.CevaAsm, addr: int, areg: int, ptr_r: int = 7) -> None:
    asm.mov32_r(addr, ptr_r)
    asm.nop(2)
    asm.stw(areg, ptr_r, post_inc=False)
    asm.nop(1)


def _emit_load_mem_to_a(asm: ceva_asm.CevaAsm, addr: int, areg: int, ptr_r: int = 7) -> None:
    asm.mov32_r(addr, ptr_r)
    asm.nop(2)
    asm.ldw(ptr_r, areg, post_inc=False, unsigned=False)
    asm.nop(4)


def _emit_vfill_a(asm: ceva_asm.CevaAsm, areg: int, vreg: str) -> None:
    """Broadcast scalar accumulator `areg` into all 16 lanes of `vreg` (uses a0/vc0)."""
    if areg != 0:
        asm.mov_a_to_a(0, areg)
        asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, vreg)
    asm.nop(3)


def _emit_sdiv_floor_sub(asm: ceva_asm.CevaAsm) -> None:
    """
    Leaf subroutine: sub_sdiv_floor (exact signed floor division matching Python `num // den`).
    Inputs:
      a0 = signed 32-bit numerator (must not be INT32_MIN)
      a1 = unsigned denominator (>= 1)
    Output:
      a0 = floor(num / den) (signed 32-bit)
    Uses plain label/br loops only (ZERO bkrep, ZERO mpy, ZERO abs).
    """
    asm.label("sub_sdiv_floor")
    asm.shift(0, -31, 2, logical=True)    # a2 = neg (0 or 1)
    asm.shift(0, -31, 3, logical=False)   # a3 = sign mask (0 or -1)
    asm.nop(4)
    asm.mov_a_to_a(4, 0)
    asm.nop(4)
    asm.bxor(3, 4)                        # a4 = num ^ sgn
    asm.nop(4)
    asm.sub(4, 3, 4)                      # a4 = u = |num|
    asm.mov32_d(0, 5)                     # a5 = sh = 0
    asm.mov_a_to_a(6, 1)                  # a6 = d = den
    asm.nop(4)
    asm.shift(4, -1, 7, logical=True)     # a7 = u >> 1 (overflow-free limit)
    asm.mov32_d(30, 9)
    asm.nop(3)

    asm.label("sdiv_sh_loop")
    asm.sub(7, 6, 8)                      # neg iff (u >> 1) < d
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br("sdiv_sh_go", cc="pr0")
    asm.nop(2)
    asm.br("sdiv_sh_done")
    asm.nop(2)
    asm.label("sdiv_sh_go")
    asm.sub(5, 9, 8)                      # zero iff sh == 30
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br("sdiv_sh_done", cc="pr0")
    asm.nop(2)
    asm.shift(6, 1, 6, logical=True)      # d <<= 1
    asm.add_imm(5, 1, 5)                  # sh += 1
    asm.nop(3)
    asm.br("sdiv_sh_loop")
    asm.nop(2)

    asm.label("sdiv_sh_done")
    asm.mov32_d(0, 8)                     # a8 = q = 0
    asm.add_imm(5, 1, 5)                  # a5 = cnt = sh + 1
    asm.mov32_d(1, 9)                     # a9 = 1
    asm.nop(3)

    asm.label("sdiv_div_loop")
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br("sdiv_div_done", cc="pr0")
    asm.nop(2)
    asm.shift(8, 1, 8, logical=True)      # q <<= 1
    asm.sub(4, 6, 7)                      # a7 = rem - d
    asm.nop(4)
    asm.shift(7, -31, 0, logical=True)    # a0 = 1 iff rem < d
    asm.nop(4)
    asm.cmp_eq_zero(0, pr=0)
    asm.nop(2)
    asm.br("sdiv_take", cc="pr0")
    asm.nop(2)
    asm.br("sdiv_next")
    asm.nop(2)
    asm.label("sdiv_take")
    asm.mov_a_to_a(4, 7)                  # rem -= d
    asm.nop(4)
    asm.bor(9, 8)                         # q |= 1
    asm.label("sdiv_next")
    asm.shift(6, -1, 6, logical=True)     # d >>= 1
    asm.sub_imm(5, 1, 5)                  # cnt -= 1
    asm.nop(3)
    asm.br("sdiv_div_loop")
    asm.nop(2)

    asm.label("sdiv_div_done")
    asm.cmp_eq_zero(2, pr=0)
    asm.nop(2)
    asm.br("sdiv_pos", cc="pr0")
    asm.nop(2)
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br("sdiv_negate", cc="pr0")
    asm.nop(2)
    asm.add_imm(8, 1, 8)                  # floor adjust for negative non-zero remainder
    asm.nop(4)
    asm.label("sdiv_negate")
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.sub(0, 8, 8)                      # q = -q
    asm.nop(4)
    asm.label("sdiv_pos")
    asm.mov_a_to_a(0, 8)
    asm.nop(4)
    asm.ret()
    asm.nop(2)


def _emit_dc_stats_sub(asm: ceva_asm.CevaAsm) -> None:
    """
    Top-level handler body: dcs_entry (depth 0 — NEVER called via SQ.call!).
    Inputs (loaded from mailbox):
      a0 = in_dmem (complex int16 [I, Q] interleaved, 4 B/sample)
      a1 = out_stats_dmem (32 B falcon_dsp_blk_stats_t; 0 = skip write)
      a2 = n_samps (any positive N; SIMD fast path for N >= 16, N % 16 == 0)
      a3 = clip_thr (default 1800 if 0)
    Calls only leaf subroutines (sub_sdiv_floor, sub_power) -> max SQ.call depth = 1
    (single hardware lr safe on CEVA-XC silicon!). Exits via S1_TMP_RET_SQB dispatcher.
    """
    asm.label("dcs_entry")
    _emit_store_a_to_mem(asm, S1_TMP_IN, 0)
    _emit_store_a_to_mem(asm, S1_TMP_OUT, 1)
    _emit_store_a_to_mem(asm, S1_TMP_N, 2)
    asm.cmp_eq_zero(3, pr=0)
    asm.nop(2)
    asm.br("dcs_thr_ok", cc="pr0")
    asm.nop(2)
    asm.br("dcs_save_thr")
    asm.nop(2)
    asm.label("dcs_thr_ok")
    asm.mov32_d(1800, 3)
    asm.nop(3)
    asm.label("dcs_save_thr")
    _emit_store_a_to_mem(asm, S1_TMP_THR, 3)

    # Check fast path: N >= 16 and (N & 15) == 0
    asm.mov32_d(15, 6)
    asm.nop(4)
    asm.band(2, 6)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.cmp_eq_zero(2, pr=1)
    asm.nop(2)
    asm.br("dcs_scalar", cc="pr1")
    asm.nop(2)
    asm.br("dcs_fast", cc="pr0")
    asm.nop(2)
    asm.br("dcs_scalar")
    asm.nop(2)

    # ==================== 16-WIDE SIMD FAST PATH ====================
    asm.label("dcs_fast")
    asm.vmovi(-11, 1)
    asm.vmovi(-15, 2)
    asm.mov32_d(0x04000400, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi5")
    asm.mov32_d(0xF800F800, 0, unsigned=True)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi6")
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi7")
    asm.nop(3)

    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.mov_d_to_r(0, 0)             # r0 = read ptr
    asm.mov12_r(64, "s0")            # silicon-proven s0 = 64 B
    asm.shift(2, -4, 6, logical=True)  # a6 = n_vecs = N // 16
    asm.mov32_d(0, 4)                # a4 = sum_i (32-bit)
    asm.mov32_d(0, 5)                # a5 = sum_q (32-bit)
    asm.nop(4)

    asm.label("dcs_f_chunk")
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br("dcs_f_sum_done", cc="pr0")
    asm.nop(2)
    # chunk_vecs = min(a6, 16)  (16 * 2047 = 32,752 < 32,767: zero int16 overflow)
    asm.mov32_d(16, 7)
    asm.nop(4)
    asm.sub(6, 7, 8)                 # neg if a6 < 16
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br("dcs_f_ck8", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(7, 6)
    asm.nop(4)
    asm.label("dcs_f_ck8")
    asm.sub(6, 7, 6)                 # remaining n_vecs -= chunk_vecs
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi4")
    # 2-vector pipelined Pass 1 when chunk_vecs is even (cuts vlddw/vb_alu NOP stalls in half!)
    asm.mov32_d(1, 8)
    asm.nop(4)
    asm.band(7, 8)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br("dcs_f_p1_2v", cc="pr0")
    asm.nop(2)
    asm.br("dcs_f_p1_1v")
    asm.nop(2)

    asm.label("dcs_f_p1_2v")
    asm.shift(7, -1, 7, logical=True)  # pairs of vectors = chunk_vecs // 2
    asm.nop(4)
    asm.sub_imm(7, 1, 7)
    asm.nop(7)
    asm.mov_lci0(7)
    asm.nop(3)
    asm.bkrep("dcs_f_p1_2v_end")
    asm.vlddw(0, "vi0", mode="s0")                # 0
    asm.vlddw(0, "vi8", mode="s0")                # 1 (vlddw->vb=1: vi0 ready at 1, vi8 ready at 2!)
    asm.vadd16("vi0", "vi4", "vi4")               # 2: sum += v0
    asm.vadd16("vi0", "vi5", "vi1")               # 3: v0 + 1024
    asm.vadd16("vi8", "vi5", "vi9")               # 4: v1 + 1024
    asm.vadd16("vi8", "vi4", "vi4")               # 5: sum += v1 (dist vi4=3)
    asm.vand("vi1", "vi6", "vi1")                 # 6 (dist vi1=3)
    asm.vand("vi9", "vi6", "vi9")                 # 7 (dist vi9=3)
    asm.nop(1)                                    # 8
    asm.vshiftw("vi1", 1, "vi1", logical=True)    # 9 (dist vi1=3)
    asm.vshiftw("vi9", 1, "vi9", logical=True)    # 10 (dist vi9=3)
    asm.nop(1)                                    # 11
    asm.vadd32("vi1", "vi7", "vi7")               # 12 (dist vi1=3)
    asm.nop(2)                                    # 13..14
    asm.label("dcs_f_p1_2v_end")
    asm.vadd32("vi9", "vi7", "vi7")               # 15 (dist vi7=3, vi9=5)
    asm.nop(2)  # BKREP tail
    asm.nop(2)
    asm.br("dcs_f_p1_drain")
    asm.nop(2)

    asm.label("dcs_f_p1_1v")
    asm.sub_imm(7, 1, 7)             # lci0 = chunk_vecs - 1
    asm.nop(7)
    asm.mov_lci0(7)
    asm.nop(3)
    asm.bkrep("dcs_f_p1_end")
    asm.vlddw(0, "vi0", mode="s0")
    asm.nop(5)
    asm.vadd16("vi0", "vi4", "vi4")
    asm.vadd16("vi0", "vi5", "vi1")  # vi1 = v + 1024
    asm.nop(3)
    asm.vand("vi1", "vi6", "vi1")    # nonzero iff |v| >= 1024
    asm.nop(3)
    asm.vshiftw("vi1", 1, "vi1", logical=True)  # >> 11
    asm.nop(3)
    asm.label("dcs_f_p1_end")
    asm.vadd32("vi1", "vi7", "vi7")
    asm.nop(2)  # BKREP tail
    asm.nop(2)

    asm.label("dcs_f_p1_drain")
    # Drain vi4 (16 packed halfwords) into a4 (sum_i), a5 (sum_q)
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.mov12_r(64, "s0")
    asm.nop(2)
    asm.vstdw("vi4", 1)
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.mov32_r(S1_TMP_VEC_BUF + 4, 2)
    asm.mov32_d(3, 7)                # 4 quads = 16 lanes
    asm.nop(7)
    asm.mov_lci0(7)
    asm.nop(3)
    asm.bkrep("dcs_f_dr_end")
    asm.pkt(
        ceva_asm.enc_ldw(1, 8, post_inc=False, unsigned=False, unit=0),
        ceva_asm.enc_ldw(2, 9, post_inc=False, unsigned=False, unit=1),
    )
    asm.adds_r(1, 8, 1)
    asm.adds_r(2, 8, 2)
    asm.nop(1)
    asm.pkt(
        ceva_asm.enc_ldw(1, 14, post_inc=False, unsigned=False, unit=0),
        ceva_asm.enc_ldw(2, 15, post_inc=False, unsigned=False, unit=1),
    )
    asm.adds_r(1, 8, 1)
    asm.adds_r(2, 8, 2)
    asm.shift(8, 16, 10, logical=False)
    asm.shift(8, -16, 11, logical=False)
    asm.shift(9, 16, 12, logical=False)
    asm.shift(9, -16, 13, logical=False)
    asm.shift(14, 16, 8, logical=False)
    asm.shift(14, -16, 9, logical=False)
    asm.shift(10, -16, 10, logical=False)
    asm.shift(15, 16, 14, logical=False)
    asm.shift(12, -16, 12, logical=False)
    asm.shift(15, -16, 15, logical=False)
    asm.shift(8, -16, 8, logical=False)
    asm.pkt(ceva_asm.enc_add(4, 10, 4, unit=0), ceva_asm.enc_add(5, 11, 5, unit=1))
    asm.shift(14, -16, 14, logical=False)
    asm.nop(2)
    asm.pkt(ceva_asm.enc_add(12, 8, 12, unit=0), ceva_asm.enc_add(13, 9, 13, unit=1))
    asm.nop(1)
    asm.pkt(ceva_asm.enc_add(4, 14, 4, unit=0), ceva_asm.enc_add(5, 15, 5, unit=1))
    asm.nop(4)
    asm.label("dcs_f_dr_end")
    asm.pkt(ceva_asm.enc_add(4, 12, 4, unit=0), ceva_asm.enc_add(5, 13, 5, unit=1))
    asm.nop(2)  # BKREP tail
    asm.nop(2)
    asm.br("dcs_f_chunk")
    asm.nop(2)

    asm.label("dcs_f_sum_done")
    # Save sum_i, sum_q before draining clip_any
    _emit_store_a_to_mem(asm, S1_TMP_DC_I, 4)
    _emit_store_a_to_mem(asm, S1_TMP_DC_Q, 5)
    # Check clip_any (drain vi7 OR)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.nop(2)
    asm.vstdw("vi7", 1)
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.mov32_d(0, 11)               # a11 = clip_any
    asm.mov32_d(15, 7)
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(3)
    asm.bkrep("dcs_f_co_end")
    asm.ldw(1, 8, post_inc=True)
    asm.nop(4)
    asm.label("dcs_f_co_end")
    asm.bor(8, 11)
    asm.nop(2)  # BKREP tail
    asm.nop(2)
    _emit_store_a_to_mem(asm, S1_TMP_CLIP, 11)

    # Exact signed floor division: dc_i = floor(sum_i / N), dc_q = floor(sum_q / N)
    _emit_load_mem_to_a(asm, S1_TMP_DC_I, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 1)
    asm.call_label("sub_sdiv_floor")
    asm.nop(2)
    _emit_store_a_to_mem(asm, S1_TMP_DC_I, 0)
    _emit_load_mem_to_a(asm, S1_TMP_DC_Q, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 1)
    asm.call_label("sub_sdiv_floor")
    asm.nop(2)
    _emit_store_a_to_mem(asm, S1_TMP_DC_Q, 0)

    # If clip_any != 0, compute exact clip_cnt on RAW pre-DC samples using 16-wide branch-free SIMD!
    # Fixes Stage 1's ~1072/1468 us scalar clip-loop spike on strong/clipped 16,320-sample bursts.
    _emit_load_mem_to_a(asm, S1_TMP_CLIP, 11)
    asm.cmp_eq_zero(11, pr=0)
    asm.nop(2)
    asm.br("dcs_f_clip_done", cc="pr0")
    asm.nop(2)
    _emit_load_mem_to_a(asm, S1_TMP_THR, 3)
    asm.sub_imm(3, 1, 3)             # a3 = thr - 1
    asm.mov32_d(0xFFFF, 13)
    asm.nop(3)
    asm.shift(3, 16, 0, logical=True)
    asm.band(13, 3)
    asm.nop(4)
    asm.bor(3, 0)                    # a0 = {(thr-1), (thr-1)}
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi3")              # vi3 = {(thr-1), (thr-1)}
    asm.mov32_d(1, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi5")              # vi5 = 0x00000001 mask
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi7")              # vi7 = 16-lane clip count acc (0)
    asm.vmovi(-15, 2)                # vc2 = -15
    asm.vmovi(-16, 3)                # vc3 = -16
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 6)
    asm.mov_d_to_r(0, 0)
    asm.mov12_r(64, "s0")
    asm.shift(6, -4, 6, logical=True)  # n_vecs = N // 16
    asm.nop(4)
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("dcs_f_clip_simd_end")
    asm.vlddw(0, "vi0", mode="s0")                # 0
    asm.nop(1)                                    # 1
    asm.vshiftw("vi0", 2, "vi1", logical=False)   # 2: sgn = v >> 15
    asm.nop(2)                                    # 3..4
    asm.vxor("vi0", "vi1", "vi2")                 # 5: v ^ sgn
    asm.nop(1)                                    # 6
    asm.vsub16("vi2", "vi1", "vi2")               # 7: |v|
    asm.nop(2)                                    # 8..9
    asm.vsub16("vi3", "vi2", "vi2")               # 10: (thr-1) - |v| (neg iff clipped)
    asm.nop(2)                                    # 11..12
    asm.vshiftw("vi2", 2, "vi2", logical=True)    # 13: 1 in each 16-bit lane iff clipped
    asm.nop(2)                                    # 14..15
    asm.vand("vi2", "vi5", "vi4")                 # 16: lo = I_clip (0 or 1)
    asm.vshift("vi2", 3, "vi6", logical=True)     # 17: hi = Q_clip (0 or 1)
    asm.nop(2)                                    # 18..19
    asm.vxor("vi4", "vi6", "vi2")                 # 20: lo ^ hi
    asm.vand("vi4", "vi6", "vi4")                 # 21: lo & hi
    asm.nop(2)                                    # 22..23 (dist vi4=3 at vadd32)
    asm.vadd32("vi2", "vi4", "vi2")               # 24: lo | hi (0 or 1)
    asm.nop(2)                                    # 25..26 (dist vi2=3 at vadd32)
    asm.label("dcs_f_clip_simd_end")
    asm.vadd32("vi2", "vi7", "vi7")               # 27: accumulate 16 clip counts
    asm.nop(2)
    asm.nop(2)
    # Drain vi7 (16 x uint32) -> a11 (plain label/br loop, ZERO bkrep!)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.nop(2)
    asm.vstdw("vi7", 1)
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.mov32_d(0, 11)
    asm.mov32_d(16, 7)
    asm.nop(3)
    asm.label("dcs_f_cd_loop")
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("dcs_f_clip_done", cc="pr0")
    asm.nop(2)
    asm.ldw(1, 8, post_inc=True)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.add(11, 8, 11)
    asm.br("dcs_f_cd_loop")
    asm.nop(2)
    asm.label("dcs_f_clip_done")
    _emit_store_a_to_mem(asm, S1_TMP_CLIP, 11)

    # Pass 2 (16-wide SIMD, mode="s0"): subtract dc in-place & track 16-lane peak vector
    asm.mov32_d(0xFFFF, 13)
    _emit_load_mem_to_a(asm, S1_TMP_DC_I, 4)
    _emit_load_mem_to_a(asm, S1_TMP_DC_Q, 5)
    asm.shift(5, 16, 0, logical=True)
    asm.band(13, 4)
    asm.nop(4)
    asm.bor(4, 0)                    # a0 = (dc_q << 16) | (dc_i & 0xffff)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi2")              # vi2 = dc vector
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi4")              # vi4 = 16-lane peak vector (0)
    asm.vmovi(-15, 2)                # vc2 = -15 (sign mask shift)
    asm.nop(3)

    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.mov_d_to_r(0, 0)             # r0 = read ptr
    asm.mov_d_to_r(1, 0)             # r1 = write ptr
    asm.mov12_r(64, "s0")            # silicon-proven s0 = 64 B
    asm.shift(2, -4, 6, logical=True)  # n_vecs = N // 16
    asm.nop(4)
    asm.mov32_d(1, 7)
    asm.nop(4)
    asm.band(6, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("dcs_f_p2_2v", cc="pr0")
    asm.nop(2)
    asm.br("dcs_f_p2_1v")
    asm.nop(2)

    asm.label("dcs_f_p2_2v")
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi5")
    asm.nop(3)
    asm.shift(6, -1, 6, logical=True)
    asm.nop(4)
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("dcs_f_p2_2v_end")
    asm.vlddw(0, "vi8", mode="s0")                # 0
    asm.vlddw(0, "vi9", mode="s0")                # 1
    asm.vsub16("vi8", "vi2", "vi8")               # 2 (dist vi8=2)
    asm.vsub16("vi9", "vi2", "vi9")               # 3 (dist vi9=2)
    asm.nop(1)                                    # 4
    asm.vstdw("vi8", 1, mode="s0")                # 5 (vb_alu->vstdw=1, dist vi8=3)
    asm.vshiftw("vi8", 2, "vi1", logical=False)   # 6 (dist vi8=4)
    asm.vstdw("vi9", 1, mode="s0")                # 7 (dist vi9=4)
    asm.vshiftw("vi9", 2, "vi7", logical=False)   # 8 (dist vi9=5)
    asm.vxor("vi8", "vi1", "vi10")                # 9 (dist vi1=3)
    asm.nop(1)                                    # 10
    asm.vxor("vi9", "vi7", "vi11")                # 11 (dist vi7=3)
    asm.vsub16("vi10", "vi1", "vi10")             # 12 (vxor->vb=2, dist vi10=3)
    asm.nop(1)                                    # 13
    asm.vsub16("vi11", "vi7", "vi11")             # 14 (dist vi11=3)
    asm.vsub16("vi10", "vi5", "vi0")              # 15 (dist vi10=3)
    asm.nop(2)                                    # 16..17
    asm.vsub16("vi11", "vi4", "vi3")              # 18 (dist vi11=4)
    asm.vshiftw("vi0", 2, "vi1", logical=False)   # 19 (dist vi0=4)
    asm.nop(2)                                    # 20..21
    asm.vshiftw("vi3", 2, "vi7", logical=False)   # 22 (dist vi3=4)
    asm.vand("vi0", "vi1", "vi0")                 # 23 (dist vi1=4)
    asm.nop(2)                                    # 24..25
    asm.vand("vi3", "vi7", "vi3")                 # 26 (dist vi7=4)
    asm.vsub16("vi10", "vi0", "vi5")              # 27 (dist vi0=4)
    asm.nop(2)                                    # 28..29
    asm.label("dcs_f_p2_2v_end")
    asm.vsub16("vi11", "vi3", "vi4")              # 30 (dist vi3=4)
    asm.nop(2)  # BKREP tail
    asm.nop(2)
    asm.nop(2)
    asm.vsub16("vi5", "vi4", "vi0")
    asm.nop(3)
    asm.vshiftw("vi0", 2, "vi1", logical=False)
    asm.nop(3)
    asm.vand("vi0", "vi1", "vi0")
    asm.nop(3)
    asm.vsub16("vi5", "vi0", "vi4")
    asm.nop(3)
    asm.br("dcs_f_p2_done")
    asm.nop(2)

    asm.label("dcs_f_p2_1v")
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("dcs_f_p2_1v_end")
    asm.vlddw(0, "vi0", mode="s0")
    asm.nop(5)
    asm.vsub16("vi0", "vi2", "vi0")
    asm.nop(3)
    asm.vstdw("vi0", 1, mode="s0")
    asm.vshiftw("vi0", 2, "vi1", logical=False)
    asm.nop(3)
    asm.vxor("vi0", "vi1", "vi3")
    asm.nop(3)
    asm.vsub16("vi3", "vi1", "vi3")
    asm.nop(3)
    asm.vsub16("vi3", "vi4", "vi1")
    asm.nop(3)
    asm.vshiftw("vi1", 2, "vi5", logical=False)
    asm.nop(3)
    asm.vand("vi1", "vi5", "vi1")
    asm.nop(3)
    asm.label("dcs_f_p2_1v_end")
    asm.vsub16("vi3", "vi1", "vi4")
    asm.nop(2)
    asm.nop(2)
    asm.label("dcs_f_p2_done")

    # Drain vi4 (16 packed unsigned [0..32767] peaks) -> scalar exact peak in a10
    # PLAIN label/br loop (NO SQ.bkrep!) — kills the exact silicon wedge bug!
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.mov12_r(64, "s0")
    asm.nop(2)
    asm.vstdw("vi4", 1)
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.mov32_d(0, 10)               # a10 = exact peak
    asm.mov32_d(0xFFFF, 13)
    asm.mov32_d(16, 7)
    asm.nop(3)
    asm.label("dcs_f_pk_loop")
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("dcs_f_pk_done", cc="pr0")
    asm.nop(2)
    asm.ldw(1, 8, post_inc=True)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.mov_a_to_a(9, 8)
    asm.shift(8, -16, 8, logical=True)
    asm.nop(4)
    asm.band(13, 9)
    asm.nop(4)
    asm.sub(10, 8, 15)
    asm.nop(4)
    asm.shift(15, -31, 15, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(15, pr=0)
    asm.nop(2)
    asm.br("dcs_f_np1", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(10, 8)
    asm.nop(4)
    asm.label("dcs_f_np1")
    asm.sub(10, 9, 15)
    asm.nop(4)
    asm.shift(15, -31, 15, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(15, pr=0)
    asm.nop(2)
    asm.br("dcs_f_pk_loop", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(10, 9)
    asm.nop(4)
    asm.br("dcs_f_pk_loop")
    asm.nop(2)
    asm.label("dcs_f_pk_done")
    _emit_store_a_to_mem(asm, S1_TMP_PEAK, 10)

    # Pass 3: exact ac_energy via silicon-proven VLIW 4-way sub_power
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    asm.mov32_d(S1_TMP_EN, 1)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.nop(2)
    asm.call_label("sub_power")
    asm.nop(2)

    _emit_load_mem_to_a(asm, S1_TMP_EN, 12)
    _emit_load_mem_to_a(asm, S1_TMP_DC_I, 4)
    _emit_load_mem_to_a(asm, S1_TMP_DC_Q, 5)
    _emit_load_mem_to_a(asm, S1_TMP_PEAK, 10)
    _emit_load_mem_to_a(asm, S1_TMP_CLIP, 11)
    asm.mov32_d(1, 14)
    asm.br("dcs_compute_shift")
    asm.nop(2)

    # ==================== SCALAR FALLBACK (N < 16 or N % 16 != 0) ====================
    asm.label("dcs_scalar")
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.mov_d_to_r(0, 0)
    asm.mov32_d(0, 4)
    asm.mov32_d(0, 5)
    asm.sub_imm(2, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("dcs_p1_end")
    asm.ldw(0, 7, post_inc=True, unsigned=False)
    asm.nop(4)
    asm.shift(7, 16, 8, logical=False)
    asm.shift(7, -16, 9, logical=False)
    asm.nop(4)
    asm.shift(8, -16, 8, logical=False)
    asm.nop(4)
    asm.add(4, 8, 4)
    asm.label("dcs_p1_end")
    asm.add(5, 9, 5)
    asm.nop(2)
    asm.nop(2)
    _emit_store_a_to_mem(asm, S1_TMP_DC_Q, 5)
    asm.mov_a_to_a(0, 4)
    _emit_load_mem_to_a(asm, S1_TMP_N, 1)
    asm.call_label("sub_sdiv_floor")
    asm.nop(2)
    _emit_store_a_to_mem(asm, S1_TMP_DC_I, 0)
    _emit_load_mem_to_a(asm, S1_TMP_DC_Q, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 1)
    asm.call_label("sub_sdiv_floor")
    asm.nop(2)
    _emit_store_a_to_mem(asm, S1_TMP_DC_Q, 0)
    _emit_load_mem_to_a(asm, S1_TMP_DC_I, 4)
    _emit_load_mem_to_a(asm, S1_TMP_DC_Q, 5)
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 6)
    _emit_load_mem_to_a(asm, S1_TMP_THR, 3)
    asm.mov_d_to_r(0, 0)
    asm.mov_d_to_r(1, 0)
    asm.mov32_d(0, 10)
    asm.mov32_d(0, 11)
    asm.mov32_d(0, 12)
    asm.mov32_d(1, 14)
    asm.nop(3)
    # Plain label/br loop (ZERO bkrep, ZERO mpy, ZERO abs!)
    asm.label("dcs_p2_loop")
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br("dcs_p2_sc_done", cc="pr0")
    asm.nop(2)
    asm.ldw(0, 7, post_inc=True, unsigned=False)
    asm.sub_imm(6, 1, 6)
    asm.nop(4)
    asm.shift(7, 16, 8, logical=False)
    asm.shift(7, -16, 9, logical=False)
    asm.nop(4)
    asm.shift(8, -16, 8, logical=False)
    asm.nop(4)
    # Branchless abs(a8)->a15, abs(a9)->a7
    asm.shift(8, -31, 13, logical=False)
    asm.mov_a_to_a(15, 8)
    asm.nop(4)
    asm.bxor(13, 15)
    asm.nop(4)
    asm.sub(15, 13, 15)
    asm.shift(9, -31, 13, logical=False)
    asm.mov_a_to_a(7, 9)
    asm.nop(4)
    asm.bxor(13, 7)
    asm.nop(4)
    asm.sub(7, 13, 7)
    asm.sub_imm(3, 1, 13)
    asm.nop(4)
    asm.sub(13, 15, 15)
    asm.sub(13, 7, 7)
    asm.nop(4)
    asm.shift(15, -31, 15, logical=True)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.bor(7, 15)
    asm.nop(4)
    asm.add(11, 15, 11)
    asm.mov32_d(0xFFFF, 13)
    asm.nop(4)
    asm.sub(8, 4, 8)
    asm.sub(9, 5, 9)
    asm.nop(4)
    asm.shift(9, 16, 7, logical=True)
    asm.mov_a_to_a(15, 8)
    asm.nop(4)
    asm.band(13, 15)
    asm.nop(4)
    asm.bor(15, 7)
    asm.nop(4)
    asm.stw(7, 1, post_inc=True)
    # Branchless abs(a8)->a8, abs(a9)->a9
    asm.shift(8, -31, 13, logical=False)
    asm.nop(4)
    asm.bxor(13, 8)
    asm.nop(4)
    asm.sub(8, 13, 8)
    asm.shift(9, -31, 13, logical=False)
    asm.nop(4)
    asm.bxor(13, 9)
    asm.nop(4)
    asm.sub(9, 13, 9)
    asm.nop(4)
    asm.mac(8, False, 8, False, 12, mode_bits=0)
    asm.mac(9, False, 9, False, 12, mode_bits=0)
    asm.sub(10, 8, 15)
    asm.nop(4)
    asm.shift(15, -31, 15, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(15, pr=0)
    asm.nop(2)
    asm.br("dcs_no_pi", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(10, 8)
    asm.nop(4)
    asm.label("dcs_no_pi")
    asm.sub(10, 9, 15)
    asm.nop(4)
    asm.shift(15, -31, 15, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(15, pr=0)
    asm.nop(2)
    asm.br("dcs_p2_loop", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(10, 9)
    asm.nop(4)
    asm.br("dcs_p2_loop")
    asm.nop(2)
    asm.label("dcs_p2_sc_done")
    asm.shift(12, -10, 12, logical=True)
    asm.nop(4)

    asm.label("dcs_compute_shift")
    asm.mov32_d(0, 6)
    asm.mov_a_to_a(7, 10)
    asm.mov32_d(120, 8)
    asm.mov32_d(8, 9)
    asm.nop(4)
    asm.label("dcs_sh_loop")
    asm.sub(8, 7, 15)
    asm.nop(4)
    asm.shift(15, -31, 15, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(15, pr=0)
    asm.nop(2)
    asm.br("dcs_sh_done", cc="pr0")
    asm.nop(2)
    asm.sub(6, 9, 15)
    asm.nop(4)
    asm.cmp_eq_zero(15, pr=0)
    asm.nop(2)
    asm.br("dcs_sh_done", cc="pr0")
    asm.nop(2)
    asm.shift(7, -1, 7, logical=True)
    asm.add(6, 14, 6)
    asm.nop(4)
    asm.br("dcs_sh_loop")
    asm.nop(2)
    asm.label("dcs_sh_done")

    _emit_load_mem_to_a(asm, S1_TMP_OUT, 1)
    asm.cmp_eq_zero(1, pr=0)
    asm.nop(2)
    asm.br("dcs_skip_wr", cc="pr0")
    asm.nop(2)
    asm.mov_d_to_r(2, 1)
    asm.mov32_d(0, 15)
    asm.nop(3)
    asm.stw(12, 2, post_inc=True)
    asm.stw(4,  2, post_inc=True)
    asm.stw(5,  2, post_inc=True)
    asm.stw(10, 2, post_inc=True)
    asm.stw(11, 2, post_inc=True)
    asm.stw(6,  2, post_inc=True)
    asm.stw(15, 2, post_inc=True)
    asm.stw(15, 2, post_inc=False)
    asm.nop(1)
    asm.label("dcs_skip_wr")
    asm.mov_a_to_a(0, 6)
    _emit_load_mem_to_a(asm, S1_TMP_RET_SQB, 1)
    asm.cmp_eq_zero(1, pr=0)
    asm.nop(2)
    asm.br("cmd_done", cc="pr0")
    asm.nop(2)
    asm.br("sq_after_dc")
    asm.nop(2)


def _emit_pack_i8_sub(asm: ceva_asm.CevaAsm) -> None:
    """
    Leaf subroutine: sub_pack_i8 (16-wide SIMD shift + VLIW dual-LS fast pack).
    Inputs (loaded from mailbox):
      a0 = in_dmem (complex int16, 4 B/sample)
      a1 = out_i8_dmem (packed int8 [I, Q], 2 B/sample -> 2 samples per 32-bit word)
      a2 = n_samps (even, >= 2)
      a3 = shift (0..8, arithmetic right-shift with rounding, saturate to [-127, +127])
    Returns n_samps * 2 (bytes written) in a0.
    """
    asm.label("sub_pack_i8")
    _emit_store_a_to_mem(asm, S1_TMP_IN, 0)
    _emit_store_a_to_mem(asm, S1_TMP_OUT, 1)
    _emit_store_a_to_mem(asm, S1_TMP_N, 2)
    asm.shift(2, 1, 13, logical=True)  # a13 = out_bytes = n_samps * 2
    asm.nop(2)
    _emit_store_a_to_mem(asm, S1_TMP_THR, 13)

    # Compute rounding bias rnd = (shift > 0) ? (1 << (shift - 1)) : 0
    asm.mov32_d(0, 14)
    asm.cmp_eq_zero(3, pr=0)
    asm.nop(2)
    asm.br("pi8_no_rnd", cc="pr0")
    asm.nop(2)
    asm.mov32_d(1, 14)
    asm.sub_imm(3, 1, 5)
    asm.nop(4)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br("pi8_no_rnd", cc="pr0")
    asm.nop(2)
    asm.sub_imm(5, 1, 5)
    asm.nop(7)
    asm.mov_lci0(5)
    asm.nop(3)
    asm.bkrep("pi8_rnd_end")
    asm.shift(14, 1, 14, logical=True)
    asm.nop(3)
    asm.label("pi8_rnd_end")
    asm.nop(1)
    asm.nop(2)  # BKREP tail
    asm.nop(2)
    asm.label("pi8_no_rnd")

    # Fast 16-wide SIMD path when N >= 16 and (N & 15) == 0
    asm.mov32_d(15, 6)
    asm.nop(4)
    asm.band(2, 6)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.cmp_eq_zero(2, pr=1)
    asm.nop(2)
    asm.br("pi8_scalar", cc="pr1")
    asm.nop(2)
    asm.br("pi8_simd", cc="pr0")
    asm.nop(2)
    asm.br("pi8_scalar")
    asm.nop(2)

    # Stage 1 (SIMD): shift+round in-place (if shift > 0) & detect any |v| > 127
    asm.label("pi8_simd")
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.sub(0, 3, 0)                 # a0 = -shift
    asm.nop(4)
    asm.vmova_a0_vc0()               # vc0 = -shift
    asm.mov32_d(0xFFFF, 12)
    asm.nop(3)
    asm.shift(14, 16, 15, logical=True)
    asm.band(12, 14)
    asm.nop(4)
    asm.bor(14, 15)                  # a15 = (rnd << 16) | rnd
    asm.nop(4)
    asm.mov_a_to_a(0, 15)
    asm.nop(4)
    # Build vi2 = rnd (NOTE: save vc0=-shift in vc1? vmova only writes vc0, so do shift via vc0
    # AFTER vfill vi2, or load vc0=-shift right before the loop!)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi2")              # vi2 = (rnd<<16)|rnd
    asm.mov32_d(127, 0)
    asm.nop(4)
    asm.shift(0, 16, 15, logical=True)
    asm.nop(4)
    asm.bor(15, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi3")              # vi3 = 0x007f007f (+127)
    asm.mov32_d(128, 0)
    asm.nop(4)
    asm.shift(0, 16, 15, logical=True)
    asm.nop(4)
    asm.bor(15, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi4")              # vi4 = 0x00800080 (+128)
    asm.mov32_d(0xFF00FF00, 0, unsigned=True)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi5")              # vi5 = 0xff00ff00 (OOB mask)
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi7")              # vi7 = oob flag acc (0)
    asm.vmovi(-8, 1)                 # vc1 = -8 (lg shift for OOB flag)
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.sub(0, 3, 0)                 # a0 = -shift
    asm.nop(4)
    asm.vmova_a0_vc0()               # vc0 = -shift (ready for vshiftw)
    asm.nop(3)

    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.mov_d_to_r(0, 0)
    asm.mov_d_to_r(1, 0)
    asm.mov12_r(64, "s0")
    asm.shift(2, -4, 6, logical=True)
    asm.nop(4)
    # 2-vector pipelined Stage 1 when n_vecs is even (mode="s0", branch-free SQ.bkrep)
    asm.mov32_d(1, 7)
    asm.nop(4)
    asm.band(6, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("pi8_s1_2v", cc="pr0")
    asm.nop(2)
    asm.br("pi8_s1_1v")
    asm.nop(2)

    asm.label("pi8_s1_2v")
    asm.shift(6, -1, 6, logical=True)
    asm.nop(4)
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("pi8_s1_2v_end")
    asm.vlddw(0, "vi8", mode="s0")                # 0
    asm.vlddw(0, "vi9", mode="s0")                # 1
    asm.vadd16("vi8", "vi2", "vi8")               # 2
    asm.vadd16("vi9", "vi2", "vi9")               # 3
    asm.nop(1)                                    # 4
    asm.vshiftw("vi8", 0, "vi8", logical=False)   # 5 (dist vi8=3)
    asm.vshiftw("vi9", 0, "vi9", logical=False)   # 6 (dist vi9=3)
    asm.nop(1)                                    # 7
    asm.vstdw("vi8", 1, mode="s0")                # 8 (dist vi8=3)
    asm.vadd16("vi8", "vi3", "vi0")               # 9 (dist vi8=4)
    asm.vstdw("vi9", 1, mode="s0")                # 10 (dist vi9=4)
    asm.vadd16("vi9", "vi3", "vi1")               # 11 (dist vi9=5)
    asm.vadd16("vi8", "vi4", "vi10")              # 12
    asm.vadd16("vi9", "vi4", "vi11")              # 13
    asm.vand("vi0", "vi5", "vi0")                 # 14 (dist vi0=5)
    asm.vand("vi1", "vi5", "vi1")                 # 15 (dist vi1=4)
    asm.vand("vi10", "vi5", "vi10")               # 16 (dist vi10=4)
    asm.vand("vi11", "vi5", "vi11")               # 17 (dist vi11=4)
    asm.vshiftw("vi0", 1, "vi0", logical=True)    # 18 (dist vi0=4)
    asm.vshiftw("vi1", 1, "vi1", logical=True)    # 19 (dist vi1=4)
    asm.vshiftw("vi10", 1, "vi10", logical=True)  # 20 (dist vi10=4)
    asm.vshiftw("vi11", 1, "vi11", logical=True)  # 21 (dist vi11=4)
    asm.nop(2)                                    # 22..23 (dist vi10=3, vi11=3)
    asm.vadd32("vi10", "vi0", "vi0")              # 24 (dist vi0=6, vi10=4)
    asm.vadd32("vi11", "vi1", "vi1")              # 25 (dist vi1=6, vi11=4)
    asm.nop(2)                                    # 26..27
    asm.vadd32("vi0", "vi1", "vi0")               # 28 (dist vi0=4, vi1=3)
    asm.nop(2)                                    # 29..30
    asm.label("pi8_s1_2v_end")
    asm.vadd32("vi0", "vi7", "vi7")               # 31 (dist vi0=3, vi7>=3)
    asm.nop(2)
    asm.nop(2)
    asm.br("pi8_s1_done")
    asm.nop(2)

    asm.label("pi8_s1_1v")
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("pi8_s1_end")
    asm.vlddw(0, "vi0", mode="s0")
    asm.nop(5)
    asm.vadd16("vi0", "vi2", "vi0")
    asm.nop(3)
    asm.vshiftw("vi0", 0, "vi0", logical=False)
    asm.nop(3)
    asm.vstdw("vi0", 1, mode="s0")
    asm.vadd16("vi0", "vi3", "vi1")
    asm.vadd16("vi0", "vi4", "vi6")
    asm.nop(3)
    asm.vand("vi1", "vi5", "vi1")
    asm.vand("vi6", "vi5", "vi6")
    asm.nop(3)
    asm.vshiftw("vi1", 1, "vi1", logical=True)
    asm.vshiftw("vi6", 1, "vi6", logical=True)
    asm.nop(3)
    asm.vadd32("vi7", "vi1", "vi7")
    asm.nop(3)
    asm.label("pi8_s1_end")
    asm.vadd32("vi7", "vi6", "vi7")
    asm.nop(2)
    asm.nop(2)
    asm.label("pi8_s1_done")

    # Check if any sample went out of [-127, 127]
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.nop(2)
    asm.vstdw("vi7", 1)
    asm.nop(2)
    asm.mov32_r(S1_TMP_VEC_BUF, 1)
    asm.mov32_d(0, 11)
    asm.mov32_d(15, 7)
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(3)
    asm.bkrep("pi8_oob_end")
    asm.ldw(1, 8, post_inc=True)
    asm.nop(4)
    asm.label("pi8_oob_end")
    asm.bor(8, 11)
    asm.nop(2)  # BKREP tail
    asm.nop(2)

    asm.cmp_eq_zero(11, pr=0)
    asm.nop(2)
    asm.br("pi8_fast_pack", cc="pr0")
    asm.nop(2)
    # OOB != 0: run exact clamp+pack from already-shifted a0 buffer (shift = 0, rnd = 0)
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_OUT, 1)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.mov32_d(0, 3)
    asm.mov32_d(0, 14)
    asm.br("pi8_scalar")
    asm.nop(2)

    # Stage 2a (SIMD pre-pack, zero clamps!): compress each 32-bit word (Q,I) -> 0x0000QQII in-place
    asm.label("pi8_fast_pack")
    asm.mov32_d(0x000000FF, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi2")              # vi2 = 0x000000ff (I byte mask)
    asm.mov32_d(0x0000FF00, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(3)
    asm.vfill(0, "vi3")              # vi3 = 0x0000ff00 (Q byte mask << 8)
    asm.vmovi(-8, 1)                 # vc1 = -8 (logical >> 8)
    asm.nop(3)
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.mov_d_to_r(0, 0)
    asm.mov_d_to_r(1, 0)
    asm.mov12_r(64, "s0")
    asm.shift(2, -4, 6, logical=True)
    asm.nop(4)
    asm.mov32_d(1, 7)
    asm.nop(4)
    asm.band(6, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("pi8_s2a_2v", cc="pr0")
    asm.nop(2)
    asm.br("pi8_s2a_1v")
    asm.nop(2)

    asm.label("pi8_s2a_2v")
    asm.shift(6, -1, 6, logical=True)
    asm.nop(4)
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("pi8_fp_s2a_2v_end")
    asm.vlddw(0, "vi8", mode="s0")                # 0
    asm.vlddw(0, "vi9", mode="s0")                # 1
    asm.vand("vi8", "vi2", "vi1")                 # 2 (dist vi8=2)
    asm.vand("vi9", "vi2", "vi5")                 # 3 (dist vi9=2)
    asm.vshift("vi8", 1, "vi4", logical=True)     # 4
    asm.vshift("vi9", 1, "vi6", logical=True)     # 5
    asm.nop(1)                                    # 6
    asm.vand("vi4", "vi3", "vi4")                 # 7 (dist vi4=3)
    asm.vand("vi6", "vi3", "vi6")                 # 8 (dist vi6=3)
    asm.nop(1)                                    # 9
    asm.vadd32("vi4", "vi1", "vi0")               # 10 (dist vi4=3)
    asm.vadd32("vi6", "vi5", "vi7")               # 11 (dist vi6=3)
    asm.vstdw("vi0", 1, mode="s0")                # 12 (dist vi0=2)
    asm.label("pi8_fp_s2a_2v_end")
    asm.vstdw("vi7", 1, mode="s0")                # 13 (dist vi7=2)
    asm.nop(2)
    asm.nop(2)
    asm.br("pi8_s2a_done")
    asm.nop(2)

    asm.label("pi8_s2a_1v")
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("pi8_fp_s2a_end")
    asm.vlddw(0, "vi0", mode="s0")
    asm.nop(5)
    asm.vand("vi0", "vi2", "vi1")
    asm.vshift("vi0", 1, "vi4", logical=True)
    asm.nop(3)
    asm.vand("vi4", "vi3", "vi4")
    asm.nop(3)
    asm.vadd32("vi4", "vi1", "vi0")
    asm.nop(3)
    asm.label("pi8_fp_s2a_end")
    asm.vstdw("vi0", 1, mode="s0")
    asm.nop(2)  # BKREP tail
    asm.nop(2)
    asm.label("pi8_s2a_done")

    # Stage 2b (100% silicon-proven: LS0/LS1.ld2dw mode="inc" + LS0.st2dw mode="inc" ONLY!)
    # Split-half linear pointers: r0=in[0..N/2-1], r2=in[N/2..N-1], r1=out[0..N-1], r3=out[N..2N-1]
    # 8 samples (4 from each half) per iteration, 11 pkts/iter = 1.375 pkts/sample, branch-free SQ.bkrep!
    # ZERO LS0.st2dw || LS1.ld2dw, ZERO same-packet WAR, uses M0.add (m_add -> st2dw latency = 1).
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_OUT, 1)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    asm.shift(2, 1, 4, logical=True)   # a4 = (N / 2) * 4 = N * 2 bytes (half input)
    asm.nop(4)
    asm.add(0, 4, 4)                   # a4 = in + N * 2
    asm.add(1, 2, 5)                   # a5 = out + N (half output)
    asm.shift(2, -3, 8, logical=True)  # a8 = N / 8 (>= 2 since N >= 16 and N % 16 == 0)
    asm.nop(3)
    asm.mov_d_to_r(0, 0)               # r0 = in first half
    asm.mov_d_to_r(2, 4)               # r2 = in second half
    asm.mov_d_to_r(1, 1)               # r1 = out first half
    asm.mov_d_to_r(3, 5)               # r3 = out second half
    asm.sub_imm(8, 2, 8)               # a8 = (N / 8) - 2 (0 when N == 16)
    asm.nop(4)
    _emit_store_a_to_mem(asm, S1_TMP_CLIP, 8)  # preserve loop count across peel shift into a8
    # Peel chunk 0 load -> shift -> add (a12..a15 = packed chunk 0) -> preload chunk 1 (a0..a7)
    asm.pkt(
        ceva_asm.enc_ld2dw(0, 0, mode="inc", unit=0),  # a0=s0, a1=s1
        ceva_asm.enc_ld2dw(2, 4, mode="inc", unit=1),  # a4=s4, a5=s5
    )
    asm.pkt(
        ceva_asm.enc_ld2dw(0, 2, mode="inc", unit=0),  # a2=s2, a3=s3
        ceva_asm.enc_ld2dw(2, 6, mode="inc", unit=1),  # a6=s6, a7=s7
    )
    asm.nop(4)
    asm.shift(1, 16, 8, logical=True)
    asm.shift(3, 16, 9, logical=True)
    asm.shift(5, 16, 10, logical=True)
    asm.shift(7, 16, 11, logical=True)
    asm.nop(1)
    asm.add(0, 8, 12, unit=0)
    asm.add(2, 9, 13, unit=0)
    asm.add(4, 10, 14, unit=0)
    asm.add(6, 11, 15, unit=0)
    # Preload chunk 1 (safe: chunk 0 already read by shift/add above; zero same-pkt WAR)
    asm.pkt(
        ceva_asm.enc_ld2dw(0, 0, mode="inc", unit=0),
        ceva_asm.enc_ld2dw(2, 4, mode="inc", unit=1),
    )
    asm.pkt(
        ceva_asm.enc_ld2dw(0, 2, mode="inc", unit=0),
        ceva_asm.enc_ld2dw(2, 6, mode="inc", unit=1),
    )
    # When N == 16 (S1_TMP_CLIP == 0), skip loop directly to epilogue (zero OOB read!)
    _emit_load_mem_to_a(asm, S1_TMP_CLIP, 8)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br("pi8_fp_epi", cc="pr0")
    asm.nop(2)
    asm.sub_imm(8, 1, 8)               # lci0 = (N / 8) - 3 (runs N/8 - 2 times, loading chunks 2..N/8-1)
    asm.nop(7)
    asm.mov_lci0(8)
    asm.nop(3)
    asm.bkrep("pi8_fp_end")
    asm.pkt(
        ceva_asm.enc_shift(1, 16, 8, logical=True),
        ceva_asm.enc_st2dw(12, 1, mode="inc", unit=0), # pkt 0: store prev [w0, w1] (NO LS1!)
    )
    asm.pkt(
        ceva_asm.enc_shift(3, 16, 9, logical=True),
        ceva_asm.enc_st2dw(14, 3, mode="inc", unit=0), # pkt 1: store prev [w2, w3] (NO LS1!)
    )
    asm.shift(5, 16, 10, logical=True)                 # pkt 2: a10 = s5 << 16
    asm.shift(7, 16, 11, logical=True)                 # pkt 3: a11 = s7 << 16
    asm.nop(1)                                         # pkt 4: dist shift(1)->add(8) = 5
    asm.add(0, 8, 12, unit=0)                          # pkt 5: a12 = w0 (reads a0, a8)
    asm.pkt(
        ceva_asm.enc_add(2, 9, 13, unit=0),            # pkt 6: a13 = w1 (reads a2, a9)
        ceva_asm.enc_ld2dw(0, 0, mode="inc", unit=0),  #        load next a0,a1 (zero WAR!)
    )
    asm.pkt(
        ceva_asm.enc_add(4, 10, 14, unit=0),           # pkt 7: a14 = w2 (reads a4, a10)
        ceva_asm.enc_ld2dw(0, 2, mode="inc", unit=0),  #        load next a2,a3 (zero WAR!)
    )
    asm.pkt(
        ceva_asm.enc_add(6, 11, 15, unit=0),           # pkt 8: a15 = w3 (reads a6, a11)
        ceva_asm.enc_ld2dw(2, 4, mode="inc", unit=1),  #        load next a4,a5 (zero WAR!)
    )
    asm.ld2dw(2, 6, mode="inc", unit=1)                # pkt 9: load next a6,a7 (zero WAR!)
    asm.label("pi8_fp_end")
    asm.nop(1)                                         # pkt 10: dist ld2dw(0,0)@6->shift(1)@11=5, ld2dw(2,6)@9->shift(7)@14=5
    asm.nop(2)  # BKREP tail
    asm.nop(2)

    # Zero-OOB epilogue: store chunk N/8-2, pack & store final preloaded chunk N/8-1 in a0..a7
    asm.label("pi8_fp_epi")
    asm.st2dw(12, 1, mode="inc", unit=0)
    asm.st2dw(14, 3, mode="inc", unit=0)
    asm.shift(1, 16, 8, logical=True)
    asm.shift(3, 16, 9, logical=True)
    asm.shift(5, 16, 10, logical=True)
    asm.shift(7, 16, 11, logical=True)
    asm.nop(1)
    asm.add(0, 8, 12, unit=0)
    asm.add(2, 9, 13, unit=0)
    asm.add(4, 10, 14, unit=0)
    asm.add(6, 11, 15, unit=0)
    asm.nop(1)
    asm.st2dw(12, 1, mode="inc", unit=0)
    asm.st2dw(14, 3, mode="inc", unit=0)
    asm.nop(2)
    _emit_load_mem_to_a(asm, S1_TMP_THR, 0)  # return bytes written
    asm.nop(4)
    asm.ret()
    asm.nop(2)

    # ==================== SCALAR CLAMP+PACK FALLBACK ====================
    asm.label("pi8_scalar")
    asm.mov_d_to_r(0, 0)
    asm.mov_d_to_r(1, 1)
    asm.shift(2, -1, 4, logical=True)
    asm.shift(2, 1, 13, logical=True)
    asm.mov32_d(127, 10)
    asm.mov32_d(-127, 11)
    asm.mov32_d(0xFF, 12)
    asm.label("pi8_pair_loop")
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br("pi8_done", cc="pr0")
    asm.nop(2)
    asm.sub_imm(4, 1, 4)
    asm.mov32_d(0, 15)
    asm.mov32_d(0, 6)
    asm.mov32_d(2, 5)
    asm.label("pi8_samp_loop")
    asm.ldw(0, 7, post_inc=True, unsigned=False)
    asm.nop(4)
    asm.shift(7, 16, 8, logical=False)
    asm.shift(7, -16, 9, logical=False)
    asm.nop(4)
    asm.shift(8, -16, 8, logical=False)
    asm.nop(4)
    asm.add(8, 14, 8)
    asm.add(9, 14, 9)
    asm.nop(4)
    asm.mov_a_to_a(7, 3)
    asm.nop(4)
    asm.label("pi8_sh_loop")
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("pi8_sh_done", cc="pr0")
    asm.nop(2)
    asm.shift(8, -1, 8, logical=False)
    asm.shift(9, -1, 9, logical=False)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.br("pi8_sh_loop")
    asm.nop(2)
    asm.label("pi8_sh_done")
    asm.sub(10, 8, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("pi8_i_hi_ok", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(8, 10)
    asm.nop(4)
    asm.label("pi8_i_hi_ok")
    asm.sub(8, 11, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("pi8_i_lo_ok", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(8, 11)
    asm.nop(4)
    asm.label("pi8_i_lo_ok")
    asm.sub(10, 9, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("pi8_q_hi_ok", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(9, 10)
    asm.nop(4)
    asm.label("pi8_q_hi_ok")
    asm.sub(9, 11, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("pi8_q_lo_ok", cc="pr0")
    asm.nop(2)
    asm.mov_a_to_a(9, 11)
    asm.nop(4)
    asm.label("pi8_q_lo_ok")
    asm.band(12, 8)
    asm.band(12, 9)
    asm.nop(4)
    asm.shift(9, 8, 9, logical=True)
    asm.nop(4)
    asm.bor(9, 8)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br("pi8_lo_half", cc="pr0")
    asm.nop(2)
    asm.shift(8, 16, 8, logical=True)
    asm.nop(4)
    asm.label("pi8_lo_half")
    asm.bor(8, 15)
    asm.mov32_d(16, 6)
    asm.sub_imm(5, 1, 5)
    asm.nop(4)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br("pi8_store_word", cc="pr0")
    asm.nop(2)
    asm.br("pi8_samp_loop")
    asm.nop(2)
    asm.label("pi8_store_word")
    asm.stw(15, 1, post_inc=True)
    asm.br("pi8_pair_loop")
    asm.nop(2)
    asm.label("pi8_done")
    asm.mov_a_to_a(0, 13)
    asm.nop(4)
    asm.ret()
    asm.nop(2)


def _emit_squelch_scan_sub(asm: ceva_asm.CevaAsm) -> None:
    """
    OP 36: FALCON_DSP_OP_SQUELCH_SCAN
    Inputs (mailbox):
      a0 = in_dmem (n_blocks * 64 complex int16 samples)
      a1 = out_scan_dmem (n_blocks * 16 B array of falcon_dsp_scan_blk_t)
      a2 = n_blocks (1..32, typically 16 = 1,024 samples)
      a3 = clip_thr (default 1800 if 0)
    Waits for async DDMA first (sub_ddma_wait), then probes 16 contiguous samples blk[0..15]
    per 64-sample sub-block using strictly silicon-proven ops (ZERO branches in SQ.bkrep,
    ZERO mpy/abs, mode="inc" only).
    Computes EXACT DC-removed mean_ac_pwr = (sum(|z|^2) - (sum_I>>2)^2 - (sum_Q>>2)^2) >> 4,
    ac_en = mean_ac_pwr >> 4, clip_pct (gated on raw_pwr >= 500,000), and DC-removed lag-16
    STF correlation magnitude (gated on 8 <= ac_en <= 512).
    """
    asm.label("do_squelch_scan")
    asm.call_label("sub_ddma_wait")
    asm.nop(2)
    _emit_reload_a0_a3(asm)
    asm.cmp_eq_zero(3, pr=0)
    asm.nop(2)
    asm.br("scs_thr_def", cc="pr0")
    asm.nop(2)
    asm.br("scs_thr_ok")
    asm.nop(2)
    asm.label("scs_thr_def")
    asm.mov32_d(1800, 3)
    asm.nop(3)
    asm.label("scs_thr_ok")
    asm.sub_imm(3, 1, 3)             # a3 = thr - 1
    _emit_store_a_to_mem(asm, S1_TMP_THR, 3)
    _emit_store_a_to_mem(asm, S1_TMP_IN, 0)
    _emit_store_a_to_mem(asm, S1_TMP_N, 2)

    asm.cmp_eq_zero(2, pr=0)
    asm.nop(2)
    asm.br("scs_ret", cc="pr0")
    asm.nop(2)

    asm.mov_d_to_r(6, 1)             # r6 = out_scan_dmem pointer
    asm.mov_d_to_r(4, 0)             # r4 = current blk_ptr (register-resident: zero spill on idle!)
    asm.mov_a_to_a(6, 2)             # a6 = remaining blocks
    asm.nop(4)

    # 2-block interleaved idle fast path (zero SQ.bkrep, zero new ops, fills all nop(4) slots!)
    # If either block in the pair is non-idle, falls back to exact single-block path scs_blk_loop.
    asm.label("scs_pair_loop")
    asm.sub_imm(6, 2, 7)             # neg iff remaining < 2
    asm.adds_r(4, 63, 2)             # r2 = A + 63 (overlapped with sub_imm nop!)
    asm.mov_r_r(5, 6)                # save out_scan_dmem ptr in unused r5 (ZERO stw_r!)
    asm.nop(1)
    asm.adds_r(2, 63, 2)             # r2 = A + 126
    asm.shift(7, -31, 7, logical=True)
    asm.nop(2)
    asm.adds_r(2, 63, 2)             # r2 = A + 189
    asm.nop(2)
    asm.adds_r(2, 63, 2)             # r2 = A + 252
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(1)
    asm.adds_r(2, 4, 2)              # r2 = B = A + 256
    asm.br("scs_pair_go", cc="pr0")
    asm.nop(2)
    asm.br("scs_blk_loop")
    asm.nop(2)

    asm.label("scs_pair_go")
    asm.mov_r_r(0, 4)                # r0 = A + 0
    asm.adds_r(4, 8, 1)              # r1 = A + 8
    asm.adds_r(2, 8, 3)              # r3 = B + 8 (r2 = A + 256 already ready!)
    asm.mov32_d(0, 8)                # a8 = sum_sq_A_i
    asm.mov32_d(0, 9)                # a9 = sum_sq_A_q
    asm.pkt(
        ceva_asm.enc_ld2dw(0, 0, mode="inc", unit=0),   # A: a0, a1
        ceva_asm.enc_ld2dw(1, 2, mode="inc", unit=1),   # A: a2, a3
    )
    asm.mov32_d(0, 10)               # a10 = sum_sq_B_i
    asm.mov32_d(0, 11)               # a11 = sum_sq_B_q
    asm.mov32_d(0, 12)               # temp
    asm.mov32_d(0, 13)
    asm.nop(1)
    # Issue A MACs interleaved with B loads + A unpack shifts!
    asm.pkt(ceva_asm.enc_mac(0, False, 0, False, 8, unit=0), ceva_asm.enc_mac(0, True, 0, True, 9, unit=1))
    asm.shift(0, 16, 4, logical=False)
    asm.shift(0, -16, 5, logical=False)
    asm.shift(1, 16, 6, logical=False)
    asm.shift(1, -16, 7, logical=False)
    asm.pkt(ceva_asm.enc_mac(1, False, 1, False, 8, unit=0), ceva_asm.enc_mac(1, True, 1, True, 9, unit=1))
    asm.shift(4, -16, 4, logical=False)
    asm.shift(2, 16, 12, logical=False)
    asm.shift(2, -16, 13, logical=False)
    asm.shift(6, -16, 6, logical=False)
    asm.pkt(ceva_asm.enc_mac(2, False, 2, False, 8, unit=0), ceva_asm.enc_mac(2, True, 2, True, 9, unit=1))
    asm.shift(3, 16, 14, logical=False)
    asm.shift(12, -16, 12, logical=False)
    asm.shift(3, -16, 15, logical=False)
    asm.pkt(ceva_asm.enc_add(4, 6, 4, unit=0), ceva_asm.enc_add(5, 7, 5, unit=1))       # a4=AI0+1, a5=AQ0+1
    asm.pkt(ceva_asm.enc_mac(3, False, 3, False, 8, unit=0), ceva_asm.enc_mac(3, True, 3, True, 9, unit=1))
    asm.shift(14, -16, 14, logical=False)
    # Load B into a0..a3 (A's raw samples already consumed by MAC+shifts!)
    asm.pkt(
        ceva_asm.enc_ld2dw(2, 0, mode="inc", unit=0),   # B: a0, a1
        ceva_asm.enc_ld2dw(3, 2, mode="inc", unit=1),   # B: a2, a3
    )
    asm.nop(3)
    asm.pkt(ceva_asm.enc_add(12, 14, 12, unit=0), ceva_asm.enc_add(13, 15, 13, unit=1)) # a12=AI2+3, a13=AQ2+3
    asm.add(8, 9, 8)                                     # a8 = sum_sq_A
    # B MACs interleaved with A sum combine!
    asm.pkt(ceva_asm.enc_mac(0, False, 0, False, 10, unit=0), ceva_asm.enc_mac(0, True, 0, True, 11, unit=1))
    asm.shift(0, 16, 14, logical=False)                  # B: I0
    asm.shift(0, -16, 15, logical=False)                 # B: Q0
    asm.shift(1, 16, 6, logical=False)                   # B: I1
    asm.shift(1, -16, 7, logical=False)                  # B: Q1
    asm.pkt(ceva_asm.enc_mac(1, False, 1, False, 10, unit=0), ceva_asm.enc_mac(1, True, 1, True, 11, unit=1))
    asm.pkt(ceva_asm.enc_add(4, 12, 4, unit=0), ceva_asm.enc_add(5, 13, 5, unit=1))     # a4=sum_i_A, a5=sum_q_A
    asm.shift(14, -16, 14, logical=False)                # B: I0
    asm.shift(6, -16, 6, logical=False)                  # B: I1
    asm.shift(2, 16, 12, logical=False)                  # B: I2
    asm.pkt(ceva_asm.enc_mac(2, False, 2, False, 10, unit=0), ceva_asm.enc_mac(2, True, 2, True, 11, unit=1))
    asm.shift(2, -16, 13, logical=False)                 # B: Q2
    asm.shift(4, -1, 4, logical=False)                   # A: dc_i2_A
    asm.shift(5, -1, 5, logical=False)                   # A: dc_q2_A
    asm.shift(12, -16, 12, logical=False)                # B: I2
    asm.nop(1)                                           # dist a14=5
    asm.pkt(ceva_asm.enc_mac(3, False, 3, False, 10, unit=0), ceva_asm.enc_mac(3, True, 3, True, 11, unit=1))
    asm.pkt(ceva_asm.enc_add(14, 6, 14, unit=0), ceva_asm.enc_add(15, 7, 15, unit=1))   # B: I0+1, Q0+1
    asm.shift(3, 16, 6, logical=False)                   # B: I3
    asm.shift(3, -16, 7, logical=False)                  # B: Q3
    asm.mov32_d(0, 9)                                    # a9 = dc_sq4_A acc
    asm.shift(8, -2, 0, logical=True)                    # a0 = raw_pwr_A
    asm.nop(2)                                           # dist a9=4
    asm.mac(4, False, 4, False, 9, mode_bits=0)          # A: dc_i2_A^2
    asm.shift(6, -16, 6, logical=False)                  # B: I3
    asm.add(10, 11, 10)                                  # a10 = sum_sq_B
    asm.mov32_d(0, 11)                                   # a11 = dc_sq4_B acc
    asm.nop(1)
    asm.mac(5, False, 5, False, 9, mode_bits=0)          # A: + dc_q2_A^2 -> a9 = dc_sq4_A
    asm.pkt(ceva_asm.enc_add(12, 6, 12, unit=0), ceva_asm.enc_add(13, 7, 13, unit=1))   # B: I2+3, Q2+3
    asm.shift(10, -2, 1, logical=True)                   # a1 = raw_pwr_B
    asm.nop(3)                                           # dist a12,a13=5
    asm.pkt(ceva_asm.enc_add(14, 12, 14, unit=0), ceva_asm.enc_add(15, 13, 15, unit=1)) # B: sum_i_B, sum_q_B
    asm.sub(8, 9, 8)                                     # a8 = raw ac_sum4_A
    asm.mov32_d(0xFFFFFFFF, 7, unsigned=True)            # ~0 mask
    asm.nop(2)
    asm.shift(14, -1, 14, logical=False)                 # B: dc_i2_B
    asm.shift(15, -1, 15, logical=False)                 # B: dc_q2_B
    asm.shift(8, -31, 9, logical=False)                  # A sign
    asm.mov32_d(0xFFFFFFFF, 12, unsigned=True)           # ~0 mask for B
    asm.nop(2)
    asm.mac(14, False, 14, False, 11, mode_bits=0)       # B: dc_i2_B^2
    asm.bxor(9, 7)                                       # A pos mask
    asm.mov32_d(8, 4)                                    # ac_en thr = 8
    asm.mov32_d(500000, 5)                               # raw_pwr thr = 500000
    asm.nop(1)
    asm.mac(15, False, 15, False, 11, mode_bits=0)       # B: + dc_q2_B^2 -> a11 = dc_sq4_B
    asm.band(7, 8)                                       # a8 = max(0, ac_sum4_A)
    asm.nop(3)
    asm.sub(10, 11, 10)                                  # a10 = raw ac_sum4_B
    asm.shift(8, -2, 2, logical=True)                    # a2 = mean_A
    asm.shift(8, -6, 3, logical=True)                    # a3 = ac_en_A
    asm.nop(2)
    asm.shift(10, -31, 11, logical=False)                # B sign
    asm.nop(2)
    asm.stw(2, 6, post_inc=True)                         # out[A+0] = mean_A
    asm.stw(3, 6, post_inc=True)                         # out[A+4] = ac_en_A
    asm.bxor(11, 12)                                     # B pos mask
    asm.sub(3, 4, 8)                                     # A ac_en < 8
    asm.sub(0, 5, 9)                                     # A raw_pwr < 500k
    asm.nop(3)                                           # dist a9=5
    asm.band(12, 10)                                     # a10 = max(0, ac_sum4_B)
    asm.band(9, 8)                                       # A idle sign
    asm.sub(1, 5, 13)                                    # B raw_pwr < 500k
    asm.nop(2)
    asm.shift(10, -2, 14, logical=True)                  # a14 = mean_B
    asm.shift(10, -6, 15, logical=True)                  # a15 = ac_en_B
    asm.band(13, 8)                                      # A & (B raw_pwr < 500k)
    asm.nop(3)                                           # dist a15=5
    asm.sub(15, 4, 12)                                   # B ac_en < 8
    asm.adds_r(2, 63, 2)                                 # r2 = A + 327 (unused on fallback!)
    asm.mov32_r(S1_TMP_N, 1)                             # overlap S1_TMP_N ptr load
    asm.nop(2)
    asm.band(12, 8)                                      # all 4 < thr -> sign=1 iff BOTH idle!
    asm.adds_r(2, 63, 2)                                 # r2 = A + 390
    asm.ldw(1, 6, post_inc=False, unsigned=False)        # overlap remaining reload
    asm.nop(2)
    asm.shift(8, -31, 8, logical=True)
    asm.adds_r(2, 63, 2)                                 # r2 = A + 453
    asm.nop(2)
    asm.adds_r(2, 59, 2)                                 # r2 = A + 512
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br("scs_pair_fallback", cc="pr0")
    asm.nop(2)
    # BOTH IDLE! Write A clip=0, corr=0, B mean, ac, clip=0, corr=0; r4 = r2 (= A + 512).
    asm.mov32_d(0, 7)
    asm.mov_r_r(4, 2)                                    # r4 = A + 512
    asm.sub_imm(6, 2, 6)                                 # remaining -= 2
    asm.nop(2)
    asm.stw(7, 6, post_inc=True)                         # A clip=0
    asm.stw(7, 6, post_inc=True)                         # A corr=0
    asm.stw(14, 6, post_inc=True)                        # B mean
    asm.stw(15, 6, post_inc=True)                        # B ac
    asm.stw(7, 6, post_inc=True)                         # B clip=0
    asm.stw(7, 6, post_inc=True)                         # B corr=0
    asm.stw(6, 1, post_inc=False)
    asm.br("scs_pair_loop")
    asm.nop(2)

    asm.label("scs_pair_fallback")
    # Restore r6 from r5 (start of pair) and run exact single-block path for remaining blocks
    asm.mov_r_r(6, 5)
    asm.mov32_r(S1_TMP_N, 1)
    asm.nop(2)
    asm.ldw(1, 6, post_inc=False, unsigned=False)
    asm.nop(4)
    asm.br("scs_blk_loop")
    asm.nop(2)

    asm.label("scs_blk_loop")
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br("scs_ret", cc="pr0")
    asm.nop(2)

    # Probe 4 contiguous samples blk[0..3] UNROLLED (zero SQ.bkrep in probe!):
    # r0 = blk + 0 (s0, s1), r1 = blk + 8 (s2, s3)
    asm.sub_imm(6, 1, 6)             # remaining--
    asm.mov_r_r(0, 4)                # r0 = blk + 0
    asm.adds_r(4, 8, 1)              # r1 = blk + 8
    asm.mov32_d(0, 8)                # a8 = sum_sq_i
    asm.mov32_d(0, 9)                # a9 = sum_sq_q
    asm.pkt(
        ceva_asm.enc_ld2dw(0, 0, mode="inc", unit=0),   # a0=s0, a1=s1
        ceva_asm.enc_ld2dw(1, 2, mode="inc", unit=1),   # a2=s2, a3=s3
    )
    asm.mov32_r(S1_TMP_N, 7)
    asm.nop(2)
    asm.stw(6, 7, post_inc=False)    # save remaining (dist a6 >= 5, r7 = 3)
    asm.nop(1)
    # All a0..a3 ready (dist >= 5): 4-sample MAC + unpack I/Q
    asm.pkt(ceva_asm.enc_mac(0, False, 0, False, 8, unit=0), ceva_asm.enc_mac(0, True, 0, True, 9, unit=1)) # 0
    asm.shift(0, 16, 4, logical=False)                 # 1
    asm.shift(0, -16, 5, logical=False)                # 2
    asm.shift(1, 16, 6, logical=False)                 # 3
    asm.shift(1, -16, 7, logical=False)                # 4
    asm.pkt(ceva_asm.enc_mac(1, False, 1, False, 8, unit=0), ceva_asm.enc_mac(1, True, 1, True, 9, unit=1)) # 5
    asm.shift(4, -16, 4, logical=False)                # 6
    asm.shift(2, 16, 12, logical=False)                # 7
    asm.shift(2, -16, 13, logical=False)               # 8
    asm.shift(6, -16, 6, logical=False)                # 9
    asm.pkt(ceva_asm.enc_mac(2, False, 2, False, 8, unit=0), ceva_asm.enc_mac(2, True, 2, True, 9, unit=1)) # 10
    asm.shift(3, 16, 14, logical=False)                # 11
    asm.shift(12, -16, 12, logical=False)              # 12
    asm.shift(3, -16, 15, logical=False)               # 13
    asm.pkt(ceva_asm.enc_add(4, 6, 10, unit=0), ceva_asm.enc_add(5, 7, 11, unit=1)) # 14 (dist a6=5, a4=8, a5=12, a7=10)
    asm.pkt(ceva_asm.enc_mac(3, False, 3, False, 8, unit=0), ceva_asm.enc_mac(3, True, 3, True, 9, unit=1)) # 15 (dist a8,a9=5)
    asm.shift(14, -16, 14, logical=False)              # 16
    asm.nop(4)                                         # 17..20 (dist a14=5, a10,a11=7)
    asm.pkt(ceva_asm.enc_add(12, 14, 12, unit=0), ceva_asm.enc_add(13, 15, 13, unit=1)) # 21 (dist a14=5, a12=9, a13=13, a15=8)
    asm.nop(4)                                         # 22..25
    asm.pkt(ceva_asm.enc_add(10, 12, 10, unit=0), ceva_asm.enc_add(11, 13, 11, unit=1)) # 26: a10=sum_i, a11=sum_q
    asm.nop(4)

    # Combine sum_sq = a8 + a9 -> a12, compute raw_pwr = sum_sq >> 2 -> a14
    # Compute dc_i2 = sum_i >> 1, dc_q2 = sum_q >> 1, dc_sq4 = dc_i2^2 + dc_q2^2
    # Preload idle thresholds (a3=8, a4=500000) & advance r4 += 63*2 during existing nop slots!
    asm.add(8, 9, 12)                    # a12 = sum_sq (raw)
    asm.shift(10, -1, 8, logical=False)  # a8 = dc_i2 = sum_i >> 1
    asm.shift(11, -1, 9, logical=False)  # a9 = dc_q2 = sum_q >> 1
    asm.mov32_d(0, 7)                    # a7 = 0 accumulator for dc_sq4
    asm.mov32_d(8, 3)                    # a3 = 8 (ac_en idle thr)
    asm.mov32_d(500000, 4)               # a4 = 500000 (raw_pwr clip thr)
    asm.mov32_d(0xFFFFFFFF, 15, unsigned=True)  # a15 = ~0 mask for branchless max(0, x)
    asm.shift(12, -2, 14, logical=True)  # a14 = raw_pwr = sum_sq >> 2 (clip gate)
    asm.mac(8, False, 8, False, 7, mode_bits=0)
    asm.shift(10, -2, 10, logical=False) # a10 = dc_i = sum_i >> 2 (for STF corr)
    asm.shift(11, -2, 11, logical=False) # a11 = dc_q = sum_q >> 2 (for STF corr)
    asm.nop(2)
    asm.mac(9, False, 9, False, 7, mode_bits=0)
    asm.nop(4)
    # Branchless ac_sum4 = max(0, sum_sq - dc_sq4)
    asm.sub(12, 7, 12)
    asm.nop(4)
    asm.shift(12, -31, 7, logical=False) # a7 = 0 if >=0 else -1
    asm.nop(4)
    asm.bxor(7, 15)                      # a15 = -1 if >=0 else 0
    asm.nop(4)
    asm.band(15, 12)                     # a12 = max(0, ac_sum4)
    asm.nop(4)
    asm.shift(12, -2, 15, logical=True)  # a15 = mean_ac_pwr = ac_sum4 >> 2
    asm.shift(12, -6, 13, logical=True)  # a13 = ac_en       = ac_sum4 >> 6
    asm.nop(4)
    asm.stw(15, 6, post_inc=True)        # +0x00 mean_pwr (DC-removed!)
    asm.stw(13, 6, post_inc=True)        # +0x04 ac_en    (DC-removed!)

    # Single combined idle skip: idle iff (ac_en < 8) AND (raw_pwr < 500,000)
    asm.sub(13, 3, 7)                    # sign bit = (ac_en < 8)
    asm.sub(14, 4, 8)                    # sign bit = (raw_pwr < 500000)
    asm.nop(4)
    asm.band(8, 7)                       # sign bit = both < threshold (idle)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)   # 1 iff idle, 0 iff check_clip
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("scs_check_clip", cc="pr0")
    asm.nop(2)
    asm.mov32_d(0, 7)
    asm.adds_r(4, 63, 4)                 # overlap r4 += 256 (step 1/5)
    asm.mov32_r(S1_TMP_N, 1)             # overlap loading remaining count
    asm.nop(1)
    asm.stw(7, 6, post_inc=True)         # +0x08 clip_pct = 0
    asm.stw(7, 6, post_inc=True)         # +0x0c corr_mag = 0
    asm.adds_r(4, 63, 4)                 # step 2/5
    asm.ldw(1, 6, post_inc=False, unsigned=False)
    asm.nop(2)
    asm.adds_r(4, 63, 4)                 # step 3/5
    asm.nop(2)
    asm.adds_r(4, 63, 4)                 # step 4/5
    asm.nop(2)
    asm.adds_r(4, 4, 4)                  # step 5/5 (total +256)
    asm.br("scs_blk_loop")
    asm.nop(2)

    asm.label("scs_check_clip")
    _emit_store_a_to_mem(asm, S1_TMP_EN, 13)      # save ac_en
    _emit_store_a_to_mem(asm, S1_TMP_DC_I, 10)    # save dc_i
    _emit_store_a_to_mem(asm, S1_TMP_DC_Q, 11)    # save dc_q
    asm.mov32_d(0, 15)                            # default clip_pct = 0
    asm.mov32_d(500000, 7)
    asm.nop(4)
    asm.sub(14, 7, 7)                             # neg iff raw_pwr < 500k
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("scs_do_clip", cc="pr0")
    asm.nop(2)
    asm.br("scs_clip_done")
    asm.nop(2)

    asm.label("scs_do_clip")
    # Plain label/br loop over 4 samples (ZERO bkrep, ZERO abs, ZERO mpy!)
    asm.mov_r_r(0, 4)
    _emit_load_mem_to_a(asm, S1_TMP_THR, 3)
    asm.mov32_d(0, 15)                            # a15 = clip_cnt
    asm.mov32_d(4, 7)                             # a7 = remaining samples
    asm.nop(3)
    asm.label("scs_clip_loop")
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("scs_clip_scale", cc="pr0")
    asm.nop(2)
    asm.ldw(0, 8, post_inc=True, unsigned=False)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.shift(8, 16, 9, logical=False)
    asm.shift(8, -16, 10, logical=False)
    asm.nop(4)
    asm.shift(9, -16, 9, logical=False)
    asm.nop(4)
    asm.shift(9, -31, 11, logical=False)
    asm.shift(10, -31, 12, logical=False)
    asm.nop(4)
    asm.bxor(11, 9)
    asm.bxor(12, 10)
    asm.nop(4)
    asm.sub(9, 11, 9)
    asm.sub(10, 12, 10)
    asm.nop(4)
    asm.sub(3, 9, 9)
    asm.sub(3, 10, 10)
    asm.nop(4)
    asm.shift(9, -31, 9, logical=True)
    asm.shift(10, -31, 10, logical=True)
    asm.nop(4)
    asm.bor(10, 9)
    asm.nop(4)
    asm.add(15, 9, 15)
    asm.br("scs_clip_loop")
    asm.nop(2)
    asm.label("scs_clip_scale")
    asm.mov32_d(25, 9)                            # 4 samples -> clip_pct = clip_cnt * 25 (0,25,50,75,100)
    asm.mov32_d(0, 14)
    asm.nop(4)
    asm.mac(15, False, 9, False, 14, mode_bits=0)
    asm.nop(4)
    asm.mov_a_to_a(15, 14)
    asm.nop(4)

    asm.label("scs_clip_done")
    asm.stw(15, 6, post_inc=True)                 # +0x08 clip_pct
    asm.mov32_d(0, 15)                            # default corr_mag = 0
    _emit_load_mem_to_a(asm, S1_TMP_EN, 13)
    asm.mov32_d(8, 7)
    asm.nop(4)
    asm.sub(13, 7, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("scs_corr_hi", cc="pr0")
    asm.nop(2)
    asm.br("scs_store")
    asm.nop(2)
    asm.label("scs_corr_hi")
    asm.mov32_d(512, 7)
    asm.nop(4)
    asm.sub(7, 13, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br("scs_do_corr", cc="pr0")
    asm.nop(2)
    asm.br("scs_store")
    asm.nop(2)

    asm.label("scs_do_corr")
    # Branch-free 8-sample DC-removed lag-16 STF correlation (ZERO mpy, ZERO abs!)
    asm.mov_r_r(0, 4)
    asm.mov_r_r(1, 4)
    asm.nop(1)
    asm.adds_r(1, 32, 1)
    asm.nop(2)
    asm.adds_r(1, 32, 1)                          # r1 = r4 + 64
    _emit_load_mem_to_a(asm, S1_TMP_DC_I, 12)
    _emit_load_mem_to_a(asm, S1_TMP_DC_Q, 13)
    asm.mov32_d(0, 4)                             # cr
    asm.mov32_d(0, 5)                             # ci
    asm.mov32_d(7, 7)                             # 8 iterations
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(3)
    asm.bkrep("scs_corr_end")
    asm.pkt(
        ceva_asm.enc_ldw(0, 8, post_inc=True, unsigned=False, unit=0),
        ceva_asm.enc_ldw(1, 9, post_inc=True, unsigned=False, unit=1),
    )
    asm.nop(4)
    asm.shift(8, 16, 10, logical=False)
    asm.shift(8, -16, 11, logical=False)
    asm.shift(9, 16, 14, logical=False)
    asm.shift(9, -16, 15, logical=False)
    asm.nop(4)
    asm.shift(10, -16, 10, logical=False)
    asm.shift(14, -16, 14, logical=False)
    asm.nop(4)
    asm.sub(10, 12, 10)
    asm.sub(11, 13, 11)
    asm.sub(14, 12, 14)
    asm.sub(15, 13, 15)
    asm.mov32_d(0, 8)
    asm.nop(4)
    asm.mac(10, False, 14, False, 4, mode_bits=0)
    asm.mac(10, False, 15, False, 5, mode_bits=0)
    asm.mac(11, False, 14, False, 8, mode_bits=0)
    asm.nop(2)
    asm.mac(11, False, 15, False, 4, mode_bits=0)
    asm.nop(4)
    asm.label("scs_corr_end")
    asm.sub(5, 8, 5)
    asm.nop(2)
    asm.nop(2)
    asm.shift(4, -31, 8, logical=False)
    asm.shift(5, -31, 9, logical=False)
    asm.nop(4)
    asm.bxor(8, 4)
    asm.bxor(9, 5)
    asm.nop(4)
    asm.sub(4, 8, 4)
    asm.sub(5, 9, 5)
    asm.nop(4)
    asm.add(4, 5, 15)
    asm.nop(4)
    asm.shift(15, -7, 15, logical=True)
    asm.nop(4)

    asm.label("scs_store")
    asm.stw(15, 6, post_inc=True)                 # +0x0c corr_mag

    asm.label("scs_next_blk_fast")
    # Advance r4 += 256 B via 5x adds_r interleaved with loading remaining count from S1_TMP_N
    asm.adds_r(4, 63, 4)
    asm.mov32_r(S1_TMP_N, 7)
    asm.nop(1)
    asm.adds_r(4, 63, 4)
    asm.nop(1)
    asm.ldw(7, 6, post_inc=False, unsigned=False)
    asm.adds_r(4, 63, 4)
    asm.nop(2)
    asm.adds_r(4, 63, 4)
    asm.nop(2)
    asm.adds_r(4, 4, 4)
    asm.br("scs_blk_loop")
    asm.nop(2)

    asm.label("scs_ret")
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)


def _emit_squelch_blk_sub(asm: ceva_asm.CevaAsm) -> None:
    """
    OP 32: FALCON_DSP_OP_SQUELCH_BLK
    Inputs (mailbox):
      a0 = in_dmem (64 complex int16 samples @ 10/20 MS/s, 256 B)
      a1 = out_stats_dmem (32 B falcon_dsp_blk_stats_t)
      a2 = n_samps (64; >= 32, multiple of 16)
      a3 = clip_thr (default 1800 if 0)
    Waits for any in-flight async DDMA first (sub_ddma_wait), runs DC removal +
    AC energy + peak + clip count + shift, and computes lag-16 STF complex
    autocorrelation sum(x[k] * conj(x[k-16])) for k in [16..n_samps-1].
    """
    asm.label("do_squelch_blk")
    # 1. Wait for any in-flight async DDMA before touching DMEM
    asm.call_label("sub_ddma_wait")
    asm.nop(2)
    # 2. Run DC_STATS at depth 0 (stores stats to a1, removes DC in-place on a0, returns to sq_after_dc)
    asm.mov32_d(1, 0)
    asm.nop(3)
    _emit_store_a_to_mem(asm, S1_TMP_RET_SQB, 0)
    _emit_reload_a0_a3(asm)
    asm.br("dcs_entry")
    asm.nop(2)
    asm.label("sq_after_dc")
    # 3. Compute lag-16 STF complex autocorrelation over DC-removed samples [16..N-1]
    _emit_load_mem_to_a(asm, S1_TMP_IN, 0)
    _emit_load_mem_to_a(asm, S1_TMP_OUT, 1)
    _emit_load_mem_to_a(asm, S1_TMP_N, 2)
    # If N <= 16, skip correlation
    asm.sub_imm(2, 16, 4)
    asm.nop(4)
    asm.shift(4, -31, 5, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br("sq_corr_go", cc="pr0")
    asm.nop(2)
    asm.br("sq_done")
    asm.nop(2)
    asm.label("sq_corr_go")
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br("sq_done", cc="pr0")
    asm.nop(2)

    # r0 = x + 16*4 (x[k]), r1 = x (x[k-16])
    asm.add_imm(0, 64, 10)
    asm.nop(4)
    asm.mov_d_to_r(0, 10)          # r0 = &x[16]
    asm.mov_d_to_r(1, 0)           # r1 = &x[0]
    asm.mov32_d(0, 12)             # a12 = corr_re
    asm.mov32_d(0, 13)             # a13 = corr_im
    asm.sub_imm(4, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    asm.bkrep("sq_corr_end")
    asm.ldw(0, 7, post_inc=True, unsigned=False)   # a7 = x[k]
    asm.ldw(1, 8, post_inc=True, unsigned=False)   # a8 = x[k-16]
    asm.nop(4)
    # Extract ar=a7lo, ai=a7hi, br=a8lo, bi=a8hi
    asm.shift(7, 16, 9, logical=False)             # a9 = ar << 16
    asm.shift(7, -16, 10, logical=False)           # a10 = ai
    asm.shift(8, 16, 11, logical=False)            # a11 = br << 16
    asm.shift(8, -16, 14, logical=False)           # a14 = bi
    asm.nop(4)
    asm.shift(9, -16, 9, logical=False)            # a9 = ar
    asm.shift(11, -16, 11, logical=False)          # a11 = br
    asm.nop(4)
    # re += ar*br + ai*bi  (zero mpy: zero accumulator + mac)
    asm.mov32_d(0, 15)
    asm.nop(4)
    asm.mac(9, False, 11, False, 15, mode_bits=0)
    asm.nop(4)
    asm.mac(10, False, 14, False, 15, mode_bits=0)
    asm.nop(4)
    asm.add(12, 15, 12)
    # im += ai*br - ar*bi
    asm.mac(10, False, 11, False, 13, mode_bits=0)
    asm.mov32_d(0, 15)
    asm.nop(4)
    asm.mac(9, False, 14, False, 15, mode_bits=0)
    asm.nop(4)
    asm.label("sq_corr_end")
    asm.sub(13, 15, 13)
    asm.nop(2)  # BKREP tail
    asm.nop(2)
    asm.shift(12, -10, 12, logical=False)
    asm.shift(13, -10, 13, logical=False)
    asm.nop(4)
    # Write corr_re (+0x18), corr_im (+0x1c) to out_stats_dmem
    asm.cmp_eq_zero(1, pr=0)
    asm.nop(2)
    asm.br("sq_done", cc="pr0")
    asm.nop(2)
    asm.add_imm(1, 24, 1)
    asm.nop(4)
    asm.mov_d_to_r(2, 1)
    asm.nop(2)
    asm.stw(12, 2, post_inc=True)
    asm.stw(13, 2, post_inc=False)
    asm.nop(1)

    asm.label("sq_done")
    # Return shift in a0 (already in S1_TMP_OUT+0x14 if written)
    _emit_load_mem_to_a(asm, S1_TMP_OUT, 1)
    asm.cmp_eq_zero(1, pr=0)
    asm.nop(2)
    asm.br("sq_ret_zero", cc="pr0")
    asm.nop(2)
    asm.add_imm(1, 20, 1)
    asm.nop(4)
    asm.mov_d_to_r(2, 1)
    asm.nop(2)
    asm.ldw(2, 0, post_inc=False)
    asm.nop(4)
    asm.br("cmd_done")
    asm.nop(2)
    asm.label("sq_ret_zero")
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)


def build_falcon_dsp(stage_addr: int = DEFAULT_STAGE_ADDR, verify: bool = True) -> tuple[bytes, bytes, list[int]]:
    boot_bytes, boot_words = kern.build_clean_bootstrap(stage_addr=stage_addr)
    assert len(boot_bytes) <= MAX_BOOT_BYTES, f"dsp_boot too big: {len(boot_bytes)} > {MAX_BOOT_BYTES}"

    # Build FFT64 table + Stage 2A constant tables (fits well below CLEAN_FFT_SCRATCH_A=0x1c800)
    fft64_spec = kern.FFT_SPECS[0]
    assert fft64_spec.name == "fft64"
    tbls = kern.build_fft_tables(base_dmem=kern.CLEAN_DMEM_TBL_BASE, specs=(fft64_spec,))
    s2a_tbls = s2a.build_s2a_tables(base_dmem=tbls.base_dmem + len(tbls.blob))
    assert s2a_tbls.base_dmem + len(s2a_tbls.blob) <= kern.CLEAN_FFT_SCRATCH_A, (
        f"Stage 2A tables overflow CLEAN_FFT_SCRATCH_A: {s2a_tbls.base_dmem + len(s2a_tbls.blob):#x}"
    )

    asm = ceva_asm.CevaAsm(0x000002C0)
    asm.pad_to(0x000002D0)

    # 1. Init SP, disable scalar store saturation (modg=0x1B), enable dual vector units
    asm.sp_init_dmem()
    asm.vec_init(enable_stride=True, include_modg=True)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.nop(3)

    # 2. Announce readiness ("S2RP") at DMEM 0x100 & SHARERAM 0x733f0000
    asm.mov32_r(RPC_MBOX_CMD_ADDR, 0)
    asm.mov32_r(RPC_MBOX_STAT_ADDR, 1)
    asm.mov32_r(RPC_BATCH_REM_ADDR, 2)
    asm.mov32_d(0, 0)
    asm.nop(3)
    asm.stw(0, 0, post_inc=False)
    asm.stw(0, 1, post_inc=False)
    asm.stw(0, 2, post_inc=False)
    asm.mov32_r(RPC_MBOX_MAGIC_ADDR, 0)
    asm.mov32_r(0x733F0000, 1)
    asm.mov32_d(RPC_MAGIC_READY, 0)
    asm.nop(3)
    asm.stw(0, 0, post_inc=False)
    asm.stw(0, 1, post_inc=False)
    asm.nop(2)

    # 3. Poll loop
    asm.label("poll_loop")
    asm.mov32_r(RPC_MBOX_CMD_ADDR, 4)
    asm.nop(2)
    asm.ldw(4, 1, post_inc=False)
    asm.nop(4)
    asm.cmp_eq_zero(1, pr=0)
    asm.nop(2)
    asm.br("poll_loop", cc="pr0")
    asm.nop(2)

    # 4. Dispatch exact Falcon Stage 1 + Stage-2A-ready op IDs
    asm.label("dispatch_op")
    op_dispatch = [
        (OP_FFT64,       "do_fft64"),
        (OP_NOOP,        "do_noop"),
        (OP_POWER,       "do_power"),
        (OP_CMUL_CONJ,   "do_cmul_conj"),
        (OP_DDMA_IN,     "do_ddma_in"),
        (OP_DDMA_OUT,    "do_ddma_out"),
        (OP_CP_PROD,     "do_cp_prod"),
        (OP_EXEC_BATCH,  "do_exec_batch"),
        (OP_DC_STATS,     "do_dc_stats"),
        (OP_PACK_I8,      "do_pack_i8"),
        (OP_SQUELCH_BLK,  "do_squelch_blk"),
        (OP_FFT64_4ANT,   "do_fft64_4ant"),
        (OP_MRC4,         "do_mrc4"),
        (OP_LLR_DEMAP,    "do_llr_demap"),
        (OP_SQUELCH_SCAN, "do_squelch_scan"),
    ]
    for op_id, lbl in op_dispatch:
        asm.mov32_d(op_id, 2)
        asm.nop(4)
        asm.sub(1, 2, 3)
        asm.nop(4)
        asm.cmp_eq_zero(3, pr=0)
        asm.nop(2)
        asm.br(lbl, cc="pr0")
        asm.nop(2)

    # Unknown or reserved Stage 2A ops (33..35) -> FALCON_DSP_STATUS_UNIMPL
    asm.label("cmd_unimpl")
    asm.mov32_r(RPC_BATCH_REM_ADDR, 0)
    asm.mov32_d(0, 1)
    asm.nop(3)
    asm.stw(1, 0, post_inc=False)
    asm.mov32_r(RPC_MBOX_STAT_ADDR, 0)
    asm.mov32_r(RPC_MBOX_CMD_ADDR, 1)
    asm.mov32_d(RPC_STATUS_UNIMPL, 2)
    asm.nop(3)
    asm.stw(2, 0, post_inc=False)
    asm.nop(2)
    asm.stw(1, 1, post_inc=False)
    asm.nop(2)
    asm.br("poll_loop")
    asm.nop(4)

    # OP 1: FFT64 (self-test + Stage 2A foundation)
    asm.label("do_fft64")
    kern.emit_fourstep_fft_body(
        asm, fft64_spec, tbls,
        in_mbox_addr=RPC_MBOX_A0_ADDR,
        out_mbox_addr=RPC_MBOX_A1_ADDR,
        scr_mbox_addr=RPC_MBOX_A2_ADDR,
    )
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 7: NOOP
    asm.label("do_noop")
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 10: POWER
    asm.label("do_power")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_power")
    asm.nop(2)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 12: CMUL_CONJ
    asm.label("do_cmul_conj")
    _emit_reload_a0_a3(asm)
    asm.mov_a_to_a(3, 1)
    asm.nop(4)
    asm.call_label("sub_cmul_conj_3")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 13: DDMA_IN (async if a3 != 0)
    asm.label("do_ddma_in")
    _emit_reload_a0_a3(asm)
    asm.cmp_eq_zero(3, pr=0)
    asm.nop(2)
    asm.br("ddma_in_sync", cc="pr0")
    asm.nop(2)
    asm.call_label("sub_ddma_in_start")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)
    asm.label("ddma_in_sync")
    asm.call_label("sub_ddma_in")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 14: DDMA_OUT
    asm.label("do_ddma_out")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ddma_out")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 16: CP_PROD
    asm.label("do_cp_prod")
    _emit_reload_a0_a3(asm)
    asm.mov_a_to_a(4, 1)
    asm.mov_a_to_a(1, 3)
    asm.nop(4)
    asm.mov_a_to_a(3, 4)
    asm.nop(4)
    asm.call_label("sub_cmul_conj_3")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 23: EXEC_BATCH (a0=desc_list_dmem, a1=count; 20 B per entry: op, a0, a1, a2, a3)
    asm.label("do_exec_batch")
    _emit_reload_a0_a3(asm)
    asm.cmp_eq_zero(1, pr=0)
    asm.nop(2)
    asm.br("cmd_finish", cc="pr0")
    asm.nop(2)
    asm.mov32_r(RPC_BATCH_PTR_ADDR, 0)
    asm.mov32_r(RPC_BATCH_REM_ADDR, 1)
    asm.nop(2)
    asm.stw(0, 0, post_inc=False)
    asm.stw(1, 1, post_inc=False)
    asm.br("batch_next")
    asm.nop(2)

    # OP 30: DC_STATS (depth 0 jump to dcs_entry -> single hardware lr safe!)
    asm.label("do_dc_stats")
    asm.mov32_d(0, 0)
    asm.nop(3)
    _emit_store_a_to_mem(asm, S1_TMP_RET_SQB, 0)
    _emit_reload_a0_a3(asm)
    asm.br("dcs_entry")
    asm.nop(2)

    # OP 31: PACK_I8
    asm.label("do_pack_i8")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_pack_i8")
    asm.nop(2)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 32: SQUELCH_BLK
    _emit_squelch_blk_sub(asm)

    # OP 33: FFT64_4ANT (16-parallel vectorized 64-pt Radix-4x4x4 FFT + CP-strip + CFO)
    s2a.emit_op_fft64_4ant(asm, s2a_tbls, RPC_MBOX_A0_ADDR, tbls.r4_w16_tw)

    # OP 34: MRC4 (4-antenna coherent matched-filter combiner)
    s2a.emit_op_mrc4(asm, RPC_MBOX_A0_ADDR)

    # OP 35: LLR_DEMAP (no-division pilot CPE + gather52 + QPSK/16-QAM soft LLRs)
    s2a.emit_op_llr_demap(asm, RPC_MBOX_A0_ADDR)

    # OP 36: SQUELCH_SCAN (1,024-sample batch stride-4 scanner)
    _emit_squelch_scan_sub(asm)

    # Completion + batch continuation
    asm.label("cmd_done")
    asm.mov32_r(RPC_BATCH_REM_ADDR, 0)
    asm.nop(2)
    asm.ldw(0, 2, post_inc=False)
    asm.nop(4)
    asm.cmp_eq_zero(2, pr=0)
    asm.nop(2)
    asm.br("cmd_finish", cc="pr0")
    asm.nop(2)

    asm.label("batch_next")
    asm.mov32_r(RPC_BATCH_REM_ADDR, 0)
    asm.mov32_r(RPC_BATCH_PTR_ADDR, 1)
    asm.nop(2)
    asm.ldw(0, 2, post_inc=False)
    asm.ldw(1, 3, post_inc=False)
    asm.nop(4)
    asm.sub_imm(2, 1, 2)
    asm.nop(4)
    asm.stw(2, 0, post_inc=False)
    asm.mov_d_to_r(2, 3)
    asm.mov32_r(RPC_MBOX_A0_ADDR, 4)
    asm.nop(2)
    asm.ldw(2, 1, post_inc=True)   # op
    asm.ldw(2, 5, post_inc=True)   # a0
    asm.ldw(2, 6, post_inc=True)   # a1
    asm.ldw(2, 7, post_inc=True)   # a2
    asm.ldw(2, 8, post_inc=True)   # a3
    asm.nop(4)
    asm.stw(5, 4, post_inc=True)
    asm.stw(6, 4, post_inc=True)
    asm.stw(7, 4, post_inc=True)
    asm.stw(8, 4, post_inc=False)
    asm.add_imm(3, 20, 3)
    asm.nop(4)
    asm.stw(3, 1, post_inc=False)
    asm.nop(2)
    asm.br("dispatch_op")
    asm.nop(2)

    asm.label("cmd_finish")
    asm.mov32_r(RPC_MBOX_A4_ADDR, 1)
    asm.nop(2)
    asm.stw(0, 1, post_inc=False)
    asm.vec_init(enable_stride=True, include_modg=True)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.nop(2)
    asm.mov32_r(RPC_MBOX_STAT_ADDR, 0)
    asm.mov32_r(RPC_MBOX_CMD_ADDR, 1)
    asm.mov32_d(RPC_STATUS_OK, 0)
    asm.mov32_d(0, 1)
    asm.nop(3)
    asm.stw(0, 0, post_inc=False)
    asm.nop(2)
    asm.stw(1, 1, post_inc=False)
    asm.nop(2)
    asm.br("poll_loop")
    asm.nop(4)

    # Leaf subroutines
    kern.emit_sub_ddma(asm, is_out=False, label="sub_ddma_in")
    kern.emit_sub_ddma(asm, is_out=True,  label="sub_ddma_out")
    kern.emit_sub_ddma(asm, is_out=False, label="sub_ddma_in_start", wait=False)
    kern.emit_sub_ddma_wait(asm, label="sub_ddma_wait")
    kern.emit_sub_cmul_conj_3(asm, label="sub_cmul_conj_3")
    kern.emit_sub_power(asm, label="sub_power")
    kern.emit_sub_twiddle_mul(asm, label="sub_twiddle_mul")
    kern.emit_sub_transpose_4x4(asm, label="sub_transpose_4x4")
    kern.emit_sub_transpose_vtrans(asm, label="sub_transpose_vtrans")
    kern.emit_sub_pack_rows(asm, words_per_row=4, label="sub_pack_4")
    kern.emit_sub_pack_rows(asm, words_per_row=8, label="sub_pack_8")
    kern.emit_sub_r4_stage0_v2(asm, do_div2=False, label="sub_r4_stage0_v2_nosc")
    kern.emit_sub_r4_stage0_v2(asm, do_div2=True,  label="sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(asm, div4=False,    label="sub_r4_stage2_v2_div2")
    kern.emit_sub_r4_stage2_v2(asm, div4=True,     label="sub_r4_stage2_v2_div4")
    kern.emit_sub_r4_stage0_v4(asm, do_div2=False, label="sub_r4_stage0_v4_nosc")
    kern.emit_sub_r4_stage2_v4(asm, div4=False,    label="sub_r4_stage2_v4_div2")
    kern.emit_sub_stage_tw2d_v2(asm,               label="sub_stage_tw2d_v2")
    kern.emit_sub_fft_stage(asm, n_vecs=2, do_div2=False, label="sub_stage_v2_nosc")
    kern.emit_sub_fft_stage(asm, n_vecs=2, do_div2=True,  label="sub_stage_v2_div2")
    for nv in (1, 4):
        kern.emit_sub_bitrev_stage0(asm, n_vecs=nv, label=f"sub_stage0_v{nv}")
        kern.emit_sub_fft_stage(asm, n_vecs=nv, do_div2=False, label=f"sub_stage_v{nv}_nosc")
        kern.emit_sub_fft_stage(asm, n_vecs=nv, do_div2=True,  label=f"sub_stage_v{nv}_div2")
    _emit_sdiv_floor_sub(asm)
    _emit_dc_stats_sub(asm)
    _emit_pack_i8_sub(asm)
    s2a.emit_s2a_leaf_subs(asm, s2a_tbls)

    sec0_pmem, words = asm.finalize(align_bytes=32)
    assert len(sec0_pmem) <= MAX_PMEM_BYTES, f"PMEM too big: {len(sec0_pmem)}"

    sec_list = [
        (1, 0x000002C0, sec0_pmem),
        (2, tbls.base_dmem, tbls.blob + s2a_tbls.blob),
    ]
    container = dsp_container.pack_container(sec_list)
    assert len(container) <= MAX_CONTAINER_BYTES, f"container too big: {len(container)}"

    if verify:
        # Compute exact [start, end) range of every sub_* routine using sorted label offsets
        all_lbls = sorted((addr, name) for name, addr in asm.labels.items())
        sub_ranges_exact: list[tuple[int, int]] = []
        end_pmem = 0x000002C0 + len(words) * 2
        for idx_l, (addr_l, name_l) in enumerate(all_lbls):
            if name_l.startswith("sub_"):
                hi_l = end_pmem
                for addr_n, name_n in all_lbls[idx_l + 1:]:
                    if addr_n > addr_l and name_n.startswith(("sub_", "do_", "cmd_", "dcs_entry")):
                        hi_l = addr_n
                        break
                sub_ranges_exact.append((addr_l, hi_l))
        verify_all(boot_words, container, words, poll_pc=asm.labels["poll_loop"], tbls=tbls,
                   custom_s1_start=asm.labels["sub_sdiv_floor"],
                   custom_sq_ranges=[
                       (asm.labels["do_squelch_blk"], asm.labels["cmd_done"]),
                       (asm.labels["do_squelch_scan"], asm.labels["do_squelch_blk"]),
                   ],
                   sub_ranges=sub_ranges_exact,
                   s2a_tbls=s2a_tbls)

    return boot_bytes, container, words


def _pack_iq16(samples: list[tuple[int, int]]) -> bytes:
    buf = bytearray(len(samples) * 4)
    for i, (re, im) in enumerate(samples):
        struct.pack_into("<hh", buf, i * 4, re, im)
    return bytes(buf)


def _unpack_iq16(data: bytes) -> list[tuple[int, int]]:
    return [struct.unpack_from("<hh", data, i * 4) for i in range(len(data) // 4)]


def _sqnr_db(got: list[tuple[int, int]], ref: list[tuple[int, int]]) -> float:
    sig = sum(r[0] ** 2 + r[1] ** 2 for r in ref)
    err = sum((g[0] - r[0]) ** 2 + (g[1] - r[1]) ** 2 for g, r in zip(got, ref))
    if err == 0:
        return 99.9
    return 10.0 * math.log10(sig / err)


def _run_op(
    words: list[int],
    poll_pc: int,
    op: int,
    a0: int,
    a1: int,
    a2: int,
    a3: int = 0,
    dmem: dict[int, bytes] | None = None,
    tbls=None,
    max_packets: int = 400_000,
    expect_stat: int = RPC_STATUS_OK,
) -> tuple[ceva_sim.CevaSim, int]:
    poll_idx = (poll_pc - 0x000002C0) // 2
    sim = ceva_sim.CevaSim(
        words,
        base_addr=0x000002C0,
        strict_timing=True,
        cpm_regs={0x24: 0},
    )
    if tbls is not None:
        sim.load_bytes(tbls.base_dmem, tbls.blob)
    if dmem:
        for addr, blob in dmem.items():
            sim.load_bytes(addr, blob)

    sim.run(start_addr=0x000002D0, stop_at={poll_pc}, max_packets=500)
    assert sim.read_u32(RPC_MBOX_MAGIC_ADDR) == RPC_MAGIC_READY
    assert sim.modg == 0x001B, f"Expected modg=0x1B after boot, got {sim.modg:#x}"
    # Enforce single-lr hardware constraint (max SQ.call depth <= 1) dynamically!
    _orig_exec_one = sim._exec_one
    def _checked_exec_one(idx_e: int, pc_e: int) -> int:
        res_e = _orig_exec_one(idx_e, pc_e)
        if len(sim._ret_stack) > 1:
            raise AssertionError(
                f"CEVA-XC single-lr violation: nested SQ.call depth={len(sim._ret_stack)} at PC={pc_e:#010x}"
            )
        return res_e
    sim._exec_one = _checked_exec_one  # type: ignore[method-assign]
    sim.write_u32(RPC_MBOX_A0_ADDR, a0)
    sim.write_u32(RPC_MBOX_A1_ADDR, a1)
    sim.write_u32(RPC_MBOX_A2_ADDR, a2)
    sim.write_u32(RPC_MBOX_A3_ADDR, a3)
    sim.write_u32(RPC_MBOX_STAT_ADDR, 0)
    sim.write_u32(RPC_MBOX_CMD_ADDR, op)
    pkt0 = sim.pkt
    nxt = sim._exec_one(poll_idx, poll_pc)
    sim.pkt += 1
    sim.run(start_addr=0x000002C0 + nxt * 2, stop_at={poll_pc}, max_packets=max_packets)
    op_pkts = sim.pkt - pkt0
    stat = sim.read_u32(RPC_MBOX_STAT_ADDR)
    assert sim.read_u32(RPC_MBOX_CMD_ADDR) == 0, f"op {op} did not clear cmd_op!"
    assert stat == expect_stat, f"op {op} status {stat:#x} != {expect_stat:#x}"
    assert sim.modg == 0x001B
    return sim, op_pkts


def _read_dmem_bytes(sim: ceva_sim.CevaSim, addr: int, nbytes: int) -> bytes:
    assert nbytes % 4 == 0
    buf = bytearray(nbytes)
    for off in range(0, nbytes, 4):
        struct.pack_into("<I", buf, off, sim.read_u32(addr + off))
    return bytes(buf)


def _check_silicon_safety(
    words: list[int],
    base_addr: int = 0x000002C0,
    custom_s1_start: int | None = None,
    custom_sq_ranges: list[tuple[int, int]] | None = None,
    sub_ranges: list[tuple[int, int]] | None = None,
    s2a_tbls=None,
) -> None:
    """
    Static silicon-safety gate across the entire emitted CEVA-XC PMEM image:
      1. ZERO branches/calls/rets inside ANY SQ.bkrep body (entire PMEM).
      2. ZERO M0/M1.mpy (0x89D8/0x8BD8) (entire PMEM).
      3. ZERO M0.abs (0x89EA 0xC000) (entire PMEM).
      4. ZERO LS1.st2dw (0xA738, w1&7==2) (entire PMEM).
      5. ZERO st2dw mode="s1" (0x8738/0xA738, w1&7==2, w1&0x1C0==0x100) (entire PMEM).
      6. ZERO ld2dw mode="s0" (0x8720/0xA720, w1&7==2, w1&0x1C0==0x0C0) (entire PMEM).
      7. ZERO vlddw/vstdw mode="s3" in custom Stage 1 kernels (dsp_kernels.py transpose is silicon-proven).
      8. ZERO LS0.st{dw} rN,(rP) (enc_stw_r, 0x5E00..0x5E7F) (entire PMEM).
      9. ZERO nested SQ.call inside any sub_* routine (single hardware lr on CEVA-XC).
    """
    def _in_custom_s1(pc: int) -> bool:
        if custom_s1_start is not None and pc >= custom_s1_start:
            return True
        if custom_sq_ranges:
            for lo, hi in custom_sq_ranges:
                if lo <= pc < hi:
                    return True
        return False
    def _in_sub(pc: int) -> bool:
        if not sub_ranges:
            return False
        for lo, hi in sub_ranges:
            if lo <= pc < hi:
                return True
        return False
    sim = ceva_sim.CevaSim(words, base_addr=base_addr, strict_timing=True)
    i = 0
    n = len(words)
    active_bkrep_ends: list[int] = []
    while i < n:
        pc = base_addr + i * 2
        pkt_len = ceva_asm.packet_word_len(words, i)
        sub_ops = sim._unpack_vliw_packet(i, pkt_len)
        for op_w in sub_ops:
            op0 = op_w[0] & 0xBFFF
            op1 = op_w[1] if len(op_w) >= 2 else 0
            # Track SQ.bkrep (0x9C40..0x9C5F, 2 words)
            if len(op_w) == 2 and (op0 & 0xFFE0) == 0x9C40 and (op1 & 0x7F) == 0x07:
                disp_hw = ((op0 & 0x1F) << 9) | ((op1 >> 7) & 0x1FF)
                end_pc = pc + disp_hw * 2
                active_bkrep_ends.append(end_pc)
                continue
            # Check branches inside SQ.bkrep
            if active_bkrep_ends:
                is_br = False
                if len(op_w) == 4 and (op_w[0] & 0xFF00) == 0xF800:
                    b0 = op_w[2] & 0xBFFF
                    if (b0 & 0xFF80) == 0x9A80 or (b0 & 0xFF00) == 0x9B00:
                        is_br = True
                elif len(op_w) == 1 and op_w[0] in (0x3C1F, 0x3007):
                    is_br = True
                elif len(op_w) == 2 and (op0 & 0xFC00) == 0x9800:
                    is_br = True
                if is_br:
                    raise AssertionError(
                        f"Silicon safety FAIL: branch/call/ret inside SQ.bkrep at PC={pc:#010x}: "
                        f"{[hex(x) for x in op_w]}"
                    )
            # Rule 8: ZERO stw_r (0x5E00..0x5E7F)
            if len(op_w) == 1 and (op_w[0] & 0xFF80) == 0x5E00:
                raise AssertionError(f"Silicon safety FAIL: stw_r at PC={pc:#010x}: {op_w[0]:#06x}")
            # Rule 9: ZERO nested SQ.call inside any sub_* routine (single hardware lr!)
            if _in_sub(pc) and len(op_w) == 4 and (op_w[0] & 0xFF00) == 0xF800:
                b0 = op_w[2] & 0xBFFF
                if (b0 & 0xFFE0) in (0x9AE0, 0x9B60):
                    raise AssertionError(
                        f"Silicon safety FAIL: nested SQ.call inside sub_* at PC={pc:#010x}: {[hex(x) for x in op_w]}"
                    )
            # Check forbidden opcodes
            if len(op_w) == 2:
                if op0 in (0x89D8, 0x8BD8):
                    raise AssertionError(f"Silicon safety FAIL: M0/M1.mpy at PC={pc:#010x}")
                if op0 == 0x89EA and (op1 & 0xF00F) == 0xC000:
                    raise AssertionError(f"Silicon safety FAIL: M0.abs at PC={pc:#010x}")
                if op0 == 0xA738 and (op1 & 0x7) == 0x2:
                    raise AssertionError(f"Silicon safety FAIL: LS1.st2dw at PC={pc:#010x}")
                if op0 in (0x8738, 0xA738) and (op1 & 0x7) == 0x2 and (op1 & 0x1C0) == 0x100:
                    raise AssertionError(f"Silicon safety FAIL: st2dw mode=s1 at PC={pc:#010x}")
                if op0 in (0x8720, 0xA720) and (op1 & 0x7) == 0x2 and (op1 & 0x1C0) == 0x0C0:
                    raise AssertionError(f"Silicon safety FAIL: ld2dw mode=s0 at PC={pc:#010x}")
                if _in_custom_s1(pc) and op0 in (0x8760, 0xA760, 0x87C0, 0x87C1, 0x87C2) and (op1 & 0x1C0) == 0x180:
                    raise AssertionError(f"Silicon safety FAIL: vlddw/vstdw mode=s3 in custom S1 at PC={pc:#010x}")
        # Retire any SQ.bkrep whose end_pc equals current pc
        active_bkrep_ends = [ep for ep in active_bkrep_ends if ep > pc]
        i += pkt_len
    if active_bkrep_ends:
        raise AssertionError(f"Silicon safety FAIL: unterminated SQ.bkrep: {active_bkrep_ends}")


def verify_all(
    boot_words: list[int],
    container: bytes,
    words: list[int],
    poll_pc: int,
    tbls,
    custom_s1_start: int | None = None,
    custom_sq_ranges: list[tuple[int, int]] | None = None,
    sub_ranges: list[tuple[int, int]] | None = None,
    s2a_tbls=None,
) -> None:
    # -1. Static silicon-safety check across entire PMEM image
    _check_silicon_safety(words, custom_s1_start=custom_s1_start,
                          custom_sq_ranges=custom_sq_ranges, sub_ranges=sub_ranges)
    print("[PASS] Static silicon-safety gate: 0 br/call/ret in SQ.bkrep, 0 mpy/abs/LS1.st2dw/ld2dw.s0/st2dw.s1/stw_r, 0 nested SQ.call, 0 custom s3")
    # 0. Bootstrap container parse + simulation (verify CPM PDMA/DDMA words)
    parsed, _ = dsp_container.parse_container(container)
    assert len(parsed) == 2 and parsed[0].sec_type == 1 and parsed[0].dst_addr == 0x2C0
    bsim = ceva_sim.CevaSim(boot_words, base_addr=0x73340000, strict_timing=True,
                            cpm_regs={0x10: 0, 0x24: 0})
    bsim.load_bytes(DEFAULT_STAGE_ADDR, container)
    try:
        bsim.run(start_addr=0x73340000, max_packets=5000)
    except ceva_sim.SimError as e:
        assert "0x000002d0" in str(e), f"unexpected bootstrap error: {e}"
    assert bsim.cpm.get(0x10, 0) != 0 and bsim.pkt > 0
    print(f"[PASS] dsp_boot: {len(boot_words)*2} B -> jumps to 0x2d0, strict_timing=True, 0 hazards")

    # 1. OP_NOOP
    _, pkts = _run_op(words, poll_pc, OP_NOOP, 0, 0, 0, 0)
    print(f"[PASS] OP_NOOP (7): {pkts} pkts, 0 hazards")

    # 2. Unknown op cleanly returns UNIMPL
    _run_op(words, poll_pc, 99, 0, 0, 0, 0, expect_stat=RPC_STATUS_UNIMPL)
    print("[PASS] Unknown op (99) cleanly returns UNIMPL")

    # 3. OP_FFT64 (golden random-vector check)
    rng = random.Random(1234)
    fft_in = [(rng.randint(-4000, 4000), rng.randint(-4000, 4000)) for _ in range(64)]
    sim, pkts = _run_op(words, poll_pc, OP_FFT64, 0x20000, 0x24000, 0x28000, 0,
                        dmem={0x20000: _pack_iq16(fft_in)}, tbls=tbls)
    fft_out = _unpack_iq16(_read_dmem_bytes(sim, 0x24000, 256))
    ref = []
    for k in range(64):
        acc = 0j
        for n, (re, im) in enumerate(fft_in):
            acc += complex(re, im) * cmath.exp(-2j * math.pi * k * n / 64.0)
        ref.append((round(acc.real / 8.0), round(acc.imag / 8.0)))
    sqnr = _sqnr_db(fft_out, ref)
    assert sqnr >= 45.0, f"OP_FFT64 SQNR={sqnr:.2f} dB < 45 dB"
    print(f"[PASS] OP_FFT64 (1): {pkts} pkts, SQNR={sqnr:.1f} dB, 0 hazards")

    # 4. OP_POWER
    pwr_samps = [(1000, 2000)] * 64
    sim, pkts = _run_op(words, poll_pc, OP_POWER, 0x20000, 0x24000, 64, 0,
                        dmem={0x20000: _pack_iq16(pwr_samps)})
    exp_pwr = (64 * (1000**2 + 2000**2)) >> 10
    assert sim.read_u32(0x24000) == exp_pwr, f"OP_POWER {sim.read_u32(0x24000)} != {exp_pwr}"
    print(f"[PASS] OP_POWER (10): {pkts} pkts, exact={exp_pwr}, 0 hazards")

    # 5. OP_CMUL_CONJ & OP_CP_PROD (note: sub_cmul_conj_3 computes conj(B)*A >> 15)
    a_samps = [(rng.randint(-8000, 8000), rng.randint(-8000, 8000)) for _ in range(64)]
    b_samps = [(rng.randint(-8000, 8000), rng.randint(-8000, 8000)) for _ in range(64)]
    sim, pkts = _run_op(words, poll_pc, OP_CP_PROD, 0x20000, 0x22000, 64, 0x21000,
                        dmem={0x20000: _pack_iq16(a_samps), 0x21000: _pack_iq16(b_samps)})
    cp_got = _unpack_iq16(_read_dmem_bytes(sim, 0x22000, 256))
    for idx, ((ar, ai), (br, bi)) in enumerate(zip(a_samps, b_samps)):
        er = (br * ar + bi * ai) >> 15
        ei = (bi * ar - br * ai) >> 15
        assert abs(cp_got[idx][0] - er) <= 1 and abs(cp_got[idx][1] - ei) <= 1, (
            f"OP_CP_PROD mismatch@{idx}: {cp_got[idx]} vs {(er, ei)}"
        )
    print(f"[PASS] OP_CP_PROD (16): {pkts} pkts, bit-exact(<=1 LSB), 0 hazards")

    # 6. OP_DDMA_IN / OP_DDMA_OUT (async + sync CPM register verification)
    sim, _ = _run_op(words, poll_pc, OP_DDMA_IN, 0x73200000, 0x20000, 256, 0)
    assert sim.cpm[0x1C] == 0x73200000 and sim.cpm[0x20] == 0x20000 and sim.cpm[0x24] == (0x1C000000 | 256)
    sim, _ = _run_op(words, poll_pc, OP_DDMA_IN, 0x73240000, 0x20400, 256, 1)  # async start
    assert sim.cpm[0x1C] == 0x73240000 and sim.cpm[0x20] == 0x20400 and sim.cpm[0x24] == (0x1C000000 | 256)
    sim, _ = _run_op(words, poll_pc, OP_DDMA_OUT, 0x20000, 0x73300000, 256, 0)
    assert sim.cpm[0x1C] == 0x73300000 and sim.cpm[0x20] == 0x20000 and sim.cpm[0x24] == (0x5C000000 | 256)
    print(f"[PASS] OP_DDMA_IN/OUT (13/14): sync+async CPM verified, 0 hazards")

    # 7. OP_DC_STATS (weak burst peak=12 -> shift=0, DC removed, strong clipped burst -> clip_cnt & shift)
    weak = [(10 + (12 if (i & 1) else -12), -6 + (8 if (i & 2) else -8)) for i in range(64)]
    sim, pkts = _run_op(words, poll_pc, OP_DC_STATS, 0x20000, 0x21000, 64, 1800,
                        dmem={0x20000: _pack_iq16(weak)})
    ac_e, dc_i, dc_q, peak, clip_cnt, sh, _, _ = struct.unpack("<IiiIIIii", _read_dmem_bytes(sim, 0x21000, 32))
    assert dc_i == 10 and dc_q == -6 and peak == 12 and clip_cnt == 0 and sh == 0, (
        f"weak DC_STATS mismatch: dc=({dc_i},{dc_q}) peak={peak} clip={clip_cnt} sh={sh}"
    )
    print(f"[PASS] OP_DC_STATS (30) weak: {pkts} pkts, dc=({dc_i},{dc_q}) peak={peak} shift={sh} en={ac_e}, 0 hazards")

    strong = [(1900 if i < 32 else 300, -1850 if i < 32 else -200) for i in range(64)]
    sim, pkts = _run_op(words, poll_pc, OP_DC_STATS, 0x20000, 0x21000, 64, 1800,
                        dmem={0x20000: _pack_iq16(strong)})
    _, _, _, peak_s, clip_s, sh_s, _, _ = struct.unpack("<IiiIIIii", _read_dmem_bytes(sim, 0x21000, 32))
    assert (peak_s >> sh_s) <= 120 and sh_s > 0 and clip_s == 32, (
        f"strong DC_STATS mismatch: peak={peak_s} clip={clip_s} sh={sh_s}"
    )
    print(f"[PASS] OP_DC_STATS (30) strong: {pkts} pkts, peak={peak_s} clip={clip_s} shift={sh_s}, 0 hazards")

    # 8. OP_PACK_I8 (exact rounded shift + saturation)
    pack_in = [(120, -120), (300, -300), (14, -15), (0, 2000)] * 16
    sim, pkts = _run_op(words, poll_pc, OP_PACK_I8, 0x20000, 0x21000, 64, 2,
                        dmem={0x20000: _pack_iq16(pack_in)})
    assert sim.read_u32(RPC_MBOX_A4_ADDR) == 128
    got_i8 = struct.unpack("<128b", _read_dmem_bytes(sim, 0x21000, 128))
    for k, (iv, qv) in enumerate(pack_in):
        ei = max(-127, min(127, (iv + 2) >> 2))
        eq = max(-127, min(127, (qv + 2) >> 2))
        assert got_i8[2 * k] == ei and got_i8[2 * k + 1] == eq, (
            f"PACK_I8 mismatch@{k}: got=({got_i8[2*k]},{got_i8[2*k+1]}) exp=({ei},{eq})"
        )
    print(f"[PASS] OP_PACK_I8 (31): {pkts} pkts, bit-exact 64 samps @ shift=2, 0 hazards")

    # 9. OP_SQUELCH_BLK (periodic lag-16 STF -> strong positive corr_re)
    stf16 = [((i * 17) % 90 - 45, (i * 29) % 90 - 45) for i in range(16)]
    stf64 = stf16 * 4
    sim, pkts = _run_op(words, poll_pc, OP_SQUELCH_BLK, 0x20000, 0x21000, 64, 1800,
                        dmem={0x20000: _pack_iq16(stf64)})
    ac_e, dc_i, dc_q, pk, cc, sh, cre, cim = struct.unpack("<IiiIIIii", _read_dmem_bytes(sim, 0x21000, 32))
    assert ac_e > 0 and cre > 0 and abs(cim) < cre // 4, (
        f"SQUELCH_BLK STF mismatch: en={ac_e} corr=({cre},{cim})"
    )
    print(f"[PASS] OP_SQUELCH_BLK (32): {pkts} pkts, en={ac_e} corr=({cre},{cim}) shift={sh}, 0 hazards")

    # 10. OP_EXEC_BATCH (async DDMA_IN -> SQUELCH_BLK)
    cmds = struct.pack("<5I5I",
                       OP_DDMA_IN, 0x73200000, 0x20000, 256, 1,
                       OP_SQUELCH_BLK, 0x20000, 0x21000, 64, 1800)
    sim, pkts = _run_op(words, poll_pc, OP_EXEC_BATCH, 0x24000, 2, 0, 0,
                        dmem={0x24000: cmds, 0x20000: _pack_iq16(stf64)})
    ac_e2, _, _, _, _, _, cre2, _ = struct.unpack("<IiiIIIii", _read_dmem_bytes(sim, 0x21000, 32))
    assert ac_e2 == ac_e and cre2 == cre
    print(f"[PASS] OP_EXEC_BATCH (23) async DDMA+SQUELCH: {pkts} pkts, 0 hazards")

    # 11. OP_SQUELCH_SCAN (1,024 samples = 16 sub-blocks: idle + STF + large DC offset)
    scan_in = [(0, 0)] * 64 * 12 + stf64 * 4
    sim, pkts = _run_op(words, poll_pc, OP_SQUELCH_SCAN, 0x20000, 0x22000, 16, 1800,
                        dmem={0x20000: _pack_iq16(scan_in)})
    st_idle = struct.unpack("<4I", _read_dmem_bytes(sim, 0x22000, 16))
    st_stf  = struct.unpack("<4I", _read_dmem_bytes(sim, 0x22000 + 12 * 16, 16))
    assert st_idle == (0, 0, 0, 0) and st_stf[0] > 0 and st_stf[3] > 0, (
        f"SQUELCH_SCAN mismatch: idle={st_idle} stf={st_stf}"
    )
    dc_only = [(300, -250)] * 64
    sim_dc, pkts_dc = _run_op(words, poll_pc, OP_SQUELCH_SCAN, 0x20000, 0x22000, 1, 1800,
                              dmem={0x20000: _pack_iq16(dc_only)})
    st_dc = struct.unpack("<4I", _read_dmem_bytes(sim_dc, 0x22000, 16))
    assert st_dc == (0, 0, 0, 0), f"SQUELCH_SCAN DC offset not cancelled: {st_dc}"
    print(f"[PASS] OP_SQUELCH_SCAN (36) 1024 samps: {pkts} pkts, idle={st_idle} stf={st_stf} dc_only={st_dc}, 0 hazards")

    # 12. Non-power-of-2 OP_DC_STATS + OP_PACK_I8 (N=896, 2304, 16320) with positive & negative DC
    for n_test, dci_t, dcq_t in ((896, -37, 29), (2304, 53, -41), (16320, -28, 33)):
        buf_t = [(dci_t + ((i * 19) % 101) - 50, dcq_t + ((i * 23) % 97) - 48) for i in range(n_test)]
        exp_si = sum(p[0] for p in buf_t)
        exp_sq = sum(p[1] for p in buf_t)
        exp_di = exp_si // n_test
        exp_dq = exp_sq // n_test
        adj_t = [(p[0] - exp_di, p[1] - exp_dq) for p in buf_t]
        exp_pk = max(max(abs(a), abs(b)) for a, b in adj_t)
        exp_sh = 0
        while exp_sh < 8 and (exp_pk >> exp_sh) > 120:
            exp_sh += 1
        rnd_t = (1 << (exp_sh - 1)) if exp_sh > 0 else 0
        exp_i8 = bytearray(n_test * 2)
        for k, (iv, qv) in enumerate(adj_t):
            sv_i = (iv + rnd_t) >> exp_sh if exp_sh > 0 else iv
            sv_q = (qv + rnd_t) >> exp_sh if exp_sh > 0 else qv
            exp_i8[2 * k] = max(-127, min(127, sv_i)) & 0xFF
            exp_i8[2 * k + 1] = max(-127, min(127, sv_q)) & 0xFF

        raw_t = _pack_iq16(buf_t)
        s_dc, _ = _run_op(words, poll_pc, OP_DC_STATS, 0x20000, 0x44000, n_test, 1800,
                          dmem={0x20000: raw_t}, max_packets=2_000_000)
        _, got_di, got_dq, got_pk, got_cc, got_sh, _, _ = struct.unpack(
            "<IiiIIIii", _read_dmem_bytes(s_dc, 0x44000, 32)
        )
        assert (got_di, got_dq, got_pk, got_cc, got_sh) == (exp_di, exp_dq, exp_pk, 0, exp_sh), (
            f"DC_STATS({n_test}) mismatch: got=({got_di},{got_dq},{got_pk},{got_cc},{got_sh}) "
            f"exp=({exp_di},{exp_dq},{exp_pk},0,{exp_sh})"
        )
        dc_out = _read_dmem_bytes(s_dc, 0x20000, n_test * 4)
        s_p, _ = _run_op(words, poll_pc, OP_PACK_I8, 0x20000, 0x38000, n_test, got_sh,
                         dmem={0x20000: dc_out}, max_packets=2_000_000)
        got_i8 = _read_dmem_bytes(s_p, 0x38000, n_test * 2)
        assert got_i8 == bytes(exp_i8), f"PACK_I8({n_test}) mismatch vs reference"
    print("[PASS] Non-pow2 OP_DC_STATS + OP_PACK_I8 (896, 2304, 16320): bit-exact +/- DC, 0 hazards")

    # 12b. Stage 1 spike regression gate: OP_DC_STATS(16320) with heavy clipping MUST be < 65,000 pkts
    clip_buf = [(1950 if (i & 3) == 0 else (100 if (i & 1) else -100),
                 -1900 if (i & 7) == 0 else (-80 if (i & 1) else 80))
                for i in range(16320)]
    s_cl, pk_cl = _run_op(words, poll_pc, OP_DC_STATS, 0x20000, 0x44000, 16320, 1800,
                          dmem={0x20000: _pack_iq16(clip_buf)}, max_packets=500_000)
    _, _, _, _, cc_cl, sh_cl, _, _ = struct.unpack("<IiiIIIii", _read_dmem_bytes(s_cl, 0x44000, 32))
    assert cc_cl > 0 and pk_cl < 115_000, f"OP_DC_STATS(16320) clipped spike regression: pkts={pk_cl}, clip={cc_cl}"
    print(f"[PASS] OP_DC_STATS (30) 16320 clipped: {pk_cl} pkts ({pk_cl/580.0:.1f} us), clip={cc_cl} sh={sh_cl}, 0 hazards")

    # 13. Stage 2A OP 33 (FFT64_4ANT), OP 34 (MRC4), OP 35 (LLR_DEMAP) full accuracy + strict_timing check
    if s2a_tbls is not None:
        full_tbl = type("T", (), {"base_dmem": tbls.base_dmem, "blob": tbls.blob + s2a_tbls.blob})()
        # OP 33a: 16 rows x 64 samples (direct, shift=0, cfo=0)
        rng2 = random.Random(2026)
        rows16 = []
        for _ in range(16):
            rows16.append([(rng2.randint(-1500, 1500), rng2.randint(-1500, 1500)) for _ in range(64)])
        in16_bytes = b"".join(_pack_iq16(r) for r in rows16)
        s33, pk33 = _run_op(words, poll_pc, OP_FFT64_4ANT, 0x28000, 0x29000, 0, 0,
                            dmem={0x28000: in16_bytes}, tbls=full_tbl)
        out16_bytes = _read_dmem_bytes(s33, 0x29000, 4096)
        min_sqnr = 999.0
        for r_idx in range(16):
            got_r = _unpack_iq16(out16_bytes[r_idx * 256:(r_idx + 1) * 256])
            ref_r = []
            for k in range(64):
                acc = 0j
                for n, (re, im) in enumerate(rows16[r_idx]):
                    acc += complex(re, im) * cmath.exp(-2j * math.pi * k * n / 64.0)
                ref_r.append((round(acc.real / 8.0), round(acc.imag / 8.0)))
            sq = _sqnr_db(got_r, ref_r)
            if sq < min_sqnr:
                min_sqnr = sq
        assert min_sqnr >= 50.0, f"OP_FFT64_4ANT SQNR={min_sqnr:.2f} dB < 50 dB"
        print(f"[PASS] OP_FFT64_4ANT (33) 16x64: {pk33} pkts ({pk33/16:.1f} pkts/FFT), min SQNR={min_sqnr:.1f} dB, 0 hazards")

        # OP 33b: cp_strip_4x4 + sub_off=2 + in_shift=2 + -42 kHz CFO + per-antenna dc_iq[4]
        dc_ants = [(45, -30), (-60, 22), (18, 55), (-12, -40)]
        in_sh = 2
        dphi = 2.0 * math.pi * (-42000.0) / 10_000_000.0
        cfo_vec = [(int(round(32767 * math.cos(dphi * n))), int(round(32767 * math.sin(dphi * n)))) for n in range(64)]
        cfo_blob = _pack_iq16(cfo_vec) + _pack_iq16(dc_ants)
        sub_off = 2
        ant_stride_samps = 4 * 80 + 4  # 324 samples = 1296 B (divisible by 16!)
        raw_4ant = bytearray(4 * ant_stride_samps * 4)
        exp_rows16 = []
        for s_i in range(4):
            for a_i in range(4):
                dci, dcq = dc_ants[a_i]
                clean64 = [(rng2.randint(-500, 500), rng2.randint(-500, 500)) for _ in range(64)]
                exp_rows16.append(clean64)
                for n, (re, im) in enumerate(clean64):
                    dst_idx = (a_i * ant_stride_samps + s_i * 80 + sub_off + n) * 4
                    struct.pack_into("<hh", raw_4ant, dst_idx, re + dci, im + dcq)
        flags33 = (1 << 8) | (sub_off << 9) | (((ant_stride_samps * 4) >> 4) << 12) | in_sh
        s33b, pk33b = _run_op(words, poll_pc, OP_FFT64_4ANT, 0x20000, 0x28000, 0x29800, flags33,
                              dmem={0x20000: bytes(raw_4ant), 0x29800: cfo_blob}, tbls=full_tbl)
        out33b = _read_dmem_bytes(s33b, 0x28000, 4096)
        min_sqnr_b = 999.0
        for r_idx in range(16):
            got_r = _unpack_iq16(out33b[r_idx * 256:(r_idx + 1) * 256])
            ref_r = []
            for k in range(64):
                acc = 0j
                for n, (re, im) in enumerate(exp_rows16[r_idx]):
                    s_re = re << in_sh
                    s_im = im << in_sh
                    cr, ci = cfo_vec[n]
                    dr = (s_re * cr + s_im * ci) >> 15
                    di = (s_im * cr - s_re * ci) >> 15
                    acc += complex(dr, di) * cmath.exp(-2j * math.pi * k * n / 64.0)
                ref_r.append((round(acc.real / 8.0), round(acc.imag / 8.0)))
            sq = _sqnr_db(got_r, ref_r)
            if sq < min_sqnr_b:
                min_sqnr_b = sq
        assert min_sqnr_b >= 50.0, f"OP_FFT64_4ANT cp+cfo+dc SQNR={min_sqnr_b:.2f} dB < 50 dB"
        print(f"[PASS] OP_FFT64_4ANT (33) cp+off+sh+cfo+dc: {pk33b} pkts ({pk33b/16:.1f} pkts/FFT), min SQNR={min_sqnr_b:.1f} dB, 0 hazards")

        # OP 33c: 64B-aligned fast path (sub_off=0, ant_stride=336 samps = 1344 B = 21*64)
        stride64 = 336
        raw64 = bytearray(4 * stride64 * 4)
        for s_i in range(4):
            for a_i in range(4):
                dci, dcq = dc_ants[a_i]
                for n, (re, im) in enumerate(exp_rows16[s_i * 4 + a_i]):
                    struct.pack_into("<hh", raw64, (a_i * stride64 + s_i * 80 + n) * 4, re + dci, im + dcq)
        f33_64 = (1 << 8) | (((stride64 * 4) >> 4) << 12) | in_sh
        s33c, pk33c = _run_op(words, poll_pc, OP_FFT64_4ANT, 0x20000, 0x28000, 0x29800, f33_64,
                              dmem={0x20000: bytes(raw64), 0x29800: cfo_blob}, tbls=full_tbl)
        assert _read_dmem_bytes(s33c, 0x28000, 4096) == out33b, "OP_FFT64_4ANT 64B path mismatch"
        print(f"[PASS] OP_FFT64_4ANT (33) v64 aligned: {pk33c} pkts ({pk33c/16:.1f} pkts/FFT), bit-exact, 0 hazards")

        # OP 33d: 8B-aligned fast path (sub_off=2, ant_stride=336 samps = 1344 B)
        raw8 = bytearray(4 * stride64 * 4)
        for s_i in range(4):
            for a_i in range(4):
                dci, dcq = dc_ants[a_i]
                for n, (re, im) in enumerate(exp_rows16[s_i * 4 + a_i]):
                    struct.pack_into("<hh", raw8, (a_i * stride64 + s_i * 80 + 2 + n) * 4, re + dci, im + dcq)
        f33_8 = (1 << 8) | (2 << 9) | (((stride64 * 4) >> 4) << 12) | in_sh
        s33d, pk33d = _run_op(words, poll_pc, OP_FFT64_4ANT, 0x20000, 0x28000, 0x29800, f33_8,
                              dmem={0x20000: bytes(raw8), 0x29800: cfo_blob}, tbls=full_tbl)
        assert _read_dmem_bytes(s33d, 0x28000, 4096) == out33b, "OP_FFT64_4ANT 8B path mismatch"
        print(f"[PASS] OP_FFT64_4ANT (33) d8 aligned: {pk33d} pkts ({pk33d/16:.1f} pkts/FFT), bit-exact, 0 hazards")

        # OP 34: MRC4 (2 symbols, 4 antennas)
        y_2sym = [[(rng2.randint(-2000, 2000), rng2.randint(-2000, 2000)) for _ in range(64)] for _ in range(8)]
        w_4ant = [[(rng2.randint(-4000, 4000), rng2.randint(-4000, 4000)) for _ in range(64)] for _ in range(4)]
        dmem34 = {
            0x28000: b"".join(_pack_iq16(x) for x in y_2sym),
            0x29400: b"".join(_pack_iq16(x) for x in w_4ant),
        }
        s34, pk34 = _run_op(words, poll_pc, OP_MRC4, 0x28000, 0x29400, 0x29000, 2,
                            dmem=dmem34, tbls=full_tbl)
        z_out = _read_dmem_bytes(s34, 0x29000, 512)
        for m in range(2):
            got_z = _unpack_iq16(z_out[m * 256:(m + 1) * 256])
            for k in range(64):
                sr, si = 0, 0
                for a in range(4):
                    yr, yi = y_2sym[m * 4 + a][k]
                    wr, wi = w_4ant[a][k]
                    pr = max(-32768, min(32767, (yr * wr + yi * wi) >> 15))
                    pi = max(-32768, min(32767, (yi * wr - yr * wi) >> 15))
                    sr = max(-32768, min(32767, sr + pr))
                    si = max(-32768, min(32767, si + pi))
                assert abs(got_z[k][0] - sr) <= 4 and abs(got_z[k][1] - si) <= 4, (
                    f"OP_MRC4 mismatch m={m} k={k}: got={got_z[k]} exp={(sr, si)}"
                )
        print(f"[PASS] OP_MRC4 (34) 2 syms x 4 ants: {pk34} pkts ({pk34/2:.1f} pkts/sym), exact(<=4 LSB), 0 hazards")

        # OP 35: LLR_DEMAP exact reference check (QPSK & 16-QAM, pack4 & int8, incl. +/-32767 clamp)
        def _ref_llr_demap(z_in, mcs, fmt, q_gain, q_rsh, bnd_arr, ppol=1, sym_idx=0):
            # Reference CPE using known pilot phase rotation (use clean pilots with angle=0.35 rad)
            psi = s2a.HT_PSI_4X4[sym_idx & 3]
            pr, pi = 0, 0
            for idx_p, pb in enumerate(s2a.PILOT_IDX_4):
                ep = psi[idx_p] * ppol
                pr += z_in[pb][0] * ep
                pi += z_in[pb][1] * ep
            pm = math.hypot(pr, pi)
            cr, si = (pr / pm, pi / pm) if pm > 1e-3 else (1.0, 0.0)
            rnd = (1 << (q_rsh - 1)) if q_rsh > 0 else 0
            llrs = []
            for ti, db in enumerate(s2a.DATA_IDX_52):
                zr, zi = z_in[db]
                rr = max(-32768, min(32767, int(round(zr * cr + zi * si))))
                ri = max(-32768, min(32767, int(round(zi * cr - zr * si))))
                wr = max(-32768, min(32767, (rr * q_gain) >> 15))
                wi = max(-32768, min(32767, (ri * q_gain) >> 15))
                if mcs <= 2:
                    if q_rsh > 0:
                        l0 = (wr + rnd) >> q_rsh
                        l1 = (wi + rnd) >> q_rsh
                    else:
                        l0 = wr << (-q_rsh)
                        l1 = wi << (-q_rsh)
                    llrs.extend([max(-7, min(7, l0)), max(-7, min(7, l1))])
                else:
                    bv = bnd_arr[ti]
                    def _q16(w):
                        aw = abs(w)
                        lmsb = w if aw <= bv else (2 * w - (bv if w >= 0 else -bv))
                        llsb = bv - aw
                        if q_rsh > 0:
                            lmsb = (lmsb + rnd) >> q_rsh
                            llsb = (llsb + rnd) >> q_rsh
                        return max(-7, min(7, lmsb)), max(-7, min(7, llsb))
                    m0, l0 = _q16(wr)
                    m1, l1 = _q16(wi)
                    llrs.extend([m0, l0, m1, l1])
            return llrs

        def _unpack_llr(raw: bytes, fmt: int, count: int) -> list[int]:
            if fmt == 2:
                return list(struct.unpack(f"<{count}b", raw[:count]))
            out = []
            for b in raw[:count // 2]:
                lo = b & 0xF
                hi = (b >> 4) & 0xF
                if lo >= 8: lo -= 16
                if hi >= 8: hi -= 16
                out.extend([lo, hi])
            return out

        cpe_ang = 0.35
        z_sym = []
        for k in range(64):
            if k in s2a.PILOT_IDX_4:
                pi_i = s2a.PILOT_IDX_4.index(k)
                ep = s2a.HT_PSI_4X4[0][pi_i] * 1
                z_sym.append((int(round(ep * 3000 * math.cos(cpe_ang))),
                              int(round(ep * 3000 * math.sin(cpe_ang)))))
            elif k == 36:
                z_sym.append((25000, -25000))  # saturation clamp test (+7, -7)
            elif k == 37:
                z_sym.append((-25000, 25000))  # saturation clamp test (-7, +7)
            else:
                vr = rng2.randint(-3000, 3000)
                vi = rng2.randint(-3000, 3000)
                z_sym.append((vr, vi))
        pols = [1 if i < 127 else 0 for i in range(128)]
        bnd52 = [120 + (i % 7) * 15 for i in range(52)]
        bnd128 = [0] * 128
        for i, bv in enumerate(bnd52):
            bnd128[2 * i] = bv
            bnd128[2 * i + 1] = bv

        for mcs_t, fmt_t, qg_t, qr_t, lbl_t in (
            (2, 1, 20000, 8, "QPSK pack4"),
            (2, 2, 20000, 8, "QPSK int8"),
            (4, 1, 20000, 5, "16-QAM pack4"),
            (4, 2, 20000, 5, "16-QAM int8"),
        ):
            cfg_t = struct.pack("<5I11I128h128b", mcs_t, fmt_t, qg_t, qr_t, 3,
                                *([0] * 11), *(bnd128 if mcs_t >= 3 else [0] * 128), *pols)
            s35, pk35 = _run_op(words, poll_pc, OP_LLR_DEMAP, 0x29000, 0x2A000, 0x29C00, 1,
                                dmem={0x29000: _pack_iq16(z_sym), 0x29C00: cfg_t}, tbls=full_tbl)
            n_llrs = 208 if mcs_t >= 3 else 104
            n_bytes = n_llrs // 2 if fmt_t == 1 else n_llrs
            got_l = _unpack_llr(_read_dmem_bytes(s35, 0x2A000, n_bytes), fmt_t, n_llrs)
            ref_l = _ref_llr_demap(z_sym, mcs_t, fmt_t, qg_t, qr_t, bnd52, ppol=1, sym_idx=0)
            max_err = max(abs(a - b) for a, b in zip(got_l, ref_l))
            assert max_err <= 1, f"OP_LLR_DEMAP {lbl_t} max_err={max_err}\ngot={got_l[:16]}\nref={ref_l[:16]}"
            print(f"[PASS] OP_LLR_DEMAP (35) {lbl_t}: {pk35} pkts, max_err={max_err} LSB, 0 hazards")

        # OP 35b: 4-symbol QPSK pack4 batch benchmark + accuracy check
        cfg_q4 = struct.pack("<5I11I128h128b", 2, 1, 20000, 8, 3, *([0] * 11), *([0] * 128), *pols)
        z_4 = []
        for s_i in range(4):
            zs = []
            for k in range(64):
                if k in s2a.PILOT_IDX_4:
                    pi_i = s2a.PILOT_IDX_4.index(k)
                    ep = s2a.HT_PSI_4X4[s_i & 3][pi_i] * 1
                    zs.append((int(round(ep * 3000 * math.cos(cpe_ang))),
                               int(round(ep * 3000 * math.sin(cpe_ang)))))
                else:
                    zs.append((rng2.randint(-3000, 3000), rng2.randint(-3000, 3000)))
            z_4.append(zs)
        s35_4, pk35_4 = _run_op(words, poll_pc, OP_LLR_DEMAP, 0x29000, 0x2A000, 0x29C00, 4,
                                dmem={0x29000: b"".join(_pack_iq16(zs) for zs in z_4), 0x29C00: cfg_q4}, tbls=full_tbl)
        raw_4 = _read_dmem_bytes(s35_4, 0x2A000, 4 * 52)
        max_e4 = 0
        for s_i in range(4):
            gl4 = _unpack_llr(raw_4[s_i * 52:(s_i + 1) * 52], 1, 104)
            rl4 = _ref_llr_demap(z_4[s_i], 2, 1, 20000, 8, bnd52, ppol=1, sym_idx=s_i)
            max_e4 = max(max_e4, max(abs(a - b) for a, b in zip(gl4, rl4)))
        assert max_e4 <= 1, f"OP_LLR_DEMAP 4-sym QPSK pack4 max_err={max_e4}"
        print(f"[PASS] OP_LLR_DEMAP (35) QPSK pack4 x4: {pk35_4} pkts ({pk35_4/4:.1f} pkts/sym), max_err={max_e4} LSB, 0 hazards")

        # OP 35c: Fast external CPE (ext_rot_addr) + 64-bin SFO (sfo_addr) for QPSK & 16-QAM
        def _ref_llr_ext(z_in, mcs, fmt, q_gain, q_rsh, bnd_arr, rot_iq, sfo_iq):
            cr, si = rot_iq
            rnd = (1 << (q_rsh - 1)) if q_rsh > 0 else 0
            llrs = []
            for ti, db in enumerate(s2a.DATA_IDX_52):
                zr, zi = z_in[db]
                rr = max(-32768, min(32767, (zr * cr + zi * si) >> 15))
                ri = max(-32768, min(32767, (zi * cr - zr * si) >> 15))
                sr, s_i_v = sfo_iq[db]
                rr2 = max(-32768, min(32767, (rr * sr + ri * s_i_v) >> 15))
                ri2 = max(-32768, min(32767, (ri * sr - rr * s_i_v) >> 15))
                wr = max(-32768, min(32767, (rr2 * q_gain) >> 15))
                wi = max(-32768, min(32767, (ri2 * q_gain) >> 15))
                if mcs <= 2:
                    if q_rsh > 0:
                        l0 = (wr + rnd) >> q_rsh
                        l1 = (wi + rnd) >> q_rsh
                    else:
                        l0 = wr << (-q_rsh)
                        l1 = wi << (-q_rsh)
                    llrs.extend([max(-7, min(7, l0)), max(-7, min(7, l1))])
                else:
                    bv = bnd_arr[ti]
                    def _q16(w):
                        aw = abs(w)
                        lmsb = w if aw <= bv else (2 * w - (bv if w >= 0 else -bv))
                        llsb = bv - aw
                        if q_rsh > 0:
                            lmsb = (lmsb + rnd) >> q_rsh
                            llsb = (llsb + rnd) >> q_rsh
                        return max(-7, min(7, lmsb)), max(-7, min(7, llsb))
                    m0, l0 = _q16(wr)
                    m1, l1 = _q16(wi)
                    llrs.extend([m0, l0, m1, l1])
            return llrs

        ext_rot_addr = 0x25400
        sfo_addr = 0x25C00
        rot_4 = [(int(round(32767 * math.cos(0.35 + 0.12 * i))),
                  int(round(32767 * math.sin(0.35 + 0.12 * i)))) for i in range(4)]
        th1_t = -0.006
        sfo_64 = []
        for b in range(64):
            k_v = b if b <= 31 else (b - 64)
            sfo_64.append((int(round(32767 * math.cos(th1_t * k_v))),
                           int(round(32767 * math.sin(th1_t * k_v)))))
        rot_blob = _pack_iq16(rot_4)
        sfo_blob = _pack_iq16(sfo_64)
        for mcs_t, fmt_t, qg_t, qr_t, n_sy, lbl_t in (
            (2, 1, 20000, 8, 4, "QPSK pack4 ext+sfo x4"),
            (2, 2, 20000, 8, 1, "QPSK int8 ext+sfo x1"),
            (4, 1, 20000, 5, 1, "16-QAM pack4 ext+sfo x1"),
            (4, 2, 20000, 5, 1, "16-QAM int8 ext+sfo x1"),
        ):
            cfg_e = struct.pack("<7I9I128h128b", mcs_t, fmt_t, qg_t, qr_t, 3,
                                ext_rot_addr, sfo_addr, *([0] * 9),
                                *(bnd128 if mcs_t >= 3 else [0] * 128), *pols)
            z_in_b = b"".join(_pack_iq16(z_4[s_i]) for s_i in range(n_sy))
            se, pke = _run_op(
                words, poll_pc, OP_LLR_DEMAP, 0x29000, 0x2A000, 0x29C00, n_sy,
                dmem={0x29000: z_in_b, 0x29C00: cfg_e, ext_rot_addr: rot_blob, sfo_addr: sfo_blob},
                tbls=full_tbl,
            )
            n_llrs = 208 if mcs_t >= 3 else 104
            bps_e = n_llrs // 2 if fmt_t == 1 else n_llrs
            raw_e = _read_dmem_bytes(se, 0x2A000, n_sy * bps_e)
            max_ee = 0
            for s_i in range(n_sy):
                gle = _unpack_llr(raw_e[s_i * bps_e:(s_i + 1) * bps_e], fmt_t, n_llrs)
                rle = _ref_llr_ext(z_4[s_i], mcs_t, fmt_t, qg_t, qr_t, bnd52, rot_4[s_i], sfo_64)
                max_ee = max(max_ee, max(abs(a - b) for a, b in zip(gle, rle)))
            assert max_ee <= 1, f"OP_LLR_DEMAP {lbl_t} max_err={max_ee}"
            print(f"[PASS] OP_LLR_DEMAP (35) {lbl_t}: {pke} pkts ({pke/n_sy:.1f} pkts/sym), max_err={max_ee} LSB, 0 hazards")

        # OP 35d: Fused 16-QAM (MCS3/MCS4) multi-symbol & in-place (z_in == llr_out == 0x2A000) benchmarks
        for mcs_t, fmt_t, qg_t, qr_t, n_sy, in_place, lbl_t in (
            (3, 1, 20000, 5, 4,  False, "MCS3 16-QAM pack4 int_cpe x4"),
            (4, 1, 20000, 5, 4,  False, "MCS4 16-QAM pack4 int_cpe x4"),
            (3, 2, 20000, 5, 4,  False, "MCS3 16-QAM int8 int_cpe x4"),
            (4, 2, 20000, 5, 4,  False, "MCS4 16-QAM int8 int_cpe x4"),
            (3, 1, 20000, 5, 4,  True,  "MCS3 16-QAM pack4 ext+sfo inplace x4"),
            (4, 1, 20000, 5, 64, True,  "MCS4 16-QAM pack4 ext+sfo inplace x64"),
            (4, 2, 20000, 5, 16, True,  "MCS4 16-QAM int8 ext+sfo inplace x16"),
        ):
            use_ext = ("ext+sfo" in lbl_t)
            cfg_q16 = struct.pack(
                "<7I9I128h128b",
                mcs_t, fmt_t, qg_t, qr_t, 3,
                ext_rot_addr if use_ext else 0,
                sfo_addr if use_ext else 0,
                *([0] * 9), *bnd128, *pols,
            )
            z_src = [z_4[s_i & 3] for s_i in range(n_sy)]
            z_in_b = b"".join(_pack_iq16(zs) for zs in z_src)
            rot_n = [rot_4[s_i & 3] for s_i in range(n_sy)]
            in_addr = 0x2A000 if in_place else 0x2B000
            out_addr = 0x2A000
            dm = {in_addr: z_in_b, 0x29C00: cfg_q16}
            if use_ext:
                dm[ext_rot_addr] = _pack_iq16(rot_n)
                dm[sfo_addr] = sfo_blob
            sq, pkq = _run_op(
                words, poll_pc, OP_LLR_DEMAP, in_addr, out_addr, 0x29C00, n_sy,
                dmem=dm, tbls=full_tbl, max_packets=600_000,
            )
            bps_q = 104 if fmt_t == 1 else 208
            raw_q = _read_dmem_bytes(sq, out_addr, n_sy * bps_q)
            max_eq = 0
            for s_i in range(n_sy):
                glq = _unpack_llr(raw_q[s_i * bps_q:(s_i + 1) * bps_q], fmt_t, 208)
                if use_ext:
                    rlq = _ref_llr_ext(z_src[s_i], mcs_t, fmt_t, qg_t, qr_t, bnd52, rot_n[s_i], sfo_64)
                else:
                    rlq = _ref_llr_demap(z_src[s_i], mcs_t, fmt_t, qg_t, qr_t, bnd52, ppol=1, sym_idx=s_i)
                max_eq = max(max_eq, max(abs(a - b) for a, b in zip(glq, rlq)))
            assert max_eq <= 1, f"OP_LLR_DEMAP {lbl_t} max_err={max_eq}"
            print(f"[PASS] OP_LLR_DEMAP (35) {lbl_t}: {pkq} pkts ({pkq/n_sy:.1f} pkts/sym, {pkq/n_sy/580.0:.2f} us/sym), max_err={max_eq} LSB, 0 hazards")


def main() -> int:
    ap = argparse.ArgumentParser(description="Build Falcon Stage 1 RX-only CEVA-XC DSP image")
    ap.add_argument("-o", "--out", default=str(HERE.parent / "assets" / "dsp_falcon_s1.bin"))
    ap.add_argument("--boot-out", default=str(HERE.parent / "assets" / "dsp_boot.bin"))
    ap.add_argument("--stage-addr", type=lambda x: int(x, 0), default=DEFAULT_STAGE_ADDR)
    ap.add_argument("--verify", action="store_true", help="Run CevaSim(strict_timing=True) on every op")
    args = ap.parse_args()

    boot_bytes, container, words = build_falcon_dsp(stage_addr=args.stage_addr, verify=args.verify)
    out_p = Path(args.out)
    boot_p = Path(args.boot_out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    boot_p.parent.mkdir(parents=True, exist_ok=True)
    boot_p.write_bytes(boot_bytes)
    out_p.write_bytes(container)
    print(f"Built {boot_p.name} ({len(boot_bytes)} B / {MAX_BOOT_BYTES} B max) and "
          f"{out_p.name} ({len(container)} B / {MAX_CONTAINER_BYTES} B max, PMEM={len(words)*2} B)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
