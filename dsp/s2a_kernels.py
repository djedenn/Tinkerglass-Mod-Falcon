#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
s2a_kernels.py — Stage 2A RX-Only CEVA-XC SIMD Kernels (OP 33..35).

All kernels strictly obey CEVA-XC silicon-safety rules:
  - Strictly depth-1 leaf subroutines (single hardware lr; zero nested SQ.call)
  - ZERO branches/calls/rets inside ANY SQ.bkrep body
  - ZERO forbidden opcodes (mpy, abs, LS1.st2dw, ld2dw.s0, st2dw.s1, stw_r, custom s3)
  - Only silicon-proven vector/VLIW patterns from dsp_kernels.py & openofdm
  - Strictly receive-only (zero TX hardware register references)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import struct

import ceva_asm as ca

# Stage 2A internal DMEM scratch (strictly non-overlapping with Stage 1 0x10000..0x44000)
S2A_FFT_SCR_A  = 0x00048000  # 4 KiB (16 x 64 complex int16)
S2A_FFT_SCR_B  = 0x00049000  # 4 KiB (16 x 64 complex int16)
S2A_LLR_SCR    = 0x0004A000  # 256 B (64 complex int16 rotated Z[m])
S2A_LLR_GATH   = 0x0004A100  # 256 B (52 gathered data tones + 12 zeroed)
S2A_LLR_TMP    = 0x0004A200  # 256 B temp vector buffer
S2A_LLR_TMP2   = 0x0004A300  # 256 B temp vector buffer 2
S2A_SCALAR_TMP = 0x0004A400  # 64 B scalar temp slots
S2A_T_IN       = S2A_SCALAR_TMP + 0x00
S2A_T_OUT      = S2A_SCALAR_TMP + 0x04
S2A_T_CFG      = S2A_SCALAR_TMP + 0x08
S2A_T_SYM      = S2A_SCALAR_TMP + 0x0C
S2A_T_REM      = S2A_SCALAR_TMP + 0x10
S2A_T_CFO      = S2A_SCALAR_TMP + 0x14
S2A_T_FLAGS    = S2A_SCALAR_TMP + 0x18
S2A_T_RSH      = S2A_SCALAR_TMP + 0x1C
S2A_T_STRIDE   = S2A_SCALAR_TMP + 0x20
S2A_T_PBASE    = S2A_SCALAR_TMP + 0x24
S2A_T_FMT      = S2A_SCALAR_TMP + 0x28
S2A_T_GAIN     = S2A_SCALAR_TMP + 0x2C
S2A_T_MCS      = S2A_SCALAR_TMP + 0x30
S2A_T_ROT      = S2A_SCALAR_TMP + 0x34
S2A_T_EXTROT   = S2A_SCALAR_TMP + 0x38
S2A_T_SFO      = S2A_SCALAR_TMP + 0x3C

# IEEE 802.11n HT-MF 52 data tone FFT bins & 4 pilot FFT bins (match src/ofdm/ofdm_tables.c)
DATA_IDX_52 = (
    36,37,38,39,40,41,42, 44,45,46,47,48,49,50,51,52,53,54,55,56, 58,59,60,61,62,63,
     1, 2, 3, 4, 5, 6,  8, 9,10,11,12,13,14,15,16,17,18,19,20, 22,23,24,25,26,27,28,
)
PILOT_IDX_4 = (43, 57, 7, 21)
HT_PSI_4X4 = (
    ( 1,  1,  1, -1),
    ( 1,  1, -1,  1),
    ( 1, -1,  1,  1),
    (-1,  1,  1,  1),
)


def _pack_tw(k: int, n: int, div2: bool = False) -> int:
    sc = 16384.0 if div2 else 32767.0
    ang = 2.0 * math.pi * k / n
    re = int(round(sc * math.cos(ang)))
    im = int(round(sc * math.sin(ang)))
    return (re & 0xFFFF) | ((im & 0xFFFF) << 16)


def _bitrev(x: int, bits: int) -> int:
    r = 0
    for _ in range(bits):
        r = (r << 1) | (x & 1)
        x >>= 1
    return r


@dataclass(frozen=True)
class S2ATableLayout:
    base_dmem: int
    blob: bytes
    r4_w64_tw: int
    r4_64_bitrev: int
    inv_sqrt_lut: int
    data_idx_52_off: int
    pilot_idx_4_off: int
    ht_psi_tbl: int


def build_s2a_tables(base_dmem: int) -> S2ATableLayout:
    """Build constant Stage 2A tables to append right after fft64 tables in DMEM."""
    buf = bytearray()

    def _align(n: int) -> None:
        rem = (base_dmem + len(buf)) % n
        if rem:
            buf.extend(b"\x00" * (n - rem))

    def _append_u32s(vals: list[int], align: int = 4) -> int:
        _align(align)
        addr = base_dmem + len(buf)
        buf.extend(struct.pack(f"<{len(vals)}I", *vals))
        return addr

    # 1. Radix-4 Stage 4+5 Q14 twiddles for 64-pt FFT (48 x 64 B = 3072 B)
    w64_words: list[int] = []
    for k in range(16):
        for mult in (2 * k, k, 3 * k):
            w = _pack_tw(mult, 64, div2=True)
            w64_words.extend([w] * 16)
    r4_w64_tw = _append_u32s(w64_words, align=64)

    # 2. 64-pt bit-reversal byte offsets (64 B per row -> 256 B)
    r4_64_bitrev = _append_u32s([_bitrev(i, 6) * 64 for i in range(64)], align=4)

    # 3. 512-entry inverse-sqrt LUT (u16, 1024 B):
    #    For normalized (pr, pi) with max(|pr|,|pi|) in [2048, 4095],
    #    p2 = (pr^2 + pi^2) >> 16 is in [64, 511].
    #    lut[idx] = min(32767, round(32767 * 2048 / sqrt((idx+0.5)*65536)))
    #    Then (pr * lut[p2]) >> 11 is Q15 unit phasor with <0.5% error, ZERO division!
    _align(4)
    inv_sqrt_lut = base_dmem + len(buf)
    lut_vals = []
    for idx in range(512):
        denom = math.sqrt((max(idx, 1) + 0.5) * 65536.0)
        val = int(round(32767.0 * 2048.0 / denom))
        lut_vals.append(min(32767, max(1, val)))
    buf.extend(struct.pack("<512H", *lut_vals))

    # 4. 52 HT data tone byte offsets (padded to 56 u32s = 224 B)
    d52 = [b * 4 for b in DATA_IDX_52] + [0, 0, 0, 0]
    data_idx_52_off = _append_u32s(d52, align=4)

    # 5. 4 pilot tone byte offsets (16 B)
    pilot_idx_4_off = _append_u32s([b * 4 for b in PILOT_IDX_4], align=4)

    # 6. HT pilot psi 4x4 table (16 bytes, signed int8)
    _align(4)
    ht_psi_tbl = base_dmem + len(buf)
    for row in HT_PSI_4X4:
        buf.extend(struct.pack("<4b", *row))

    _align(32)
    return S2ATableLayout(
        base_dmem=base_dmem,
        blob=bytes(buf),
        r4_w64_tw=r4_w64_tw,
        r4_64_bitrev=r4_64_bitrev,
        inv_sqrt_lut=inv_sqrt_lut,
        data_idx_52_off=data_idx_52_off,
        pilot_idx_4_off=pilot_idx_4_off,
        ht_psi_tbl=ht_psi_tbl,
    )


def _st_a(asm: ca.CevaAsm, addr: int, areg: int, pr: int = 7) -> None:
    asm.mov32_r(addr, pr)
    asm.nop(2)
    asm.stw(areg, pr, post_inc=False)
    asm.nop(1)


def _ld_a(asm: ca.CevaAsm, addr: int, areg: int, pr: int = 7) -> None:
    asm.mov32_r(addr, pr)
    asm.nop(2)
    asm.ldw(pr, areg, post_inc=False, unsigned=False)
    asm.nop(4)


def _reload_mbox(asm: ca.CevaAsm, mbox_a0: int) -> None:
    asm.mov32_r(mbox_a0, "r4")
    asm.nop(2)
    asm.ldw(4, 0, post_inc=True)
    asm.ldw(4, 1, post_inc=True)
    asm.ldw(4, 2, post_inc=True)
    asm.ldw(4, 3, post_inc=False)
    asm.nop(4)


# ---- OP 33 Leaf Subroutines: 16-parallel 64-pt Radix-4x4x4 FFT ----

def emit_sub_s2a_cp_strip_4x4_clean(asm: ca.CevaAsm, label: str = "sub_s2a_cp_strip_4x4") -> None:
    """
    Leaf: copy 4 symbols x 4 antennas x 64 complex int16 samples (4096 B) into
    row-major 16 x 64 (row = 4*sym + ant). dst_16x64 is 64B-aligned (S2A_FFT_SCR_A).
    Automatically selects:
      1. 64B-aligned vlddw/vstdw fast path (~280 pkts total)
      2. 8B-aligned dual-half LS0/LS1 ld2dw + LS0 st2dw fast path (Rules 4-6 safe!)
      3. 4B-aligned dual-half ldw/stw fallback
    Inputs:
      a0 = raw_base
      a1 = dst_16x64
      a2 = ant_stride_bytes
      a3 = sub_off_bytes
    """
    asm.label(label)
    asm.add(0, 3, 10)           # a10 = cur_sym_base
    asm.mov_a_to_a(8, 1)        # a8 = cur_dst_ptr
    asm.mov32_d(4, 11)          # a11 = sym_rem = 4
    asm.mov_a_to_a(12, 2)       # a12 = ant_stride
    asm.mov32_d(320, 13)        # a13 = 80 * 4 bytes/sym
    asm.nop(4)
    asm.bor(10, 4) if False else None
    asm.mov_a_to_a(4, 10)
    asm.nop(4)
    asm.bor(12, 4)              # a4 = (raw_base + sub_off) | ant_stride
    asm.mov32_d(63, 5)
    asm.mov32_d(7, 6)
    asm.nop(4)
    asm.band(4, 5)              # a5 = align64 mask
    asm.band(4, 6)              # a6 = align8 mask
    asm.nop(4)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_v64", cc="pr0")
    asm.nop(2)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_d8", cc="pr0")
    asm.nop(2)
    asm.br(f"{label}_w4")
    asm.nop(2)

    # --- Fast path 1: 64B-aligned vlddw / vstdw (16 rows x 4 vecs) ---
    asm.label(f"{label}_v64")
    asm.mov32_r(0x40, "s0")
    asm.mov_d_to_r(1, 8)        # r1 = dst_ptr
    asm.mov32_d(3, 15)          # 4 syms -> lci0 = 3
    asm.nop(6)
    asm.mov_lci0(15)
    asm.nop(4)
    v64_sym = f"{label}_v64_sym"
    v64_end = f"{label}_v64_end"
    asm.label(v64_sym)
    asm.pkt(ca.enc_add(10, 12, 4, unit=0), ca.enc_mov_a_to_sc(10, "r0"))   # a4 = ant1
    asm.nop(4)
    asm.add(4, 12, 5)                                                       # a5 = ant2
    asm.nop(4)
    asm.add(5, 12, 6)                                                       # a6 = ant3
    asm.add(10, 13, 10)                                                     # next sym
    asm.mov_d_to_r(2, 4)                                                    # r2 = ant1
    asm.nop(2)
    asm.mov_d_to_r(3, 5)                                                    # r3 = ant2
    asm.mov_d_to_r(4, 6)                                                    # r4 = ant3
    asm.nop(2)
    for ant_r in (0, 2, 3, 4):
        asm.vlddw(ant_r, "vi0", mode="s0", unit=0)
        asm.vlddw(ant_r, "vi1", mode="s0", unit=0)
        asm.vlddw(ant_r, "vi2", mode="s0", unit=0)
        asm.vlddw(ant_r, "vi3", mode="s0", unit=0)
        asm.vstdw("vi0", 1, mode="s0")
        asm.vstdw("vi1", 1, mode="s0")
        asm.vstdw("vi2", 1, mode="s0")
        asm.vstdw("vi3", 1, mode="s0")
    asm.sub_imm(11, 1, 11)
    asm.nop(4)
    asm.cmp_eq_zero(11, pr=0)
    asm.nop(2)
    asm.br(v64_end, cc="pr0")
    asm.nop(1)
    asm.br(v64_sym)
    asm.nop(2)
    asm.label(v64_end)
    asm.nop(2)
    asm.ret()
    asm.nop(2)

    # --- Fast path 2: 8B-aligned ld2dw(inc) + LS0.st2dw(inc) (Rules 4-6 safe!) ---
    asm.label(f"{label}_d8")
    asm.mov32_d(7, 15)          # 8 iters x 32 B = 256 B/row
    asm.nop(4)
    d8_sym = f"{label}_d8_sym"
    d8_ant = f"{label}_d8_ant"
    d8_anxt = f"{label}_d8_anxt"
    d8_end = f"{label}_d8_end"
    d8_done = f"{label}_d8_done"
    asm.label(d8_sym)
    asm.mov_a_to_a(9, 10)
    asm.add(10, 13, 10)
    asm.mov32_d(4, 14)
    asm.nop(4)
    asm.label(d8_ant)
    asm.mov32_d(128, 7)
    asm.mov32_d(256, 6)
    asm.nop(4)
    asm.add(9, 7, 4)
    asm.add(8, 7, 5)
    asm.mov_d_to_r(0, 9)
    asm.mov_d_to_r(4, 8)
    asm.add(9, 12, 9)
    asm.add(8, 6, 8)
    asm.mov_lci0(15)
    asm.nop(4)
    asm.mov_d_to_r(1, 4)
    asm.mov_d_to_r(5, 5)
    asm.nop(2)
    asm.bkrep(d8_end)
    asm.pkt(ca.enc_ld2dw(0, 0, mode="inc", unit=0), ca.enc_ld2dw(1, 4, mode="inc", unit=1))
    asm.pkt(ca.enc_ld2dw(0, 2, mode="inc", unit=0), ca.enc_ld2dw(1, 6, mode="inc", unit=1))
    asm.nop(3)
    asm.emit(ca.enc_st2dw(0, 4, mode="inc", unit=0))
    asm.emit(ca.enc_st2dw(4, 5, mode="inc", unit=0))
    asm.emit(ca.enc_st2dw(2, 4, mode="inc", unit=0))
    asm.label(d8_end)
    asm.emit(ca.enc_st2dw(6, 5, mode="inc", unit=0))
    asm.nop(2)
    asm.sub_imm(14, 1, 14)
    asm.nop(4)
    asm.cmp_eq_zero(14, pr=0)
    asm.nop(2)
    asm.br(d8_anxt, cc="pr0")
    asm.nop(1)
    asm.br(d8_ant)
    asm.nop(2)
    asm.label(d8_anxt)
    asm.sub_imm(11, 1, 11)
    asm.nop(4)
    asm.cmp_eq_zero(11, pr=0)
    asm.nop(2)
    asm.br(d8_done, cc="pr0")
    asm.nop(1)
    asm.br(d8_sym)
    asm.nop(2)
    asm.label(d8_done)
    asm.nop(2)
    asm.ret()
    asm.nop(2)

    # --- Fallback path 3: 4B-aligned dual-half ldw / stw ---
    asm.label(f"{label}_w4")
    asm.mov32_d(7, 15)          # a15 = lci0 = 7 (8 iters x 8 words = 64 samples)
    asm.nop(4)

    sym_lbl = f"{label}_sym"
    ant_lbl = f"{label}_ant"
    ant_next = f"{label}_anxt"
    end_lbl = f"{label}_end"
    done_lbl = f"{label}_done"

    asm.label(sym_lbl)
    asm.mov_a_to_a(9, 10)       # a9 = cur_ant_ptr
    asm.add(10, 13, 10)         # next sym_base
    asm.mov32_d(4, 14)          # a14 = ant_rem = 4
    asm.nop(4)

    asm.label(ant_lbl)
    asm.mov32_d(128, 7)         # a7 = half-row bytes (32 * 4)
    asm.mov32_d(256, 6)         # a6 = full-row bytes (64 * 4)
    asm.nop(4)
    asm.add(9, 7, 4)            # a4 = src + 128
    asm.add(8, 7, 5)            # a5 = dst + 128
    asm.mov_d_to_r(0, 9)        # r0 = src_lo
    asm.mov_d_to_r(4, 8)        # r4 = dst_lo
    asm.add(9, 12, 9)           # next ant src
    asm.add(8, 6, 8)            # next ant dst (+256)
    asm.mov_lci0(15)
    asm.nop(4)
    asm.mov_d_to_r(1, 4)        # r1 = src_hi
    asm.mov_d_to_r(5, 5)        # r5 = dst_hi
    asm.nop(2)
    asm.bkrep(end_lbl)
    asm.pkt(ca.enc_ldw(0, 0, post_inc=True, unit=0), ca.enc_ldw(1, 4, post_inc=True, unit=1))
    asm.pkt(ca.enc_ldw(0, 1, post_inc=True, unit=0), ca.enc_ldw(1, 5, post_inc=True, unit=1))
    asm.pkt(ca.enc_ldw(0, 2, post_inc=True, unit=0), ca.enc_ldw(1, 6, post_inc=True, unit=1))
    asm.pkt(ca.enc_ldw(0, 3, post_inc=True, unit=0), ca.enc_ldw(1, 7, post_inc=True, unit=1))
    asm.nop(1)
    asm.stw(0, 4, post_inc=True)
    asm.stw(4, 5, post_inc=True)
    asm.stw(1, 4, post_inc=True)
    asm.stw(5, 5, post_inc=True)
    asm.stw(2, 4, post_inc=True)
    asm.stw(6, 5, post_inc=True)
    asm.stw(3, 4, post_inc=True)
    asm.label(end_lbl)
    asm.stw(7, 5, post_inc=True)
    asm.nop(2)

    asm.sub_imm(14, 1, 14)
    asm.nop(4)
    asm.cmp_eq_zero(14, pr=0)
    asm.nop(2)
    asm.br(ant_next, cc="pr0")
    asm.nop(1)
    asm.br(ant_lbl)
    asm.nop(2)

    asm.label(ant_next)
    asm.sub_imm(11, 1, 11)
    asm.nop(4)
    asm.cmp_eq_zero(11, pr=0)
    asm.nop(2)
    asm.br(done_lbl, cc="pr0")
    asm.nop(1)
    asm.br(sym_lbl)
    asm.nop(2)

    asm.label(done_lbl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_s2a_shift_cfo_16x64(asm: ca.CevaAsm, label: str = "sub_s2a_shift_cfo_16x64") -> None:
    """
    Leaf: 16-wide SIMD in-place per-antenna DC subtraction, shift-left (`a2 = 0..6`),
    and optional CFO derotation (`a1 = cfo_vec_dmem`, 256 B Q15 exp(+j*n*dphi) followed
    at +256 by 16 B dc_iq[4] = 4x {int16 dc_i, int16 dc_q}, or 0 to skip) on 16 x 64
    row-major buffer (`a0`, row = 4*sym + ant). Branch-free SQ.bkrep!
    """
    asm.label(label)
    asm.vlbf(1, "vps0")         # >> 15
    asm.vlbf(3, "vmsn0")        # signed
    asm.mov32_r(0x40, "s0")
    asm.mov_a_to_a(8, 0)        # save src/dst base
    asm.mov_a_to_a(9, 1)        # save cfo_vec ptr
    asm.mov_a_to_a(10, 2)       # save +in_shift
    asm.nop(4)

    # Check whether cfo_vec == 0 (shift-only)
    asm.cmp_eq_zero(9, pr=0)
    asm.nop(2)
    asm.br(f"{label}_sh_only", cc="pr0")
    asm.nop(2)

    # Load 4 CFO vectors into vi8..vi11, then 4 per-antenna dc_iq words into vi12..vi15
    asm.mov_d_to_r(4, 9)
    asm.nop(2)
    asm.vlddw(4, "vi8",  mode="s0", unit=0)
    asm.vlddw(4, "vi9",  mode="s0", unit=0)
    asm.vlddw(4, "vi10", mode="s0", unit=0)
    asm.vlddw(4, "vi11", mode="s0", unit=0)
    asm.ldw(4, 4, post_inc=True)   # dc_iq[0]
    asm.ldw(4, 5, post_inc=True)   # dc_iq[1]
    asm.ldw(4, 6, post_inc=True)   # dc_iq[2]
    asm.ldw(4, 7, post_inc=True)   # dc_iq[3]
    asm.nop(4)
    for ant in range(4):
        asm.mov_a_to_a(0, 4 + ant)
        asm.nop(4)
        asm.vmova_a0_vc0()
        asm.nop(2)
        asm.vfill(0, f"vo{ant}")
    # Now load vc0 = +in_shift
    asm.mov_a_to_a(0, 10)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.mov_d_to_r(0, 8)
    asm.mov_d_to_r(1, 8)
    asm.mov32_d(3, 7)           # 4 symbols x 4 antennas unrolled -> lci0 = 3
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(4)
    end_c = f"{label}_cend"
    asm.bkrep(end_c)
    for ant in range(4):
        dc_v = f"vo{ant}"
        asm.vlddw(0, "vi0", mode="s0", unit=0)
        asm.vlddw(0, "vi1", mode="s0", unit=0)
        asm.vlddw(0, "vi2", mode="s0", unit=0)
        asm.vlddw(0, "vi3", mode="s0", unit=0)
        asm.vsub16("vi0", dc_v, "vi0")
        asm.vsub16("vi1", dc_v, "vi1")
        asm.vsub16("vi2", dc_v, "vi2")
        asm.vsub16("vi3", dc_v, "vi3")
        asm.vshiftw("vi0", 0, "vi0", logical=False)
        asm.vshiftw("vi1", 0, "vi1", logical=False)
        asm.vshiftw("vi2", 0, "vi2", logical=False)
        asm.vshiftw("vi3", 0, "vi3", logical=False)
        asm.nop(1)
        asm.vmpyxp_conj("vi0", "vi8",  "vi4")
        asm.vmpyxp_conj("vi1", "vi9",  "vi5")
        asm.vmpyxp_conj("vi2", "vi10", "vi6")
        asm.vmpyxp_conj("vi3", "vi11", "vi7")
        asm.vstdw("vi4", 1, mode="s0")
        asm.vstdw("vi5", 1, mode="s0")
        asm.vstdw("vi6", 1, mode="s0")
        if ant == 3:
            asm.label(end_c)
        asm.vstdw("vi7", 1, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)

    # Shift-only fast path (16 rows x 4 vecs)
    asm.label(f"{label}_sh_only")
    asm.mov_a_to_a(0, 10)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.mov_d_to_r(0, 8)
    asm.mov_d_to_r(1, 8)
    asm.mov32_d(31, 7)          # 32 iters x 2 vecs = 64 vecs
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(4)
    end_s = f"{label}_send"
    asm.bkrep(end_s)
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vshiftw("vi0", 0, "vi0", logical=False)
    asm.vshiftw("vi1", 0, "vi1", logical=False)
    asm.vstdw("vi0", 1, mode="s0")
    asm.label(end_s)
    asm.vstdw("vi1", 1, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_r4_64_s0_v1_clean(asm: ca.CevaAsm, label: str = "sub_r4_64_s0_v1") -> None:
    """
    Leaf: 1-vec-per-row (64 B/row) fused Stage 0+1 Radix-4 bit-reversed column FFT
    for 64 x 16 matrix (16 groups of 4 rows, /2 scaling). ZERO OOB reads, 0 hazards!
    Inputs: a0 = src_base, a1 = dst_base, a2 = r4_64_bitrev, a3 = n_groups (16).
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov_a_to_a(10, 0)       # a10 = src_base
    asm.mov_d_to_r(4, 2)        # r4 = bitrev ptr
    asm.mov_d_to_r(5, 1)        # r5 = dst ptr (+64 B/vec)
    asm.mov32_r(0x40, "s0")
    asm.vmovi(-1, 0)            # vc0 = -1 -> >> 1
    asm.sub_imm(3, 2, 9)        # a9 = n_groups - 2 = 14
    asm.ld2dw(4, 5, mode="inc", unit=0)
    asm.ld2dw(4, 7, mode="inc", unit=0)
    asm.nop(4)
    asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1))
    asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1))
    asm.nop(2)
    asm.mov_d_to_r(0, 5)
    asm.mov_d_to_r(1, 6)
    asm.mov_d_to_r(2, 7)
    asm.mov_d_to_r(3, 8)
    asm.mov_lci0(9)
    asm.nop(4)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(2, "vi2", mode="s0", unit=0), ca.enc_vlddw(3, "vi3", mode="s0", unit=1))
    asm.vaddsub16("vi0", "vi1", "vi4", "vi5")
    asm.ld2dw(4, 5, mode="inc", unit=0)
    asm.vaddsub16("vi2", "vi3", "vi6", "vi7")
    asm.ld2dw(4, 7, mode="inc", unit=0)
    asm.vshiftw("vi4", 0, "vi4")
    asm.vshiftw("vi5", 0, "vi5")
    asm.vshiftw("vi6", 0, "vi6")
    asm.vshiftw("vi7", 0, "vi7")
    asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1))
    asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1))
    asm.vaddsub16("vi4", "vi6", "vi0", "vo0")
    asm.vswasw("vi5", "vi7", "vi1", "vo1")
    asm.vstdw("vi0", 5, mode="s0")
    asm.mov_d_to_r(0, 5)
    asm.vstdw("vi1", 5, mode="s0")
    asm.pkt(ca.enc_vstdw("vo0", 5, mode="s0"), ca.enc_mov_a_to_sc(6, "r1"))
    asm.mov_d_to_r(2, 7)
    asm.mov_d_to_r(3, 8)
    asm.label(endl)
    asm.vstdw("vo1", 5, mode="s0")
    asm.nop(2)

    # Final group epilogue (zero OOB bitrev reads!)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(2, "vi2", mode="s0", unit=0), ca.enc_vlddw(3, "vi3", mode="s0", unit=1))
    asm.vaddsub16("vi0", "vi1", "vi4", "vi5")
    asm.vaddsub16("vi2", "vi3", "vi6", "vi7")
    asm.nop(1)
    asm.vshiftw("vi4", 0, "vi4")
    asm.vshiftw("vi5", 0, "vi5")
    asm.vshiftw("vi6", 0, "vi6")
    asm.vshiftw("vi7", 0, "vi7")
    asm.nop(2)
    asm.vaddsub16("vi4", "vi6", "vi0", "vo0")
    asm.vswasw("vi5", "vi7", "vi1", "vo1")
    asm.vstdw("vi0", 5, mode="s0")
    asm.nop(2)
    asm.vstdw("vi1", 5, mode="s0")
    asm.vstdw("vo0", 5, mode="s0")
    asm.vstdw("vo1", 5, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_r4_64_stage_v1(
    asm: ca.CevaAsm,
    leg_stride_bytes: int,
    n_k: int,
    label: str,
) -> None:
    """
    Leaf: 1-vec-per-row (64 B/row) in-place Radix-4 column stage with Q14 twiddles (/2 scale).
    Covers BOTH Stage 2+3 (leg_stride=256, n_k=4, n_groups=4) AND
    Stage 4+5 (leg_stride=1024, n_k=16, n_groups=1)!
    Inputs:
      a0 = buf_base
      a1 = n_groups
      a2 = tw_ptr (3 * n_k x 64 B Q14 broadcast twiddles [W^(2k), W^k, W^(3k)])
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    asm.mov_a_to_a(12, 0)              # a12 = cur_group_base
    asm.mov_a_to_a(13, 1)              # a13 = groups_remaining
    asm.mov_a_to_a(14, 2)              # a14 = tw_ptr
    asm.mov32_d(leg_stride_bytes, 11)
    asm.mov32_d(leg_stride_bytes * 2, 6)
    asm.mov32_d(leg_stride_bytes * 3, 7)
    asm.mov32_d(leg_stride_bytes * 4, 8)
    asm.mov32_d(n_k - 1, 15)           # lci0 = n_k - 1
    asm.vmovi(-1, 0)                   # vc0 = -1 -> >> 1
    asm.nop(4)

    glbl = f"{label}_grp"
    endl = f"{label}_end"
    donl = f"{label}_done"

    asm.label(glbl)
    asm.pkt(ca.enc_add(12, 11, 3, unit=0), ca.enc_add(12, 6, 4, unit=1), ca.enc_mov_a_to_sc(12, "r0"))
    asm.pkt(ca.enc_add(12, 7, 5, unit=0), ca.enc_mov_a_to_sc(12, "r5"))
    asm.pkt(ca.enc_add(12, 8, 12, unit=0), ca.enc_mov_a_to_sc(14, "r4"))
    asm.mov_lci0(15)
    asm.mov_d_to_r(1, 3)
    asm.mov_d_to_r(6, 3)
    asm.mov_d_to_r(2, 4)
    asm.mov_d_to_r(7, 4)
    asm.mov_d_to_r(3, 5)
    asm.mov_d_to_r(9, 5)               # g1 = D_wr
    asm.nop(1)

    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(4, "vi9", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi9", "vi4"), ca.enc_vlddw(4, "vi10", mode="s0", unit=0))
    asm.pkt(ca.enc_vlddw(4, "vi11", mode="s0", unit=0), ca.enc_vlddw(2, "vi1", mode="s0", unit=1))
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi6"), ca.enc_vlddw(3, "vi0", mode="s0", unit=0))
    asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi11", "vi8"), ca.enc_vlddw(0, "vi2", mode="s0", unit=0))
    asm.pkt(ca.enc_vb_vshiftw("vi2", 0, "vi2"), ca.enc_adds_r(4, 0, 8, force_2cell=True))
    asm.emit(ca.enc_adds_r(9, 0, 4, force_2cell=True))
    asm.nop(2)
    asm.vaddsub16("vi6", "vi8", "vi6", "vi8")
    asm.vaddsub16("vi2", "vi4", "vi10", "vi0")
    asm.nop(2)
    asm.vaddsub16("vi10", "vi6", "vi4", "vo0")
    asm.vswasw("vi0", "vi8", "vi2", "vi8")
    asm.vstdw("vi4", 5, mode="s0")
    asm.vstdw("vo0", 7, mode="s0")
    asm.vstdw("vi8", 4, mode="s0")
    asm.vstdw("vi2", 6, mode="s0")
    asm.emit(ca.enc_adds_r(4, 0, 9, force_2cell=True))
    asm.label(endl)
    asm.emit(ca.enc_adds_r(8, 0, 4, force_2cell=True))
    asm.nop(1)
    asm.nop(2)

    asm.sub_imm(13, 1, 13)
    asm.nop(4)
    asm.cmp_eq_zero(13, pr=0)
    asm.nop(2)
    asm.br(donl, cc="pr0")
    asm.nop(1)
    asm.br(glbl)
    asm.nop(2)

    asm.label(donl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# ---- OP 34 Leaf Subroutine: 4-Antenna Coherent Matched-Filter MRC ----

def emit_sub_s2a_mrc4(asm: ca.CevaAsm, label: str = "sub_s2a_mrc4") -> None:
    """
    16-wide VLIW 4-antenna per-subcarrier coherent MRC combiner (modeled on openofdm):
      Z[s][k] = sum_{a=0..3} (Y[s][a][k] * conj(W[a][k])) >> 15
    Inputs:
      a0 = y_base_dmem (n_syms * 1024 B: 4 ants x 256 B per symbol)
      a1 = w_base_dmem (1024 B: 4 ants x 256 B pre-weighted channels, 0 if excluded)
      a2 = z_out_dmem  (n_syms * 256 B: 64 complex int16 bins per symbol)
      a3 = n_syms      (>= 1)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                                  # >> 15
    asm.vlbf(3, "vmsn0")                                 # signed
    asm.mov32_r(0x0040, "s0")                            # +64 B (Z stride & next vec)
    asm.mov32_r(0x0100, "s1")                            # +256 B (next antenna)
    asm.mov32_r((-0x02C0) & 0xFFFFFFFF, "s2")            # -3*256 + 64 = -704 B (ANT3 -> ANT0+64)
    asm.mov_a_to_a(10, 0)                                # a10 = cur_y_sym
    asm.mov_a_to_a(11, 1)                                # a11 = w_base
    asm.mov_d_to_r(2, 2)                                 # r2 = z_out
    asm.mov_a_to_a(12, 3)                                # a12 = sym_rem
    asm.mov32_d(1024, 13)                                # a13 = 1024 B/sym
    asm.nop(4)

    slbl = f"{label}_sym"
    dlbl = f"{label}_done"
    asm.label(slbl)
    asm.mov_d_to_r(0, 10)                                # r0 = y_sym
    asm.mov_d_to_r(1, 11)                                # r1 = w_base
    asm.add(10, 13, 10)                                  # advance next sym
    asm.nop(2)

    for _half in range(2):
        asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))
        asm.vmpyxp_conj("vi0", "vi1", "vi4")
        asm.pkt(ca.enc_vlddw(0, "vi2", mode="s1", unit=0), ca.enc_vlddw(1, "vi3", mode="s1", unit=1))
        asm.vmpyxp_conj("vi2", "vi3", "vi5")
        asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))
        asm.vmpyxp_conj("vi0", "vi1", "vi6")
        asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))
        asm.vmpyxp_conj("vi2", "vi3", "vi7")
        asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))
        asm.vmpyxp_conj("vi0", "vi1", "vi8")
        asm.pkt(ca.enc_vlddw(0, "vi2", mode="s1", unit=0), ca.enc_vlddw(1, "vi3", mode="s1", unit=1))
        asm.vmpyxp_conj("vi2", "vi3", "vi9")
        asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))
        asm.vmpyxp_conj("vi0", "vi1", "vi10")
        asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))
        asm.vmpyxp_conj("vi2", "vi3", "vi11")
        asm.nop(1)
        asm.vadd16("vi4", "vi5", "vo0")
        asm.vadd16("vi6", "vi7", "vo1")
        asm.vadd16("vi8", "vi9", "vo2")
        asm.vadd16("vi10", "vi11", "vo3")
        asm.vadd16("vo0", "vo1", "vo0")
        asm.vstdw("vo0", 2, mode="s0")
        asm.vadd16("vo2", "vo3", "vo2")
        asm.vstdw("vo2", 2, mode="s0")

    asm.sub_imm(12, 1, 12)
    asm.nop(4)
    asm.cmp_eq_zero(12, pr=0)
    asm.nop(2)
    asm.br(dlbl, cc="pr0")
    asm.nop(1)
    asm.br(slbl)
    asm.nop(2)

    asm.label(dlbl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# ---- OP 35 Leaf Subroutines: No-Division Pilot CPE + Gather52 + QPSK/16-QAM Soft LLRs ----

def emit_sub_s2a_pilot_cpe(
    asm: ca.CevaAsm,
    tbls: S2ATableLayout,
    label: str = "sub_s2a_pilot_cpe",
) -> None:
    """
    Leaf: no-division 4-pilot common phase error (CPE) derotation for one HT-MF symbol.
    Inputs:
      a0 = z_in_dmem (256 B: 64 complex int16 MRC output)
      a1 = z_rot_dmem (256 B: output rotated by conj(unit(P_sum)))
      a2 = cfg_dmem (falcon_s2a_llr_cfg_t; +0x10 = pilot_base, +0x140 = pilot_pol[128])
      a3 = sym_idx (0..271)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov_a_to_a(10, 0)       # save z_in
    asm.mov_a_to_a(11, 1)       # save z_rot
    asm.mov_a_to_a(12, 2)       # save cfg
    asm.mov_a_to_a(13, 3)       # save sym_idx
    asm.nop(4)

    # Load pilot_base (+0x10), ext_rot_addr (+0x14), sfo_addr (+0x18)
    asm.add_imm(12, 16, 4)
    asm.nop(4)
    asm.mov_d_to_r(0, 4)
    asm.nop(2)
    asm.ldw(0, 4, post_inc=True)   # a4 = pilot_base
    asm.ldw(0, 5, post_inc=True)   # a5 = ext_rot_addr
    asm.ldw(0, 6, post_inc=False)  # a6 = sfo_addr
    asm.nop(4)
    _st_a(asm, S2A_T_SFO, 6)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_int_cpe", cc="pr0")
    asm.nop(2)
    # Fast external-CPE path: a0 = *(uint32_t*)(ext_rot_addr + sym_idx * 4)
    asm.shift(13, 2, 7, logical=True)
    asm.nop(4)
    asm.add(5, 7, 5)
    asm.nop(4)
    asm.mov_d_to_r(0, 5)
    asm.nop(2)
    asm.ldw(0, 0, post_inc=False)
    asm.nop(4)
    asm.br(f"{label}_apply_rot")
    asm.nop(2)

    asm.label(f"{label}_int_cpe")
    asm.add(4, 13, 4)           # a4 = pilot_base + sym_idx
    asm.mov32_d(127, 5)
    asm.nop(4)
    # idx % 127 (small value <= 275 -> subtract 127 up to 2 times!)
    mod_lbl = f"{label}_mod"
    mod_done = f"{label}_mdone"
    asm.label(mod_lbl)
    asm.sub(4, 5, 6)            # neg iff a4 < 127
    asm.nop(4)
    asm.shift(6, -31, 6, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_msub", cc="pr0")
    asm.nop(1)
    asm.br(mod_done)
    asm.nop(2)
    asm.label(f"{label}_msub")
    asm.sub(4, 5, 4)
    asm.nop(4)
    asm.br(mod_lbl)
    asm.nop(2)
    asm.label(mod_done)

    # Read pilot_pol[a4] via direct 4-way byte-lane shift (no loop!)
    asm.mov32_d(320, 6)
    asm.nop(4)
    asm.add(12, 6, 6)           # a6 = cfg + 0x140
    asm.nop(4)
    asm.add(6, 4, 6)            # byte addr
    asm.mov32_d(3, 7)
    asm.mov32_d(0xFFFFFFFC, 8, unsigned=True)
    asm.nop(4)
    asm.band(6, 7)              # byte lane = addr & 3 -> a7
    asm.band(6, 8)              # aligned word addr -> a8
    asm.nop(4)
    asm.mov_d_to_r(0, 8)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=False)  # word containing pilot_pol byte
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl0", cc="pr0")
    asm.nop(1)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl1", cc="pr0")
    asm.nop(1)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl2", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_pld")      # lane 3: byte is already at bits 24..31
    asm.nop(2)
    asm.label(f"{label}_pl0")
    asm.shift(6, 24, 6, logical=True)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl1")
    asm.shift(6, 16, 6, logical=True)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl2")
    asm.shift(6, 8, 6, logical=True)
    asm.nop(2)
    asm.label(f"{label}_pld")
    asm.nop(3)
    asm.shift(6, -24, 14, logical=False)  # a14 = pilot_pol (+1 or -1)

    # Read 4 pilot bins {43, 57, 7, 21} and accumulate P_sum = (a4=pr, a5=pi)
    asm.mov32_d(3, 7)
    asm.nop(4)
    asm.band(13, 7)             # a7 = sym_idx & 3
    asm.nop(4)
    asm.shift(7, 2, 7, logical=True)  # row offset = (sym_idx & 3) * 4
    asm.mov32_d(tbls.ht_psi_tbl, 8)
    asm.nop(4)
    asm.add(8, 7, 8)
    asm.nop(4)
    asm.mov_d_to_r(1, 8)
    asm.nop(2)
    asm.ldw(1, 15, post_inc=False)  # a15 = packed 4x int8 psi row
    asm.mov32_d(0, 4)           # a4 = pr
    asm.mov32_d(0, 5)           # a5 = pi
    asm.mov32_r(tbls.pilot_idx_4_off, 2)
    asm.mov32_d(4, 9)           # 4 pilots
    asm.nop(4)

    pl_lbl = f"{label}_plp"
    pl_done = f"{label}_pldn"
    asm.label(pl_lbl)
    asm.cmp_eq_zero(9, pr=0)
    asm.nop(2)
    asm.br(pl_done, cc="pr0")
    asm.nop(1)
    asm.ldw(2, 6, post_inc=True)  # pilot byte offset
    asm.shift(15, 24, 7, logical=False)
    asm.nop(4)
    asm.add(10, 6, 6)
    asm.shift(7, -24, 7, logical=False)  # a7 = psi (+1 or -1)
    asm.shift(15, -8, 15, logical=True)
    asm.nop(4)
    asm.mov_d_to_r(0, 6)
    asm.mov32_d(0, 8)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=False)
    asm.mac(7, False, 14, False, 8, mode_bits=0)
    asm.nop(4)
    asm.shift(6, 16, 0, logical=False)
    asm.shift(6, -16, 1, logical=False)
    asm.nop(4)
    asm.shift(0, -16, 0, logical=False)
    asm.nop(4)
    asm.mac(0, False, 8, False, 4, mode_bits=0)
    asm.mac(1, False, 8, False, 5, mode_bits=0)
    asm.sub_imm(9, 1, 9)
    asm.nop(4)
    asm.br(pl_lbl)
    asm.nop(2)
    asm.label(pl_done)

    # Normalize (a4=pr, a5=pi) so max(|pr|,|pi|) in [2048, 4095], then lookup inv_sqrt_lut
    asm.shift(4, -31, 6, logical=False)
    asm.shift(5, -31, 7, logical=False)
    asm.mov_a_to_a(0, 4)
    asm.mov_a_to_a(1, 5)
    asm.nop(4)
    asm.bxor(6, 0)
    asm.bxor(7, 1)
    asm.nop(4)
    asm.sub(0, 6, 0)            # |pr|
    asm.sub(1, 7, 1)            # |pi|
    asm.nop(4)
    asm.sub(0, 1, 6)
    asm.nop(4)
    asm.shift(6, -31, 6, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_mx0", cc="pr0")
    asm.nop(1)
    asm.mov_a_to_a(0, 1)
    asm.nop(4)
    asm.label(f"{label}_mx0")
    asm.cmp_eq_zero(0, pr=0)
    asm.nop(2)
    asm.br(f"{label}_def_rot", cc="pr0")
    asm.nop(1)

    asm.mov32_d(2048, 6)
    asm.mov32_d(4095, 7)
    asm.nop(4)
    asm.label(f"{label}_up")
    asm.sub(0, 6, 8)
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br(f"{label}_dn", cc="pr0")
    asm.nop(1)
    asm.shift(0, 1, 0, logical=True)
    asm.shift(4, 1, 4, logical=False)
    asm.shift(5, 1, 5, logical=False)
    asm.nop(4)
    asm.br(f"{label}_up")
    asm.nop(2)

    asm.label(f"{label}_dn")
    asm.sub(7, 0, 8)
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br(f"{label}_norm_ok", cc="pr0")
    asm.nop(1)
    asm.shift(0, -1, 0, logical=True)
    asm.shift(4, -1, 4, logical=False)
    asm.shift(5, -1, 5, logical=False)
    asm.nop(4)
    asm.br(f"{label}_dn")
    asm.nop(2)

    asm.label(f"{label}_norm_ok")
    asm.mov32_d(0, 8)
    asm.nop(4)
    asm.mac(4, False, 4, False, 8, mode_bits=0)
    asm.nop(4)
    asm.mac(5, False, 5, False, 8, mode_bits=0)
    asm.nop(4)
    asm.shift(8, -16, 8, logical=True)
    asm.mov32_d(511, 6)
    asm.nop(4)
    asm.sub(6, 8, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_p2ok", cc="pr0")
    asm.nop(1)
    asm.mov32_d(511, 8)
    asm.nop(4)
    asm.label(f"{label}_p2ok")
    asm.mov32_d(tbls.inv_sqrt_lut, 6)
    asm.shift(8, 1, 7, logical=True)
    asm.nop(4)
    asm.add(6, 7, 6)
    asm.mov32_d(0xFFFFFFFC, 7, unsigned=True)
    asm.nop(4)
    asm.band(6, 7)
    asm.mov32_d(2, 9)
    asm.nop(4)
    asm.band(6, 9)
    asm.mov_d_to_r(0, 7)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=False)
    asm.mov32_d(0xFFFF, 7)
    asm.nop(4)
    asm.cmp_eq_zero(9, pr=0)
    asm.nop(2)
    asm.br(f"{label}_lo16", cc="pr0")
    asm.nop(1)
    asm.shift(6, -16, 6, logical=True)
    asm.nop(4)
    asm.label(f"{label}_lo16")
    asm.band(7, 6)
    asm.mov32_d(0, 0)
    asm.mov32_d(0, 1)
    asm.nop(4)
    asm.mac(4, False, 6, False, 0, mode_bits=0)
    asm.mac(5, False, 6, False, 1, mode_bits=0)
    asm.nop(4)
    asm.shift(0, -11, 0, logical=False)
    asm.shift(1, -11, 1, logical=False)
    asm.nop(4)
    asm.mov32_d(0xFFFF, 7)
    asm.mov32_d(32767, 8)
    asm.mov32_d(-32767, 9)
    asm.nop(4)
    for r_i in (0, 1):
        asm.sub(8, r_i, 6)
        asm.nop(4)
        asm.shift(6, -31, 6, logical=True)
        asm.nop(4)
        asm.cmp_eq_zero(6, pr=0)
        asm.nop(2)
        asm.br(f"{label}_ch_{r_i}", cc="pr0")
        asm.nop(1)
        asm.mov_a_to_a(r_i, 8)
        asm.nop(4)
        asm.label(f"{label}_ch_{r_i}")
        asm.sub(r_i, 9, 6)
        asm.nop(4)
        asm.shift(6, -31, 6, logical=True)
        asm.nop(4)
        asm.cmp_eq_zero(6, pr=0)
        asm.nop(2)
        asm.br(f"{label}_cl_{r_i}", cc="pr0")
        asm.nop(1)
        asm.mov_a_to_a(r_i, 9)
        asm.nop(4)
        asm.label(f"{label}_cl_{r_i}")
    asm.band(7, 0)
    asm.shift(1, 16, 1, logical=True)
    asm.nop(4)
    asm.bor(1, 0)
    asm.nop(4)
    asm.br(f"{label}_apply_rot")
    asm.nop(2)

    asm.label(f"{label}_def_rot")
    asm.mov32_d(32767, 0)
    asm.nop(4)

    asm.label(f"{label}_apply_rot")
    asm.vmova_a0_vc0()
    asm.mov32_r(0x40, "s0")
    asm.mov_d_to_r(0, 10)
    asm.mov_d_to_r(1, 11)
    asm.nop(1)
    asm.vfill(0, "vi8")
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vlddw(0, "vi2", mode="s0", unit=0)
    asm.vlddw(0, "vi3", mode="s0", unit=0)
    asm.nop(1)
    asm.vmpyxp_conj("vi0", "vi8", "vi4")
    asm.vmpyxp_conj("vi1", "vi8", "vi5")
    asm.vmpyxp_conj("vi2", "vi8", "vi6")
    asm.vmpyxp_conj("vi3", "vi8", "vi7")
    asm.nop(1)
    # Optional burst-wide 64-bin SFO derotation: Z * conj(sfo)
    _ld_a(asm, S2A_T_SFO, 0)
    asm.cmp_eq_zero(0, pr=0)
    asm.nop(2)
    asm.br(f"{label}_no_sfo", cc="pr0")
    asm.nop(2)
    asm.mov_d_to_r(0, 0)
    asm.nop(2)
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vlddw(0, "vi2", mode="s0", unit=0)
    asm.vlddw(0, "vi3", mode="s0", unit=0)
    asm.nop(1)
    asm.vmpyxp_conj("vi4", "vi0", "vi4")
    asm.vmpyxp_conj("vi5", "vi1", "vi5")
    asm.vmpyxp_conj("vi6", "vi2", "vi6")
    asm.vmpyxp_conj("vi7", "vi3", "vi7")
    asm.nop(1)
    asm.label(f"{label}_no_sfo")
    asm.vstdw("vi4", 1, mode="s0")
    asm.vstdw("vi5", 1, mode="s0")
    asm.vstdw("vi6", 1, mode="s0")
    asm.vstdw("vi7", 1, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_s2a_gather52(asm: ca.CevaAsm, tbls: S2ATableLayout, label: str = "sub_s2a_gather52") -> None:
    """
    Leaf: gather 52 HT-MF data tones from Z_rot (`a0`, 256 B) into contiguous `a1` (256 B),
    zeroing trailing slots 52..63 so SIMD demap stays completely branch-free.
    """
    asm.label(label)
    asm.mov_d_to_r(1, 1)
    asm.mov32_r(tbls.data_idx_52_off, 2)
    asm.mov32_d(12, 7)                  # 13 quads = 52 bins
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(4)
    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.ldw(2, 4, post_inc=True)
    asm.ldw(2, 5, post_inc=True)
    asm.ldw(2, 6, post_inc=True)
    asm.ldw(2, 7, post_inc=True)
    asm.nop(4)
    asm.pkt(ca.enc_add(0, 4, 4, unit=0), ca.enc_add(0, 5, 5, unit=1))
    asm.pkt(ca.enc_add(0, 6, 6, unit=0), ca.enc_add(0, 7, 7, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(3, 4)
    asm.mov_d_to_r(4, 5)
    asm.mov_d_to_r(5, 6)
    asm.mov_d_to_r(6, 7)
    asm.nop(2)
    asm.pkt(ca.enc_ldw(3, 4, post_inc=False, unit=0), ca.enc_ldw(4, 5, post_inc=False, unit=1))
    asm.pkt(ca.enc_ldw(5, 6, post_inc=False, unit=0), ca.enc_ldw(6, 7, post_inc=False, unit=1))
    asm.nop(4)
    asm.stw(4, 1, post_inc=True)
    asm.stw(5, 1, post_inc=True)
    asm.stw(6, 1, post_inc=True)
    asm.label(endl)
    asm.stw(7, 1, post_inc=True)
    asm.nop(2)
    # Zero trailing 12 bins (52..63): 3 iterations x 4 stw
    asm.mov32_d(0, 4)
    asm.mov32_d(2, 7)
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(4)
    z_end = f"{label}_zend"
    asm.bkrep(z_end)
    asm.stw(4, 1, post_inc=True)
    asm.stw(4, 1, post_inc=True)
    asm.stw(4, 1, post_inc=True)
    asm.label(z_end)
    asm.stw(4, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_s2a_demap_qpsk(asm: ca.CevaAsm, label: str = "sub_s2a_demap_qpsk") -> None:
    """
    Leaf: QPSK soft-LLR demapper for 52 gathered tones (104 LLRs/sym).
    Uses branchless SIMD [-7, +7] clamp + branch-free SQ.bkrep pack4/int8 packing.
    Inputs:
      a0 = gathered_dmem (256 B: 52 tones + 12 zeroed)
      a1 = llr_out_dmem  (52 B pack4 or 104 B int8)
      a2 = cfg_dmem      (falcon_s2a_llr_cfg_t)
      a3 = llr_fmt       (1 = pack4, 2 = int8)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    asm.mov_a_to_a(10, 0)       # gathered
    asm.mov_a_to_a(11, 1)       # out
    asm.mov_a_to_a(12, 2)       # cfg
    asm.mov_a_to_a(13, 3)       # llr_fmt
    asm.nop(4)

    # Load q_gain_q15 (+0x08) and q_rshift (+0x0c)
    asm.add_imm(12, 8, 4)
    asm.nop(4)
    asm.mov_d_to_r(0, 4)
    asm.nop(2)
    asm.ldw(0, 0, post_inc=True)   # a0 = q_gain_q15
    asm.ldw(0, 4, post_inc=False)  # a4 = q_rshift (may be negative or >= 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi8")            # vi8 = {q_gain_q15, 0}

    # Broadcast 0x00070007 into vi10 for branchless SIMD [-7, +7] clamp
    asm.mov32_d(0x00070007, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi10")           # vi10 = {7, 7}
    asm.vmovi(-15, 2)              # vc2 = -15

    # Compute rounding bias rnd = (q_rshift > 0) ? (1 << (q_rshift - 1)) : 0
    asm.mov32_d(0, 6)
    asm.sub_imm(4, 1, 5)           # a5 = q_rshift - 1 (neg iff q_rshift <= 0)
    asm.nop(4)
    asm.shift(5, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_do_r", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_nr")
    asm.nop(2)
    asm.label(f"{label}_do_r")
    asm.mov32_d(1, 6)
    asm.nop(4)
    asm.label(f"{label}_rlp")
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_nr", cc="pr0")
    asm.nop(1)
    asm.shift(6, 1, 6, logical=True)
    asm.sub_imm(5, 1, 5)
    asm.nop(4)
    asm.br(f"{label}_rlp")
    asm.nop(2)
    asm.label(f"{label}_nr")
    asm.mov32_d(0xFFFF, 7)
    asm.nop(4)
    asm.shift(6, 16, 0, logical=True)
    asm.band(7, 6)
    asm.nop(4)
    asm.bor(6, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi9")            # vi9 = {rnd, rnd}
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.sub(0, 4, 0)               # a0 = -q_rshift
    asm.nop(4)
    asm.vmova_a0_vc0()             # vc0 = -q_rshift
    asm.mov_d_to_r(0, 10)
    asm.mov32_r(S2A_LLR_TMP, 1)
    asm.nop(2)

    # SIMD scale + rounded shift + branchless [-7, +7] clamp -> S2A_LLR_TMP
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vlddw(0, "vi2", mode="s0", unit=0)
    asm.vlddw(0, "vi3", mode="s0", unit=0)
    asm.nop(1)
    asm.vmpyxp_conj("vi0", "vi8", "vi4")
    asm.vmpyxp_conj("vi1", "vi8", "vi5")
    asm.vmpyxp_conj("vi2", "vi8", "vi6")
    asm.vmpyxp_conj("vi3", "vi8", "vi7")
    asm.nop(2)
    asm.vadd16("vi4", "vi9", "vi4")
    asm.vadd16("vi5", "vi9", "vi5")
    asm.vadd16("vi6", "vi9", "vi6")
    asm.vadd16("vi7", "vi9", "vi7")
    asm.vshiftw("vi4", 0, "vi4", logical=False)
    asm.vshiftw("vi5", 0, "vi5", logical=False)
    asm.vshiftw("vi6", 0, "vi6", logical=False)
    asm.vshiftw("vi7", 0, "vi7", logical=False)
    # Upper clamp min(v, 7): d = v - 7; m = d >> 15; d &= m; v = 7 + d
    for k in range(4):
        asm.vsub16(f"vi{4+k}", "vi10", f"vo{k}")
    for k in range(4):
        asm.vshiftw(f"vo{k}", 2, f"vi{k}", logical=False)
    for k in range(4):
        asm.vand(f"vo{k}", f"vi{k}", f"vo{k}")
    for k in range(4):
        asm.vadd16("vi10", f"vo{k}", f"vi{4+k}")
    # Lower clamp max(v, -7): d = v + 7; m = d >> 15; d &= m; v = v - d
    for k in range(4):
        asm.vadd16(f"vi{4+k}", "vi10", f"vo{k}")
    for k in range(4):
        asm.vshiftw(f"vo{k}", 2, f"vi{k}", logical=False)
    for k in range(4):
        asm.vand(f"vo{k}", f"vi{k}", f"vo{k}")
    for k in range(4):
        asm.vsub16(f"vi{4+k}", f"vo{k}", f"vi{4+k}")
    asm.nop(2)
    asm.vstdw("vi4", 1, mode="s0")
    asm.vstdw("vi5", 1, mode="s0")
    asm.vstdw("vi6", 1, mode="s0")
    asm.vstdw("vi7", 1, mode="s0")
    asm.nop(2)

    # Branch-free SQ.bkrep packing of already-clamped [-7..+7] {I, Q} int16 words
    asm.mov32_r(S2A_LLR_TMP, 0)
    asm.mov_d_to_r(1, 11)
    asm.mov32_d(1, 14)
    asm.nop(4)
    asm.sub(13, 14, 14)
    asm.nop(4)
    asm.cmp_eq_zero(14, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pk4", cc="pr0")
    asm.nop(2)

    # int8: 26 iters x 2 tones -> 1 word (4 bytes) = 104 bytes
    asm.mov32_d(25, 9)
    asm.mov32_d(0xFF, 12)
    asm.mov32_d(0xFF00, 13)
    asm.mov32_d(0xFF000000, 14, unsigned=True)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_i8 = f"{label}_i8e"
    asm.bkrep(end_i8)
    asm.ldw(0, 4, post_inc=True)        # w0 = {Q0, I0}
    asm.ldw(0, 5, post_inc=True)        # w1 = {Q1, I1}
    asm.nop(4)
    asm.mov_a_to_a(6, 4)
    asm.mov_a_to_a(7, 5)
    asm.shift(4, -8, 8, logical=True)
    asm.shift(5, 8, 15, logical=True)
    asm.nop(4)
    asm.band(12, 6)                     # I0 & 0xFF
    asm.band(12, 7)                     # I1 & 0xFF
    asm.band(13, 8)                     # (Q0 & 0xFF) << 8
    asm.band(14, 15)                    # (Q1 & 0xFF) << 24
    asm.nop(4)
    asm.shift(7, 16, 7, logical=True)   # (I1 & 0xFF) << 16
    asm.bor(8, 6)                       # lo16
    asm.nop(4)
    asm.bor(15, 7)                      # hi16
    asm.nop(4)
    asm.bor(7, 6)
    asm.nop(4)
    asm.label(end_i8)
    asm.stw(6, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)

    # pack4: 13 iters x 4 tones -> 1 word (8 nibbles = 4 bytes) = 52 bytes
    asm.label(f"{label}_pk4")
    asm.mov32_d(12, 9)
    asm.mov32_d(0x0F, 12)
    asm.mov32_d(0xF0, 13)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_p4 = f"{label}_p4e"
    asm.bkrep(end_p4)
    asm.ldw(0, 4, post_inc=True)        # w0
    asm.ldw(0, 5, post_inc=True)        # w1
    asm.ldw(0, 6, post_inc=True)        # w2
    asm.ldw(0, 7, post_inc=True)        # w3
    asm.nop(4)
    asm.shift(4, -12, 8,  logical=True)
    asm.shift(5, -12, 9,  logical=True)
    asm.shift(6, -12, 10, logical=True)
    asm.shift(7, -12, 11, logical=True)
    asm.band(12, 4)
    asm.band(12, 5)
    asm.band(12, 6)
    asm.band(12, 7)
    asm.band(13, 8)
    asm.band(13, 9)
    asm.band(13, 10)
    asm.band(13, 11)
    asm.nop(1)
    asm.bor(8, 4)
    asm.bor(9, 5)
    asm.bor(10, 6)
    asm.bor(11, 7)
    asm.nop(2)
    asm.shift(5, 8,  5, logical=True)
    asm.shift(6, 16, 6, logical=True)
    asm.shift(7, 24, 7, logical=True)
    asm.nop(4)
    asm.bor(5, 4)
    asm.bor(7, 6)
    asm.nop(4)
    asm.bor(6, 4)
    asm.nop(4)
    asm.label(end_p4)
    asm.stw(4, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_s2a_demap_qam16_clean(asm: ca.CevaAsm, label: str = "sub_s2a_demap_qam16") -> None:
    """
    Leaf: 16-QAM max-log soft-LLR demapper for 52 gathered tones (208 LLRs/sym).
    Exact branchless SIMD + branchless [-7, +7] clamp + branch-free SQ.bkrep packing.
    Inputs:
      a0 = gathered_dmem (256 B)
      a1 = llr_out_dmem  (104 B pack4 or 208 B int8)
      a2 = cfg_dmem      (falcon_s2a_llr_cfg_t; +0x40 = bnd_iq[128])
      a3 = llr_fmt       (1 = pack4, 2 = int8)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    asm.mov_a_to_a(10, 0)
    asm.mov_a_to_a(11, 1)
    asm.mov_a_to_a(12, 2)
    asm.mov_a_to_a(13, 3)
    asm.nop(4)

    asm.add_imm(12, 8, 4)
    asm.nop(4)
    asm.mov_d_to_r(0, 4)
    asm.nop(2)
    asm.ldw(0, 0, post_inc=True)   # a0 = q_gain_q15
    asm.ldw(0, 4, post_inc=False)  # a4 = frac (>= 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi11")           # vi11 = {q_gain_q15, 0}

    asm.mov32_d(0x00070007, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vo0")            # vo0 = {7, 7}

    asm.mov32_d(0, 6)
    asm.sub_imm(4, 1, 5)
    asm.nop(4)
    asm.shift(5, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_do_r", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_nr")
    asm.nop(2)
    asm.label(f"{label}_do_r")
    asm.mov32_d(1, 6)
    asm.nop(4)
    asm.label(f"{label}_rlp")
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_nr", cc="pr0")
    asm.nop(1)
    asm.shift(6, 1, 6, logical=True)
    asm.sub_imm(5, 1, 5)
    asm.nop(4)
    asm.br(f"{label}_rlp")
    asm.nop(2)
    asm.label(f"{label}_nr")
    asm.mov32_d(0xFFFF, 7)
    asm.nop(4)
    asm.shift(6, 16, 0, logical=True)
    asm.band(7, 6)
    asm.nop(4)
    asm.bor(6, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi10")           # vi10 = {rnd, rnd}
    asm.mov32_d(0xFFFFFFFF, 0, unsigned=True)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi8")            # vi8 = all 1s (-1)
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.sub(0, 4, 0)               # a0 = -frac
    asm.nop(4)
    asm.vmova_a0_vc0()             # vc0 = -frac
    asm.vmovi(-15, 2)              # vc2 = -15

    asm.mov_d_to_r(0, 10)          # r0 = gathered
    asm.add_imm(12, 64, 5)         # cfg + 0x40 = bnd_iq
    asm.nop(4)
    asm.mov_d_to_r(1, 5)           # r1 = bnd_iq
    asm.mov32_r(S2A_LLR_TMP, 2)    # r2 = l_msb (256 B)
    asm.mov32_r(S2A_LLR_TMP2, 3)   # r3 = l_lsb (256 B)
    asm.mov32_d(3, 7)
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(4)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi9", mode="s0", unit=1))
    asm.vmpyxp_conj("vi0", "vi11", "vi1")                    # w
    asm.nop(4)
    asm.vshiftw("vi1", 2, "vi2", logical=False)              # vi2 = sgn(w)
    asm.nop(2)
    asm.vxor("vi1", "vi2", "vi3")
    asm.nop(1)
    asm.vsub16("vi3", "vi2", "vi3")                          # vi3 = |w|
    asm.nop(2)
    asm.vsub16("vi9", "vi3", "vi4")                          # vi4 = bnd - |w| = l_lsb_q
    asm.vsub16("vi3", "vi9", "vi5")                          # vi5 = x = |w| - bnd
    asm.nop(1)
    asm.vadd16("vi4", "vi10", "vi4")                         # l_lsb_q + rnd
    asm.vshiftw("vi5", 2, "vi6", logical=False)              # sgn(x)
    asm.nop(1)
    asm.vshiftw("vi4", 0, "vi4", logical=False)              # l_lsb >> frac
    asm.vxor("vi6", "vi8", "vi6")                            # ~sgn(x)
    asm.nop(1)
    asm.vsub16("vi4", "vo0", "vo1")                          # clamp l_lsb upper step 1
    asm.vand("vi5", "vi6", "vi5")                            # excess = max(0, |w| - bnd)
    asm.nop(1)
    asm.vshiftw("vo1", 2, "vo2", logical=False)              # clamp l_lsb upper step 2
    asm.vshiftw("vi5", 0, "vi5", logical=False)              # excess >> frac (overflow-proof!)
    asm.vshiftw("vi1", 0, "vi1", logical=False)              # w >> frac (overflow-proof!)
    asm.vand("vo1", "vo2", "vo1")                            # clamp l_lsb upper step 3
    asm.vxor("vi5", "vi2", "vi5")                            # excess_sh ^ sgn(w)
    asm.nop(1)
    asm.vadd16("vo0", "vo1", "vi4")                          # l_lsb = min(l_lsb, 7)
    asm.vsub16("vi5", "vi2", "vi5")                          # signed_excess_sh
    asm.nop(1)
    asm.vadd16("vi4", "vo0", "vo1")                          # clamp l_lsb lower step 1
    asm.vadd16("vi1", "vi5", "vi5")                          # l_msb = w_sh + signed_excess_sh (exact, no wrap!)
    asm.nop(1)
    asm.vshiftw("vo1", 2, "vo2", logical=False)              # clamp l_lsb lower step 2
    asm.vsub16("vi5", "vo0", "vi7")                          # clamp l_msb upper step 1
    asm.nop(1)
    asm.vand("vo1", "vo2", "vo1")                            # clamp l_lsb lower step 3
    asm.vshiftw("vi7", 2, "vo3", logical=False)              # clamp l_msb upper step 2
    asm.nop(1)
    asm.vsub16("vi4", "vo1", "vi4")                          # l_lsb = max(l_lsb, -7)
    asm.vand("vi7", "vo3", "vi7")                            # clamp l_msb upper step 3
    asm.vstdw("vi4", 3, mode="s0")                           # store clamped l_lsb
    asm.nop(1)
    asm.vadd16("vo0", "vi7", "vi5")                          # l_msb = min(l_msb, 7)
    asm.nop(2)
    asm.vadd16("vi5", "vo0", "vi7")                          # clamp l_msb lower step 1
    asm.nop(2)
    asm.vshiftw("vi7", 2, "vo3", logical=False)              # clamp l_msb lower step 2
    asm.nop(2)
    asm.vand("vi7", "vo3", "vi7")                            # clamp l_msb lower step 3
    asm.nop(2)
    asm.vsub16("vi5", "vi7", "vi5")                          # l_msb = max(l_msb, -7)
    asm.nop(2)
    asm.label(endl)
    asm.vstdw("vi5", 2, mode="s0")                           # store clamped l_msb
    asm.nop(2)

    # Branch-free SQ.bkrep interleave+pack: [m_re, l_re, m_im, l_im]
    asm.mov32_r(S2A_LLR_TMP, 0)    # r0 = l_msb
    asm.mov32_r(S2A_LLR_TMP2, 2)   # r2 = l_lsb
    asm.mov_d_to_r(1, 11)          # r1 = out
    asm.mov32_d(1, 14)
    asm.nop(4)
    asm.sub(13, 14, 14)
    asm.nop(4)
    asm.cmp_eq_zero(14, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pk4", cc="pr0")
    asm.nop(2)

    # int8: 52 iters x 1 tone -> 1 word (4 bytes) = 208 bytes
    asm.mov32_d(51, 9)
    asm.mov32_d(0x000000FF, 12)
    asm.mov32_d(0x00FF0000, 13)
    asm.mov32_d(0xFF000000, 14, unsigned=True)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_i8 = f"{label}_i8e"
    asm.bkrep(end_i8)
    asm.ldw(0, 4, post_inc=True)        # m = {m_im, m_re}
    asm.ldw(2, 5, post_inc=True)        # l = {l_im, l_re}
    asm.nop(4)
    asm.mov_a_to_a(6, 4)
    asm.mov_a_to_a(7, 5)
    asm.shift(5, 8, 8, logical=True)
    asm.nop(4)
    asm.band(12, 6)                     # m_re
    asm.band(13, 4)                     # m_im << 16
    asm.band(12, 7)                     # l_re
    asm.band(14, 8)                     # l_im << 24
    asm.nop(4)
    asm.shift(7, 8, 7, logical=True)    # l_re << 8
    asm.bor(4, 6)
    asm.nop(4)
    asm.bor(8, 7)
    asm.nop(4)
    asm.bor(7, 6)
    asm.nop(4)
    asm.label(end_i8)
    asm.stw(6, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)

    # pack4: 26 iters x 2 tones -> 1 word (8 nibbles = 4 bytes) = 104 bytes
    asm.label(f"{label}_pk4")
    asm.mov32_d(25, 9)
    asm.mov32_d(0x000F, 12)
    asm.mov32_d(0x0F00, 13)
    asm.mov32_d(0xF000, 14)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_p4 = f"{label}_p4e"
    asm.bkrep(end_p4)
    asm.ldw(0, 4, post_inc=True)        # m0
    asm.ldw(2, 5, post_inc=True)        # l0
    asm.ldw(0, 6, post_inc=True)        # m1
    asm.ldw(2, 7, post_inc=True)        # l1
    asm.nop(4)
    asm.shift(4, -8, 8,  logical=True)  # m0_im -> 8..11
    asm.shift(5, -4, 9,  logical=True)  # l0_im -> 12..15
    asm.shift(6, -8, 10, logical=True)  # m1_im -> 8..11
    asm.shift(7, -4, 11, logical=True)  # l1_im -> 12..15
    asm.band(12, 4)
    asm.band(12, 5)
    asm.band(12, 6)
    asm.band(12, 7)
    asm.band(13, 8)
    asm.band(14, 9)
    asm.band(13, 10)
    asm.band(14, 11)
    asm.shift(5, 4, 5, logical=True)    # l0_re -> 4..7
    asm.shift(7, 4, 7, logical=True)    # l1_re -> 4..7
    asm.bor(8, 4)
    asm.bor(10, 6)
    asm.nop(2)
    asm.bor(9, 5)
    asm.bor(11, 7)
    asm.nop(3)
    asm.bor(5, 4)
    asm.bor(7, 6)
    asm.nop(4)
    asm.shift(6, 16, 6, logical=True)
    asm.nop(4)
    asm.bor(6, 4)
    asm.nop(4)
    asm.label(end_p4)
    asm.stw(4, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# ---- Top-level Depth-0 Dispatch Handlers (OP 33, OP 34, OP 35) ----

def emit_op_fft64_4ant(asm: ca.CevaAsm, tbls: S2ATableLayout, mbox_a0: int, r4_w16_tw_addr: int) -> None:
    """OP 33: FALCON_DSP_OP_FFT64_4ANT (depth 0 -> cmd_done)."""
    asm.label("do_fft64_4ant")
    _reload_mbox(asm, mbox_a0)
    _st_a(asm, S2A_T_IN, 0)
    _st_a(asm, S2A_T_OUT, 1)
    _st_a(asm, S2A_T_CFO, 2)
    _st_a(asm, S2A_T_FLAGS, 3)

    # Check bit 8 (cp_strip_4x4)
    asm.mov32_d(0x100, 4)
    asm.nop(4)
    asm.band(3, 4)
    asm.nop(4)
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br("s2a_f_direct", cc="pr0")
    asm.nop(2)

    # cp_strip_4x4: copy from raw_base -> S2A_FFT_SCR_A
    _ld_a(asm, S2A_T_IN, 0)
    asm.mov32_d(S2A_FFT_SCR_A, 1)
    _ld_a(asm, S2A_T_FLAGS, 3)
    asm.shift(3, -12, 2, logical=True)
    asm.shift(3, -9, 4, logical=True)
    asm.mov32_d(3, 5)
    asm.nop(4)
    asm.shift(2, 4, 2, logical=True)     # ant_stride_bytes = (flags>>12)*16
    asm.band(5, 4)
    asm.nop(4)
    asm.shift(4, 2, 3, logical=True)     # sub_off_bytes = ((flags>>9)&3)*4
    asm.nop(4)
    asm.call_label("sub_s2a_cp_strip_4x4")
    asm.nop(2)
    asm.mov32_d(S2A_FFT_SCR_A, 0)
    asm.nop(4)
    _st_a(asm, S2A_T_IN, 0)
    asm.br("s2a_f_shcfo")
    asm.nop(2)

    asm.label("s2a_f_direct")
    asm.label("s2a_f_shcfo")
    _ld_a(asm, S2A_T_FLAGS, 3)
    _ld_a(asm, S2A_T_CFO, 1)
    asm.mov32_d(7, 4)
    asm.nop(4)
    asm.band(3, 4)
    asm.nop(4)
    asm.bor(1, 4)
    asm.nop(4)
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br("s2a_f_t1", cc="pr0")
    asm.nop(2)
    _ld_a(asm, S2A_T_IN, 0)
    _ld_a(asm, S2A_T_CFO, 1)
    _ld_a(asm, S2A_T_FLAGS, 3)
    asm.mov32_d(7, 2)
    asm.nop(4)
    asm.band(3, 2)
    asm.nop(4)
    asm.call_label("sub_s2a_shift_cfo_16x64")
    asm.nop(2)

    # 1. Transpose 16 x 64 -> 64 x 16 (S2A_T_IN -> S2A_FFT_SCR_B)
    asm.label("s2a_f_t1")
    _ld_a(asm, S2A_T_IN, 0)
    asm.mov32_d(S2A_FFT_SCR_B, 1)
    asm.mov32_d(1, 2)
    asm.mov32_d(4, 3)
    asm.mov32_d(256, 4)
    asm.mov32_d(64, 5)
    asm.nop(4)
    asm.call_label("sub_transpose_vtrans")
    asm.nop(2)

    # 2. Radix-4 Stage 0+1 (/2): S2A_FFT_SCR_B -> S2A_FFT_SCR_A
    asm.mov32_d(S2A_FFT_SCR_B, 0)
    asm.mov32_d(S2A_FFT_SCR_A, 1)
    asm.mov32_d(tbls.r4_64_bitrev, 2)
    asm.mov32_d(16, 3)
    asm.nop(4)
    asm.call_label("sub_r4_64_s0_v1")
    asm.nop(2)

    # 3. Radix-4 Stage 2+3 (/2): in-place S2A_FFT_SCR_A
    asm.mov32_d(S2A_FFT_SCR_A, 0)
    asm.mov32_d(4, 1)
    asm.mov32_d(r4_w16_tw_addr, 2)
    asm.nop(4)
    asm.call_label("sub_r4_64_s2_v1")
    asm.nop(2)

    # 4. Radix-4 Stage 4+5 (/2): in-place S2A_FFT_SCR_A
    asm.mov32_d(S2A_FFT_SCR_A, 0)
    asm.mov32_d(1, 1)
    asm.mov32_d(tbls.r4_w64_tw, 2)
    asm.nop(4)
    asm.call_label("sub_r4_64_s4_v1")
    asm.nop(2)

    # 5. Transpose 64 x 16 -> 16 x 64 (S2A_FFT_SCR_A -> S2A_T_OUT)
    asm.mov32_d(S2A_FFT_SCR_A, 0)
    _ld_a(asm, S2A_T_OUT, 1)
    asm.mov32_d(4, 2)
    asm.mov32_d(1, 3)
    asm.mov32_d(64, 4)
    asm.mov32_d(256, 5)
    asm.nop(4)
    asm.call_label("sub_transpose_vtrans")
    asm.nop(2)

    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)


def emit_op_mrc4(asm: ca.CevaAsm, mbox_a0: int) -> None:
    """OP 34: FALCON_DSP_OP_MRC4 (depth 0 -> cmd_done)."""
    asm.label("do_mrc4")
    _reload_mbox(asm, mbox_a0)
    asm.cmp_eq_zero(3, pr=0)
    asm.nop(2)
    asm.br("s2a_mrc_done", cc="pr0")
    asm.nop(2)
    asm.call_label("sub_s2a_mrc4")
    asm.nop(2)
    asm.label("s2a_mrc_done")
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)


def emit_sub_s2a_cpe_demap_qpsk(
    asm: ca.CevaAsm,
    tbls: S2ATableLayout,
    label: str = "sub_s2a_cpe_demap_qpsk",
) -> None:
    """
    Fused depth-1 leaf for QPSK (MCS 1/2): pilot CPE derotation + QPSK scaling +
    branchless SIMD [-7, +7] clamp + combined gather52+pack4/int8 in ONE call across
    all n_syms symbols (caches vi8/vi9/vi10 and vc2 outside the symbol loop!).
    Inputs:
      a0 = z_in_dmem    (n_syms * 256 B)
      a1 = llr_out_dmem (n_syms * 52 B pack4 or 104 B int8)
      a2 = cfg_dmem     (falcon_s2a_llr_cfg_t)
      a3 = (sym_idx0 << 8) | (n_syms & 0xff)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    _st_a(asm, S2A_T_IN, 0)
    _st_a(asm, S2A_T_OUT, 1)
    _st_a(asm, S2A_T_CFG, 2)
    asm.shift(3, -8, 4, logical=True)
    asm.mov32_d(0xFF, 5)
    asm.nop(4)
    asm.band(3, 5)
    asm.nop(4)
    _st_a(asm, S2A_T_SYM, 4)
    _st_a(asm, S2A_T_REM, 5)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_done", cc="pr0")
    asm.nop(2)

    # Load llr_fmt (+0x04), q_gain_q15 (+0x08), q_rshift (+0x0c), pilot_base (+0x10), ext_rot (+0x14), sfo (+0x18)
    asm.add_imm(2, 4, 4)
    asm.nop(4)
    asm.mov_d_to_r(0, 4)
    asm.nop(2)
    asm.ldw(0, 7, post_inc=True)     # llr_fmt
    asm.ldw(0, 0, post_inc=True)     # q_gain_q15
    asm.ldw(0, 4, post_inc=True)     # q_rshift
    asm.ldw(0, 8, post_inc=True)     # pilot_base
    asm.ldw(0, 9, post_inc=True)     # ext_rot_addr
    asm.ldw(0, 10, post_inc=False)   # sfo_addr
    asm.nop(4)
    _st_a(asm, S2A_T_FMT, 7)
    _st_a(asm, S2A_T_PBASE, 8)
    _st_a(asm, S2A_T_EXTROT, 9)
    _st_a(asm, S2A_T_SFO, 10)
    asm.mov32_d(52, 9)
    asm.mov32_d(1, 10)
    asm.nop(4)
    asm.sub(7, 10, 10)
    asm.nop(4)
    asm.cmp_eq_zero(10, pr=0)
    asm.nop(2)
    asm.br(f"{label}_st52", cc="pr0")
    asm.nop(1)
    asm.shift(9, 1, 9, logical=True)
    asm.nop(4)
    asm.label(f"{label}_st52")
    _st_a(asm, S2A_T_STRIDE, 9)

    # Cache vi8 = {q_gain_q15, 0}, vi10 = {7, 7}, vi9 = {rnd, rnd}, S2A_T_RSH = -q_rshift, vc2 = -15
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi8")
    asm.mov32_d(0x00070007, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi10")
    asm.vmovi(-15, 2)

    asm.mov32_d(0, 6)
    asm.sub_imm(4, 1, 5)
    asm.nop(4)
    asm.shift(5, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_do_r", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_nr")
    asm.nop(2)
    asm.label(f"{label}_do_r")
    asm.mov32_d(1, 6)
    asm.nop(4)
    asm.label(f"{label}_rlp")
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_nr", cc="pr0")
    asm.nop(1)
    asm.shift(6, 1, 6, logical=True)
    asm.sub_imm(5, 1, 5)
    asm.nop(4)
    asm.br(f"{label}_rlp")
    asm.nop(2)
    asm.label(f"{label}_nr")
    asm.mov32_d(0xFFFF, 7)
    asm.nop(4)
    asm.shift(6, 16, 0, logical=True)
    asm.band(7, 6)
    asm.nop(4)
    asm.bor(6, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi9")
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.sub(0, 4, 0)
    asm.nop(4)
    _st_a(asm, S2A_T_RSH, 0)

    # --- Per-symbol fused loop ---
    asm.label(f"{label}_syml")
    _ld_a(asm, S2A_T_IN, 10)         # a10 = z_in
    _ld_a(asm, S2A_T_CFG, 12)        # a12 = cfg
    _ld_a(asm, S2A_T_SYM, 13)        # a13 = sym_idx
    _ld_a(asm, S2A_T_EXTROT, 5)      # a5 = ext_rot_addr
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_int_cpe", cc="pr0")
    asm.nop(2)
    # Fast external-CPE path: a0 = *(uint32_t*)(ext_rot_addr + sym_idx * 4)
    asm.shift(13, 2, 7, logical=True)
    asm.nop(4)
    asm.add(5, 7, 5)
    asm.nop(4)
    asm.mov_d_to_r(0, 5)
    asm.nop(2)
    asm.ldw(0, 0, post_inc=False)
    asm.nop(4)
    asm.br(f"{label}_apply")
    asm.nop(2)

    asm.label(f"{label}_int_cpe")
    _ld_a(asm, S2A_T_PBASE, 4)       # a4 = pilot_base
    asm.add(4, 13, 4)
    asm.mov32_d(127, 5)
    asm.nop(4)
    asm.label(f"{label}_mod")
    asm.sub(4, 5, 6)
    asm.nop(4)
    asm.shift(6, -31, 6, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_msub", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_mdone")
    asm.nop(2)
    asm.label(f"{label}_msub")
    asm.sub(4, 5, 4)
    asm.nop(4)
    asm.br(f"{label}_mod")
    asm.nop(2)
    asm.label(f"{label}_mdone")

    # Direct 4-way byte load pilot_pol[a4]
    asm.mov32_d(320, 6)
    asm.nop(4)
    asm.add(12, 6, 6)
    asm.nop(4)
    asm.add(6, 4, 6)
    asm.mov32_d(3, 7)
    asm.mov32_d(0xFFFFFFFC, 8, unsigned=True)
    asm.nop(4)
    asm.band(6, 7)
    asm.band(6, 8)
    asm.nop(4)
    asm.mov_d_to_r(0, 8)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=False)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl0", cc="pr0")
    asm.nop(1)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl1", cc="pr0")
    asm.nop(1)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl2", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl0")
    asm.shift(6, 24, 6, logical=True)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl1")
    asm.shift(6, 16, 6, logical=True)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl2")
    asm.shift(6, 8, 6, logical=True)
    asm.nop(2)
    asm.label(f"{label}_pld")
    asm.nop(3)
    asm.shift(6, -24, 14, logical=False)   # a14 = pilot_pol (+1 or -1)

    # Unrolled 4-pilot accumulation: P_sum = (a4=pr, a5=pi)
    asm.mov32_d(3, 7)
    asm.nop(4)
    asm.band(13, 7)
    asm.nop(4)
    asm.shift(7, 2, 7, logical=True)
    asm.mov32_d(tbls.ht_psi_tbl, 8)
    asm.nop(4)
    asm.add(8, 7, 8)
    asm.nop(4)
    asm.mov_d_to_r(1, 8)
    asm.mov32_r(tbls.pilot_idx_4_off, 2)
    asm.nop(2)
    asm.ldw(1, 15, post_inc=False)         # packed 4x int8 psi row
    asm.ldw(2, 0, post_inc=True)           # off0
    asm.ldw(2, 1, post_inc=True)           # off1
    asm.ldw(2, 2, post_inc=True)           # off2
    asm.ldw(2, 3, post_inc=False)          # off3
    asm.nop(4)
    asm.pkt(ca.enc_add(10, 0, 0, unit=0), ca.enc_add(10, 1, 1, unit=1))
    asm.pkt(ca.enc_add(10, 2, 2, unit=0), ca.enc_add(10, 3, 3, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(3, 0)
    asm.mov_d_to_r(4, 1)
    asm.mov_d_to_r(5, 2)
    asm.mov_d_to_r(6, 3)
    asm.mov32_d(0, 4)                      # pr = 0
    asm.mov32_d(0, 5)                      # pi = 0
    asm.pkt(ca.enc_ldw(3, 0, post_inc=False, unit=0), ca.enc_ldw(4, 1, post_inc=False, unit=1))
    asm.pkt(ca.enc_ldw(5, 2, post_inc=False, unit=0), ca.enc_ldw(6, 3, post_inc=False, unit=1))
    asm.nop(4)
    for pi_i in range(4):
        asm.shift(15, 24 - pi_i * 8, 7, logical=False) if pi_i < 3 else asm.mov_a_to_a(7, 15)
        asm.shift(pi_i, 16, 8, logical=False)
        asm.shift(pi_i, -16, 9, logical=False)
        asm.nop(4)
        asm.shift(7, -24, 7, logical=False) if pi_i > 0 else asm.shift(7, -24, 7, logical=False)
        asm.shift(8, -16, 8, logical=False)
        asm.mov32_d(0, 6)
        asm.nop(4)
        asm.mac(7, False, 14, False, 6, mode_bits=0)
        asm.nop(4)
        asm.mac(8, False, 6, False, 4, mode_bits=0)
        asm.mac(9, False, 6, False, 5, mode_bits=0)
    asm.nop(4)

    # Normalize (a4=pr, a5=pi) -> inv_sqrt_lut -> rot in a0
    asm.shift(4, -31, 6, logical=False)
    asm.shift(5, -31, 7, logical=False)
    asm.mov_a_to_a(0, 4)
    asm.mov_a_to_a(1, 5)
    asm.nop(4)
    asm.bxor(6, 0)
    asm.bxor(7, 1)
    asm.nop(4)
    asm.sub(0, 6, 0)
    asm.sub(1, 7, 1)
    asm.nop(4)
    asm.sub(0, 1, 6)
    asm.nop(4)
    asm.shift(6, -31, 6, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_mx0", cc="pr0")
    asm.nop(1)
    asm.mov_a_to_a(0, 1)
    asm.nop(4)
    asm.label(f"{label}_mx0")
    asm.cmp_eq_zero(0, pr=0)
    asm.nop(2)
    asm.br(f"{label}_def_rot", cc="pr0")
    asm.nop(1)

    asm.mov32_d(2048, 6)
    asm.mov32_d(4095, 7)
    asm.nop(4)
    asm.label(f"{label}_up")
    asm.sub(0, 6, 8)
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br(f"{label}_dn", cc="pr0")
    asm.nop(1)
    asm.shift(0, 1, 0, logical=True)
    asm.shift(4, 1, 4, logical=False)
    asm.shift(5, 1, 5, logical=False)
    asm.nop(4)
    asm.br(f"{label}_up")
    asm.nop(2)

    asm.label(f"{label}_dn")
    asm.sub(7, 0, 8)
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br(f"{label}_norm_ok", cc="pr0")
    asm.nop(1)
    asm.shift(0, -1, 0, logical=True)
    asm.shift(4, -1, 4, logical=False)
    asm.shift(5, -1, 5, logical=False)
    asm.nop(4)
    asm.br(f"{label}_dn")
    asm.nop(2)

    asm.label(f"{label}_norm_ok")
    asm.mov32_d(0, 8)
    asm.nop(4)
    asm.mac(4, False, 4, False, 8, mode_bits=0)
    asm.nop(4)
    asm.mac(5, False, 5, False, 8, mode_bits=0)
    asm.nop(4)
    asm.shift(8, -16, 8, logical=True)
    asm.mov32_d(511, 6)
    asm.nop(4)
    asm.sub(6, 8, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_p2ok", cc="pr0")
    asm.nop(1)
    asm.mov32_d(511, 8)
    asm.nop(4)
    asm.label(f"{label}_p2ok")
    asm.mov32_d(tbls.inv_sqrt_lut, 6)
    asm.shift(8, 1, 7, logical=True)
    asm.nop(4)
    asm.add(6, 7, 6)
    asm.mov32_d(0xFFFFFFFC, 7, unsigned=True)
    asm.nop(4)
    asm.band(6, 7)
    asm.mov32_d(2, 9)
    asm.nop(4)
    asm.band(6, 9)
    asm.mov_d_to_r(0, 7)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=False)
    asm.mov32_d(0xFFFF, 7)
    asm.nop(4)
    asm.cmp_eq_zero(9, pr=0)
    asm.nop(2)
    asm.br(f"{label}_lo16", cc="pr0")
    asm.nop(1)
    asm.shift(6, -16, 6, logical=True)
    asm.nop(4)
    asm.label(f"{label}_lo16")
    asm.band(7, 6)
    asm.mov32_d(0, 0)
    asm.mov32_d(0, 1)
    asm.nop(4)
    asm.mac(4, False, 6, False, 0, mode_bits=0)
    asm.mac(5, False, 6, False, 1, mode_bits=0)
    asm.nop(4)
    asm.shift(0, -11, 0, logical=False)
    asm.shift(1, -11, 1, logical=False)
    asm.nop(4)
    asm.mov32_d(0xFFFF, 7)
    asm.mov32_d(32767, 8)
    asm.mov32_d(-32767, 9)
    asm.nop(4)
    for r_i in (0, 1):
        asm.sub(8, r_i, 6)
        asm.nop(4)
        asm.shift(6, -31, 6, logical=True)
        asm.nop(4)
        asm.cmp_eq_zero(6, pr=0)
        asm.nop(2)
        asm.br(f"{label}_ch_{r_i}", cc="pr0")
        asm.nop(1)
        asm.mov_a_to_a(r_i, 8)
        asm.nop(4)
        asm.label(f"{label}_ch_{r_i}")
        asm.sub(r_i, 9, 6)
        asm.nop(4)
        asm.shift(6, -31, 6, logical=True)
        asm.nop(4)
        asm.cmp_eq_zero(6, pr=0)
        asm.nop(2)
        asm.br(f"{label}_cl_{r_i}", cc="pr0")
        asm.nop(1)
        asm.mov_a_to_a(r_i, 9)
        asm.nop(4)
        asm.label(f"{label}_cl_{r_i}")
    asm.band(7, 0)
    asm.shift(1, 16, 1, logical=True)
    asm.nop(4)
    asm.bor(1, 0)
    asm.nop(4)
    asm.br(f"{label}_apply")
    asm.nop(2)

    asm.label(f"{label}_def_rot")
    asm.mov32_d(32767, 0)
    asm.nop(4)

    # Fused register-resident CPE (+ optional SFO) + QPSK scale + rounded shift + branchless [-7,+7] clamp
    asm.label(f"{label}_apply")
    asm.vmova_a0_vc0()
    asm.mov32_r(0x40, "s0")
    asm.mov_d_to_r(0, 10)               # r0 = z_in
    asm.nop(1)
    asm.vfill(0, "vi11")                # vi11 = rot
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vlddw(0, "vi2", mode="s0", unit=0)
    asm.vlddw(0, "vi3", mode="s0", unit=0)
    asm.nop(1)
    asm.vmpyxp_conj("vi0", "vi11", "vi4")
    asm.vmpyxp_conj("vi1", "vi11", "vi5")
    asm.vmpyxp_conj("vi2", "vi11", "vi6")
    asm.vmpyxp_conj("vi3", "vi11", "vi7")
    asm.nop(1)
    # Optional burst-wide 64-bin SFO derotation: Z_rot * conj(sfo)
    _ld_a(asm, S2A_T_SFO, 0)
    asm.cmp_eq_zero(0, pr=0)
    asm.nop(2)
    asm.br(f"{label}_no_sfo", cc="pr0")
    asm.nop(2)
    asm.mov_d_to_r(0, 0)
    asm.nop(2)
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vlddw(0, "vi2", mode="s0", unit=0)
    asm.vlddw(0, "vi3", mode="s0", unit=0)
    asm.nop(1)
    asm.vmpyxp_conj("vi4", "vi0", "vi4")
    asm.vmpyxp_conj("vi5", "vi1", "vi5")
    asm.vmpyxp_conj("vi6", "vi2", "vi6")
    asm.vmpyxp_conj("vi7", "vi3", "vi7")
    asm.nop(1)
    asm.label(f"{label}_no_sfo")
    asm.mov32_r(S2A_LLR_TMP, 1)         # r1 = S2A_LLR_TMP
    _ld_a(asm, S2A_T_RSH, 0)            # a0 = -q_rshift
    asm.vmova_a0_vc0()                  # restore vc0 = -q_rshift
    asm.vmpyxp_conj("vi4", "vi8", "vi4")
    asm.vmpyxp_conj("vi5", "vi8", "vi5")
    asm.vmpyxp_conj("vi6", "vi8", "vi6")
    asm.vmpyxp_conj("vi7", "vi8", "vi7")
    asm.nop(2)
    asm.vadd16("vi4", "vi9", "vi4")
    asm.vadd16("vi5", "vi9", "vi5")
    asm.vadd16("vi6", "vi9", "vi6")
    asm.vadd16("vi7", "vi9", "vi7")
    asm.vshiftw("vi4", 0, "vi4", logical=False)
    asm.vshiftw("vi5", 0, "vi5", logical=False)
    asm.vshiftw("vi6", 0, "vi6", logical=False)
    asm.vshiftw("vi7", 0, "vi7", logical=False)
    for k in range(4):
        asm.vsub16(f"vi{4+k}", "vi10", f"vo{k}")
    for k in range(4):
        asm.vshiftw(f"vo{k}", 2, f"vi{k}", logical=False)
    for k in range(4):
        asm.vand(f"vo{k}", f"vi{k}", f"vo{k}")
    for k in range(4):
        asm.vadd16("vi10", f"vo{k}", f"vi{4+k}")
    for k in range(4):
        asm.vadd16(f"vi{4+k}", "vi10", f"vo{k}")
    for k in range(4):
        asm.vshiftw(f"vo{k}", 2, f"vi{k}", logical=False)
    for k in range(4):
        asm.vand(f"vo{k}", f"vi{k}", f"vo{k}")
    for k in range(4):
        asm.vsub16(f"vi{4+k}", f"vo{k}", f"vi{4+k}")
    asm.nop(2)
    asm.vstdw("vi4", 1, mode="s0")
    asm.vstdw("vi5", 1, mode="s0")
    asm.vstdw("vi6", 1, mode="s0")
    asm.vstdw("vi7", 1, mode="s0")
    asm.nop(2)

    # Combined gather52 + pack4 / int8 directly from S2A_LLR_TMP -> llr_out!
    _ld_a(asm, S2A_T_OUT, 1)
    _ld_a(asm, S2A_T_FMT, 3)
    asm.mov32_d(S2A_LLR_TMP, 0)
    asm.mov_d_to_r(1, 1)
    asm.mov32_r(tbls.data_idx_52_off, 2)
    asm.mov32_d(1, 14)
    asm.nop(4)
    asm.sub(3, 14, 14)
    asm.nop(4)
    asm.cmp_eq_zero(14, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pk4", cc="pr0")
    asm.nop(2)

    # int8: 26 iters x 2 tones gathered + packed
    asm.mov32_d(25, 9)
    asm.mov32_d(0xFF, 12)
    asm.mov32_d(0xFF00, 13)
    asm.mov32_d(0xFF000000, 14, unsigned=True)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_i8 = f"{label}_i8e"
    asm.bkrep(end_i8)
    asm.ldw(2, 4, post_inc=True)
    asm.ldw(2, 5, post_inc=True)
    asm.nop(4)
    asm.pkt(ca.enc_add(0, 4, 4, unit=0), ca.enc_add(0, 5, 5, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(3, 4)
    asm.mov_d_to_r(4, 5)
    asm.nop(2)
    asm.pkt(ca.enc_ldw(3, 4, post_inc=False, unit=0), ca.enc_ldw(4, 5, post_inc=False, unit=1))
    asm.nop(4)
    asm.mov_a_to_a(6, 4)
    asm.mov_a_to_a(7, 5)
    asm.shift(4, -8, 8, logical=True)
    asm.shift(5, 8, 15, logical=True)
    asm.nop(4)
    asm.band(12, 6)
    asm.band(12, 7)
    asm.band(13, 8)
    asm.band(14, 15)
    asm.nop(4)
    asm.shift(7, 16, 7, logical=True)
    asm.bor(8, 6)
    asm.nop(4)
    asm.bor(15, 7)
    asm.nop(4)
    asm.bor(7, 6)
    asm.nop(4)
    asm.label(end_i8)
    asm.stw(6, 1, post_inc=True)
    asm.nop(2)
    asm.br(f"{label}_next")
    asm.nop(2)

    # pack4: 13 iters x 4 tones gathered + packed (ZERO intermediate buffer!)
    asm.label(f"{label}_pk4")
    asm.mov32_d(12, 9)
    asm.mov32_d(0x0F, 12)
    asm.mov32_d(0xF0, 13)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_p4 = f"{label}_p4e"
    asm.bkrep(end_p4)
    asm.ldw(2, 4, post_inc=True)
    asm.ldw(2, 5, post_inc=True)
    asm.ldw(2, 6, post_inc=True)
    asm.ldw(2, 7, post_inc=True)
    asm.nop(4)
    asm.pkt(ca.enc_add(0, 4, 4, unit=0), ca.enc_add(0, 5, 5, unit=1))
    asm.pkt(ca.enc_add(0, 6, 6, unit=0), ca.enc_add(0, 7, 7, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(3, 4)
    asm.mov_d_to_r(4, 5)
    asm.mov_d_to_r(5, 6)
    asm.mov_d_to_r(6, 7)
    asm.nop(2)
    asm.pkt(ca.enc_ldw(3, 4, post_inc=False, unit=0), ca.enc_ldw(4, 5, post_inc=False, unit=1))
    asm.pkt(ca.enc_ldw(5, 6, post_inc=False, unit=0), ca.enc_ldw(6, 7, post_inc=False, unit=1))
    asm.nop(4)
    asm.shift(4, -12, 8,  logical=True)
    asm.shift(5, -12, 9,  logical=True)
    asm.shift(6, -12, 10, logical=True)
    asm.shift(7, -12, 11, logical=True)
    asm.band(12, 4)
    asm.band(12, 5)
    asm.band(12, 6)
    asm.band(12, 7)
    asm.band(13, 8)
    asm.band(13, 9)
    asm.band(13, 10)
    asm.band(13, 11)
    asm.nop(1)
    asm.bor(8, 4)
    asm.bor(9, 5)
    asm.bor(10, 6)
    asm.bor(11, 7)
    asm.nop(2)
    asm.shift(5, 8,  5, logical=True)
    asm.shift(6, 16, 6, logical=True)
    asm.shift(7, 24, 7, logical=True)
    asm.nop(4)
    asm.bor(5, 4)
    asm.bor(7, 6)
    asm.nop(4)
    asm.bor(6, 4)
    asm.nop(4)
    asm.label(end_p4)
    asm.stw(4, 1, post_inc=True)
    asm.nop(2)

    asm.label(f"{label}_next")
    _ld_a(asm, S2A_T_IN, 0)
    _ld_a(asm, S2A_T_OUT, 1)
    _ld_a(asm, S2A_T_STRIDE, 8)
    _ld_a(asm, S2A_T_SYM, 4)
    _ld_a(asm, S2A_T_REM, 5)
    asm.mov32_d(256, 9)
    asm.nop(4)
    asm.add(0, 9, 0)
    asm.add(1, 8, 1)
    asm.add_imm(4, 1, 4)
    asm.sub_imm(5, 1, 5)
    asm.nop(4)
    _st_a(asm, S2A_T_IN, 0)
    _st_a(asm, S2A_T_OUT, 1)
    _st_a(asm, S2A_T_SYM, 4)
    _st_a(asm, S2A_T_REM, 5)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_done", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_syml")
    asm.nop(2)

    asm.label(f"{label}_done")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_s2a_cpe_demap_qam16(
    asm: ca.CevaAsm,
    tbls: S2ATableLayout,
    label: str = "sub_s2a_cpe_demap_qam16",
) -> None:
    """
    Fused depth-1 leaf for 16-QAM (MCS 3/4): pilot CPE derotation + optional SFO +
    q_gain_q15 scaling + branchless max-log & [-7, +7] clamp + SIMD pre-pack +
    combined gather52+pack4/int8 in ONE call across all n_syms symbols.
    Caches persistent vector constants (vi8, vi10, vi11, vo0, vc1..vc3), pre-pack
    masks (S2A_LLR_GATH), and scattered bnd_iq[0..51] (S2A_LLR_SCR) outside the loop.
    In-place safe when z_in_dmem == llr_out_dmem (104/208 B <= 256 B).
    Inputs:
      a0 = z_in_dmem    (n_syms * 256 B)
      a1 = llr_out_dmem (n_syms * 104 B pack4 or 208 B int8)
      a2 = cfg_dmem     (falcon_s2a_llr_cfg_t)
      a3 = (sym_idx0 << 8) | (n_syms & 0xff)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    _st_a(asm, S2A_T_IN, 0)
    _st_a(asm, S2A_T_OUT, 1)
    _st_a(asm, S2A_T_CFG, 2)
    asm.shift(3, -8, 4, logical=True)
    asm.mov32_d(0xFF, 5)
    asm.nop(4)
    asm.band(3, 5)
    asm.nop(4)
    _st_a(asm, S2A_T_SYM, 4)
    _st_a(asm, S2A_T_REM, 5)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_done", cc="pr0")
    asm.nop(2)

    # Load llr_fmt (+0x04), q_gain_q15 (+0x08), frac (+0x0c), pilot_base (+0x10), ext_rot (+0x14), sfo (+0x18)
    asm.add_imm(2, 4, 4)
    asm.nop(4)
    asm.mov_d_to_r(0, 4)
    asm.nop(2)
    asm.ldw(0, 7, post_inc=True)     # llr_fmt
    asm.ldw(0, 0, post_inc=True)     # q_gain_q15
    asm.ldw(0, 4, post_inc=True)     # frac
    asm.ldw(0, 8, post_inc=True)     # pilot_base
    asm.ldw(0, 9, post_inc=True)     # ext_rot_addr
    asm.ldw(0, 10, post_inc=False)   # sfo_addr
    asm.nop(4)
    _st_a(asm, S2A_T_FMT, 7)
    _st_a(asm, S2A_T_PBASE, 8)
    _st_a(asm, S2A_T_EXTROT, 9)
    _st_a(asm, S2A_T_SFO, 10)
    asm.mov32_d(104, 9)
    asm.mov32_d(1, 10)
    asm.nop(4)
    asm.sub(7, 10, 10)
    asm.nop(4)
    asm.cmp_eq_zero(10, pr=0)
    asm.nop(2)
    asm.br(f"{label}_st104", cc="pr0")
    asm.nop(1)
    asm.shift(9, 1, 9, logical=True)
    asm.nop(4)
    asm.label(f"{label}_st104")
    _st_a(asm, S2A_T_STRIDE, 9)

    # Cache persistent vector constants:
    #   vi11 = {q_gain_q15, 0}, vo0 = {7, 7}, vi10 = {rnd, rnd}, vi8 = -1
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi11")
    asm.mov32_d(0x00070007, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vo0")

    asm.mov32_d(0, 6)
    asm.sub_imm(4, 1, 5)
    asm.nop(4)
    asm.shift(5, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_do_r", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_nr")
    asm.nop(2)
    asm.label(f"{label}_do_r")
    asm.mov32_d(1, 6)
    asm.nop(4)
    asm.label(f"{label}_rlp")
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_nr", cc="pr0")
    asm.nop(1)
    asm.shift(6, 1, 6, logical=True)
    asm.sub_imm(5, 1, 5)
    asm.nop(4)
    asm.br(f"{label}_rlp")
    asm.nop(2)
    asm.label(f"{label}_nr")
    asm.mov32_d(0xFFFF, 7)
    asm.nop(4)
    asm.shift(6, 16, 0, logical=True)
    asm.band(7, 6)
    asm.nop(4)
    asm.bor(6, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi10")
    asm.mov32_d(0xFFFFFFFF, 0, unsigned=True)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi8")

    # Store -frac and cache vc2 = -15, vc3 = -8
    asm.mov32_d(0, 0)
    asm.nop(4)
    asm.sub(0, 4, 0)
    asm.nop(4)
    _st_a(asm, S2A_T_RSH, 0)
    asm.vmovi(-15, 2)
    asm.vmovi(-8, 3)

    # Setup SIMD pre-pack masks in S2A_LLR_GATH (+0x00: nibble/byte mask, +0x40: 0x000000FF)
    # and vc1 = +4 (pack4) or +8 (int8)
    _ld_a(asm, S2A_T_FMT, 7)
    asm.mov32_d(1, 10)
    asm.nop(4)
    asm.sub(7, 10, 10)
    asm.nop(4)
    asm.cmp_eq_zero(10, pr=0)
    asm.nop(2)
    asm.br(f"{label}_m_pk4", cc="pr0")
    asm.nop(1)
    asm.mov32_d(0x00FF00FF, 0)
    asm.vmovi(8, 1)
    asm.nop(4)
    asm.br(f"{label}_m_st")
    asm.nop(2)
    asm.label(f"{label}_m_pk4")
    asm.mov32_d(0x000F000F, 0)
    asm.vmovi(4, 1)
    asm.nop(4)
    asm.label(f"{label}_m_st")
    asm.mov32_r(S2A_LLR_GATH, 1)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi0")
    asm.nop(3)
    asm.vstdw("vi0", 1, mode="s0")     # S2A_LLR_GATH + 0x00
    asm.mov32_d(0x000000FF, 0)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi0")
    asm.nop(3)
    asm.vstdw("vi0", 1, mode="s0")     # S2A_LLR_GATH + 0x40

    # Zero S2A_LLR_SCR (256 B) and scatter bnd_iq[0..51] ONCE into 64-bin FFT order
    asm.mov32_d(0, 0)
    asm.mov32_r(S2A_LLR_SCR, 1)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi0")
    asm.nop(3)
    asm.vstdw("vi0", 1, mode="s0")
    asm.vstdw("vi0", 1, mode="s0")
    asm.vstdw("vi0", 1, mode="s0")
    asm.vstdw("vi0", 1, mode="s0")

    _ld_a(asm, S2A_T_CFG, 12)
    asm.add_imm(12, 64, 12)
    asm.mov32_d(S2A_LLR_SCR, 0)
    asm.mov32_r(tbls.data_idx_52_off, 2)
    asm.mov32_d(12, 9)                 # 13 iters x 4 tones = 52 bins
    asm.nop(4)
    asm.mov_d_to_r(0, 12)              # r0 = cfg + 0x40 (bnd_iq)
    asm.nop(2)
    asm.mov_lci0(9)
    asm.nop(4)
    end_sb = f"{label}_sbe"
    asm.bkrep(end_sb)
    asm.pkt(ca.enc_ldw(2, 4, post_inc=True, unit=0), ca.enc_ldw(0, 8, post_inc=True, unit=1))
    asm.pkt(ca.enc_ldw(2, 5, post_inc=True, unit=0), ca.enc_ldw(0, 9, post_inc=True, unit=1))
    asm.pkt(ca.enc_ldw(2, 6, post_inc=True, unit=0), ca.enc_ldw(0, 10, post_inc=True, unit=1))
    asm.pkt(ca.enc_ldw(2, 7, post_inc=True, unit=0), ca.enc_ldw(0, 11, post_inc=True, unit=1))
    asm.nop(4)
    asm.pkt(ca.enc_add(0, 4, 4, unit=0), ca.enc_add(0, 5, 5, unit=1))
    asm.pkt(ca.enc_add(0, 6, 6, unit=0), ca.enc_add(0, 7, 7, unit=1))
    asm.nop(3)
    asm.mov_d_to_r(3, 4)
    asm.mov_d_to_r(4, 5)
    asm.mov_d_to_r(5, 6)
    asm.mov_d_to_r(6, 7)
    asm.nop(2)
    asm.stw(8, 3, post_inc=False)
    asm.stw(9, 4, post_inc=False)
    asm.stw(10, 5, post_inc=False)
    asm.label(end_sb)
    asm.stw(11, 6, post_inc=False)
    asm.nop(2)

    # --- Per-symbol fused loop ---
    asm.label(f"{label}_syml")
    _ld_a(asm, S2A_T_IN, 10)
    _ld_a(asm, S2A_T_CFG, 12)
    _ld_a(asm, S2A_T_SYM, 13)
    _ld_a(asm, S2A_T_EXTROT, 5)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_int_cpe", cc="pr0")
    asm.nop(2)
    # Fast external-CPE path: a0 = *(uint32_t*)(ext_rot_addr + sym_idx * 4)
    asm.shift(13, 2, 7, logical=True)
    asm.nop(4)
    asm.add(5, 7, 5)
    asm.nop(4)
    asm.mov_d_to_r(0, 5)
    asm.nop(2)
    asm.ldw(0, 0, post_inc=False)
    asm.nop(4)
    asm.br(f"{label}_apply")
    asm.nop(2)

    asm.label(f"{label}_int_cpe")
    _ld_a(asm, S2A_T_PBASE, 4)
    asm.add(4, 13, 4)
    asm.mov32_d(127, 5)
    asm.nop(4)
    asm.label(f"{label}_mod")
    asm.sub(4, 5, 6)
    asm.nop(4)
    asm.shift(6, -31, 6, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_msub", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_mdone")
    asm.nop(2)
    asm.label(f"{label}_msub")
    asm.sub(4, 5, 4)
    asm.nop(4)
    asm.br(f"{label}_mod")
    asm.nop(2)
    asm.label(f"{label}_mdone")

    # Direct 4-way byte load pilot_pol[a4]
    asm.mov32_d(320, 6)
    asm.nop(4)
    asm.add(12, 6, 6)
    asm.nop(4)
    asm.add(6, 4, 6)
    asm.mov32_d(3, 7)
    asm.mov32_d(0xFFFFFFFC, 8, unsigned=True)
    asm.nop(4)
    asm.band(6, 7)
    asm.band(6, 8)
    asm.nop(4)
    asm.mov_d_to_r(0, 8)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=False)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl0", cc="pr0")
    asm.nop(1)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl1", cc="pr0")
    asm.nop(1)
    asm.sub_imm(7, 1, 7)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pl2", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl0")
    asm.shift(6, 24, 6, logical=True)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl1")
    asm.shift(6, 16, 6, logical=True)
    asm.br(f"{label}_pld")
    asm.nop(2)
    asm.label(f"{label}_pl2")
    asm.shift(6, 8, 6, logical=True)
    asm.nop(2)
    asm.label(f"{label}_pld")
    asm.nop(3)
    asm.shift(6, -24, 14, logical=False)   # a14 = pilot_pol (+1 or -1)

    # Unrolled 4-pilot accumulation: P_sum = (a4=pr, a5=pi)
    asm.mov32_d(3, 7)
    asm.nop(4)
    asm.band(13, 7)
    asm.nop(4)
    asm.shift(7, 2, 7, logical=True)
    asm.mov32_d(tbls.ht_psi_tbl, 8)
    asm.nop(4)
    asm.add(8, 7, 8)
    asm.nop(4)
    asm.mov_d_to_r(1, 8)
    asm.mov32_r(tbls.pilot_idx_4_off, 2)
    asm.nop(2)
    asm.ldw(1, 15, post_inc=False)
    asm.ldw(2, 0, post_inc=True)
    asm.ldw(2, 1, post_inc=True)
    asm.ldw(2, 2, post_inc=True)
    asm.ldw(2, 3, post_inc=False)
    asm.nop(4)
    asm.pkt(ca.enc_add(10, 0, 0, unit=0), ca.enc_add(10, 1, 1, unit=1))
    asm.pkt(ca.enc_add(10, 2, 2, unit=0), ca.enc_add(10, 3, 3, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(3, 0)
    asm.mov_d_to_r(4, 1)
    asm.mov_d_to_r(5, 2)
    asm.mov_d_to_r(6, 3)
    asm.mov32_d(0, 4)
    asm.mov32_d(0, 5)
    asm.pkt(ca.enc_ldw(3, 0, post_inc=False, unit=0), ca.enc_ldw(4, 1, post_inc=False, unit=1))
    asm.pkt(ca.enc_ldw(5, 2, post_inc=False, unit=0), ca.enc_ldw(6, 3, post_inc=False, unit=1))
    asm.nop(4)
    for pi_i in range(4):
        if pi_i < 3:
            asm.shift(15, 24 - pi_i * 8, 7, logical=False)
        else:
            asm.mov_a_to_a(7, 15)
        asm.shift(pi_i, 16, 8, logical=False)
        asm.shift(pi_i, -16, 9, logical=False)
        asm.nop(4)
        asm.shift(7, -24, 7, logical=False)
        asm.shift(8, -16, 8, logical=False)
        asm.mov32_d(0, 6)
        asm.nop(4)
        asm.mac(7, False, 14, False, 6, mode_bits=0)
        asm.nop(4)
        asm.mac(8, False, 6, False, 4, mode_bits=0)
        asm.mac(9, False, 6, False, 5, mode_bits=0)
    asm.nop(4)

    # Normalize (a4=pr, a5=pi) -> inv_sqrt_lut -> rot in a0
    asm.shift(4, -31, 6, logical=False)
    asm.shift(5, -31, 7, logical=False)
    asm.mov_a_to_a(0, 4)
    asm.mov_a_to_a(1, 5)
    asm.nop(4)
    asm.bxor(6, 0)
    asm.bxor(7, 1)
    asm.nop(4)
    asm.sub(0, 6, 0)
    asm.sub(1, 7, 1)
    asm.nop(4)
    asm.sub(0, 1, 6)
    asm.nop(4)
    asm.shift(6, -31, 6, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_mx0", cc="pr0")
    asm.nop(1)
    asm.mov_a_to_a(0, 1)
    asm.nop(4)
    asm.label(f"{label}_mx0")
    asm.cmp_eq_zero(0, pr=0)
    asm.nop(2)
    asm.br(f"{label}_def_rot", cc="pr0")
    asm.nop(1)

    asm.mov32_d(2048, 6)
    asm.mov32_d(4095, 7)
    asm.nop(4)
    asm.label(f"{label}_up")
    asm.sub(0, 6, 8)
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br(f"{label}_dn", cc="pr0")
    asm.nop(1)
    asm.shift(0, 1, 0, logical=True)
    asm.shift(4, 1, 4, logical=False)
    asm.shift(5, 1, 5, logical=False)
    asm.nop(4)
    asm.br(f"{label}_up")
    asm.nop(2)

    asm.label(f"{label}_dn")
    asm.sub(7, 0, 8)
    asm.nop(4)
    asm.shift(8, -31, 8, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)
    asm.nop(2)
    asm.br(f"{label}_norm_ok", cc="pr0")
    asm.nop(1)
    asm.shift(0, -1, 0, logical=True)
    asm.shift(4, -1, 4, logical=False)
    asm.shift(5, -1, 5, logical=False)
    asm.nop(4)
    asm.br(f"{label}_dn")
    asm.nop(2)

    asm.label(f"{label}_norm_ok")
    asm.mov32_d(0, 8)
    asm.nop(4)
    asm.mac(4, False, 4, False, 8, mode_bits=0)
    asm.nop(4)
    asm.mac(5, False, 5, False, 8, mode_bits=0)
    asm.nop(4)
    asm.shift(8, -16, 8, logical=True)
    asm.mov32_d(511, 6)
    asm.nop(4)
    asm.sub(6, 8, 7)
    asm.nop(4)
    asm.shift(7, -31, 7, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(7, pr=0)
    asm.nop(2)
    asm.br(f"{label}_p2ok", cc="pr0")
    asm.nop(1)
    asm.mov32_d(511, 8)
    asm.nop(4)
    asm.label(f"{label}_p2ok")
    asm.mov32_d(tbls.inv_sqrt_lut, 6)
    asm.shift(8, 1, 7, logical=True)
    asm.nop(4)
    asm.add(6, 7, 6)
    asm.mov32_d(0xFFFFFFFC, 7, unsigned=True)
    asm.nop(4)
    asm.band(6, 7)
    asm.mov32_d(2, 9)
    asm.nop(4)
    asm.band(6, 9)
    asm.mov_d_to_r(0, 7)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=False)
    asm.mov32_d(0xFFFF, 7)
    asm.nop(4)
    asm.cmp_eq_zero(9, pr=0)
    asm.nop(2)
    asm.br(f"{label}_lo16", cc="pr0")
    asm.nop(1)
    asm.shift(6, -16, 6, logical=True)
    asm.nop(4)
    asm.label(f"{label}_lo16")
    asm.band(7, 6)
    asm.mov32_d(0, 0)
    asm.mov32_d(0, 1)
    asm.nop(4)
    asm.mac(4, False, 6, False, 0, mode_bits=0)
    asm.mac(5, False, 6, False, 1, mode_bits=0)
    asm.nop(4)
    asm.shift(0, -11, 0, logical=False)
    asm.shift(1, -11, 1, logical=False)
    asm.nop(4)
    asm.mov32_d(0xFFFF, 7)
    asm.mov32_d(32767, 8)
    asm.mov32_d(-32767, 9)
    asm.nop(4)
    for r_i in (0, 1):
        asm.sub(8, r_i, 6)
        asm.nop(4)
        asm.shift(6, -31, 6, logical=True)
        asm.nop(4)
        asm.cmp_eq_zero(6, pr=0)
        asm.nop(2)
        asm.br(f"{label}_ch_{r_i}", cc="pr0")
        asm.nop(1)
        asm.mov_a_to_a(r_i, 8)
        asm.nop(4)
        asm.label(f"{label}_ch_{r_i}")
        asm.sub(r_i, 9, 6)
        asm.nop(4)
        asm.shift(6, -31, 6, logical=True)
        asm.nop(4)
        asm.cmp_eq_zero(6, pr=0)
        asm.nop(2)
        asm.br(f"{label}_cl_{r_i}", cc="pr0")
        asm.nop(1)
        asm.mov_a_to_a(r_i, 9)
        asm.nop(4)
        asm.label(f"{label}_cl_{r_i}")
    asm.band(7, 0)
    asm.shift(1, 16, 1, logical=True)
    asm.nop(4)
    asm.bor(1, 0)
    asm.nop(4)
    asm.br(f"{label}_apply")
    asm.nop(2)

    asm.label(f"{label}_def_rot")
    asm.mov32_d(32767, 0)
    asm.nop(4)

    # Fused register-resident CPE (+ optional SFO) + q_gain_q15 -> S2A_LLR_TMP2 (256 B)
    # Preserves vi8 (-1), vi10 ({rnd,rnd}), vi11 ({q_gain_q15,0}), vo0 ({7,7}).
    asm.label(f"{label}_apply")
    asm.vmova_a0_vc0()
    asm.mov32_r(0x40, "s0")
    asm.mov_d_to_r(0, 10)               # r0 = z_in
    asm.nop(1)
    asm.vfill(0, "vi7")                 # vi7 = rot (written last after vmpyxp_conj reads vi3)
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vlddw(0, "vi2", mode="s0", unit=0)
    asm.vlddw(0, "vi3", mode="s0", unit=0)
    asm.nop(1)
    asm.vmpyxp_conj("vi0", "vi7", "vi4")
    asm.vmpyxp_conj("vi1", "vi7", "vi5")
    asm.vmpyxp_conj("vi2", "vi7", "vi6")
    asm.vmpyxp_conj("vi3", "vi7", "vi7")
    asm.nop(1)
    _ld_a(asm, S2A_T_SFO, 0)
    asm.cmp_eq_zero(0, pr=0)
    asm.nop(2)
    asm.br(f"{label}_no_sfo", cc="pr0")
    asm.nop(2)
    asm.mov_d_to_r(0, 0)
    asm.nop(2)
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vlddw(0, "vi1", mode="s0", unit=0)
    asm.vlddw(0, "vi2", mode="s0", unit=0)
    asm.vlddw(0, "vi3", mode="s0", unit=0)
    asm.nop(1)
    asm.vmpyxp_conj("vi4", "vi0", "vi4")
    asm.vmpyxp_conj("vi5", "vi1", "vi5")
    asm.vmpyxp_conj("vi6", "vi2", "vi6")
    asm.vmpyxp_conj("vi7", "vi3", "vi7")
    asm.nop(1)
    asm.label(f"{label}_no_sfo")
    asm.mov32_r(S2A_LLR_TMP2, 1)        # r1 = S2A_LLR_TMP2 (w staging)
    _ld_a(asm, S2A_T_RSH, 0)            # a0 = -frac (8 pkts -> guarantees va->va dist >= 5)
    asm.vmova_a0_vc0()                  # restore vc0 = -frac
    asm.vmpyxp_conj("vi4", "vi11", "vi4")
    asm.vmpyxp_conj("vi5", "vi11", "vi5")
    asm.vmpyxp_conj("vi6", "vi11", "vi6")
    asm.vmpyxp_conj("vi7", "vi11", "vi7")
    asm.nop(3)
    asm.vstdw("vi4", 1, mode="s0")
    asm.vstdw("vi5", 1, mode="s0")
    asm.vstdw("vi6", 1, mode="s0")
    asm.vstdw("vi7", 1, mode="s0")

    # 4-iteration branch-free 16-QAM max-log + branchless [-7, +7] clamp
    # r0 = w (S2A_LLR_TMP2), r1 = scattered bnd (S2A_LLR_SCR),
    # r2 = l_msb out (S2A_LLR_TMP), r3 = l_lsb out (S2A_LLR_TMP2, in-place safe per iter)
    asm.mov32_r(S2A_LLR_TMP2, 0)
    asm.mov32_r(S2A_LLR_SCR, 1)
    asm.mov32_r(S2A_LLR_TMP, 2)
    asm.mov32_r(S2A_LLR_TMP2, 3)
    asm.mov32_d(3, 7)
    asm.nop(6)
    asm.mov_lci0(7)
    asm.nop(4)

    endl = f"{label}_mle"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi1", mode="s0", unit=0), ca.enc_vlddw(1, "vi9", mode="s0", unit=1))
    asm.vshiftw("vi1", 2, "vi2", logical=False)              # vi2 = sgn(w)
    asm.nop(2)
    asm.vxor("vi1", "vi2", "vi3")
    asm.nop(1)
    asm.vsub16("vi3", "vi2", "vi3")                          # vi3 = |w|
    asm.nop(2)
    asm.vsub16("vi9", "vi3", "vi4")                          # vi4 = bnd - |w| = l_lsb_q
    asm.vsub16("vi3", "vi9", "vi5")                          # vi5 = x = |w| - bnd
    asm.nop(1)
    asm.vadd16("vi4", "vi10", "vi4")                         # l_lsb_q + rnd
    asm.vshiftw("vi5", 2, "vi6", logical=False)              # sgn(x)
    asm.nop(1)
    asm.vshiftw("vi4", 0, "vi4", logical=False)              # l_lsb >> frac
    asm.vxor("vi6", "vi8", "vi6")                            # ~sgn(x)
    asm.nop(1)
    asm.vsub16("vi4", "vo0", "vo1")                          # clamp l_lsb upper step 1
    asm.vand("vi5", "vi6", "vi5")                            # excess = max(0, |w| - bnd)
    asm.nop(1)
    asm.vshiftw("vo1", 2, "vo2", logical=False)              # clamp l_lsb upper step 2
    asm.vshiftw("vi5", 0, "vi5", logical=False)              # excess >> frac (overflow-proof!)
    asm.vshiftw("vi1", 0, "vi1", logical=False)              # w >> frac (overflow-proof!)
    asm.vand("vo1", "vo2", "vo1")                            # clamp l_lsb upper step 3
    asm.vxor("vi5", "vi2", "vi5")                            # excess_sh ^ sgn(w)
    asm.nop(1)
    asm.vadd16("vo0", "vo1", "vi4")                          # l_lsb = min(l_lsb, 7)
    asm.vsub16("vi5", "vi2", "vi5")                          # signed_excess_sh
    asm.nop(1)
    asm.vadd16("vi4", "vo0", "vo1")                          # clamp l_lsb lower step 1
    asm.vadd16("vi1", "vi5", "vi5")                          # l_msb = w_sh + signed_excess_sh
    asm.nop(1)
    asm.vshiftw("vo1", 2, "vo2", logical=False)              # clamp l_lsb lower step 2
    asm.vsub16("vi5", "vo0", "vi7")                          # clamp l_msb upper step 1
    asm.nop(1)
    asm.vand("vo1", "vo2", "vo1")                            # clamp l_lsb lower step 3
    asm.vshiftw("vi7", 2, "vo3", logical=False)              # clamp l_msb upper step 2
    asm.nop(1)
    asm.vsub16("vi4", "vo1", "vi4")                          # l_lsb = max(l_lsb, -7)
    asm.vand("vi7", "vo3", "vi7")                            # clamp l_msb upper step 3
    asm.vstdw("vi4", 3, mode="s0")                           # store clamped l_lsb -> S2A_LLR_TMP2
    asm.nop(1)
    asm.vadd16("vo0", "vi7", "vi5")                          # l_msb = min(l_msb, 7)
    asm.nop(2)
    asm.vadd16("vi5", "vo0", "vi7")                          # clamp l_msb lower step 1
    asm.nop(2)
    asm.vshiftw("vi7", 2, "vo3", logical=False)              # clamp l_msb lower step 2
    asm.nop(2)
    asm.vand("vi7", "vo3", "vi7")                            # clamp l_msb lower step 3
    asm.nop(2)
    asm.vsub16("vi5", "vi7", "vi5")                          # l_msb = max(l_msb, -7)
    asm.nop(2)
    asm.label(endl)
    asm.vstdw("vi5", 2, mode="s0")                           # store clamped l_msb -> S2A_LLR_TMP
    asm.nop(2)

    # SIMD pre-pack + combined gather52 directly to llr_out
    _ld_a(asm, S2A_T_FMT, 3)
    asm.mov32_r(S2A_LLR_TMP, 0)         # r0 = l_msb
    asm.mov32_r(S2A_LLR_TMP2, 1)        # r1 = l_lsb
    asm.mov32_r(S2A_LLR_TMP, 2)         # r2 = pre-packed dst
    asm.mov32_r(S2A_LLR_GATH, 3)        # r3 = masks (+0x00, +0x40)
    asm.mov32_d(1, 14)
    asm.nop(4)
    asm.sub(3, 14, 14)
    asm.nop(4)
    asm.cmp_eq_zero(14, pr=0)
    asm.nop(2)
    asm.br(f"{label}_pk4", cc="pr0")
    asm.nop(2)

    # --- int8: 4-vec SIMD byte pre-pack (vc1 = +8, vi9 = 0x00FF00FF) ---
    asm.vlddw(3, "vi9", mode="s0", unit=0)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi4", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi1", mode="s0", unit=0), ca.enc_vlddw(1, "vi5", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi6", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi3", mode="s0", unit=0), ca.enc_vlddw(1, "vi7", mode="s0", unit=1))
    for k in range(4):
        asm.vand(f"vi{k}", "vi9", f"vi{k}")
    for k in range(4):
        asm.vand(f"vi{4+k}", "vi9", f"vi{4+k}")
    for k in range(4):
        asm.vshiftw(f"vi{4+k}", 1, f"vi{4+k}", logical=True)
    for k in range(4):
        asm.vxor(f"vi{k}", f"vi{4+k}", f"vi{k}")
    asm.vstdw("vi0", 2, mode="s0")
    asm.vstdw("vi1", 2, mode="s0")
    asm.vstdw("vi2", 2, mode="s0")
    asm.vstdw("vi3", 2, mode="s0")
    asm.nop(2)

    # gather52 int8: 13 iters x 4 tones = 208 bytes
    _ld_a(asm, S2A_T_OUT, 1)
    asm.mov32_d(S2A_LLR_TMP, 0)
    asm.mov_d_to_r(1, 1)
    asm.mov32_r(tbls.data_idx_52_off, 2)
    asm.mov32_d(12, 9)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_i8 = f"{label}_i8e"
    asm.bkrep(end_i8)
    asm.ldw(2, 4, post_inc=True)
    asm.ldw(2, 5, post_inc=True)
    asm.ldw(2, 6, post_inc=True)
    asm.ldw(2, 7, post_inc=True)
    asm.nop(4)
    asm.pkt(ca.enc_add(0, 4, 4, unit=0), ca.enc_add(0, 5, 5, unit=1))
    asm.pkt(ca.enc_add(0, 6, 6, unit=0), ca.enc_add(0, 7, 7, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(3, 4)
    asm.mov_d_to_r(4, 5)
    asm.mov_d_to_r(5, 6)
    asm.mov_d_to_r(6, 7)
    asm.nop(2)
    asm.pkt(ca.enc_ldw(3, 4, post_inc=False, unit=0), ca.enc_ldw(4, 5, post_inc=False, unit=1))
    asm.pkt(ca.enc_ldw(5, 6, post_inc=False, unit=0), ca.enc_ldw(6, 7, post_inc=False, unit=1))
    asm.nop(4)
    asm.stw(4, 1, post_inc=True)
    asm.stw(5, 1, post_inc=True)
    asm.stw(6, 1, post_inc=True)
    asm.label(end_i8)
    asm.stw(7, 1, post_inc=True)
    asm.nop(2)
    asm.br(f"{label}_next")
    asm.nop(2)

    # --- pack4: 4-vec SIMD nibble pre-pack (vc1 = +4, vc3 = -8, masks @ r3) ---
    asm.label(f"{label}_pk4")
    asm.vlddw(3, "vi9", mode="s0", unit=0)   # vi9 = 0x000F000F
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi4", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi1", mode="s0", unit=0), ca.enc_vlddw(1, "vi5", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi6", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi3", mode="s0", unit=0), ca.enc_vlddw(1, "vi7", mode="s0", unit=1))
    for k in range(4):
        asm.vand(f"vi{k}", "vi9", f"vi{k}")
    for k in range(4):
        asm.vand(f"vi{4+k}", "vi9", f"vi{4+k}")
    asm.vlddw(3, "vi9", mode="s0", unit=0)   # vi9 = 0x000000FF (reused safely after 0x000F000F!)
    for k in range(4):
        asm.vshiftw(f"vi{4+k}", 1, f"vi{4+k}", logical=True)
    for k in range(4):
        asm.vxor(f"vi{k}", f"vi{4+k}", f"vi{k}")
    for k in range(4):
        asm.vand(f"vi{k}", "vi9", f"vi{4+k}")
    for k in range(4):
        asm.vshift(f"vi{k}", 3, f"vi{k}", logical=True)
    for k in range(4):
        asm.vxor(f"vi{k}", f"vi{4+k}", f"vi{k}")
    asm.vstdw("vi0", 2, mode="s0")
    asm.vstdw("vi1", 2, mode="s0")
    asm.vstdw("vi2", 2, mode="s0")
    asm.vstdw("vi3", 2, mode="s0")
    asm.nop(2)

    # gather52 + pack4: 13 iters x 4 pre-packed 16-bit tones -> 2 words (8 B) = 104 bytes
    _ld_a(asm, S2A_T_OUT, 1)
    asm.mov32_d(S2A_LLR_TMP, 0)
    asm.mov_d_to_r(1, 1)
    asm.mov32_r(tbls.data_idx_52_off, 2)
    asm.mov32_d(12, 9)
    asm.nop(6)
    asm.mov_lci0(9)
    asm.nop(4)
    end_p4 = f"{label}_p4e"
    asm.bkrep(end_p4)
    asm.ldw(2, 4, post_inc=True)
    asm.ldw(2, 5, post_inc=True)
    asm.ldw(2, 6, post_inc=True)
    asm.ldw(2, 7, post_inc=True)
    asm.nop(4)
    asm.pkt(ca.enc_add(0, 4, 4, unit=0), ca.enc_add(0, 5, 5, unit=1))
    asm.pkt(ca.enc_add(0, 6, 6, unit=0), ca.enc_add(0, 7, 7, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(3, 4)
    asm.mov_d_to_r(4, 5)
    asm.mov_d_to_r(5, 6)
    asm.mov_d_to_r(6, 7)
    asm.nop(2)
    asm.pkt(ca.enc_ldw(3, 4, post_inc=False, unit=0), ca.enc_ldw(4, 5, post_inc=False, unit=1))
    asm.pkt(ca.enc_ldw(5, 6, post_inc=False, unit=0), ca.enc_ldw(6, 7, post_inc=False, unit=1))
    asm.nop(4)
    asm.shift(5, 16, 5, logical=True)
    asm.shift(7, 16, 7, logical=True)
    asm.nop(4)
    asm.bor(5, 4)
    asm.bor(7, 6)
    asm.nop(4)
    asm.stw(4, 1, post_inc=True)
    asm.label(end_p4)
    asm.stw(6, 1, post_inc=True)
    asm.nop(2)

    asm.label(f"{label}_next")
    _ld_a(asm, S2A_T_IN, 0)
    _ld_a(asm, S2A_T_OUT, 1)
    _ld_a(asm, S2A_T_STRIDE, 8)
    _ld_a(asm, S2A_T_SYM, 4)
    _ld_a(asm, S2A_T_REM, 5)
    asm.mov32_d(256, 9)
    asm.nop(4)
    asm.add(0, 9, 0)
    asm.add(1, 8, 1)
    asm.add_imm(4, 1, 4)
    asm.sub_imm(5, 1, 5)
    asm.nop(4)
    _st_a(asm, S2A_T_IN, 0)
    _st_a(asm, S2A_T_OUT, 1)
    _st_a(asm, S2A_T_SYM, 4)
    _st_a(asm, S2A_T_REM, 5)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_done", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_syml")
    asm.nop(2)

    asm.label(f"{label}_done")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_op_llr_demap(asm: ca.CevaAsm, mbox_a0: int) -> None:
    """OP 35: FALCON_DSP_OP_LLR_DEMAP (depth 0 -> cmd_done)."""
    asm.label("do_llr_demap")
    _reload_mbox(asm, mbox_a0)
    # Fast fused QPSK path (mcs <= 2): single leaf call across all n_syms!
    asm.mov_d_to_r(0, 2)
    asm.nop(2)
    asm.ldw(0, 6, post_inc=True)        # mcs
    asm.ldw(0, 7, post_inc=False)       # llr_fmt
    asm.mov32_d(3, 9)
    asm.nop(4)
    asm.sub(6, 9, 9)
    asm.nop(4)
    asm.shift(9, -31, 9, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(9, pr=0)
    asm.nop(2)
    asm.br("s2a_llr_q16_entry", cc="pr0")
    asm.nop(1)
    asm.call_label("sub_s2a_cpe_demap_qpsk")
    asm.nop(2)
    asm.br("s2a_llr_done")
    asm.nop(2)

    asm.label("s2a_llr_q16_entry")
    asm.call_label("sub_s2a_cpe_demap_qam16")
    asm.nop(2)

    asm.label("s2a_llr_done")
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)


def emit_s2a_leaf_subs(asm: ca.CevaAsm, tbls: S2ATableLayout) -> None:
    emit_sub_s2a_cp_strip_4x4_clean(asm)
    emit_sub_s2a_shift_cfo_16x64(asm)
    emit_sub_r4_64_s0_v1_clean(asm)
    emit_sub_r4_64_stage_v1(asm, leg_stride_bytes=256,  n_k=4,  label="sub_r4_64_s2_v1")
    emit_sub_r4_64_stage_v1(asm, leg_stride_bytes=1024, n_k=16, label="sub_r4_64_s4_v1")
    emit_sub_s2a_mrc4(asm)
    emit_sub_s2a_pilot_cpe(asm, tbls)
    emit_sub_s2a_gather52(asm, tbls)
    emit_sub_s2a_demap_qpsk(asm)
    emit_sub_s2a_cpe_demap_qpsk(asm, tbls)
    emit_sub_s2a_demap_qam16_clean(asm)
    emit_sub_s2a_cpe_demap_qam16(asm, tbls)
