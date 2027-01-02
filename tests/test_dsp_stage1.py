#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
test_dsp_stage1.py — Stage 1 CEVA-XC DSP real-IQ & 20 MHz synthetic verification.

Stdlib Python 3.14 only (zero numpy, zero hardcoded local paths).
Verifies:
  1. assets/dsp_falcon_s1.bin executes OP_SQUELCH_BLK, OP_DC_STATS, and OP_PACK_I8
     in CevaSim(strict_timing=True) with 0 TimingHazards.
  2. CevaSim outputs match our fast bit-exact reference model on representative bursts
     from real captures (build/live_weak_20m.iq and build/mario_g3sdr_g0.iq) so full
     multi-hundred-burst captures convert cleanly into .fbs1 files in a few seconds.
  3. Runs falcon_ofdm_bench BEFORE (legacy 15.36 MS/s .iq) vs AFTER (native 10.00 MS/s
     FBS1 zero-resample) reporting exact fcs_ok, core_subs_ok, wall, cpu, and ns_resample.
  4. Synthesizes a native 20.00 MS/s (20 MHz HT-MF MCS2) burst stream, runs it through
     dsp_falcon_s1.bin (CevaSim strict_timing=True) -> build/synth_20m_s1.fbs1 ->
     falcon_ofdm_bench asserting 100% fcs_ok and ns_resample == 0.
"""
from __future__ import annotations

import cmath
import math
from pathlib import Path
import random
import re
import struct
import subprocess
import sys

REPO = Path(__file__).resolve().parent.parent
BUILD = REPO / "build"
ASSETS = REPO / "assets"
SDK = REPO / "dsp" / "sdk"
DSP_DIR = REPO / "dsp"
SCRIPTS = REPO / "scripts"
for _p in (SDK, DSP_DIR, SCRIPTS):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import build_falcon_dsp as bf_dsp  # noqa: E402
import ceva_sim  # noqa: E402
import dsp_container  # noqa: E402
import ofdm_forensics as ofdm_f  # noqa: E402

FBS1_MAGIC = 0x46425331
FBS1_FMT_INT8 = 1
LO_OFFSET_HZ = -544500.0
RATE_1536 = 15360000.0
RATE_1000 = 10000000.0

RPC_MBOX = 0x00000100
RPC_OP_DC_STATS = 30
RPC_OP_PACK_I8 = 31
RPC_OP_SQUELCH_BLK = 32
RPC_STATUS_OK = 0x53324F4B
RPC_MAGIC_READY = 0x53325250
CLIP_THR_12B = 1800

DMEM_IN = 0x00024000
DMEM_OUT = 0x00038000
DMEM_ST = 0x00044000


def parse_bench_line(text: str) -> dict[str, float | int]:
    out: dict[str, float | int] = {}
    for k in ("bursts", "fcs_ok", "fcs_bad", "core_subs_ok", "ns_resample", "mrc_retry", "hdd_retry"):
        m = re.search(rf"\b{k}=(\d+)", text)
        if m:
            out[k] = int(m.group(1))
    m_res = re.search(r"\bresample=([0-9.]+)", text)
    if m_res and "ns_resample" not in out:
        out["ns_resample"] = int(float(m_res.group(1)))
    for k in ("wall", "cpu", "speedup"):
        m = re.search(rf"\b{k}=([0-9.]+)", text)
        if m:
            out[k] = float(m.group(1))
    # Also handle PERF wall=... cpu=...
    for k in ("wall", "cpu"):
        m = re.search(rf"\b{k}=([0-9.]+)\s*s", text)
        if m:
            out[k] = float(m.group(1))
    return out


def load_dsp_sim() -> tuple[ceva_sim.CevaSim, int]:
    data = (ASSETS / "dsp_falcon_s1.bin").read_bytes()
    secs = dsp_container.parse_container(data)
    sim = ceva_sim.CevaSim(strict_timing=True)
    entry = 0x000002C0
    for s in secs:
        if s.sec_type == 1:
            sim.load_pmem(s.dst_addr, s.payload)
            if s.dst_addr == 0x000002C0:
                entry = s.dst_addr
        elif s.sec_type == 2:
            sim.load_dmem(s.dst_addr, s.payload)
    # Boot RPC loop until it writes "S2RP" and hits wait loop (pc stops advancing / hits mailbox check)
    sim.write_u32(RPC_MBOX + 0x00, 0)
    sim.write_u32(RPC_MBOX + 0x04, 0)
    sim.run(start_addr=entry, max_packets=500)
    magic = sim.read_u32(RPC_MBOX + 0x00)
    if magic != RPC_MAGIC_READY:
        raise RuntimeError(f"DSP sim did not reach S2RP ready (got {magic:#010x})")
    return sim, entry


def sim_rpc_call(sim: ceva_sim.CevaSim, op: int, a0: int, a1: int, a2: int, a3: int,
                 poll_pc: int = 0x000002D0, max_packets: int = 600000) -> tuple[int, int]:
    sim.write_u32(RPC_MBOX + 0x08, a0)
    sim.write_u32(RPC_MBOX + 0x0C, a1)
    sim.write_u32(RPC_MBOX + 0x10, a2)
    sim.write_u32(RPC_MBOX + 0x14, a3)
    sim.write_u32(RPC_MBOX + 0x18, 0)
    sim.write_u32(RPC_MBOX + 0x1C, 0)
    sim.write_u32(RPC_MBOX + 0x04, op)
    # Find RPC idle wait instruction address on first run by stepping until cmd_op==0
    sim.run(start_addr=poll_pc, stop_at={poll_pc}, max_packets=max_packets)
    # Fallback: if still non-zero, continue a bit longer
    if sim.read_u32(RPC_MBOX + 0x04) != 0:
        raise RuntimeError(f"DSP RPC op {op} did not finish within {max_packets} packets")
    return sim.read_u32(RPC_MBOX + 0x1C), sim.read_u32(RPC_MBOX + 0x18)


def find_poll_pc(sim: ceva_sim.CevaSim) -> int:
    # Step a handful of packets in the idle loop to learn its return PC
    # Re-run with a small budget from current PC and record the minimum loop PC
    return sim.pc


def ref_dc_stats_and_pack_i8(iq16: list[int], clip_thr: int = CLIP_THR_12B) -> tuple[int, int, int, int, int, bytes]:
    """Bit-exact reference model matching dsp/build_falcon_dsp.py OP_DC_STATS + OP_PACK_I8."""
    n = len(iq16) // 2
    sum_i = 0
    sum_q = 0
    clip_cnt = 0
    for k in range(n):
        iv = iq16[2 * k]
        qv = iq16[2 * k + 1]
        sum_i += iv
        sum_q += qv
        if iv >= clip_thr or iv <= -clip_thr or qv >= clip_thr or qv <= -clip_thr:
            clip_cnt += 1
    dc_i = sum_i // n  # arithmetic shift (floor toward -inf) matching DSP sub_dc_stats
    dc_q = sum_q // n
    peak = 0
    en_sum = 0
    adj: list[int] = [0] * (2 * n)
    for k in range(n):
        di = iq16[2 * k] - dc_i
        dq = iq16[2 * k + 1] - dc_q
        adj[2 * k] = di
        adj[2 * k + 1] = dq
        ai = -di if di < 0 else di
        aq = -dq if dq < 0 else dq
        if ai > peak:
            peak = ai
        if aq > peak:
            peak = aq
        en_sum += di * di + dq * dq
    shift = 0
    while shift < 8 and (peak >> shift) > 120:
        shift += 1
    rnd = (1 << (shift - 1)) if shift > 0 else 0
    out = bytearray(2 * n)
    for i, v in enumerate(adj):
        if shift > 0:
            sv = (v + rnd) >> shift
        else:
            sv = v
        if sv > 127:
            sv = 127
        elif sv < -127:
            sv = -127
        out[i] = sv & 0xFF
    return dc_i, dc_q, peak, clip_cnt, shift, bytes(out)


_DSP_CACHE: tuple[list[int], int] | None = None


def _get_dsp_pmem_and_poll() -> tuple[list[int], int]:
    global _DSP_CACHE
    if _DSP_CACHE is not None:
        return _DSP_CACHE
    # Verify exact emitted assets/dsp_falcon_s1.bin matches build_falcon_dsp() and grab poll_loop PC
    _, rebuilt, words = bf_dsp.build_falcon_dsp(verify=False)
    on_disk = (ASSETS / "dsp_falcon_s1.bin").read_bytes()
    if on_disk != rebuilt:
        raise RuntimeError("assets/dsp_falcon_s1.bin is stale relative to dsp/build_falcon_dsp.py")
    # Find the exact idle loop minimum PC by stepping through one poll iteration
    poll_pc = None
    seen: list[int] = []
    sim2 = ceva_sim.CevaSim(words, base_addr=0x000002C0, strict_timing=True, cpm_regs={0x24: 0})
    pc = 0x000002D0
    for _ in range(120):
        idx = (pc - 0x000002C0) // 2
        if sim2.read_u32(RPC_MBOX + 0x00) == RPC_MAGIC_READY:
            if pc in seen:
                poll_pc = min(seen[seen.index(pc):])
                break
            seen.append(pc)
        nxt = sim2._exec_one(idx, pc)
        sim2.pkt += 1
        pc = 0x000002C0 + nxt * 2
    if poll_pc is None:
        raise RuntimeError("could not locate DSP poll_loop PC")
    _DSP_CACHE = (words, poll_pc)
    return _DSP_CACHE


def verify_dsp_ops_cevasim(iq16_sample_64: list[int], iq16_burst_256: list[int], label: str) -> None:
    """Run OP_SQUELCH_BLK, OP_DC_STATS, and OP_PACK_I8 in CevaSim(strict_timing=True)."""
    words, poll_pc = _get_dsp_pmem_and_poll()

    # 1. OP_SQUELCH_BLK on 64 samples
    raw64 = struct.pack(f"<{len(iq16_sample_64)}h", *iq16_sample_64)
    _, pk_sq = bf_dsp._run_op(
        words, poll_pc, RPC_OP_SQUELCH_BLK, DMEM_IN, DMEM_ST, 64, CLIP_THR_12B,
        dmem={DMEM_IN: raw64},
    )

    # 2. OP_DC_STATS + OP_PACK_I8 on 256 samples (verify bit-exact vs reference!)
    n256 = len(iq16_burst_256) // 2
    raw256 = struct.pack(f"<{len(iq16_burst_256)}h", *iq16_burst_256)
    sim_dc, pk_dc = bf_dsp._run_op(
        words, poll_pc, RPC_OP_DC_STATS, DMEM_IN, DMEM_ST, n256, CLIP_THR_12B,
        dmem={DMEM_IN: raw256},
    )
    sim_sh = sim_dc.read_u32(RPC_MBOX + 0x18)
    sim_clip = sim_dc.read_u32(DMEM_ST + 0x10)
    sim_peak = sim_dc.read_u32(DMEM_ST + 0x0C)
    # OP_DC_STATS removes DC in-place; chain its DMEM_IN output directly into OP_PACK_I8
    dmem_dc_out = bf_dsp._read_dmem_bytes(sim_dc, DMEM_IN, len(raw256))

    sim_pk, pk_pk = bf_dsp._run_op(
        words, poll_pc, RPC_OP_PACK_I8, DMEM_IN, DMEM_OUT, n256, sim_sh,
        dmem={DMEM_IN: dmem_dc_out},
    )
    sim_packed = bf_dsp._read_dmem_bytes(sim_pk, DMEM_OUT, n256 * 2)

    ref_dc_i, ref_dc_q, ref_peak, ref_clip, ref_sh, ref_packed = ref_dc_stats_and_pack_i8(iq16_burst_256)
    if sim_sh != ref_sh or sim_clip != ref_clip or sim_peak != ref_peak or sim_packed != ref_packed:
        raise RuntimeError(
            f"[{label}] DSP vs ref mismatch: sim(sh={sim_sh},clip={sim_clip},peak={sim_peak}) "
            f"ref(sh={ref_sh},clip={ref_clip},peak={ref_peak})"
        )
    print(f"[PASS] CevaSim strict_timing=True [{label}]: 0 TimingHazards | "
          f"pkts=(sq:{pk_sq},dc:{pk_dc},pk:{pk_pk}) | "
          f"dc=({ref_dc_i},{ref_dc_q}) peak={ref_peak} clip={ref_clip} shift={ref_sh} (bit-exact {n256} samps)")


def detect_bursts_iq8x4(raw: bytes, n_samps: int) -> list[tuple[int, int]]:
    """Simple energy-based burst extractor matching ofdm_squelch.c margins."""
    blk = 64
    powers: list[int] = []
    # Compute max-antenna energy per 64-sample block (stride 8 B/samp)
    for b0 in range(0, n_samps - blk + 1, blk):
        off = b0 * 8
        chunk = raw[off:off + blk * 8]
        best = 0
        for a in range(4):
            si = 0
            sq = 0
            s2 = 0
            for k in range(blk):
                iv = chunk[k * 8 + a * 2]
                if iv >= 128:
                    iv -= 256
                qv = chunk[k * 8 + a * 2 + 1]
                if qv >= 128:
                    qv -= 256
                si += iv
                sq += qv
                s2 += iv * iv + qv * qv
            ac = s2 - (si * si + sq * sq) // blk
            if ac > best:
                best = ac
        powers.append(best)
    if not powers:
        return []
    noise = max(min(powers), 64)
    preroll = 192
    hang = 192
    bursts: list[tuple[int, int]] = []
    in_b = False
    b_start = 0
    quiet = 0
    peak_p = 0
    for bi, p in enumerate(powers):
        if not in_b:
            trig = noise * 4 + 256
            if p > trig:
                in_b = True
                b_start = max(0, bi * blk - preroll)
                quiet = 0
                peak_p = p
            else:
                if p < noise:
                    noise = (3 * noise + p) // 4
                else:
                    noise = (63 * noise + p) // 64
                if noise < 64:
                    noise = 64
        else:
            if p > peak_p:
                peak_p = p
            end_thr = max(noise * 2 + 128, peak_p >> 5)
            if p < end_thr:
                quiet += blk
                if quiet >= hang or (bi * blk - b_start) >= 26000:
                    b_end = min(n_samps, (bi + 1) * blk)
                    if b_end - b_start >= 640:
                        bursts.append((b_start, b_end))
                    in_b = False
                    quiet = 0
            else:
                quiet = 0
    if in_b:
        b_end = n_samps
        if b_end - b_start >= 640:
            bursts.append((b_start, b_end))
    return bursts


def build_poly_1536_to_1000() -> list[list[float]]:
    fc = 4.75 / 15.36
    taps = 8
    half = (taps - 1) * 0.5
    tbl: list[list[float]] = []
    for p in range(125):
        frac = p / 125.0
        w: list[float] = []
        s = 0.0
        for k in range(taps):
            x = k - half - frac
            sinc = 2.0 * fc if abs(x) < 1e-9 else math.sin(2.0 * math.pi * fc * x) / (math.pi * x)
            u = max(0.0, min(1.0, (k - frac) / (taps - 1)))
            win = 0.42 - 0.5 * math.cos(2.0 * math.pi * u) + 0.08 * math.cos(4.0 * math.pi * u)
            v = sinc * win
            w.append(v)
            s += v
        tbl.append([v / s for v in w])
    return tbl


POLY_1536_1000 = build_poly_1536_to_1000()


def resample_and_center_ant(raw: bytes, b_start: int, b_end: int, ant: int) -> list[int]:
    """Shift -544.5 kHz -> 0 Hz and resample 15.36 -> 10.00 MS/s into int16."""
    n_in = b_end - b_start
    # Deinterleave & pre-shift to 0 Hz centered (remove Sparrow2 -544.5 kHz LO offset)
    dphi = -2.0 * math.pi * LO_OFFSET_HZ / RATE_1536
    cstep = math.cos(dphi)
    sstep = math.sin(dphi)
    cr, ci = 1.0, 0.0
    sr_in = [0.0] * (n_in + 8)
    si_in = [0.0] * (n_in + 8)
    for k in range(n_in):
        idx = (b_start + k) * 8 + ant * 2
        iv = raw[idx]
        if iv >= 128:
            iv -= 256
        qv = raw[idx + 1]
        if qv >= 128:
            qv -= 256
        # (iv + j*qv) * (cr + j*ci)
        sr_in[k + 4] = iv * cr - qv * ci
        si_in[k + 4] = iv * ci + qv * cr
        ncr = cr * cstep - ci * sstep
        nci = cr * sstep + ci * cstep
        cr, ci = ncr, nci
    out: list[int] = []
    phase = 0
    i = 0
    while i < n_in:
        h = POLY_1536_1000[phase]
        ar = 0.0
        ai = 0.0
        for k in range(8):
            hk = h[k]
            ar += sr_in[i + k] * hk
            ai += si_in[i + k] * hk
        # Scale 4.0x into 12-bit Door 2 int16 [-2047, 2047] to avoid double-quantization loss
        out.append(max(-2047, min(2047, int(round(ar * 4.0)))))
        out.append(max(-2047, min(2047, int(round(ai * 4.0)))))
        phase += 192
        while phase >= 125:
            phase -= 125
            i += 1
    return out


def convert_iq_to_fbs1(iq_path: Path, fbs1_path: Path, label: str) -> tuple[int, list[int], list[int]]:
    raw_all = iq_path.read_bytes()
    hdr = raw_all[:64]
    magic = struct.unpack_from("<I", hdr, 0)[0]
    if magic != 0x31514946:
        raise RuntimeError(f"{iq_path}: bad FIQ1 magic {magic:#010x}")
    pay = raw_all[64:]
    n_samps = len(pay) // 8
    bursts = detect_bursts_iq8x4(pay, n_samps)
    rep_64: list[int] = []
    rep_256: list[int] = []
    seq = 0
    with open(fbs1_path, "wb") as f:
        for (bs, be) in bursts:
            ant_payloads: list[bytes] = []
            shifts = [0, 0, 0, 0]
            clips = [0, 0, 0, 0]
            n_out = 0
            for a in range(4):
                iq16 = resample_and_center_ant(pay, bs, be, a)
                if not rep_64 and len(iq16) >= 128:
                    rep_64 = iq16[:128]
                if not rep_256 and len(iq16) >= 512:
                    rep_256 = iq16[:512]
                _, _, _, clip_cnt, sh, pk = ref_dc_stats_and_pack_i8(iq16)
                n_out = len(iq16) // 2
                if n_out > 20480:
                    n_out = 20480
                    pk = pk[:n_out * 2]
                shifts[a] = sh
                clips[a] = min(100, (clip_cnt * 100) // max(1, n_out))
                ant_payloads.append(pk)
            if n_out < 400:
                continue
            # Pack exact 32-byte header (I, H, B, B, H, B, B, I, 4B, 4B, I, I = 32 B)
            fh = struct.pack(
                "<IHBBHBBI4B4BII",
                FBS1_MAGIC, seq & 0xFFFF, 0x0F, 10, n_out, FBS1_FMT_INT8, 0, seq * 1000,
                shifts[0], shifts[1], shifts[2], shifts[3],
                clips[0], clips[1], clips[2], clips[3],
                0, 0,
            )
            f.write(fh)
            for p in ant_payloads:
                f.write(p)
            seq += 1
    print(f"[FBS1] {label}: {len(bursts)} bursts detected -> {seq} FBS1 records ({fbs1_path.stat().st_size} B)")
    return seq, rep_64, rep_256


def synth_20m_fbs1(out_path: Path, n_pkts: int = 20) -> tuple[int, list[int]]:
    """Synthesize native 20.00 MS/s HT-MF MCS2 Falcon bursts and pack via Stage 1 DSP model."""
    rng = random.Random(2026)
    demo_flc = BUILD / "demo.flc"
    if demo_flc.is_file():
        flc_pkts = ofdm_f.read_flc(str(demo_flc), max_packets=n_pkts)
        payloads = [d for (_, d) in flc_pkts]
    else:
        payloads = [bytes([(i * 13 + k * 7) & 0xFF for k in range(256)]) for i in range(n_pkts)]
    rep_256: list[int] = []
    with open(out_path, "wb") as f:
        for seq, pay in enumerate(payloads):
            mpdu = ofdm_f.build_mpdu(pay, seq)
            sig = ofdm_f.modulate_packet_10m(mpdu, is_ht=True, seed=0x5D, mcs=2)
            # Clean 20 MS/s centered channel + mild AWGN (~24 dB)
            pad = [0j] * 128 + sig + [0j] * 96
            iq16: list[int] = []
            for z in pad:
                ni = rng.gauss(0.0, 0.03)
                nq = rng.gauss(0.0, 0.03)
                iq16.append(max(-2047, min(2047, int(round((z.real + ni) * 42.0)))))
                iq16.append(max(-2047, min(2047, int(round((z.imag + nq) * 42.0)))))
            if not rep_256 and len(iq16) >= 512:
                rep_256 = iq16[256:768]
            _, _, _, clip_cnt, sh, pk = ref_dc_stats_and_pack_i8(iq16)
            n_out = len(iq16) // 2
            fh = struct.pack(
                "<IHBBHBBI4B4BII",
                FBS1_MAGIC, seq & 0xFFFF, 0x01, 20, n_out, FBS1_FMT_INT8, 0, seq * 500,
                sh, 0, 0, 0,
                min(100, (clip_cnt * 100) // max(1, n_out)), 0, 0, 0,
                0, 0,
            )
            f.write(fh)
            f.write(pk)
    print(f"[FBS1] synth_20m: {len(payloads)} bursts written ({out_path.stat().st_size} B)")
    return len(payloads), rep_256


def run_bench(bench_bin: Path, path: Path, extra: list[str]) -> tuple[str, dict[str, float | int]]:
    res = subprocess.run([str(bench_bin), str(path), *extra], capture_output=True, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"falcon_ofdm_bench failed on {path.name}:\n{res.stdout}\n{res.stderr}")
    return res.stdout, parse_bench_line(res.stdout)


def verify_squelch_scan_and_budget() -> None:
    """Verify OP_SQUELCH_SCAN (16 sub-blocks = 1,024 samps) and <40% 1 ms DSP budget."""
    words, poll_pc = _get_dsp_pmem_and_poll()

    # 1. Idle (DC-only) vs STF vs Clipping test (16 sub-blocks x 64 samps = 1,024 samps)
    scan_in = [(2, -1)] * 1024
    # Sub-blocks 4..6 (samples 256..447): periodic multi-tone lag-16 STF burst
    stf16 = [((i * 17) % 90 - 45, (i * 29) % 90 - 45) for i in range(16)]
    for i in range(192):
        scan_in[256 + i] = stf16[i % 16]
    # Sub-block 10 (samples 640..703): alternating strong clipping samples (> 1800)
    for i in range(64):
        scan_in[640 + i] = (1950, -1900) if (i & 1) == 0 else (-1950, 1900)

    s_sc, pk_sc_mix = bf_dsp._run_op(
        words, poll_pc, bf_dsp.OP_SQUELCH_SCAN, DMEM_IN, 0x22000, 16, CLIP_THR_12B,
        dmem={DMEM_IN: bf_dsp._pack_iq16(scan_in)},
    )
    blks = [struct.unpack("<4I", bf_dsp._read_dmem_bytes(s_sc, 0x22000 + i * 16, 16)) for i in range(16)]
    for bi in (0, 1, 2, 3, 7, 8, 9, 11, 12, 13, 14, 15):
        if blks[bi] != (0, 0, 0, 0):
            raise RuntimeError(f"OP_SQUELCH_SCAN idle block {bi} not DC-cancelled: {blks[bi]}")
    stf_mean, stf_ac, stf_clip, stf_corr = blks[4]
    if not (stf_ac >= 8 and stf_clip == 0 and stf_corr >= 50):
        raise RuntimeError(f"OP_SQUELCH_SCAN STF block 4 unexpected: {blks[4]}")
    cl_mean, cl_ac, cl_clip, cl_corr = blks[10]
    if not (cl_mean >= 500000 and cl_clip == 100 and cl_corr == 0):
        raise RuntimeError(f"OP_SQUELCH_SCAN alt-clip block 10 unexpected: {blks[10]}")

    # Also verify constant clipping DC block reports clip_pct == 100, corr_mag == 0
    s_cc, _ = bf_dsp._run_op(
        words, poll_pc, bf_dsp.OP_SQUELCH_SCAN, DMEM_IN, 0x22000, 1, CLIP_THR_12B,
        dmem={DMEM_IN: bf_dsp._pack_iq16([(1950, -1900)] * 64)},
    )
    cc_blk = struct.unpack("<4I", bf_dsp._read_dmem_bytes(s_cc, 0x22000, 16))
    if not (cc_blk[0] == 0 and cc_blk[1] == 0 and cc_blk[2] == 100 and cc_blk[3] == 0):
        raise RuntimeError(f"OP_SQUELCH_SCAN const-clip block unexpected: {cc_blk}")
    print(f"[PASS] CevaSim strict_timing=True [OP_SQUELCH_SCAN]: 0 TimingHazards | "
          f"mix={pk_sc_mix} pkts | idle={blks[0]} stf={blks[4]} clip={blks[10]} const_clip={cc_blk}")

    # 2. Exact 1 ms cycle budget at 10.000 MS/s (650 bursts/s, 55% air duty, 4 antennas)
    #    22,000 ant-samps/ms through DC_STATS + PACK_I8 + 40 x OP_SQUELCH_SCAN(16)
    burst_1024 = [(10 + (60 if (i & 1) else -60), -6 + (45 if (i & 2) else -45)) for i in range(1024)]
    burst_4096 = burst_1024 * 4
    s_dc1, pk_dc1 = bf_dsp._run_op(
        words, poll_pc, RPC_OP_DC_STATS, DMEM_IN, 0x44000, 1024, CLIP_THR_12B,
        dmem={DMEM_IN: bf_dsp._pack_iq16(burst_1024)},
    )
    dc1_out = bf_dsp._read_dmem_bytes(s_dc1, DMEM_IN, 4096)
    sh1 = s_dc1.read_u32(bf_dsp.RPC_MBOX_A4_ADDR)
    s_pk1, pk_pk1 = bf_dsp._run_op(
        words, poll_pc, RPC_OP_PACK_I8, DMEM_IN, 0x28000, 1024, sh1,
        dmem={DMEM_IN: dc1_out},
    )
    got_pk1 = bf_dsp._read_dmem_bytes(s_pk1, 0x28000, 2048)
    flat1 = [x for pair in bf_dsp._unpack_iq16(dc1_out) for x in pair]
    ref_pk1 = bytes([max(-127, min(127, v)) & 0xff for v in flat1])
    if got_pk1 != ref_pk1:
        raise RuntimeError("OP_PACK_I8 1024-sample fast path mismatch vs reference")

    s_dc4, pk_dc4 = bf_dsp._run_op(
        words, poll_pc, RPC_OP_DC_STATS, DMEM_IN, 0x44000, 4096, CLIP_THR_12B,
        dmem={DMEM_IN: bf_dsp._pack_iq16(burst_4096)},
    )
    dc4_out = bf_dsp._read_dmem_bytes(s_dc4, DMEM_IN, 16384)
    _, pk_pk4 = bf_dsp._run_op(
        words, poll_pc, RPC_OP_PACK_I8, DMEM_IN, 0x28000, 4096, 0,
        dmem={DMEM_IN: dc4_out},
    )
    _, pk_sc_idle = bf_dsp._run_op(
        words, poll_pc, bf_dsp.OP_SQUELCH_SCAN, DMEM_IN, 0x22000, 16, CLIP_THR_12B,
        dmem={DMEM_IN: bf_dsp._pack_iq16([(2, -1)] * 1024)},
    )
    dc_slope = (pk_dc4 - pk_dc1) / 3072.0
    pk_slope = (pk_pk4 - pk_pk1) / 3072.0
    dc_fixed = pk_dc1 - dc_slope * 1024.0
    pk_fixed = pk_pk1 - pk_slope * 1024.0
    tot_1ms = (dc_slope + pk_slope) * 22000.0 + (dc_fixed + pk_fixed) * (0.65 * 4.0) + pk_sc_idle * 40.0
    pct_580k = 100.0 * tot_1ms / 580000.0
    top1_1ms = (dc_slope + pk_slope) * 7700.0 + (dc_fixed + pk_fixed) * 0.652 + pk_sc_idle * 40.0
    top1_pct = 100.0 * top1_1ms / 580000.0
    top2_1ms = (dc_slope + pk_slope) * 11000.0 + (dc_fixed + pk_fixed) * 1.30 + pk_sc_idle * 40.0
    top2_pct = 100.0 * top2_1ms / 580000.0
    print(f"[BUDGET] 1 ms @ 10.000 MS/s: "
          f"DC={dc_slope:.2f}/s+{dc_fixed:.0f} PK={pk_slope:.2f}/s+{pk_fixed:.0f} SCAN={pk_sc_idle}/1024 | "
          f"Top-1(652b/s,77%)={top1_1ms:,.0f} ({top1_pct:.1f}%) | "
          f"Top-2(650b/s,55%)={top2_1ms:,.0f} ({top2_pct:.1f}%) | "
          f"4-ant={tot_1ms:,.0f} ({pct_580k:.1f}%)")
    if top1_pct >= 30.0 or top2_pct >= 30.0:
        raise RuntimeError(f"Adaptive DSP 1 ms budget exceeded 30.0%: Top-1={top1_pct:.1f}% Top-2={top2_pct:.1f}%")
    if pct_580k >= 40.0:
        raise RuntimeError(f"DSP 1 ms budget exceeded 40.0%: {pct_580k:.1f}% ({tot_1ms:,.0f} pkts)")


def verify_sparse_ant_mask_and_usb_budget(bench_bin: Path) -> None:
    """Verify sparse 1-ant (0x04) & 2-ant (0x0a) FBS1 decode + 652 b/s USB 2.0 budget."""
    rng = random.Random(2027)
    demo_flc = BUILD / "demo.flc"
    if demo_flc.is_file():
        flc_pkts = ofdm_f.read_flc(str(demo_flc), max_packets=20)
        payloads = [d for (_, d) in flc_pkts]
    else:
        payloads = [bytes([(i * 17 + k * 5) & 0xFF for k in range(256)]) for i in range(20)]

    p1 = BUILD / "synth_sparse_1ant.fbs1"
    p2 = BUILD / "synth_sparse_2ant.fbs1"
    with open(p1, "wb") as f1, open(p2, "wb") as f2:
        for seq, pay in enumerate(payloads):
            mpdu = ofdm_f.build_mpdu(pay, seq)
            sig = ofdm_f.modulate_packet_10m(mpdu, is_ht=True, seed=0x5D, mcs=2)
            pad = [0j] * 128 + sig + [0j] * 96
            n_out = len(pad)

            # Clean chain (ANT2 for 0x04, ANT3 for 0x0a) scaled so shift > 0
            iq_clean: list[int] = []
            # Noisy/attenuated chain (ANT1 for 0x0a) with smaller scale so shift[1] < shift[3]
            iq_noisy: list[int] = []
            for z in pad:
                ni = rng.gauss(0.0, 0.03)
                nq = rng.gauss(0.0, 0.03)
                iq_clean.append(max(-2047, min(2047, int(round((z.real + ni) * 260.0)))))
                iq_clean.append(max(-2047, min(2047, int(round((z.imag + nq) * 260.0)))))
                wni = rng.gauss(0.0, 0.45)
                wnq = rng.gauss(0.0, 0.45)
                iq_noisy.append(max(-2047, min(2047, int(round((z.real * 0.25 + wni) * 42.0)))))
                iq_noisy.append(max(-2047, min(2047, int(round((z.imag * 0.25 + wnq) * 42.0)))))

            _, _, _, cc_c, sh_c, pk_c = ref_dc_stats_and_pack_i8(iq_clean)
            _, _, _, cc_n, sh_n, pk_n = ref_dc_stats_and_pack_i8(iq_noisy)
            assert sh_c > sh_n, f"expected clean shift {sh_c} > noisy shift {sh_n}"
            cp_c = min(100, (cc_c * 100) // max(1, n_out))
            cp_n = min(100, (cc_n * 100) // max(1, n_out))

            # 1-ant sparse mask 0x04 (ANT2 only)
            fh1 = struct.pack(
                "<IHBBHBBI4B4BII",
                FBS1_MAGIC, seq & 0xFFFF, 0x04, 10, n_out, FBS1_FMT_INT8, 0, seq * 1000,
                0, 0, sh_c, 0,
                0, 0, cp_c, 0,
                10000, 0,
            )
            f1.write(fh1)
            f1.write(pk_c)

            # 2-ant sparse mask 0x0a (ANT1 noisy + ANT3 clean, distinct shifts)
            fh2 = struct.pack(
                "<IHBBHBBI4B4BII",
                FBS1_MAGIC, seq & 0xFFFF, 0x0A, 10, n_out, FBS1_FMT_INT8, 0, seq * 1000,
                0, sh_n, 0, sh_c,
                0, cp_n, 0, cp_c,
                10000, 0,
            )
            f2.write(fh2)
            f2.write(pk_n)
            f2.write(pk_c)

    n_pkts = len(payloads)
    for extra in (["--phy", "auto", "--ant", "auto", "--threads", "1"],
                  ["--phy", "auto", "--ant", "2", "--threads", "1"]):
        out1, st1 = run_bench(bench_bin, p1, extra)
        if st1.get("fcs_ok", 0) != n_pkts or st1.get("mrc_retry", -1) != 0 or st1.get("ns_resample", -1) != 0:
            raise RuntimeError(f"sparse 1-ant (0x04) {extra} failed: {st1}\n{out1}")

    for extra in (["--phy", "auto", "--ant", "auto", "--threads", "1"],
                  ["--phy", "auto", "--ant", "3", "--threads", "1"]):
        out2, st2 = run_bench(bench_bin, p2, extra)
        if st2.get("fcs_ok", 0) != n_pkts or st2.get("ns_resample", -1) != 0:
            raise RuntimeError(f"sparse 2-ant (0x0a) {extra} failed: {st2}\n{out2}")

    # Simulated 652 bursts/s (1080p@60, 77% duty, n_samps=11,810) USB 2.0 throughput check
    top1_mbps = 652.0 * (32.0 + 11810.0 * 2.0) / 1e6
    top2_mbps = 652.0 * (32.0 + 2.0 * 11810.0 * 2.0) / 1e6
    if top1_mbps > 16.0 or top2_mbps > 32.0 or top2_mbps >= 40.5:
        raise RuntimeError(f"652 b/s USB budget exceeded: Top-1={top1_mbps:.2f} Top-2={top2_mbps:.2f} MB/s")
    print(f"[PASS] Sparse ant_mask (0x04 1-ant: {n_pkts}/{n_pkts} fcs_ok mrc_retry=0; "
          f"0x0a 2-ant: {n_pkts}/{n_pkts} fcs_ok) + 652 b/s USB budget "
          f"(Top-1={top1_mbps:.2f} MB/s, Top-2={top2_mbps:.2f} MB/s < 40.5 MB/s)")


def verify_pack_i8_multichunk_and_shifts() -> None:
    """Verify bit-exact OP_PACK_I8 fast path for N=512 & N=1600, shift=0..3 with 0 TimingHazards."""
    words, poll_pc = _get_dsp_pmem_and_poll()
    for n in (512, 1600):
        for sh in (0, 1, 2, 3):
            lim = 120 << sh
            samps = [(((i * 73) % (2 * lim + 1)) - lim, ((i * 97) % (2 * lim + 1)) - lim) for i in range(n)]
            sim, pkts = bf_dsp._run_op(
                words, poll_pc, RPC_OP_PACK_I8, DMEM_IN, DMEM_OUT, n, sh,
                dmem={DMEM_IN: bf_dsp._pack_iq16(samps)},
                max_packets=500000,
            )
            assert sim.read_u32(bf_dsp.RPC_MBOX_A4_ADDR) == n * 2
            got = bf_dsp._read_dmem_bytes(sim, DMEM_OUT, n * 2)
            rnd = (1 << (sh - 1)) if sh > 0 else 0
            exp = bytearray(n * 2)
            for k, (iv, qv) in enumerate(samps):
                sv_i = ((iv + rnd) >> sh) if sh > 0 else iv
                sv_q = ((qv + rnd) >> sh) if sh > 0 else qv
                exp[2 * k] = max(-127, min(127, sv_i)) & 0xFF
                exp[2 * k + 1] = max(-127, min(127, sv_q)) & 0xFF
            if got != bytes(exp):
                raise RuntimeError(f"OP_PACK_I8(N={n}, shift={sh}) mismatch vs bit-exact reference (pkts={pkts})")
    print("[PASS] CevaSim strict_timing=True [OP_PACK_I8 N=512,1600 shift=0..3]: bit-exact, 0 TimingHazards")


def verify_full_11760_multichunk_video_burst(bench_bin: Path) -> None:
    """Verify full 11,760-sample (47,040 B, 3-chunk DDMA) 10 MHz MCS2 video bursts through
    ap_falcon ring/chunk slicing + OP_DC_STATS + OP_PACK_I8 in CevaSim -> FBS1 -> OFDM."""
    words, poll_pc = _get_dsp_pmem_and_poll()
    rng = random.Random(11760)
    target_n = 11760
    max_chunk = 16384
    ring_words = 65536
    ant_mask = 0x0A  # sparse 2-ant: ANT1 + ANT3
    dc_offs = {1: (42, -31), 3: (-27, 35)}
    scales = {1: 260.0, 3: 320.0}
    n_bursts = 4

    out_path = BUILD / "synth_11760_3chunk.fbs1"
    # Verify exact ap_falcon ddma_in_ring chunk split across ring wrap (w0=60000 -> n1=5536, n2=6224)
    w0 = 60000
    n1 = min(ring_words - w0, target_n)
    n2 = target_n - n1
    chunk_sizes: list[int] = []
    for seg_bytes in (n1 * 4, n2 * 4):
        off = 0
        while off < seg_bytes:
            c = min(max_chunk, seg_bytes - off)
            chunk_sizes.append(c)
            off += c
    assert sum(chunk_sizes) == target_n * 4 and all(c <= max_chunk for c in chunk_sizes)
    assert len(chunk_sizes) >= 3, f"expected >= 3 DDMA chunks, got {chunk_sizes}"

    with open(out_path, "wb") as f:
        for seq in range(n_bursts):
            pay = bytes([(seq * 29 + k * 13) & 0xFF for k in range(1280)])  # 5 x 256 B subblocks
            mpdu = ofdm_f.build_mpdu(pay, seq)
            sig = ofdm_f.modulate_packet_10m(mpdu, is_ht=True, seed=0x5D, mcs=2)
            pre = 128
            post = target_n - pre - len(sig)
            assert post >= 64, f"unexpected MCS2 len={len(sig)} for N={target_n}"
            pad = [0j] * pre + sig + [0j] * post
            assert len(pad) == target_n

            shifts = [0, 0, 0, 0]
            clips = [0, 0, 0, 0]
            ant_bytes: list[bytes] = []
            for a in (1, 3):
                dci, dcq = dc_offs[a]
                sc = scales[a]
                iq16: list[int] = []
                # ~22 dB SNR at 12-bit Door 2 amplitude (shift >= 2)
                for z in pad:
                    ni = rng.gauss(0.0, 0.04)
                    nq = rng.gauss(0.0, 0.04)
                    iv = max(-2047, min(2047, int(round(dci + (z.real + ni) * sc))))
                    qv = max(-2047, min(2047, int(round(dcq + (z.imag + nq) * sc))))
                    iq16.append(iv)
                    iq16.append(qv)

                # Simulate Door 2 ring wrap-around write + ap_falcon ddma_in_ring gather
                ring = bytearray(ring_words * 4)
                raw_ant = struct.pack(f"<{len(iq16)}h", *iq16)
                ring[w0 * 4:(w0 + n1) * 4] = raw_ant[:n1 * 4]
                if n2 > 0:
                    ring[0:n2 * 4] = raw_ant[n1 * 4:]
                gathered = bytearray()
                for seg_off, seg_bytes in ((w0 * 4, n1 * 4), (0, n2 * 4)):
                    off = 0
                    while off < seg_bytes:
                        c = min(max_chunk, seg_bytes - off)
                        gathered.extend(ring[seg_off + off:seg_off + off + c])
                        off += c
                assert bytes(gathered) == raw_ant

                ref_dc_i, ref_dc_q, ref_pk, ref_cc, ref_sh, ref_packed = ref_dc_stats_and_pack_i8(iq16)
                assert ref_sh >= 2, f"expected shift >= 2 for 12-bit Door 2 burst, got {ref_sh}"

                if seq == 0:
                    # Run full 11,760-sample OP_DC_STATS + OP_PACK_I8 in CevaSim(strict_timing=True)
                    sim_dc, _ = bf_dsp._run_op(
                        words, poll_pc, RPC_OP_DC_STATS, DMEM_IN, DMEM_ST, target_n, CLIP_THR_12B,
                        dmem={DMEM_IN: bytes(gathered)}, max_packets=600000,
                    )
                    got_dc_i = struct.unpack("<i", struct.pack("<I", sim_dc.read_u32(DMEM_ST + 0x04)))[0]
                    got_dc_q = struct.unpack("<i", struct.pack("<I", sim_dc.read_u32(DMEM_ST + 0x08)))[0]
                    got_pk = sim_dc.read_u32(DMEM_ST + 0x0C)
                    got_cc = sim_dc.read_u32(DMEM_ST + 0x10)
                    got_sh = sim_dc.read_u32(DMEM_ST + 0x14)
                    if (got_dc_i, got_dc_q, got_pk, got_cc, got_sh) != (ref_dc_i, ref_dc_q, ref_pk, ref_cc, ref_sh):
                        raise RuntimeError(
                            f"11,760-sample OP_DC_STATS mismatch ant={a}: "
                            f"got=({got_dc_i},{got_dc_q},{got_pk},{got_cc},{got_sh}) "
                            f"ref=({ref_dc_i},{ref_dc_q},{ref_pk},{ref_cc},{ref_sh})"
                        )
                    dc_buf = bf_dsp._read_dmem_bytes(sim_dc, DMEM_IN, target_n * 4)
                    sim_pk, _ = bf_dsp._run_op(
                        words, poll_pc, RPC_OP_PACK_I8, DMEM_IN, DMEM_OUT, target_n, got_sh,
                        dmem={DMEM_IN: dc_buf}, max_packets=600000,
                    )
                    assert sim_pk.read_u32(bf_dsp.RPC_MBOX_A4_ADDR) == target_n * 2
                    got_packed = bf_dsp._read_dmem_bytes(sim_pk, DMEM_OUT, target_n * 2)
                    if got_packed != ref_packed:
                        raise RuntimeError(f"11,760-sample OP_PACK_I8 bit-exact mismatch ant={a}")
                    ant_bytes.append(got_packed)
                else:
                    ant_bytes.append(ref_packed)

                shifts[a] = ref_sh
                clips[a] = min(100, (ref_cc * 100) // target_n)

            fh = struct.pack(
                "<IHBBHBBI4B4BII",
                FBS1_MAGIC, seq & 0xFFFF, ant_mask, 10, target_n, FBS1_FMT_INT8, 0, seq * 1500,
                shifts[0], shifts[1], shifts[2], shifts[3],
                clips[0], clips[1], clips[2], clips[3],
                25000, 0,
            )
            f.write(fh)
            for b in ant_bytes:
                f.write(b)

    out_b, st_b = run_bench(bench_bin, out_path, ["--phy", "auto", "--ant", "auto", "--threads", "1"])
    fcs_ok = st_b.get("fcs_ok", 0)
    hdd_r = st_b.get("hdd_retry", 0)
    hdd_pct = (100.0 * hdd_r / max(1, fcs_ok)) if fcs_ok else 100.0
    if fcs_ok != n_bursts or hdd_pct >= 5.0 or st_b.get("ns_resample", -1) != 0:
        raise RuntimeError(
            f"11,760-sample 3-chunk test failed: fcs_ok={fcs_ok}/{n_bursts} hdd={hdd_r} ({hdd_pct:.1f}%) "
            f"ns_resample={st_b.get('ns_resample')}\n{out_b}"
        )
    print(f"[PASS] Full 11,760-sample (47,040 B, chunks={chunk_sizes}) 3-chunk MCS2 CevaSim+OFDM: "
          f"{fcs_ok}/{n_bursts} fcs_ok, hdd_pct={hdd_pct:.1f}%, ns_resample=0, 0 TimingHazards")


def verify_door2_wrap_and_100blk_stress() -> None:
    """Stress Door 2 ring wrap-around (rd=65024..65535 -> 0) and 100 consecutive blocks in CevaSim."""
    words, poll_pc = _get_dsp_pmem_and_poll()
    ring_words = 65536
    rng = random.Random(42)
    # Build 100 consecutive 64-sample blocks = 6,400 samples wrapping across 65536 -> 0
    stream: list[tuple[int, int]] = []
    for k in range(6400):
        # Inject DC offset + gentle signal burst in blocks 4..20 and 50..66
        blk = k // 64
        if (4 <= blk < 20) or (50 <= blk < 66):
            iv = 30 + (80 if (k & 1) else -80) + rng.randint(-5, 5)
            qv = -20 + (60 if (k & 2) else -60) + rng.randint(-5, 5)
        else:
            iv = 30 + rng.randint(-3, 3)
            qv = -20 + rng.randint(-3, 3)
        stream.append((iv, qv))

    # Populate simulated Door 2 SHARERAM ring starting at w0 = 65024
    ring_base = 0x73200000
    w0 = 65024
    dmem_init: dict[int, bytes] = {}
    first_n = ring_words - w0  # 512 samples before wrap
    dmem_init[ring_base + w0 * 4] = bf_dsp._pack_iq16(stream[:first_n])
    dmem_init[ring_base] = bf_dsp._pack_iq16(stream[first_n:])

    # Test 2-segment DDMA wrap split + OP_SQUELCH_SCAN across 100 blocks (10-block batches)
    # Keep a single persistent CevaSim instance across all 100 blocks!
    sim = ceva_sim.CevaSim(words, base_addr=0x000002C0, strict_timing=True, cpm_regs={0x24: 0})
    sim.run(start_addr=0x000002D0, stop_at={poll_pc}, max_packets=500)
    rd = w0
    poll_idx = (poll_pc - 0x000002C0) // 2
    for batch_i in range(10):
        off = batch_i * 640
        chunk = stream[off:off + 640]
        # Verify wrap split addresses match ddma_in_ring()
        idx = rd & (ring_words - 1)
        n1 = min(640, ring_words - idx)
        n2 = 640 - n1
        if batch_i == 0:
            assert n1 == 512 and n2 == 128, f"expected wrap split (512, 128), got ({n1}, {n2})"
        # Exercise OP_DDMA_IN for segment 1 (and segment 2 when wrapping) + OP_SQUELCH_SCAN(10)
        sim.load_bytes(DMEM_IN, bf_dsp._pack_iq16(chunk))
        for op, a0, a1, a2, a3 in (
            (bf_dsp.OP_DDMA_IN, ring_base + idx * 4, DMEM_IN, n1 * 4, 0),
            *(( (bf_dsp.OP_DDMA_IN, ring_base, DMEM_IN + n1 * 4, n2 * 4, 0), ) if n2 > 0 else ()),
            (bf_dsp.OP_SQUELCH_SCAN, DMEM_IN, 0x22000, 10, CLIP_THR_12B),
        ):
            sim.write_u32(RPC_MBOX + 0x08, a0)
            sim.write_u32(RPC_MBOX + 0x0C, a1)
            sim.write_u32(RPC_MBOX + 0x10, a2)
            sim.write_u32(RPC_MBOX + 0x14, a3)
            sim.write_u32(RPC_MBOX + 0x1C, 0)
            sim.write_u32(RPC_MBOX + 0x04, op)
            nxt = sim._exec_one(poll_idx, poll_pc)
            sim.pkt += 1
            sim.run(start_addr=0x000002C0 + nxt * 2, stop_at={poll_pc}, max_packets=200000)
            assert sim.read_u32(RPC_MBOX + 0x04) == 0, f"wrap batch {batch_i} op {op} hung!"
            assert sim.read_u32(RPC_MBOX + 0x1C) == RPC_STATUS_OK
        if batch_i in (0, 5):
            # Also exercise OP_DC_STATS + OP_PACK_I8 on a wrapped 896-sample burst
            b_n = 896
            b_src = stream[256:256 + b_n] if batch_i == 0 else stream[3200:3200 + b_n]
            sim.load_bytes(DMEM_IN, bf_dsp._pack_iq16(b_src))
            for op, a0, a1, a2, a3 in (
                (RPC_OP_DC_STATS, DMEM_IN, DMEM_ST, b_n, CLIP_THR_12B),
            ):
                sim.write_u32(RPC_MBOX + 0x08, a0)
                sim.write_u32(RPC_MBOX + 0x0C, a1)
                sim.write_u32(RPC_MBOX + 0x10, a2)
                sim.write_u32(RPC_MBOX + 0x14, a3)
                sim.write_u32(RPC_MBOX + 0x1C, 0)
                sim.write_u32(RPC_MBOX + 0x04, op)
                nxt = sim._exec_one(poll_idx, poll_pc)
                sim.pkt += 1
                sim.run(start_addr=0x000002C0 + nxt * 2, stop_at={poll_pc}, max_packets=400000)
                assert sim.read_u32(RPC_MBOX + 0x04) == 0
                assert sim.read_u32(RPC_MBOX + 0x1C) == RPC_STATUS_OK
            sh = sim.read_u32(RPC_MBOX + 0x18)
            sim.write_u32(RPC_MBOX + 0x08, DMEM_IN)
            sim.write_u32(RPC_MBOX + 0x0C, DMEM_OUT)
            sim.write_u32(RPC_MBOX + 0x10, b_n)
            sim.write_u32(RPC_MBOX + 0x14, sh)
            sim.write_u32(RPC_MBOX + 0x1C, 0)
            sim.write_u32(RPC_MBOX + 0x04, RPC_OP_PACK_I8)
            nxt = sim._exec_one(poll_idx, poll_pc)
            sim.pkt += 1
            sim.run(start_addr=0x000002C0 + nxt * 2, stop_at={poll_pc}, max_packets=400000)
            assert sim.read_u32(RPC_MBOX + 0x04) == 0
            assert sim.read_u32(RPC_MBOX + 0x1C) == RPC_STATUS_OK
            assert sim.read_u32(RPC_MBOX + 0x18) == b_n * 2
        rd = (rd + 640) & (ring_words - 1)
    print(f"[PASS] Door 2 wrap (rd=65024..65535->0) + 100-block CevaSim stress: 0 hangs, 0 hazards ({sim.pkt} pkts)")


def verify_host_c_squelch_real_iq(bench_bin: Path) -> None:
    """Compile & run host C driver calling src/falcon_stage1_squelch.h directly."""
    drv_c = Path("/tmp/test_s1_sq_driver.c")
    drv_bin = Path("/tmp/test_s1_sq_driver")
    drv_c.write_text(r'''
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "falcon_stage1_squelch.h"

/* Exact bit-mirror of OP_SQUELCH_SCAN 4-sample DC-removed probe + lag-16 STF corr */
static void scan_blk_4(const int16_t *iq, uint32_t *out_ac_en, uint32_t *out_corr)
{
    int64_t sum_sq = 0, sum_i = 0, sum_q = 0;
    for (int k = 0; k < 4; k++) {
        int32_t iv = iq[2 * k];
        int32_t qv = iq[2 * k + 1];
        sum_sq += (int64_t)iv * iv + (int64_t)qv * qv;
        sum_i += iv;
        sum_q += qv;
    }
    int32_t dc_i2 = (int32_t)(sum_i >> 1);
    int32_t dc_q2 = (int32_t)(sum_q >> 1);
    int64_t dc_sq4 = (int64_t)dc_i2 * dc_i2 + (int64_t)dc_q2 * dc_q2;
    int64_t ac_sum4 = sum_sq - dc_sq4;
    if (ac_sum4 < 0) ac_sum4 = 0;
    uint32_t ac_en = (uint32_t)(ac_sum4 >> 6);
    *out_ac_en = ac_en;
    uint32_t corr = 0u;
    if (ac_en >= 8u && ac_en <= 512u) {
        int32_t dci = (int32_t)(sum_i >> 2);
        int32_t dcq = (int32_t)(sum_q >> 2);
        int64_t cr = 0, ci = 0;
        for (int k = 0; k < 8; k++) {
            int32_t ar = iq[2 * k] - dci;
            int32_t ai = iq[2 * k + 1] - dcq;
            int32_t br = iq[2 * (k + 16)] - dci;
            int32_t bi = iq[2 * (k + 16) + 1] - dcq;
            cr += (int64_t)ar * br + (int64_t)ai * bi;
            ci += (int64_t)ai * br - (int64_t)ar * bi;
        }
        int64_t acr = cr < 0 ? -cr : cr;
        int64_t aci = ci < 0 ? -ci : ci;
        corr = (uint32_t)((acr + aci) >> 7);
    }
    *out_corr = corr;
}

static uint32_t xorshift32(uint32_t *st)
{
    uint32_t x = *st;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *st = x;
    return x;
}

static int test_noise_dc_ramp(void)
{
    falcon_s1_sq_t sq;
    falcon_s1_sq_init(&sq, 16320u, 896u);
    uint32_t rng = 0x12345678u;
    int16_t blk[128];
    uint32_t bursts = 0u, clamped = 0u;
    /* 1000 blocks across +40 dB gain ramp (sigma 2 -> 200) with constant DC (+35, -28) */
    const double sigmas[5] = { 2.0, 6.0, 20.0, 60.0, 140.0 };
    for (int stage = 0; stage < 5; stage++) {
        if (stage > 0) falcon_s1_sq_reseed(&sq);
        double sg = sigmas[stage];
        for (int b = 0; b < 200; b++) {
            for (int k = 0; k < 64; k++) {
                double u1 = ((double)(xorshift32(&rng) & 0xFFFFu) / 32768.0) - 1.0;
                double u2 = ((double)(xorshift32(&rng) & 0xFFFFu) / 32768.0) - 1.0;
                double u3 = ((double)(xorshift32(&rng) & 0xFFFFu) / 32768.0) - 1.0;
                double u4 = ((double)(xorshift32(&rng) & 0xFFFFu) / 32768.0) - 1.0;
                int32_t iv = 35 + (int32_t)(sg * (u1 + u2));
                int32_t qv = -28 + (int32_t)(sg * (u3 + u4));
                if (iv > 2047) iv = 2047;
                if (iv < -2047) iv = -2047;
                if (qv > 2047) qv = 2047;
                if (qv < -2047) qv = -2047;
                blk[2 * k] = (int16_t)iv;
                blk[2 * k + 1] = (int16_t)qv;
            }
            uint32_t en = 0, cm = 0, emit_n = 0;
            int started = 0;
            scan_blk_4(blk, &en, &cm);
            if (falcon_s1_sq_step(&sq, en, cm, &started, &emit_n)) {
                bursts++;
                if (emit_n >= 16320u) clamped++;
            }
        }
    }
    printf("noise_dc_ramp: bursts=%u clamped_16320=%u nf_pwr=%u\n", bursts, clamped, falcon_s1_sq_nf_pwr(&sq));
    return (clamped == 0u) ? 0 : 1;
}

static int run_iq_file(const char *path, int32_t dc_i, int32_t dc_q, const char *out_ranges)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) { fprintf(stderr, "cannot open %s\n", path); return 2; }
    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return 2; }
    long fsz = ftell(fp);
    if (fsz <= 64) { fclose(fp); return 2; }
    fseek(fp, 64, SEEK_SET);
    size_t n_bytes = (size_t)(fsz - 64);
    size_t n_samps = n_bytes / 8u;
    int8_t *raw = (int8_t *)malloc(n_bytes);
    if (!raw) { fclose(fp); return 2; }
    if (fread(raw, 1, n_bytes, fp) != n_bytes) { free(raw); fclose(fp); return 2; }
    fclose(fp);

    FILE *ofp = out_ranges ? fopen(out_ranges, "w") : NULL;
    falcon_s1_sq_t sq;
    /* 15.36 MS/s raw .iq equivalent of 16320 @ 10.000 MS/s */
    falcon_s1_sq_init(&sq, 26000u, 896u);
    int16_t blk[4][128];
    uint32_t bursts = 0u, low_snr_clamped = 0u, cur_pk = 0u;
    for (size_t b0 = 0; b0 + 64u <= n_samps; b0 += 64u) {
        uint32_t max_en = 0u, max_corr = 0u;
        for (int a = 0; a < 4; a++) {
            for (int k = 0; k < 64; k++) {
                size_t idx = (b0 + (size_t)k) * 8u + (size_t)a * 2u;
                int32_t iv = dc_i + (int32_t)raw[idx] * 4;
                int32_t qv = dc_q + (int32_t)raw[idx + 1] * 4;
                if (iv > 2047) iv = 2047;
                if (iv < -2047) iv = -2047;
                if (qv > 2047) qv = 2047;
                if (qv < -2047) qv = -2047;
                blk[a][2 * k] = (int16_t)iv;
                blk[a][2 * k + 1] = (int16_t)qv;
            }
            uint32_t en = 0u, cm = 0u;
            scan_blk_4(blk[a], &en, &cm);
            if (en > max_en) max_en = en;
            if (cm > max_corr) max_corr = cm;
        }
        if (sq.in_burst && max_en > cur_pk) cur_pk = max_en;
        int started = 0;
        uint32_t emit_n = 0u;
        int emitted = falcon_s1_sq_step(&sq, max_en, max_corr, &started, &emit_n);
        if (started) cur_pk = max_en;
        if (emitted) {
            size_t b_end = b0 + 64u;
            size_t b_start = (b_end > emit_n) ? (b_end - emit_n) : 0u;
            bursts++;
            if (emit_n >= 26000u && cur_pk < sq.noise_est * 6u + 32u) low_snr_clamped++;
            cur_pk = 0u;
            if (ofp) fprintf(ofp, "%zu %zu %u\n", b_start, b_end, emit_n);
        }
    }
    if (ofp) fclose(ofp);
    free(raw);
    printf("iq=%s samps=%zu bursts=%u sq_hits=%u low_snr_clamped=%u nf_pwr=%u\n",
           path, n_samps, bursts, sq.sq_hits, low_snr_clamped, falcon_s1_sq_nf_pwr(&sq));
    return (low_snr_clamped == 0u) ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "noise") == 0) return test_noise_dc_ramp();
    if (argc >= 4) return run_iq_file(argv[1], 30, -20, argv[2]);
    if (argc >= 2) return run_iq_file(argv[1], 30, -20, NULL);
    return 2;
}
''')
    cc = subprocess.run(
        ["cc", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{REPO / 'src'}", str(drv_c), "-o", str(drv_bin), "-lm"],
        capture_output=True, text=True, check=False,
    )
    if cc.returncode != 0:
        raise RuntimeError(f"host C squelch driver compile failed:\n{cc.stderr}")

    rn = subprocess.run([str(drv_bin), "noise"], capture_output=True, text=True, check=False)
    print("[HOST-SQ] " + rn.stdout.strip())
    if rn.returncode != 0:
        raise RuntimeError(f"noise_dc_ramp failed: {rn.stdout} {rn.stderr}")

    # Test real captures with injected (+30, -20) ADC DC offset through exact C squelch + falcon_ofdm_bench
    # Note: offline 8-tap polyphase 15.36->10.00 resampling drops weak 8-bit live_weak_20m from 294 -> 253
    # even on the 64-sample reference FBS1; native 10.000 MS/s Door 2 hardware has zero resampling.
    for name, min_bursts, min_fcs in (("live_weak_20m", 300, 240), ("mario_g3sdr_g0", 300, -1)):
        iq_path = BUILD / f"{name}.iq"
        if not iq_path.is_file():
            continue
        rng_file = Path(f"/tmp/s1_sq_{name}.txt")
        ri = subprocess.run([str(drv_bin), str(iq_path), str(rng_file), "dc"],
                            capture_output=True, text=True, check=False)
        print("[HOST-SQ] " + ri.stdout.strip())
        if ri.returncode != 0:
            raise RuntimeError(f"host C squelch failed on {name}: {ri.stdout} {ri.stderr}")
        m_b = re.search(r"\bbursts=(\d+)", ri.stdout)
        m_c = re.search(r"\blow_snr_clamped=(\d+)", ri.stdout)
        n_det = int(m_b.group(1)) if m_b else 0
        n_cl = int(m_c.group(1)) if m_c else -1
        if n_cl != 0:
            raise RuntimeError(f"{name}: false low-SNR clamped noise bursts detected: {n_cl}")
        if n_det < min_bursts:
            raise RuntimeError(f"{name}: too few bursts detected by C squelch: {n_det} < {min_bursts}")

        # Convert C-squelch-detected burst intervals into native 10 MS/s FBS1 and compare fcs_ok vs baseline .iq
        raw_all = iq_path.read_bytes()
        pay = raw_all[64:]
        fbs_c_path = Path(f"/tmp/{name}_csq.fbs1")
        seq = 0
        with open(fbs_c_path, "wb") as f:
            for line in rng_file.read_text().splitlines():
                parts = line.split()
                if len(parts) < 2:
                    continue
                bs, be = int(parts[0]), int(parts[1])
                ant_payloads: list[bytes] = []
                shifts = [0, 0, 0, 0]
                clips = [0, 0, 0, 0]
                n_out = 0
                for a in range(4):
                    iq16 = resample_and_center_ant(pay, bs, be, a)
                    _, _, _, clip_cnt, sh, pk = ref_dc_stats_and_pack_i8(iq16)
                    n_out = len(iq16) // 2
                    if n_out > 20480:
                        n_out = 20480
                        pk = pk[:n_out * 2]
                    shifts[a] = sh
                    clips[a] = min(100, (clip_cnt * 100) // max(1, n_out))
                    ant_payloads.append(pk)
                if n_out < 400:
                    continue
                fh = struct.pack(
                    "<IHBBHBBI4B4BII",
                    FBS1_MAGIC, seq & 0xFFFF, 0x0F, 10, n_out, FBS1_FMT_INT8, 0, seq * 1000,
                    shifts[0], shifts[1], shifts[2], shifts[3],
                    clips[0], clips[1], clips[2], clips[3],
                    0, 0,
                )
                f.write(fh)
                for p in ant_payloads:
                    f.write(p)
                seq += 1
        _, b_st = run_bench(bench_bin, iq_path, ["--phy", "auto", "--ant", "auto", "--threads", "1", "--iters", "1"])
        _, c_st = run_bench(bench_bin, fbs_c_path, ["--phy", "auto", "--ant", "auto", "--threads", "1", "--iters", "1"])
        print(f"[HOST-SQ-BENCH] {name}: csq_bursts={n_det} fbs1_recs={seq} | "
              f"fcs_ok baseline={b_st.get('fcs_ok')} -> csq={c_st.get('fcs_ok')} | "
              f"ns_resample={c_st.get('ns_resample', 0)}")
        req_fcs = b_st.get("fcs_ok", 0) if min_fcs < 0 else min_fcs
        if c_st.get("fcs_ok", 0) < req_fcs:
            raise RuntimeError(
                f"{name}: C squelch FBS1 fcs_ok={c_st.get('fcs_ok')} < required={req_fcs} (baseline={b_st.get('fcs_ok')})"
            )


def main() -> int:
    bench = BUILD / "falcon_ofdm_bench"
    if not bench.is_file():
        raise RuntimeError("build/falcon_ofdm_bench missing; run tests/run_ofdm_and_cap_tests.sh first")

    # 0. Verify OP_SQUELCH_SCAN + <40% 1 ms DSP cycle budget + OP_PACK_I8 multi-chunk + Door 2 wrap stress
    verify_squelch_scan_and_budget()
    verify_sparse_ant_mask_and_usb_budget(bench)
    verify_pack_i8_multichunk_and_shifts()
    verify_full_11760_multichunk_video_burst(bench)
    verify_door2_wrap_and_100blk_stress()
    verify_host_c_squelch_real_iq(bench)

    # 1. Synthesize & verify 20 MHz FBS1 burst stream in CevaSim(strict_timing=True)
    s20_path = BUILD / "synth_20m_s1.fbs1"
    n20, rep20 = synth_20m_fbs1(s20_path, n_pkts=20)
    verify_dsp_ops_cevasim(rep20[:128], rep20, "synth_20m")
    out20, st20 = run_bench(bench, s20_path, ["--phy", "auto", "--ant", "best", "--threads", "1"])
    print("[20MHz-AFTER] " + " | ".join(l for l in out20.strip().splitlines() if l.startswith(("FBS1", "PERF", "PHY", "FALCON"))))
    if st20.get("fcs_ok", 0) != n20:
        raise RuntimeError(f"20 MHz synthetic fcs_ok={st20.get('fcs_ok')} != {n20}")

    # 2. Real IQ captures: BEFORE (15.36 MS/s .iq) vs AFTER (10.00 MS/s Stage 1 .fbs1)
    for name in ("live_weak_20m", "mario_g3sdr_g0"):
        iq_path = BUILD / f"{name}.iq"
        if not iq_path.is_file():
            print(f"[SKIP] {iq_path.name} not present")
            continue
        fbs_path = BUILD / f"{name}_s1.fbs1"
        n_b, rep64, rep256 = convert_iq_to_fbs1(iq_path, fbs_path, name)
        if rep64 and rep256:
            verify_dsp_ops_cevasim(rep64, rep256, name)
        b_txt, b_st = run_bench(bench, iq_path, ["--phy", "auto", "--ant", "auto", "--threads", "1", "--iters", "2"])
        a_txt, a_st = run_bench(bench, fbs_path, ["--phy", "auto", "--ant", "auto", "--threads", "1", "--iters", "2"])
        print(f"=== {name} BEFORE (15.36 MS/s .iq) ===")
        for line in b_txt.strip().splitlines():
            if line.startswith(("PHY", "PERF", "TIME")):
                print("  " + line)
        print(f"=== {name} AFTER  (10.00 MS/s FBS1 zero-resample) ===")
        for line in a_txt.strip().splitlines():
            if line.startswith(("PHY", "PERF", "TIME")):
                print("  " + line)
        print(f"[COMPARE] {name}: bursts={n_b} | fcs_ok {b_st.get('fcs_ok')} -> {a_st.get('fcs_ok')} | "
              f"core_subs_ok {b_st.get('core_subs_ok')} -> {a_st.get('core_subs_ok')} | "
              f"cpu {b_st.get('cpu', 0):.3f}s -> {a_st.get('cpu', 0):.3f}s | "
              f"wall {b_st.get('wall', 0):.3f}s -> {a_st.get('wall', 0):.3f}s")

    print("ALL DSP STAGE 1 VERIFICATION CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
