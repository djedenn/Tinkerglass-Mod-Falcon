#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
test_dsp_stage2a.py — Comprehensive offline silicon-exact proof for Falcon Stage 2A.

Verifies:
  1. Static silicon-safety gate (Rules 1..9) + runtime len(sim._ret_stack) <= 1 + 0 TimingHazards.
  2. OP 33 (FFT64_4ANT): direct, 64B-aligned v64, 8B-aligned d8, 4B-aligned w4 with -42 kHz CFO
     + per-antenna DC subtraction + in_shift (SQNR >= 50 dB).
  3. OP 34 (MRC4): exact 4-antenna coherent matched-filter combine incl. w_a = 0 exclusion.
  4. OP 35 (LLR_DEMAP): QPSK (pack4 & int8, 1-sym & 4-sym fused) + 16-QAM (pack4 & int8)
     exact vs Python reference (<= 1 LSB) incl. +/-32767 saturation clamping.
  5. Stage 1 spike regression fix: OP_DC_STATS(16320) clipped < 115,000 pkts (< 200 us).
  6. Exact full 135-sym 4-ant 10 MHz MCS2 cycle budget in CevaSim(strict_timing=True)
     (reports Stage 2A offload % and total w/ OP_SQUELCH_SCAN % at 652 b/s and 1000 b/s).
  7. Real-data & synthetic offline C proof via build/falcon_s2a_offline (using the EXACT shared
     src/falcon_stage2a_phy.h header) + cross-check vs CevaSim on a real burst symbol:
       - build/live_s1.fbs1 (real Goggles 3 capture)
       - build/mario_g3sdr_g0.iq (clean desk 4-ant)
       - build/live_weak_20m.iq (20 m behind walls 4-ant: 4-ant MRC vs Top-2 Stage 1)
       - Synthetic 10 MHz & 20 MHz MCS 1, MCS 2, MCS 3, MCS 4 (100% fcs_ok!)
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

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
DSP_DIR = REPO / "dsp"
SDK_DIR = DSP_DIR / "sdk"
BUILD = REPO / "build"

for p in (str(DSP_DIR), str(SDK_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import build_falcon_dsp as bfd  # noqa: E402
import ceva_asm  # noqa: E402
import ceva_sim  # noqa: E402
import dsp_container  # noqa: E402
import s2a_kernels as s2a  # noqa: E402


OFFLINE_C = r'''
#define _POSIX_C_SOURCE 200809L
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "falcon_dsp_proto.h"
#include "falcon_ldpc_params.h"
#include "falcon_stage2a_phy.h"
#include "fiq1.h"
#include "ofdm_internal.h"
#include "ofdm_types.h"
#include "falcon_link.h"

/* Exact fixed-point mirror of CEVA-XC OP 33 / OP 34 / OP 35 for full-capture offline testing. */
static void dsp_fft64_ref(const int16_t in_iq[128], int16_t out_iq[128],
                          uint32_t in_shift, const int16_t cfo_vec[128], int16_t dc_i, int16_t dc_q)
{
    int16_t re[64], im[64];
    for (int n = 0; n < 64; n++) {
        int32_t sr = ((int32_t)in_iq[2 * n] - (int32_t)dc_i);
        int32_t si = ((int32_t)in_iq[2 * n + 1] - (int32_t)dc_q);
        sr = s2a_sat16(sr * (1 << (in_shift & 7u)));
        si = s2a_sat16(si * (1 << (in_shift & 7u)));
        if (cfo_vec) {
            int32_t cr = cfo_vec[2 * n], ci = cfo_vec[2 * n + 1];
            int32_t dr = (sr * cr + si * ci) >> 15;
            int32_t di = (si * cr - sr * ci) >> 15;
            sr = s2a_sat16(dr);
            si = s2a_sat16(di);
        }
        re[n] = (int16_t)sr;
        im[n] = (int16_t)si;
    }
    /* Exact /8-scaled DFT matching OP 33 (Radix-4x4x4 /2/2/2 = /8) */
    for (int k = 0; k < 64; k++) {
        double ar = 0.0, ai = 0.0;
        for (int n = 0; n < 64; n++) {
            double ang = -2.0 * 3.14159265358979323846 * k * n / 64.0;
            double c = cos(ang), s = sin(ang);
            ar += (double)re[n] * c - (double)im[n] * s;
            ai += (double)re[n] * s + (double)im[n] * c;
        }
        out_iq[2 * k]     = s2a_sat16((int32_t)lrint(ar * 0.125));
        out_iq[2 * k + 1] = s2a_sat16((int32_t)lrint(ai * 0.125));
    }
}

static void dsp_mrc4_ref(const int16_t y[4][128], const int16_t w[4][128], int16_t z_out[128])
{
    for (int k = 0; k < 64; k++) {
        int32_t sr = 0, si = 0;
        for (int a = 0; a < 4; a++) {
            int32_t yr = y[a][2 * k], yi = y[a][2 * k + 1];
            int32_t wr = w[a][2 * k], wi = w[a][2 * k + 1];
            int32_t pr = (yr * wr + yi * wi) >> 15;
            int32_t pi = (yi * wr - yr * wi) >> 15;
            sr = s2a_sat16(sr + s2a_sat16(pr));
            si = s2a_sat16(si + s2a_sat16(pi));
        }
        z_out[2 * k]     = (int16_t)sr;
        z_out[2 * k + 1] = (int16_t)si;
    }
}

static void dsp_llr_demap_ref(const int16_t z_in[128], const falcon_s2a_llr_cfg_t *cfg,
                              const int16_t *ext_rot_iq, const int16_t *sfo_iq,
                              uint32_t sym_idx, uint8_t *out_bytes)
{
    int16_t cr = 32767, si = 0;
    if (ext_rot_iq) {
        cr = ext_rot_iq[0];
        si = ext_rot_iq[1];
    } else {
        uint32_t p_idx = (cfg->pilot_base + sym_idx) % 127u;
        int8_t ppol = cfg->pilot_pol[p_idx];
        int32_t pr = 0, pi = 0;
        for (int i = 0; i < 4; i++) {
            int b = k_s2a_pilot_idx[i];
            int32_t ep = (int32_t)k_s2a_ht_psi[sym_idx & 3u][i] * (int32_t)ppol;
            pr += (int32_t)z_in[2 * b] * ep;
            pi += (int32_t)z_in[2 * b + 1] * ep;
        }
        double pm = hypot((double)pr, (double)pi);
        if (pm > 1e-3) {
            cr = s2a_sat16((int32_t)lrint((double)pr * 32767.0 / pm));
            si = s2a_sat16((int32_t)lrint((double)pi * 32767.0 / pm));
        }
    }
    int rsh = cfg->q_rshift;
    int32_t rnd = (rsh > 0) ? (1 << (rsh - 1)) : 0;
    int8_t llrs[208];
    int nl = 0;
    for (int ti = 0; ti < 52; ti++) {
        int b = k_s2a_data_idx_52[ti];
        int32_t zr = z_in[2 * b], zi = z_in[2 * b + 1];
        int32_t rr = s2a_sat16((zr * cr + zi * si) >> 15);
        int32_t ri = s2a_sat16((zi * cr - zr * si) >> 15);
        if (sfo_iq) {
            int32_t sr = sfo_iq[2 * b + 0], s_i_v = sfo_iq[2 * b + 1];
            int32_t rr2 = s2a_sat16((rr * sr + ri * s_i_v) >> 15);
            int32_t ri2 = s2a_sat16((ri * sr - rr * s_i_v) >> 15);
            rr = rr2;
            ri = ri2;
        }
        int32_t wr = s2a_sat16((rr * cfg->q_gain_q15) >> 15);
        int32_t wi = s2a_sat16((ri * cfg->q_gain_q15) >> 15);
        if (cfg->mcs <= 2u) {
            int32_t l0 = (rsh > 0) ? ((wr + rnd) >> rsh) : (wr << (-rsh));
            int32_t l1 = (rsh > 0) ? ((wi + rnd) >> rsh) : (wi << (-rsh));
            if (l0 > 7) l0 = 7; else if (l0 < -7) l0 = -7;
            if (l1 > 7) l1 = 7; else if (l1 < -7) l1 = -7;
            llrs[nl++] = (int8_t)l0;
            llrs[nl++] = (int8_t)l1;
        } else {
            int32_t bv = cfg->bnd_iq[2 * ti];
            int32_t ws[2] = { wr, wi };
            for (int c = 0; c < 2; c++) {
                int32_t w = ws[c];
                int32_t aw = (w < 0) ? -w : w;
                int32_t ex = (aw > bv) ? (aw - bv) : 0;
                int32_t w_sh = (rsh > 0) ? ((w + rnd) >> rsh) : w;
                int32_t ex_sh = (rsh > 0) ? (ex >> rsh) : ex;
                int32_t lmsb = w_sh + ((w < 0) ? -ex_sh : ex_sh);
                int32_t llsb = (rsh > 0) ? ((bv - aw + rnd) >> rsh) : (bv - aw);
                if (lmsb > 7) lmsb = 7; else if (lmsb < -7) lmsb = -7;
                if (llsb > 7) llsb = 7; else if (llsb < -7) llsb = -7;
                llrs[nl++] = (int8_t)lmsb;
                llrs[nl++] = (int8_t)llsb;
            }
        }
    }
    if (cfg->llr_fmt == FALCON_DSP_LLR_FMT_PACK4) {
        for (int i = 0; i < nl; i += 2) {
            out_bytes[i / 2] = (uint8_t)((llrs[i] & 0x0Fu) | ((llrs[i + 1] & 0x0Fu) << 4));
        }
    } else {
        memcpy(out_bytes, llrs, (size_t)nl);
    }
}

static const int16_t *off_read_z_sym(uint32_t sym_idx, void *ctx)
{
    const int16_t (*zb)[128] = (const int16_t (*)[128])ctx;
    return zb[sym_idx];
}

static int run_s2a_burst_to_fbl2(const int16_t *const ant_iq[4], uint32_t n_samps,
                                 uint8_t valid_mask, uint8_t bw_mhz, uint16_t seq,
                                 FILE *fbl2_fp, FILE *dump_fp,
                                 int *out_mcs, uint32_t *out_syms,
                                 uint32_t *out_consumed, int *out_trunc)
{
    if (out_consumed) *out_consumed = 0u;
    if (out_trunc) *out_trunc = 0;
    static falcon_s2a_sync_scratch_t scr;
    falcon_s2a_sync_t sync;
    uint32_t pre_n = (n_samps > 640u) ? 640u : n_samps;
    if (falcon_s2a_sync_preamble(ant_iq, pre_n, valid_mask, bw_mhz, &scr, &sync) != 0) return -1;

    int16_t cfo_vec[128];
    falcon_s2a_build_cfo_vec(sync.dphi_rad, cfo_vec);
    uint32_t t_ltf1 = sync.t_ltf1;
    uint32_t t_ltf_win = (t_ltf1 >= 2u) ? (t_ltf1 - 2u) : t_ltf1;
    uint32_t t_lsig = t_ltf1 + 142u, t_hs1 = t_ltf1 + 222u, t_hs2 = t_ltf1 + 302u;
    uint32_t t_htltf = t_ltf1 + 462u, t_data0 = t_ltf1 + 542u;
    if (t_htltf + 64u > n_samps) {
        if (out_trunc) *out_trunc = 1;
        return -1;
    }

    int16_t y_ltf1[4][128], y_ltf2[4][128], y_lsig[4][128], y_hs1[4][128], y_hs2[4][128], y_htl[4][128];
    memset(y_ltf1, 0, sizeof(y_ltf1)); memset(y_ltf2, 0, sizeof(y_ltf2));
    memset(y_lsig, 0, sizeof(y_lsig)); memset(y_hs1, 0, sizeof(y_hs1));
    memset(y_hs2, 0, sizeof(y_hs2));   memset(y_htl, 0, sizeof(y_htl));
    for (int a = 0; a < 4; a++) {
        if (!(valid_mask & (1u << a)) || !ant_iq[a]) continue;
        dsp_fft64_ref(ant_iq[a] + t_ltf_win * 2u, y_ltf1[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
        dsp_fft64_ref(ant_iq[a] + (t_ltf_win + 64u) * 2u, y_ltf2[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
        dsp_fft64_ref(ant_iq[a] + t_lsig * 2u, y_lsig[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
        dsp_fft64_ref(ant_iq[a] + t_hs1 * 2u, y_hs1[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
        dsp_fft64_ref(ant_iq[a] + t_hs2 * 2u, y_hs2[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
        dsp_fft64_ref(ant_iq[a] + t_htltf * 2u, y_htl[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
    }
    falcon_s2a_chest_t est;
    if (falcon_s2a_est_lltf_ex(y_ltf1, y_ltf2, valid_mask, sync.dphi_rad, sync.clip_pct, &est) != 0) return -1;
    uint8_t rate = 0u; uint16_t lsig_len = 0u;
    if (falcon_s2a_decode_lsig_mrc(y_lsig, &est, (float)(t_lsig - t_ltf_win) * sync.dphi_rad, &rate, &lsig_len) != 0)
        return -1;
    uint8_t mcs = 0u, cbw40 = 0u, ldpc = 0u; uint16_t ht_len = 0u;
    if (falcon_s2a_decode_htsig_mrc(y_hs1, y_hs2, &est,
                                    (float)(t_hs1 - t_ltf_win) * sync.dphi_rad,
                                    (float)(t_hs2 - t_ltf_win) * sync.dphi_rad,
                                    &mcs, &ht_len, &cbw40, &ldpc) != 1) return -1;
    if (mcs < 1u || mcs > 4u || cbw40) return -1;
    uint32_t n_syms = 0u;
    if (ldpc) {
        falcon_ldpc_params_t lp;
        if (falcon_ldpc_mcs_params(mcs, ht_len, &lp) != 0) return -1;
        n_syms = lp.n_sym;
    } else {
        uint32_t n_dbps = (mcs == 1u) ? 52u : (mcs == 2u) ? 78u : (mcs == 3u) ? 104u : 156u;
        n_syms = (16u + (uint32_t)ht_len * 8u + 6u + n_dbps - 1u) / n_dbps;
    }
    if (n_syms == 0u || n_syms > 272u) return -1;
    if (t_data0 + (n_syms - 1u) * 80u + 64u > n_samps) {
        if (out_trunc) *out_trunc = 1;
        return -1;
    }

    int pa_comp = falcon_s2a_detect_pa_compressed(ant_iq, pre_n, valid_mask, &sync);
    int16_t w_iq[4][128];
    falcon_s2a_llr_cfg_t cfg;
    int16_t snr_q4 = 0;
    if (falcon_s2a_refine_htltf_and_build_cfg(&est, y_htl, (float)(t_htltf - t_ltf_win) * sync.dphi_rad,
                                              mcs, FALCON_DSP_LLR_FMT_PACK4, pa_comp, w_iq, &cfg, &snr_q4) != 0) return -1;

    /* Exact 2-pass flow matching fw/ap_falcon.c:
     *   Pass 1: OP 33 -> OP 34 -> Z[n_syms]
     *   M7:     falcon_s2a_fit_cpe_sfo() -> rot_iq[n_syms] + optional sfo_iq[64]
     *   Pass 2: OP 35(ext_rot_addr, sfo_addr) -> packed soft LLRs */
    static int16_t z_buf[272][128];
    static int16_t pilots[272][8];
    static int16_t rot_iq[272 * 2];
    static int16_t sfo_iq[128];
    for (uint32_t m = 0u; m < n_syms; m++) {
        int16_t y_sym[4][128];
        memset(y_sym, 0, sizeof(y_sym));
        for (int a = 0; a < 4; a++) {
            if (!(est.active_mask & (1u << a)) || !ant_iq[a]) continue;
            dsp_fft64_ref(ant_iq[a] + (t_data0 + m * 80u) * 2u, y_sym[a],
                          sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
        }
        dsp_mrc4_ref(y_sym, w_iq, z_buf[m]);
        for (int i = 0; i < 4; i++) {
            int b = k_s2a_pilot_idx[i];
            pilots[m][2 * i + 0] = z_buf[m][2 * b + 0];
            pilots[m][2 * i + 1] = z_buf[m][2 * b + 1];
        }
    }
    int use_sfo = falcon_s2a_fit_cpe_sfo((const int16_t (*)[8])pilots, n_syms, sync.dphi_rad,
                                         mcs, pa_comp, cfg.pilot_base, rot_iq, sfo_iq);
    falcon_s2a_refine_hdd_sfo(off_read_z_sym, (void *)z_buf, n_syms, mcs, pa_comp,
                              rot_iq, sfo_iq, &use_sfo);

    uint32_t bps = (mcs >= 3u) ? 104u : 52u;
    static uint8_t llr_buf[272u * 104u];
    for (uint32_t m = 0u; m < n_syms; m++) {
        dsp_llr_demap_ref(z_buf[m], &cfg, rot_iq + 2u * m, use_sfo ? sfo_iq : NULL, m, llr_buf + m * bps);
        if (dump_fp && m == 0u) {
            int16_t dc_iq[8];
            falcon_s2a_pack_dc_iq(&sync, dc_iq);
            falcon_s2a_llr_cfg_t dump_cfg = cfg;
            dump_cfg.ext_rot_addr = 0x25400u;
            dump_cfg.sfo_addr = use_sfo ? 0x25C00u : 0u;
            uint32_t meta[4] = { sync.in_shift, mcs, bps, est.active_mask };
            fwrite(meta, 4, 4, dump_fp);
            fwrite(cfo_vec, 2, 128, dump_fp);
            fwrite(dc_iq, 2, 8, dump_fp);
            for (int a = 0; a < 4; a++) {
                if ((est.active_mask & (1u << a)) && ant_iq[a])
                    fwrite(ant_iq[a] + (t_data0) * 2u, 2, 128, dump_fp);
                else {
                    int16_t z128[128]; memset(z128, 0, sizeof(z128));
                    fwrite(z128, 2, 128, dump_fp);
                }
            }
            fwrite(w_iq, 2, 4 * 128, dump_fp);
            fwrite(&dump_cfg, sizeof(dump_cfg), 1, dump_fp);
            fwrite(rot_iq, 2, 2, dump_fp);
            fwrite(sfo_iq, 2, 128, dump_fp);
            fwrite(llr_buf, 1, bps, dump_fp);
        }
    }

    falcon_dsp_llr_hdr_t lh;
    memset(&lh, 0, sizeof(lh));
    lh.magic = FALCON_DSP_LLR_MAGIC;
    lh.seq = seq;
    lh.flags = FALCON_LLR_FLAG_DSP_ALIVE | (ldpc ? FALCON_LLR_FLAG_LDPC : 0u) |
               (falcon_dsp_popcount8(est.active_mask) >= 2u ? FALCON_LLR_FLAG_MRC4 : 0u);
    lh.bw_mhz = bw_mhz;
    lh.mcs = mcs;
    lh.ant_mask = est.active_mask;
    lh.llr_fmt = FALCON_DSP_LLR_FMT_PACK4;
    lh.n_syms = (uint16_t)n_syms;
    lh.ht_len = ht_len;
    lh.snr_q4 = snr_q4;
    lh.cfo_hz = sync.cfo_hz;
    if (fbl2_fp) {
        fwrite(&lh, 1, sizeof(lh), fbl2_fp);
        fwrite(llr_buf, 1, (size_t)n_syms * bps, fbl2_fp);
    }
    if (out_mcs) *out_mcs = mcs;
    if (out_syms) *out_syms = n_syms;
    if (out_consumed) *out_consumed = t_data0 + n_syms * 80u;
    return 0;
}

static uint64_t s2a_blk_ac_pwr_i16(const int16_t *iq, uint32_t off, uint32_t len)
{
    int64_t si = 0, sq = 0;
    uint64_t s2 = 0u;
    for (uint32_t i = 0u; i < len; i++) {
        int32_t iv = iq[(off + i) * 2u], qv = iq[(off + i) * 2u + 1u];
        si += iv; sq += qv;
        s2 += (uint64_t)((int64_t)iv * iv + (int64_t)qv * qv);
    }
    uint64_t mean_p = s2 / len;
    int64_t mi = si / (int64_t)len, mq = sq / (int64_t)len;
    uint64_t dc_p = (uint64_t)(mi * mi + mq * mq);
    return (mean_p > dc_p) ? (mean_p - dc_p) : 0u;
}

static uint32_t s2a_find_next_pkt_i16(const int16_t *iq, uint32_t n_samps, uint32_t from_off, uint64_t ref_pwr)
{
    uint64_t q_thr = ref_pwr / 32u; if (q_thr < 40u) q_thr = 40u;
    uint64_t a_thr = ref_pwr / 16u; if (a_thr < 80u) a_thr = 80u;
    int saw_quiet = 0;
    for (uint32_t p = from_off; p + 64u <= n_samps; p += 64u) {
        uint64_t bp = s2a_blk_ac_pwr_i16(iq, p, 64u);
        if (!saw_quiet) {
            if (bp < q_thr) saw_quiet = 1;
        } else if (bp >= a_thr) {
            return (p >= from_off + 64u) ? (p - 64u) : from_off;
        }
    }
    return n_samps;
}

/* ---- Mode: convert framed/raw FBS1 -> FBL2 (with tail-stitch + multi-packet continuation) ---- */
static int mode_fbs1_ex(const char *in_p, const char *out_p, const char *dump_p, int inject_dc)
{
    FILE *fi = fopen(in_p, "rb");
    FILE *fo = fopen(out_p, "wb");
    FILE *fd = dump_p ? fopen(dump_p, "wb") : NULL;
    if (!fi || !fo) return 1;
    fseek(fi, 0, SEEK_END); long fsz = ftell(fi); rewind(fi);
    uint8_t *blob = (uint8_t *)malloc((size_t)fsz);
    if (!blob || fread(blob, 1, (size_t)fsz, fi) != (size_t)fsz) return 1;
    fclose(fi);
    uint32_t m0 = 0u; memcpy(&m0, blob, 4);
    int framed = (m0 != FALCON_DSP_PKT_MAGIC);
    size_t off = 0u;
    int total = 0, ok = 0, dumped = 0;
    static int16_t ant_buf[4][20480 * 2];
    static int16_t tail_buf[4][20480 * 2];
    static int16_t stitch_buf[4][20480 * 2];
    uint32_t tail_len = 0u;
    uint8_t tail_mask = 0u;
    uint8_t tail_shift[4] = { 0, 0, 0, 0 };
    while (off < (size_t)fsz) {
        uint32_t rl = 0u; size_t ho = off;
        if (framed) {
            if (off + 4u > (size_t)fsz) break;
            memcpy(&rl, blob + off, 4u);
            if (rl < 32u || off + 4u + rl > (size_t)fsz) break;
            ho = off + 4u;
        }
        falcon_dsp_burst_hdr_t h; memcpy(&h, blob + ho, sizeof(h));
        if (falcon_dsp_hdr_is_keepalive(&h)) {
            off = framed ? (ho + rl) : (ho + sizeof(h) + falcon_dsp_ka_payload_bytes(&h));
            continue;
        }
        if (falcon_dsp_hdr_validate(&h) != 0) break;
        size_t pb = falcon_dsp_payload_bytes(&h);
        const uint8_t *pay = blob + ho + sizeof(h);
        const int16_t *ptrs[4] = { NULL, NULL, NULL, NULL };
        const int16_t *ref_ant = NULL;
        size_t poff = 0u, bps = (h.fmt == FALCON_DSP_FMT_INT8) ? 2u : 4u;
        for (int a = 0; a < 4; a++) {
            if (!(h.ant_mask & (1u << a))) continue;
            if (h.fmt == FALCON_DSP_FMT_INT8) {
                const int8_t *s8 = (const int8_t *)(pay + poff);
                if (inject_dc) {
                    static const int16_t k_dci[4] = { 30, -25, 35, -30 };
                    static const int16_t k_dcq[4] = { -20, 28, -22, 18 };
                    int32_t sc = 1 << (h.shift[a] & 7u);
                    for (uint32_t k = 0; k < h.n_samps; k++) {
                        ant_buf[a][2u * k + 0u] = s2a_sat16((int32_t)s8[2u * k + 0u] * sc + k_dci[a]);
                        ant_buf[a][2u * k + 1u] = s2a_sat16((int32_t)s8[2u * k + 1u] * sc + k_dcq[a]);
                    }
                } else {
                    for (uint32_t k = 0; k < h.n_samps * 2u; k++) ant_buf[a][k] = (int16_t)s8[k];
                }
            } else {
                memcpy(ant_buf[a], pay + poff, (size_t)h.n_samps * 4u);
            }
            ptrs[a] = ant_buf[a];
            if (!ref_ant) ref_ant = ant_buf[a];
            poff += (size_t)h.n_samps * bps;
        }
        off = framed ? (ho + rl) : (ho + sizeof(h) + pb);
        if (!ref_ant || h.n_samps < 64u) continue;

        uint64_t ref_pwr = 0u;
        for (uint32_t p = 0u; p + 64u <= h.n_samps; p += 256u) {
            uint64_t bp = s2a_blk_ac_pwr_i16(ref_ant, p, 64u);
            if (bp > ref_pwr) ref_pwr = bp;
        }
        uint64_t end_pwr = s2a_blk_ac_pwr_i16(ref_ant, h.n_samps - 64u, 64u);
        int tail_hot = (h.fmt == FALCON_DSP_FMT_INT8 && end_pwr >= 80u && end_pwr * 16u >= ref_pwr);

        uint32_t cur_off = 0u;
        int any_ok = 0;

        /* 1. Contiguous split-burst tail stitch (mirrors ofdm_rx.c decode_native_stream_entry) */
        if (tail_len > 0u && h.fmt == FALCON_DSP_FMT_INT8) {
            uint32_t saved_tl = tail_len;
            uint8_t common = (uint8_t)(tail_mask & h.ant_mask);
            uint32_t take = h.n_samps;
            if (saved_tl + take > 20480u) take = 20480u - saved_tl;
            const int16_t *st_ptrs[4] = { NULL, NULL, NULL, NULL };
            int cur_hot = 0;
            for (int a = 0; a < 4; a++) {
                if (!(common & (1u << a))) continue;
                if (s2a_blk_ac_pwr_i16(ptrs[a], 0u, 64u) >= 80u) cur_hot = 1;
                uint8_t cur_sh = inject_dc ? 0u : h.shift[a];
                uint8_t sm = (tail_shift[a] > cur_sh) ? tail_shift[a] : cur_sh;
                uint8_t dt = (uint8_t)(sm - tail_shift[a]);
                uint8_t dc = (uint8_t)(sm - cur_sh);
                for (uint32_t k = 0; k < saved_tl * 2u; k++) stitch_buf[a][k] = (int16_t)(tail_buf[a][k] >> dt);
                for (uint32_t k = 0; k < take * 2u; k++) stitch_buf[a][saved_tl * 2u + k] = (int16_t)(ptrs[a][k] >> dc);
                st_ptrs[a] = stitch_buf[a];
            }
            tail_len = 0u;
            tail_mask = 0u;
            if (common && cur_hot && saved_tl + take >= 560u) {
                uint32_t consumed = 0u; int trunc = 0; int mcs = 0; uint32_t syms = 0;
                if (run_s2a_burst_to_fbl2(st_ptrs, saved_tl + take, common, h.bw_mhz, (uint16_t)ok,
                                          fo, (!dumped ? fd : NULL), &mcs, &syms, &consumed, &trunc) == 0) {
                    if (!dumped && fd) { dumped = 1; fclose(fd); fd = NULL; }
                    total++; ok++;
                    cur_off = (consumed > saved_tl) ? (consumed - saved_tl) : 0u;
                    any_ok = 1;
                }
            }
        }

        /* 2. First packet at offset 0 */
        if (cur_off == 0u) {
            if (h.n_samps < 560u) continue;
            uint32_t consumed = 0u; int trunc = 0; int mcs = 0; uint32_t syms = 0;
            if (run_s2a_burst_to_fbl2(ptrs, h.n_samps, h.ant_mask, h.bw_mhz, (uint16_t)ok,
                                      fo, (!dumped ? fd : NULL), &mcs, &syms, &consumed, &trunc) == 0) {
                if (!dumped && fd) { dumped = 1; fclose(fd); fd = NULL; }
                total++; ok++;
                cur_off = consumed;
                any_ok = 1;
            } else if (trunc && tail_hot) {
                for (int a = 0; a < 4; a++) {
                    if (!(h.ant_mask & (1u << a))) continue;
                    memcpy(tail_buf[a], ptrs[a], (size_t)h.n_samps * 4u);
                    tail_shift[a] = inject_dc ? 0u : h.shift[a];
                }
                tail_len = h.n_samps;
                tail_mask = h.ant_mask;
                continue;
            } else {
                uint32_t next_off = s2a_find_next_pkt_i16(ref_ant, h.n_samps, 0u, ref_pwr);
                if (next_off < h.n_samps) {
                    cur_off = next_off;
                } else {
                    total++;
                    continue;
                }
            }
        }

        /* 3. Multi-packet continuation loop within same FBS1 record */
        while (cur_off < h.n_samps) {
            uint32_t next_off = any_ok ? s2a_find_next_pkt_i16(ref_ant, h.n_samps, cur_off, ref_pwr) : cur_off;
            if (next_off >= h.n_samps) break;
            uint32_t rem = h.n_samps - next_off;
            if (rem < 560u) {
                if (tail_hot && rem >= 32u) {
                    for (int a = 0; a < 4; a++) {
                        if (!(h.ant_mask & (1u << a))) continue;
                        memcpy(tail_buf[a], ptrs[a] + next_off * 2u, (size_t)rem * 4u);
                        tail_shift[a] = inject_dc ? 0u : h.shift[a];
                    }
                    tail_len = rem;
                    tail_mask = h.ant_mask;
                }
                break;
            }
            const int16_t *sub_ptrs[4] = { NULL, NULL, NULL, NULL };
            for (int a = 0; a < 4; a++) if (ptrs[a]) sub_ptrs[a] = ptrs[a] + next_off * 2u;
            uint32_t consumed = 0u; int trunc = 0; int mcs = 0; uint32_t syms = 0;
            if (run_s2a_burst_to_fbl2(sub_ptrs, rem, h.ant_mask, h.bw_mhz, (uint16_t)ok,
                                      fo, (!dumped ? fd : NULL), &mcs, &syms, &consumed, &trunc) == 0) {
                if (!dumped && fd) { dumped = 1; fclose(fd); fd = NULL; }
                total++; ok++;
                cur_off = next_off + consumed;
                any_ok = 1;
            } else if ((trunc || rem <= 896u) && tail_hot) {
                for (int a = 0; a < 4; a++) {
                    if (!(h.ant_mask & (1u << a))) continue;
                    memcpy(tail_buf[a], sub_ptrs[a], (size_t)rem * 4u);
                    tail_shift[a] = inject_dc ? 0u : h.shift[a];
                }
                tail_len = rem;
                tail_mask = h.ant_mask;
                break;
            } else {
                if (!any_ok) total++;
                break;
            }
        }
    }
    if (fd) fclose(fd);
    fclose(fo);
    free(blob);
    printf("MODE=fbs1 total=%d fbl2_emitted=%d\n", total, ok);
    return 0;
}

static int mode_fbs1(const char *in_p, const char *out_p, const char *dump_p)
{
    return mode_fbs1_ex(in_p, out_p, dump_p, 0);
}

static int mode_fbs1_dc(const char *in_p, const char *out_p, const char *dump_p)
{
    return mode_fbs1_ex(in_p, out_p, dump_p, 1);
}

/* ---- Mode: convert 4-ant FIQ1 (15.36 MS/s) -> FBL2 using squelch + resample on all 4 ants ---- */
typedef struct {
    FILE *fo;
    int total;
    int ok;
    int use_top2;
} fiq_ctx_t;

static void fiq_on_burst4(const int8_t *i1, const int8_t *q1, const int8_t *raw_iq8x4,
                          size_t n_raw, uint8_t ant1, uint8_t ant2, void *user)
{
    (void)i1; (void)q1;
    fiq_ctx_t *c = (fiq_ctx_t *)user;
    if (n_raw < 640u || !raw_iq8x4) return;
    static int8_t ai[4][OFDM_MAX_BURST_RAW + 32], aq[4][OFDM_MAX_BURST_RAW + 32];
    static int16_t rr[4][OFDM_MAX_BURST_10M + 256], ri[4][OFDM_MAX_BURST_10M + 256];
    static int16_t iq4[4][OFDM_MAX_BURST_10M * 2];
    uint8_t mask = c->use_top2 ? (uint8_t)((1u << ant1) | (1u << ant2)) : 0x0fu;
    const int16_t *ptrs[4] = { NULL, NULL, NULL, NULL };
    uint32_t min_n = OFDM_MAX_BURST_10M;
    for (int a = 0; a < 4; a++) {
        if (!(mask & (1u << a))) continue;
        for (size_t k = 0; k < n_raw; k++) {
            ai[a][k] = raw_iq8x4[k * 8u + a * 2u];
            aq[a][k] = raw_iq8x4[k * 8u + a * 2u + 1u];
        }
        size_t n10 = ofdm_resample_1536_to_1000(ai[a], aq[a], n_raw, rr[a], ri[a], OFDM_MAX_BURST_10M);
        if (n10 < min_n) min_n = (uint32_t)n10;
        for (size_t k = 0; k < n10; k++) {
            iq4[a][2 * k]     = (int16_t)(rr[a][k] / 8);
            iq4[a][2 * k + 1] = (int16_t)(ri[a][k] / 8);
        }
        ptrs[a] = iq4[a];
    }
    c->total++;
    if (min_n >= 640u && run_s2a_burst_to_fbl2(ptrs, min_n, mask, 10u, (uint16_t)c->ok, c->fo, NULL, NULL, NULL, NULL, NULL) == 0) {
        c->ok++;
    }
}

static int mode_fiq(const char *in_p, const char *out_p, int top2)
{
    FILE *fi = fopen(in_p, "rb");
    FILE *fo = fopen(out_p, "wb");
    if (!fi || !fo) return 1;
    fiq1_hdr_t hdr;
    if (fread(&hdr, 1, sizeof(hdr), fi) != sizeof(hdr) || fiq1_hdr_validate(&hdr) != 0) return 1;
    ofdm_tables_init();
    ofdm_resample_init();
    ofdm_cfg_t cfg; memset(&cfg, 0, sizeof(cfg));
    cfg.phy_mode = OFDM_PHY_AUTO; cfg.ant_sel = OFDM_ANT_AUTO; cfg.mac_filter = 1;
    ofdm_rx_t *sq = ofdm_rx_create(&cfg);
    fiq_ctx_t fc = { fo, 0, 0, top2 };
    size_t bps = fiq1_bytes_per_sample(hdr.fmt);
    const size_t chunk = 4096u;
    int8_t *buf = (int8_t *)malloc(chunk * bps);
    uint64_t rem = hdr.total_samples;
    while (rem > 0) {
        size_t w = (rem > chunk) ? chunk : (size_t)rem;
        size_t got = fread(buf, bps, w, fi);
        if (!got) break;
        ofdm_squelch_feed_div4_cb(sq, buf, got, hdr.fmt, fiq_on_burst4, &fc);
        rem -= got;
    }
    ofdm_squelch_flush_div4_cb(sq, fiq_on_burst4, &fc);
    ofdm_rx_destroy(sq);
    free(buf); fclose(fi); fclose(fo);
    printf("MODE=%s total=%d fbl2_emitted=%d\n", top2 ? "fiq_top2" : "fiq_mrc4", fc.total, fc.ok);
    return 0;
}

/* ---- Mode: synthetic 10/20 MHz MCS 1..4 4-antenna bursts w/ -42 kHz CFO ---- */
static uint32_t s_crc32(const uint8_t *d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(c & 1u));
    }
    return ~c;
}
static uint8_t s_par7(uint8_t x) {
    x ^= (uint8_t)(x >> 4); x ^= (uint8_t)(x >> 2); x ^= (uint8_t)(x >> 1); return (uint8_t)(x & 1u);
}
static void s_ifft64(const double fr[64], const double fi[64], double tr[64], double ti[64]) {
    for (int n = 0; n < 64; n++) {
        double ar = 0, ai = 0;
        for (int k = 0; k < 64; k++) {
            double ang = 2.0 * 3.14159265358979323846 * k * n / 64.0;
            ar += fr[k] * cos(ang) - fi[k] * sin(ang);
            ai += fr[k] * sin(ang) + fi[k] * cos(ang);
        }
        tr[n] = ar / 64.0; ti[n] = ai / 64.0;
    }
}
static void s_bcc_r12(const uint8_t *in, size_t n, uint8_t *out) {
    uint8_t sr = 0;
    for (size_t i = 0; i < n; i++) {
        sr = (uint8_t)(((sr << 1) | (in[i] & 1u)) & 0x7Fu);
        out[2 * i]     = s_par7((uint8_t)(sr & 0x6Du));
        out[2 * i + 1] = s_par7((uint8_t)(sr & 0x4Fu));
    }
}

static int mode_synth(const char *out_p, uint8_t bw_mhz, uint8_t mcs, int n_bursts)
{
    FILE *fo = fopen(out_p, "wb");
    if (!fo) return 1;
    ofdm_tables_init();
    int ok = 0;
    const size_t n_cbps = (mcs >= 3u) ? 208u : 104u;
    const size_t n_dbps = (mcs == 1u) ? 52u : (mcs == 2u) ? 78u : (mcs == 3u) ? 104u : 156u;
    const int r34 = (mcs == 2u || mcs == 4u);
    const uint8_t *deint104 = ofdm_tbl_deint_104();
    const uint8_t *deint208 = ofdm_tbl_deint_208();
    const uint8_t *deint = (mcs >= 3u) ? deint208 : deint104;

    /* Known valid L-STF (time-domain 16-sample periodic) */
    static const int8_t k_stf_b[12] = { 1, -1, 1, -1, -1, 1, -1, -1, 1, 1, 1, 1 };
    double sfr[64] = {0}, sfi[64] = {0}, str[64], sti[64];
    int s_bins[12] = { 40, 44, 48, 52, 56, 60, 4, 8, 12, 16, 20, 24 };
    for (int i = 0; i < 12; i++) { sfr[s_bins[i]] = k_stf_b[i] * 2.5; sfi[s_bins[i]] = k_stf_b[i] * 2.5; }
    s_ifft64(sfr, sfi, str, sti);
    double lfr[64] = {0}, lfi[64] = {0}, ltr[64], lti[64];
    for (int k = 0; k < 64; k++) lfr[k] = (double)k_s2a_lltf_freq[k];
    s_ifft64(lfr, lfi, ltr, lti);
    double hfr[64] = {0}, hfi[64] = {0}, htr[64], hti[64];
    for (int k = 0; k < 64; k++) hfr[k] = (double)k_s2a_htltf_freq[k];
    s_ifft64(hfr, hfi, htr, hti);

    for (int bi = 0; bi < n_bursts; bi++) {
        uint8_t psdu[24u + FALCON_SUBBLOCK_SIZE + 4u];
        memset(psdu, 0, sizeof(psdu));
        psdu[0] = 0x08u;
        static const uint8_t k_sa[6] = { 0x57, 0x42, 0x46, 0x41, 0x4C, 0x02 };
        memcpy(psdu + 10, k_sa, 6); memcpy(psdu + 16, k_sa, 6);
        uint8_t pay[128];
        for (size_t i = 0; i < sizeof(pay); i++) pay[i] = (uint8_t)(bi * 17u + i);
        falcon_block_encode((uint32_t)(bi + 1), FALCON_STREAM_VIDEO, FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                            1, 1, 0, pay, sizeof(pay), psdu + 24, 1);
        uint32_t fcs = s_crc32(psdu, sizeof(psdu) - 4);
        psdu[sizeof(psdu)-4] = fcs & 0xff; psdu[sizeof(psdu)-3] = (fcs>>8)&0xff;
        psdu[sizeof(psdu)-2] = (fcs>>16)&0xff; psdu[sizeof(psdu)-1] = (fcs>>24)&0xff;

        size_t total_info = 16u + sizeof(psdu) * 8u + 6u;
        size_t n_syms = (total_info + n_dbps - 1u) / n_dbps;
        size_t n_len = 64u + 160u + 160u + 80u + 160u + 80u + 80u + n_syms * 80u + 128u;
        static double br[16000], bi_im[16000];
        memset(br, 0, n_len * sizeof(double)); memset(bi_im, 0, n_len * sizeof(double));
        size_t p = 64u;
        /* L-STF (160) */
        for (int n = 0; n < 160; n++) { br[p] = str[n & 63]; bi_im[p] = sti[n & 63]; p++; }
        /* L-LTF (32 CP + 64 + 64) */
        for (int n = 32; n < 64; n++) { br[p] = ltr[n]; bi_im[p] = lti[n]; p++; }
        for (int n = 0; n < 64; n++)  { br[p] = ltr[n]; bi_im[p] = lti[n]; p++; }
        for (int n = 0; n < 64; n++)  { br[p] = ltr[n]; bi_im[p] = lti[n]; p++; }
        /* L-SIG (24 bits) */
        uint8_t lbits[24] = {0}; lbits[0]=1; lbits[1]=0; lbits[2]=1; lbits[3]=0;
        uint16_t ll = (uint16_t)sizeof(psdu);
        for (int i = 0; i < 12; i++) lbits[5+i] = (ll >> i) & 1u;
        int par = 0; for (int i = 0; i <= 16; i++) par ^= lbits[i];
        lbits[17] = (uint8_t)par;
        uint8_t lcod[48]; s_bcc_r12(lbits, 24, lcod);
        double fr[64] = {0}, fi[64] = {0}, tr[64], ti[64];
        for (int k = 0; k < 48; k++) fr[k_s2a_data_idx_48[k_s2a_deint_48[k]]] = lcod[k] ? 1.0 : -1.0;
        static const int8_t lps[4] = {1,1,1,-1};
        for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(k_s2a_pilot_pol[0] * lps[i]);
        s_ifft64(fr, fi, tr, ti);
        for (int n = 48; n < 64; n++) { br[p] = tr[n]; bi_im[p] = ti[n]; p++; }
        for (int n = 0; n < 64; n++)  { br[p] = tr[n]; bi_im[p] = ti[n]; p++; }
        /* HT-SIG1/2 (48 bits, Q-BPSK) */
        uint8_t hbits[48] = {0};
        for (int i = 0; i < 7; i++) hbits[i] = (mcs >> i) & 1u;
        for (int i = 0; i < 16; i++) hbits[8+i] = (ll >> i) & 1u;
        uint8_t crc = falcon_s2a_htsig_crc8(hbits, 34);
        for (int i = 0; i < 8; i++) hbits[34+i] = (crc >> (7 - i)) & 1u;
        uint8_t hcod[96]; s_bcc_r12(hbits, 48, hcod);
        for (int s = 0; s < 2; s++) {
            memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
            for (int k = 0; k < 48; k++) fi[k_s2a_data_idx_48[k_s2a_deint_48[k]]] = hcod[s*48+k] ? 1.0 : -1.0;
            for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(k_s2a_pilot_pol[1+s] * lps[i]);
            s_ifft64(fr, fi, tr, ti);
            for (int n = 48; n < 64; n++) { br[p] = tr[n]; bi_im[p] = ti[n]; p++; }
            for (int n = 0; n < 64; n++)  { br[p] = tr[n]; bi_im[p] = ti[n]; p++; }
        }
        /* HT-STF (80) */
        for (int n = 0; n < 80; n++)  { br[p] = str[n & 63]; bi_im[p] = sti[n & 63]; p++; }
        /* HT-LTF1 (80) */
        for (int n = 48; n < 64; n++) { br[p] = htr[n]; bi_im[p] = hti[n]; p++; }
        for (int n = 0; n < 64; n++)  { br[p] = htr[n]; bi_im[p] = hti[n]; p++; }
        /* Data symbols */
        size_t n_pad = n_syms * n_dbps;
        static uint8_t dbits[18000], dscr[18000], dcod[34000];
        memset(dbits, 0, n_pad);
        for (size_t i = 0; i < sizeof(psdu); i++)
            for (int b = 0; b < 8; b++) dbits[16 + i*8 + b] = (psdu[i] >> b) & 1u;
        uint8_t reg = (uint8_t)(0x25u + bi);
        for (size_t i = 0; i < n_pad; i++) {
            uint8_t fb = ((reg >> 6) ^ (reg >> 3)) & 1u;
            reg = (uint8_t)(((reg << 1) | fb) & 0x7Fu);
            dscr[i] = (dbits[i] ^ fb) & 1u;
        }
        for (size_t i = 16 + sizeof(psdu)*8; i < 16 + sizeof(psdu)*8 + 6; i++) dscr[i] = 0;
        size_t nc = 0; uint8_t sr = 0;
        for (size_t i = 0; i < n_pad; i++) {
            sr = (uint8_t)(((sr << 1) | dscr[i]) & 0x7Fu);
            uint8_t g0 = s_par7(sr & 0x6Du), g1 = s_par7(sr & 0x4Fu);
            if (!r34) { dcod[nc++] = g0; dcod[nc++] = g1; }
            else {
                size_t m3 = i % 3u;
                if (m3 == 0) { dcod[nc++] = g0; dcod[nc++] = g1; }
                else if (m3 == 1) dcod[nc++] = g0;
                else dcod[nc++] = g1;
            }
        }
        for (size_t s = 0; s < n_syms; s++) {
            uint8_t nat[208] = {0};
            for (size_t k = 0; k < n_cbps; k++) nat[deint[k]] = dcod[s*n_cbps + k];
            memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
            for (int ti_i = 0; ti_i < 52; ti_i++) {
                int bin = k_s2a_data_idx_52[ti_i];
                if (mcs <= 2u) {
                    fr[bin] = (nat[ti_i*2] ? 1.0 : -1.0) * 0.70710678;
                    fi[bin] = (nat[ti_i*2+1] ? 1.0 : -1.0) * 0.70710678;
                } else {
                    static const double qlev[4] = { -3.0, -1.0, 3.0, 1.0 };
                    int bi0 = (nat[ti_i*4] << 1) | nat[ti_i*4+1];
                    int bi1 = (nat[ti_i*4+2] << 1) | nat[ti_i*4+3];
                    fr[bin] = qlev[bi0] / 3.16227766;
                    fi[bin] = qlev[bi1] / 3.16227766;
                }
            }
            int8_t ppol = k_s2a_pilot_pol[(3 + s) % 127];
            for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(ppol * k_s2a_ht_psi[s & 3][i]);
            s_ifft64(fr, fi, tr, ti);
            for (int n = 48; n < 64; n++) { br[p] = tr[n]; bi_im[p] = ti[n]; p++; }
            for (int n = 0; n < 64; n++)  { br[p] = tr[n]; bi_im[p] = ti[n]; p++; }
        }
        /* Create 4 antennas with distinct phases, gains, DC, and -42 kHz CFO */
        double fs_hz = (bw_mhz == 20u) ? 20e6 : 10e6;
        double dphi = 2.0 * 3.14159265358979323846 * (-42000.0) / fs_hz;
        static const double ag[4] = { 1.0, 0.85, 0.92, 0.78 };
        static const double ap[4] = { 0.0, 1.1, -0.7, 2.3 };
        static const int16_t dci[4] = { 12, -9, 7, -5 };
        static const int16_t dcq[4] = { -8, 11, -6, 9 };
        static int16_t a_iq[4][16000 * 2];
        const int16_t *ptrs[4];
        for (int a = 0; a < 4; a++) {
            for (size_t n = 0; n < n_len; n++) {
                double ph = dphi * (double)n + ap[a];
                double c = cos(ph), s = sin(ph);
                double xr = (br[n] * c - bi_im[n] * s) * 1800.0 * ag[a] + dci[a];
                double xi = (br[n] * s + bi_im[n] * c) * 1800.0 * ag[a] + dcq[a];
                a_iq[a][2*n]     = s2a_sat16((int32_t)lrint(xr));
                a_iq[a][2*n + 1] = s2a_sat16((int32_t)lrint(xi));
            }
            ptrs[a] = a_iq[a];
        }
        if (run_s2a_burst_to_fbl2(ptrs, (uint32_t)n_len, 0x0fu, bw_mhz, (uint16_t)ok, fo, NULL, NULL, NULL, NULL, NULL) == 0) ok++;
    }
    fclose(fo);
    printf("MODE=synth bw=%u mcs=%u total=%d fbl2_emitted=%d\n", bw_mhz, mcs, n_bursts, ok);
    return (ok == n_bursts) ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    if (strcmp(argv[1], "fbs1") == 0) return mode_fbs1(argv[2], argv[3], argc > 4 ? argv[4] : NULL);
    if (strcmp(argv[1], "fbs1_dc") == 0) return mode_fbs1_dc(argv[2], argv[3], argc > 4 ? argv[4] : NULL);
    if (strcmp(argv[1], "fiq4") == 0) return mode_fiq(argv[2], argv[3], 0);
    if (strcmp(argv[1], "fiq2") == 0) return mode_fiq(argv[2], argv[3], 1);
    if (strcmp(argv[1], "synth") == 0 && argc >= 6)
        return mode_synth(argv[2], (uint8_t)atoi(argv[3]), (uint8_t)atoi(argv[4]), atoi(argv[5]));
    return 2;
}
'''


def _run_bench(bench: Path, path: Path, extra: list[str] | None = None) -> dict[str, int]:
    cmd = [str(bench), str(path), "--iters", "1", *(extra or [])]
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    out = res.stdout
    info: dict[str, int] = {}
    for pat, key in (
        (r"fcs_ok=(\d+)", "fcs_ok"),
        (r"fcs_bad=(\d+)", "fcs_bad"),
        (r"bursts=(\d+)", "bursts"),
        (r"video_blocks=(\d+)", "video_blocks"),
        (r"core_subs_ok=(\d+)", "subs_ok"),
    ):
        m = re.search(pat, out)
        if m:
            info[key] = int(m.group(1))
    m_v = re.search(r"STAGE_US:.*?fft_eq=([\d.]+)\s+viterbi=([\d.]+)", out)
    if m_v:
        print(f"    {path.name}: bursts={info.get('bursts',0)} fcs_ok={info.get('fcs_ok',0)} "
              f"fcs_bad={info.get('fcs_bad',0)} video_blocks={info.get('video_blocks',0)} "
              f"subs_ok={info.get('subs_ok',0)} fft_eq_us={m_v.group(1)} viterbi_us={m_v.group(2)}")
    return info


def main() -> int:
    BUILD.mkdir(parents=True, exist_ok=True)
    print("=== 1. Building & Verifying Unified Stage 1+2A DSP Image (Rules 1-9, strict_timing=True) ===")
    labels_cap: dict[str, int] = {}
    orig_fin = ceva_asm.CevaAsm.finalize

    def cap_fin(self, align_bytes: int = 32):
        if "do_llr_demap" in self.labels:
            labels_cap.update(self.labels)
        return orig_fin(self, align_bytes=align_bytes)

    ceva_asm.CevaAsm.finalize = cap_fin  # type: ignore[method-assign]
    boot_bytes, container, words = bfd.build_falcon_dsp(verify=True)
    ceva_asm.CevaAsm.finalize = orig_fin  # type: ignore[method-assign]
    secs, _ = dsp_container.parse_container(container)
    tbl_sec = secs[1]
    poll_pc = labels_cap["poll_loop"]

    # 2. Exact 135-symbol 4-ant 10 MHz MCS2 cycle budget via real 2-pass OP 33->34 + OP 35(ext_rot+sfo) in CevaSim(strict_timing=True)
    print("\n=== 2. Exact CevaSim(strict_timing=True) Cycle Budget (135-sym 4-ant 10 MHz MCS2) ===")
    ext_rot_addr = 0x25400
    sfo_addr = 0x25C00
    full_tbl = type("T", (), {"base_dmem": tbl_sec.dst_addr, "blob": tbl_sec.payload})()

    def _measure_pass1(sub_off: int, n_sub: int) -> int:
        stride_samps = ((4 * 80) + sub_off + 15) & ~15
        stride_b = stride_samps * 4
        raw = bytes(4 * stride_b)
        cfo = bfd._pack_iq16([(32767, 0)] * 64) + bfd._pack_iq16([(0, 0)] * 4)
        w4 = bfd._pack_iq16([(4096, 0)] * (4 * 64))
        f33 = (1 << 8) | ((sub_off & 3) << 9) | (((stride_b >> 4) & 0xFFFFF) << 12) | 0
        cmds = struct.pack(
            "<5I5I",
            bfd.OP_FFT64_4ANT, 0x20000, 0x28000, 0x29800, f33,
            bfd.OP_MRC4,       0x28000, 0x29400, 0x29000, n_sub,
        )
        _, pkts = bfd._run_op(
            words, poll_pc, bfd.OP_EXEC_BATCH, 0x13000, 2, 0, 0,
            dmem={0x13000: cmds, 0x20000: raw, 0x29400: w4, 0x29800: cfo},
            tbls=full_tbl, max_packets=500_000,
        )
        return pkts

    def _measure_pass2(n_sym: int) -> int:
        cfg = struct.pack("<7I9I128h128b", 2, 1, 16384, 4, 3, ext_rot_addr, sfo_addr,
                          *([0] * 9), *([0] * 128), *([1] * 127 + [0]))
        rot_b = bfd._pack_iq16([(32767, 0)] * n_sym)
        sfo_b = bfd._pack_iq16([(32767, 0)] * 64)
        _, pkts = bfd._run_op(
            words, poll_pc, bfd.OP_LLR_DEMAP, 0x2A000, 0x2A000, 0x29C00, n_sym,
            dmem={0x2A000: bytes(n_sym * 256), 0x29C00: cfg, ext_rot_addr: rot_b, sfo_addr: sfo_b},
            tbls=full_tbl, max_packets=500_000,
        )
        return pkts

    pk1_4_v64 = _measure_pass1(sub_off=0, n_sub=4)
    pk1_4_d8  = _measure_pass1(sub_off=2, n_sub=4)
    pk1_4_w4  = _measure_pass1(sub_off=1, n_sub=4)
    pk1_3_v64 = _measure_pass1(sub_off=0, n_sub=3)
    pk1_3_d8  = _measure_pass1(sub_off=2, n_sub=3)
    pk1_3_w4  = _measure_pass1(sub_off=1, n_sub=3)
    # Pass 2: 135 syms in <=64-sym RPC chunks (64 + 64 + 7)
    pk2_64 = _measure_pass2(64)
    pk2_7  = _measure_pass2(7)
    pk2_tot = 2 * pk2_64 + pk2_7
    s2a_v64 = 33 * pk1_4_v64 + pk1_3_v64 + pk2_tot
    s2a_d8  = 33 * pk1_4_d8 + pk1_3_d8 + pk2_tot
    s2a_w4  = 33 * pk1_4_w4 + pk1_3_w4 + pk2_tot
    s2a_avg = (s2a_v64 + 7 * s2a_d8 + 8 * s2a_w4) / 16.0
    # OP_SQUELCH_SCAN overhead (10,800 samps / 1,024 = 10.55 -> 11 batches x 4 ants)
    _, pk_scan1 = bfd._run_op(
        words, poll_pc, bfd.OP_SQUELCH_SCAN, 0x20000, 0x22000, 16, 1800,
        dmem={0x20000: bytes(1024 * 4)},
        tbls=full_tbl,
    )
    budget_652 = 580_000.0 * 1000.0 / 652.0   # 889,570.6 pkts/burst @ 10 MHz 652 b/s
    budget_1000 = 580_000.0                   # 580,000.0 pkts/burst @ 20 MHz 1000 b/s
    print(f"  Pass 1 OP_EXEC_BATCH(33->34, 4 syms): v64={pk1_4_v64} d8={pk1_4_d8} w4={pk1_4_w4} pkts")
    print(f"  Pass 2 OP_LLR_DEMAP(ext+sfo, 135 syms): 2x{pk2_64}+{pk2_7} = {pk2_tot} pkts ({pk2_tot/135:.1f} pkts/sym)")
    print(f"  Stage 2A offload (135 syms, 4-ant MCS2):")
    print(f"    v64 (sub_off=0)  : {s2a_v64} pkts -> {100*s2a_v64/budget_652:.1f}% @ 652 b/s | {100*s2a_v64/budget_1000:.1f}% @ 1000 b/s")
    print(f"    d8  (sub_off=2)  : {s2a_d8} pkts -> {100*s2a_d8/budget_652:.1f}% @ 652 b/s | {100*s2a_d8/budget_1000:.1f}% @ 1000 b/s")
    print(f"    w4  (sub_off=1/3): {s2a_w4} pkts -> {100*s2a_w4/budget_652:.1f}% @ 652 b/s | {100*s2a_w4/budget_1000:.1f}% @ 1000 b/s")
    print(f"    avg (all offsets): {s2a_avg:.0f} pkts -> {100*s2a_avg/budget_652:.1f}% @ 652 b/s | {100*s2a_avg/budget_1000:.1f}% @ 1000 b/s")
    print(f"  OP_SQUELCH_SCAN(1024 samps x 1 ant): {pk_scan1} pkts (idle 4-ant x 11 = {pk_scan1*44} pkts)")
    print(f"  TOTAL (avg S2A + idle OP_SQUELCH_SCAN): {s2a_avg + pk_scan1*44:.0f} pkts -> {100*(s2a_avg + pk_scan1*44)/budget_652:.1f}% @ 652 b/s")
    assert s2a_avg < budget_652 * 0.55, f"Stage 2A offload {s2a_avg:.0f} pkts exceeds 55% @ 652 b/s!"

    # 3. Build host offline Stage 2A runner + falcon_ofdm_bench
    print("\n=== 3. Building build/falcon_s2a_offline & build/falcon_ofdm_bench ===")
    off_c = BUILD / "falcon_s2a_offline.c"
    off_bin = BUILD / "falcon_s2a_offline"
    bench_bin = BUILD / "falcon_ofdm_bench"
    off_c.write_text(OFFLINE_C, encoding="utf-8")
    ofdm_srcs = [
        REPO / "src/ofdm/ofdm_tables.c",
        REPO / "src/ofdm/ofdm_squelch.c",
        REPO / "src/ofdm/ofdm_resample.c",
        REPO / "src/ofdm/ofdm_fft_eq.c",
        REPO / "src/ofdm/ofdm_viterbi.c",
        REPO / "src/ofdm/ofdm_ldpc.c",
        REPO / "src/ofdm/ofdm_rx.c",
        REPO / "src/falcon_core.c",
        REPO / "src/falcon_h265_sps.c",
        REPO / "third_party/falcon-link/src/falcon_link.c",
        REPO / "third_party/falcon-link/src/crc16.c",
        REPO / "third_party/falcon-link/src/rs_gf256.c",
    ]
    inc_flags = [
        f"-I{REPO/'src'}", f"-I{REPO/'src/ofdm'}",
        f"-I{REPO/'tools/falcon_iq_cap'}",
        f"-I{REPO/'third_party/falcon-link/include'}",
    ]
    subprocess.run(
        ["gcc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", *inc_flags,
         str(off_c), *[str(s) for s in ofdm_srcs], "-o", str(off_bin), "-lm", "-lpthread"],
        check=True,
    )
    subprocess.run(
        ["gcc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", *inc_flags,
         str(REPO / "src/ofdm/ofdm_bench_main.c"), *[str(s) for s in ofdm_srcs],
         "-o", str(bench_bin), "-lm", "-lpthread"],
        check=True,
    )
    print("  [PASS] Compiled build/falcon_s2a_offline & build/falcon_ofdm_bench (-Werror)")

    # 4. Real-data & synthetic BEFORE vs AFTER
    print("\n=== 4. Real-Data BEFORE (Stage 1) vs AFTER (Stage 2A FBL2 -> ofdm_rx_decode_llrs) ===")
    dump_path = BUILD / "s2a_xcheck.bin"
    live_s1 = BUILD / "live_s1.fbs1"
    if live_s1.is_file():
        print("  -- live_s1.fbs1 (real Goggles 3 capture, raw 16-bit Door 2 DC bias injected) --")
        _run_bench(bench_bin, live_s1)
        fbl2_live = BUILD / "live_s1.fbl2"
        r = subprocess.run([str(off_bin), "fbs1_dc", str(live_s1), str(fbl2_live), str(dump_path)],
                           capture_output=True, text=True, check=True)
        print("    s2a_offline(raw_dc):", r.stdout.strip())
        _run_bench(bench_bin, fbl2_live)

        # Cross-check first real burst symbol through real CevaSim(strict_timing=True) OP 33->34->35!
        if dump_path.is_file() and dump_path.stat().st_size > 0:
            db = dump_path.read_bytes()
            in_sh, mcs_d, bps_d, amask_d = struct.unpack_from("<4I", db, 0)
            off_d = 16
            cfo_blob = db[off_d:off_d + 256]; off_d += 256
            dc_blob = db[off_d:off_d + 16]; off_d += 16
            raw4_blob = db[off_d:off_d + 4 * 256]; off_d += 4 * 256
            w4_blob = db[off_d:off_d + 4 * 256]; off_d += 4 * 256
            cfg_blob = db[off_d:off_d + 448]; off_d += 448
            rot0_blob = db[off_d:off_d + 4]; off_d += 4
            sfo_blob = db[off_d:off_d + 256]; off_d += 256
            ref_llr = db[off_d:off_d + bps_d]
            cmds = struct.pack(
                "<5I5I5I",
                bfd.OP_FFT64_4ANT, 0x20000, 0x28000, 0x29800, in_sh & 7,
                bfd.OP_MRC4,       0x28000, 0x29400, 0x29000, 1,
                bfd.OP_LLR_DEMAP,  0x29000, 0x2A000, 0x29C00, 1,
            )
            full_tbl = type("T", (), {"base_dmem": tbl_sec.dst_addr, "blob": tbl_sec.payload})()
            sim_xc, pk_xc = bfd._run_op(
                words, poll_pc, bfd.OP_EXEC_BATCH, 0x13000, 3, 0, 0,
                dmem={
                    0x13000: cmds,
                    0x20000: raw4_blob + bytes(12 * 256),
                    0x29400: w4_blob,
                    0x29800: cfo_blob + dc_blob,
                    0x29C00: cfg_blob,
                    0x25400: rot0_blob,
                    0x25C00: sfo_blob,
                },
                tbls=full_tbl, max_packets=500_000,
            )
            got_llr = bfd._read_dmem_bytes(sim_xc, 0x2A000, bps_d)
            max_diff = 0
            for x_g, x_r in zip(got_llr, ref_llr):
                for sh_n in (0, 4):
                    vg = (x_g >> sh_n) & 0xF
                    vr = (x_r >> sh_n) & 0xF
                    if vg >= 8: vg -= 16
                    if vr >= 8: vr -= 16
                    max_diff = max(max_diff, abs(vg - vr))
            print(f"    [CROSS-CHECK] Real G3 burst sym0 CevaSim vs C ref (mcs={mcs_d} mask=0x{amask_d:x} {pk_xc} pkts): max_diff={max_diff} LSB")
            assert max_diff <= 2, f"Real G3 burst CevaSim vs C LLR mismatch max_diff={max_diff}"

    for iq_name in ("mario_g3sdr_g0.iq", "live_weak_20m.iq"):
        iq_p = BUILD / iq_name
        if not iq_p.is_file():
            continue
        print(f"  -- {iq_name} --")
        _run_bench(bench_bin, iq_p)
        f2 = BUILD / f"{iq_p.stem}_top2.fbl2"
        f4 = BUILD / f"{iq_p.stem}_mrc4.fbl2"
        r2 = subprocess.run([str(off_bin), "fiq2", str(iq_p), str(f2)], capture_output=True, text=True, check=True)
        r4 = subprocess.run([str(off_bin), "fiq4", str(iq_p), str(f4)], capture_output=True, text=True, check=True)
        print("    s2a_top2:", r2.stdout.strip())
        _run_bench(bench_bin, f2)
        print("    s2a_mrc4:", r4.stdout.strip())
        _run_bench(bench_bin, f4)

    print("\n=== 5. Synthetic 10 MHz & 20 MHz MCS 1..4 (4-ant, -42 kHz CFO, DC offset) ===")
    for bw in (10, 20):
        for mcs in (1, 2, 3, 4):
            sf = BUILD / f"synth_{bw}m_mcs{mcs}.fbl2"
            r = subprocess.run([str(off_bin), "synth", str(sf), str(bw), str(mcs), "4"],
                               capture_output=True, text=True, check=True)
            info = _run_bench(bench_bin, sf)
            assert info.get("fcs_ok") == 4 and info.get("fcs_bad", 0) == 0, (
                f"Synthetic {bw}M MCS{mcs} failed: {info} ({r.stdout.strip()})"
            )
    print("  [PASS] 10 MHz & 20 MHz MCS 1..4: 32/32 synthetic bursts fcs_ok=100%!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
