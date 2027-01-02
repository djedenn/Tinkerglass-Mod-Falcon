/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * falcon_dsp_proto.h — Shared Stage 1 / Stage 2A CEVA-XC DSP & USB 3.0 burst protocol.
 *
 * Strictly receive-only. Shared across fw/ap_falcon.c, src/sparrow2_s2_loader.c,
 * src/transport_sparrow2_sdr.c, src/ofdm/ofdm_bench_main.c, and host unit tests.
 */
#ifndef FALCON_DSP_PROTO_H
#define FALCON_DSP_PROTO_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Burst packet magic: "FBS1" little-endian (Stage 1 raw IQ) and "FBL2" (Stage 2A soft LLR) */
#define FALCON_DSP_PKT_MAGIC         0x46425331u
#define FALCON_DSP_HDR_SIZE          32u
#define FALCON_DSP_PROF_SIZE         32u

#define FALCON_DSP_LLR_MAGIC         0x46424C32u /* "FBL2" little-endian */
#define FALCON_DSP_LLR_HDR_SIZE      32u
#define FALCON_DSP_LLR_FMT_PACK4     1u /* 2 signed 4-bit LLRs/byte (low nibble first, [-7..+7]) */
#define FALCON_DSP_LLR_FMT_INT8      2u /* 1 signed int8 LLR/byte ([-7..+7] or [-127..+127]) */

/* Payload sample / stream formats (passed as a3 in S2_USB_OP_FALCON_STREAM) */
#define FALCON_DSP_FMT_INT8          1u /* [I, Q] int8 interleaved (2 B/sample/ant) */
#define FALCON_DSP_FMT_INT16         2u /* [I, Q] int16 LE interleaved (4 B/sample/ant) */
#define FALCON_DSP_FMT_S2A_LLR4      3u /* Stage 2A "FBL2" packed 4-bit soft LLRs */
#define FALCON_DSP_FMT_S2A_LLR8      4u /* Stage 2A "FBL2" int8 soft LLRs */

/* Stage 2A "FBL2" header flags (uint16_t) */
#define FALCON_LLR_FLAG_DSP_ALIVE    (1u << 0)
#define FALCON_LLR_FLAG_LDPC         (1u << 1)
#define FALCON_LLR_FLAG_CBW40        (1u << 2)
#define FALCON_LLR_FLAG_MRC4         (1u << 3)
#define FALCON_LLR_FLAG_PA_COMP      (1u << 4)
#define FALCON_LLR_FLAG_CLIP         (1u << 5)
#define FALCON_LLR_FLAG_D2_OVR_SHIFT 8u
#define FALCON_LLR_FLAG_D2_OVR_MASK  0xff00u

/* Header flags */
#define FALCON_DSP_FLAG_RATE_15M36   (1u << 0) /* Diagnostic/fallback 15.36 MS/s rate */
#define FALCON_DSP_FLAG_STAGE2A_HOOK (1u << 1) /* Reserved for Stage 2A soft-LLR stream */
#define FALCON_DSP_FLAG_DIAG_RAW16   (1u << 2) /* Raw 12-bit Door 2 int16 diagnostic burst */
#define FALCON_DSP_FLAG_KEEPALIVE    (1u << 3) /* 32-byte telemetry/keepalive (n_samps=0) */
#define FALCON_DSP_FLAG_DSP_ALIVE    (1u << 4) /* CEVA-XC DSP magic == "S2RP" & healthy */
#define FALCON_DSP_FLAG_KA_PROF      (1u << 5) /* Keepalive carries 32-byte falcon_dsp_prof_t */
#define FALCON_DSP_FLAG_KA_BURST_PWR (1u << 6) /* Keepalive rxdfe_pwr carries peak burst power (sq_hits > 0) */
#define FALCON_DSP_FLAG_KA_S2A_PROF  (1u << 7) /* Keepalive appends 16-byte falcon_dsp_s2a_prof_t */
#define FALCON_DSP_FLAG_D2_OVR_SHIFT 16u       /* upper 16 bits of flags carry Door 2 overruns */
#define FALCON_DSP_FLAG_D2_OVR_MASK  0xffff0000u

/* USB 3.0 (1209:5332) Falcon-specific RX-only control opcodes */
#define S2_USB_OP_FALCON_STREAM      0x40u
#define S2_USB_OP_FALCON_STOP        0x41u
#define S2_USB_OP_FALCON_SET_RATE    0x42u
#define S2_USB_OP_FALCON_S2A_SMOKE   0x43u

/* CEVA-XC DSP RPC magic/status values (DMEM 0x00000100, AP bus 0x72000100) */
#define FALCON_DSP_MAGIC_READY       0x53325250u /* "S2RP" */
#define FALCON_DSP_STATUS_OK         0x53324f4bu /* "S2OK" */
#define FALCON_DSP_STATUS_UNIMPL     0xe0000001u

/* DSP RPC op table (Stage 1 active + Stage 2A reserved slots) */
#define FALCON_DSP_OP_FFT64          1u
#define FALCON_DSP_OP_NOOP           7u
#define FALCON_DSP_OP_POWER          10u
#define FALCON_DSP_OP_CMUL_CONJ      12u
#define FALCON_DSP_OP_DDMA_IN        13u
#define FALCON_DSP_OP_DDMA_OUT       14u
#define FALCON_DSP_OP_CP_PROD        16u
#define FALCON_DSP_OP_EXEC_BATCH     23u

/* Stage 1 Falcon front-end kernels */
#define FALCON_DSP_OP_DC_STATS       30u
#define FALCON_DSP_OP_PACK_I8        31u
#define FALCON_DSP_OP_SQUELCH_BLK    32u
#define FALCON_DSP_OP_SQUELCH_SCAN   36u /* 1024-sample batch stride-4 scanner (16 x 64 samps) */

/* Stage 2A reserved offload slots (active in Stage 2A DSP image) */
#define FALCON_DSP_OP_FFT64_4ANT     33u
#define FALCON_DSP_OP_MRC4           34u
#define FALCON_DSP_OP_LLR_DEMAP      35u

/* Stage 2A OP 33 flags (a3) */
#define FALCON_S2A_FFT_SHIFT_MASK    0x07u
#define FALCON_S2A_FFT_CP_STRIP_4X4  (1u << 8)
#define FALCON_S2A_FFT_OFF_SHIFT     9u
#define FALCON_S2A_FFT_OFF_MASK      0x03u
#define FALCON_S2A_FFT_STRIDE_SHIFT  12u

/* Stage 1 DSP squelch / Door 2 parameters (matching ofdm_squelch.c semantics at 10/20 MS/s) */
#define FALCON_DSP_SQ_BLOCK          64u
#define FALCON_DSP_SQ_PREROLL        128u  /* ~12.8 us @ 10 MS/s (> legacy 10.4 us margin) */
#define FALCON_DSP_SQ_HANG           256u  /* ~25.6 us @ 10 MS/s (weak-SNR dip immunity) */
#define FALCON_DSP_SQ_HANG_FAST      128u  /* ~12.8 us @ 10 MS/s (strong-SNR < 20 us gap split) */
#define FALCON_DSP_CLIP_THR_12B      1800  /* 12-bit Door 2 full scale is +/-2047 */
#define FALCON_DSP_CLIP_EXCL_PCT     50u   /* exclude chain >= 50% clipped */
#define FALCON_DSP_CLIP_READMIT_PCT  25u   /* re-admit chain < 25% clipped */
#define FALCON_DSP_TOP1_PWR_THR      2500u  /* >= 2500 mean(I^2+Q^2) -> strong SNR: Top-1 (~15.4 MB/s) */
#define FALCON_DSP_BACKLOG_TOP1_THR  20480u /* >= 31% of 65,536 Door 2 ring -> pressure valve: Top-1 */
#define FALCON_DSP_D2_STALE_LIMIT    62000u /* abort burst if wr - start_wr >= 62,000 (overwrite guard) */

/* Stage 2A Door 2 catchup & stale-burst safety thresholds (65,536-sample ring).
 * Use the full safe ring: normal 135-sym burst age is ~24k samples, so only guard
 * near actual overwrite (pre-start ~54k, mid-burst symbol cursor ~58k). */
#define FALCON_S2A_CATCHUP_THR       55296u /* idle catchup skip when avail > 84.4% */
#define FALCON_S2A_CATCHUP_BURST_THR 57344u /* in-burst catchup skip when avail > 87.5% */
#define FALCON_S2A_CATCHUP_KEEP       4096u /* safe trailing window after catchup skip */
#define FALCON_S2A_OVR_THR           61440u /* Door 2 overrun threshold (93.75%) */
#define FALCON_S2A_STALE_10M         54000u /* skip 10 MHz burst if wr - start_wr >= 54,000 */
#define FALCON_S2A_STALE_20M         40960u /* skip 20 MHz burst if wr - start_wr >= 40,960 (24,576 = 1.229 ms margin) */
#define FALCON_S2A_STALE_MID         58000u /* abort mid-burst only if wr - sym_wr >= 58,000 */
#define FALCON_S2A_STALE_MID_20M     54000u /* abort 20 MHz mid-burst if wr - sym_wr >= 54,000 (11,536 margin) */
#define FALCON_S2A_CATCHUP_THR_20M       45056u /* 20 MHz idle catchup skip when avail > 68.75% (2.253 ms) */
#define FALCON_S2A_CATCHUP_BURST_THR_20M 49152u /* 20 MHz in-burst catchup skip when avail > 75.0% (2.458 ms) */
#define FALCON_S2A_CATCHUP_KEEP_20M       4096u /* 20 MHz safe trailing window after catchup skip (204.8 us) */

/* Stage 2A startup smoke SHARERAM layout (4 x 16 KiB inside WB-WA R11 + 16 B profile in TX_BUF0) */
#define FALCON_S2A_SMOKE_BASE        0x733B0000u
#define FALCON_S2A_SMOKE_STRIDE      0x00004000u /* 16 KiB = 4,096 complex int16 samples/ant */
#define FALCON_S2A_SMOKE_WORDS       0x00001000u /* 4,096 complex int16 samples/ant */
#define FALCON_S2A_SMOKE_PROF_ADDR   0x73308000u /* non-cacheable TX_BUF0 + 32 KiB */

/* Fixed 32-byte little-endian burst header emitted by Stage 1 DSP/AP front-end.
 * Followed immediately by popcount(ant_mask) * n_samps * (fmt == 1 ? 2 : 4) bytes,
 * ordered by ascending antenna index for each set bit in ant_mask. */
typedef struct {
    uint32_t magic;       /* +0x00: FALCON_DSP_PKT_MAGIC ("FBS1") */
    uint16_t seq;         /* +0x04: monotonic burst sequence number */
    uint8_t  ant_mask;    /* +0x06: valid antennas bitmask (0x01..0x0f; clipped cleared) */
    uint8_t  bw_mhz;      /* +0x07: 10 or 20 */
    uint16_t n_samps;     /* +0x08: complex samples per active antenna */
    uint8_t  fmt;         /* +0x0a: FALCON_DSP_FMT_INT8 (1) or FALCON_DSP_FMT_INT16 (2) */
    uint8_t  gain_idx;    /* +0x0b: virtual gain LUT step (0..43) */
    uint32_t ts_ticks;    /* +0x0c: 122.88 MHz BB_TIMER_0 burst start snapshot */
    uint8_t  shift[4];    /* +0x10: per-antenna lossless right-shift (0..8) used for int8 pack */
    uint8_t  clip_pct[4]; /* +0x14: per-antenna clipping percentage (0..100) */
    uint32_t rxdfe_pwr;   /* +0x18: RXDFE_POWER reading for two-look AGC */
    uint32_t flags;       /* +0x1c: FALCON_DSP_FLAG_* */
} falcon_dsp_burst_hdr_t;

_Static_assert(sizeof(falcon_dsp_burst_hdr_t) == FALCON_DSP_HDR_SIZE,
               "falcon_dsp_burst_hdr_t must be 32 bytes");

/* Compact 32-byte result written by FALCON_DSP_OP_SQUELCH_BLK & FALCON_DSP_OP_DC_STATS */
typedef struct {
    uint32_t ac_energy;   /* +0x00: sum(|z - dc|^2) >> 10 */
    int32_t  dc_i;        /* +0x04: mean I */
    int32_t  dc_q;        /* +0x08: mean Q */
    uint32_t peak;        /* +0x0c: max(|I|, |Q|) after DC removal */
    uint32_t clip_cnt;    /* +0x10: count of samples with |I|>=clip_thr or |Q|>=clip_thr */
    uint32_t shift;       /* +0x14: lossless right-shift (0..8) so peak>>shift <= 120 */
    int32_t  corr_re;     /* +0x18: lag-16 autocorrelation real part (scaled) */
    int32_t  corr_im;     /* +0x1c: lag-16 autocorrelation imag part (scaled) */
} falcon_dsp_blk_stats_t;

_Static_assert(sizeof(falcon_dsp_blk_stats_t) == 32u,
               "falcon_dsp_blk_stats_t must be 32 bytes");

/* Compact 16-byte per-64-sample scan output written by FALCON_DSP_OP_SQUELCH_SCAN */
typedef struct {
    uint32_t mean_pwr;    /* +0x00: exact mean(I^2+Q^2) in SP2_RXG_* units */
    uint32_t ac_en;       /* +0x04: mean_pwr >> 4 (squelch energy scale) */
    uint32_t clip_pct;    /* +0x08: clipping percentage (0..100) */
    uint32_t corr_mag;    /* +0x0c: scaled lag-16 STF correlation magnitude */
} falcon_dsp_scan_blk_t;

_Static_assert(sizeof(falcon_dsp_scan_blk_t) == 16u,
               "falcon_dsp_scan_blk_t must be 16 bytes");

/* 32-byte silicon profiler payload appended to keepalive frames when FALCON_DSP_FLAG_KA_PROF is set */
typedef struct {
    uint16_t dsp_us_avg;  /* +0x00: avg DSP RPC time (us) in window */
    uint16_t dsp_us_max;  /* +0x02: max DSP RPC time (us) in window */
    uint16_t usb_us_avg;  /* +0x04: avg USB TX wait time (us) in window */
    uint16_t usb_us_max;  /* +0x06: max USB TX wait time (us) in window */
    uint16_t dsp_to;      /* +0x08: cumulative DSP RPC timeouts (mod 65536) */
    uint16_t sq_hits;     /* +0x0a: cumulative bursts triggered (mod 65536) */
    uint32_t nf_pwr;      /* +0x0c: tracked noise-floor power (mean_ac_pwr units) */
    uint32_t ant_pwr[4];  /* +0x10..0x1f: per-ant mean AC power [0..3] */
} falcon_dsp_prof_t;

_Static_assert(sizeof(falcon_dsp_prof_t) == FALCON_DSP_PROF_SIZE,
               "falcon_dsp_prof_t must be 32 bytes");

#define FALCON_DSP_S2A_PROF_SIZE     16u

/* 16-byte Stage 2A profiler/error breakdown appended after falcon_dsp_prof_t
 * when FALCON_DSP_FLAG_KA_S2A_PROF is set (total keepalive = 80 bytes). */
typedef struct {
    uint16_t m7_us_avg;   /* +0x00: avg pure M7 Stage 2A time (us) in window */
    uint16_t m7_us_max;   /* +0x02: max pure M7 Stage 2A time (us) in window */
    uint16_t err_stf;     /* +0x04: cumulative STF/LTF sync/est failures (mod 65536) */
    uint16_t err_lsig;    /* +0x06: cumulative L-SIG parity/len failures (mod 65536) */
    uint16_t err_htsig;   /* +0x08: cumulative HT-SIG CRC/trunc/cfg failures (mod 65536) */
    uint16_t s2a_skip;       /* +0x0a: cumulative Door 2 catchup/stale skips (mod 65536) */
    uint8_t  skip_catchup;   /* +0x0c: Door 2 catchup skips (mod 256) */
    uint8_t  skip_pre_stale; /* +0x0d: pre-start stale skips (mod 256) */
    uint8_t  skip_mid_stale; /* +0x0e: mid-burst stale skips (mod 256) */
    uint8_t  skip_wait_to;   /* +0x0f: Door 2 wait timeout skips (mod 256) */
} falcon_dsp_s2a_prof_t;

_Static_assert(sizeof(falcon_dsp_s2a_prof_t) == FALCON_DSP_S2A_PROF_SIZE,
               "falcon_dsp_s2a_prof_t must be 16 bytes");

/* 16-byte startup smoke sub-timer breakdown written to FALCON_S2A_SMOKE_PROF_ADDR */
typedef struct {
    uint16_t cp_us;       /* +0x00: Door 2 / SHARERAM preamble invalidate/copy (us) */
    uint16_t sy_us;       /* +0x02: STF/LTF sync preamble (us) */
    uint16_t sg_us;       /* +0x04: L-LTF/L-SIG/HT-SIG/HT-LTF/cfg (us, M7 only) */
    uint16_t dt_us;       /* +0x06: data loop + pilot CPE/SFO + header (us, M7 only) */
    uint16_t m7_us;       /* +0x08: total pure M7 time (us) */
    uint16_t dsp_us;      /* +0x0a: total DSP wait time (us) */
    uint16_t n_syms;      /* +0x0c: OFDM data symbols */
    uint16_t wall_us;     /* +0x0e: true total wall time tot_cyc / 416 (us) */
} falcon_s2a_smoke_prof_t;

_Static_assert(sizeof(falcon_s2a_smoke_prof_t) == 16u,
               "falcon_s2a_smoke_prof_t must be 16 bytes");

/* Fixed 32-byte little-endian Stage 2A soft-LLR burst header ("FBL2").
 * Followed immediately by packed 4-bit (llr_fmt=1) or int8 (llr_fmt=2) soft LLRs
 * in subcarrier-natural order (52 tones/sym * {2 or 4} bits/tone * n_syms). */
typedef struct {
    uint32_t magic;       /* +0x00: FALCON_DSP_LLR_MAGIC ("FBL2") */
    uint16_t seq;         /* +0x04: monotonic burst sequence number */
    uint16_t flags;       /* +0x06: FALCON_LLR_FLAG_* */
    uint8_t  bw_mhz;      /* +0x08: 10 or 20 */
    uint8_t  mcs;         /* +0x09: HT-MF MCS index (1..4) */
    uint8_t  ant_mask;    /* +0x0a: contributing antennas bitmask (0x01..0x0f) */
    uint8_t  llr_fmt;     /* +0x0b: FALCON_DSP_LLR_FMT_PACK4 (1) or INT8 (2) */
    uint16_t n_syms;      /* +0x0c: OFDM data symbols (1..272) */
    uint16_t ht_len;      /* +0x0e: HT-SIG PSDU length in bytes (14..2048) */
    int16_t  gain_db;     /* +0x10: RFIC virtual gain (dB) */
    int16_t  snr_q4;      /* +0x12: post-MRC SNR estimate in dB * 16 */
    int32_t  cfo_hz;      /* +0x14: estimated CFO in Hz */
    uint32_t pwr;         /* +0x18: burst mean AC power for two-look AGC */
    uint32_t ts_ticks;    /* +0x1c: 122.88 MHz BB_TIMER_0 burst start snapshot */
} falcon_dsp_llr_hdr_t;

_Static_assert(sizeof(falcon_dsp_llr_hdr_t) == FALCON_DSP_LLR_HDR_SIZE,
               "falcon_dsp_llr_hdr_t must be 32 bytes");

/* Stage 2A OP 35 (FALCON_DSP_OP_LLR_DEMAP) DMEM configuration (448 B, 64B-aligned base).
 * Offset +0x40 (bnd_iq) is 64-byte aligned for direct CEVA-XC vlddw. */
typedef struct {
    uint32_t mcs;           /* +0x00: 1..4 (1/2 = QPSK, 3/4 = 16-QAM) */
    uint32_t llr_fmt;       /* +0x04: 1 = pack4, 2 = int8 */
    int32_t  q_gain_q15;    /* +0x08: real Q15 scale multiplier (<= 32767) */
    int32_t  q_rshift;      /* +0x0c: rounded arithmetic right shift (0..15) */
    uint32_t pilot_base;    /* +0x10: 3 for HT-MF */
    uint32_t ext_rot_addr;  /* +0x14: optional DMEM ptr to per-sym Q15 {cr,si}[n_syms] (0 = internal 4-pilot CPE) */
    uint32_t sfo_addr;      /* +0x18: optional 64B-aligned DMEM ptr to 64-bin Q15 SFO {c,s}[64] (0 = skip SFO) */
    uint32_t reserved[9];   /* +0x1c..0x3f: pad header to 64 B */
    int16_t  bnd_iq[128];   /* +0x40..0x13f: 64 x {bnd[i], bnd[i]} int16 (16-QAM, tones 0..51) */
    int8_t   pilot_pol[128];/* +0x140..0x1bf: IEEE 802.11 pilot polarity [0..126], 0 at 127 */
} falcon_s2a_llr_cfg_t;

_Static_assert(sizeof(falcon_s2a_llr_cfg_t) == 448u,
               "falcon_s2a_llr_cfg_t must be 448 bytes");

static inline uint16_t falcon_dsp_hdr_ka_s2a_sig_f(const falcon_dsp_burst_hdr_t *h)
{
    if (!h) return 0u;
    return (uint16_t)((uint16_t)h->shift[2] | ((uint16_t)h->shift[3] << 8));
}

static inline size_t falcon_dsp_llr_payload_bytes(const falcon_dsp_llr_hdr_t *h)
{
    if (!h) return 0u;
    size_t cbps = (h->mcs >= 3u) ? 208u : 104u;
    size_t total_bits = (size_t)h->n_syms * cbps;
    if (h->llr_fmt == FALCON_DSP_LLR_FMT_PACK4) return total_bits >> 1;
    if (h->llr_fmt == FALCON_DSP_LLR_FMT_INT8)  return total_bits;
    return 0u;
}

static inline int falcon_dsp_llr_hdr_validate(const falcon_dsp_llr_hdr_t *h)
{
    if (!h) return -1;
    if (h->magic != FALCON_DSP_LLR_MAGIC) return -1;
    if (h->bw_mhz != 10u && h->bw_mhz != 20u) return -1;
    if (h->mcs < 1u || h->mcs > 4u) return -1;
    if ((h->ant_mask & 0x0fu) == 0u || (h->ant_mask & 0xf0u) != 0u) return -1;
    if (h->llr_fmt != FALCON_DSP_LLR_FMT_PACK4 && h->llr_fmt != FALCON_DSP_LLR_FMT_INT8) return -1;
    if (h->n_syms == 0u || h->n_syms > 272u) return -1;
    if (h->ht_len < 14u || h->ht_len > 2048u) return -1;
    return 0;
}

static inline uint8_t falcon_dsp_llr_hdr_d2_ovr(const falcon_dsp_llr_hdr_t *h)
{
    if (!h) return 0u;
    return (uint8_t)((h->flags >> FALCON_LLR_FLAG_D2_OVR_SHIFT) & 0xffu);
}

static inline uint16_t falcon_dsp_hdr_d2_ovr(const falcon_dsp_burst_hdr_t *h)
{
    if (!h) return 0u;
    return (uint16_t)((h->flags >> FALCON_DSP_FLAG_D2_OVR_SHIFT) & 0xffffu);
}

static inline uint16_t falcon_dsp_hdr_ka_dsp_drop(const falcon_dsp_burst_hdr_t *h)
{
    if (!h) return 0u;
    return (uint16_t)((uint16_t)h->shift[0] | ((uint16_t)h->shift[1] << 8));
}

static inline uint32_t falcon_dsp_popcount8(uint8_t m)
{
    uint32_t c = 0u;
    for (uint32_t i = 0u; i < 4u; i++) {
        if (m & (1u << i)) c++;
    }
    return c;
}

static inline size_t falcon_dsp_payload_bytes(const falcon_dsp_burst_hdr_t *h)
{
    if (!h) return 0u;
    size_t bps = (h->fmt == FALCON_DSP_FMT_INT8) ? 2u :
                 (h->fmt == FALCON_DSP_FMT_INT16) ? 4u : 0u;
    return (size_t)falcon_dsp_popcount8(h->ant_mask) * (size_t)h->n_samps * bps;
}

static inline int falcon_dsp_hdr_validate(const falcon_dsp_burst_hdr_t *h)
{
    if (!h) return -1;
    if (h->magic != FALCON_DSP_PKT_MAGIC) return -1;
    if ((h->ant_mask & 0x0fu) == 0u || (h->ant_mask & 0xf0u) != 0u) return -1;
    if (h->bw_mhz != 10u && h->bw_mhz != 20u) return -1;
    if (h->n_samps == 0u || h->n_samps > 20480u) return -1;
    if (h->fmt != FALCON_DSP_FMT_INT8 && h->fmt != FALCON_DSP_FMT_INT16) return -1;
    return 0;
}

static inline int falcon_dsp_hdr_is_keepalive(const falcon_dsp_burst_hdr_t *h)
{
    if (!h) return 0;
    if (h->magic != FALCON_DSP_PKT_MAGIC) return 0;
    if (h->n_samps != 0u) return 0;
    if ((h->flags & FALCON_DSP_FLAG_KEEPALIVE) == 0u) return 0;
    if ((h->ant_mask & 0x0fu) == 0u || (h->ant_mask & 0xf0u) != 0u) return 0;
    if (h->bw_mhz != 10u && h->bw_mhz != 20u) return 0;
    if (h->fmt != FALCON_DSP_FMT_INT8 && h->fmt != FALCON_DSP_FMT_INT16) return 0;
    return 1;
}

static inline size_t falcon_dsp_ka_payload_bytes(const falcon_dsp_burst_hdr_t *h)
{
    if (!falcon_dsp_hdr_is_keepalive(h)) return 0u;
    if (!(h->flags & FALCON_DSP_FLAG_KA_PROF)) return 0u;
    return FALCON_DSP_PROF_SIZE +
           ((h->flags & FALCON_DSP_FLAG_KA_S2A_PROF) ? FALCON_DSP_S2A_PROF_SIZE : 0u);
}

/* Compute lossless right-shift (0..8) so (peak >> shift) <= 120.
 * Weak behind-walls bursts (peak 12..15) stay at shift=0 for full 7-bit SNR. */
static inline uint8_t falcon_dsp_pick_shift(uint32_t peak)
{
    uint8_t sh = 0u;
    while (sh < 8u && (peak >> sh) > 120u) {
        sh++;
    }
    return sh;
}

/* Adaptive Top-2 / Top-1 antenna selection from 4-antenna in-burst scan stats:
 *   - Ranks active antennas in valid_mask by non-clipping mean power (clip >= 50% penalized >> 12).
 *   - Defaults to Top-2 whenever d2_backlog < FALCON_DSP_BACKLOG_TOP1_THR (keeps USB <= ~30.8 MB/s
 *     < 40.5 MB/s HS ceiling with 4-ant switched diversity + 2-ant coherent MRC).
 *   - Pressure valve drops to Top-1 when d2_backlog >= FALCON_DSP_BACKLOG_TOP1_THR so d2_ovr == 0. */
static inline uint8_t falcon_dsp_select_tx_ants(uint8_t valid_mask,
                                                const uint32_t ant_pwr[4],
                                                const uint8_t clip_pct[4],
                                                uint32_t d2_backlog,
                                                uint8_t *out_best_ant)
{
    uint8_t m = (uint8_t)(valid_mask & 0x0fu);
    if (m == 0u || !ant_pwr) {
        if (out_best_ant) *out_best_ant = 0u;
        return 0u;
    }
    uint8_t best1 = 0xffu, best2 = 0xffu;
    uint8_t clip1 = 1u, clip2 = 1u;
    uint32_t sc1 = 0u, sc2 = 0u;
    for (uint8_t a = 0u; a < 4u; a++) {
        if (!(m & (1u << a))) continue;
        uint8_t cl = (clip_pct && clip_pct[a] >= FALCON_DSP_CLIP_EXCL_PCT) ? 1u : 0u;
        uint32_t sc = ant_pwr[a];
        if (best1 == 0xffu || (cl < clip1) || (cl == clip1 && sc > sc1)) {
            best2 = best1; clip2 = clip1; sc2 = sc1;
            best1 = a;     clip1 = cl;    sc1 = sc;
        } else if (best2 == 0xffu || (cl < clip2) || (cl == clip2 && sc > sc2)) {
            best2 = a;     clip2 = cl;    sc2 = sc;
        }
    }
    if (out_best_ant) *out_best_ant = (best1 != 0xffu) ? best1 : 0u;
    if (best1 == 0xffu) return 0u;
    if (best2 == 0xffu || (clip1 == 0u && clip2 != 0u) || d2_backlog >= FALCON_DSP_BACKLOG_TOP1_THR) {
        return (uint8_t)(1u << best1);
    }
    return (uint8_t)((1u << best1) | (1u << best2));
}

#ifdef __cplusplus
}
#endif
#endif /* FALCON_DSP_PROTO_H */
