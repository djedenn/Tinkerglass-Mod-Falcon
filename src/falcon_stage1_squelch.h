/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * falcon_stage1_squelch.h — Pure C11 adaptive noise-floor squelch state machine.
 *
 * Shared bit-exactly between fw/ap_falcon.c (Cortex-M7 bare metal) and host stress tests.
 * Zero OS dependencies, strictly RX-only.
 */
#ifndef FALCON_STAGE1_SQUELCH_H
#define FALCON_STAGE1_SQUELCH_H

#include <stdint.h>
#include "falcon_dsp_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_S1_SQ_WARMUP_BLKS     16u
#define FALCON_S1_SQ_QUIET_REARM_BLKS 4u /* 256 samps = 12.8 us @ 20 MS/s, 25.6 us @ 10 MS/s */
#define FALCON_S1_SQ_NF_MIN          2u
#define FALCON_S1_SQ_NF_MAX          65536u

typedef struct {
    uint32_t in_burst;
    uint32_t armed;
    uint32_t wait_quiet;
    uint32_t tail_guard;
    uint32_t quiet_run;
    uint32_t burst_samps;
    uint32_t pre_avail;
    uint32_t peak_en;
    uint32_t recent_burst_en;
    uint32_t quiet_decay;
    uint32_t noise_est;
    uint32_t warmup_blks;
    uint32_t warmup_min;
    uint32_t max_burst;
    uint32_t min_emit;
    uint32_t sq_hits;
} falcon_s1_sq_t;

static inline uint32_t falcon_s1_sq_clamp_nf(uint32_t v)
{
    if (v < FALCON_S1_SQ_NF_MIN) return FALCON_S1_SQ_NF_MIN;
    if (v > FALCON_S1_SQ_NF_MAX) return FALCON_S1_SQ_NF_MAX;
    return v;
}

static inline void falcon_s1_sq_init(falcon_s1_sq_t *st, uint32_t max_burst, uint32_t min_emit)
{
    if (!st) return;
    st->in_burst    = 0u;
    st->armed       = 0u;
    st->wait_quiet      = 0u;
    st->tail_guard      = 0u;
    st->quiet_run       = 0u;
    st->burst_samps     = 0u;
    st->pre_avail       = 0u;
    st->peak_en         = 0u;
    st->recent_burst_en = 0u;
    st->quiet_decay     = 0u;
    st->noise_est       = 16u;
    st->warmup_blks = FALCON_S1_SQ_WARMUP_BLKS;
    st->warmup_min  = 0xffffffffu;
    st->max_burst   = max_burst;
    st->min_emit    = min_emit;
    st->sq_hits     = 0u;
}

/* Re-seed noise floor after SET_GAIN or Door 2 overrun without dropping cumulative sq_hits. */
static inline void falcon_s1_sq_reseed(falcon_s1_sq_t *st)
{
    if (!st) return;
    st->in_burst    = 0u;
    st->armed       = 0u;
    st->wait_quiet      = 0u;
    st->tail_guard      = 0u;
    st->quiet_run       = 0u;
    st->burst_samps     = 0u;
    st->pre_avail       = 0u;
    st->peak_en         = 0u;
    st->recent_burst_en = 0u;
    st->quiet_decay     = 0u;
    st->warmup_blks     = FALCON_S1_SQ_WARMUP_BLKS;
    st->warmup_min  = 0xffffffffu;
}

/* Require a quiet gap (FALCON_S1_SQ_QUIET_REARM_BLKS) after Door 2 jumps so we never
 * re-arm mid-payload. Preserves tracked noise_est and cumulative sq_hits. */
static inline void falcon_s1_sq_require_quiet(falcon_s1_sq_t *st)
{
    if (!st) return;
    st->in_burst    = 0u;
    st->armed       = 0u;
    st->wait_quiet      = 1u;
    st->tail_guard      = 0u;
    st->quiet_run       = 0u;
    st->burst_samps     = 0u;
    st->pre_avail       = 0u;
    st->peak_en         = 0u;
    st->recent_burst_en = 0u;
    st->quiet_decay     = 0u;
    st->warmup_blks     = 0u;
}

/* Post-decode tail guard: require 1 quiet/below-tail block (capped at 4 blocks) and
 * remember recent burst energy to suppress close-range (gain <= 5 dB) -18..-35 dB
 * PA ramp-down / filter tails without delaying the next real burst or hurting weak SNR. */
static inline void falcon_s1_sq_after_decode(falcon_s1_sq_t *st, uint32_t burst_en)
{
    if (!st) return;
    st->in_burst        = 0u;
    st->armed           = 0u;
    st->wait_quiet      = 0u;
    st->tail_guard      = 1u;
    st->quiet_run       = 0u;
    st->burst_samps     = 0u;
    st->pre_avail       = 0u;
    st->peak_en         = 0u;
    st->warmup_blks     = 0u;
    st->recent_burst_en = burst_en;
    st->quiet_decay     = 0u;
}

/* Advance squelch by one 64-sample scan sub-block.
 *   - Sets *out_started = 1 on burst-start edge (so caller latches BB_TIMER0).
 *   - Returns 1 and sets *out_emit_n when a valid burst finishes and should be emitted. */
static inline int falcon_s1_sq_step(falcon_s1_sq_t *st, uint32_t max_en, uint32_t max_corr,
                                    int *out_started, uint32_t *out_emit_n)
{
    if (out_started) *out_started = 0;
    if (out_emit_n)  *out_emit_n  = 0u;
    if (!st) return 0;

    if (st->warmup_blks > 0u) {
        if (max_en < st->warmup_min) st->warmup_min = max_en;
        st->warmup_blks--;
        if (st->warmup_blks == 0u) {
            st->noise_est = falcon_s1_sq_clamp_nf(st->warmup_min);
        }
        if (st->pre_avail < FALCON_DSP_SQ_PREROLL) {
            st->pre_avail += FALCON_DSP_SQ_BLOCK;
        }
        return 0;
    }

    if (!st->in_burst) {
        uint32_t trig_thr = st->noise_est * 4u + 12u;
        uint32_t weak_thr = st->noise_est * 2u + 6u;
        uint32_t tail_floor = st->recent_burst_en >> 6;
        if (tail_floor > 480u) tail_floor = 480u;
        uint32_t en_thr = (tail_floor > trig_thr) ? tail_floor : trig_thr;
        int corr_hit = (max_en > weak_thr && max_corr >= (max_en >> 1) && max_corr >= 6u);
        int en_hit   = (max_en > en_thr);
        if (st->wait_quiet) {
            if (!en_hit && !corr_hit) {
                st->quiet_run++;
                st->burst_samps = 0u;
                if (st->pre_avail < FALCON_DSP_SQ_PREROLL) {
                    st->pre_avail += FALCON_DSP_SQ_BLOCK;
                }
                if (st->quiet_run >= FALCON_S1_SQ_QUIET_REARM_BLKS) {
                    st->wait_quiet = 0u;
                    st->quiet_run  = 0u;
                }
            } else {
                st->quiet_run   = 0u;
                st->pre_avail   = 0u;
                st->burst_samps += FALCON_DSP_SQ_BLOCK;
                if (st->burst_samps >= st->max_burst) {
                    uint32_t lift = (max_en > st->noise_est) ? max_en : st->noise_est;
                    st->noise_est   = falcon_s1_sq_clamp_nf(lift);
                    st->wait_quiet  = 0u;
                    st->burst_samps = 0u;
                }
            }
            return 0;
        }
        if (st->tail_guard) {
            uint32_t t_thr = st->recent_burst_en >> 5; /* -15 dB below just-decoded burst */
            if (t_thr < en_thr) t_thr = en_thr;
            if (max_en <= en_thr && !corr_hit) {
                st->tail_guard = 0u;
                if (st->pre_avail < FALCON_DSP_SQ_PREROLL) {
                    st->pre_avail += FALCON_DSP_SQ_BLOCK;
                }
                return 0;
            }
            if (max_en <= t_thr && !corr_hit && st->tail_guard < 4u) {
                st->tail_guard++;
                return 0;
            }
            st->tail_guard = 0u;
        }
        if (en_hit || corr_hit) {
            if (!st->armed) {
                /* Require 2 consecutive active blocks on both energy and corr triggers:
                 * rejects single-block 4-sample/8-sample white-noise spikes at elevated
                 * noise floors (nf_pwr=528 -> 0 false hits/s) while any 160-sample STF
                 * spans >=2 consecutive 64-sample scan blocks. */
                st->armed   = 1u;
                st->peak_en = max_en;
                return 0;
            }
            st->in_burst    = 1u;
            st->quiet_run   = 0u;
            if (max_en > st->peak_en) st->peak_en = max_en;
            uint32_t pre = (st->pre_avail < FALCON_DSP_SQ_PREROLL)
                               ? st->pre_avail : FALCON_DSP_SQ_PREROLL;
            st->burst_samps = pre + (2u * FALCON_DSP_SQ_BLOCK);
            st->armed       = 0u;
            st->sq_hits++;
            if (out_started) *out_started = 1;
            return 0;
        }
        st->armed   = 0u;
        st->peak_en = 0u;
        if (st->recent_burst_en > 0u) {
            if (++st->quiet_decay >= 16u) {
                st->quiet_decay = 0u;
                st->recent_burst_en >>= 1;
            }
        }

        uint32_t samp = (max_en > 1000000u) ? 1000000u : max_en;
        if (samp < st->noise_est) {
            st->noise_est = (st->noise_est * 3u + samp) >> 2;
        } else if (samp > st->noise_est) {
            uint32_t nxt = (st->noise_est * 31u + samp) >> 5;
            st->noise_est = (nxt > st->noise_est) ? nxt : (st->noise_est + 1u);
        }
        st->noise_est = falcon_s1_sq_clamp_nf(st->noise_est);
        if (st->pre_avail < FALCON_DSP_SQ_PREROLL) {
            st->pre_avail += FALCON_DSP_SQ_BLOCK;
        }
        return 0;
    }

    if (max_en > st->peak_en) st->peak_en = max_en;
    st->burst_samps += FALCON_DSP_SQ_BLOCK;
    uint32_t end_thr = st->noise_est * 2u + 6u;
    if ((st->peak_en >> 6) > end_thr) end_thr = (st->peak_en >> 6);
    if (max_en < end_thr) st->quiet_run += FALCON_DSP_SQ_BLOCK;
    else st->quiet_run = 0u;

    uint32_t eff_hang = (st->peak_en >= st->noise_est * 32u + 128u)
                            ? FALCON_DSP_SQ_HANG_FAST : FALCON_DSP_SQ_HANG;
    if (st->quiet_run >= eff_hang || st->burst_samps >= st->max_burst) {
        int emit = 0;
        uint32_t emit_n = (st->burst_samps > st->max_burst) ? st->max_burst : st->burst_samps;
        if (st->burst_samps >= st->max_burst && st->peak_en < st->noise_est * 6u + 32u) {
            /* Anti-stuck self-heal: lift noise floor and suppress false noise clamp */
            uint32_t lift = (max_en > st->noise_est) ? max_en : st->noise_est;
            st->noise_est = falcon_s1_sq_clamp_nf(lift);
            emit = 0;
        } else if (emit_n >= st->min_emit) {
            emit = 1;
            if (out_emit_n) *out_emit_n = emit_n;
        }
        uint32_t next_pre = (st->quiet_run >= FALCON_DSP_SQ_BLOCK) ? FALCON_DSP_SQ_BLOCK : 0u;
        st->in_burst    = 0u;
        st->quiet_run   = 0u;
        st->burst_samps = 0u;
        st->pre_avail   = next_pre;
        st->peak_en     = 0u;
        return emit;
    }
    return 0;
}

/* Lift noise floor gently after repeated consecutive Stage 2A STF sync failures
 * (e.g., elevated ambient noise or continuous CW/narrowband interference). */
static inline void falcon_s1_sq_note_stf_fail(falcon_s1_sq_t *st, uint32_t obs_en)
{
    if (!st || obs_en <= st->noise_est) return;
    uint32_t nxt = (st->noise_est * 3u + obs_en + 3u) >> 2;
    st->noise_est = falcon_s1_sq_clamp_nf(nxt);
}

static inline uint32_t falcon_s1_sq_nf_pwr(const falcon_s1_sq_t *st)
{
    return st ? (st->noise_est << 4) : 0u;
}

#ifdef __cplusplus
}
#endif
#endif /* FALCON_STAGE1_SQUELCH_H */
