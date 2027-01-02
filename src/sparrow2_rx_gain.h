/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * sparrow2_rx_gain.h — Two-look RXDFE_POWER AGC, per-antenna clip exclusion hysteresis,
 * and 3-tier queue guard for Falcon FPV Stage 1.
 *
 * Adapted from:
 *   - tinkerglass-mod-fpvos/include/fpvos_rx_gain.h (MIT/AGPL-3.0-or-later, bkleiner)
 *   - OpenOFDM/openofdm/fw/ant4w/hook/s2/s2_auto_fe.h (MIT/AGPL-3.0-or-later, earlynerd/OpenOFDM)
 *
 * Strictly receive-only and host-testable pure C11.
 */
#ifndef FALCON_SPARROW2_RX_GAIN_H
#define FALCON_SPARROW2_RX_GAIN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Two-look RXDFE_POWER AGC thresholds (12-bit Door 2 full scale: mean I^2+Q^2 ~ 8.4M / 69.2 dB) */
#define SP2_RXG_CLIP             4000000u /* 66 dB: saturated */
#define SP2_RXG_HIGH             400000u  /* 56 dB: step down (RMS=632, leaves OFDM PAPR headroom) */
#define SP2_RXG_TARGET           158000u  /* 52 dB: ideal center */
#define SP2_RXG_LOW              10000u   /* 40 dB: too quiet */
#define SP2_RXG_CLIP_STEPS       6u
#define SP2_RXG_TABLE_STEPS      44u      /* Band-4 RFIC LUT entries (0..43) */
#define SP2_RXG_MAX_DOWN         38u
#define SP2_RXG_LOOK_MS          8u
#define SP2_RXG_PATIENCE         8u
#define SP2_RXG_MAX_UP           2u
#define SP2_RXG_MAX_DOWN_STEP    2u       /* max -4 dB non-clip attenuation step */
#define SP2_RXG_MIN_GAIN_DB      (-10)    /* Safe Stage 1 floor (never slam to -40 dB) */
#define SP2_RXG_MAX_GAIN_DB      35       /* Safe Stage 1 ceiling */
#define SP2_RXG_IDLE_MAX_DB      15       /* Safe idle-search climb ceiling (down = 10, never +35 dB) */

/* Clipping exclusion hysteresis (s2_auto_fe.h) */
#define SP2_CLIP_EXCL_PCT        50u
#define SP2_CLIP_READMIT_PCT     25u

/* Tight 3-tier queue guard caps (prevents 45 ms reorder stalls & ring overflows) */
#define SP2_QGUARD_HDD_LIMIT     8u   /* q_depth < 8  : full 4-ant coherent MRC + H_dd */
#define SP2_QGUARD_TIER1_DEPTH   10u  /* 10 <= q < 18 : fast 2-ant MRC, no H_dd */
#define SP2_QGUARD_TIER2_DEPTH   18u  /* q_depth >= 18: primary-only */

typedef struct {
    uint32_t down;     /* 2 dB attenuation steps below base */
    uint32_t n;        /* ms accumulated in current look */
    uint32_t loud;     /* max power in current look */
    uint32_t before;   /* max power in previous look (0 = none at this gain) */
    uint32_t quiet;    /* consecutive quiet looks */
    uint32_t wait;     /* nonzero while waiting for gain write latch */
} sp2_rx_gain_t;

static inline void sp2_rx_gain_init(sp2_rx_gain_t *g, uint32_t init_down)
{
    if (!g) return;
    g->down = (init_down <= SP2_RXG_MAX_DOWN) ? init_down : SP2_RXG_MAX_DOWN;
    g->n = 0u;
    g->loud = 0u;
    g->before = 0u;
    g->quiet = 0u;
    g->wait = 0u;
}

static inline uint32_t sp2_rx_gain_index(uint32_t base, uint32_t down, uint32_t steps)
{
    if (steps == 0u) return 0u;
    return (base + down < steps) ? (base + down) : (steps - 1u);
}

static inline void sp2_rx_gain_written(sp2_rx_gain_t *g)
{
    if (!g || !g->wait) return;
    g->wait = 0u;
    g->before = 0u;
    g->quiet = 0u;
    g->loud = 0u;
    g->n = 0u;
}

/* Feed one RXDFE_POWER reading (mean I^2+Q^2). Returns 1 iff g->down changed. */
static inline int sp2_rx_gain_step(sp2_rx_gain_t *g, uint32_t power)
{
    if (!g || g->wait) return 0;
    if (power > g->loud) g->loud = power;
    if (++g->n < SP2_RXG_LOOK_MS) return 0;

    /* Two-look filter: require loud twice in a row before attenuating */
    uint32_t prev = g->before;
    uint32_t p = (g->loud < prev) ? g->loud : prev;
    uint32_t cur_loud = g->loud;
    uint32_t down = g->down;
    g->before = cur_loud ? cur_loud : 1u;
    g->n = 0u;
    g->loud = 0u;

    if (prev == 0u) return 0;
    if (p > SP2_RXG_HIGH) {
        g->quiet = 0u;
        if (p > SP2_RXG_CLIP) {
            down += SP2_RXG_CLIP_STEPS;
        } else {
            while (p > SP2_RXG_TARGET && down < SP2_RXG_MAX_DOWN) {
                p = (p / 8u) * 5u;
                down++;
            }
        }
    } else if (g->before < SP2_RXG_LOW) {
        if (++g->quiet >= SP2_RXG_PATIENCE) {
            g->quiet = 0u;
            down = (down > SP2_RXG_MAX_UP) ? (down - SP2_RXG_MAX_UP) : 0u;
        }
    } else {
        g->quiet = 0u;
    }

    if (down > SP2_RXG_MAX_DOWN) down = SP2_RXG_MAX_DOWN;
    if (down == g->down) return 0;
    g->down = down;
    g->wait = 1u;
    return 1;
}

static inline int sp2_rx_gain_clamp_db(int db)
{
    if (db < SP2_RXG_MIN_GAIN_DB) return SP2_RXG_MIN_GAIN_DB;
    if (db > SP2_RXG_MAX_GAIN_DB) return SP2_RXG_MAX_GAIN_DB;
    return db;
}

static inline uint32_t sp2_rx_gain_db_to_down(int db)
{
    int c = sp2_rx_gain_clamp_db(db);
    return (uint32_t)((SP2_RXG_MAX_GAIN_DB - c + 1) / 2);
}

static inline int sp2_rx_gain_down_to_db(uint32_t down)
{
    return sp2_rx_gain_clamp_db(SP2_RXG_MAX_GAIN_DB - 2 * (int)down);
}

/* Safe Stage 1 observation-based AGC step:
 *   - Advances AT MOST ONE look per burst/keepalive (never defeats the two-look filter).
 *   - Keeps g->down synchronized and clamped within [-10, +35] dB (down in [0..23]) so it
 *     can never wind up past the gain floor and deafen the RFIC.
 * Returns 1 iff *out_new_db differs from cur_gain_db and should be written to L1C. */
static inline int sp2_rx_gain_step_obs_rx(sp2_rx_gain_t *g, uint32_t power,
                                          int is_keepalive, int ka_has_burst_pwr,
                                          int has_recent_rx, int cur_gain_db,
                                          int *out_new_db)
{
    if (!g || g->wait) return 0;
    const uint32_t max_down = sp2_rx_gain_db_to_down(SP2_RXG_MIN_GAIN_DB);
    const uint32_t idle_min_down = sp2_rx_gain_db_to_down(SP2_RXG_IDLE_MAX_DB);
    if (g->down > max_down) g->down = max_down;

    /* Idle keepalives carry window-averaged noise floor (or noise-only sq_hits):
     * Allow idle climb ONLY up to SP2_RXG_IDLE_MAX_DB (+15 dB, down=10) whenever
     * there has been NO recent decoded burst (has_recent_rx == 0), so noise-only
     * sq_hits can never push gain to +35 dB, while still backing off on clipping. */
    int idle_search = 0;
    if (is_keepalive) {
        if (ka_has_burst_pwr && has_recent_rx) {
            if (power == 0u) return 0;
        } else if (power >= SP2_RXG_CLIP) {
            idle_search = 0;
        } else if (power < SP2_RXG_LOW && g->down > idle_min_down) {
            idle_search = 1;
        } else {
            return 0;
        }
    }
    uint32_t obs_pwr = power;
    uint32_t start_down = g->down;

    uint32_t ticks = is_keepalive ? SP2_RXG_LOOK_MS : 1u;
    int changed = 0;
    for (uint32_t i = 0u; i < ticks; i++) {
        uint32_t prev_n = g->n;
        if (sp2_rx_gain_step(g, obs_pwr)) {
            changed = 1;
            break;
        }
        /* Stop once a single look completes (g->n wrapped back to 0) */
        if (g->n == 0u && prev_n + 1u >= SP2_RXG_LOOK_MS) break;
    }
    /* Cap single non-clip attenuation step to -4 dB (2 steps); clip still drops fast. */
    if (changed && g->down > start_down && power < SP2_RXG_CLIP &&
        g->down > start_down + SP2_RXG_MAX_DOWN_STEP) {
        g->down = start_down + SP2_RXG_MAX_DOWN_STEP;
    }
    if (idle_search && g->down < idle_min_down) g->down = idle_min_down;
    if (g->down > max_down) g->down = max_down;
    if (!changed) return 0;

    int new_db = sp2_rx_gain_down_to_db(g->down);
    if (new_db == cur_gain_db) {
        g->wait = 0u;
        return 0;
    }
    if (out_new_db) *out_new_db = new_db;
    return 1;
}

static inline int sp2_rx_gain_step_obs_ex(sp2_rx_gain_t *g, uint32_t power,
                                          int is_keepalive, int ka_has_burst_pwr,
                                          int cur_gain_db, int *out_new_db)
{
    return sp2_rx_gain_step_obs_rx(g, power, is_keepalive, ka_has_burst_pwr,
                                   0, cur_gain_db, out_new_db);
}

static inline int sp2_rx_gain_step_obs(sp2_rx_gain_t *g, uint32_t power,
                                       int is_keepalive, int cur_gain_db,
                                       int *out_new_db)
{
    return sp2_rx_gain_step_obs_ex(g, power, is_keepalive, 0, cur_gain_db, out_new_db);
}

/* Per-antenna clipping exclusion with >=50% exclude / <25% re-admit hysteresis.
 * Never excludes all active chains. */
typedef struct {
    uint8_t clip_mask;
} sp2_clip_excl_t;

static inline void sp2_clip_excl_init(sp2_clip_excl_t *c)
{
    if (c) c->clip_mask = 0u;
}

static inline uint8_t sp2_clip_excl_step(sp2_clip_excl_t *c, uint8_t active_mask,
                                         const uint8_t clip_pct[4], const uint32_t rms[4])
{
    if (!c || !clip_pct || !rms) return active_mask;
    uint32_t na = 0u, max_rms = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (!(active_mask & (1u << a))) continue;
        na++;
        if (rms[a] > max_rms) max_rms = rms[a];
    }
    if (na < 2u) {
        c->clip_mask = 0u;
        return active_mask;
    }
    uint32_t min_other = (max_rms + 7u) >> 3; /* sqrt(1/64) = 1/8 of max RMS */
    if (min_other < 4u) min_other = 4u;

    uint8_t mask = (uint8_t)(c->clip_mask & active_mask);
    for (uint32_t a = 0u; a < 4u; a++) {
        uint8_t bit = (uint8_t)(1u << a);
        if (!(active_mask & bit)) continue;
        if (mask & bit) {
            if (clip_pct[a] < SP2_CLIP_READMIT_PCT) {
                mask = (uint8_t)(mask & ~bit);
            }
        } else if (clip_pct[a] >= SP2_CLIP_EXCL_PCT) {
            int have_other = 0;
            for (uint32_t b = 0u; b < 4u; b++) {
                uint8_t bbit = (uint8_t)(1u << b);
                if (b == a || !(active_mask & bbit)) continue;
                if (clip_pct[b] < SP2_CLIP_EXCL_PCT && rms[b] >= min_other) {
                    have_other = 1;
                    break;
                }
            }
            if (have_other) mask = (uint8_t)(mask | bit);
        }
    }
    uint8_t usable = (uint8_t)(active_mask & ~mask);
    if (usable == 0u) {
        c->clip_mask = 0u;
        return active_mask;
    }
    c->clip_mask = mask;
    return usable;
}

/* Tight 3-tier queue guard (replaces legacy 16 / 32 guard):
 *   q_depth <  8        : allow_hdd = 1, max_mrc_ants = 4, allow_retry = 1
 *   8 <= q_depth < 10   : allow_hdd = 0, max_mrc_ants = 4, allow_retry = 1
 *   10 <= q_depth < 18  : allow_hdd = 0, max_mrc_ants = 2, allow_retry = 1
 *   q_depth >= 18       : allow_hdd = 0, max_mrc_ants = 1, allow_retry = 0 (primary-only) */
static inline void sp2_queue_guard_eval(size_t q_depth, int *out_allow_hdd,
                                        int *out_max_mrc_ants, int *out_allow_retry)
{
    int allow_hdd = 0;
    int max_ants = 4;
    int allow_retry = 1;
    if (q_depth < SP2_QGUARD_HDD_LIMIT) {
        allow_hdd = 1;
        max_ants = 4;
        allow_retry = 1;
    } else if (q_depth < SP2_QGUARD_TIER1_DEPTH) {
        allow_hdd = 0;
        max_ants = 4;
        allow_retry = 1;
    } else if (q_depth < SP2_QGUARD_TIER2_DEPTH) {
        allow_hdd = 0;
        max_ants = 2;
        allow_retry = 1;
    } else {
        allow_hdd = 0;
        max_ants = 1;
        allow_retry = 0;
    }
    if (out_allow_hdd)    *out_allow_hdd = allow_hdd;
    if (out_max_mrc_ants) *out_max_mrc_ants = max_ants;
    if (out_allow_retry)  *out_allow_retry = allow_retry;
}

#ifdef __cplusplus
}
#endif
#endif /* FALCON_SPARROW2_RX_GAIN_H */
