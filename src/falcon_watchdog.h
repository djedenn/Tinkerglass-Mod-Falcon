/*
 * falcon_watchdog.h — Unified non-looping RX watchdog state machine.
 *
 * Separates the UI idle banner (>2000 ms no AU) from destructive video resets,
 * gates all stall resets behind one shared >=5000 ms cooldown, and keys solely
 * off stream-0 video_subblocks_valid (>=300 advancing) rather than telemetry or raw invalid records.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_WATCHDOG_H
#define FALCON_WATCHDOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_WD_IDLE_BANNER_MS  2000u
#define FALCON_WD_STALL_MS        3000u
#define FALCON_WD_COOLDOWN_MS     5000u
#define FALCON_WD_MIN_VALID_SBS   300u

typedef struct {
    int      was_live;
    int      have_reset;
    uint64_t last_au_ms;
    uint64_t last_au_count;
    uint64_t stall_since_ms;
    uint64_t stall_valid_sb0;
    uint64_t last_watchdog_reset_ms;
} falcon_wd_t;

static inline void falcon_wd_init(falcon_wd_t *w, uint64_t now_ms, uint64_t video_subblocks_valid)
{
    if (!w) return;
    w->was_live = 0;
    w->have_reset = 0;
    w->last_au_ms = now_ms;
    w->last_au_count = 0u;
    w->stall_since_ms = now_ms;
    w->stall_valid_sb0 = video_subblocks_valid;
    w->last_watchdog_reset_ms = 0u;
}

static inline void falcon_wd_reset_window(falcon_wd_t *w, uint64_t now_ms,
                                          uint64_t au_count, uint64_t video_subblocks_valid)
{
    if (!w) return;
    w->last_au_count = au_count;
    w->stall_since_ms = now_ms;
    w->stall_valid_sb0 = video_subblocks_valid;
}

/* Returns 1 iff a destructive falcon_core_reset_video() stall reset should fire.
 * Sets *out_idle_transition = 1 once when transitioning from live -> UI idle banner. */
static inline int falcon_wd_tick(falcon_wd_t *w, uint64_t now_ms,
                                 uint64_t au_count, uint64_t video_subblocks_valid,
                                 int *out_idle_transition)
{
    if (out_idle_transition) *out_idle_transition = 0;
    if (!w) return 0;

    if (au_count > w->last_au_count) {
        w->was_live = 1;
        w->last_au_ms = now_ms;
        w->last_au_count = au_count;
        w->stall_since_ms = now_ms;
        w->stall_valid_sb0 = video_subblocks_valid;
        return 0;
    }

    if (w->was_live && now_ms >= w->last_au_ms &&
        (now_ms - w->last_au_ms) > FALCON_WD_IDLE_BANNER_MS) {
        w->was_live = 0;
        if (out_idle_transition) *out_idle_transition = 1;
    }

    if (now_ms >= w->stall_since_ms + FALCON_WD_STALL_MS &&
        video_subblocks_valid >= w->stall_valid_sb0 + FALCON_WD_MIN_VALID_SBS &&
        (!w->have_reset || now_ms >= w->last_watchdog_reset_ms + FALCON_WD_COOLDOWN_MS)) {
        w->have_reset = 1;
        w->last_watchdog_reset_ms = now_ms;
        w->stall_since_ms = now_ms;
        w->stall_valid_sb0 = video_subblocks_valid;
        return 1;
    }

    return 0;
}

#ifdef __cplusplus
}
#endif
#endif /* FALCON_WATCHDOG_H */
