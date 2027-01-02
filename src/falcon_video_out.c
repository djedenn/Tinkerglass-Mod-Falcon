/*
 * falcon_video_out.c — VIDEO0 hardware sink (device builds) and mock sink (host tests, -N).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_video_out.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(TG_HOST)
#include "falcon_video_hw.h"
#endif

struct falcon_video_out {
    int mock;
    int width, height;
    falcon_video_out_stats_t stats;
#if !defined(TG_HOST)
    falcon_hw_t *hw;
#endif
};

/* 1 when the AU has an Annex-B start code followed by a VCL NAL (HEVC type 0..31). */
static int au_has_vcl(const uint8_t *b, size_t n)
{
    size_t i = 0;
    while (i + 3 < n) {
        size_t ns = 0;
        if (b[i] == 0 && b[i + 1] == 0) {
            if (b[i + 2] == 1) ns = i + 3;
            else if (i + 3 < n && b[i + 2] == 0 && b[i + 3] == 1) ns = i + 4;
        }
        if (!ns) { i++; continue; }
        if (ns + 1 < n && ((b[ns] >> 1) & 0x3Fu) <= 31u) return 1;
        i = ns + 1;
    }
    return 0;
}

static falcon_video_out_t *open_mock(int width, int height)
{
    falcon_video_out_t *v = (falcon_video_out_t *)calloc(1, sizeof(*v));
    if (!v) return NULL;
    v->mock = 1;
    v->width = width;
    v->height = height;
    return v;
}

falcon_video_out_t *falcon_video_out_open(int width, int height, int frames, int null_sink,
                                          char *err, size_t errlen)
{
#if defined(TG_HOST)
    (void)frames; (void)null_sink;
    falcon_video_out_t *v = open_mock(width, height);
    if (!v && err && errlen) snprintf(err, errlen, "out of memory");
    return v;
#else
    if (null_sink) return open_mock(width, height);
    falcon_video_out_t *v = (falcon_video_out_t *)calloc(1, sizeof(*v));
    if (!v) { if (err && errlen) snprintf(err, errlen, "out of memory"); return NULL; }
    v->width = width;
    v->height = height;
    v->hw = falcon_hw_open(width, height, frames);
    if (!v->hw) {
        if (err && errlen) snprintf(err, errlen, "VIDEO0 / VC8000D unavailable (%dx%d)", width, height);
        free(v);
        return NULL;
    }
    return v;
#endif
}

int falcon_video_out_submit(falcon_video_out_t *v, const uint8_t *au, size_t len, int idr,
                            uint64_t pts_us)
{
    if (!v || !au || !len) return -1;
    if (v->mock) {
        if (!au_has_vcl(au, len)) {
            __atomic_fetch_add(&v->stats.rejected, 1u, __ATOMIC_RELAXED);
            __atomic_fetch_add(&v->stats.invalid_aus, 1u, __ATOMIC_RELAXED);
            return -1;
        }
        __atomic_fetch_add(&v->stats.submitted, 1u, __ATOMIC_RELAXED);
        __atomic_fetch_add(&v->stats.bytes, len, __ATOMIC_RELAXED);
        if (idr) __atomic_fetch_add(&v->stats.keyframes, 1u, __ATOMIC_RELAXED);
        return 0;
    }
#if !defined(TG_HOST)
    if (falcon_hw_submit(v->hw, au, len, pts_us) != 0) {
        __atomic_fetch_add(&v->stats.rejected, 1u, __ATOMIC_RELAXED);
        return -1;
    }
    __atomic_fetch_add(&v->stats.submitted, 1u, __ATOMIC_RELAXED);
    __atomic_fetch_add(&v->stats.bytes, len, __ATOMIC_RELAXED);
    if (idr) __atomic_fetch_add(&v->stats.keyframes, 1u, __ATOMIC_RELAXED);
    return 0;
#else
    (void)idr; (void)pts_us;
    return -1;
#endif
}

uint64_t falcon_pts_next_us(falcon_pts_state_t *s, uint32_t raw_ts_ms)
{
    if (!s) return 10000u;
    if (!s->initialized) {
        s->initialized = 1;
        s->last_raw_ms = raw_ts_ms;
        s->pts_us = 10000u;
        return s->pts_us;
    }
    if (raw_ts_ms > s->last_raw_ms && (raw_ts_ms - s->last_raw_ms) <= 500u) {
        s->pts_us += (uint64_t)(raw_ts_ms - s->last_raw_ms) * 1000u;
    } else if (raw_ts_ms == s->last_raw_ms) {
        s->pts_us += 1000u;
    } else {
        /* Backwards wrap (e.g. demo.flc loop restart) or jump > 500 ms. */
        s->pts_us += 16667u;
    }
    s->last_raw_ms = raw_ts_ms;
    return s->pts_us;
}

void falcon_video_out_stats(const falcon_video_out_t *v, falcon_video_out_stats_t *out)
{
    if (!v || !out) return;
    out->submitted = __atomic_load_n(&v->stats.submitted, __ATOMIC_RELAXED);
    out->bytes = __atomic_load_n(&v->stats.bytes, __ATOMIC_RELAXED);
    out->keyframes = __atomic_load_n(&v->stats.keyframes, __ATOMIC_RELAXED);
    out->rejected = __atomic_load_n(&v->stats.rejected, __ATOMIC_RELAXED);
    out->invalid_aus = __atomic_load_n(&v->stats.invalid_aus, __ATOMIC_RELAXED);
}

void falcon_video_out_hw_stats(const falcon_video_out_t *v, falcon_hw_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof *out);
    if (!v) return;
#if !defined(TG_HOST)
    if (!v->mock && v->hw) {
        falcon_hw_get_stats(v->hw, out);
        return;
    }
#endif
    uint64_t sub = __atomic_load_n(&v->stats.submitted, __ATOMIC_RELAXED);
    out->hw_sub = sub;
    out->dec_out = sub;
    out->disp_push = sub;
    out->disp_pop = sub;
    out->dec_err = __atomic_load_n(&v->stats.rejected, __ATOMIC_RELAXED);
}

uint64_t falcon_video_out_displayed(const falcon_video_out_t *v)
{
    if (!v) return 0;
#if !defined(TG_HOST)
    if (!v->mock) return falcon_hw_frames_out(v->hw);
#endif
    return __atomic_load_n(&v->stats.submitted, __ATOMIC_RELAXED);
}

uint64_t falcon_video_out_errors(const falcon_video_out_t *v)
{
    if (!v) return 0;
#if !defined(TG_HOST)
    if (!v->mock) return falcon_hw_errors(v->hw);
#endif
    return __atomic_load_n(&v->stats.rejected, __ATOMIC_RELAXED);
}

uint64_t falcon_video_out_recoveries(const falcon_video_out_t *v)
{
    if (!v) return 0;
#if !defined(TG_HOST)
    if (!v->mock) return falcon_hw_recoveries(v->hw);
#endif
    return 0;
}

int falcon_video_out_is_fatal(const falcon_video_out_t *v)
{
    if (!v) return 0;
#if !defined(TG_HOST)
    if (!v->mock) return falcon_hw_is_fatal(v->hw);
#endif
    return 0;
}

int falcon_video_out_is_mock(const falcon_video_out_t *v)
{
    return v ? v->mock : 0;
}

void falcon_video_out_close(falcon_video_out_t *v)
{
    if (!v) return;
#if !defined(TG_HOST)
    if (!v->mock && v->hw) falcon_hw_close(v->hw);
#endif
    free(v);
}
