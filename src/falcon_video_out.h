/*
 * falcon_video_out.h — video sink abstraction: the real VC8000D + VIDEO0 path on the goggles
 * (-N selects the mock sink at runtime) and the mock sink for -DTG_HOST host tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_VIDEO_OUT_H
#define FALCON_VIDEO_OUT_H

#include <stddef.h>
#include <stdint.h>

#include "falcon_video_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct falcon_video_out falcon_video_out_t;

typedef struct {
    int initialized;
    uint32_t last_raw_ms;
    uint64_t pts_us;
} falcon_pts_state_t;

uint64_t falcon_pts_next_us(falcon_pts_state_t *s, uint32_t raw_ts_ms);

typedef struct {
    uint64_t submitted;       /* access units accepted by the sink */
    uint64_t bytes;
    uint64_t keyframes;       /* AUs flagged IDR */
    uint64_t rejected;        /* AUs without an Annex-B VCL NAL (mock) or submit failures (hw) */
    uint64_t invalid_aus;     /* mock: AUs missing an Annex-B H.265 VCL NAL */
} falcon_video_out_stats_t;

falcon_video_out_t *falcon_video_out_open(int width, int height, int frames, int null_sink,
                                          char *err, size_t errlen);
int falcon_video_out_submit(falcon_video_out_t *v, const uint8_t *au, size_t len, int idr,
                            uint64_t pts_us);
void falcon_video_out_stats(const falcon_video_out_t *v, falcon_video_out_stats_t *out);
void falcon_video_out_hw_stats(const falcon_video_out_t *v, falcon_hw_stats_t *out);
uint64_t falcon_video_out_displayed(const falcon_video_out_t *v);
uint64_t falcon_video_out_errors(const falcon_video_out_t *v);
uint64_t falcon_video_out_recoveries(const falcon_video_out_t *v);
int falcon_video_out_is_fatal(const falcon_video_out_t *v);
int falcon_video_out_is_mock(const falcon_video_out_t *v);
void falcon_video_out_close(falcon_video_out_t *v);

#ifdef __cplusplus
}
#endif
#endif /* FALCON_VIDEO_OUT_H */
