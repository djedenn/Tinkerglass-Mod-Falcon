/*
 * falcon_video_hw.h — hardware H.265 decode + zero-copy VIDEO0 scan-out for the goggles'
 * Verisilicon VC8000D, using the exact duss HAL call sequence verified in
 * tinkerglass-mod-pcdisplay (hwdec.c / dispout.c, AGPL-3.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_VIDEO_HW_H
#define FALCON_VIDEO_HW_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct falcon_hw falcon_hw_t;

typedef struct {
    uint64_t hw_sub;
    uint64_t dec_out;
    uint64_t disp_push;
    uint64_t disp_pop;
    uint64_t disp_reclaim;
    uint64_t disp_err;
    uint64_t disp_drops;
    uint64_t dec_err;
    uint64_t strm_wait_to;
    uint64_t recoveries;
    uint32_t ret_q;
} falcon_hw_stats_t;

/* Open VIDEO0 (plane 4 on VOP0) and the VC8000D HEVC decoder sized for width x height.
 * Frames smaller than the 1920x1080 panel are scanned out 1:1, centred. NULL on failure. */
falcon_hw_t *falcon_hw_open(int width, int height, int frames);

/* Submit one Annex-B H.265 access unit. Returns 0 when queued to the decoder. */
int falcon_hw_submit(falcon_hw_t *h, const uint8_t *au, size_t len, uint64_t pts_us);

uint64_t falcon_hw_frames_out(const falcon_hw_t *h);
uint64_t falcon_hw_errors(const falcon_hw_t *h);
uint64_t falcon_hw_submitted(const falcon_hw_t *h);
uint64_t falcon_hw_recoveries(const falcon_hw_t *h);
int falcon_hw_is_fatal(const falcon_hw_t *h);
void falcon_hw_get_stats(const falcon_hw_t *h, falcon_hw_stats_t *out);

/* Stops submitting and logs the summary. Decoder/display buffers are retained until process
 * exit (teardown of a VIDEO0 decoder is unsafe on this firmware; same rule as PC Display). */
void falcon_hw_close(falcon_hw_t *h);

#if defined(TG_HOST)
typedef struct {
    int (*push_frame)(void *disp, int8_t plane, void *fb);
    int (*decstrm)(void *vdec, void *req);
} falcon_hw_mock_ops_t;

void falcon_hw_test_set_mock(const falcon_hw_mock_ops_t *ops);
void falcon_hw_test_last_blend(uint8_t *enable, uint8_t *glb_alpha_en, uint32_t *glb_alpha_val,
                               uint8_t *alg, uint8_t *order, uint32_t *pos,
                               int32_t *hoffset, int32_t *voffset);
void *falcon_hw_test_frame_desc(falcon_hw_t *h, int index);
int falcon_hw_test_trigger_frame_full(falcon_hw_t *h, void *desc);
int falcon_hw_test_trigger_pop(falcon_hw_t *h, void *fb);
int falcon_hw_test_trigger_error(falcon_hw_t *h, uint32_t ev);
void falcon_hw_test_wait_idle(falcon_hw_t *h);
void falcon_hw_test_destroy(falcon_hw_t *h);
void falcon_hw_test_trigger_strm_empty(falcon_hw_t *h, int idx);
void falcon_hw_test_mock_stats(unsigned *opens, unsigned *starts, unsigned *stops,
                               unsigned *closes, unsigned *acquires, unsigned *releases);
void falcon_hw_test_set_fail_reopen(int fail);
#endif

#ifdef __cplusplus
}
#endif
#endif /* FALCON_VIDEO_HW_H */
