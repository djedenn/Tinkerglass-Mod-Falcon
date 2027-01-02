/*
 * falcon_video_hw.c — VC8000D H.265 decode + VIDEO0 scan-out. Adapted (direct VIDEO0 path
 * only, no GFX1 panes) from tinkerglass-mod-pcdisplay's bridge/hwdec.c and bridge/dispout.c,
 * whose HAL offsets and call order were verified on the goggles:
 *
 *   duss_hal_device_open("/dev/dji_display", &0, &dev)
 *   duss_hal_display_open(dev, &disp, 0)                VOP0 drives both eyes
 *   duss_hal_display_aquire_plane(disp, 6, &plane)       plane 4 = VIDEO0
 *   duss_hal_display_plane_blending_set(disp, plane, {enable=1, order=0, ...})
 *   duss_hal_display_register_frame_cycle_callback(disp, plane, pop_cb, h)
 *   duss_hal_display_push_frame(disp, plane, fb)         pop_cb when the display is done
 *
 *   /dev/ion0: duss_hal_mem_alloc/map for stream + frame descriptors
 *   /dev/vdec0: duss_hal_device_open(codec=1 HEVC), duss_hal_device_start(pool, stride 256,
 *               no_reorder=1), duss_hal_vdec_decstrm({NULL,strm}) to submit,
 *               duss_hal_vdec_decstrm({frame,NULL}) from our return thread.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_video_hw.h"
#include "tg_contract.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define STRM_DESC_SZ   0x1c8
#define STRM_MEM       0x20
#define STRM_W         0x30
#define STRM_H         0x34
#define STRM_LEN       0x40
#define STRM_PTS       0x1c0

#define FRM_DESC_SZ    0x330
#define FRM_MEM        0x20
#define FRM_FMT        0x28
#define FRM_PTS        0x30
#define FRM_W          0x38
#define FRM_H          0x3c
#define FRM_STRIDE     0x40
#define FRM_LUMA_H     0x4c
#define FRM_VALID_A    0x50
#define FRM_UV_STRIDE  0x5c
#define FRM_UV_OFF     0x60
#define FRM_UV_H       0x68
#define FRM_VALID_B    0x6c
#define FRM_PLANES     0xb0
#define PIXFMT_NV12    2

#define MAX_BUF        24
#define OVERLAY_HELD   32
#define ACQUIRE_MODE   6
#define VIDEO0_PLANE   4
#define PANEL_W        1920
#define PANEL_H        1080

#define U32(p, o) (*(uint32_t *)((uint8_t *)(p) + (o)))
#define U64(p, o) (*(uint64_t *)((uint8_t *)(p) + (o)))
#define PTR(p, o) (*(void **)((uint8_t *)(p) + (o)))

typedef struct { const char *name; void *attach, *detach, *rsv; } hal_dev_t;
typedef int (*pop_cb_t)(void *inst, int8_t plane, void *fb, void *user);

static struct {
    int  (*initialize)(hal_dev_t *tbl);
    int  (*device_open)(const char *name, void *cfg, void **h);
    int  (*device_start)(void *h, void *cfg);
    int  (*device_stop)(void *h, void *cfg);
    int  (*device_close)(void *h);
    int  (*mem_alloc)(void *ion, void **mem, uint32_t size, uint32_t align, uint32_t a5, uint32_t a6);
    int  (*mem_map)(void *mem, void **va);
    int  (*mem_sync)(void *mem, uint32_t dir);
    int  (*mem_free)(void *mem);
    int  (*decstrm)(void *vdec, void *req);
    int  (*display_open)(void *dev, void **disp, uint8_t vop);
    int  (*display_close)(void *dev, void **disp);
    int  (*aquire_plane)(void *disp, uint8_t mode, int8_t *plane);
    int  (*release_plane)(void *disp, int8_t plane);
    int  (*register_frame_cycle_callback)(void *disp, int8_t plane, pop_cb_t cb, void *user);
    int  (*push_frame)(void *disp, int8_t plane, void *fb);
    int  (*blending_set)(void *disp, int8_t plane, void *cfg);
} hal;

static hal_dev_t g_devs[4];
static int g_hal_done;

#if defined(TG_HOST)
static falcon_hw_mock_ops_t g_mock_ops;
static uint8_t g_last_blend_enable, g_last_blend_glb_alpha_en, g_last_blend_alg, g_last_blend_order;
static uint32_t g_last_blend_glb_alpha_val, g_last_blend_pos;
static int32_t g_last_blend_hoffset, g_last_blend_voffset;
static int g_mock_disp_dev, g_mock_disp, g_mock_ion, g_mock_vdec;
static int g_mock_vdec_opens, g_mock_vdec_starts, g_mock_vdec_stops, g_mock_vdec_closes;
static int g_mock_plane_acq, g_mock_plane_rel;
static int g_mock_fail_reopen;

typedef struct { void *va; uint32_t size; } mock_ion_t;

static int mock_initialize(hal_dev_t *tbl) { (void)tbl; return 0; }
static int mock_device_open(const char *name, void *cfg, void **h)
{
    (void)cfg;
    if (strcmp(name, "/dev/dji_display") == 0) *h = &g_mock_disp_dev;
    else if (strcmp(name, "/dev/ion0") == 0) *h = &g_mock_ion;
    else if (strcmp(name, "/dev/vdec0") == 0) {
        if (g_mock_fail_reopen && g_mock_vdec_opens > 0) return -1;
        g_mock_vdec_opens++;
        *h = &g_mock_vdec;
    } else return -1;
    return 0;
}
static int mock_device_start(void *h, void *cfg)
{
    (void)cfg;
    if (h == &g_mock_vdec) g_mock_vdec_starts++;
    return 0;
}
static int mock_device_stop(void *h, void *cfg)
{
    (void)cfg;
    if (h == &g_mock_vdec) g_mock_vdec_stops++;
    return 0;
}
static int mock_device_close(void *h)
{
    if (h == &g_mock_vdec) g_mock_vdec_closes++;
    return 0;
}
static int mock_mem_alloc(void *ion, void **mem, uint32_t size, uint32_t align, uint32_t a5, uint32_t a6)
{
    (void)ion; (void)align; (void)a5; (void)a6;
    mock_ion_t *m = (mock_ion_t *)calloc(1, sizeof *m);
    if (!m) return -1;
    m->va = calloc(1, size ? size : 1);
    if (!m->va) { free(m); return -1; }
    m->size = size;
    *mem = m;
    return 0;
}
static int mock_mem_map(void *mem, void **va)
{
    if (!mem || !va) return -1;
    *va = ((mock_ion_t *)mem)->va;
    return 0;
}
static int mock_mem_sync(void *mem, uint32_t dir) { (void)mem; (void)dir; return 0; }
static int mock_mem_free(void *mem)
{
    if (!mem) return 0;
    mock_ion_t *m = (mock_ion_t *)mem;
    free(m->va);
    free(m);
    return 0;
}
static int mock_decstrm(void *vdec, void *req)
{
    return g_mock_ops.decstrm ? g_mock_ops.decstrm(vdec, req) : 0;
}
static int mock_display_open(void *dev, void **disp, uint8_t vop)
{
    (void)dev; (void)vop;
    *disp = &g_mock_disp;
    return 0;
}
static int mock_display_close(void *dev, void **disp) { (void)dev; if (disp) *disp = NULL; return 0; }
static int mock_aquire_plane(void *disp, uint8_t mode, int8_t *plane)
{
    (void)disp; (void)mode; (void)plane;
    g_mock_plane_acq++;
    return 0;
}
static int mock_release_plane(void *disp, int8_t plane)
{
    (void)disp; (void)plane;
    g_mock_plane_rel++;
    return 0;
}
static int mock_reg_cb(void *disp, int8_t plane, pop_cb_t cb, void *user)
{
    (void)disp; (void)plane; (void)cb; (void)user;
    return 0;
}
static int mock_push_frame(void *disp, int8_t plane, void *fb)
{
    return g_mock_ops.push_frame ? g_mock_ops.push_frame(disp, plane, fb) : 0;
}
#endif

extern void vlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void hlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void hlog(const char *fmt, ...)
{
    char buf[400];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    vlog("%s", buf);
}

#if defined(TG_HOST)
static int mock_blending_set(void *disp, int8_t plane, void *cfg);
#endif

static int load_hal(void)
{
#if defined(TG_HOST)
    hal.initialize = mock_initialize;
    hal.device_open = mock_device_open;
    hal.device_start = mock_device_start;
    hal.device_stop = mock_device_stop;
    hal.device_close = mock_device_close;
    hal.mem_alloc = mock_mem_alloc;
    hal.mem_map = mock_mem_map;
    hal.mem_sync = mock_mem_sync;
    hal.mem_free = mock_mem_free;
    hal.decstrm = mock_decstrm;
    hal.display_open = mock_display_open;
    hal.display_close = mock_display_close;
    hal.aquire_plane = mock_aquire_plane;
    hal.release_plane = mock_release_plane;
    hal.register_frame_cycle_callback = mock_reg_cb;
    hal.push_frame = mock_push_frame;
    hal.blending_set = mock_blending_set;
    (void)g_devs;
    g_hal_done = 1;
    return 0;
#else
    if (g_hal_done) return g_hal_done > 0 ? 0 : -1;
    g_hal_done = -1;
    void *hh = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL);
    void *vc = dlopen("libduml_vcodec.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hh || !vc) { hlog("falcon_hw: dlopen: %s", dlerror()); return -1; }
#define L(lib, f, n) do { *(void **)&hal.f = dlsym(lib, n); \
        if (!hal.f) { hlog("falcon_hw: missing %s", n); return -1; } } while (0)
    L(hh, initialize, "duss_hal_initialize");
    L(hh, device_open, "duss_hal_device_open");
    L(hh, device_start, "duss_hal_device_start");
    L(hh, device_stop, "duss_hal_device_stop");
    L(hh, device_close, "duss_hal_device_close");
    L(hh, mem_alloc, "duss_hal_mem_alloc");
    L(hh, mem_map, "duss_hal_mem_map");
    L(hh, mem_sync, "duss_hal_mem_sync");
    L(hh, mem_free, "duss_hal_mem_free");
    L(vc, decstrm, "duss_hal_vdec_decstrm");
    L(hh, display_open, "duss_hal_display_open");
    L(hh, display_close, "duss_hal_display_close");
    L(hh, aquire_plane, "duss_hal_display_aquire_plane");
    L(hh, release_plane, "duss_hal_display_release_plane");
    L(hh, register_frame_cycle_callback, "duss_hal_display_register_frame_cycle_callback");
    L(hh, push_frame, "duss_hal_display_push_frame");
    L(hh, blending_set, "duss_hal_display_plane_blending_set");
#undef L
    void *av = dlsym(vc, "duss_hal_attach_vdec"), *dv = dlsym(vc, "duss_hal_detach_vdec");
    void *ai = dlsym(hh, "duss_hal_attach_ion_mem"), *di = dlsym(hh, "duss_hal_detach_ion_mem");
    if (!ai) ai = dlsym(RTLD_DEFAULT, "duss_hal_attach_ion_mem");
    if (!di) di = dlsym(RTLD_DEFAULT, "duss_hal_detach_ion_mem");
    void *ad = dlsym(hh, "duss_hal_attach_disp"), *dd = dlsym(hh, "duss_hal_detach_disp");
    if (!av || !dv || !ai || !di || !ad || !dd) { hlog("falcon_hw: attach/detach symbols missing"); return -1; }
    memset(g_devs, 0, sizeof g_devs);
    g_devs[0] = (hal_dev_t){ "/dev/vdec0", av, dv, NULL };
    g_devs[1] = (hal_dev_t){ "/dev/ion0", ai, di, NULL };
    g_devs[2] = (hal_dev_t){ "/dev/dji_display", ad, dd, NULL };
    int r = hal.initialize(g_devs);
    if (r != 0) { hlog("falcon_hw: duss_hal_initialize: %d", r); return -1; }
    g_hal_done = 1;
    return 0;
#endif
}

typedef struct __attribute__((packed)) {
    uint32_t codec, one;
    void *strm_empty_cb, *frame_start_cb, *frame_full_cb, *error_cb;
    void *user[4];
    uint8_t pad[0x50 - 72];
} vdec_open_cfg_t;

typedef struct { void **frames, **strms; uint32_t nframes, nstrm; } vdec_pool_t;

typedef struct __attribute__((packed)) {
    uint64_t z0, z1;
    vdec_pool_t *pool;         /* 0x10 */
    uint32_t scale_w, scale_h; /* 0x18 / 0x1c */
    uint32_t stride_align;     /* 0x20 */
    uint32_t flag24;           /* 0x24 */
    uint8_t  no_reorder;       /* 0x28 */
    uint8_t  pad29[3];
    uint32_t val2c;            /* 0x2c */
} vdec_start_cfg_t;

/* duss_hal_display_plane_blending_set config (test_disp "blending"; without it VIDEO0 stays
 * disabled and every pushed frame is silently dropped). */
typedef struct __attribute__((packed)) {
    uint8_t  enable;
    uint8_t  glb_alpha_en;
    uint8_t  pre_blend;
    uint8_t  _pad0;
    uint32_t glb_alpha_val;
    uint8_t  alg;
    uint8_t  order;
    uint8_t  _pad1[2];
    uint32_t pos;
    int32_t  hoffset;
    int32_t  voffset;
} disp_blend_t;

#if defined(TG_HOST)
static int mock_blending_set(void *disp, int8_t plane, void *cfg)
{
    (void)disp; (void)plane;
    const disp_blend_t *b = (const disp_blend_t *)cfg;
    g_last_blend_enable = b->enable;
    g_last_blend_glb_alpha_en = b->glb_alpha_en;
    g_last_blend_glb_alpha_val = b->glb_alpha_val;
    g_last_blend_alg = b->alg;
    g_last_blend_order = b->order;
    g_last_blend_pos = b->pos;
    g_last_blend_hoffset = b->hoffset;
    g_last_blend_voffset = b->voffset;
    return 0;
}
#endif

struct falcon_hw {
    void *ion, *vdec;
    vdec_pool_t pool;
    void *strm[MAX_BUF], *frame[MAX_BUF];
    void *strm_va[MAX_BUF], *frame_va[MAX_BUF];
    int strm_busy[MAX_BUF];
    int nstrm, nframe;
    uint32_t strm_size, frame_size;
    int w, h, stride;
    int sync_dir;
    pthread_mutex_t mu;
    pthread_cond_t strm_cv, ret_cv, callbacks_cv;
    void *ret_q[MAX_BUF * 4];
    int ret_n, returning;
    int callbacks_active;
    int ret_thread_started;
    int ret_exit;
    int recovering;
    int stalled;
    int reopen_cancelled;
    int rec_done, rec_ok;
    unsigned recoveries;
    unsigned stall_streak;
    unsigned strm_wait_ms;
    void *retired_desc[4 * MAX_BUF];
    int retired_n;
    pthread_t ret_thread;
    atomic_int stop;
    uint64_t last_submitted_pts, last_output_pts;
    int last_frame_pending;

    /* VIDEO0 scan-out */
    void *disp_dev, *disp;
    int8_t disp_plane;
    pthread_mutex_t disp_mu;
    pthread_mutex_t push_mu;
    uint32_t disp_seq;
    struct { void *fb; uint32_t seq; uint8_t pend; } held[OVERLAY_HELD];

    atomic_uint_fast64_t submitted;
    atomic_uint_fast64_t dec_out;
    atomic_uint_fast64_t frames_out;
    atomic_uint_fast64_t disp_pushed;
    atomic_uint_fast64_t disp_popped;
    atomic_uint_fast64_t disp_reclaimed;
    atomic_uint_fast64_t disp_errors;
    atomic_uint_fast64_t disp_drops;
    atomic_uint_fast64_t dec_errors;
    atomic_uint_fast64_t strm_wait_to;
    atomic_uint_fast64_t output_skips;
};

static int align_up(int v, int a) { return (v + a - 1) / a * a; }

static void queue_return(falcon_hw_t *d, void *desc)
{
    pthread_mutex_lock(&d->mu);
    if (d->ret_n < (int)(sizeof d->ret_q / sizeof d->ret_q[0])) {
        d->ret_q[d->ret_n++] = desc;
    } else {
        hlog("falcon_hw: return queue overflow (cap %zu); frame %p dropped",
             sizeof d->ret_q / sizeof d->ret_q[0], desc);
    }
    pthread_cond_signal(&d->ret_cv);
    pthread_mutex_unlock(&d->mu);
}

static int cb_strm_empty(void *user, void *desc)
{
    falcon_hw_t *d = (falcon_hw_t *)user;
    pthread_mutex_lock(&d->mu);
    if (!d->recovering) {
        for (int i = 0; i < d->nstrm; i++)
            if (d->strm[i] == desc) { d->strm_busy[i] = 0; break; }
    }
    pthread_cond_signal(&d->strm_cv);
    pthread_cond_broadcast(&d->callbacks_cv);
    pthread_mutex_unlock(&d->mu);
    return 0;
}

static int cb_frame_start(void *user, void *desc) { (void)user; (void)desc; return 0; }

/* Frame-cycle callback: the display is done with fb. The display queue is FIFO, so any older
 * frame still held for this VOP was dropped by the display and is reclaimed here (otherwise
 * dropped frames leak decoder buffers until the decoder starves). */
static int on_pop(void *inst, int8_t plane, void *fb, void *user)
{
    (void)inst; (void)plane;
    falcon_hw_t *d = (falcon_hw_t *)user;
    if (!fb) return 0;
    void *rel[OVERLAY_HELD + 1];
    int nrel = 0;
    pthread_mutex_lock(&d->disp_mu);
    atomic_fetch_add(&d->disp_popped, 1);
    int me = -1;
    for (int i = 0; i < OVERLAY_HELD; i++)
        if (d->held[i].fb == fb && d->held[i].pend) { me = i; break; }
    if (me >= 0) {
        uint32_t seq = d->held[me].seq;
        for (int i = 0; i < OVERLAY_HELD; i++) {
            if (!d->held[i].fb || !d->held[i].pend) continue;
            if (i != me && (int32_t)(d->held[i].seq - seq) >= 0) continue;
            d->held[i].pend = 0;
            if (i != me) atomic_fetch_add(&d->disp_reclaimed, 1);
            rel[nrel++] = d->held[i].fb;
            d->held[i].fb = NULL;
        }
    }
    pthread_mutex_unlock(&d->disp_mu);
    for (int i = 0; i < nrel; i++) queue_return(d, rel[i]);
    return 0;
}

/* Returns 0 when the display took ownership (on_pop returns it to the decoder),
 * -2 when rejected with -1001, -1 on other display errors. */
static int disp_push(falcon_hw_t *d, void *fb)
{
    pthread_mutex_lock(&d->push_mu);
    /* Display timestamp (duss_frame_buffer +0x30, us); default to 0 (immediate present)
     * so stale/post-reconnect PTS jumps cannot trigger VOP -1001 timestamp rejection.
     * Override with TG_DISP_TS=keep | zero | now. */
    static int ts_mode = -1;
    if (ts_mode < 0) {
        const char *e = getenv("TG_DISP_TS");
        ts_mode = !e ? 1 : !strcmp(e, "keep") ? 0 : !strcmp(e, "now") ? 2 : 1;
        hlog("falcon_hw: display timestamp mode %s",
             ts_mode == 1 ? "zero" : ts_mode == 2 ? "now" : "keep");
    }
    if (ts_mode == 1) {
        U64(fb, FRM_PTS) = 0;
    } else if (ts_mode == 2) {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        U64(fb, FRM_PTS) = (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
    }

    int slot = -1;
    pthread_mutex_lock(&d->disp_mu);
    for (int i = 0; i < OVERLAY_HELD; i++) if (!d->held[i].fb) { slot = i; break; }
    if (slot >= 0) {
        d->held[slot].fb = fb;
        d->held[slot].seq = d->disp_seq++;
        d->held[slot].pend = 1;
    }
    pthread_mutex_unlock(&d->disp_mu);
    if (slot < 0) {
        atomic_fetch_add(&d->disp_errors, 1);
        pthread_mutex_unlock(&d->push_mu);
        return -1;
    }
    int r = hal.push_frame(d->disp, d->disp_plane, fb);
#if !defined(TG_HOST)
    if (r == -1001) {
        /* Transient VOP queue-full / cycle collision right after reconnect: retry once. */
        usleep(1000);
        r = hal.push_frame(d->disp, d->disp_plane, fb);
    }
#endif
    if (r != 0) {
        pthread_mutex_lock(&d->disp_mu);
        if (d->held[slot].fb == fb) {
            d->held[slot].fb = NULL;
            d->held[slot].pend = 0;
        }
        pthread_mutex_unlock(&d->disp_mu);
        uint64_t errs = (uint64_t)atomic_fetch_add(&d->disp_errors, 1);
        if (errs < 20 || (errs % 1000) == 0)
            hlog("falcon_hw: push_frame plane %d: %d (err #%llu)",
                 d->disp_plane, r, (unsigned long long)(errs + 1));
        pthread_mutex_unlock(&d->push_mu);
        return r == -1001 ? -2 : -1;
    }
    uint64_t pushed = (uint64_t)atomic_fetch_add(&d->disp_pushed, 1) + 1;
    if (pushed == 1) hlog("falcon_hw: first frame pushed to VIDEO0 plane %d", d->disp_plane);
    pthread_mutex_unlock(&d->push_mu);
    return 0;
}

static int frame_full(falcon_hw_t *d, void *desc)
{
    if (U32(desc, FRM_VALID_A) == 0 || U32(desc, FRM_VALID_B) == 0) {   /* empty hand-back */
        queue_return(d, desc);
        return 0;
    }
    int idx = -1;
    for (int i = 0; i < d->nframe; i++) if (d->frame[i] == desc) { idx = i; break; }
    if (idx < 0) { hlog("falcon_hw: unknown frame desc %p", desc); return 0; }
    if (d->sync_dir >= 0) (void)hal.mem_sync(PTR(desc, FRM_MEM), (uint32_t)d->sync_dir);
    uint64_t dec_n = (uint64_t)atomic_fetch_add(&d->dec_out, 1);
    int w = (int)U32(desc, FRM_W), h = (int)U32(desc, FRM_H);
    int stride = (int)U32(desc, FRM_STRIDE), uvoff = (int)U32(desc, FRM_UV_OFF);
    uint64_t orig_pts = U64(desc, FRM_PTS);
    if (dec_n == 0)
        hlog("falcon_hw: first decoded frame fmt=%u %dx%d stride=%d uvoff=%d pts=%llu",
             U32(desc, FRM_FMT), w, h, stride, uvoff, (unsigned long long)orig_pts);
    int valid_desc = (U32(desc, FRM_FMT) == PIXFMT_NV12 &&
                      U32(desc, FRM_PLANES) == 2u &&
                      w == d->w && h == d->h &&
                      stride >= w &&
                      (int64_t)uvoff >= (int64_t)stride * h &&
                      (int64_t)uvoff + (int64_t)stride * ((h + 1LL) / 2) <= (int64_t)d->frame_size &&
                      d->frame_va[idx] != NULL);
    if (valid_desc) {
        if (disp_push(d, desc) == 0) {
            atomic_fetch_add(&d->frames_out, 1);
            pthread_mutex_lock(&d->mu);
            d->last_output_pts = orig_pts;
            if (d->last_output_pts == d->last_submitted_pts) d->last_frame_pending = 0;
            pthread_mutex_unlock(&d->mu);
            return 0;
        }
        atomic_fetch_add(&d->disp_drops, 1); /* rejected display frame returns immediately */
    } else {
        atomic_fetch_add(&d->output_skips, 1);
    }
    queue_return(d, desc);
    return 0;
}

static int cb_frame_full(void *user, void *desc)
{
    falcon_hw_t *d = (falcon_hw_t *)user;
    pthread_mutex_lock(&d->mu);
    if (atomic_load(&d->stop) || d->recovering) { pthread_mutex_unlock(&d->mu); return 0; }
    d->callbacks_active++;
    pthread_mutex_unlock(&d->mu);
    int r = frame_full(d, desc);
    pthread_mutex_lock(&d->mu);
    d->callbacks_active--;
    pthread_cond_broadcast(&d->callbacks_cv);
    pthread_mutex_unlock(&d->mu);
    return r;
}

static int cb_error(void *user, void *desc, uint32_t ev)
{
    falcon_hw_t *d = (falcon_hw_t *)user;
    uint64_t errs = (uint64_t)atomic_fetch_add(&d->dec_errors, 1);
    if (errs < 20) hlog("falcon_hw: decoder error event %u (desc %p)", ev, desc);
    return 0;
}

static int give_frame(falcon_hw_t *d, void *frame)
{
    void *req[2] = { frame, NULL };
    return hal.decstrm(d->vdec, req);
}

static void *return_thread(void *arg)
{
    falcon_hw_t *d = (falcon_hw_t *)arg;
    for (;;) {
        pthread_mutex_lock(&d->mu);
        while (!d->ret_n && !atomic_load(&d->stop) && !d->ret_exit)
            pthread_cond_wait(&d->ret_cv, &d->mu);
        if ((atomic_load(&d->stop) || d->ret_exit) && d->ret_n == 0) {
            pthread_mutex_unlock(&d->mu);
            break;
        }
        if (atomic_load(&d->stop) || d->ret_exit) {
            /* Drain queued frames back to the decoder before stopping the reaper. */
            void *f0 = d->ret_q[--d->ret_n];
            pthread_mutex_unlock(&d->mu);
            (void)give_frame(d, f0);
            continue;
        }
        void *f = d->ret_q[--d->ret_n];
        d->returning = 1;
        pthread_mutex_unlock(&d->mu);
        int r = give_frame(d, f);
        if (r != 0) hlog("falcon_hw: return frame: %d", r);
        pthread_mutex_lock(&d->mu);
        d->returning = 0;
        pthread_cond_broadcast(&d->callbacks_cv);
        pthread_mutex_unlock(&d->mu);
    }
    return NULL;
}

static int start_return_thread(falcon_hw_t *d)
{
    pthread_mutex_lock(&d->mu);
    d->ret_exit = 0;
    pthread_mutex_unlock(&d->mu);
    int r = pthread_create(&d->ret_thread, NULL, return_thread, d);
    if (r == 0) {
        d->ret_thread_started = 1;
    }
    return r;
}

/* Reclaim every frame still held for VIDEO0 scan-out by queueing it back to the decoder.
 * Used during stall recovery: a display callback lost (or a decoder starved of output
 * buffers) is fixed without touching decoder hardware or plane ownership. */
static void reclaim_all_held(falcon_hw_t *d)
{
    void *rel[OVERLAY_HELD];
    int n = 0;
    pthread_mutex_lock(&d->disp_mu);
    for (int i = 0; i < OVERLAY_HELD; i++) {
        if (!d->held[i].fb) continue;
        rel[n++] = d->held[i].fb;
        d->held[i].fb = NULL;
        d->held[i].pend = 0;
    }
    pthread_mutex_unlock(&d->disp_mu);
    for (int i = 0; i < n; i++) queue_return(d, rel[i]);
    if (n > 0) hlog("falcon_hw: reclaimed %d display-held frame(s) from VIDEO0 queue", n);
}

static int any_stream_free(falcon_hw_t *d)
{
    int free_found = 0;
    pthread_mutex_lock(&d->mu);
    for (int i = 0; i < d->nstrm; i++) if (!d->strm_busy[i]) { free_found = 1; break; }
    pthread_mutex_unlock(&d->mu);
    return free_found;
}

/* Allocate a fresh decoder session (stream + frame descriptors on the existing ION
 * device, open /dev/vdec0, start HEVC decoder, hand frame buffers to it). Runs from
 * the recovery thread only; VIDEO0 display ownership is never touched. */
static int hw_open_decoder_device(falcon_hw_t *d)
{
    memset(d->strm, 0, sizeof d->strm);
    memset(d->frame, 0, sizeof d->frame);
    memset(d->strm_va, 0, sizeof d->strm_va);
    memset(d->frame_va, 0, sizeof d->frame_va);
    memset(d->strm_busy, 0, sizeof d->strm_busy);

    for (int i = 0; i < d->nstrm; i++) {
        void *s = calloc(1, STRM_DESC_SZ);
        if (!s) return -1;
        if (hal.mem_alloc(d->ion, (void **)((uint8_t *)s + STRM_MEM), d->strm_size, 0x80, 0, 0) != 0) {
            free(s);
            return -1;
        }
        U32(s, STRM_W) = (uint32_t)d->w;
        U32(s, STRM_H) = (uint32_t)d->h;
        if (hal.mem_map(PTR(s, STRM_MEM), &d->strm_va[i]) != 0 || !d->strm_va[i]) {
            d->strm[i] = s;
            return -1;
        }
        d->strm[i] = s;
    }
    for (int i = 0; i < d->nframe; i++) {
        void *f = calloc(1, FRM_DESC_SZ);
        if (!f) return -1;
        if (hal.mem_alloc(d->ion, (void **)((uint8_t *)f + FRM_MEM), d->frame_size, 0x80, 0, 0) != 0) {
            free(f);
            return -1;
        }
        U32(f, FRM_FMT) = PIXFMT_NV12;
        U32(f, FRM_W) = (uint32_t)d->w;
        U32(f, FRM_H) = (uint32_t)d->h;
        U32(f, FRM_STRIDE) = (uint32_t)d->stride;
        U32(f, 0x44) = 0;
        U32(f, FRM_LUMA_H) = (uint32_t)d->h;
        U32(f, FRM_UV_STRIDE) = (uint32_t)d->stride;
        U32(f, FRM_UV_OFF) = (uint32_t)(d->h * d->stride);
        U32(f, FRM_UV_H) = (uint32_t)(d->h / 2);
        U32(f, FRM_PLANES) = 2;
        if (hal.mem_map(PTR(f, FRM_MEM), &d->frame_va[i]) != 0 || !d->frame_va[i]) {
            d->frame[i] = f;
            return -1;
        }
        d->frame[i] = f;
    }
    d->pool = (vdec_pool_t){ d->frame, d->strm, (uint32_t)d->nframe, (uint32_t)d->nstrm };

    vdec_open_cfg_t oc;
    memset(&oc, 0, sizeof oc);
    oc.codec = 1;
    oc.one = 1;
    oc.strm_empty_cb = (void *)cb_strm_empty;
    oc.frame_start_cb = (void *)cb_frame_start;
    oc.frame_full_cb = (void *)cb_frame_full;
    oc.error_cb = (void *)cb_error;
    for (int i = 0; i < 4; i++) oc.user[i] = d;
    if (hal.device_open("/dev/vdec0", &oc, &d->vdec) != 0) {
        d->vdec = NULL;
        return -1;
    }
    vdec_start_cfg_t sc;
    memset(&sc, 0, sizeof sc);
    sc.pool = &d->pool;
    sc.stride_align = 256;
    sc.no_reorder = 1;
    if (hal.device_start(d->vdec, &sc) != 0) return -1;
    for (int i = 0; i < d->nframe; i++) {
        if (give_frame(d, d->frame[i]) != 0) return -1;
    }
    return 0;
}

static void *hw_reopen_thread(void *arg)
{
    falcon_hw_t *d = (falcon_hw_t *)arg;
    uint32_t zero = 0;
    int ok = 0;
    if (d->vdec) {
        (void)hal.device_stop(d->vdec, &zero);
        (void)hal.device_close(d->vdec);
        d->vdec = NULL;
    }
    /* Never free the old decoder's ION memory/descriptors: the wedged HAL may still
     * reference them. Retain them until process exit (host mock frees them in destroy). */
    for (int i = 0; i < MAX_BUF; i++) {
        if (i < d->nstrm && d->strm[i]) {
            if (d->retired_n < (int)(sizeof d->retired_desc / sizeof d->retired_desc[0]))
                d->retired_desc[d->retired_n++] = d->strm[i];
            d->strm[i] = NULL;
            d->strm_va[i] = NULL;
        }
        if (i < d->nframe && d->frame[i]) {
            if (d->retired_n < (int)(sizeof d->retired_desc / sizeof d->retired_desc[0]))
                d->retired_desc[d->retired_n++] = d->frame[i];
            d->frame[i] = NULL;
            d->frame_va[i] = NULL;
        }
    }
    pthread_mutex_lock(&d->mu);
    int cancelled = d->reopen_cancelled;
    pthread_mutex_unlock(&d->mu);
    if (!cancelled && hw_open_decoder_device(d) == 0) {
        pthread_mutex_lock(&d->mu);
        if (d->reopen_cancelled) {
            pthread_mutex_unlock(&d->mu);
            if (d->vdec) {
                (void)hal.device_stop(d->vdec, &zero);
                (void)hal.device_close(d->vdec);
                d->vdec = NULL;
            }
            ok = 0;
        } else {
            pthread_mutex_unlock(&d->mu);
            ok = 1;
        }
    }
    pthread_mutex_lock(&d->mu);
    d->rec_done = 1;
    d->rec_ok = ok;
    pthread_cond_broadcast(&d->callbacks_cv);
    pthread_mutex_unlock(&d->mu);
    return NULL;
}

/* Bounded automatic recovery after repeated "no free stream buffer" timeouts.
 *  Phase 1: reclaim display-held frames and wait up to ~160 ms for decoder progress.
 *  Phase 2: reopen /dev/vdec0 with fresh ION buffers on the SAME VIDEO0 plane/display
 *           (plane ownership is never released or re-acquired), bounded to ~1.2 s.
 * Returns 0 when recovered; -1 when the decoder is declared stalled/fatal. */
static int falcon_hw_try_recover(falcon_hw_t *d)
{
    pthread_mutex_lock(&d->mu);
    if (d->recovering || d->stalled) { pthread_mutex_unlock(&d->mu); return -1; }
    d->recovering = 1;
    uint64_t out_before = (uint64_t)atomic_load(&d->dec_out);
    pthread_mutex_unlock(&d->mu);
    hlog("falcon_hw: decoder stall detected (strm_wait_to=%llu) -> recovery",
         (unsigned long long)atomic_load(&d->strm_wait_to));

    /* Phase 1: return every frame still held for VIDEO0 scan-out. */
    reclaim_all_held(d);
    for (int i = 0; i < 16; i++) {
        usleep(10000);
        if (any_stream_free(d) || (uint64_t)atomic_load(&d->dec_out) != out_before) break;
    }
    if (any_stream_free(d) || (uint64_t)atomic_load(&d->dec_out) != out_before) {
        d->recoveries++;
        d->stall_streak = 0;
        pthread_mutex_lock(&d->mu);
        d->recovering = 0;
        pthread_mutex_unlock(&d->mu);
        hlog("falcon_hw: recovered by draining display-held frames (recoveries=%u)", d->recoveries);
        return 0;
    }

    /* Phase 2: stop the return thread, then reopen the decoder in a bounded helper. */
    int had_ret = 0;
    pthread_mutex_lock(&d->mu);
    had_ret = d->ret_thread_started;
    if (had_ret) {
        d->ret_exit = 1;
        pthread_cond_broadcast(&d->ret_cv);
    }
    pthread_mutex_unlock(&d->mu);
    if (had_ret) {
        pthread_join(d->ret_thread, NULL);
        d->ret_thread_started = 0;
    }
    /* Wait briefly for any in-flight frame_full callback/return to exit before reopening vdec0. */
    struct timespec cb_dl;
    clock_gettime(CLOCK_REALTIME, &cb_dl);
    cb_dl.tv_nsec += 200000000L;
    while (cb_dl.tv_nsec >= 1000000000L) { cb_dl.tv_sec++; cb_dl.tv_nsec -= 1000000000L; }
    pthread_mutex_lock(&d->mu);
    while (d->callbacks_active > 0 || d->returning) {
        if (pthread_cond_timedwait(&d->callbacks_cv, &d->mu, &cb_dl) != 0) break;
    }
    d->reopen_cancelled = 0;
    d->rec_done = 0;
    d->rec_ok = 0;
    pthread_mutex_unlock(&d->mu);
    pthread_t rt;
    if (pthread_create(&rt, NULL, hw_reopen_thread, d) != 0) {
        pthread_mutex_lock(&d->mu);
        d->stalled = 1;
        d->stall_streak = 0;
        pthread_mutex_unlock(&d->mu);
        hlog("falcon_hw: reopen thread creation failed -> decoder fatal");
        return -1;
    }
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_nsec += 1200000000L;
    while (dl.tv_nsec >= 1000000000L) { dl.tv_sec++; dl.tv_nsec -= 1000000000L; }
    pthread_mutex_lock(&d->mu);
    while (!d->rec_done) {
        if (pthread_cond_timedwait(&d->callbacks_cv, &d->mu, &dl) != 0) break;
    }
    int done = d->rec_done;
    int ok = d->rec_ok;
    if (!done) d->reopen_cancelled = 1;
    pthread_mutex_unlock(&d->mu);
    if (done) pthread_join(rt, NULL);
    else pthread_detach(rt);

    if (done && ok) {
        int tr = start_return_thread(d);
        d->recoveries++;
        d->stall_streak = 0;
        pthread_mutex_lock(&d->mu);
        d->recovering = 0;
        d->stalled = 0;
        pthread_mutex_unlock(&d->mu);
        hlog("falcon_hw: VC8000D reopened on existing VIDEO0 plane (recoveries=%u, return_thread=%d)",
             d->recoveries, tr == 0);
        return tr == 0 ? 0 : -1;
    }
    pthread_mutex_lock(&d->mu);
    d->stalled = 1;
    d->stall_streak = 0;
    pthread_mutex_unlock(&d->mu);
    hlog("falcon_hw: VC8000D reopen %s -> decoder stalled (request clean receiver exit)",
         done ? "failed" : "timed out");
    return -1;
}

falcon_hw_t *falcon_hw_open(int width, int height, int frames)
{
    if (load_hal() < 0) return NULL;
    if (width <= 0 || height <= 0 || width > PANEL_W || height > PANEL_H) {
        hlog("falcon_hw: rejecting %dx%d (VIDEO0 panel max is %dx%d)", width, height, PANEL_W, PANEL_H);
        return NULL;
    }
    falcon_hw_t *d = (falcon_hw_t *)calloc(1, sizeof(*d));
    if (!d) return NULL;
    atomic_init(&d->stop, 0);
    atomic_init(&d->submitted, 0);
    atomic_init(&d->dec_out, 0);
    atomic_init(&d->frames_out, 0);
    atomic_init(&d->disp_pushed, 0);
    atomic_init(&d->disp_popped, 0);
    atomic_init(&d->disp_reclaimed, 0);
    atomic_init(&d->disp_errors, 0);
    atomic_init(&d->disp_drops, 0);
    atomic_init(&d->dec_errors, 0);
    atomic_init(&d->strm_wait_to, 0);
    atomic_init(&d->output_skips, 0);
    pthread_mutex_init(&d->mu, NULL);
    pthread_mutex_init(&d->disp_mu, NULL);
    pthread_mutex_init(&d->push_mu, NULL);
    pthread_cond_init(&d->strm_cv, NULL);
    pthread_cond_init(&d->ret_cv, NULL);
    pthread_cond_init(&d->callbacks_cv, NULL);
    d->disp_plane = -1;
    d->w = width; d->h = height;
    d->sync_dir = -1;
    d->nstrm = 8;
    d->nframe = frames < 4 ? 4 : frames > MAX_BUF ? MAX_BUF : frames;
    d->strm_size = 1u << 20;
    d->strm_wait_ms = 200;
    {
        const char *ew = getenv("FALCON_HW_STRM_WAIT_MS");
        if (ew && *ew) {
            long v = strtol(ew, NULL, 10);
            if (v >= 1 && v <= 5000) d->strm_wait_ms = (unsigned)v;
        }
    }

    int cb_registered = 0;
    int blend_enabled = 0;
    int ion_started = 0;
    int vdec_started = 0;

    /* 1) VIDEO0 plane ownership first, before the decoder (whose teardown is unsafe). */
    uint32_t zero = 0;
    int r = hal.device_open("/dev/dji_display", &zero, &d->disp_dev);
    if (r != 0) { hlog("falcon_hw: open /dev/dji_display: %d", r); goto fail; }
    r = hal.display_open(d->disp_dev, &d->disp, 0);
    if (r != 0) { hlog("falcon_hw: display_open(vop 0): %d", r); goto fail; }
    int8_t plane = (int8_t)VIDEO0_PLANE;
    r = hal.aquire_plane(d->disp, ACQUIRE_MODE, &plane);
    if (r != 0 || plane != VIDEO0_PLANE) {
        hlog("falcon_hw: acquire VIDEO0 plane %d: %d (got %d; in use?)", VIDEO0_PLANE, r, (int)plane);
        goto fail;
    }
    d->disp_plane = plane;
    disp_blend_t b = { .enable = 1, .glb_alpha_en = 1, .pre_blend = 0,
                       .glb_alpha_val = 255, .alg = 0, .order = 0, .pos = 0 };
    int need_center = width <= PANEL_W && height <= PANEL_H && (width != PANEL_W || height != PANEL_H);
    if (need_center) {
        b.hoffset = ((PANEL_W - width) / 2) & ~1;
        b.voffset = ((PANEL_H - height) / 2) & ~1;
    }
    r = hal.blending_set(d->disp, d->disp_plane, &b);
    if (r != 0) {
        hlog("falcon_hw: blending_set plane %d: %d", d->disp_plane, r);
        goto fail;
    }
    blend_enabled = 1;
    r = hal.register_frame_cycle_callback(d->disp, d->disp_plane, on_pop, d);
    if (r != 0) { hlog("falcon_hw: frame-cycle callback: %d", r); goto fail; }
    cb_registered = 1;
    if (need_center)
        hlog("falcon_hw: %dx%d stream shown 1:1 centred at +%d+%d on VIDEO0", width, height,
             b.hoffset, b.voffset);

    /* 2) ION + VC8000D HEVC decoder. */
    r = hal.device_open("/dev/ion0", &zero, &d->ion);
    if (r == 0) {
        r = hal.device_start(d->ion, &zero);
        if (r == 0) ion_started = 1;
    }
    if (r != 0) { hlog("falcon_hw: ion0 open/start: %d", r); goto fail; }

    vdec_open_cfg_t oc;
    memset(&oc, 0, sizeof oc);
    oc.codec = 1;             /* 1 = H.265 / HEVC */
    oc.one = 1;
    oc.strm_empty_cb = (void *)cb_strm_empty;
    oc.frame_start_cb = (void *)cb_frame_start;
    oc.frame_full_cb = (void *)cb_frame_full;
    oc.error_cb = (void *)cb_error;
    for (int i = 0; i < 4; i++) oc.user[i] = d;
    r = hal.device_open("/dev/vdec0", &oc, &d->vdec);
    if (r != 0) { hlog("falcon_hw: vdec0 open: %d", r); goto fail; }

    const int align = 256;    /* VIDEO0 rejects NV12 strides that are not 256-aligned */
    int w16 = align_up(width, 16), h16 = align_up(height, 16);
    d->stride = align_up(w16, align);
    long pg = sysconf(_SC_PAGESIZE);
    uint32_t fsize = (uint32_t)align_up((int)(1.5 * d->stride * h16) + (int)pg, (int)pg);
    d->frame_size = fsize;

    for (int i = 0; i < d->nstrm; i++) {
        void *s = calloc(1, STRM_DESC_SZ);
        if (!s || hal.mem_alloc(d->ion, (void **)((uint8_t *)s + STRM_MEM), d->strm_size, 0x80, 0, 0) != 0) {
            hlog("falcon_hw: stream buffer %d alloc failed", i);
            free(s);
            goto fail;
        }
        U32(s, STRM_W) = (uint32_t)width; U32(s, STRM_H) = (uint32_t)height;
        r = hal.mem_map(PTR(s, STRM_MEM), &d->strm_va[i]);
        if (r != 0 || !d->strm_va[i]) {
            hlog("falcon_hw: stream buffer %d map: %d", i, r);
            d->strm[i] = s;
            goto fail;
        }
        d->strm[i] = s;
    }
    for (int i = 0; i < d->nframe; i++) {
        void *f = calloc(1, FRM_DESC_SZ);
        if (!f || hal.mem_alloc(d->ion, (void **)((uint8_t *)f + FRM_MEM), fsize, 0x80, 0, 0) != 0) {
            hlog("falcon_hw: frame buffer %d alloc failed (%u B)", i, fsize);
            free(f);
            goto fail;
        }
        U32(f, FRM_FMT) = PIXFMT_NV12;
        U32(f, FRM_W) = (uint32_t)width; U32(f, FRM_H) = (uint32_t)height;
        U32(f, FRM_STRIDE) = (uint32_t)d->stride; U32(f, 0x44) = 0;
        U32(f, FRM_LUMA_H) = (uint32_t)height;
        U32(f, FRM_UV_STRIDE) = (uint32_t)d->stride;
        U32(f, FRM_UV_OFF) = (uint32_t)(height * d->stride);
        U32(f, FRM_UV_H) = (uint32_t)(height / 2);
        U32(f, FRM_PLANES) = 2;
        r = hal.mem_map(PTR(f, FRM_MEM), &d->frame_va[i]);
        if (r != 0 || !d->frame_va[i]) {
            hlog("falcon_hw: frame buffer %d map: %d", i, r);
            d->frame[i] = f;
            goto fail;
        }
        d->frame[i] = f;
    }
    d->pool = (vdec_pool_t){ d->frame, d->strm, (uint32_t)d->nframe, (uint32_t)d->nstrm };
    vdec_start_cfg_t sc;
    memset(&sc, 0, sizeof sc);
    sc.pool = &d->pool;
    sc.stride_align = align;
    sc.no_reorder = 1;        /* output each picture immediately (no B-frames) */
    r = hal.device_start(d->vdec, &sc);
    if (r != 0) { hlog("falcon_hw: vdec0 start: %d", r); goto fail; }
    vdec_started = 1;
    for (int i = 0; i < d->nframe; i++) {
        r = give_frame(d, d->frame[i]);
        if (r != 0) { hlog("falcon_hw: give frame %d: %d", i, r); goto fail; }
    }
    r = start_return_thread(d);
    if (r != 0) { hlog("falcon_hw: return thread creation failed: %d", r); goto fail; }
    hlog("falcon_hw: VC8000D HEVC %dx%d ready (stride %d, %dx%u B frames, %dx1 MiB streams, VIDEO0 plane %d)",
         width, height, d->stride, d->nframe, fsize, d->nstrm, d->disp_plane);
    return d;

fail:
    if (d->disp && d->disp_plane >= 0) {
        if (cb_registered) (void)hal.register_frame_cycle_callback(d->disp, d->disp_plane, NULL, NULL);
        if (blend_enabled) {
            disp_blend_t off;
            memset(&off, 0, sizeof off);
            (void)hal.blending_set(d->disp, d->disp_plane, &off);
        }
        (void)hal.release_plane(d->disp, d->disp_plane);
        d->disp_plane = -1;
    }
    if (d->disp_dev && d->disp) {
        (void)hal.display_close(d->disp_dev, &d->disp);
        d->disp = NULL;
    }
    if (d->disp_dev) {
        (void)hal.device_close(d->disp_dev);
        d->disp_dev = NULL;
    }
    if (vdec_started) {
        /* Unsafe to tear down a started VC8000D on 01.00.1600; retain until process exit. */
        hlog("falcon_hw: open failed after vdec0 start; decoder/ION buffers retained until exit");
        return NULL;
    }
    for (int i = 0; i < d->nframe; i++) {
        if (!d->frame[i]) continue;
        if (PTR(d->frame[i], FRM_MEM)) (void)hal.mem_free(PTR(d->frame[i], FRM_MEM));
        free(d->frame[i]);
        d->frame[i] = NULL;
    }
    for (int i = 0; i < d->nstrm; i++) {
        if (!d->strm[i]) continue;
        if (PTR(d->strm[i], STRM_MEM)) (void)hal.mem_free(PTR(d->strm[i], STRM_MEM));
        free(d->strm[i]);
        d->strm[i] = NULL;
    }
    if (d->vdec) { (void)hal.device_close(d->vdec); d->vdec = NULL; }
    if (d->ion) {
        if (ion_started) (void)hal.device_stop(d->ion, &zero);
        (void)hal.device_close(d->ion);
        d->ion = NULL;
    }
    pthread_cond_destroy(&d->callbacks_cv);
    pthread_cond_destroy(&d->ret_cv);
    pthread_cond_destroy(&d->strm_cv);
    pthread_mutex_destroy(&d->push_mu);
    pthread_mutex_destroy(&d->disp_mu);
    pthread_mutex_destroy(&d->mu);
    free(d);
    return NULL;
}

int falcon_hw_submit(falcon_hw_t *d, const uint8_t *au, size_t len, uint64_t pts)
{
    if (!d || !au || !len || d->stalled) return -1;
    if ((uint64_t)len > d->strm_size) { hlog("falcon_hw: AU too big (%zu)", len); return -1; }
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_nsec += (long)d->strm_wait_ms * 1000000L;
    while (dl.tv_nsec >= 1000000000L) { dl.tv_sec++; dl.tv_nsec -= 1000000000L; }
    pthread_mutex_lock(&d->mu);
    int idx = -1;
    for (;;) {
        for (int i = 0; i < d->nstrm; i++) if (!d->strm_busy[i]) { idx = i; break; }
        if (idx >= 0) break;
        if (d->recovering || d->stalled) break;
        if (pthread_cond_timedwait(&d->strm_cv, &d->mu, &dl) != 0) break;
    }
    if (idx >= 0) d->strm_busy[idx] = 1;
    unsigned streak = 0;
    if (idx < 0) streak = ++d->stall_streak;
    pthread_mutex_unlock(&d->mu);
    if (idx < 0) {
        uint64_t to = (uint64_t)atomic_fetch_add(&d->strm_wait_to, 1);
        if (to < 20 || (to % 100) == 0)
            hlog("falcon_hw: no free stream buffer (timeout #%llu, streak %u)",
                 (unsigned long long)(to + 1), streak);
        /* Two consecutive full 200 ms waits (~400 ms) with every stream buffer still
         * busy means the VC8000D is wedged: try bounded recovery instead of retrying
         * forever while the receiver freezes. */
        if (!d->stalled && streak >= 2) (void)falcon_hw_try_recover(d);
        return -1;
    }

    void *s = d->strm[idx];
    memcpy(d->strm_va[idx], au, len);
    U32(s, STRM_LEN) = (uint32_t)len;
    U64(s, STRM_PTS) = pts;
    void *req[2] = { NULL, s };
    int r = hal.decstrm(d->vdec, req);
    if (r != 0) {
        atomic_fetch_add(&d->dec_errors, 1);
        hlog("falcon_hw: decstrm: %d", r);
        pthread_mutex_lock(&d->mu);
        d->strm_busy[idx] = 0;
        d->stall_streak = 0;
        pthread_cond_signal(&d->strm_cv);
        pthread_mutex_unlock(&d->mu);
        return -1;
    }
    atomic_fetch_add(&d->submitted, 1);
    pthread_mutex_lock(&d->mu);
    d->stall_streak = 0;
    d->last_submitted_pts = pts;
    d->last_frame_pending = d->last_output_pts != pts;
    pthread_mutex_unlock(&d->mu);
    return 0;
}

uint64_t falcon_hw_frames_out(const falcon_hw_t *d)
{
    return d ? (uint64_t)atomic_load(&((falcon_hw_t *)d)->frames_out) : 0;
}

uint64_t falcon_hw_errors(const falcon_hw_t *d)
{
    /* Decoder errors only: transient -1001 display drops must never trip need_idr. */
    return d ? (uint64_t)atomic_load(&((falcon_hw_t *)d)->dec_errors) : 0;
}

uint64_t falcon_hw_submitted(const falcon_hw_t *d)
{
    return d ? (uint64_t)atomic_load(&((falcon_hw_t *)d)->submitted) : 0;
}

uint64_t falcon_hw_recoveries(const falcon_hw_t *d)
{
    return d ? (uint64_t)((const falcon_hw_t *)d)->recoveries : 0;
}

int falcon_hw_is_fatal(const falcon_hw_t *d)
{
    return d ? d->stalled : 0;
}

void falcon_hw_get_stats(const falcon_hw_t *d, falcon_hw_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof *out);
    if (!d) return;
    falcon_hw_t *m = (falcon_hw_t *)d;
    out->hw_sub = (uint64_t)atomic_load(&m->submitted);
    out->dec_out = (uint64_t)atomic_load(&m->dec_out);
    out->disp_push = (uint64_t)atomic_load(&m->disp_pushed);
    out->disp_pop = (uint64_t)atomic_load(&m->disp_popped);
    out->disp_reclaim = (uint64_t)atomic_load(&m->disp_reclaimed);
    out->disp_err = (uint64_t)atomic_load(&m->disp_errors);
    out->disp_drops = (uint64_t)atomic_load(&m->disp_drops);
    out->dec_err = (uint64_t)atomic_load(&m->dec_errors);
    out->strm_wait_to = (uint64_t)atomic_load(&m->strm_wait_to);
    out->recoveries = (uint64_t)m->recoveries;
    pthread_mutex_lock(&m->mu);
    out->ret_q = (uint32_t)m->ret_n;
    pthread_mutex_unlock(&m->mu);
}

void falcon_hw_close(falcon_hw_t *d)
{
    if (!d) return;
    hlog("falcon_hw: stopping (submitted %llu, dec_out %llu, disp_push %llu, disp_pop %llu, "
         "disp_err %llu, reclaimed %llu, dec_err %llu, strm_wait_to %llu, recoveries %u); "
         "VIDEO0 decoder buffers stay until process exit",
         (unsigned long long)atomic_load(&d->submitted),
         (unsigned long long)atomic_load(&d->dec_out),
         (unsigned long long)atomic_load(&d->disp_pushed),
         (unsigned long long)atomic_load(&d->disp_popped),
         (unsigned long long)atomic_load(&d->disp_errors),
         (unsigned long long)atomic_load(&d->disp_reclaimed),
         (unsigned long long)atomic_load(&d->dec_errors),
         (unsigned long long)atomic_load(&d->strm_wait_to),
         d->recoveries);
}

#if defined(TG_HOST)
void falcon_hw_test_set_mock(const falcon_hw_mock_ops_t *ops)
{
    if (ops) g_mock_ops = *ops;
    else memset(&g_mock_ops, 0, sizeof g_mock_ops);
    g_mock_vdec_opens = g_mock_vdec_starts = g_mock_vdec_stops = g_mock_vdec_closes = 0;
    g_mock_plane_acq = g_mock_plane_rel = 0;
    g_mock_fail_reopen = 0;
}

void falcon_hw_test_mock_stats(unsigned *opens, unsigned *starts, unsigned *stops,
                               unsigned *closes, unsigned *acquires, unsigned *releases)
{
    if (opens) *opens = (unsigned)g_mock_vdec_opens;
    if (starts) *starts = (unsigned)g_mock_vdec_starts;
    if (stops) *stops = (unsigned)g_mock_vdec_stops;
    if (closes) *closes = (unsigned)g_mock_vdec_closes;
    if (acquires) *acquires = (unsigned)g_mock_plane_acq;
    if (releases) *releases = (unsigned)g_mock_plane_rel;
}

void falcon_hw_test_set_fail_reopen(int fail) { g_mock_fail_reopen = fail ? 1 : 0; }

void falcon_hw_test_trigger_strm_empty(falcon_hw_t *d, int idx)
{
    if (!d || idx < 0 || idx >= d->nstrm || !d->strm[idx]) return;
    (void)cb_strm_empty(d, d->strm[idx]);
}

void falcon_hw_test_last_blend(uint8_t *enable, uint8_t *glb_alpha_en, uint32_t *glb_alpha_val,
                               uint8_t *alg, uint8_t *order, uint32_t *pos,
                               int32_t *hoffset, int32_t *voffset)
{
    if (enable) *enable = g_last_blend_enable;
    if (glb_alpha_en) *glb_alpha_en = g_last_blend_glb_alpha_en;
    if (glb_alpha_val) *glb_alpha_val = g_last_blend_glb_alpha_val;
    if (alg) *alg = g_last_blend_alg;
    if (order) *order = g_last_blend_order;
    if (pos) *pos = g_last_blend_pos;
    if (hoffset) *hoffset = g_last_blend_hoffset;
    if (voffset) *voffset = g_last_blend_voffset;
}

void *falcon_hw_test_frame_desc(falcon_hw_t *d, int index)
{
    if (!d || index < 0 || index >= d->nframe) return NULL;
    void *f = d->frame[index];
    U32(f, FRM_VALID_A) = 1;
    U32(f, FRM_VALID_B) = 1;
    return f;
}

int falcon_hw_test_trigger_frame_full(falcon_hw_t *d, void *desc)
{
    return cb_frame_full(d, desc);
}

int falcon_hw_test_trigger_pop(falcon_hw_t *d, void *fb)
{
    return on_pop(NULL, d ? d->disp_plane : 0, fb, d);
}

int falcon_hw_test_trigger_error(falcon_hw_t *d, uint32_t ev)
{
    return cb_error(d, NULL, ev);
}

void falcon_hw_test_wait_idle(falcon_hw_t *d)
{
    if (!d) return;
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_sec += 2;
    pthread_mutex_lock(&d->mu);
    while ((d->ret_n > 0 || d->returning || d->callbacks_active > 0) &&
           pthread_cond_timedwait(&d->callbacks_cv, &d->mu, &dl) == 0) {
    }
    pthread_mutex_unlock(&d->mu);
}

void falcon_hw_test_destroy(falcon_hw_t *d)
{
    if (!d) return;
    atomic_store(&d->stop, 1);
    pthread_mutex_lock(&d->mu);
    pthread_cond_broadcast(&d->ret_cv);
    pthread_cond_broadcast(&d->strm_cv);
    pthread_cond_broadcast(&d->callbacks_cv);
    pthread_mutex_unlock(&d->mu);
    if (d->ret_thread_started) {
        pthread_join(d->ret_thread, NULL);
        d->ret_thread_started = 0;
    }
    for (int i = 0; i < d->nframe; i++) {
        if (!d->frame[i]) continue;
        if (PTR(d->frame[i], FRM_MEM)) (void)hal.mem_free(PTR(d->frame[i], FRM_MEM));
        free(d->frame[i]);
        d->frame[i] = NULL;
    }
    for (int i = 0; i < d->nstrm; i++) {
        if (!d->strm[i]) continue;
        if (PTR(d->strm[i], STRM_MEM)) (void)hal.mem_free(PTR(d->strm[i], STRM_MEM));
        free(d->strm[i]);
        d->strm[i] = NULL;
    }
    for (int i = 0; i < d->retired_n; i++) {
        if (!d->retired_desc[i]) continue;
        if (PTR(d->retired_desc[i], 0x20)) (void)hal.mem_free(PTR(d->retired_desc[i], 0x20));
        free(d->retired_desc[i]);
        d->retired_desc[i] = NULL;
    }
    d->retired_n = 0;
    pthread_cond_destroy(&d->callbacks_cv);
    pthread_cond_destroy(&d->ret_cv);
    pthread_cond_destroy(&d->strm_cv);
    pthread_mutex_destroy(&d->push_mu);
    pthread_mutex_destroy(&d->disp_mu);
    pthread_mutex_destroy(&d->mu);
    free(d);
}
#endif
