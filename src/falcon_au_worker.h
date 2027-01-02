/*
 * falcon_au_worker.h — Bounded 12-slot AU-submit worker ring (fpvos pattern).
 *
 * Moves blocking falcon_video_out_submit() (strm_wait_ms=200 ms) off the main RX
 * loop onto a dedicated elevated-priority thread with reusable buffers and a separate
 * active slot (200 ms @ 60 fps headroom absorbs 45 ms reorder-flush waves with zero drops).
 * On overflow: if an IDR is incoming or already queued, trims older queued slots cleanly
 * with zero relock; otherwise drops the oldest non-active picture and latches a single
 * IDR relock until an IDR arrives.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_AU_WORKER_H
#define FALCON_AU_WORKER_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(__linux__) && !defined(TG_HOST)
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_AU_WORKER_SLOTS 12u

typedef void (*falcon_au_submit_fn)(void *user, const uint8_t *au, size_t len,
                                    int idr, uint64_t pts_us);

typedef struct {
    uint8_t *buf;
    size_t   cap;
    size_t   len;
    int      idr;
    uint64_t pts_us;
} falcon_au_slot_t;

typedef struct {
    falcon_au_slot_t    slots[FALCON_AU_WORKER_SLOTS];
    falcon_au_slot_t    active;
    size_t              head;
    size_t              tail;
    size_t              count;
    int                 stop;
    int                 started;
    int                 relock_pending;
    uint64_t            overflow_drops;
    uint64_t            submitted;
    falcon_au_submit_fn submit_fn;
    void               *user;
    pthread_mutex_t     mu;
    pthread_cond_t      cv;
    pthread_t           th;
} falcon_au_worker_t;

static inline void *falcon_au_worker_main(void *arg)
{
    falcon_au_worker_t *w = (falcon_au_worker_t *)arg;
#if defined(__linux__) && !defined(TG_HOST)
    /* Keep the tiny I/O-bound VC8000D submit thread responsive under 3x OFDM worker load. */
    (void)setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -10);
#endif
    for (;;) {
        pthread_mutex_lock(&w->mu);
        while (w->count == 0u && !w->stop) {
            pthread_cond_wait(&w->cv, &w->mu);
        }
        if (w->count == 0u && w->stop) {
            pthread_mutex_unlock(&w->mu);
            break;
        }
        falcon_au_slot_t tmp = w->active;
        w->active = w->slots[w->head];
        w->slots[w->head] = tmp;
        w->head = (w->head + 1u) % FALCON_AU_WORKER_SLOTS;
        w->count--;
        pthread_mutex_unlock(&w->mu);

        if (w->submit_fn && w->active.buf && w->active.len > 0u) {
            w->submit_fn(w->user, w->active.buf, w->active.len,
                         w->active.idr, w->active.pts_us);
            __atomic_fetch_add(&w->submitted, 1u, __ATOMIC_RELAXED);
        }
    }
    return NULL;
}

static inline int falcon_au_worker_start(falcon_au_worker_t *w,
                                         falcon_au_submit_fn fn,
                                         void *user)
{
    if (!w || !fn) return -1;
    memset(w, 0, sizeof(*w));
    w->submit_fn = fn;
    w->user = user;
    if (pthread_mutex_init(&w->mu, NULL) != 0) return -1;
    if (pthread_cond_init(&w->cv, NULL) != 0) {
        pthread_mutex_destroy(&w->mu);
        return -1;
    }
    if (pthread_create(&w->th, NULL, falcon_au_worker_main, w) != 0) {
        pthread_cond_destroy(&w->cv);
        pthread_mutex_destroy(&w->mu);
        return -1;
    }
    w->started = 1;
    return 0;
}

/* Non-blocking enqueue onto the 12-slot ring. Returns 0 on success, -1 on OOM/not started.
 * Sets *out_req_idr_relock = 1 at most once per overflow episode, latched until an IDR arrives. */
static inline int falcon_au_worker_enqueue(falcon_au_worker_t *w,
                                           const uint8_t *au,
                                           size_t len,
                                           int idr,
                                           uint64_t pts_us,
                                           int *out_req_idr_relock)
{
    if (out_req_idr_relock) *out_req_idr_relock = 0;
    if (!w || !w->started || !au || len == 0u) return -1;

    pthread_mutex_lock(&w->mu);
    if (w->stop) {
        pthread_mutex_unlock(&w->mu);
        return -1;
    }

    if (w->count == FALCON_AU_WORKER_SLOTS) {
        if (idr) {
            /* Incoming IDR supersedes every queued stale frame: flush cleanly, zero relock. */
            __atomic_fetch_add(&w->overflow_drops, (uint64_t)w->count, __ATOMIC_RELAXED);
            w->head = w->tail;
            w->count = 0u;
            w->relock_pending = 0;
        } else {
            /* Check if a newer IDR is already waiting in the queue; if so, trim only before it. */
            size_t idr_pos = w->count;
            for (size_t i = 0u; i < w->count; i++) {
                size_t idx = (w->head + i) % FALCON_AU_WORKER_SLOTS;
                if (w->slots[idx].idr) {
                    idr_pos = i;
                    break;
                }
            }
            if (idr_pos > 0u && idr_pos < w->count) {
                w->head = (w->head + idr_pos) % FALCON_AU_WORKER_SLOTS;
                w->count -= idr_pos;
                __atomic_fetch_add(&w->overflow_drops, (uint64_t)idr_pos, __ATOMIC_RELAXED);
                w->relock_pending = 0;
            } else {
                /* Drop oldest queued non-active picture to keep the newest. */
                w->head = (w->head + 1u) % FALCON_AU_WORKER_SLOTS;
                w->count--;
                __atomic_fetch_add(&w->overflow_drops, 1u, __ATOMIC_RELAXED);
                if (idr_pos == w->count + 1u && !w->relock_pending) {
                    w->relock_pending = 1;
                    if (out_req_idr_relock) *out_req_idr_relock = 1;
                }
            }
        }
    }
    if (idr) {
        w->relock_pending = 0;
    }

    falcon_au_slot_t *dst = &w->slots[w->tail];
    if (len > dst->cap) {
        uint8_t *nb = (uint8_t *)realloc(dst->buf, len);
        if (!nb) {
            pthread_mutex_unlock(&w->mu);
            return -1;
        }
        dst->buf = nb;
        dst->cap = len;
    }
    memcpy(dst->buf, au, len);
    dst->len = len;
    dst->idr = idr;
    dst->pts_us = pts_us;
    w->tail = (w->tail + 1u) % FALCON_AU_WORKER_SLOTS;
    w->count++;
    pthread_cond_signal(&w->cv);
    pthread_mutex_unlock(&w->mu);
    return 0;
}

static inline uint64_t falcon_au_worker_drops(const falcon_au_worker_t *w)
{
    if (!w) return 0u;
    return __atomic_load_n(&w->overflow_drops, __ATOMIC_RELAXED);
}

static inline void falcon_au_worker_stop(falcon_au_worker_t *w, int drain)
{
    if (!w || !w->started) return;
    pthread_mutex_lock(&w->mu);
    if (!drain) {
        w->head = 0u;
        w->tail = 0u;
        w->count = 0u;
    }
    w->stop = 1;
    pthread_cond_broadcast(&w->cv);
    pthread_mutex_unlock(&w->mu);

    (void)pthread_join(w->th, NULL);
    w->started = 0;

    for (size_t i = 0; i < FALCON_AU_WORKER_SLOTS; i++) {
        free(w->slots[i].buf);
        w->slots[i].buf = NULL;
        w->slots[i].cap = 0u;
        w->slots[i].len = 0u;
    }
    free(w->active.buf);
    w->active.buf = NULL;
    w->active.cap = 0u;
    w->active.len = 0u;
    pthread_cond_destroy(&w->cv);
    pthread_mutex_destroy(&w->mu);
}

#ifdef __cplusplus
}
#endif
#endif /* FALCON_AU_WORKER_H */
