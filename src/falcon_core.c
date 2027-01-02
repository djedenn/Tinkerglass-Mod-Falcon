/*
 * falcon_core.c — Falcon v2 receiver core. See falcon_core.h.
 *
 * The packet walk is strict: sub-blocks are validated only at 256 * i offsets and the
 * per-stream falcon_rx_ctx_t instances apply the same RS/SBI salvage as Falcon Studio's
 * RxPipeline (falcon-link v2 contract, docs/GOGGLES3_CONTRACT.md).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_core.h"

#include <stdlib.h>
#include <string.h>

/* Small backwards timestamp scatter is worker/transport jitter, not a new capture session.
 * Only a jump larger than this restarts the streams (looped .flc, new source session). */
#define FALCON_CORE_TS_RESTART_BACK_MS 500

/* Video-block reorder window: three OFDM workers complete interleaved 6-block waves out
 * of order. 16 slots absorb multi-wave worker jitter before slice assembly without
 * mistaking late blocks for packet loss. */
#define FALCON_CORE_REORDER_SLOTS 16u
/* Cap wait behind a dropped block so 60 fps live video never freezes 251 ms (16 blocks)
 * while still absorbing <= 15 ms 3-worker out-of-order jitter with 0 false gaps. */
#define FALCON_CORE_REORDER_MAX_HOLD_MS 48u
#define FALCON_CORE_MAX_BLOCK_BYTES (FALCON_FEC_MAX_K * FALCON_PAYLOAD_SIZE)

typedef struct {
    int      used;
    uint32_t block_id;
    uint8_t  flags;
    uint32_t ts_ms;
    size_t   len;
    uint8_t  data[FALCON_CORE_MAX_BLOCK_BYTES];
} falcon_core_vblk_t;

struct falcon_core {
    falcon_core_cfg_t cfg;
    falcon_stats_t stats;
    falcon_rx_ctx_t video_rx;
    falcon_rx_ctx_t telem_rx;
    falcon_rx_ctx_t msp_rx;

    /* Completed video blocks waiting for earlier block ids (bounded reorder window). */
    falcon_core_vblk_t rq[FALCON_CORE_REORDER_SLOTS];
    unsigned rq_count;
    int reorder_started;
    int have_expect_block;
    uint32_t expect_block_id;

    /* Video slice reassembly (SOF..EOF blocks of one VCL NAL). */
    uint8_t *slice;
    size_t slice_len, slice_cap;
    int in_slice;
    int slice_idr;
    int have_video_block;
    uint32_t last_video_block_id;
    int have_video_rx_block;
    uint32_t max_video_rx_block_id;
    int have_video_fec_parity;
    uint8_t last_video_fec_parity;

    /* Access-unit assembly: slices grouped by first_slice_segment_in_pic_flag. */
    uint8_t *au;
    size_t au_len, au_cap;
    uint32_t au_slices;
    uint32_t pic_slices_expected;
    int au_idr;
    int have_au_picture_start;

    /* Cached H.265 parameter sets (stored with 00 00 00 01 Annex-B start code). */
    uint8_t vps[FALCON_CORE_MAX_PS_BYTES];
    size_t vps_len;
    uint8_t sps[FALCON_CORE_MAX_PS_BYTES];
    size_t sps_len;
    uint8_t pps[FALCON_CORE_MAX_PS_BYTES];
    size_t pps_len;

    /* Scratch buffer when prepending missing cached VPS/SPS/PPS on IDR delivery. */
    uint8_t *au_out;
    size_t au_out_cap;
    int need_idr;
    int au_damaged;     /* current picture lost data; drop it, resume at next picture start */
    uint32_t consec_damaged_pics; /* consecutive damaged pictures without a clean delivery */
    int damage_relock_pending;    /* current damaged picture already requested an IDR re-lock */
    int feed_depth;               /* reentrancy guard: feed_packet -> on_au callback */
    int pending_idr_relock;       /* request_idr_relock() called from inside a callback */
    int pending_reset_video;      /* reset_video() called from inside a callback */

    uint32_t cur_ts_ms;
    uint32_t last_ts_ms;
    int have_ts;
    uint64_t video_fec_base;
    uint64_t video_dropped_base;
    falcon_telemetry_t telem;
    int have_telem;
    falcon_osd_t osd;
    int finished;
};

static int reserve(uint8_t **buf, size_t *cap, size_t need)
{
    if (need <= *cap) return 0;
    size_t n = *cap ? *cap : 4096;
    while (n < need) n *= 2;
    uint8_t *p = (uint8_t *)realloc(*buf, n);
    if (!p) return -1;
    *buf = p;
    *cap = n;
    return 0;
}

static size_t find_sc(const uint8_t *b, size_t n, size_t from, size_t *sc_len)
{
    for (size_t i = from; i + 2u < n; i++) {
        if (b[i] == 0 && b[i + 1] == 0) {
            if (b[i + 2] == 1) { *sc_len = 3u; return i; }
            if (i + 3u < n && b[i + 2] == 0 && b[i + 3] == 1) { *sc_len = 4u; return i; }
        }
    }
    return n;
}

static void cache_ps(uint8_t *dst, size_t *dst_len, const uint8_t *nal, size_t nal_len)
{
    if (nal_len == 0 || nal_len + 4u > FALCON_CORE_MAX_PS_BYTES) return;
    dst[0] = 0;
    dst[1] = 0;
    dst[2] = 0;
    dst[3] = 1;
    memcpy(dst + 4, nal, nal_len);
    *dst_len = nal_len + 4u;
}

static void scan_au_nals(falcon_core_t *c, const uint8_t *b, size_t n,
                         int *has_vps, int *has_sps, int *has_pps, int *has_idr)
{
    size_t sc_len = 0;
    size_t pos = find_sc(b, n, 0, &sc_len);
    while (pos < n) {
        size_t ns = pos + sc_len;
        if (ns + 2u > n) break;
        size_t next_sc = 0;
        size_t next = find_sc(b, n, ns, &next_sc);
        size_t nal_len = next - ns;
        uint8_t type = (uint8_t)((b[ns] >> 1) & 0x3Fu);
        if (type == 32u) {
            if (has_vps) *has_vps = 1;
            cache_ps(c->vps, &c->vps_len, b + ns, nal_len);
        } else if (type == 33u) {
            if (has_sps) *has_sps = 1;
            cache_ps(c->sps, &c->sps_len, b + ns, nal_len);
        } else if (type == 34u) {
            if (has_pps) *has_pps = 1;
            cache_ps(c->pps, &c->pps_len, b + ns, nal_len);
        } else if (type == 19u || type == 20u) {
            if (has_idr) *has_idr = 1;
        }
        pos = next;
        sc_len = next_sc;
    }
}

typedef struct {
    int has_vcl;
    int first_slice;   /* first_slice_segment_in_pic_flag of the first VCL NAL */
} slice_scan_t;

/* Locate the first VCL NAL in one slice block (skipping VPS/SPS/PPS/SEI/AUD prefixes). */
static void scan_slice_nals(const uint8_t *b, size_t n, slice_scan_t *out)
{
    out->has_vcl = 0;
    out->first_slice = 0;
    size_t sc_len = 0;
    size_t pos = find_sc(b, n, 0, &sc_len);
    while (pos < n) {
        size_t ns = pos + sc_len;
        if (ns + 2u >= n) break;
        uint8_t type = (uint8_t)((b[ns] >> 1) & 0x3Fu);
        if (type <= 31u) {
            out->has_vcl = 1;
            out->first_slice = (b[ns + 2u] & 0x80u) != 0;
            return;
        }
        size_t next_sc = 0;
        pos = find_sc(b, n, ns + 2u, &next_sc);
        sc_len = next_sc;
    }
}

static void reset_au_state(falcon_core_t *c)
{
    c->au_len = 0;
    c->au_slices = 0;
    c->au_idr = 0;
    c->have_au_picture_start = 0;
}

static void video_reorder_clear(falcon_core_t *c);

/* Discard the whole damaged picture (never submit a partial/corrupt AU to VC8000D).
 * Recovery resumes at the next clean picture boundary (first_slice_segment_in_pic_flag=1)
 * instead of freezing until the next IDR; an IDR loss still requires an IDR re-lock.
 * A single damaged picture stays a one-picture glitch: the next clean picture resumes.
 * Two consecutive damaged pictures, or one large block gap (>= FALCON_CORE_LARGE_GAP_BLOCKS),
 * request a clean IDR re-lock instead so long-GOP motion-vector smearing cannot linger. */
#define FALCON_CORE_LARGE_GAP_BLOCKS 8u
static void damage_current_picture(falcon_core_t *c, int idr_lost, uint32_t lost_blocks)
{
    if (!c->au_damaged) {
        c->stats.video_ref_gap_relocks++;
        if (c->consec_damaged_pics < 1000u) c->consec_damaged_pics++;
        if (c->consec_damaged_pics >= 4u || lost_blocks >= FALCON_CORE_LARGE_GAP_BLOCKS) {
            if (!c->damage_relock_pending) {
                c->stats.video_damage_idr_relocks++;
                c->damage_relock_pending = 1;
            }
            c->need_idr = 1;
        }
    }
    if (c->au_idr) idr_lost = 1;
    reset_au_state(c);
    if (c->pic_slices_expected != 1u) c->pic_slices_expected = 0;
    c->au_damaged = 1;
    if (idr_lost) c->need_idr = 1;
}

/* Deliver the completed AU, prepending any missing cached VPS/SPS/PPS before an IDR so a
 * bare IDR (or an IDR whose parameter-set block was lost) still decodes cleanly. */
static void deliver_au(falcon_core_t *c, int is_idr)
{
    int has_vps = 0, has_sps = 0, has_pps = 0, has_idr = 0;
    scan_au_nals(c, c->au, c->au_len, &has_vps, &has_sps, &has_pps, &has_idr);
    if (has_idr) is_idr = 1;

    size_t pre = 0;
    if (is_idr) {
        if (!has_vps && c->vps_len) pre += c->vps_len;
        if (!has_sps && c->sps_len) pre += c->sps_len;
        if (!has_pps && c->pps_len) pre += c->pps_len;
    }
    const uint8_t *emit = c->au;
    size_t emit_len = c->au_len;
    if (pre > 0 && pre <= FALCON_CORE_MAX_AU_BYTES &&
        c->au_len <= FALCON_CORE_MAX_AU_BYTES - pre &&
        reserve(&c->au_out, &c->au_out_cap, pre + c->au_len) == 0) {
        size_t off = 0;
        if (!has_vps && c->vps_len) { memcpy(c->au_out + off, c->vps, c->vps_len); off += c->vps_len; }
        if (!has_sps && c->sps_len) { memcpy(c->au_out + off, c->sps, c->sps_len); off += c->sps_len; }
        if (!has_pps && c->pps_len) { memcpy(c->au_out + off, c->pps, c->pps_len); off += c->pps_len; }
        memcpy(c->au_out + off, c->au, c->au_len);
        emit = c->au_out;
        emit_len = off + c->au_len;
    }

    c->stats.video_aus++;
    c->stats.video_au_bytes += emit_len;
    if (is_idr) c->stats.video_au_idr++;
    /* A clean picture resets the consecutive-damage streak (single-glitch smoothing). */
    c->consec_damaged_pics = 0;
    c->damage_relock_pending = 0;
    if (c->cfg.on_au) c->cfg.on_au(emit, emit_len, is_idr, c->cur_ts_ms, c->cfg.user);
}

static void flush_au(falcon_core_t *c)
{
    if (c->au_damaged) {
        reset_au_state(c);
        return;
    }
    if (!c->au_slices || !c->au_len) {
        reset_au_state(c);
        return;
    }

    int has_vps = 0, has_sps = 0, has_pps = 0, has_idr = 0;
    scan_au_nals(c, c->au, c->au_len, &has_vps, &has_sps, &has_pps, &has_idr);
    int is_idr = has_idr || c->au_idr;

    if (c->need_idr) {
        if (!is_idr) {
            c->stats.video_aus_dropped_wait_idr++;
            reset_au_state(c);
            return;
        }
        c->need_idr = 0;
        c->stats.video_idr_relocks++;
        deliver_au(c, 1);
        reset_au_state(c);
        return;
    }

    deliver_au(c, is_idr);
    reset_au_state(c);
}

static void on_block(uint32_t block_id, uint8_t stream_id, uint8_t flags,
                     const uint8_t *data, size_t len, void *user);

/* Reset the video-block reorder window (without delivering pending blocks). */
static void video_reorder_clear(falcon_core_t *c)
{
    for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
        c->rq[i].used = 0;
        c->rq[i].len = 0;
    }
    c->rq_count = 0;
    c->reorder_started = 0;
    c->have_expect_block = 0;
    c->expect_block_id = 0;
}

/* Timestamps restarting (a looped .flc or a replayed stream): deliver the pending access unit,
 * then clear the block-id rings and require an IDR re-lock on the new pass. */
static void restart_stream(falcon_core_t *c)
{
    flush_au(c);
    falcon_core_reset_video(c);
    falcon_rx_init(&c->telem_rx, on_block, c);
    falcon_rx_init(&c->msp_rx, on_block, c);
}

/* Append one complete SOF..EOF slice to the current picture, then decide whether the
 * picture is provably complete. Eager flushing is only allowed for non-IDR pictures at a
 * learned slice count: an IDR resets the learned count and always finishes at the next
 * first-slice boundary, so an IDR (plus its VPS/SPS/PPS) can never be split in two AUs. */
static void append_complete_slice(falcon_core_t *c)
{
    slice_scan_t si;
    scan_slice_nals(c->slice, c->slice_len, &si);

    if (!si.has_vcl) {
        /* Standalone VPS/SPS/PPS (or other non-VCL) block: cache it and keep it as the
         * prefix of the next access unit. Never treat it as a picture slice. */
        scan_au_nals(c, c->slice, c->slice_len, NULL, NULL, NULL, NULL);
        if (!c->au_damaged && c->slice_len > 0 &&
            c->slice_len <= FALCON_CORE_MAX_AU_BYTES &&
            c->au_len <= FALCON_CORE_MAX_AU_BYTES - c->slice_len &&
            reserve(&c->au, &c->au_cap, c->au_len + c->slice_len) == 0) {
            memcpy(c->au + c->au_len, c->slice, c->slice_len);
            c->au_len += c->slice_len;
        }
        return;
    }

    c->stats.video_slices_ok++;
    int starts_pic = si.first_slice;
    if (c->au_damaged) {
        if (!starts_pic) {
            /* Still inside the damaged picture: drop its remaining slices. */
            return;
        }
        /* Next clean picture starts here: clear damage and open a fresh AU. */
        c->au_damaged = 0;
        reset_au_state(c);
        c->have_au_picture_start = 1;
    } else if (starts_pic) {
        if (c->au_slices) {
            /* The boundary-delimited picture is complete (any block gap would have
             * damaged it): learn its slice count, then deliver it. */
            if (c->have_au_picture_start) c->pic_slices_expected = c->au_slices;
            flush_au(c);
        }
        if (c->slice_idr && c->pic_slices_expected != 1u) c->pic_slices_expected = 0; /* new IDR: re-learn on multi-slice streams */
        c->have_au_picture_start = 1;
    } else if (!c->have_au_picture_start) {
        /* Non-first slice without an open picture. With no block gap/damage this is an
         * extra trailing slice after an eager flush (slice-count grew): drop it and
         * re-learn at the next boundary without penalising the already-delivered
         * picture. An IDR-flagged slice here means an IDR's first slice was lost, which
         * genuinely requires an IDR re-lock. */
        if (c->slice_idr) {
            reset_au_state(c);
            c->pic_slices_expected = 0;
            c->au_damaged = 1;
            c->need_idr = 1;
        } else {
            c->pic_slices_expected = 0;
        }
        return;
    } else if (c->pic_slices_expected > 0 && c->au_slices >= c->pic_slices_expected) {
        /* Current picture already holds its expected slices, so this non-first slice
         * belongs to the next picture whose first slice was lost: emit the complete
         * picture, then drop the headless slice. */
        flush_au(c);
        c->pic_slices_expected = 0;
        c->au_damaged = 1;
        return;
    }
    if (c->slice_len > FALCON_CORE_MAX_AU_BYTES ||
        c->au_len > FALCON_CORE_MAX_AU_BYTES - c->slice_len ||
        reserve(&c->au, &c->au_cap, c->au_len + c->slice_len) != 0) {
        c->stats.video_au_overflows++;
        damage_current_picture(c, c->slice_idr != 0, 0u);
        return;
    }
    memcpy(c->au + c->au_len, c->slice, c->slice_len);
    c->au_len += c->slice_len;
    c->au_slices++;
    if (c->slice_idr) c->au_idr = 1;

    /* Eager picture flush: once the slice count learned from complete boundary-delimited
     * pictures is reached, submit the AU without waiting for the next picture's first slice.
     * Confirmed 1-slice streams also flush IDRs immediately (VPS/SPS/PPS precede the VCL
     * slice inside the same AU); multi-slice IDRs wait for the next first-slice boundary. */
    if (!c->au_damaged && c->have_au_picture_start &&
        c->pic_slices_expected > 0 && c->au_slices >= c->pic_slices_expected &&
        (!c->au_idr || c->pic_slices_expected == 1u)) {
        flush_au(c);
    }
}

static void handle_video_block(falcon_core_t *c, uint32_t block_id, uint8_t flags,
                               const uint8_t *data, size_t len, uint8_t stream_flags)
{
    (void)stream_flags;
    const int sof = (flags & FALCON_FLAG_SOF) != 0;
    const int eof = (flags & FALCON_FLAG_EOF) != 0;
    const int idr = (flags & FALCON_FLAG_IDR) != 0;

    /* Monotonic block-id tracking: an out-of-order/stale block must never move
     * last_video_block_id backwards (which would fabricate huge future gaps). */
    if (c->have_video_block && (int32_t)(block_id - c->last_video_block_id) <= 0) {
        return;
    }
    uint32_t lost_gap = 0;
    if (c->have_video_block) {
        int32_t gap = (int32_t)(block_id - c->last_video_block_id) - 1;
        if (gap > 0) lost_gap = (uint32_t)gap;
    }
    c->have_video_block = 1;
    c->last_video_block_id = block_id;

    if (sof) {
        if (c->in_slice) {                 /* previous slice missed its EOF block */
            c->stats.video_slices_aborted++;
            c->stats.video_gap_drops++;
            damage_current_picture(c, c->slice_idr != 0, lost_gap + 1u);
        }
        if (lost_gap > 0) {
            if (!c->in_slice && !c->au_damaged && c->au_slices > 0 &&
                c->have_au_picture_start && c->pic_slices_expected > 0 &&
                c->au_slices >= c->pic_slices_expected) {
                /* Already-complete picture before the gap: deliver it cleanly. */
                flush_au(c);
            }
            c->stats.video_gap_drops += lost_gap;
            damage_current_picture(c, idr, lost_gap);
        }
        c->slice_len = 0;
        c->in_slice = 1;
        c->slice_idr = idr;
    } else if (!c->in_slice) {             /* leading SOF block of this slice was lost */
        c->stats.video_gap_drops += lost_gap + 1u;
        damage_current_picture(c, (flags & FALCON_FLAG_IDR) != 0, lost_gap + 1u);
        return;
    } else if (lost_gap > 0) {             /* middle block lost inside the slice */
        int idr_lost = (c->slice_idr != 0) || ((flags & FALCON_FLAG_IDR) != 0);
        c->stats.video_slices_midloss++;
        c->stats.video_gap_drops += lost_gap;
        c->in_slice = 0;
        c->slice_len = 0;
        damage_current_picture(c, idr_lost, lost_gap);
        return;
    }

    if (len > FALCON_CORE_MAX_SLICE_BYTES ||
        c->slice_len > FALCON_CORE_MAX_SLICE_BYTES - len ||
        reserve(&c->slice, &c->slice_cap, c->slice_len + len) != 0) {
        int idr_lost = (c->slice_idr != 0) || ((flags & FALCON_FLAG_IDR) != 0);
        c->stats.video_au_overflows++;
        c->in_slice = 0;
        c->slice_len = 0;
        damage_current_picture(c, idr_lost, 0u);
        return;
    }
    memcpy(c->slice + c->slice_len, data, len);
    c->slice_len += len;

    if (eof) {
        c->in_slice = 0;
        scan_au_nals(c, c->slice, c->slice_len, NULL, NULL, NULL, NULL);
        append_complete_slice(c);
        c->slice_len = 0;
        c->slice_idr = 0;
    }
}

/* Deliver every buffered block whose block_id == expect_block_id, in order. */
static void video_reorder_drain(falcon_core_t *c)
{
    for (;;) {
        if (!c->have_expect_block || c->rq_count == 0) return;
        int found = -1;
        for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
            if (c->rq[i].used && c->rq[i].block_id == c->expect_block_id) { found = (int)i; break; }
        }
        if (found < 0) return;
        falcon_core_vblk_t *b = &c->rq[found];
        uint32_t bid = b->block_id;
        uint8_t fl = b->flags;
        size_t blen = b->len;
        handle_video_block(c, bid, fl, b->data, blen, 0);
        if (b->used) {
            b->used = 0;
            b->len = 0;
            if (c->rq_count > 0u) c->rq_count--;
        }
        c->expect_block_id = bid + 1u;
    }
}

/* The expected block id never arrived within the window: advance expect to the oldest
 * buffered block (skipping the lost ids) and deliver what is now contiguous. The gap is
 * then visible to handle_video_block as a normal block_id gap. */
static void video_reorder_skip_hole(falcon_core_t *c)
{
    if (!c->have_expect_block || c->rq_count == 0) return;
    int best = -1;
    uint32_t best_id = 0;
    for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
        if (!c->rq[i].used) continue;
        int32_t d = (int32_t)(c->rq[i].block_id - c->expect_block_id);
        if (d > 0 && (best < 0 || (int32_t)(c->rq[i].block_id - best_id) < 0)) {
            best = (int)i;
            best_id = c->rq[i].block_id;
        }
    }
    if (best < 0) return;
    c->expect_block_id = best_id;
    video_reorder_drain(c);
}

static int video_reorder_min(const falcon_core_t *c, uint32_t *id_out, uint8_t *flags_out);

static void video_reorder_evict_aged_holes(falcon_core_t *c)
{
    while (c->reorder_started && c->rq_count >= 2u) {
        int min_i = video_reorder_min(c, NULL, NULL);
        if (min_i < 0) break;
        int32_t age = (int32_t)(c->last_ts_ms - c->rq[min_i].ts_ms);
        if (age < (int32_t)FALCON_CORE_REORDER_MAX_HOLD_MS) break;
        unsigned before = c->rq_count;
        video_reorder_skip_hole(c);
        if (c->rq_count >= before) break;
    }
}

static int video_reorder_min(const falcon_core_t *c, uint32_t *id_out, uint8_t *flags_out)
{
    int best = -1;
    for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
        if (!c->rq[i].used) continue;
        if (best < 0 || (int32_t)(c->rq[i].block_id - c->rq[best].block_id) < 0) {
            best = (int)i;
        }
    }
    if (best >= 0) {
        if (id_out) *id_out = c->rq[best].block_id;
        if (flags_out) *flags_out = c->rq[best].flags;
    }
    return best;
}

/* Insert one completed video block into the bounded reorder window and deliver blocks in
 * ascending block-id order. Identical/older ids are ignored. */
static void video_reorder_push(falcon_core_t *c, uint32_t block_id, uint8_t flags,
                               const uint8_t *data, size_t len)
{
    if (len > FALCON_CORE_MAX_BLOCK_BYTES) return;
    if (!c->reorder_started) {
        /* Session start: buffer completed blocks until a contiguous run of 3 ids with
         * the lowest buffered block being a slice start (SOF) is present, then anchor
         * on that lowest id and release in order. Requiring SOF on the anchor keeps a
         * late-completing block 0 (common when RS parity completes block 0 after blocks
         * 1..5) from anchoring the window at block 1 and discarding the whole IDR. */
        for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
            if (c->rq[i].used && c->rq[i].block_id == block_id) return;
        }
        for (;;) {
            int free_i = -1;
            for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
                if (!c->rq[i].used) { free_i = (int)i; break; }
            }
            if (free_i >= 0) break;
            uint32_t min_id = 0;
            uint8_t min_flags = 0;
            int min_i = video_reorder_min(c, &min_id, &min_flags);
            if (min_i < 0) return;
            if (min_flags & FALCON_FLAG_SOF) {
                c->reorder_started = 1;
                c->have_expect_block = 1;
                c->expect_block_id = min_id;
                video_reorder_drain(c);
                if (c->rq_count >= FALCON_CORE_REORDER_SLOTS) video_reorder_skip_hole(c);
                if (c->rq_count >= FALCON_CORE_REORDER_SLOTS) return;
                /* Space freed by anchoring/drain: retry storing the incoming block. */
                continue;
            }
            /* Window full of tail blocks from a slice whose SOF was lost: discard the
             * oldest non-SOF block so the next picture's SOF can anchor the window. */
            c->rq[min_i].used = 0;
            c->rq[min_i].len = 0;
            c->rq_count--;
        }
        int free_i = -1;
        for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
            if (!c->rq[i].used) { free_i = (int)i; break; }
        }
        if (free_i < 0) return;
        c->rq[free_i].used = 1;
        c->rq[free_i].block_id = block_id;
        c->rq[free_i].flags = flags;
        c->rq[free_i].ts_ms = c->last_ts_ms;
        c->rq[free_i].len = len;
        memcpy(c->rq[free_i].data, data, len);
        c->rq_count++;

        for (;;) {
            uint32_t min_id = 0;
            uint8_t min_flags = 0;
            int min_i = video_reorder_min(c, &min_id, &min_flags);
            if (min_i < 0) return;
            if (!(min_flags & FALCON_FLAG_SOF)) {
                if (c->rq_count >= FALCON_CORE_REORDER_SLOTS) {
                    c->rq[min_i].used = 0;
                    c->rq[min_i].len = 0;
                    c->rq_count--;
                    continue;
                }
                return;
            }
            int chain = 0;
            uint32_t cur = min_id;
            for (;;) {
                int found = 0;
                for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
                    if (c->rq[i].used && c->rq[i].block_id == cur) { found = 1; break; }
                }
                if (!found) break;
                chain++;
                cur++;
            }
            if (chain >= 3 || c->rq_count >= FALCON_CORE_REORDER_SLOTS) {
                c->reorder_started = 1;
                c->have_expect_block = 1;
                c->expect_block_id = min_id;
                video_reorder_drain(c);
                if (c->rq_count >= FALCON_CORE_REORDER_SLOTS) video_reorder_skip_hole(c);
            }
            return;
        }
    }
    if (!c->have_expect_block) {
        c->have_expect_block = 1;
        c->expect_block_id = block_id;
    }
    for (;;) {
        int32_t d = (int32_t)(block_id - c->expect_block_id);
        if (d < 0) {
            /* Before the first block reaches slice assembly, a slightly earlier block may
             * still arrive (start-of-stream reorder). Rewind the expectation once. */
            if (c->have_video_block ||
                (int32_t)(c->expect_block_id - block_id) > (int32_t)FALCON_CORE_REORDER_SLOTS)
                return;                       /* stale or already delivered */
            c->expect_block_id = block_id;
            continue;
        }
        if (d == 0) {
            handle_video_block(c, block_id, flags, data, len, 0);
            c->expect_block_id = block_id + 1u;
            video_reorder_drain(c);
            video_reorder_evict_aged_holes(c);
            if (c->rq_count >= FALCON_CORE_REORDER_SLOTS) video_reorder_skip_hole(c);
            return;
        }
        for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
            if (c->rq[i].used && c->rq[i].block_id == block_id) return;   /* duplicate */
        }
        if (c->rq_count < FALCON_CORE_REORDER_SLOTS) {
            int free_i = -1;
            for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
                if (!c->rq[i].used) { free_i = (int)i; break; }
            }
            if (free_i < 0) return;
            c->rq[free_i].used = 1;
            c->rq[free_i].block_id = block_id;
            c->rq[free_i].flags = flags;
            c->rq[free_i].ts_ms = c->last_ts_ms;
            c->rq[free_i].len = len;
            memcpy(c->rq[free_i].data, data, len);
            c->rq_count++;
            video_reorder_drain(c);
            video_reorder_evict_aged_holes(c);
            return;
        }
        /* Window full behind a hole: declare the missing block(s) lost and retry. */
        unsigned before = c->rq_count;
        video_reorder_skip_hole(c);
        if (c->rq_count >= before) return;        /* defensive: no progress */
    }
}

/* Flush the reorder window at end of stream: deliver all remaining blocks in ascending
 * order, recording gaps as they appear. */
static void video_reorder_finish(falcon_core_t *c)
{
    if (!c->reorder_started && c->rq_count > 0) {
        uint32_t min_id = c->rq[0].block_id;
        for (unsigned i = 0; i < FALCON_CORE_REORDER_SLOTS; i++) {
            if (c->rq[i].used && (int32_t)(c->rq[i].block_id - min_id) < 0)
                min_id = c->rq[i].block_id;
        }
        c->reorder_started = 1;
        c->have_expect_block = 1;
        c->expect_block_id = min_id;
        video_reorder_drain(c);
    }
    while (c->rq_count > 0) {
        unsigned before = c->rq_count;
        video_reorder_skip_hole(c);
        video_reorder_drain(c);
        if (c->rq_count >= before) {
            video_reorder_clear(c);
            return;
        }
    }
}

static void handle_msp_payload(falcon_core_t *c, const uint8_t *data, size_t len)
{
    if (!len) { c->stats.msp_ignored++; return; }
    const uint8_t subcmd = data[0];
    switch (subcmd) {
    case 0: /* heartbeat */
        c->stats.msp_heartbeat++;
        break;
    case 1: /* release */
        c->stats.msp_release++;
        c->stats.msp_clear++;
        memset(c->osd.staging, ' ', sizeof c->osd.staging);
        memset(c->osd.display, ' ', sizeof c->osd.display);
        c->osd.has_content = 0;
        break;
    case 2: /* clear screen */
        c->stats.msp_clear++;
        memset(c->osd.staging, ' ', sizeof c->osd.staging);
        break;
    case 3: /* write string: row, col, attr, chars... */
        c->stats.msp_write_string++;
        if (len >= 4) {
            unsigned row = data[1], col = data[2];
            if (row < FALCON_OSD_ROWS && col < FALCON_OSD_COLS) {
                for (size_t i = 4; i < len; i++) {
                    unsigned x = col + (unsigned)(i - 4);
                    if (x >= FALCON_OSD_COLS) break;
                    uint8_t ch = data[i];
                    if (ch == 0) break;
                    c->osd.staging[row * FALCON_OSD_COLS + x] =
                        (ch >= 32 && ch < 127) ? (char)ch : ' ';
                }
            }
        }
        break;
    case 4: /* draw screen */
        c->stats.msp_draw++;
        memcpy(c->osd.display, c->osd.staging, sizeof c->osd.display);
        c->osd.draws++;
        c->stats.osd_draws++;
        c->osd.has_content = 0;
        for (size_t i = 0; i < sizeof c->osd.display; i++)
            if (c->osd.display[i] != ' ') { c->osd.has_content = 1; break; }
        if (c->cfg.on_osd) c->cfg.on_osd(&c->osd, c->cfg.user);
        return;
    default:
        c->stats.msp_ignored++;
        break;
    }
    if (c->cfg.on_osd) c->cfg.on_osd(&c->osd, c->cfg.user);
}

static void on_block(uint32_t block_id, uint8_t stream_id, uint8_t flags,
                     const uint8_t *data, size_t len, void *user)
{
    falcon_core_t *c = (falcon_core_t *)user;
    if (!c || !data || !len) return;

    if (stream_id == FALCON_STREAM_TELEMETRY || (flags & FALCON_FLAG_TELEMETRY)) {
        c->stats.telemetry_blocks++;
        falcon_telemetry_t t;
        if (falcon_telemetry_decode(data, len, &t) == 0) {
            c->stats.telemetry_ok++;
            c->telem = t;
            c->have_telem = 1;
            if (c->cfg.on_telemetry) c->cfg.on_telemetry(&c->telem, c->cfg.user);
        } else {
            c->stats.telemetry_bad++;
        }
        return;
    }
    if (stream_id == FALCON_STREAM_MSP) {
        c->stats.msp_blocks++;
        c->stats.msp_bytes += len;
        handle_msp_payload(c, data, len);
        return;
    }
    if (stream_id != FALCON_STREAM_VIDEO) return;

    c->stats.video_blocks++;
    video_reorder_push(c, block_id, flags, data, len);
}

static void on_subblock(const falcon_sbi_hdr_t *hdr, const uint8_t *payload, void *user)
{
    falcon_core_t *c = (falcon_core_t *)user;
    if (hdr->stream_id == FALCON_STREAM_TELEMETRY || (hdr->ver_flags & FALCON_FLAG_TELEMETRY)) {
        if (c->telem_rx.has_emitted &&
            (int32_t)(hdr->block_id - c->telem_rx.last_emitted_block_id) < 0 &&
            c->telem_rx.last_emitted_block_id > 32u && hdr->block_id < 16u) {
            falcon_rx_init(&c->telem_rx, on_block, c);
        }
        c->stats.telemetry_subblocks++;
        falcon_rx_feed_subblock(&c->telem_rx, hdr, payload);
    } else if (hdr->stream_id == FALCON_STREAM_MSP) {
        if (c->msp_rx.has_emitted &&
            (int32_t)(hdr->block_id - c->msp_rx.last_emitted_block_id) < 0 &&
            c->msp_rx.last_emitted_block_id > 32u && hdr->block_id < 16u) {
            falcon_rx_init(&c->msp_rx, on_block, c);
        }
        c->stats.msp_subblocks++;
        falcon_rx_feed_subblock(&c->msp_rx, hdr, payload);
    } else if (hdr->stream_id == FALCON_STREAM_VIDEO) {
        uint8_t parity = (hdr->fec_n >= hdr->fec_k) ? (uint8_t)(hdr->fec_n - hdr->fec_k) : 0u;
        int reboot_jump = 0;
        int32_t d = 0;
        if (c->have_video_rx_block) {
            d = (int32_t)(hdr->block_id - c->max_video_rx_block_id);
            /* Only a backwards jump (signed d < 0) indicates a VTX reboot; a forward
             * 32-bit wrap (e.g. 0xFFFFFFFF -> 0, d == +1) must NOT reset the receiver. */
            if (d < 0 &&
                ((c->max_video_rx_block_id > 64u && hdr->block_id < 32u) ||
                 (d < -64 && (uint32_t)(c->max_video_rx_block_id - hdr->block_id) < 0x40000000u))) {
                reboot_jump = 1;
            }
        }
        int parity_changed = (c->have_video_fec_parity && parity != c->last_video_fec_parity);
        /* Only treat a parity jump as a VTX preset switch when accompanied by a backwards
         * block-id discontinuity (not a forward 32-bit wrap). */
        int preset_switch = (parity_changed && c->have_video_rx_block && d < 0 &&
                             (hdr->block_id == 0u ||
                              (c->max_video_rx_block_id > 64u && hdr->block_id < 32u) ||
                              d < -64));
        if (reboot_jump || preset_switch) {
            falcon_core_reset_video(c);
        }
        if (!c->have_video_rx_block || (int32_t)(hdr->block_id - c->max_video_rx_block_id) > 0) {
            c->max_video_rx_block_id = hdr->block_id;
            c->have_video_rx_block = 1;
        }
        c->last_video_fec_parity = parity;
        c->have_video_fec_parity = 1;
        c->stats.video_subblocks++;
        c->stats.video_subblocks_valid++;
        falcon_rx_feed_subblock(&c->video_rx, hdr, payload);
    }
}

falcon_core_t *falcon_core_create(const falcon_core_cfg_t *cfg)
{
    falcon_core_t *c = (falcon_core_t *)calloc(1, sizeof(*c));
    if (!c) return NULL;
    if (cfg) c->cfg = *cfg;
    if (!c->cfg.max_packet) c->cfg.max_packet = FALCON_CORE_DEFAULT_MAX_PACKET;
    c->need_idr = 1;
    memset(c->osd.staging, ' ', sizeof c->osd.staging);
    memset(c->osd.display, ' ', sizeof c->osd.display);
    falcon_rx_init(&c->video_rx, on_block, c);
    falcon_rx_init(&c->telem_rx, on_block, c);
    falcon_rx_init(&c->msp_rx, on_block, c);
    return c;
}

void falcon_core_destroy(falcon_core_t *c)
{
    if (!c) return;
    free(c->slice);
    free(c->au);
    free(c->au_out);
    free(c);
}

static void apply_pending_video_ops(falcon_core_t *c)
{
    if (c->pending_reset_video) {
        c->pending_reset_video = 0;
        c->pending_idr_relock = 0;
        falcon_core_reset_video(c);
    } else if (c->pending_idr_relock) {
        c->pending_idr_relock = 0;
        falcon_core_request_idr_relock(c);
    }
}

static size_t feed_done(falcon_core_t *c, size_t ret)
{
    if (c->feed_depth > 0) c->feed_depth--;
    if (c->feed_depth == 0) apply_pending_video_ops(c);
    return ret;
}

size_t falcon_core_feed_packet(falcon_core_t *c, const uint8_t *pkt, size_t len, uint32_t ts_ms)
{
    if (!c || !pkt) return 0;
    c->finished = 0;
    if (c->have_ts) {
        int32_t delta = (int32_t)(ts_ms - c->last_ts_ms);
        if (delta < 0) {
            if (-(int64_t)delta > FALCON_CORE_TS_RESTART_BACK_MS) {
                restart_stream(c);
            } else {
                /* Small backwards scatter (worker/transport jitter): keep ordering,
                 * do not wipe the receiver state. */
                ts_ms = c->last_ts_ms;
            }
        }
    }
    c->have_ts = 1;
    c->last_ts_ms = ts_ms;
    c->cur_ts_ms = ts_ms;
    c->stats.records++;
    c->stats.bytes_in += len;
    c->feed_depth++;

    if (len < FALCON_SUBBLOCK_SIZE) {
        c->stats.packets_short++;
        return feed_done(c, 0);
    }
    if (len > c->cfg.max_packet) {
        c->stats.packets_oversize++;
        c->stats.fatal_errors++;
        return feed_done(c, 0);
    }
    if (len % FALCON_SUBBLOCK_SIZE != 0) c->stats.packets_unaligned++;

    /* Strict 256-byte walk: no length field inside the packet advances the offset. */
    size_t subs = len / FALCON_SUBBLOCK_SIZE;
    size_t valid = 0;
    for (size_t i = 0; i < subs; i++) {
        c->stats.subblocks_total++;
        falcon_sbi_hdr_t hdr;
        const uint8_t *pay = NULL;
        if (falcon_sbi_validate_subblock(pkt + i * FALCON_SUBBLOCK_SIZE, &hdr, &pay) != 0) {
            c->stats.subblocks_invalid++;
            continue;
        }
        valid++;
        c->stats.subblocks_valid++;
        on_subblock(&hdr, pay, c);
    }
    c->stats.video_fec_recovered = c->video_fec_base + c->video_rx.blocks_fec_recovered;
    c->stats.video_dropped = c->video_dropped_base + c->video_rx.blocks_dropped;
    return feed_done(c, valid);
}

void falcon_core_finish(falcon_core_t *c)
{
    if (!c || c->finished) return;
    c->finished = 1;
    c->feed_depth++;
    video_reorder_finish(c);
    if (c->in_slice) {                  /* incomplete slice without EOF: not delivered */
        c->stats.video_slices_aborted++;
        c->in_slice = 0;
        c->slice_len = 0;
        damage_current_picture(c, c->slice_idr != 0, 0u);
        c->slice_idr = 0;
    }
    if (!c->au_damaged) flush_au(c);
    else reset_au_state(c);
    (void)feed_done(c, 0);
}

void falcon_core_request_idr_relock(falcon_core_t *c)
{
    if (!c) return;
    if (c->feed_depth > 0) {          /* called reentrantly from on_au/on_telemetry */
        c->pending_idr_relock = 1;
        return;
    }
    video_reorder_clear(c);
    if (c->in_slice) {
        c->in_slice = 0;
        c->slice_len = 0;
    }
    reset_au_state(c);
    c->pic_slices_expected = 0;
    c->au_damaged = 0;
    c->consec_damaged_pics = 0;
    c->damage_relock_pending = 0;
    c->need_idr = 1;
}

void falcon_core_reset_video(falcon_core_t *c)
{
    if (!c) return;
    if (c->feed_depth > 0) {          /* called reentrantly from a feed callback */
        c->pending_reset_video = 1;
        return;
    }
    video_reorder_clear(c);
    if (c->in_slice) {
        c->stats.video_slices_aborted++;
        c->in_slice = 0;
        c->slice_len = 0;
        c->slice_idr = 0;
    }
    reset_au_state(c);
    c->video_fec_base += c->video_rx.blocks_fec_recovered;
    c->video_dropped_base += c->video_rx.blocks_dropped;
    falcon_rx_init(&c->video_rx, on_block, c);
    c->have_video_block = 0;
    c->last_video_block_id = 0;
    c->have_video_rx_block = 0;
    c->max_video_rx_block_id = 0;
    c->have_video_fec_parity = 0;
    c->last_video_fec_parity = 0;
    c->pic_slices_expected = 0;
    c->au_damaged = 0;
    c->consec_damaged_pics = 0;
    c->damage_relock_pending = 0;
    c->need_idr = 1;
}

void falcon_core_reset_streams(falcon_core_t *c)
{
    if (!c) return;
    falcon_core_reset_video(c);
    falcon_rx_init(&c->telem_rx, on_block, c);
    falcon_rx_init(&c->msp_rx, on_block, c);
    c->have_ts = 0;
    c->last_ts_ms = 0;
}

int falcon_core_get_sps(const falcon_core_t *c, const uint8_t **nal, size_t *len)
{
    if (!c || !c->sps_len) return 0;
    if (nal) *nal = c->sps;
    if (len) *len = c->sps_len;
    return 1;
}

const falcon_stats_t *falcon_core_stats(const falcon_core_t *c)
{
    return c ? &c->stats : NULL;
}

const falcon_telemetry_t *falcon_core_telemetry(const falcon_core_t *c)
{
    return c ? &c->telem : NULL;
}

int falcon_core_has_telemetry(const falcon_core_t *c)
{
    return c ? c->have_telem : 0;
}

const falcon_osd_t *falcon_core_osd(const falcon_core_t *c)
{
    return c ? &c->osd : NULL;
}

const char *falcon_telemetry_rf_state_name(uint8_t rf_state)
{
    switch (rf_state) {
    case FALCON_RF_STATE_FLIGHT: return "FLIGHT";
    case FALCON_RF_STATE_USB_SAFE_OFF: return "USB_SAFE_OFF";
    case FALCON_RF_STATE_USB_BENCH_ON: return "USB_BENCH_ON";
    case FALCON_RF_STATE_SAFE_MODE: return "SAFE_MODE";
    case FALCON_RF_STATE_FLASH_PREP: return "FLASH_PREP";
    default: return "UNKNOWN";
    }
}
