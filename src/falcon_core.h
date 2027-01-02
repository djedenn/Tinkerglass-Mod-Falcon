/*
 * falcon_core.h — transport-independent Falcon v2 (falcon-link) receiver core.
 *
 * Ingests raw 256-byte-aligned SBI packets (from .flc replay, usb_bulk, tcp_bridge, or a future
 * radio transport), recovers each stream's Reed-Solomon blocks with the frozen falcon-link
 * library, caches H.265 VPS/SPS/PPS parameter sets, gates delivery on IDR re-lock, assembles
 * Annex-B H.265 access units from video slices, decodes TLM2 telemetry and applies stream-2
 * MSP DisplayPort commands to a 53x20 OSD canvas.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_CORE_H
#define FALCON_CORE_H

#include <stddef.h>
#include <stdint.h>

#include "falcon_link.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_OSD_COLS 53
#define FALCON_OSD_ROWS 20

#define FALCON_CORE_DEFAULT_MAX_PACKET   65536u
#define FALCON_CORE_MAX_SLICE_BYTES      (2u << 20)
#define FALCON_CORE_MAX_AU_BYTES         (4u << 20)
#define FALCON_CORE_MAX_PS_BYTES         512u

typedef struct {
    uint64_t records;              /* packets handed to falcon_core_feed_packet */
    uint64_t bytes_in;
    uint64_t packets_short;        /* shorter than one SBI sub-block */
    uint64_t packets_unaligned;    /* length not a multiple of 256 (trailing bytes ignored) */
    uint64_t packets_oversize;     /* longer than max_packet (dropped) */
    uint64_t subblocks_total;
    uint64_t subblocks_valid;
    uint64_t subblocks_invalid;    /* bad magic/version/bounds/CRC16 */
    uint64_t video_subblocks;
    uint64_t video_subblocks_valid; /* stream-0 valid subblocks only (for watchdog gating) */
    uint64_t telemetry_subblocks;
    uint64_t msp_subblocks;
    uint64_t video_blocks;         /* FEC-decoded video blocks (callbacks) */
    uint64_t video_fec_recovered;
    uint64_t video_dropped;        /* receiver ring evictions (falcon-link blocks_dropped) */
    uint64_t video_slices_ok;      /* complete slices (SOF..EOF) */
    uint64_t video_slices_aborted; /* slice still open when the next SOF arrived */
    uint64_t video_slices_midloss; /* slice dropped after a missing block inside it */
    uint64_t video_gap_drops;      /* lost video blocks inferred from block_id gaps */
    uint64_t video_aus;            /* complete Annex-B access units delivered */
    uint64_t video_au_bytes;
    uint64_t video_au_idr;
    uint64_t video_au_overflows;
    uint64_t video_aus_dropped_wait_idr; /* orphaned non-IDR AUs dropped while awaiting IDR */
    uint64_t video_idr_relocks;    /* clean IDR locks / re-locks performed */
    uint64_t video_ref_gap_relocks;/* pictures dropped/re-locked after unrecovered block/slice loss */
    uint64_t video_damage_idr_relocks; /* clean IDR re-locks forced by >=2 consecutive damaged pictures or a large block gap */
    uint64_t telemetry_blocks;
    uint64_t telemetry_ok;
    uint64_t telemetry_bad;
    uint64_t msp_blocks;
    uint64_t msp_bytes;
    uint64_t msp_heartbeat;
    uint64_t msp_release;
    uint64_t msp_clear;
    uint64_t msp_write_string;
    uint64_t msp_draw;
    uint64_t msp_ignored;
    uint64_t osd_draws;
    uint64_t fatal_errors;         /* allocation/size failures; 0 on a healthy replay */
} falcon_stats_t;

typedef struct {
    char staging[FALCON_OSD_COLS * FALCON_OSD_ROWS];
    char display[FALCON_OSD_COLS * FALCON_OSD_ROWS];
    int has_content;
    uint64_t draws;
} falcon_osd_t;

typedef struct {
    /* Complete Annex-B H.265 access unit (valid until the callback returns). */
    void (*on_au)(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user);
    /* Decoded TLM2 telemetry (valid until the callback returns). */
    void (*on_telemetry)(const falcon_telemetry_t *t, void *user);
    /* OSD canvas after an MSP DisplayPort command (valid until the callback returns). */
    void (*on_osd)(const falcon_osd_t *osd, void *user);
    void *user;
    size_t max_packet;             /* 0 = FALCON_CORE_DEFAULT_MAX_PACKET */
} falcon_core_cfg_t;

typedef struct falcon_core falcon_core_t;

falcon_core_t *falcon_core_create(const falcon_core_cfg_t *cfg);
void falcon_core_destroy(falcon_core_t *c);

/* Ingest one raw received SBI packet (multiple of 256 bytes; no 802.11 FCS pass needed).
 * Returns the number of valid SBI sub-blocks accepted from the packet. */
size_t falcon_core_feed_packet(falcon_core_t *c, const uint8_t *pkt, size_t len, uint32_t ts_ms);

/* End of stream: drops an incomplete slice and emits the pending access unit, if any. */
void falcon_core_finish(falcon_core_t *c);

/* Drop orphaned non-IDR pictures until the next IDR (prepending cached VPS/SPS/PPS if missing).
 * Block/slice loss normally drops only the damaged picture and resumes at the next clean
 * picture boundary; a lost IDR (or this explicit request) requires an IDR re-lock. */
void falcon_core_request_idr_relock(falcon_core_t *c);

/* Reset video RS ring, reorder window, slice/AU buffers, and require IDR re-lock
 * (e.g. on VTX reboot / LiPo swap / preset switch or stalled AU watchdog). */
void falcon_core_reset_video(falcon_core_t *c);

/* Reset RS rings, slice/AU buffers, and require an IDR re-lock (e.g. on reconnect/source switch). */
void falcon_core_reset_streams(falcon_core_t *c);

/* Returns 1 and outputs pointer/length to cached Annex-B SPS (with start code), or 0 if none. */
int falcon_core_get_sps(const falcon_core_t *c, const uint8_t **nal, size_t *len);

const falcon_stats_t *falcon_core_stats(const falcon_core_t *c);
const falcon_telemetry_t *falcon_core_telemetry(const falcon_core_t *c);
int falcon_core_has_telemetry(const falcon_core_t *c);
const falcon_osd_t *falcon_core_osd(const falcon_core_t *c);
const char *falcon_telemetry_rf_state_name(uint8_t rf_state);

#ifdef __cplusplus
}
#endif
#endif /* FALCON_CORE_H */
