/*
 * falcon_hud.h — on-screen HUD + idle/alert card for falcon_rx, published with the verified
 * tinkerglass SDK 1.5.0 overlay-card API: tg_popup.h frames in $TG_RUN_ROOT/display/overlay
 * while holding flock(LOCK_EX) on $TG_RUN_ROOT/display/overlay.lock. core.display draws the
 * card above VIDEO0 while the GUI is shown with a non-zero lease alpha (analog's pattern).
 *
 * One fixed-size transparent premultiplied-BGRA card carries:
 *   - idle/alert: Obsidian card with Crimson accent, Falcon logo, title and wrapped status line;
 *   - live with osd_diag=1: compact status/telemetry bar with mini Falcon logo, FPS, loss %,
 *     VTX deg C, channel/MHz, USB_SAFE badge, and 53x20 MSP DisplayPort OSD canvas when
 *     osd_enabled is set;
 *   - live with osd_diag=0: ported Tinkerglass mods/analog-style 4-antenna strength pill
 *     (falcon_hud_analog.c, AGPL-3.0-or-later) fed live by Sparrow2 ant_pwr[4]/nf_pwr/gain_db,
 *     plus the same 53x20 MSP DisplayPort OSD canvas when osd_enabled is set.
 *
 * Includes canonical state dirty-skip: identical frames skip both pixel rendering and
 * tg_popup_write_card() completely for near-zero idle CPU.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FALCON_HUD_HEADER_H
#define FALCON_HUD_HEADER_H

#include <stddef.h>
#include <stdint.h>

#include "falcon_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_HUD_W         1280
#define FALCON_HUD_H         504
#define FALCON_HUD_X         320
#define FALCON_HUD_Y         24
#define FALCON_HUD_BAR_H     60
#define FALCON_HUD_IDLE_TEXT "Waiting for Falcon signal..."

typedef struct falcon_hud falcon_hud_t;

typedef struct {
    int live;                       /* 1 = bar + OSD, 0 = waiting/alert card */
    int alert;                      /* 1 = crimson/amber alert border on idle card */
    int osd_enabled;                /* toggle the 53x20 MSP DisplayPort overlay */
    int osd_diag;                   /* 1 = compact live VTX/RX diagnostics line (mod osd_diag) */
    int have_telem;
    float fps;                      /* VTX-reported encoder FPS (TLM2) */
    float dec_fps;                  /* on-goggles decoded video AU FPS */
    char res[24];                   /* active decoded resolution, e.g. 1920x1080 */
    unsigned mcs;                   /* TLM2 MCS */
    unsigned kbps;                  /* TLM2 bitrate kbps */
    float p95_ms;                   /* sparrow2_sdr p95 burst latency ms */
    unsigned drops;                 /* TLM2 waybeam ring drops + RX ring/reorder drops */
    float fcs_pct;                  /* FCS ok percentage (negative = n/a) */
    unsigned mrc_retries;           /* coherent MRC retry attempts */
    unsigned mrc_recovered;         /* coherent MRC recoveries */
    int clip;                       /* 1 = near-full-scale I/Q (clipping) recently seen */
    int gain_db;                    /* live Sparrow2 gain (dB) */
    int agc_en;                     /* 1 when host-paced live AGC is active */
    float vtx_temp_c;
    unsigned channel;
    unsigned bw_mhz;
    unsigned rf_state;              /* FALCON_RF_STATE_* */
    unsigned loss_permille;         /* 0..1000 (1000 = 100.0 %) */
    /* Live Sparrow2 profiler snapshot for the analog-style HUD (osd_diag=0). */
    uint32_t ant_pwr[4];            /* per-antenna mean AC power <<4 (mask bits R0 R1 A2 A3) */
    uint32_t nf_pwr;                /* tracked noise-floor power, same units */
    unsigned ant_mask;              /* active/contributing antennas bitmask (R0 R1 A2 A3) */
    int active_ant;                 /* best/selected antenna index 0..3, or -1 */
    int ant_sides;                  /* 0 = foldout, 3 = forehead */
    int ant_valid;                  /* 1 when ant_pwr/nf_pwr are populated (sparrow2_sdr) */
    char title[64];                 /* optional card title; empty = FALCON_HUD_IDLE_TEXT */
    char detail[128];               /* idle/alert subtitle (wraps cleanly to 2 lines) */
    char osd[FALCON_OSD_COLS * FALCON_OSD_ROWS];
} falcon_hud_frame_t;

/* Take the overlay lock and allocate the card. Returns NULL when no run directory exists or
 * another writer keeps the overlay (core.display polls it with LOCK_SH every 20 ms). */
falcon_hud_t *falcon_hud_create(void);
/* Publish the rendered frame; skips render and write completely when state is unchanged.
 * Returns 0 on success, -1 on error. */
int falcon_hud_publish(falcon_hud_t *h, const falcon_hud_frame_t *frame);
/* Total number of frames actually rendered and published (excludes dirty-skipped calls). */
uint64_t falcon_hud_writes(const falcon_hud_t *h);
/* Unlink the card, drop the lock and free everything. Safe on NULL. */
void falcon_hud_destroy(falcon_hud_t *h);
/* Overlay file path while the lock is held, else NULL (diagnostics / tests). */
const char *falcon_hud_path(const falcon_hud_t *h);

#ifdef __cplusplus
}
#endif
#endif /* FALCON_HUD_HEADER_H */
