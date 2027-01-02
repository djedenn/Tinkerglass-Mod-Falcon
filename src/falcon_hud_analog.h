// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * falcon_hud_analog.h — Tinkerglass mods/analog-style antenna-strength &
 * compact signal HUD for Falcon's tg_popup overlay card (osd_diag = false).
 *
 * Ported from Tinkerglass `mods/analog` (AGPL-3.0-or-later):
 *   - view/g3_analog_hud.h (reception HUD renderer from AnalG3N by yi5,
 *     https://codeberg.org/yi5/AnalG3N, used under AGPL-3.0-or-later with
 *     the author's permission), and
 *   - view/hud.c (bar thresholds, dB settling and quality rules).
 *
 * The renderer draws the same centered single-row pill (56 px high, 12 px
 * rounded corners, #050a10 at 0.54 alpha, baked drop shadow, DJI italic stroke
 * font, goggles icon with active-antenna mask, slanted 4-bar meters) at the
 * top of Falcon's fixed overlay card, fed live by Sparrow2's profiler snapshot
 * (ant_pwr[4], nf_pwr, gain_db). It is not part of the SDR/DSP/video path.
 */
#ifndef FALCON_HUD_ANALOG_HEADER_H
#define FALCON_HUD_ANALOG_HEADER_H

#include <stdint.h>

#include "falcon_hud.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_HUD_ANALOG_HEIGHT      56
#define FALCON_HUD_ANALOG_MAX_W  FALCON_HUD_W

/* What the analog-style strip shows for one publish. Stored in the HUD digest so
 * unchanged (settled) values skip pixel rendering and tg_popup_write_card(). */
typedef struct {
    int active;             /* 1 = analog-style strip owns the top of the card */
    int live;               /* 1 = video/link live */
    int signal_ok;          /* 1 = live and signal above the tracked noise floor */
    int level_db;           /* strongest antenna, gain/noise-compensated dB */
    int snr_db;             /* strongest antenna SNR in dB (valid when snr_valid) */
    int snr_valid;          /* 1 when nf_pwr produced a real SNR */
    int ant_level_db[4];    /* per-antenna level, mask-bit order R0 R1 A2 A3 */
    int bars[4];            /* 0..4 per antenna, mask-bit order R0 R1 A2 A3 */
    int quality;            /* 1 red, 2 amber, 3 good */
    unsigned used_mask;     /* active/contributing antennas, mask-bit order R0 R1 A2 A3 */
    int mrc;                /* 1 when used_mask has more than one antenna */
    unsigned channel;       /* 5 GHz channel number */
    unsigned bw_mhz;        /* 10 or 20 */
    unsigned freq_mhz;      /* 5000 + 5 * channel */
    int have_fcs;           /* 1 when fcs_pct is available */
    int fcs_pct;            /* 0..100 integer FCS-ok percentage */
    int best_ant;           /* strongest/best antenna index 0..3 or -1 */
    int ant_sides;          /* 0 = foldout, 3 = forehead (from Sparrow2 config) */
} falcon_hud_analog_view_t;

typedef struct falcon_hud_analog falcon_hud_analog_t;

/* Gain/noise-compensated per-antenna level in the analog -55/-65/-75/-85 dB
 * scale. ant_pwr and nf_pwr are the Sparrow2 profiler's <<4 AC mean-power
 * units; gain_db is the live RX gain (-10..+35 dB). Noise power is subtracted
 * before conversion so noise-only antennas fall to 0 bars, and the -gain_db
 * term keeps the level unchanged across AGC gain steps. Returns -120 when
 * there is no signal above the noise floor. */
int falcon_hud_analog_level_db(uint32_t ant_pwr, uint32_t nf_pwr, int gain_db);

/* Strongest-signal SNR for one antenna: 10*log10((ant_pwr - nf_pwr)/nf_pwr).
 * Returns -120 when nf_pwr is 0 or no signal is above the noise floor. */
int falcon_hud_analog_snr_db(uint32_t ant_pwr, uint32_t nf_pwr);

/* Ported analog bar thresholds: >= -55 -> 4, >= -65 -> 3, >= -75 -> 2,
 * >= -85 -> 1, else 0. */
int falcon_hud_analog_bars(int level_db);

/* Fixed-size workspace + settling state (allocated once; zero per-frame malloc). */
falcon_hud_analog_t *falcon_hud_analog_create(void);
void falcon_hud_analog_destroy(falcon_hud_analog_t *a);

/* Update settling/debounce state from the frame and fill `out`. Called only
 * while osd_diag is false (once per HUD publish, ~5 Hz). */
void falcon_hud_analog_prepare(falcon_hud_analog_t *a, const falcon_hud_frame_t *f,
                               falcon_hud_analog_view_t *out);

/* Draw the pill at the top of the fixed overlay card `px` (w x h, premultiplied
 * BGRA words, 0xAARRGGBB). `v` is the settled view from prepare/digest. */
void falcon_hud_analog_render(falcon_hud_analog_t *a, const falcon_hud_analog_view_t *v,
                              uint32_t *px, int w, int h);

#ifdef __cplusplus
}
#endif
#endif /* FALCON_HUD_ANALOG_HEADER_H */
