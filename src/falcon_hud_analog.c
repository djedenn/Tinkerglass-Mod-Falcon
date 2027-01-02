// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * falcon_hud_analog.c — Tinkerglass mods/analog-style antenna-strength &
 * compact signal HUD for Falcon's tg_popup overlay card (osd_diag = false).
 *
 * Ported from Tinkerglass `mods/analog` (AGPL-3.0-or-later):
 *   - view/g3_analog_hud.h (reception HUD renderer from AnalG3N by yi5,
 *     https://codeberg.org/yi5/AnalG3N, used under AGPL-3.0-or-later with its
 *     author's permission, 2026-12-13), and
 *   - view/hud.c (bar thresholds -55/-65/-75/-85 dB, 1/2 dB settling deadband,
 *     sync/quality colouring and the 2 s low-level amber debounce).
 *
 * Adapted for Falcon: fixed 1280x504 overlay card (top 56 px strip), all four
 * Sparrow2 antennas shown live from the profiler snapshot (ant_pwr[4], nf_pwr,
 * gain_db), noise-subtracted and gain-compensated so AGC steps do not move the
 * bars; channel/frequency, 10/20 MHz, SNR, FCS link quality and active/MRC
 * antenna indicators replace the analog channel/dB/battery fields. The
 * renderer keeps the analog code's zero-libm SDF/premultiplied ARGB pipeline.
 * No decoders, SDR threads, subprocesses or file I/O are touched here.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_hud_analog.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- Scaling math (Falcon adaptation of mods/analog's dB scale) --------- */

/* 10*log10(2048^2 << 4): stored full-scale mean AC power (2^26). */
#define FH_FS_DB    78.267f
/* Calibration bias so an AGC-target frame at max +35 dB gain sits near -52 dB,
 * inside mods/analog's -55/-65/-75/-85 dB bar thresholds. */
#define FH_BIAS_DB  3.0f
#define FH_NO_DB    (-120)

int falcon_hud_analog_level_db(uint32_t ant_pwr, uint32_t nf_pwr, int gain_db)
{
    if (ant_pwr == 0u) return FH_NO_DB;
    uint32_t sig = ant_pwr;
    if (nf_pwr > 0u) {
        if (ant_pwr <= nf_pwr) return FH_NO_DB;
        sig = ant_pwr - nf_pwr;
    }
    if (gain_db < -60) gain_db = -60;
    if (gain_db > 60) gain_db = 60;
    float db = 10.0f * log10f((float)sig) - (float)gain_db - FH_FS_DB - FH_BIAS_DB;
    if (db < (float)FH_NO_DB) db = (float)FH_NO_DB;
    if (db > 0.0f) db = 0.0f;
    return (int)lrintf(db);
}

int falcon_hud_analog_snr_db(uint32_t ant_pwr, uint32_t nf_pwr)
{
    if (ant_pwr == 0u || nf_pwr == 0u || ant_pwr <= nf_pwr) return FH_NO_DB;
    uint32_t sig = ant_pwr - nf_pwr;
    float snr = 10.0f * log10f((float)sig / (float)nf_pwr);
    if (snr < -60.0f) snr = -60.0f;
    if (snr > 90.0f) snr = 90.0f;
    return (int)lrintf(snr);
}

int falcon_hud_analog_bars(int level_db)
{
    if (level_db >= -55) return 4;
    if (level_db >= -65) return 3;
    if (level_db >= -75) return 2;
    if (level_db >= -85) return 1;
    return 0;
}

/* ---- Ported renderer primitives (mods/analog view/g3_analog_hud.h) ------- */

static inline float fh_fabsf(float x) { return x < 0.0f ? -x : x; }
static inline float fh_minf(float a, float b) { return a < b ? a : b; }
static inline float fh_maxf(float a, float b) { return a > b ? a : b; }
static inline float fh_clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float fh_sqrtf(float x)
{
    if (x <= 0.0f) return 0.0f;
    union { float f; uint32_t u; } v;
    v.f = x;
    v.u = 0x1fbd1df5u + (v.u >> 1);
    float y = v.f;
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return y;
}

static inline float fh_cov(float d, float aa)
{
    float t = fh_clampf(0.5f - d / aa, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline void fh_blend_px(uint32_t *dst, uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    if (a == 0u) return;
    uint32_t sr = ((uint32_t)r * a + 127u) / 255u;
    uint32_t sg = ((uint32_t)g * a + 127u) / 255u;
    uint32_t sb = ((uint32_t)b * a + 127u) / 255u;
    if (a == 255u) {
        *dst = (255u << 24) | (sr << 16) | (sg << 8) | sb;
        return;
    }
    uint32_t d = *dst;
    uint32_t da = d >> 24;
    if (da == 0u) {
        *dst = ((uint32_t)a << 24) | (sr << 16) | (sg << 8) | sb;
        return;
    }
    uint32_t ia = 255u - a;
    uint32_t oa = a + ((da * ia + 127u) / 255u);
    uint32_t or_ = sr + ((((d >> 16) & 0xffu) * ia + 127u) / 255u);
    uint32_t og  = sg + ((((d >>  8) & 0xffu) * ia + 127u) / 255u);
    uint32_t ob  = sb + ((( d        & 0xffu) * ia + 127u) / 255u);
    if (oa  > 255u) oa  = 255u;
    if (or_ > 255u) or_ = 255u;
    if (og  > 255u) og  = 255u;
    if (ob  > 255u) ob  = 255u;
    *dst = (oa << 24) | (or_ << 16) | (og << 8) | ob;
}

static inline void fh_plot(uint32_t *buf, int w, int h, int x, int y,
                           uint32_t rgb, float alpha)
{
    if (x < 0 || x >= w || y < 0 || y >= h || alpha <= 0.002f) return;
    int ai = (int)(alpha * 255.0f + 0.5f);
    if (ai <= 0) return;
    if (ai > 255) ai = 255;
    fh_blend_px(&buf[y * w + x],
                (uint8_t)((rgb >> 16) & 0xffu),
                (uint8_t)((rgb >>  8) & 0xffu),
                (uint8_t)( rgb        & 0xffu),
                (uint8_t)ai);
}

static inline float fh_sd_seg(float px, float py, float ax, float ay, float bx, float by)
{
    float pax = px - ax, pay = py - ay;
    float bax = bx - ax, bay = by - ay;
    float denom = bax * bax + bay * bay;
    float h = (denom > 1e-6f) ? fh_clampf((pax * bax + pay * bay) / denom, 0.0f, 1.0f) : 0.0f;
    float dx = pax - bax * h;
    float dy = pay - bay * h;
    return fh_sqrtf(dx * dx + dy * dy);
}

static inline float fh_sd_rrect(float px, float py, float cx, float cy,
                                float hw, float hh, float rad)
{
    float qx = fh_fabsf(px - cx) - (hw - rad);
    float qy = fh_fabsf(py - cy) - (hh - rad);
    float ox = fh_maxf(qx, 0.0f);
    float oy = fh_maxf(qy, 0.0f);
    return fh_sqrtf(ox * ox + oy * oy) + fh_minf(fh_maxf(qx, qy), 0.0f) - rad;
}

static void fh_draw_capsule(uint32_t *buf, int w, int h,
                            float ax, float ay, float bx, float by,
                            float radius, uint32_t rgb, float alpha)
{
    float pad = radius + 1.5f;
    int x0 = (int)(fh_minf(ax, bx) - pad);
    int x1 = (int)(fh_maxf(ax, bx) + pad) + 1;
    int y0 = (int)(fh_minf(ay, by) - pad);
    int y1 = (int)(fh_maxf(ay, by) + pad) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float py = (float)y + 0.5f;
        for (int x = x0; x < x1; x++) {
            float d = fh_sd_seg((float)x + 0.5f, py, ax, ay, bx, by) - radius;
            float c = fh_cov(d, 1.05f);
            if (c > 0.002f) fh_plot(buf, w, h, x, y, rgb, alpha * c);
        }
    }
}

static void fh_draw_circle(uint32_t *buf, int w, int h,
                           float cx, float cy, float radius,
                           uint32_t rgb, float alpha)
{
    float pad = radius + 1.5f;
    int x0 = (int)(cx - pad), x1 = (int)(cx + pad) + 1;
    int y0 = (int)(cy - pad), y1 = (int)(cy + pad) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float dy = ((float)y + 0.5f) - cy;
        for (int x = x0; x < x1; x++) {
            float dx = ((float)x + 0.5f) - cx;
            float d = fh_sqrtf(dx * dx + dy * dy) - radius;
            float c = fh_cov(d, 1.05f);
            if (c > 0.002f) fh_plot(buf, w, h, x, y, rgb, alpha * c);
        }
    }
}

static void fh_draw_rot_rrect(uint32_t *buf, int w, int h,
                              float cx, float cy, float hw, float hh, float rad,
                              float ca, float sa, uint32_t rgb, float alpha)
{
    float ext = fh_sqrtf(hw * hw + hh * hh) + 2.0f;
    int x0 = (int)(cx - ext), x1 = (int)(cx + ext) + 1;
    int y0 = (int)(cy - ext), y1 = (int)(cy + ext) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float dy = ((float)y + 0.5f) - cy;
        for (int x = x0; x < x1; x++) {
            float dx = ((float)x + 0.5f) - cx;
            float lx =  dx * ca + dy * sa;
            float ly = -dx * sa + dy * ca;
            float d = fh_sd_rrect(lx, ly, 0.0f, 0.0f, hw, hh, rad);
            float c = fh_cov(d, 1.05f);
            if (c > 0.002f) fh_plot(buf, w, h, x, y, rgb, alpha * c);
        }
    }
}

static float fh_sd_poly(float px, float py, const float (*pts)[2], int n)
{
    float min_d2 = 1e9f;
    float s = 1.0f;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        float ex = pts[j][0] - pts[i][0];
        float ey = pts[j][1] - pts[i][1];
        float wx = px - pts[i][0];
        float wy = py - pts[i][1];
        float denom = ex * ex + ey * ey;
        float t = (denom > 1e-6f) ? fh_clampf((wx * ex + wy * ey) / denom, 0.0f, 1.0f) : 0.0f;
        float bx = wx - ex * t;
        float by = wy - ey * t;
        float d2 = bx * bx + by * by;
        if (d2 < min_d2) min_d2 = d2;

        int c0 = (py >= pts[i][1]);
        int c1 = (py <  pts[j][1]);
        int c2 = (ex * wy > ey * wx);
        if ((c0 && c1 && c2) || (!c0 && !c1 && !c2)) s = -s;
    }
    return s * fh_sqrtf(min_d2);
}

static void fh_draw_poly(uint32_t *buf, int w, int h,
                         const float (*pts)[2], int n,
                         uint32_t fill_rgb, float fill_a,
                         uint32_t stroke_rgb, float stroke_a, float stroke_half_w)
{
    float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
    for (int i = 0; i < n; i++) {
        if (pts[i][0] < minx) minx = pts[i][0];
        if (pts[i][0] > maxx) maxx = pts[i][0];
        if (pts[i][1] < miny) miny = pts[i][1];
        if (pts[i][1] > maxy) maxy = pts[i][1];
    }
    float pad = stroke_half_w + 2.0f;
    int x0 = (int)(minx - pad), x1 = (int)(maxx + pad) + 1;
    int y0 = (int)(miny - pad), y1 = (int)(maxy + pad) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) {
        float py = (float)y + 0.5f;
        for (int x = x0; x < x1; x++) {
            float d = fh_sd_poly((float)x + 0.5f, py, pts, n);
            if (fill_a > 0.002f) {
                float fc = fh_cov(d, 1.05f);
                if (fc > 0.002f) fh_plot(buf, w, h, x, y, fill_rgb, fill_a * fc);
            }
            if (stroke_a > 0.002f && stroke_half_w > 0.05f) {
                float sc = fh_cov(fh_fabsf(d) - stroke_half_w, 1.05f);
                if (sc > 0.002f) fh_plot(buf, w, h, x, y, stroke_rgb, stroke_a * sc);
            }
        }
    }
}

/* DJI's lettering as strokes: x << 4 | y on a grid 8 wide and 12 high, 0xfe a break, 0xff the end.
 * Added from the analog set: lowercase 'z' for the "MHz" band readout. */
static const uint8_t *fh_glyph_strokes(char ch, float *out_adv)
{
    #define P(x, y) ((uint8_t)(((x) << 4) | (y)))
    #define BRK     0xfeu
    #define END     0xffu
    static const uint8_t G_0[] = { P(2,0),P(6,0),P(8,2),P(8,10),P(6,12),P(2,12),P(0,10),P(0,2),P(2,0), END };
    static const uint8_t G_1[] = { P(1,2),P(4,0),P(4,12), BRK, P(1,12),P(7,12), END };
    static const uint8_t G_2[] = { P(0,3),P(2,0),P(6,0),P(8,2),P(8,4),P(6,6),P(0,12),P(8,12), END };
    static const uint8_t G_3[] = { P(0,2),P(2,0),P(6,0),P(8,2),P(8,4),P(6,6),P(3,6), BRK, P(6,6),P(8,8),P(8,10),P(6,12),P(2,12),P(0,10), END };
    static const uint8_t G_4[] = { P(6,12),P(6,0),P(0,8),P(8,8), END };
    static const uint8_t G_5[] = { P(8,0),P(1,0),P(0,5),P(6,5),P(8,7),P(8,10),P(6,12),P(2,12),P(0,10), END };
    static const uint8_t G_6[] = { P(7,1),P(5,0),P(2,0),P(0,2),P(0,10),P(2,12),P(6,12),P(8,10),P(8,7),P(6,5),P(2,5),P(0,7), END };
    static const uint8_t G_7[] = { P(0,0),P(8,0),P(3,12), END };
    static const uint8_t G_8[] = { P(2,6),P(0,4),P(0,2),P(2,0),P(6,0),P(8,2),P(8,4),P(6,6),P(2,6),P(0,8),P(0,10),P(2,12),P(6,12),P(8,10),P(8,8),P(6,6), END };
    static const uint8_t G_9[] = { P(1,11),P(3,12),P(6,12),P(8,10),P(8,2),P(6,0),P(2,0),P(0,2),P(0,5),P(2,7),P(6,7),P(8,5), END };

    static const uint8_t G_A[] = { P(0,12),P(4,0),P(8,12), BRK, P(1,8),P(7,8), END };
    static const uint8_t G_B[] = { P(0,12),P(0,0),P(6,0),P(8,2),P(8,4),P(6,6),P(0,6), BRK, P(6,6),P(8,8),P(8,10),P(6,12),P(0,12), END };
    static const uint8_t G_C[] = { P(8,2),P(6,0),P(2,0),P(0,2),P(0,10),P(2,12),P(6,12),P(8,10), END };
    static const uint8_t G_D[] = { P(0,12),P(0,0),P(5,0),P(8,3),P(8,9),P(5,12),P(0,12), END };
    static const uint8_t G_E[] = { P(8,0),P(0,0),P(0,12),P(8,12), BRK, P(0,6),P(6,6), END };
    static const uint8_t G_F[] = { P(8,0),P(0,0),P(0,12), BRK, P(0,6),P(6,6), END };
    static const uint8_t G_G[] = { P(8,2),P(6,0),P(2,0),P(0,2),P(0,10),P(2,12),P(6,12),P(8,10),P(8,6),P(5,6), END };
    static const uint8_t G_H[] = { P(0,0),P(0,12), BRK, P(8,0),P(8,12), BRK, P(0,6),P(8,6), END };
    static const uint8_t G_I[] = { P(2,0),P(6,0), BRK, P(4,0),P(4,12), BRK, P(2,12),P(6,12), END };
    static const uint8_t G_L[] = { P(0,0),P(0,12),P(7,12), END };
    static const uint8_t G_M[] = { P(0,12),P(0,0),P(4,7),P(8,0),P(8,12), END };
    static const uint8_t G_N[] = { P(0,12),P(0,0),P(8,12),P(8,0), END };
    static const uint8_t G_O[] = { P(2,0),P(6,0),P(8,2),P(8,10),P(6,12),P(2,12),P(0,10),P(0,2),P(2,0), END };
    static const uint8_t G_P[] = { P(0,12),P(0,0),P(6,0),P(8,2),P(8,5),P(6,7),P(0,7), END };
    static const uint8_t G_R[] = { P(0,12),P(0,0),P(6,0),P(8,2),P(8,5),P(6,7),P(0,7), BRK, P(5,7),P(8,12), END };
    static const uint8_t G_S[] = { P(8,2),P(6,0),P(2,0),P(0,2),P(0,4),P(2,6),P(6,6),P(8,8),P(8,10),P(6,12),P(2,12),P(0,10), END };
    static const uint8_t G_T[] = { P(0,0),P(8,0), BRK, P(4,0),P(4,12), END };
    static const uint8_t G_U[] = { P(0,0),P(0,10),P(2,12),P(6,12),P(8,10),P(8,0), END };
    static const uint8_t G_X[] = { P(0,0),P(8,12), BRK, P(8,0),P(0,12), END };
    static const uint8_t G_d[] = { P(7,0),P(7,12), BRK, P(7,6),P(5,4),P(2,4),P(0,6),P(0,10),P(2,12),P(5,12),P(7,10), END };
    static const uint8_t G_m[] = { P(0,12),P(0,4), BRK, P(0,6),P(2,4),P(4,6),P(4,12), BRK, P(4,6),P(6,4),P(8,6),P(8,12), END };
    static const uint8_t G_z[] = { P(1,4),P(7,4),P(1,12),P(7,12), END };
    static const uint8_t G_MIN[] = { P(1,6),P(7,6), END };
    static const uint8_t G_PLS[] = { P(1,6),P(7,6), BRK, P(4,3),P(4,9), END };
    static const uint8_t G_COL[] = { P(3,3),P(3,4), BRK, P(3,9),P(3,10), END };
    static const uint8_t G_PCT[] = {
        P(0,1),P(2,1),P(2,4),P(0,4),P(0,1), BRK,
        P(7,0),P(1,12), BRK,
        P(6,8),P(8,8),P(8,11),P(6,11),P(6,8), END
    };
    #undef P
    #undef BRK
    #undef END

    *out_adv = 10.6f;
    switch (ch) {
    case '0': return G_0;
    case '1': *out_adv = 8.6f; return G_1;
    case '2': return G_2;
    case '3': return G_3;
    case '4': return G_4;
    case '5': return G_5;
    case '6': return G_6;
    case '7': return G_7;
    case '8': return G_8;
    case '9': return G_9;
    case 'A': return G_A;
    case 'B': return G_B;
    case 'C': return G_C;
    case 'D': return G_D;
    case 'E': return G_E;
    case 'F': return G_F;
    case 'G': return G_G;
    case 'H': return G_H;
    case 'I': *out_adv = 7.4f; return G_I;
    case 'L': *out_adv = 9.4f; return G_L;
    case 'M': *out_adv = 11.4f; return G_M;
    case 'N': return G_N;
    case 'O': return G_O;
    case 'P': return G_P;
    case 'R': return G_R;
    case 'S': return G_S;
    case 'T': return G_T;
    case 'U': return G_U;
    case 'X': return G_X;
    case 'd': *out_adv = 9.8f; return G_d;
    case 'm': *out_adv = 11.2f; return G_m;
    case 'z': *out_adv = 8.8f; return G_z;
    case '-': *out_adv = 8.4f; return G_MIN;
    case '+': *out_adv = 9.2f; return G_PLS;
    case ':': *out_adv = 6.0f; return G_COL;
    case '%': *out_adv = 11.6f; return G_PCT;
    case ' ': *out_adv = 5.4f; return NULL;
    default:  *out_adv = 6.0f; return NULL;
    }
}

static float fh_measure_text(const char *s, float height_px)
{
    float w = 0.0f;
    for (; *s; s++) {
        float adv;
        (void)fh_glyph_strokes(*s, &adv);
        w += adv * height_px / 12.0f;
    }
    return w;
}

static float fh_draw_text(uint32_t *buf, int w, int h, float x, float y, const char *s,
                          float height_px, float stroke_r, uint32_t rgb, float alpha)
{
    const float scale = height_px / 12.0f;
    float cx = x;
    for (; *s; s++) {
        float adv;
        const uint8_t *g = fh_glyph_strokes(*s, &adv);
        int have_prev = 0;
        float px0 = 0.0f, py0 = 0.0f;
        for (int i = 0; g && g[i] != 0xffu; i++) {
            if (g[i] == 0xfeu) { have_prev = 0; continue; }
            const float gy = (float)(g[i] & 0x0fu);
            const float sx = cx + ((float)(g[i] >> 4) + (12.0f - gy) * 0.165f) * scale;
            const float sy = y + gy * scale;
            if (have_prev) fh_draw_capsule(buf, w, h, px0, py0, sx, sy, stroke_r, rgb, alpha);
            px0 = sx;
            py0 = sy;
            have_prev = 1;
        }
        cx += adv * scale;
    }
    return cx - x;
}

static void fh_draw_signal_bars(uint32_t *buf, int w, int h, float x, float y_bot, float bar_w, float gap,
                                float max_h, int filled, uint32_t active_rgb, float alpha_scale)
{
    static const float frac[4] = { 0.30f, 0.52f, 0.76f, 1.00f };
    for (int i = 0; i < 4; i++) {
        const float bh = max_h * frac[i], bx = x + (float)i * (bar_w + gap), slant = bh * 0.15f;
        const float pts[4][2] = {
            { bx + slant, y_bot - bh }, { bx + slant + bar_w, y_bot - bh }, { bx + bar_w, y_bot }, { bx, y_bot }
        };
        const int on = i < filled;
        fh_draw_poly(buf, w, h, pts, 4, on ? active_rgb : 0xd0dce6u, on ? alpha_scale : 0.42f * alpha_scale, 0u, 0.0f, 0.0f);
    }
}

/* Design #4 chamfered Goggles 3 + V-stance paddles + center X (from mods/analog). */
static void fh_draw_design4_goggles(uint32_t *buf, int w, int h,
                                    float ox, float oy, float sz_w,
                                    uint32_t act_mask, int is_dual,
                                    uint32_t accent_rgb, uint32_t rim_rgb)
{
    const float s = sz_w / 48.0f;
    const int a2 = (act_mask & 1u) != 0u;
    const int a3 = (act_mask & 2u) != 0u;
    const int r0 = (act_mask & 4u) != 0u;
    const int r1 = (act_mask & 8u) != 0u;

    if (a2) {
        fh_draw_capsule(buf, w, h, ox +  6.2f * s, oy + 4.2f * s, ox +  8.8f * s, oy + 2.2f * s, 0.72f * s, accent_rgb, 0.92f);
        fh_draw_capsule(buf, w, h, ox +  8.8f * s, oy + 2.2f * s, ox + 12.2f * s, oy + 2.5f * s, 0.72f * s, accent_rgb, 0.92f);
    }
    if (a3) {
        fh_draw_capsule(buf, w, h, ox + 41.8f * s, oy + 4.2f * s, ox + 39.2f * s, oy + 2.2f * s, 0.72f * s, accent_rgb, 0.92f);
        fh_draw_capsule(buf, w, h, ox + 39.2f * s, oy + 2.2f * s, ox + 35.8f * s, oy + 2.5f * s, 0.72f * s, accent_rgb, 0.92f);
    }
    if (is_dual) {
        fh_draw_capsule(buf, w, h, ox + 16.2f * s, oy + 8.0f * s, ox + 19.2f * s, oy + 7.0f * s, 0.65f * s, accent_rgb, 0.78f);
        fh_draw_capsule(buf, w, h, ox + 22.0f * s, oy + 6.5f * s, ox + 26.0f * s, oy + 6.5f * s, 0.65f * s, accent_rgb, 0.85f);
        fh_draw_capsule(buf, w, h, ox + 28.8f * s, oy + 7.0f * s, ox + 31.8f * s, oy + 8.0f * s, 0.65f * s, accent_rgb, 0.78f);
    }

    const float c13 = 0.97437f, s13 = 0.22495f;
    fh_draw_rot_rrect(buf, w, h, ox + 11.45f * s, oy + 10.05f * s,
                      1.95f * s, 5.7f * s, 1.5f * s, c13, -s13,
                      a2 ? accent_rgb : 0xffffffu, a2 ? 1.0f : 0.36f);
    fh_draw_circle(buf, w, h, ox + 12.65f * s, oy + 15.05f * s, 1.45f * s,
                   a2 ? 0xffffffu : rim_rgb, a2 ? 0.88f : 0.62f);

    fh_draw_rot_rrect(buf, w, h, ox + 36.55f * s, oy + 10.05f * s,
                      1.95f * s, 5.7f * s, 1.5f * s, c13, s13,
                      a3 ? accent_rgb : 0xffffffu, a3 ? 1.0f : 0.36f);
    fh_draw_circle(buf, w, h, ox + 35.35f * s, oy + 15.05f * s, 1.45f * s,
                   a3 ? 0xffffffu : rim_rgb, a3 ? 0.88f : 0.62f);

    static const float OUTER_RAW[12][2] = {
        {14.2f,17.0f}, {33.8f,17.0f}, {41.6f,22.8f}, {43.4f,29.6f},
        {37.8f,38.6f}, {31.4f,39.0f}, {28.4f,37.8f}, {19.6f,37.8f},
        {16.6f,39.0f}, {10.2f,38.6f}, { 4.6f,29.6f}, { 6.4f,22.8f}
    };
    float outer_p[12][2];
    for (int i = 0; i < 12; i++) {
        outer_p[i][0] = ox + OUTER_RAW[i][0] * s;
        outer_p[i][1] = oy + OUTER_RAW[i][1] * s;
    }
    fh_draw_poly(buf, w, h, outer_p, 12, 0x080d14u, 0.74f, rim_rgb, 1.0f, 1.25f * s);

    static const float INNER_RAW[12][2] = {
        {15.6f,21.0f}, {32.4f,21.0f}, {37.8f,25.0f}, {38.8f,29.4f},
        {35.4f,34.8f}, {29.6f,34.4f}, {26.2f,28.6f}, {21.8f,28.6f},
        {18.4f,34.4f}, {12.6f,34.8f}, { 9.2f,29.4f}, {10.2f,25.0f}
    };
    float inner_p[12][2];
    for (int i = 0; i < 12; i++) {
        inner_p[i][0] = ox + INNER_RAW[i][0] * s;
        inner_p[i][1] = oy + INNER_RAW[i][1] * s;
    }
    fh_draw_poly(buf, w, h, inner_p, 12, 0xffffffu, 0.13f, 0xffffffu, 0.50f, 0.52f * s);

    const float c48 = 0.66913f, s48 = 0.74314f;
    const float xcx = ox + 24.0f * s, xcy = oy + 26.7f * s;
    const float xhw = 1.35f * s, xhh = 6.3f * s, xrd = 1.05f * s;
    if (r0 && !r1) {
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48, -s48, 0xffffffu, 0.24f);
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw * 1.45f, xhh * 1.04f, xrd * 1.3f, c48,  s48, accent_rgb, 0.24f);
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48,  s48, accent_rgb, 1.0f);
    } else if (r1 && !r0) {
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48,  s48, 0xffffffu, 0.24f);
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw * 1.45f, xhh * 1.04f, xrd * 1.3f, c48, -s48, accent_rgb, 0.24f);
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48, -s48, accent_rgb, 1.0f);
    } else {
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48,  s48, r0 ? accent_rgb : 0xffffffu, r0 ? 1.0f : 0.24f);
        fh_draw_rot_rrect(buf, w, h, xcx, xcy, xhw, xhh, xrd, c48, -s48, r1 ? accent_rgb : 0xffffffu, r1 ? 1.0f : 0.24f);
    }
}

/* Bake the same soft 2 px drop shadow behind fg -> out (premultiplied ARGB). */
static void fh_bake_shadow(const uint32_t *fg, uint32_t *out, uint8_t *a_tmp, uint8_t *b_tmp,
                           int w, int h)
{
    memset(a_tmp, 0, (size_t)w * (size_t)h);
    for (int y = 0; y < h; y++) {
        int sy = y - 2;
        if (sy < 0) continue;
        const uint32_t *srow = fg + sy * w;
        uint8_t *drow = a_tmp + y * w;
        for (int x = 1; x < w; x++) drow[x] = (uint8_t)(srow[x - 1] >> 24);
    }
    for (int y = 0; y < h; y++) {
        const uint8_t *sr = a_tmp + y * w;
        uint8_t *dr = b_tmp + y * w;
        for (int x = 0; x < w; x++) {
            uint32_t sum = 0u;
            int x0 = x - 2; if (x0 < 0) x0 = 0;
            int x1 = x + 2; if (x1 >= w) x1 = w - 1;
            for (int k = x0; k <= x1; k++) sum += sr[k];
            dr[x] = (uint8_t)(sum / 5u);
        }
    }
    for (int y = 0; y < h; y++) {
        int y0 = y - 2; if (y0 < 0) y0 = 0;
        int y1 = y + 2; if (y1 >= h) y1 = h - 1;
        for (int x = 0; x < w; x++) {
            uint32_t sum = 0u;
            for (int k = y0; k <= y1; k++) sum += b_tmp[k * w + x];
            uint32_t sha = (sum * 215u) / (5u * 255u);
            if (sha > 220u) sha = 220u;
            uint32_t fp = fg[y * w + x];
            uint32_t fa = fp >> 24;
            if (fa == 0u) {
                out[y * w + x] = (sha << 24);
            } else if (fa == 255u) {
                out[y * w + x] = fp;
            } else {
                uint32_t oa = fa + ((sha * (255u - fa) + 127u) / 255u);
                if (oa > 255u) oa = 255u;
                out[y * w + x] = (oa << 24) | (fp & 0x00ffffffu);
            }
        }
    }
}

static void fh_blit_over(uint32_t *dst, int dw, int dh, int dx, int dy,
                         const uint32_t *src, int sw, int sh)
{
    for (int y = 0; y < sh; y++) {
        int py = dy + y;
        if (py < 0 || py >= dh) continue;
        for (int x = 0; x < sw; x++) {
            int px = dx + x;
            if (px < 0 || px >= dw) continue;
            uint32_t s = src[(size_t)y * (size_t)sw + (size_t)x];
            uint32_t sa = s >> 24;
            if (sa == 0u) continue;
            uint32_t *d = &dst[(size_t)py * (size_t)dw + (size_t)px];
            if (sa == 255u) { *d = s; continue; }
            uint32_t dv = *d;
            uint32_t da = dv >> 24;
            if (da == 0u) { *d = s; continue; }
            uint32_t inv = 255u - sa;
            uint32_t oa = sa + ((da * inv + 127u) / 255u);
            uint32_t or_ = ((s >> 16) & 0xffu) + ((((dv >> 16) & 0xffu) * inv + 127u) / 255u);
            uint32_t og  = ((s >>  8) & 0xffu) + ((((dv >>  8) & 0xffu) * inv + 127u) / 255u);
            uint32_t ob  = ( s        & 0xffu) + ((( dv        & 0xffu) * inv + 127u) / 255u);
            if (oa  > 255u) oa  = 255u;
            if (or_ > 255u) or_ = 255u;
            if (og  > 255u) og  = 255u;
            if (ob  > 255u) ob  = 255u;
            *d = (oa << 24) | (or_ << 16) | (og << 8) | ob;
        }
    }
}

/* ---- Settling + view preparation ---------------------------------------- */

typedef struct {
    int inited;
    int db_shown;
    int snr_shown;
    int ant_shown[4];
    int low, weak;
} fh_state_t;

struct falcon_hud_analog {
    fh_state_t state;
    uint32_t fg[FALCON_HUD_ANALOG_MAX_W * FALCON_HUD_ANALOG_HEIGHT];
    uint32_t out[FALCON_HUD_ANALOG_MAX_W * FALCON_HUD_ANALOG_HEIGHT];
    uint8_t  sh_a[FALCON_HUD_ANALOG_MAX_W * FALCON_HUD_ANALOG_HEIGHT];
    uint8_t  sh_b[FALCON_HUD_ANALOG_MAX_W * FALCON_HUD_ANALOG_HEIGHT];
};

#define FH_HUD_LOW 10   /* looks at <= 1 bar before amber, 2 s at 5 Hz (mods/analog) */

static void fh_settle(int *shown, int now, int by)
{
    if (now > *shown + by || now < *shown - by) *shown = now;
}

falcon_hud_analog_t *falcon_hud_analog_create(void)
{
    return (falcon_hud_analog_t *)calloc(1, sizeof(falcon_hud_analog_t));
}

void falcon_hud_analog_destroy(falcon_hud_analog_t *a)
{
    free(a);
}

static unsigned fh_popcount4(unsigned m)
{
    unsigned n = 0;
    for (unsigned i = 0; i < 4u; i++) n += (m >> i) & 1u;
    return n;
}

void falcon_hud_analog_prepare(falcon_hud_analog_t *a, const falcon_hud_frame_t *f,
                               falcon_hud_analog_view_t *out)
{
    memset(out, 0, sizeof *out);
    out->active = 1;
    out->live = f->live ? 1 : 0;
    out->channel = f->channel;
    out->bw_mhz = f->bw_mhz;
    out->freq_mhz = f->channel ? (5000u + 5u * f->channel) : 0u;
    out->ant_sides = f->ant_sides;
    unsigned used = f->ant_mask & 0x0fu;
    if (f->ant_valid && used == 0u) used = 0x0fu;
    out->used_mask = used;
    out->mrc = fh_popcount4(used) > 1u ? 1 : 0;

    int have_fcs = (f->live && f->fcs_pct >= 0.0f && f->fcs_pct <= 100.0f) ? 1 : 0;
    int fcs_raw = have_fcs ? (int)lrintf(f->fcs_pct) : 0;

    int raw_level[4] = { FH_NO_DB, FH_NO_DB, FH_NO_DB, FH_NO_DB };
    int best = -1, best_level = FH_NO_DB;
    int signal_any = 0;
    if (f->ant_valid) {
        for (int i = 0; i < 4; i++) {
            raw_level[i] = falcon_hud_analog_level_db(f->ant_pwr[i], f->nf_pwr, f->gain_db);
            if (raw_level[i] > FH_NO_DB) signal_any = 1;
            if (raw_level[i] > best_level) { best_level = raw_level[i]; best = i; }
        }
    }
    int signal_ok = 0;
    if (f->live) signal_ok = f->ant_valid ? signal_any : 1;
    if (!signal_ok) best = -1;

    int raw_snr = FH_NO_DB;
    int snr_valid = 0;
    if (signal_ok && f->ant_valid && best >= 0 && f->nf_pwr > 0u) {
        raw_snr = falcon_hud_analog_snr_db(f->ant_pwr[best], f->nf_pwr);
        snr_valid = raw_snr > FH_NO_DB;
    }

    fh_state_t *st = &a->state;
    if (signal_ok && f->ant_valid) {
        if (!st->inited) {
            st->db_shown = best_level;
            st->snr_shown = raw_snr;
            for (int i = 0; i < 4; i++) st->ant_shown[i] = raw_level[i];
            st->low = st->weak = 0;
            st->inited = 1;
        } else {
            fh_settle(&st->db_shown, best_level, 1);
            if (snr_valid) fh_settle(&st->snr_shown, raw_snr, 1);
            for (int i = 0; i < 4; i++) fh_settle(&st->ant_shown[i], raw_level[i], 2);
        }
        int best_bars = 0;
        for (int i = 0; i < 4; i++) {
            int b = st->ant_shown[i] > FH_NO_DB ? falcon_hud_analog_bars(st->ant_shown[i]) : 0;
            if (b > best_bars) best_bars = b;
        }
        if (best_bars <= 1) { if (st->low < 1000) st->low++; }
        else if (st->low > 0) st->low--;
        if (st->low >= FH_HUD_LOW) st->weak = 1;
        else if (st->low == 0) st->weak = 0;
    } else {
        st->inited = 0;
        st->db_shown = FH_NO_DB;
        st->snr_shown = FH_NO_DB;
        for (int i = 0; i < 4; i++) st->ant_shown[i] = FH_NO_DB;
        st->low = st->weak = 0;
    }

    out->signal_ok = signal_ok;
    out->snr_valid = snr_valid ? 1 : 0;
    out->have_fcs = (have_fcs && signal_ok) ? 1 : 0;
    out->fcs_pct = out->have_fcs ? fcs_raw : 0;
    out->best_ant = (signal_ok && f->ant_valid) ? best : -1;
    if (signal_ok && f->ant_valid) {
        out->level_db = st->db_shown;
        out->snr_db = snr_valid ? st->snr_shown : 0;
        for (int i = 0; i < 4; i++) {
            out->ant_level_db[i] = st->ant_shown[i];
            out->bars[i] = st->ant_shown[i] > FH_NO_DB ? falcon_hud_analog_bars(st->ant_shown[i]) : 0;
        }
    } else {
        out->level_db = FH_NO_DB;
        out->snr_db = 0;
        for (int i = 0; i < 4; i++) {
            out->ant_level_db[i] = FH_NO_DB;
            out->bars[i] = 0;
        }
    }

    int q;
    if (!signal_ok) q = 1;
    else if (out->have_fcs) q = out->fcs_pct >= 95 ? 3 : out->fcs_pct >= 80 ? 2 : 1;
    else if (out->snr_valid) q = out->snr_db >= 12 ? 3 : out->snr_db >= 6 ? 2 : 1;
    else q = 3;
    if (st->weak && q > 2) q = 2;
    out->quality = q;
}

/* ---- Rendering ---------------------------------------------------------- */

static uint32_t fh_accent_rgb(int quality, int signal_ok, int mrc)
{
    if (!signal_ok || quality <= 1) return 0xff5252u;
    if (quality == 2) return 0xffbe3bu;
    return mrc ? 0x34f5a4u : 0x38e0ffu;
}

static unsigned fh_icon_mask(unsigned used)
{
    unsigned m = 0;
    if (used & 0x04u) m |= 1u;   /* A2 -> icon bit 0 */
    if (used & 0x08u) m |= 2u;   /* A3 -> icon bit 1 */
    if (used & 0x01u) m |= 4u;   /* R0 -> icon bit 2 */
    if (used & 0x02u) m |= 8u;   /* R1 -> icon bit 3 */
    return m;
}

void falcon_hud_analog_render(falcon_hud_analog_t *a, const falcon_hud_analog_view_t *v,
                              uint32_t *px, int w, int h)
{
    if (!a || !v || !v->active || !px) return;
    const int H = FALCON_HUD_ANALOG_HEIGHT;
    const float k = 1.0f;

    /* Fixed slot widths keep the pill centered and stable across value changes. */
    const float ch_slot = fh_measure_text("CH999", 22.0f * k);
    const float sub_slot = fh_measure_text("5969 20MHz", 13.5f * k);
    float link_slot = fh_measure_text("SNR -99dB", 13.5f * k);
    const float nosig_w = fh_measure_text("NO SIG", 13.5f * k);
    if (nosig_w > link_slot) link_slot = nosig_w;
    const float fcs_slot = fh_measure_text("FCS 100%", 13.5f * k);

    const float x_tag = 72.0f * k;
    const float x_sep1 = 124.0f * k;
    const float x_ant = 136.0f * k;
    const float x_ch = x_ant + (86.0f * 4.0f + 16.0f) * k;
    const float x_sub = x_ch + ch_slot + 12.0f * k;
    const float x_sep2 = x_sub + sub_slot + 14.0f * k;
    const float x_link = x_sep2 + 14.0f * k;
    const float x_sep3 = x_link + link_slot + 14.0f * k;
    const float x_fcs = x_sep3 + 14.0f * k;
    const float x_end = x_fcs + fcs_slot + 20.0f * k;
    int W = (int)(x_end + 0.5f);
    if (W < 32) return;
    if (W > FALCON_HUD_ANALOG_MAX_W) W = FALCON_HUD_ANALOG_MAX_W;
    if (W > w) W = w;
    uint32_t *fg = a->fg;
    memset(fg, 0, (size_t)W * (size_t)H * sizeof(uint32_t));

    const uint32_t hi = 0xffffffu, lo = 0xe2f0fau;
    const uint32_t acc = fh_accent_rgb(v->quality, v->signal_ok, v->mrc);

    /* Pill: #050a10 at 0.54 alpha, 12 px corners, 4 px inset (mods/analog center). */
    fh_draw_rot_rrect(fg, W, H, (float)W * 0.5f, (float)H * 0.5f,
                      (float)W * 0.5f - 4.0f * k, (float)H * 0.5f - 4.0f * k,
                      12.0f * k, 1.0f, 0.0f, 0x050a10u, 0.54f);
    fh_draw_design4_goggles(fg, W, H, 16.0f * k, 4.0f * k, 48.0f * k,
                            fh_icon_mask(v->used_mask), v->mrc, acc, hi);
    fh_draw_text(fg, W, H, x_tag, 21.0f * k, v->mrc ? "MRC" : "AUTO", 13.0f * k, 1.25f * k, acc, 0.96f);
    fh_draw_capsule(fg, W, H, x_sep1, 14.0f * k, x_sep1, 42.0f * k, 0.8f * k, hi, 0.22f);

    /* Screen order follows mods/analog's center strip: A2, A3, R0, R1.
     * Mask-bit order from Sparrow2/analog is R0 R1 A2 A3 -> indices 0,1,2,3. */
    static const int ORDER[4] = { 2, 3, 0, 1 };
    static const char *const NAMES[4] = { "A2", "A3", "R0", "R1" };
    for (int slot = 0; slot < 4; slot++) {
        const int idx = ORDER[slot];
        const int on = ((v->used_mask >> idx) & 1u) != 0u;
        const float ax = x_ant + 86.0f * k * (float)slot;
        const int filled = v->signal_ok ? v->bars[idx] : 0;
        fh_draw_text(fg, W, H, ax, 20.0f * k, NAMES[slot], 13.5f * k, 1.25f * k,
                     on ? acc : hi, on ? 1.0f : 0.34f);
        fh_draw_signal_bars(fg, W, H, ax + 34.0f * k, 34.0f * k, 7.5f * k, 4.0f * k, 15.0f * k,
                            filled, on ? acc : hi, on ? 1.0f : 0.55f);
    }

    char ch_s[16], sub_s[40], link_s[24], fcs_s[16];
    if (v->channel) snprintf(ch_s, sizeof ch_s, "CH%u", v->channel);
    else snprintf(ch_s, sizeof ch_s, "CH--");
    if (v->freq_mhz && v->bw_mhz) snprintf(sub_s, sizeof sub_s, "%u %uMHz", v->freq_mhz, v->bw_mhz);
    else if (v->freq_mhz) snprintf(sub_s, sizeof sub_s, "%u", v->freq_mhz);
    else if (v->bw_mhz) snprintf(sub_s, sizeof sub_s, "%uMHz", v->bw_mhz);
    else snprintf(sub_s, sizeof sub_s, "--");
    if (!v->signal_ok) snprintf(link_s, sizeof link_s, "NO SIG");
    else if (v->snr_valid) snprintf(link_s, sizeof link_s, "SNR %ddB", v->snr_db);
    else snprintf(link_s, sizeof link_s, "SNR --dB");
    if (v->have_fcs) snprintf(fcs_s, sizeof fcs_s, "FCS %d%%", v->fcs_pct);
    else snprintf(fcs_s, sizeof fcs_s, "FCS --%%");

    fh_draw_capsule(fg, W, H, x_ch - 14.0f * k, 14.0f * k, x_ch - 14.0f * k, 42.0f * k, 0.8f * k, hi, 0.22f);
    fh_draw_text(fg, W, H, x_ch, 16.0f * k, ch_s, 22.0f * k, 1.95f * k, hi, 1.0f);
    fh_draw_text(fg, W, H, x_sub, 21.0f * k, sub_s, 13.5f * k, 1.20f * k, lo, 0.92f);
    fh_draw_capsule(fg, W, H, x_sep2, 14.0f * k, x_sep2, 42.0f * k, 0.8f * k, hi, 0.22f);
    fh_draw_text(fg, W, H, x_link, 21.0f * k, link_s, 13.5f * k, 1.20f * k,
                 v->signal_ok ? lo : acc, 0.92f);
    fh_draw_capsule(fg, W, H, x_sep3, 14.0f * k, x_sep3, 42.0f * k, 0.8f * k, hi, 0.22f);
    fh_draw_text(fg, W, H, x_fcs, 21.0f * k, fcs_s, 13.5f * k, 1.20f * k, lo, 0.92f);

    fh_bake_shadow(fg, a->out, a->sh_a, a->sh_b, W, H);
    const int ox = (w - W) / 2;
    const int oy = 2;   /* top bar strip inside the 1280x504 overlay card; OSD starts at y=70 */
    fh_blit_over(px, w, h, ox, oy, a->out, W, H);
}
