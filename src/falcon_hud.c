// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * falcon_hud.c — overlay-card HUD, branded splash/alert card, and dirty-skip. See falcon_hud.h.
 *
 * Uses only the verified SDK overlay file (tg_popup.h): one writer holds LOCK_EX on
 * $TG_RUN_ROOT/display/overlay.lock and publishes premultiplied BGRA frames in
 * $TG_RUN_ROOT/display/overlay. Pixels are 0xAARRGGBB words (BGRA bytes in memory), premultiplied.
 */
#include "falcon_hud.h"
#include "falcon_hud_analog.h"
#include "falcon_logo_bgra.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_popup.h"

#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif

typedef struct {
    int live;
    int alert;
    int osd_enabled;
    int osd_diag;
    int have_telem;
    int fps_x10;
    int vtx_temp_x10;
    int dec_fps_x10;
    char res[24];
    unsigned mcs;
    unsigned kbps;
    int p95_x10;
    unsigned drops;
    int fcs_x10;      /* -10 = n/a */
    unsigned mrc_r;
    unsigned mrc_ok;
    int clip;
    int gain_db;
    int agc_en;
    unsigned channel;
    unsigned bw_mhz;
    unsigned rf_state;
    unsigned loss_permille;
    char title[64];
    char detail[128];
    char osd[FALCON_OSD_COLS * FALCON_OSD_ROWS];
    falcon_hud_analog_view_t analog;   /* zeroed while osd_diag=1 */
} hud_digest_t;

struct falcon_hud {
    int lock_fd;
    tg_popup_hdr *map;
    size_t map_len;
    uint32_t *px;
    falcon_hud_analog_t *analog;
    hud_digest_t last_state;
    int has_last;
    uint64_t writes;
    char path[256];
    char lock_path[256];
    char tmp_path[272];
};

/* Classic 5x7 column-major glyphs for printable ASCII 0x20..0x7E. */
static const uint8_t kFont[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00},
    {0x14,0x7F,0x14,0x7F,0x14}, {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00},
    {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00},
    {0x20,0x10,0x08,0x04,0x02}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00},
    {0x00,0x56,0x36,0x00,0x00}, {0x00,0x08,0x14,0x22,0x41}, {0x14,0x14,0x14,0x14,0x14},
    {0x41,0x22,0x14,0x08,0x00}, {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E},
    {0x7C,0x12,0x11,0x12,0x7C}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04},
    {0x40,0x40,0x40,0x40,0x40}, {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78},
    {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F},
    {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00},
    {0x7F,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78},
    {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08},
    {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C},
    {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C},
    {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00}, {0x00,0x00,0x7F,0x00,0x00},
    {0x00,0x41,0x36,0x08,0x00}, {0x08,0x04,0x08,0x10,0x08},
};

static void put_px(uint32_t *px, int x, int y, uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    if (x < 0 || y < 0 || x >= FALCON_HUD_W || y >= FALCON_HUD_H || a == 0) return;
    uint32_t *d = &px[(size_t)y * FALCON_HUD_W + (size_t)x];
    uint32_t sr = ((uint32_t)r * a + 127u) / 255u;
    uint32_t sg = ((uint32_t)g * a + 127u) / 255u;
    uint32_t sb = ((uint32_t)b * a + 127u) / 255u;
    uint32_t da = (*d >> 24) & 0xFFu;
    uint32_t inv = 255u - a;
    uint32_t dr = (((*d >> 16) & 0xFFu) * inv + 127u) / 255u;
    uint32_t dg = (((*d >> 8) & 0xFFu) * inv + 127u) / 255u;
    uint32_t db = ((*d & 0xFFu) * inv + 127u) / 255u;
    uint32_t oa = (uint32_t)a + (da * inv + 127u) / 255u;
    if (oa > 255u) oa = 255u;
    *d = (oa << 24) | ((sr + dr) << 16) | ((sg + dg) << 8) | (sb + db);
}

static void blit_premul(uint32_t *dst, int dx, int dy, const uint32_t *src, int w, int h)
{
    for (int y = 0; y < h; y++) {
        int py = dy + y;
        if (py < 0 || py >= FALCON_HUD_H) continue;
        for (int x = 0; x < w; x++) {
            int px = dx + x;
            if (px < 0 || px >= FALCON_HUD_W) continue;
            uint32_t s = src[(size_t)y * (size_t)w + (size_t)x];
            uint32_t sa = (s >> 24) & 0xFFu;
            if (sa == 0) continue;
            uint32_t *d = &dst[(size_t)py * FALCON_HUD_W + (size_t)px];
            if (sa == 255u) {
                *d = s;
                continue;
            }
            uint32_t inv = 255u - sa;
            uint32_t da = (*d >> 24) & 0xFFu;
            uint32_t oa = sa + (da * inv + 127u) / 255u;
            uint32_t or_ = ((s >> 16) & 0xFFu) + (((*d >> 16) & 0xFFu) * inv + 127u) / 255u;
            uint32_t og = ((s >> 8) & 0xFFu) + (((*d >> 8) & 0xFFu) * inv + 127u) / 255u;
            uint32_t ob = (s & 0xFFu) + ((*d & 0xFFu) * inv + 127u) / 255u;
            if (oa > 255u) oa = 255u;
            if (or_ > 255u) or_ = 255u;
            if (og > 255u) og = 255u;
            if (ob > 255u) ob = 255u;
            *d = (oa << 24) | (or_ << 16) | (og << 8) | ob;
        }
    }
}

static void fill_rect(uint32_t *px, int x0, int y0, int x1, int y1,
                      uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > FALCON_HUD_W) x1 = FALCON_HUD_W;
    if (y1 > FALCON_HUD_H) y1 = FALCON_HUD_H;
    for (int y = y0; y < y1; y++)
        for (int x = x0; x < x1; x++) put_px(px, x, y, r, g, b, a);
}

static void stroke_rect(uint32_t *px, int x0, int y0, int x1, int y1, int t,
                        uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    fill_rect(px, x0, y0, x1, y0 + t, r, g, b, a);
    fill_rect(px, x0, y1 - t, x1, y1, r, g, b, a);
    fill_rect(px, x0, y0, x0 + t, y1, r, g, b, a);
    fill_rect(px, x1 - t, y0, x1, y1, r, g, b, a);
}

static int text_width(const char *s, int scale)
{
    size_t n = s ? strlen(s) : 0;
    return n ? (int)n * (5 * scale + scale) - scale : 0;
}

static void draw_text(uint32_t *px, int x, int y, const char *s, int scale,
                      uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    if (!s) return;
    for (size_t i = 0; s[i]; i++) {
        unsigned ch = (unsigned char)s[i];
        if (ch < 0x20u || ch > 0x7Eu) ch = '?';
        const uint8_t *glyph = kFont[ch - 0x20u];
        const int gx = x + (int)i * (5 * scale + scale);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = glyph[col];
            for (int row = 0; row < 7; row++) {
                if (!(bits & (1u << row))) continue;
                fill_rect(px, gx + col * scale, y + row * scale,
                          gx + (col + 1) * scale, y + (row + 1) * scale, r, g, b, a);
            }
        }
    }
}

static void draw_wrapped_text(uint32_t *px, int x, int y, int max_w, const char *s, int scale,
                              uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    if (!s || !*s) return;
    const int char_adv = 6 * scale;
    const int max_chars = max_w > char_adv ? max_w / char_adv : 1;
    const char *p = s;
    for (int line = 0; line < 2 && *p; line++) {
        size_t len = strlen(p);
        size_t take = len <= (size_t)max_chars ? len : (size_t)max_chars;
        if (line == 0 && len > (size_t)max_chars) {
            size_t sp = take;
            while (sp > 0 && p[sp] != ' ') sp--;
            if (sp > 0) take = sp;
        }
        char buf[128];
        if (take >= sizeof buf) take = sizeof buf - 1;
        memcpy(buf, p, take);
        buf[take] = 0;
        draw_text(px, x, y + line * (7 * scale + 8), buf, scale, r, g, b, a);
        p += take;
        while (*p == ' ') p++;
    }
}

static void make_digest(hud_digest_t *d, const falcon_hud_frame_t *f)
{
    memset(d, 0, sizeof *d);
    d->live = f->live ? 1 : 0;
    d->alert = f->alert ? 1 : 0;
    d->osd_enabled = f->osd_enabled ? 1 : 0;
    snprintf(d->title, sizeof d->title, "%s", f->title);
    snprintf(d->detail, sizeof d->detail, "%s", f->detail);
    if (d->live && d->osd_enabled)
        memcpy(d->osd, f->osd, sizeof d->osd);
    if (f->osd_diag) {
        /* Existing Falcon diagnostic bar/unused telemetry digest fields. */
        d->have_telem = f->have_telem ? 1 : 0;
        if (f->have_telem) {
            d->fps_x10 = (int)lrintf(f->fps * 10.0f);
            d->vtx_temp_x10 = (int)lrintf(f->vtx_temp_c * 10.0f);
        }
        d->channel = f->channel;
        d->bw_mhz = f->bw_mhz;
        d->rf_state = f->rf_state;
        d->loss_permille = f->loss_permille;
        if (d->live) {
            d->osd_diag = 1;
            d->dec_fps_x10 = (int)lrintf(f->dec_fps * 10.0f);
            snprintf(d->res, sizeof d->res, "%s", f->res);
            d->mcs = f->mcs;
            d->kbps = f->kbps;
            d->p95_x10 = (int)lrintf(f->p95_ms * 10.0f);
            d->drops = f->drops;
            d->fcs_x10 = (int)lrintf(f->fcs_pct * 10.0f);
            d->mrc_r = f->mrc_retries;
            d->mrc_ok = f->mrc_recovered;
            d->clip = f->clip ? 1 : 0;
            d->gain_db = f->gain_db;
            d->agc_en = f->agc_en ? 1 : 0;
        }
    }
    /* osd_diag=false: the analog-style strip digest is filled from the settled
     * falcon_hud_analog_view_t by falcon_hud_analog_prepare() in publish; unrelated
     * telemetry fields are intentionally excluded so they trigger no redraw. */
}

static void render_idle(falcon_hud_t *h, const falcon_hud_frame_t *f, const hud_digest_t *d)
{
    uint32_t *px = h->px;
    memset(px, 0, (size_t)FALCON_HUD_W * FALCON_HUD_H * sizeof *px);

    /* Obsidian (#121216) card, #22222A border, Crimson (#E52538) top accent bar. */
    const int x0 = 200, y0 = 132, x1 = 1080, y1 = 356;
    fill_rect(px, x0, y0, x1, y1, 18, 18, 22, 240);
    if (f->alert) {
        stroke_rect(px, x0, y0, x1, y1, 2, 229, 37, 56, 255);
    } else {
        stroke_rect(px, x0, y0, x1, y1, 1, 34, 34, 42, 255);
    }
    fill_rect(px, x0, y0, x1, y0 + 3, 229, 37, 56, 255);

    /* Embedded 112x112 Falcon logo on the left of the splash card. */
    blit_premul(px, x0 + 36, y0 + (y1 - y0 - FALCON_LOGO_SPLASH_H) / 2,
                kFalconLogoSplash, FALCON_LOGO_SPLASH_W, FALCON_LOGO_SPLASH_H);

    const int tx = x0 + 36 + FALCON_LOGO_SPLASH_W + 32;
    const int max_tw = x1 - tx - 28;
    const char *title = f->title[0] ? f->title : FALCON_HUD_IDLE_TEXT;
    int tscale = text_width(title, 3) <= max_tw ? 3 : 2;
    draw_text(px, tx, y0 + 62, title, tscale, 245, 245, 247, 255);
    if (f->detail[0]) {
        uint8_t dr = f->alert ? 255 : 160;
        uint8_t dg = f->alert ? 186 : 160;
        uint8_t db = f->alert ? 64  : 170;
        draw_wrapped_text(px, tx, y0 + 114, max_tw, f->detail, 2, dr, dg, db, 255);
    }
    if (!f->osd_diag && h->analog)
        falcon_hud_analog_render(h->analog, &d->analog, px, FALCON_HUD_W, FALCON_HUD_H);
}

static void render_live(falcon_hud_t *h, const falcon_hud_frame_t *f, const hud_digest_t *d)
{
    uint32_t *px = h->px;
    memset(px, 0, (size_t)FALCON_HUD_W * FALCON_HUD_H * sizeof *px);

    if (f->osd_diag) {
        fill_rect(px, 0, 0, FALCON_HUD_W, FALCON_HUD_BAR_H, 12, 12, 16, 228);
        fill_rect(px, 0, FALCON_HUD_BAR_H - 2, FALCON_HUD_W, FALCON_HUD_BAR_H, 229, 37, 56, 240);

        /* Crisp 48x48 Falcon mark at left edge of telemetry bar. */
        blit_premul(px, 12, (FALCON_HUD_BAR_H - 2 - FALCON_LOGO_MINI_H) / 2,
                    kFalconLogoMini, FALCON_LOGO_MINI_W, FALCON_LOGO_MINI_H);

        const unsigned ch = f->channel ? f->channel : 0u;
        const unsigned bw = f->bw_mhz ? f->bw_mhz : 0u;
        const int tx = 12 + FALCON_LOGO_MINI_W + 12;
        /* Compact two-line live diagnostics bar: line 1 = telemetry summary, line 2 = RX diag.
         * Fits in the existing 60 px bar (scale 2), leaving the OSD grid untouched. */
        const int dscale = 2;
        const int ty1 = 12;
        const int ty2 = ty1 + 7 * dscale + 3;
        char line1[160], line2[224];
        const char *vfps = "-----";
        char vfps_buf[16];
        if (f->have_telem) {
            snprintf(vfps_buf, sizeof vfps_buf, "%.1f", (double)f->fps);
            vfps = vfps_buf;
        }
        if (f->have_telem) {
            snprintf(line1, sizeof line1, "FALCON | FPS %s | LOSS %.1f%% | VTX %.0fC | CH %u %uMHz",
                     vfps, (double)f->loss_permille / 10.0, (double)f->vtx_temp_c, ch, bw);
        } else {
            snprintf(line1, sizeof line1, "FALCON | FPS %s | LOSS %.1f%% | VTX --C | CH %u %uMHz",
                     vfps, (double)f->loss_permille / 10.0, ch, bw);
        }
        draw_text(px, tx, ty1, line1, dscale, 245, 245, 247, 255);
        if (f->rf_state == FALCON_RF_STATE_USB_SAFE_OFF) {
            const int wx = tx + text_width(line1, dscale) + 18;
            draw_text(px, wx, ty1, "USB_SAFE", dscale, 255, 186, 64, 255);
        }
        char fcs_buf[16];
        if (f->fcs_pct >= 0.0f) snprintf(fcs_buf, sizeof fcs_buf, "%.1f%%", (double)f->fcs_pct);
        else snprintf(fcs_buf, sizeof fcs_buf, "--");
        snprintf(line2, sizeof line2,
                 "%s/%.1f | %s | MCS%u | %uk | p95 %.1fms | drop %u | fcs %s | mrc %u/%u | g=%+ddB | %.0fC%s",
                 vfps, (double)f->dec_fps, f->res[0] ? f->res : "--",
                 f->mcs, f->kbps, (double)f->p95_ms, f->drops, fcs_buf,
                 f->mrc_retries, f->mrc_recovered, f->gain_db, (double)f->vtx_temp_c,
                 f->clip ? " CLIP" : "");
        int d2 = text_width(line2, dscale) <= (FALCON_HUD_W - tx - 12) ? dscale : 1;
        draw_text(px, tx, ty2, line2, d2, 190, 214, 255, 255);
    } else if (h->analog && d->analog.active) {
        /* osd_diag=false: ported mods/analog-style 4-antenna strength pill in the top strip.
         * The 53x20 MSP DisplayPort canvas below (y >= 70) stays untouched. */
        falcon_hud_analog_render(h->analog, &d->analog, px, FALCON_HUD_W, FALCON_HUD_H);
    }

    if (f->osd_enabled) {
        const int col_w = 20, row_h = 21, ox = (FALCON_HUD_W - FALCON_OSD_COLS * col_w) / 2;
        const int oy = FALCON_HUD_BAR_H + 10;
        for (int row = 0; row < FALCON_OSD_ROWS; row++) {
            for (int col = 0; col < FALCON_OSD_COLS; col++) {
                uint8_t c = (uint8_t)f->osd[row * FALCON_OSD_COLS + col];
                if (c <= 32u || c >= 127u) continue;
                const int gx = ox + col * col_w + 5;
                const int gy = oy + row * row_h + 3;
                draw_text(px, gx + 2, gy + 2, (const char[]){ (char)c, 0 }, 2, 0, 0, 0, 220);
                draw_text(px, gx, gy, (const char[]){ (char)c, 0 }, 2, 245, 245, 247, 255);
            }
        }
    }
}

falcon_hud_t *falcon_hud_create(void)
{
    const char *root = getenv("TG_RUN_ROOT");
    if (!root || !*root) root = TG_PATH_RUN;
    falcon_hud_t *h = (falcon_hud_t *)calloc(1, sizeof *h);
    if (!h) return NULL;
    h->lock_fd = -1;
    char dir[240];
    snprintf(dir, sizeof dir, "%s/display", root);
    if (mkdir(dir, 0755) < 0 && errno != EEXIST) {
        /* run dir normally already carries display/; missing root fails open below */
    }
    snprintf(h->path, sizeof h->path, "%s/%s", root, TG_FILE_OVERLAY);
    snprintf(h->lock_path, sizeof h->lock_path, "%s/%s", root, TG_FILE_OVERLAY_LOCK);
    snprintf(h->tmp_path, sizeof h->tmp_path, "%s.new", h->path);
    h->lock_fd = open(h->lock_path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (h->lock_fd < 0) { free(h); return NULL; }
    int locked = 0;
    for (int i = 0; i < 50; i++) {
        if (flock(h->lock_fd, LOCK_EX | LOCK_NB) == 0) { locked = 1; break; }
        if (errno != EWOULDBLOCK && errno != EAGAIN && errno != EINTR) break;
        usleep(10000);
    }
    if (!locked) {
        int e = errno ? errno : EBUSY;
        close(h->lock_fd);
        free(h);
        errno = e;
        return NULL;
    }
    unlink(h->path);
    h->px = (uint32_t *)calloc((size_t)FALCON_HUD_W * FALCON_HUD_H, sizeof *h->px);
    if (!h->px) {
        close(h->lock_fd);
        free(h);
        errno = ENOMEM;
        return NULL;
    }
    h->analog = falcon_hud_analog_create();
    if (!h->analog) {
        free(h->px);
        close(h->lock_fd);
        free(h);
        errno = ENOMEM;
        return NULL;
    }
    return h;
}

int falcon_hud_publish(falcon_hud_t *h, const falcon_hud_frame_t *f)
{
    if (!h || !f) { errno = EINVAL; return -1; }

    hud_digest_t cur;
    make_digest(&cur, f);
    if (!f->osd_diag && h->analog)
        falcon_hud_analog_prepare(h->analog, f, &cur.analog);
    if (h->map && h->has_last && memcmp(&cur, &h->last_state, sizeof cur) == 0) {
        return 0;   /* dirty-skip: zero redraw and zero tg_popup_write_card when unchanged */
    }

    if (f->live) render_live(h, f, &cur);
    else render_idle(h, f, &cur);

    if (!h->map) {
        const size_t len = sizeof(tg_popup_hdr) + (size_t)FALCON_HUD_W * FALCON_HUD_H * sizeof(uint32_t);
        int fd = open(h->tmp_path, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (fd < 0) return -1;
        if (ftruncate(fd, (off_t)len) < 0) {
            close(fd);
            unlink(h->tmp_path);
            return -1;
        }
        void *m = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        close(fd);
        if (m == MAP_FAILED) {
            unlink(h->tmp_path);
            return -1;
        }
        tg_popup_hdr *hd = (tg_popup_hdr *)m;
        memset(hd, 0, sizeof *hd);
        hd->magic = TG_POPUP_MAGIC;
        hd->seq = 0;
        hd->x = FALCON_HUD_X;
        hd->y = FALCON_HUD_Y;
        hd->w = FALCON_HUD_W;
        hd->h = FALCON_HUD_H;
        (void)tg_popup_write_card(hd, h->px, FALCON_HUD_W, 1);
        if (rename(h->tmp_path, h->path) < 0) {
            munmap(m, len);
            unlink(h->tmp_path);
            return -1;
        }
        h->map = hd;
        h->map_len = len;
    } else {
        (void)tg_popup_write_card(h->map, h->px, FALCON_HUD_W, 1);
    }

    h->last_state = cur;
    h->has_last = 1;
    h->writes++;
    return 0;
}

uint64_t falcon_hud_writes(const falcon_hud_t *h)
{
    return h ? h->writes : 0;
}

void falcon_hud_destroy(falcon_hud_t *h)
{
    if (!h) return;
    if (h->map) munmap(h->map, h->map_len);
    if (h->lock_fd >= 0) {
        unlink(h->path);
        close(h->lock_fd);
    }
    falcon_hud_analog_destroy(h->analog);
    free(h->px);
    free(h);
}

const char *falcon_hud_path(const falcon_hud_t *h)
{
    return h && h->lock_fd >= 0 ? h->path : NULL;
}
