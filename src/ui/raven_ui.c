/*
 * raven_ui: RAVEN components and screens for the analog mod. See raven_ui.h.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "raven_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- logo ---------------------------------------------------------------------------- */
#define LOGO_CACHE_H 64
#define LOGO_CACHE_MAX_W 512

static struct { int w, h; uint8_t *rgba; } logo;
static struct { int w, h; uint32_t px[LOGO_CACHE_MAX_W * LOGO_CACHE_H]; } logo64;

/* Precompute scaled logo pixels at startup so menu redraws never run nested box filters in flight. */
static void prescale_logo64(void)
{
    logo64.w = logo64.h = 0;
    if (!logo.rgba || logo.h <= 0 || logo.w <= 0) return;
    int w = logo.w * LOGO_CACHE_H / logo.h;
    if (w <= 0 || w > LOGO_CACHE_MAX_W) return;
    for (int oy = 0; oy < LOGO_CACHE_H; oy++) {
        int y0 = oy * logo.h / LOGO_CACHE_H, y1 = (oy + 1) * logo.h / LOGO_CACHE_H;
        if (y1 <= y0) y1 = y0 + 1;
        for (int ox = 0; ox < w; ox++) {
            int x0 = ox * logo.w / w, x1 = (ox + 1) * logo.w / w;
            if (x1 <= x0) x1 = x0 + 1;
            unsigned sr = 0, sg = 0, sb = 0, sa = 0, n = 0;
            for (int sy = y0; sy < y1; sy++)
                for (int sx = x0; sx < x1; sx++) {
                    const uint8_t *q = logo.rgba + ((size_t)sy * (size_t)logo.w + (size_t)sx) * 4u;
                    sr += q[0] * q[3]; sg += q[1] * q[3]; sb += q[2] * q[3]; sa += q[3]; n++;
                }
            logo64.px[(size_t)oy * (size_t)w + (size_t)ox] =
                sa ? ((sa / n) << 24 | (sr / sa) << 16 | (sg / sa) << 8 | (sb / sa)) : 0u;
        }
    }
    logo64.w = w;
    logo64.h = LOGO_CACHE_H;
}

int raven_logo_load(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    uint8_t hdr[12];
    int rc = -1;
    if (fread(hdr, 1, 12, f) == 12 && !memcmp(hdr, "NC01", 4)) {
        int w = hdr[4] | hdr[5] << 8 | hdr[6] << 16 | hdr[7] << 24;
        int h = hdr[8] | hdr[9] << 8 | hdr[10] << 16 | hdr[11] << 24;
        if (w > 0 && h > 0 && w <= 1024 && h <= 512) {
            uint8_t *p = malloc((size_t)w * (size_t)h * 4u);
            if (p && fread(p, 4, (size_t)w * (size_t)h, f) == (size_t)w * (size_t)h) {
                free(logo.rgba);
                logo.w = w; logo.h = h; logo.rgba = p; p = NULL;
                prescale_logo64();
                rc = 0;
            }
            free(p);
        }
    }
    fclose(f);
    return rc;
}

/* source over destination, straight alpha (the canvas starts transparent) */
static void over(uint32_t *d, uint32_t argb)
{
    unsigned a = argb >> 24;
    if (!a) return;
    uint32_t s = *d;
    unsigned da = s >> 24;
    unsigned dw = da * (255u - a) / 255u, oa = a + dw;
    unsigned r = (((argb >> 16) & 255u) * a + ((s >> 16) & 255u) * dw + oa / 2) / oa;
    unsigned g = (((argb >> 8) & 255u) * a + ((s >> 8) & 255u) * dw + oa / 2) / oa;
    unsigned b = ((argb & 255u) * a + (s & 255u) * dw + oa / 2) / oa;
    *d = oa << 24 | r << 16 | g << 8 | b;
}

/* draw the logo with its top-left at x, y, scaled to height h (cached fast-path at h == 64) */
static int draw_logo(tg_ui *ui, int x, int y, int h)
{
    uint32_t *px = tg_ui_pixels(ui);
    if (h == LOGO_CACHE_H && logo64.h == LOGO_CACHE_H && logo64.w > 0) {
        int w = logo64.w;
        for (int oy = 0; oy < LOGO_CACHE_H; oy++) {
            if (y + oy < 0 || y + oy >= TG_UI_H) continue;
            uint32_t *dst = px + (size_t)(y + oy) * TG_UI_W;
            const uint32_t *src = logo64.px + (size_t)oy * (size_t)w;
            for (int ox = 0; ox < w; ox++) {
                if (x + ox < 0 || x + ox >= TG_UI_W) continue;
                uint32_t c = src[ox];
                if (c >> 24) over(&dst[x + ox], c);
            }
        }
        return w;
    }
    if (!logo.rgba) {
        int w = tg_ui_text(ui, TG_FONT_TITLE, x, y, "RA", RV_RED);
        return w + tg_ui_text(ui, TG_FONT_TITLE, x + w, y, "VEN", RV_TEXT);
    }
    int w = logo.w * h / logo.h;
    for (int oy = 0; oy < h; oy++) {
        int y0 = oy * logo.h / h, y1 = (oy + 1) * logo.h / h;
        if (y1 <= y0) y1 = y0 + 1;
        if (y + oy < 0 || y + oy >= TG_UI_H) continue;
        for (int ox = 0; ox < w; ox++) {
            int x0 = ox * logo.w / w, x1 = (ox + 1) * logo.w / w;
            if (x1 <= x0) x1 = x0 + 1;
            if (x + ox < 0 || x + ox >= TG_UI_W) continue;
            unsigned sr = 0, sg = 0, sb = 0, sa = 0, n = 0;
            for (int sy = y0; sy < y1; sy++)
                for (int sx = x0; sx < x1; sx++) {
                    const uint8_t *q = logo.rgba + ((size_t)sy * (size_t)logo.w + (size_t)sx) * 4u;
                    sr += q[0] * q[3]; sg += q[1] * q[3]; sb += q[2] * q[3]; sa += q[3]; n++;
                }
            if (!sa) continue;
            uint32_t c = (sa / n) << 24 | (sr / sa) << 16 | (sg / sa) << 8 | (sb / sa);
            over(&px[(size_t)(y + oy) * TG_UI_W + (size_t)(x + ox)], c);
        }
    }
    return w;
}

/* ---- helpers ------------------------------------------------------------------------- */
int raven_signal_level(int dbm)
{
    if (dbm == 0 || dbm <= -90) return 0;
    if (dbm >= -45) return 5;
    return 1 + (dbm + 90) * 4 / 45;
}

void raven_channel_name(const raven_model *m, int band, int ch, char *out)
{
    char l = (m->band_letters && band >= 0 && band < m->nbands) ? m->band_letters[band] : '?';
    snprintf(out, 4, "%c%d", l, ch + 1);
}

const char *raven_band_name(char letter)
{
    switch (letter) {
    case 'A': return "Band A";
    case 'B': return "Band B";
    case 'E': return "Band E";
    case 'F': return "Fatshark";
    case 'R': return "Race";
    case 'L': return "Low race";
    case 'H': return "High";
    default:  return "?";
    }
}

void raven_clear(tg_ui *ui)
{
    memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4u);
}

static int lh(tg_ui *ui, int font) { return tg_ui_line_height(ui, font); }

/* text vertically centred on cy */
static int text_c(tg_ui *ui, int font, int x, int cy, const char *s, uint32_t c)
{
    return tg_ui_text(ui, font, x, cy - lh(ui, font) / 2, s, c);
}

static int text_r(tg_ui *ui, int font, int x_end, int cy, const char *s, uint32_t c)
{
    int w = tg_ui_text_width(ui, font, s);
    text_c(ui, font, x_end - w, cy, s, c);
    return w;
}

static void dot(tg_ui *ui, int cx, int cy, int r, uint32_t c)
{
    tg_ui_rect(ui, cx - r, cy - r, 2 * r, 2 * r, r, c);
}

/* 5 rising bars, bottom-aligned at y + h; returns the width */
static int bars(tg_ui *ui, int x, int y, int h, int level, uint32_t on)
{
    int bw = h / 4, gap = h / 8;
    for (int i = 0; i < 5; i++) {
        int bh = h * (i + 1) / 5;
        tg_ui_rect(ui, x + i * (bw + gap), y + h - bh, bw, bh, 2, i < level ? on : 0x40ffffffu);
    }
    return 5 * bw + 4 * gap;
}

/* a chevron '›' drawn as text (the fonts carry ‹ ›) */
static void chevron(tg_ui *ui, int x_end, int cy, uint32_t c)
{
    text_r(ui, TG_FONT_STRONG, x_end, cy, "›", c);
}

static void card(tg_ui *ui, int x, int y, int w, int h)
{
    tg_ui_rect(ui, x, y, w, h, 28, RV_CARD);
    tg_ui_outline(ui, x, y, w, h, 28, 2, RV_LINE);
}

/* Set by raven_draw_moved: one bit for each row of the list page to draw again, over what stands
 * there. 0: draw the whole page. */
#define ROWS_HINT 0x80000000u
#define HINT_H 76               /* the line and the text below the rows, clear of the card's edge */
static unsigned rows_only;
_Static_assert(RV_CARD >> 24 == 255, "a fill with the card's colour leaves nothing of the old row");

static void hint(tg_ui *ui, int x, int y, int w, const char *s)
{
    if (rows_only) {
        if (!(rows_only & ROWS_HINT)) return;
        tg_ui_rect(ui, x + 32, y, w - 64, HINT_H, 0, RV_CARD);
    }
    tg_ui_rect(ui, x + 32, y, w - 64, 2, 0, RV_LINE);
    text_c(ui, TG_FONT_SMALL, x + 40, y + 40, s, RV_MUTED);
}

/* header: logo left, current channel + lock dot right */
static void header(tg_ui *ui, const raven_model *m, int x, int y, int w)
{
    draw_logo(ui, x + 40, y + 34, 64);
    char name[4];
    raven_channel_name(m, m->band, m->ch, name);
    int cy = y + 66;
    dot(ui, x + w - 52, cy, 10, m->locked ? RV_LOCK : RV_RED);
    text_r(ui, TG_FONT_TITLE, x + w - 76, cy, name, RV_TEXT);
}

/* ---- menu card geometry (right third: the video stays visible on the left) ---------- */
#define MENU_X 1196
#define MENU_Y 96
#define MENU_W 660
#define ROW_H    84
#define LIST_Y (MENU_Y + 132)   /* the first row of a list page */

static int row_due(int y) { return !rows_only || rows_only >> (y - LIST_Y) / ROW_H & 1u; }

/* a list row: label left, value right (choice: ‹ value ›, link: value ›) */
enum { ROW_PLAIN, ROW_CHOICE, ROW_LINK };
static void row(tg_ui *ui, int x, int y, int w, int h, const char *label, const char *value,
                int kind, int selected, uint32_t value_colour)
{
    int cy = y + h / 2;
    if (!row_due(y)) return;
    if (rows_only) tg_ui_rect(ui, x + 16, y, w - 32, h, 0, RV_CARD);
    if (selected) {
        tg_ui_rect(ui, x + 16, y + 4, w - 32, h - 8, 14, RV_ROW_SEL);
        tg_ui_rect(ui, x + 16, y + 16, 6, h - 32, 3, RV_RED);
    }
    text_c(ui, selected ? TG_FONT_STRONG : TG_FONT_BODY, x + 48, cy, label, RV_TEXT);
    int xe = x + w - 44;
    if (kind == ROW_CHOICE) {
        int wr = text_r(ui, TG_FONT_STRONG, xe, cy, "›", selected ? RV_TEXT : RV_FAINT);
        int space = w - 48 - 44 - 2 * wr - 36 - 16 -
                    tg_ui_text_width(ui, TG_FONT_STRONG, label);
        int font = tg_ui_text_width(ui, TG_FONT_STRONG, value) <= space ?
                   TG_FONT_STRONG : TG_FONT_SMALL;
        int wv = text_r(ui, font, xe - wr - 18, cy, value, value_colour);
        text_r(ui, TG_FONT_STRONG, xe - wr - 18 - wv - 18, cy, "‹", selected ? RV_TEXT : RV_FAINT);
    } else if (kind == ROW_LINK) {
        chevron(ui, xe, cy, selected ? RV_TEXT : RV_FAINT);
        if (value) text_r(ui, TG_FONT_BODY, xe - 40, cy, value, value_colour);
    } else if (value) {
        text_r(ui, TG_FONT_BODY, xe, cy, value, value_colour);
    }
}

/* The card of a list page, down to its first row; without a title the current channel stands there. */
static void list_top(tg_ui *ui, const raven_model *m, int h, const char *title)
{
    if (rows_only) return;
    card(ui, MENU_X, MENU_Y, MENU_W, h);
    if (title) {
        draw_logo(ui, MENU_X + 40, MENU_Y + 34, 64);
        text_r(ui, TG_FONT_STRONG, MENU_X + MENU_W - 44, MENU_Y + 66, title, RV_MUTED);
    } else header(ui, m, MENU_X, MENU_Y, MENU_W);
    tg_ui_rect(ui, MENU_X + 32, LIST_Y - 2, MENU_W - 64, 2, 0, RV_LINE);
}

static int best_entry(const raven_model *m)
{
    for (int i = 0; i < m->nscan; i++)
        if (m->scan[i].dbm) return i;
    return -1;
}

static const char *topbar_name(int t)
{
    switch (t) {
    case RAVEN_TOPBAR_OFF:     return "Off";
    case RAVEN_TOPBAR_AUTO:    return "Auto";
    case RAVEN_TOPBAR_RAPID:   return "Rapid";
    default:                   return "Classic";
    }
}

#define MENU_H (132 + RAVEN_ROW_COUNT * ROW_H + 24 + 80)

void raven_menu_rows(int *top, int *bottom)
{
    *top = MENU_Y - 24;            /* the card's shadow */
    *bottom = MENU_Y + MENU_H + 24;
    if (*top < 0) *top = 0;
    if (*bottom > TG_UI_H) *bottom = TG_UI_H;
}

void raven_draw_menu(tg_ui *ui, const raven_model *m, int sel)
{
    int y = LIST_Y;
    list_top(ui, m, MENU_H, NULL);
    char v[48], name[4];
    static const char *const names[RAVEN_ROW_COUNT] = {
        "Channel", "Band", "Scan", "Best signal", "OSD Mode", "Receiver", "Exit digital",
    };
    for (int r = 0; r < RAVEN_ROW_COUNT; r++, y += ROW_H) {
        int s = r == sel;
        if (!row_due(y)) continue;
        if (m->disabled & (1u << r)) {             /* looks the same selected or not */
            if (rows_only) continue;
            int cy = y + ROW_H / 2;
            text_c(ui, TG_FONT_BODY, MENU_X + 48, cy, names[r], RV_FAINT);
            text_r(ui, TG_FONT_SMALL, MENU_X + MENU_W - 44, cy, "Soon", RV_FAINT);
            continue;
        }
        switch (r) {
        case RAVEN_ROW_CHANNEL:
            raven_channel_name(m, m->band, m->ch, name);
            snprintf(v, sizeof v, "%s  %d", name, m->freq);
            row(ui, MENU_X, y, MENU_W, ROW_H, "Channel", v, ROW_CHOICE, s, RV_TEXT);
            break;
        case RAVEN_ROW_BAND:
            row(ui, MENU_X, y, MENU_W, ROW_H, "Band",
                raven_band_name(m->band_letters ? m->band_letters[m->band] : '?'), ROW_CHOICE, s, RV_TEXT);
            break;
        case RAVEN_ROW_SCAN:
            row(ui, MENU_X, y, MENU_W, ROW_H, "Scan", m->nscan ? "Last: just now" : NULL, ROW_LINK, s, RV_MUTED);
            break;
        case RAVEN_ROW_BEST: {
            int b = best_entry(m);
            row(ui, MENU_X, y, MENU_W, ROW_H, "Best signal", NULL, ROW_LINK, s, RV_TEXT);
            int xe = MENU_X + MENU_W - 44 - 40, cy = y + ROW_H / 2;
            if (b < 0) {
                text_r(ui, TG_FONT_BODY, xe, cy, "Scan first", RV_FAINT);
            } else {
                int bw = 5 * (30 / 4) + 4 * (30 / 8);
                bars(ui, xe - bw, cy - 15, 30, raven_signal_level(m->scan[b].dbm), RV_TEXT);
                raven_channel_name(m, m->scan[b].band, m->scan[b].ch, name);
                text_r(ui, TG_FONT_STRONG, xe - bw - 22, cy, name, RV_TEXT);
            }
            break;
        }
        case RAVEN_ROW_TOPBAR:
            row(ui, MENU_X, y, MENU_W, ROW_H, "OSD Mode", topbar_name(m->topbar), ROW_CHOICE, s, RV_TEXT);
            break;
        case RAVEN_ROW_RECEIVER:
            row(ui, MENU_X, y, MENU_W, ROW_H, "Receiver", NULL, ROW_LINK, s, RV_MUTED);
            break;
        case RAVEN_ROW_EXIT:
            row(ui, MENU_X, y, MENU_W, ROW_H, "Exit digital", NULL, ROW_LINK, s, RV_MUTED);
            break;
        }
    }
    hint(ui, MENU_X, y + 24, MENU_W, "OK select   ‹ › change   BACK close");
}

#ifdef RK_N3
#define RX_ROWS (RAVEN_RX_COUNT + 1)   /* the fixed Display row */
#else
#define RX_ROWS RAVEN_RX_COUNT
#endif
#define RX_H (132 + RX_ROWS * ROW_H + 24 + 80)
_Static_assert(MENU_Y + RX_H <= TG_UI_H, "the receiver page fits the screen");
#define DIAG_ROW_H 58
#define DIAG_H (132 + 12 * DIAG_ROW_H + 24 + 80)

void raven_receiver_rows(int *top, int *bottom)
{
    int h = RX_H > DIAG_H ? RX_H : DIAG_H;
    *top = MENU_Y - 24;
    *bottom = MENU_Y + h + 24;
}

void raven_draw_receiver(tg_ui *ui, const raven_model *m, int sel)
{
    int y = LIST_Y;
    list_top(ui, m, RX_H, "Receiver");
    const char *std = m->std_setting == 1 ? "NTSC" : m->std_setting == 2 ? "PAL" : "Auto";
    row(ui, MENU_X, y, MENU_W, ROW_H, "Video standard", std, ROW_CHOICE, sel == RAVEN_RX_STD, RV_TEXT); y += ROW_H;
    row(ui, MENU_X, y, MENU_W, ROW_H, "Picture",
        m->picture == 1 ? "Sharp" : m->picture == 2 ? "Rescue" : "Auto",
        ROW_CHOICE, sel == RAVEN_RX_PICTURE, RV_TEXT); y += ROW_H;
    row(ui, MENU_X, y, MENU_W, ROW_H, "RF Bandwidth",
        m->rf_bw ? "20 MHz" : "10 MHz",
        ROW_CHOICE, sel == RAVEN_RX_RF_BW, RV_TEXT); y += ROW_H;
#ifdef RK_N3
    row(ui, MENU_X, y, MENU_W, ROW_H, "Display", "Standard", ROW_PLAIN, 0, RV_MUTED);
#else
    const int pal = m->phaselock_hz ? m->phaselock_hz == 50 :
        (m->std_setting == RAVEN_STD_PAL || (!m->std_setting && m->std == RAVEN_STD_PAL));
    const char *lat_val = m->display_mode == 4
        ? (pal ? "PhaseLock 50Hz (Low Latency)" : "PhaseLock 60Hz (Low Latency)")
        : "JIT 100Hz (Standard)";
    row(ui, MENU_X, y, MENU_W, ROW_H, "Display", lat_val,
        ROW_CHOICE, sel == RAVEN_RX_DISPLAY, RV_TEXT);
#endif
    y += ROW_H;
    row(ui, MENU_X, y, MENU_W, ROW_H, "Aspect ratio",
        m->aspect == 1 ? "4:3" : m->aspect == 2 ? "16:9" : "Auto",
        ROW_CHOICE, sel == RAVEN_RX_ASPECT, RV_TEXT); y += ROW_H;
#ifndef RK_N3
    row(ui, MENU_X, y, MENU_W, ROW_H, "Experimental", NULL, ROW_LINK, sel == RAVEN_RX_EXP, RV_MUTED); y += ROW_H;
#endif
    row(ui, MENU_X, y, MENU_W, ROW_H, "Diagnostics", NULL, ROW_LINK, sel == RAVEN_RX_DIAG, RV_MUTED); y += ROW_H;
    row(ui, MENU_X, y, MENU_W, ROW_H, "About", NULL, ROW_LINK, sel == RAVEN_RX_ABOUT, RV_MUTED); y += ROW_H;
    hint(ui, MENU_X, y + 24, MENU_W, "‹ › change   OK open   BACK menu");
}

#ifndef RK_N3
static const char *experimental_hint(const raven_model *m, int sel)
{
    const int detail960 = m->decode_width == 960 && !m->sampling;
    return (sel == RAVEN_EXP_DEINTERLACE || sel == RAVEN_EXP_SMOOTH) ?
         (detail960 ? "Included in 960 px Detail" : "Needs a restart of Analog") : sel == RAVEN_EXP_SAMPLING ?
         (!m->rf_bw ? "High and Full require 20 MHz" : "Needs a restart of Analog") :
         sel == RAVEN_EXP_HIRES ? (m->decode_width < 1280 ? "For 1280 px and up" : "Needs a restart of Analog") :
         sel == RAVEN_EXP_RESOLUTION ? "Needs a restart of Analog" : "‹ › change   BACK receiver";
}

void raven_draw_experimental(tg_ui *ui, const raven_model *m, int sel)
{
    int y = LIST_Y;
    list_top(ui, m, 132 + RAVEN_EXP_COUNT * ROW_H + 24 + 80, "Experimental");
    char ppm[16];
    snprintf(ppm, sizeof ppm, "%d ppm", m->lock_ppm);
    row(ui, MENU_X, y, MENU_W, ROW_H, "Sync trim", ppm,          /* PhaseLock only */
        ROW_CHOICE, sel == RAVEN_EXP_LOCK_PPM, m->display_mode == 4 ? RV_TEXT : RV_MUTED); y += ROW_H;
    row(ui, MENU_X, y, MENU_W, ROW_H, "USB blocks",
        m->usb_kib == 4 ? "4 KiB (Fastest)" : m->usb_kib == 8 ? "8 KiB (Lower latency)" : "16 KiB (Standard)",
        ROW_CHOICE, sel == RAVEN_EXP_USB_KIB, RV_TEXT); y += ROW_H;
    char margin[24];
    snprintf(margin, sizeof margin, "%d.%d ms", m->margin_us / 1000, (m->margin_us / 100) % 10);
    row(ui, MENU_X, y, MENU_W, ROW_H, "Scanout margin", margin,
        ROW_CHOICE, sel == RAVEN_EXP_MARGIN, m->display_mode == 4 ? RV_TEXT : RV_MUTED); y += ROW_H;
    const char *sampling = m->sampling == 2 ? "Full  30.72 MS/s" :
                           m->sampling == 1 ? "High  20.48 MS/s" : "Standard  15.36 MS/s";
    row(ui, MENU_X, y, MENU_W, ROW_H, "Sampling", sampling,
        ROW_CHOICE, sel == RAVEN_EXP_SAMPLING, m->rf_bw ? RV_TEXT : RV_MUTED); y += ROW_H;
    const int detail960 = m->decode_width == 960 && !m->sampling;
    char resolution[32];
    snprintf(resolution, sizeof resolution, "%d px%s", m->decode_width,
             detail960 ? " (Detail)" :
             m->decode_width > 1280 && (m->hires_saver & 1) ? " (runs 1280)" : "");
    row(ui, MENU_X, y, MENU_W, ROW_H, "Resolution", resolution,
        ROW_CHOICE, sel == RAVEN_EXP_RESOLUTION, RV_TEXT); y += ROW_H;
    static const char *const saver[] = {"Off", "Max 1280 px", "1/4 colour", "1280 + 1/4 colour"};
    row(ui, MENU_X, y, MENU_W, ROW_H, "High-res saver", saver[m->hires_saver & 3],     /* 1280 px and up */
        ROW_CHOICE, sel == RAVEN_EXP_HIRES, m->decode_width >= 1280 ? RV_TEXT : RV_MUTED); y += ROW_H;
    row(ui, MENU_X, y, MENU_W, ROW_H, "Deinterlacing", (detail960 || m->deinterlace) ? "Adaptive" : "Off",
        ROW_CHOICE, sel == RAVEN_EXP_DEINTERLACE, detail960 ? RV_MUTED : RV_TEXT); y += ROW_H;
    row(ui, MENU_X, y, MENU_W, ROW_H, "Smooth Scaling", (detail960 || m->smooth_scaling) ? "On" : "Off",
        ROW_CHOICE, sel == RAVEN_EXP_SMOOTH, detail960 ? RV_MUTED : RV_TEXT); y += ROW_H;
    hint(ui, MENU_X, y + 24, MENU_W, experimental_hint(m, sel));
}
#endif

int raven_draw_moved(tg_ui *ui, const raven_model *m, int page, int from, int to, int *top, int *bottom)
{
    void (*draw)(tg_ui *, const raven_model *, int) = raven_draw_menu;
    int n = RAVEN_ROW_COUNT, foot = 0;
#ifdef RK_N3
    if (page != RAVEN_PAGE_MENU) return 0;   /* the receiver's Display row cannot be selected: rows and choices differ */
#else
    if (page == RAVEN_PAGE_RECEIVER) {
        draw = raven_draw_receiver;
        n = RAVEN_RX_COUNT;
    } else if (page == RAVEN_PAGE_EXPERIMENTAL) {
        draw = raven_draw_experimental;
        n = RAVEN_EXP_COUNT;
        foot = strcmp(experimental_hint(m, from), experimental_hint(m, to)) != 0;
    }
#endif
    if (from < 0 || to < 0 || from >= n || to >= n) return 0;
    rows_only = 1u << from | 1u << to | (foot ? ROWS_HINT : 0u);
    draw(ui, m, to);
    rows_only = 0;
    *top = LIST_Y + (from < to ? from : to) * ROW_H;
    *bottom = foot ? LIST_Y + n * ROW_H + 24 + HINT_H : LIST_Y + ((from > to ? from : to) + 1) * ROW_H;
    return 1;
}

/* ---- diagnostics ----------------------------------------------------------------------- */
static void diag_row(tg_ui *ui, int y, const char *label, const char *value, uint32_t vc)
{
    int space = MENU_W - 116 - tg_ui_text_width(ui, TG_FONT_BODY, label);
    int font = tg_ui_text_width(ui, TG_FONT_BODY, value) <= space ? TG_FONT_BODY : TG_FONT_SMALL;
    text_c(ui, TG_FONT_BODY, MENU_X + 48, y + DIAG_ROW_H / 2, label, RV_MUTED);
    text_r(ui, font, MENU_X + MENU_W - 44, y + DIAG_ROW_H / 2, value, vc);
}

void raven_draw_diag(tg_ui *ui, const raven_model *m, const raven_diag *d)
{
    card(ui, MENU_X, MENU_Y, MENU_W, DIAG_H);
    draw_logo(ui, MENU_X + 40, MENU_Y + 34, 64);
    text_r(ui, TG_FONT_STRONG, MENU_X + MENU_W - 44, MENU_Y + 66, "Diagnostics", RV_MUTED);
    int y = MENU_Y + 132;
    tg_ui_rect(ui, MENU_X + 32, y - 2, MENU_W - 64, 2, 0, RV_LINE);
    char v[64], name[4];
    if (!d->valid) {
        diag_row(ui, y, "Receiver", "no status", RV_WARN);
    } else {
        raven_channel_name(m, m->band, m->ch, name);
        snprintf(v, sizeof v, "%s · %d MHz", name, d->freq);
        diag_row(ui, y, "Channel", v, RV_TEXT); y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%d dBm", d->dbm);
        diag_row(ui, y, "Signal", v, RV_TEXT); y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%s%s", d->link ? "locked" : "no lock",
                 d->link ? (d->std == 2 ? " · PAL" : d->std == 1 ? " · NTSC" : "") : "");
        diag_row(ui, y, "Video", v, d->link ? RV_LOCK : RV_WARN); y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%d decoded · %d shown", d->fields, d->shown);
        diag_row(ui, y, "Fields / s", v, RV_TEXT); y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%d", d->blocks);
        diag_row(ui, y, "Radio blocks / s", v, d->blocks >= 440 ? RV_TEXT : RV_WARN); y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%+d dB %s", d->gain_db, d->gain_auto ? "auto" : "fixed");
        diag_row(ui, y, "Gain", v, RV_TEXT); y += DIAG_ROW_H;
        if (d->input_hz)
            snprintf(v, sizeof v, "%s · %d.%02d MS/s%s", d->demod, d->input_hz / 1000000,
                     d->input_hz / 10000 % 100, d->fallback ? " (fallback)" : "");
        else snprintf(v, sizeof v, "%s", d->demod);
        diag_row(ui, y, "Decoder", v, d->fallback ? RV_WARN : RV_TEXT); y += DIAG_ROW_H;
        /* the picture per worker: st_dec_pct adds them up, so 2 workers read up to 200 % */
        if (d->workers > 0) {
            int n = snprintf(v, sizeof v, "sync %d · picture ", d->demod_pct), full = d->demod_pct >= 95;
            for (int i = 0; i < d->workers && n < (int)sizeof v; i++) {
                n += snprintf(v + n, sizeof v - (size_t)n, "%s%d", i ? "/" : "", d->worker_pct[i]);
                if (d->worker_pct[i] >= 95) full = 1;
            }
            if (n < (int)sizeof v) snprintf(v + n, sizeof v - (size_t)n, " %%");
            diag_row(ui, y, "CPU", v, full ? RV_WARN : RV_TEXT);
        } else {
            snprintf(v, sizeof v, "sync %d %% · picture %d %%", d->demod_pct, d->decode_pct);
            diag_row(ui, y, "CPU", v, RV_TEXT);
        }
        y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%d errors · %d dropped", d->req_err, d->drops + d->shed);
        diag_row(ui, y, "Stream", v, d->req_err || d->drops || d->shed ? RV_WARN : RV_TEXT); y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%d", d->lost_samples);
        diag_row(ui, y, "Lost samples", v, d->lost_samples ? RV_WARN : RV_TEXT); y += DIAG_ROW_H;
        snprintf(v, sizeof v, "%d:%02d", d->uptime_s / 60, d->uptime_s % 60);
        diag_row(ui, y, "Receiver up", v, d->s2_usb ? RV_TEXT : RV_WARN); y += DIAG_ROW_H;
        diag_row(ui, y, m->phaselock_hz ? "PhaseLock" : "Display", d->display_info[0] ? d->display_info : "--",
                 d->display_ok ? RV_LOCK : RV_WARN); y += DIAG_ROW_H;
    }
    hint(ui, MENU_X, MENU_Y + DIAG_H - 80, MENU_W, "Updates every second   BACK receiver");
}

/* ---- about ----------------------------------------------------------------------------- */
#define ABOUT_W 1180
#define ABOUT_H 744

void raven_about_rows(int *top, int *bottom)
{
    *top = (TG_UI_H - ABOUT_H) / 2 - 24;
    *bottom = *top + ABOUT_H + 48;
}

void raven_draw_about(tg_ui *ui, const char *version)
{
    int x = (TG_UI_W - ABOUT_W) / 2, y = (TG_UI_H - ABOUT_H) / 2;
    card(ui, x, y, ABOUT_W, ABOUT_H);
    draw_logo(ui, x + 40, y + 34, 64);
    char v[64];
    if (version && *version) snprintf(v, sizeof v, "Analog G3 · %s", version);
    else snprintf(v, sizeof v, "Analog G3");
    text_r(ui, TG_FONT_STRONG, x + ABOUT_W - 44, y + 66, v, RV_MUTED);
    static const char *const lines[] = {
        "5.8 GHz analog video on the DJI Goggles 3, from the Sparrow 2 radio.",
        "Free software under the GNU AGPL-3.0-or-later.",
        "Source and licence: github.com/raven-analog/raven",
        "Copyright 2026 Raven contributors.",
        "",
        "Radio foundation: OpenDJI (MIT).",
        "Third-party credits and licence notices are in NOTICE.",
        "Distributed without warranty. You may share it under the AGPL.",
        "",
        "Not affiliated with, authorised or endorsed by DJI. DJI and DJI Goggles",
        "are trademarks of SZ DJI Technology Co., Ltd.",
    };
    int ly = y + 150;
    for (unsigned i = 0; i < sizeof lines / sizeof lines[0]; i++, ly += 44)
        if (*lines[i]) text_c(ui, TG_FONT_SMALL, x + 48, ly, lines[i], i < 4 ? RV_TEXT : RV_MUTED);
    hint(ui, x, y + ABOUT_H - 80, ABOUT_W, "BACK receiver");
}

/* ---- top bar ------------------------------------------------------------------------- */
void raven_draw_topbar(tg_ui *ui, const raven_model *m)
{
    const int h = 84, cy = h / 2;   /* TOPBAR_H */
    tg_ui_rect(ui, 0, 0, TG_UI_W, h, 0, RV_BAR_BG);
    char name[4], f[24];
    raven_channel_name(m, m->band, m->ch, name);
    int x = 56;
    tg_ui_rect(ui, x - 16, cy - 26, 6, 52, 3, RV_RED);
    x += text_c(ui, TG_FONT_TITLE, x, cy, name, RV_TEXT) + 22;
    snprintf(f, sizeof f, "%d MHz", m->freq);
    x += text_c(ui, TG_FONT_BODY, x, cy + 4, f, RV_MUTED) + 48;
    x += bars(ui, x, cy - 18, 36, m->locked ? raven_signal_level(m->dbm) : 0, RV_TEXT) + 20;
    snprintf(f, sizeof f, "%d dBm", m->dbm);
    text_c(ui, TG_FONT_SMALL, x, cy + 2, f, RV_MUTED);

    int xe = TG_UI_W - 56;
    if (m->rec) {
        int w = text_r(ui, TG_FONT_STRONG, xe, cy, "REC", RV_TEXT);
        dot(ui, xe - w - 22, cy, 11, RV_RED);
        xe -= w + 70;
    }
    if (m->std) xe -= text_r(ui, TG_FONT_STRONG, xe, cy, m->std == RAVEN_STD_PAL ? "PAL" : "NTSC", RV_TEXT) + 44;
    int w = text_r(ui, TG_FONT_SMALL, xe, cy + 2, m->locked ? "VIDEO" : "NO VIDEO", m->locked ? RV_MUTED : RV_WARN);
    dot(ui, xe - w - 20, cy, 9, m->locked ? RV_LOCK : RV_WARN);
    xe -= w + 20 + 9 + 44;
    if (m->fps_out > 0 || m->fps_feed > 0) {   /* "50 FPS"; "48/50 FPS" when in and out differ */
        int fi = m->fps_feed < 100 ? m->fps_feed : 99, fo = m->fps_out < 100 ? m->fps_out : 99;
        if (fi == fo) snprintf(f, sizeof f, "%d FPS", fo);
        else snprintf(f, sizeof f, "%d/%d FPS", fi, fo);
        text_r(ui, TG_FONT_SMALL, xe, cy + 2, f, RV_MUTED);
    }
}

void raven_draw_toast(tg_ui *ui, const raven_model *m)
{
    char name[4], f[32];
    raven_channel_name(m, m->band, m->ch, name);
    snprintf(f, sizeof f, "%d MHz", m->freq);
    int wn = tg_ui_text_width(ui, TG_FONT_TITLE, name), wf = tg_ui_text_width(ui, TG_FONT_BODY, f);
    int w = 48 + wn + 24 + wf + 40 + 60 + 48, h = 104;
    int x = (TG_UI_W - w) / 2, y = TG_UI_H - h - 96, cy = y + h / 2;
    tg_ui_rect(ui, x, y, w, h, h / 2, RV_CARD);
    tg_ui_rect(ui, x + 26, cy - 22, 6, 44, 3, RV_RED);
    int px = x + 48;
    px += text_c(ui, TG_FONT_TITLE, px, cy, name, RV_TEXT) + 24;
    px += text_c(ui, TG_FONT_BODY, px, cy + 4, f, RV_MUTED) + 40;
    bars(ui, px, cy - 16, 32, m->locked ? raven_signal_level(m->dbm) : 0, RV_TEXT);
}

#define NOVIDEO_H 150
#define NOVIDEO_Y (TG_UI_H - NOVIDEO_H - 150)
#define TOPBAR_H 84
#define RAPID_OSD_TOP 10
#define RAPID_OSD_H 78

void raven_topbar_rows(int *top, int *bottom) { *top = 0; *bottom = TOPBAR_H; }
void raven_rapid_osd_rows(int *top, int *bottom) { *top = RAPID_OSD_TOP; *bottom = RAPID_OSD_H; }
void raven_novideo_rows(int *top, int *bottom) { *top = NOVIDEO_Y; *bottom = NOVIDEO_Y + NOVIDEO_H; }

void raven_rapid_bar_lengths(const int weights[4], int lanes, int signal_pct, int max_w, int out_w[4], int *out_count)
{
    int count = (lanes == 2) ? 2 : 4;
    /* N3 uses RXDFE2/RXDFE3 (indices 2 and 3); G3 uses all four chains (0..3). Never sort. */
    int start = (count == 2) ? 2 : 0;
    int wmax = 0;
    for (int i = 0; i < 4; i++) out_w[i] = 0;
    if (out_count) *out_count = count;
    if (!weights || max_w <= 0) return;
    if (signal_pct < 0) signal_pct = 0;
    if (signal_pct > 100) signal_pct = 100;
    int eff_max = (max_w * signal_pct + 50) / 100;
    if (eff_max <= 0) return;
    for (int i = 0; i < count; i++) {
        int w = weights[start + i];
        if (w > wmax) wmax = w;
    }
    if (wmax <= 0) return;
    for (int i = 0; i < count; i++) {
        int w = weights[start + i];
        if (w <= 0) continue;
        int len = (w * eff_max + wmax / 2) / wmax;
        if (len > max_w) len = max_w;
        out_w[i] = len;
    }
}

void raven_draw_rapid_osd(tg_ui *ui, const raven_model *m)
{
    const uint32_t pill_bg  = 0x780a0d10u;   /* subtle dark translucent backdrop */
    const uint32_t track_bg = 0x580a0d10u;   /* subtle bar track for bright-sky contrast */
    const uint32_t fg       = 0xf2ffffffu;   /* monochromatic white */
    const int cy = 44;

    /* 1. Top left: band + channel + frequency, e.g. "A1 5865" */
    char name[4], chan_txt[20];
    raven_channel_name(m, m->band, m->ch, name);
    snprintf(chan_txt, sizeof chan_txt, "%s %d", name, m->freq);
    int cw = tg_ui_text_width(ui, TG_FONT_STRONG, chan_txt);
    int ch_h = lh(ui, TG_FONT_STRONG);
    int px = 32, pill_h = ch_h + 12, pill_y = cy - pill_h / 2;
    tg_ui_rect(ui, px, pill_y, cw + 28, pill_h, 10, pill_bg);
    text_c(ui, TG_FONT_STRONG, px + 14, cy, chan_txt, fg);

    /* 2. Top center: stacked QuadFusion antenna weight bars (4 on G3, 2 on N3),
     * scaled by overall signal quality so all bars shorten as signal drops. */
    int bar_w[4], nbars = 4;
    raven_rapid_bar_lengths(m->fusion_w, m->fusion_lanes, m->signal_pct, RAVEN_RAPID_BAR_MAX_W, bar_w, &nbars);

    const int bar_h = 8;
    const int bar_gap = 6;
    const int bar_r = 4;
    int bar_x = (TG_UI_W - RAVEN_RAPID_BAR_MAX_W) / 2;
    int stack_h = nbars * bar_h + (nbars - 1) * bar_gap;
    int bar_y0 = cy - stack_h / 2;

    int pad_x = 16, pad_y = 8;
    tg_ui_rect(ui, bar_x - pad_x, bar_y0 - pad_y, RAVEN_RAPID_BAR_MAX_W + pad_x * 2, stack_h + pad_y * 2, 10, pill_bg);

    for (int i = 0; i < nbars; i++) {
        int by = bar_y0 + i * (bar_h + bar_gap);
        tg_ui_rect(ui, bar_x, by, RAVEN_RAPID_BAR_MAX_W, bar_h, bar_r, track_bg);
        if (bar_w[i] > 0) {
            int r = bar_w[i] < bar_h ? bar_w[i] / 2 : bar_r;
            tg_ui_rect(ui, bar_x, by, bar_w[i], bar_h, r, fg);
        }
    }
}

void raven_draw_novideo(tg_ui *ui, const raven_model *m)
{
    char name[4], f[48];
    raven_channel_name(m, m->band, m->ch, name);
    snprintf(f, sizeof f, "%s · %d MHz", name, m->freq);
    int w1 = tg_ui_text_width(ui, TG_FONT_STRONG, "No video");
    int w2 = tg_ui_text_width(ui, TG_FONT_BODY, f);
    int w = (w1 > w2 ? w1 : w2) + 120, h = NOVIDEO_H;
    /* lower third, see-through: a breaking-up picture is still worth seeing in the middle */
    int x = (TG_UI_W - w) / 2, y = NOVIDEO_Y;
    tg_ui_rect(ui, x, y, w, h, 30, RV_BAR_BG);
    dot(ui, x + 48, y + 50, 9, RV_WARN);
    tg_ui_text(ui, TG_FONT_STRONG, x + 72, y + 28, "No video", RV_TEXT);
    tg_ui_text(ui, TG_FONT_BODY, x + 72, y + 80, f, RV_MUTED);
}

void raven_draw_leave(tg_ui *ui, int confirm)
{
    const int w = MENU_W, h = 2 * ROW_H + 196;
    const int x = MENU_X, y = (TG_UI_H - h) / 2;
    card(ui, x, y, w, h);
    const char *question = "Are you sure you want to leave analog?";
    int font = tg_ui_text_width(ui, TG_FONT_STRONG, question) > w - 96 ? TG_FONT_SMALL : TG_FONT_STRONG;
    text_c(ui, font, x + 48, y + 60, question, RV_TEXT);
    row(ui, x, y + 108, w, ROW_H, "Cancel", NULL, ROW_PLAIN, !confirm, RV_TEXT);
    row(ui, x, y + 108 + ROW_H, w, ROW_H, "Exit digital", NULL, ROW_PLAIN, confirm, RV_TEXT);
    hint(ui, x, y + h - 72, w, "OK select   BACK cancel");
}

#ifndef RK_N3
void raven_draw_restart(tg_ui *ui, int confirm)
{
    const int w = MENU_W, h = 2 * ROW_H + 292;
    const int x = MENU_X, y = (TG_UI_H - h) / 2;
    card(ui, x, y, w, h);
    text_c(ui, TG_FONT_STRONG, x + 48, y + 60, "Analog needs to be restarted.", RV_TEXT);
    text_c(ui, TG_FONT_STRONG, x + 48, y + 108, "Want to restart?", RV_TEXT);
    text_c(ui, TG_FONT_SMALL, x + 48, y + 156, "There is no picture until it is back.", RV_MUTED);
    row(ui, x, y + 204, w, ROW_H, "Later", NULL, ROW_PLAIN, !confirm, RV_TEXT);
    row(ui, x, y + 204 + ROW_H, w, ROW_H, "Restart", NULL, ROW_PLAIN, confirm, RV_TEXT);
    hint(ui, x, y + h - 72, w, "OK select   BACK later");
}
#endif

void raven_draw_message(tg_ui *ui, const char *title, const char *text)
{
    raven_clear(ui);
    int tw = tg_ui_text_width(ui, TG_FONT_TITLE, title ? title : "");
    int bw = text && *text ? tg_ui_text_width(ui, TG_FONT_BODY, text) : 0;
    int w = (tw > bw ? tw : bw) + 96;
    if (w < 720) w = 720;
    if (w > TG_UI_W - 80) w = TG_UI_W - 80;
    int h = text && *text ? 300 : 230, x = (TG_UI_W - w) / 2, y = (TG_UI_H - h) / 2;
    card(ui, x, y, w, h);
    draw_logo(ui, x + 40, y + 34, 64);
    tg_ui_rect(ui, x + 26, y + 134, 6, 52, 3, RV_RED);
    tg_ui_text(ui, TG_FONT_TITLE, x + 48, y + 124, title ? title : "", RV_TEXT);
    if (text && *text) tg_ui_text(ui, TG_FONT_BODY, x + 48, y + 200, text, RV_MUTED);
}

#if defined(RAVEN_STANDALONE) && !defined(RK_N3)
/* "Uninstall Raven?" from DJI's More menu (standalone G3 only, raven_uninstall.h): the card of
 * raven_draw_message with the two rows of raven_draw_leave. */
void raven_draw_uninstall(tg_ui *ui, int selected)
{
    static const char question[] = "Are you sure you want to uninstall Raven?";
    static const char kept[] = "Saved channels and settings will be kept.";
    raven_clear(ui);
    int w = tg_ui_text_width(ui, TG_FONT_BODY, question) + 96;
    if (w < 860) w = 860;
    if (w > TG_UI_W - 80) w = TG_UI_W - 80;
    const int h = 300 + 2 * ROW_H + 96, x = (TG_UI_W - w) / 2, y = (TG_UI_H - h) / 2;
    card(ui, x, y, w, h);
    draw_logo(ui, x + 40, y + 34, 64);
    tg_ui_rect(ui, x + 26, y + 134, 6, 52, 3, RV_RED);
    tg_ui_text(ui, TG_FONT_TITLE, x + 48, y + 124, "Uninstall Raven", RV_TEXT);
    tg_ui_text(ui, TG_FONT_BODY, x + 48, y + 200, question, RV_TEXT);
    tg_ui_text(ui, TG_FONT_SMALL, x + 48, y + 246, kept, RV_MUTED);
    row(ui, x, y + 300, w, ROW_H, "Cancel", NULL, ROW_PLAIN, !selected, RV_TEXT);
    row(ui, x, y + 300 + ROW_H, w, ROW_H, "Uninstall Raven", NULL, ROW_PLAIN, selected, RV_TEXT);
    hint(ui, x, y + h - 72, w, "OK select   BACK cancel");
}
#endif

/* ---- channel grid -------------------------------------------------------------------- */
static int scan_dbm(const raven_model *m, int band, int ch, int *video)
{
    for (int i = 0; i < m->nscan; i++)
        if (m->scan[i].band == band && m->scan[i].ch == ch) {
            if (video) *video = m->scan[i].video;
            return m->scan[i].dbm;
        }
    if (video) *video = 0;
    return 0;
}

static int grid_h(const raven_model *m) { return 132 + 56 + m->nbands * (92 + 10) + 24 + 80; }

void raven_grid_rows(const raven_model *m, int *top, int *bottom)
{
    *top = (TG_UI_H - grid_h(m)) / 2 - 24;
    if (*top < 0) *top = 0;
    *bottom = (TG_UI_H + grid_h(m)) / 2 + 24;
    if (*bottom > TG_UI_H) *bottom = TG_UI_H;
}

void raven_draw_grid(tg_ui *ui, const raven_model *m, int cur_band, int cur_ch)
{
    const int cw = 164, ch_h = 92, gap = 10, lab = 230;
    int w = 48 + lab + 8 * cw + 7 * gap + 48;
    int h = 132 + 56 + m->nbands * (ch_h + gap) + 24 + 80;
    int x = (TG_UI_W - w) / 2, y = (TG_UI_H - h) / 2;
    card(ui, x, y, w, h);
    draw_logo(ui, x + 40, y + 34, 64);
    text_r(ui, TG_FONT_STRONG, x + w - 44, y + 66, "Channels", RV_MUTED);
    int gx = x + 48 + lab, gy = y + 132;
    char t[16];
    for (int c = 0; c < 8; c++) {
        snprintf(t, sizeof t, "%d", c + 1);
        int tw = tg_ui_text_width(ui, TG_FONT_SMALL, t);
        text_c(ui, TG_FONT_SMALL, gx + c * (cw + gap) + (cw - tw) / 2, gy + 26, t, RV_MUTED);
    }
    gy += 56;
    for (int b = 0; b < m->nbands; b++) {
        int ry = gy + b * (ch_h + gap), cy = ry + ch_h / 2;
        char l[2] = { m->band_letters[b], 0 };
        text_c(ui, TG_FONT_STRONG, x + 48, cy, l, b == cur_band ? RV_TEXT : RV_MUTED);
        text_c(ui, TG_FONT_SMALL, x + 92, cy + 2, raven_band_name(l[0]), RV_MUTED);
        for (int c = 0; c < 8; c++) {
            int cx = gx + c * (cw + gap);
            int video = 0, dbm = scan_dbm(m, b, c, &video);
            int lvl = raven_signal_level(dbm);
            uint32_t fill = RV_CELL;
            if (dbm) {
                unsigned a = 40u + (unsigned)lvl * 36u;   /* stronger = brighter */
                fill = video ? (a << 24 | (RV_RED & 0xffffffu)) : (a / 2u << 24 | 0xffffffu);
            }
            tg_ui_rect(ui, cx, ry, cw, ch_h, 14, RV_CELL);
            if (dbm) tg_ui_rect(ui, cx, ry, cw, ch_h, 14, fill);
            snprintf(t, sizeof t, "%d", m->band_freq[b][c]);
            int tw = tg_ui_text_width(ui, TG_FONT_BODY, t);
            uint32_t tc = (m->band_freq[b][c] < 5470 || m->band_freq[b][c] > 5969) ? RV_FAINT : RV_TEXT;
            text_c(ui, TG_FONT_BODY, cx + (cw - tw) / 2, cy, t, tc);
            if (b == m->band && c == m->ch) dot(ui, cx + cw - 18, ry + 18, 8, RV_TEXT);
            if (b == cur_band && c == cur_ch)
                tg_ui_outline(ui, cx - 8, ry - 8, cw + 16, ch_h + 16, 20, 4, RV_TEXT);
        }
    }
    int hy = gy + m->nbands * (ch_h + gap) + 14;
    hint(ui, x, hy, w, "OK tune   5D move   dot = current   red = video found   brighter = stronger   BACK menu");
}

/* ---- scan ---------------------------------------------------------------------------- */
#define SCAN_W 1240
#define SCAN_H 860

/* the bands a scan covers: the five common ones, or all */
static int scan_band(const raven_model *m, int b)
{
    char l = m->band_letters[b];
    return m->scan_all || l == 'A' || l == 'B' || l == 'E' || l == 'F' || l == 'R';
}

void raven_scan_rows(int *top, int *bottom)
{
    *top = (TG_UI_H - SCAN_H) / 2 - 24;
    *bottom = *top + SCAN_H + 48;
}
void raven_draw_scan(tg_ui *ui, const raven_model *m, int sel)
{
    const int w = SCAN_W, h = SCAN_H;
    int x = (TG_UI_W - w) / 2, y = (TG_UI_H - h) / 2;
    card(ui, x, y, w, h);
    draw_logo(ui, x + 40, y + 34, 64);
    char t[96], name[4];
    if (m->scan_running) {
        if (m->scan_check_n)
            snprintf(t, sizeof t, "Checking for video · %d of %d", m->scan_check, m->scan_check_n);
        else
            snprintf(t, sizeof t, "Scanning %s · %d s", m->scan_all ? "all bands" : "common bands", m->scan_seconds);
        text_r(ui, TG_FONT_STRONG, x + w - 44, y + 66, t, RV_MUTED);
    } else {
        text_r(ui, TG_FONT_STRONG, x + w - 44, y + 66, "Scan result", RV_MUTED);
    }
    /* spectrum: every channel of the range at its frequency; a bar once it has been measured */
    int sx = x + 48, sy = y + 140, sw = w - 96, sh = 220;
    tg_ui_rect(ui, sx, sy, sw, sh, 14, RV_CELL);
    int fmin = 0, fmax = 0;
    for (int b = 0; b < m->nbands; b++) {
        if (!scan_band(m, b)) continue;
        for (int c = 0; c < 8; c++) {
            int f = m->band_freq[b][c];
            if (f < 5470 || f > 5969) continue;
            if (!fmin || f < fmin) fmin = f;
            if (f > fmax) fmax = f;
        }
    }
    int k = m->nscan < RAVEN_SCAN_MAX ? m->nscan : RAVEN_SCAN_MAX;
    const raven_scan_ent *by_f = m->scan;
    if (fmax > fmin) {
        const int bw = 10, span = sw - 64;
#define FX(f) (sx + 32 + ((f) - fmin) * span / (fmax - fmin) - bw / 2)
        for (int b = 0; b < m->nbands; b++) {
            if (!scan_band(m, b)) continue;
            for (int c = 0; c < 8; c++) {
                int f = m->band_freq[b][c];
                if (f >= 5470 && f <= 5969) tg_ui_rect(ui, FX(f), sy + sh - 22, bw, 6, 3, 0x30ffffffu);
            }
        }
        for (int i = 0; i < k; i++) {
            int lvl = by_f[i].dbm ? (by_f[i].dbm + 95) * (sh - 60) / 60 : 0;
            if (lvl < 6) lvl = 6;
            if (lvl > sh - 40) lvl = sh - 40;
            tg_ui_rect(ui, FX(by_f[i].freq), sy + sh - 16 - lvl, bw, lvl, 4, by_f[i].video ? RV_RED : 0xb0ffffffu);
        }
#undef FX
        char lo[16], hi[16];
        snprintf(lo, sizeof lo, "%d MHz", fmin);
        snprintf(hi, sizeof hi, "%d MHz", fmax);
        text_c(ui, TG_FONT_SMALL, sx + 16, sy + sh + 26, lo, RV_FAINT);
        text_r(ui, TG_FONT_SMALL, sx + sw - 16, sy + sh + 26, hi, RV_FAINT);
    }
    int ly = sy + sh + 60;
    if (m->scan_running) {
        int n = m->scan_total + m->scan_check_n, d = m->scan_progress + m->scan_check;
        int pw = sw * (d > 0 ? d : 0) / (n ? n : 1);
        tg_ui_rect(ui, sx, ly, sw, 8, 4, 0x30ffffffu);
        tg_ui_rect(ui, sx, ly, pw, 8, 4, RV_RED);
        text_c(ui, TG_FONT_BODY, sx, ly + 70, m->scan_check_n ? "Looking for a video picture on the strongest channels."
                                                             : "Measuring the signal on each channel; the picture pauses.", RV_MUTED);
        const raven_scan_ent *top = k ? &m->scan[0] : NULL;   /* strongest so far (sorted) */
        if (top) {
            raven_channel_name(m, top->band, top->ch, name);
            int px = sx + text_c(ui, TG_FONT_BODY, sx, ly + 150, "Strongest so far", RV_MUTED) + 28;
            px += text_c(ui, TG_FONT_STRONG, px, ly + 150, name, RV_TEXT) + 18;
            snprintf(t, sizeof t, "%d MHz", top->freq);
            px += text_c(ui, TG_FONT_BODY, px, ly + 150, t, RV_MUTED) + 24;
            bars(ui, px, ly + 135, 30, raven_signal_level(top->dbm), RV_TEXT);
        }
        hint(ui, x, y + h - 80, w, "BACK cancel");
        return;
    }
    if (m->scan_msg[0]) {
        dot(ui, sx + 12, ly + 40, 9, RV_WARN);
        text_c(ui, TG_FONT_BODY, sx + 36, ly + 40, m->scan_msg, RV_TEXT);
        ly += 80;
    } else if (!k) {
        text_c(ui, TG_FONT_BODY, sx, ly + 40, "No scan yet.", RV_MUTED);
    }
    /* strongest first, one row per frequency: two columns of four */
    const int rw = (sw - 24) / 2, rh = 84;
    int idx[8], rows = 0;
    for (int i = 0; i < k && rows < 8; i++) {
        int dup = 0;
        for (int j = 0; j < i; j++) dup |= m->scan[j].freq == m->scan[i].freq;
        if (!dup) idx[rows++] = i;
    }
    if (m->scan_msg[0] && rows > 6) rows = 6;
    for (int i = 0; i < rows; i++) {
        int rx = sx + (i / 4) * (rw + 24), ry = ly + (i % 4) * (rh + 8), cy = ry + rh / 2;
        const raven_scan_ent *e = &m->scan[idx[i]];
        if (i == sel) {
            tg_ui_rect(ui, rx, ry, rw, rh, 14, RV_ROW_SEL);
            tg_ui_rect(ui, rx, ry + 14, 6, rh - 28, 3, RV_RED);
        }
        raven_channel_name(m, e->band, e->ch, name);
        text_c(ui, TG_FONT_STRONG, rx + 36, cy, name, RV_TEXT);
        snprintf(t, sizeof t, "%d", e->freq);
        text_c(ui, TG_FONT_BODY, rx + 108, cy, t, RV_MUTED);
        int bx = rx + 224;
        bx += bars(ui, bx, cy - 15, 30, raven_signal_level(e->dbm), RV_TEXT) + 18;
        snprintf(t, sizeof t, "%d dBm", e->dbm);
        text_c(ui, TG_FONT_SMALL, bx, cy + 2, t, RV_MUTED);
        if (e->video) {
            int tw = tg_ui_text_width(ui, TG_FONT_SMALL, "VIDEO");
            tg_ui_rect(ui, rx + rw - tw - 52, cy - 20, tw + 32, 40, 20, RV_RED);
            text_c(ui, TG_FONT_SMALL, rx + rw - tw - 36, cy, "VIDEO", RV_TEXT);
        }
    }
    hint(ui, x, y + h - 80, w, m->scan_all ? "OK tune   5D move   ‹ › scan common bands   BACK menu"
                                           : "OK tune   5D move   ‹ › scan all bands   BACK menu");
}
