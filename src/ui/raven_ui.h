/*
 * raven_ui: the RAVEN look for the analog mod (docs/UI-UX-PLAN.md, U0).
 *
 * Pure drawing on the tg_ui canvas (TG_UI_W x TG_UI_H, straight-alpha ARGB; transparent
 * pixels show the video under tg_ui_osd_commit). No I/O apart from loading the logo: every
 * screen draws from a raven_model, so the same code renders on the goggles and in the PC
 * preview (mod/ui/preview). The tinkerglass port of the mod uses the same file with
 * tg_ui -> tg_ui.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RAVEN_UI_H
#define RAVEN_UI_H

#include <stdint.h>

#include "tg_ui.h"

/* ---- tokens (RAVEN) --------------------------------------------------------- */
/* The package build passes the version it derives from git (standalone.py build_version: the
 * release tag or the v<x.y.z> branch). Other builds (the try-out, the PC preview) show this one. */
#ifndef RAVEN_VERSION
#define RAVEN_VERSION "v0.1.06"
#endif

#define RV_RED        0xffed0101u  /* the "RA" of the wordmark */
#define RV_INK        0xff13181eu  /* the "VEN" of the wordmark */
#define RV_CARD       0xff101419u  /* card over video: opaque (a plain store on VIDEO0, see raven_overlay.h) */
#define RV_BAR_BG     0xa60a0d10u  /* top bar strip, ~65 % */
#define RV_ROW_SEL    0x1fffffffu
#define RV_LINE       0x24ffffffu
#define RV_TEXT       0xffffffffu
#define RV_MUTED      0xff9aa3abu
#define RV_FAINT      0xff5c656eu
#define RV_LOCK       0xff35d07fu  /* video locked */
#define RV_WARN       0xffffb020u
#define RV_CELL       0xff1b2027u

enum raven_topbar {
    RAVEN_TOPBAR_OFF = 0,
    RAVEN_TOPBAR_AUTO = 1,
    RAVEN_TOPBAR_ON = 2,
    RAVEN_TOPBAR_CLASSIC = 2,
    RAVEN_TOPBAR_RAPID = 3
};
enum raven_std { RAVEN_STD_NONE, RAVEN_STD_NTSC, RAVEN_STD_PAL };

#define RAVEN_SCAN_MAX 64

typedef struct {
    int band, ch;        /* band index into the model's tables, channel 0..7 */
    int freq, dbm;
    int video;           /* sync found on this channel */
} raven_scan_ent;

typedef struct {
    /* tuned channel and what the receiver reports (analog.status) */
    int band, ch, freq, dbm, locked, std, rec;
    /* frames per second: fields in from the receiver, frames on the panel (0 = no reading) */
    int fps_feed, fps_out;
    /* Rapid OSD telemetry: independent signal quality (0..100%) and QuadFusion antenna weights */
    int signal_pct;
    int fusion_lanes;                         /* active chains: 4 on G3, 2 on N3 (RXDFE2/3) */
    int fusion_w[4];                          /* smoothed fusion weights 0..255 in fixed chain order */
    /* settings (analog.conf) */
    int aspect, topbar, scan_all, std_setting; /* std_setting 0 auto */
    int usb_kib;                               /* USB block size, 16, 8 or 4 KiB (experimental) */
    int sampling, deinterlace, smooth_scaling;
    int decode_width;                          /* saved horizontal samples per active line */
    int hires_saver;                           /* bit 0: decode at 1280 at most, bit 1: a quarter of the colour columns */
    int margin_us;                             /* PhaseLock scanout target */
    int lock_ppm;                              /* PhaseLock's largest clock trim (experimental) */
    int display_mode, display_state, phaselock_hz;                     /* saved display mode and live status */
    int picture;                               /* 0 auto, 1 sharp, 2 rescue */
    int rf_bw;                                 /* 0: 10 MHz, 1: 20 MHz */
    /* band tables (analog_conf.h RK_BAND_*) */
    int nbands;
    const char *band_letters;
    const uint16_t (*band_freq)[8];
    /* last scan; sorted strongest first by the caller. A channel never scanned has dbm 0. */
    raven_scan_ent scan[RAVEN_SCAN_MAX];
    int nscan;
    int scan_running, scan_progress, scan_total, scan_seconds;
    int scan_check, scan_check_n;   /* video check after the power scan: candidates done / to do */
    char scan_msg[64];   /* an error or note on the scan screen ("" none) */
    unsigned disabled;   /* 1 << enum raven_row: not built yet, drawn "Soon" */
} raven_model;

/* Menu rows (the quick menu on the 5D press) */
/* Diagnostics page: what the receiver reports (analog.status) and the view's own counters */
typedef struct {
    int valid;
    int freq, dbm, link, fields, shown, blocks, gain_db, gain_auto, demod_pct, decode_pct;
    int input_hz, fallback, lost_samples;
    int req_err, drops, shed, uptime_s, std, s2_usb;
    char demod[16];
    int workers, worker_pct[4];                     /* per decode worker, 100 = one core full */
    char display_info[48];
    int display_ok;
} raven_diag;

enum raven_row {
    RAVEN_ROW_CHANNEL, RAVEN_ROW_BAND, RAVEN_ROW_SCAN, RAVEN_ROW_BEST, RAVEN_ROW_TOPBAR,
    RAVEN_ROW_RECEIVER, RAVEN_ROW_EXIT, RAVEN_ROW_COUNT
};
enum raven_display_state { RAVEN_SYNCING, RAVEN_ACTIVE, RAVEN_FALLBACK, RAVEN_CROPPED };
enum raven_rx_row {
    RAVEN_RX_STD, RAVEN_RX_PICTURE, RAVEN_RX_RF_BW,
#ifndef RK_N3
    RAVEN_RX_DISPLAY,
#endif
    RAVEN_RX_ASPECT,
#ifndef RK_N3
    RAVEN_RX_EXP,
#endif
    RAVEN_RX_DIAG, RAVEN_RX_ABOUT, RAVEN_RX_COUNT
};
enum raven_exp_row { RAVEN_EXP_LOCK_PPM, RAVEN_EXP_USB_KIB, RAVEN_EXP_MARGIN, RAVEN_EXP_SAMPLING, RAVEN_EXP_RESOLUTION, RAVEN_EXP_HIRES, RAVEN_EXP_DEINTERLACE, RAVEN_EXP_SMOOTH, RAVEN_EXP_COUNT };   /* G3 */

/* Load mod/assets/raven_logo.rgba (NC01). 0 ok; without it the header draws the name as text. */
int raven_logo_load(const char *path);

/* 0..5 bars from dBm (0 = no reading) */
int raven_signal_level(int dbm);
/* Band letter + channel, e.g. "R5"; out needs 4 bytes */
void raven_channel_name(const raven_model *m, int band, int ch, char *out);
const char *raven_band_name(char letter);

/* Clear the canvas to transparent (nothing over the video). */
void raven_clear(tg_ui *ui);

/* Rapid OSD bar geometry and normalization (fixed antenna order, normalized to max weight
 * and scaled by overall signal quality so bar length shows both fusion share and signal). */
#define RAVEN_RAPID_BAR_MAX_W 240
void raven_rapid_bar_lengths(const int weights[4], int lanes, int signal_pct, int max_w, int out_w[4], int *out_count);

/* Screens. Each draws on top of what is on the canvas; call raven_clear first for a frame. */
void raven_draw_topbar(tg_ui *ui, const raven_model *m);
void raven_draw_rapid_osd(tg_ui *ui, const raven_model *m);
void raven_draw_menu(tg_ui *ui, const raven_model *m, int sel);
void raven_menu_rows(int *top, int *bottom);              /* canvas rows the menu card covers */
void raven_topbar_rows(int *top, int *bottom);
void raven_rapid_osd_rows(int *top, int *bottom);
void raven_novideo_rows(int *top, int *bottom);
void raven_scan_rows(int *top, int *bottom);
void raven_grid_rows(const raven_model *m, int *top, int *bottom);
void raven_draw_receiver(tg_ui *ui, const raven_model *m, int sel);
void raven_receiver_rows(int *top, int *bottom);
void raven_draw_experimental(tg_ui *ui, const raven_model *m, int sel);   /* within the receiver rows */
/* Only the selection moved on a list page that stands on the canvas: draw those rows again and give
 * the canvas rows that changed. 0: not possible, draw the whole page. */
enum { RAVEN_PAGE_MENU, RAVEN_PAGE_RECEIVER, RAVEN_PAGE_EXPERIMENTAL };
int raven_draw_moved(tg_ui *ui, const raven_model *m, int page, int from, int to, int *top, int *bottom);
void raven_draw_diag(tg_ui *ui, const raven_model *m, const raven_diag *d);
void raven_draw_about(tg_ui *ui, const char *version);
void raven_about_rows(int *top, int *bottom);
void raven_draw_grid(tg_ui *ui, const raven_model *m, int cur_band, int cur_ch);
void raven_draw_scan(tg_ui *ui, const raven_model *m, int sel);
void raven_draw_toast(tg_ui *ui, const raven_model *m);   /* "R4 · 5769 MHz" after a channel change */
void raven_draw_novideo(tg_ui *ui, const raven_model *m);
void raven_draw_restart(tg_ui *ui, int confirm);                        /* "Restart analog?" confirm (G3) */
void raven_draw_leave(tg_ui *ui, int confirm);                          /* "Leave analog?" confirm */
/* A status or error card in the RAVEN look (logo, title, one line), on a cleared canvas: what
 * the view and the channel list show while starting, stopping or after a failure. */
void raven_draw_message(tg_ui *ui, const char *title, const char *text);
#if defined(RAVEN_STANDALONE) && !defined(RK_N3)
void raven_draw_uninstall(tg_ui *ui, int selected);   /* "Uninstall Raven?" (More menu) */
#endif

#endif
