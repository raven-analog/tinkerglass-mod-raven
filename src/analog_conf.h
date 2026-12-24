/*
 * analog_conf.h — Shared 5.8 GHz band tables, persistent analog.conf,
 * scan-results.txt parser, and daemon path helpers for Raven.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_ANALOG_CONF_H
#define RK_ANALOG_CONF_H

#if defined(RAVEN_TG_MOD) && (defined(RAVEN_STANDALONE) || defined(RK_N3))
#error "TinkerGlass is a separate G3 build target"
#endif

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifndef _WIN32
#include <sys/file.h>
#include <unistd.h>
#else
#include <io.h>
#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif
#ifndef strtok_r
#define strtok_r strtok_s
#endif
#endif
#include <sys/stat.h>

/* Fallbacks when no TG_DATA_DIR / TG_RUN_DIR is set: the runtime's own tree (tinkerglass or
 * Raven's standalone runtime) when its contract header is on the include path. */
#if !defined(RK_DEFAULT_DATA_DIR) && defined(__has_include)
#if __has_include("tg_contract.h")
#include "tg_contract.h"
#define RK_DEFAULT_DATA_DIR TG_PATH_DATA "/twotoz_analog"
#define RK_DEFAULT_RUN_DIR TG_PATH_RUN "/twotoz_analog"
#endif
#endif

/* The receiver IPC directory. An N3 build with a writable run root (Raven standalone:
 * /data/raven/run) uses it; without one the historical /dev/raven-analog is kept. On the N3
 * /dev is a read-only devtmpfs, so the run root is the path that works there. */
#ifndef RK_ANALOG_IPC
#if defined(RAVEN_TG_MOD)
#define RK_ANALOG_IPC TG_PATH_RUN "/twotoz_analog/receiver"
#elif defined(RK_N3) && defined(TG_PATH_RUN)
#define RK_ANALOG_IPC TG_PATH_RUN "/raven-analog"
#else
#define RK_ANALOG_IPC "/dev/raven-analog"
#endif
#endif

#ifndef RK_DEFAULT_DATA_DIR
#define RK_DEFAULT_DATA_DIR "/data/tinkerglass/data/twotoz_analog"
#endif

#ifndef RK_DEFAULT_RUN_DIR
#define RK_DEFAULT_RUN_DIR "/data/tinkerglass/run/twotoz_analog"
#endif

#ifdef RK_N3
/* N3 persistent installs run the executables and libraries from flat /vendor/raven_* files
 * (dji_services can execute vendor_file but not /data), while the assets and mutable tree stay
 * under /data/raven/current. The RAM trial still runs the same binaries from its staged tree;
 * an executable under /vendor therefore selects the flat layout, anything else keeps the
 * historical exe-relative layout. */
static inline int rk_exe_path(char *out, size_t n)
{
    ssize_t r = readlink("/proc/self/exe", out, n - 1);
    if (r <= 0) { if (n) out[0] = 0; return -1; }
    out[r] = 0;
    return 0;
}

static inline int rk_exe_is_flat_vendor(const char *exe)
{
    return !strncmp(exe, "/vendor/", 8);
}

static inline void rk_mod_asset_path(char *out, size_t n, const char *name)
{
    char exe[512];
    if (n) out[0] = 0;
    if (rk_exe_path(exe, sizeof exe) == 0 && rk_exe_is_flat_vendor(exe)) {
        snprintf(out, n, "%s/mods/twotoz_analog/assets/%s", TG_PATH_CURRENT, name);
        return;
    }
    snprintf(out, n, "%s", exe);
    for (int cut = 0; cut < 2; cut++) { char *sl = strrchr(out, '/'); if (sl) *sl = 0; }
    size_t l = strlen(out);
    if (l + 1 < n) snprintf(out + l, n - l, "/assets/%s", name);
}

static inline int rk_sibling_bin_path(const char *sibling, const char *flat_rel, char *out, size_t n)
{
    char exe[512];
    if (rk_exe_path(exe, sizeof exe) == 0 && rk_exe_is_flat_vendor(exe))
        return tg_flat_path(flat_rel, out, (int)n) < 0 ? -1 : 0;
    snprintf(out, n, "%s", exe);
    char *slash = strrchr(out, '/');
    if (!slash || (size_t)(slash - out) + 1 + strlen(sibling) >= n) return -1;
    memcpy(slash + 1, sibling, strlen(sibling) + 1);
    return 0;
}
#endif

#define RK_NUM_BANDS 7
#define RK_SCAN_MAX  64

static const char RK_BAND_LETTERS[RK_NUM_BANDS + 1] = "ABEFRLH";
static const char *const RK_BAND_NAMES[RK_NUM_BANDS] = {
    "A (Boscam A)", "B (Boscam B)", "E (Edge/Air)", "F (Fatshark)",
    "R (Raceband)", "L (Lowband)",  "H (Highband)",
};
static const uint16_t RK_BAND_FREQ[RK_NUM_BANDS][8] = {
    { 5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725 }, /* A */
    { 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866 }, /* B */
    { 5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945 }, /* E */
    { 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880 }, /* F */
    { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 }, /* R */
    { 5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621 }, /* L */
    { 5653, 5703, 5753, 5803, 5853, 5903, 5953, 6003 }, /* H */
};

typedef struct {
    int band;       /* 0..6 ('A' = 0 default) */
    int channel;    /* 0..7 (0 default: A1 = 5865) */
    int freq;       /* MHz */
    int locked;     /* 1 once the receiver confirms video on this channel */
    int rf_assist;  /* always 1: search hold + slow DC estimate (the "RF mode" choice is gone) */
    int std;        /* 0 auto, 1 ntsc, 2 pal */
    int scan_all;   /* 0 common (A/B/E/F/R), 1 all (A..H) */
    int aspect;     /* 0 Auto, 1 4:3, 2 16:9 */
    int topbar;     /* OSD Mode: 0 off, 1 auto (default), 2 classic, 3 rapid */
    int picture;    /* docs/PICTURE-PLAN.md: 0 auto (default), 1 sharp, 2 rescue */
    int rf_bw;      /* 0: 10 MHz, 1: 20 MHz (default) */
    int low_latency; /* display choice applied on menu close */
    int usb_kib;    /* experimental, G3: USB block size, 16 (default), 8 or 4 KiB */
    int smooth_scaling; /* G3, viewer-side luma interpolation */
    int deinterlace;  /* opt-in motion-adaptive luma */
    int sampling;     /* 0 Standard, 1 High, 2 Full. Saved even at 10 MHz. */
    int decode_width; /* G3, applied when opening Analog */
    int hires_saver;  /* RK_HIRES_*: less decoder work from 1280 pixels up, applied when opening Analog */
    int margin_us;  /* PhaseLock scanout target, 400..1200 us (default 800) */
    int lock_ppm;   /* experimental: PhaseLock's largest panel clock trim, 100..300 ppm (default 250) */
} rk_conf_t;

enum { RK_LAT_DOUBLE = 0, RK_LAT_GENLOCK = 1, RK_LAT_BEAM = 2, RK_LAT_JIT = 3,
       RK_LAT_PHASELOCK = 4 };

/* Only G3 has a qualified JIT scan clock; N3 uses standard whole-field presentation.
 * Legacy low_latency values (including Double Buffer) migrate to JIT on G3. */
static inline int rk_latency_normalize(int mode)
{
    (void)mode;
#ifdef RK_N3
    return RK_LAT_DOUBLE;
#else
    return mode == RK_LAT_PHASELOCK ? mode : RK_LAT_JIT;
#endif
}

static inline int rk_latency_next(int mode, int dir)
{
    if (mode < RK_LAT_JIT || mode > RK_LAT_PHASELOCK || !dir)
        return rk_latency_normalize(mode);
    return rk_latency_normalize(mode == RK_LAT_JIT ? RK_LAT_PHASELOCK : RK_LAT_JIT);
}

/* The decoder and both display workers share one width per session. */
static inline int rk_sampling_normalize(int mode)
{
    return mode == 1 || mode == 2 ? mode : 0;
}

static inline int rk_sampling_width(int mode, int width, int dir)
{
    static const int widths[] = {640, 704, 720, 768, 800, 960, 1024, 1152, 1280, 1440, 1600};
    const int n = mode == 2 ? 11 : mode == 1 ? 7 : 6;
    for (int i = n; i < (int)(sizeof widths / sizeof widths[0]); i++)
        if (widths[i] == width) width = mode ? widths[n-1] : 800;  /* Detail requires explicit selection. */
    for (int i = 0; i < n; ++i)
        if (widths[i] == width)
            return widths[(i + n + (dir < 0 ? -1 : dir > 0)) % n];
    return widths[0];
}

static inline int rk_session_width(const rk_conf_t *c)
{
    /* At Standard, 960 is the Detail preset. High's or Full's 960 does not become that at 10 MHz. */
    if (!c->rf_bw && c->sampling && c->decode_width == 960) return 800;
    return rk_sampling_width(c->rf_bw ? c->sampling : 0, c->decode_width, 0);
}

/* Experimental: cheaper settings for the widths from 1280 pixels up. The chosen width stays saved. */
enum { RK_HIRES_OFF = 0, RK_HIRES_CAP = 1, RK_HIRES_COLOUR = 2, RK_HIRES_BOTH = 3 };   /* bits */

static inline int rk_hires_normalize(int mode)
{
    return mode >= RK_HIRES_OFF && mode <= RK_HIRES_BOTH ? mode : RK_HIRES_OFF;
}

/* The width a session decodes at. */
static inline int rk_hires_width(int width, int mode)
{
    return (mode & RK_HIRES_CAP) && width > 1280 ? 1280 : width;
}

static inline int rk_hires_quarter(int width, int mode)
{
    return (mode & RK_HIRES_COLOUR) && width >= 1280;
}

/* 1: a and b run the viewer and its receiver the same way. These settings only apply at their start. */
static inline int rk_session_same(const rk_conf_t *a, const rk_conf_t *b)
{
    int wa = rk_hires_width(rk_session_width(a), a->hires_saver);
    int wb = rk_hires_width(rk_session_width(b), b->hires_saver);
    return wa == wb && rk_hires_quarter(wa, a->hires_saver) == rk_hires_quarter(wb, b->hires_saver) &&
           (a->rf_bw ? a->sampling : 0) == (b->rf_bw ? b->sampling : 0) &&
           !a->smooth_scaling == !b->smooth_scaling && !a->deinterlace == !b->deinterlace;
}

static inline int rk_usb_kib_normalize(int kib)
{
    return kib == 4 || kib == 8 ? kib : 16;
}

static inline int rk_usb_kib_next(int kib, int dir)
{
    if (dir < 0) return kib == 4 ? 8 : kib == 8 ? 16 : 4;
    return kib == 16 ? 8 : kib == 8 ? 4 : 16;
}

#define RK_MARGIN_DEFAULT_US 800

static inline int rk_margin_normalize(int us)
{
    return us >= 400 && us <= 1200 && us % 200 == 0 ? us : RK_MARGIN_DEFAULT_US;
}

static inline int rk_margin_next(int us, int dir)
{
    us = rk_margin_normalize(us) + (dir < 0 ? -200 : 200);
    return us < 400 ? 1200 : us > 1200 ? 400 : us;
}

#define RK_LOCK_PPM_DEFAULT 250
#define RK_LOCK_PPM_MIN  100
#define RK_LOCK_PPM_MAX  300
#define RK_LOCK_PPM_STEP 25

/* On the 25 ppm grid; anything out of range is the minimum. */
static inline int rk_lock_ppm_normalize(int ppm)
{
    if (ppm < RK_LOCK_PPM_MIN || ppm > RK_LOCK_PPM_MAX) return RK_LOCK_PPM_MIN;
    return ppm - (ppm - RK_LOCK_PPM_MIN) % RK_LOCK_PPM_STEP;
}

static inline int rk_lock_ppm_next(int ppm, int dir)
{
    ppm = rk_lock_ppm_normalize(ppm) + (dir < 0 ? -RK_LOCK_PPM_STEP : RK_LOCK_PPM_STEP);
    return ppm < RK_LOCK_PPM_MIN ? RK_LOCK_PPM_MAX : ppm > RK_LOCK_PPM_MAX ? RK_LOCK_PPM_MIN : ppm;
}

#ifdef RK_N3
#define RK_WIDTH_DEFAULT 640
#else
#define RK_WIDTH_DEFAULT 960    /* with Standard sampling: the Detail preset */
#endif

/* Raise this when the defaults of sync trim, USB blocks, scanout margin, sampling or resolution
 * change. A file saved under an older number gets the new defaults for those five after the update;
 * every other setting is kept, and so is what the user picks afterwards.
 * 1: v0.1.12, 250 ppm, 16 KiB, 0.8 ms, Standard sampling, 960 px Detail. */
#define RK_CONF_DEFAULTS 1

static inline const char *rk_rf_bw_name(int rf_bw)
{
    return rf_bw == 0 ? "10" : "20";
}

static inline const char *rk_picture_name(int picture)
{
    return picture == 1 ? "sharp" : picture == 2 ? "rescue" : "auto";
}

static inline const char *rk_osd_mode_name(int mode)
{
    return mode == 0 ? "off" : mode == 1 ? "auto" : mode == 3 ? "rapid" : "classic";
}

typedef struct {
    int band, ch, freq, dbm, hit, rms_x100;   /* hit: 0 noise, 1 carrier, 2 video (line sync found) */
} rk_scan_ent_t;

typedef struct {
    int n, hits;
    rk_scan_ent_t e[RK_SCAN_MAX];
} rk_scan_list_t;

static inline void rk_data_dir_path(char *out, size_t n, const char *name)
{
    const char *dir = getenv("TG_DATA_DIR");
    if (!dir || !*dir) dir = RK_DEFAULT_DATA_DIR;
    snprintf(out, n, "%s/%s", dir, name);
}

static inline void rk_run_dir_path(char *out, size_t n, const char *name)
{
    const char *dir = getenv("TG_RUN_DIR");
    if (!dir || !*dir) dir = RK_DEFAULT_RUN_DIR;
    snprintf(out, n, "%s/%s", dir, name);
}

static inline long rk_read_text(const char *path, char *buf, size_t cap)
{
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t r = read(fd, buf, cap - 1);
    close(fd);
    if (r < 0) return -1;
    buf[r] = 0;
    return (long)r;
}

#ifndef _WIN32
static inline int rk_queue_receiver_command(const char *dir, const char *line, const char **step)
{
    char lock_path[320], cmd_path[320], tmp[320];
    if (snprintf(lock_path, sizeof lock_path, "%s/command.lock", dir) >= (int)sizeof lock_path ||
        snprintf(cmd_path, sizeof cmd_path, "%s/analog.cmd", dir) >= (int)sizeof cmd_path ||
        snprintf(tmp, sizeof tmp, "%s/.command-XXXXXX", dir) >= (int)sizeof tmp) {
        *step = "command path";
        return -ENAMETOOLONG;
    }
    *step = "open lock";
    int lock = open(lock_path, O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (lock < 0) return -errno;

    *step = "queue busy";
    int error = EBUSY;
    /* rk_analogd polls this file every 100 ms; under cold-boot load a 500 ms window is too
     * short (the tune request fails with EBUSY before the daemon has read it). Wait longer. */
    for (int attempt = 0; attempt < 300; ++attempt) {
        if (flock(lock, LOCK_EX | LOCK_NB) < 0) {
            if (errno != EWOULDBLOCK && errno != EINTR) {
                *step = "lock command";
                error = errno;
                break;
            }
        } else {
            struct stat pending;
            if (lstat(cmd_path, &pending) < 0) {
                if (errno == ENOENT) {
                    error = 0;
                    break;
                }
                *step = "check queue";
                error = errno;
                break;
            }
            flock(lock, LOCK_UN);
        }
        nanosleep(&(const struct timespec){ .tv_nsec = 20000000 }, NULL);
    }
    if (error) {
        close(lock);
        return -error;
    }

    // Writers serialize the empty-slot check and rename. The daemon only removes the slot.
    *step = "create command";
    int fd = mkstemp(tmp);
    if (fd < 0) {
        error = errno;
    } else {
        *step = "write command";
        size_t left = strlen(line);
        while (left) {
            ssize_t n = write(fd, line, left);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) { error = n < 0 ? errno : EIO; break; }
            line += n;
            left -= (size_t)n;
        }
        if (close(fd) < 0 && !error) error = errno;
        if (!error) {
            *step = "publish command";
            if (rename(tmp, cmd_path) < 0) error = errno;
        }
        if (error) unlink(tmp);
    }
    close(lock);
    return -error;
}

static inline void rk_command_error(char *out, size_t len, const char *action, const char *step, int code)
{
    snprintf(out, len, "%s failed (%s, errno %d): %s", action, step, -code, strerror(-code));
}
#endif

static inline int rk_write_atomic(const char *path, const void *buf, size_t len)
{
    char tmp[320];
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0;
    int ok = 1;
    while (off < len) {
        ssize_t w = write(fd, p + off, len - off);
        if (w <= 0) {
            if (w < 0 && errno == EINTR) continue;
            ok = 0;
            break;
        }
        off += (size_t)w;
    }
    if (close(fd) != 0) ok = 0;
    if (!ok || rename(tmp, path) != 0) {
        unlink(tmp);
        return -1;
    }
    return 0;
}

static inline const char *rk_kv_find(const char *text, const char *key)
{
    size_t n = strlen(key);
    for (const char *p = text; p && *p; ) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        if (len > n && !memcmp(p, key, n) && p[n] == '=') return p + n + 1;
        p = eol ? eol + 1 : NULL;
    }
    return NULL;
}

static inline int rk_kv_int(const char *text, const char *key, int dflt)
{
    const char *v = rk_kv_find(text, key);
    return v ? atoi(v) : dflt;
}

static inline int rk_band_index(char ch)
{
    for (int i = 0; i < RK_NUM_BANDS; i++)
        if (RK_BAND_LETTERS[i] == ch) return i;
    return -1;
}

static inline void rk_conf_parse(rk_conf_t *c, const char *text)
{
    c->band = 0;      /* A */
    c->channel = 0;   /* A1 = 5865: the start channel until the user saves one */
    c->freq = 5865;
    c->locked = 0;
    c->rf_assist = 1;
    c->std = 0;
    c->scan_all = 0;
    c->aspect = 0;
    c->topbar = 1;
    c->picture = 0;
    c->rf_bw = 1;
    c->low_latency = rk_latency_normalize(RK_LAT_PHASELOCK);   /* G3: Low Latency by default */
    c->lock_ppm = RK_LOCK_PPM_DEFAULT;
    c->usb_kib = 16;
    c->smooth_scaling = 0;
    c->deinterlace = 0;
    c->sampling = 0;
    c->decode_width = RK_WIDTH_DEFAULT;
    c->hires_saver = RK_HIRES_OFF;
    c->margin_us = RK_MARGIN_DEFAULT_US;
    if (!text) return;
    const char *tuned = rk_kv_int(text, "defaults", 0) >= RK_CONF_DEFAULTS ? text : "";

    const char *b = rk_kv_find(text, "band");
    if (b) {
        int bi = rk_band_index(*b);
        if (bi >= 0) c->band = bi;
    }
    int ch = rk_kv_int(text, "channel", 0);
    if (ch >= 0 && ch < 8) c->channel = ch;
    int freq = rk_kv_int(text, "freq_mhz", 0);
    if (freq >= 4900 && freq <= 6100) c->freq = freq;
    else c->freq = RK_BAND_FREQ[c->band][c->channel];
    c->locked = rk_kv_int(text, "locked", 0) ? 1 : 0;

    c->rf_assist = 1;   /* a saved rf_assist=0 (old "RF mode: Stock") no longer applies */
    const char *st = rk_kv_find(text, "std");
    if (st && !strncmp(st, "pal", 3)) c->std = 2;
    else if (st && !strncmp(st, "ntsc", 4)) c->std = 1;
    c->scan_all = rk_kv_int(text, "scan_all", 0) ? 1 : 0;
    const char *aspect = rk_kv_find(text, "aspect");
    if (aspect && strcspn(aspect, "\r\n") == 3 && !strncmp(aspect, "4:3", 3)) c->aspect = 1;
    if (aspect && strcspn(aspect, "\r\n") == 4 && !strncmp(aspect, "16:9", 4)) c->aspect = 2;
    const char *om = rk_kv_find(text, "osd_mode");
    if (om && !strncmp(om, "off", 3)) c->topbar = 0;
    else if (om && !strncmp(om, "auto", 4)) c->topbar = 1;
    else if (om && !strncmp(om, "classic", 7)) c->topbar = 2;
    else if (om && !strncmp(om, "rapid", 5)) c->topbar = 3;
    else {
        const char *tb = rk_kv_find(text, "topbar");
        if (tb && !strncmp(tb, "off", 3)) c->topbar = 0;
        else if (tb && !strncmp(tb, "auto", 4)) c->topbar = 1;
        else if (tb && !strncmp(tb, "on", 2)) c->topbar = 2;
        else if (tb && !strncmp(tb, "rapid", 5)) c->topbar = 3;
    }
    const char *pq = rk_kv_find(text, "picture");
    if (pq && !strncmp(pq, "sharp", 5)) c->picture = 1;
    else if (pq && !strncmp(pq, "rescue", 6)) c->picture = 2;
    const char *rbw = rk_kv_find(text, "rf_bw");
    /* Legacy Auto settings use the manual 20 MHz default. */
    if (rbw && !strncmp(rbw, "10", 2)) c->rf_bw = 0;
    int ll = rk_kv_int(text, "low_latency", RK_LAT_PHASELOCK);
    c->low_latency = rk_latency_normalize(ll);
    c->lock_ppm = rk_lock_ppm_normalize(rk_kv_int(tuned, "phaselock_ppm", RK_LOCK_PPM_DEFAULT));
    c->usb_kib = rk_usb_kib_normalize(rk_kv_int(tuned, "usb_kib", 16));
#ifndef RK_N3
    c->smooth_scaling = rk_kv_int(text, "smooth_scaling", 0) == 1;
    c->deinterlace = rk_kv_int(text, "deinterlace", 0) == 1;
    c->sampling = rk_sampling_normalize(rk_kv_int(tuned, "sampling", 0));
    c->decode_width = rk_sampling_width(c->sampling, rk_kv_int(tuned, "decode_width", RK_WIDTH_DEFAULT), 0);
    c->hires_saver = rk_hires_normalize(rk_kv_int(text, "hires_saver", 0));
#endif
    c->margin_us = rk_margin_normalize(rk_kv_int(tuned, "scanout_us", RK_MARGIN_DEFAULT_US));
}

static inline int rk_conf_load(rk_conf_t *c)
{
    char path[280], text[4096];
    rk_data_dir_path(path, sizeof path, "analog.conf");
    long n = rk_read_text(path, text, sizeof text);
    rk_conf_parse(c, n >= 0 ? text : "");
    return n >= 0 ? 0 : -1;
}

static inline int rk_conf_save(const rk_conf_t *c)
{
    char path[280], lpath[296], buf[512];
    rk_data_dir_path(path, sizeof path, "analog.conf");
    snprintf(lpath, sizeof lpath, "%s.lock", path);
#ifndef _WIN32
    int lfd = open(lpath, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (lfd >= 0) (void)flock(lfd, LOCK_EX);
#endif

    int b = (c->band >= 0 && c->band < RK_NUM_BANDS) ? c->band : 4;
    int ch = (c->channel >= 0 && c->channel < 8) ? c->channel : 4;
    int freq = (c->freq >= 4900 && c->freq <= 6100) ? c->freq : RK_BAND_FREQ[b][ch];
    const char *std_str = c->std == 2 ? "pal" : (c->std == 1 ? "ntsc" : "auto");
    int len = snprintf(buf, sizeof buf,
        "mode=1\nband=%c\nchannel=%d\nfreq_mhz=%d\nlocked=%d\nrf_assist=%d\nstd=%s\nscan_all=%d\ntopbar=%s\nosd_mode=%s\naspect=%s\n"
        "picture=%s\nrf_bw=%s\nlow_latency=%d\nphaselock_ppm=%d\nusb_kib=%d\nscanout_us=%d\ndecode_width=%d\nsampling=%d\ndeinterlace=%d\nhires_saver=%d\nsmooth_scaling=%d\ndefaults=%d\n",
        RK_BAND_LETTERS[b], ch, freq, c->locked ? 1 : 0,
        c->rf_assist ? 1 : 0, std_str, c->scan_all ? 1 : 0,
        c->topbar == 0 ? "off" : c->topbar == 1 ? "auto" : c->topbar == 3 ? "rapid" : "on",
        rk_osd_mode_name(c->topbar),
        c->aspect == 1 ? "4:3" : c->aspect == 2 ? "16:9" : "auto", rk_picture_name(c->picture),
        rk_rf_bw_name(c->rf_bw),
        rk_latency_normalize(c->low_latency), rk_lock_ppm_normalize(c->lock_ppm),
        rk_usb_kib_normalize(c->usb_kib), rk_margin_normalize(c->margin_us),
        rk_sampling_width(c->sampling, c->decode_width, 0), rk_sampling_normalize(c->sampling), !!c->deinterlace,
        rk_hires_normalize(c->hires_saver), !!c->smooth_scaling, RK_CONF_DEFAULTS);
    int rc = (len > 0 && (size_t)len < sizeof buf) ? rk_write_atomic(path, buf, (size_t)len) : -1;
#ifndef _WIN32
    if (lfd >= 0) close(lfd);
#endif
    return rc;
}

/* Only a locked, consistent receiver report may replace the startup channel. */
static inline int rk_remember_channel(rk_conf_t *c, int band, int ch, int freq, int locked)
{
    if (!locked || band < 0 || band >= RK_NUM_BANDS || ch < 0 || ch >= 8 ||
        freq < 5470 || freq > 5969 || RK_BAND_FREQ[band][ch] != freq) return 0;
    if (c->locked && c->freq == freq && c->band == band && c->channel == ch) return 0;
    rk_conf_t next = *c;
    next.band = band;
    next.channel = ch;
    next.freq = freq;
    next.locked = 1;
    if (rk_conf_save(&next) < 0) return -1;
    *c = next;
    return 1;
}

static inline int rk_fixed2_parse(const char *p)
{
    int v = 0;
    while (*p >= '0' && *p <= '9') {
        if (v < 1000000) v = v * 10 + (*p - '0');
        p++;
    }
    if (*p != '.') return v * 100;
    p++;
    int f = 0, n = 0;
    while (n < 2 && *p >= '0' && *p <= '9') { f = f * 10 + (*p - '0'); p++; n++; }
    while (n++ < 2) f *= 10;
    return v * 100 + f;
}

static inline void rk_scan_insert(rk_scan_list_t *out, const rk_scan_ent_t *e)
{
    for (int i = 0; i < out->n; i++) {
        if (out->e[i].band == e->band && out->e[i].ch == e->ch) {
            out->hits -= out->e[i].hit != 0;
            out->e[i] = *e;
            out->hits += e->hit != 0;
            return;
        }
    }
    if (out->n >= RK_SCAN_MAX) return;
    int at = out->n;
    while (at > 0 && (out->e[at - 1].hit != e->hit ? e->hit > out->e[at - 1].hit
                                                    : out->e[at - 1].rms_x100 < e->rms_x100))
        at--;   /* video first, then carriers, then the rest; strongest first within each */
    memmove(&out->e[at + 1], &out->e[at], (size_t)(out->n - at) * sizeof *e);
    out->e[at] = *e;
    out->n++;
    out->hits += e->hit != 0;
}

static inline int rk_scan_parse(rk_scan_list_t *out, const char *text)
{
    memset(out, 0, sizeof *out);
    if (!text || !*text) return 0;
    char *buf = strdup(text);
    if (!buf) return -1;
    char *save = NULL;
    for (char *line = strtok_r(buf, "\n", &save); line; line = strtok_r(NULL, "\n", &save)) {
        char *tok[10], *ls = NULL;
        int nt = 0;
        for (char *t = strtok_r(line, " \t\r", &ls); t && nt < 10; t = strtok_r(NULL, " \t\r", &ls))
            tok[nt++] = t;
        if (nt < 7 || tok[0][0] == '#' || tok[0][1] != 0) continue;
        rk_scan_ent_t e;
        e.band = rk_band_index(tok[0][0]);
        e.ch = atoi(tok[1]) - 1;
        e.freq = atoi(tok[2]);
        if (e.band < 0 || e.ch < 0 || e.ch > 7 || e.freq < 4900 || e.freq > 6100) continue;
        e.rms_x100 = rk_fixed2_parse(tok[4]);
        e.dbm = atoi(tok[nt - 2]);
        if (e.dbm < -120) e.dbm = -120;
        if (e.dbm > 0) e.dbm = 0;
        e.hit = atoi(tok[nt - 1]);
        if (e.hit < 0) e.hit = 0;
        if (e.hit > 2) e.hit = 2;
        rk_scan_insert(out, &e);
    }
    free(buf);
    return out->n;
}

#endif
