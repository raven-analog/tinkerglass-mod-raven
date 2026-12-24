/*
 * raven_menu.h — the RAVEN menu's logic, shared by analog_view (5D quick menu over VIDEO0,
 * view_menu.h) and analog_channels (the menu entries, drawn in a popup): the model (analog.conf,
 * analog.status, the scan files), the screens (menu, channel grid, scan, receiver page,
 * diagnostics, about) and what each key does. No drawing target and no input devices here.
 *
 * The host can hook in before including it:
 *   VM_LEASE_KEYS(keys)  which buttons the host claims (the view's GUI lease; default none)
 *   VM_BEFORE_SCAN(vm)   make sure a receiver runs before a scan, < 0 = it did not start
 *   VM_AFTER_TUNE(vm)    after a channel is picked: e.g. start the receiver
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RAVEN_MENU_H
#define RAVEN_MENU_H

#include <pthread.h>
#include <sys/stat.h>
#include <time.h>

#include "ui/raven_ui.h"

#ifndef VM_LEASE_KEYS
#define VM_LEASE_KEYS(keys) ((void)0)
#endif
#ifndef VM_BEFORE_SCAN
#define VM_BEFORE_SCAN(vm) 0
#endif
#ifndef VM_AFTER_TUNE
#define VM_AFTER_TUNE(vm) ((void)0)
#endif

#ifdef RK_N3
#define VM_IDLE_CLOSE_MS   45000
#define VM_SCAN_TIMEOUT_MS 90000
#else
#define VM_IDLE_CLOSE_MS   15000
#define VM_SCAN_TIMEOUT_MS 40000
#endif
#define VM_REFRESH_MS      250
#define VM_KEYS_CLOSED     "28"                       /* OK */
#define VM_KEYS_OPEN       "28,158,108,103,105,106"   /* OK BACK and the 5D directions */

enum vm_key { VM_NONE, VM_UP, VM_DOWN, VM_LEFT, VM_RIGHT, VM_OK, VM_BACK };

struct raven_ovl;

struct view_menu {
    int ready;              /* canvas + keys; 0: the view runs without a menu, as before */
    int key_fd[2];
    tg_ui *ui;              /* off-screen canvas (menu thread only) */
    struct raven_ovl *ovl[2];
    pthread_t th;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    unsigned req, done;     /* redraw requests (under mu) */
    raven_model snap;       /* what to draw (under mu) */
    struct vm_scene {
        int bar, osd_mode, menu, novideo, sel, band, ch, freq, level, dbm, locked, std;
        int fps_feed, fps_out, signal_pct, fusion_bar[4], screen, cur, scan_seq;
    } want, snap_scene;
    int screen;             /* VM_SCR_*: what the open menu shows */
    int scan_sel;           /* scan result row */
    int grid_b, grid_c;     /* channel grid cursor */
    int rx_sel;             /* receiver page row */
    int exp_sel;            /* experimental page row */
    raven_diag diag, snap_diag;
    uint64_t last_diag_ms;
    int scanning;           /* a search is running in the receiver */
    int scan_seq;           /* bumps on every new scan state, for the redraw check */
    uint64_t scan_t0, last_scan_poll;
    struct stat scan_before;
    int visible;            /* something to show (under mu) */
    uint64_t last_req_ms;
    int osd_seen;           /* the daemon's OSD state feeds the model (else analog.status) */
    uint64_t nolock_since;
    int open, sel;
    raven_model m;
    rk_conf_t conf;
    int dirty;
    uint64_t last_key_ms, last_refresh_ms;
    uint64_t save_retry_ms;
    int confirm_exit;
    int requested_band, requested_ch, requested_freq;
    int want_exit;
    int can_restart;        /* the viewer: it can start itself again with the new settings */
    int want_restart;
    rk_conf_t running;      /* what the viewer started with (can_restart) */
    int want_close;         /* a tune from the grid or scan result: close after this key */
    uint64_t show_until;             /* Auto mode: minimum visibility hold timer */
    int auto_poor;                   /* Auto mode: hysteresis latch for poor signal quality */
    int fusion_smooth_init;          /* Rapid mode: IIR smoothing state initialized */
    int fusion_w_q8[4];              /* Rapid mode: Q8 smoothed QuadFusion weights */
    uint64_t last_status_ms;
    char busy_path[256];
};

enum { VM_SCR_MENU, VM_SCR_SCAN, VM_SCR_GRID, VM_SCR_LEAVE, VM_SCR_RX, VM_SCR_DIAG, VM_SCR_ABOUT, VM_SCR_EXP, VM_SCR_RESTART };
#define VM_SCAN_POLL_MS    200
#define VM_AUTO_SHOW_MS    4000    /* Auto mode: minimum visibility duration (ms) */
#define VM_AUTO_POOR_ENTER 45      /* Auto mode: show when signal_pct <= this */
#define VM_AUTO_POOR_EXIT  58      /* Auto mode: hide (after hold) when signal_pct >= this */
#define VM_SIGNAL_MS       500     /* Classic/Auto signal-only changes redraw at most this often */
#define VM_RAPID_MS        250     /* Rapid OSD overlay rebuilds at most 4 Hz (telemetry stays 10 Hz) */

static uint64_t vm_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u;
}

static void vm_log(const char *what)
{
    fprintf(stderr, "menu: %s\n", what);
}


/* --- the model: analog.conf, analog.status, scan-results.txt ----------------------------- */

/* scan-results.txt, or scan-progress.txt while scanning (rows so far under "# progress=d/t").
 * Returns the "# error=" code of a result (0 none), sets *done / *total from a progress file. */
static int vm_load_scan_file(struct view_menu *vm, const char *name, int *done, int *total)
{
    char path[256], buf[8192];
    rk_scan_list_t sc;
    snprintf(path, sizeof path, "%s/%s", RK_ANALOG_IPC, name);
    long n = rk_read_text(path, buf, sizeof buf);
    if (n < 0) buf[0] = 0;
    int err = !strncmp(buf, "# error=", 8) ? atoi(buf + 8) : 0;
    if (done && total) {
        *done = *total = 0;
        vm->m.scan_check = vm->m.scan_check_n = 0;
        if (!strncmp(buf, "# progress=", 11)) {
            sscanf(buf + 11, "%d/%d", done, total);
            const char *c = strstr(buf, " check=");
            if (c && c < strchr(buf, '\n')) sscanf(c + 7, "%d/%d", &vm->m.scan_check, &vm->m.scan_check_n);
        }
    }
    rk_scan_parse(&sc, buf);
    vm->m.nscan = 0;
    for (int i = 0; i < sc.n && vm->m.nscan < RAVEN_SCAN_MAX; i++) {
        raven_scan_ent *e = &vm->m.scan[vm->m.nscan++];
        e->band = sc.e[i].band;
        e->ch = sc.e[i].ch;
        e->freq = sc.e[i].freq;
        e->dbm = sc.e[i].dbm;
        e->video = sc.e[i].hit >= 2;   /* line sync found; 1 = a carrier only */
    }
    return err;
}

static void vm_load_scan(struct view_menu *vm)
{
    (void)vm_load_scan_file(vm, "scan-results.txt", NULL, NULL);
}

static __attribute__((unused)) void vm_lock_changed(struct view_menu *vm, uint64_t now)
{
    vm->show_until = now + VM_AUTO_SHOW_MS;
    if (!vm->m.locked) {
        vm->nolock_since = now;
        vm->auto_poor = 0;
    }
}

static __attribute__((unused)) void vm_auto_update(struct view_menu *vm, uint64_t now)
{
    if (!vm->m.locked) {
        vm->auto_poor = 0;
        return;
    }
    if (vm->m.signal_pct <= VM_AUTO_POOR_ENTER) {
        vm->auto_poor = 1;
    } else if (vm->auto_poor && vm->m.signal_pct >= VM_AUTO_POOR_EXIT) {
        vm->auto_poor = 0;
        vm->show_until = now + VM_AUTO_SHOW_MS;
    }
}

static int vm_osd_step(int cur, int dir)
{
    static const int order[4] = {
        RAVEN_TOPBAR_CLASSIC, RAVEN_TOPBAR_RAPID, RAVEN_TOPBAR_AUTO, RAVEN_TOPBAR_OFF
    };
    int idx = 0;
    for (int i = 0; i < 4; i++) {
        if (order[i] == cur) { idx = i; break; }
    }
    return order[(idx + dir + 4) % 4];
}

static int vm_dbm_to_pct(int dbm, int locked)
{
    if (!locked) return 0;
    int pct = (dbm + 95) * 100 / 50;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    return pct;
}

static void vm_load_status(struct view_menu *vm)
{
    char path[256], buf[2048];
    snprintf(path, sizeof path, "%s/analog.status", RK_ANALOG_IPC);
    if (rk_read_text(path, buf, sizeof buf) <= 0) return;
    int dbm = rk_kv_int(buf, "signal_db", -115), locked = rk_kv_int(buf, "link", 0);
    int std = rk_kv_int(buf, "standard", 0);
    vm->m.dbm = dbm;
    vm->m.locked = locked;
    vm->m.signal_pct = vm_dbm_to_pct(dbm, locked);
    vm->m.std = std == 2 ? RAVEN_STD_PAL : std == 1 ? RAVEN_STD_NTSC : RAVEN_STD_NONE;
    vm_auto_update(vm, vm_ms());
}

static void vm_sync_conf(struct view_menu *vm)
{
    (void)rk_conf_load(&vm->conf);
    vm->m.band = vm->conf.band;
    vm->m.ch = vm->conf.channel;
    vm->m.freq = vm->conf.freq;
    vm->m.scan_all = vm->conf.scan_all;
    vm->m.std_setting = vm->conf.std;
    vm->m.aspect = vm->conf.aspect;
    vm->m.topbar = vm->conf.topbar;
    vm->m.picture = vm->conf.picture;
    vm->m.rf_bw = vm->conf.rf_bw;
    vm->m.display_mode = vm->conf.low_latency;
    vm->m.lock_ppm = vm->conf.lock_ppm;
    vm->m.usb_kib = vm->conf.usb_kib;
    vm->m.margin_us = vm->conf.margin_us;
    vm->m.smooth_scaling = vm->conf.smooth_scaling;
    vm->m.deinterlace = vm->conf.deinterlace;
    vm->m.sampling = vm->conf.rf_bw ? vm->conf.sampling : 0;
    vm->m.decode_width = rk_session_width(&vm->conf);
    vm->m.hires_saver = vm->conf.hires_saver;
}

/* --- actions ---------------------------------------------------------------------------- */

static int vm_tunable(int freq) { return freq >= 5470 && freq <= 5969; }

static void vm_tune(struct view_menu *vm, int band, int ch)
{
    int freq = RK_BAND_FREQ[band][ch];
    vm->m.band = band;
    vm->m.ch = ch;
    vm->m.freq = freq;
    vm->dirty = 1;
    vm->show_until = vm_ms() + VM_AUTO_SHOW_MS;
    if (!vm_tunable(freq)) return;   /* shown, not tuned: the next step lands on one that is */
    char cmd[96];
    snprintf(cmd, sizeof cmd, "set-mode analog band %c ch %d freq %d\n", RK_BAND_LETTERS[band], ch + 1, freq);
    const char *step;
    if (rk_queue_receiver_command(RK_ANALOG_IPC, cmd, &step) < 0) {
        vm_log("tune command failed");
        return;
    }
    /* Keep the last confirmed channel in conf while browsing empty channels. */
    vm->requested_band = band;
    vm->requested_ch = ch;
    vm->requested_freq = freq;
    VM_AFTER_TUNE(vm);
}

static void vm_step_channel(struct view_menu *vm, int dir)
{
    int ch = vm->m.ch;
    for (int i = 0; i < 8; i++) {
        ch = (ch + dir + 8) % 8;
        if (vm_tunable(RK_BAND_FREQ[vm->m.band][ch])) break;
    }
    vm_tune(vm, vm->m.band, ch);
}

static void vm_step_band(struct view_menu *vm, int dir)
{
    int b = vm->m.band;
    for (int i = 0; i < RK_NUM_BANDS; i++) {
        b = (b + dir + RK_NUM_BANDS) % RK_NUM_BANDS;
        if (vm_tunable(RK_BAND_FREQ[b][vm->m.ch])) break;
        int any = 0;
        for (int c = 0; c < 8; c++) any |= vm_tunable(RK_BAND_FREQ[b][c]);
        if (any) break;
    }
    int ch = vm->m.ch;
    for (int i = 0; i < 8 && !vm_tunable(RK_BAND_FREQ[b][ch]); i++) ch = (ch + 1) % 8;
    vm_tune(vm, b, ch);
}

/* Video first, then the strongest. A transmitter shows on every channel within a few MHz of it
 * (A4 5805, R5 5806, B5 5809 for a quad on R5), so among those keep the channel already tuned,
 * else take R or F (the race bands), else the strongest. */
static int vm_best(const raven_model *m)
{
    int b = -1;
    for (int i = 0; i < m->nscan; i++) {
        if (!vm_tunable(m->scan[i].freq)) continue;
        if (b < 0 || (m->scan[i].video && !m->scan[b].video) ||
            (m->scan[i].video == m->scan[b].video && m->scan[i].dbm > m->scan[b].dbm))
            b = i;
    }
    if (b < 0 || !m->scan[b].video) return b;
    int pick = b, rank = 0;
    for (int i = 0; i < m->nscan; i++) {
        const raven_scan_ent *e = &m->scan[i];
        int df = e->freq - m->scan[b].freq;
        if (!e->video || df > 3 || df < -3 || !vm_tunable(e->freq)) continue;
        char l = m->band_letters[e->band];
        int r = (e->band == m->band && e->ch == m->ch) ? 3 : l == 'R' ? 2 : l == 'F' ? 1 : 0;
        if (r > rank) { rank = r; pick = i; }
    }
    return pick;
}

static void vm_set_topbar(struct view_menu *vm, int topbar)
{
    vm->m.topbar = topbar;
    vm->show_until = vm_ms() + VM_AUTO_SHOW_MS;
    vm->dirty = 1;
    vm->conf.topbar = topbar;
    if (rk_conf_save(&vm->conf) < 0) vm_log("cannot save analog.conf");
}

/* --- scan screen and channel grid (U3) ------------------------------------------------- */

static void vm_scan_msg(struct view_menu *vm, const char *msg)
{
    snprintf(vm->m.scan_msg, sizeof vm->m.scan_msg, "%s", msg);
    vm->scan_seq++;
    vm->dirty = 1;
}

static void vm_scan_start(struct view_menu *vm)
{
    char path[256];
    snprintf(path, sizeof path, "%s/scan.cancel", RK_ANALOG_IPC);
    unlink(path);
    snprintf(path, sizeof path, "%s/scan-results.txt", RK_ANALOG_IPC);
    memset(&vm->scan_before, 0, sizeof vm->scan_before);
    stat(path, &vm->scan_before);
    snprintf(path, sizeof path, "%s/scan-progress.txt", RK_ANALOG_IPC);
    unlink(path);
    vm->screen = VM_SCR_SCAN;
    vm->scan_sel = 0;
    vm->m.nscan = 0;
    vm->m.scan_progress = vm->m.scan_total = vm->m.scan_seconds = 0;
    vm->m.scan_msg[0] = 0;
    if (VM_BEFORE_SCAN(vm) < 0) {
        vm_load_scan(vm);
        vm_scan_msg(vm, "The receiver did not start.");
        return;
    }
    const char *step;
    char cmd[40];
    snprintf(cmd, sizeof cmd, "search %s no-tune\n", vm->m.scan_all ? "all" : "common");
    if (rk_queue_receiver_command(RK_ANALOG_IPC, cmd, &step) < 0) {
        vm->scanning = 0;
        vm_load_scan(vm);
        vm_scan_msg(vm, "The receiver did not take the scan command.");
        return;
    }
    vm->scanning = 1;
    vm->m.scan_running = 1;
    vm->scan_t0 = vm->last_scan_poll = vm_ms();
    vm->scan_seq++;
    vm->dirty = 1;
    vm_log("scan started");
}

static void vm_scan_cancel(struct view_menu *vm)
{
    if (!vm->scanning) return;
    int fd = open(RK_ANALOG_IPC "/scan.cancel", O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd >= 0) close(fd);
    vm->scanning = 0;
    vm->m.scan_running = 0;
    vm_load_scan(vm);   /* the last full result stays */
    vm_log("scan cancelled");
}

static int vm_scan_done(const struct view_menu *vm)
{
    struct stat now;
    char path[256];
    snprintf(path, sizeof path, "%s/scan-results.txt", RK_ANALOG_IPC);
    if (stat(path, &now) != 0) return 0;
    return now.st_ino != vm->scan_before.st_ino || now.st_size != vm->scan_before.st_size ||
           now.st_mtim.tv_sec != vm->scan_before.st_mtim.tv_sec ||
           now.st_mtim.tv_nsec != vm->scan_before.st_mtim.tv_nsec;
}

static void vm_scan_poll(struct view_menu *vm, uint64_t now)
{
    if (!vm->scanning || now - vm->last_scan_poll < VM_SCAN_POLL_MS) return;
    vm->last_scan_poll = now;
    static const char *const why[] = {
        "Receiver error", "Receiver not configured", "Cannot set the scan bandwidth",
        "Scan transport failed", "No channel measured", "Cannot go back to the channel"
    };
    if (vm_scan_done(vm)) {
        int err = vm_load_scan_file(vm, "scan-results.txt", NULL, NULL);
        vm->scanning = 0;
        vm->m.scan_running = 0;
        vm->scan_sel = 0;
        vm->last_key_ms = now;   /* the idle close counts from the result, not the scan start */
        if (err) {
            char m[64];
            snprintf(m, sizeof m, "%s (scan %d).", why[err > 0 && err < 6 ? err : 0], err);
            vm_scan_msg(vm, m);
        } else {
            vm->scan_seq++;
            vm->dirty = 1;
        }
        vm_log("scan done");
        return;
    }
    if (now - vm->scan_t0 > VM_SCAN_TIMEOUT_MS) {
        vm_scan_cancel(vm);
        vm->last_key_ms = now;
        vm_scan_msg(vm, "No scan result (timeout).");
        return;
    }
    int done = 0, total = 0;
    raven_model keep = vm->m;
    (void)vm_load_scan_file(vm, "scan-progress.txt", &done, &total);
    if (!total) vm->m = keep;   /* no progress file yet */
    int secs = (int)((now - vm->scan_t0) / 1000);
    if (done != vm->m.scan_progress || total != vm->m.scan_total || secs != vm->m.scan_seconds ||
        vm->m.scan_check != keep.scan_check) {
        vm->m.scan_progress = done;
        vm->m.scan_total = total;
        vm->m.scan_seconds = secs;
        vm->scan_seq++;
        vm->dirty = 1;
    }
}

/* the result list as drawn: strongest first, one row per frequency */
static int vm_scan_row(const raven_model *m, int row)
{
    int r = -1;
    for (int i = 0; i < m->nscan; i++) {
        int dup = 0;
        for (int j = 0; j < i; j++) dup |= m->scan[j].freq == m->scan[i].freq;
        if (!dup && ++r == row) return i;
    }
    return -1;
}

static void vm_scan_key(struct view_menu *vm, enum vm_key k)
{
    if (k == VM_BACK) {
        vm_scan_cancel(vm);
        vm->screen = VM_SCR_MENU;
        vm->dirty = 1;
        return;
    }
    if (vm->scanning) return;
    int rows = 0;
    while (rows < 8 && vm_scan_row(&vm->m, rows) >= 0) rows++;
    if (k == VM_UP && rows) vm->scan_sel = (vm->scan_sel + rows - 1) % rows;
    else if (k == VM_DOWN && rows) vm->scan_sel = (vm->scan_sel + 1) % rows;
    else if (k == VM_LEFT || k == VM_RIGHT) {   /* common <-> all bands, and scan again */
        vm->m.scan_all = !vm->m.scan_all;
        vm->conf.scan_all = vm->m.scan_all;
        if (rk_conf_save(&vm->conf) < 0) vm_log("cannot save analog.conf");
        vm_scan_start(vm);
        return;
    } else if (k == VM_OK) {
        int i = vm_scan_row(&vm->m, vm->scan_sel);
        if (i >= 0 && vm_tunable(vm->m.scan[i].freq)) {
            vm_tune(vm, vm->m.scan[i].band, vm->m.scan[i].ch);
            vm->want_close = 1;
        }
        return;
    }
    vm->dirty = 1;
}

static void vm_grid_key(struct view_menu *vm, enum vm_key k)
{
    switch (k) {
    case VM_BACK: vm->screen = VM_SCR_MENU; break;
    case VM_UP: vm->grid_b = (vm->grid_b + vm->m.nbands - 1) % vm->m.nbands; break;
    case VM_DOWN: vm->grid_b = (vm->grid_b + 1) % vm->m.nbands; break;
    case VM_LEFT: vm->grid_c = (vm->grid_c + 7) % 8; break;
    case VM_RIGHT: vm->grid_c = (vm->grid_c + 1) % 8; break;
    case VM_OK:
        if (!vm_tunable(RK_BAND_FREQ[vm->grid_b][vm->grid_c])) return;
        vm_tune(vm, vm->grid_b, vm->grid_c);
        vm->want_close = 1;
        return;
    default: return;
    }
    vm->dirty = 1;
}

/* --- receiver page, diagnostics, about (U4) --------------------------------------------- */

static void vm_load_diag(struct view_menu *vm)
{
    char path[256], buf[4096];
    raven_diag *d = &vm->diag;
    memset(d, 0, sizeof *d);
    snprintf(path, sizeof path, "%s/analog.status", RK_ANALOG_IPC);
    if (rk_read_text(path, buf, sizeof buf) <= 0) return;
    d->valid = 1;
    d->freq = rk_kv_int(buf, "freq_mhz", 0);
    d->dbm = rk_kv_int(buf, "signal_db", -115);
    d->link = rk_kv_int(buf, "link", 0);
    d->fields = rk_kv_int(buf, "st_fields", 0);
    d->shown = rk_kv_int(buf, "st_video0", 0);
    d->blocks = rk_kv_int(buf, "st_blocks", 0);
    d->gain_db = rk_kv_int(buf, "gain_db", 0);
    const char *fgm = rk_kv_find(buf, "fast_gain");
    if (fgm && !strncmp(fgm, "active", 6)) d->gain_db = rk_kv_int(buf, "fast_gain_db", d->gain_db);
    const char *gm = rk_kv_find(buf, "gain_mode");
    d->gain_auto = gm && !strncmp(gm, "auto", 4);
    d->demod_pct = rk_kv_int(buf, "st_demod_pct", 0);
    d->decode_pct = rk_kv_int(buf, "st_dec_pct", 0);
    d->workers = 0;
    const char *wp = strstr(buf, "\nst_dec_worker_pct=");
    if (wp && rk_kv_int(buf, "st_dec_workers", 0) > 0) {
        wp += sizeof "\nst_dec_worker_pct=" - 1;
        while (d->workers < 4 && *wp >= '0' && *wp <= '9') {
            d->worker_pct[d->workers++] = (int)strtol(wp, (char **)&wp, 10);
            if (*wp != ',') break;
            wp++;
        }
    }
    d->req_err = rk_kv_int(buf, "st_req_err", 0);
    d->input_hz = rk_kv_int(buf, "input_hz", 0);
    d->fallback = rk_kv_int(buf, "sampling_fallback", 0);
    d->lost_samples = rk_kv_int(buf, "st_gap_overrun", 0) + rk_kv_int(buf, "st_gap_other", 0);
    d->drops = rk_kv_int(buf, "st_drops", 0);
    d->shed = rk_kv_int(buf, "st_shed", 0);
    d->uptime_s = rk_kv_int(buf, "uptime_s", 0);
    d->std = rk_kv_int(buf, "standard", 0);
    d->s2_usb = rk_kv_int(buf, "usb", 0);
    const char *dm = rk_kv_find(buf, "demod");
    snprintf(d->demod, sizeof d->demod, "%s", dm && !strncmp(dm, "quad", 4) ? "QuadFusion" : "unavailable");
    vm->scan_seq++;
    vm->dirty = 1;
}

static void vm_rx_send(const char *cmd)
{
    const char *step;
    if (rk_queue_receiver_command(RK_ANALOG_IPC, cmd, &step) < 0) vm_log("receiver setting not sent");
}

static void vm_rx_change(struct view_menu *vm, int dir)
{
    char cmd[64];
    switch (vm->rx_sel) {
#ifndef RK_N3
    case RAVEN_RX_DISPLAY:
        vm->m.display_mode = vm->conf.low_latency = rk_latency_next(vm->conf.low_latency, dir);
        break;
#endif
    case RAVEN_RX_ASPECT:
        vm->m.aspect = vm->conf.aspect = (vm->conf.aspect + 3 + dir) % 3;
        break;
    case RAVEN_RX_PICTURE:
        vm->conf.picture = (vm->conf.picture + 3 + dir) % 3;
        vm->m.picture = vm->conf.picture;
        snprintf(cmd, sizeof cmd, "set-picture %s\n", rk_picture_name(vm->conf.picture));
        vm_rx_send(cmd);
        break;
    case RAVEN_RX_RF_BW:
        vm->conf.rf_bw = !vm->conf.rf_bw;
        vm->m.rf_bw = vm->conf.rf_bw;
        vm->m.sampling = vm->conf.rf_bw ? vm->conf.sampling : 0;
        vm->m.decode_width = rk_session_width(&vm->conf);
        snprintf(cmd, sizeof cmd, "set-bw %s\n", rk_rf_bw_name(vm->conf.rf_bw));
        vm_rx_send(cmd);
        break;
    case RAVEN_RX_STD:
        vm->conf.std = (vm->conf.std + 3 + dir) % 3;
        vm->m.std_setting = vm->conf.std;
        snprintf(cmd, sizeof cmd, "set-std %s\n", vm->conf.std == 2 ? "pal" : vm->conf.std == 1 ? "ntsc" : "auto");
        vm_rx_send(cmd);
        break;
    default: return;
    }
    if (rk_conf_save(&vm->conf) < 0) vm_log("cannot save analog.conf");
    vm->dirty = 1;
}

#ifndef RK_N3
static void vm_exp_key(struct view_menu *vm, enum vm_key k)
{
    char cmd[32];
    switch (k) {
    case VM_BACK:
        vm->screen = VM_SCR_RX;
        if (vm->can_restart && !rk_session_same(&vm->conf, &vm->running)) {
            vm->screen = VM_SCR_RESTART;
            vm->confirm_exit = 0;   /* "Later": a restart takes the picture away */
        }
        vm->dirty = 1;
        return;
    case VM_UP: vm->exp_sel = (vm->exp_sel + RAVEN_EXP_COUNT - 1) % RAVEN_EXP_COUNT; vm->dirty = 1; return;
    case VM_DOWN: vm->exp_sel = (vm->exp_sel + 1) % RAVEN_EXP_COUNT; vm->dirty = 1; return;
    case VM_LEFT: case VM_RIGHT: case VM_OK: break;
    default: return;
    }
    if (vm->m.decode_width == 960 && !vm->m.sampling &&
        (vm->exp_sel == RAVEN_EXP_SMOOTH || vm->exp_sel == RAVEN_EXP_DEINTERLACE)) return;
    if (vm->exp_sel == RAVEN_EXP_LOCK_PPM) {
        vm->m.lock_ppm = vm->conf.lock_ppm = rk_lock_ppm_next(vm->conf.lock_ppm, k == VM_LEFT ? -1 : 1);
    } else if (vm->exp_sel == RAVEN_EXP_SMOOTH) {
        vm->m.smooth_scaling = vm->conf.smooth_scaling = !vm->conf.smooth_scaling;
    } else if (vm->exp_sel == RAVEN_EXP_DEINTERLACE) {
        vm->m.deinterlace = vm->conf.deinterlace = !vm->conf.deinterlace;
    } else if (vm->exp_sel == RAVEN_EXP_SAMPLING) {
        if (!vm->conf.rf_bw) return;
        vm->m.sampling = vm->conf.sampling = (vm->conf.sampling + (k == VM_LEFT ? 2 : 1)) % 3;
        if (!vm->conf.sampling && vm->conf.decode_width == 960) vm->conf.decode_width = 800;   /* not Detail unasked */
        vm->m.decode_width = vm->conf.decode_width = rk_session_width(&vm->conf);
    } else if (vm->exp_sel == RAVEN_EXP_RESOLUTION) {
        vm->m.decode_width = vm->conf.decode_width =
            rk_sampling_width(vm->m.sampling, vm->m.decode_width, k == VM_LEFT ? -1 : 1);
        if (!vm->m.sampling && vm->m.decode_width == 960) vm->conf.sampling = 0;   /* Detail is a Standard preset */
    } else if (vm->exp_sel == RAVEN_EXP_HIRES) {
        if (vm->m.decode_width < 1280) return;
        vm->m.hires_saver = vm->conf.hires_saver = (vm->conf.hires_saver + (k == VM_LEFT ? 3 : 1)) % 4;
    } else if (vm->exp_sel == RAVEN_EXP_MARGIN) {
        vm->m.margin_us = vm->conf.margin_us = rk_margin_next(vm->conf.margin_us, k == VM_LEFT ? -1 : 1);
    } else {
        vm->m.usb_kib = vm->conf.usb_kib = rk_usb_kib_next(vm->conf.usb_kib, k == VM_LEFT ? -1 : 1);
        snprintf(cmd, sizeof cmd, "set-usb-blocks %d\n", vm->conf.usb_kib);
        vm_rx_send(cmd);
    }
    if (rk_conf_save(&vm->conf) < 0) vm_log("cannot save analog.conf");
    vm->dirty = 1;
}
#endif

static void vm_rx_key(struct view_menu *vm, enum vm_key k)
{
#ifndef RK_N3
    if (vm->screen == VM_SCR_EXP) { vm_exp_key(vm, k); return; }
#endif
    if (vm->screen == VM_SCR_DIAG || vm->screen == VM_SCR_ABOUT) {
        if (k == VM_BACK) { vm->screen = VM_SCR_RX; vm->dirty = 1; }
        return;
    }
    switch (k) {
    case VM_BACK: vm->screen = VM_SCR_MENU; break;
    case VM_UP: vm->rx_sel = (vm->rx_sel + RAVEN_RX_COUNT - 1) % RAVEN_RX_COUNT; break;
    case VM_DOWN: vm->rx_sel = (vm->rx_sel + 1) % RAVEN_RX_COUNT; break;
    case VM_LEFT: vm_rx_change(vm, -1); return;
    case VM_RIGHT: vm_rx_change(vm, 1); return;
    case VM_OK:
        if (vm->rx_sel == RAVEN_RX_DIAG) { vm->screen = VM_SCR_DIAG; vm_load_diag(vm); vm->last_diag_ms = vm_ms(); }
        else if (vm->rx_sel == RAVEN_RX_ABOUT) vm->screen = VM_SCR_ABOUT;
#ifndef RK_N3
        else if (vm->rx_sel == RAVEN_RX_EXP) { vm->screen = VM_SCR_EXP; vm->exp_sel = 0; }
#endif
        else { vm_rx_change(vm, 1); return; }
        break;
    default: return;
    }
    vm->dirty = 1;
}

static void vm_close(struct view_menu *vm)
{
    vm_scan_cancel(vm);
    vm->screen = VM_SCR_MENU;
    vm->open = 0;
    vm->show_until = vm_ms() + VM_AUTO_SHOW_MS;
    vm->dirty = 1;
    VM_LEASE_KEYS(VM_KEYS_CLOSED);
}

static void vm_open(struct view_menu *vm)
{
    int band = vm->m.band, ch = vm->m.ch, freq = vm->m.freq;
    vm_sync_conf(vm);
    if (vm->osd_seen) { vm->m.band = band; vm->m.ch = ch; vm->m.freq = freq; }   /* what is tuned now */
    else vm_load_status(vm);
    vm_load_scan(vm);
    vm->open = 1;
    vm->sel = RAVEN_ROW_CHANNEL;
    vm->dirty = 1;
    VM_LEASE_KEYS(VM_KEYS_OPEN);
}

static void vm_move(struct view_menu *vm, int dir)
{
    int s = vm->sel;
    do s = (s + dir + RAVEN_ROW_COUNT) % RAVEN_ROW_COUNT;
    while (vm->m.disabled & (1u << s));
    vm->sel = s;
    vm->dirty = 1;
}

static void vm_key(struct view_menu *vm, enum vm_key k)
{
    if (!vm->open) {
        if (k == VM_OK) vm_open(vm);
        return;
    }
    if (vm->screen == VM_SCR_LEAVE || vm->screen == VM_SCR_RESTART) {
        const int restart = vm->screen == VM_SCR_RESTART;
        if (k == VM_BACK || (k == VM_OK && !vm->confirm_exit)) {
            vm->screen = restart ? VM_SCR_RX : VM_SCR_MENU;
        } else if (k == VM_OK) {
            if (restart) vm->want_restart = 1;
            else vm->want_exit = 1;
            vm_close(vm);
        } else if (k == VM_UP || k == VM_DOWN || k == VM_LEFT || k == VM_RIGHT) {
            vm->confirm_exit = !vm->confirm_exit;
        }
        vm->dirty = 1;
        return;
    }
    if (vm->screen >= VM_SCR_RX) {
        vm_rx_key(vm, k);
        return;
    }
    if (vm->screen == VM_SCR_SCAN || vm->screen == VM_SCR_GRID) {
        if (vm->screen == VM_SCR_SCAN) vm_scan_key(vm, k);
        else vm_grid_key(vm, k);
        if (vm->want_close) {
            vm->want_close = 0;
            vm_close(vm);
        }
        return;
    }
    switch (k) {
    case VM_UP: vm_move(vm, -1); break;
    case VM_DOWN: vm_move(vm, 1); break;
    case VM_BACK: vm_close(vm); break;
    case VM_LEFT:
    case VM_RIGHT: {
        int dir = k == VM_RIGHT ? 1 : -1;
        if (vm->sel == RAVEN_ROW_CHANNEL) vm_step_channel(vm, dir);
        else if (vm->sel == RAVEN_ROW_BAND) vm_step_band(vm, dir);
        else if (vm->sel == RAVEN_ROW_TOPBAR) vm_set_topbar(vm, vm_osd_step(vm->m.topbar, dir));
        break;
    }
    case VM_OK:
        if (vm->sel == RAVEN_ROW_SCAN) {
            vm_scan_start(vm);
        } else if (vm->sel == RAVEN_ROW_TOPBAR) {
            vm_set_topbar(vm, vm_osd_step(vm->m.topbar, 1));
        } else if (vm->sel == RAVEN_ROW_RECEIVER) {
            vm->screen = VM_SCR_RX;
            vm->rx_sel = RAVEN_RX_STD;
            vm->dirty = 1;
        } else if (vm->sel == RAVEN_ROW_CHANNEL) {
            vm->screen = VM_SCR_GRID;
            vm->grid_b = vm->m.band;
            vm->grid_c = vm->m.ch;
            vm->dirty = 1;
        } else if (vm->sel == RAVEN_ROW_BEST) {
            int b = vm_best(&vm->m);
            if (b >= 0) vm_tune(vm, vm->m.scan[b].band, vm->m.scan[b].ch);
        } else if (vm->sel == RAVEN_ROW_EXIT) {
            vm->confirm_exit = 0;
            vm->screen = VM_SCR_LEAVE;
            vm->dirty = 1;
        }
        break;
    default: break;
    }
}


/* --- shared by both hosts ------------------------------------------------------------------ */

static void vm_brain_init(struct view_menu *vm, unsigned disabled)
{
    memset(vm, 0, sizeof *vm);
    vm->key_fd[0] = vm->key_fd[1] = -1;
    vm_sync_conf(vm);
    vm->m.dbm = -115;
    uint64_t now = vm_ms();
    vm->nolock_since = now;
    vm->show_until = now + VM_AUTO_SHOW_MS;   /* Auto mode: show briefly on entering analog */
#ifdef RK_N3
    vm->m.fusion_lanes = 2;
#else
    vm->m.fusion_lanes = 4;
#endif
    vm->m.nbands = RK_NUM_BANDS;
    vm->m.band_letters = RK_BAND_LETTERS;
    vm->m.band_freq = RK_BAND_FREQ;
    vm->m.disabled = disabled;
}

/* Timers: scan progress, diagnostics refresh, idle close (not while scanning or on diagnostics). */
static void vm_tick(struct view_menu *vm, uint64_t now)
{
    vm_scan_poll(vm, now);
    if (vm->open && vm->screen == VM_SCR_DIAG && now - vm->last_diag_ms >= 1000) {
        vm->last_diag_ms = now;
        vm_load_diag(vm);
    }
    if (vm->open && !vm->scanning && vm->screen != VM_SCR_DIAG && now - vm->last_key_ms > VM_IDLE_CLOSE_MS)
        vm_close(vm);
}

/* Draw the open screen into a cleared canvas; *top / *bottom: the canvas rows it covers. */
static void vm_draw_screen(tg_ui *ui, const raven_model *m, int screen, int sel, int cur,
                           const raven_diag *d, int *top, int *bottom)
{
    if (screen == VM_SCR_LEAVE) {
        raven_draw_leave(ui, cur);
        raven_menu_rows(top, bottom);
    } else if (screen == VM_SCR_SCAN) {
        raven_draw_scan(ui, m, cur);
        raven_scan_rows(top, bottom);
    } else if (screen == VM_SCR_RX) {
        raven_draw_receiver(ui, m, cur);
        raven_receiver_rows(top, bottom);
#ifndef RK_N3
    } else if (screen == VM_SCR_EXP) {
        raven_draw_experimental(ui, m, cur);
        raven_receiver_rows(top, bottom);
    } else if (screen == VM_SCR_RESTART) {
        raven_draw_restart(ui, cur);
        raven_menu_rows(top, bottom);
#endif
    } else if (screen == VM_SCR_DIAG) {
        raven_draw_diag(ui, m, d);
        raven_receiver_rows(top, bottom);
    } else if (screen == VM_SCR_ABOUT) {
        raven_draw_about(ui, RAVEN_VERSION);
        raven_about_rows(top, bottom);
    } else if (screen == VM_SCR_GRID) {
        raven_draw_grid(ui, m, cur / 8, cur % 8);
        raven_grid_rows(m, top, bottom);
    } else {
        raven_draw_menu(ui, m, sel);
        raven_menu_rows(top, bottom);
    }
}

static int vm_cur(const struct view_menu *vm)
{
    if (vm->screen == VM_SCR_LEAVE || vm->screen == VM_SCR_RESTART) return vm->confirm_exit;
    return vm->screen == VM_SCR_GRID ? vm->grid_b * 8 + vm->grid_c
         : vm->screen == VM_SCR_RX ? vm->rx_sel : vm->screen == VM_SCR_EXP ? vm->exp_sel : vm->scan_sel;
}

#endif
