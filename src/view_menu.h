/*
 * view_menu.h — the RAVEN quick menu inside analog_view's VIDEO0 loop (UI/UX plan, U1).
 *
 * 5D press opens a card on the right third over the live picture: Channel ‹ ›, Band ‹ ›, Best
 * signal, Top bar, Exit to digital (Scan and Receiver come in U3/U4). Changing channel or band
 * tunes at once (the receiver keeps running), saves analog.conf, and the picture keeps playing.
 *
 * Buttons: DJI's UI stays in front of VIDEO0 (lease alpha 255), so it would get every press.
 * The lease line claims the buttons core.display keeps from DJI's UI while that UI is not busy:
 * only OK while the menu is closed (DJI's BACK and the rest keep working), all six while it is
 * open. We read the same input devices without a grab.
 *
 * Top bar (U2): channel, MHz, signal bars, lock and video standard at full resolution, fed from
 * the daemon's OSD state (shared canvas seqlock) rather than analog.status; On / Auto / Off saved
 * as topbar= in analog.conf. Auto shows it for 3 s after a channel change, a lock change or the
 * menu closing. A quiet "No video" card shows after 1 s without a lock, whatever the setting.
 * All of it (bar, card, menu) is one overlay; the old 5x7 OSD is off while this runs.
 *
 * Drawing: raven_ui.c on an off-screen tg_ui canvas (the UI library's draw code and fonts, no
 * display, no lease), turned into NV12 + alpha (ui/raven_overlay.h) only when something on the
 * card changes; video0_plane.h blends it row by row while it scales the picture. Drawing and
 * converting take ~35 ms on the A53, so they run on their own thread into the overlay the
 * present is not using (two of them), and the picture never waits for a redraw.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef VIEW_MENU_H
#define VIEW_MENU_H

#include <linux/input.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/resource.h>

#include "ui_internal.h"   /* the UI library's canvas struct, for an off-screen canvas */

#define VM_LEASE_KEYS(keys) v0_lease_keys(keys)
#include "raven_menu.h"

#define VM_KEY_FD(i) (vm.ready ? vm.key_fd[i] : -1)

static void *vm_thread(void *arg);

static tg_ui *vm_canvas_open(void)
{
    tg_ui *ui = calloc(1, sizeof *ui);
    if (!ui) return NULL;
    snprintf(ui->app, sizeof ui->app, "twotoz_analog");
    ui->lease_fd = ui->key_fd[0] = ui->key_fd[1] = ui->popup_fd = ui->popup_lock = -1;
    char fonts[256];
    const char *fe = getenv("TG_UI_FONTS");
    if (fe && *fe) snprintf(fonts, sizeof fonts, "%s", fe);
    else snprintf(fonts, sizeof fonts, "%s/%s", TG_PATH_CURRENT, TG_FILE_UI_FONTS);
    ui->px = calloc((size_t)TG_UI_W * TG_UI_H, 4);
    if (!ui->px || ui_fonts_load(ui, fonts) < 0) {
        free(ui->px);
        free(ui);
        return NULL;
    }
    return ui;
}

/* The buttons by device name: gpio_keys (OK, BACK) and omc_keys (the 5D joystick, a uinput
 * device). The contract's event numbers are what a fresh boot gives; omc_keys is renumbered
 * whenever DJI's UI is restarted (seen: event1 after a tinkerglass session switch). */
static int vm_open_input(const char *name, const char *fallback)
{
    for (int n = 0; n < 16; n++) {
        char p[64], got[64] = "";
        snprintf(p, sizeof p, "%s/event%d", TG_PATH_INPUT_DIR, n);
        int fd = open(p, O_RDONLY | O_CLOEXEC | O_NONBLOCK);   /* no grab: DJI's UI shares them */
        if (fd < 0) continue;
        if (ioctl(fd, EVIOCGNAME(sizeof got - 1), got) > 0 && !strcmp(got, name)) return fd;
        close(fd);
    }
    char p[64];
    snprintf(p, sizeof p, "%s/%s", TG_PATH_INPUT_DIR, fallback);
    return open(p, O_RDONLY | O_CLOEXEC | O_NONBLOCK);
}

static int vm_keys_open(struct view_menu *vm)
{
    vm->key_fd[0] = vm_open_input("gpio_keys", TG_KEY_OK_DEV);
    vm->key_fd[1] = vm_open_input("omc_keys", TG_KEY_UP_DEV);
    return vm->key_fd[0] >= 0 && vm->key_fd[1] >= 0 ? 0 : -1;
}

static int vm_busy(const struct view_menu *vm)
{
    const char *a = getenv("RK_GUI_ALPHA");
    if (a && *a && atoi(a) == 0) return 0;   /* DJI GUI hidden: invisible dialogs must not steal keys */
    return access(vm->busy_path, F_OK) == 0;
}

/* --- per loop ----------------------------------------------------------------------------- */

static void vm_init(struct view_menu *vm, const char *logo)
{
    vm_brain_init(vm, 0u);
    const char *root = getenv("RK_RUN_ROOT");
    snprintf(vm->busy_path, sizeof vm->busy_path, "%s/%s", root && *root ? root : TG_PATH_RUN, TG_FILE_UI_BUSY);
    if (access(RK_ANALOG_IPC "/no_menu", F_OK) == 0) { vm_log("off (no_menu)"); return; }
    vm->ui = vm_canvas_open();
    vm->ovl[0] = calloc(1, sizeof *vm->ovl[0]);
    vm->ovl[1] = calloc(1, sizeof *vm->ovl[1]);
    if (!vm->ui || !vm->ovl[0] || !vm->ovl[1]) {
        vm_log("unavailable (fonts or memory)");
        return;
    }
    if (vm_keys_open(vm) < 0) {
#ifdef RK_N3
        /* Keep the channel bar and NO VIDEO message even with no joystick.
         * Discard partial input so an incomplete set cannot open a stuck menu. */
        for (int i = 0; i < 2; i++) {
            if (vm->key_fd[i] >= 0) close(vm->key_fd[i]);
            vm->key_fd[i] = -1;
        }
        vm_log("display only (button devices unavailable)");
#else
        vm_log("unavailable (buttons)");
        return;
#endif
    }
    /* touch the canvas and the block tables now, not on the first 5D press (~1 s of page faults) */
    memset(vm->ui->px, 0, (size_t)TG_UI_W * TG_UI_H * 4u);
    for (int i = 0; i < 2; i++) {
        memset(vm->ovl[i], 0, offsetof(struct raven_ovl, pool));
        memset(vm->ovl[i]->pool, 0, 1u << 20);   /* a menu uses well under 1 MB of the pool */
    }
    pthread_mutex_init(&vm->mu, NULL);
    pthread_cond_init(&vm->cv, NULL);
    if (pthread_create(&vm->th, NULL, vm_thread, vm) != 0) {
        vm_log("unavailable (thread)");
        return;
    }
    if (raven_logo_load(logo) < 0) vm_log("logo missing: text header");
    vm->ready = 1;
    vm_log("ready");
}

/* After the lease is taken: claim the 5D press. */
static void vm_lease_ready(struct view_menu *vm)
{
    if (vm->ready && vm->key_fd[0] >= 0 && vm->key_fd[1] >= 0)
        v0_lease_keys(vm->open ? VM_KEYS_OPEN : VM_KEYS_CLOSED);
}

static enum vm_key vm_map(int dev, unsigned code)
{
    if (dev == 0) {
        if (code == TG_KEY_OK_CODE) return VM_OK;
        if (code == TG_KEY_BACK_CODE) return VM_BACK;
    } else {
        if (code == TG_KEY_UP_CODE) return VM_UP;
        if (code == TG_KEY_DOWN_CODE) return VM_DOWN;
        if (code == TG_KEY_LEFT_CODE) return VM_LEFT;
        if (code == TG_KEY_RIGHT_CODE) return VM_RIGHT;
    }
    return VM_NONE;
}

/* Read signaled button fds and optionally run housekeeping timers (event-driven key path). */
static void vm_poll_events(struct view_menu *vm, int video_up, unsigned key_mask, int run_timers)
{
    if (!vm->ready) return;
    /* No core.display updates ui_busy in standalone mode. video_up there
     * requires a current, affirmative report that the stock UI is stopped. */
    int busy = V0.standalone ? !video_up : ((key_mask || run_timers) ? vm_busy(vm) : 0);
    if (V0.standalone && busy && vm->open) vm_close(vm);
    uint64_t now = vm_ms();
    for (int i = 0; i < 2; i++) {
        if (!(key_mask & (1u << i)) || vm->key_fd[i] < 0) continue;
        struct input_event ev[16];
        ssize_t r;
        while ((r = read(vm->key_fd[i], ev, sizeof ev)) > 0) {
            for (size_t j = 0; j < (size_t)r / sizeof ev[0]; j++) {
                if (ev[j].type != EV_KEY || ev[j].value == 0) continue;
                enum vm_key k = vm_map(i, ev[j].code);
                if (k == VM_NONE) continue;
                if (ev[j].value != 1 && (k == VM_OK || vm->screen == VM_SCR_LEAVE || vm->screen == VM_SCR_RESTART)) continue;
                /* DJI's own menu has the buttons while it is busy */
                if (busy) continue;
                if (!vm->open && (!video_up || ev[j].value != 1)) continue;   /* open on a press, not a repeat */
                vm->last_key_ms = now;
                vm_key(vm, k);
            }
        }
    }
    if (!run_timers) return;
    vm_tick(vm, now);
    if (!vm->osd_seen && now - vm->last_refresh_ms >= VM_REFRESH_MS) {
        vm->last_refresh_ms = now;
        int locked = vm->m.locked;
        vm_load_status(vm);
        if (locked != vm->m.locked) vm_lock_changed(vm, now);
    }
}

/* OSD visibility under OSD Mode (Classic | Rapid | Auto | Off). */
static int vm_topbar_visible(const struct view_menu *vm)
{
    if (vm->m.topbar == RAVEN_TOPBAR_OFF) return 0;
    if (vm->m.topbar == RAVEN_TOPBAR_CLASSIC || vm->m.topbar == RAVEN_TOPBAR_RAPID || !vm->ready) return 1;
    return vm->open || !vm->m.locked || vm->auto_poor || vm_ms() < vm->show_until;
}

/* The daemon's OSD state (NULL: none yet): tuned channel, signal quality, and QuadFusion weights. */
static void vm_osd(struct view_menu *vm, const struct rk_osd_state *st)
{
    if (!st) return;
    uint64_t now = vm_ms();
    vm->osd_seen = 1;
    int locked = (st->flags & RK_OSD_LOCK) != 0;
    int chan_changed = (st->freq_mhz && (int)st->freq_mhz != vm->m.freq);
    if (st->freq_mhz) vm->m.freq = (int)st->freq_mhz;
    int b = rk_band_index(st->band[0]);
    if (b >= 0 && st->band[1] >= '1' && st->band[1] <= '8') {
        int ch = st->band[1] - '1';
        /* Several bands share frequencies. Keep the selected channel name. */
        if (vm->requested_freq && vm->requested_freq == (int)st->freq_mhz) {
            b = vm->requested_band;
            ch = vm->requested_ch;
        } else if (vm->conf.freq == (int)st->freq_mhz) {
            b = vm->conf.band;
            ch = vm->conf.channel;
        }
        if (!vm->scanning && now >= vm->save_retry_ms &&
            rk_remember_channel(&vm->conf, b, ch, (int)st->freq_mhz, locked) < 0) {
            vm_log("cannot save locked channel");
            vm->save_retry_ms = now + 5000u;
        }
        if (b != vm->m.band || ch != vm->m.ch) chan_changed = 1;
        vm->m.band = b;
        vm->m.ch = ch;
    }
    if (chan_changed) vm->show_until = now + VM_AUTO_SHOW_MS;
    vm->m.dbm = st->dbm;
    vm->m.signal_pct = locked ? (st->signal_pct <= 100u ? (int)st->signal_pct : 100) : 0;
    vm->m.fusion_lanes = (st->fusion_lanes == 2u) ? 2 : 4;
    for (int i = 0; i < 4; i++) {
        int raw_q8 = (int)st->fusion_weights[i] << 8;
        if (!vm->fusion_smooth_init) vm->fusion_w_q8[i] = raw_q8;
        else vm->fusion_w_q8[i] += ((raw_q8 - vm->fusion_w_q8[i]) * 3) / 8;
        int v = (vm->fusion_w_q8[i] + 128) >> 8;
        if (v < 0) v = 0;
        if (v > 255) v = 255;
        vm->m.fusion_w[i] = v;
    }
    vm->fusion_smooth_init = 1;
    vm->m.std = !locked ? RAVEN_STD_NONE : st->std == 2 ? RAVEN_STD_PAL : st->std == 1 ? RAVEN_STD_NTSC : RAVEN_STD_NONE;
    if (locked != vm->m.locked) {
        vm->m.locked = locked;
        vm_lock_changed(vm, now);
    }
    vm_auto_update(vm, now);
}

/* The view's frame rate for the bar: fields in, frames shown, per second (fps_frame). */
static void vm_fps(struct view_menu *vm, unsigned feed, unsigned out)
{
    vm->m.fps_feed = (int)feed;
    vm->m.fps_out = (int)out;
}

static struct vm_scene vm_scene_now(const struct view_menu *vm)
{
    struct vm_scene sc;
    memset(&sc, 0, sizeof sc);
    sc.bar = vm_topbar_visible(vm);
    sc.menu = vm->open;
    /* Always show the live receiver feed without covering it with a "No video" card. */
    sc.novideo = 0;
    if (!sc.bar && !sc.menu && !sc.novideo) return sc;
    sc.osd_mode = sc.bar ? vm->m.topbar : 0;
    sc.sel = vm->sel;
    if (sc.menu) {
        sc.screen = vm->screen;
        sc.cur = vm_cur(vm);
        sc.scan_seq = vm->scan_seq;
    }
    sc.band = vm->m.band;
    sc.ch = vm->m.ch;
    sc.freq = vm->m.freq;
    if (sc.bar && sc.osd_mode == RAVEN_TOPBAR_RAPID) {
        int raw_bar[4];
        raven_rapid_bar_lengths(vm->m.fusion_w, vm->m.fusion_lanes, vm->m.signal_pct,
                                RAVEN_RAPID_BAR_MAX_W, raw_bar, NULL);
        /* Quantize to 4-px steps so 1-px RF jitter doesn't trigger full overlay rebuilds */
        for (int i = 0; i < 4; i++) sc.fusion_bar[i] = raw_bar[i] & ~3;
    }
    if (sc.menu || sc.novideo || (sc.bar && sc.osd_mode != RAVEN_TOPBAR_RAPID)) {
        sc.locked = vm->m.locked;
        sc.std = vm->m.std;
    }
    if (sc.bar && sc.osd_mode != RAVEN_TOPBAR_RAPID) {     /* the menu does not show it */
        sc.level = raven_signal_level(vm->m.dbm);
        sc.dbm = vm->m.dbm;
    }
    if (sc.bar && sc.osd_mode != RAVEN_TOPBAR_RAPID) {
        sc.fps_feed = vm->m.fps_feed;
        sc.fps_out = vm->m.fps_out;
    }
    return sc;
}

/* The model without what only the bar shows: a new value there must not redraw the menu. */
static raven_model vm_menu_model(const raven_model *m)
{
    raven_model k = *m;
    k.dbm = k.signal_pct = k.fps_feed = k.fps_out = k.rec = k.display_state = k.fusion_lanes = 0;
    memset(k.fusion_w, 0, sizeof k.fusion_w);
    return k;
}

/* Between these two scenes only the selection on one list page moved: draw just its rows. */
static int vm_draw_moved(tg_ui *ui, const raven_model *m, const struct vm_scene *a, const struct vm_scene *b,
                         int *top, int *bottom)
{
    if (!a->menu || !b->menu || a->screen != b->screen || a->scan_seq != b->scan_seq || a->locked != b->locked) return 0;
    const int menu = b->screen == VM_SCR_MENU;
    if (!menu && b->screen != VM_SCR_RX && b->screen != VM_SCR_EXP) return 0;
    return raven_draw_moved(ui, m, menu ? RAVEN_PAGE_MENU : b->screen == VM_SCR_RX ? RAVEN_PAGE_RECEIVER : RAVEN_PAGE_EXPERIMENTAL,
                            menu ? a->sel : a->cur, menu ? b->sel : b->cur, top, bottom);
}

static void vm_dirty_merge(unsigned *dt, unsigned *db, unsigned t, unsigned b)
{
    if (t >= b) return;
    if (*dt >= *db) { *dt = t; *db = b; }
    else {
        if (t < *dt) *dt = t;
        if (b > *db) *db = b;
    }
}

static void vm_bar_rows(int osd_mode, int *top, int *bottom)
{
    if (osd_mode == RAVEN_TOPBAR_RAPID) raven_rapid_osd_rows(top, bottom);
    else raven_topbar_rows(top, bottom);
}

static void vm_screen_rows(int screen, const raven_model *m, int *top, int *bottom, int *draw_top)
{
    if (screen == VM_SCR_SCAN) { raven_scan_rows(top, bottom); *draw_top = *top + 24; }
    else if (screen == VM_SCR_RX || screen == VM_SCR_DIAG || screen == VM_SCR_EXP) { raven_receiver_rows(top, bottom); *draw_top = *top + 24; }
    else if (screen == VM_SCR_ABOUT) { raven_about_rows(top, bottom); *draw_top = *top + 24; }
    else if (screen == VM_SCR_GRID) { raven_grid_rows(m, top, bottom); *draw_top = *top + 24; }
    else { raven_menu_rows(top, bottom); *draw_top = *top + 24; }
}

/* The menu thread: draw only changed dirty regions into the overlay the present is not using,
 * then publish it at low scheduler priority so FPV video deadlines are never delayed. */
static void *vm_thread(void *arg)
{
    struct view_menu *vm = arg;
    struct sched_param sp = { .sched_priority = 0 };
    (void)pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    (void)setpriority(PRIO_PROCESS, 0, 10);

    int front = -1, initialized = 0;
    int bar_t = 0, bar_b = 0, nov_t = 0, nov_b = 0, mnu_t = 0, mnu_b = 0, mnu_dt = TG_UI_H;
    struct vm_scene prev_sc = {0};
    raven_model prev_m = {0};              /* as vm_menu_model leaves it */
    int prev_rec = 0;
    raven_diag prev_d = {0};
    int ovl_inited[2] = { 0, 0 };
    unsigned dirty_t[2] = { 0, 0 }, dirty_b[2] = { 0, 0 };

    pthread_mutex_lock(&vm->mu);
    for (;;) {
        while (vm->req == vm->done) pthread_cond_wait(&vm->cv, &vm->mu);
        unsigned gen = vm->req;
        raven_model m = vm->snap;
        struct vm_scene sc = vm->snap_scene;
        raven_diag d = vm->snap_diag;
        pthread_mutex_unlock(&vm->mu);

        int new_bt = 0, new_bb = 0, new_nt = 0, new_nb = 0, new_mt = 0, new_mb = 0, new_mdt = TG_UI_H;
        if (sc.bar) vm_bar_rows(sc.osd_mode, &new_bt, &new_bb);
        if (sc.novideo) raven_novideo_rows(&new_nt, &new_nb);
        if (sc.menu) vm_screen_rows(sc.screen, &m, &new_mt, &new_mb, &new_mdt);

        int bar_chg = !initialized || sc.bar != prev_sc.bar ||
            (sc.bar && (sc.osd_mode != prev_sc.osd_mode || sc.band != prev_sc.band || sc.ch != prev_sc.ch ||
                        sc.freq != prev_sc.freq || sc.level != prev_sc.level || sc.dbm != prev_sc.dbm ||
                        sc.locked != prev_sc.locked || sc.std != prev_sc.std ||
                        sc.fps_feed != prev_sc.fps_feed || sc.fps_out != prev_sc.fps_out ||
                        sc.signal_pct != prev_sc.signal_pct || m.rec != prev_rec ||
                        memcmp(sc.fusion_bar, prev_sc.fusion_bar, sizeof sc.fusion_bar) != 0));
        int nov_chg = !initialized || sc.novideo != prev_sc.novideo ||
            (sc.novideo && (sc.band != prev_sc.band || sc.ch != prev_sc.ch || sc.freq != prev_sc.freq));
        const raven_model shown_m = vm_menu_model(&m);
        const int same_m = memcmp(&shown_m, &prev_m, sizeof shown_m) == 0;
        int mnu_chg = !initialized || sc.menu != prev_sc.menu ||
            (sc.menu && (sc.screen != prev_sc.screen || sc.sel != prev_sc.sel || sc.cur != prev_sc.cur ||
                         sc.scan_seq != prev_sc.scan_seq || sc.locked != prev_sc.locked ||
                         !same_m ||
                         (sc.screen == VM_SCR_DIAG && memcmp(&d, &prev_d, sizeof d) != 0)));

        uint32_t *px = vm->ui->px;
        unsigned upd_t = 0, upd_b = 0;
        int only_bar = initialized && bar_chg && !nov_chg && !mnu_chg &&
            (!sc.menu || new_bb <= mnu_dt) && (!sc.novideo || new_bb <= nov_t) &&
            (!prev_sc.menu || bar_b <= mnu_dt) && (!prev_sc.novideo || bar_b <= nov_t);
        int only_mnu = initialized && mnu_chg && !bar_chg && !nov_chg &&
            !sc.novideo && !prev_sc.novideo &&
            (!sc.bar || (new_mdt >= bar_b && (!prev_sc.menu || mnu_dt >= bar_b)));

        int moved_t = 0, moved_b = 0;
        if (!bar_chg && !nov_chg && !mnu_chg) {
            /* asked for, but nothing on the canvas is different */
        } else if (only_mnu && same_m && vm_draw_moved(vm->ui, &m, &prev_sc, &sc, &moved_t, &moved_b)) {
            upd_t = (unsigned)moved_t;
            upd_b = (unsigned)moved_b;
        } else if (only_bar) {
            int ct = bar_b > bar_t ? bar_t : new_bt, cb = bar_b > new_bb ? bar_b : new_bb;
            if (sc.bar && new_bt < ct) ct = new_bt;
            int prev_rapid = prev_sc.bar && !prev_sc.menu && !prev_sc.novideo && prev_sc.osd_mode == RAVEN_TOPBAR_RAPID;
            if (prev_rapid) {
                for (int y = ct; y < cb; y++) {
                    uint32_t *row = px + (size_t)y * TG_UI_W;
                    memset(row + 24, 0, 320u * 4u);
                    memset(row + 800, 0, 320u * 4u);
                }
            } else {
                for (int y = ct; y < cb; y++) memset(px + (size_t)y * TG_UI_W, 0, TG_UI_W * 4u);
            }
            if (sc.bar) {
                if (sc.osd_mode == RAVEN_TOPBAR_RAPID) raven_draw_rapid_osd(vm->ui, &m);
                else raven_draw_topbar(vm->ui, &m);
            }
            upd_t = (unsigned)(ct < 0 ? 0 : ct);
            upd_b = (unsigned)(cb > TG_UI_H ? TG_UI_H : cb);
        } else if (only_mnu) {
            int low_guard = sc.bar ? bar_b : 0;
            int ct = (mnu_b > mnu_t && (!sc.menu || mnu_t < new_mt)) ? mnu_t : new_mt;
            int cb = mnu_b > new_mb ? mnu_b : new_mb;
            if (!sc.menu) { ct = mnu_t; cb = mnu_b; }
            if (ct < low_guard) ct = low_guard;
            for (int y = ct; y < cb; y++) memset(px + (size_t)y * TG_UI_W, 0, TG_UI_W * 4u);
            if (sc.menu) {
                int dt = 0, db = 0;
                vm_draw_screen(vm->ui, &m, sc.screen, sc.sel, sc.cur, &d, &dt, &db);
                if (dt < ct && dt >= low_guard) ct = dt;
                if (db > cb) cb = db;
            }
            upd_t = (unsigned)(ct < 0 ? 0 : ct);
            upd_b = (unsigned)(cb > TG_UI_H ? TG_UI_H : cb);
        } else {
            int ct = TG_UI_H, cb = 0;
            if (bar_b > bar_t) { if (bar_t < ct) ct = bar_t; if (bar_b > cb) cb = bar_b; }
            if (nov_b > nov_t) { if (nov_t < ct) ct = nov_t; if (nov_b > cb) cb = nov_b; }
            if (mnu_b > mnu_t) { if (mnu_t < ct) ct = mnu_t; if (mnu_b > cb) cb = mnu_b; }
            if (new_bb > new_bt) { if (new_bt < ct) ct = new_bt; if (new_bb > cb) cb = new_bb; }
            if (new_nb > new_nt) { if (new_nt < ct) ct = new_nt; if (new_nb > cb) cb = new_nb; }
            if (new_mb > new_mt) { if (new_mt < ct) ct = new_mt; if (new_mb > cb) cb = new_mb; }
            if (ct < 0) ct = 0;
            if (cb > TG_UI_H) cb = TG_UI_H;
            if (ct > cb) ct = cb = 0;
            for (int y = ct; y < cb; y++) memset(px + (size_t)y * TG_UI_W, 0, TG_UI_W * 4u);
            if (sc.bar) {
                if (sc.osd_mode == RAVEN_TOPBAR_RAPID) raven_draw_rapid_osd(vm->ui, &m);
                else raven_draw_topbar(vm->ui, &m);
            }
            if (sc.novideo) raven_draw_novideo(vm->ui, &m);
            if (sc.menu) {
                int dt = 0, db = 0;
                vm_draw_screen(vm->ui, &m, sc.screen, sc.sel, sc.cur, &d, &dt, &db);
                if (dt < ct) ct = dt;
                if (db > cb) cb = db;
            }
            upd_t = (unsigned)(ct < 0 ? 0 : ct);
            upd_b = (unsigned)(cb > TG_UI_H ? TG_UI_H : cb);
        }

        initialized = 1;
        prev_sc = sc; prev_m = shown_m; prev_d = d; prev_rec = m.rec;
        bar_t = new_bt; bar_b = new_bb;
        nov_t = new_nt; nov_b = new_nb;
        mnu_t = new_mt; mnu_b = new_mb; mnu_dt = new_mdt;

        vm_dirty_merge(&dirty_t[0], &dirty_b[0], upd_t, upd_b);
        vm_dirty_merge(&dirty_t[1], &dirty_b[1], upd_t, upd_b);

        int back = front == 0 ? 1 : 0;
        while (__atomic_load_n(&v0_menu_reading, __ATOMIC_SEQ_CST) == vm->ovl[back]) usleep(500);
        if (!ovl_inited[back]) {
            raven_ovl_build(vm->ovl[back], px, 0, TG_UI_H);
            ovl_inited[back] = 1;
        } else if (dirty_t[back] < dirty_b[back]) {
            raven_ovl_update_rows(vm->ovl[back], px, dirty_t[back], dirty_b[back]);
        }
        dirty_t[back] = dirty_b[back] = 0;

        pthread_mutex_lock(&vm->mu);
        vm->done = gen;
        if (vm->visible) {
            __atomic_store_n(&v0_menu, vm->ovl[back], __ATOMIC_SEQ_CST);
            front = back;
        }
    }
    return NULL;
}

/* Ask for a redraw when what is on screen changed (signal-only changes at most every 500 ms);
 * nothing left to show takes the overlay off VIDEO0 at once. */
static void vm_render(struct view_menu *vm)
{
    if (!vm->ready) return;
    struct vm_scene sc = vm_scene_now(vm);
    uint64_t now = vm_ms();
    if (!vm->dirty) {
        if (!memcmp(&sc, &vm->want, sizeof sc)) return;
        struct vm_scene a = sc, b = vm->want;
        if (sc.osd_mode == RAVEN_TOPBAR_RAPID && vm->want.osd_mode == RAVEN_TOPBAR_RAPID) {
            a.signal_pct = b.signal_pct = 0;
            memset(a.fusion_bar, 0, sizeof a.fusion_bar);
            memset(b.fusion_bar, 0, sizeof b.fusion_bar);
            if (!memcmp(&a, &b, sizeof a) && now - vm->last_req_ms < VM_RAPID_MS) return;
        } else {
            a.level = b.level = a.dbm = b.dbm = 0;
            if (!memcmp(&a, &b, sizeof a) && now - vm->last_req_ms < VM_SIGNAL_MS) return;
        }
    }
    vm->dirty = 0;
    vm->want = sc;
    vm->last_req_ms = now;
    pthread_mutex_lock(&vm->mu);
    vm->visible = sc.bar || sc.menu || sc.novideo;
    if (!vm->visible) {
        __atomic_store_n(&v0_menu, NULL, __ATOMIC_SEQ_CST);
    } else {
        vm->snap = vm->m;
        vm->snap_scene = sc;
        vm->snap_diag = vm->diag;
        vm->req++;
        pthread_cond_signal(&vm->cv);
    }
    pthread_mutex_unlock(&vm->mu);
}

static void vm_close_all(struct view_menu *vm)
{
    __atomic_store_n(&v0_menu, NULL, __ATOMIC_SEQ_CST);
    for (int i = 0; i < 2; i++) if (vm->key_fd[i] >= 0) close(vm->key_fd[i]);
    vm->key_fd[0] = vm->key_fd[1] = -1;
    vm->ready = 0;
}

#endif
