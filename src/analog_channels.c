/*
 * analog_channels.c — the RAVEN menu from the menu entries (Band Search & Channels, Scan Now,
 * Receiver Status, and the Select Aircraft entry's search), drawn in a popup over DJI's UI or
 * the live picture. The menu itself (screens, keys, scan, receiver settings) is raven_menu.h,
 * the same one analog_view opens on a 5D press, so there is one menu, not two (UI/UX plan U4).
 *
 * Differences from the view: the receiver may not run yet. A scan starts it (scan-only) and
 * waits for it; a channel picked here starts analog when the popup closes. "Exit to digital" is
 * only on while analog runs.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "analog_conf.h"
#ifdef RAVEN_TG_MOD
#include "tg_guard.h"
#endif
#include "tg_ui.h"
#include "ui/raven_ui.h"

#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define STATUS_WAIT_MS      20000


static int64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int view_is_running(void)
{
    char p[280];
    rk_run_dir_path(p, sizeof p, "view.lock");
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static int is_flying_armed(void)
{
    char p[280];
    rk_run_dir_path(p, sizeof p, "flying");
    return access(p, F_OK) == 0;
}

static int launch_analog_view(int scan_only, int freq)
{
    char exe[512];
#ifdef RK_N3
    if (rk_sibling_bin_path("analog_view", "mods/twotoz_analog/bin/analog_view", exe, sizeof exe) < 0)
        return -1;
#else
    ssize_t n = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (n <= 0 || (size_t)n >= sizeof exe) return -1;
    exe[n] = 0;
    char *slash = strrchr(exe, '/');
    if (!slash || (size_t)(slash - exe) + sizeof("/analog_view") > sizeof exe) return -1;
    memcpy(slash, "/analog_view", sizeof("/analog_view"));
#endif

    char stop_p[280];
    rk_run_dir_path(stop_p, sizeof stop_p, "stop.req");
    unlink(stop_p);

    pid_t pid = fork();
    if (pid == 0) {
        if (fork() != 0) _exit(0);
        setsid();
        int nul = open("/dev/null", O_RDWR);
        if (nul >= 0) {
            dup2(nul, 0);
            dup2(nul, 1);
            dup2(nul, 2);
            if (nul > 2) close(nul);
        }
        char mhz[16];
        snprintf(mhz, sizeof mhz, "%d", freq);
        execl(exe, "analog_view", "--video0", scan_only ? "--scan-only" : "--freq",
              scan_only ? (char *)NULL : mhz, (char *)NULL);
        _exit(127);
    }
    if (pid > 0) waitpid(pid, NULL, 0);
    return pid > 0 ? 0 : -1;
}

static int wait_daemon_ready(tg_ui *ui)
{
    char st_p[256], txt[512];
    snprintf(st_p, sizeof st_p, "%s/analog.status", RK_ANALOG_IPC);
    int64_t t0 = mono_ms();
    int shown_s = -1;
    while (mono_ms() - t0 < STATUS_WAIT_MS) {
        long r = rk_read_text(st_p, txt, sizeof txt);
        if (r > 0 && strstr(txt, "\ncfg=1\n") &&
            strstr(txt, "\ndemod=quadversity\n")) return 0;
        if (ui) {
            int s = (int)((mono_ms() - t0) / 1000);
            if (s != shown_s) {
                shown_s = s;
                char msg[96];
                snprintf(msg, sizeof msg, "Loading Sparrow2 & starting receiver... %d s", s);
                raven_draw_message(ui, "Starting analog", msg);
                tg_ui_present(ui);
            }
            int k = tg_ui_key(ui, 150);
            if (k == TG_UI_BACK || k == TG_UI_EXIT) return 1;
        } else {
            usleep(150000);
        }
    }
    return -1;
}


/* --- the RAVEN menu (raven_menu.h) with this host's hooks -------------------------------- */

struct view_menu;
static tg_ui *g_ui;
static int g_started_for_scan;   /* we started a scan-only receiver: stop it unless a channel was picked */
static int g_tuned;              /* a channel was picked: start analog when the popup closes */

static int ch_before_scan(struct view_menu *vm);
static void ch_after_tune(struct view_menu *vm);
#define VM_BEFORE_SCAN(vm) ch_before_scan(vm)
#define VM_AFTER_TUNE(vm) ch_after_tune(vm)
#include "raven_menu.h"

static int ch_before_scan(struct view_menu *vm)
{
    (void)vm;
    if (view_is_running()) return 0;
    if (is_flying_armed()) return -1;
    if (launch_analog_view(1, 0) < 0) return -1;
    g_started_for_scan = 1;
    return wait_daemon_ready(g_ui) == 0 ? 0 : -1;
}

static void ch_after_tune(struct view_menu *vm)
{
    (void)vm;
    g_tuned = 1;
}

static void ch_request_stop(void)
{
    char stop[280];
    rk_run_dir_path(stop, sizeof stop, "stop.req");
    int fd = open(stop, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
    if (fd >= 0) close(fd);
}

static enum vm_key ch_key(int k)
{
    switch (k) {
    case TG_UI_UP: return VM_UP;
    case TG_UI_DOWN: return VM_DOWN;
    case TG_UI_LEFT: return VM_LEFT;
    case TG_UI_RIGHT: return VM_RIGHT;
    case TG_UI_OK: return VM_OK;
    case TG_UI_BACK: return VM_BACK;
    default: return VM_NONE;
    }
}

#if defined(RAVEN_STANDALONE) && !defined(RK_N3)
#define RAVEN_TGD TG_PATH_CURRENT "/" TG_FILE_TGD

/* A RAM trial can be mounted over an existing installation. Never let a
 * temporary session remove the copy underneath it. */
static int installed_on_vendor(void)
{
    struct stat vendor, app;
    return stat(TG_PATH_VENDOR_MOUNT, &vendor) == 0 &&
           stat(RAVEN_TGD, &app) == 0 && S_ISREG(app.st_mode) &&
           app.st_dev == vendor.st_dev && access(RAVEN_TGD, X_OK) == 0;
}

#include "raven_uninstall.h"

static void uninstall_dialog(tg_ui *ui)
{
    if (!installed_on_vendor()) {
        raven_draw_message(ui, "Uninstall Raven", "No permanent install detected. Check the web flasher.");
    } else {
        if (!confirm_uninstall(ui)) return;
        raven_draw_message(ui, "Uninstall Raven", "Removing Raven...");
        if (tg_ui_present(ui) != 0 || !installed_on_vendor() ||
            is_flying_armed() || view_is_running()) return;
        pid_t pid = fork();
        if (pid == 0) {
            execl(RAVEN_TGD, "tgd", "uninstall", (char *)NULL);
            _exit(127);
        }
        /* tgd stops the UI session before removal. Let it close this app
         * immediately, but report a failed preflight if we're still here. */
        while (pid > 0) {
            int status;
            pid_t done = waitpid(pid, &status, WNOHANG);
            if (done == pid) {
                if (WIFEXITED(status) && WEXITSTATUS(status) == 0) return;
                break;
            }
            if (done < 0 && errno != EINTR) break;
            if (tg_ui_key(ui, 100) == TG_UI_EXIT) return;
        }
        raven_draw_message(ui, "Uninstall Raven", "Removal failed. Use Remove RAVEN in the web flasher.");
    }
    if (tg_ui_present(ui) == 0) tg_ui_key(ui, 6000);
}
#endif

int main(int argc, char **argv)
{
#if defined(RAVEN_STANDALONE) && !defined(RK_N3)
    if (argc == 2 && !strcmp(argv[1], "--confirm-uninstall")) {
        tg_ui *popup = tg_ui_open_popup("twotoz_analog");
        if (!popup) return 1;
        uninstall_dialog(popup);
        tg_ui_close(popup);
        return 0;
    }
#endif
#ifdef RAVEN_TG_MOD
    char why[200], text[320];
    const char *blocked = raven_launch_block(why, sizeof why);
    if (blocked) {
        raven_block_text(text, sizeof text, blocked, why);
        fprintf(stderr, "Raven Analog unavailable: %s\n", text);
        tg_ui *popup = tg_ui_open_popup("twotoz_analog");
        if (popup) {
            tg_ui_message(popup, "Raven Analog unavailable", text);
            if (tg_ui_present(popup) == 0) tg_ui_key(popup, 5000);
            tg_ui_close(popup);
        }
        return 1;
    }
#endif
    int entry_search = argc > 1 &&
                       (!strcmp(argv[1], "--entry-search") || !strcmp(argv[1], "--scan"));
    int status_only = argc > 1 && !strcmp(argv[1], "--status");

    /* Prefer non-intrusive GRAPH0 popup card over live VIDEO0. If popup isn't available and
     * VIDEO0 is locked by analog_view, take list.lock to pause VIDEO0 for fullscreen fallback. */
    int list_lock_fd = -1;
    tg_ui *ui = tg_ui_open_popup("twotoz_analog");
    if (!ui) {
        char lp[280];
        rk_run_dir_path(lp, sizeof lp, "list.lock");
        list_lock_fd = open(lp, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
        if (list_lock_fd >= 0) {
            for (int i = 0; i < 20 && flock(list_lock_fd, LOCK_EX | LOCK_NB) != 0; i++)
                usleep(15000);
            usleep(120000);
        }
        ui = tg_ui_open_popup("twotoz_analog");
        if (!ui) {
            if (list_lock_fd >= 0) close(list_lock_fd);
            return 1;
        }
    }
    g_ui = ui;

    {
        char logo[300] = "";   /* <mod>/bin/analog_channels -> <mod>/assets/raven_logo.rgba */
#ifdef RK_N3
        rk_mod_asset_path(logo, sizeof logo, "raven_logo.rgba");
        if (logo[0]) (void)raven_logo_load(logo);
#else
        ssize_t ln = readlink("/proc/self/exe", logo, sizeof logo - 40);
        if (ln > 0) {
            logo[ln] = 0;
            for (int cut = 0; cut < 2; cut++) { char *sl = strrchr(logo, '/'); if (sl) *sl = 0; }
            strcat(logo, "/assets/raven_logo.rgba");
            (void)raven_logo_load(logo);
        }
#endif
    }

    static struct view_menu vm;
    int running = view_is_running();
    vm_brain_init(&vm, running ? 0u : 1u << RAVEN_ROW_EXIT);
    vm_load_status(&vm);
    vm_load_scan(&vm);
    vm.open = 1;
    vm.sel = RAVEN_ROW_CHANNEL;
    vm.last_key_ms = vm_ms();
    vm.dirty = 1;
    if (status_only) {
        vm.screen = VM_SCR_DIAG;
        vm.rx_sel = RAVEN_RX_DIAG;
        vm_load_diag(&vm);
        vm.last_diag_ms = vm_ms();
    } else if (entry_search) {
        vm_scan_start(&vm);
    }

    int seq = -1;
    while (vm.open && !vm.want_exit) {
        if (vm.dirty || vm.scan_seq != seq) {
            vm.dirty = 0;
            seq = vm.scan_seq;
            int top, bottom;
            raven_clear(ui);
            vm_draw_screen(ui, &vm.m, vm.screen, vm.sel, vm_cur(&vm), &vm.diag, &top, &bottom);
            if (tg_ui_present(ui) < 0) break;
        }
        int k = tg_ui_key(ui, 100);
        if (k == TG_UI_EXIT) {
            vm_scan_cancel(&vm);
            break;
        }
        enum vm_key key = ch_key(k);
        if (key != VM_NONE) {
            vm.last_key_ms = vm_ms();
            vm_key(&vm, key);
        }
        vm_tick(&vm, vm_ms());
    }

    if (vm.want_exit) {
        ch_request_stop();                 /* Exit to digital: analog_view stops and restores stock */
    } else if (g_tuned && !view_is_running()) {
        if (!is_flying_armed()) (void)launch_analog_view(0, vm.requested_freq);
    } else if (g_started_for_scan && !g_tuned) {
        ch_request_stop();                 /* only scanned: leave the goggles as they were */
    }
    tg_ui_close(ui);
    if (list_lock_fd >= 0) close(list_lock_fd);
    return 0;
}
