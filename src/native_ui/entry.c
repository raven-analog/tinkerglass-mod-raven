/*
 * entry — handles Analog selection in Select Aircraft and digital return.
 * Launches Raven's `analog_view --video0 <demod>` under DJI's OSD.
 * Adapted from Tinkerglass mods/analog/entry.c (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "../analog_conf.h"
#include "entry.h"
#ifdef RAVEN_TG_MOD
#include "tg_request.h"
#endif
#include "record.h"
#include "stock_ui.h"

#define ENTER_FRESH_MS 5000
#define POLL_MS 250

static const tg_host *H;
static char g_dir[192], g_data[192], g_cfg_path[192];
static char g_enter[224], g_menu[224], g_leave[224], g_flying[224];
static char g_lock[224], g_status[224], g_stop[224], g_view[300], g_out[224], g_launch[224], g_panel[224];

static long read_file(const char *path, char *buf, size_t n)
{
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t r = read(fd, buf, n - 1);
    close(fd);
    if (r < 0) return -1;
    buf[r] = 0;
    return r;
}

static int64_t wall_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int view_runs(void)
{
    int fd = open(g_lock, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static void view_start(void)
{
    extern char **environ;
    static char *env[256];
    static char e_run[256], e_data[256], e_cfg[256], e_root[128], e_mod[64];
    snprintf(e_run, sizeof e_run, "TG_RUN_DIR=%s", g_dir);
    snprintf(e_data, sizeof e_data, "TG_DATA_DIR=%s", g_data);
    snprintf(e_cfg, sizeof e_cfg, "TG_CONFIG_FILE=%s", g_cfg_path);
    snprintf(e_root, sizeof e_root, "TG_RUN_ROOT=%s", TG_PATH_RUN);
    snprintf(e_mod, sizeof e_mod, "TG_MOD_ID=%s", H->mod_id);
    int n = 0;
    for (int i = 0; environ[i] && n < 249; i++) {
        if (strncmp(environ[i], "LD_PRELOAD=", 11) && strncmp(environ[i], "TG_", 3))
            env[n++] = environ[i];
    }
    env[n++] = e_run;
    env[n++] = e_data;
    env[n++] = e_cfg;
    env[n++] = e_root;
    env[n++] = e_mod;
    env[n] = NULL;
    char *argv[] = { g_view, (char *)"--video0", NULL };
    pid_t pid = fork();
    if (pid == 0) {
        if (fork() != 0) _exit(0);
        setsid();
        int nul = open("/dev/null", O_RDWR), out = open(g_out, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (nul >= 0) dup2(nul, 0);
        if (out < 0) out = nul;
        if (out >= 0) { dup2(out, 1); dup2(out, 2); }
        for (int fd = 3; fd < 1024; fd++) close(fd);
        execve(g_view, argv, env);
        _exit(127);
    }
    if (pid > 0) waitpid(pid, NULL, 0);
}

static void launch_channels(const char *arg)
{
#ifdef RAVEN_TG_MOD
    char path[TG_REQUEST_PATH], line[128];
    int len = snprintf(line, sizeof line, "%s%s%s\n", H->mod_id, arg ? " " : "", arg ? arg : "");
    if (len <= 0 || (size_t)len >= sizeof line ||
        tg_request_put(g_launch, H->mod_id, line, (size_t)len, path, sizeof path) != 0)
        TG_LOG(H, TG_WARN, "Could not open Raven Analog");
#else
    char tmp[256], line[128];
    snprintf(tmp, sizeof tmp, "%s.tmp", g_launch);
    snprintf(line, sizeof line, "%s.0%s%s", H->mod_id, arg ? " " : "", arg ? arg : "");
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return;
    ssize_t w = write(fd, line, strlen(line));
    if (w == (ssize_t)strlen(line) && close(fd) == 0)
        rename(tmp, g_launch);
    else {
        close(fd);
        unlink(tmp);
    }
#endif
}

#if defined(RAVEN_STANDALONE) && !defined(RK_N3)
void analog_confirm_uninstall(void)
{
    if (!stock_ui_flying() && !stock_ui_analog() && !view_runs())
        launch_channels("--confirm-uninstall");
}
#endif

static void flying_step(void)
{
    static int was;
    const int now = stock_ui_flying();
    if (now == was) return;
    if (now) {
        int fd = open(g_flying, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
        if (fd < 0) return;
        close(fd);
    } else {
        unlink(g_flying);
    }
    was = now;
}

static void entry_step(void)
{
    char menu[64];
    int fd = open(g_menu, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    ssize_t n = read(fd, menu, sizeof menu - 1);
    close(fd);
    menu[n > 0 ? n : 0] = 0;

    struct stat st;
    long age = stat(g_enter, &st) == 0 ? (long)(wall_ms() - (int64_t)st.st_mtime * 1000) : -1;
    unlink(g_menu);
    unlink(g_enter);
    if (age < 0 || age > ENTER_FRESH_MS || stock_ui_flying()) return;

    if (view_runs()) {
        char st_buf[64] = "";
        int stopping = read_file(g_status, st_buf, sizeof st_buf) > 0 &&
                       strncmp(st_buf, "state=stopping", 14) == 0;
        if (!stopping) {
            TG_LOG(H, TG_INFO, "entry: already active -> opening Raven Channels & Search");
            launch_channels(NULL);
            return;
        }
    }

    char conf_p[256], conf_txt[2048];
    rk_conf_t cfg;
    snprintf(conf_p, sizeof conf_p, "%s/analog.conf", g_data);
    long cn = read_file(conf_p, conf_txt, sizeof conf_txt);
    rk_conf_parse(&cfg, cn >= 0 ? conf_txt : "");

    unlink(g_stop);
    /* straight to video: the last saved channel, or A1 (analog_conf.h) before one is saved;
     * the search stays one press away in the RAVEN menu */
    TG_LOG(H, TG_INFO, "entry: launching QuadFusion on %s", cfg.locked ? "the saved channel" : "A1 (none saved yet)");
    view_start();
}

static void leave_step(void)
{
    if (access(g_leave, F_OK) != 0) return;
    unlink(g_leave);
    if (!view_runs()) {
        unlink(g_stop);
        return;
    }
    int fd = open(g_stop, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd >= 0) close(fd);
    TG_LOG(H, TG_INFO, "aircraft chosen: stopping Raven and restoring stock digital");
}

static void stock_ui_step(void)
{
    char status[256] = "", std_status[256] = "", msg[STOCK_UI_MESSAGE] = "";
    int on = view_runs();
    int connecting = 0;
    if (on && read_file(g_status, status, sizeof status) > 0) {
        connecting = !strncmp(status, "state=starting\n", 15);
        if (strstr(status, "\nmsg=")) {
            const char *m = strstr(status, "\nmsg=") + 5;
            size_t len = strcspn(m, "\n");
            if (len >= sizeof msg) len = sizeof msg - 1;
            memcpy(msg, m, len);
            msg[len] = 0;
        }
    }
    if (on) (void)read_file(RK_ANALOG_IPC "/analog.status", std_status, sizeof std_status);
    stock_ui_set(on, connecting, msg);
    record_panel_locked(on && access(g_panel, F_OK) == 0);
    record_step(on, std_status);
}

static void *worker(void *arg)
{
    (void)arg;
    for (;;) {
        flying_step();
        leave_step();
        entry_step();
        stock_ui_step();
        usleep(POLL_MS * 1000);
    }
    return NULL;
}

int analog_entry_start(const tg_host *host, const char *run_dir)
{
    H = host;
    snprintf(g_dir, sizeof g_dir, "%s", run_dir);
    if (H->path(TG_PATH_KIND_DATA, NULL, g_data, sizeof g_data) < 0)
        snprintf(g_data, sizeof g_data, "%s/%s", TG_PATH_DATA, host->mod_id);
    if (H->path(TG_PATH_KIND_CONFIG, NULL, g_cfg_path, sizeof g_cfg_path) < 0)
        snprintf(g_cfg_path, sizeof g_cfg_path, "%s/%s.conf", TG_PATH_CONFIG, host->mod_id);
    mkdir(g_data, 0771);
    snprintf(g_enter, sizeof g_enter, "%s/analog-enter", g_dir);
    snprintf(g_menu, sizeof g_menu, "%s/menu.cmd", g_dir);
    snprintf(g_leave, sizeof g_leave, "%s/analog-leave", g_dir);
    snprintf(g_flying, sizeof g_flying, "%s/flying", g_dir);
    snprintf(g_lock, sizeof g_lock, "%s/view.lock", g_dir);
    snprintf(g_status, sizeof g_status, "%s/view.status", g_dir);
    snprintf(g_stop, sizeof g_stop, "%s/stop.req", g_dir);
    snprintf(g_out, sizeof g_out, "%s/analog_view.log", g_dir);
    snprintf(g_panel, sizeof g_panel, "%s/panel.locked", g_dir);
#ifdef RAVEN_TG_MOD
    snprintf(g_launch, sizeof g_launch, "%s/%s", TG_PATH_RUN, TG_FILE_LAUNCH);
#else
    snprintf(g_launch, sizeof g_launch, "%s/%s", TG_PATH_RUN, TG_FILE_LAUNCH_REQ);
#endif
    unlink(g_flying);

    char files[200];
    if (H->path(TG_PATH_KIND_FILES, NULL, files, sizeof files) < 0)
        snprintf(files, sizeof files, "%s/mods/%s", TG_PATH_CURRENT, H->mod_id);
    snprintf(g_view, sizeof g_view, "%s/bin/analog_view", files);
    unlink(g_leave);
    unlink(g_stop);

    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &a, worker, NULL);
    pthread_attr_destroy(&a);
    return r == 0 ? 0 : -1;
}
