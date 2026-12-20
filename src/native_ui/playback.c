/*
 * playback — pause VIDEO0 cleanly during DJI Album playback (Goggles 3, fw 01.00.1600).
 * Adapted from Tinkerglass mods/analog/playback.c (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>

#include "playback.h"
#include "record.h"
#include "stock_ui.h"

#define SCENE_PLAY 3
#define EVENT_BEGIN 1
#define PLANE_WAIT_MS 1500

static const tg_host *H;
static char g_pause_lock[256], g_view_status[256];
static int g_fd = -1, g_held;

static int playback_decide(int scene, int event, int analog, int *held)
{
    if (scene != SCENE_PLAY) return 1;
    if (event == EVENT_BEGIN) {
        if (analog) *held = 1;
        return !analog;
    }
    int ours = *held;
    *held = 0;
    return !ours;
}

static int showing(void)
{
    char s[32] = "";
    int fd = open(g_view_status, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    ssize_t n = read(fd, s, sizeof s - 1);
    close(fd);
    return n > 0 && !strncmp(s, "state=viewing", 13);
}

static void hold(int on)
{
    if (!on) {
        if (g_fd >= 0) close(g_fd);
        g_fd = -1;
        record_invalidate_bg_cache();
        TG_LOG(H, TG_INFO, "album playback ended: resuming VIDEO0");
        return;
    }
    record_invalidate_bg_cache();
    if (g_fd < 0) g_fd = open(g_pause_lock, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    int r = -1, ms = 0;
    for (; g_fd >= 0 && (r = flock(g_fd, LOCK_EX | LOCK_NB)) != 0 && ms < 200; ms += 10) usleep(10000);
    for (ms = 0; r == 0 && showing() && ms < PLANE_WAIT_MS; ms += 20) usleep(20000);
    TG_LOG(H, r || ms >= PLANE_WAIT_MS ? TG_WARN : TG_INFO, "album playback paused VIDEO0 (%d, %d ms)", r, ms);
}

__attribute__((visibility("default")))
int _ZN14SysmodeManager28setSysmodeSceneMigrationInfoEih(void *self, int scene, unsigned char event)
{
    static int (*real)(void *, int, unsigned char);
    if (!real) real = (int (*)(void *, int, unsigned char))dlsym(RTLD_NEXT, "_ZN14SysmodeManager28setSysmodeSceneMigrationInfoEih");
    if (H) {
        const int before = g_held, tell = playback_decide(scene, event, stock_ui_analog(), &g_held);
        if (g_held && !before) hold(1);
        else if (before && !g_held) hold(0);
        if (!tell) return 0;
    }
    return real ? real(self, scene, event) : -1;
}

void playback_start(const tg_host *host, const char *run_dir)
{
    snprintf(g_pause_lock, sizeof g_pause_lock, "%s/list.lock", run_dir);
    snprintf(g_view_status, sizeof g_view_status, "%s/view.status", run_dir);
    H = host;
}
