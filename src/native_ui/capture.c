/*
 * capture — DJI's screen capture at the panel's full rate, for a recording (Goggles 3, fw 01.00.1600).
 *
 * From tinkerglass-org/tinkerglass-mod-analog capture.c, commit bae86d2 (AGPL-3.0-or-later, by MacieGx and
 * contributors), with the Goggles 3 values of its contract.json. Changed for Raven: no library mapped means
 * there is nothing to give back.
 *
 * The media service takes every second refresh of the panel unless the O4 stream runs at exactly 60 or 120 frames a
 * second (LiveviewWorkMode::updateRecordParam, with the G3's max_display_fps of 100). Analog has no such stream, so
 * its recordings got 30 of the camera's 60 fields. The capture's loop (LcdcWBSource::frameProducerLoop) looks at that
 * choice for each frame: for type 1 it calls the display's wait for a vertical sync a second time. That call, made a
 * NOP in the RAM of the running dji_media_server, no longer waits from the next frame on. The write goes to the process'
 * private copy of the page: the file on /system stays as it is, and a restart of the service or of the goggles has
 * DJI's code again.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dirent.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <unistd.h>

#include "capture.h"

/* libOmxLcdcWBSource.so, the loop after its first wait, by file offset: the type (3: drop all, 1: wait once more, else go
 * on), then the second wait; nothing after it reads the call's result */
static const uint32_t LOOP[] = {
    0x5908, 0x590c, 0x5910, 0x5914, 0x5918, 0x591c, 0x5920, 0x5980, 0x5984, 0x5988,
}, WORD[] = {
    0xb9427268u, 0x71000d1fu, 0x540001c0u, 0x7100051fu, 0x54000381u,
    0x394a0268u, 0x34000308u, 0xf9411e60u, 0x97fff62bu, 0xaa1603f8u,
};
#define LOOPS (sizeof LOOP / sizeof LOOP[0])
#define LOOP_AT (LOOP[0])
#define LOOP_END (LOOP[LOOPS - 1] + 4)
#define LOOP_MOST 512                   /* bytes */
#define WAIT_AT 0x5984u
#define WAIT_DJI 0x97fff62bu   /* bl duss_hal_display_wait_sync_signal */
#define WAIT_NOT 0xd503201fu            /* nop */

static const char *g_server = "/system/bin/dji_media_server", *g_lib = "/system/lib64/libOmxLcdcWBSource.so";

static int is_server(pid_t pid)
{
    char path[48], cmd[128];
    snprintf(path, sizeof path, "/proc/%d/cmdline", (int)pid);
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    const ssize_t n = read(fd, cmd, sizeof cmd - 1);
    close(fd);
    if (n <= 0) return 0;
    cmd[n] = 0;
    return !strcmp(cmd, g_server);
}

static pid_t server(void)
{
    static pid_t last;
    if (last && is_server(last)) return last;
    last = 0;
    DIR *d = opendir("/proc");
    struct dirent *e;
    while (d && !last && (e = readdir(d))) {
        const pid_t pid = (pid_t)atoi(e->d_name);
        if (pid > 0 && is_server(pid)) last = pid;
    }
    if (d) closedir(d);
    return last;
}

/* Where the loop is in the process; 0 when the library is not mapped, 1 when that cannot be read */
static uint64_t loop_at(pid_t pid)
{
    char path[48], line[512];
    uint64_t at = 0;
    snprintf(path, sizeof path, "/proc/%d/maps", (int)pid);
    FILE *f = fopen(path, "re");
    while (f && !at && fgets(line, sizeof line, f)) {
        unsigned long long from, to, off;
        char perm[5];
        int name = 0;
        if (sscanf(line, "%llx-%llx %4s %llx %*s %*s %n", &from, &to, perm, &off, &name) != 4 || !name) continue;
        line[strcspn(line, "\n")] = 0;
        if (perm[2] == 'x' && !strcmp(line + name, g_lib) && off <= LOOP_AT && LOOP_END <= off + (to - from))
            at = from + (LOOP_AT - off);
    }
    if (!f) return 1;
    fclose(f);
    return at;
}

int capture_full(int on)
{
    const pid_t pid = server();
    const uint64_t at = pid ? loop_at(pid) : 0;
    if (!at) return on ? CAPTURE_LATER : CAPTURE_OK;   /* a new process has DJI's code */
    if (at == 1) return CAPTURE_LATER;
    char path[48];
    snprintf(path, sizeof path, "/proc/%d/mem", (int)pid);
    const int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) return CAPTURE_LATER;
    uint32_t w[LOOP_MOST / 4] = { 0 };
    const size_t size = LOOP_END - LOOP_AT;
    int r = size <= sizeof w && pread(fd, w, size, (off_t)at) == (ssize_t)size ? CAPTURE_OK : CAPTURE_LATER;
    const uint32_t was = w[(WAIT_AT - LOOP_AT) / 4], want = on ? WAIT_NOT : WAIT_DJI;
    for (unsigned i = 0; i < LOOPS && !r; i++)
        if (w[(LOOP[i] - LOOP_AT) / 4] != WORD[i] && !(LOOP[i] == WAIT_AT && was == WAIT_NOT)) r = CAPTURE_UNKNOWN;
    if (!r && was != want) {            /* BL and NOP: the pair may be exchanged while another core runs them */
        const off_t wait = (off_t)(at + (WAIT_AT - LOOP_AT));
        uint32_t now = 0;
        r = pwrite(fd, &want, sizeof want, wait) == (ssize_t)sizeof want &&
            pread(fd, &now, sizeof now, wait) == (ssize_t)sizeof now && now == want ? CAPTURE_CHANGED : CAPTURE_LATER;
    }
    close(fd);
    return r;
}
