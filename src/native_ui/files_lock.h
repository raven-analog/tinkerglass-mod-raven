/*
 * Advisory lockfile helper for concurrent config/command updates.
 * Derived from Tinkerglass mods/analog/files_lock.h (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_NATIVE_FILES_LOCK_H
#define RK_NATIVE_FILES_LOCK_H

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <sys/file.h>
#include <unistd.h>

static inline int files_lock(const char *path)
{
    char lk[320];
    snprintf(lk, sizeof lk, "%s.lock", path);
    int fd = open(lk, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    while (flock(fd, LOCK_EX) < 0) {
        if (errno == EINTR) continue;
        close(fd);
        return -1;
    }
    return fd;
}

static inline int files_missing(const char *path)
{
    return access(path, F_OK) != 0 && errno == ENOENT;
}

#endif
