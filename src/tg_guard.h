/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Extra checks for the external mod. Never start, stop or modify another loader.
 */
#ifndef RAVEN_TG_GUARD_H
#define RAVEN_TG_GUARD_H
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>
#include "tg_contract.h"

#define RAVEN_READY TG_PATH_RUN "/twotoz_analog/ui.lock"

/* An old lock file can survive a reboot. Only a live owner counts.
 * Unknown state (permissions or I/O error) must not enable the receiver. */
static inline int raven_lock_state(const char *path)
{
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return errno == ENOENT ? 0 : -1;
    int state = flock(fd, LOCK_SH | LOCK_NB) == 0 ? 0 : errno == EWOULDBLOCK ? 1 : -1;
    close(fd);
    return state;
}

static inline int raven_conflict_at(const char *session, const char *root)
{
    if (raven_lock_state(session) != 0) return 1;
    /* The planner rejects Analog FPV. Also check custom bundles, prereleases
     * and forks using another ID but the same receiver programs. */
    DIR *mods = opendir(root);
    if (!mods) return 1;
    int conflict = 0;
    for (;;) {
        errno = 0;
        struct dirent *entry = readdir(mods);
        if (!entry) { conflict = errno != 0; break; }
        const char *id = entry->d_name;
        if (id[0] == '.' || !strcmp(id, "twotoz_analog")) continue;
        if (strstr(id, "analog") != NULL) { conflict = 1; break; }
        char path[320];
        snprintf(path, sizeof path, "%s/bin/analog_view", id);
        if (faccessat(dirfd(mods), path, F_OK, 0) == 0 || errno != ENOENT) { conflict = 1; break; }
        snprintf(path, sizeof path, "%s/bin/rk_analogd", id);
        if (faccessat(dirfd(mods), path, F_OK, 0) == 0 || errno != ENOENT) { conflict = 1; break; }
    }
    closedir(mods);
    return conflict;
}

static inline int raven_conflict(void)
{
    return raven_conflict_at("/data/raven/run/session.lock", TG_PATH_CURRENT "/mods");
}

static inline int raven_can_launch(void)
{
    return raven_lock_state(RAVEN_READY) == 1 && !raven_conflict();
}
#endif
