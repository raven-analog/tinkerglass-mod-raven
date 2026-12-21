/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Extra checks for the external mod. Never start, stop or modify another loader.
 */
#ifndef RAVEN_TG_GUARD_H
#define RAVEN_TG_GUARD_H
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

#define RAVEN_BLOCK_STANDALONE "Standalone Raven is running"

/* Why the receiver may not start, or NULL. why (optional) gets the detail.
 * Other analog mods may stay installed: they have their own menu entries and
 * only one receiver runs at a time. Standalone Raven owns the radio while its
 * session runs, so that one must stop first. */
static inline const char *raven_conflict_why(const char *session, char *why, size_t n)
{
    char tmp[1];
    if (!why || !n) { why = tmp; n = sizeof tmp; }
    why[0] = 0;
    int state = raven_lock_state(session);
    int e = errno;
    if (state == 1) return RAVEN_BLOCK_STANDALONE;
    if (state < 0) {
        snprintf(why, n, "%s: errno %d", session, e);
        return "Cannot check standalone Raven";
    }
    return NULL;
}

static inline int raven_conflict_at(const char *session)
{
    return raven_conflict_why(session, NULL, 0) != NULL;
}

#define RAVEN_SESSION_LOCK "/data/raven/run/session.lock"

/* NULL when the receiver may start; else a short reason and, in why, the detail. */
static inline const char *raven_launch_block(char *why, size_t n)
{
    char tmp[1];
    if (!why || !n) { why = tmp; n = sizeof tmp; }
    int ready = raven_lock_state(RAVEN_READY);
    int e = errno;
    if (ready == 0) {
        snprintf(why, n, "%s not held", RAVEN_READY);
        return "The Select Aircraft hook did not start";
    }
    if (ready < 0) {
        snprintf(why, n, "%s: errno %d", RAVEN_READY, e);
        return "Cannot check the Select Aircraft hook";
    }
    return raven_conflict_why(RAVEN_SESSION_LOCK, why, n);
}

/* The reason, what to do about it, then the detail: the popup shows one line and cuts its end. */
static inline void raven_block_text(char *out, size_t n, const char *reason, const char *why)
{
    const char *advice = !strcmp(reason, RAVEN_BLOCK_STANDALONE) ? "Stop it, then try again."
                       : "Restart the goggles and try again.";
    snprintf(out, n, "%s. %s%s%s%s", reason, advice, why[0] ? " (" : "", why, why[0] ? ")" : "");
}

static inline int raven_can_launch(void)
{
    return raven_launch_block(NULL, 0) == NULL;
}
#endif
