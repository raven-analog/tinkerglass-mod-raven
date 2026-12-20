/* playback — pause VIDEO0 cleanly during DJI Album playback.
 * Adapted from Tinkerglass mods/analog/playback.h (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_NATIVE_PLAYBACK_H
#define RK_NATIVE_PLAYBACK_H

#include "tg.h"

void playback_start(const tg_host *host, const char *run_dir);

#endif
