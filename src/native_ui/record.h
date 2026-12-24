/* record — native DJI DVR button & RecordManager hook.
 * Adapted from Tinkerglass mods/analog/record.h (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_NATIVE_RECORD_H
#define RK_NATIVE_RECORD_H

#include "tg.h"

#define RECORD_BY_QUICK_BAR 0

void record_start(const tg_host *host);
void record_step(int analog, const char *status);
void record_panel_locked(int locked);   /* the panel runs at the camera's rate (PhaseLock) */
int record_runs(void);
int record_press(int trigger, int long_press);
void record_invalidate_bg_cache(void);

#endif
