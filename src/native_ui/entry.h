/* entry — Select Aircraft -> Analog state machine & analog_view supervisor.
 * Adapted from Tinkerglass mods/analog/entry.h (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_NATIVE_ENTRY_H
#define RK_NATIVE_ENTRY_H

#include "tg.h"

#if defined(RAVEN_STANDALONE) && !defined(RK_N3)
void analog_confirm_uninstall(void);
#endif
int analog_entry_start(const tg_host *host, const char *run_dir);

#endif
