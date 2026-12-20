/* stock_ui — DJI's UI while Twotoz-Analog is active (Goggles 3, fw 01.00.1600).
 * Adapted from Tinkerglass mods/analog/stock_ui.h (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_NATIVE_STOCK_UI_H
#define RK_NATIVE_STOCK_UI_H

#include <stdint.h>
#include "tg.h"

#ifdef RAVEN_TG_MOD
#define RAVEN_AIRCRAFT_NAME "Raven Analog"
#else
#define RAVEN_AIRCRAFT_NAME "ANALOG"
#endif

int stock_ui_start(const tg_host *host);
#define STOCK_UI_MESSAGE 160
void stock_ui_set(int analog, int connecting, const char *message);
int stock_ui_analog(void);

static inline int stock_ui_is_flying(int connected, int motors, int64_t now_ms, int64_t *until)
{
    if (connected) *until = motors ? now_ms + 10000 : 0;
    return now_ms < *until;
}

int stock_ui_flying(void);
void stock_ui_refuse(void);
int aircraft_selected_row(int index, int analog_row);
void stock_ui_row(int row);
void *stock_ui_icon(void);
int request_digital(void);

#endif
