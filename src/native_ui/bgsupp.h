/*
 * Opacity-only OSD/card suppression for DJI Embedded Wizard layers.
 * Derived from Tinkerglass device/core/display/bgsupp.h (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_NATIVE_BGSUPP_H
#define RK_NATIVE_BGSUPP_H

typedef struct {
    int suppressed;
    int saved;
} bg_supp;

typedef int (*bgsupp_get_fn)(void *layer);
typedef void (*bgsupp_set_fn)(void *layer, int opacity);

static inline void bgsupp_tick(bg_supp *s, int want, void *layer, bgsupp_get_fn get, bgsupp_set_fn set)
{
    if (!layer) return;
    if (want && !s->suppressed) {
        s->saved = get(layer);
        s->suppressed = 1;
        set(layer, 0);
    } else if (want) {
        int now = get(layer);
        if (now != 0) {
            s->saved = now;
            set(layer, 0);
        }
    } else if (s->suppressed) {
        s->suppressed = 0;
        set(layer, s->saved);
    }
}

#endif
