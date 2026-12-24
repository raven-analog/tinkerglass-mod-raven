/* capture — whether DJI's screen capture takes every refresh of the panel or every second one (capture.c).
 * From tinkerglass-org/tinkerglass-mod-analog, commit bae86d2. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ANALOG_CAPTURE_H
#define ANALOG_CAPTURE_H

enum { CAPTURE_OK = 0, CAPTURE_CHANGED = 1, CAPTURE_LATER = -1, CAPTURE_UNKNOWN = -2 };

/* 1: every refresh; 0: as DJI has it. One caller at a time in a process. CAPTURE_OK: it was so already.
 * CAPTURE_LATER: the media service or its library is not there, or its memory not open to us: ask again.
 * CAPTURE_UNKNOWN: not the code we know, left alone. */
int capture_full(int on);

#endif
