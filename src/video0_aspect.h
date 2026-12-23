// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef RK_VIDEO0_ASPECT_H
#define RK_VIDEO0_ASPECT_H
#include <stdint.h>

struct v0_aspect {
    unsigned freq, height, evidence, crop, width;
};

/* A 16:9 picture letterboxed into 4:3 has one eighth black at each end.
 * Probe both sides of both boundaries. Darkness alone is inconclusive. */
static inline int v0_letterbox(const uint8_t *y, unsigned h, unsigned stride)
{
    unsigned black[2] = {0}, lit[2] = {0};
    for (unsigned side = 0; side < 2; ++side) {
        for (unsigned band = 0; band < 4; ++band) {
            unsigned row = h * (5 + 2 * band) / 64;
            if (side) row = h - 1 - row;
            for (unsigned x = 30; x < 640; x += 20) {
                unsigned v = y[row * stride + x * stride / 640u];
                if (band < 2) black[side] += v <= 32;
                else lit[side] += v >= 48;
            }
        }
    }
    if (black[0] < 46 || black[1] < 46) return -1;
    return black[0] >= 56 && black[1] >= 56 && lit[0] >= 15 && lit[1] >= 15;
}

static inline void v0_aspect_update(struct v0_aspect *s, unsigned mode, unsigned freq,
                                    unsigned h, const uint8_t *y, unsigned stride)
{
    if (mode || s->freq != freq || s->height != h || !h)
        *s = (struct v0_aspect){.freq = freq, .height = h};
    if (!mode && h) {
        int vote = v0_letterbox(y, h, stride);
        if (vote > 0 && s->evidence < 30) ++s->evidence;
        if (vote < 0 && s->evidence) --s->evidence;
        if (s->evidence == 30) s->crop = (h / 8) & ~1u;
        if (!s->evidence) s->crop = 0;
    }
    s->width = !h || mode == 2 || s->crop ? 1920 : 1440;
}
#endif
