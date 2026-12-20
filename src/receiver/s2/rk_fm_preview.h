/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RK_FM_PREVIEW_H
#define RK_FM_PREVIEW_H

#include "rk_canvas.h"

/* One producer (demod) and one consumer (main). Do not pin a canvas slot
 * across USB reads or let a slow viewer block the decoder. */
struct rk_fm_preview {
    uint32_t ready, epoch, used;
    uint64_t started_us;
    uint8_t y[RK_CANVAS_WIDTH * RK_CANVAS_HEIGHT];
};

static inline int rk_preview_ready(const struct rk_fm_preview *p)
{
    return __atomic_load_n(&p->ready, __ATOMIC_ACQUIRE);
}

static inline void rk_preview_release(struct rk_fm_preview *p)
{
    __atomic_store_n(&p->ready, 0u, __ATOMIC_RELEASE);
}

/* Rasterize actual signed FM discriminator samples in arrival order. One
 * 640x360 raster takes 15 ms at 15.36 MS/s. No assumed sync or colour. */
static inline void rk_preview_feed(struct rk_fm_preview *p, const uint8_t *fm,
                                   uint32_t n, uint32_t epoch, uint64_t now, int restart)
{
    if (rk_preview_ready(p)) return;
    if (restart || p->epoch != epoch || now - p->started_us > 50000u)
        p->used = 0;
    if (!p->used) {
        p->epoch = epoch;
        p->started_us = now;
    }
    if (n > sizeof(p->y) - p->used) n = sizeof(p->y) - p->used;
    for (uint32_t i = 0; i < n; ++i) {
        unsigned level = fm[i] ^ 128u;
        p->y[p->used + i] = (uint8_t)(16u + ((level * 220u) >> 8));
    }
    p->used += n;
    if (p->used == sizeof(p->y)) {
        p->used = 0;
        __atomic_store_n(&p->ready, 1u, __ATOMIC_RELEASE);
    }
}

static inline int rk_preview_take(struct rk_fm_preview *p, struct rk_nv12_pixels *dst,
                                  uint32_t epoch, uint64_t now)
{
    if (!rk_preview_ready(p)) return 0;
    int fresh = p->epoch == epoch && now - p->started_us <= 80000u;
    if (fresh) {
        __builtin_memcpy(dst->y, p->y, sizeof(p->y));
        __builtin_memset(dst->uv, 128, sizeof(dst->uv));
    }
    rk_preview_release(p);
    return fresh;
}
#endif
