/* SPDX-License-Identifier: AGPL-3.0-or-later
 * The receive gain followed inside the radio, block by block (G3 01.00.1600).
 *
 * After tinkerglass-org/tinkerglass mods/analog/view/fastgain.h (PR #125, commit 8ec048e,
 * AGPL-3.0-or-later, Copyright Zuim and contributors; see NOTICE). Upstream decides on each
 * frame's peak sample; this hook decides on each FM_S8 block's level (rk_blk_hdr info bits
 * 16-23: 8 log2 of the mean |x|^2 = 16 log2 of the carrier's amplitude on the ring's 16-bit
 * scale, 0.376 dB a code). For a constant-envelope FM carrier the amplitude is what upstream's
 * peak measures, so the thresholds are upstream's peaks moved to that scale, with a little more
 * margin under the radio chip's own limit: a carrier far too strong is limited in the chip
 * before the converter at an amplitude of about 1600 (upstream, 2026-12-12), which reads as
 * code 169-171 here (rk_analogd's GAIN_CLIP_CODE, measured 2026-12-11).
 *
 * A change written straight to the radio chips is in the samples within two of them, without
 * a new receive window, so the gain need not be spared: down as soon as a block comes near the
 * limit, up again only once the signal has been low for longer than a fade lasts. One gain for
 * all four receivers. Pure: the registers are rk_s2_hook.c's; host/tests run this on the PC. */
#ifndef RK_FAST_GAIN_H
#define RK_FAST_GAIN_H
#include <stdint.h>

#define RK_FG_STEP_DB   2           /* a step of the radio's gain table */
#define RK_FG_STEPS     44u         /* and how many it has: 0 the highest gain */
/* Block level codes (16 log2 amplitude) */
#define RK_FG_HARD      169u        /* at the chip's limit (~1600): 12 dB down at once */
#define RK_FG_TOP       167u        /* ~1390: 6 dB down at once */
#define RK_FG_HIGH      165u        /* ~1270: for RK_FG_HIGH_N samples, a step down */
#define RK_FG_LOW       155u        /* ~820: below, room for a step up (2 dB) and 1.8 dB to spare */
#define RK_FG_VERY_LOW  125u        /* ~225: two steps at a time */
#define RK_FG_HIGH_N    30000u      /* samples: 2 ms (one block at 15.36 MS/s) */
#define RK_FG_WAIT_N    250000u     /* 16 ms under RK_FG_LOW before the first step up: a fade is shorter */
#define RK_FG_UP_N      30000u      /* then one step every 2 ms */
/* Real 8-bit IQ8X4 clipping thresholds (signed int8_t samples in [-128, +127]) */
#define RK_FG_PEAK_HARD 126u        /* hitting 8-bit rail (±126..128): 12 dB down at once */
#define RK_FG_PEAK_TOP  120u        /* near 8-bit rail (~95% full-scale): 6 dB down at once */
#define RK_FG_CLIP_HARD 3u          /* >= 3 clipped probes in chunk -> hard step down */
#define RK_FG_CLIP_TOP  1u          /* >= 1 clipped probe in chunk -> top step down */

#ifdef RK_FAST_GAIN_LEGACY_REFERENCE
/* Historical reference retained only for explicit host A/B regression tests. */
struct rk_fastgain {
    int32_t  d;                     /* steps down from the gain the window was opened with */
    int32_t  min, max;              /* its limits */
    uint32_t high, low;             /* samples in a row */
};

static inline void rk_fastgain_init(struct rk_fastgain *g, int32_t min, int32_t max)
{
    g->d = 0; g->min = min; g->max = max; g->high = 0u; g->low = 0u;
}

/* A block of n samples wholly at the present gain, at level code lv, plus real ADC clip probe
 * counts (clip_cnt, peak_mag; pass 0, 0 when unavailable). Returns the steps to change by
 * (positive: less gain), already added to g->d. */
static inline int32_t rk_fastgain_block_ex(struct rk_fastgain *g, uint32_t n, uint32_t lv,
                                           uint32_t clip_cnt, uint32_t peak_mag)
{
    int32_t by = 0;
    int real_hard = (lv >= RK_FG_HARD) || (clip_cnt >= RK_FG_CLIP_HARD) || (peak_mag >= RK_FG_PEAK_HARD);
    int real_top  = (lv >= RK_FG_TOP)  || (clip_cnt >= RK_FG_CLIP_TOP)  || (peak_mag >= RK_FG_PEAK_TOP);
    g->high = (lv >= RK_FG_HIGH || real_top) ? g->high + n : 0u;
    g->low = (lv < RK_FG_LOW && !real_top) ? g->low + n : 0u;
    if (real_hard) by = 6;
    else if (real_top) by = 3;
    else if (g->high >= RK_FG_HIGH_N) by = 1;
    else if (g->low >= RK_FG_WAIT_N + RK_FG_UP_N) {
        by = lv < RK_FG_VERY_LOW ? -2 : -1;
        g->low = RK_FG_WAIT_N;
    }
    if (by > 0) g->high = 0u;
    if (g->d + by > g->max) by = g->max - g->d;
    if (g->d + by < g->min) by = g->min - g->d;
    g->d += by;
    return by;
}

/* Backwards-compatible wrapper for callers without real ADC clip probe telemetry. */
static inline int32_t rk_fastgain_block(struct rk_fastgain *g, uint32_t n, uint32_t lv)
{
    return rk_fastgain_block_ex(g, n, lv, 0u, 0u);
}
#else
/* Runtime compatibility only: both former FastGain and SmartGain call the same
 * decision engine. The historical policy is not a second runtime AGC. */
#include "rk_smart_gain.h"
#define rk_fastgain rk_smartgain
static inline void rk_fastgain_init(struct rk_fastgain *g, int32_t min, int32_t max)
{
    rk_smartgain_init(g, min, max);
}
static inline int32_t rk_fastgain_block_ex(struct rk_fastgain *g, uint32_t n, uint32_t lv,
                                           uint32_t clip_cnt, uint32_t peak_mag)
{
    return rk_smartgain_block_ex(g, n, lv, clip_cnt, peak_mag);
}
static inline int32_t rk_fastgain_block(struct rk_fastgain *g, uint32_t n, uint32_t lv)
{
    return rk_smartgain_block(g, n, lv);
}
#endif
#endif
