/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RK_BENCH_H
#define RK_BENCH_H

#include <stdint.h>

#define RK_FM_BENCH_FLAG (1u << 18)
#define RK_BENCH_SEQ_MASK ((1u << 17) - 1u)
#define RK_BENCH_METER_TAG (1u << 31)
#define RK_BENCH_AGC_CODES 128u
#define RK_BENCH_LATENCY_BINS 129u

/* A stream response has at most 131071 blocks. Bench requests use the unused
 * upper bits of seq to describe one meter; ordinary stream framing is identical. */
static inline uint32_t rk_bench_meter_seq(uint32_t seq, unsigned chain, unsigned selected,
                                          unsigned power_q3, int valid, int clipped)
{
    return (seq & RK_BENCH_SEQ_MASK) | RK_BENCH_METER_TAG |
           ((power_q3 & 255u) << 17) | ((chain & 3u) << 25) | ((selected & 3u) << 27) |
           ((uint32_t)(valid != 0) << 29) | ((uint32_t)(clipped != 0) << 30);
}

static inline unsigned rk_bench_latency_bin(uint64_t us)
{
    uint64_t ms = us / 1000u;
    return ms < RK_BENCH_LATENCY_BINS - 1u ? (unsigned)ms : RK_BENCH_LATENCY_BINS - 1u;
}

/* Sub-millisecond stage histogram: 128 bins of 250 us (0..31.75 ms) + overflow bin 128. */
#define RK_STAGE_HIST_BINS 129u
#define RK_STAGE_HIST_STEP_US 250u

static inline unsigned rk_stage_hist_bin(uint64_t us)
{
    uint64_t b = us / RK_STAGE_HIST_STEP_US;
    return b < RK_STAGE_HIST_BINS - 1u ? (unsigned)b : RK_STAGE_HIST_BINS - 1u;
}

static inline uint32_t rk_stage_hist_pct_us(const uint32_t *bins, unsigned nbins,
                                            unsigned step_us, unsigned pct)
{
    uint64_t total = 0;
    for (unsigned i = 0; i < nbins; i++) total += bins[i];
    if (!total) return 0u;
    uint64_t want = (total * pct + 99u) / 100u;
    if (!want) want = 1u;
    uint64_t acc = 0;
    for (unsigned i = 0; i < nbins; i++) {
        acc += bins[i];
        if (acc >= want) return i * step_us;
    }
    return (nbins - 1u) * step_us;
}

#endif
