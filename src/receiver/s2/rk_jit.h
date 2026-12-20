/* SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Experimental frameless Just-In-Time (JIT) scanout scheduler on stock ~100 Hz panel timing.
 *
 * Completely independent of PhaseLock and media0_pll genlock:
 * - Never changes panel timing, trims pixel clock, or restarts OLED output.
 * - Uses bounded per-band latest-generation metadata (no strict FIFO dependency).
 * - Schedules per-span writes only into verified safe scanout windows ahead of
 *   hardware prefetch and after previous-refresh DMA completion.
 * - Retains JIT ownership during clock uncertainty and resumes on a safe edge.
 *   Double Buffer is selected explicitly in the Receiver menu.
 */
#ifndef RK_JIT_H
#define RK_JIT_H

#include <stddef.h>
#include <stdint.h>
#include "rk_beam.h"

#define RK_JIT_MAX_BANDS            144u   /* covers PAL 288 rows at minimum 2-row micro-stripes */
#define RK_JIT_MASK_WORDS            ((RK_JIT_MAX_BANDS + 31u) / 32u)
#define RK_JIT_SPAN_ROWS_MIN        2u
#define RK_JIT_SPAN_ROWS_DEF        2u
#define RK_JIT_SPAN_ROWS_MAX        8u

#define RK_JIT_STOCK_PERIOD_MIN_US  8500u  /* G3 stock ~100 Hz bounds (approx 10,000 us) */
#define RK_JIT_STOCK_PERIOD_MAX_US  11500u

#define RK_JIT_PREFETCH_GUARD_US    650u   /* conservative display prefetch margin ahead of scanout */
#define RK_JIT_AFTER_GUARD_US       750u   /* margin after previous scanout row before overwrite */
#define RK_JIT_JITTER_BASE_US       250u   /* minimum VSync/wakeup uncertainty floor */
#define RK_JIT_JITTER_MAX_US        2000u  /* beyond this, safe active writes cannot be guaranteed */
#define RK_JIT_FLUSH_GUARD_DEF_US   80u
#define RK_JIT_COST_CAP_US          1500u  /* cap single-span outlier so OS preemption cannot latch JIT */
#define RK_JIT_CUBIC_COST_DEF_US    180u
#define RK_JIT_BILIN_COST_DEF_US    75u
#define RK_JIT_CAUSAL_COST_DEF_US   50u /* provisional floor; session high-water still applies */

#define RK_JIT_SAD_MOTION_THRESH    192u   /* 16x mean luma SAD (~12 counts/px) indicating motion */
#define RK_JIT_COHERENCE_DEFER_US   1200u  /* strictly bounded local motion deferral cap */

#define RK_JIT_AGE_BINS             64u
#define RK_JIT_AGE_BIN_US           250u   /* 0..16 ms in 250 us bins */

struct rk_jit_band {
    uint32_t seq;         /* seqlock: odd = writer active, even = committed */
    uint32_t gen;         /* strictly monotonic per-band decode generation across fields */
    uint32_t field;       /* daemon field sequence */
    uint32_t slot_gen;    /* canvas slot generation for zero-copy Dekker pin verification */
    uint16_t slot;        /* 1-based canvas NV12 slot */
    uint16_t row;         /* source first luma row (even) */
    uint16_t end;         /* source end luma row (even, <= height) */
    uint16_t height;      /* 240 (NTSC) or 288 (PAL) */
    int16_t  vshift;      /* field parity in quarter lines */
    uint16_t luma_sad;    /* 16x sampled mean luma SAD vs prior generation */
    uint8_t  locked;      /* 1 when decoder had horizontal sync/stream lock */
    uint8_t  pair_only;   /* no guaranteed preceding source rows; causal scaler only */
    uint8_t  bw20;        /* actual RF bandwidth, including Auto transitions */
    uint8_t  pad[3];
    uint64_t ready_us;    /* monotonic timestamp when source span finished decoding */
};

struct rk_jit_ring {
    uint32_t enabled;         /* 0/1 toggled by opt-in JIT viewer */
    uint32_t reader_slot;     /* 1-based NV12 canvas slot pinned by JIT consumer */
    uint32_t span_rows;       /* canonical producer micro-stripe rows (currently 2) */
    uint32_t shown_spans;     /* spans written JIT into safe scanout windows */
    uint32_t coalesced_spans; /* stale intermediate generations skipped in favor of newest */
    uint32_t deferred_spans;  /* spans deferred out of unsafe active scanout zones */
    uint32_t bilinear_spans;  /* spans using bilinear deadline fallback instead of cubic */
    uint32_t fallback_frames; /* coherent stock-100Hz whole-field fallback frames */
    uint32_t age_p50_us;      /* rolling median pixel age at scanout commit */
    uint32_t age_p95_us;      /* rolling p95 pixel age at scanout commit */
    uint32_t age_p99_us;      /* rolling p99 pixel age at scanout commit */
    uint32_t scaler_ema_us;   /* measured EMA bicubic scale + flush time per span */
    uint32_t bilinear_ema_us; /* measured EMA bilinear scale + flush time per span */
    uint32_t jitter_ema_us;   /* measured stock VSync wakeup uncertainty EMA */
    uint32_t age_hist[RK_JIT_AGE_BINS];
    struct rk_jit_band bands[RK_JIT_MAX_BANDS];
};

static inline int rk_jit_pair_ready(const uint8_t *written, unsigned height,
                                    unsigned first, unsigned end)
{
    if (!written || first >= end || end > height || (first & 1u) || (end & 1u)) return 0;
    for (unsigned row = first; row < end; ++row)
        if (!written[row]) return 0;
    return 1;
}

/* NV12 scaling clamps future taps to end, but can read preceding luma/chroma rows.
 * Conservatively require two preceding chroma pairs (four luma rows), including
 * both luma rows of every UV pair. Missing data retains the previous display band. */
static inline int rk_jit_rows_ready(const uint8_t *written, unsigned height,
                                    unsigned first, unsigned end)
{
    if (!written || first >= end || end > height || (first & 1u) || (end & 1u)) return 0;
    unsigned support = first >= 4u ? first - 4u : 0u;
    for (unsigned row = support; row < end; ++row)
        if (!written[row]) return 0;
    return 1;
}

/* Conservative session high-water estimate, separate from the reporting EMA.
 * Includes headroom; observation cannot prove a hard bound on future scheduling. */
static inline uint32_t rk_jit_cost_bound_us(uint32_t floor_us, uint32_t peak_us)
{
    uint32_t cost = peak_us > floor_us ? peak_us : floor_us;
    return cost > UINT32_MAX - RK_JIT_FLUSH_GUARD_DEF_US ? UINT32_MAX : cost + RK_JIT_FLUSH_GUARD_DEF_US;
}

/* Fast-rise, slow-decay scaler cost tracker bounded by cap_us so a single OS
 * scheduling preemption cannot permanently latch bounds above the write window. */
static inline void rk_jit_cost_sample(uint32_t *peak_us, uint32_t *ema_us,
                                      uint32_t dur_us, uint32_t cap_us)
{
    uint32_t sample = (cap_us && dur_us > cap_us) ? cap_us : dur_us;
    if (peak_us) {
        if (sample >= *peak_us) *peak_us = sample;
        else *peak_us -= (*peak_us - sample + 63u) / 64u;
    }
    if (ema_us) *ema_us = (*ema_us * 7u + sample) / 8u;
}

static inline uint32_t rk_jit_clamp_span_rows(uint32_t rows)
{
    if (rows <= 2u) return 2u;
    if (rows <= 4u) return 4u;
    return 8u;
}

static inline int rk_jit_clock_is_stock_100hz(const struct rk_beam_clock *clock)
{
    return clock && clock->edge_us &&
           clock->total_rows >= RK_BEAM_PANEL_ROWS &&
           clock->blank_rows + RK_BEAM_PANEL_ROWS <= clock->total_rows &&
           clock->period_us >= RK_JIT_STOCK_PERIOD_MIN_US &&
           clock->period_us <= RK_JIT_STOCK_PERIOD_MAX_US;
}

/* Wait-free latest-generation publish into band `idx`, never blocking on FIFO head or field ends. */
static inline void rk_jit_band_write(struct rk_jit_ring *ring, unsigned idx,
                                     const struct rk_jit_band *src)
{
    if (!ring || !src || idx >= RK_JIT_MAX_BANDS) return;
    struct rk_jit_band *b = &ring->bands[idx];
    uint32_t s = __atomic_load_n(&b->seq, __ATOMIC_RELAXED);
    if (s & 1u) s++;
    __atomic_store_n(&b->seq, s + 1u, __ATOMIC_RELAXED);
    /* Publish odd before any payload store, including on weakly ordered ARM. */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    uint32_t next_gen = __atomic_load_n(&b->gen, __ATOMIC_RELAXED) + 1u;
    if (!next_gen) next_gen = 1u;
    __atomic_store_n(&b->gen, next_gen, __ATOMIC_RELAXED);
#define RK_JIT_STORE(F) __atomic_store_n(&b->F, src->F, __ATOMIC_RELAXED)
    RK_JIT_STORE(field);
    RK_JIT_STORE(slot_gen);
    RK_JIT_STORE(slot);
    RK_JIT_STORE(row);
    RK_JIT_STORE(end);
    RK_JIT_STORE(height);
    RK_JIT_STORE(vshift);
    RK_JIT_STORE(luma_sad);
    RK_JIT_STORE(locked);
    RK_JIT_STORE(pair_only);
    RK_JIT_STORE(bw20);
    RK_JIT_STORE(ready_us);
#undef RK_JIT_STORE
    __atomic_store_n(&b->seq, s + 2u, __ATOMIC_RELEASE);
}

/* Read only the payload, never a non-atomic copy of seq or concurrently
 * updated fields. Bounded retries; a contended slot stays pending. */
static inline int rk_jit_band_read(const struct rk_jit_ring *ring, unsigned idx,
                                   struct rk_jit_band *out)
{
    if (!ring || !out || idx >= RK_JIT_MAX_BANDS) return 0;
    const struct rk_jit_band *b = &ring->bands[idx];
    for (unsigned tries = 0u; tries < 4u; tries++) {
        uint32_t s0 = __atomic_load_n(&b->seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) continue;
#define RK_JIT_LOAD(F) out->F = __atomic_load_n(&b->F, __ATOMIC_RELAXED)
        RK_JIT_LOAD(gen);
        RK_JIT_LOAD(field);
        RK_JIT_LOAD(slot_gen);
        RK_JIT_LOAD(slot);
        RK_JIT_LOAD(row);
        RK_JIT_LOAD(end);
        RK_JIT_LOAD(height);
        RK_JIT_LOAD(vshift);
        RK_JIT_LOAD(luma_sad);
        RK_JIT_LOAD(locked);
        RK_JIT_LOAD(pair_only);
        RK_JIT_LOAD(bw20);
        RK_JIT_LOAD(ready_us);
#undef RK_JIT_LOAD
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t s1 = __atomic_load_n(&b->seq, __ATOMIC_ACQUIRE);
        if (s0 == s1) {
            out->seq = s1;
            return out->gen != 0u && out->slot >= 1u && out->slot <= RK_BEAM_CANVAS_SLOTS;
        }
    }
    return 0;
}

/* The local snapshot doubles as a cache of committed seqlock versions.
 * No cross-process ABI additions, bitmap writes or producer-side wakeup cost.
 * On contention discard the local snapshot and retry next time. */
static inline int rk_jit_band_refresh(const struct rk_jit_ring *ring, unsigned idx,
                                      struct rk_jit_band *snap)
{
    if (!ring || !snap || idx >= RK_JIT_MAX_BANDS) return 0;
    uint32_t seq = __atomic_load_n(&ring->bands[idx].seq, __ATOMIC_ACQUIRE);
    if (!(seq & 1u) && seq == snap->seq && (snap->gen || !seq))
        return 0; /* unchanged, including initially empty bands */
    if (!rk_jit_band_read(ring, idx, snap)) {
        snap->gen = 0u;
        snap->seq = UINT32_MAX;
        return 0;
    }
    return 1;
}

static inline void rk_jit_pending_mark(uint32_t *mask, unsigned i)
{
    mask[i / 32u] |= (uint32_t)1u << (i % 32u);
}
static inline void rk_jit_pending_clear(uint32_t *mask, unsigned i)
{
    mask[i / 32u] &= ~((uint32_t)1u << (i % 32u));
}
static inline unsigned rk_jit_pending_next(const uint32_t *mask, unsigned first, unsigned limit)
{
    if (limit > RK_JIT_MAX_BANDS) limit = RK_JIT_MAX_BANDS;
    if (first >= limit) return limit;
    unsigned w = first / 32u;
    uint32_t bits = mask[w] & (UINT32_MAX << (first % 32u));
    while (!bits && ++w < (limit + 31u) / 32u) bits = mask[w];
    if (!bits) return limit;
    unsigned i = w * 32u + (unsigned)__builtin_ctz(bits);
    return i < limit ? i : limit;
}

/* Cheap low-overhead luma SAD (scaled x16 per sampled pixel, stride 4 px) between valid
 * successive source generations over [row, end). */
static inline uint16_t rk_jit_luma_sad(const uint8_t *cur_y, const uint8_t *prev_y,
                                       unsigned row, unsigned end, unsigned src_stride)
{
    if (!cur_y || !prev_y || row >= end || !src_stride) return 0u;
    uint32_t sum = 0u, samples = 0u;
    for (unsigned r = row; r < end; r++) {
        const uint8_t *a = cur_y + (size_t)r * src_stride;
        const uint8_t *p = prev_y + (size_t)r * src_stride;
        for (unsigned x = 0u; x < src_stride; x += 4u) {
            int d = (int)a[x] - (int)p[x];
            sum += (uint32_t)(d < 0 ? -d : d);
            samples++;
        }
    }
    if (!samples) return 0u;
    uint32_t val = (sum * 16u + samples / 2u) / samples;
    return val > 65535u ? 65535u : (uint16_t)val;
}

enum rk_jit_quality { RK_JIT_CUBIC, RK_JIT_BILINEAR, RK_JIT_CAUSAL };

struct rk_jit_opportunity {
    int      safe_now;       /* 1 if can start writing at `now_us` cleanly ahead of prefetch */
    int      use_bilinear;   /* 1 if deadline requires bilinear fallback to finish before scanout */
    enum rk_jit_quality quality;
    uint64_t edge_us;        /* target panel VSync edge */
    uint64_t deadline_us;    /* write must finish before this scanout+prefetch deadline */
    uint64_t earliest_us;    /* earliest time previous scan finishes on [write_top, write_bot) */
    uint32_t wait_us;        /* 0 if safe_now, else us until earliest safe start */
    int32_t  slack_us;       /* deadline_us - (start_us + selected_cost_us) */
};

/* Evaluate earliest safe scanout opportunity for destination rows [write_top, write_bot)
 * under observed stock ~100 Hz clock, never writing inside active DMA fetch/prefetch. */
static inline int rk_jit_safe_opportunity_tiers(const struct rk_beam_clock *clock, uint64_t now_us,
                                          unsigned write_top, unsigned write_bot,
                                          uint32_t cubic_cost_us, uint32_t bilin_cost_us,
                                          uint32_t causal_cost_us, int pair_only,
                                          uint32_t jitter_guard_us, struct rk_jit_opportunity *out)
{
    if (!clock || !clock->edge_us || !clock->period_us || !clock->total_rows ||
        write_top >= write_bot || write_bot > RK_BEAM_PANEL_ROWS)
        return 0;

    uint32_t T = clock->period_us;
    uint64_t ref_edge = clock->edge_us;
    if (now_us < ref_edge) {
        /* An early VSync wakeup can leave the tracked edge slightly ahead of now. */
        if (ref_edge - now_us > T || ref_edge < T) return 0;
        ref_edge -= T;
    } else if (now_us - ref_edge > 4u * T) {
        return 0;
    }

    if (jitter_guard_us < RK_JIT_JITTER_BASE_US) jitter_guard_us = RK_JIT_JITTER_BASE_US;
    uint32_t guard_before = RK_JIT_PREFETCH_GUARD_US + jitter_guard_us;
    uint64_t base_edge = ref_edge + ((now_us - ref_edge) / T) * T;

    for (unsigned k = 0u; k < 3u; k++) {
        uint64_t edge = base_edge + (uint64_t)k * T;
        if (edge < T) continue;
        uint64_t prev_done = rk_beam_row_time(clock, edge - T, write_bot) + RK_JIT_AFTER_GUARD_US;
        uint64_t scan_at = rk_beam_row_time(clock, edge, write_top);
        if (scan_at <= guard_before) continue;
        uint64_t deadline = scan_at - guard_before;
        uint64_t start = (now_us > prev_done) ? now_us : prev_done;
        if (start >= deadline) continue;
        uint64_t budget = deadline - start;
        enum rk_jit_quality quality;
        uint32_t cost;
        if (!pair_only && cubic_cost_us != UINT32_MAX && cubic_cost_us <= budget) {
            quality = RK_JIT_CUBIC; cost = cubic_cost_us;
        } else if (!pair_only && bilin_cost_us != UINT32_MAX && bilin_cost_us <= budget) {
            quality = RK_JIT_BILINEAR; cost = bilin_cost_us;
        } else if (causal_cost_us != UINT32_MAX && causal_cost_us <= budget) {
            quality = RK_JIT_CAUSAL; cost = causal_cost_us;
        } else continue;
        if (out) {
            out->safe_now = (now_us >= prev_done) ? 1 : 0;
            out->quality = quality;
            out->use_bilinear = quality == RK_JIT_BILINEAR;
            out->edge_us = edge;
            out->deadline_us = deadline;
            out->earliest_us = prev_done;
            out->wait_us = (now_us >= prev_done) ? 0u : (uint32_t)(prev_done - now_us);
            out->slack_us = (int32_t)(deadline - (start + cost));
        }
        return 1;
    }
    return 0;
}

/* Two-tier reference interface retained for simulations and older callers. */
static inline int rk_jit_safe_opportunity(const struct rk_beam_clock *clock, uint64_t now_us,
                                          unsigned write_top, unsigned write_bot,
                                          uint32_t cubic_cost_us, uint32_t bilin_cost_us,
                                          uint32_t jitter_guard_us, struct rk_jit_opportunity *out)
{
    return rk_jit_safe_opportunity_tiers(clock, now_us, write_top, write_bot,
        cubic_cost_us, bilin_cost_us, UINT32_MAX, 0, jitter_guard_us, out);
}

/* Adaptive micro-stripe selector evaluating 2 / 4 / 8 source row granularity against
 * measured per-span scale/flush + wakeup cost relative to stock ~100 Hz period. */
static inline uint32_t rk_jit_adaptive_span_rows(uint32_t scaler_ema_us, uint32_t jitter_ema_us,
                                                 uint32_t period_us)
{
    if (!period_us) period_us = 10000u;
    if (scaler_ema_us > 450u || jitter_ema_us > 650u)
        return 8u;
    if (scaler_ema_us <= 140u && jitter_ema_us <= 320u && period_us >= 9500u)
        return 2u;
    return 4u;
}

static inline void rk_jit_hist_record(struct rk_jit_ring *ring, uint32_t age_us)
{
    if (!ring) return;
    unsigned bin = age_us / RK_JIT_AGE_BIN_US;
    if (bin >= RK_JIT_AGE_BINS) bin = RK_JIT_AGE_BINS - 1u;
    ring->age_hist[bin]++;
}

static inline uint32_t rk_jit_hist_pct_us(const uint32_t hist[RK_JIT_AGE_BINS], unsigned pct_x100)
{
    uint64_t total = 0u;
    for (unsigned i = 0u; i < RK_JIT_AGE_BINS; i++) total += hist[i];
    if (!total) return 0u;
    uint64_t target = (total * pct_x100 + 9999u) / 10000u;
    uint64_t acc = 0u;
    for (unsigned i = 0u; i < RK_JIT_AGE_BINS; i++) {
        acc += hist[i];
        if (acc >= target) return (i + 1u) * RK_JIT_AGE_BIN_US;
    }
    return RK_JIT_AGE_BINS * RK_JIT_AGE_BIN_US;
}

static inline unsigned rk_jit_panel_row(unsigned row, unsigned src_height)
{
    return (row * RK_BEAM_PANEL_ROWS + src_height - 1u) / src_height;
}

/* 20 MHz prefers fast bilinear; allow causal fallback when slack is tight or
 * a band is isolated (pair_only) so bands complete on time instead of deferring 10 ms. */
static inline int rk_jit_band_window(const struct rk_jit_band *b,
                                     const struct rk_beam_clock *clock, uint64_t now,
                                     unsigned top, unsigned bottom, uint32_t cubic,
                                     uint32_t bilin, uint32_t causal, uint32_t jitter,
                                     struct rk_jit_opportunity *opp)
{
    return rk_jit_safe_opportunity_tiers(clock, now, top, bottom,
        b->bw20 ? UINT32_MAX : cubic, bilin, causal,
        b->pair_only, jitter, opp);
}

/* Deadline-driven Earliest-Deadline-First + starvation-bounded + motion-coherence band picker.
 * Scans pending bands without any strict FIFO blocking across field boundaries.
 * Returns index in [0..num_bands-1], or -1 if none ready right now (setting *out_wait_us). */
static inline int rk_jit_pick_next_pending_tiers(const struct rk_jit_band *bands,
                                        const uint32_t *rendered_gen, const uint32_t *pending,
                                        unsigned num_bands, unsigned src_height,
                                        const struct rk_beam_clock *clock, uint64_t now_us,
                                        uint32_t cubic_cost_us, uint32_t bilin_cost_us,
                                        uint32_t causal_cost_us,
                                        uint32_t jitter_guard_us, int coherence_enable,
                                        struct rk_jit_opportunity *out_opp,
                                        uint32_t *out_wait_us)
{
    if (!bands || !rendered_gen || !num_bands || !src_height) return -1;
    if (out_wait_us) *out_wait_us = 2000u;

    int best_idx = -1;
    int64_t best_score = INT64_MAX;
    struct rk_jit_opportunity best_opp = {0};
    uint32_t min_wait = UINT32_MAX;

    for (unsigned i = pending ? rk_jit_pending_next(pending, 0u, num_bands) : 0u;
         i < num_bands;
         i = pending ? rk_jit_pending_next(pending, i + 1u, num_bands) : i + 1u) {
        const struct rk_jit_band *b = &bands[i];
        if (!b->gen || b->gen == rendered_gen[i] || b->height != src_height) continue;
        if (b->end <= b->row || b->end > src_height) continue;

        unsigned wtop = rk_jit_panel_row(b->row, src_height);
        unsigned wbot = rk_jit_panel_row(b->end, src_height);
        /* UV rows cover two physical rows; include the chroma write extent. */
        wbot = (wbot + 1u) & ~1u;
        if (wbot > RK_BEAM_PANEL_ROWS) wbot = RK_BEAM_PANEL_ROWS;
        if (wtop >= wbot) continue;

        struct rk_jit_opportunity opp = {0};
        if (!rk_jit_band_window(b, clock, now_us, wtop, wbot,
                    cubic_cost_us, bilin_cost_us, causal_cost_us, jitter_guard_us, &opp))
            continue;

        if (!opp.safe_now) {
            if (opp.wait_us < min_wait) min_wait = opp.wait_us;
            continue;
        }

        /* Motion-aware local coherence: if high-motion band's immediate upper neighbor is also
         * pending/unsafe for at most RK_JIT_COHERENCE_DEFER_US, yield briefly to keep scan contiguous. */
        if (coherence_enable && opp.quality != RK_JIT_CAUSAL && i > 0u && b->luma_sad >= RK_JIT_SAD_MOTION_THRESH) {
            const struct rk_jit_band *prev = &bands[i - 1u];
            if (prev->gen && prev->gen != rendered_gen[i - 1u] && prev->height == src_height) {
                unsigned ptop = rk_jit_panel_row(prev->row, src_height);
                unsigned pbot = (rk_jit_panel_row(prev->end, src_height) + 1u) & ~1u;
                struct rk_jit_opportunity popp = {0};
                if (rk_jit_band_window(prev, clock, now_us, ptop, pbot,
                       cubic_cost_us, bilin_cost_us, causal_cost_us, jitter_guard_us, &popp) &&
                    !popp.safe_now && popp.wait_us <= RK_JIT_COHERENCE_DEFER_US &&
                    opp.slack_us > (int32_t)(popp.wait_us + 250u)) {
                    if (popp.wait_us < min_wait) min_wait = popp.wait_us;
                    continue;
                }
            }
        }

        /* EDF score: smaller slack = more urgent; older age lowers score to prevent starvation. */
        int64_t age_us = (now_us > b->ready_us) ? (int64_t)(now_us - b->ready_us) : 0;
        int64_t starv_bonus = (age_us > (int64_t)clock->period_us) ? (age_us - (int64_t)clock->period_us) * 2 : age_us / 4;
        int64_t score = (int64_t)opp.slack_us - starv_bonus + (opp.use_bilinear ? 150 : 0);
        if (score < best_score) {
            best_score = score;
            best_idx = (int)i;
            best_opp = opp;
        }
    }

    if (best_idx >= 0) {
        if (out_opp) *out_opp = best_opp;
        if (out_wait_us) *out_wait_us = 0u;
    } else if (out_wait_us && min_wait < UINT32_MAX) {
        *out_wait_us = min_wait;
    }
    return best_idx;
}

static inline int rk_jit_pick_next_pending(const struct rk_jit_band *bands,
                                        const uint32_t *rendered_gen, const uint32_t *pending,
                                        unsigned num_bands, unsigned src_height,
                                        const struct rk_beam_clock *clock, uint64_t now_us,
                                        uint32_t cubic_cost_us, uint32_t bilin_cost_us,
                                        uint32_t jitter_guard_us, int coherence_enable,
                                        struct rk_jit_opportunity *out_opp, uint32_t *out_wait_us)
{
    return rk_jit_pick_next_pending_tiers(bands, rendered_gen, pending, num_bands, src_height,
        clock, now_us, cubic_cost_us, bilin_cost_us, UINT32_MAX, jitter_guard_us,
        coherence_enable, out_opp, out_wait_us);
}

/* Reference / simulations may still enumerate the whole table. */
static inline int rk_jit_pick_next_band(const struct rk_jit_band *bands,
                                        const uint32_t *rendered_gen,
                                        unsigned num_bands, unsigned src_height,
                                        const struct rk_beam_clock *clock, uint64_t now_us,
                                        uint32_t cubic_cost_us, uint32_t bilin_cost_us,
                                        uint32_t jitter_guard_us, int coherence_enable,
                                        struct rk_jit_opportunity *out_opp, uint32_t *out_wait_us)
{
    return rk_jit_pick_next_pending(bands, rendered_gen, NULL, num_bands, src_height, clock, now_us,
                                    cubic_cost_us, bilin_cost_us, jitter_guard_us, coherence_enable,
                                    out_opp, out_wait_us);
}

#endif
