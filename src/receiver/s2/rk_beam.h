/* SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Beam-raced VIDEO0 stripe ring, freestanding camera/panel clock estimators,
 * integer (h, v) OLED panel timing factorization, and non-latching per-field
 * stripe deadline recovery with 30-field outlier-immune phase pacing.
 *
 * Panel timing & phase-pacing concepts informed by Tinkerglass PR #84
 * (mods/analog/view/pace.h & screen.c, AGPL-3.0-or-later).
 */
#ifndef RK_BEAM_H
#define RK_BEAM_H

#include <stdint.h>

#define RK_BEAM_ROWS               8u
#define RK_BEAM_SLOTS              32u
#define RK_BEAM_CANVAS_SLOTS       5u
#define RK_BEAM_PANEL_W            1920u
#define RK_BEAM_PANEL_ROWS         1080u
#define RK_BEAM_PIXEL_KHZ          237600u
#define RK_BEAM_BLANK_ROWS         16u

/* Write-window safety margins (0.1.07.1 headroom, microseconds) */
#define RK_BEAM_MIN_LEAD_US        1600u
#define RK_BEAM_ACTIVE_LEAD_US     600u
#define RK_BEAM_POST_FLUSH_LEAD_US 250u
#define RK_BEAM_MAX_START_LEAD_US  6500u
#define RK_BEAM_AFTER_US           1300u

/* Panel (h, v) factorization bounds on Goggles 3 237.6 MHz pixel clock */
#define RK_BEAM_NTSC_H_NOM         3465u
#define RK_BEAM_NTSC_V_NOM         1144u
#define RK_BEAM_V_MIN              1112u
#define RK_BEAM_V_MAX              1320u
#define RK_BEAM_SLOWER_PPM         2.0e-6

/* 30-field windowed pacing, adaptive elastic aim & PLL genlock control */
#define RK_BEAM_WINDOW_FIELDS      30u
#define RK_BEAM_INIT_WINDOW_FIELDS 12u
#define RK_BEAM_AIM_MIN_US         1200
#define RK_BEAM_AIM_LEAD_US        1600
#define RK_BEAM_LOCK_AIM_US        1200   /* PhaseLock: a late stripe only costs its own rows */
#define RK_BEAM_AIM_MAX_US         3200
#define RK_BEAM_ADAPT_UP_STEP      200
#define RK_BEAM_ADAPT_DOWN_STEP    100
#define RK_BEAM_ADAPT_DOWN_WINDOWS 6u
#define RK_BEAM_HEALTHY_MIN_US     250
#define RK_BEAM_HEALTHY_MAX_US     6500
#define RK_BEAM_PLL_RESYNC_MAX_US  4800
#define RK_BEAM_INIT_OK_MIN_US     1000
#define RK_BEAM_INIT_OK_MAX_US     4500
#define RK_BEAM_BAD_WINDOWS_MAX    3u
#define RK_BEAM_MAX_PANEL_SYNCS    3u
#define RK_BEAM_LONG_WINDOWS       600u
#define RK_BEAM_FALLBACK_RETRY_US  5000000u

/* PhaseLock: a fade that hides the start of a field does not change the camera's clock. Keep its
 * measured rate this many fields (~0.5 s) before asking for new evidence. */
#define RK_BEAM_HOLD_FIELDS        30u

/* Skew & camera rate estimator limits */
#define RK_BEAM_MAX_SKEW_PPM_X100  20000   /* +/- 200.00 ppm crystal bound */
#define RK_BEAM_MAX_WARM_PPM_X100  2500u   /* <= 25.00 ppm thermal warm-up */
#define RK_BEAM_RATE_MIN_PAIRS     8u      /* FastLock: initial cadence after 8 pairs (~0.13-0.16 s) */
#define RK_BEAM_RATE_PAIRS         60u     /* 60 two-field pairs (~2-2.4 s) */

/* Zero-copy ready-row watermark descriptor referencing the growing NV12 canvas slot. */
struct rk_beam_stripe {
    uint32_t field;
    uint32_t slot_gen;              /* slot generation when published (guards against reuse) */
    uint16_t row, end, height, slot;/* 1-based NV12 slot in rk_canvas_shared->frames[] */
    int16_t vshift;                 /* field parity, quarter field lines (rk_cvbs_line.vshift) */
    uint16_t loose;                 /* drawn on the flywheel, or rows of the field before in it: its
                                     * time says nothing of the camera's */
    uint64_t ready_us;
};

/* Why a raced front was given up: each costs whole fields (one refresh later) until the next. */
enum {
    RK_BEAM_LOST_PHASE = 0,   /* the stripes no longer lead the scan by a safe margin */
    RK_BEAM_LOST_SIGNAL,      /* no camera rate, no picture, or another standard */
    RK_BEAM_LOST_CLOCK,       /* no recent VSync edge */
    RK_BEAM_LOST_COVERED,     /* a later buffer went on screen over the front */
    RK_BEAM_LOST_STALL,       /* never confirmed on screen, or no stripes for 2 s */
    RK_BEAM_LOST_N
};
#define RK_BEAM_AGE_BINS    128u
#define RK_BEAM_AGE_BIN_US  250u   /* 0..32 ms */

/* One decoder producer and one VIDEO0 consumer. A full ring drops incoming
 * work. Descriptors remain immutable until the consumer advances read. */
struct rk_beam_ring {
    uint32_t enabled, write, read, overflow, invalid_field;
    uint32_t reader_slot;           /* 1-based NV12 slot pinned by beam consumer (0 = none) */
    uint32_t slot_gen[RK_BEAM_CANVAS_SLOTS]; /* bumped whenever daemon reserves a slot */
    uint32_t shown, misses, reset;
    uint32_t late_stripes, panel_syncs, panel_hz_milli;
    int32_t  lead_us;
    uint32_t field_ns, warm_ppm_x100;
    int32_t  skew_ppm_x100;
    uint32_t first_ready_us; /* low MONOTONIC bits, occupies former AArch64 padding */
    struct rk_beam_stripe stripe[RK_BEAM_SLOTS];
    uint32_t lost[RK_BEAM_LOST_N];         /* viewer: fronts given up, by reason */
    uint32_t age_hist[RK_BEAM_AGE_BINS];   /* viewer: decoded row -> its predicted scanout; the status takes them */
};

/* n stripes that the panel shows age_us after they were decoded. Predicted, not optical. */
static inline void rk_beam_age_add(struct rk_beam_ring *ring, uint64_t shown_us, uint64_t ready_us, uint32_t n)
{
    if (!ring || !ready_us || shown_us < ready_us) return;
    uint64_t bin = (shown_us - ready_us) / RK_BEAM_AGE_BIN_US;
    __atomic_fetch_add(&ring->age_hist[bin < RK_BEAM_AGE_BINS ? bin : RK_BEAM_AGE_BINS - 1u], n, __ATOMIC_RELAXED);
}

static inline uint32_t rk_beam_lost_total(const struct rk_beam_ring *ring)
{
    uint32_t n = 0u;
    for (unsigned i = 0; i < RK_BEAM_LOST_N; i++) n += __atomic_load_n(&ring->lost[i], __ATOMIC_RELAXED);
    return n;
}

/* At row 0 of each field: 1 when the rate evidence is too old to keep. */
static inline int rk_beam_rate_expired(uint32_t *unlocked_fields, int locked)
{
    if (locked) *unlocked_fields = 0u;
    else if (*unlocked_fields <= RK_BEAM_HOLD_FIELDS) ++*unlocked_fields;
    return *unlocked_fields > RK_BEAM_HOLD_FIELDS;
}

static inline double rk_beam_absd(double x)
{
    return x < 0.0 ? -x : x;
}

static inline struct rk_beam_stripe *rk_beam_reserve(struct rk_beam_ring *ring)
{
    uint32_t w = ring->write;
    if (w - __atomic_load_n(&ring->read, __ATOMIC_ACQUIRE) == RK_BEAM_SLOTS) {
        __atomic_fetch_add(&ring->overflow, 1u, __ATOMIC_RELAXED);
        return 0;
    }
    return &ring->stripe[w % RK_BEAM_SLOTS];
}

static inline void rk_beam_submit(struct rk_beam_ring *ring)
{
    __atomic_store_n(&ring->write, ring->write + 1u, __ATOMIC_RELEASE);
}

/* Producer: the field is ready up to row `to`, *row is where the last call left off. The end of the
 * next full stripe, 0 when there is none yet. Rows before `filled` are not this field's but the one
 * before's, for a gap; *old says that the stripe has some. */
static inline unsigned rk_beam_next_stripe(unsigned *row, unsigned to, unsigned filled,
                                           int *has_filled, int *old)
{
    if (*row >= to) return 0u;
    const unsigned full = (*row / RK_BEAM_ROWS + 1u) * RK_BEAM_ROWS;
    if (filled > *row) *has_filled = 1;
    *row = full < to ? full : to;
    if (*row != full) return 0u;
    *old = *has_filled;
    *has_filled = 0;
    return full;
}

static inline const struct rk_beam_stripe *rk_beam_peek(struct rk_beam_ring *ring)
{
    uint32_t r = ring->read;
    return __atomic_load_n(&ring->write, __ATOMIC_ACQUIRE) == r ? 0 : &ring->stripe[r % RK_BEAM_SLOTS];
}

static inline void rk_beam_consume(struct rk_beam_ring *ring)
{
    __atomic_store_n(&ring->read, ring->read + 1u, __ATOMIC_RELEASE);
}

struct rk_beam_clock {
    uint64_t edge_us;
    uint32_t period_us, total_rows, blank_rows;
};

static inline int rk_beam_clock_matches(const struct rk_beam_clock *clock, unsigned height)
{
    if (height != 240u && height != 288u) return 0;
    uint32_t want = height == 288u ? 20000u : 16683u;
    return clock->edge_us && clock->total_rows >= RK_BEAM_PANEL_ROWS &&
           clock->blank_rows + RK_BEAM_PANEL_ROWS <= clock->total_rows &&
           clock->period_us + 180u >= want && clock->period_us <= want + 180u;
}

static inline uint64_t rk_beam_row_time(const struct rk_beam_clock *clock,
                                        uint64_t edge, unsigned row)
{
    return edge + (uint64_t)(clock->blank_rows + row) * clock->period_us / clock->total_rows;
}

/* Exact panel row span [write_top, write_bot) touched when scaling luma [from_y, ready_y)
 * and NV12 chroma [from_uv, ready_uv). Returns 0 if both planes are empty. */
static inline int rk_beam_write_span(unsigned from_y, unsigned ready_y,
                                     unsigned from_uv, unsigned ready_uv,
                                     unsigned *write_top, unsigned *write_bot)
{
    int has_y = ready_y > from_y;
    int has_uv = ready_uv > from_uv;
    if (!has_y && !has_uv) {
        *write_top = 0u;
        *write_bot = 0u;
        return 0;
    }
    unsigned top = has_y ? from_y : 2u * from_uv;
    if (has_uv && 2u * from_uv < top) top = 2u * from_uv;
    unsigned bot = has_y ? ready_y : 2u * ready_uv;
    if (has_uv && 2u * ready_uv > bot) bot = 2u * ready_uv;
    *write_top = top;
    *write_bot = bot;
    return top < bot;
}

/* Compare one fixed refresh for the entire field. Writes must fall after the
 * last affected row of the previous scan and before the first of this scan. */
static inline int rk_beam_can_write_lead(const struct rk_beam_clock *clock, uint64_t edge,
                                         uint64_t now, unsigned first, unsigned end,
                                         uint32_t min_lead_us)
{
    if (!clock->period_us || !clock->total_rows || first >= end ||
        end > RK_BEAM_PANEL_ROWS || edge < clock->period_us ||
        now < clock->edge_us || now - clock->edge_us > 2u * clock->period_us)
        return 0;
    uint64_t previous_end = rk_beam_row_time(clock, edge - clock->period_us, end);
    uint64_t deadline = rk_beam_row_time(clock, edge, first);
    return now >= previous_end + RK_BEAM_AFTER_US &&
           now + min_lead_us <= deadline;
}

static inline uint64_t rk_beam_target_window(const struct rk_beam_clock *clock, uint64_t now,
                                             unsigned first, unsigned end,
                                             uint32_t min_lead_us, uint32_t max_start_lead_us)
{
    if (now < clock->edge_us || !clock->period_us || !clock->total_rows) return 0;
    uint64_t edge = clock->edge_us + (now - clock->edge_us) / clock->period_us * clock->period_us;
    for (unsigned i = 0; i < 2; i++, edge += clock->period_us) {
        if (rk_beam_can_write_lead(clock, edge, now, first, end, min_lead_us) &&
            rk_beam_row_time(clock, edge, first) <= now + max_start_lead_us)
            return edge;
    }
    return 0;
}

/* Microseconds from `now_us` until the panel next scans `panel_row` (0..period_us-1). */
static inline uint32_t rk_beam_wait_us(const struct rk_beam_clock *clock,
                                       unsigned panel_row, uint64_t now_us)
{
    if (!clock->period_us || !clock->total_rows || !clock->edge_us) return 0u;
    uint64_t row_off = (uint64_t)(clock->blank_rows + panel_row) * clock->period_us / clock->total_rows;
    int64_t d = (int64_t)(clock->edge_us + row_off) - (int64_t)now_us;
    int64_t T = (int64_t)clock->period_us;
    int64_t m = d % T;
    if (m < 0) m += T;
    return (uint32_t)m;
}

/* ---- 1. Radio-to-Panel Clock Skew Estimator (freestanding, zero libm) ----
 * Uses minimum arrival delay per 1 s bucket to filter USB bulk scheduling jitter,
 * banking linear-regression segments across sample discontinuities. */
struct rk_beam_skew {
    double prior_skew;
    double prior_weight;
    double sxx, sxy;
    double n, x, y, xx, xy;
    double samples_us, t0_us, bucket_us, best_late_us;
};

static inline void rk_beam_skew_init(struct rk_beam_skew *k, int32_t prior_ppm_x100)
{
    *k = (struct rk_beam_skew){0};
    k->prior_skew = (double)prior_ppm_x100 * 1.0e-8;
    k->prior_weight = 2.0;
}

static inline void rk_beam_skew_gap(struct rk_beam_skew *k)
{
    if (k->n > 1.0) {
        k->sxx += k->xx - (k->x * k->x) / k->n;
        k->sxy += k->xy - (k->x * k->y) / k->n;
    }
    k->n = k->x = k->y = k->xx = k->xy = 0.0;
    k->samples_us = 0.0;
    k->t0_us = 0.0;
}

/* Feed `dur_us` of contiguous radio samples received at monotonic `rx_us`.
 * Returns 1 once per completed 1-second bucket. */
static inline int rk_beam_skew_add(struct rk_beam_skew *k, double dur_us, double rx_us)
{
    if (dur_us <= 0.0 || rx_us <= 0.0) return 0;
    if (k->t0_us == 0.0) {
        k->t0_us = rx_us;
        k->bucket_us = rx_us;
        k->best_late_us = 1.0e18;
        k->samples_us = 0.0;
        return 0;
    }
    k->samples_us += dur_us;
    double late = rx_us - k->t0_us - k->samples_us;
    if (late < k->best_late_us) k->best_late_us = late;
    if (rx_us - k->bucket_us < 1.0e6) return 0;

    double sec = (k->bucket_us - k->t0_us) * 1.0e-6 + 0.5;
    k->n += 1.0;
    k->x += sec;
    k->y += k->best_late_us;
    k->xx += sec * sec;
    k->xy += sec * k->best_late_us;
    k->bucket_us = rx_us;
    k->best_late_us = 1.0e18;
    return 1;
}

static inline int32_t rk_beam_skew_ppm_x100(const struct rk_beam_skew *k)
{
    double sxx = k->sxx + (k->n > 1.0 ? (k->xx - (k->x * k->x) / k->n) : 0.0);
    double sxy = k->sxy + (k->n > 1.0 ? (k->xy - (k->x * k->y) / k->n) : 0.0);
    double denom = k->prior_weight + sxx;
    if (denom <= 1.0e-9) return 0;
    double skew = (k->prior_skew * k->prior_weight + sxy * 1.0e-6) / denom;
    double scaled = skew * 1.0e8;
    if (scaled > (double)RK_BEAM_MAX_SKEW_PPM_X100) return RK_BEAM_MAX_SKEW_PPM_X100;
    if (scaled < -(double)RK_BEAM_MAX_SKEW_PPM_X100) return -RK_BEAM_MAX_SKEW_PPM_X100;
    return (int32_t)(scaled >= 0.0 ? scaled + 0.5 : scaled - 0.5);
}

/* ---- 2. Two-Field Camera Cadence & Thermal Warm-Up Estimator ----
 * Measures exact 2-field pairs (625.0 lines PAL / 525.0 lines NTSC, cancelling 0.5H interlace)
 * in radio samples and predicts remaining thermal warm-up drift (TAU ~ 26 s). */
struct rk_beam_rate {
    double   pairs[RK_BEAM_RATE_PAIRS];
    double   prev_origin[2];
    uint32_t count;
    uint8_t  have_origins;
    uint8_t  is_pal;
};

static inline void rk_beam_rate_reset(struct rk_beam_rate *r)
{
    *r = (struct rk_beam_rate){0};
}

static inline int rk_beam_rate_add_field(struct rk_beam_rate *r, double origin_samples,
                                         int is_pal, uint32_t sample_rate_hz,
                                         uint32_t *out_field_ns, uint32_t *out_warm_ppm_x100)
{
    if (!sample_rate_hz) return 0;
    if (r->have_origins && r->is_pal != (uint8_t)(is_pal != 0))
        rk_beam_rate_reset(r);
    r->is_pal = (uint8_t)(is_pal != 0);

    double nom_line = (double)sample_rate_hz / (is_pal ? 15625.0 : 15734.2657);
    double nom_pair = (is_pal ? 625.0 : 525.0) * nom_line;

    if (r->have_origins >= 2u) {
        double d = origin_samples - r->prev_origin[0];
        if (rk_beam_absd(d / nom_pair - 1.0) < 0.005) {
            r->pairs[r->count % RK_BEAM_RATE_PAIRS] = d;
            r->count++;
        } else if (d < 0.0 || d > 4.0 * nom_pair) {
            /* Stream jumped across multiple missed fields: re-seed 2-field history */
            r->prev_origin[0] = origin_samples;
            r->have_origins = 1u;
            return 0;
        }
    } else {
        r->have_origins++;
    }
    r->prev_origin[0] = r->prev_origin[1];
    r->prev_origin[1] = origin_samples;

    /* Produce an estimate as soon as >= RK_BEAM_RATE_MIN_PAIRS (8) exist, refining up to 60 pairs */
    uint32_t n = r->count < RK_BEAM_RATE_PAIRS ? r->count : RK_BEAM_RATE_PAIRS;
    if (n < RK_BEAM_RATE_MIN_PAIRS) return 0;

    double sorted[RK_BEAM_RATE_PAIRS];
    uint32_t base = r->count > n ? (r->count - n) : 0u;
    for (uint32_t i = 0; i < n; i++) {
        double val = r->pairs[(base + i) % RK_BEAM_RATE_PAIRS];
        uint32_t k = i;
        while (k > 0u && sorted[k - 1u] > val) {
            sorted[k] = sorted[k - 1u];
            k--;
        }
        sorted[k] = val;
    }

    uint32_t q0 = n / 4u, q1 = (n * 3u) / 4u;
    double sum = 0.0;
    for (uint32_t i = q0; i < q1; i++) sum += sorted[i];
    double mid = sum / (double)(q1 - q0);

    /* Estimate warm-up slope once we have a full window of 60 pairs */
    double warm = 0.0;
    if (n >= RK_BEAM_RATE_PAIRS) {
        double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, cnt = 0.0;
        for (uint32_t i = 0; i < n; i++) {
            double d = r->pairs[(base + i) % RK_BEAM_RATE_PAIRS] - mid;
            if (rk_beam_absd(d) > 8.0) continue;
            cnt += 1.0;
            sx += (double)i;
            sy += d;
            sxx += (double)i * (double)i;
            sxy += (double)i * d;
        }
        double denom = cnt * sxx - sx * sx;
        if (cnt > (double)(n / 2u) && denom > 1.0e-6) {
            double slope = (cnt * sxy - sx * sy) / denom; /* samples per field */
            double fps = is_pal ? 50.0 : 59.94;
            warm = slope * fps * 26.0 / mid;
            if (warm < 0.0) warm = 0.0;
            if (warm > (double)RK_BEAM_MAX_WARM_PPM_X100 * 1.0e-8)
                warm = (double)RK_BEAM_MAX_WARM_PPM_X100 * 1.0e-8;
        }
    }

    double field_ns_f = (mid * 0.5) * 1.0e9 / (double)sample_rate_hz;
    if (out_field_ns) *out_field_ns = (uint32_t)(field_ns_f + 0.5);
    if (out_warm_ppm_x100) *out_warm_ppm_x100 = (uint32_t)(warm * 1.0e8 + 0.5);
    return 1;
}

/* PLL clock-trimming control parameters (informed by tinkerglass view/pace.h) */
#define RK_BEAM_PLL_MOST_PPM       100.0
#define RK_BEAM_PLL_FIT_PPM        20.0
#define RK_BEAM_PLL_PULL           0.1
#define RK_BEAM_PLL_LEARN          0.0025
#define RK_BEAM_PLL_CLOSE_US       100.0
#define RK_BEAM_PLL_STEP_PPM       1.0
#define RK_BEAM_PLL_GAP_ALPHA      60.0
#define RK_BEAM_PLL_GAP0_US        280.0

/* ---- 3. Integer (h, v) Panel Timing Factorization (237,600 kHz pixel clock) ----
 * Picks (h, v) with v in [1112..1320] so h * v / 237.6 us matches the camera field period.
 * When `pll_locked` is enabled (media0_pll fine trim available), searches floor & ceil
 * within +/-20 ppm and optimizes active scan-speed match; otherwise keeps a +2 ppm
 * slower panel bias so incoming scanlines drift earlier rather than into scanout. */
static inline int rk_beam_choose_timing_mode(unsigned height, uint32_t field_ns,
                                             int32_t skew_ppm_x100, uint32_t warm_ppm_x100,
                                             int pll_locked, uint32_t *out_h, uint32_t *out_v)
{
    if (height != 240u && height != 288u) return 0;
    const int is_pal = (height == 288u);
    uint32_t min_ns = is_pal ? 19000000u : 15800000u;
    uint32_t max_ns = is_pal ? 21000000u : 17600000u;
    uint32_t nom_ns = is_pal ? 20000000u : 16683333u;
    if (field_ns < min_ns || field_ns > max_ns) field_ns = nom_ns;
    if (skew_ppm_x100 > RK_BEAM_MAX_SKEW_PPM_X100) skew_ppm_x100 = RK_BEAM_MAX_SKEW_PPM_X100;
    if (skew_ppm_x100 < -RK_BEAM_MAX_SKEW_PPM_X100) skew_ppm_x100 = -RK_BEAM_MAX_SKEW_PPM_X100;
    if (warm_ppm_x100 > RK_BEAM_MAX_WARM_PPM_X100) warm_ppm_x100 = RK_BEAM_MAX_WARM_PPM_X100;

    double field_us = (double)field_ns * 1.0e-3;
    double skew = (double)skew_ppm_x100 * 1.0e-8;
    double warm = (double)warm_ppm_x100 * 1.0e-8;
    double pixels_per_us = (double)RK_BEAM_PIXEL_KHZ * 1.0e-3; /* 237.6 px/us */
    double bias = pll_locked ? 1.0 : (1.0 + warm + RK_BEAM_SLOWER_PPM);
    double want_px = field_us * pixels_per_us * (1.0 + skew) * bias;
    double in_row_us = (is_pal ? (288.0 * 64.0) : (240.0 * 63.555556)) / (double)RK_BEAM_PANEL_ROWS;

    double best_cost = 1.0e30;
    uint32_t best_h = RK_BEAM_NTSC_H_NOM, best_v = RK_BEAM_NTSC_V_NOM;
    for (uint32_t v = RK_BEAM_V_MIN; v <= RK_BEAM_V_MAX; v++) {
        uint32_t h_floor = (uint32_t)(want_px / (double)v);
        if (!pll_locked) {
            uint32_t h = h_floor;
            if ((double)h * (double)v < want_px) h++;
            if (h <= RK_BEAM_PANEL_W + 164u || h > 65535u) continue;
            double prod = (double)h * (double)v;
            double rel_err = prod / want_px - 1.0;
            double row_diff = rk_beam_absd((double)h / pixels_per_us - in_row_us);
            double cost = rel_err * 150.0e6 + row_diff * ((double)RK_BEAM_PANEL_ROWS * 0.5);
            if (cost < best_cost) {
                best_cost = cost;
                best_h = h;
                best_v = v;
            }
        } else {
            for (int n = 0; n < 2; n++) {
                uint32_t h = h_floor + (uint32_t)n;
                if (h <= RK_BEAM_PANEL_W + 164u || h > 65535u) continue;
                double prod = (double)h * (double)v;
                double ppm = (prod / want_px - 1.0) * 1.0e6;
                double ap = rk_beam_absd(ppm);
                double rows = rk_beam_absd((double)h / pixels_per_us - in_row_us) * (double)RK_BEAM_PANEL_ROWS;
                double cost = (ap > RK_BEAM_PLL_FIT_PPM) ? (1.0e9 + ap) : (rows + ap);
                if (cost < best_cost) {
                    best_cost = cost;
                    best_h = h;
                    best_v = v;
                }
            }
        }
    }
    if (out_h) *out_h = best_h;
    if (out_v) *out_v = best_v;
    return 1;
}

/* Asymmetric hardware VSync tracker (tinkerglass pace_vsync): early wakeups pull
 * strongly (0.30) toward hardware VSync while late OS wakeups up to 2 ms barely nudge (0.02)
 * without breaking clock lock. */
static inline uint64_t rk_beam_clock_track(uint64_t est_edge, uint32_t period_us, uint64_t obs_us)
{
    if (!est_edge || !period_us || obs_us < est_edge) return obs_us;
    uint64_t T = period_us;
    uint64_t elapsed = obs_us - est_edge;
    uint64_t k = (elapsed + T / 2u) / T;
    if (!k || k >= 100u) return obs_us;
    uint64_t pred = est_edge + k * T;
    int64_t err = (int64_t)obs_us - (int64_t)pred;
    if (err <= -800 || err >= 2000) return obs_us;
    double gain = (err < 0) ? 0.30 : 0.02;
    int64_t adj = (int64_t)pred + (int64_t)((double)err * gain + (err >= 0 ? 0.5 : -0.5));
    return adj > 0 ? (uint64_t)adj : obs_us;
}

/* ---- 4. Non-Latching Per-Field Recovery, PLL Genlock & 30-Field Pacer ---- */
struct rk_beam_pacer {
    int32_t  window_leads[RK_BEAM_WINDOW_FIELDS];
    uint32_t window_count;
    int32_t  cur_min_lead;
    int      cur_has_obs;
    uint8_t  cur_late;
    int32_t  last_third_lead;
    int32_t  last_mid_lead;
    int32_t  lock_margin_us;      /* requested PhaseLock floor, zero selects the default */
    int32_t  aim_lead_us;         /* adaptive elastic target lead (us) */
    uint32_t phase_shift_us;      /* desired +delta_us shift of VSync (0..period_us-1) */
    uint32_t bad_windows;
    uint32_t good_windows;
    uint32_t window_lates;
    uint32_t clean_windows;
    uint32_t syncs_used;
    uint8_t  phase_aligned;       /* 1 once VSync phase is verified/locked behind stripes */
    uint8_t  need_phase_sync;     /* 1 when parent should align VSync phase by phase_shift_us */
    uint8_t  fallback_whole;      /* 1 only after RK_BEAM_MAX_PANEL_SYNCS + 3 bad windows */
    uint8_t  init_window;         /* 0 = RK_BEAM_WINDOW_FIELDS; >0 = FastLock startup window */
    /* Optional media0_pll fractional clock-tracking state */
    int      acquisition_dir; /* signed pull, zero near the target */
    int      race_far;        /* PhaseLock: large leads are raced too (rk_safe_max_lead), smaller aim */
    double   pll_most_ppm;    /* PhaseLock: the largest trim (menu, 100..300); 0 = 100 */
    int      pll_locked;
    double   pll_off_ppm;         /* the same before the clamp: over the trim no pull can hold it */
    double   pll_fit_ppm;         /* base static rate residual for current (h, v) vs camera */
    double   pll_trim_ppm;        /* target clock speed offset (+ = faster panel) */
    double   pll_learnt_ppm;      /* integral residual learnt from steady-state phase error */
    double   pll_gap_us;          /* running mid - third spread */
};

static inline void rk_beam_pacer_init(struct rk_beam_pacer *p)
{
    *p = (struct rk_beam_pacer){0};
    p->cur_min_lead = INT32_MAX;
    p->aim_lead_us = RK_BEAM_AIM_LEAD_US;
    p->pll_gap_us = RK_BEAM_PLL_GAP0_US;
}

static inline double rk_beam_pll_most(const struct rk_beam_pacer *p)
{
    return p->pll_most_ppm > RK_BEAM_PLL_MOST_PPM ? p->pll_most_ppm : RK_BEAM_PLL_MOST_PPM;
}

/* The aim before late stripes raise it. */
static inline int32_t rk_beam_base_aim(const struct rk_beam_pacer *p)
{
    if (!p->race_far) return RK_BEAM_AIM_LEAD_US;
    return p->lock_margin_us ? p->lock_margin_us : RK_BEAM_LOCK_AIM_US;
}

/* Worker-owned. Repeated menu snapshots must not undo the adaptive increase. */
static inline void rk_beam_set_margin(struct rk_beam_pacer *p, int32_t us)
{
    if (!p->race_far) return;
    if (us < 400 || us > RK_BEAM_LOCK_AIM_US || us % 200) us = RK_BEAM_LOCK_AIM_US;
    if (us == rk_beam_base_aim(p)) return;
    p->lock_margin_us = us;
    p->aim_lead_us = us;
    p->clean_windows = 0;
}

/* The target is observed AFTER scaling. Only the two lowest settings need
 * a shorter pre-write guard. Keep at least 100 us above the flush threshold. */
static inline uint32_t rk_beam_write_guard(const struct rk_beam_pacer *p)
{
    int32_t goal = rk_beam_base_aim(p);
    if (goal >= 800) return RK_BEAM_ACTIVE_LEAD_US;
    return goal == 600 ? 450u : RK_BEAM_POST_FLUSH_LEAD_US + 100u;
}

static inline int32_t rk_beam_acquire_min(const struct rk_beam_pacer *p)
{
    int32_t goal = rk_beam_base_aim(p);
    if (goal >= RK_BEAM_LOCK_AIM_US) return RK_BEAM_INIT_OK_MIN_US;
    int32_t guard = (int32_t)rk_beam_write_guard(p);
    return goal - 100 > guard ? goal - 100 : guard;
}

static inline void rk_beam_pacer_set_phaselock(struct rk_beam_pacer *p, int on)
{
    p->race_far = on;
    p->aim_lead_us = rk_beam_base_aim(p);
}

static inline void rk_beam_pacer_set_pll(struct rk_beam_pacer *p, int locked)
{
    p->pll_locked = locked ? 1 : 0;
    if (!p->pll_locked)
        p->pll_fit_ppm = p->pll_trim_ppm = p->pll_learnt_ppm = 0.0;
}

static inline void rk_beam_pacer_set_pll_fit(struct rk_beam_pacer *p,
                                             uint32_t h, uint32_t v,
                                             uint32_t field_ns, int32_t skew_ppm_x100)
{
    if (!p || !h || !v || !field_ns) return;
    double t_panel_us = (double)h * (double)v * 1000.0 / (double)RK_BEAM_PIXEL_KHZ;
    double t_cam_us = ((double)field_ns * 1.0e-3) * (1.0 + (double)skew_ppm_x100 * 1.0e-8);
    if (t_cam_us <= 0.0) return;
    double fit = (t_panel_us / t_cam_us - 1.0) * 1.0e6;
    /* The menu's trim, not the default one: a camera beyond the clamp is held by its phase error
     * alone, and that error comes out of the margin. */
    const double most = rk_beam_pll_most(p);
    p->pll_off_ppm = fit;
    if (fit > most) fit = most;
    if (fit < -most) fit = -most;
    p->pll_fit_ppm = fit;
}

static inline void rk_beam_pacer_set_init_window(struct rk_beam_pacer *p, unsigned fields)
{
    if (fields > RK_BEAM_WINDOW_FIELDS) fields = RK_BEAM_WINDOW_FIELDS;
    p->init_window = (uint8_t)fields;
}

static inline void rk_beam_pacer_set_aim(struct rk_beam_pacer *p, int32_t aim_us)
{
    int32_t floor_us = p->race_far ? rk_beam_base_aim(p) : RK_BEAM_AIM_MIN_US;
    if (aim_us < floor_us) aim_us = floor_us;
    if (aim_us > RK_BEAM_AIM_MAX_US) aim_us = RK_BEAM_AIM_MAX_US;
    p->aim_lead_us = aim_us;
}

/* Reset signal/standard state (e.g. NTSC <-> PAL switch or fresh lock after signal loss) */
static inline void rk_beam_pacer_reset_signal(struct rk_beam_pacer *p)
{
    p->window_count = 0u;
    p->cur_min_lead = INT32_MAX;
    p->cur_has_obs = 0;
    p->cur_late = 0u;
    p->bad_windows = 0u;
    p->good_windows = 0u;
    p->window_lates = 0u;
    p->clean_windows = 0u;
    p->syncs_used = 0u;
    p->acquisition_dir = 0;
    p->phase_aligned = 0u;
    p->need_phase_sync = 0u;
    p->fallback_whole = 0u;
    p->pll_learnt_ppm = 0.0;
    p->pll_trim_ppm = p->pll_fit_ppm;
    p->pll_gap_us = RK_BEAM_PLL_GAP0_US;
    p->aim_lead_us = rk_beam_base_aim(p);
}

static inline void rk_beam_pacer_begin_field(struct rk_beam_pacer *p)
{
    p->cur_min_lead = INT32_MAX;
    p->cur_has_obs = 0;
    p->cur_late = 0u;
}

/* Record when rows starting at `panel_row` are ready at `now_us` relative to `clock`. */
static inline int32_t rk_beam_pacer_observe_row(struct rk_beam_pacer *p,
                                                const struct rk_beam_clock *clock,
                                                unsigned panel_row, uint64_t now_us)
{
    if (!clock->period_us || !clock->edge_us) return 0;
    uint32_t w = rk_beam_wait_us(clock, panel_row, now_us);
    int32_t T = (int32_t)clock->period_us;
    int32_t aim = p->aim_lead_us > 0 ? p->aim_lead_us : RK_BEAM_AIM_LEAD_US;
    /* Map onto signed lead around scanout relative to `aim` (tinkerglass pace_off):
     * > 0.6*T beyond `aim` means we just missed scanout (< 0), without wrapping +11 ms early. */
    int32_t x = (int32_t)w - aim;
    int missed = p->race_far ? (int32_t)w > T - (int32_t)RK_BEAM_AFTER_US - 500 : x > (T * 6) / 10;
    int32_t lead = missed ? ((int32_t)w - T) : (int32_t)w;
    if (!p->cur_has_obs || lead < p->cur_min_lead) {
        p->cur_min_lead = lead;
        p->cur_has_obs = 1;
    }
    return lead;
}

/* Mark a field that missed a active write deadline so sustained drift is seen by the window,
 * while isolated 1-2 field hiccups are filtered out by `least[2]`. */
static inline void rk_beam_pacer_note_late_field(struct rk_beam_pacer *p, int32_t late_lead_us)
{
    p->cur_late = 1u;
    if (!p->cur_has_obs || late_lead_us < p->cur_min_lead) {
        p->cur_min_lead = late_lead_us;
        p->cur_has_obs = 1;
    }
}

/* PhaseLock only: the largest lead that is raced. Any lead works between the previous scan of a
 * row and the next, and a large one still beats a whole field by up to a refresh; the pull then
 * shortens it while racing. A stripe must start RK_BEAM_AFTER_US after that scan passed its rows
 * (~0.6 ms), and one USB block spreads the leads of a field over ~1.1 ms. When the camera's clock
 * takes most of the trim, getting down from there would take minutes: then under half a period, so
 * that the short way is down. A front already racing is never given up for that. */
static inline int32_t rk_safe_max_lead(const struct rk_beam_pacer *p, int32_t period)
{
    int32_t most = p->phase_aligned || rk_beam_pll_most(p) - p->pll_fit_ppm >= 40.0
        ? period - (int32_t)RK_BEAM_AFTER_US - 2000 : period / 2 + p->aim_lead_us - 600;
    return p->phase_aligned ? most + 350 : most;
}

/* PhaseLock only: unwrap the last twelve field minima around the newest
 * sample and reject two slow outliers. Advance the window by four fields. */
static inline int rk_safe_window(struct rk_beam_pacer *p, int32_t period)
{
    if (!p->cur_has_obs || period <= 0) return 0;
    int32_t last = p->cur_min_lead;
    p->window_leads[p->window_count++] = last;
    p->window_lates += !!p->cur_late;
    rk_beam_pacer_begin_field(p);
    if (p->window_count < 12u) return 0;
    int32_t sorted[12];
    for (unsigned i = 0; i < 12u; ++i) {
        int32_t x = p->window_leads[i];
        if (x - last > period / 2) x -= period;
        if (x - last < -period / 2) x += period;
        unsigned j = i;
        while (j && sorted[j - 1] > x) {
            sorted[j] = sorted[j - 1];
            --j;
        }
        sorted[j] = x;
    }
    for (unsigned i = 0; i < 8u; ++i) p->window_leads[i] = p->window_leads[i + 4];
    p->window_count = 8;
    p->last_third_lead = sorted[2];
    p->last_mid_lead = sorted[6];
    /* One or two late fields in twelve are hiccups: they cost their own rows, not a larger margin
     * for every field after them. The third-lowest lead says when it is more than that. */
    if (p->window_lates && p->phase_aligned && sorted[2] < (int32_t)rk_beam_write_guard(p)) {
        rk_beam_pacer_set_aim(p, p->aim_lead_us + RK_BEAM_ADAPT_UP_STEP);
        p->clean_windows = 0;
    } else if (++p->clean_windows >= 45u) {
        int32_t aim = p->aim_lead_us - RK_BEAM_ADAPT_DOWN_STEP;
        rk_beam_pacer_set_aim(p, aim < rk_beam_base_aim(p) ? rk_beam_base_aim(p) : aim);
        p->clean_windows = 0;
    }
    p->window_lates = 0;
    int32_t lo = p->phase_aligned ? (int32_t)rk_beam_write_guard(p) : rk_beam_acquire_min(p);
    int32_t hi = rk_safe_max_lead(p, period);
    /* A cluster of late fields is no lost phase while the middle of the window is in place. */
    p->phase_aligned = (sorted[2] >= lo && sorted[2] <= hi) ||
                       (p->phase_aligned && sorted[6] >= lo && sorted[6] <= hi);
    return 1;
}

/* Signed stopping distance in us. Relative speed is ppm (= us/s).
 * Include age of the 12-field estimator and half the four-field update step. */
static inline double rk_safe_predict(struct rk_beam_pacer *p, int32_t period, double actual)
{
    double e = (double)p->last_third_lead - p->aim_lead_us;
    /* While racing the way down from a large lead stays clear of the scan; the way up does not. */
    if (!p->phase_aligned && e > period * 0.5) e -= period;
    if (e < -period * 0.5) e += period;
    /* At half a period both directions are equivalent. Keep an existing
     * pull through modest timestamp jitter instead of reversing every update. */
    if (!p->phase_aligned && rk_beam_absd(e) > period * 0.5 - 200.0) {
        if (p->pll_trim_ppm > 0 && e < 0) e += period;
        else if (p->pll_trim_ppm < 0 && e > 0) e -= period;
    }
    /* The shortest arc can be slower when camera tracking uses much of
     * the available trim. Only take the long arc during whole-field
     * acquisition, and only if both eligibility and settling improve. */
    double forward = e < 0 ? e + period : e;
    double reverse = period - forward;
    const double most = rk_beam_pll_most(p);
    double faster = most - p->pll_fit_ppm;
    double slower = most + p->pll_fit_ppm;
    if (p->phase_aligned || forward <= 900 || reverse <= 900) {
        p->acquisition_dir = 0;
    } else {
        double ahead = forward - (rk_safe_max_lead(p, period) - p->aim_lead_us);
        double back = reverse - (p->aim_lead_us - rk_beam_acquire_min(p));
        /* Cross products also cover zero headroom. Allow a second
         * for slew and estimation uncertainty before changing route. */
        double slack = faster * slower;
        if (!p->acquisition_dir) p->acquisition_dir = e > 0 ? 1 : -1;
        if (ahead * slower + slack < back * faster &&
            (forward - 200) * slower + slack < (reverse - 200) * faster)
            p->acquisition_dir = 1;
        if (back * faster + slack < ahead * slower &&
            (reverse - 200) * faster + slack < (forward - 200) * slower)
            p->acquisition_dir = -1;
        if (p->acquisition_dir > 0 && faster > 0) e = forward;
        if (p->acquisition_dir < 0 && slower > 0) e = -reverse;
    }
    double v = actual - p->pll_fit_ppm;
    double stop = v * (period * 1.0e-6) * (rk_beam_absd(v) / (2.0 * RK_BEAM_PLL_STEP_PPM) + 7.5);
    double residual = e - stop;
    double pull = rk_beam_absd(residual) <= 75.0 ? 0.0 :
                  2.0 * (residual + (residual < 0 ? 75.0 : -75.0));
    double cmd = p->pll_fit_ppm + pull;
    return cmd > most ? most : cmd < -most ? -most : cmd;
}

/* One-shot scheduling only. Unsigned subtraction tolerates timestamp wrap. */
static inline uint32_t rk_safe_start_wait(uint32_t now, uint32_t ready, uint32_t ns,
                                          unsigned height, uint32_t rows, uint32_t delay, uint32_t aim_us)
{
    uint32_t period = (ns + 500u) / 1000u;
    if (!rows || !ready || (height != 240u && height != 288u) ||
        (height == 240u ? (period < 16590u || period > 16780u)
                        : (period < 19900u || period > 20100u))) return 0;
    uint32_t age = now - ready;
    if (age > 2u * period) return 0;
    uint32_t blank = RK_BEAM_BLANK_ROWS * period / rows;
    return (3u * period + aim_us - blank - age - delay % period) % period;
}

/* Commit a field observation into the pacing window (FastLock init_window during acquisition,
 * full 30-field window once aligned). Returns 1 when a window completed. */
static inline int rk_beam_pacer_finish_field(struct rk_beam_pacer *p, uint32_t period_us)
{
    if (!p->cur_has_obs || !period_us || p->need_phase_sync || p->fallback_whole) {
        p->cur_has_obs = 0;
        p->cur_late = 0u;
        p->cur_min_lead = INT32_MAX;
        return 0;
    }
    unsigned win_n = (!p->phase_aligned && p->init_window >= 4u && p->init_window <= RK_BEAM_WINDOW_FIELDS)
                         ? p->init_window : RK_BEAM_WINDOW_FIELDS;
    p->window_leads[p->window_count++] = p->cur_min_lead;
    if (p->cur_late) p->window_lates++;
    p->cur_has_obs = 0;
    p->cur_late = 0u;
    p->cur_min_lead = INT32_MAX;
    if (p->window_count < win_n) return 0;
    p->window_count = 0u;
    uint32_t window_lates = p->window_lates;
    p->window_lates = 0u;

    int32_t T = (int32_t)period_us;
    int32_t last = p->window_leads[win_n - 1u];
    int32_t sorted[RK_BEAM_WINDOW_FIELDS];
    for (unsigned i = 0; i < win_n; i++) {
        int32_t x = p->window_leads[i];
        if (!p->phase_aligned) {
            /* Unwrap around `last` so free-running pre-lock phases near the wrap seam cluster cleanly */
            int32_t d = x - last;
            while (d > T / 2) d -= T;
            while (d < -T / 2) d += T;
            x = last + d;
        }
        unsigned k = i;
        while (k > 0u && sorted[k - 1u] > x) {
            sorted[k] = sorted[k - 1u];
            k--;
        }
        sorted[k] = x;
    }

    /* Ignore up to 2 hiccups in >=12-field mode, or 1 hiccup in 8..11-field mode */
    unsigned pick = (win_n >= 12u) ? 2u : (win_n >= 8u ? 1u : 0u);
    int32_t third = sorted[pick];
    int32_t mid = sorted[win_n / 2u];
    p->last_third_lead = third;
    p->last_mid_lead = mid;

    int32_t aim = p->aim_lead_us > 0 ? p->aim_lead_us : RK_BEAM_AIM_LEAD_US;
    int64_t shift = ((int64_t)aim - (int64_t)third) % (int64_t)T;
    if (shift < 0) shift += (int64_t)T;

    if (!p->phase_aligned) {
        int32_t mod_third = third % T;
        if (mod_third < 0) mod_third += T;
        if (mod_third > (T * 13) / 20) mod_third -= T;
        p->last_third_lead = mod_third;
        if (mod_third >= RK_BEAM_INIT_OK_MIN_US && mod_third <= RK_BEAM_INIT_OK_MAX_US) {
            p->phase_aligned = 1u;
            p->bad_windows = 0u;
            p->clean_windows = 0u;
            if (p->pll_locked) {
                double t = p->pll_fit_ppm + p->pll_learnt_ppm;
                if (t > RK_BEAM_PLL_MOST_PPM) t = RK_BEAM_PLL_MOST_PPM;
                else if (t < -RK_BEAM_PLL_MOST_PPM) t = -RK_BEAM_PLL_MOST_PPM;
                p->pll_trim_ppm = t;
            }
            return 1;
        }
        p->phase_shift_us = (uint32_t)shift;
        p->need_phase_sync = 1u;
        return 1;
    }

    /* Adaptive elastic margin: widen promptly on jitter/late stripes, ease down only after
     * sustained glitch-free windows so panel re-syncs stay rare without sacrificing latency. */
    if (window_lates > 0u || third < RK_BEAM_AIM_MIN_US) {
        p->clean_windows = 0u;
        rk_beam_pacer_set_aim(p, aim + RK_BEAM_ADAPT_UP_STEP);
    } else if (third >= RK_BEAM_HEALTHY_MIN_US && third <= RK_BEAM_HEALTHY_MAX_US) {
        if (++p->clean_windows >= RK_BEAM_ADAPT_DOWN_WINDOWS) {
            p->clean_windows = 0u;
            rk_beam_pacer_set_aim(p, aim - RK_BEAM_ADAPT_DOWN_STEP);
        }
    } else {
        p->clean_windows = 0u;
    }
    aim = p->aim_lead_us > 0 ? p->aim_lead_us : RK_BEAM_AIM_LEAD_US;

    /* Hardware PLL genlock control (tinkerglass pace_follow): steer media0_pll fractional F
     * continuously so the panel tracks the camera crystal & warm-up with zero black blinks. */
    if (p->pll_locked) {
        p->pll_gap_us += ((double)(mid - third) - p->pll_gap_us) / RK_BEAM_PLL_GAP_ALPHA;
        double e = (double)mid - p->pll_gap_us - (double)aim;
        double e_clamped = e > RK_BEAM_PLL_CLOSE_US ? RK_BEAM_PLL_CLOSE_US
                         : (e < -RK_BEAM_PLL_CLOSE_US ? -RK_BEAM_PLL_CLOSE_US : e);
        double learnt = p->pll_learnt_ppm +
                        RK_BEAM_PLL_LEARN * e_clamped * (double)win_n * ((double)period_us * 1.0e-6);
        double trim = p->pll_fit_ppm + learnt + RK_BEAM_PLL_PULL * e;
        if (rk_beam_absd(trim) < RK_BEAM_PLL_MOST_PPM || (trim > 0.0 ? e_clamped < 0.0 : e_clamped > 0.0))
            p->pll_learnt_ppm = learnt;
        if (trim > RK_BEAM_PLL_MOST_PPM) trim = RK_BEAM_PLL_MOST_PPM;
        else if (trim < -RK_BEAM_PLL_MOST_PPM) trim = -RK_BEAM_PLL_MOST_PPM;
        p->pll_trim_ppm = trim;
    }

    if (third >= RK_BEAM_HEALTHY_MIN_US && third <= RK_BEAM_PLL_RESYNC_MAX_US) {
        p->bad_windows = 0u;
        p->good_windows++;
        if (p->good_windows >= RK_BEAM_LONG_WINDOWS)
            p->syncs_used = 0u;
        return 1;
    }

    p->bad_windows++;
    if (p->bad_windows < (third > RK_BEAM_HEALTHY_MAX_US ? 2u : RK_BEAM_BAD_WINDOWS_MAX)) return 1;
    p->bad_windows = 0u;

    /* Within [-800 .. +RK_BEAM_PLL_RESYNC_MAX_US] (4.8 ms) media0_pll smoothly walks phase
     * back within seconds without blinking the panel. Larger (+5..+10 ms) offsets would
     * take 50-100s at 100 ppm, so re-align once cleanly via phase_sync. */
    if (p->pll_locked && third > -800 && third <= RK_BEAM_PLL_RESYNC_MAX_US) return 1;

    if (p->syncs_used < RK_BEAM_MAX_PANEL_SYNCS) {
        aim = p->aim_lead_us > 0 ? p->aim_lead_us : RK_BEAM_AIM_LEAD_US;
        shift = ((int64_t)aim - (int64_t)third) % (int64_t)T;
        if (shift < 0) shift += (int64_t)T;
        p->phase_shift_us = (uint32_t)shift;
        p->need_phase_sync = 1u;
        p->phase_aligned = 0u;
    } else {
        p->fallback_whole = 1u;
    }
    return 1;
}

static inline void rk_beam_pacer_mark_synced(struct rk_beam_pacer *p)
{
    p->need_phase_sync = 0u;
    p->phase_aligned = 1u;
    p->syncs_used++;
    p->window_count = 0u;
    p->bad_windows = 0u;
    p->good_windows = 0u;
    p->window_lates = 0u;
    p->clean_windows = 0u;
    p->cur_has_obs = 0;
    p->cur_late = 0u;
    p->cur_min_lead = INT32_MAX;
    if (p->pll_locked) {
        double t = p->pll_fit_ppm + p->pll_learnt_ppm;
        if (t > RK_BEAM_PLL_MOST_PPM) t = RK_BEAM_PLL_MOST_PPM;
        else if (t < -RK_BEAM_PLL_MOST_PPM) t = -RK_BEAM_PLL_MOST_PPM;
        p->pll_trim_ppm = t;
    }
}

#endif
