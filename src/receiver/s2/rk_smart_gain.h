/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Raven SmartGain — fast predictive block-driven AGC for Sparrow2 8-bit IQ8X4.
 *
 * Conceptual inspiration: C5VRX KEEL-1 (github.com/Twotoz/C5VRX main/gain.c, main/gain.h):
 * time-indexed peak memory, bounded predictive steps toward calibrated headroom, attack
 * memory/heat to suppress boundary hunting, and fast sustained-low reacquisition.
 * All thresholds, 8-bit IQ8X4 clipping limits, and timing constants are Raven-native
 * (16*log2 amplitude codes at 0.376 dB/code, 2 dB RFIC steps, 15.36 MS/s FM_S8 blocks).
 *
 * Pure header: compiles on both the Sparrow2 ARM968 hook and host PC tests. */
#ifndef RK_SMART_GAIN_H
#define RK_SMART_GAIN_H
#include <stdint.h>

#define RK_SG_STEP_DB        2           /* RFIC gain table step (dB) */
#define RK_SG_STEPS          44u         /* gain table entries: 0 = highest gain */
#define RK_SG_CODES_PER_STEP 5u          /* ~2.0 dB / 0.376 dB/code */

/* Block level codes (16 log2 amplitude on the ring's 16-bit scale, 0.376 dB/code) */
#define RK_SG_HARD           169u        /* chip limit (~1600): immediate emergency attack */
#define RK_SG_TOP            167u        /* ~1390: immediate predictive attack */
#define RK_SG_HIGH           164u        /* ~1200: gentle attack after RK_SG_HIGH_N */
#define RK_SG_AIM            158u        /* ~950: target headroom (~4.1 dB below chip limit) */
#define RK_SG_LOW            153u        /* ~760: deadband floor (4.1 dB deadband [153..164]) */

/* Real 8-bit IQ8X4 clipping thresholds (signed int8_t samples in [-128, +127]) */
#define RK_SG_PEAK_HARD      126u        /* hitting 8-bit rail (+-126..128) */
#define RK_SG_PEAK_TOP       120u        /* near 8-bit rail (~95% full-scale) */
#define RK_SG_CLIP_HARD      3u          /* >= 3 clipped probes -> emergency attack */
#define RK_SG_CLIP_TOP       1u          /* >= 1 clipped probe -> fast attack */

/* Bounded step limits per write */
#define RK_SG_MIN_HARD_DOWN  6           /* >= 12 dB down on hard clip (compressed amplitude) */
#define RK_SG_MIN_TOP_DOWN   3           /* >= 6 dB down on near-rail clip */
#define RK_SG_MAX_DOWN       14          /* <= 28 dB down in one write */
#define RK_SG_MAX_UP         11          /* <= +22 dB up in one write (SNEL herstel!) */

/* Timing windows (in 15.36 MS/s input samples) */
#define RK_SG_HIGH_N         16384u      /* ~1.07 ms sustained high before gentle step down */
#define RK_SG_RELEASE_N      24000u      /* ~1.56 ms sustained low before first predictive step up */
#define RK_SG_UP_N           8192u       /* ~0.53 ms between subsequent steps up while still low */
#define RK_SG_HEAT_WIN_N     180000u     /* ~11.7 ms: attack after a rise marks that row hot */
#define RK_SG_HEAT_DECAY_N   1400000u    /* ~91 ms per unit of heat decay at exact boundary */
#define RK_SG_HEAT_MAX       2u          /* boundary hold ceiling (overridden at >1.5 dB drop) */
#define RK_SG_HEAT_BREAK     4u          /* ~1.5 dB below RK_SG_LOW overrides heat immediately */
#define RK_SG_DEEP_LOW       105u        /* >20 dB below AIM: severe drop bypasses 12.8 ms peak memory */
#define RK_SG_PEAK_BUCKETS   8u          /* 8 x 1.6 ms = 12.8 ms time-indexed peak window */
#define RK_SG_PEAK_BUCKET_N  24576u      /* 1.6 ms per bucket at 15.36 MS/s */

struct rk_smartgain {
    int32_t  d;                          /* steps down from window start (lower = higher gain) */
    int32_t  min, max;                   /* table limits */
    uint32_t high, low, deep_low;        /* sustained high/low/severe-drop sample counters */
    uint32_t settle;                     /* optional settling samples to ignore */
    uint32_t since_up;                   /* samples elapsed since last gain increase */
    uint32_t heat_decay;                 /* samples elapsed toward next heat decay */
    uint32_t sample_pos;                 /* monotonic sample clock for time-indexed peak buckets */
    uint32_t peak_bucket;                /* active bucket index (sample_pos / RK_SG_PEAK_BUCKET_N) */
    int32_t  hot_d;                      /* recently overloaded gain step after a rise */
    uint8_t  heat;                       /* attack-memory penalty [0..RK_SG_HEAT_MAX] */
    uint8_t  peak_valid;                 /* 1 once at least one block has populated peak[] */
    uint8_t  peak[RK_SG_PEAK_BUCKETS];   /* max block level code per ~1.07 ms time bucket */
};

static inline void rk_smartgain_init(struct rk_smartgain *g, int32_t min, int32_t max)
{
    g->d = 0;
    g->min = min;
    g->max = max;
    g->high = 0u;
    g->low = 0u;
    g->deep_low = 0u;
    g->settle = 0u;
    g->since_up = RK_SG_HEAT_WIN_N;
    g->heat_decay = 0u;
    g->sample_pos = 0u;
    g->peak_bucket = 0u;
    g->hot_d = min - 1;
    g->heat = 0u;
    g->peak_valid = 0u;
    for (uint32_t i = 0; i < RK_SG_PEAK_BUCKETS; i++) g->peak[i] = 0u;
}

static inline void rk_smartgain_settle(struct rk_smartgain *g, uint32_t samples)
{
    g->settle = samples;
}

/* Rebase stored peak memory when gain changes by `by` steps (positive = less gain). */
static inline void rk_smartgain_rebase_peaks(struct rk_smartgain *g, int32_t by)
{
    int32_t delta = -by * (int32_t)RK_SG_CODES_PER_STEP;
    for (uint32_t i = 0; i < RK_SG_PEAK_BUCKETS; i++) {
        if (!g->peak[i]) continue;
        int32_t v = (int32_t)g->peak[i] + delta;
        g->peak[i] = (uint8_t)(v < 1 ? 1 : v > 255 ? 255 : v);
    }
}

/* One decision engine, transport-specific timing/step constraints only. The block
 * transport uses native SmartGain; the slower window transport must avoid repeated
 * changes before confirmed samples have settled. */
struct rk_smartgain_policy {
    uint32_t high_n, release_n, up_n;
    int32_t max_down, max_up;
};

static inline uint32_t rk_smartgain_add_sat(uint32_t x, uint32_t y)
{
    return x > UINT32_MAX - y ? UINT32_MAX : x + y;
}

/* Process one settled block of n samples at level code lv and real 8-bit ADC clip telemetry.
 * Returns steps to change by (positive: less gain, negative: more gain), already added to g->d. */
static inline int32_t rk_smartgain_block_policy(struct rk_smartgain *g, uint32_t n, uint32_t lv,
                                                uint32_t clip_cnt, uint32_t peak_mag,
                                                const struct rk_smartgain_policy *policy)
{
    if (g->settle > 0u) {
        g->settle = g->settle > n ? g->settle - n : 0u;
        return 0;
    }

    const int real_hard = (lv >= RK_SG_HARD) || (clip_cnt >= RK_SG_CLIP_HARD) || (peak_mag >= RK_SG_PEAK_HARD);
    const int real_top  = (lv >= RK_SG_TOP)  || (clip_cnt >= RK_SG_CLIP_TOP)  || (peak_mag >= RK_SG_PEAK_TOP);

    /* Update time-indexed peak memory and find recent peak (O(RK_SG_PEAK_BUCKETS)). */
    uint8_t lv8 = (uint8_t)(lv > 255u ? 255u : lv);
    if (real_hard && lv8 < RK_SG_HARD) lv8 = (uint8_t)RK_SG_HARD;
    else if (real_top && lv8 < RK_SG_TOP) lv8 = (uint8_t)RK_SG_TOP;
    if (lv8 == 0u) lv8 = 1u;
    g->sample_pos += n;
    uint32_t bucket = g->sample_pos / RK_SG_PEAK_BUCKET_N;
    if (!g->peak_valid) {
        g->peak_bucket = bucket;
        g->peak_valid = 1u;
    } else if (bucket != g->peak_bucket) {
        uint32_t step = bucket - g->peak_bucket;
        if (step >= RK_SG_PEAK_BUCKETS) {
            for (uint32_t i = 0; i < RK_SG_PEAK_BUCKETS; i++) g->peak[i] = 0u;
        } else {
            for (uint32_t s = 1u; s <= step; s++)
                g->peak[(g->peak_bucket + s) % RK_SG_PEAK_BUCKETS] = 0u;
        }
        g->peak_bucket = bucket;
    }
    uint32_t bi = bucket % RK_SG_PEAK_BUCKETS;
    if (lv8 > g->peak[bi]) g->peak[bi] = lv8;
    uint32_t recent_peak = 0u;
    for (uint32_t i = 0; i < RK_SG_PEAK_BUCKETS; i++) {
        if (g->peak[i] > recent_peak) recent_peak = g->peak[i];
    }

    /* Advance timers (saturating). */
    if (g->since_up < RK_SG_HEAT_WIN_N) {
        g->since_up = n >= RK_SG_HEAT_WIN_N - g->since_up ? RK_SG_HEAT_WIN_N : g->since_up + n;
    }
    if (g->heat > 0u && !real_top) {
        g->heat_decay = rk_smartgain_add_sat(g->heat_decay, n);
        if (g->heat_decay >= RK_SG_HEAT_DECAY_N) {
            g->heat--;
            g->heat_decay = 0u;
        }
    }

    /* High / low evidence with sparse-outlier tolerance on non-clipping blocks. */
    if (lv >= RK_SG_HIGH || real_top) {
        g->high = rk_smartgain_add_sat(g->high, n);
        g->low = 0u;
        g->deep_low = 0u;
    } else {
        g->high = 0u;
        if (lv < RK_SG_DEEP_LOW) g->deep_low = rk_smartgain_add_sat(g->deep_low, n);
        else g->deep_low = 0u;
        if (lv < RK_SG_LOW) g->low = rk_smartgain_add_sat(g->low, n);
        else if (lv < RK_SG_AIM) g->low = g->low > (n >> 1) ? g->low - (n >> 1) : 0u;
        else g->low >>= 1;
    }

    int32_t by = 0;
    const int deep_drop = (g->deep_low >= policy->release_n);
    const uint32_t eff_peak = deep_drop ? lv : recent_peak;
    if (real_hard) {
        int32_t pred = lv > RK_SG_AIM ? (int32_t)(((lv - RK_SG_AIM) * 3u + 15u) >> 4) : RK_SG_MIN_HARD_DOWN;
        by = pred < RK_SG_MIN_HARD_DOWN ? RK_SG_MIN_HARD_DOWN : pred;
        if (by > policy->max_down) by = policy->max_down;
    } else if (real_top) {
        int32_t pred = lv > RK_SG_AIM ? (int32_t)(((lv - RK_SG_AIM) * 3u + 15u) >> 4) : RK_SG_MIN_TOP_DOWN;
        by = pred < RK_SG_MIN_TOP_DOWN ? RK_SG_MIN_TOP_DOWN : pred;
        if (by > policy->max_down) by = policy->max_down;
    } else if (g->high >= policy->high_n) {
        int32_t pred = lv > RK_SG_AIM ? (int32_t)(((lv - RK_SG_AIM) * 3u + 15u) >> 4) : 1;
        by = pred < 1 ? 1 : (pred > 2 ? 2 : pred);
    } else if (g->low >= policy->release_n && (deep_drop || recent_peak < RK_SG_LOW)) {
        /* Sustained low confirmed by peak memory (or severe >20 dB drop): bounded predictive step up. */
        uint32_t under = RK_SG_AIM > eff_peak ? RK_SG_AIM - eff_peak : 1u;
        int32_t up = (int32_t)((under * 3u + 4u) >> 4);
        if (up < 1) up = 1;
        if (up > policy->max_up) up = policy->max_up;
        int32_t target_d = g->d - up;

        /* Attack-memory guard: avoid immediate return to a row that just overloaded after a rise,
         * unless convincing weaker input (>1.5 dB below RK_SG_LOW) proves a real level drop. */
        if (g->heat > 0u && target_d <= g->hot_d) {
            if (eff_peak + RK_SG_HEAT_BREAK < RK_SG_LOW) {
                g->heat = 0u;
                g->heat_decay = 0u;
            } else {
                target_d = g->hot_d + 1;
            }
        }
        if (target_d < g->d) {
            by = target_d - g->d;
            g->low = policy->release_n > policy->up_n ? policy->release_n - policy->up_n : 0u;
            if (deep_drop) g->deep_low = g->low;
        }
    }

    /* Clamp to valid RFIC gain table bounds. */
    if (g->d + by > g->max) by = g->max - g->d;
    if (g->d + by < g->min) by = g->min - g->d;

    if (by > 0) {
        /* Record attack memory if we overloaded shortly after a gain increase. */
        if (g->since_up < RK_SG_HEAT_WIN_N) {
            if (g->heat == 0u || g->d > g->hot_d) g->hot_d = g->d;
            g->heat = (uint8_t)(g->heat + 2u > RK_SG_HEAT_MAX ? RK_SG_HEAT_MAX : g->heat + 2u);
            g->heat_decay = 0u;
        }
        g->high = 0u;
        g->low = 0u;
        g->deep_low = 0u;
    } else if (by < 0) {
        g->since_up = 0u;
    }

    if (by != 0) {
        g->d += by;
        rk_smartgain_rebase_peaks(g, by);
    }
    return by;
}

static inline int32_t rk_smartgain_block_ex(struct rk_smartgain *g, uint32_t n, uint32_t lv,
                                            uint32_t clip_cnt, uint32_t peak_mag)
{
    const struct rk_smartgain_policy block = {
        RK_SG_HIGH_N, RK_SG_RELEASE_N, RK_SG_UP_N, RK_SG_MAX_DOWN, RK_SG_MAX_UP
    };
    return rk_smartgain_block_policy(g, n, lv, clip_cnt, peak_mag, &block);
}

/* Application-side slow-window adapter. It accepts confirmed applied gain in dB,
 * never writes hardware and never assumes a requested change was applied.
 * Negative/positive directions and limits share the same SmartGain policy. */
struct rk_smartagc_window {
    struct rk_smartgain control;
    int initialized, anchor_db, confirmed_db, expected_db;
};

static inline void rk_smartagc_window_init(struct rk_smartagc_window *s)
{
    *s = (struct rk_smartagc_window){0};
}

static inline int rk_smartagc_window_update(struct rk_smartagc_window *s, uint32_t n, uint32_t lv,
                                             uint32_t clip_cnt, int actual_db,
                                             int min_db, int max_db, uint32_t sample_rate)
{
    if (!n || !sample_rate || min_db > actual_db || actual_db > max_db) return actual_db;
    const uint32_t settle_n = sample_rate / 25u; /* 40 ms slow transport holdoff */
    if (!s->initialized || actual_db != s->expected_db) {
        const int reset = s->initialized;
        rk_smartgain_init(&s->control, -(max_db - actual_db) / RK_SG_STEP_DB,
                                       (actual_db - min_db) / RK_SG_STEP_DB);
        s->initialized = 1;
        s->anchor_db = s->confirmed_db = s->expected_db = actual_db;
        if (reset) rk_smartgain_settle(&s->control, settle_n);
    } else if (actual_db != s->confirmed_db) {
        /* Only age samples after the requested gain is actually confirmed. */
        s->confirmed_db = actual_db;
        rk_smartgain_settle(&s->control, settle_n);
    }
    const struct rk_smartgain_policy window = {
        sample_rate / 80u, sample_rate / 16u, sample_rate / 80u, 6, 2
    };
    int32_t step = rk_smartgain_block_policy(&s->control, n, lv, clip_cnt, 0u, &window);
    if (!step) return actual_db;
    int target = s->anchor_db - s->control.d * RK_SG_STEP_DB;
    s->expected_db = target;
    return target;
}

static inline int32_t rk_smartgain_block(struct rk_smartgain *g, uint32_t n, uint32_t lv)
{
    return rk_smartgain_block_ex(g, n, lv, 0u, 0u);
}

#endif
