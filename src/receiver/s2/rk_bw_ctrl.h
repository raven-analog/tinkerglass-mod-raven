/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * rk_bw_ctrl.h — RF bandwidth & 10 MHz Rescue fallback state machine for QuadFusion.
 *
 * Keeps RF bandwidth selection (10 MHz vs 20 MHz vs Auto-Rescue fallback) separable from
 * CVBS picture filtering so each can be benchmarked and qualified independently.
 */
#ifndef RK_BW_CTRL_H
#define RK_BW_CTRL_H

#include <stdint.h>

enum {
    RK_BW_CODE_10M = 4u,
    RK_BW_CODE_20M = 5u,
};

enum {
    RK_BW_MODE_10M  = 0, /* Manual 10 MHz Rescue (default until 20 MHz is HW-qualified) */
    RK_BW_MODE_20M  = 1, /* Manual 20 MHz (qualified profiles only; 10 MHz otherwise) */
    RK_BW_MODE_AUTO = 2, /* 20 MHz with hysteresis/dwell fallback to 10 MHz Rescue */
};

#define RK_BW_FALLBACK_DBM        (-92)   /* switch 20 -> 10 MHz after sustained weak/unlocked RF */
#define RK_BW_RECOVER_DBM         (-80)   /* 12 dB hysteresis before returning 10 -> 20 MHz */
#define RK_BW_MIN_DWELL_20M_MS    2000u   /* minimum time in 20 MHz before signal-based fallback */
#define RK_BW_FALLBACK_SIGNAL_MS  2000u   /* continuous poor signal required to fall back */
#define RK_BW_MIN_DWELL_10M_MS    8000u   /* minimum Rescue dwell before recovery to 20 MHz */
#define RK_BW_RECOVER_GOOD_MS     5000u   /* continuous strong/clean link required to recover */
#define RK_BW_OVERRUN_STREAK_MAX  3u      /* consecutive errored intervals -> fallback */
#define RK_BW_OVERRUN_TRIPS_LATCH 3u      /* max throughput fallback trips before session latch */

struct rk_bw_ctrl {
    int mode;                /* RK_BW_MODE_* */
    int bw20_cap;            /* hardware/profile advertises RK_FM_CAP_BW20 */
    uint32_t cur_bw;         /* active RK_BW_CODE_10M or RK_BW_CODE_20M */
    uint64_t switched_ms;    /* timestamp of last transition into cur_bw */
    uint64_t bad_since_ms;   /* start of continuous weak/unlocked condition in 20 MHz */
    uint64_t good_since_ms;  /* start of continuous strong/clean condition in 10 MHz */
    uint32_t err_streak;     /* consecutive intervals with drops/overruns/errors */
    uint32_t trips;          /* total auto-fallback count this session */
    uint32_t overrun_trips;  /* throughput-triggered fallback count */
    int latched_rescue;      /* stay in 10 MHz Rescue after repeated overrun trips */
};

static inline const char *rk_bw_mode_name(int mode)
{
    return mode == RK_BW_MODE_20M ? "20" : mode == RK_BW_MODE_AUTO ? "auto" : "10";
}

static inline uint32_t rk_bw_ctrl_target(const struct rk_bw_ctrl *c)
{
    if (!c->bw20_cap || c->mode == RK_BW_MODE_10M) return RK_BW_CODE_10M;
    if (c->mode == RK_BW_MODE_20M) return RK_BW_CODE_20M;
    return c->cur_bw == RK_BW_CODE_20M ? RK_BW_CODE_20M : RK_BW_CODE_10M;
}

static inline void rk_bw_ctrl_init(struct rk_bw_ctrl *c, int mode, int bw20_cap, uint64_t now_ms)
{
    *c = (struct rk_bw_ctrl){0};
    c->mode = (mode >= RK_BW_MODE_10M && mode <= RK_BW_MODE_AUTO) ? mode : RK_BW_MODE_10M;
    c->bw20_cap = bw20_cap ? 1 : 0;
    c->cur_bw = (c->bw20_cap && c->mode != RK_BW_MODE_10M) ? RK_BW_CODE_20M : RK_BW_CODE_10M;
    c->switched_ms = now_ms;
}

static inline uint32_t rk_bw_ctrl_set_mode(struct rk_bw_ctrl *c, int mode, int bw20_cap, uint64_t now_ms)
{
    c->mode = (mode >= RK_BW_MODE_10M && mode <= RK_BW_MODE_AUTO) ? mode : RK_BW_MODE_10M;
    c->bw20_cap = bw20_cap ? 1 : 0;
    c->bad_since_ms = 0u;
    c->good_since_ms = 0u;
    c->err_streak = 0u;
    c->latched_rescue = 0;
    uint32_t next = (!c->bw20_cap || c->mode == RK_BW_MODE_10M) ? RK_BW_CODE_10M : RK_BW_CODE_20M;
    if (next != c->cur_bw) {
        c->cur_bw = next;
        c->switched_ms = now_ms;
    }
    return c->cur_bw;
}

/* A channel retune refreshes capability, not the user's selected mode. Discard old
 * RF observations, but retain dwell, trip accounting and the throughput latch. Auto
 * remains narrow until its recovery criteria are satisfied if it was in Rescue. */
static inline uint32_t rk_bw_ctrl_refresh_cap(struct rk_bw_ctrl *c, int bw20_cap,
                                               uint64_t now_ms)
{
    c->bw20_cap = bw20_cap ? 1 : 0;
    c->bad_since_ms = 0u;
    c->good_since_ms = 0u;
    c->err_streak = 0u;
    uint32_t next = RK_BW_CODE_10M;
    if (c->bw20_cap && c->mode == RK_BW_MODE_20M) next = RK_BW_CODE_20M;
    else if (c->bw20_cap && c->mode == RK_BW_MODE_AUTO && !c->latched_rescue &&
             c->cur_bw == RK_BW_CODE_20M) next = RK_BW_CODE_20M;
    if (next != c->cur_bw) {
        c->cur_bw = next;
        c->switched_ms = now_ms;
    }
    return c->cur_bw;
}

/* Advance auto-rescue hysteresis on each ~1 s status interval and return active target BW code. */
static inline uint32_t rk_bw_ctrl_tick(struct rk_bw_ctrl *c, uint64_t now_ms,
                                       int locked, int dbm,
                                       uint32_t drops, uint32_t gap_overruns, uint32_t req_errs)
{
    if (!c->bw20_cap || c->mode == RK_BW_MODE_10M) {
        c->cur_bw = RK_BW_CODE_10M;
        c->bad_since_ms = c->good_since_ms = 0u;
        c->err_streak = 0u;
        return RK_BW_CODE_10M;
    }
    if (c->mode == RK_BW_MODE_20M) {
        c->cur_bw = RK_BW_CODE_20M;
        c->bad_since_ms = c->good_since_ms = 0u;
        c->err_streak = 0u;
        return RK_BW_CODE_20M;
    }

    const int has_err = (drops > 0u || gap_overruns > 0u || req_errs > 0u);
    if (c->cur_bw == RK_BW_CODE_20M) {
        c->good_since_ms = 0u;
        c->err_streak = has_err ? (c->err_streak + 1u) : 0u;
        const int poor = (!locked || dbm <= RK_BW_FALLBACK_DBM);
        if (poor) {
            if (!c->bad_since_ms) c->bad_since_ms = now_ms;
        } else {
            c->bad_since_ms = 0u;
        }

        const uint64_t dwell = now_ms >= c->switched_ms ? (now_ms - c->switched_ms) : 0u;
        const int trip_err = c->err_streak >= RK_BW_OVERRUN_STREAK_MAX;
        const int trip_sig = dwell >= RK_BW_MIN_DWELL_20M_MS &&
                             c->bad_since_ms && now_ms >= c->bad_since_ms &&
                             (now_ms - c->bad_since_ms) >= RK_BW_FALLBACK_SIGNAL_MS;
        if (trip_err || trip_sig) {
            c->cur_bw = RK_BW_CODE_10M;
            c->switched_ms = now_ms;
            c->bad_since_ms = 0u;
            c->err_streak = 0u;
            c->trips++;
            if (trip_err && ++c->overrun_trips >= RK_BW_OVERRUN_TRIPS_LATCH)
                c->latched_rescue = 1;
        }
        return c->cur_bw;
    }

    /* Currently in 10 MHz Rescue: hold minimum dwell and require sustained clean/strong RF. */
    c->bad_since_ms = 0u;
    c->err_streak = 0u;
    if (c->latched_rescue) {
        c->good_since_ms = 0u;
        return RK_BW_CODE_10M;
    }
    const int good = (locked && dbm >= RK_BW_RECOVER_DBM && !has_err);
    if (good) {
        if (!c->good_since_ms) c->good_since_ms = now_ms;
    } else {
        c->good_since_ms = 0u;
    }
    const uint64_t dwell = now_ms >= c->switched_ms ? (now_ms - c->switched_ms) : 0u;
    if (dwell >= RK_BW_MIN_DWELL_10M_MS &&
        c->good_since_ms && now_ms >= c->good_since_ms &&
        (now_ms - c->good_since_ms) >= RK_BW_RECOVER_GOOD_MS) {
        c->cur_bw = RK_BW_CODE_20M;
        c->switched_ms = now_ms;
        c->good_since_ms = 0u;
    }
    return c->cur_bw;
}

#endif
