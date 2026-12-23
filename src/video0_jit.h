/* SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Experimental frameless Just-In-Time (JIT) scanout renderer on stock ~100 Hz timing.
 *
 * Strictly separate from PhaseLock and media0_pll genlock:
 * - Observes stock VSync edges read-only (never calls timing_set, output_ctrl(0), or pll_trim).
 * - Requires G3 (build 38460) stock ~100 Hz timing. Excessive jitter pauses writes
 *   without surrendering the front. N3 uses Double Buffer.
 * - Schedules latest-generation bands (2/4/8 source rows) into verified safe scanout windows.
 */
#ifndef RK_VIDEO0_JIT_H
#define RK_VIDEO0_JIT_H

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/system_properties.h>
#include <unistd.h>
#ifndef _WIN32
#include <poll.h>
#include <sys/select.h>
#include <sys/eventfd.h>
#endif
#include "rk_jit.h"

struct v0_jit_clock_msg {
    struct rk_beam_clock clock;
    uint32_t jitter_ema_us;
};

struct v0_jit_state {
    int clock_fd;
    int pipe_wr;
    pthread_t clock_tid;
    int clock_thread_up;
    volatile int stop_req;

    struct rk_beam_clock clock;
    uint32_t jitter_ema_us;
    uint64_t resume_after_us; /* demand a newer observed edge after a late write */
    int g3_qualified;
    int active;

    v0_buf_t *front;
    uint64_t arming_started_us;
    uint64_t arming_push_us;
    uint64_t completed_us;
    uint32_t arming_push_ret;
    unsigned height;
    int seed;

    uint32_t rendered_gen[RK_JIT_MAX_BANDS];
    struct rk_jit_band snap[RK_JIT_MAX_BANDS];
    const struct rk_nv12_frame *frames;
    struct v0_row_cache scale_cache[2];
    struct v0_bilinear_rows bilin_cache[2];
    uint8_t bars[2][V0_PANEL_H];   /* rows of front whose side bars stand, at bars_width */
    unsigned bars_width;

    uint32_t cubic_cost_us;
    uint32_t bilin_cost_us;
    uint32_t cubic_peak_us;
    uint32_t bilin_peak_us;
    uint32_t causal_peak_us;
    uint32_t causal_spans;
    uint32_t output_rows; /* committed panel luma rows, drained under state_mu */
    uint32_t next_wait_us;
    uint64_t age_report_us;

    pthread_t worker_tid;
    pthread_mutex_t state_mu;
    int state_mu_init;
    int worker_up;
    int wake_in_fd;
    int wake_out_fd;
    struct rk_jit_ring *worker_ring;
    const struct rk_beam_ring *worker_beam_ring;
    const uint32_t *worker_seq_ptr;
    uint32_t worker_height;
    uint32_t last_fwd_seq;
};

static void v0_jit_flush(const uint8_t *plane, unsigned stride, unsigned first, unsigned end)
{
#if defined(__aarch64__)
    for (unsigned row = first; row < end; row++)
        for (unsigned x = 0; x < V0_PANEL_W; x += 64u)
            __asm__ volatile("dc cvac, %0" :: "r"(plane + (size_t)row * stride + x) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)plane; (void)stride; (void)first; (void)end;
#endif
}

/* Read-only stock ~100 Hz VSync observer thread. Never modifies panel timing, PLL, or OLED output. */
static void *v0_jit_clock_thread(void *arg)
{
    struct v0_jit_state *jit = (struct v0_jit_state *)arg;
#ifndef _WIN32
    struct sched_param sp = { .sched_priority = 1 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
        (void)setpriority(PRIO_PROCESS, 0, -16);
#endif
    uint64_t previous = 0u, est_edge = 0u;
    unsigned stable = 0u, bad_delta = 0u;
    uint32_t jitter_ema = RK_JIT_JITTER_BASE_US;

    while (!jit->stop_req && V0.disp && V0H.timing_get && V0H.wait_sync) {
        uint32_t w[64] = {0};
        if (V0H.timing_get(V0.disp, w) || w[0] != RK_BEAM_PIXEL_KHZ || w[1] != V0_PANEL_W ||
            w[4] <= V0_PANEL_W || w[4] > 65535u || w[6] != V0_PANEL_H ||
            w[9] < V0_PANEL_H + 8u || w[9] > 2000u) {
            stable = 0u;
            est_edge = 0u;
            usleep(10000);
            continue;
        }
        uint32_t blank = (w[9] > w[7] && w[9] - w[7] <= 128u) ? (w[9] - w[7]) : RK_BEAM_BLANK_ROWS;
        uint32_t period = (uint32_t)((double)w[4] * (double)w[9] * 1000.0 / (double)w[0] + 0.5);

        if (V0H.wait_sync(V0.disp)) {
            stable = 0u;
            est_edge = 0u;
            usleep(10000);
            continue;
        }
        uint64_t now = v0_now_us();
        if (stable >= 4u && est_edge && period) {
            uint64_t k = (now > est_edge) ? ((now - est_edge + period / 2u) / period) : 0u;
            int64_t err = (k > 0u && k < 100u)
                ? ((int64_t)now - (int64_t)(est_edge + k * period))
                : 999999;
            int64_t aerr = err < 0 ? -err : err;
            if (aerr <= 2500) {
                jitter_ema = (jitter_ema * 7u + (uint32_t)aerr) / 8u;
                bad_delta = 0u;
                est_edge = rk_beam_clock_track(est_edge, period, now);
                if (est_edge > now) est_edge = now;
            } else if (++bad_delta >= 4u) {
                stable = 0u;
                bad_delta = 0u;
                est_edge = now;
            } else {
                uint64_t step = (k > 0u && k < 100u) ? k : 1u;
                est_edge += step * period;
                if (est_edge > now) est_edge = now;
            }
        } else {
            uint64_t delta = now - previous;
            if (previous && delta + 400u >= period && delta <= period + 800u) {
                stable++;
                est_edge = rk_beam_clock_track(est_edge ? est_edge : previous, period, now);
                if (est_edge > now) est_edge = now;
            } else {
                stable = 0u;
                est_edge = now;
            }
            bad_delta = 0u;
        }
        previous = now;

        struct v0_jit_clock_msg msg = {
            .clock = { stable >= 4u ? est_edge : 0u, period, w[9], blank },
            .jitter_ema_us = jitter_ema,
        };
        if (jit->pipe_wr >= 0 &&
            write(jit->pipe_wr, &msg, sizeof(msg)) < 0 &&
            errno != EAGAIN && errno != EINTR)
            break;
    }
    return NULL;
}

static void v0_jit_release_front(struct v0_jit_state *jit)
{
    if (jit && jit->front) {
        v0_retire_beam_front(jit->front);
        jit->front = NULL;
        memset(jit->bars, 0, sizeof(jit->bars));
    }
    if (jit) {
        jit->arming_started_us = 0u;
        jit->arming_push_us = 0u;
        jit->arming_push_ret = 0u;
        jit->completed_us = 0u;
        jit->seed = 0;
    }
}

static void v0_jit_start(struct v0_jit_state *jit, struct rk_jit_ring *ring)
{
    *jit = (struct v0_jit_state){
        .clock_fd = -1, .pipe_wr = -1, .wake_in_fd = -1, .wake_out_fd = -1,
        .cubic_cost_us = RK_JIT_CUBIC_COST_DEF_US,
        .bilin_cost_us = RK_JIT_BILIN_COST_DEF_US,
        .jitter_ema_us = RK_JIT_JITTER_BASE_US,
        .next_wait_us = 1000u,
    };
    pthread_mutex_init(&jit->state_mu, NULL);
    jit->state_mu_init = 1;
    v0_row_cache_reset(&jit->scale_cache[0]);
    v0_row_cache_reset(&jit->scale_cache[1]);
    v0_bilinear_rows_reset(&jit->bilin_cache[0]);
    v0_bilinear_rows_reset(&jit->bilin_cache[1]);
    jit->bilin_cache[0].bars = jit->bars[0];
    jit->bilin_cache[1].bars = jit->bars[1];

    char build[PROP_VALUE_MAX] = {0};
    jit->g3_qualified =
        (__system_property_get("ro.build.version.incremental", build) > 0 &&
         strcmp(build, "38460") == 0);

    if (ring) {
        __atomic_store_n(&ring->span_rows, RK_JIT_SPAN_ROWS_DEF, __ATOMIC_RELAXED);
        __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
        __atomic_store_n(&ring->enabled, jit->g3_qualified ? 1u : 0u, __ATOMIC_RELEASE);
    }

    if (!jit->g3_qualified) return;
    if (!V0.disp || !V0H.wait_sync || !V0H.timing_get) return;
    int fds[2] = {-1, -1};
    if (pipe(fds) < 0) return;
    if (fcntl(fds[0], F_SETFL, O_NONBLOCK) < 0 || fcntl(fds[1], F_SETFL, O_NONBLOCK) < 0 ||
        fcntl(fds[0], F_SETFD, FD_CLOEXEC) < 0 || fcntl(fds[1], F_SETFD, FD_CLOEXEC) < 0) {
        close(fds[0]);
        close(fds[1]);
        return;
    }
    jit->clock_fd = fds[0];
    jit->pipe_wr = fds[1];
    jit->stop_req = 0;
    if (pthread_create(&jit->clock_tid, NULL, v0_jit_clock_thread, jit) != 0) {
        close(fds[0]);
        close(fds[1]);
        jit->clock_fd = -1;
        jit->pipe_wr = -1;
        return;
    }
    jit->clock_thread_up = 1;
}

static void v0_jit_stop(struct v0_jit_state *jit, struct rk_jit_ring *ring)
{
    if (!jit) return;
    jit->stop_req = 1;
    if (jit->worker_up) {
        pthread_join(jit->worker_tid, NULL);
        jit->worker_up = 0;
    }
    if (ring) {
        __atomic_store_n(&ring->enabled, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
    }
    v0_jit_release_front(jit);
    if (jit->clock_thread_up) {
        pthread_join(jit->clock_tid, NULL);
        jit->clock_thread_up = 0;
    }
    if (jit->state_mu_init) {
        pthread_mutex_destroy(&jit->state_mu);
        jit->state_mu_init = 0;
    }
    if (jit->wake_out_fd >= 0) close(jit->wake_out_fd);
    if (jit->pipe_wr >= 0) close(jit->pipe_wr);
    if (jit->clock_fd >= 0) close(jit->clock_fd);
    *jit = (struct v0_jit_state){ .clock_fd = -1, .pipe_wr = -1, .wake_in_fd = -1, .wake_out_fd = -1 };
}

static int v0_jit_render_band(struct v0_jit_state *jit, struct rk_jit_ring *ring,
                              const struct rk_beam_ring *beam_ring,
                              const struct rk_jit_band *b,
                              unsigned height, enum rk_jit_quality quality, uint64_t deadline_us, uint64_t edge_us)
{
    if (!jit->front || !jit->frames || b->slot < 1u || b->slot > RK_BEAM_CANVAS_SLOTS)
        return 0;

    /* Zero-copy Dekker pin: claim jit->reader_slot BEFORE verifying slot_gen. */
    __atomic_store_n(&ring->reader_slot, (uint32_t)b->slot, __ATOMIC_SEQ_CST);
    if (beam_ring &&
        __atomic_load_n(&beam_ring->slot_gen[b->slot - 1u], __ATOMIC_SEQ_CST) != b->slot_gen) {
        __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
        return 0;
    }

    /* A source slot may still be valid even though the same panel band
     * has a newer generation. Recheck after pinning, before either plane. */
    unsigned band = b->row / RK_JIT_SPAN_ROWS_MIN;
    if (band >= RK_JIT_MAX_BANDS ||
        __atomic_load_n(&ring->bands[band].seq, __ATOMIC_ACQUIRE) != b->seq) {
        __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
        return 0;
    }

    const struct rk_nv12_pixels *px = &jit->frames[b->slot - 1u].pixels;
    unsigned top_y = rk_scale_row_start(b->row, height, V0_PANEL_H);
    unsigned bot_y = rk_scale_row_start(b->end, height, V0_PANEL_H);
    unsigned top_uv = rk_scale_row_start(b->row / 2u, height / 2u, V0_PANEL_H / 2u);
    unsigned bot_uv = rk_scale_row_start((b->end + 1u) / 2u, height / 2u, V0_PANEL_H / 2u);
    if (bot_y > V0_PANEL_H) bot_y = V0_PANEL_H;
    if (bot_uv > V0_PANEL_H / 2u) bot_uv = V0_PANEL_H / 2u;

    v0_vshift = b->vshift;
    uint64_t t0 = v0_now_us();
    uint32_t bound_us = quality == RK_JIT_CAUSAL ? rk_jit_cost_bound_us(RK_JIT_CAUSAL_COST_DEF_US, jit->causal_peak_us)
                      : quality == RK_JIT_BILINEAR ? rk_jit_cost_bound_us(RK_JIT_BILIN_COST_DEF_US, jit->bilin_peak_us)
                                   : rk_jit_cost_bound_us(RK_JIT_CUBIC_COST_DEF_US, jit->cubic_peak_us);
    /* Selection and pinning also consume time: recheck immediately before the first write. */
    if (t0 >= deadline_us || deadline_us - t0 < bound_us) {
        __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
        return -1; /* still pending, not rendered or stale */
    }
    /* This worker is the front's only writer, so bars it wrote stay. Another scaler or width: again. */
    if (jit->bars_width != v0_width) {
        jit->bars_width = v0_width;
        memset(jit->bars, 0, sizeof(jit->bars));
    } else if (quality != RK_JIT_BILINEAR) {
        if (bot_y > top_y) memset(jit->bars[0] + top_y, 0, bot_y - top_y);
        if (bot_uv > top_uv) memset(jit->bars[1] + top_uv, 0, bot_uv - top_uv);
    }
    if (quality == RK_JIT_CAUSAL) {
        v0_scale_nv12_span_causal(px->y, px->uv, height, b->row, b->end,
                                  top_y, bot_y, top_uv, bot_uv,
                                  jit->front->y, jit->front->uv, jit->front->stride);
    } else if (quality == RK_JIT_BILINEAR) {
        v0_scale_nv12_span_bilinear_cached(px->y, px->uv, height, b->pair_only ? b->row : 0u, b->end,
                                           top_y, bot_y, top_uv, bot_uv,
                                           jit->front->y, jit->front->uv, jit->front->stride,
                                           jit->bilin_cache, b->field);
    } else {
        v0_scale_nv12_span_cached(px->y, px->uv, height, b->end,
                                  top_y, bot_y, top_uv, bot_uv,
                                  jit->front->y, jit->front->uv, jit->front->stride,
                                  jit->scale_cache, b->field);
    }
    __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);

    if (bot_y > top_y) v0_jit_flush(jit->front->y, jit->front->stride, top_y, bot_y);
    if (bot_uv > top_uv) v0_jit_flush(jit->front->uv, jit->front->stride, top_uv, bot_uv);

    uint64_t t1 = v0_now_us();
    uint32_t dur = (t1 > t0) ? (uint32_t)(t1 - t0) : 1u;
    /* Cap scheduling-preemption outliers and gently decay session peaks so a
     * single stall cannot permanently push bounds past the write window. */
    if (quality == RK_JIT_CAUSAL) {
        rk_jit_cost_sample(&jit->causal_peak_us, NULL, dur, RK_JIT_COST_CAP_US);
        jit->causal_spans++;
    } else if (quality == RK_JIT_BILINEAR) {
        rk_jit_cost_sample(&jit->bilin_peak_us, &jit->bilin_cost_us, dur, RK_JIT_COST_CAP_US);
        __atomic_store_n(&ring->bilinear_ema_us, jit->bilin_cost_us, __ATOMIC_RELAXED);
        __atomic_add_fetch(&ring->bilinear_spans, 1u, __ATOMIC_RELAXED);
    } else {
        rk_jit_cost_sample(&jit->cubic_peak_us, &jit->cubic_cost_us, dur, RK_JIT_COST_CAP_US);
        __atomic_store_n(&ring->scaler_ema_us, jit->cubic_cost_us, __ATOMIC_RELAXED);
    }

    /* Keep producer geometry canonical; future adaptive work may coalesce adjacent
     * canonical bands in the consumer without changing publication ownership. */

    /* Estimated physical mid-band scanout, not CPU write completion or optical latency. */
    uint64_t scan_us = rk_beam_row_time(&jit->clock, edge_us, (top_y + bot_y)/2u);
    if (b->ready_us && scan_us >= b->ready_us && t1 <= deadline_us) {
        uint64_t age64 = scan_us - b->ready_us;
        uint32_t age = age64 > UINT32_MAX ? UINT32_MAX : (uint32_t)age64;
        rk_jit_hist_record(ring, age);
    }
    __atomic_add_fetch(&ring->shown_spans, 1u, __ATOMIC_RELAXED);
    jit->completed_us = t1;
    if (t1 <= deadline_us) jit->output_rows += bot_y - top_y;
    if (t1 > deadline_us) jit->resume_after_us = t1;
    return 1;
}

/* A JIT front is submitted once. Count successful scanout coverage in
 * field equivalents, carrying fractional fields across FPS intervals. */
static unsigned v0_jit_take_output(struct v0_jit_state *jit)
{
    unsigned fields = jit->output_rows / V0_PANEL_H;
    jit->output_rows %= V0_PANEL_H;
    return fields;
}

/* Snapshot under state_mu. A completion newer than an earlier clock sample
 * has age zero, never an unsigned age near UINT64_MAX. */
static int v0_jit_recent(const struct v0_jit_state *jit, uint64_t now)
{
    return jit->active && jit->front && jit->completed_us &&
           (now <= jit->completed_us || now - jit->completed_us < 500000u);
}

/* Called by the view housekeeping path under state_mu, never the deadline worker. */
static void v0_jit_publish_age_stats(struct v0_jit_state *jit, struct rk_jit_ring *ring, uint64_t now)
{
    if (jit->age_report_us && now >= jit->age_report_us && now - jit->age_report_us < 1000000u)
        return;
    jit->age_report_us = now;
    __atomic_store_n(&ring->age_p50_us, rk_jit_hist_pct_us(ring->age_hist, 5000u), __ATOMIC_RELAXED);
    __atomic_store_n(&ring->age_p95_us, rk_jit_hist_pct_us(ring->age_hist, 9500u), __ATOMIC_RELAXED);
    __atomic_store_n(&ring->age_p99_us, rk_jit_hist_pct_us(ring->age_hist, 9900u), __ATOMIC_RELAXED);
}

static void v0_jit_update(struct v0_jit_state *jit, struct rk_jit_ring *ring,
                          const struct rk_beam_ring *beam_ring, unsigned height)
{
    if (!jit || !ring || !jit->g3_qualified) return;
    jit->next_wait_us = 2000u; /* bounded housekeeping wakeup even on early returns */
    if (jit->clock_fd >= 0) {
        struct v0_jit_clock_msg sample = {0};
        ssize_t n;
        while ((n = read(jit->clock_fd, &sample, sizeof(sample))) == sizeof(sample)) {
            jit->clock = sample.clock;
            jit->jitter_ema_us = sample.jitter_ema_us;
            __atomic_store_n(&ring->jitter_ema_us, jit->jitter_ema_us, __ATOMIC_RELAXED);
        }
        if (n == 0) {
            jit->clock.edge_us = 0;
            jit->seed = 0;
            close(jit->clock_fd);
            jit->clock_fd = -1;
            return;
        }
    }

    if (height != 240u && height != 288u) {
        if (jit->front) v0_jit_release_front(jit);
        return;
    }
    if (jit->height != height) {
        jit->height = height;
        memset(jit->rendered_gen, 0, sizeof(jit->rendered_gen));
    }

    uint64_t now = v0_now_us();
    int edge_fresh = jit->clock.edge_us &&
                     (now >= jit->clock.edge_us
                          ? (now - jit->clock.edge_us <= 4u * jit->clock.period_us)
                          : (jit->clock.edge_us - now <= jit->clock.period_us));
    int clock_ok = rk_jit_clock_is_stock_100hz(&jit->clock) &&
                   jit->jitter_ema_us <= RK_JIT_JITTER_MAX_US &&
                   edge_fresh;
    /* The selected renderer owns the front until a user switch or a
     * source reset. Do not write during clock loss or on a stale edge. */
    if (!clock_ok || jit->clock.edge_us <= jit->resume_after_us) {
        jit->seed = 0;
        return;
    }
    jit->resume_after_us = 0;

    if (!jit->front) {
        jit->seed = 1;
        return;
    }

    if (!jit->active) {
        if (!v0_beam_front_active(jit->front, jit->arming_push_us, jit->arming_push_ret, jit->clock.edge_us)) {
            if (jit->arming_started_us && now > jit->arming_started_us + 250000u)
                v0_jit_release_front(jit);
            return;
        }
        jit->active = 1;
    }

    /* Precompute geometry outside the scheduled span write. This setup may delay the
     * next selection, but must never consume the selected deadline's write budget. */
    v0_bilinear_map_init(&v0_bilinear_filter_g, v0_width);
    v0_filter_init(&v0_filter_g, v0_width);

    /* Cheap seq-only check for the unchanged majority; copy new metadata
     * only once and enumerate actual pending spans on subsequent EDF picks. */
    unsigned num_bands = (height + RK_JIT_SPAN_ROWS_MIN - 1u) / RK_JIT_SPAN_ROWS_MIN;
    if (num_bands > RK_JIT_MAX_BANDS) num_bands = RK_JIT_MAX_BANDS;
    uint32_t pending[RK_JIT_MASK_WORDS] = {0};
    for (unsigned i = 0u; i < num_bands; i++) {
        (void)rk_jit_band_refresh(ring, i, &jit->snap[i]);
        if (jit->snap[i].gen && jit->snap[i].gen != jit->rendered_gen[i] &&
            jit->snap[i].height == height) {
            rk_jit_pending_mark(pending, i);
        }
    }

    for (unsigned step = 0u; step < 8u; step++) {
        now = v0_now_us();
        struct rk_jit_opportunity opp = {0};
        uint32_t wait_us = 2000u;
        /* UINT32_MAX: the cubic tier never fits, as rk_jit_band_window does at 20 MHz */
        uint32_t cubic_bound = V0_BILINEAR_ALWAYS ? UINT32_MAX
            : rk_jit_cost_bound_us(RK_JIT_CUBIC_COST_DEF_US, jit->cubic_peak_us);
        uint32_t bilin_bound = rk_jit_cost_bound_us(RK_JIT_BILIN_COST_DEF_US, jit->bilin_peak_us);
        uint32_t causal_bound = rk_jit_cost_bound_us(RK_JIT_CAUSAL_COST_DEF_US, jit->causal_peak_us);
        int idx = rk_jit_pick_next_pending_tiers(jit->snap, jit->rendered_gen, pending, num_bands, height,
                                        &jit->clock, now, cubic_bound, bilin_bound, causal_bound,
                                        jit->jitter_ema_us, 1, &opp, &wait_us);
        jit->next_wait_us = wait_us;
        if (idx < 0) {
            if (wait_us < UINT32_MAX && wait_us > 0u && wait_us < jit->clock.period_us)
                __atomic_add_fetch(&ring->deferred_spans, 1u, __ATOMIC_RELAXED);
            break;
        }
        const struct rk_jit_band *b = &jit->snap[idx];
        uint32_t skipped = (b->gen > jit->rendered_gen[idx] + 1u && jit->rendered_gen[idx] > 0u)
            ? (b->gen - jit->rendered_gen[idx] - 1u) : 0u;
        int rendered = v0_jit_render_band(jit, ring, beam_ring, b, height, opp.quality, opp.deadline_us, opp.edge_us);
        if (rendered < 0) {
            __atomic_add_fetch(&ring->deferred_spans, 1u, __ATOMIC_RELAXED);
            jit->next_wait_us = 50u; /* recompute safe window, don't default to 5 ms */
            break; /* pin/scheduling overhead exhausted deadline; keep latest generation pending */
        }
        if (skipped) __atomic_add_fetch(&ring->coalesced_spans, skipped, __ATOMIC_RELAXED);
        jit->rendered_gen[idx] = b->gen; /* successful write or stale/reused slot */
        rk_jit_pending_clear(pending, (unsigned)idx);
        if (jit->resume_after_us) {
            __atomic_add_fetch(&ring->deferred_spans, 1u, __ATOMIC_RELAXED);
            jit->next_wait_us = 2000u;
            break;
        }
    }
    /* A complete eight-span slice must not turn a pending ninth span into
     * a default 5-ms sleep. Yield briefly, then refresh newest generations. */
    if (!jit->next_wait_us)
        jit->next_wait_us = rk_jit_pending_next(pending, 0u, num_bands) < num_bands ? 50u : 2000u;
}

#ifndef _WIN32
/* POSIX sub-ms timeout; the clock observation pipe can also wake the worker.
 * Fall back to poll for the uncommon fd >= FD_SETSIZE case. No busy spin. */
static int v0_jit_wait(struct v0_jit_state *jit)
{
    uint32_t us = jit->next_wait_us;
    if (!us) us = 50u;
    if (us > 5000u) us = 5000u;
    int wake_fd = jit->wake_in_fd, clock_fd = jit->clock_fd;
    if (wake_fd >= 0 && wake_fd < FD_SETSIZE && clock_fd < FD_SETSIZE) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(wake_fd, &readfds);
        if (clock_fd >= 0) FD_SET(clock_fd, &readfds);
        struct timespec timeout = { .tv_sec = 0, .tv_nsec = (long)us * 1000L };
        int nfd = (wake_fd > clock_fd ? wake_fd : clock_fd) + 1;
        int n = pselect(nfd, &readfds, NULL, NULL, &timeout, NULL);
        return n > 0 && FD_ISSET(wake_fd, &readfds);
    }
    struct pollfd fds[2] = {{ .fd = wake_fd, .events = POLLIN },
                            { .fd = clock_fd, .events = POLLIN }};
    return poll(fds, 2, (int)((us + 999u) / 1000u)) > 0 && (fds[0].revents & POLLIN);
}

static void *v0_jit_worker_thread(void *arg)
{
    struct v0_jit_state *jit = (struct v0_jit_state *)arg;
    struct sched_param sp = { .sched_priority = 1 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
        (void)setpriority(PRIO_PROCESS, 0, -16);
    while (!jit->stop_req) {
        int wake_ready = v0_jit_wait(jit);
        if (jit->stop_req) break;
        if (wake_ready) {
            uint64_t wake;
            (void)read(jit->wake_in_fd, &wake, sizeof(wake));
        }
        if (jit->worker_ring) {
            uint32_t h = __atomic_load_n(&jit->worker_height, __ATOMIC_ACQUIRE);
            pthread_mutex_lock(&jit->state_mu);
            v0_jit_update(jit, jit->worker_ring, jit->worker_beam_ring, h);
            pthread_mutex_unlock(&jit->state_mu);
        }
        if (jit->worker_seq_ptr && jit->wake_out_fd >= 0) {
            uint32_t seq = __atomic_load_n(jit->worker_seq_ptr, __ATOMIC_ACQUIRE);
            if (seq != jit->last_fwd_seq) {
                jit->last_fwd_seq = seq;
                uint64_t w = 1u;
                (void)write(jit->wake_out_fd, &w, sizeof(w));
            }
        }
    }
    return NULL;
}

static int v0_jit_worker_start(struct v0_jit_state *jit, int wake_in_fd,
                               struct rk_jit_ring *ring, const struct rk_beam_ring *beam_ring,
                               const uint32_t *seq_ptr)
{
    if (!jit || jit->worker_up || wake_in_fd < 0 || !ring || !jit->g3_qualified || jit->clock_fd < 0)
        return -1;
    int out_fd = eventfd(1, EFD_NONBLOCK | EFD_CLOEXEC);
    if (out_fd < 0) return -1;
    jit->wake_in_fd = wake_in_fd;
    jit->wake_out_fd = out_fd;
    jit->worker_ring = ring;
    jit->worker_beam_ring = beam_ring;
    jit->worker_seq_ptr = seq_ptr;
    jit->last_fwd_seq = seq_ptr ? __atomic_load_n(seq_ptr, __ATOMIC_ACQUIRE) : 0u;
    if (pthread_create(&jit->worker_tid, NULL, v0_jit_worker_thread, jit) != 0) {
        close(out_fd);
        jit->wake_out_fd = -1;
        jit->wake_in_fd = -1;
        return -1;
    }
    jit->worker_up = 1;
    return 0;
}
#endif

#endif
