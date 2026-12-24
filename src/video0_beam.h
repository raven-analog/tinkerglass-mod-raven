/* SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * VIDEO0 VSync observer, active camera-locked OLED panel timing & bimodal VSync
 * phase alignment, and non-latching per-field beam-racing stripe updater.
 *
 * Informed by Tinkerglass PR #84 (mods/analog/view/pace.h, screen.c, view.c).
 */
#ifndef RK_VIDEO0_BEAM_H
#define RK_VIDEO0_BEAM_H

#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/system_properties.h>
#ifndef _WIN32
#include <poll.h>
#include <sys/eventfd.h>
#endif
#include "rk_pll_trim.h"

/* Measured Goggles 3 01.00.1600 output_ctrl(1) -> first VSync bimodal latencies (us) */
#define V0_SCREEN_START_US      7870
#define V0_SCREEN_START_NEW_US  8670
#define V0_SCREEN_START_FAST_US 100

enum {
    V0_BEAM_CMD_NONE    = 0,
    V0_BEAM_CMD_RATE    = 1,
    V0_BEAM_CMD_PHASE   = 2,
    V0_BEAM_CMD_RESTORE = 3,
};

struct v0_beam_cmd {
    uint32_t op, gen;
    uint32_t h, v;
    uint64_t target_at_us;
};

struct v0_beam_clock_msg {
    struct rk_beam_clock clock;
    uint32_t ack_gen, ack_ok;
    uint32_t cur_h, cur_v;
    int32_t missed_us;
};

static int v0_child_set_timing(int (*timing_set)(void *, void *), void *display, uint32_t h, uint32_t v)
{
    if (!timing_set || h <= V0_PANEL_W + 164u || h > 65535u ||
        v < RK_BEAM_V_MIN || v > RK_BEAM_V_MAX)
        return -1;
    static const uint32_t base[V0_T_WORDS] = {
        237600u, 1920u, 2040u, 2084u, 3465u, 0u, 1080u, 1128u, 1130u, 1144u, 0u, 0u, 0u
    };
    uint32_t w[64] = {0};
    memcpy(w, base, sizeof(base));
    w[V0_T_H] = h;
    w[V0_T_V] = v;
    w[V0_T_VSYNC] = v - RK_BEAM_BLANK_ROWS;
    w[V0_T_VSYNC_END] = v - (RK_BEAM_BLANK_ROWS - 2u);
    return timing_set(display, w);
}

static int v0_child_panel_start(int (*output_ctrl)(void *, uint8_t), void *display)
{
    int r = -1;
    for (int i = 0; i < 20 && (r = output_ctrl(display, 1)) != 0; i++)
        usleep(5000);
    return r;
}

static int v0_child_same_mod(int64_t a, int64_t b, int64_t T)
{
    if (T <= 0) return 0;
    int64_t e = (a - b) % T;
    if (e < 0) e += T;
    return e < 300 || (T - e) < 300;
}

/* Execute V0_BEAM_CMD_RATE or V0_BEAM_CMD_PHASE on the single V0.disp handle from
 * the pacer thread, always guaranteeing output_ctrl(1) before returning so OLED never stays off. */
static int v0_child_exec_cmd(const struct v0_beam_cmd *cmd, void *display,
                              int (*wait_sync)(void *), int (*output_ctrl)(void *, uint8_t),
                              int (*timing_get)(void *, void *), int (*timing_set)(void *, void *),
                              int pll_locked, volatile int *stop_req,
                              uint64_t *io_previous, unsigned *io_stable, int32_t *out_missed)
{
    if (out_missed) *out_missed = 0;
    if (!display || !output_ctrl || !timing_set || !cmd->h || !cmd->v) return 0;
    uint32_t w0[64] = {0};
    uint32_t h0 = RK_BEAM_NTSC_H_NOM, v0 = RK_BEAM_NTSC_V_NOM;
    if (timing_get(display, w0) == 0 && w0[V0_T_H] && w0[V0_T_V]) {
        h0 = w0[V0_T_H];
        v0 = w0[V0_T_V];
    }

    if (cmd->op == V0_BEAM_CMD_RATE || !cmd->target_at_us) {
        /* Try direct timing_set without output_ctrl(0) first (tinkerglass timing_open);
         * only blank if the panel did not switch to the requested (h, v). */
        int ok = v0_child_set_timing(timing_set, display, cmd->h, cmd->v) == 0;
        uint32_t check[64] = {0};
        if (!ok || timing_get(display, check) != 0 || check[V0_T_H] != cmd->h || check[V0_T_V] != cmd->v) {
            (void)wait_sync(display);
            ok = output_ctrl(display, 0) == 0 &&
                 v0_child_set_timing(timing_set, display, cmd->h, cmd->v) == 0;
            ok = (v0_child_panel_start(output_ctrl, display) == 0) && ok;
        }
        *io_previous = 0;
        *io_stable = 0;
        return ok;
    }

    /* V0_BEAM_CMD_PHASE: align VSync phase to cmd->target_at_us (mod T_new).
     * Tinkerglass STARTS = 6: bimodal start latency can flip once or twice before locking. */
    int64_t T_new = (int64_t)((uint64_t)cmd->h * cmd->v * 1000u / RK_BEAM_PIXEL_KHZ);
    if (T_new <= 0) return 0;
    int fast = 0;
    int max_tries = 6;
    int64_t adaptive_after = (cmd->h == h0 && cmd->v == v0) ? V0_SCREEN_START_US : V0_SCREEN_START_NEW_US;
    for (int tries = 0; tries < max_tries; tries++) {
        if (stop_req && *stop_req) {
            (void)v0_child_panel_start(output_ctrl, display);
            return 0;
        }
        int64_t T_old = (int64_t)((uint64_t)h0 * v0 * 1000u / RK_BEAM_PIXEL_KHZ);
        int64_t after = fast ? V0_SCREEN_START_FAST_US : adaptive_after;
        int64_t takes = T_old + after;

        (void)wait_sync(display);
        int ok = (output_ctrl(display, 0) == 0) &&
                 (v0_child_set_timing(timing_set, display, cmd->h, cmd->v) == 0);
        h0 = cmd->h;
        v0 = cmd->v;

        int64_t now = (int64_t)v0_now_us();
        int64_t soon = now + 300 + takes;
        int64_t at = (int64_t)cmd->target_at_us;
        int64_t start_at = at;
        if (soon > at) {
            int64_t k = (soon - at + T_new - 1) / T_new;
            start_at = at + k * T_new;
        }
        int64_t call_us = start_at - takes;
        while (!stop_req || !*stop_req) {
            int64_t rem = call_us - (int64_t)v0_now_us();
            if (rem <= 0) break;
            if (rem > 200) usleep((useconds_t)(rem - 100));
        }
        /* Always restart OLED output BEFORE checking timing_set status! */
        ok = (v0_child_panel_start(output_ctrl, display) == 0) && ok;
        if (!ok || (stop_req && *stop_req)) break;

        (void)wait_sync(display); /* discard first post-enable sync pulse */
        int64_t errs[5];
        int n = 0;
        for (int i = 0; i < 10 && n < 5 && (!stop_req || !*stop_req); i++) {
            if (wait_sync(display) == 0) {
                uint64_t ts = v0_now_us();
                *io_previous = ts;
                int64_t e = ((int64_t)ts - at) % T_new;
                if (e > T_new / 2) e -= T_new;
                else if (e < -T_new / 2) e += T_new;
                int k = n++;
                while (k > 0 && errs[k - 1] > e) {
                    errs[k] = errs[k - 1];
                    k--;
                }
                errs[k] = e;
            }
        }
        if (n < 5) {
            /* Transient wait_sync hiccup during panel restart: retry before giving up. */
            if (tries < max_tries - 1) continue;
            if (ok) return 1;
            break;
        }
        *io_stable = 4u;
        int64_t missed = errs[n / 2];
        if (out_missed) *out_missed = (int32_t)missed;
        fast = v0_child_same_mod(after + missed, V0_SCREEN_START_FAST_US, T_new);
        if (!fast && missed > -2500 && missed < 2500) {
            int64_t next_after = after + missed;
            if (next_after > 0 && next_after < T_new) adaptive_after = next_after;
        }
        if (pll_locked) {
            if (missed >= -200 && missed <= 2800) return 1;
        } else {
            int retry = (missed < -200) || (missed > 1000 && tries == 0) || (missed > 2500 && tries < max_tries - 1);
            if (!retry && missed <= 2500) return 1;
        }
        /* HAL & 5 VSyncs succeeded on final try: let pacer measure/recover instead of permanently killing beam! */
        if (tries == max_tries - 1) return 1;
    }
    return 0;
}

enum {
    V0_BEAM_WHOLE  = 0,
    V0_BEAM_ARMING = 1,
    V0_BEAM_RACING = 2,
};

/* A pushed buffer needs this long before a VSync to be the one that VSync latches. */
#define V0_BEAM_LATCH_US 1000u

#define V0_BEAM_TRIM_ROOM   15.0   /* ppm of the trim that the phase needs beside the camera's rate */
#define V0_BEAM_OFF_WINDOWS 45u    /* of four fields: ~3 s */
#define V0_BEAM_RETIME_US   10000000u

struct v0_beam_state {
    int clock_fd;
    int cmd_fd;
    pthread_t clock_tid;
    int clock_thread_up;
    int pipe_wr;
    pthread_mutex_t mu;
    struct rk_pll_trim pll;
    struct v0_beam_cmd pend_cmd;
    double pll_trim_req, hold_ppm, applied_ppm;
    int margin_us;                      /* viewer -> worker, atomic after startup */
    int most_ppm;                       /* the menu's largest trim; the viewer writes it (atomic) */
    unsigned transition;
    uint64_t modeset_us;
    const struct rk_beam_ring *startup_ring;
    uint64_t phase_sample_us;
    double pll_clock_ppm;
    volatile int stop_req;
    struct rk_beam_clock clock;
    struct rk_beam_pacer pacer;
    v0_buf_t *front;
    v0_buf_t *stage;
    uint64_t arming_started_us, arming_push_us, last_progress, target, last_cmd_us;
    uint64_t completed_us, syncing_since, fallback_since, cooldown_until, unlocked_since;
    uint64_t genlock_pushed_us;
    uint32_t arming_push_ret;
    uint32_t field, aborted_field, reset, period;
    uint8_t loose[2];              /* by field & 1: a stripe of it had no camera sync */
    unsigned off_windows;
    int retime;                    /* the camera is out of the trim's reach: choose the timing again (atomic) */
    uint32_t cmd_gen, set_h, set_v, pending_op;
    unsigned next_row, height;
    unsigned rendered_y, rendered_uv;   /* already-rendered output rows for current beam field */
    int mode;                           /* 0=off, 1=safe genlock, 2=PhaseLock */
    int handover;                       /* V0_BEAM_WHOLE, V0_BEAM_ARMING, V0_BEAM_RACING */
    int have_fit;
    unsigned fixed_height; /* PhaseLock: immutable for this worker */
    int seed, failed, tracing, panel_sync_allowed;
    int fail_reason;                    /* 0=none, 1=eof, 2=tmo, 3=ack0, 4=hv, 5=syncs */
    int32_t last_missed_us;
    const struct rk_nv12_frame *frames; /* shared NV12 slots for zero-copy beam reads */
    struct v0_bilinear_rows scale_cache[2]; /* persistent horizontal cache across stripes of one field */
    uint8_t bars[2][V0_PANEL_H];        /* rows of bars_dst whose side bars stand, at bars_width */
    const uint8_t *bars_dst;            /* NULL: a buffer this worker has not written yet */
    unsigned bars_width;
    uint64_t stage_mid_us;              /* when the staged field's middle row was decoded */
    uint32_t staged_slot, staged_gen;   /* the source field the worker itself pushed last (slot 0 = none) */
    /* Dedicated RT worker state (zero OSD/menu stalls on incoming stripes) */
    pthread_t worker_tid;
    pthread_mutex_t state_mu;
    int state_mu_init;
    int worker_up;
    int wake_in_fd;
    int wake_out_fd;
    struct rk_beam_ring *worker_ring;
    const uint32_t *worker_seq_ptr;
    uint32_t worker_height;
    uint32_t last_fwd_seq;
};

/* Caller holds mu. Two normal 30-field PAL windows without phase evidence
 * expire a pull request even if the decoder has stopped publishing entirely. */
static double v0_beam_trim_target(const struct v0_beam_state *beam, uint64_t now)
{
    if (beam->fixed_height && (!beam->phase_sample_us ||
        (now > beam->phase_sample_us && now - beam->phase_sample_us > 1200000u)))
        return beam->hold_ppm;
    return beam->pll_trim_req;
}

struct v0_beam_vsync {
    uint64_t previous, est_edge;
    unsigned stable, bad_delta;
};

/* One VSync wakeup at `now`. Stays locked across OS wakeup jitter/skips (tinkerglass pace_vsync);
 * only loses lock if the VSync phase genuinely jumps repeatedly by >= 2 ms. */
static void v0_beam_vsync_seen(struct v0_beam_vsync *s, uint32_t period, uint64_t now)
{
    if (s->stable >= 4u && s->est_edge) {
        uint64_t k = (now > s->est_edge) ? ((now - s->est_edge + period / 2u) / period) : 0u;
        int64_t err = (k > 0u && k < 100u)
            ? ((int64_t)now - (int64_t)(s->est_edge + k * period))
            : 999999;
        if (err > -800 && err < 2000) {
            s->bad_delta = 0;
            s->est_edge = rk_beam_clock_track(s->est_edge, period, now);
        } else if (++s->bad_delta >= 4u) {
            s->stable = 0;
            s->bad_delta = 0;
            s->est_edge = now;
        } else if (s->est_edge + period <= now) {
            s->est_edge += period;
        }
    } else {
        uint64_t delta = now - s->previous;
        if (s->previous && delta + 400u >= period && delta <= period + 800u) {
            s->stable++;
            s->est_edge = rk_beam_clock_track(s->est_edge ? s->est_edge : s->previous, period, now);
        } else {
            s->stable = 0;
            s->est_edge = now;
        }
        s->bad_delta = 0;
    }
    s->previous = now;
}

/* The edge for the worker. A wakeup a little earlier than the tracked edge leaves the estimate just
 * ahead of now, and the worker takes an edge in the future for a lost clock: it has been. */
static uint64_t v0_beam_vsync_edge(const struct v0_beam_vsync *s)
{
    return s->est_edge > s->previous ? s->previous : s->est_edge;
}

/* The previous worker is joined before another starts. Separate stock→matched
 * and PAL↔NTSC phase offsets. No calibration modesets. */
static uint32_t v0_start_delay[4];

/* In-process single-handle V0.disp pacer thread: eliminates dual-display fights and SIGKILL
 * blackouts, filters VSync wake jitter, and slews media0_pll for continuous hardware genlock. */
static void *v0_beam_clock_thread(void *arg)
{
    struct v0_beam_state *beam = (struct v0_beam_state *)arg;
#ifndef _WIN32
    struct sched_param sp = { .sched_priority = 1 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
        (void)setpriority(PRIO_PROCESS, 0, -16);
#endif
    struct v0_beam_vsync vs = {0};
    unsigned bad_syncs = 0;
    uint32_t ack_gen = 0, ack_ok = 0;
    int32_t missed_us = 0;

    while (!beam->stop_req && V0.disp && V0H.timing_get && V0H.wait_sync) {
        struct v0_beam_cmd cmd = {0};
        double trim_target = 0.0;
        pthread_mutex_lock(&beam->mu);
        if (!beam->fixed_height) cmd = beam->pend_cmd;
        beam->pend_cmd.op = V0_BEAM_CMD_NONE;
        trim_target = beam->pll_trim_req;
        pthread_mutex_unlock(&beam->mu);

        if (cmd.op == V0_BEAM_CMD_RESTORE) {
            rk_pll_trim_set(&beam->pll, 0.0);
            beam->pll_clock_ppm = 0.0;
            v0_restore_panel_mode();
            vs.previous = 0;
            vs.est_edge = 0;
            vs.stable = 0;
            vs.bad_delta = 0;
            ack_ok = 1;
            ack_gen = cmd.gen;
            missed_us = 0;
        } else if (cmd.op != V0_BEAM_CMD_NONE) {
            rk_pll_trim_set(&beam->pll, 0.0);
            beam->pll_clock_ppm = 0.0;
            ack_ok = (uint32_t)v0_child_exec_cmd(
                &cmd, V0.disp, V0H.wait_sync, V0H.output_ctrl, V0H.timing_get,
                V0H.timing_set, beam->pacer.pll_locked, &beam->stop_req,
                &vs.previous, &vs.stable, &missed_us);
            ack_gen = cmd.gen;
            vs.est_edge = vs.previous;
            vs.bad_delta = 0;
            if (beam->stop_req) break;
        }

        uint32_t w[64] = {0};
        if (V0H.timing_get(V0.disp, w) || w[0] != RK_BEAM_PIXEL_KHZ || w[1] != V0_PANEL_W ||
            w[4] <= V0_PANEL_W || w[4] > 65535u || w[6] != V0_PANEL_H ||
            w[9] < V0_PANEL_H + 8u || w[9] > 2000u) {
            vs.stable = 0;
            vs.est_edge = 0;
            (void)bad_syncs;
            usleep(10000);
            continue;
        }
        uint32_t blank = (w[9] > w[7] && w[9] - w[7] <= 128u) ? (w[9] - w[7]) : RK_BEAM_BLANK_ROWS;
        double period_nom = (double)w[4] * (double)w[9] * 1000.0 / (double)w[0];
        double clk_scale = 1.0 + beam->pll_clock_ppm * 1.0e-6;
        uint32_t period = (clk_scale > 0.5) ? (uint32_t)(period_nom / clk_scale + 0.5)
                                            : (uint32_t)(period_nom + 0.5);
        if (V0H.wait_sync(V0.disp)) {
            vs.stable = 0;
            vs.est_edge = 0;
            if (!beam->fixed_height && ++bad_syncs > 20u && V0H.output_ctrl) (void)V0H.output_ctrl(V0.disp, 1);
            usleep(10000);
            continue;
        }
        bad_syncs = 0;
        uint64_t now = v0_now_us();
        v0_beam_vsync_seen(&vs, period, now);
        if (beam->modeset_us && vs.stable >= 4u && period && vs.est_edge >= beam->modeset_us) {
            uint64_t elapsed = vs.est_edge - beam->modeset_us;
            if (elapsed < 12ull * period && w[4] == beam->set_h && w[9] == beam->set_v)
                v0_start_delay[beam->transition] = (uint32_t)(elapsed % period);
            beam->modeset_us = 0;
        }

        if (beam->pll.reg && period > 12000u) {
            pthread_mutex_lock(&beam->mu);
            trim_target = v0_beam_trim_target(beam, now);
            double d = trim_target - beam->pll_clock_ppm;
            if (d > RK_BEAM_PLL_STEP_PPM) d = RK_BEAM_PLL_STEP_PPM;
            else if (d < -RK_BEAM_PLL_STEP_PPM) d = -RK_BEAM_PLL_STEP_PPM;
            beam->pll_clock_ppm += d;
            beam->applied_ppm = beam->pll_clock_ppm;
            pthread_mutex_unlock(&beam->mu);
            rk_pll_trim_set(&beam->pll, beam->pll_clock_ppm);
        }

        struct v0_beam_clock_msg msg = {
            .clock = { vs.stable >= 4u ? v0_beam_vsync_edge(&vs) : 0u, period, w[9], blank },
            .ack_gen = ack_gen,
            .ack_ok = ack_ok,
            .cur_h = w[4],
            .cur_v = w[9],
            .missed_us = missed_us,
        };
        if (beam->pipe_wr >= 0 &&
            write(beam->pipe_wr, &msg, sizeof(msg)) < 0 &&
            errno != EAGAIN && errno != EINTR)
            break;
    }
    rk_pll_trim_close(&beam->pll);
    if (V0.disp && V0H.output_ctrl) (void)V0H.output_ctrl(V0.disp, 1);
    return NULL;
}

static void v0_beam_release_stage(struct v0_beam_state *beam)
{
    if (beam && beam->stage) {
        v0_return_free_buf(beam->stage);
        beam->stage = NULL;
    }
}

/* Require consistent source dimensions AND camera cadence across distinct
 * fields. A held field, snow or a brief misclassification cannot change mode. */
struct v0_standard_watch {
    uint32_t seq;
    unsigned count;
    uint64_t last_us;
};

static unsigned v0_confirm_standard(struct v0_standard_watch *watch, unsigned active,
                                     unsigned h, uint32_t ns, uint32_t seq, uint64_t now)
{
    if (!seq || h == active ||
        !((h == 240 && ns >= 16590000u && ns <= 16780000u) ||
          (h == 288 && ns >= 19900000u && ns <= 20100000u))) {
        watch->count = 0;
        return active;
    }
    if (seq == watch->seq) return active;
    if (now - watch->last_us > 60000u) watch->count = 0;
    watch->last_us = now;
    watch->seq = seq;
    if (++watch->count < 16u) return active;
    watch->count = 0;
    return h;
}

/* The first stripe starts at zero, later stripes inherit the previous
 * scaler support boundary. Budget the tightest luma/chroma deadline. */
static uint32_t v0_scaler_margin(unsigned height, unsigned rows, uint32_t ns)
{
    if (!rows || (height != 240u && height != 288u)) return 0;
    double period = ns * 0.001;
    double line = period / (height == 240u ? 262.5 : 312.5);
    double margin = 0;
    for (unsigned row = RK_BEAM_ROWS; row < height; row += RK_BEAM_ROWS) {
        /* Negative shift gives the earliest luma boundary. */
        unsigned y = rk_scale_ready_bottom(row, height, V0_PANEL_H, -3);
        unsigned uv = 2u * rk_scale_ready_bottom(row / 2, height / 2, V0_PANEL_H / 2, 0);
        unsigned top = y < uv ? y : uv;
        double deficit = row * line - top * period / rows;
        if (deficit > margin) margin = deficit;
    }
    return (uint32_t)(margin + 0.5);
}

/* Only called before starting the clock worker. No blanking or retries. */
static int v0_beam_fixed_start(struct v0_beam_state *beam, unsigned height)
{
    uint32_t check[64] = {0};
    beam->fixed_height = height;
    if (!V0.timing_ready || !V0H.timing_set || !V0H.timing_get) return 0;
    const struct rk_beam_ring *ring = beam->startup_ring;
    uint32_t ns = ring ? __atomic_load_n(&ring->field_ns, __ATOMIC_ACQUIRE) : 0;
    uint32_t ready = ring ? __atomic_load_n(&ring->first_ready_us, __ATOMIC_ACQUIRE) : 0;
    int32_t skew = ring ? __atomic_load_n(&ring->skew_ppm_x100, __ATOMIC_RELAXED) : 0;
    uint32_t nominal = height == 288u ? 20000000u : 16683333u;
    /* field_ns requires eight validated camera pairs. Reject stale or
     * mismatched evidence before selecting the one permitted timing. */
    int fresh = ready && (uint32_t)v0_now_us() - ready <= 2u * (nominal / 1000u) &&
                ns >= nominal - nominal / 200u && ns <= nominal + nominal / 200u &&
                skew >= -RK_BEAM_MAX_SKEW_PPM_X100 && skew <= RK_BEAM_MAX_SKEW_PPM_X100;
    if (!rk_beam_choose_timing_mode(height, fresh ? ns : 0, fresh ? skew : 0,
                                    0, 1, &beam->set_h, &beam->set_v)) return 0;
    beam->transition = (height == 288u) + (V0.timing_modified ? 2u : 0u);
    if (fresh) {
        uint32_t corrected = (uint32_t)(ns * (1.0 + skew * 1.0e-8) + 0.5);
        uint32_t margin = v0_scaler_margin(height, beam->set_v, corrected);
        uint32_t period = (corrected + 500u) / 1000u;
        uint32_t offset = v0_start_delay[beam->transition] + period - margin;
        uint32_t wait = rk_safe_start_wait((uint32_t)v0_now_us(), ready, corrected, height,
                                           beam->set_v, offset, (uint32_t)rk_beam_base_aim(&beam->pacer));
        if (wait) usleep(wait);
    }
    V0.timing_modified = 1;
    beam->modeset_us = v0_now_us();
    return v0_child_set_timing(V0H.timing_set, V0.disp, beam->set_h, beam->set_v) == 0 &&
           V0H.timing_get(V0.disp, check) == 0 &&
           check[V0_T_H] == beam->set_h && check[V0_T_V] == beam->set_v;
}

static void v0_beam_start_mode(struct v0_beam_state *beam, unsigned fixed_height, int mode, int margin_us,
                               const struct rk_beam_ring *ring)
{
    *beam = (struct v0_beam_state){ .clock_fd = -1, .cmd_fd = -1, .pipe_wr = -1,
                                    .wake_in_fd = -1, .wake_out_fd = -1, .mode = mode, .startup_ring = ring };
    pthread_mutex_init(&beam->mu, NULL);
    pthread_mutex_init(&beam->state_mu, NULL);
    beam->state_mu_init = 1;
    rk_beam_pacer_init(&beam->pacer);
    rk_beam_pacer_set_init_window(&beam->pacer, RK_BEAM_INIT_WINDOW_FIELDS);
    if (mode == 1) beam->pacer.phase_aligned = 1u;
    rk_beam_pacer_set_phaselock(&beam->pacer, fixed_height != 0u);
    beam->margin_us = margin_us;
    rk_beam_set_margin(&beam->pacer, margin_us);
    v0_bilinear_rows_reset(&beam->scale_cache[0]);
    v0_bilinear_rows_reset(&beam->scale_cache[1]);
    beam->scale_cache[0].bars = beam->bars[0];
    beam->scale_cache[1].bars = beam->bars[1];
    v0_bilinear_map_init(&v0_bilinear_filter_g, v0_width);
    beam->panel_sync_allowed = 0;

    char build[PROP_VALUE_MAX] = {0};
    if (!__system_property_get("ro.build.version.incremental", build) || strcmp(build, "38460") != 0)
        return;
    if (!V0.disp || !V0H.wait_sync || !V0H.timing_get) return;

    int out_fd[2] = {-1, -1};
    if (pipe(out_fd) < 0) return;
    if (fcntl(out_fd[0], F_SETFL, O_NONBLOCK) < 0 || fcntl(out_fd[1], F_SETFL, O_NONBLOCK) < 0 ||
        fcntl(out_fd[0], F_SETFD, FD_CLOEXEC) < 0 || fcntl(out_fd[1], F_SETFD, FD_CLOEXEC) < 0) {
        close(out_fd[0]);
        close(out_fd[1]);
        return;
    }

    if (fixed_height && !v0_beam_fixed_start(beam, fixed_height)) {
        close(out_fd[0]);
        close(out_fd[1]);
        beam->failed = 1;
        return;
    }
    if (fixed_height && rk_pll_trim_open(&beam->pll) == 0)
        rk_beam_pacer_set_pll(&beam->pacer, 1);

    beam->clock_fd = out_fd[0];
    beam->pipe_wr = out_fd[1];
    beam->stop_req = 0;
    if (pthread_create(&beam->clock_tid, NULL, v0_beam_clock_thread, beam) != 0) {
        rk_pll_trim_close(&beam->pll);
        close(out_fd[0]);
        close(out_fd[1]);
        beam->clock_fd = -1;
        beam->pipe_wr = -1;
        return;
    }
    beam->clock_thread_up = 1;
}

static void v0_beam_release_front(struct v0_beam_state *beam)
{
    v0_beam_release_stage(beam);
    if (beam->front) {
        v0_retire_beam_front(beam->front);
        beam->front = NULL;
    }
    beam->handover = V0_BEAM_WHOLE;
    beam->arming_started_us = 0;
    beam->arming_push_us = 0;
    beam->arming_push_ret = 0;
    beam->seed = 0;
    beam->completed_us = 0;
    beam->genlock_pushed_us = 0;
    beam->target = 0;
}

/* Give the front up, and count why (only a front that was there). */
static void v0_beam_lose_front(struct v0_beam_state *beam, struct rk_beam_ring *ring, unsigned why)
{
    if (beam->front && ring) __atomic_add_fetch(&ring->lost[why], 1u, __ATOMIC_RELAXED);
    v0_beam_release_front(beam);
}

static void v0_beam_request_restore(struct v0_beam_state *beam)
{
    if (beam && beam->clock_thread_up) {
        pthread_mutex_lock(&beam->mu);
        beam->pll_trim_req = 0.0;
        beam->pend_cmd = (struct v0_beam_cmd){ .op = V0_BEAM_CMD_RESTORE, .gen = ++beam->cmd_gen };
        pthread_mutex_unlock(&beam->mu);
        return;
    }
    v0_restore_panel_mode();
}

static void v0_beam_disarm(struct v0_beam_state *beam, struct rk_beam_ring *ring, int miss, int permanent)
{
    if (ring) {
        __atomic_store_n(&ring->enabled, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
        while (rk_beam_peek(ring)) rk_beam_consume(ring);
        if (beam->front && miss) __atomic_add_fetch(&ring->misses, 1u, __ATOMIC_RELAXED);
    }
    v0_beam_lose_front(beam, beam->stop_req ? NULL : ring, RK_BEAM_LOST_SIGNAL);
    beam->tracing = 0;
    if (permanent) {
        beam->failed = 1;
        if (!beam->fixed_height) v0_beam_request_restore(beam);
    }
}

static void v0_beam_stop(struct v0_beam_state *beam, struct rk_beam_ring *ring)
{
    beam->stop_req = 1;
    if (beam->worker_up) {
        pthread_join(beam->worker_tid, NULL);
        beam->worker_up = 0;
    }
    v0_beam_disarm(beam, ring, 0, 0);
    if (beam->clock_thread_up) {
        pthread_join(beam->clock_tid, NULL);
        beam->clock_thread_up = 0;
        pthread_mutex_destroy(&beam->mu);
    }
    if (beam->state_mu_init) {
        pthread_mutex_destroy(&beam->state_mu);
        beam->state_mu_init = 0;
    }
    if (beam->wake_out_fd >= 0) close(beam->wake_out_fd);
    if (beam->cmd_fd >= 0) close(beam->cmd_fd);
    if (beam->pipe_wr >= 0) close(beam->pipe_wr);
    if (beam->clock_fd >= 0) close(beam->clock_fd);
    rk_pll_trim_close(&beam->pll);
    /* VIDEO0 close or JIT entry restores stock. PAL/NTSC go directly to the new rate. */
    *beam = (struct v0_beam_state){.clock_fd = -1, .cmd_fd = -1, .pipe_wr = -1,
                                    .wake_in_fd = -1, .wake_out_fd = -1};
}

static int v0_beam_send_panel_cmd(struct v0_beam_state *beam, struct rk_beam_ring *ring,
                                  uint32_t op, unsigned height, uint64_t target_at_us)
{
    if (beam->fixed_height || !beam->panel_sync_allowed || !V0.timing_ready ||
        (!beam->clock_thread_up && beam->cmd_fd < 0))
        return 0;
    uint32_t field_ns = ring ? __atomic_load_n(&ring->field_ns, __ATOMIC_RELAXED) : 0u;
    uint32_t warm_x100 = ring ? __atomic_load_n(&ring->warm_ppm_x100, __ATOMIC_RELAXED) : 0u;
    int32_t skew_x100 = ring ? __atomic_load_n(&ring->skew_ppm_x100, __ATOMIC_RELAXED) : 0;
    uint32_t h = 0, v = 0;
    if (!rk_beam_choose_timing_mode(height, field_ns, skew_x100, warm_x100,
                                    beam->pacer.pll_locked, &h, &v))
        return 0;

    if (beam->pacer.pll_locked && field_ns)
        rk_beam_pacer_set_pll_fit(&beam->pacer, h, v, field_ns, skew_x100);

    struct v0_beam_cmd cmd = {
        .op = op,
        .gen = ++beam->cmd_gen,
        .h = h,
        .v = v,
        .target_at_us = target_at_us,
    };
    if (beam->clock_thread_up) {
        pthread_mutex_lock(&beam->mu);
        beam->pll_trim_req = beam->pacer.pll_locked ? beam->pacer.pll_trim_ppm : 0.0;
        beam->pend_cmd = cmd;
        pthread_mutex_unlock(&beam->mu);
    } else if (write(beam->cmd_fd, &cmd, sizeof(cmd)) != sizeof(cmd)) {
        beam->cmd_gen--;
        return 0;
    }
    V0.timing_modified = 1;
    beam->pending_op = op;
    beam->set_h = h;
    beam->set_v = v;
    beam->last_cmd_us = v0_now_us();
    if (ring)
        __atomic_add_fetch(&ring->panel_syncs, 1u, __ATOMIC_RELAXED);
    return 1;
}

static int v0_beam_scale_stripe(struct v0_beam_state *beam, struct rk_beam_ring *ring,
                                v0_buf_t *dst, uint32_t field, uint16_t slot, uint32_t sgen,
                                unsigned height, unsigned end, int32_t vshift,
                                unsigned from_y, unsigned ready_y,
                                unsigned from_uv, unsigned ready_uv)
{
    if (!dst || !beam->frames || slot < 1u || slot > RK_BEAM_CANVAS_SLOTS) return 0;
    /* Pin the growing NV12 slot before verifying its generation so rk_canvas_reserve
     * cannot reallocate it while we scale directly out of it. */
    __atomic_store_n(&ring->reader_slot, (uint32_t)slot, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&ring->slot_gen[slot - 1u], __ATOMIC_SEQ_CST) != sgen ||
        field == __atomic_load_n(&ring->invalid_field, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
        return 0;
    }
    const struct rk_nv12_pixels *px = &beam->frames[slot - 1u].pixels;
    v0_vshift = vshift;
    /* This worker is the one writer of the buffer it holds, so side bars it wrote stay. */
    if (beam->bars_dst != dst->y || beam->bars_width != v0_width) {
        beam->bars_dst = dst->y;
        beam->bars_width = v0_width;
        memset(beam->bars, 0, sizeof(beam->bars));
    }
    /* Bilinear at both bandwidths: under half the cubic scaler's work, and every
     * microsecond here comes out of the stripe's scanout margin. The ready rows are the
     * cubic ones, which include every row the bilinear filter reads. */
    v0_scale_nv12_span_bilinear_cached(px->y, px->uv, height, 0u, end,
                                       from_y, ready_y, from_uv, ready_uv,
                                       dst->y, dst->uv, dst->stride, beam->scale_cache, field);
    __atomic_store_n(&ring->reader_slot, 0u, __ATOMIC_SEQ_CST);
    if (ready_y > from_y) {
        v0_flush_rows(dst->y, dst->stride, from_y, ready_y, beam->bars[0]);
        beam->rendered_y = ready_y;
    }
    if (ready_uv > from_uv) {
        v0_flush_rows(dst->uv, dst->stride, from_uv, ready_uv, beam->bars[1]);
        beam->rendered_uv = ready_uv;
    }
    return 1;
}

static int v0_finish_field(struct v0_beam_state *beam)
{
    if (beam->fixed_height) {
        /* Static runs on the decoder's own line count. Shown like any field, but neither the
         * phase nor the margin follows it: the panel holds the camera's last rate and the race
         * goes on in phase when the signal is back. */
        if (beam->loose[beam->field & 1u]) {
            rk_beam_pacer_begin_field(&beam->pacer);
            return 0;
        }
        return rk_safe_window(&beam->pacer, beam->clock.period_us);
    }
    return rk_beam_pacer_finish_field(&beam->pacer, beam->clock.period_us);
}

static void v0_beam_handle_window_decision(struct v0_beam_state *beam, struct rk_beam_ring *ring,
                                           unsigned height)
{
    __atomic_store_n(&ring->lead_us, beam->pacer.last_third_lead, __ATOMIC_RELAXED);
    if (beam->fixed_height && beam->pacer.pll_locked) {
        uint32_t ns = __atomic_load_n(&ring->field_ns, __ATOMIC_RELAXED);
        int32_t skew = __atomic_load_n(&ring->skew_ppm_x100, __ATOMIC_RELAXED);
        /* Low-pass the source frequency separately from phase correction.
         * Never integrate a stripe scheduling delay into the camera estimate. */
        double prior = beam->pacer.pll_fit_ppm;
        rk_beam_pacer_set_pll_fit(&beam->pacer, beam->set_h, beam->set_v, ns, skew);
        if (beam->have_fit)
            beam->pacer.pll_fit_ppm = prior + 0.125 * (beam->pacer.pll_fit_ppm - prior);
        if (ns) beam->have_fit = 1;
        /* The panel's timing is chosen once, for the camera of that moment. Another one (a channel
         * further, or one that sends no half lines) can lie outside the trim: the race is then lost
         * again and again and the picture judders. Three seconds of that ask the viewer for a new
         * timing. A new one fits within RK_BEAM_PLL_FIT_PPM, far from this limit. */
        const int off = ns && rk_beam_absd(beam->pacer.pll_off_ppm) > rk_beam_pll_most(&beam->pacer) - V0_BEAM_TRIM_ROOM;
        beam->off_windows = off ? beam->off_windows + 1u : 0u;
        uint32_t h = 0, v = 0;
        if (beam->off_windows >= V0_BEAM_OFF_WINDOWS) {
            beam->off_windows = 0;
            if (rk_beam_choose_timing_mode(beam->fixed_height, ns, skew, 0, 1, &h, &v) &&
                (h != beam->set_h || v != beam->set_v))
                __atomic_store_n(&beam->retime, 1, __ATOMIC_RELEASE);
        }
    }
    if (beam->fixed_height) {
        struct rk_beam_pacer *p = &beam->pacer;
        p->need_phase_sync = p->fallback_whole = 0;
        if (!p->phase_aligned) v0_beam_lose_front(beam, ring, RK_BEAM_LOST_PHASE);
        if (p->pll_locked) {
            if (beam->clock_thread_up) pthread_mutex_lock(&beam->mu);
            p->pll_trim_ppm = rk_safe_predict(p, beam->clock.period_us, beam->applied_ppm);
            beam->hold_ppm = p->pll_fit_ppm;
            beam->phase_sample_us = v0_now_us();
            beam->pll_trim_req = p->pll_trim_ppm;
            if (beam->clock_thread_up) pthread_mutex_unlock(&beam->mu);
        }
        return;
    }
    if (beam->clock_thread_up && beam->pacer.pll_locked) {
        pthread_mutex_lock(&beam->mu);
        beam->hold_ppm = beam->pacer.pll_fit_ppm;
        beam->phase_sample_us = v0_now_us();
        beam->pll_trim_req = beam->pacer.pll_trim_ppm;
        pthread_mutex_unlock(&beam->mu);
    }
    if (beam->mode == 1) {
        /* Safe Genlock never executes black phase-resync blinks or enters fallback. */
        beam->pacer.need_phase_sync = 0u;
        beam->pacer.fallback_whole = 0u;
        return;
    }
    if (beam->pacer.fallback_whole) {
        /* Budget of panel re-syncs + 3 consecutive 30-field bad windows exhausted:
         * fall back to stable whole-field presentation and schedule automatic retry after 5 s. */
        beam->fallback_since = v0_now_us();
        beam->fail_reason = 5;
        /* Keep the matched 59.94/50 Hz panel timing: restoring stock mode here made the
         * picture jump/turn green. Whole fields simply go out at the same rate; retry later. */
        v0_beam_disarm(beam, ring, 1, 0);
        return;
    }
    if (beam->pacer.need_phase_sync) {
        if (beam->front)
            __atomic_add_fetch(&ring->misses, 1u, __ATOMIC_RELAXED);
        v0_beam_release_front(beam);
        uint64_t target_at = beam->clock.edge_us + beam->pacer.phase_shift_us;
        if (v0_beam_send_panel_cmd(beam, ring, V0_BEAM_CMD_PHASE, height, target_at)) {
            /* Ignore stripes produced while changing timing. */
            v0_beam_disarm(beam, ring, 0, 0);
        } else {
            /* Passive mode without panel_sync permission: keep measuring until phase fits */
            beam->pacer.need_phase_sync = 0u;
        }
    }
}

/* PhaseLock acquisition and recovery: show the field that was just scaled to measure its
 * lead, instead of dropping it and having the viewer scale the same field again. The last
 * field of an acquisition becomes the front, so racing can start on the next one. */
static void v0_beam_show_stage(struct v0_beam_state *beam, struct rk_beam_ring *ring,
                               v0_buf_t *buf, uint32_t slot, uint32_t sgen, int as_front)
{
    uint64_t push_us = 0u;
    uint32_t push_ret = 0u;
    if (v0_push_stage_ex(buf, as_front, NULL, &push_us, &push_ret) != 0) {
        v0_return_free_buf(buf);
        return;   /* the viewer still presents this field */
    }
    beam->staged_slot = slot;
    beam->staged_gen = sgen;
    beam->last_progress = push_us;
    __atomic_add_fetch(&ring->shown, 1u, __ATOMIC_RELAXED);
    if (beam->clock.edge_us && beam->clock.period_us && push_us >= beam->clock.edge_us) {
        uint64_t edge = beam->clock.edge_us + ((push_us + V0_BEAM_LATCH_US - beam->clock.edge_us) /
                                               beam->clock.period_us + 1u) * beam->clock.period_us;
        rk_beam_age_add(ring, rk_beam_row_time(&beam->clock, edge, V0_PANEL_H / 2u), beam->stage_mid_us,
                        beam->height / RK_BEAM_ROWS);
    }
    if (!as_front) return;
    beam->front = buf;
    beam->handover = V0_BEAM_ARMING;
    beam->arming_started_us = beam->arming_push_us = push_us;
    beam->arming_push_ret = push_ret;
    beam->completed_us = push_us;
    beam->period = beam->clock.period_us;
    beam->seed = 0;
}

/* Caller holds state_mu and has the slot pinned, so its generation cannot move. */
static int v0_beam_field_shown(const struct v0_beam_state *beam, const struct rk_beam_ring *ring,
                               uint32_t slot)
{
    return beam->fixed_height && slot && slot <= RK_BEAM_CANVAS_SLOTS && beam->staged_slot == slot &&
           __atomic_load_n(&ring->slot_gen[slot - 1u], __ATOMIC_ACQUIRE) == beam->staged_gen;
}

/* Scale one stripe into `beam->stage` for whole-field presentation (Genlock or Arming handover).
 * When `as_front` is non-zero, promotes the completed frame to `beam->front` so display keeps
 * streaming live frames while waiting for confirmed scanout ownership. */
static void v0_beam_stage_stripe(struct v0_beam_state *beam, struct rk_beam_ring *ring,
                                 unsigned height, uint32_t field, uint16_t slot, uint32_t sgen,
                                 unsigned row, unsigned end, int32_t vshift,
                                 unsigned from_y, unsigned ready_y,
                                 unsigned from_uv, unsigned ready_uv, int has_write,
                                 int as_front)
{
    if (!row) {
        v0_beam_release_stage(beam);
        beam->stage = v0_borrow_free_buf();
        beam->bars_dst = NULL;
        beam->field = field;
        beam->next_row = 0u;
        beam->rendered_y = 0u;
        beam->rendered_uv = 0u;
    }
    if (!beam->stage || field != beam->field || row != beam->next_row) {
        v0_beam_release_stage(beam);
        beam->aborted_field = field;
        rk_beam_consume(ring);
        return;
    }
    if (has_write && !v0_beam_scale_stripe(beam, ring, beam->stage, field, slot, sgen,
                                           height, end, vshift,
                                           from_y, ready_y, from_uv, ready_uv)) {
        v0_beam_release_stage(beam);
        beam->aborted_field = field;
        rk_beam_consume(ring);
        return;
    }
    rk_beam_consume(ring);
    beam->next_row = end;
    beam->last_progress = v0_now_us();
    if (end != height) return;

    v0_buf_t *ready_buf = beam->stage;
    beam->stage = NULL;
    if (as_front) {
        uint64_t push_us = 0u;
        uint32_t push_ret = 0u;
        if (v0_push_stage_ex(ready_buf, 1, beam->front, &push_us, &push_ret) == 0) {
            beam->front = ready_buf;
            if (!beam->arming_started_us) beam->arming_started_us = push_us;
            beam->arming_push_us = push_us;
            beam->arming_push_ret = push_ret;
            beam->completed_us = beam->syncing_since = beam->last_progress = push_us;
            __atomic_add_fetch(&ring->shown, 1u, __ATOMIC_RELAXED);
        } else {
            v0_return_free_buf(ready_buf);
        }
        return;
    }
    if (v0_push_stage_frame(ready_buf) == 0) {
        uint64_t pushed_us = v0_now_us();
        beam->completed_us = beam->syncing_since = beam->last_progress = pushed_us;
        beam->genlock_pushed_us = pushed_us;
        __atomic_add_fetch(&ring->shown, 1u, __ATOMIC_RELAXED);
        if (!beam->pacer.fallback_whole) {
            beam->pacer.phase_aligned = 1u;
            rk_beam_pacer_begin_field(&beam->pacer);
            rk_beam_pacer_observe_row(&beam->pacer, &beam->clock, 0u, pushed_us);
            if (v0_finish_field(beam))
                v0_beam_handle_window_decision(beam, ring, height);
        }
    } else {
        v0_return_free_buf(ready_buf);
    }
}

static void v0_beam_update(struct v0_beam_state *beam, struct rk_beam_ring *ring, unsigned height)
{
    rk_beam_set_margin(&beam->pacer, __atomic_load_n(&beam->margin_us, __ATOMIC_RELAXED));
    const double most_ppm = __atomic_load_n(&beam->most_ppm, __ATOMIC_RELAXED);
    beam->pacer.pll_most_ppm = most_ppm > beam->pll.max_ppm ? beam->pll.max_ppm : most_ppm;
    if (beam->clock_fd < 0 || !ring || beam->failed) return;

    struct v0_beam_clock_msg sample = {0};
    ssize_t n;
    while ((n = read(beam->clock_fd, &sample, sizeof(sample))) == sizeof(sample)) {
        beam->clock = sample.clock;
        if (sample.clock.period_us) {
            uint32_t mhz = (uint32_t)(1000000000ull / sample.clock.period_us);
            __atomic_store_n(&ring->panel_hz_milli, mhz, __ATOMIC_RELAXED);
        }
    }
    if (n == 0) {
        beam->fail_reason = 1;
        v0_beam_disarm(beam, ring, 1, 1);
        close(beam->clock_fd);
        beam->clock_fd = -1;
        return;
    }

    uint64_t now = v0_now_us();
    uint32_t reset = __atomic_load_n(&ring->reset, __ATOMIC_ACQUIRE);
    if (reset != beam->reset || (height && beam->height && height != beam->height)) {
        beam->reset = reset;
        beam->syncing_since = now;
        v0_beam_lose_front(beam, ring, RK_BEAM_LOST_SIGNAL);
        rk_beam_pacer_reset_signal(&beam->pacer);
        if (beam->mode == 1) beam->pacer.phase_aligned = 1u;
        beam->height = height;
        beam->aborted_field = 0;
    }
    /* A command write only queues a request. Require a successful result,
     * matching timing readback and stable sync before arming the front buffer. */
    if (beam->pending_op) {
        uint64_t tmo = beam->clock_thread_up ? 4000000u : 1500000u;
        if (now - beam->last_cmd_us > tmo) {
            /* Stop the clock thread before restoring an unacknowledged panel command.
             * Fixed-rate PhaseLock keeps its timing until JIT entry or VIDEO0 close. */
            const int restore = !beam->fixed_height;
            v0_beam_stop(beam, ring);
            if (restore) v0_restore_panel_mode();
            beam->failed = 1;
            beam->fail_reason = 2;
            return;
        }
        if (beam->cmd_gen != sample.ack_gen) return;
        beam->last_missed_us = sample.missed_us;
        if (sample.ack_ok && !beam->clock.edge_us) return;
        if (!sample.ack_ok || sample.cur_h != beam->set_h || sample.cur_v != beam->set_v) {
            beam->fail_reason = !sample.ack_ok ? 3 : 4;
            v0_beam_disarm(beam, ring, 1, 1);
            return;
        }
        if (beam->pending_op == V0_BEAM_CMD_PHASE && beam->pacer.need_phase_sync)
            rk_beam_pacer_mark_synced(&beam->pacer);
        beam->pending_op = V0_BEAM_CMD_NONE;
    }
    if (!beam->fixed_height && height != 240u && height != 288u) {
        beam->syncing_since = 0;
        if (beam->front) v0_beam_release_front(beam);
        return;
    }
    if (!beam->syncing_since || beam->height != height) beam->syncing_since = now;
    beam->height = height;
    /* Keep beam->front armed continuously across brief signal noise/stalls (tinkerglass chase
     * philosophy); release if Arming has not confirmed within 250 ms of arming_started_us
     * (never postponed by intermediate stage pushes) or after > 2 s of zero progress. */
    uint64_t arming_ref = beam->arming_started_us ? beam->arming_started_us : beam->arming_push_us;
    uint64_t progress_ref = beam->completed_us ? beam->completed_us : beam->arming_push_us;
    if (beam->front &&
        ((beam->handover == V0_BEAM_ARMING && arming_ref &&
          now > arming_ref + 250000u &&
          !v0_beam_front_active(beam->front, beam->arming_push_us, beam->arming_push_ret, beam->clock.edge_us)) ||
         now > progress_ref + 2000000u)) {
        v0_beam_lose_front(beam, ring, RK_BEAM_LOST_STALL);
        beam->syncing_since = now;
    }

    if (beam->pacer.fallback_whole) {
        if (beam->fallback_since && now - beam->fallback_since >= RK_BEAM_FALLBACK_RETRY_US) {
            beam->fallback_since = 0;
            beam->syncing_since = now;
            rk_beam_pacer_reset_signal(&beam->pacer);
        } else if (beam->front) {
            v0_beam_release_front(beam);
        }
    }

    if (!beam->fixed_height && beam->mode != 1 && !beam->pacer.fallback_whole &&
        !beam->front && !beam->pending_op && now - beam->syncing_since > 3000000u) {
        uint32_t fns = __atomic_load_n(&ring->field_ns, __ATOMIC_RELAXED);
        v0_beam_disarm(beam, ring, 0, 0);
        if (!fns) v0_beam_request_restore(beam);
        beam->syncing_since = now;
        beam->cooldown_until = now + RK_BEAM_FALLBACK_RETRY_US;
        beam->unlocked_since = 0;
        return;
    }

    uint32_t field_ns = __atomic_load_n(&ring->field_ns, __ATOMIC_RELAXED);

    if (beam->fixed_height && (!field_ns || height != beam->fixed_height ||
        !rk_beam_clock_matches(&beam->clock, height))) {
        /* Hold frequency, never a saturated phase catch-up command, through RF loss. */
        if (beam->tracing) {
            v0_beam_disarm(beam, ring, 0, 0);
            if (beam->clock_thread_up && beam->pacer.pll_locked) {
                pthread_mutex_lock(&beam->mu);
                beam->pll_trim_req = beam->pacer.pll_fit_ppm;
                pthread_mutex_unlock(&beam->mu);
            }
        }
        rk_beam_pacer_reset_signal(&beam->pacer);
        return;
    }
    /* Switch panel from stock 100 Hz (or wrong standard) to matched 59.94 / 50.00 Hz rate
     * once camera cadence is locked (field_ns != 0) and any cooldown has elapsed! */
    if (!rk_beam_clock_matches(&beam->clock, height)) {
        v0_beam_release_front(beam);
        if (!field_ns || (beam->cooldown_until && now < beam->cooldown_until)) {
            beam->syncing_since = now;
            return;
        }
        beam->cooldown_until = 0;
        if (now - beam->last_cmd_us >= 250000u)
            (void)v0_beam_send_panel_cmd(beam, ring, V0_BEAM_CMD_RATE, height, 0u);
        return;
    }

    beam->unlocked_since = 0;

    if (!beam->tracing) {
        beam->tracing = 1;
        __atomic_store_n(&ring->enabled, 1u, __ATOMIC_RELEASE);
    }

    /* PhaseLock skips stripes without an edge from the last two periods (rk_beam_can_write_lead), so
     * the front would stand still: one missed VSync is fine, after that whole fields. */
    if (beam->clock.edge_us == 0u || now < beam->clock.edge_us ||
        now - beam->clock.edge_us > (beam->fixed_height ? 3u : 10u) * beam->clock.period_us) {
        if (beam->fixed_height) {
            while (rk_beam_peek(ring)) rk_beam_consume(ring);
            v0_beam_lose_front(beam, ring, RK_BEAM_LOST_CLOCK);
            rk_beam_pacer_reset_signal(&beam->pacer);
        }
        /* Transient VSync wait gap: skip active writes for the current field only */
        beam->target = 0;
        return;
    }

    /* Consume available stripes. Single late stripes abort ONLY the current field! */
    for (unsigned work = 0; work < RK_BEAM_SLOTS; work++) {
        const struct rk_beam_stripe *s = rk_beam_peek(ring);
        if (!s) break;
        unsigned row = s->row, end = s->end ? s->end : (row + RK_BEAM_ROWS);
        uint32_t field = s->field;
        uint16_t slot = s->slot;
        uint32_t sgen = s->slot_gen;
        const uint64_t ready_us = s->ready_us;

        int genlock_stage = (beam->mode == 1) || beam->pacer.fallback_whole;

        if (!field || s->height != height || row >= end || (row & 1u) || (end & 1u) || end > height ||
            field == __atomic_load_n(&ring->invalid_field, __ATOMIC_ACQUIRE)) {
            rk_beam_consume(ring);
            if (genlock_stage && field == beam->field) v0_beam_release_stage(beam);
            if (beam->target && field == beam->field) {
                beam->aborted_field = field;
                beam->target = 0;
            }
            continue;
        }

        if (field == beam->aborted_field) {
            rk_beam_consume(ring);
            continue;
        }
        if (!row) beam->loose[field & 1u] = 0u;
        if (s->loose) beam->loose[field & 1u] = 1u;

        unsigned top = rk_scale_row_start(row, height, V0_PANEL_H);
        unsigned bottom = 2u * rk_scale_row_start(end / 2u, height / 2u, V0_PANEL_H / 2u);
        unsigned from_y = row ? beam->rendered_y : 0u;
        unsigned from_uv = row ? beam->rendered_uv : 0u;
        unsigned ready_y = rk_scale_ready_bottom(end, height, V0_PANEL_H, s->vshift);
        unsigned ready_uv = rk_scale_ready_bottom(end / 2u, height / 2u, V0_PANEL_H / 2u, 0);
        unsigned write_top = 0u, write_bot = 0u;
        int has_write = rk_beam_write_span(from_y, ready_y, from_uv, ready_uv, &write_top, &write_bot);

        /* Safe Genlock mode (and fallback-to-Genlock): pre-scale stripes into a staging buffer
         * and flip whole fields cleanly on VSync without falling back to 100 Hz. */
        if (genlock_stage) {
            v0_beam_stage_stripe(beam, ring, height, field, slot, sgen, row, end, s->vshift,
                                 from_y, ready_y, from_uv, ready_uv, has_write, 0);
            continue;
        }

        /* Phase-measurement mode prior to locking VSync phase & seeding `beam->front`:
         * pre-scale into a staging buffer so pacer measures real scale + flush cost. */
        if (!beam->pacer.phase_aligned) {
            if (!row) {
                v0_beam_release_stage(beam);
                beam->stage = v0_borrow_free_buf();
                beam->bars_dst = NULL;
                beam->field = field;
                beam->next_row = 0u;
                beam->rendered_y = 0u;
                beam->rendered_uv = 0u;
                rk_beam_pacer_begin_field(&beam->pacer);
            }
            if (beam->fixed_height && (!beam->stage || field != beam->field || row != beam->next_row)) {
                v0_beam_release_stage(beam);
                beam->aborted_field = field;
                rk_beam_consume(ring);
                continue;
            }
            if (beam->stage && field == beam->field && row == beam->next_row && has_write) {
                if (!v0_beam_scale_stripe(beam, ring, beam->stage, field, slot, sgen,
                                          height, end, s->vshift,
                                          from_y, ready_y, from_uv, ready_uv)) {
                    v0_beam_release_stage(beam);
                    beam->aborted_field = field;
                    rk_beam_consume(ring);
                    continue;
                }
                beam->next_row = end;
            }
            if (row <= height / 2u && end > height / 2u) beam->stage_mid_us = ready_us;
            rk_beam_pacer_observe_row(&beam->pacer, &beam->clock, has_write ? write_top : top, v0_now_us());
            rk_beam_consume(ring);
            if (end == height) {
                v0_buf_t *done = NULL;
                if (beam->fixed_height && beam->next_row == height) {
                    done = beam->stage;
                    beam->stage = NULL;
                }
                v0_beam_release_stage(beam);
                if (v0_finish_field(beam))
                    v0_beam_handle_window_decision(beam, ring, height);
                int ready = beam->pacer.phase_aligned && !beam->front;
                if (done) v0_beam_show_stage(beam, ring, done, slot, sgen, ready);
                if (ready && !beam->front) beam->seed = 1;
            }
            continue;
        }

        /* The viewer can still be pushing a whole field when this worker arms its front. That
         * field then stays on screen while the stripes go into a buffer nobody sees. */
        if (!row && beam->front && v0_beam_front_covered(beam->front))
            v0_beam_lose_front(beam, ring, RK_BEAM_LOST_COVERED);

        if (!beam->front) {
            v0_beam_release_stage(beam);
            beam->seed = 1;
            beam->handover = V0_BEAM_WHOLE;
            rk_beam_consume(ring);
            continue;
        }

        /* Half a refresh over the lead this front runs at: a late first stripe belongs to the scan
         * it just missed, and the rows after it can still make that one. */
        uint32_t max_start = RK_BEAM_MAX_START_LEAD_US;
        if (beam->fixed_height) {
            max_start = beam->clock.period_us / 2u + (uint32_t)(beam->pacer.last_third_lead > 0 ? beam->pacer.last_third_lead : 0);
            if (max_start > beam->clock.period_us) max_start = beam->clock.period_us;
        }
        now = v0_now_us();
        if (beam->handover != V0_BEAM_RACING) {
            if (!row) {
                unsigned win_top = has_write ? write_top : top;
                unsigned win_bot = has_write ? write_bot : bottom;
                uint64_t target = rk_beam_target_window(&beam->clock, now, win_top, win_bot,
                                                        rk_beam_write_guard(&beam->pacer), max_start);
                /* In phase, the VSync that latches the front comes after this stripe, so a front
                 * pushed at the end of the last field is never active yet here. PhaseLock may
                 * still write ahead of that VSync: the panel is not reading the front, and the
                 * stripes stay ahead of the scan that follows. */
                if (!v0_beam_front_active(beam->front, beam->arming_push_us,
                                          beam->arming_push_ret, beam->clock.edge_us) &&
                    !(beam->fixed_height && target >= beam->arming_push_us + V0_BEAM_LATCH_US))
                    target = 0u;
                if (target) {
                    v0_beam_release_stage(beam);
                    beam->handover = V0_BEAM_RACING;
                    rk_beam_pacer_begin_field(&beam->pacer);
                    beam->target = target;
                    beam->field = field;
                    beam->next_row = 0u;
                    beam->rendered_y = 0u;
                    beam->rendered_uv = 0u;
                } else {
                    /* Keep whole-field streaming cleanly while display confirms beam->front. */
                    v0_beam_stage_stripe(beam, ring, height, field, slot, sgen, row, end, s->vshift,
                                         from_y, ready_y, from_uv, ready_uv, has_write, 1);
                    continue;
                }
            } else {
                v0_beam_stage_stripe(beam, ring, height, field, slot, sgen, row, end, s->vshift,
                                     from_y, ready_y, from_uv, ready_uv, has_write, 1);
                continue;
            }
        } else if (!row) {
            if (beam->target) {
                /* Previous field missed its final stripe(s); finalize & start new field cleanly */
                if (v0_finish_field(beam))
                    v0_beam_handle_window_decision(beam, ring, height);
                beam->target = 0;
                if (!beam->front) { rk_beam_consume(ring); return; }
            }
            rk_beam_pacer_begin_field(&beam->pacer);
            unsigned win_top = has_write ? write_top : top;
            unsigned win_bot = has_write ? write_bot : bottom;
            uint64_t target = rk_beam_target_window(&beam->clock, now, win_top, win_bot,
                                                    rk_beam_write_guard(&beam->pacer), max_start);
            if (!target) {
                target = beam->clock.edge_us + ((now - beam->clock.edge_us) / beam->clock.period_us) * beam->clock.period_us;
                /* Just before a VSync the missed scan is the one after it: with the scan before as
                 * the target, every stripe of the field would count as late. */
                if (beam->fixed_height &&
                    now + max_start > rk_beam_row_time(&beam->clock, target + beam->clock.period_us, win_top))
                    target += beam->clock.period_us;
                __atomic_add_fetch(&ring->late_stripes, 1u, __ATOMIC_RELAXED);
                int32_t late = rk_beam_pacer_observe_row(&beam->pacer, &beam->clock, win_top, now);
                rk_beam_pacer_note_late_field(&beam->pacer, late);
            }
            beam->target = target;
            beam->field = field;
            beam->next_row = 0u;
            beam->rendered_y = 0u;
            beam->rendered_uv = 0u;
        }

        if (!beam->target) {
            rk_beam_consume(ring);
            continue;
        }

        if (field != beam->field || row != beam->next_row) {
            /* Missing source line / sequence break: stop only this broken field */
            rk_beam_consume(ring);
            beam->aborted_field = field;
            beam->target = 0;
            if (v0_finish_field(beam)) {
                v0_beam_handle_window_decision(beam, ring, height);
                if (!beam->front) return;
            }
            continue;
        }

        /* Static drifts through the scan: it is written whenever it comes. A tear does not show in
         * it, rows left standing do. */
        now = v0_now_us();
        if (has_write && !(beam->fixed_height && s->loose) &&
            !rk_beam_can_write_lead(&beam->clock, beam->target, now,
                                    write_top, write_bot, rk_beam_write_guard(&beam->pacer))) {
            if (beam->fixed_height) {
                /* Too late for this scan: these rows keep the last field for one refresh. The
                 * front, the clock fit and the stripes after it stay as they are. */
                __atomic_add_fetch(&ring->late_stripes, 1u, __ATOMIC_RELAXED);
                rk_beam_pacer_note_late_field(&beam->pacer,
                    rk_beam_pacer_observe_row(&beam->pacer, &beam->clock, write_top, now));
                rk_beam_age_add(ring, rk_beam_row_time(&beam->clock, beam->target, write_top) +
                                beam->clock.period_us, ready_us, 1u);
                beam->rendered_y = ready_y;
                beam->rendered_uv = ready_uv;
                rk_beam_consume(ring);
                beam->next_row = end;
                beam->last_progress = now;
                if (end != height) continue;
                beam->target = 0;
                beam->completed_us = beam->syncing_since = now;
                __atomic_add_fetch(&ring->shown, 1u, __ATOMIC_RELAXED);
                if (v0_finish_field(beam)) {
                    v0_beam_handle_window_decision(beam, ring, height);
                    if (!beam->front) return;
                }
                continue;
            }
            /* Keep scaling/writing through the late stripe to avoid mid-field abort glitches;
             * feed note_late_field so aim_lead_us widens at window end (accepts rare stripe tear). */
            __atomic_add_fetch(&ring->late_stripes, 1u, __ATOMIC_RELAXED);
            int32_t late = rk_beam_pacer_observe_row(&beam->pacer, &beam->clock, write_top, now);
            rk_beam_pacer_note_late_field(&beam->pacer, late);
        }

        if (has_write && !v0_beam_scale_stripe(beam, ring, beam->front, field, slot, sgen,
                                               height, end, s->vshift,
                                               from_y, ready_y, from_uv, ready_uv)) {
            rk_beam_consume(ring);
            beam->aborted_field = field;
            beam->target = 0;
            continue;
        }

        uint64_t post_flush_now = v0_now_us();
        int32_t lead = rk_beam_pacer_observe_row(&beam->pacer, &beam->clock,
                                                 has_write ? write_top : top, post_flush_now);
        if (has_write && lead < (int32_t)RK_BEAM_POST_FLUSH_LEAD_US) {
            __atomic_add_fetch(&ring->late_stripes, 1u, __ATOMIC_RELAXED);
            rk_beam_pacer_note_late_field(&beam->pacer, lead);
        }
        if (has_write)
            rk_beam_age_add(ring, rk_beam_row_time(&beam->clock, beam->target, write_top), ready_us, 1u);

        rk_beam_consume(ring);
        beam->next_row = end;
        beam->last_progress = post_flush_now;
        if (end == height) {
            beam->target = 0;
            beam->completed_us = beam->syncing_since = post_flush_now;
            __atomic_add_fetch(&ring->shown, 1u, __ATOMIC_RELAXED);
            if (v0_finish_field(beam)) {
                v0_beam_handle_window_decision(beam, ring, height);
                if (!beam->front) return;
            }
        }
    }
}

#ifndef _WIN32
static void *v0_beam_worker_thread(void *arg)
{
    struct v0_beam_state *beam = (struct v0_beam_state *)arg;
    struct sched_param sp = { .sched_priority = 1 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
        (void)setpriority(PRIO_PROCESS, 0, -16);
    while (!beam->stop_req) {
        struct pollfd pfd = { .fd = beam->wake_in_fd, .events = POLLIN };
        /* Stripes left by an early return: the decoder only signals an empty ring. */
        int r = poll(&pfd, 1, beam->worker_ring && rk_beam_peek(beam->worker_ring) ? 1 : 10);
        if (beam->stop_req) break;
        if (r > 0 && (pfd.revents & POLLIN)) {
            uint64_t wake;
            (void)read(beam->wake_in_fd, &wake, sizeof(wake));
        }
        if (beam->worker_ring) {
            uint32_t h = __atomic_load_n(&beam->worker_height, __ATOMIC_ACQUIRE);
            pthread_mutex_lock(&beam->state_mu);
            v0_beam_update(beam, beam->worker_ring, h);
            pthread_mutex_unlock(&beam->state_mu);
        }
        if (beam->worker_seq_ptr && beam->wake_out_fd >= 0) {
            uint32_t seq = __atomic_load_n(beam->worker_seq_ptr, __ATOMIC_ACQUIRE);
            if (seq != beam->last_fwd_seq) {
                beam->last_fwd_seq = seq;
                uint64_t w = 1u;
                (void)write(beam->wake_out_fd, &w, sizeof(w));
            }
        }
    }
    return NULL;
}

static int v0_beam_worker_start(struct v0_beam_state *beam, int wake_in_fd,
                                struct rk_beam_ring *ring, const uint32_t *seq_ptr)
{
    if (!beam || beam->worker_up || wake_in_fd < 0 || !ring || beam->clock_fd < 0) return -1;
    int out_fd = eventfd(1, EFD_NONBLOCK | EFD_CLOEXEC);
    if (out_fd < 0) return -1;
    beam->wake_in_fd = wake_in_fd;
    beam->wake_out_fd = out_fd;
    beam->worker_ring = ring;
    beam->worker_seq_ptr = seq_ptr;
    beam->last_fwd_seq = seq_ptr ? __atomic_load_n(seq_ptr, __ATOMIC_ACQUIRE) : 0u;
    if (pthread_create(&beam->worker_tid, NULL, v0_beam_worker_thread, beam) != 0) {
        close(out_fd);
        beam->wake_out_fd = -1;
        beam->wake_in_fd = -1;
        return -1;
    }
    beam->worker_up = 1;
    return 0;
}
#endif

#endif
