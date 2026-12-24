/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* CP Fusion: the job the CP runs (rk_cp_serve) and the AP's pipeline around it.
 *
 * A queue of RK_CP_SLOTS jobs (struct rk_cp_job), each with its output slot of QUAD_BLOCK combined
 * words. The AP hands chunk i to the CP and, while the CP combines it into one output slot, takes
 * the phase of chunk i-1 from another; a block's last chunk is drained before the block is sent.
 * At High and Full the AP first hands over chunks of the next block (rk_cp_submit), so the CP
 * works on while the AP finishes and sends this one. The CP combines the chunks in order with one
 * quad_state, so the FM equals quad8_ring over the same chunks (host-tested: host/tests/test_raven_suite.py, test_cp_pipe_matches_quad8_ring).
 *
 * Platform hooks for the AP part (the hook defines them; the host test defines its own):
 *   RK_CP_JOB          struct rk_cp_job *          the mailbox
 *   RK_CP_OUT          uintptr_t                   output slot 0 (the others follow it)
 *   RK_CP_INV(a, n)    drop cached lines over [a, a + n) (the CP wrote there)
 *   RK_CP_CLEAN(a, n)  write cached lines over [a, a + n) back (the CP must see them)
 *   RK_CP_TICK()       a millisecond tick
 *   RK_CP_SPIN_DECL / RK_CP_SPIN()   one poll step: spin briefly, then yield
 * Define RK_CP_SERVE_ONLY for the CP image (rk_cp_serve only). */
#ifndef RK_CP_PIPE_H
#define RK_CP_PIPE_H
#include <stdint.h>
#include <rk_cp_gen.h>
#include "rk_cp_fusion.h"
#include "quad.h"

enum { RK_CP_SLOT_BYTES = QUAD_BLOCK * 4u };

#ifndef RK_CP_JOB
#define RK_CP_JOB ((struct rk_cp_job *)(uintptr_t)RK_CP_MAILBOX)
#endif
#ifndef RK_CP_QUEUE
#define RK_CP_QUEUE ((struct rk_cp_job *)(uintptr_t)(RK_CP_MAILBOX + RK_CP_QUEUE_OFFSET))
#endif
#ifndef RK_CP_OUT
#define RK_CP_OUT ((uintptr_t)RK_CP_OUTPUT)
#endif

/* CP: run one job of the queue. Ring addresses outside [ring_lo, ring_hi) are refused.
 * RK_CP_SERVE_INV(a, n): drop the CP's cached copy of the job's input first (rk_cp_fusion.c). */
#ifndef RK_CP_SERVE_INV
#define RK_CP_SERVE_INV(a, n) ((void)0)
#endif
static inline void rk_cp_serve(struct rk_cp_job *job, struct quad_state *fusion,
                               uintptr_t ring_lo, uintptr_t ring_hi)
{
    unsigned pos = job->position, count = job->count;
    unsigned stride = job->stride & ~(unsigned)QUAD_HOLD, hold = job->stride & QUAD_HOLD;
    uintptr_t ring = job->ring;
    uint32_t ring_n = job->ring_n, slot = job->out_slot;
    unsigned valid = (stride == 2u || stride == 3u || stride == 4u) && count && count <= QUAD_BLOCK &&
                     count <= ring_n && pos < ring_n && !((pos | count | ring_n) & 3u) &&
                     ring >= ring_lo && ring < ring_hi &&
                     ring_n <= (ring_hi - ring) / (stride * 4u) && slot < RK_CP_SLOTS;
    job->error = !valid;
    if (!valid)
        return;
    {
        uint32_t first = ring_n - pos < count ? ring_n - pos : count;
        RK_CP_SERVE_INV(ring + (uintptr_t)pos * stride * 4u, first * stride * 4u);
        if (count > first)
            RK_CP_SERVE_INV(ring, (count - first) * stride * 4u);
    }
    if (job->reset) {
        fusion->previous = fusion->held = 0;
        for (unsigned a = 0; a < 4; ++a) fusion->weights[a] = fusion->noise[a] = 0;
    }
    job->power = quad8_iq_ring(fusion, (const uint32_t *)ring, ring_n, &pos,
                               (uint32_t *)(RK_CP_OUT + slot * RK_CP_SLOT_BYTES), count, stride | hold);
    job->position = pos;
}

#ifndef RK_CP_SERVE_ONLY
#ifndef RK_SMARTDEMOD_MODE
#define RK_SMARTDEMOD_MODE 0
#endif
#if RK_SMARTDEMOD_MODE
#include "rk_smart_demod.h"
extern const uint8_t quad_angle[];
#endif
/* bench counters (the hook defines them over RK_CP_DIAG; the host test leaves them out) */
#ifndef RK_CP_COUNT
#define RK_CP_COUNT(i) ((void)0)
#define RK_CP_NOTE_WAIT(cycles) ((void)(cycles))
#define RK_CP_CYCLES() 0u
#endif
#ifndef RK_CP_NOTE
#define RK_CP_NOTE(last, max, cycles) ((void)(cycles))
#endif
#define RK_CP_JOB_ADDR ((uintptr_t)RK_CP_JOB)
#define RK_CP_JOB_LEN ((uint32_t)sizeof(struct rk_cp_job))

static struct {
    struct { uint8_t *fm; uint32_t count, slot, request, carry; } job[RK_CP_SLOTS];   /* FM destination, samples */
    uint32_t head, pending;   /* handed over, phase not taken yet: job[head] is the oldest */
    uint32_t next_slot, reset;
    uint32_t last[2];         /* phase: the previous word, and its remainder (quad_phase_carry) */
#if RK_SMARTDEMOD_MODE
    struct rk_smartdemod_state sd;
#endif
} g_cp;

/* A new stream: nothing pending, fusion and phase start over. */
static inline void rk_cp_begin(void)
{
    g_cp.head = g_cp.pending = 0;
    g_cp.next_slot = 0;
    g_cp.last[0] = g_cp.last[1] = 0;
    g_cp.reset = 1;
#if RK_SMARTDEMOD_MODE
    rk_smartdemod_reset(&g_cp.sd);
#endif
}

/* Wait until the CP has finished job `request` (~70 us at 10 MHz; give up after 100 ms).
 * The mailbox and the job's entry are invalidated on the way, so what the CP wrote can be read. */
static inline int rk_cp_wait(struct rk_cp_job *box, uint32_t request)
{
    uint32_t t0 = RK_CP_TICK(), c0 = RK_CP_CYCLES();
    RK_CP_SPIN_DECL;
    for (;;) {
        RK_CP_INV(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
        if ((int32_t)(__atomic_load_n(&box->done, __ATOMIC_ACQUIRE) - request) >= 0) {
            RK_CP_INV((uintptr_t)&RK_CP_QUEUE[request % RK_CP_SLOTS], RK_CP_JOB_LEN);
            RK_CP_NOTE_WAIT(RK_CP_CYCLES() - c0);
            return 1;
        }
        if ((uint32_t)(RK_CP_TICK() - t0) > 100u)
            return 0;
        RK_CP_SPIN();
    }
}

/* The shift for quad_phase_carry over this chunk, from the power of 32 of its samples: the strongest
 * of them fills the table. 0: weak or uneven (a fade, the noise near the limit), so each sample
 * needs its own scale. */
static inline unsigned rk_cp_scale(const uint32_t *iq, uint32_t count)
{
    uint32_t top = 0, mean = 0, step = count / 32u;
    if (!step || (count & 3u)) return 0u;
    for (unsigned k = 0; k < 32u; ++k, iq += step) {
        int32_t i = (int16_t)*iq, q = (int16_t)(*iq >> 16);
        uint32_t power = (uint32_t)(i * i) + (uint32_t)(q * q);
        mean += power >> 5;
        if (power > top) top = power;
    }
    if (mean < 2048u || top >= 1u << 29 || top * 2u > mean * 3u) return 0u;
    return 27u - (unsigned)__builtin_clz(top - (top >> 5));
}

/* A chunk's phase, from its output slot into its FM destination. carry: Standard. High and Full
 * have no time to spare for it. */
static inline void rk_cp_phase(uint8_t *fm, uint32_t count, uint32_t slot, uint32_t carry)
{
    uint32_t c0 = RK_CP_CYCLES();
    uintptr_t out = RK_CP_OUT + slot * RK_CP_SLOT_BYTES;
    RK_CP_INV(out, count * 4u);
#if RK_SMARTDEMOD_MODE
    rk_smartdemod_run((const uint32_t *)out, fm, count, &g_cp.sd, quad_angle, RK_SMARTDEMOD_MODE);
    g_cp.last[0] = g_cp.sd.previous;
    (void)carry;
#else
    unsigned shift = carry ? rk_cp_scale((const uint32_t *)out, count) : 0u;
    if (shift) {
        quad_phase_carry((const uint32_t *)out, fm, count, g_cp.last, shift);
    } else {
        quad_iq16_phase((const uint32_t *)out, fm, count, g_cp.last);
        g_cp.last[1] = 0;
    }
#endif
    RK_CP_NOTE(RK_CP_D_AP_PHASE_LAST, RK_CP_D_AP_PHASE_MAX, RK_CP_CYCLES() - c0);
}

/* quad8_weights reads each IQ8X4 byte as a 16-bit high byte (x 256); the bytes are the 16-bit
 * values >> 4 (main 0e9945d, quad8_copy), so its power is 256x (~24 dB) high and the gain loop
 * would hold the lanes near 1 bit. Back to the 16-bit scale: / 16^2. */
static inline uint64_t rk_cp_power(const struct rk_cp_job *job)
{
    return job->power >> 8;
}

/* Hand `count` samples at *position to the CP; needs a free slot (g_cp.pending < RK_CP_SLOTS).
 * stride: words a record, with QUAD_HOLD at Full. The FM for this chunk is written when its phase
 * is taken (the next pushes or rk_cp_drain). *position moves on by count. 0: the CP is not there. */
static inline int rk_cp_submit(uint32_t ring, unsigned ring_n, unsigned *position, unsigned count,
                               unsigned stride, uint8_t *fm)
{
    struct rk_cp_job *box = RK_CP_JOB;
    RK_CP_INV(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
    if (__atomic_load_n(&box->ready, __ATOMIC_ACQUIRE) != RK_CP_READY) {
        RK_CP_COUNT(RK_CP_D_NOT_READY);
        return 0;
    }
    /* a new stream: jobs left by a stop still use the slots */
    if (g_cp.reset && !rk_cp_wait(box, box->request)) {
        RK_CP_COUNT(RK_CP_D_PUSH_TIMEOUT);
        return 0;
    }
    uint32_t slot = g_cp.next_slot, request = box->request + 1u;
    struct rk_cp_job *job = &RK_CP_QUEUE[request % RK_CP_SLOTS];
    job->ring = ring; job->ring_n = ring_n; job->position = *position;
    job->count = count; job->stride = stride; job->reset = g_cp.reset;
    job->out_slot = slot;
    RK_CP_CLEAN((uintptr_t)job, RK_CP_JOB_LEN);   /* the job reaches RAM before the CP looks */
    box->active = 1;
    __atomic_store_n(&box->request, request, __ATOMIC_RELEASE);
    RK_CP_CLEAN(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
    uint32_t at = (g_cp.head + g_cp.pending++) % RK_CP_SLOTS;
    g_cp.job[at].fm = fm; g_cp.job[at].count = count;
    g_cp.job[at].slot = slot; g_cp.job[at].request = request;
    g_cp.job[at].carry = stride == 2u || stride == 4u;
    g_cp.reset = 0;
    g_cp.next_slot = (slot + 1u) % RK_CP_SLOTS;
    RK_CP_COUNT(RK_CP_D_JOBS);
    unsigned next = *position + count;            /* as quad8_iq_ring moves it */
    *position = next >= ring_n ? next - ring_n : next;
    return 1;
}

/* Finish the `jobs` oldest chunks: their FM, and their power added to *power. 0: the CP failed. */
static inline int rk_cp_drain(uint32_t jobs, uint64_t *power)
{
    for (; jobs; --jobs) {
        uint32_t at = g_cp.head, request = g_cp.job[at].request;
        if (!rk_cp_wait(RK_CP_JOB, request)) {
            RK_CP_COUNT(RK_CP_D_DRAIN_TIMEOUT);
            return 0;
        }
        const struct rk_cp_job *job = &RK_CP_QUEUE[request % RK_CP_SLOTS];
        if (job->error) {
            RK_CP_COUNT(RK_CP_D_JOB_ERROR);
            return 0;
        }
        *power += rk_cp_power(job);
        rk_cp_phase(g_cp.job[at].fm, g_cp.job[at].count, g_cp.job[at].slot, g_cp.job[at].carry);
        g_cp.head = (at + 1u) % RK_CP_SLOTS;
        --g_cp.pending;
    }
    return 1;
}

/* A chunk to the CP and, while it works, the phase of the oldest one before. */
static inline int rk_cp_push(uint32_t ring, unsigned ring_n, unsigned *position, unsigned count,
                             unsigned stride, uint8_t *fm, uint64_t *power)
{
    static uint32_t last;
    uint32_t now = RK_CP_CYCLES();
    if (last && !g_cp.reset) RK_CP_NOTE(RK_CP_D_AP_GAP_LAST, RK_CP_D_AP_GAP_MAX, now - last);
    last = now;
    if (g_cp.pending == RK_CP_SLOTS && !rk_cp_drain(1u, power)) return 0;
    if (!rk_cp_submit(ring, ring_n, position, count, stride, fm)) return 0;
    return g_cp.pending < 2u || rk_cp_drain(1u, power);
}

/* Stream ends: the CP may sleep; jobs still queued finish on their own (the next stream waits). */
static inline void rk_cp_stop(void)
{
    struct rk_cp_job *job = RK_CP_JOB;
    RK_CP_INV(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
    __atomic_store_n(&job->active, 0u, __ATOMIC_RELEASE);
    RK_CP_CLEAN(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
    g_cp.pending = 0;
}
#endif /* RK_CP_SERVE_ONLY */
#endif
