/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* CP Fusion: the job the CP runs (rk_cp_serve) and the AP's pipeline around it.
 *
 * One mailbox slot (struct rk_cp_job) and two output slots of QUAD_BLOCK combined words. The AP
 * hands chunk i to the CP and, while the CP combines it into one output slot, takes the phase of
 * chunk i-1 from the other; the last chunk of a block is drained before the block is sent. The CP
 * combines the chunks in order with one quad_state, so the FM equals quad8_ring over the same
 * chunks (host-tested: host/tests/test_raven_suite.py, test_cp_pipe_matches_quad8_ring).
 *
 * Platform hooks for the AP part (the hook defines them; the host test defines its own):
 *   RK_CP_JOB          struct rk_cp_job *          the mailbox
 *   RK_CP_OUT          uintptr_t                   output slot 0 (slot 1 follows it)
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
#ifndef RK_CP_OUT
#define RK_CP_OUT ((uintptr_t)RK_CP_OUTPUT)
#endif

/* CP: run the job in the mailbox. Ring addresses outside [ring_lo, ring_hi) are refused.
 * RK_CP_SERVE_INV(a, n): drop the CP's cached copy of the job's input first (rk_cp_fusion.c). */
#ifndef RK_CP_SERVE_INV
#define RK_CP_SERVE_INV(a, n) ((void)0)
#endif
static inline void rk_cp_serve(struct rk_cp_job *job, struct quad_state *fusion,
                               uintptr_t ring_lo, uintptr_t ring_hi)
{
    unsigned pos = job->position, count = job->count, stride = job->stride;
    uintptr_t ring = job->ring;
    uint32_t ring_n = job->ring_n, slot = job->out_slot;
    unsigned valid = (stride == 2u || stride == 4u) && count && count <= QUAD_BLOCK &&
                     count <= ring_n && pos < ring_n && !((pos | count | ring_n) & 3u) &&
                     ring >= ring_lo && ring < ring_hi &&
                     ring_n <= (ring_hi - ring) / (stride * 4u) && slot < 2u;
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
        fusion->previous = 0;
        for (unsigned a = 0; a < 4; ++a) fusion->weights[a] = fusion->noise[a] = 0;
    }
    job->power = quad8_iq_ring(fusion, (const uint32_t *)ring, ring_n, &pos,
                               (uint32_t *)(RK_CP_OUT + slot * RK_CP_SLOT_BYTES), count, stride);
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
    uint8_t *fm;          /* the pending chunk's FM destination; count 0: nothing pending */
    uint32_t count, slot, request;
    uint32_t next_slot, previous, reset;
#if RK_SMARTDEMOD_MODE
    struct rk_smartdemod_state sd;
#endif
} g_cp;

/* A new stream: nothing pending, fusion and phase start over. */
static inline void rk_cp_begin(void)
{
    g_cp.count = 0;
    g_cp.next_slot = 0;
    g_cp.previous = 0;
    g_cp.reset = 1;
#if RK_SMARTDEMOD_MODE
    rk_smartdemod_reset(&g_cp.sd);
#endif
}

/* Wait until the CP has answered `request` (a job is ~70 us at 10 MHz; give up after 100 ms).
 * The mailbox is invalidated on the way, so the fields the CP wrote can be read after it. */
static inline int rk_cp_wait(struct rk_cp_job *job, uint32_t request)
{
    uint32_t t0 = RK_CP_TICK(), c0 = RK_CP_CYCLES();
    RK_CP_SPIN_DECL;
    for (;;) {
        RK_CP_INV(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
        if (__atomic_load_n(&job->done, __ATOMIC_ACQUIRE) == request) {
            RK_CP_NOTE_WAIT(RK_CP_CYCLES() - c0);
            return 1;
        }
        if ((uint32_t)(RK_CP_TICK() - t0) > 100u)
            return 0;
        RK_CP_SPIN();
    }
}

/* The pending chunk's phase, from its output slot into its FM destination. */
static inline void rk_cp_phase(void)
{
    uint32_t c0 = RK_CP_CYCLES();
    uintptr_t out = RK_CP_OUT + g_cp.slot * RK_CP_SLOT_BYTES;
    RK_CP_INV(out, g_cp.count * 4u);
#if RK_SMARTDEMOD_MODE
    rk_smartdemod_run((const uint32_t *)out, g_cp.fm, g_cp.count, &g_cp.sd, quad_angle, RK_SMARTDEMOD_MODE);
    g_cp.previous = g_cp.sd.previous;
#else
    quad_iq16_phase((const uint32_t *)out, g_cp.fm, g_cp.count, &g_cp.previous);
#endif
    g_cp.count = 0;
    RK_CP_NOTE(RK_CP_D_AP_PHASE_LAST, RK_CP_D_AP_PHASE_MAX, RK_CP_CYCLES() - c0);
}

/* quad8_weights reads each IQ8X4 byte as a 16-bit high byte (x 256); the bytes are the 16-bit
 * values >> 4 (main 0e9945d, quad8_copy), so its power is 256x (~24 dB) high and the gain loop
 * would hold the lanes near 1 bit. Back to the 16-bit scale: / 16^2. */
static inline uint64_t rk_cp_power(const struct rk_cp_job *job)
{
    return job->power >> 8;
}

/* Hand `count` samples at *position to the CP, and take the phase of the chunk before while it
 * works. The FM for this chunk is written later (the next push or rk_cp_drain). *position moves
 * on by count; the pending chunk's power is added to *power. 0: the CP failed or did not answer. */
static inline int rk_cp_push(uint32_t ring, unsigned ring_n, unsigned *position, unsigned count,
                             unsigned stride, uint8_t *fm, uint64_t *power)
{
    struct rk_cp_job *job = RK_CP_JOB;
    {
        static uint32_t last;
        uint32_t now = RK_CP_CYCLES();
        if (last && !g_cp.reset) RK_CP_NOTE(RK_CP_D_AP_GAP_LAST, RK_CP_D_AP_GAP_MAX, now - last);
        last = now;
    }
    RK_CP_INV(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
    if (__atomic_load_n(&job->ready, __ATOMIC_ACQUIRE) != RK_CP_READY) {
        RK_CP_COUNT(RK_CP_D_NOT_READY);
        return 0;
    }
    /* the CP is free once it has answered the last request (ours, or one left by a stop) */
    if (!rk_cp_wait(job, job->request)) {
        RK_CP_COUNT(RK_CP_D_PUSH_TIMEOUT);
        return 0;
    }
    if (g_cp.count) {
        if (job->error) {
            RK_CP_COUNT(RK_CP_D_JOB_ERROR);
            return 0;
        }
        *power += rk_cp_power(job);   /* before the next job overwrites it */
    }
    uint32_t slot = g_cp.next_slot;
    job->ring = ring; job->ring_n = ring_n; job->position = *position;
    job->count = count; job->stride = stride; job->reset = g_cp.reset;
    job->out_slot = slot; job->active = 1;
    uint32_t request = job->request + 1u;
    __atomic_store_n(&job->request, request, __ATOMIC_RELEASE);
    RK_CP_CLEAN(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);   /* the job reaches RAM before the CP looks */
    g_cp.reset = 0;
    g_cp.next_slot = slot ^ 1u;
    if (g_cp.count)
        rk_cp_phase();                            /* the chunk before, while the CP works */
    g_cp.fm = fm;
    g_cp.count = count;
    g_cp.slot = slot;
    g_cp.request = request;
    RK_CP_COUNT(RK_CP_D_JOBS);
    unsigned next = *position + count;            /* as quad8_iq_ring moves it */
    *position = next >= ring_n ? next - ring_n : next;
    return 1;
}

/* Finish the pending chunk (its FM and power) before its block is sent. */
static inline int rk_cp_drain(uint64_t *power)
{
    if (!g_cp.count)
        return 1;
    struct rk_cp_job *job = RK_CP_JOB;
    if (!rk_cp_wait(job, g_cp.request)) {
        RK_CP_COUNT(RK_CP_D_DRAIN_TIMEOUT);
        return 0;
    }
    if (job->error) {
        RK_CP_COUNT(RK_CP_D_JOB_ERROR);
        return 0;
    }
    *power += rk_cp_power(job);
    rk_cp_phase();
    return 1;
}

/* Stream ends: the CP may sleep; a job still running finishes on its own (the next push waits). */
static inline void rk_cp_stop(void)
{
    struct rk_cp_job *job = RK_CP_JOB;
    RK_CP_INV(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
    __atomic_store_n(&job->active, 0u, __ATOMIC_RELEASE);
    RK_CP_CLEAN(RK_CP_JOB_ADDR, RK_CP_JOB_LEN);
    g_cp.count = 0;
}
#endif /* RK_CP_SERVE_ONLY */
#endif
