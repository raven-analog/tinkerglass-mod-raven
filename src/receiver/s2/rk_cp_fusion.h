/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RK_CP_FUSION_H
#define RK_CP_FUSION_H
#include <stdint.h>

/* The CP's per-firmware constants (image window/entry, the stock idle park it branches from,
 * mailbox/output/diag/stack pages, DMA ring window, MPU 13/14/15) come from the profile:
 * s2/rk_cp_gen.h is generated from s2/profiles/<id>.json (g3_1600 by default). s2build.py
 * writes the profile's own rk_cp_gen.h into the build directory and puts it first on the
 * include path, so `cp-fusion --profile n3_0900` compiles against N3 0900. See NOTICE for the
 * hardware reference. The mailbox and output stay outside Raven's AP BSS and USB pool. */
#include <rk_cp_gen.h>

#define RK_CP_READY 0x52434631u
/* bench counters in the mailbox page, past the job (rk_analogd cp-status reads 32 words):
 * AP side [0..7], written by the hook; CP side [8..11], written by the CP */
enum {
    RK_CP_D_NOT_READY, RK_CP_D_PUSH_TIMEOUT, RK_CP_D_JOB_ERROR, RK_CP_D_DRAIN_TIMEOUT,
    RK_CP_D_OVERRUN, RK_CP_D_DMA_TIMEOUT, RK_CP_D_WAIT_MAX, RK_CP_D_JOBS,
    RK_CP_D_CP_CYCLES = 8, RK_CP_D_CP_CYCLES_MAX, RK_CP_D_CP_COUNT, RK_CP_D_CP_SAMPLES,
    RK_CP_D_CP_CYCLES_MIN,
    /* AP side again: the phase of a chunk (rk_cp_phase), and the gap between two pushes */
    RK_CP_D_AP_PHASE_LAST, RK_CP_D_AP_PHASE_MAX, RK_CP_D_AP_GAP_LAST, RK_CP_D_AP_GAP_MAX,
    /* CP side on its own 32-byte cache line (words 24..25 = +0x60..+0x64, < 32 words):
     *   RK_CP_D_WEIGHTS: packed real QuadFusion antenna weights w0|(w1<<8)|(w2<<16)|(w3<<24) (0..255 each)
     *   RK_CP_D_CLIP:    (clip_count << 16) | peak_mag from strided real ADC IQ peak/clip probe */
    RK_CP_D_WEIGHTS = 24,
    RK_CP_D_CLIP = 25,
    RK_CP_D_N
};
/* bench: the CP's stock MPU map, 36 words (rk_cp_fusion.c cp_dump_mpu) */
enum { RK_CP_MPU_DUMP_WORDS = 36 };

struct rk_cp_job {
    uint32_t ready;
    uint32_t request;
    uint32_t done;
    uint32_t error;
    uint32_t ring;
    uint32_t ring_n;
    uint32_t position;
    uint32_t count;
    uint32_t stride;
    uint32_t reset;
    uint32_t active;
    uint32_t out_slot;    /* output slot: RK_CP_OUTPUT + slot * QUAD_BLOCK * 4 */
    uint64_t power;
};
_Static_assert(sizeof(struct rk_cp_job) == 56, "CP mailbox ABI");

/* The mailbox itself only carries ready, request, done and active. Job number r (request counts
 * them) is described by entry r % RK_CP_SLOTS of a queue later in the same page, so the AP can
 * hand over several jobs and the CP goes from one to the next on its own. */
enum { RK_CP_SLOTS = 8, RK_CP_QUEUE_OFFSET = 0x200 };
_Static_assert(RK_CP_QUEUE_OFFSET >= RK_CP_MPU_DUMP - RK_CP_MAILBOX + RK_CP_MPU_DUMP_WORDS * 4u &&
               RK_CP_QUEUE_OFFSET + RK_CP_SLOTS * sizeof(struct rk_cp_job) <= 0x1000u, "CP queue in its page");
#endif
