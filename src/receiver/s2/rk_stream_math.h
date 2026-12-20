/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RK_STREAM_MATH_H
#define RK_STREAM_MATH_H

#include <stdint.h>

/* Elapsed samples estimate complete extra revolutions. The cursor positions
 * determine whether the remaining partial revolution also crossed zero. */
static inline uint32_t rk_stream_wraps(uint32_t previous, uint32_t current,
                                       uint32_t ring_samples, uint32_t elapsed_samples)
{
    uint32_t crossed_zero = current < previous;
    uint32_t partial = crossed_zero ? ring_samples - previous + current : current - previous;
    uint32_t extra = elapsed_samples > partial
        ? (elapsed_samples - partial + ring_samples / 2u) / ring_samples : 0u;
    return extra + crossed_zero;
}

/* DMA owns the current half until its cursor enters the other half. */
static inline uint32_t rk_stream_dma_completed(uint32_t backlog, uint32_t writer, uint32_t half)
{
    uint32_t pending = writer % half;
    return backlog > pending ? backlog - pending : 0u;
}

static inline int rk_stream_dma_overwritten(uint64_t half_first, uint64_t writer, uint32_t ring)
{
    return writer >= half_first && writer - half_first >= ring;
}

/* Level is an eight-bit log-power code. Fractional bits let the slow decay run
 * even when a block is rejected. Brief dips preserve the reference, while a
 * sustained change in RF level eventually brings the fence back into range. */
static inline int rk_stream_level_away(uint32_t *reference_q9, uint32_t level, uint32_t drop_codes)
{
    uint32_t measured = level << 9;
    uint32_t reference = *reference_q9;
    if (measured >= reference) {
        *reference_q9 = measured;
        return 0;
    }
    uint32_t difference = reference - measured;
    *reference_q9 = reference - ((difference + 511u) >> 9);
    return drop_codes && (difference >> 9) > drop_codes;
}

#endif
