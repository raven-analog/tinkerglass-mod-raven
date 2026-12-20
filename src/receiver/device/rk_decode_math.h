/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Small exact primitives shared by the streaming sync and pixel decode paths. */
#ifndef RK_DECODE_MATH_H
#define RK_DECODE_MATH_H
#include <stdint.h>

static inline int16_t rk_decode_q12(uint8_t raw, int32_t sign)
{
    return (int16_t)(((int8_t)raw * sign + 128) >> 8);
}

#if defined(__aarch64__) && !defined(RK_NO_NEON)
#include <arm_neon.h>
/* SSHLL by 7 followed by SQRDMULH is the same rounded product as
 * (signed byte * sign + 128) >> 8. Input and output never saturate
 * with the FM scale (+/-25939). No 32-bit intermediates. */
static inline int16x8_t rk_decode_q12x8(int8x8_t raw, int16_t sign)
{
    return vqrdmulhq_n_s16(vshll_n_s8(raw, 7), sign);
}
#endif

static inline unsigned rk_decode_luma_pairs(int16_t t2, int16_t t3)
{
    return t3 != 0 ? 3u : t2 != 0 ? 2u : 1u;
}
#endif
