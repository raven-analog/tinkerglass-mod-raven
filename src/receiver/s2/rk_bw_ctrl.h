/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* RF bandwidth for QuadFusion: the user's choice, 20 MHz only where the hook supports it. */
#ifndef RK_BW_CTRL_H
#define RK_BW_CTRL_H

#include <stdint.h>

enum {
    RK_BW_CODE_10M = 4u,
    RK_BW_CODE_20M = 5u,
};

enum {
    RK_BW_MODE_10M = 0,
    RK_BW_MODE_20M = 1,
};

static inline uint32_t rk_bw_code(int mode, int bw20_cap)
{
    return bw20_cap && mode == RK_BW_MODE_20M ? RK_BW_CODE_20M : RK_BW_CODE_10M;
}

#endif /* RK_BW_CTRL_H */
