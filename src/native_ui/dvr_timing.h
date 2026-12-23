/*
 * dvr_timing.h — rational DVR cadence selection and lifecycle timing state helpers.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_DVR_TIMING_H
#define RK_DVR_TIMING_H

#include <stdint.h>
#include <string.h>

enum {
    DVR_STD_NONE = 0,
    DVR_STD_NTSC = 1,
    DVR_STD_PAL  = 2,
};

#define DVR_NTSC_FPS_NUM    60000u
#define DVR_NTSC_FPS_DEN    1001u
#define DVR_PAL_FPS_NUM     50u
#define DVR_PAL_FPS_DEN     1u
#define DVR_DJI_DEFAULT_NUM 60u
#define DVR_DJI_DEFAULT_DEN 1u

/* Parse rk_analogd (`standard=0/1/2`) or text (`standard=NTSC/PAL`) status safely. */
static inline int dvr_parse_standard(const char *status)
{
    if (!status) return DVR_STD_NONE;
    const char *p = NULL;
    if (!strncmp(status, "standard=", 9)) p = status + 9;
    else {
        p = strstr(status, "\nstandard=");
        if (p) p += 10;
    }
    if (!p) return DVR_STD_NONE;
    if (p[0] == '1' && (p[1] == '\n' || p[1] == '\r' || p[1] == '\0')) return DVR_STD_NTSC;
    if (p[0] == '2' && (p[1] == '\n' || p[1] == '\r' || p[1] == '\0')) return DVR_STD_PAL;
    if (!strncmp(p, "NTSC", 4) && (p[4] == '\n' || p[4] == '\r' || p[4] == '\0')) return DVR_STD_NTSC;
    if (!strncmp(p, "PAL", 3) && (p[3] == '\n' || p[3] == '\r' || p[3] == '\0')) return DVR_STD_PAL;
    return DVR_STD_NONE;
}

static inline int dvr_same_fps(uint32_t a_num, uint32_t a_den, uint32_t b_num, uint32_t b_den)
{
    return a_den && b_den && (uint64_t)a_num * b_den == (uint64_t)b_num * a_den;
}

/* Exact rational rates requested by Raven (distinct from DJI's fixed-point 65536 denominator). */
static inline int dvr_is_ours_rate(uint32_t num, uint32_t den)
{
    return (num == DVR_NTSC_FPS_NUM && den == DVR_NTSC_FPS_DEN) ||
           (num == DVR_PAL_FPS_NUM && den == DVR_PAL_FPS_DEN);
}

/* Compute next recorder frame-rate adjustment (1 = set to *to_num / *to_den, 0 = leave untouched).
 * Distinguishes start requests (requiring known camera standard) from idle restoration of
 * DJI's previously saved rate (or 60/1 default if unread). */
static inline int dvr_select_rate(int start, int standard, int idle, int pending,
                                  uint32_t dji_num, uint32_t dji_den,
                                  uint32_t cur_num, uint32_t cur_den,
                                  uint32_t *to_num, uint32_t *to_den)
{
    if (!cur_den) return 0;
    if (start) {
        if (!standard) return 0;
        *to_num = (standard == DVR_STD_NTSC) ? DVR_NTSC_FPS_NUM : DVR_PAL_FPS_NUM;
        *to_den = (standard == DVR_STD_NTSC) ? DVR_NTSC_FPS_DEN : DVR_PAL_FPS_DEN;
        return !dvr_same_fps(cur_num, cur_den, *to_num, *to_den);
    }
    if (!idle || pending || !dvr_is_ours_rate(cur_num, cur_den)) return 0;
    *to_num = dji_den ? dji_num : DVR_DJI_DEFAULT_NUM;
    *to_den = dji_den ? dji_den : DVR_DJI_DEFAULT_DEN;
    return !dvr_same_fps(cur_num, cur_den, *to_num, *to_den);
}

#endif
