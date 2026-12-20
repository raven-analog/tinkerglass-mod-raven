/* rk_sync_probe.h: is there analog video on this channel? A short raw I/Q capture (16-bit I/Q,
 * the hook's CMD_IQ_CAPTURE with 8-byte records holding a two-chain capture, RXDFE2/3) is
 * FM-demodulated and checked for the line rhythm of analog video: one H-sync every 63.5-64 us.
 * Noise and a neighbouring transmitter leaking in have no such rhythm. Used by the band scan
 * to tell "video" from "carrier" (power alone ranks the quad's neighbours above its own channel).
 *
 * Freestanding (no libc, no libm): the daemon and the PC tests include it as is.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_SYNC_PROBE_H
#define RK_SYNC_PROBE_H

#include <stdint.h>

#define RK_SP_RATE     15360000u
#define RK_SP_DECIM    4u                       /* FM output averaged to 3.84 MS/s */
#define RK_SP_MAX      (65536u / RK_SP_DECIM)  /* decimated samples kept */
#define RK_SP_LINE_LO  240                      /* line period at 3.84 MS/s: NTSC 244.0, PAL 245.8 */
#define RK_SP_LINE_HI  250

struct rk_sync_score {
    int line_pm;    /* correlation at the best line lag, per mille of the energy */
    int off_pm;     /* the highest correlation at lags between 0.6 and 0.85 of a line */
    int score_pm;   /* line_pm - off_pm: how much the line rhythm stands out */
    int lag;        /* the best line lag (decimated samples) */
};

/* atan2 without libm: |error| < 0.005 rad, enough for an FM discriminator. */
static inline float rk_sp_atan2(float y, float x)
{
    const float pi = 3.14159265f, pi2 = 1.57079633f;
    float ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    float a = ax > ay ? ay / ax : ax / ay, s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = pi2 - r;
    if (x < 0) r = pi - r;
    return y < 0 ? -r : r;
}

/* raw: n records of 4 s16 (I, Q of the first chain, I, Q of the second); lane 0 or 1.
 * work: RK_SP_MAX floats. Returns 0, or -1 when the lane is silent or too short. */
static inline int rk_sync_probe(const int16_t *raw, uint32_t n, unsigned lane, float *work,
                                struct rk_sync_score *out)
{
    out->line_pm = out->off_pm = out->score_pm = out->lag = 0;
    const int16_t *p = raw + 2u * lane;
    if (n > RK_SP_MAX * RK_SP_DECIM + 1u) n = RK_SP_MAX * RK_SP_DECIM + 1u;
    if (n < 8u * RK_SP_LINE_HI * RK_SP_DECIM) return -1;
    int64_t si = 0, sq = 0, pw = 0;
    for (uint32_t k = 0; k < n; k++) { si += p[4u * k]; sq += p[4u * k + 1u]; }
    float mi = (float)si / (float)n, mq = (float)sq / (float)n;
    for (uint32_t k = 0; k < n; k += 16u) {
        int32_t a = p[4u * k] - (int32_t)mi, b = p[4u * k + 1u] - (int32_t)mq;
        pw += (int64_t)a * a + (int64_t)b * b;
    }
    if (pw < (int64_t)(n / 16u) * 4) return -1;   /* rms under 2 codes: nothing on this lane */

    /* FM: phase step between samples, averaged over RK_SP_DECIM */
    uint32_t m = (n - 1u) / RK_SP_DECIM;
    float pi0 = (float)p[0] - mi, pq0 = (float)p[1] - mq, mean = 0.0f;
    for (uint32_t j = 0; j < m; j++) {
        float acc = 0.0f;
        for (uint32_t d = 0; d < RK_SP_DECIM; d++) {
            uint32_t k = 1u + j * RK_SP_DECIM + d;
            float ci = (float)p[4u * k] - mi, cq = (float)p[4u * k + 1u] - mq;
            acc += rk_sp_atan2(cq * pi0 - ci * pq0, ci * pi0 + cq * pq0);
            pi0 = ci; pq0 = cq;
        }
        work[j] = acc;
        mean += acc;
    }
    mean /= (float)m;
    float e0 = 0.0f;
    for (uint32_t j = 0; j < m; j++) { work[j] -= mean; e0 += work[j] * work[j]; }
    if (e0 <= 0.0f) return -1;

    float best = -1.0f, off = -1.0f;
    for (int lag = RK_SP_LINE_LO * 6 / 10; lag <= RK_SP_LINE_HI; lag++) {
        int line = lag >= RK_SP_LINE_LO;
        if (!line && lag > RK_SP_LINE_LO * 85 / 100) continue;
        float c = 0.0f;
        for (uint32_t j = 0; j + (uint32_t)lag < m; j++) c += work[j] * work[j + (uint32_t)lag];
        c = c / e0 * (float)m / (float)(m - (uint32_t)lag);
        if (line && c > best) { best = c; out->lag = lag; }
        if (!line && c > off) off = c;
    }
    out->line_pm = (int)(best * 1000.0f);
    out->off_pm = (int)(off * 1000.0f);
    out->score_pm = out->line_pm - out->off_pm;
    return 0;
}

#endif
