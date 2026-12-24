#ifndef RK_DEMOD_MODE_H
#define RK_DEMOD_MODE_H

#include <stdint.h>

/* Request flags (rk_analogd -> hook, the FM_S8 stream request's mode word). QuadFusion: ant 3,
 * format FM_S8, RK_FM_IQ8X4_FLAG; the CP combines the four chains' IQ8X4 records, the AP takes
 * the phase. Bits 12, 14, 19 were Classic and the persistent producer: do not reuse them. */
#define RK_FM_AUTO_LAYOUT_FLAG (1u << 13)
#define RK_FM_ASYNC_USB_FLAG (1u << 16)
#define RK_FM_DMA_HALVES_FLAG (1u << 17)
/* IQ8X4 records (4 chains x signed 8-bit I/Q, 8 B per instant); the hook ends the request with
 * RK_FM_STATUS_LAYOUT when the ring is not IQ8X4. */
#define RK_FM_IQ8X4_FLAG (1u << 20)
/* G3 FM_S8: the hook follows the signal level itself while the search is held (RK_FAST_GAIN,
 * rk_fast_gain.h). Each block header then reports the gain in cvr bits 24-31 (bit 31 on,
 * bits 24-30 gain dB + 64); 0 there means the hook left the gain alone. */
#define RK_FM_FAST_GAIN_FLAG (1u << 21)
/* Old readers always request the original 32 KiB framing. Newer readers may
 * request 16 KiB (RK_FM_CAP_SHORT_BLOCK), 8 KiB or, on a capable G3, 4 KiB. */
#define RK_FM_SHORT_BLOCK_FLAG (1u << 22)
#define RK_FM_TINY_BLOCK_FLAG  (1u << 23)
/* Rate flags require a G3 hook and a verified 30.72 MS/s IQ8X4 ring.
 * Each accepted stream still carries one signed phase byte per output. */
#define RK_FM_CAP_SAMPLING (1u << 21)
#define RK_FM_HIGH_FLAG (1u << 25)
#define RK_FM_FULL_FLAG (1u << 26)
#define RK_FM_RATE_MASK (RK_FM_HIGH_FLAG | RK_FM_FULL_FLAG)
static inline uint32_t rk_fm_rate(uint32_t modes)
{
    return modes & RK_FM_FULL_FLAG ? 30720000u : modes & RK_FM_HIGH_FLAG ? 20480000u : 15360000u;
}

/* Ring bytes per output, averaged over an aligned CP job. Zero refuses
 * a stale bandwidth choice or a request with conflicting mode bits. */
static inline unsigned rk_fm_stride(unsigned probe_words, unsigned modes, int g3)
{
    unsigned rate = modes & RK_FM_RATE_MASK;
    if (!rate) return probe_words * 4u;
    if (!g3 || probe_words != 4u || rate == RK_FM_RATE_MASK) return 0;
    return rate == RK_FM_HIGH_FLAG ? 12u : 8u;
}
#define RK_FM_STATUS_RATE 0xe0000013u

static inline uint32_t rk_fm_select_rate(unsigned choice, uint32_t caps, int bw20, int fallback)
{
    if (!bw20 || fallback || !(caps & RK_FM_CAP_SAMPLING)) return 0u;
    return choice == 1u ? RK_FM_HIGH_FLAG : choice == 2u ? RK_FM_FULL_FLAG : 0u;
}

/* Main thread only. Count transport gaps and overload, excluding RF
 * fades fenced out by the receiver. The way back to Standard restarts the
 * stream and lasts the session, so a short burst must not take it: a bad
 * tenth of a second counts two up, a good one counts one down. That is 0.8 s
 * without a pause, or a few seconds at half of them; under a third never. */
#define RK_SAMPLING_STRIKES 16u
struct rk_sampling_guard {
    uint64_t since;
    uint32_t gaps, blocks, strikes;
};
static inline int rk_sampling_overloaded(struct rk_sampling_guard *g, uint64_t now_ms,
                                         uint32_t gaps, uint32_t blocks)
{
    if (now_ms - g->since < 100u) return 0;
    int bad = gaps != g->gaps || blocks != g->blocks;
    g->since = now_ms;
    g->gaps = gaps;
    g->blocks = blocks;
    g->strikes = bad ? g->strikes + 2u : g->strikes ? g->strikes - 1u : 0u;
    return g->strikes >= RK_SAMPLING_STRIKES;
}
#define RK_FM_4K_BLOCK_FLAG    (1u << 24)
#define RK_FM_CAP_4K_BLOCK     (1u << 20)
#define RK_FM_CAP_SHORT_BLOCK  32768u
#define RK_FM_CAP_TINY_BLOCK   (1u << 19)
#define RK_FM_BLOCK_MAX        32768u
static inline uint32_t rk_fm_block_mode(uint32_t caps, int short_blocks)
{
    if (short_blocks == 3 && (caps & RK_FM_CAP_4K_BLOCK)) return RK_FM_4K_BLOCK_FLAG;
    if (short_blocks >= 2 && (caps & RK_FM_CAP_TINY_BLOCK)) return RK_FM_TINY_BLOCK_FLAG;
    if (short_blocks >= 1 && (caps & RK_FM_CAP_SHORT_BLOCK)) return RK_FM_SHORT_BLOCK_FLAG;
    return 0u;
}
static inline uint32_t rk_fm_block_bytes(uint32_t modes)
{
    if (modes & RK_FM_4K_BLOCK_FLAG) return 4096u;
    if (modes & RK_FM_TINY_BLOCK_FLAG) return 8192u;
    if (modes & RK_FM_SHORT_BLOCK_FLAG) return 16384u;
    return RK_FM_BLOCK_MAX;
}
/* Convert a signal-time budget (microseconds) to a bounded block count for the
 * negotiated FM_S8 payload size (32 KiB / 16 KiB / 8 KiB / 4 KiB). */
static inline uint32_t rk_fm_budget_blocks(uint32_t budget_us, uint32_t block_bytes,
                                           uint32_t sample_rate, uint32_t min_blocks,
                                           uint32_t max_blocks)
{
    if (!block_bytes || !sample_rate) return min_blocks;
    uint32_t payload = block_bytes > 32u ? block_bytes - 32u : block_bytes;
    uint64_t want_samples = ((uint64_t)budget_us * sample_rate + 500000ull) / 1000000ull;
    uint32_t blocks = (uint32_t)((want_samples + payload - 1u) / payload);
    if (blocks < min_blocks) blocks = min_blocks;
    if (blocks > max_blocks) blocks = max_blocks;
    return blocks;
}
#define RK_FM_CMD_PARK_STREAM 25u
/* CMD_W32_BATCH a1: gain writes between two stream requests. The hook leaves the stream parked
 * where it is instead of starting it over (a start takes 0.3-0.6 s without picture). A hook
 * that does not know it starts over, as before. */
#define RK_W32_KEEP_STREAM 0x5045454bu
/* Why the hook's fast gain is off: rk_blk_hdr cvr bits 24-30 while bit 31 is 0. */
enum { RK_FG_WHY_NONE, RK_FG_WHY_HOLD, RK_FG_WHY_AMP, RK_FG_WHY_STEPS, RK_FG_WHY_TABLE,
       RK_FG_WHY_BYTE, RK_FG_WHY_BUS };
/* 27 was RK_FM_CMD_IQ8X4_CFG (a dump format word for IQ8X4). Retired: IQ8X4 uses the stock
 * word 0x00103100 with mask 0x0f plus path-mode alignment (rk_s2_hook.c rk_cal_align). A hook
 * answers 27 with ST_UNKNOWN; do not reuse the number. */

/* Capabilities (CMD_INFO info[2] >> 8). Retired bits, not to be reused: 1, 4, 8, 16, 32, 64,
 * 256, 512, 4096, 8192 (Classic, the IQ16 quad path, the persistent producer, the M7 and AP
 * combiners). */
#define RK_FM_CAP_QUAD 2u
#define RK_FM_CAP_CACHE 128u
#define RK_FM_CAP_FAST_GAIN 1024u  /* RK_FM_FAST_GAIN_FLAG is honoured (G3 layout) */
#define RK_FM_CAP_BW20 2048u       /* QuadFusion supports 20 MHz (bw=5, stride=4 quad8_iq_avg) */
#define RK_FM_CAP_SEARCH_HOLD (1u << 18) /* CMD_SEARCH_HOLD is honoured (profile has a site) */
#define RK_FM_CAP_CP_FUSION 16384u /* QuadFusion: the combine runs on the Sparrow2 CP */
#define RK_FM_STATUS_LAYOUT 0xe0000012u

#endif
