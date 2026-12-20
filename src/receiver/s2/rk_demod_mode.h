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
 * request 16 KiB (RK_FM_CAP_SHORT_BLOCK) or 8 KiB (RK_FM_CAP_TINY_BLOCK, ~0.53 ms). */
#define RK_FM_SHORT_BLOCK_FLAG (1u << 22)
#define RK_FM_TINY_BLOCK_FLAG  (1u << 23)
#define RK_FM_CAP_SHORT_BLOCK  32768u
#define RK_FM_CAP_TINY_BLOCK   (1u << 19)
#define RK_FM_BLOCK_MAX        32768u
static inline uint32_t rk_fm_block_mode(uint32_t caps, int short_blocks)
{
    if (short_blocks >= 2 && (caps & RK_FM_CAP_TINY_BLOCK)) return RK_FM_TINY_BLOCK_FLAG;
    if (short_blocks >= 1 && (caps & RK_FM_CAP_SHORT_BLOCK)) return RK_FM_SHORT_BLOCK_FLAG;
    return 0u;
}
static inline uint32_t rk_fm_block_bytes(uint32_t modes)
{
    if (modes & RK_FM_TINY_BLOCK_FLAG) return 8192u;
    if (modes & RK_FM_SHORT_BLOCK_FLAG) return 16384u;
    return RK_FM_BLOCK_MAX;
}
/* Convert a signal-time budget (microseconds) to a bounded block count for the
 * negotiated FM_S8 payload size (32 KiB / 16 KiB / 8 KiB). */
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
