#ifndef RK_M7_CACHE_H
#define RK_M7_CACHE_H

/*
 * rk_m7_cache.h — Cortex-M7 MPU R13 cacheable window, D-cache maintenance,
 * and DWT->CYCCNT cycle profiling for Sparrow2 AP.
 *
 * Quiet SHARERAM window, quiet at 10 and at 20 MHz: 0x732f0000 .. 0x733bffff
 *   - DMA IQ ring:   0x732f0000 .. 0x733a3fff (6 * 122880 = 737280 B: six 1 ms subframes at
 *                    10 MHz, three at 20 MHz, where the DMA moves twice the bytes)
 *   - Output buffer: 0x733a4000 .. 0x733b3fff (65536 B)
 * Stock keeps writing its own 16-bit I/Q to 0x73200000..0x73277fff at 10 MHz and to twice that,
 * 0x73200000..0x732effff, at 20 MHz (upstream tinkerglass hook.c, measured 2026-12-07/09): the
 * old ring at 0x73280000 sat inside stock's 20 MHz area. Same layout as upstream's PK_RING_BASE.
 *
 * MPU Region 13 covers 2 MiB at 0x73200000 with subregion disable mask 0x87
 * (disables subregions 0,1,2,7 -> enables 3..6 = 0x732c0000..0x733bffff) as
 * Normal Write-Back cacheable, XN=1, AP=3. This core never reads 0x732c0000..0x732effff.
 * Region 12 remains non-cacheable for all other SHARERAM, and stock firmware attributes
 * are untouched.
 */

#include <stdint.h>

#ifndef REG32
#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#endif
#ifndef DSB_SY
#define DSB_SY()  __asm__ volatile("dsb sy\n\t" ::: "memory")
#define DSB_ISB() __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory")
#endif

#include "rk_ring_gen.h"   /* RK_RING_BASE/LEN, RK_OUT_BASE/LEN from the profile */

#define RK_QUIET_RING_BASE  RK_RING_BASE
#define RK_SUBFRAME_BYTES   122880u
#define RK_QUIET_RING_LEN   RK_RING_LEN
#define RK_OUT_CACHED_BASE  RK_OUT_BASE
#define RK_OUT_BYTES        RK_OUT_LEN
_Static_assert(RK_QUIET_RING_BASE + RK_QUIET_RING_LEN == RK_OUT_CACHED_BASE,
               "IQ DMA stops before the USB output window");
_Static_assert((RK_QUIET_RING_LEN % RK_SUBFRAME_BYTES) == 0u, "ring is whole subframes");
_Static_assert(RK_OUT_CACHED_BASE + RK_OUT_BYTES <= 0x733c0000u, "inside the quiet window and MPU R13");

#define RK_MPU_RNR          0xe000ed98u
#define RK_MPU_RBAR         0xe000ed9cu
#define RK_MPU_RASR         0xe000eda0u

#define RK_SCB_CCR          0xe000ed14u
#define RK_SCB_CCR_DC       (1u << 16)
#define RK_SCB_CCSIDR       0xe000ed80u
#define RK_SCB_CSSELR       0xe000ed84u
#define RK_SCB_DCIMVAC      0xe000ef5cu
#define RK_SCB_DCISW        0xe000ef60u
#define RK_SCB_DCCMVAC      0xe000ef68u
#define RK_SCB_DCCISW       0xe000ef74u

#define RK_DEMCR            0xe000edfcu
#define RK_DWT_CTRL         0xe0001000u
#define RK_DWT_CYCCNT       0xe0001004u
#define RK_DWT_LAR          0xe0001fb0u

struct rk_prof_stats {
    uint32_t cpt;               /* DWT cycles per RTOS tick */
    uint32_t blocks;            /* completed USB blocks */
    uint32_t samples;           /* output samples */
    uint32_t overruns;          /* ring overrun jumps */
    uint32_t stalls;            /* DMA stall events */
    uint32_t max_backlog_bytes; /* peak DMA backlog observed */
    uint32_t total_cycles_lo;
    uint32_t total_cycles_hi;
    uint32_t inv_cycles;
    uint32_t demod_cycles;
    uint32_t clean_cycles;
    uint32_t usb_cycles;
    uint32_t block_cycles_max;
    uint32_t cache_active;
};

/* CMD_PROF_STATS a0=2. Leave the v1 response layout intact for existing tools. */
struct rk_prof_stats_v2 {
    uint32_t version, flags, usb_drops, overlap_blocks;
    uint32_t missed_halves, guard_samples, max_backlog_bytes, cpt;
    uint64_t inv_cycles, demod_cycles, clean_cycles, usb_cycles, wait_cycles;
};
_Static_assert(sizeof(struct rk_prof_stats_v2) == 72u, "v2 profiler wire layout");

static inline void rk_dwt_start(void)
{
    REG32(RK_DEMCR) |= (1u << 24);
    REG32(RK_DWT_LAR) = 0xc5acce55u;
    REG32(RK_DWT_CTRL) |= 1u;
}

static inline uint32_t rk_dwt_cycles(void)
{
    return REG32(RK_DWT_CYCCNT);
}

static void rk_dcache_all(uint32_t reg)
{
    REG32(RK_SCB_CSSELR) = 0u;
    DSB_ISB();
    uint32_t ccsidr = REG32(RK_SCB_CCSIDR);
    uint32_t sets = ((ccsidr >> 13) & 0x7fffu) + 1u;
    uint32_t ways = ((ccsidr >> 3) & 0x3ffu) + 1u;
    for (uint32_t w = 0; w < ways; w++) {
        for (uint32_t s = 0; s < sets; s++) {
            REG32(reg) = (w << 30) | (s << 5);
        }
    }
    DSB_ISB();
}

static void rk_cache_regions(int on)
{
    __asm__ volatile("cpsid i" ::: "memory");
    REG32(RK_MPU_RNR)  = 13u;
    REG32(RK_MPU_RBAR) = 0x73200000u | 0x10u | 13u;
    REG32(RK_MPU_RASR) = on ? 0x130b8729u : 0u;
#ifdef RK_CP_FUSION
    /* The CP's two output slots (0x611f0000, 2 x 4 KiB). Stock region 4 maps 0x61000000 normal
     * non-cacheable on the AP (read with cp-status on actual Raven hardware, 2026-12-12; regions
     * 14 and 15 free), so the phase step read each sample over the bus: ~49 cycles a sample,
     * 50k for 1024 against a ~40k budget. Write-through, not shareable: cached; rk_cp_phase
     * drops the slot's lines before reading (RK_CP_INV). The mailbox above stays uncached. */
    REG32(RK_MPU_RNR)  = 14u;
    REG32(RK_MPU_RBAR) = 0x611f0000u | 0x10u | 14u;
    REG32(RK_MPU_RASR) = on ? 0x13020019u : 0u;   /* XN, RW, TEX 0 C 1 B 0, 8 KiB */
#endif
    REG32(RK_MPU_RNR)  = 12u;
    DSB_ISB();
    __asm__ volatile("cpsie i" ::: "memory");
}

static uint32_t g_rk_saved_ccr;
static uint8_t  g_rk_cache_on;

static void rk_cache_on(void)
{
    if (g_rk_cache_on) return;
    g_rk_saved_ccr = REG32(RK_SCB_CCR);
    rk_cache_regions(1);
    if ((g_rk_saved_ccr & RK_SCB_CCR_DC) == 0u) {
        rk_dcache_all(RK_SCB_DCISW);
        REG32(RK_SCB_CCR) = g_rk_saved_ccr | RK_SCB_CCR_DC;
        DSB_ISB();
    }
    g_rk_cache_on = 1u;
}

static void rk_cache_off(void)
{
    if (!g_rk_cache_on) return;
    if ((g_rk_saved_ccr & RK_SCB_CCR_DC) == 0u) {
        REG32(RK_SCB_CCR) &= ~RK_SCB_CCR_DC;
        DSB_ISB();
    }
    rk_dcache_all(RK_SCB_DCCISW);
    rk_cache_regions(0);
    g_rk_cache_on = 0u;
}

/* Lines in the whole D-cache (sets x ways), read once. */
static uint32_t g_rk_dcache_lines;

/* Invalidate a span the DMA wrote. Past twice the cache's line count, cleaning and emptying the
 * whole cache by set and way is cheaper than one operation per 32-byte line: upstream tinkerglass
 * measured 12.4 against 13.8 core cycles a sample at bw=4 (21.5 against 25.2 at bw=5) for a
 * phase packer on fw 1600 (2026-12-08; reported by another implementation). Clean + invalidate,
 * so nothing the CPU wrote is lost; the ring itself is never written by the CPU. */
static void rk_dcache_inv(uint32_t addr, uint32_t len)
{
    if (!g_rk_cache_on || !len) return;
    if (!g_rk_dcache_lines) {
        REG32(RK_SCB_CSSELR) = 0u;
        DSB_ISB();
        uint32_t ccsidr = REG32(RK_SCB_CCSIDR);
        g_rk_dcache_lines = (((ccsidr >> 13) & 0x7fffu) + 1u) * (((ccsidr >> 3) & 0x3ffu) + 1u);
    }
    if (len / 32u > 2u * g_rk_dcache_lines) {
        rk_dcache_all(RK_SCB_DCCISW);
        return;
    }
    uint32_t p = addr & ~31u;
    uint32_t end = (addr + len + 31u) & ~31u;
    DSB_SY();
    for (; p < end; p += 32u) REG32(RK_SCB_DCIMVAC) = p;
    DSB_ISB();
}

static void rk_dcache_clean(uint32_t addr, uint32_t len)
{
    if (!g_rk_cache_on || !len) return;
    uint32_t p = addr & ~31u;
    uint32_t end = (addr + len + 31u) & ~31u;
    DSB_SY();
    for (; p < end; p += 32u) REG32(RK_SCB_DCCMVAC) = p;
    DSB_ISB();
}

#endif
