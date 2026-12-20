/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RK_USB_POOL_H
#define RK_USB_POOL_H

/*
 * Optional larger TX buffers for the stock usb0bulk10 driver (G3 01.00.1600, build 38460).
 *
 * Stock (source-code verified on our own AP ITCM dump, docs/USB-TX-POOL.md):
 *   bulk_dev_init (AP 0xa952) sets a 5 x 2048 B write pool and a 5 x 2048 B read pool.
 *   bulk_write (AP 0xae00, ops[3]) loops: take a pool request (10 tick wait), memcpy
 *   min(left, capacity) into it, queue it with the ZLP flag. So one DEV_WRITE of a 32 KiB
 *   block is sixteen 2 KiB USB transfers, each closed by a ZLP. The completion (AP 0x123bc)
 *   frees the dwc3 request and returns the pool request; it does not look at the capacity.
 *   Pool request (handle h, as returned by the pool get): h[0] data pointer (stock h + 0x34,
 *   inline after the header), h[1] offset, h[2] capacity, h[3] length.
 *
 * Here: hold all five write requests (the pool's own get), then point each at a fixed
 * buffer in hook RAM with a larger capacity, or back at its inline stock buffer. Holding
 * all five means none is IN_FLIGHT while it changes. The stock pointer is h + 0x34, so a
 * restore needs no saved state. The buffers sit in the same LK SRAM bank as the stock
 * usb_heap (0x61001800, 192 KiB, flag 0x200); the swap is refused unless the MPU gives
 * both addresses the same memory attributes. The read pool is never touched.
 */

#include <stdint.h>

#define RK_USB_POOL_N        5u
#define RK_USB_POOL_MAX      32768u
#define RK_USB_POOL_STOCK    2048u
#ifndef RK_AP_BULK_WRITE
#define RK_AP_BULK_WRITE     0x0000ae01u /* f_bulk.c bulk_write, fw 1600 build 38460 */
#define RK_AP_POOL_GET       0x00021bd9u /* (pool, ticks) -> request or NULL */
#define RK_AP_REQ_RELEASE    0x00021ca9u /* (request) -> back to its own pool */
#endif

typedef void *(*rk_pool_get_fn)(void *pool, uint32_t ticks);
typedef void  (*rk_req_release_fn)(void *req);

/* A host test supplies its own pool, release and MPU model (host/tests). */
#ifndef RK_USB_POOL_HOST_TEST
#define RK_USB_POOL_GET(pool, ticks) ((rk_pool_get_fn)RK_AP_POOL_GET)(pool, ticks)
#define RK_USB_REQ_RELEASE(req)      ((rk_req_release_fn)RK_AP_REQ_RELEASE)(req)

/* Fixed address (rk_s2_hook.ld HOOK_POOL), outside .bss: a rebuilt hook keeps its globals
 * clear of buffers a running driver may still fill. */
static uint8_t g_usb_pool[RK_USB_POOL_N][RK_USB_POOL_MAX]
    __attribute__((section(".usbpool"), aligned(32)));

/* Memory attributes (XN, AP, TEX, S, C, B) of the highest enabled MPU region holding a. */
static uint32_t rk_mpu_attr(uint32_t a)
{
    uint32_t attr = 0u, saved = REG32(0xe000ed98u);
    for (uint32_t r = 0; r < 16u; r++) {
        REG32(0xe000ed98u) = r;
        uint32_t rbar = REG32(0xe000ed9cu), rasr = REG32(0xe000eda0u);
        uint32_t bits = ((rasr >> 1) & 31u) + 1u;
        uint32_t off = a - (rbar & ~31u);
        if (!(rasr & 1u) || (bits < 32u && off >> bits)) continue;
        if (bits >= 8u && ((rasr >> 8) >> (off >> (bits - 3u)) & 1u)) continue;
        attr = (rasr & 0x173f0000u) | 1u;
    }
    REG32(0xe000ed98u) = saved;
    return attr;
}
#endif

/* bytes = new capacity (0 = stock). out: [0] capacity now, [1] requests changed,
 * [2] MPU attr of our buffers, [3] of the stock buffers. */
static uint32_t rk_usb_pool_set(void *dev, uint32_t bytes, uint32_t out[4])
{
    if (!RK_AP_BULK_WRITE || !RK_AP_POOL_GET || !RK_AP_REQ_RELEASE) return ST_FORBIDDEN;
    uint8_t *bulk = (uint8_t *)dev - 0x1cu;
    uint8_t *wrap = *(uint8_t **)(bulk + 0xb4u);
    if ((*(uint32_t **)((uint8_t *)dev + 4u))[3] != RK_AP_BULK_WRITE || !wrap ||
        *(uint32_t *)(wrap + 4u + 0x18u) != RK_USB_POOL_N)
        return ST_FORBIDDEN;
    if (bytes && (bytes > RK_USB_POOL_MAX || bytes % 512u)) return ST_BAD_CFG;
    uint8_t **reqs = *(uint8_t ***)(wrap + 4u + 0x14u);
    out[2] = rk_mpu_attr((uint32_t)(uintptr_t)g_usb_pool);
    out[3] = rk_mpu_attr((uint32_t)(uintptr_t)reqs[0] + 0x34u);
    if (bytes && out[2] != out[3]) return ST_FORBIDDEN;

    uint32_t *held[RK_USB_POOL_N];
    unsigned k = 0;
    while (k < RK_USB_POOL_N &&
           (held[k] = RK_USB_POOL_GET(wrap + 4u, 100u)) != NULL) k++;
    uint32_t st = k == RK_USB_POOL_N ? ST_OK : ST_NO_LOCK;
    for (unsigned i = 0; st == ST_OK && i < k; i++) {
        uint32_t data = held[i][0], own = (uint32_t)(uintptr_t)held[i] + 0x34u;
        if (data != own && data - (uint32_t)(uintptr_t)g_usb_pool >= sizeof(g_usb_pool))
            st = ST_FORBIDDEN;
    }
    out[0] = k ? held[0][2] : 0u;
    for (unsigned i = 0; i < k; i++) {
        if (st == ST_OK) {
            held[i][0] = bytes ? (uint32_t)(uintptr_t)g_usb_pool[i] : (uint32_t)(uintptr_t)held[i] + 0x34u;
            held[i][2] = out[0] = bytes ? bytes : RK_USB_POOL_STOCK;
        }
        RK_USB_REQ_RELEASE(held[i]);
    }
    out[1] = st == ST_OK ? k : 0u;
    return st;
}

#endif
