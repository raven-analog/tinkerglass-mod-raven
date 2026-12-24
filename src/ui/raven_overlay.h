/*
 * raven_overlay.h — the RAVEN menu canvas as NV12 + alpha, blended into VIDEO0 rows.
 *
 * The menu is drawn with tg_ui on a 1920x1080 straight-alpha ARGB canvas (raven_ui.c). VIDEO0 is
 * NV12 at the same size, written row by row in cached memory (video0_plane.h). raven_ovl_build
 * turns the canvas into premultiplied Y / U,V and an inverse alpha; the present then blends a row
 * with raven_ovl_y_row / raven_ovl_uv_row:
 *     out = pre + video * (255 - a) / 255
 *
 * Layout, for the A53: each row is cut into 16-byte blocks. A flat block (every byte blends the
 * same: most of the card, and the transparent margin, which blends as the identity) is one word
 * in the row's block table. Only the other blocks (text, edges, bars) keep their bytes, packed
 * one after the other in a pool in row order, so the blend reads them as one forward stream.
 * Reading them from plane-sized arrays instead missed the cache on every block (~4 ms a frame).
 * A block with no transparency at all (the opaque card) is a plain store, no blend: the A53's
 * 64-bit NEON needs ~35 cycles to blend 16 bytes.
 *
 * Colours are BT.709 limited range, as s2/rk_osd.h. Header-only and libc-only, so a host test
 * can drive it. SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RAVEN_OVERLAY_H
#define RAVEN_OVERLAY_H

#include <stdint.h>
#include <string.h>
#ifdef __aarch64__
#include <arm_neon.h>
#endif

#define RAVEN_OVL_W 1920u
#define RAVEN_OVL_H 1080u
#define RAVEN_OVL_BLOCKS (RAVEN_OVL_W / 16u)
#define RAVEN_OVL_FLAT 0x80000000u
#define RAVEN_OVL_OPAQUE 0x40000000u   /* every ia is 0: the block is a plain store */
/* worst case per row pair (2 luma rows + 1 chroma row): 2*120*32 + 120*24 = 10560 bytes */
#define RAVEN_OVL_PAIR_BYTES (2u * RAVEN_OVL_BLOCKS * 32u + RAVEN_OVL_BLOCKS * 24u)
#define RAVEN_OVL_POOL ((RAVEN_OVL_H / 2u) * RAVEN_OVL_PAIR_BYTES)

struct raven_ovl {
    uint8_t b0[RAVEN_OVL_H], b1[RAVEN_OVL_H];            /* luma row: blocks [b0, b1); equal: none */
    uint8_t c0[RAVEN_OVL_H / 2], c1[RAVEN_OVL_H / 2];    /* chroma row (960 U,V pairs) */
    uint8_t y_lit[RAVEN_OVL_H], c_lit[RAVEN_OVL_H / 2];  /* literal block counts per row (for dirty updates) */
    uint8_t y_o0[RAVEN_OVL_H], y_o1[RAVEN_OVL_H];        /* longest run of opaque blocks [o0, o1): no video shows */
    uint8_t c_o0[RAVEN_OVL_H / 2], c_o1[RAVEN_OVL_H / 2];
    /* per block: RAVEN_OVL_FLAT | ia << 8 | pre (luma), RAVEN_OVL_FLAT | ia << 16 | v << 8 | u
     * (chroma), else the block's byte offset in pool: luma pre[16] ia[16], chroma uv[16] ia[8];
     * RAVEN_OVL_OPAQUE on either: no ia is above 0 */
    uint32_t yb[RAVEN_OVL_H][RAVEN_OVL_BLOCKS];
    uint32_t cb[RAVEN_OVL_H / 2][RAVEN_OVL_BLOCKS];
    unsigned rows;                                       /* rows with any pixel (0: nothing to blend) */
    unsigned literal;                                    /* blocks kept in the pool (diagnostics) */
    uint8_t pool[RAVEN_OVL_POOL];
};

static inline unsigned raven_div255(unsigned v) { return (v + 1u + (v >> 8)) >> 8; }

static inline void raven_rgb_yuv(uint32_t argb, int *y, int *u, int *v)
{
    int r = (argb >> 16) & 255, g = (argb >> 8) & 255, b = argb & 255;
    *y = 16 + ((47 * r + 157 * g + 16 * b + 128) >> 8);
    *u = 128 + ((-26 * r - 86 * g + 112 * b + 128) >> 8);
    *v = 128 + ((112 * r - 102 * g - 10 * b + 128) >> 8);
}

/* premultiplied Y and inverse alpha of one ARGB pixel */
static inline void raven_px_y(uint32_t argb, uint8_t *pre, uint8_t *ia)
{
    unsigned a = argb >> 24;
    int y, u, v;
    raven_rgb_yuv(argb, &y, &u, &v);
    *pre = (uint8_t)raven_div255((unsigned)y * a);
    *ia = (uint8_t)(255u - a);
}

/* the 2x2 block at (x, y0) as premultiplied U, V and the inverse of its mean alpha */
static inline void raven_px_uv(const uint32_t *p0, const uint32_t *p1, unsigned x, uint8_t *u8, uint8_t *v8,
                               uint8_t *ia)
{
    uint32_t q[4] = { p0[x], p0[x + 1u], p1[x], p1[x + 1u] };
    unsigned asum = 0, us = 0, vs = 0;
    for (int k = 0; k < 4; k++) {
        unsigned a = q[k] >> 24;
        int yy, u, v;
        raven_rgb_yuv(q[k], &yy, &u, &v);
        asum += a;
        us += (unsigned)u * a;
        vs += (unsigned)v * a;
    }
    *u8 = (uint8_t)raven_div255((us + 2u) / 4u);
    *v8 = (uint8_t)raven_div255((vs + 2u) / 4u);
    *ia = (uint8_t)(255u - (asum + 2u) / 4u);
}

/* Eight pixel pairs from p on: any alpha at all, and one colour throughout. */
static inline int raven_block_alpha(const uint32_t *p)
{
    uint64_t q[8];
    memcpy(q, p, sizeof q);
    return ((q[0] | q[1] | q[2] | q[3] | q[4] | q[5] | q[6] | q[7]) & 0xff000000ff000000u) != 0;
}

static inline int raven_block_one_colour(const uint32_t *p, uint32_t c)
{
    const uint64_t cc = (uint64_t)c << 32 | c;
    uint64_t q[8];
    memcpy(q, p, sizeof q);
    return !((q[0] ^ cc) | (q[1] ^ cc) | (q[2] ^ cc) | (q[3] ^ cc) |
             (q[4] ^ cc) | (q[5] ^ cc) | (q[6] ^ cc) | (q[7] ^ cc));
}

/* The blocks [l, r) of a row that hold any alpha. */
static inline int raven_row_blank(const uint32_t *p, unsigned *l, unsigned *r)
{
    unsigned a = 0, b = RAVEN_OVL_BLOCKS;
    while (a < RAVEN_OVL_BLOCKS && !raven_block_alpha(p + 16u * a)) a++;
    if (a == RAVEN_OVL_BLOCKS) return 1;
    while (!raven_block_alpha(p + 16u * (b - 1u))) b--;
    *l = a;
    *r = b;
    return 0;
}

static inline void raven_opaque_run(const uint32_t *w, unsigned from, unsigned to, uint8_t *o0, uint8_t *o1)
{
    *o0 = *o1 = 0;
    for (unsigned b = from; b < to; b++) {
        const unsigned first = b;
        while (b < to && (w[b] & RAVEN_OVL_OPAQUE)) b++;
        if (b - first > (unsigned)(*o1 - *o0)) { *o0 = (uint8_t)first; *o1 = (uint8_t)b; }
    }
}

/* Encode one 2-row pair (luma 2*cy, 2*cy+1 and chroma cy) into its dedicated pool slice. */
static inline void raven_ovl_encode_pair(struct raven_ovl *o, const uint32_t *argb, unsigned cy)
{
    size_t used = (size_t)cy * RAVEN_OVL_PAIR_BYTES;
    uint8_t pre[16], ia[16], uv[16], cia[8];
    for (unsigned sub = 0; sub < 2u; sub++) {
        unsigned y = 2u * cy + sub;
        if (o->b0[y] != o->b1[y]) o->rows--;
        o->literal -= o->y_lit[y];
        o->b0[y] = o->b1[y] = 0;
        o->y_o0[y] = o->y_o1[y] = 0;
        o->y_lit[y] = 0;
        const uint32_t *p = argb + (size_t)y * RAVEN_OVL_W;
        unsigned bl, br;
        if (raven_row_blank(p, &bl, &br)) continue;
        o->rows++;
        o->b0[y] = (uint8_t)bl;
        o->b1[y] = (uint8_t)br;
        uint32_t last = 0;
        uint8_t lp = 0, la = 255;          /* a transparent pixel: pre 0, ia 255 (identity) */
        for (unsigned b = bl; b < br; b++) {
            const uint64_t *p64 = (const uint64_t *)(p + 16u * b);
            if (!(p64[0] | p64[1] | p64[2] | p64[3] | p64[4] | p64[5] | p64[6] | p64[7])) {
                o->yb[y][b] = RAVEN_OVL_FLAT | (255u << 8);
                continue;
            }
            if (raven_block_one_colour(p + 16u * b, p[16u * b])) {      /* most of a card */
                if (p[16u * b] != last) { last = p[16u * b]; raven_px_y(last, &lp, &la); }
                o->yb[y][b] = RAVEN_OVL_FLAT | (la ? 0u : RAVEN_OVL_OPAQUE) | (uint32_t)la << 8 | lp;
                continue;
            }
            int flat = 1;
            for (unsigned k = 0; k < 16u; k++) {
                uint32_t c = p[16u * b + k];
                if (c != last) { raven_px_y(c, &lp, &la); last = c; }
                pre[k] = lp;
                ia[k] = la;
                flat &= pre[k] == pre[0] && ia[k] == ia[0];
            }
            int opaque = 1;
            for (unsigned k = 0; k < 16u; k++) opaque &= ia[k] == 0;
            if (flat) {
                o->yb[y][b] = RAVEN_OVL_FLAT | (opaque ? RAVEN_OVL_OPAQUE : 0u) | (uint32_t)ia[0] << 8 | pre[0];
            } else {
                o->yb[y][b] = (uint32_t)used | (opaque ? RAVEN_OVL_OPAQUE : 0u);
                memcpy(o->pool + used, pre, 16);
                memcpy(o->pool + used + 16u, ia, 16);
                used += 32u;
                o->y_lit[y]++;
                o->literal++;
            }
        }
        raven_opaque_run(o->yb[y], bl, br, &o->y_o0[y], &o->y_o1[y]);
    }
    o->literal -= o->c_lit[cy];
    o->c0[cy] = o->c1[cy] = 0;
    o->c_o0[cy] = o->c_o1[cy] = 0;
    o->c_lit[cy] = 0;
    unsigned y0 = 2u * cy, y1 = y0 + 1u;
    unsigned bl = 255, br = 0;
    if (o->b0[y0] != o->b1[y0]) { bl = o->b0[y0]; br = o->b1[y0]; }
    if (o->b0[y1] != o->b1[y1]) {
        if (o->b0[y1] < bl) bl = o->b0[y1];
        if (o->b1[y1] > br) br = o->b1[y1];
    }
    if (bl >= br) return;
    o->c0[cy] = (uint8_t)bl;
    o->c1[cy] = (uint8_t)br;
    const uint32_t *p0 = argb + (size_t)y0 * RAVEN_OVL_W, *p1 = argb + (size_t)y1 * RAVEN_OVL_W;
    uint32_t last = 0;
    int last_ok = 0;
    uint8_t lu = 0, lv = 0, la = 255;
    for (unsigned b = bl; b < br; b++) {
        const uint64_t *q0 = (const uint64_t *)(p0 + 16u * b);
        const uint64_t *q1 = (const uint64_t *)(p1 + 16u * b);
        if (!((q0[0] | q0[1] | q0[2] | q0[3] | q0[4] | q0[5] | q0[6] | q0[7]) |
              (q1[0] | q1[1] | q1[2] | q1[3] | q1[4] | q1[5] | q1[6] | q1[7]))) {
            o->cb[cy][b] = RAVEN_OVL_FLAT | (255u << 16);
            continue;
        }
        const uint32_t one = p0[16u * b];
        if (raven_block_one_colour(p0 + 16u * b, one) && raven_block_one_colour(p1 + 16u * b, one)) {
            if (!last_ok || one != last) raven_px_uv(p0, p1, 16u * b, &lu, &lv, &la);
            last = one;
            last_ok = 1;
            o->cb[cy][b] = RAVEN_OVL_FLAT | (la ? 0u : RAVEN_OVL_OPAQUE) | (uint32_t)la << 16 | (uint32_t)lv << 8 | lu;
            continue;
        }
        int flat = 1;
        for (unsigned k = 0; k < 8u; k++) {
            unsigned x = 16u * b + 2u * k;
            uint32_t c = p0[x];
            int same = p0[x + 1u] == c && p1[x] == c && p1[x + 1u] == c;   /* one colour in the 2x2 */
            if (!(same && last_ok && c == last)) {
                raven_px_uv(p0, p1, x, &lu, &lv, &la);
                last = c;
                last_ok = same;
            }
            uv[2u * k] = lu;
            uv[2u * k + 1u] = lv;
            cia[k] = la;
            flat &= lu == uv[0] && lv == uv[1] && la == cia[0];
        }
        int opaque = 1;
        for (unsigned k = 0; k < 8u; k++) opaque &= cia[k] == 0;
        if (flat) {
            o->cb[cy][b] = RAVEN_OVL_FLAT | (opaque ? RAVEN_OVL_OPAQUE : 0u) | (uint32_t)cia[0] << 16 |
                           (uint32_t)uv[1] << 8 | uv[0];
        } else {
            o->cb[cy][b] = (uint32_t)used | (opaque ? RAVEN_OVL_OPAQUE : 0u);
            memcpy(o->pool + used, uv, 16);
            memcpy(o->pool + used + 16u, cia, 8);
            used += 24u;
            o->c_lit[cy]++;
            o->literal++;
        }
    }
    raven_opaque_run(o->cb[cy], bl, br, &o->c_o0[cy], &o->c_o1[cy]);
}

/* Rebuild only dirty rows [top, bottom) incrementally without scanning/clearing outside rows. */
static inline void raven_ovl_update_rows(struct raven_ovl *o, const uint32_t *argb, unsigned top, unsigned bottom)
{
    if (bottom > RAVEN_OVL_H) bottom = RAVEN_OVL_H;
    top &= ~1u;
    bottom = (bottom + 1u) & ~1u;
    if (top >= bottom) return;
    for (unsigned cy = top / 2u; cy < bottom / 2u; cy++) raven_ovl_encode_pair(o, argb, cy);
}

/* Rebuild from an ARGB canvas. Only rows [top, bottom) are looked at; every other row is empty. */
static inline void raven_ovl_build(struct raven_ovl *o, const uint32_t *argb, unsigned top, unsigned bottom)
{
    if (bottom > RAVEN_OVL_H) bottom = RAVEN_OVL_H;
    top &= ~1u;
    bottom = (bottom + 1u) & ~1u;
    memset(o->b0, 0, sizeof o->b0);
    memset(o->b1, 0, sizeof o->b1);
    memset(o->c0, 0, sizeof o->c0);
    memset(o->c1, 0, sizeof o->c1);
    memset(o->y_o0, 0, sizeof o->y_o0);
    memset(o->y_o1, 0, sizeof o->y_o1);
    memset(o->c_o0, 0, sizeof o->c_o0);
    memset(o->c_o1, 0, sizeof o->c_o1);
    memset(o->y_lit, 0, sizeof o->y_lit);
    memset(o->c_lit, 0, sizeof o->c_lit);
    o->rows = o->literal = 0;
    for (unsigned cy = top / 2u; cy < bottom / 2u; cy++) raven_ovl_encode_pair(o, argb, cy);
}

static inline int raven_ovl_y_active(const struct raven_ovl *o, unsigned y)
{
    return o && o->rows && y < RAVEN_OVL_H && o->b0[y] != o->b1[y];
}

static inline int raven_ovl_uv_active(const struct raven_ovl *o, unsigned cy)
{
    return o && o->rows && cy < RAVEN_OVL_H / 2u && o->c0[cy] != o->c1[cy];
}

/* Of an active row (cy with uv): how many panel pixels from the left on can show video, for a picture
 * that ends at panel pixel `right`. What lies behind the card up to there need not be scaled. */
static inline unsigned raven_ovl_shown(const struct raven_ovl *o, unsigned y, unsigned uv, unsigned right)
{
    const unsigned o0 = uv ? o->c_o0[y] : o->y_o0[y], o1 = uv ? o->c_o1[y] : o->y_o1[y];
    return o1 > o0 && 16u * o1 >= right ? (o0 ? 16u * o0 : 16u) : RAVEN_OVL_W;
}

#ifdef __aarch64__
/* pre + div255(v * ia), 16 at a time; the same integer formula as raven_div255, so bit-identical */
static inline uint8x16_t raven_blend16(uint8x16_t v, uint8x16_t ia, uint8x16_t pre)
{
    uint16x8_t lo = vmull_u8(vget_low_u8(v), vget_low_u8(ia));
    uint16x8_t hi = vmull_high_u8(v, ia);
    const uint16x8_t one = vdupq_n_u16(1);
    lo = vaddq_u16(vaddq_u16(lo, one), vshrq_n_u16(lo, 8));
    hi = vaddq_u16(vaddq_u16(hi, one), vshrq_n_u16(hi, 8));
    return vaddq_u8(pre, vcombine_u8(vshrn_n_u16(lo, 8), vshrn_n_u16(hi, 8)));
}
#endif

/* Blend panel luma row y (1920 bytes) in place. */
static inline void raven_ovl_y_row(const struct raven_ovl *o, unsigned y, uint8_t *row)
{
    for (unsigned b = o->b0[y]; b < o->b1[y]; b++) {
        uint8_t *d = row + 16u * b;
        uint32_t w = o->yb[y][b];
        if (w & RAVEN_OVL_OPAQUE) {
#ifdef __aarch64__
            /* NEON stores: a variable-value memset is a libc call here, ~25 cycles a block */
            vst1q_u8(d, (w & RAVEN_OVL_FLAT) ? vdupq_n_u8((uint8_t)w) : vld1q_u8(o->pool + (w & ~RAVEN_OVL_OPAQUE)));
#else
            if (w & RAVEN_OVL_FLAT) memset(d, (int)(w & 255u), 16);
            else memcpy(d, o->pool + (w & ~RAVEN_OVL_OPAQUE), 16);
#endif
            continue;
        }
#ifdef __aarch64__
        if (w & RAVEN_OVL_FLAT)
            vst1q_u8(d, raven_blend16(vld1q_u8(d), vdupq_n_u8((uint8_t)(w >> 8)), vdupq_n_u8((uint8_t)w)));
        else
            vst1q_u8(d, raven_blend16(vld1q_u8(d), vld1q_u8(o->pool + w + 16u), vld1q_u8(o->pool + w)));
#else
        if (w & RAVEN_OVL_FLAT) {
            unsigned pre = w & 255u, ia = (w >> 8) & 255u;
            for (int k = 0; k < 16; k++) d[k] = (uint8_t)(pre + raven_div255((unsigned)d[k] * ia));
        } else {
            const uint8_t *pre = o->pool + w, *ia = pre + 16;
            for (int k = 0; k < 16; k++) d[k] = (uint8_t)(pre[k] + raven_div255((unsigned)d[k] * ia[k]));
        }
#endif
    }
}

/* Blend panel chroma row cy (960 interleaved U,V pairs) in place. */
static inline void raven_ovl_uv_row(const struct raven_ovl *o, unsigned cy, uint8_t *row)
{
    for (unsigned b = o->c0[cy]; b < o->c1[cy]; b++) {
        uint8_t *d = row + 16u * b;
        uint32_t w = o->cb[cy][b];
        if (w & RAVEN_OVL_OPAQUE) {
#ifdef __aarch64__
            vst1q_u8(d, (w & RAVEN_OVL_FLAT) ? vreinterpretq_u8_u16(vdupq_n_u16((uint16_t)(w & 0xffffu)))
                                             : vld1q_u8(o->pool + (w & ~RAVEN_OVL_OPAQUE)));
#else
            if (w & RAVEN_OVL_FLAT) {
                for (int k = 0; k < 16; k += 2) { d[k] = (uint8_t)w; d[k + 1] = (uint8_t)(w >> 8); }
            } else {
                memcpy(d, o->pool + (w & ~RAVEN_OVL_OPAQUE), 16);
            }
#endif
            continue;
        }
#ifdef __aarch64__
        if (w & RAVEN_OVL_FLAT) {
            uint8x16_t uv = vreinterpretq_u8_u16(vdupq_n_u16((uint16_t)(w & 0xffffu)));
            vst1q_u8(d, raven_blend16(vld1q_u8(d), vdupq_n_u8((uint8_t)(w >> 16)), uv));
        } else {
            uint8x8_t k = vld1_u8(o->pool + w + 16u);
            uint8x16_t kk = vcombine_u8(vzip1_u8(k, k), vzip2_u8(k, k));   /* one alpha per U,V pair */
            vst1q_u8(d, raven_blend16(vld1q_u8(d), kk, vld1q_u8(o->pool + w)));
        }
#else
        if (w & RAVEN_OVL_FLAT) {
            unsigned u = w & 255u, v = (w >> 8) & 255u, ia = (w >> 16) & 255u;
            for (int k = 0; k < 16; k += 2) {
                d[k] = (uint8_t)(u + raven_div255((unsigned)d[k] * ia));
                d[k + 1] = (uint8_t)(v + raven_div255((unsigned)d[k + 1] * ia));
            }
        } else {
            const uint8_t *pre = o->pool + w, *ia = pre + 16;
            for (int k = 0; k < 16; k++) d[k] = (uint8_t)(pre[k] + raven_div255((unsigned)d[k] * ia[k / 2]));
        }
#endif
    }
}

#endif
