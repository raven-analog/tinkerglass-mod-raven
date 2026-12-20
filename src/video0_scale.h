// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef RK_VIDEO0_SCALE_H
#define RK_VIDEO0_SCALE_H
#include <stdint.h>
#include <string.h>
#ifdef __aarch64__
#include <arm_neon.h>
#endif

/* Catmull-Rom cubic (docs/PICTURE-PLAN.md, "Scaler"): four taps p[-1], p[0], p[1], p[2] at
 * fraction t, in 1/64. The outer two are never positive, so they are kept as magnitudes:
 * out = (w1*p0 + w2*p1 - w0*p[-1] - w3*p2) / 64, saturated to 0..255. */
static inline void v0_cubic(double t, uint8_t w[4])
{
    double t2 = t*t, t3 = t2*t;
    w[0] = (uint8_t)(-(-t3 + 2*t2 - t) * 32 + 0.5);
    w[2] = (uint8_t)((-3*t3 + 4*t2 + t) * 32 + 0.5);
    w[3] = (uint8_t)(-(t3 - t2) * 32 + 0.5);
    w[1] = (uint8_t)(64 + w[0] + w[3] - w[2]);
}

static inline uint8_t v0_cubic_px(int m, int a, int b, int p, const uint8_t w[4], int shift)
{
    int v = (a*w[1] + b*w[2] - m*w[0] - p*w[3] + (1 << (shift-1))) >> shift;
    return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
}

/* Horizontal taps for 640 -> 1440 or 1920. Each group of 16 output bytes
 * comes from one bounded vector load. Interleaved chroma uses pair indices. */
struct v0_taps {
    uint8_t tap[4][16], weight[4][16];
    unsigned offset;
};

struct v0_filter {
    unsigned width;
    struct v0_taps taps[2][1920 / 16];
};

static inline void v0_filter_init(struct v0_filter *f, unsigned width)
{
    if (f->width == width) return;
    f->width = width;
#ifdef __aarch64__
    if (width == 1920) return;
#endif
    for (unsigned uv = 0; uv <= 1; ++uv) {
        int step = 1 + uv, count = 640 / step, dest = (int)width / step;
        for (int x = 0; x < (int)width; x += 16) {
            struct v0_taps *t = &f->taps[uv][x / 16];
            for (int i = 0; i < 16; ++i) {
                int pos = (2 * ((x + i) / step) + 1) * count - dest;
                if (pos < 0) pos = 0;
                int a = pos / (2 * dest);
                if (!i) {
                    int first = (a > 0 ? a - 1 : 0) * step;
                    t->offset = first < 624 ? first : 624;
                }
                uint8_t w[4];
                v0_cubic((double)(pos % (2 * dest)) / (2 * dest), w);
                for (int k = 0; k < 4; ++k) {
                    int n = a - 1 + k;
                    if (n < 0) n = 0;
                    if (n > count - 1) n = count - 1;
                    t->tap[k][i] = (uint8_t)(n * step + i % step - t->offset);
                    t->weight[k][i] = w[k];
                }
            }
        }
    }
}

#ifdef __aarch64__
/* (w1*b + w2*c - w0*a - w3*d) / 2^shift, saturated: the positive pair cannot pass 16 bits */
#define V0_CUBIC_NEON(a, b, c, d, w0, w1, w2, w3, shift) __extension__ ({                       \
    uint16x8_t plo = vmlal_u8(vmull_u8(vget_low_u8(b), vget_low_u8(w1)), vget_low_u8(c), vget_low_u8(w2)); \
    uint16x8_t phi = vmlal_high_u8(vmull_high_u8(b, w1), c, w2);                                \
    uint16x8_t nlo = vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(w0)), vget_low_u8(d), vget_low_u8(w3)); \
    uint16x8_t nhi = vmlal_high_u8(vmull_high_u8(a, w0), d, w3);                                \
    vqrshrn_high_n_u16(vqrshrn_n_u16(vqsubq_u16(plo, nlo), shift), vqsubq_u16(phi, nhi), shift); })

/* At 3x the centre output is the input itself; the two side samples sit a third of a pixel
 * out: cubic weights 5, 50, 21, 2 (v0_cubic(1/3)), mirrored for the left one. */
static inline void v0_wide(const uint8_t *in, uint8_t *out, unsigned uv)
{
    const uint8x16_t w5 = vdupq_n_u8(5), w50 = vdupq_n_u8(50), w21 = vdupq_n_u8(21), w2 = vdupq_n_u8(2);
    uint8x16_t cur = vld1q_u8(in);
    uint8x16_t prev = uv ? vreinterpretq_u8_u16(vdupq_laneq_u16(vreinterpretq_u16_u8(cur), 0))
                         : vdupq_laneq_u8(cur, 0);
    for (unsigned x = 0; x < 640; x += 16) {
        uint8x16_t next;
        if (x < 624) next = vld1q_u8(in+x+16);
        else next = uv ? vreinterpretq_u8_u16(vdupq_laneq_u16(vreinterpretq_u16_u8(cur), 7))
                       : vdupq_laneq_u8(cur, 15);
        if (uv) {
            uint8x16_t l1 = vextq_u8(prev,cur,14), l2 = vextq_u8(prev,cur,12);
            uint8x16_t r1 = vextq_u8(cur,next,2), r2 = vextq_u8(cur,next,4);
            uint16x8x3_t triplet = {{
                vreinterpretq_u16_u8(V0_CUBIC_NEON(r1, cur, l1, l2, w5, w50, w21, w2, 6)),
                vreinterpretq_u16_u8(cur),
                vreinterpretq_u16_u8(V0_CUBIC_NEON(l1, cur, r1, r2, w5, w50, w21, w2, 6))}};
            vst3q_u16((uint16_t *)(out+3*x), triplet);
        } else {
            uint8x16_t l1 = vextq_u8(prev,cur,15), l2 = vextq_u8(prev,cur,14);
            uint8x16_t r1 = vextq_u8(cur,next,1), r2 = vextq_u8(cur,next,2);
            uint8x16x3_t triplet = {{V0_CUBIC_NEON(r1, cur, l1, l2, w5, w50, w21, w2, 6), cur,
                                    V0_CUBIC_NEON(l1, cur, r1, r2, w5, w50, w21, w2, 6)}};
            vst3q_u8(out+3*x, triplet);
        }
        prev = cur;
        cur = next;
    }
    /* the first output sits left of pixel 0: clamped to it, as the table does */
    out[0] = in[0];
    if (uv) out[1] = in[1];
}
#endif

static inline void v0_horizontal(const struct v0_filter *f, const uint8_t *in,
                                 uint8_t *out, unsigned uv)
{
#ifdef __aarch64__
    if (f->width == 1920) {
        v0_wide(in, out, uv);
        return;
    }
#endif
    for (unsigned x = 0; x < f->width; x += 16) {
        const struct v0_taps *t = &f->taps[uv][x / 16];
        const uint8_t *src = in + t->offset;
#ifdef __aarch64__
        uint8x16_t s = vld1q_u8(src);
        uint8x16_t a = vqtbl1q_u8(s, vld1q_u8(t->tap[0])), b = vqtbl1q_u8(s, vld1q_u8(t->tap[1]));
        uint8x16_t c = vqtbl1q_u8(s, vld1q_u8(t->tap[2])), d = vqtbl1q_u8(s, vld1q_u8(t->tap[3]));
        vst1q_u8(out + x, V0_CUBIC_NEON(a, b, c, d, vld1q_u8(t->weight[0]), vld1q_u8(t->weight[1]),
                                        vld1q_u8(t->weight[2]), vld1q_u8(t->weight[3]), 6));
#else
        for (unsigned i = 0; i < 16; ++i) {
            uint8_t w[4] = {t->weight[0][i], t->weight[1][i], t->weight[2][i], t->weight[3][i]};
            out[x+i] = v0_cubic_px(src[t->tap[0][i]], src[t->tap[1][i]], src[t->tap[2][i]],
                                   src[t->tap[3][i]], w, 6);
        }
#endif
    }
}

/* Vertical Catmull-Rom on quarter phases, in 1/128: rows m (above), a, b, p (below). Phase 0 is
 * row a itself. Writes directly to VIDEO0 unless a menu or OSD needs a cached row for blending. */
static const uint8_t v0_vw[4][4] = {{0, 128, 0, 0}, {9, 111, 29, 3}, {8, 72, 72, 8}, {3, 29, 111, 9}};

static __attribute__((noinline)) void v0_vertical(const uint8_t *m, const uint8_t *a, const uint8_t *b,
                                                  const uint8_t *p, unsigned phase, uint8_t *out, unsigned width)
{
    if (!phase) {
        memcpy(out, a, width);
        return;
    }
    const uint8_t *w = v0_vw[phase];
#ifdef __aarch64__
    const uint8x16_t w0 = vdupq_n_u8(w[0]), w1 = vdupq_n_u8(w[1]), w2 = vdupq_n_u8(w[2]), w3 = vdupq_n_u8(w[3]);
    /* Both active widths are multiples of 96 bytes. */
    for (unsigned x = 0; x < width; x += 16) {
        uint8x16_t r = V0_CUBIC_NEON(vld1q_u8(m+x), vld1q_u8(a+x), vld1q_u8(b+x), vld1q_u8(p+x),
                                     w0, w1, w2, w3, 7);
        vst1q_u8(out+x, r);
    }
#else
    for (unsigned x = 0; x < width; ++x)
        out[x] = v0_cubic_px(m[x], a[x], b[x], p[x], w, 7);
#endif
}

/* Multi-row vertical Catmull-Rom: loads the four shared source vectors (m, a, b, p) ONCE
 * and emits cnt (1..4) output rows at their respective quarter phases directly into dst. */
static __attribute__((noinline)) void v0_vertical_multi(const uint8_t *m, const uint8_t *a,
                                                        const uint8_t *b, const uint8_t *p,
                                                        const unsigned *phases, uint8_t *const *outs,
                                                        unsigned cnt, unsigned width)
{
    if (cnt == 1u) {
        v0_vertical(m, a, b, p, phases[0], outs[0], width);
        return;
    }
#ifdef __aarch64__
    uint8x16_t w0[4], w1[4], w2[4], w3[4];
    for (unsigned k = 0; k < cnt; ++k) {
        const uint8_t *w = v0_vw[phases[k]];
        w0[k] = vdupq_n_u8(w[0]);
        w1[k] = vdupq_n_u8(w[1]);
        w2[k] = vdupq_n_u8(w[2]);
        w3[k] = vdupq_n_u8(w[3]);
    }
    for (unsigned x = 0; x < width; x += 16) {
        const uint8x16_t vm = vld1q_u8(m + x);
        const uint8x16_t va = vld1q_u8(a + x);
        const uint8x16_t vb = vld1q_u8(b + x);
        const uint8x16_t vp = vld1q_u8(p + x);
        for (unsigned k = 0; k < cnt; ++k) {
            if (!phases[k]) {
                vst1q_u8(outs[k] + x, va);
            } else {
                vst1q_u8(outs[k] + x, V0_CUBIC_NEON(vm, va, vb, vp, w0[k], w1[k], w2[k], w3[k], 7));
            }
        }
    }
#else
    for (unsigned x = 0; x < width; ++x) {
        const int mv = m[x], av = a[x], bv = b[x], pv = p[x];
        for (unsigned k = 0; k < cnt; ++k) {
            if (!phases[k]) outs[k][x] = (uint8_t)av;
            else outs[k][x] = v0_cubic_px(mv, av, bv, pv, v0_vw[phases[k]], 7);
        }
    }
#endif
}

/* docs/PICTURE-PLAN.md: the picture level of the field being scaled (0..256, from the canvas
 * header). Sharpening a noisy field sharpens its noise, so it fades out with the level. */
static unsigned v0_pq_level;

/* Recover contrast on soft transitions before enlargement. Use samples two
 * columns away to match the horizontal CVBS blur. Flat areas, isolated
 * peaks and whole-row offsets get no boost. Keep within the local range.
 * floor: differences up to it are left alone; cap: the most a pixel moves. */
static inline void v0_detail_k(const uint8_t *in, uint8_t *out, unsigned floor_v, unsigned cap_v)
{
    unsigned x = 2;
    out[0] = in[0];
    out[1] = in[1];
#ifdef __aarch64__
    const uint8x16_t floor = vdupq_n_u8((uint8_t)floor_v), cap = vdupq_n_u8((uint8_t)cap_v);
    for (; x + 16 <= 638; x += 16) {
        uint8x16_t a = vld1q_u8(in+x-2), b = vld1q_u8(in+x+2), c = vld1q_u8(in+x);
        uint8x16_t avg = vrhaddq_u8(a,b);
        uint8x16_t d = vminq_u8(cap, vshrq_n_u8(vqsubq_u8(vabdq_u8(c,avg),floor),1));
        uint8x16_t up = vqsubq_u8(vmaxq_u8(a,b),c);
        uint8x16_t down = vqsubq_u8(c,vminq_u8(a,b));
        uint8x16_t plus = vaddq_u8(c,vminq_u8(d,up));
        uint8x16_t minus = vsubq_u8(c,vminq_u8(d,down));
        vst1q_u8(out+x,vbslq_u8(vcgtq_u8(c,avg),plus,minus));
    }
#endif
    for (; x < 638; ++x) {
        int a = in[x-2], b = in[x+2], c = in[x];
        int delta = c - (a+b+1)/2;
        int d = ((delta < 0 ? -delta : delta) - (int)floor_v)/2;
        if (d > (int)cap_v) d = (int)cap_v;
        int room = delta > 0 ? (a > b ? a : b) - c : c - (a < b ? a : b);
        if (d > room) d = room;
        out[x] = d <= 0 ? c : delta > 0 ? c+d : c-d;
    }
    out[638] = in[638];
    out[639] = in[639];
}

static inline void v0_detail(const uint8_t *in, uint8_t *out)
{
    v0_detail_k(in, out, 3, 12);
}

/* Field parity (docs/PICTURE-PLAN.md): where the field being scaled sits, in quarter field lines
 * (+ lower), from the decoder. Interlaced fields are drawn a quarter line down and up, so the
 * two land half a field line apart, as they were filmed. Chroma rows are left in place. */
static int v0_vshift;

/* Field-scoped 4-row horizontal cubic cache: preserves horizontally-filtered rows across
 * streaming stripe calls of the same field (keyed by plane, source generation, geometry,
 * picture settings, and caller-owned worker instance). */
struct v0_row_cache {
    uint8_t rows[4][1920] __attribute__((aligned(64)));
    unsigned tag[4];
    unsigned width, height, uv, pq_level;
    int vshift;
    uint32_t gen;
    const uint8_t *src_base;
    uint32_t hits, misses;
};

static inline void v0_row_cache_reset(struct v0_row_cache *rc)
{
    if (!rc) return;
    rc->tag[0] = rc->tag[1] = rc->tag[2] = rc->tag[3] = ~0u;
    rc->gen = 0u;
    rc->src_base = NULL;
}

static inline void v0_resample_cached(const struct v0_filter *f, const uint8_t *src,
                                      unsigned height, unsigned first, unsigned end,
                                      unsigned avail_end, unsigned top, unsigned bottom,
                                      unsigned uv, uint8_t *dst, unsigned stride,
                                      void *ctx, int (*active)(void *, unsigned, unsigned),
                                      void (*blend)(void *, unsigned, unsigned, uint8_t *),
                                      struct v0_row_cache *rc, uint32_t gen,
                                      const uint8_t *src_base)
{
    uint8_t local_cache[4][1920] __attribute__((aligned(64)));
    unsigned local_tag[4] = {~0u, ~0u, ~0u, ~0u};
    /* sharpening: full on a clean field, none from half the picture level up */
    const unsigned pq = v0_pq_level < 128u ? v0_pq_level : 128u;
    const unsigned d_floor = 3u + pq / 32u, d_cap = 12u * (128u - pq) / 128u;
    const int shift = uv ? 0 : v0_vshift < -3 ? -3 : v0_vshift > 3 ? 3 : v0_vshift;
    uint8_t (*cache)[1920] = local_cache;
    unsigned *tag = local_tag;
    if (rc) {
        if (rc->width != f->width || rc->height != height || rc->uv != uv ||
            rc->pq_level != pq || rc->vshift != shift || rc->gen != gen ||
            rc->src_base != src_base) {
            rc->tag[0] = rc->tag[1] = rc->tag[2] = rc->tag[3] = ~0u;
            rc->width = f->width;
            rc->height = height;
            rc->uv = uv;
            rc->pq_level = pq;
            rc->vshift = shift;
            rc->gen = gen;
            rc->src_base = src_base;
        }
        cache = rc->rows;
        tag = rc->tag;
    }
    unsigned max_row = avail_end > end ? avail_end : end;
    if (max_row > height) max_row = height;
    unsigned min_row = src_base ? 0u : first;
    unsigned panel = 1080 >> uv, pad = (1920 - f->width) / 2;
    for (unsigned y = top; y < bottom; ) {
        /* Centre aligned; use true lookahead within [min_row, max_row) when available. */
        int q = (int)(((2*y+1)*height*2 + panel/2) / panel) - 2 - shift;
        if (q < (int)min_row*4) q = (int)min_row*4;
        if (q > (int)(max_row-1)*4) q = (int)(max_row-1)*4;
        unsigned a = (unsigned)q / 4, rows[4];
        for (unsigned k = 0; k < 4; ++k) {
            int i = (int)a - 1 + (int)k;
            if (i < (int)min_row) i = (int)min_row;
            if (i < (int)first && !src_base && tag[(unsigned)i & 3u] != (unsigned)i) i = (int)first;
            if (i > (int)max_row - 1) i = (int)max_row - 1;
            rows[k] = (unsigned)i;
        }
        /* Group up to 4 consecutive non-blended output rows that share the exact same 4 source rows. */
        unsigned phases[4];
        uint8_t *outs[4];
        unsigned cnt = 1u;
        phases[0] = (unsigned)q & 3u;
        int need_blend = active && active(ctx, y, uv);
        if (!need_blend) {
            outs[0] = dst + y * stride + pad;
            while (cnt < 4u && y + cnt < bottom) {
                unsigned y2 = y + cnt;
                if (active && active(ctx, y2, uv)) break;
                int q2 = (int)(((2*y2+1)*height*2 + panel/2) / panel) - 2 - shift;
                if (q2 < (int)min_row*4) q2 = (int)min_row*4;
                if (q2 > (int)(max_row-1)*4) q2 = (int)(max_row-1)*4;
                unsigned a2 = (unsigned)q2 / 4;
                if (a2 != a) break;
                phases[cnt] = (unsigned)q2 & 3u;
                outs[cnt] = dst + y2 * stride + pad;
                cnt++;
            }
        }
        int any_nonzero = 0;
        for (unsigned k = 0; k < cnt; ++k) if (phases[k]) { any_nonzero = 1; break; }
        for (unsigned k = any_nonzero ? 0u : 1u; k < (any_nonzero ? 4u : 2u); ++k) {
            unsigned i = rows[k];
            if (tag[i&3] == i) {
                if (rc) rc->hits++;
                continue;
            }
            if (rc) rc->misses++;
            const uint8_t *line = src_base ? (src_base + i*640) : (src + (i-first)*640);
            uint8_t detail[640] __attribute__((aligned(64)));
            if (!uv && d_cap) {
                v0_detail_k(line, detail, d_floor, d_cap);
                line = detail;
            }
            v0_horizontal(f, line, cache[i&3], uv);
            tag[i&3] = i;
        }
        if (need_blend) {
            uint8_t scratch[1920] __attribute__((aligned(64)));
            uint8_t *target = dst + y*stride;
            if (pad) {
                memset(scratch, uv ? 128 : 16, pad);
                memset(scratch+1920-pad, uv ? 128 : 16, pad);
            }
            v0_vertical(cache[rows[0]&3], cache[rows[1]&3], cache[rows[2]&3], cache[rows[3]&3],
                        phases[0], scratch+pad, f->width);
            blend(ctx, y, uv, scratch);
            memcpy(target, scratch, 1920);
            y++;
        } else {
            if (pad) {
                for (unsigned k = 0; k < cnt; ++k) {
                    uint8_t *target = dst + (y + k) * stride;
                    memset(target, uv ? 128 : 16, pad);
                    memset(target + 1920 - pad, uv ? 128 : 16, pad);
                }
            }
            v0_vertical_multi(cache[rows[0]&3], cache[rows[1]&3], cache[rows[2]&3], cache[rows[3]&3],
                              phases, outs, cnt, f->width);
            y += cnt;
        }
    }
}

static inline void v0_resample(const struct v0_filter *f, const uint8_t *src,
                               unsigned height, unsigned first, unsigned end,
                               unsigned top, unsigned bottom, unsigned uv,
                               uint8_t *dst, unsigned stride,
                               void *ctx, int (*active)(void *, unsigned, unsigned),
                               void (*blend)(void *, unsigned, unsigned, uint8_t *))
{
    v0_resample_cached(f, src, height, first, end, end, top, bottom, uv, dst, stride,
                       ctx, active, blend, NULL, 0u, NULL);
}

/* Compact geometry LUT: horizontal bilinear coordinates do not change between rows.
 * Actual un-cropped panel widths are 1440/1920; also retain valid 2x geometry. */
struct v0_bilinear_taps {
    uint8_t a[16], b[16], frac[16], nearest[16];
    uint16_t offset;
};

struct v0_bilinear_map {
    unsigned width;
    int neon_valid;
    uint16_t y_q[1920];
    uint16_t uv_q[960];
    struct v0_bilinear_taps taps[2][1920 / 16];
};

static inline void v0_bilinear_map_init(struct v0_bilinear_map *map, unsigned width)
{
    if (!map || map->width == width || !width || width > 1920u || (width & 1u)) return;
    for (unsigned x = 0; x < width; ++x)
        map->y_q[x] = (uint16_t)((x * 640u * 4u + width / 2u) / width);
    unsigned cw = width / 2u;
    for (unsigned x = 0; x < cw; ++x)
        map->uv_q[x] = (uint16_t)((x * 320u * 4u + cw / 2u) / cw);
    map->width = width;
    map->neon_valid = 0;
    /* A group of 16 outputs must fit in one bounded 16-byte source load.
     * UV uses pairs, so U and V are gathered from the same pair phase. */
    if (width < 1280u || (width & 15u)) return;
    for (unsigned uv = 0; uv <= 1u; ++uv) {
        const unsigned step = 1u + uv, count = 640u / step;
        const uint16_t *q = uv ? map->uv_q : map->y_q;
        for (unsigned x = 0; x < width; x += 16u) {
            struct v0_bilinear_taps *tap = &map->taps[uv][x / 16u];
            unsigned first = (q[x / step] >> 2) * step;
            tap->offset = (uint16_t)(first < 624u ? first : 624u);
            for (unsigned i = 0; i < 16u; ++i) {
                unsigned v = q[(x + i) / step], sx = v >> 2;
                if (sx >= count) sx = count - 1u;
                unsigned sx1 = sx + 1u < count ? sx + 1u : sx;
                unsigned a = sx * step + i % step, b = sx1 * step + i % step;
                if (a < tap->offset || b < tap->offset || a - tap->offset >= 16u || b - tap->offset >= 16u)
                    return; /* unsupported geometry uses scalar reference */
                tap->a[i] = (uint8_t)(a - tap->offset);
                tap->b[i] = (uint8_t)(b - tap->offset);
                tap->frac[i] = (uint8_t)(v & 3u);
                tap->nearest[i] = tap->frac[i] >= 2u ? tap->b[i] : tap->a[i];
            }
        }
    }
    map->neon_valid = 1;
}

/* Two horizontal rows in Q2 (0..1020); never round before vertical
 * interpolation. A pair of adjacent source rows always maps to distinct
 * entries modulo 2. Can be reused across bands of the same field. */
struct v0_bilinear_rows {
    uint16_t row[2][1920] __attribute__((aligned(64)));
    unsigned tag[2];
    unsigned width, height, uv;
    uint32_t gen;
    const uint8_t *src_base;
};

static inline void v0_bilinear_rows_reset(struct v0_bilinear_rows *rc)
{
    if (!rc) return;
    rc->tag[0] = rc->tag[1] = ~0u;
    rc->gen = 0u;
    rc->src_base = NULL;
}

static inline void v0_bilinear_horizontal(const struct v0_bilinear_map *map,
                                          const uint8_t *in, unsigned uv, uint16_t *out)
{
#ifdef __aarch64__
    const uint8x16_t four = vdupq_n_u8(4u);
    for (unsigned x = 0; x < map->width; x += 16u) {
        const struct v0_bilinear_taps *t = &map->taps[uv][x / 16u];
        uint8x16_t src = vld1q_u8(in + t->offset);
        uint8x16_t a = vqtbl1q_u8(src, vld1q_u8(t->a));
        uint8x16_t b = vqtbl1q_u8(src, vld1q_u8(t->b));
        uint8x16_t frac = vld1q_u8(t->frac), inv = vsubq_u8(four, frac);
        vst1q_u16(out + x, vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(inv)),
                                   vget_low_u8(b), vget_low_u8(frac)));
        vst1q_u16(out + x + 8u, vmlal_high_u8(vmull_high_u8(a, inv), b, frac));
    }
#else
    /* Host uses exactly the same tap map, including the bounded gathers. */
    for (unsigned x = 0; x < map->width; x += 16u) {
        const struct v0_bilinear_taps *t = &map->taps[uv][x / 16u];
        const uint8_t *src = in + t->offset;
        for (unsigned k = 0; k < 16u; ++k)
            out[x+k] = (uint16_t)(src[t->a[k]] * (4u - t->frac[k]) + src[t->b[k]] * t->frac[k]);
    }
#endif
}

static inline void v0_bilinear_vertical(const uint16_t *a, const uint16_t *b,
                                        unsigned width, unsigned w1, uint8_t *out)
{
    const unsigned w0 = 4u - w1;
    unsigned x = 0;
    /* At integer coordinates or a clamped boundary the Q2 row is final.
     * Avoid a second source load and two multiplies per output pixel. */
    if (!w1 || a == b) {
#ifdef __aarch64__
        for (; x + 16u <= width; x += 16u) {
            uint8x8_t lo = vrshrn_n_u16(vld1q_u16(a + x), 2);
            vst1q_u8(out + x, vrshrn_high_n_u16(lo, vld1q_u16(a + x + 8u), 2));
        }
#endif
        for (; x < width; ++x) out[x] = (uint8_t)((a[x] + 2u) >> 2);
        return;
    }
#ifdef __aarch64__
    for (; x + 16u <= width; x += 16u) {
        uint16x8_t lo = vmlaq_n_u16(vmulq_n_u16(vld1q_u16(a+x), (uint16_t)w0),
                                  vld1q_u16(b+x), (uint16_t)w1);
        uint16x8_t hi = vmlaq_n_u16(vmulq_n_u16(vld1q_u16(a+x+8u), (uint16_t)w0),
                                  vld1q_u16(b+x+8u), (uint16_t)w1);
        vst1q_u8(out+x, vrshrn_high_n_u16(vrshrn_n_u16(lo, 4), hi, 4));
    }
#endif
    for (; x < width; ++x) out[x] = (uint8_t)((a[x] * w0 + b[x] * w1 + 8u) >> 4);
}

static inline const uint16_t *v0_bilinear_get_row(struct v0_bilinear_rows *rows,
                                                  const struct v0_bilinear_map *map,
                                                  const uint8_t *base, unsigned row, unsigned uv)
{
    const unsigned slot = row & 1u;
    if (rows->tag[slot] != row) {
        v0_bilinear_horizontal(map, base + (size_t)row * 640u, uv, rows->row[slot]);
        rows->tag[slot] = row;
    }
    return rows->row[slot];
}

/* Bilinear NV12 scaler. Clamp both ends to the available source rows.
 * Preserves source center alignment, vshift, padding, and live OSD/menu blending callbacks.
 * Optional field-scoped row cache reuses horizontal Q2 rows across adjacent bands. */
static inline void v0_resample_bilinear_with_cache(unsigned out_width, const uint8_t *src_base,
                                        unsigned height, unsigned avail_first, unsigned avail_end,
                                        unsigned top, unsigned bottom,
                                        unsigned uv, uint8_t *dst, unsigned stride,
                                        void *ctx, int (*active)(void *, unsigned, unsigned),
                                        void (*blend)(void *, unsigned, unsigned, uint8_t *),
                                        const struct v0_bilinear_map *map,
                                        struct v0_bilinear_rows *rc, uint32_t gen)
{
    if (!src_base || !height || top >= bottom) return;
    const uint16_t *xq = map && map->width == out_width ? (uv ? map->uv_q : map->y_q) : NULL;
    unsigned max_row = avail_end && avail_end < height ? avail_end : height;
    const int shift = uv ? 0 : (v0_vshift < -3 ? -3 : (v0_vshift > 3 ? 3 : v0_vshift));
    unsigned panel = 1080u >> uv, pad = (1920u - out_width) / 2u;
    struct v0_bilinear_rows local_rows;
    struct v0_bilinear_rows *rows = &local_rows;
    if (rc) {
        if (rc->width != out_width || rc->height != height || rc->uv != uv ||
            rc->gen != gen || rc->src_base != src_base) {
            rc->tag[0] = rc->tag[1] = ~0u;
            rc->width = out_width;
            rc->height = height;
            rc->uv = uv;
            rc->gen = gen;
            rc->src_base = src_base;
        }
        rows = rc;
    } else {
        local_rows.tag[0] = local_rows.tag[1] = ~0u;
    }

    for (unsigned y = top; y < bottom; y++) {
        int q = (int)(((2u * y + 1u) * height * 2u + panel / 2u) / panel) - 2 - shift;
        if (q < (int)avail_first * 4) q = (int)avail_first * 4;
        if (q > (int)(max_row - 1u) * 4) q = (int)(max_row - 1u) * 4;
        unsigned r0 = (unsigned)q / 4u;
        unsigned r1 = (r0 + 1u < max_row) ? (r0 + 1u) : r0;
        unsigned w1 = (unsigned)q & 3u, w0 = 4u - w1;
        const uint8_t *in0 = src_base + (size_t)r0 * 640u;
        const uint8_t *in1 = src_base + (size_t)r1 * 640u;
        int need_blend = active && active(ctx, y, uv);
        uint8_t scratch[1920];
        uint8_t *out = need_blend ? (scratch + pad) : (dst + (size_t)y * stride + pad);
        if (pad) {
            uint8_t *row_full = need_blend ? scratch : (dst + (size_t)y * stride);
            memset(row_full, uv ? 128 : 16, pad);
            memset(row_full + 1920u - pad, uv ? 128 : 16, pad);
        }
        if (map && map->width == out_width && map->neon_valid) {
            const uint16_t *a = v0_bilinear_get_row(rows, map, src_base, r0, uv);
            const uint16_t *b = w1 ? v0_bilinear_get_row(rows, map, src_base, r1, uv) : a;
            v0_bilinear_vertical(a, b, out_width, w1, out);
        } else if (uv) {
            unsigned cw = out_width / 2u;
            for (unsigned cx = 0; cx < cw; cx++) {
                uint32_t sx_q = xq ? xq[cx] : (cx * 320u * 4u + cw / 2u) / cw;
                unsigned sx = sx_q >> 2;
                if (sx >= 320u) sx = 319u;
                unsigned sx1 = (sx + 1u < 320u) ? (sx + 1u) : sx;
                unsigned xf = sx_q & 3u, xf0 = 4u - xf;
                for (unsigned p = 0; p < 2u; p++) {
                    unsigned a = (in0[2u * sx + p] * xf0 + in0[2u * sx1 + p] * xf) * w0;
                    unsigned b = (in1[2u * sx + p] * xf0 + in1[2u * sx1 + p] * xf) * w1;
                    out[2u * cx + p] = (uint8_t)((a + b + 8u) >> 4);
                }
            }
        } else {
            for (unsigned ox = 0; ox < out_width; ox++) {
                uint32_t sx_q = xq ? xq[ox] : (ox * 640u * 4u + out_width / 2u) / out_width;
                unsigned sx = sx_q >> 2;
                if (sx >= 640u) sx = 639u;
                unsigned sx1 = (sx + 1u < 640u) ? (sx + 1u) : sx;
                unsigned xf = sx_q & 3u, xf0 = 4u - xf;
                unsigned a = (in0[sx] * xf0 + in0[sx1] * xf) * w0;
                unsigned b = (in1[sx] * xf0 + in1[sx1] * xf) * w1;
                out[ox] = (uint8_t)((a + b + 8u) >> 4);
            }
        }
        if (need_blend) {
            blend(ctx, y, uv, scratch);
            memcpy(dst + (size_t)y * stride, scratch, 1920u);
        }
    }
}

static inline void v0_resample_bilinear_cached(unsigned out_width, const uint8_t *src_base,
                                        unsigned height, unsigned avail_first, unsigned avail_end,
                                        unsigned top, unsigned bottom,
                                        unsigned uv, uint8_t *dst, unsigned stride,
                                        void *ctx, int (*active)(void *, unsigned, unsigned),
                                        void (*blend)(void *, unsigned, unsigned, uint8_t *),
                                        const struct v0_bilinear_map *map)
{
    v0_resample_bilinear_with_cache(out_width, src_base, height, avail_first, avail_end,
                                    top, bottom, uv, dst, stride, ctx, active, blend, map, NULL, 0u);
}
/* Causal last-resort scaler: reads only the committed span. Reuse each
 * nearest-neighbor horizontal row; keep geometry, UV pairing and overlay intact. */
static inline void v0_resample_causal(unsigned width, const uint8_t *src,
                                      unsigned height, unsigned first, unsigned end,
                                      unsigned top, unsigned bottom, unsigned uv,
                                      uint8_t *dst, unsigned stride, void *ctx,
                                      int (*active)(void *, unsigned, unsigned),
                                      void (*blend)(void *, unsigned, unsigned, uint8_t *),
                                      const struct v0_bilinear_map *map)
{
    if (!src || !width || width > 1920u || (width & 1u) || first >= end ||
        end > height || top >= bottom) return;
    unsigned panel = 1080u >> uv, pad = (1920u - width) / 2u;
    int shift = uv ? 0 : (v0_vshift < -3 ? -3 : (v0_vshift > 3 ? 3 : v0_vshift));
    uint8_t cached[1920], overlay[1920];
    unsigned last = UINT32_MAX;
    for (unsigned y = top; y < bottom; ++y) {
        int q = (int)(((2u*y+1u)*height*2u + panel/2u)/panel) - 2 - shift;
        int r = q < 0 ? 0 : (q + 2)/4;
        if (r < (int)first) r = (int)first;
        if (r >= (int)end) r = (int)end - 1;
        if ((unsigned)r != last) {
            const uint8_t *in = src + (size_t)r * 640u;
            uint8_t *out = cached + pad;
            memset(cached, uv ? 128 : 16, pad);
            memset(cached + 1920u - pad, uv ? 128 : 16, pad);
#ifdef __aarch64__
            if (map && map->width == width && map->neon_valid) {
                for (unsigned x = 0; x < width; x += 16u) {
                    const struct v0_bilinear_taps *t = &map->taps[uv][x/16u];
                    vst1q_u8(out+x, vqtbl1q_u8(vld1q_u8(in+t->offset), vld1q_u8(t->nearest)));
                }
            } else
#endif
            {
                unsigned step = 1u + uv, count = 640u / step, cw = width / step;
                const uint16_t *xq = map && map->width == width ? (uv ? map->uv_q : map->y_q) : NULL;
                for (unsigned x = 0; x < cw; ++x) {
                    unsigned sxq = xq ? xq[x] : (x * count * 4u + cw/2u)/cw;
                    unsigned sx = (sxq + 2u) / 4u;
                    if (sx >= count) sx = count - 1u;
                    for (unsigned k = 0; k < step; ++k)
                        out[x*step+k] = in[sx*step+k];
                }
            }
            last = (unsigned)r;
        }
        const uint8_t *out = cached;
        if (active && active(ctx, y, uv)) {
            memcpy(overlay, cached, sizeof overlay);
            blend(ctx, y, uv, overlay);
            out = overlay;
        }
        memcpy(dst + (size_t)y * stride, out, 1920u);
    }
}

/* Reference path retained for standalone callers and host comparisons. */
static inline void v0_resample_bilinear(unsigned out_width, const uint8_t *src_base,
                                        unsigned height, unsigned avail_end, unsigned top, unsigned bottom,
                                        unsigned uv, uint8_t *dst, unsigned stride, void *ctx,
                                        int (*active)(void *, unsigned, unsigned),
                                        void (*blend)(void *, unsigned, unsigned, uint8_t *))
{
    v0_resample_bilinear_cached(out_width, src_base, height, 0u, avail_end, top, bottom, uv,
                                dst, stride, ctx, active, blend, NULL);
}
#endif
