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

/* Set once by the VIDEO0 viewer, before initializing any tap caches. */
static unsigned v0_src_width = 640u;
static int v0_smooth;   /* Smooth Scaling, luma: fixed for the session, before the maps are made */

/* Horizontal taps for packed video -> 1440 or 1920. Each group of 16 output bytes
 * comes from one source window: 16 bytes when every group of the plane fits it, which
 * holds at every width up to 1920 bilinear, else 32 (1280 and up -> 1440, cubic at 1600).
 * The kernels take the window as a constant, so the common case is one register. */
#ifdef __aarch64__
static inline __attribute__((always_inline)) uint8x16x2_t v0_load(const uint8_t *src, const unsigned window)
{
    uint8x16x2_t t = {{ vld1q_u8(src), vdupq_n_u8(0) }};
    if (window == 32u) t.val[1] = vld1q_u8(src + 16);
    return t;
}
static inline __attribute__((always_inline)) uint8x16_t v0_gather(uint8x16x2_t t, const uint8_t *indices,
                                                                  const unsigned window)
{
    return window == 32u ? vqtbl2q_u8(t, vld1q_u8(indices)) : vqtbl1q_u8(t.val[0], vld1q_u8(indices));
}
#endif
struct v0_taps {
    uint8_t tap[4][16], weight[4][16];
    unsigned offset;
};

struct v0_filter {
    unsigned width;
    unsigned window[2];             /* source bytes a group of the plane reads: 16 or 32 */
    struct v0_taps taps[2][1920 / 16];
};

static inline void v0_filter_init(struct v0_filter *f, unsigned width)
{
    if (f->width == width) return;
    f->width = width;
#ifdef __aarch64__
    if (width == 1920 && v0_src_width == 640) return;
#endif
    for (unsigned uv = 0; uv <= 1; ++uv) {
        int step = 1 + uv, count = (int)v0_src_width / step, dest = (int)width / step;
        int fits = 0;
        for (int window = 16; window <= 32 && !fits; window += 16) {
            const int limit = (int)v0_src_width - window;
            f->window[uv] = (unsigned)window;
            fits = 1;
            for (int x = 0; x < (int)width; x += 16) {
                struct v0_taps *t = &f->taps[uv][x / 16];
                for (int i = 0; i < 16; ++i) {
                    int pos = (2 * ((x + i) / step) + 1) * count - dest;
                    if (pos < 0) pos = 0;
                    int a = pos / (2 * dest);
                    if (!i) {
                        int first = (a > 0 ? a - 1 : 0) * step;
                        t->offset = (unsigned)(first < limit ? first : limit);
                    }
                    uint8_t w[4];
                    v0_cubic((double)(pos % (2 * dest)) / (2 * dest), w);
                    for (int k = 0; k < 4; ++k) {
                        int n = a - 1 + k;
                        if (n < 0) n = 0;
                        if (n > count - 1) n = count - 1;
                        n = n * step + i % step - (int)t->offset;
                        if (n >= window) fits = 0;
                        t->tap[k][i] = (uint8_t)n;
                        t->weight[k][i] = w[k];
                    }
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

static inline __attribute__((always_inline)) void v0_horizontal_w(const struct v0_filter *f, const uint8_t *in,
                                                                  uint8_t *out, unsigned uv, const unsigned window)
{
    (void)window;
    for (unsigned x = 0; x < f->width; x += 16) {
        const struct v0_taps *t = &f->taps[uv][x / 16];
        const uint8_t *src = in + t->offset;
#ifdef __aarch64__
        const uint8x16x2_t s = v0_load(src, window);
        uint8x16_t a = v0_gather(s, t->tap[0], window), b = v0_gather(s, t->tap[1], window);
        uint8x16_t c = v0_gather(s, t->tap[2], window), d = v0_gather(s, t->tap[3], window);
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

static inline void v0_horizontal(const struct v0_filter *f, const uint8_t *in,
                                 uint8_t *out, unsigned uv)
{
#ifdef __aarch64__
    if (f->width == 1920 && v0_src_width == 640) {
        v0_wide(in, out, uv);
        return;
    }
#endif
    if (f->window[uv] == 32u) v0_horizontal_w(f, in, out, uv, 32u);
    else v0_horizontal_w(f, in, out, uv, 16u);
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
    for (; x + 16 <= v0_src_width - 2u; x += 16) {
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
    for (; x < v0_src_width - 2u; ++x) {
        int a = in[x-2], b = in[x+2], c = in[x];
        int delta = c - (a+b+1)/2;
        int d = ((delta < 0 ? -delta : delta) - (int)floor_v)/2;
        if (d > (int)cap_v) d = (int)cap_v;
        int room = delta > 0 ? (a > b ? a : b) - c : c - (a < b ? a : b);
        if (d > room) d = room;
        out[x] = d <= 0 ? c : delta > 0 ? c+d : c-d;
    }
    out[v0_src_width - 2u] = in[v0_src_width - 2u];
    out[v0_src_width - 1u] = in[v0_src_width - 1u];
}

/* Field parity (docs/PICTURE-PLAN.md): where the field being scaled sits, in quarter field lines
 * (+ lower), from the decoder. Interlaced fields are drawn a quarter line down and up, so the
 * two land half a field line apart, as they were filmed. That is a quarter of a chroma row: one of
 * the two fields moves by it, the other stays (left in place, the colour hopped 2 panel rows). */
static int v0_vshift;
static inline int v0_field_shift(unsigned uv)
{
    const int shift = v0_vshift < -3 ? -3 : v0_vshift > 3 ? 3 : v0_vshift;
    return uv ? (shift + 5) / 2 - 2 : shift;         /* half of it, rounded up */
}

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
    rc->tag[0] = rc->tag[1] = ~0u;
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
    const int shift = v0_field_shift(uv);
    uint8_t (*cache)[1920] = local_cache;
    unsigned *tag = local_tag;
    if (rc) {
        if (rc->width != f->width || rc->height != height || rc->uv != uv ||
            rc->pq_level != pq || rc->vshift != shift || rc->gen != gen ||
            rc->src_base != src_base) {
            rc->tag[0] = rc->tag[1] = ~0u;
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
            const uint8_t *line = src_base ? (src_base + i*v0_src_width) : (src + (i-first)*v0_src_width);
            uint8_t detail[1600] __attribute__((aligned(64)));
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
    uint8_t a[16], b[16], frac[16], rest[16], nearest[16];      /* rest: 1 - frac */
    uint16_t offset;
};

/* Smooth Scaling's tables, see v0_fine_vertical. */
#define V0_SOFT_STEPS 5
#define V0_SLANT_MAX 16
struct v0_fine_taps { uint8_t w[4], add; };         /* /64; add: the outer two count positive */
struct v0_slant { int8_t a, b; uint8_t w[4]; };     /* where rows a and b are read; /128 */

struct v0_bilinear_map {
    unsigned width;
    int neon_valid;
    int smooth;
    struct v0_fine_taps fine[V0_SOFT_STEPS][32];    /* per 1/32 row */
    struct v0_slant slant[2*V0_SLANT_MAX + 1][32];  /* per direction and 1/32 row */
    unsigned window[2];             /* as v0_filter's */
    uint16_t y_q[1920];
    uint16_t uv_q[960];
    struct v0_bilinear_taps taps[2][1920 / 16];
};

/* The cubics of Mitchell and Netravali with 2C + B = 1: B = 0 is Catmull-Rom, the sharpest, and
 * B = 1 a B-spline, which averages the most noise away. */
static inline void v0_fine_map(struct v0_bilinear_map *map)
{
    for (unsigned soft = 0; soft < V0_SOFT_STEPS; ++soft)
        for (unsigned i = 0; i < 32u; ++i) {
            const double B = soft / (V0_SOFT_STEPS - 1.0), C = (1 - B) / 2, t = i / 32.0;
            struct v0_fine_taps *f = &map->fine[soft][i];
            double w[4];
            for (int k = 0; k < 4; ++k) {
                const double x = t + 1 - k < 0 ? k - 1 - t : t + 1 - k;
                w[k] = x < 1 ? ((12-9*B-6*C)*x*x*x + (-18+12*B+6*C)*x*x + 6-2*B) / 6
                     : x < 2 ? ((-B-6*C)*x*x*x + (6*B+30*C)*x*x + (-12*B-48*C)*x + 8*B+24*C) / 6 : 0;
            }
            f->add = w[0] + w[3] > 0;
            const double sign = f->add ? 64 : -64;      /* the smaller one of the other sign: 0 */
            f->w[0] = (uint8_t)(w[0]*sign > 0 ? w[0]*sign + .5 : 0);
            f->w[3] = (uint8_t)(w[3]*sign > 0 ? w[3]*sign + .5 : 0);
            f->w[2] = (uint8_t)(w[2]*64 + .5);
            f->w[1] = (uint8_t)(64 - f->w[2] - (f->add ? 1 : -1) * (f->w[0] + f->w[3]));
        }
    /* direction d: one row further down, the edge lies 4d pixels further right */
    for (int d = -V0_SLANT_MAX; d <= V0_SLANT_MAX; ++d)
        for (int i = 0; i < 32; ++i) {
            struct v0_slant *l = &map->slant[d + V0_SLANT_MAX][i];
            const int at = d*i + 8*64, f = at & 7;
            l->a = (int8_t)(at/8 - 64);
            l->b = (int8_t)(at/8 - 64 - 4*d);
            l->w[1] = (uint8_t)(((32-i)*f + 1) / 2);
            l->w[0] = (uint8_t)(4*(32-i) - l->w[1]);
            l->w[3] = (uint8_t)((i*f + 1) / 2);
            l->w[2] = (uint8_t)(4*i - l->w[3]);
        }
}

static inline void v0_bilinear_map_init(struct v0_bilinear_map *map, unsigned width)
{
    if (!map || (map->width == width && map->smooth == v0_smooth) || !width || width > 1920u || (width & 1u)) return;
    for (unsigned x = 0; x < width; ++x)
        map->y_q[x] = (uint16_t)((x * v0_src_width * 4u + width / 2u) / width);
    unsigned cw = width / 2u;
    for (unsigned x = 0; x < cw; ++x)
        map->uv_q[x] = (uint16_t)((x * (v0_src_width / 2u) * 4u + cw / 2u) / cw);
    map->width = width;
    map->neon_valid = 0;
    map->smooth = v0_smooth;
    if (v0_smooth) v0_fine_map(map);
    /* A group of 16 outputs must fit in one bounded source window.
     * UV uses pairs, so U and V are gathered from the same pair phase. */
    if (width < 1280u || (width & 15u)) return;
    for (unsigned uv = 0; uv <= 1u; ++uv) {
        const unsigned step = 1u + uv, count = v0_src_width / step;
        const uint16_t *q = uv ? map->uv_q : map->y_q;
        const unsigned bits = !uv && map->smooth ? 5u : 2u;
        int fits = 0;
        for (unsigned window = 16u; window <= 32u && !fits; window += 16u) {
            const unsigned limit = v0_src_width - window;
            map->window[uv] = window;
            fits = 1;
            for (unsigned x = 0; x < width && fits; x += 16u) {
                struct v0_bilinear_taps *tap = &map->taps[uv][x / 16u];
                unsigned first = bits == 5 ? ((x * count * 32u + width/2u) / width) >> 5
                                            : (q[x / step] >> 2) * step;
                tap->offset = (uint16_t)(first < limit ? first : limit);
                for (unsigned i = 0; i < 16u; ++i) {
                    unsigned orig = q[(x + i) / step];
                    unsigned v = bits == 5 ? ((x+i) * count * 32u + width/2u) / width : orig;
                    unsigned sx = v >> bits;
                    if (sx >= count) sx = count - 1u;
                    unsigned sx1 = sx + 1u < count ? sx + 1u : sx;
                    unsigned a = sx * step + i % step, b = sx1 * step + i % step;
                    tap->frac[i] = (uint8_t)(v & ((1u << bits) - 1u));
                    tap->rest[i] = (uint8_t)((1u << bits) - tap->frac[i]);
                    if (!tap->frac[i] && b - tap->offset >= window) b = a;   /* weight 0: no wider window for it */
                    if (a < tap->offset || b < tap->offset || a - tap->offset >= window || b - tap->offset >= window)
                        fits = 0;
                    tap->a[i] = (uint8_t)(a - tap->offset);
                    tap->b[i] = (uint8_t)(b - tap->offset);
                    /* Causal fallback keeps its original quarter-phase rounding. */
                    unsigned near_x = (orig + 2u) >> 2;
                    if (near_x >= count) near_x = count - 1u;
                    tap->nearest[i] = (uint8_t)(near_x * step + i % step - tap->offset);
                    if (tap->nearest[i] >= window) fits = 0;
                }
            }
        }
        if (!fits) return;              /* unsupported geometry uses scalar reference */
    }
    map->neon_valid = 1;
}

/* The active stripe worker owns this optional history. Keep only the
 * horizontal luma results, never a pointer into an old canvas slot.
 * Require both alternating fields to match their own previous parity
 * before taking the missing half-line from the preceding field.
 * still: 0xff for a group of 16 pixels that stood still, else 0.
 * v0_fine_vertical keeps source rows here instead, in groups of 8. */
struct v0_history_line {
    uint32_t field;
    uint8_t y[1920], still[1920/8];
    unsigned valid;
};

struct v0_history {
    unsigned width, height;
    struct v0_history_line line[2][288];
};

static inline void v0_history_put(struct v0_history_line *l, uint32_t gen,
                                  const uint16_t *src, unsigned width)
{
    if (l->valid && l->field == gen) return;
    int compare = l->valid && gen - l->field == 2u;
    unsigned x = 0;
#ifdef __aarch64__
#define V0_NARROW2(p) vrshrn_high_n_u16(vrshrn_n_u16(vld1q_u16(p), 2), vld1q_u16((p) + 8), 2)
    /* Four groups at a time: three pairwise maxima leave each group's largest step in one byte
     * pair, two more in one byte, so the four flags are one compare and one 32-bit store. */
    const uint8x8_t limit = vdup_n_u8(10);
    if (compare)
        for (; x + 64u <= width; x += 64u) {
            uint8x16_t y[4], s[4];
            for (unsigned i = 0; i < 4u; ++i) y[i] = V0_NARROW2(src + x + 16u*i);
            for (unsigned i = 0; i < 4u; ++i) s[i] = vabdq_u8(y[i], vld1q_u8(l->y + x + 16u*i));
            uint8x16_t m = vpmaxq_u8(vpmaxq_u8(s[0], s[1]), vpmaxq_u8(s[2], s[3]));
            uint8x8_t n = vpmax_u8(vget_low_u8(m), vget_high_u8(m));
            n = vcle_u8(vpmax_u8(n, n), limit);
            __builtin_memcpy(l->still + x/16u, &n, 4u);
            for (unsigned i = 0; i < 4u; ++i) vst1q_u8(l->y + x + 16u*i, y[i]);
        }
    for (; x < width; x += 16) {
        uint8x16_t y = V0_NARROW2(src + x);
        l->still[x/16] = compare && vmaxvq_u8(vabdq_u8(y, vld1q_u8(l->y+x))) <= 10 ? 0xffu : 0u;
        vst1q_u8(l->y+x, y);
    }
#undef V0_NARROW2
#else
    for (; x < width; x += 16) {
        int same = compare;
        for (unsigned i = x; i < x+16; ++i) {
            int y = (src[i]+2) >> 2;
            if (compare && (y - l->y[i] > 10 || l->y[i] - y > 10)) same = 0;
            l->y[i] = (uint8_t)y;
        }
        l->still[x/16] = same ? 0xffu : 0u;
    }
#endif
    l->field = gen;
    l->valid = 1;
}

/* What replaces the midpoint of two source rows where the picture stands still: the row of the
 * preceding field that lies between them. A group takes it when all three flags are set. */
struct v0_between {
    const uint8_t *y, *still[3];
};

/* Two horizontal rows in Q2 (0..1020); never round before vertical
 * interpolation. A pair of adjacent source rows always maps to distinct
 * entries modulo 2. Can be reused across bands of the same field. */
struct v0_bilinear_rows {
    struct v0_history *history;
    uint16_t row[2][1920] __attribute__((aligned(64)));
    unsigned tag[2];
    uint8_t narrow[4][1440];        /* v0_fine_source: source rows wider than the panel, narrowed */
    unsigned narrow_tag[4];
    unsigned width, height, uv;
    uint32_t gen;
    unsigned level;                 /* v0_pq_level when this field began */
    const uint8_t *src_base;
    /* one byte per panel row, or NULL: 1 when the side bars of that row already stand in dst, 2 when
     * they are in memory too (v0_flush_rows). Only for a caller that is dst's one writer and clears
     * them for a new dst or width. */
    uint8_t *bars;
};

static inline void v0_bilinear_rows_reset(struct v0_bilinear_rows *rc)
{
    if (!rc) return;
    rc->tag[0] = rc->tag[1] = ~0u;
    memset(rc->narrow_tag, 0xff, sizeof rc->narrow_tag);
    rc->gen = 0u;
    rc->src_base = NULL;
    rc->history = NULL;
    rc->bars = NULL;
}

/* The bars left and right of a row narrower than the panel; `bars`: see v0_bilinear_rows. */
static inline void v0_side_bars(uint8_t *row, unsigned pad, unsigned uv, uint8_t *bars, unsigned y)
{
    if (!pad || (bars && bars[y])) return;
    memset(row, uv ? 128 : 16, pad);
    memset(row + 1920u - pad, uv ? 128 : 16, pad);
    if (bars) bars[y] = 1u;
}

#ifdef __aarch64__
static inline __attribute__((always_inline)) void v0_bilinear_horizontal_w(const struct v0_bilinear_taps *t, unsigned width,
                                                                           const uint8_t *in, uint16_t *out,
                                                                           const unsigned window)
{
    const uint8x16_t four = vdupq_n_u8(4u);
#ifdef __clang__
#pragma clang loop unroll_count(4)
#endif
    for (unsigned x = 0; x < width; x += 16u, ++t) {
        const uint8x16x2_t s = v0_load(in + t->offset, window);
        uint8x16_t a = v0_gather(s, t->a, window), b = v0_gather(s, t->b, window);
        uint8x16_t frac = vld1q_u8(t->frac), inv = vsubq_u8(four, frac);
        vst1q_u16(out + x, vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(inv)),
                                   vget_low_u8(b), vget_low_u8(frac)));
        vst1q_u16(out + x + 8u, vmlal_high_u8(vmull_high_u8(a, inv), b, frac));
    }
}
#endif

static inline void v0_bilinear_horizontal(const struct v0_bilinear_map *map,
                                          const uint8_t *in, unsigned uv, uint16_t *out)
{
#ifdef __aarch64__
    if (map->window[uv] == 32u) v0_bilinear_horizontal_w(map->taps[uv], map->width, in, out, 32u);
    else v0_bilinear_horizontal_w(map->taps[uv], map->width, in, out, 16u);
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

/* The panel rows between one pair of source rows a, b (Q2, up to 1020), cnt of them, at quarter
 * phases w1[k]: out = (a*(4-w1) + b*w1 + 8) >> 4. With h = (a + b) >> 1 that is
 * exactly (a+2)>>2, (a+h+4)>>3, (h+2)>>2, (b+h+4)>>3 for phases 0..3 (nested floors), so the
 * rows share the loads and h, and no row multiplies. VIDEO0 is uncached: each row is written in
 * whole 64-byte lines before the next row's store, so the writes still merge. */
#define V0_BILINEAR_GROUP 6u
#ifdef __aarch64__
/* The four flags of the 64 pixels from x on (a multiple of 16), one per byte. */
static inline uint32_t v0_still4(const struct v0_between *t, unsigned x)
{
    uint32_t a, b, c;
    __builtin_memcpy(&a, t->still[0] + x/16u, 4u);
    __builtin_memcpy(&b, t->still[1] + x/16u, 4u);
    __builtin_memcpy(&c, t->still[2] + x/16u, 4u);
    return a & b & c;
}
/* h[0], h[1]: the midpoints (Q2) of the 16 pixels from x on */
static inline __attribute__((always_inline)) void v0_between16(const struct v0_between *t, unsigned x, uint16x8_t h[2])
{
    if (!(t->still[0][x/16u] & t->still[1][x/16u] & t->still[2][x/16u])) return;
    const uint8x16_t y = vld1q_u8(t->y + x);
    h[0] = vshll_n_u8(vget_low_u8(y), 2);
    h[1] = vshll_high_n_u8(y, 2);
}
#define V0_BILINEAR_BLOCK(n) do {                                                               \
        uint16x8_t p[2*(n)], q[2*(n)], h[2*(n)];                                                \
        for (unsigned i = 0; i < 2u*(n); ++i) {                                                 \
            p[i] = vld1q_u16(a + x + 8u*i);                                                     \
            q[i] = vld1q_u16(b + x + 8u*i);                                                     \
            h[i] = vhaddq_u16(p[i], q[i]);                                                      \
        }                                                                                       \
        if (mid) for (unsigned i = 0; i < (n); ++i) v0_between16(mid, x + 16u*i, h + 2u*i);     \
        for (unsigned k = 0; k < cnt; ++k) {                                                    \
            uint8_t *o = outs[k] + x;                                                           \
            switch (w1[k]) {                                                                    \
            case 0:  for (unsigned i = 0; i < (n); ++i) vst1q_u8(o + 16u*i, vrshrn_high_n_u16(  \
                         vrshrn_n_u16(p[2*i], 2), p[2*i+1], 2)); break;                         \
            case 1:  for (unsigned i = 0; i < (n); ++i) vst1q_u8(o + 16u*i, vrshrn_high_n_u16(  \
                         vrshrn_n_u16(vaddq_u16(p[2*i], h[2*i]), 3), vaddq_u16(p[2*i+1], h[2*i+1]), 3)); break; \
            case 2:  for (unsigned i = 0; i < (n); ++i) vst1q_u8(o + 16u*i, vrshrn_high_n_u16(  \
                         vrshrn_n_u16(h[2*i], 2), h[2*i+1], 2)); break;                         \
            default: for (unsigned i = 0; i < (n); ++i) vst1q_u8(o + 16u*i, vrshrn_high_n_u16(  \
                         vrshrn_n_u16(vaddq_u16(q[2*i], h[2*i]), 3), vaddq_u16(q[2*i+1], h[2*i+1]), 3)); break; \
            }                                                                                   \
        }                                                                                       \
        x += 16u*(n);                                                                           \
    } while (0)
#endif

#ifdef __aarch64__
/* An uncropped NTSC row pair usually spans phases 0,1,2,3, with one
 * phase optionally repeated. Emit the four distinct rows in full cache
 * lines. A fifth row reuses the result without reading back VIDEO0. */
static inline __attribute__((always_inline)) unsigned v0_four_phases(const uint16_t *a, const uint16_t *b,
                                       unsigned width, const unsigned *phase, uint8_t *const *out,
                                       unsigned cnt, unsigned x, const struct v0_between *mid)
{
    if (cnt < 4 || cnt > 5 || phase[0] != 0 || phase[cnt - 1] != 3) return x;
    unsigned extra = 4; /* 0..3 name the repeated phase, 4 means none */
    for (unsigned k = 1; k < cnt; ++k) {
        if (phase[k] == phase[k - 1] && extra == 4) extra = k - 1;
        else if (phase[k] != phase[k - 1] + 1u) return x;
    }
    uint8_t *y0 = out[0], *y1 = out[1 + (extra == 0)];
    uint8_t *y2 = out[2 + (extra < 2)], *y3 = out[3 + (extra < 3)];
    uint8_t *copy = extra < 4 ? out[extra + 1] : NULL;
    for (; x + 64u <= width; x += 64u) {
        uint8x16_t r0[4], r1[4], r2[4], r3[4];
        const uint32_t still = mid ? v0_still4(mid, x) : 0u;
        for (unsigned i = 0; i < 4; ++i) {
            unsigned j = x + 16u * i;
            uint16x8_t p = vld1q_u16(a + j), q = vld1q_u16(b + j);
            uint16x8_t u = vld1q_u16(a + j + 8), v = vld1q_u16(b + j + 8);
            uint16x8_t h, k;
            if (still >> (8u * i) & 1u) {
                const uint8x16_t y = vld1q_u8(mid->y + j);
                h = vshll_n_u8(vget_low_u8(y), 2);
                k = vshll_high_n_u8(y, 2);
            } else {
                h = vhaddq_u16(p, q);
                k = vhaddq_u16(u, v);
            }
            r0[i] = vrshrn_high_n_u16(vrshrn_n_u16(p, 2), u, 2);
            r1[i] = vrshrn_high_n_u16(vrshrn_n_u16(vaddq_u16(p, h), 3), vaddq_u16(u, k), 3);
            r2[i] = vrshrn_high_n_u16(vrshrn_n_u16(h, 2), k, 2);
            r3[i] = vrshrn_high_n_u16(vrshrn_n_u16(vaddq_u16(q, h), 3), vaddq_u16(v, k), 3);
        }
#define V0_STORE4(dst, r) do { for (unsigned i = 0; i < 4; ++i) vst1q_u8((dst) + x + 16u * i, (r)[i]); } while (0)
        V0_STORE4(y0, r0);
        V0_STORE4(y1, r1);
        V0_STORE4(y2, r2);
        V0_STORE4(y3, r3);
        switch (extra) {
        case 0: V0_STORE4(copy, r0); break;
        case 1: V0_STORE4(copy, r1); break;
        case 2: V0_STORE4(copy, r2); break;
        case 3: V0_STORE4(copy, r3); break;
        }
#undef V0_STORE4
    }
    return x;
}
#endif

static inline __attribute__((always_inline)) void v0_bilinear_vertical_mid(const uint16_t *a, const uint16_t *b,
                                        unsigned width, const unsigned *w1, uint8_t *const *outs, unsigned cnt,
                                        const struct v0_between *mid)
{
    unsigned x = 0;
#ifdef __aarch64__
    /* up to a 64-byte line of the output first (the rows' stride is a multiple of 64) */
    while (x + 16u <= width && (((uintptr_t)outs[0] + x) & 63u)) V0_BILINEAR_BLOCK(1);
    x = v0_four_phases(a, b, width, w1, outs, cnt, x, mid);
    while (x + 64u <= width) V0_BILINEAR_BLOCK(4);
    while (x + 16u <= width) V0_BILINEAR_BLOCK(1);
#endif
    for (unsigned k = 0; k < cnt; ++k)
        for (unsigned i = x; i < width; ++i) {
            const unsigned g = i / 16u;
            const unsigned h = mid && (mid->still[0][g] & mid->still[1][g] & mid->still[2][g])
                ? mid->y[i] * 4u : (unsigned)(a[i] + b[i]) >> 1;
            const unsigned v = w1[k] == 0u ? a[i] * 2u : w1[k] == 1u ? a[i] + h : w1[k] == 2u ? h * 2u : b[i] + h;
            outs[k][i] = (uint8_t)((v + 4u) >> 3);
        }
}

static inline void v0_bilinear_vertical(const uint16_t *a, const uint16_t *b, unsigned width,
                                        const unsigned *w1, uint8_t *const *outs, unsigned cnt)
{
    v0_bilinear_vertical_mid(a, b, width, w1, outs, cnt, NULL);
}

/* The bilinear rows with, where the picture stands still, the preceding field's row as their
 * midpoint. Moving groups keep the current field's spatial midpoint, so they equal
 * v0_bilinear_vertical. The two surrounding rows must already be ready. */
static inline void v0_adaptive_vertical(struct v0_history *hist, uint32_t gen,
                                        int shift, unsigned r, const uint16_t *a, const uint16_t *b,
                                        unsigned width, const unsigned *phase, uint8_t *const *out,
                                        unsigned count)
{
    unsigned parity = shift > 0;
    struct v0_history_line *cur = hist->line[parity] + r;
    const struct v0_history_line *prev = hist->line[1u-parity] + r + parity;
    v0_history_put(cur, gen, a, width);
    v0_history_put(cur+1, gen, b, width);
    if (!prev->valid || gen - prev->field != 1u) {
        v0_bilinear_vertical(a, b, width, phase, out, count);
        return;
    }
    const struct v0_between mid = { prev->y, { cur->still, cur[1].still, prev->still } };
    v0_bilinear_vertical_mid(a, b, width, phase, out, count, &mid);
}

static inline const uint16_t *v0_bilinear_get_row(struct v0_bilinear_rows *rows,
                                                  const struct v0_bilinear_map *map,
                                                  const uint8_t *base, unsigned row, unsigned uv)
{
    const unsigned slot = row & 1u;
    if (rows->tag[slot] != row) {
        v0_bilinear_horizontal(map, base + (size_t)row * v0_src_width, uv, rows->row[slot]);
        rows->tag[slot] = row;
    }
    return rows->row[slot];
}

/* Smooth Scaling: luma rows between two source rows, at 1/32 row.
 *
 * All the work happens at source width (or the panel's, if that is less), once per pair of source
 * rows where it can; each panel row is then stretched to the panel in one pass. A pixel takes one
 * of three ways:
 *  - still (v0_history): cubic through the opposite field's rows too, a half-line grid;
 *  - on a slanted edge: along that edge from the row above to the row below (v0_fine_edges);
 *  - else: cubic through the field's own four rows.
 * The noisier the signal (v0_pq_level), the softer the cubic. In noise every second panel row is
 * the mean of its neighbours, and in heavy noise an edge must be clearer to be followed. */
#ifdef __aarch64__
#define V0_KEEP(v) __asm__("" : "+w"(v))    /* a constant stays in its register, not remade in the loop */
#endif

static inline unsigned v0_step(unsigned a, unsigned b) { return a < b ? b - a : a - b; }

/* n: a multiple of 8. Weights that sharpen (outer ones subtracted) keep the result between a and
 * b, so that there are no halos. */
static inline void v0_fine_cubic(uint8_t *o, const uint8_t *z, const uint8_t *a, const uint8_t *b,
                                 const uint8_t *c, unsigned n, const struct v0_fine_taps *f)
{
    unsigned x = 0;
#ifdef __aarch64__
    uint8x16_t w0 = vld1q_dup_u8(f->w), w1 = vld1q_dup_u8(f->w+1), w2 = vld1q_dup_u8(f->w+2), w3 = vld1q_dup_u8(f->w+3);
    V0_KEEP(w0); V0_KEEP(w1); V0_KEEP(w2); V0_KEEP(w3);
/* N vectors at once: each product is four cycles away from its use on the Cortex-A53 */
#define V0_CUBIC_BLOCK(N, outer, outer_high, finish) for (; x + 16u*(N) <= n; x += 16u*(N)) {   \
        uint8x16_t p[N], q[N], l[N], r[N];                                                      \
        uint16x8_t lo[N], hi[N];                                                                \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            p[i] = vld1q_u8(a+x+16u*i); q[i] = vld1q_u8(b+x+16u*i);                             \
            l[i] = vld1q_u8(z+x+16u*i); r[i] = vld1q_u8(c+x+16u*i);                             \
        }                                                                                       \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            lo[i] = vmull_u8(vget_low_u8(p[i]), vget_low_u8(w1));                               \
            hi[i] = vmull_high_u8(p[i], w1);                                                    \
        }                                                                                       \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            lo[i] = vmlal_u8(lo[i], vget_low_u8(q[i]), vget_low_u8(w2));                        \
            hi[i] = vmlal_high_u8(hi[i], q[i], w2);                                             \
        }                                                                                       \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            lo[i] = outer(lo[i], vget_low_u8(l[i]), vget_low_u8(w0));                           \
            hi[i] = outer_high(hi[i], l[i], w0);                                                \
        }                                                                                       \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            lo[i] = outer(lo[i], vget_low_u8(r[i]), vget_low_u8(w3));                           \
            hi[i] = outer_high(hi[i], r[i], w3);                                                \
        }                                                                                       \
        for (unsigned i = 0; i < (N); ++i) vst1q_u8(o+x+16u*i, finish(lo[i], hi[i], p[i], q[i])); }
#define V0_SOFT(lo, hi, p, q) vrshrn_high_n_u16(vrshrn_n_u16(lo, 6), hi, 6)
#define V0_SHARP(lo, hi, p, q) vmaxq_u8(vminq_u8(p, q), vminq_u8(vmaxq_u8(p, q),               \
        vqrshrun_high_n_s16(vqrshrun_n_s16(vreinterpretq_s16_u16(lo), 6), vreinterpretq_s16_u16(hi), 6)))
    if (f->add) {
        V0_CUBIC_BLOCK(4u, vmlal_u8, vmlal_high_u8, V0_SOFT)
        V0_CUBIC_BLOCK(1u, vmlal_u8, vmlal_high_u8, V0_SOFT)
    } else {
        V0_CUBIC_BLOCK(4u, vmlsl_u8, vmlsl_high_u8, V0_SHARP)
        V0_CUBIC_BLOCK(1u, vmlsl_u8, vmlsl_high_u8, V0_SHARP)
    }
#undef V0_SHARP
#undef V0_SOFT
#undef V0_CUBIC_BLOCK
    if (x < n) {
        const uint8x8_t p = vld1_u8(a+x), q = vld1_u8(b+x), l = vld1_u8(z+x), h = vld1_u8(c+x);
        uint16x8_t y = vmlal_u8(vmull_u8(p, vget_low_u8(w1)), q, vget_low_u8(w2));
        const uint16x8_t outer = vmlal_u8(vmull_u8(l, vget_low_u8(w0)), h, vget_low_u8(w3));
        if (f->add) vst1_u8(o+x, vrshrn_n_u16(vaddq_u16(y, outer), 6));
        else vst1_u8(o+x, vmax_u8(vmin_u8(p, q), vmin_u8(vmax_u8(p, q),
                              vqrshrun_n_s16(vreinterpretq_s16_u16(vsubq_u16(y, outer)), 6))));
    }
#else
    for (; x < n; ++x) {
        const int lo = a[x] < b[x] ? a[x] : b[x], hi = a[x] < b[x] ? b[x] : a[x];
        const int outer = z[x]*f->w[0] + c[x]*f->w[3];
        const int y = (a[x]*f->w[1] + b[x]*f->w[2] + (f->add ? outer : -outer) + 32) >> 6;
        o[x] = (uint8_t)(f->add ? y : y < lo ? lo : y > hi ? hi : y);
    }
#endif
}

/* A source row with its outer pixels repeated, and that at half and quarter resolution. */
#define V0_PAD 64
struct v0_wide {
    uint8_t full[V0_PAD + 1600 + V0_PAD + 16], half[V0_PAD + 800 + V0_PAD], quarter[V0_PAD + 400 + V0_PAD];
};
_Static_assert(sizeof(struct v0_wide) <= sizeof ((struct v0_bilinear_rows *)0)->row[0], "a wide row fits a cached row");

static inline void v0_halve(uint8_t *out, const uint8_t *in, unsigned n)
{
    unsigned x = 0;
#ifdef __aarch64__
    for (; x + 32u <= n; x += 32u) {
        const uint16x8_t a = vpaddlq_u8(vld1q_u8(in+2u*x)), b = vpaddlq_u8(vld1q_u8(in+2u*x+16u));
        const uint16x8_t c = vpaddlq_u8(vld1q_u8(in+2u*x+32u)), d = vpaddlq_u8(vld1q_u8(in+2u*x+48u));
        vst1q_u8(out+x, vrshrn_high_n_u16(vrshrn_n_u16(a, 1), b, 1));
        vst1q_u8(out+x+16u, vrshrn_high_n_u16(vrshrn_n_u16(c, 1), d, 1));
    }
#endif
    for (; x < n; ++x) out[x] = (uint8_t)((in[2u*x] + in[2u*x+1u] + 1u) >> 1);
}

static inline const struct v0_wide *v0_fine_wide(struct v0_bilinear_rows *rows, const uint8_t *src, unsigned n, unsigned r)
{
    struct v0_wide *w = (struct v0_wide *)(void *)rows->row[r & 1u];
    if (rows->tag[r & 1u] == r) return w;
    rows->tag[r & 1u] = r;
    memcpy(w->full + V0_PAD, src, n);
    v0_halve(w->half + V0_PAD, src, n/2u);
    v0_halve(w->quarter + V0_PAD, w->half + V0_PAD, n/4u);
    memset(w->full, src[0], V0_PAD);
    memset(w->full + V0_PAD + n, src[n-1u], V0_PAD + 16);
    memset(w->half, w->half[V0_PAD], V0_PAD);
    memset(w->half + V0_PAD + n/2u, w->half[V0_PAD + n/2u - 1u], V0_PAD);
    memset(w->quarter, w->quarter[V0_PAD], V0_PAD);
    memset(w->quarter + V0_PAD + n/4u, w->quarter[V0_PAD + n/4u - 1u], V0_PAD);
    return w;
}

/* Which way the picture shifts from row a to row b, per block of four pixels: of eight directions
 * (dir[]: half the shift) the one where the block and `around` more on each side match best.
 * level 0..4: how much better than straight down. 0 where even that differs by less than `least`
 * per pixel. The window must be about as wide as the shift: with a narrower one, a thin line's
 * surroundings match each other across the line. Fills whole groups of eight blocks. */
static inline __attribute__((always_inline)) void v0_fine_search(const uint8_t *a, const uint8_t *b,
                          unsigned blocks, const int8_t dir[8], const int around, unsigned least,
                          uint8_t *level, int8_t *slant)
{
    const unsigned floor = least * 4u * (2u*(unsigned)around + 1u);
#ifdef __aarch64__
    a -= 4*around;
    b -= 4*around;
    for (unsigned j = 0; j < blocks; j += 8u, a += 32, b += 32) {
        uint16x8_t best = vdupq_n_u16(0), straight = best;
        uint8x8_t way = vdup_n_u8(0);
        for (int k = -1; k < 8; ++k) {
            const int d = k < 0 ? 0 : dir[k];
            const uint16x8_t p = vpaddlq_u8(vabdq_u8(vld1q_u8(a+d), vld1q_u8(b-d)));
            const uint16x8_t q = vpaddlq_u8(vabdq_u8(vld1q_u8(a+16+d), vld1q_u8(b+16-d)));
            const uint16x8_t r = vpaddlq_u8(vabdq_u8(vld1q_u8(a+32+d), vld1q_u8(b+32-d)));
            const uint16x8_t s = vpaddq_u16(p, q), t = vpaddq_u16(r, r);
            uint16x8_t sum = vaddq_u16(vaddq_u16(s, vextq_u16(s, t, 1)), vextq_u16(s, t, 2));
            if (around == 2) sum = vaddq_u16(sum, vaddq_u16(vextq_u16(s, t, 3), vextq_u16(s, t, 4)));
            if (k < 0) {
                straight = sum;
                if (vmaxvq_u16(sum) < floor) break;
                best = vdupq_n_u16(0xffffu);
                continue;
            }
            way = vbsl_u8(vmovn_u16(vcltq_u16(sum, best)), vdup_n_u8((uint8_t)d), way);
            best = vminq_u16(best, sum);
        }
        uint16x8_t n = vdupq_n_u16(0);
        if (vmaxvq_u16(straight) >= floor) {
            uint16x8_t z = straight, m = best;
            if (around == 2) {      /* the wide one must win clearly from the narrow one */
                m = vshrq_n_u16(vsraq_n_u16(m, vmulq_n_u16(m, 3), 4), 1);
                z = vshrq_n_u16(z, 1);
            }
            m = vshlq_n_u16(m, 4);
            n = vsubq_u16(n, vcltq_u16(m, vmulq_n_u16(z, 12)));
            n = vsubq_u16(n, vcltq_u16(m, vmulq_n_u16(z, 10)));
            n = vsubq_u16(n, vcltq_u16(m, vmulq_n_u16(z, 9)));
            n = vsubq_u16(n, vcltq_u16(m, vmulq_n_u16(z, 7)));
            n = vandq_u16(n, vcgeq_u16(straight, vdupq_n_u16((uint16_t)floor)));
        }
        vst1_u8(level+j, vmovn_u16(n));
        vst1_u8((uint8_t *)slant+j, way);
    }
#else
    for (unsigned j = 0; j < blocks; ++j) {
        unsigned straight = 0, best = 0xffffu;
        level[j] = 0;
        slant[j] = 0;
        for (int k = -1; k < 8; ++k) {
            const int d = k < 0 ? 0 : dir[k];
            unsigned sum = 0;
            for (int x = 4*((int)j - around); x < 4*((int)j + around + 1); ++x) sum += v0_step(a[x+d], b[x-d]);
            if (k < 0) straight = sum;
            else if (sum < best) { best = sum; slant[j] = dir[k]; }
        }
        if (straight < floor) continue;
        if (around == 2) {
            best = (best + (3u*best >> 4)) >> 1;
            straight >>= 1;
        }
        level[j] = (uint8_t)((16u*best < 12u*straight) + (16u*best < 10u*straight) +
                             (16u*best < 9u*straight) + (16u*best < 7u*straight));
    }
#endif
}

/* The slanted edges between rows a and b, eight pixels at a time, from the middle of one block to
 * the middle of the next: how much of a block's direction to take (/64), and the range the result
 * may have. Where both blocks have a direction of their own, two in a row for the same pixels. */
struct v0_fine_edge {
    uint8_t follow[8], lo[8], hi[8];
    int16_t x;
    int8_t slant;
};
struct v0_fine_edges {
    unsigned ones, twos;
    struct v0_fine_edge one[1600/8 + 4], two[2*(1600/8 + 2)];
};

static inline void v0_fine_find_edges(struct v0_fine_edges *e, const struct v0_wide *a, const struct v0_wide *b,
                                      const uint8_t *still, unsigned width, unsigned noise)
{
    static const int8_t near[8] = {-1, 1, -2, 2, -3, 3, -4, 4}, far[8] = {-3, 3, -4, 4, -6, 6, -8, 8};
    const unsigned blocks = width/8u;
    uint8_t level[1 + 1600/8 + 16], level2[1600/16 + 8];
    int8_t slant[1 + 1600/8 + 8], slant2[1600/16 + 8];
    e->ones = e->twos = 0;
    /* in heavy noise only what clearly stands out: it is not worth the time there */
    const unsigned least = 8u + (noise > 192u ? (noise - 192u)/2u : 0u);
    v0_fine_search(a->half + V0_PAD, b->half + V0_PAD, blocks, near, 1, least, level+1, slant+1);
    v0_fine_search(a->quarter + V0_PAD, b->quarter + V0_PAD, blocks/2u, far, 2, least, level2, slant2);
    /* The far one if it is better, or as good where the near one stopped at its limit: a part of a
     * large shift also matches there. */
    /* how far a pixel may leave the range of the two it lies between: on a clean picture hardly,
     * a wrong direction would draw streaks there; in noise that costs averaging */
    const unsigned leave = 2u + noise/12u;
    unsigned any = 0;
    for (unsigned j = 0; j < blocks; j += 8u) {     /* still has a byte more on each side */
#ifdef __aarch64__
        uint8x8_t l = vld1_u8(level+1+j), m = vld1_u8(level2+j/2u);
        int8x8_t d = vld1_s8(slant+1+j), n = vshl_n_s8(vld1_s8(slant2+j/2u), 1);
        m = vzip1_u8(m, m);
        const uint8x8_t at_limit = vceq_u8(vreinterpret_u8_s8(vabs_s8(d)), vdup_n_u8(4));
        const uint8x8_t far_wins = vcgt_u8(vsub_u8(m, at_limit), l);
        d = vbsl_s8(far_wins, vzip1_s8(n, n), d);
        l = vbic_u8(vmax_u8(l, m), vand_u8(vld1_u8(still+j), vand_u8(vld1_u8(still+j-1), vld1_u8(still+j+1u))));
        vst1_u8(level+1+j, l);
        vst1_s8(slant+1+j, d);
        any |= vget_lane_u64(vreinterpret_u64_u8(l), 0) != 0;
#else
        for (unsigned i = j; i < j+8u && i < blocks; ++i) {
            if (level2[i/2u] + (slant[i+1u] == 4 || slant[i+1u] == -4) > level[i+1u]) {
                level[i+1u] = level2[i/2u];
                slant[i+1u] = (int8_t)(2*slant2[i/2u]);
            }
            if (still[i] & still[(int)i-1] & still[i+1u]) level[i+1u] = 0;
            any |= level[i+1u];
        }
#endif
    }
    if (!any) return;
    level[0] = level[1];
    slant[0] = slant[1];
    level[blocks+1u] = level[blocks];
    slant[blocks+1u] = slant[blocks];
    memset(level + blocks + 2u, 0, 8);
    for (unsigned j = 0; j <= blocks; ++j) {
        uint64_t eight;
        memcpy(&eight, level + j, 8);
        if (!eight) { j += 6u; continue; }
        const unsigned skip = (unsigned)__builtin_ctzll(eight)/8u;
        if (skip > 1u) { j += skip - 2u; continue; }
        const unsigned l = level[j], r = level[j+1u];
        const int x = 8*(int)j - 4, two = l && r && slant[j] != slant[j+1u];
        const uint8_t *p = a->full + V0_PAD + x, *q = b->full + V0_PAD + x;
        struct v0_fine_edge *at = two ? e->two + e->twos : e->one + e->ones;
        at->x = (int16_t)x;
        at->slant = l ? slant[j] : slant[j+1u];
#ifdef __aarch64__
        static const uint8_t ramp[8] = {1, 3, 5, 7, 9, 11, 13, 15};
        const uint8x8_t up = vld1_u8(ramp), s = vld1_u8(p), t = vld1_u8(q), room = vdup_n_u8((uint8_t)leave);
        const uint8x8_t left = vmul_u8(vsub_u8(vdup_n_u8(16), up), vdup_n_u8((uint8_t)l)), right = vmul_u8(up, vdup_n_u8((uint8_t)r));
        vst1_u8(at->follow, two ? left : vadd_u8(left, right));
        vst1_u8(at->lo, vqsub_u8(vmin_u8(s, t), room));
        vst1_u8(at->hi, vqadd_u8(vmax_u8(s, t), room));
        if (two) {
            at[1] = at[0];
            vst1_u8(at[1].follow, right);
        }
#else
        for (unsigned i = 0; i < 8u; ++i) {
            const int lo = (p[i] < q[i] ? p[i] : q[i]) - (int)leave, hi = (p[i] < q[i] ? q[i] : p[i]) + (int)leave;
            at->lo[i] = (uint8_t)(lo < 0 ? 0 : lo);
            at->hi[i] = (uint8_t)(hi > 255 ? 255 : hi);
        }
        if (two) at[1] = at[0];
        for (unsigned i = 0; i < 8u; ++i) {
            const unsigned left = (15u-2u*i)*l, right = (2u*i+1u)*r;
            at->follow[i] = (uint8_t)(two ? left : left + right);
            if (two) at[1].follow[i] = (uint8_t)right;
        }
#endif
        if (two) {
            at[1].slant = slant[j+1u];
            e->twos += 2u;
        } else ++e->ones;
    }
#ifdef __aarch64__
    /* v0_fine_put_edges takes four at once: fill up with some that change nothing, behind the row */
    static const struct v0_fine_edge none = {{0}, {0}, {0}, 1600, 0};
    while (e->ones & 3u) e->one[e->ones++] = none;
    while (e->twos & 3u) e->two[e->twos++] = none;
#endif
}

/* All of them into one row at phase t. */
static inline void v0_fine_put_edges(const struct v0_bilinear_map *map, const struct v0_fine_edges *e,
                                     const struct v0_wide *a, const struct v0_wide *b, uint8_t *row, unsigned t)
{
#ifdef __aarch64__
/* N at once as in v0_fine_cubic: y[] becomes the pixels along the edge, times follow[] */
#define V0_ALONG(at, N, y, follow)                                                              \
        const uint8_t *p[N], *q[N];                                                             \
        uint8x8x4_t w[N];                                                                       \
        uint8x8_t follow[N];                                                                    \
        uint16x8_t y[N];                                                                        \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            const struct v0_slant *l = &map->slant[(at)[i].slant + V0_SLANT_MAX][t];            \
            p[i] = a->full + V0_PAD + (at)[i].x + l->a;                                         \
            q[i] = b->full + V0_PAD + (at)[i].x + l->b;                                         \
            w[i] = vld4_dup_u8(l->w);                                                           \
        }                                                                                       \
        for (unsigned i = 0; i < (N); ++i) y[i] = vmull_u8(vld1_u8(p[i]), w[i].val[0]);         \
        for (unsigned i = 0; i < (N); ++i) y[i] = vmlal_u8(y[i], vld1_u8(p[i]+1), w[i].val[1]); \
        for (unsigned i = 0; i < (N); ++i) y[i] = vmlal_u8(y[i], vld1_u8(q[i]), w[i].val[2]);   \
        for (unsigned i = 0; i < (N); ++i) y[i] = vmlal_u8(y[i], vld1_u8(q[i]+1), w[i].val[3]); \
        uint8x8_t v[N];                                                                         \
        for (unsigned i = 0; i < (N); ++i) v[i] = vrshrn_n_u16(y[i], 7);                        \
        for (unsigned i = 0; i < (N); ++i) v[i] = vmin_u8(v[i], vld1_u8((at)[i].hi));           \
        for (unsigned i = 0; i < (N); ++i) v[i] = vmax_u8(v[i], vld1_u8((at)[i].lo));           \
        for (unsigned i = 0; i < (N); ++i) y[i] = vmull_u8(v[i], follow[i] = vld1_u8((at)[i].follow));
    uint8x8_t all = vdup_n_u8(64);
    V0_KEEP(all);
    for (unsigned k = 0; k < e->ones; k += 4u) {
        const struct v0_fine_edge *at = e->one + k;
        V0_ALONG(at, 4u, y, follow)
        for (unsigned i = 0; i < 4u; ++i) y[i] = vmlal_u8(y[i], vld1_u8(row + at[i].x), vsub_u8(all, follow[i]));
        for (unsigned i = 0; i < 4u; ++i) vst1_u8(row + at[i].x, vrshrn_n_u16(y[i], 6));
    }
    for (unsigned k = 0; k < e->twos; k += 4u) {
        const struct v0_fine_edge *at = e->two + k;
        V0_ALONG(at, 4u, y, follow)
        for (unsigned i = 0; i < 4u; i += 2u) {
            y[i] = vaddq_u16(y[i], y[i+1u]);
            y[i] = vmlal_u8(y[i], vld1_u8(row + at[i].x), vsub_u8(all, vadd_u8(follow[i], follow[i+1u])));
        }
        for (unsigned i = 0; i < 4u; i += 2u) vst1_u8(row + at[i].x, vrshrn_n_u16(y[i], 6));
    }
#undef V0_ALONG
#else
    for (int list = 0; list < 2; ++list) {
        const struct v0_fine_edge *at = list ? e->two : e->one, *const end = at + (list ? e->twos : e->ones);
        for (; at < end; at += 1 + list) {
            uint8_t *o = row + at->x;
            for (unsigned i = 0; i < 8u; ++i) {
                unsigned sum = 0, keep = 64;
                for (int k = 0; k <= list; ++k) {
                    const struct v0_slant *l = &map->slant[at[k].slant + V0_SLANT_MAX][t];
                    const uint8_t *p = a->full + V0_PAD + at->x + l->a + i, *q = b->full + V0_PAD + at->x + l->b + i;
                    unsigned v = (p[0]*l->w[0] + p[1]*l->w[1] + q[0]*l->w[2] + q[1]*l->w[3] + 64u) >> 7;
                    v = v < at->lo[i] ? at->lo[i] : v > at->hi[i] ? at->hi[i] : v;
                    sum += v * at[k].follow[i];
                    keep -= at[k].follow[i];
                }
                o[i] = (uint8_t)((sum + o[i]*keep + 32u) >> 6);
            }
        }
    }
#endif
}

/* A source row to panel width, linear at 1/32 pixel: map->taps, or the same for whole ratios.
 * in[] goes on for two bytes with its last pixel. Only the first `shown` panel pixels are needed (a
 * multiple of 16); in[] is ready up to `see` (a multiple of 64, or n), at least 8 further than they reach. */
static inline void v0_fine_stretch(const struct v0_bilinear_map *map, const uint8_t *in, unsigned n, uint8_t *out,
                                   unsigned see, unsigned shown)
{
    const unsigned width = map->width;
    if (width == n) { memcpy(out, in, see); return; }
#ifdef __aarch64__
/* a[i]*u[i] + b[i]*v[i] in 1/32, N vectors at once (see v0_fine_cubic) */
#define V0_LERP32(N, y, a, b, u, v) do {                                                        \
        uint16x8_t lo[N], hi[N];                                                                \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            lo[i] = vmull_u8(vget_low_u8(a), vget_low_u8(u)); hi[i] = vmull_high_u8(a, u); }    \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            lo[i] = vmlal_u8(lo[i], vget_low_u8(b), vget_low_u8(v)); hi[i] = vmlal_high_u8(hi[i], b, v); } \
        for (unsigned i = 0; i < (N); ++i)                                                      \
            y = vrshrn_high_n_u16(vrshrn_n_u16(lo[i], 5), hi[i], 5);                            \
    } while (0)
    uint8x16_t k11 = vdupq_n_u8(11), k21 = vdupq_n_u8(21);
    V0_KEEP(k11); V0_KEEP(k21);
    const uint8_t *const stop = in + see;
    if (width == 2u*n) {
#define V0_BLOCK(N) for (; in + 16u*(N) <= stop; in += 16u*(N), out += 32u*(N)) {               \
            uint8x16_t a[N], m[N];                                                              \
            for (unsigned i = 0; i < (N); ++i) { a[i] = vld1q_u8(in+16u*i); m[i] = vld1q_u8(in+16u*i+1u); } \
            for (unsigned i = 0; i < (N); ++i) m[i] = vrhaddq_u8(a[i], m[i]);                   \
            for (unsigned i = 0; i < (N); ++i) {                                                \
                vst1q_u8(out+32u*i, vzip1q_u8(a[i], m[i])); vst1q_u8(out+32u*i+16u, vzip2q_u8(a[i], m[i])); } }
        V0_BLOCK(4u)
        V0_BLOCK(1u)
#undef V0_BLOCK
        return;
    }
    if (width == 3u*n) {
#define V0_BLOCK(N) for (; in + 16u*(N) <= stop; in += 16u*(N), out += 48u*(N)) {               \
            uint8x16_t a[N], b[N];                                                              \
            uint8x16x3_t y[N];                                                                  \
            for (unsigned i = 0; i < (N); ++i) { y[i].val[0] = a[i] = vld1q_u8(in+16u*i); b[i] = vld1q_u8(in+16u*i+1u); } \
            V0_LERP32(N, y[i].val[1], a[i], b[i], k21, k11);                                    \
            V0_LERP32(N, y[i].val[2], a[i], b[i], k11, k21);                                    \
            for (unsigned i = 0; i < (N); ++i) vst3q_u8(out+48u*i, y[i]); }
        V0_BLOCK(4u)
        V0_BLOCK(1u)
#undef V0_BLOCK
        return;
    }
    if (2u*width == 3u*n) {
        /* of each pair of pixels p[0], p[1] and the next pair's first */
#define V0_BLOCK(N) for (; in + 32u*(N) <= stop; in += 32u*(N), out += 48u*(N)) {               \
            uint8x16x2_t p[N];                                                                  \
            uint8x16x3_t y[N];                                                                  \
            uint8x16_t next[N];                                                                 \
            for (unsigned i = 0; i < (N); ++i) p[i] = vld2q_u8(in+32u*i);                       \
            for (unsigned i = 0; i < (N); ++i)                                                  \
                next[i] = vextq_u8(p[i].val[0], i+1u < (N) ? p[(i+1u)%(N)].val[0] : vld1q_dup_u8(in+32u*(N)), 1); \
            V0_LERP32(N, y[i].val[1], p[i].val[0], p[i].val[1], k11, k21);                      \
            V0_LERP32(N, y[i].val[2], next[i], p[i].val[1], k11, k21);                          \
            for (unsigned i = 0; i < (N); ++i) {                                                \
                y[i].val[0] = p[i].val[0];                                                      \
                vst3q_u8(out+48u*i, y[i]);                                                      \
            } }
        V0_BLOCK(3u)
        V0_BLOCK(1u)
#undef V0_BLOCK
        return;
    }
    const struct v0_bilinear_taps *t = map->taps[0];
    const uint8_t *const last = out + shown;
#define V0_BLOCK(N, window) for (; out + 16u*(N) <= last; out += 16u*(N), t += (N)) {           \
        uint8x16_t a[N], b[N], u[N], v[N], y[N];                                                \
        for (unsigned i = 0; i < (N); ++i) {                                                    \
            const uint8_t *const s = in + t[i].offset;                                          \
            a[i] = v0_gather(v0_load(s, window), t[i].a, window);                               \
            b[i] = v0_gather(v0_load(s+1, window), t[i].a, window);                             \
            v[i] = vld1q_u8(t[i].frac); u[i] = vld1q_u8(t[i].rest);                             \
        }                                                                                       \
        V0_LERP32(N, y[i], a[i], b[i], u[i], v[i]);                                             \
        for (unsigned i = 0; i < (N); ++i) vst1q_u8(out+16u*i, y[i]); }
    if (map->window[0] == 32u) { V0_BLOCK(4u, 32u) V0_BLOCK(1u, 32u) }
    else { V0_BLOCK(4u, 16u) V0_BLOCK(1u, 16u) }
#undef V0_BLOCK
#undef V0_LERP32
#else
    (void)see;
    for (unsigned x = 0; x < shown; ++x) {
        const struct v0_bilinear_taps *t = &map->taps[0][x/16u];
        const uint8_t *p = in + t->offset;
        const unsigned f = t->frac[x&15u];
        out[x] = (uint8_t)((p[t->a[x&15u]]*(32u-f) + p[t->b[x&15u]]*f + 16u) >> 5);
    }
#endif
}

/* Source row r, not wider than the panel: with more samples than that, the rows are narrowed once,
 * before everything else, and not each panel row afterwards. */
static inline const uint8_t *v0_fine_source(const struct v0_bilinear_map *map, struct v0_bilinear_rows *rows,
                                            const uint8_t *src, unsigned r)
{
    const unsigned n = v0_src_width;
    src += (size_t)r * n;
    if (n <= map->width) return src;
    if (rows->narrow_tag[r & 3u] != r) {
        uint8_t padded[1600 + 2];
        memcpy(padded, src, n);
        padded[n] = padded[n+1u] = padded[n-1u];
        v0_fine_stretch(map, padded, n, rows->narrow[r & 3u], n, map->width);
        rows->narrow_tag[r & 3u] = r;
    }
    return rows->narrow[r & 3u];
}

/* v0_history_put for a source row. still: per 8 pixels, where they differ by no more than limit
 * together. The largest step of the eight took noise and dot crawl for motion in a third of a picture
 * that stood still: sharp edges there hopped 1 to 2 panel rows with every field. */
static inline unsigned v0_fine_limit(unsigned level) { return 64u + (level < 256u ? level : 256u) / 8u; }
static inline void v0_fine_history(struct v0_history_line *l, uint32_t gen, const uint8_t *src, unsigned width,
                                   unsigned limit)
{
    if (l->valid && l->field == gen) return;
    if (l->valid && gen - l->field == 2u) {
        unsigned x = 0;
#ifdef __aarch64__
        const uint16x8_t most = vdupq_n_u16((uint16_t)limit);
        for (; x + 64u <= width; x += 64u) {
            uint8x16_t y[4], d[4];
            for (unsigned i = 0; i < 4u; ++i) y[i] = vld1q_u8(src+x+16u*i);
            for (unsigned i = 0; i < 4u; ++i) d[i] = vabdq_u8(y[i], vld1q_u8(l->y+x+16u*i));
            const uint16x8_t m = vpaddq_u16(vpaddq_u16(vpaddlq_u8(d[0]), vpaddlq_u8(d[1])),
                                            vpaddq_u16(vpaddlq_u8(d[2]), vpaddlq_u8(d[3])));
            vst1_u8(l->still+x/8u, vmovn_u16(vcleq_u16(m, most)));
            for (unsigned i = 0; i < 4u; ++i) vst1q_u8(l->y+x+16u*i, y[i]);
        }
        for (; x < width; x += 8u) {
            const uint8x8_t y = vld1_u8(src+x);
            l->still[x/8u] = vaddlv_u8(vabd_u8(y, vld1_u8(l->y+x))) <= limit ? 255 : 0;
            vst1_u8(l->y+x, y);
        }
#else
        for (; x < width; x += 8u) {
            unsigned sum = 0;
            for (unsigned i = x; i < x+8u; ++i) sum += v0_step(src[i], l->y[i]);
            l->still[x/8u] = sum <= limit ? 255 : 0;
        }
        memcpy(l->y, src, width);
#endif
    } else {
        memset(l->still, 0, width/8u);
        memcpy(l->y, src, width);
    }
    l->field = gen;
    l->valid = 1;
}

/* n: a multiple of 16 */
static inline void v0_fine_mean(uint8_t *restrict o, const uint8_t *restrict a, const uint8_t *restrict b, unsigned n)
{
#ifdef __aarch64__
    unsigned x = 0;
    for (; x + 64u <= n; x += 64u) {
        const uint8x16x2_t p = vld1q_u8_x2(a+x), q = vld1q_u8_x2(a+x+32u), r = vld1q_u8_x2(b+x), s = vld1q_u8_x2(b+x+32u);
        const uint8x16x2_t y = {{vrhaddq_u8(p.val[0], r.val[0]), vrhaddq_u8(p.val[1], r.val[1])}};
        const uint8x16x2_t z = {{vrhaddq_u8(q.val[0], s.val[0]), vrhaddq_u8(q.val[1], s.val[1])}};
        vst1q_u8_x2(o+x, y);
        vst1q_u8_x2(o+x+32u, z);
    }
    for (; x < n; x += 16u) vst1q_u8(o+x, vrhaddq_u8(vld1q_u8(a+x), vld1q_u8(b+x)));
#else
    for (unsigned x = 0; x < n; ++x) o[x] = (uint8_t)((a[x] + b[x] + 1u) >> 1);
#endif
}

/* Everything between two source rows that is the same for each panel row there. */
struct v0_fine_between {
    const struct v0_bilinear_map *map;
    const struct v0_fine_taps *taps;
    const uint8_t *z, *a, *b, *c;               /* the field's own rows, a and b on either side */
    const uint8_t *mid, *before, *after;        /* the other field's, where the picture is still */
    const struct v0_wide *wide[2];
    unsigned width;                             /* of these rows */
    unsigned see, shown;                        /* see v0_fine_stretch */
    unsigned runs;                              /* of pixels: even ones moving, odd ones still */
    uint16_t run[1600/8 + 2];
    struct v0_fine_edges edges;
};

static inline void v0_fine_row(const struct v0_fine_between *g, unsigned t, uint8_t *out)
{
    const unsigned width = g->see;
    uint8_t padded[8 + 1600 + 8], *row = padded + 8;
    if (!t && !g->taps->w[0]) memcpy(row, g->a, width);
    else {
        /* moving: the field's own rows; still: the other field's are the ones between them */
        const uint8_t *const from[2][4] = {
            {g->z, g->a, g->b, g->c},
            {t < 16u ? g->before : g->a, t < 16u ? g->a : g->mid, t < 16u ? g->mid : g->b, t < 16u ? g->b : g->after}};
        for (unsigned i = 0; i < g->runs; ++i) {
            const unsigned x = g->run[i], n = g->run[i+1u] - x;
            const uint8_t *const *f = from[i & 1u];
            if (n) v0_fine_cubic(row+x, f[0]+x, f[1]+x, f[2]+x, f[3]+x, n, g->taps + (i & 1u ? 2u*t & 31u : t));
        }
        v0_fine_put_edges(g->map, &g->edges, g->wide[0], g->wide[1], row, t);
    }
    row[width] = row[width+1u] = row[width-1u];
    v0_fine_stretch(g->map, row, g->width, out, width, g->shown);
}

/* The cnt panel rows at phase[] (1/32) between source rows r and r+1. Reads rows first..end-1.
 * mean: bit k for a panel row that may be the average of the ones above and below it, at
 * phase[k-1] and phase[k+1]. It is where there is noise: that takes some of it away and is
 * cheaper. But not while a part of the picture is still: there each has detail of its own.
 * shown: the picture's panel pixels from the left on that nothing covers; the others are not made. */
static void v0_fine_vertical(const struct v0_bilinear_map *map, const uint8_t *src,
                             unsigned first, unsigned end, unsigned r, unsigned height, int shift,
                             uint32_t gen, const unsigned *phase, uint8_t *const *out, unsigned cnt,
                             unsigned mean, unsigned shown, struct v0_bilinear_rows *rows)
{
    struct v0_history *hist = rows->history;
    const unsigned width = v0_src_width < map->width ? v0_src_width : map->width, groups = width/8u;
    const uint8_t *a = v0_fine_source(map, rows, src, r);
    const uint8_t *b = r+1u < end ? v0_fine_source(map, rows, src, r+1u) : a;
    const uint8_t *z = r > first ? v0_fine_source(map, rows, src, r-1u) : a;
    const uint8_t *c = r+2u < end ? v0_fine_source(map, rows, src, r+2u) : b;
    const uint8_t *mid = NULL, *before = a, *after = b;
    uint8_t around[8 + 1600/8 + 8] = {0}, *const still = around + 8;
    const unsigned level = rows->level < 256u ? rows->level : 256u;
    const unsigned soft = level >= 144u ? V0_SOFT_STEPS-1u : (level + 16u) / 40u;
    if (hist && a != b && (shift == -1 || shift == 1) && (height == 240u || height == 288u)) {
        if (hist->width != width || hist->height != height) {
            for (unsigned i = 0; i < 288u; ++i)
                hist->line[0][i].valid = hist->line[1][i].valid = 0;
            hist->width = width;
            hist->height = height;
        }
        const unsigned parity = shift > 0, j = r + parity;
        struct v0_history_line *cur = hist->line[parity] + r;
        const struct v0_history_line *prev = hist->line[1u-parity] + j;
        v0_fine_history(cur, gen, a, width, v0_fine_limit(level));
        v0_fine_history(cur+1, gen, b, width, v0_fine_limit(level));
#define V0_LAST_FIELD(l) ((l)->valid && gen - (l)->field == 1u)
        if (V0_LAST_FIELD(prev)) {
            mid = prev->y;
            for (unsigned g = 0; g < 1600u/8u; ++g) still[g] = cur[0].still[g] & cur[1].still[g] & prev->still[g];
            if (j && V0_LAST_FIELD(prev-1)) before = prev[-1].y;
            if (j+1u < height && V0_LAST_FIELD(prev+1)) after = prev[1].y;
        }
#undef V0_LAST_FIELD
    }
    struct v0_fine_between g;
    g.map = map;
    g.width = width;
    g.shown = shown = shown < map->width ? (shown + 15u) & ~15u : map->width;
    /* the source pixels for that, and 8 more: an edge at the end is found from half its surroundings */
    const unsigned need = shown < map->width ? (shown*width/map->width + 9u + 63u) & ~63u : width;
    const unsigned see = g.see = need < width ? need : width;
    g.taps = map->fine[soft];
    g.z = z; g.a = a; g.b = b; g.c = c;
    g.mid = mid; g.before = before; g.after = after;
    g.edges.ones = g.edges.twos = 0;
    g.wide[0] = g.wide[1] = NULL;
    g.runs = 0;
    g.run[0] = 0;
    for (unsigned i = 0; i < groups; ++g.runs) {
        const uint8_t want = g.runs & 1u ? 255 : 0;
        for (uint64_t eight; i + 8u <= groups; i += 8u) {
            memcpy(&eight, still + i, 8u);
            if (eight != (want ? ~(uint64_t)0 : 0u)) break;
        }
        while (i < groups && still[i] == want) ++i;
        g.run[g.runs+1u] = (uint16_t)(8u*i);
    }
    if (a != b) {
        still[-1] = still[0];
        still[groups] = still[groups-1u];
        g.wide[0] = v0_fine_wide(rows, a, width, r);
        g.wide[1] = v0_fine_wide(rows, b, width, r+1u);
        v0_fine_find_edges(&g.edges, g.wide[0], g.wide[1], still, see, level);
    }
    if (g.runs > 1u || soft < 3u) mean = 0;
    for (unsigned i = 0; i < g.runs; ++i)
        if (g.run[i+1u] >= see) { g.run[i+1u] = (uint16_t)see; g.runs = i + 1u; }
    uint8_t kept[2][1920];
    unsigned at[2] = {~0u, ~0u}, next = 0;
    for (unsigned k = 0; k < cnt; ++k) {
        if (!((mean | mean << 1 | mean >> 1) >> k & 1u)) {
            v0_fine_row(&g, phase[k], out[k]);
            continue;
        }
        const unsigned of = mean >> k & 1u;
        const uint8_t *p[2];
        for (unsigned i = 0; i <= of; ++i) {
            const unsigned t = of ? phase[(int)(k + 2u*i) - 1] : phase[k];
            unsigned n = at[0] == t ? 0u : 1u;
            if (at[n] != t) {
                n = next;
                next ^= 1u;
                v0_fine_row(&g, at[n] = t, kept[n]);
            }
            p[i] = kept[n];
        }
        if (!of) { memcpy(out[k], p[0], shown); continue; }
        v0_fine_mean(out[k], p[0], p[1], shown);
    }
}

/* Panel row y in 1/32 source rows. */
static inline unsigned v0_fine_at(unsigned y, unsigned height, int shift, unsigned first, unsigned last)
{
    const int q = (int)(((2u*y + 1u)*height*16u + 540u) / 1080u) - 8*(2 + shift);
    return q < (int)first*32 ? first*32u : q > (int)last*32 ? last*32u : (unsigned)q;
}

static inline unsigned v0_seen(int (*active)(void *, unsigned, unsigned), void *ctx, unsigned y, unsigned uv)
{
    const unsigned n = active ? (unsigned)active(ctx, y, uv) : 0u;
    return n == 1u ? 1920u : n;
}

/* Bilinear NV12 scaler. Clamp both ends to the available source rows.
 * Preserves source center alignment, vshift, padding, and live OSD/menu blending callbacks.
 * active(): 0, nothing lies over the row; 1, a layer does; more, so many panel pixels from the left on
 * are all that can show through it (at least 16), and blend() covers the rest.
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
    const int shift = v0_field_shift(uv);
    unsigned panel = 1080u >> uv, pad = (1920u - out_width) / 2u;
    struct v0_bilinear_rows local_rows;
    struct v0_bilinear_rows *rows = &local_rows;
    if (rc) {
        if (rc->width != out_width || rc->height != height || rc->uv != uv ||
            rc->gen != gen || rc->src_base != src_base) {
            rc->tag[0] = rc->tag[1] = ~0u;
            memset(rc->narrow_tag, 0xff, sizeof rc->narrow_tag);
            rc->width = out_width;
            rc->height = height;
            rc->uv = uv;
            rc->gen = gen;
            rc->src_base = src_base;
            rc->level = v0_pq_level;
        }
        rows = rc;
    } else {
        local_rows.tag[0] = local_rows.tag[1] = ~0u;
        memset(local_rows.narrow_tag, 0xff, sizeof local_rows.narrow_tag);
        local_rows.level = v0_pq_level;
        local_rows.history = NULL;
    }

    uint8_t *const bars = rc ? rc->bars : NULL;
    const int fast = map && map->width == out_width && map->neon_valid;
    if (fast && map->smooth && !uv) {
        for (unsigned y = top; y < bottom;) {       /* the panel rows between two source rows */
            uint8_t scratch[V0_BILINEAR_GROUP][1920], *outs[V0_BILINEAR_GROUP];
            unsigned at[V0_BILINEAR_GROUP + 2], cnt = 0, above = 0, mean = 0, blended = 0, shown = 0;
#define V0_AT(y) v0_fine_at(y, height, shift, avail_first, max_row-1u)
            const unsigned r = (at[1] = V0_AT(y)) / 32u;
            while (above < y && V0_AT(y-above-1u) / 32u == r) ++above;
            if (above) at[0] = V0_AT(y-1u) & 31u;
            do {
                uint8_t *row = dst + (size_t)(y+cnt) * stride;
                const unsigned seen = v0_seen(active, ctx, y+cnt, uv);
                shown = seen && seen < shown ? shown : seen ? seen : 1920u;
                if (seen) {
                    row = scratch[cnt];
                    blended |= 1u << cnt;
                    v0_side_bars(row, pad, uv, NULL, y+cnt);
                    if (bars) bars[y+cnt] = 0u;     /* the layer may cover them */
                } else v0_side_bars(row, pad, uv, bars, y+cnt);
                outs[cnt] = row + pad;
                at[cnt+1u] &= 31u;
                at[cnt+2u] = V0_AT(y+cnt+1u);
                const unsigned more = y+cnt+1u < 1080u && at[cnt+2u] / 32u == r;
                mean |= (more & (above+cnt)) << cnt;    /* every second one that has both neighbours */
                ++cnt;
                if (!more) break;
            } while (cnt < V0_BILINEAR_GROUP && y+cnt < bottom);
#undef V0_AT
            at[cnt+1u] &= 31u;
            v0_fine_vertical(map, src_base, avail_first, max_row, r, height, shift, gen, at+1, outs, cnt, mean,
                             shown > pad ? shown - pad : 0u, rows);
            for (unsigned k = 0; k < cnt; ++k) {
                if (!(blended >> k & 1u)) continue;
                blend(ctx, y+k, uv, scratch[k]);
                memcpy(dst + (size_t)(y+k) * stride, scratch[k], 1920u);
            }
            y += cnt;
        }
        return;
    }
    for (unsigned y = top; y < bottom; y++) {
        int q = (int)(((2u * y + 1u) * height * 2u + panel / 2u) / panel) - 2 - shift;
        if (q < (int)avail_first * 4) q = (int)avail_first * 4;
        if (q > (int)(max_row - 1u) * 4) q = (int)(max_row - 1u) * 4;
        unsigned r0 = (unsigned)q >> 2;
        unsigned r1 = (r0 + 1u < max_row) ? (r0 + 1u) : r0;
        unsigned w1 = (unsigned)q & 3u, w0 = 4u - w1;
        const uint8_t *in0 = src_base + (size_t)r0 * v0_src_width;
        const uint8_t *in1 = src_base + (size_t)r1 * v0_src_width;
        const unsigned row0 = y;
        unsigned shown = v0_seen(active, ctx, y, uv), blended = shown != 0u;
        uint8_t scratch[V0_BILINEAR_GROUP][1920] __attribute__((aligned(64)));
        uint8_t *out = blended ? (scratch[0] + pad) : (dst + (size_t)y * stride + pad);
        if (!shown) shown = 1920u;
        if (blended) {
            v0_side_bars(scratch[0], pad, uv, NULL, y);
            if (bars) bars[y] = 0u;     /* the layer may cover them */
        } else v0_side_bars(dst + (size_t)y * stride, pad, uv, bars, y);
        if (fast) {
            /* with it, the next panel rows between the same two source rows */
            unsigned phase[V0_BILINEAR_GROUP] = { w1 }, cnt = 1u, between = w1;
            uint8_t *outs[V0_BILINEAR_GROUP] = { out };
            while (cnt < V0_BILINEAR_GROUP && y + 1u < bottom) {
                const unsigned y2 = y + 1u;
                int q2 = (int)(((2u * y2 + 1u) * height * 2u + panel / 2u) / panel) - 2 - shift;
                if (q2 < (int)avail_first * 4) q2 = (int)avail_first * 4;
                if (q2 > (int)(max_row - 1u) * 4) q2 = (int)(max_row - 1u) * 4;
                if ((unsigned)q2 >> 2 != r0) break;
                uint8_t *row_full = dst + (size_t)y2 * stride;
                const unsigned seen = v0_seen(active, ctx, y2, uv);
                if (seen) {
                    if (seen > shown) shown = seen;
                    row_full = scratch[cnt];
                    blended |= 1u << cnt;
                    if (bars) bars[y2] = 0u;
                } else shown = 1920u;
                v0_side_bars(row_full, pad, uv, seen ? NULL : bars, y2);
                phase[cnt] = (unsigned)q2 & 3u;
                between |= phase[cnt];
                outs[cnt++] = row_full + pad;
                y = y2;
            }
            const uint16_t *a = v0_bilinear_get_row(rows, map, src_base, r0, uv);
            const uint16_t *b = between ? v0_bilinear_get_row(rows, map, src_base, r1, uv) : a;
            if (rc && rc->history && !uv && between && r1 != r0 &&
                (shift == -1 || shift == 1) && (height == 240u || height == 288u)) {
                struct v0_history *h = rc->history;
                if (h->width != out_width || h->height != height) {
                    for (unsigned i = 0; i < 288; ++i)
                        h->line[0][i].valid = h->line[1][i].valid = 0;
                    h->width = out_width;
                    h->height = height;
                }
                v0_adaptive_vertical(h, gen, shift, r0, a, b, out_width, phase, outs, cnt);
            } else {
                /* a multiple of 16 that holds all that shows: a layer covers the rest */
                const unsigned most = shown > pad ? (shown - pad + 15u) & ~15u : 0u;
                v0_bilinear_vertical(a, b, most < out_width ? most : out_width, phase, outs, cnt);
            }
        } else if (uv) {
            unsigned cw = out_width / 2u;
            for (unsigned cx = 0; cx < cw; cx++) {
                uint32_t sx_q = xq ? xq[cx] : (cx * (v0_src_width / 2u) * 4u + cw / 2u) / cw;
                unsigned sx = sx_q >> 2;
                if (sx >= (v0_src_width / 2u)) sx = (v0_src_width / 2u - 1u);
                unsigned sx1 = (sx + 1u < (v0_src_width / 2u)) ? (sx + 1u) : sx;
                unsigned xf = sx_q & 3u, xf0 = 4u - xf;
                for (unsigned p = 0; p < 2u; p++) {
                    unsigned a = (in0[2u * sx + p] * xf0 + in0[2u * sx1 + p] * xf) * w0;
                    unsigned b = (in1[2u * sx + p] * xf0 + in1[2u * sx1 + p] * xf) * w1;
                    out[2u * cx + p] = (uint8_t)((a + b + 8u) >> 4);
                }
            }
        } else {
            for (unsigned ox = 0; ox < out_width; ox++) {
                uint32_t sx_q = xq ? xq[ox] : (ox * v0_src_width * 4u + out_width / 2u) / out_width;
                unsigned sx = sx_q >> 2;
                if (sx >= v0_src_width) sx = v0_src_width - 1u;
                unsigned sx1 = (sx + 1u < v0_src_width) ? (sx + 1u) : sx;
                unsigned xf = sx_q & 3u, xf0 = 4u - xf;
                unsigned a = (in0[sx] * xf0 + in0[sx1] * xf) * w0;
                unsigned b = (in1[sx] * xf0 + in1[sx1] * xf) * w1;
                out[ox] = (uint8_t)((a + b + 8u) >> 4);
            }
        }
        for (unsigned k = 0; blended >> k; ++k) {
            if (!(blended >> k & 1u)) continue;
            blend(ctx, row0+k, uv, scratch[k]);
            memcpy(dst + (size_t)(row0+k) * stride, scratch[k], 1920u);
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
    const int shift = v0_field_shift(uv);
    uint8_t cached[1920], overlay[1920];
    unsigned last = UINT32_MAX;
    for (unsigned y = top; y < bottom; ++y) {
        int q = (int)(((2u*y+1u)*height*2u + panel/2u)/panel) - 2 - shift;
        int r = q < 0 ? 0 : (q + 2)/4;
        if (r < (int)first) r = (int)first;
        if (r >= (int)end) r = (int)end - 1;
        if ((unsigned)r != last) {
            const uint8_t *in = src + (size_t)r * v0_src_width;
            uint8_t *out = cached + pad;
            memset(cached, uv ? 128 : 16, pad);
            memset(cached + 1920u - pad, uv ? 128 : 16, pad);
#ifdef __aarch64__
            if (map && map->width == width && map->neon_valid) {
                const struct v0_bilinear_taps *t = map->taps[uv];
                if (map->window[uv] == 32u)
                    for (unsigned x = 0; x < width; x += 16u, ++t)
                        vst1q_u8(out+x, v0_gather(v0_load(in+t->offset, 32u), t->nearest, 32u));
                else
                    for (unsigned x = 0; x < width; x += 16u, ++t)
                        vst1q_u8(out+x, v0_gather(v0_load(in+t->offset, 16u), t->nearest, 16u));
            } else
#endif
            {
                unsigned step = 1u + uv, count = v0_src_width / step, cw = width / step;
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
