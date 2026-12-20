/* SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The receiver OSD (toolbar, scanner panel, NO VIDEO) as data instead of pixels.
 *
 * rk_analogd publishes the OSD values in struct rk_osd_state (seqlock, in the shared canvas)
 * and never draws into a published video field. The viewer turns the state into a 640 x 360
 * raster of operations (rk_osd_rasterize) and applies it to each output row while scaling into
 * VIDEO0 (rk_osd_compose_y / _uv): it only ever writes the uncached VIDEO0 buffer. The
 * daemon's standalone ARGB file canvas uses rk_osd_draw with its own fill/shade callbacks.
 *
 * Freestanding: no libc calls (rk_analogd is built with -nostdlib).
 */
#ifndef RK_OSD_HEADER_H
#define RK_OSD_HEADER_H

#include <stdint.h>

#define RK_OSD_W 640u
#define RK_OSD_H 360u
#define RK_OSD_SCAN_MAX 96u

#define RK_OSD_LOCK  1u   /* a picture is shown: locked, or holding the last locked field */
#define RK_OSD_SCAN  2u   /* scanner panel visible */
#define RK_OSD_VALID 4u   /* set once the daemon has written the state */

struct rk_osd_state {
    uint32_t seq;                 /* seqlock: odd while the daemon writes */
    uint32_t flags;
    uint32_t freq_mhz;
    uint32_t std;                 /* 1 NTSC, 2 PAL (with RK_OSD_LOCK) */
    int32_t dbm;
    uint32_t scan_n, scan_best;
    char band[4];                 /* "R5", or "--" */
    char ant[12];                 /* "ANT 2", "POWER AUTO" */
    char best[24];                /* "BEST R5 5806MHZ" */
    int16_t scan_dbm[RK_OSD_SCAN_MAX];
    uint8_t fusion_weights[4];    /* actual QuadFusion per-antenna weights (0..255, fixed order) */
    uint8_t fusion_lanes;         /* 4 on G3, 2 on N3 (active chains: indices 2, 3) */
    uint8_t signal_pct;           /* overall signal quality 0..100 (independent of relative weights) */
};

#define RK_OSD_ACCENT 0xff2fd3c8u /* Raven teal */
#define RK_OSD_WHITE  0xffffffffu
#define RK_OSD_DIM    0xff8a949cu
#define RK_OSD_WARN   0xffffb020u
#define RK_OSD_BAD    0xffff4d4du
#define RK_OSD_BARBG  0xff3a4148u
#define RK_OSD_SCANBG 0xff52606bu

/* ---- seqlock: one writer (the daemon's main thread), any number of readers */
static inline void rk_osd_write_begin(struct rk_osd_state *s)
{
    uint32_t q = __atomic_load_n(&s->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&s->seq, q | 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
}

static inline void rk_osd_write_end(struct rk_osd_state *s)
{
    uint32_t q = __atomic_load_n(&s->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&s->seq, (q | 1u) + 1u, __ATOMIC_RELEASE);
}

/* Copies a consistent state. Returns its sequence (even, nonzero once written) or 0 when the
 * writer was busy; the caller keeps its previous copy then. */
static inline uint32_t rk_osd_read(const struct rk_osd_state *s, struct rk_osd_state *out)
{
    uint32_t before = __atomic_load_n(&s->seq, __ATOMIC_ACQUIRE);
    if (before & 1u) return 0u;
    const volatile uint8_t *src = (const volatile uint8_t *)s;
    uint8_t *dst = (uint8_t *)out;
    for (unsigned i = 0; i < sizeof(*out); i++) dst[i] = src[i];
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint32_t after = __atomic_load_n(&s->seq, __ATOMIC_RELAXED);
    return before == after ? before : 0u;
}

/* ---- layout: the same picture the daemon used to draw into the canvas (640 x 360 space) */
struct rk_osd_ops {
    void *ctx;
    void (*fill)(void *ctx, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t argb);
    void (*shade)(void *ctx, uint32_t x, uint32_t y, uint32_t w, uint32_t h);
};

/* 5x7 font, upper case */
static inline const uint8_t *rk_osd_glyph(char c)
{
    static const struct { char ch; uint8_t rows[7]; } font[] = {
        {' ', {0,0,0,0,0,0,0}}, {'-', {0,0,0,0x1F,0,0,0}}, {'.', {0,0,0,0,0,0x0C,0x0C}},
        {':', {0,0x0C,0x0C,0,0x0C,0x0C,0}}, {'/', {1,2,4,4,8,0x10,0}}, {'+', {0,4,4,0x1F,4,4,0}},
        {'>', {0x10,8,4,2,4,8,0x10}}, {'<', {2,4,8,0x10,8,4,2}}, {'!', {4,4,4,4,4,0,4}},
        {'0', {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}}, {'1', {4,0x0C,4,4,4,4,0x0E}},
        {'2', {0x0E,0x11,1,6,8,0x10,0x1F}}, {'3', {0x1F,2,4,6,1,0x11,0x0E}}, {'4', {2,6,0x0A,0x12,0x1F,2,2}},
        {'5', {0x1F,0x10,0x1E,1,1,0x11,0x0E}}, {'6', {6,8,0x10,0x1E,0x11,0x11,0x0E}},
        {'7', {0x1F,1,2,4,8,8,8}}, {'8', {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}}, {'9', {0x0E,0x11,0x11,0x0F,1,2,0x0C}},
        {'A', {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}}, {'B', {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}},
        {'C', {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}}, {'D', {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}},
        {'E', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}}, {'F', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}},
        {'G', {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}}, {'H', {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}},
        {'I', {0x0E,4,4,4,4,4,0x0E}}, {'J', {7,2,2,2,0x12,0x12,0x0C}}, {'K', {0x11,0x12,0x14,0x18,0x14,0x12,0x11}},
        {'L', {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}}, {'M', {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}},
        {'N', {0x11,0x19,0x15,0x13,0x11,0x11,0x11}}, {'O', {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}},
        {'P', {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}}, {'Q', {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}},
        {'R', {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}}, {'S', {0x0F,0x10,0x10,0x0E,1,1,0x1E}},
        {'T', {0x1F,4,4,4,4,4,4}}, {'U', {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}},
        {'V', {0x11,0x11,0x11,0x11,0x11,0x0A,4}}, {'W', {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}},
        {'X', {0x11,0x11,0x0A,4,0x0A,0x11,0x11}}, {'Y', {0x11,0x11,0x0A,4,4,4,4}}, {'Z', {0x1F,1,2,4,8,0x10,0x1F}},
    };
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    for (unsigned i = 0; i < sizeof(font) / sizeof(font[0]); i++)
        if (font[i].ch == c) return font[i].rows;
    return font[0].rows;
}

static inline uint32_t rk_osd_text(const struct rk_osd_ops *o, uint32_t x, uint32_t y,
                                   const char *s, uint32_t argb, uint32_t scale)
{
    for (; *s; s++) {
        const uint8_t *g = rk_osd_glyph(*s);
        for (uint32_t r = 0; r < 7u; r++)
            for (uint32_t c = 0; c < 5u; c++)
                if (g[r] & (0x10u >> c)) o->fill(o->ctx, x + c * scale, y + r * scale, scale, scale, argb);
        x += 6u * scale;
    }
    return x;
}

static inline uint32_t rk_osd_sig_color(int32_t dbm)
{
    return dbm > -60 ? RK_OSD_ACCENT : (dbm > -80 ? RK_OSD_WARN : RK_OSD_BAD);
}

static inline unsigned rk_osd_slen(const char *s)
{
    unsigned n = 0;
    while (s[n]) n++;
    return n;
}

/* Top toolbar (BAND/CH, FREQ, signal bars, "FM S8", STD/LOCK, ANT), NO VIDEO and the scanner
 * panel. The video (or the dark NO VIDEO field) is underneath. */
static inline void rk_osd_draw(const struct rk_osd_state *s, const struct rk_osd_ops *o)
{
    const uint32_t cw = RK_OSD_W, ch = RK_OSD_H;
    int lock = (s->flags & RK_OSD_LOCK) != 0;
    if (!lock) rk_osd_text(o, cw / 2u - 4u * 6u * 3u, 70u, "NO VIDEO", RK_OSD_WHITE, 3u);

    o->shade(o->ctx, 0, 0, cw, 26u);
    char b[16], band[4], *p = b;
    for (unsigned i = 0; i < 3u; i++) band[i] = s->band[i];
    band[3] = 0;
    uint32_t x = rk_osd_text(o, 8u, 6u, band, RK_OSD_ACCENT, 2u);
    {
        char digits[10];
        uint32_t v = s->freq_mhz, n = 0;
        do { digits[n++] = (char)('0' + v % 10u); v /= 10u; } while (v && n < sizeof(digits));
        while (n) *p++ = digits[--n];
        *p++ = 'M'; *p++ = 'H'; *p++ = 'Z'; *p = 0;
    }
    x = rk_osd_text(o, x + 12u, 6u, b, RK_OSD_WHITE, 2u);
    int32_t lvl = (s->dbm + 100) / 8;
    if (lvl < 0) lvl = 0;
    if (lvl > 5) lvl = 5;
    uint32_t bx = x + 16u;
    for (uint32_t i = 0; i < 5u; i++)
        o->fill(o->ctx, bx + i * 7u, 18u - i * 3u, 5u, 4u + i * 3u,
                (int32_t)i < lvl ? rk_osd_sig_color(s->dbm) : RK_OSD_BARBG);
    rk_osd_text(o, bx + 44u, 6u, "FM S8", RK_OSD_DIM, 2u);
    const char *st = lock ? (s->std == 2u ? "PAL" : "NTSC") : "SEARCH";
    rk_osd_text(o, cw - 8u - 12u * 15u, 6u, st, lock ? RK_OSD_ACCENT : RK_OSD_WARN, 2u);
    char ant[sizeof(s->ant) + 1];
    for (unsigned i = 0; i < sizeof(s->ant); i++) ant[i] = s->ant[i];
    ant[sizeof(s->ant)] = 0;
    rk_osd_text(o, cw - 8u - 12u * rk_osd_slen(ant), 6u, ant, RK_OSD_DIM, 2u);

    uint32_t n = s->scan_n < RK_OSD_SCAN_MAX ? s->scan_n : RK_OSD_SCAN_MAX;
    if ((s->flags & RK_OSD_SCAN) && n) {
        uint32_t py = ch - 70u;
        o->shade(o->ctx, 0, py, cw, 70u);
        uint32_t w = (cw - 16u) / n;
        if (w < 2u) w = 2u;
        for (uint32_t i = 0; i < n; i++) {
            int32_t h = s->scan_dbm[i] + 110;
            if (h < 1) h = 1;
            if (h > 60) h = 60;
            o->fill(o->ctx, 8u + i * w, py + 64u - (uint32_t)h, w > 2u ? w - 1u : w, (uint32_t)h,
                    i == s->scan_best ? RK_OSD_ACCENT : RK_OSD_SCANBG);
        }
        char best[sizeof(s->best) + 1];
        for (unsigned i = 0; i < sizeof(s->best); i++) best[i] = s->best[i];
        best[sizeof(s->best)] = 0;
        rk_osd_text(o, 8u, py + 2u, best, RK_OSD_WHITE, 1u);
    }
}

/* ---- raster for the viewer: one operation per 640 x 360 pixel */
#define RK_OSD_OP_NONE  0u
#define RK_OSD_OP_SHADE 1u   /* darken the video to 3/8 */
#define RK_OSD_PAL_MAX  14u  /* ops 2.. are palette colours */

struct rk_osd_raster {
    uint8_t op[RK_OSD_H][RK_OSD_W];
    uint16_t x0[RK_OSD_H], x1[RK_OSD_H];   /* touched columns [x0, x1); x0 == x1: row untouched */
    uint8_t pal_y[RK_OSD_PAL_MAX + 2u], pal_u[RK_OSD_PAL_MAX + 2u], pal_v[RK_OSD_PAL_MAX + 2u];
    uint32_t pal_argb[RK_OSD_PAL_MAX + 2u];
    unsigned npal;
};

/* BT.709 limited range, as the daemon's NV12 canvas used. */
static inline void rk_osd_argb_yuv(uint32_t argb, uint8_t *y, uint8_t *u, uint8_t *v)
{
    int32_t r = (argb >> 16) & 255, g = (argb >> 8) & 255, b = argb & 255;
    *y = (uint8_t)(16 + ((47 * r + 157 * g + 16 * b + 128) >> 8));
    *u = (uint8_t)((32768 - 26 * r - 86 * g + 112 * b + 128) >> 8);
    *v = (uint8_t)((32768 + 112 * r - 102 * g - 10 * b + 128) >> 8);
}

static inline void rk_osd_mark(struct rk_osd_raster *r, uint32_t y, uint32_t x, uint32_t right)
{
    if (r->x0[y] == r->x1[y]) { r->x0[y] = (uint16_t)x; r->x1[y] = (uint16_t)right; return; }
    if (x < r->x0[y]) r->x0[y] = (uint16_t)x;
    if (right > r->x1[y]) r->x1[y] = (uint16_t)right;
}

static inline void rk_osd_raster_fill(void *ctx, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t argb)
{
    struct rk_osd_raster *r = ctx;
    unsigned c = 0;
    while (c < r->npal && r->pal_argb[c + 2u] != argb) c++;
    if (c == r->npal) {
        if (r->npal == RK_OSD_PAL_MAX) return;
        r->pal_argb[c + 2u] = argb;
        rk_osd_argb_yuv(argb, &r->pal_y[c + 2u], &r->pal_u[c + 2u], &r->pal_v[c + 2u]);
        r->npal++;
    }
    uint32_t right = x + w < RK_OSD_W ? x + w : RK_OSD_W, bottom = y + h < RK_OSD_H ? y + h : RK_OSD_H;
    if (x >= right) return;
    for (uint32_t j = y; j < bottom; j++) {
        for (uint32_t i = x; i < right; i++) r->op[j][i] = (uint8_t)(c + 2u);
        rk_osd_mark(r, j, x, right);
    }
}

static inline void rk_osd_raster_shade(void *ctx, uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    struct rk_osd_raster *r = ctx;
    uint32_t right = x + w < RK_OSD_W ? x + w : RK_OSD_W, bottom = y + h < RK_OSD_H ? y + h : RK_OSD_H;
    if (x >= right) return;
    for (uint32_t j = y; j < bottom; j++) {
        for (uint32_t i = x; i < right; i++)
            if (r->op[j][i] == RK_OSD_OP_NONE) r->op[j][i] = RK_OSD_OP_SHADE;
        rk_osd_mark(r, j, x, right);
    }
}

static inline void rk_osd_rasterize(const struct rk_osd_state *s, struct rk_osd_raster *r)
{
    uint8_t *op = &r->op[0][0];
    for (unsigned i = 0; i < sizeof(r->op); i++) op[i] = 0;
    for (unsigned i = 0; i < RK_OSD_H; i++) r->x0[i] = r->x1[i] = 0;
    r->npal = 0;
    struct rk_osd_ops o = { r, rk_osd_raster_fill, rk_osd_raster_shade };
    rk_osd_draw(s, &o);
}

static inline int rk_osd_row_active(const struct rk_osd_raster *r, unsigned row)
{
    return row < RK_OSD_H && r->x1[row] > r->x0[row];
}

/* Apply OSD row `row` to a 640-wide luma row. */
static inline void rk_osd_compose_y(const struct rk_osd_raster *r, unsigned row, uint8_t *y)
{
    const uint8_t *op = r->op[row];
    for (unsigned x = r->x0[row]; x < r->x1[row]; x++) {
        unsigned o = op[x];
        if (o == RK_OSD_OP_SHADE) y[x] = (uint8_t)(16 + (y[x] - 16) * 3 / 8);
        else if (o) y[x] = r->pal_y[o];
    }
}

/* Apply OSD row `row` to a 640-byte interleaved UV row (320 pairs). A pair takes the colour of
 * either pixel, else shade if either is shaded. */
static inline void rk_osd_compose_uv(const struct rk_osd_raster *r, unsigned row, uint8_t *uv)
{
    const uint8_t *op = r->op[row];
    for (unsigned x = r->x0[row] & ~1u; x < r->x1[row]; x += 2) {
        unsigned a = op[x], b = x + 1u < RK_OSD_W ? op[x + 1u] : 0u;
        unsigned o = a > RK_OSD_OP_SHADE ? a : b > RK_OSD_OP_SHADE ? b : (a | b);
        if (o == RK_OSD_OP_SHADE) {
            uv[x] = (uint8_t)(128 + (uv[x] - 128) * 3 / 8);
            uv[x + 1u] = (uint8_t)(128 + (uv[x + 1u] - 128) * 3 / 8);
        } else if (o) {
            uv[x] = r->pal_u[o];
            uv[x + 1u] = r->pal_v[o];
        }
    }
}

#endif
