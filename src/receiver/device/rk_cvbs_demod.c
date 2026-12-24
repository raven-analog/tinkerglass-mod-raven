/*
 * rk_cvbs_demod.c - Raven copy of OpenDJI sdr/fm_cvbs_demod.c (MIT, Copyright (c) 2026 LAP87)
 * with fixes marked RAVEN FIX (unlocked flywheel re-phase) and RAVEN STREAM (continuous stream
 * mode, rk_cvbs_stream.h). Header: fm_cvbs_demod.h (unchanged).
 *
 * Original header follows:
 * fm_cvbs_demod.c — Real-time Analog FPV (NTSC / PAL) FM-CVBS demodulator
 *
 * Self-contained C99 implementation (no libm dependency in the hot path — uses
 * fast rational atan2 and small lookup tables so it compiles both on host and
 * into freestanding -nostdlib aarch64 E3T binaries like s2_sdr_daemon).
 */

#include "fm_cvbs_demod.h"
#include "rk_cvbs_stream.h"
#include "rk_smart_color.h"
#include "../s2/rk_canvas.h"
/* RK_NEON: the hand-written NEON paths. Build with -DRK_NO_NEON (and -fno-vectorize
 * -fno-slp-vectorize) for the plain-C reference the #23 regression compares against. */
#if defined(__aarch64__) && !defined(RK_NO_NEON)
#define RK_NEON 1
#include <arm_neon.h>
#else
#define RK_NEON 0
#endif
/* The NDK's clang keeps short fixed loops rolled where newer ones unroll them. */
#ifdef __clang__
#define RK_UNROLL_ALL _Pragma("clang loop unroll(full)")
#define RK_UNROLL2 _Pragma("clang loop unroll_count(2)")
#define RK_UNROLL4 _Pragma("clang loop unroll_count(4)")
#else
#define RK_UNROLL_ALL
#define RK_UNROLL2
#define RK_UNROLL4
#endif
#include "rk_decode_math.h"

/* Process lifetime, set before building the sampling tables. Only the
 * direct NV12 path supports wider rows. The public fb ABI remains 640. */
static int g_decode_width = CVBS_OUT_W;
/* From 1152 pixels the colour (p, q, u, v) is kept once per pixel pair: NV12 stores no more. The
 * chroma low-pass takes a faster pole there (rk_pq_chroma_pole), about the same bandwidth in
 * time. Not below: at 960 pixels half the columns would fold the mixer's 2 fsc product (PAL
 * 8.87 MHz) back onto the colour. */
static inline int rk_mixer_half(void) { return g_decode_width > 1024; }
/* At Standard 960, mix at full width and reject 2 fsc BEFORE dropping to
 * 480 columns. Only the downstream colour stages operate on pairs. */
static int g_detail960;
static inline int rk_chroma_half(void) { return rk_mixer_half() || g_detail960; }
/* Option (rk_cvbs_set_chroma_quarter), from 1280 pixels: from the mixer to the matrix the colour is
 * kept once per four pixels. rk_chroma_decimate makes the columns and is their low-pass too;
 * rk_chroma_expand makes the pairs again. */
static int g_chroma_quarter;
static inline int rk_chroma_quarter(void) { return g_chroma_quarter && g_decode_width >= 1280; }
/* columns of the filtered colour: a multiple of 8 */
static inline int rk_chroma_cols(void) { return g_decode_width >> (rk_chroma_half() + rk_chroma_quarter()); }

/* RAVEN STREAM: the continuous FM_S8 stream (rk_cvbs_feed). */
static struct {
    int on;          /* the demod runs on the stream */
    int synced;      /* a V-sync was accepted since the last unknown gap: rows may be drawn */
    int vs_miss;     /* field ends passed without an accepted V-sync */
    float click_rad; /* a phase step this large is an FM click, not video (4 MHz dev: <=1.7) */
    int declick;     /* clicks replaced by the previous discriminator value */
    /* field-granular load shed: when the decode cannot keep up with real time the daemon sets
     * behind=1; at a field boundary we then skip the whole next field's decode (sync still runs,
     * so the field clock stays aligned) and the daemon holds the last full field. Whole fields
     * only, never part of one, so the picture drops to a lower rate instead of tearing. A floor
     * of one rendered field per RK_SHED_MAX+1 keeps motion even under a lasting overload. */
    int behind;              /* daemon: decode is not keeping up with real time */
    int render;              /* decode this field (0 = sync-only, hold the last field) */
    int last_rendered;       /* the field that just finished was decoded (daemon commits it) */
    unsigned skip_run;       /* consecutive fields skipped */
    unsigned fields_skipped; /* total fields skipped (stat) */
    unsigned rendered_lines; /* active scanlines decoded in the current field */
    uint64_t vp_samp;        /* monotonic sample counter for 0.5H broad-pulse train validation */
    uint64_t last_vp_start;  /* sample index where previous >=13.5us broad pulse started */
    int      vp_armed;       /* 1 once at least one broad pulse has been seen */
    int      vp_in_broad;    /* 1 while inside the current >=13.5us broad pulse */
    /* Field parity (docs/PICTURE-PLAN.md): vp_series is where the last run of broad pulses
     * began (its first pulse). A field's first rendered row measures where it sits against them,
     * phi = (line start - vp_series) / line - row, in 1/256 line: interlaced fields alternate by
     * half a line (and by whatever the row count adds), the later one is drawn lower. */
    uint64_t vp_series;
    uint32_t par_field;
    int      par_prev, vshift, par_odd, par_seen, par_first;
    uint64_t last_edge_samp; /* monotonic sample index of latest real H-sync falling edge */
    int      last_edge_valid;
    /* #21 auto standard from the field length: the time between V-sync trains, which does not
     * depend on the line count (in stream mode an NTSC line clock wraps at 263 and never reaches
     * a PAL field end). */
    uint64_t std_vs_samp;    /* sample index of the last V-sync train start (0 = none yet) */
    int      std_cand;       /* standard the last field lengths point to */
    int      std_votes;      /* consecutive field lengths that agree with std_cand */
    /* stream sample index (vp_samp units) of the current line's first sample: the pixel stage
     * reads the line's bytes back from the fed blocks (rk_feed_bytes) */
    uint64_t line_start;
    uint64_t hist_w;          /* the stream sample index of the next fed sample */
    uint64_t hist_valid;      /* real samples from here (after a gap) */
} g_st = { .click_rad = 2.4f, .declick = 1, .render = 1, .last_rendered = 1, .par_prev = -1 };
/* Colour (cvbs_acc=1, the default): ACC, a colour killer on the burst's phase, NTSC setup. After
 * upstream tinkerglass mods/analog/view/fm_cvbs_demod.c (7c6f29f, AGPL-3.0-or-later, Zuim and
 * contributors; it credits FelipeCris, LAP87/OpenDJI PR #6, for the ACC): the FM link leaves the
 * burst anywhere from ~0.4x to over nominal, so the chroma is scaled by nominal / the burst's
 * running mean, and a line is in colour when its burst agrees in phase with the line before (PAL:
 * two before) for a few lines, which noise does not, instead of only when it is near nominal.
 * Phases are compared in the frame of a free-running subcarrier at the line's stream sample
 * index: a real camera's subcarrier runs continuously. cvbs_acc=0 is the old killer (amp2 0.014..
 * 0.16), no ACC, no setup, bit for bit. */
#define RK_ACC_NOM2_NTSC 0.0160f     /* burst amp2 of a nominal (20 IRE) NTSC burst after the LPF */
#define RK_ACC_NOM2_PAL  0.0130f     /* ... and a nominal PAL one */
#define RK_ACC_MIN_REL   0.2f        /* floor, of nominal amplitude */
#ifndef RK_ACC_CAL
#define RK_ACC_CAL       1.56f       /* the chroma came out at 0.64 of its level: 75 % NTSC bars at a
                                        nominal burst now give their Cb/Cr (test_colour_*) */
#endif
#ifndef RK_ACC_CAL_PAL
#define RK_ACC_CAL_PAL   0.76f       /* PAL: 1.91 brings synthetic 75 % bars to their Cb/Cr (the pixel FIR
                                        takes more of 4.43 MHz than the burst's), but a real PAL camera
                                        was clearly oversaturated there; 40 % of it looked right on the
                                        goggles (2026-12-13, chroma_pct). test_colour_pal_* */
#endif
#define RK_ACC_COHERENT  0.8f
#define RK_ACC_HOLD      60          /* 2 per bad line, -1 per usable one: the colour goes above */
#ifdef RK_N3
static int g_acc_hold = 240;         /* N3 bench: noisy but locked burst, keep colour longer */
#else
static int g_acc_hold = RK_ACC_HOLD; /* <ipc>/acc_hold: raise on a noisy but locked burst (N3) */
#endif
void rk_cvbs_set_acc_hold(int v) { g_acc_hold = v > 0 ? v : (int)RK_ACC_HOLD; }
#define RK_ACC_ALPHA     0.25f       /* the burst flywheel: phase, of the error per line */
#define RK_ACC_BETA      0.03125f    /* ... and its turn per line (the subcarrier against our clock) */
#define RK_ACC_SETUP     0.075f      /* NTSC black above blanking, of the span */
static int g_acc_on = 1;
/* NTSC setup: -1 legacy (Sharp always, Auto adaptive), 0 off (zero-setup camera), 1 on,
 * 2 adaptive in every picture mode. <ipc>/ntsc_setup. FPV cameras on the N3 are zero-setup;
 * applying 7.5 IRE of broadcast setup crushes their near-black into solid black blotches. */
#ifdef RK_N3
static int g_setup_mode = 0;
#else
static int g_setup_mode = -1;
#endif
void rk_cvbs_set_setup_mode(int mode) { g_setup_mode = mode < 0 ? -1 : mode > 2 ? 2 : mode; }
static struct {
    struct rk_smart_color regulation; /* One ACC + adaptive chroma confidence controller. */
    int standard;                    /* 1 NTSC, 2 PAL; no state crosses a standard change. */
    /* The burst flywheel in the free-running subcarrier frame: per class (NTSC one; PAL two, the
     * +-45 deg lines) the mean burst and where it was last updated, and the turn per line. */
    float mc[2], ms[2], turn;
    uint64_t mstart[2], last;
    int mvalid[2], cls;
    unsigned field, row;
} g_acc;

/* 10 MHz reception on a receiver that also has 20 MHz (rk_smart_color_gain). */
static int g_acc_narrow;
void rk_cvbs_set_narrow(int narrow) { __atomic_store_n(&g_acc_narrow, narrow != 0, __ATOMIC_RELAXED); }

void rk_cvbs_set_acc(int on)
{
    g_acc_on = on ? 1 : 0;
    __builtin_memset(&g_acc, 0, sizeof(g_acc));
}

int rk_cvbs_acc(void)
{
    return g_acc_on;
}

/* Picture: noise-adaptive filtering (docs/PICTURE-PLAN.md). The decode thread measures the noise
 * on every line's sync tip (flat by definition: every step there is noise), relative to the video
 * span, plus the FM clicks it repairs. Once a field it turns that into the picture SNR and a level
 * 0..RK_PQ_ONE: 0 above RK_PQ_SNR_HI (nothing extra is computed), RK_PQ_ONE below RK_PQ_SNR_LO. A
 * worse signal raises the level within a few fields, a better one lowers it over about a second,
 * so it does not pump on the edge of range. The level drives a horizontal luma low-pass (the
 * Wiener trade: FM noise rises with frequency, so the noisier the signal, the lower the band that
 * still carries more picture than noise), a narrower zero-phase chroma filter and the colour,
 * which fades to grey (and is then not computed at all). Everything works on the line in hand:
 * no line or field waits for a later one. Mode 0 (sharp) decodes exactly as before. */
#ifndef RK_PQ_SNR_HI
#define RK_PQ_SNR_HI    34.0f        /* dB measured: above this, luma level 0 */
#endif
#ifndef RK_PQ_SNR_LO
#define RK_PQ_SNR_LO    18.0f        /* dB measured: below this, luma level RK_PQ_ONE */
#endif
/* Colour on its own, lower scale: the zero-phase chroma stays more picture than noise far below
 * where the luma wants its strongest filter (picture_bench: filtered colour beats grey down to
 * ~8 dB measured). Full colour above RK_PQ_COL_HI, grey below RK_PQ_COL_LO. */
#define RK_PQ_COL_HI    12.0f
#define RK_PQ_COL_LO    5.0f
#ifdef RK_N3
static float g_pq_col_lo = 12.0f;    /* N3: grey below 12 dB, fade to full at 26 dB */
static float g_pq_col_hi = 26.0f;
#else
static float g_pq_col_lo = RK_PQ_COL_LO; /* <ipc>/pq_col_lo: lower on a weak N3 signal */
static float g_pq_col_hi = RK_PQ_COL_HI; /* <ipc>/pq_col_hi: raise to grey noisy N3 colour earlier */
#endif
void rk_cvbs_set_pq_col_lo(float v) { g_pq_col_lo = v > 0.0f ? v : RK_PQ_COL_LO; }
void rk_cvbs_set_pq_col_hi(float v) { g_pq_col_hi = v > 0.0f ? v : RK_PQ_COL_HI; }
/* Noise contribution of repaired FM clicks, per click and line (span^2 units). <ipc>/pq_click_w
 * in thousandths; N3 has many clipped/impulse samples in active video, so the bench lowers it. */
#ifdef RK_N3
static float g_pq_click_w = 0.0f;    /* N3: sync-tip noise is the whole meter; declick repairs clicks */
#else
static float g_pq_click_w = 0.02f;
#endif
void rk_cvbs_set_pq_click_w(unsigned permille) { g_pq_click_w = (float)permille * 0.001f; }
/* Black pedestal lift in the picture modes, as a fraction of the video span at the maximum level
 * (<ipc>/black_lift in thousandths). Keeps noisy near-black from hard clipping to 16. */
#ifdef RK_N3
static float g_black_lift = 0.10f;
#else
static float g_black_lift = 0.0f;
#endif
void rk_cvbs_set_black_lift(unsigned permille) { g_black_lift = (float)permille * 0.001f; }
/* Chroma noise coring in YUV codes at the maximum level (<ipc>/pq_core, 0..40). */
#ifdef RK_N3
static int g_pq_core = 2;
#else
static int g_pq_core = 0;
#endif
void rk_cvbs_set_pq_core(unsigned codes) { g_pq_core = (int)(codes > 40u ? 40u : codes); }
#define RK_PQ_MIN_LINES 16u          /* lines a field needs for an estimate */
static int g_pq_mode = 1, g_pq_force = -1;
static struct {
    float acc;                       /* sum of the lines' noise / span^2 this field */
    unsigned lines, clicks;
    uint32_t field;
    int seen;
    int level, colour, snr_cdb;      /* published (relaxed atomics: the status reads them) */
    unsigned last_clicks;
    /* the level after each finished field (src): field F is decoded at the newest one from F - 1
     * or before; the first line of F finishes F - 1 itself once every line before it is decoded
     * (rk_lq_decode), so it is final before any line of F is, however many workers run */
    struct { uint32_t src; int level; } hist[8];
    unsigned nhist;
} g_pq;

void rk_cvbs_set_picture(int mode)
{
    g_pq_mode = mode < 0 || mode > 2 ? 1 : mode;
    __builtin_memset(&g_pq, 0, sizeof(g_pq));
}

int rk_cvbs_picture(void) { return g_pq_mode; }
void rk_cvbs_force_level(int level) { g_pq_force = level > RK_PQ_ONE ? RK_PQ_ONE : level; }
int rk_cvbs_pq_level(void) { return __atomic_load_n(&g_pq.level, __ATOMIC_RELAXED); }
int rk_cvbs_pq_snr_cdb(void) { return __atomic_load_n(&g_pq.snr_cdb, __ATOMIC_RELAXED); }
unsigned rk_cvbs_pq_clicks(void) { return __atomic_load_n(&g_pq.last_clicks, __ATOMIC_RELAXED); }

/* 10 log10(x) for x > 0, within ~0.05 dB (no libm in the daemon) */
static float rk_pq_db(float x)
{
    union { float f; uint32_t u; } v = { x };
    const float e = (float)((int)(v.u >> 23 & 255u) - 127);
    v.u = (v.u & 0x007fffffu) | 0x3f800000u;             /* mantissa in [1, 2) */
    const float m = v.f - 1.0f;
    const float l2 = e + m * (1.4425f + m * (-0.7090f + m * (0.4128f + m * -0.1466f)));
    return 3.0103f * l2;
}

/* One step of a level towards its target: worse within ~3 fields, better over ~1 s, and a dead
 * band so it holds still on a steady signal. */
static int rk_pq_step(int level, float snr, float hi, float lo)
{
    if (hi <= lo + 0.1f) hi = lo + 0.1f;
    int target = (int)((hi - snr) * (float)RK_PQ_ONE / (hi - lo));
    if (target < 0) target = 0;
    if (target > RK_PQ_ONE) target = RK_PQ_ONE;
    if (target > level) return level + (target - level + 1) / 2;
    if (target < level - 8) {
        const int down = (level - target + 31) / 32;
        return level - (down > 2 ? down : 2);
    }
    return level;
}

/* At a field boundary (decode thread): the last field's SNR and the levels the next one gets. */
static void rk_pq_field(uint32_t field)
{
    if (g_pq.seen && field == g_pq.field) return;
    if (g_pq.seen && g_pq.lines >= RK_PQ_MIN_LINES) {
        const float n = (float)g_pq.lines;
        const float noise = g_pq.acc / n + g_pq_click_w * (float)g_pq.clicks / n;
        const float snr = noise > 1e-12f ? -rk_pq_db(noise) : 99.0f;
        __atomic_store_n(&g_pq.snr_cdb, (int)(snr * 100.0f), __ATOMIC_RELAXED);
        __atomic_store_n(&g_pq.level, rk_pq_step(g_pq.level, snr, RK_PQ_SNR_HI, RK_PQ_SNR_LO), __ATOMIC_RELAXED);
        __atomic_store_n(&g_pq.colour, rk_pq_step(g_pq.colour, snr, g_pq_col_hi, g_pq_col_lo), __ATOMIC_RELAXED);
        __atomic_store_n(&g_pq.last_clicks, g_pq.clicks, __ATOMIC_RELAXED);
        const unsigned h = g_pq.nhist;
        __atomic_store_n(&g_pq.hist[h % 8u].level, g_pq.level, __ATOMIC_RELAXED);
        __atomic_store_n(&g_pq.hist[h % 8u].src, g_pq.field, __ATOMIC_RELAXED);
        __atomic_store_n(&g_pq.nhist, h + 1u, __ATOMIC_RELEASE);
    }
    g_pq.acc = 0.0f;
    g_pq.lines = g_pq.clicks = 0;
    g_pq.field = field;
    g_pq.seen = 1;
}

/* The level a line of this field is decoded with (Auto: from the fields before it). */
static int rk_pq_level_for(uint32_t field)
{
    if (g_pq_mode == 0) return 0;
    if (g_pq_mode == 2) return RK_PQ_ONE;
    if (g_pq_force >= 0) return g_pq_force;
    const unsigned n = __atomic_load_n(&g_pq.nhist, __ATOMIC_ACQUIRE);
    for (unsigned i = 0; i < n && i < 8u; i++) {
        const unsigned h = (n - 1u - i) % 8u;
        if ((int32_t)(field - __atomic_load_n(&g_pq.hist[h].src, __ATOMIC_RELAXED)) >= 1)
            return __atomic_load_n(&g_pq.hist[h].level, __ATOMIC_RELAXED);
    }
    return 0;
}

/* Horizontal luma low-pass, per level step: symmetric 7 taps (Q14, sum 16384) on active pixels
 * (rates below for the 640 default). Gaussian, sigma 0.30 .. 1.10 pixels: -3 dB from ~5.4 down to ~1.5 MHz. */
#define RK_PQ_STEPS 8
static int16_t g_pq_taps[RK_PQ_STEPS + 1][4];

static void rk_pq_tables(void)
{
    if (g_pq_taps[1][0]) return;
    for (int k = 1; k <= RK_PQ_STEPS; k++) {
        const float sg = 0.20f + 0.1125f * (float)k;
        float w[4], sum = 0.0f;
        for (int t = 0; t < 4; t++) {
            /* exp(-t^2 / 2 sg^2) without libm: (1 + x/64)^64 */
            float x = -(float)(t * t) / (2.0f * sg * sg), e = 1.0f + x / 64.0f;
            if (e < 0.0f) e = 0.0f;
            for (int i = 0; i < 6; i++) e *= e;
            w[t] = e;
            sum += t ? 2.0f * e : e;
        }
        int32_t total = 0;
        for (int t = 1; t < 4; t++) {
            g_pq_taps[k][t] = (int16_t)(int)(w[t] / sum * 16384.0f + 0.5f);
            total += 2 * g_pq_taps[k][t];
        }
        g_pq_taps[k][0] = (int16_t)(16384 - total);
    }
}

static void rk_pq_luma(int16_t *ycol, int level)
{
    const int k = (level * RK_PQ_STEPS + RK_PQ_ONE / 2) / RK_PQ_ONE;
    if (k <= 0) return;
    rk_pq_tables();
    const int32_t t0 = g_pq_taps[k][0], t1 = g_pq_taps[k][1], t2 = g_pq_taps[k][2], t3 = g_pq_taps[k][3];
    const unsigned pairs = rk_decode_luma_pairs((int16_t)t2, (int16_t)t3);
#if RK_NEON
    /* In place, two vectors a round: the neighbours are cut from four vectors in registers, so each
     * sample is loaded once and the line needs no copy. The ends repeat the edge pixel. The number
     * of pairs is a constant per line: a zero coefficient costs nothing. */
#define RK_LUMA_PAIR(N, T) do { \
        const int16x8_t m0 = vextq_s16(before, c0, 8 - (N)), p0 = vextq_s16(c0, c1, N); \
        const int16x8_t m1 = vextq_s16(c0, c1, 8 - (N)), p1 = vextq_s16(c1, next, N); \
        a0 = vmlal_n_s16(a0, vget_low_s16(m0), (int16_t)(T)); a1 = vmlal_high_n_s16(a1, m0, (int16_t)(T)); \
        a2 = vmlal_n_s16(a2, vget_low_s16(m1), (int16_t)(T)); a3 = vmlal_high_n_s16(a3, m1, (int16_t)(T)); \
        a0 = vmlal_n_s16(a0, vget_low_s16(p0), (int16_t)(T)); a1 = vmlal_high_n_s16(a1, p0, (int16_t)(T)); \
        a2 = vmlal_n_s16(a2, vget_low_s16(p1), (int16_t)(T)); a3 = vmlal_high_n_s16(a3, p1, (int16_t)(T)); \
    } while (0)
#define RK_LUMA_KERNEL(PAIRS) do { \
        for (int x = 0; x < width; x += 16) { \
            const int16x8_t c1 = vld1q_s16(ycol + x + 8); \
            const int16x8_t next = x + 16 < width ? vld1q_s16(ycol + x + 16) : last; \
            int32x4_t a0 = vmull_n_s16(vget_low_s16(c0), (int16_t)t0), a1 = vmull_high_n_s16(c0, (int16_t)t0); \
            int32x4_t a2 = vmull_n_s16(vget_low_s16(c1), (int16_t)t0), a3 = vmull_high_n_s16(c1, (int16_t)t0); \
            RK_LUMA_PAIR(1, t1); \
            if ((PAIRS) >= 2) RK_LUMA_PAIR(2, t2); \
            if ((PAIRS) >= 3) RK_LUMA_PAIR(3, t3); \
            vst1q_s16(ycol + x, vrshrn_high_n_s32(vrshrn_n_s32(a0, 14), a1, 14)); \
            vst1q_s16(ycol + x + 8, vrshrn_high_n_s32(vrshrn_n_s32(a2, 14), a3, 14)); \
            before = c1; \
            c0 = next; \
        } \
    } while (0)
    const int width = g_decode_width;             /* a multiple of 16 */
    const int16x8_t last = vdupq_n_s16(ycol[width - 1]);
    int16x8_t before = vdupq_n_s16(ycol[0]), c0 = vld1q_s16(ycol);
    if (pairs == 1u) RK_LUMA_KERNEL(1);
    else if (pairs == 2u) RK_LUMA_KERNEL(2);
    else RK_LUMA_KERNEL(3);
#undef RK_LUMA_PAIR
#undef RK_LUMA_KERNEL
#else
    int16_t src[RK_FIELD_MAX_WIDTH + 6];          /* the line with its edges repeated */
    __builtin_memcpy(src + 3, ycol, g_decode_width * sizeof(int16_t));
    src[0] = src[1] = src[2] = ycol[0];
    src[g_decode_width + 3] = src[g_decode_width + 4] = src[g_decode_width + 5] = ycol[g_decode_width - 1];
    const int16_t *s = src + 3;
    for (int x = 0; x < g_decode_width; x++) {
        int32_t a = t0 * s[x] + t1 * (s[x - 1] + s[x + 1]);
        if (pairs >= 2u) a += t2 * (s[x - 2] + s[x + 2]);
        if (pairs >= 3u) a += t3 * (s[x - 3] + s[x + 3]);
        ycol[x] = (int16_t)((a + 8192) >> 14);
    }
#endif
}

/* Colour strength (Q8) for this line: rescue is grey, sharp and a clean signal full colour. */
static inline int rk_pq_sat(void)
{
    if (g_pq_mode == 0) return 256;
    if (g_pq_mode == 2) return 0;
    return RK_PQ_ONE - g_pq.colour;
}

/* Colour level in percent of the calibrated one (cvbs_acc=1 only): 100 by default */
#ifdef RK_N3
static float g_chroma = 1.00f;       /* N3: full chroma; <ipc>/chroma_pct can trim if wanted */
#else
static float g_chroma = 1.0f;
#endif

void rk_cvbs_set_chroma_pct(unsigned pct)
{
    if (pct < 10u) pct = 10u;
    if (pct > 300u) pct = 300u;
    g_chroma = (float)pct * 0.01f;
}

unsigned rk_cvbs_chroma_pct(void)
{
    return (unsigned)(g_chroma * 100.0f + 0.5f);
}

static inline float fast_sinf(float x);
static inline float fast_cosf(float x);

/* The burst (line frame: amplitude a e^{j(w start + phi)} = acc_c - j acc_s) of the line starting at
 * stream sample `start`: colour or not; *gain is the ACC factor. On colour, *acc_c / *acc_s become
 * the burst to demodulate with: the flywheel's (below), not the line's own.
 *
 * docs/PICTURE-PLAN.md, "Colour killer": a line's own burst is 2.5 us (38 samples, 7.4 codes): one
 * noise burst or near-click on it moves it by up to twice its size. Judging every line against the
 * line before (-2 votes a miss, both lines miss) turned short runs of lines grey and gave single
 * lines a wrong hue. Now a flywheel predicts each line's burst from the mean of the lines before
 * (phase and its turn per line, a second-order loop); a burst that agrees with it updates it, one
 * that does not is ignored, and every line demodulates with the flywheel's burst: no grey or
 * wrong-hue line on a bad burst, and the hue no longer wobbles with the sampling phase of the
 * 8.95-cycle window. The colour goes after RK_ACC_HOLD lines without a usable burst. */
static int rk_acc_burst(float *acc_c, float *acc_s, float amp2, uint64_t start, int is_pal, float fs,
                        float fsc, int line_len, float *gain, unsigned field, unsigned row)
{
    /* e^{-j w start}, w start taken modulo one subcarrier cycle in double (start < 2^40) */
    const double cyc = (double)start * ((double)fsc / (double)fs);
    const float ph = (float)(cyc - (double)(uint64_t)cyc) * 6.28318530717958647692f;
    const float cr = fast_cosf(ph), sr = fast_sinf(ph);
    const float ar = *acc_c * cr - *acc_s * sr;      /* (acc_c - j acc_s) e^{-j ph} */
    const float ai = -*acc_s * cr - *acc_c * sr;
    if (line_len <= 0) return 0;
    int standard = is_pal ? 2 : 1;
    if (g_acc.standard != standard) {
        __builtin_memset(&g_acc, 0, sizeof(g_acc));
        g_acc.standard = standard;
    }

    /* the line's class: PAL lines alternate, a gap of more than two lines loses track */
    const uint64_t d = start > g_acc.last ? start - g_acc.last : 0u;
    const uint64_t k1 = (d + (uint64_t)line_len / 2u) / (uint64_t)line_len;
    const int follows = g_acc.last && k1 >= 1u && k1 <= 2u &&
                        d + (uint64_t)line_len / 16u > k1 * (uint64_t)line_len &&
                        d < k1 * (uint64_t)line_len + (uint64_t)line_len / 16u;
    int field_blank = 0;
    int short_gap = 0;
    if (!follows) {
        /* Normal vertical blank has no burst observations (NTSC ~23 lines).
         * Keep amplitude/confidence across a bounded, consecutive field
         * boundary; PAL must reacquire line class, NTSC can predict phase.
         * Also keep locked ACC across a short mid-field gap (<= 40 lines)
         * while resetting the phase predictor so the next valid burst resumes
         * colour immediately instead of rendering an 8-line grey strip. A real
         * long gap, skipped field or standard change still resets completely. */
        const unsigned height = is_pal ? 288u : 240u;
        field_blank = g_acc.last && rk_smart_color_field_blank(g_acc.field, g_acc.row,
                                        field, row, height, k1);
        short_gap = !field_blank && g_acc.last && g_acc.regulation.locked &&
                    rk_smart_color_short_gap(g_acc.field, g_acc.row, field, row, height, k1);
        if (g_acc.last && !field_blank && !short_gap) {
            __builtin_memset(&g_acc, 0, sizeof(g_acc));
            g_acc.standard = standard;
        }
        /* NTSC burst runs continuously through a normal vertical blank.
         * Retain its phasor/turn so a bad first burst cannot seed bad hue.
         * PAL's alternating class and short mid-field gaps re-seed cleanly. */
        if (!field_blank || is_pal) {
            g_acc.mvalid[0] = g_acc.mvalid[1] = 0;
            g_acc.turn = 0.0f;
        }
        g_acc.cls = 0;
    } else if (is_pal) {
        g_acc.cls ^= (int)(k1 & 1u);
    }
    g_acc.last = start;
    g_acc.field = field; g_acc.row = row;
    const int c = is_pal ? g_acc.cls : 0;

    /* the flywheel's burst for this line */
    float pr = 0.0f, pi = 0.0f;
    int k = 0;
    if (g_acc.mvalid[c] && start > g_acc.mstart[c]) {
        k = (int)((start - g_acc.mstart[c] + (uint64_t)line_len / 2u) / (uint64_t)line_len);
        if (k >= 1 && k <= g_acc_hold + 4) {
            const float t = g_acc.turn * (float)k, tc = fast_cosf(t), ts = fast_sinf(t);
            pr = g_acc.mc[c] * tc - g_acc.ms[c] * ts;
            pi = g_acc.mc[c] * ts + g_acc.ms[c] * tc;
        } else {
            k = 0;
        }
    }

    const float nom2 = is_pal ? RK_ACC_NOM2_PAL : RK_ACC_NOM2_NTSC;
    const int plausible = amp2 > RK_ACC_MIN_REL * RK_ACC_MIN_REL * nom2 && amp2 < 6.0f * nom2;
    int usable = plausible;
    if (plausible && k) {
        const float sr2 = ar + pr, si2 = ai + pi;
        const float coh = (sr2 * sr2 + si2 * si2) / (2.0f * (amp2 + pr * pr + pi * pi) + 1e-20f);
        usable = coh >= RK_ACC_COHERENT;
    }
    /* At a normal NTSC blank, use the previous phasor to validate a new
     * seed rather than carry a long extrapolation into the next field.
     * If the first burst is corrupt, keep the predictor until valid evidence. */
    if (field_blank && !is_pal && usable) {
        k = 0;
        g_acc.turn = 0.0f;
    }
    const int was_locked = g_acc.regulation.locked;
    g_acc.regulation.narrow = !__atomic_load_n(&g_acc_narrow, __ATOMIC_RELAXED) ? RK_SC_WIDE
                              : is_pal ? RK_SC_NARROW_PAL : RK_SC_NARROW_NTSC;
    const int colour_locked = rk_smart_color_update(&g_acc.regulation, usable, amp2, nom2, (unsigned)g_acc_hold);
    if (!was_locked && !usable) {
        /* Reacquire phase while the shared confidence controller remains muted. */
        g_acc.turn = 0.0f;
        if (plausible) {
            g_acc.mc[c] = ar;
            g_acc.ms[c] = ai;
            g_acc.mstart[c] = start;
            g_acc.mvalid[c] = 1;
        }
        return 0;
    }
    if (usable) {
        if (k) {
            /* the phase error (sin of it), per line elapsed, turns the loop */
            const float m2 = (pr * pr + pi * pi) * amp2;
            float e = m2 > 1e-24f ? (ai * pr - ar * pi) : 0.0f;
            if (m2 > 1e-24f) {
                float n = m2;
                for (int it = 0; it < 5; it++) n = 0.5f * (n + m2 / (n + 1e-30f));
                e /= n;
            }
            g_acc.turn += RK_ACC_BETA * e / (float)k;
            g_acc.mc[c] = pr + RK_ACC_ALPHA * (ar - pr);
            g_acc.ms[c] = pi + RK_ACC_ALPHA * (ai - pi);
        } else {
            g_acc.mc[c] = ar;
            g_acc.ms[c] = ai;
        }
        g_acc.mstart[c] = start;
        g_acc.mvalid[c] = 1;
    } else if (was_locked && !colour_locked) {
        g_acc.mvalid[0] = g_acc.mvalid[1] = 0;
        g_acc.turn = 0.0f;
        return 0;
    }
    if (!colour_locked || !g_acc.mvalid[c]) return 0;

    /* demodulate with the flywheel's burst: updated on a usable line, predicted on a bad one */
    float fr = g_acc.mc[c], fi = g_acc.ms[c];
    if (!usable) {
        if (!k) return 0;
        fr = pr;
        fi = pi;
    }
    *acc_c = fr * cr - fi * sr;                      /* back to the line frame */
    *acc_s = -(fr * sr + fi * cr);

    /* A single adaptive controller owns both ACC gain and the colour fade. */
    *gain = rk_smart_color_strength(&g_acc.regulation);
    return 1;
}
/* PAL V-switch. A PAL burst sits at 180 deg +- 45 deg from U, the sign following the line's V
 * phase, so it turns +-90 deg from one line to the next in the free-running subcarrier frame.
 * Returns 1 on a line whose V is inverted (burst at 225 deg): from the turn against the line
 * before when that turn is clear, else by line parity from the last line seen. */
static struct {
    float c, s;
    uint64_t start;
    int valid, sw;
} g_pal;

static int rk_pal_switch(float acc_c, float acc_s, uint64_t start, float fs, float fsc, int line_len)
{
    const double cyc = (double)start * ((double)fsc / (double)fs);
    const float ph = (float)(cyc - (double)(uint64_t)cyc) * 6.28318530717958647692f;
    const float cr = fast_cosf(ph), sr = fast_sinf(ph);
    const float ar = acc_c * cr - acc_s * sr, ai = -acc_s * cr - acc_c * sr;
    int sw = 0;
    if (g_pal.valid && start > g_pal.start && line_len > 0) {
        const uint64_t d = start - g_pal.start;
        const uint64_t lines = (d + (uint64_t)line_len / 2u) / (uint64_t)line_len;
        sw = g_pal.sw ^ (int)(lines & 1u);
        if (lines == 1u) {
            /* Im(this x conj(previous)): +-|a||b| at a clean 90 deg turn */
            const float cross = ai * g_pal.c - ar * g_pal.s;
            const float mag2 = (ar * ar + ai * ai) * (g_pal.c * g_pal.c + g_pal.s * g_pal.s);
            if (cross * cross > 0.25f * mag2) sw = cross > 0.0f;
        }
    }
    g_pal.c = ar; g_pal.s = ai; g_pal.start = start; g_pal.valid = 1; g_pal.sw = sw;
    return sw;
}

#define RK_SHED_MAX 2u       /* skip at most this many fields in a row (floor ~1/3 of fields), unless
                              * the lines still to be drawn pile up (load 2) */

/* decide render/skip for the NEXT field at a real field boundary (not for gap-ended fields) */
static inline void rk_field_shed(void)
{
    g_st.last_rendered = g_st.render;
    g_st.rendered_lines = 0;
    if (!g_st.behind || (g_st.behind < 2 && g_st.skip_run >= RK_SHED_MAX)) {
        g_st.render = 1;
        g_st.skip_run = 0;
    } else {
        g_st.render = 0;
        g_st.skip_run++;
        g_st.fields_skipped++;
    }
}

/* RAVEN PROF: time per stream stage (rk_cvbs_prof_take), in counter ticks */
static uint64_t g_prof[RK_CVBS_PROF_COUNT];

static void rk_prof_add(enum rk_cvbs_prof_stage stage, uint64_t ticks)
{
    /* the decode workers share a stage; status readers only sample the totals */
    __atomic_fetch_add(&g_prof[stage], ticks, __ATOMIC_RELAXED);
}

static inline uint64_t rk_tick(void)
{
#if defined(__aarch64__)
    uint64_t v;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v));
    return v;
#elif defined(__x86_64__)
    return __builtin_ia32_rdtsc();
#else
    return 0;
#endif
}

void rk_cvbs_prof_take(uint64_t out[RK_CVBS_PROF_COUNT], uint64_t *hz)
{
    static uint64_t last[RK_CVBS_PROF_COUNT];
    for (int i = 0; i < RK_CVBS_PROF_COUNT; i++) {
        uint64_t total = __atomic_load_n(&g_prof[i], __ATOMIC_RELAXED);
        out[i] = total - last[i];
        last[i] = total;
    }
#if defined(__aarch64__)
    uint64_t f;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    *hz = f;
#else
    *hz = 0;
#endif
}

#define PI_F          3.14159265358979323846f
#define TWO_PI_F      6.28318530717958647692f
#define INV_TWO_PI_F  0.15915494309189533577f
#define HALF_PI_F     1.57079632679489661923f

/* O(1) fast sin/cos approximation via Bhaskara/parabolic polynomial for chroma LO */
static inline float fast_sinf(float x)
{
    /* O(1) wrap to [-pi, pi] */
    float k = (float)(int)(x * INV_TWO_PI_F + (x >= 0.0f ? 0.5f : -0.5f));
    x -= k * TWO_PI_F;
    const float B = 4.0f / PI_F;
    const float C = -4.0f / (PI_F * PI_F);
    float y = B * x + C * x * (x < 0.0f ? -x : x);
    return 0.225f * (y * (y < 0.0f ? -y : y) - y) + y;
}

static inline float fast_cosf(float x)
{
    return fast_sinf(x + HALF_PI_F);
}

void fm_cvbs_init(fm_cvbs_demod_t *d, uint32_t sample_rate_hz, int enable_color)
{
    uint8_t *p = (uint8_t *)d;
    for (uint32_t i = 0; i < sizeof(*d); i++) p[i] = 0;

    if (sample_rate_hz == 0) sample_rate_hz = 15360000u;
    d->sample_rate_hz = sample_rate_hz;
    d->enable_color   = enable_color;
    d->force_std      = CVBS_STD_AUTO;
    d->detected_std   = CVBS_STD_NTSC;
    d->out_h          = 240;

    /* Nominal NTSC line period = 63.5555 us */
    d->nom_line_samples = (float)sample_rate_hz / 15734.2657f;

    /* 1-pole baseband LPF around ~5.5 MHz (or 0.38 * fs for lower rates) */
    float fc = (float)sample_rate_hz * 0.36f;
    if (fc > 5600000.0f) fc = 5600000.0f;
    float rc = 1.0f / (TWO_PI_F * fc);
    float dt = 1.0f / (float)sample_rate_hz;
    d->lpf_alpha = dt / (rc + dt);

    /* Dedicated ~450 kHz LM1881-style sync-separator LPF (crushes FM noise clicks!) */
    float rc_s = 1.0f / (TWO_PI_F * 450000.0f);
    d->sync_lpf_alpha = dt / (rc_s + dt);

    d->sync_level  = -1.0f;
    d->white_level =  1.0f;
    d->level_init  =  0.0f;
    d->line_pos    =  0.0f;
    d->cur_line    =  0;
}

/* Render one completed scanline into d->fb (packed YUV), or with an NV12 target
 * (rk_cvbs_set_nv12_target) straight into the target's NV12 rows (d->fb is not written).
 *
 * #6/#11 decode thread: a line is decoded in two parts. rk_line_begin_at runs on the sync thread:
 * the per-line sync-tip and back-porch levels, which also steer the sync threshold the sync loop
 * uses next (d->sync_thr_locked), so they must stay in line order with the sync loop. It records
 * everything the rest needs (where its samples are, the levels, the sink's view of the demod).
 * rk_line_front / rk_line_back (chroma, pixels, the sink) needs only that record and may run later on another
 * thread (rk_cvbs_decode_async). Inline and queued decoding give the same rows bit for bit. */
static void (*g_line_sink)(const struct rk_cvbs_line *l);
static int (*g_nv12_target)(const struct rk_cvbs_line *l, uint8_t **y, uint8_t **uv);

void rk_cvbs_set_line_sink(void (*sink)(const struct rk_cvbs_line *l))
{
    g_line_sink = sink;
}

void rk_cvbs_set_nv12_target(int (*target)(const struct rk_cvbs_line *l, uint8_t **y, uint8_t **uv))
{
    g_nv12_target = target;
    if (!target) { g_decode_width = CVBS_OUT_W; g_detail960 = 0; }
}

unsigned rk_cvbs_set_width(unsigned width)
{
    if (!g_nv12_target || (width != 704 && width != 720 && width != 768 && width != 800 &&
        width != 960 && width != 1024 && width != 1152 && width != 1280 && width != 1440 && width != 1600))
        width = CVBS_OUT_W;
    g_detail960 = 0;
    g_decode_width = (int)width;
    return width;
}

unsigned rk_cvbs_set_detail960(int on)
{
    g_detail960 = on && g_decode_width == 960;
    return (unsigned)rk_chroma_cols();
}

void rk_cvbs_set_chroma_quarter(int on)
{
    g_chroma_quarter = on != 0;
}

/* Phase B: native NV12 rows. The decoder writes each pixel's luma straight into the row the
 * target gave it and each horizontal chroma pair (rounded mean of two pixels) into the field's
 * NV12 chroma row row / 2. An even row keeps its chroma pairs in a one-row history; the odd row
 * of the same field writes the rounded mean of that history and its own pairs (the same numbers
 * the packed fb path gave after the sink's vertical average). A row whose partner row is missing
 * in this field writes its own pairs alone. Only the decode thread (or the sync thread in mode
 * 0, never both) touches the history. */
static uint8_t g_uv_hist[RK_FIELD_MAX_WIDTH];
static struct { int row; uint32_t field; unsigned out_h; } g_uv_tag = { -1, 0, 0 };

struct rk_nv12_out {
    uint8_t *y, *uv, *hist;     /* hist: even row stores into it, odd row reads it (or 0) */
    int top;                    /* odd row with its even partner in g_uv_hist */
    uint32_t cb, cr;            /* the even pixel of the current pair */
};

/* Set up o for row r; returns 0 when the line has no destination (its pixels are skipped). */
static int rk_nv12_begin(struct rk_nv12_out *o, const struct rk_cvbs_line *v, uint8_t *y, uint8_t *uv)
{
    if (!y || !uv) {
        g_uv_tag.row = -1;
        return 0;
    }
    o->y = y;
    o->uv = uv;
    o->top = 0;
    o->hist = 0;
    o->cb = o->cr = 128u;
    if (!(v->row & 1u)) {
        o->hist = g_uv_hist;
        g_uv_tag.row = (int)v->row;
        g_uv_tag.field = v->frames_completed;
        g_uv_tag.out_h = v->out_h;
    } else if (g_uv_tag.row == (int)v->row - 1 && g_uv_tag.field == v->frames_completed &&
               g_uv_tag.out_h == v->out_h) {
        o->hist = g_uv_hist;
        o->top = 1;
        g_uv_tag.row = -1;
    } else {
        g_uv_tag.row = -1;
    }
    return 1;
}

/* A line as the sync stage hands it on. The pixel stage reads the line's FM_S8 bytes back from
 * the fed blocks at [start, start + line_len), so the record is only this descriptor. */
struct rk_line_rec {
    struct rk_cvbs_line v;         /* the sink's view, as the sync thread had it */
    uint32_t sample_rate_hz;
    int is_pal, line_len, enable_color, bp_s0, bp_s1;
    float blank_avg, inv_video_span;
    uint64_t start;                /* stream sample index of the line's first sample */
    int delay;                     /* the line starts this many 1/16 samples before `start` (0..15) */
    uint64_t valid;                /* real samples from here (after a gap) */
    int invert;                    /* the FM sign */
    float glob_span, sync_level, white_level;   /* the envelope when the line ended */
    int marker;                    /* 1: not a line, a field end (fe) */
    struct rk_cvbs_field_end fe;
};

#define RK_LQ_N 768u               /* queued lines: ~49 ms, or some three drawn fields */
static struct {
    struct rk_line_rec rec[RK_LQ_N];
    uint32_t w, r;                 /* lines queued / decoded (free-running) */
    uint32_t claim;                /* lines a worker has taken (mode 2) */
    uint32_t bfield;               /* the field of the last line decoded (bseen: there was one) */
    int bseen;
    int workers;                   /* decode workers started (each has its g_front) */
    int mode;                      /* 0 at once, 1 queued (caller drains), 2 queued + worker threads */
    int waiting_r, waiting_w;      /* threads asleep on r (drain, full, a line's turn) / w (idle) */
    /* the decode rate (rk_cvbs_decode_backlog_us): the time from one decoded line to the next
     * while more were queued, an average over ~16 lines (ns, 0 not measured yet) */
    uint64_t done_us;
    int done_busy;
    uint32_t line_ns;
    uint32_t cancel_to;            /* lines < cancel_to (signed diff) are skipped when cancel_on */
    int cancel_on;
    int nonblocking;               /* live mode: omit pixel jobs instead of blocking sync */
    uint32_t cancelled_lines;      /* total obsolete pixel lines skipped by rk_cvbs_decode_cancel */
    uint32_t omitted_lines;        /* pixel lines omitted by non-blocking sync admission */
    void (*wait)(uint32_t *word, uint32_t seen);
    void (*wake)(uint32_t *word);
    fm_cvbs_demod_t *d;
} g_lq;
static struct rk_line_rec g_line_now;   /* the at-once record */
static void (*g_field_end)(const struct rk_cvbs_field_end *f);
static uint64_t g_field_tag;
void rk_cvbs_set_field_end(void (*field_end)(const struct rk_cvbs_field_end *f)) { g_field_end = field_end; }
void rk_cvbs_set_field_tag(uint64_t tag) { g_field_tag = tag; }
int rk_cvbs_field_async(void) { return g_field_end && __atomic_load_n(&g_lq.mode, __ATOMIC_SEQ_CST) == 2; }

/* ---- Phase C: the fixed-point pixel stage ----
 *
 * The sync stage does not copy a line's samples: a line record is only a descriptor (start,
 * length, levels) and the FM_S8 bytes stay in the caller's blocks (rk_cvbs_feed).
 * rk_line_front reads the bytes back, declicks and
 * low-passes them in fixed point (radians in Q12, the same 1-pole video filter, started
 * RK_FX_WARM samples early: its memory is 0.31^n, so 16 samples reproduce the running filter),
 * measures the burst and decodes the active pixels with the float path's sample positions and
 * filters in integer arithmetic. They equalled the float path (removed in C4) within rounding;
 * integer only, so NEON and plain-C builds give the same bytes. */
#define RK_FX_WARM   16u
#define RK_FX_TAPS   8                     /* the NEON FIR in rk_fx_fir is unrolled for 8 */
#define RK_FX_BURST  256                   /* burst samples tabulated (cb1 at 15.36 MS/s: 119) */

static inline int32_t rk_fx_round(float v) { return (int32_t)(v + (v < 0.0f ? -0.5f : 0.5f)); }

static struct {
    uint32_t fs;
    int pal, width;
    float cr;                              /* click radius the click table was made for */
    float last;                            /* the last pixel's position: the line must reach it */
    int16_t i0[RK_FIELD_MAX_WIDTH], ip[RK_FIELD_MAX_WIDTH], in[RK_FIELD_MAX_WIDTH];
    int16_t f0[RK_FIELD_MAX_WIDTH], fp[RK_FIELD_MAX_WIDTH], fn[RK_FIELD_MAX_WIDTH];   /* Q15 fractions */
    int16_t c[RK_FIELD_MAX_WIDTH], s[RK_FIELD_MAX_WIDTH];                     /* Q14 subcarrier at the pixel */
    int16_t bc[RK_FX_BURST], bs[RK_FX_BURST];                 /* Q14 subcarrier at sample i */
    int32_t alpha;                                            /* video LPF, Q15 */
    int32_t taps[RK_FX_TAPS];                                 /* its first taps, Q15, sum 1 */
    int16_t pole[4];                                          /* the same taps as rk_fx_lpf's factors, Q15 */
    uint8_t clk[256];
    int first_click;                                          /* smallest |code| that clicks */
} TX;

static inline int16_t rk_fx_q15(float f)
{
    int32_t v = rk_fx_round(f * 32768.0f);
    return (int16_t)(v > 32767 ? 32767 : v);
}

static inline int16_t rk_fx_q14(float f) { return (int16_t)rk_fx_round(f * 16384.0f); }

/* Pixel x's three sample positions (centre and +- half a subcarrier cycle), clamped to [lo, hi]
 * exactly as the float path does, and the subcarrier phase there. */
static void rk_fx_pixel(float fpos, float sc_half_f, float w_sc, int x, int16_t *i0, int16_t *f0,
                        int16_t *ip, int16_t *fp, int16_t *in, int16_t *fn, int16_t *c, int16_t *s)
{
    i0[x] = (int16_t)(int)fpos;
    f0[x] = rk_fx_q15(fpos - (float)(int)fpos);
    float p = fpos - sc_half_f, q = fpos + sc_half_f;
    ip[x] = (int16_t)(int)p;
    fp[x] = rk_fx_q15(p - (float)(int)p);
    in[x] = (int16_t)(int)q;
    fn[x] = rk_fx_q15(q - (float)(int)q);
    c[x] = rk_fx_q14(fast_cosf(w_sc * fpos));
    s[x] = rk_fx_q14(fast_sinf(w_sc * fpos));
}

static void rk_fx_gather_tables(void);
void rk_cvbs_decode_drain(void);
static void rk_fx_tables(const fm_cvbs_demod_t *d, uint32_t fs_hz, int is_pal);
/* Sync thread: the tables for these lines. The decode workers read them, so a change waits for
 * every queued line (decoded with the tables it was queued for). */
static void rk_fx_tables_sync(const fm_cvbs_demod_t *d, uint32_t fs_hz, int is_pal)
{
    if (TX.cr == g_st.click_rad && TX.alpha && TX.fs == fs_hz && TX.pal == is_pal && TX.width == g_decode_width) return;
    if (g_lq.mode) rk_cvbs_decode_drain();
    rk_fx_tables(d, fs_hz, is_pal);
}

static void rk_fx_tables(const fm_cvbs_demod_t *d, uint32_t fs_hz, int is_pal)
{
    const float cr = g_st.click_rad;
    if (TX.cr != cr || !TX.alpha || TX.fs != fs_hz) {
        for (int c = 0; c < 256; c++) {
            /* the float path's click test on the same float value (rk_s4_fm) */
            float v = (float)(int8_t)c * (PI_F / 127.0f);
            TX.clk[c] = (uint8_t)((v > cr) | (v < -cr));
        }
        /* the test is symmetric and grows with |code| (code -c is exactly -(c pi / 127)) */
        TX.first_click = 256;
        for (int c = 128; c >= 0; c--)
            if (TX.clk[(uint8_t)-c]) TX.first_click = c;
        TX.cr = cr;
        TX.alpha = rk_fx_round(d->lpf_alpha * 32768.0f);
        /* a (1 - a)^t, scaled so the taps sum to exactly 1.0 (DC passes unchanged) */
        float w[RK_FX_TAPS], sum = 0.0f, g = d->lpf_alpha;
        for (int t = 0; t < RK_FX_TAPS; t++) { w[t] = g; sum += g; g *= 1.0f - d->lpf_alpha; }
        int32_t total = 0;
        for (int t = 1; t < RK_FX_TAPS; t++) { TX.taps[t] = rk_fx_round(w[t] / sum * 32768.0f); total += TX.taps[t]; }
        TX.taps[0] = 32768 - total;
        const float p1 = 1.0f - d->lpf_alpha, p2 = p1 * p1;
        TX.pole[0] = rk_fx_q15(p1);
        TX.pole[1] = rk_fx_q15(p2);
        TX.pole[2] = rk_fx_q15(p2 * p2);
        TX.pole[3] = rk_fx_q15(d->lpf_alpha / sum);
    }
    if (TX.fs == fs_hz && TX.pal == is_pal && TX.width == g_decode_width) return;
    const float fs = (float)fs_hz, us_to_s = fs * 1e-6f;
    const float fsc = is_pal ? 4433618.75f : 3579545.45f;
    const float w_sc = TWO_PI_F * fsc / fs;
    const float act_start = (is_pal ? 10.6f : 9.75f) * us_to_s;
    const float act_dur = (is_pal ? 52.0f : 52.4f) * us_to_s;
    const float step = act_dur / (float)g_decode_width;
    const float sc_half_f = 0.5f * fs / fsc;
    const int sc_margin = (int)sc_half_f + 2;
    for (int x = 0; x < g_decode_width; x++) {
        float fpos = act_start + (float)x * step;
        if (fpos < (float)sc_margin) fpos = (float)sc_margin;
        rk_fx_pixel(fpos, sc_half_f, w_sc, x, TX.i0, TX.f0, TX.ip, TX.fp, TX.in, TX.fn, TX.c, TX.s);
        TX.last = fpos;
    }
    for (int i = 0; i < RK_FX_BURST; i++) {
        TX.bc[i] = rk_fx_q14(fast_cosf(w_sc * (float)i));
        TX.bs[i] = rk_fx_q14(fast_sinf(w_sc * (float)i));
    }
    TX.fs = fs_hz;
    TX.pal = is_pal;
    TX.width = g_decode_width;
    rk_fx_gather_tables();
}

static inline int32_t rk_fx_lerp(const int16_t *lb, int i, int32_t f)
{
    return lb[i] + (((lb[i + 1] - lb[i]) * f + 16384) >> 15);
}

/* The float path's BT.709 matrix (rk_video_yuv) on Q12 values times inv_span / 4096: integer
 * coefficients with the largest shift that keeps every product and sum in 32 bits. */
struct rk_fx_mat { int32_t ky, ku, kv, bu, bv, ru, rv, half; int shift; };

static void rk_fx_matrix(float inv_span, float chroma, struct rk_fx_mat *m)
{
    static const float K[7] = { 219.140625f, -29.38776f, -37.48998f, 260.53230f, 20.24660f,
                                19.89199f, 186.2118f };
    const float base = inv_span * (1.0f / 4096.0f);
    int shift = 15;
    for (; shift > 0; shift--) {
        float sc = base * (float)(1 << shift);
        int32_t k[7];
        int ok = 1;
        for (int i = 0; i < 7; i++) {
            k[i] = rk_fx_round(K[i] * (i ? chroma : 1.0f) * sc);
            if (k[i] > 32767 || k[i] < -32767) ok = 0;
        }
        /* |y| <= 2^15, |u|, |v| <= 2^17 (rk_line_decode_fx) */
        if (ok) {
            int64_t a = (int64_t)(k[0] < 0 ? -k[0] : k[0]) * 32768 +
                        ((int64_t)(k[1] < 0 ? -k[1] : k[1]) + (k[2] < 0 ? -k[2] : k[2])) * 131072;
            int64_t b = ((int64_t)(k[3] < 0 ? -k[3] : k[3]) + (k[4] < 0 ? -k[4] : k[4])) * 131072;
            int64_t c = ((int64_t)(k[5] < 0 ? -k[5] : k[5]) + (k[6] < 0 ? -k[6] : k[6])) * 131072;
            if (a < (1ll << 30) && b < (1ll << 30) && c < (1ll << 30)) {
                m->ky = k[0]; m->ku = k[1]; m->kv = k[2];
                m->bu = k[3]; m->bv = k[4]; m->ru = k[5]; m->rv = k[6];
                break;
            }
        }
    }
    if (!shift) {
        m->ky = m->ku = m->kv = m->bu = m->bv = m->ru = m->rv = 0;
    }
    m->shift = shift;
    m->half = shift ? 1 << (shift - 1) : 0;
}

static inline uint32_t rk_fx_level(int32_t acc, const struct rk_fx_mat *m, int32_t base, int32_t lo, int32_t hi)
{
    int32_t v = base + ((acc + m->half) >> m->shift);
    return (uint32_t)(v < lo ? lo : v > hi ? hi : v);
}

/* NEON gather tables (per standard): pixels 8g..8g+7 read their six samples (low and high of
 * the three positions) with one table lookup each.
 * wide 0: all six within lb[base .. base + 16), two table registers for all. Every width at
 *         15.36 MS/s: 8 pixels and a carrier period.
 * wide 1: each position has its own 16 samples (three pairs of registers): at higher rates the
 *         carrier period is longer, but 8 pixels of 1.6 samples or less still fit.
 * wide 2: each position its own 24 samples: narrow pictures at a high rate. */
static struct {
    uint32_t fs;
    int pal, ok, wide;
    int16_t base[RK_FIELD_MAX_WIDTH / 8][3];
    uint8_t idx[RK_FIELD_MAX_WIDTH / 8][6][16];
} TN;

static void rk_fx_gather_tables(void)
{
    const int16_t *const pos[3] = { TX.i0, TX.ip, TX.in };
    const int groups = g_decode_width / 8;
    TN.ok = 1;
    TN.wide = rk_mixer_half();             /* rk_fx_comb_chroma has no wide 0 for these */
    /* the narrowest window that holds every group */
    for (int g = 0; g < groups; g++) {
        const int x = 8 * g;
        const int base = TX.ip[x] < TX.i0[x] ? TX.ip[x] : TX.i0[x];
        for (int j = 0; j < 3; j++) {
            if (pos[j][x + 7] + 1 - base > 15 && !TN.wide) TN.wide = 1;
            if (pos[j][x + 7] + 1 - pos[j][x] > 15) TN.wide = 2;
        }
    }
    const int reach = TN.wide == 2 ? 24 : 16;
    for (int g = 0; g < groups; g++) {
        const int x = 8 * g;
        for (int j = 0; j < 3; j++) {
            const int base = TN.wide ? pos[j][x] : TX.ip[x] < TX.i0[x] ? TX.ip[x] : TX.i0[x];
            TN.base[g][j] = (int16_t)base;
            if (base < 0 || base + reach > 2048) TN.ok = 0;
            for (int h = 0; h < 2; h++) {
                for (int k = 0; k < 8; k++) {
                    const int e = pos[j][x + k] + h - base;
                    if (e < 0 || e >= reach) TN.ok = 0;
                    TN.idx[g][2 * j + h][2 * k] = (uint8_t)(2 * e);
                    TN.idx[g][2 * j + h][2 * k + 1] = (uint8_t)(2 * e + 1);
                }
            }
        }
    }
}

/* y = (2 raw + prev + next + 2) >> 2 (blank comes off in rk_fx_unblank), c = raw - y, where raw,
 * prev and next are the line at the pixel's three positions, each (lo + ((hi - lo) f + 2^14)
 * >> 15). The prefix uses TX's existing positions (NEON gathers); the suffix uses one clamped position.
 * When cp/cq are non-NULL, fuses chroma mixing (p = c*cos >> 14, q = c*sin >> 14) while ccol is
 * already in NEON registers, avoiding a second 1,280 B pass over ccol.
 * half (rk_mixer_half): one p, q per pixel pair, the mean of its two products.
 * small: |lb| <= 16382 on this line, so |c| fits 15 bits and (c cos + 2^13) >> 14 is one SQRDMULH. */
#define RK_FX_SMALL_PEAK 112   /* codes: 112 * 25939 / 256 * 47242 / 32768 (the FIR's L1 norm) < 16382 */
#if RK_NEON
/* Vector g's six taps: the samples either side of the pixel's three positions (this, prev, next). */
struct rk_comb_in { int16x8_t v[6]; };
struct rk_comb_out { int16x8_t ya, k; };
static inline __attribute__((always_inline)) struct rk_comb_in rk_comb_gather(const int16_t *lb, int g, const int wide)
{
    struct rk_comb_in o;
    if (wide == 2) {
        RK_UNROLL_ALL
        for (int j = 0; j < 3; j++) {
            const uint8_t *w = (const uint8_t *)(lb + TN.base[g][j]);
            const uint8x16x3_t t = { { vld1q_u8(w), vld1q_u8(w + 16), vld1q_u8(w + 32) } };
            o.v[2 * j] = vreinterpretq_s16_u8(vqtbl3q_u8(t, vld1q_u8(TN.idx[g][2 * j])));
            o.v[2 * j + 1] = vreinterpretq_s16_u8(vqtbl3q_u8(t, vld1q_u8(TN.idx[g][2 * j + 1])));
        }
    } else if (wide) {
        RK_UNROLL_ALL
        for (int j = 0; j < 3; j++) {
            const uint8_t *w = (const uint8_t *)(lb + TN.base[g][j]);
            const uint8x16x2_t t = { { vld1q_u8(w), vld1q_u8(w + 16) } };
            o.v[2 * j] = vreinterpretq_s16_u8(vqtbl2q_u8(t, vld1q_u8(TN.idx[g][2 * j])));
            o.v[2 * j + 1] = vreinterpretq_s16_u8(vqtbl2q_u8(t, vld1q_u8(TN.idx[g][2 * j + 1])));
        }
    } else {
        const uint8_t *w = (const uint8_t *)(lb + TN.base[g][0]);
        const uint8x16x2_t t = { { vld1q_u8(w), vld1q_u8(w + 16) } };
        RK_UNROLL_ALL
        for (int j = 0; j < 6; j++) o.v[j] = vreinterpretq_s16_u8(vqtbl2q_u8(t, vld1q_u8(TN.idx[g][j])));
    }
    return o;
}
static inline __attribute__((always_inline)) struct rk_comb_out rk_comb8(const struct rk_comb_in *i, int16x8_t f0,
                                                                         int16x8_t fp, int16x8_t fn)
{
    const int16x8_t raw = vaddq_s16(i->v[0], vqrdmulhq_s16(vsubq_s16(i->v[1], i->v[0]), f0));
    const int16x8_t rp = vaddq_s16(i->v[2], vqrdmulhq_s16(vsubq_s16(i->v[3], i->v[2]), fp));
    const int16x8_t rn = vaddq_s16(i->v[4], vqrdmulhq_s16(vsubq_s16(i->v[5], i->v[4]), fn));
    /* (2 raw + rp + rn + 2) >> 2 = (raw + ((rp + rn) >> 1) + 1) >> 1 (nested floors) */
    const int16x8_t ya = vrhaddq_s16(raw, vhaddq_s16(rp, rn));
    return (struct rk_comb_out){ ya, vsubq_s16(raw, ya) };
}
static inline __attribute__((always_inline)) int16x8_t rk_comb_mix(int16x8_t k, int16x8_t c, const int small)
{
    if (small) return vqrdmulhq_s16(vaddq_s16(k, k), c);
    return vqrshrn_high_n_s32(vqrshrn_n_s32(vmull_s16(vget_low_s16(k), vget_low_s16(c)), 14), vmull_high_s16(k, c), 14);
}
#endif
static inline __attribute__((always_inline)) void
rk_fx_comb_chroma_v(const int16_t *lb, const int16_t *i0, const int16_t *f0, const int16_t *ip,
                              const int16_t *fp, const int16_t *in, const int16_t *fn,
                              int prefix, const int16_t tail[8], const int16_t *cc, const int16_t *cs,
                              int16_t *ycol, int16_t *ccol, int16_t *cp, int16_t *cq,
                              const int wide, const int small, const int half)
{
    int x = 0;
    int32_t ph = 0, qh = 0;                 /* half: the even pixel's halved products */
    (void)wide; (void)small;
#if RK_NEON
    if (TN.ok && cp) {
        /* Two vectors at once, their loads first and their stores last: the gathers' and the
         * multiplies' waits then fill with the other vector's work. */
        for (int g = 0; x + 16 <= prefix; g += 2, x += 16) {
            const struct rk_comb_in a = rk_comb_gather(lb, g, wide), b = rk_comb_gather(lb, g + 1, wide);
            const int16x8_t fa = vld1q_s16(f0 + x), fb = vld1q_s16(f0 + x + 8);
            const int16x8_t pa = vld1q_s16(fp + x), pb = vld1q_s16(fp + x + 8);
            const int16x8_t na = vld1q_s16(fn + x), nb = vld1q_s16(fn + x + 8);
            const int16x8_t ca = vld1q_s16(cc + x), cb = vld1q_s16(cc + x + 8);
            const int16x8_t sa = vld1q_s16(cs + x), sb = vld1q_s16(cs + x + 8);
            const struct rk_comb_out o = rk_comb8(&a, fa, pa, na), q = rk_comb8(&b, fb, pb, nb);
            if (half) {
                /* |c|, |s| <= 2^14: each product is halved, so a pair's sum is its mean and fits */
                const int16x8_t p = vpaddq_s16(vqrdmulhq_s16(o.k, ca), vqrdmulhq_s16(q.k, cb));
                const int16x8_t t = vpaddq_s16(vqrdmulhq_s16(o.k, sa), vqrdmulhq_s16(q.k, sb));
                vst1q_s16(cp + x / 2, p);
                vst1q_s16(cq + x / 2, t);
            } else {
                const int16x8_t p0 = rk_comb_mix(o.k, ca, small), p1 = rk_comb_mix(q.k, cb, small);
                const int16x8_t q0 = rk_comb_mix(o.k, sa, small), q1 = rk_comb_mix(q.k, sb, small);
                vst1q_s16(cp + x, p0); vst1q_s16(cp + x + 8, p1);
                vst1q_s16(cq + x, q0); vst1q_s16(cq + x + 8, q1);
            }
            vst1q_s16(ycol + x, o.ya); vst1q_s16(ycol + x + 8, q.ya);
            if (ccol) { vst1q_s16(ccol + x, o.k); vst1q_s16(ccol + x + 8, q.k); }
        }
    }
    if (TN.ok) {
        for (int g = x / 8; x + 8 <= prefix; g++, x += 8) {
            const struct rk_comb_in a = rk_comb_gather(lb, g, wide);
            const struct rk_comb_out o = rk_comb8(&a, vld1q_s16(f0 + x), vld1q_s16(fp + x), vld1q_s16(fn + x));
            vst1q_s16(ycol + x, o.ya);
            if (ccol) vst1q_s16(ccol + x, o.k);
            if (!cp) continue;
            const int16x8_t c = vld1q_s16(cc + x), t = vld1q_s16(cs + x);
            if (half) {
                const int16x8_t pq = vpaddq_s16(vqrdmulhq_s16(o.k, c), vqrdmulhq_s16(o.k, t));
                vst1_s16(cp + x / 2, vget_low_s16(pq));
                vst1_s16(cq + x / 2, vget_high_s16(pq));
            } else {
                vst1q_s16(cp + x, rk_comb_mix(o.k, c, small));
                vst1q_s16(cq + x, rk_comb_mix(o.k, t, small));
            }
        }
    }
#endif
    for (; x < g_decode_width; x++) {
        const int use_tail = x >= prefix;
        int32_t raw = rk_fx_lerp(lb, use_tail ? tail[0] : i0[x], use_tail ? tail[1] : f0[x]);
        int32_t rp = rk_fx_lerp(lb, use_tail ? tail[2] : ip[x], use_tail ? tail[3] : fp[x]);
        int32_t rn = rk_fx_lerp(lb, use_tail ? tail[4] : in[x], use_tail ? tail[5] : fn[x]);
        int32_t ya = (2 * raw + rp + rn + 2) >> 2;
        int16_t k = (int16_t)(raw - ya);
        ycol[x] = (int16_t)ya;
        if (ccol) ccol[x] = k;
        if (cp && half) {
            const int32_t pk = ((int32_t)k * (use_tail ? tail[6] : cc[x]) + 16384) >> 15;
            const int32_t qk = ((int32_t)k * (use_tail ? tail[7] : cs[x]) + 16384) >> 15;
            if (x & 1) {
                cp[x / 2] = (int16_t)(ph + pk);
                cq[x / 2] = (int16_t)(qh + qk);
            }
            ph = pk;
            qh = qk;
        } else if (cp) {
            int32_t pv = ((int32_t)k * (use_tail ? tail[6] : cc[x]) + 8192) >> 14;
            int32_t qv = ((int32_t)k * (use_tail ? tail[7] : cs[x]) + 8192) >> 14;
            cp[x] = (int16_t)(pv > 32767 ? 32767 : pv < -32768 ? -32768 : pv);
            cq[x] = (int16_t)(qv > 32767 ? 32767 : qv < -32768 ? -32768 : qv);
        }
    }
}

static void rk_fx_comb_chroma(const int16_t *lb, const int16_t *i0, const int16_t *f0, const int16_t *ip,
                              const int16_t *fp, const int16_t *in, const int16_t *fn,
                              int prefix, const int16_t tail[8], const int16_t *cc, const int16_t *cs,
                              int16_t *ycol, int16_t *ccol, int16_t *cp, int16_t *cq, int small)
{
#define RK_COMB(W, S, H) rk_fx_comb_chroma_v(lb, i0, f0, ip, fp, in, fn, prefix, tail, cc, cs, ycol, ccol, cp, cq, W, S, H)
    if (rk_mixer_half()) {
        if (TN.wide == 2) RK_COMB(2, 0, 1);
        else RK_COMB(1, 0, 1);              /* these widths come with the high rates only */
    } else if (TN.wide == 2) RK_COMB(2, 0, 0);
    else if (TN.wide && small) RK_COMB(1, 1, 0);
    else if (TN.wide) RK_COMB(1, 0, 0);
    else if (small) RK_COMB(0, 1, 0);
    else RK_COMB(0, 0, 0);
#undef RK_COMB
}

/* The matrix to limited-range Y, Cb, Cr bytes (u, v 0: mono, Cb = Cr = 128). */
static void rk_fx_yuv(const int16_t *ycol, const int32_t *ucol, const int32_t *vcol,
                      const struct rk_fx_mat *m, uint8_t *y8, uint8_t *cb8, uint8_t *cr8)
{
    int x = 0;
#if RK_NEON
    const int32x4_t sh = vdupq_n_s32(-m->shift), half = vdupq_n_s32(m->half);
    const int32x4_t y16 = vdupq_n_s32(16), y235 = vdupq_n_s32(235), c128 = vdupq_n_s32(128);
    const int32x4_t c16 = vdupq_n_s32(16), c240 = vdupq_n_s32(240);
#define RK_FX_LEVEL(acc, base, lo, hi) \
    vminq_s32(hi, vmaxq_s32(lo, vaddq_s32(base, vshlq_s32(vaddq_s32(acc, half), sh))))
    for (; x + 8 <= g_decode_width; x += 8) {
        int16x8_t yy = vld1q_s16(ycol + x);
        int32x4_t al = vmull_n_s16(vget_low_s16(yy), (int16_t)m->ky), ah = vmull_high_n_s16(yy, (int16_t)m->ky);
        int32x4_t bl = vdupq_n_s32(0), bh = bl, cl = bl, ch = bl;
        if (ucol) {
            int32x4_t ul = vld1q_s32(ucol + x), uh = vld1q_s32(ucol + x + 4);
            int32x4_t vl = vld1q_s32(vcol + x), vh = vld1q_s32(vcol + x + 4);
            al = vmlaq_n_s32(vmlaq_n_s32(al, ul, m->ku), vl, m->kv);
            ah = vmlaq_n_s32(vmlaq_n_s32(ah, uh, m->ku), vh, m->kv);
            bl = vmlaq_n_s32(vmulq_n_s32(ul, m->bu), vl, m->bv);
            bh = vmlaq_n_s32(vmulq_n_s32(uh, m->bu), vh, m->bv);
            cl = vmlaq_n_s32(vmulq_n_s32(ul, m->ru), vl, m->rv);
            ch = vmlaq_n_s32(vmulq_n_s32(uh, m->ru), vh, m->rv);
        }
        uint16x8_t l = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(al, y16, y16, y235))),
                                    vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(ah, y16, y16, y235))));
        vst1_u8(y8 + x, vmovn_u16(l));
        if (ucol) {
            uint16x8_t b = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(bl, c128, c16, c240))),
                                        vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(bh, c128, c16, c240))));
            uint16x8_t c = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(cl, c128, c16, c240))),
                                        vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(ch, c128, c16, c240))));
            vst1_u8(cb8 + x, vmovn_u16(b));
            vst1_u8(cr8 + x, vmovn_u16(c));
        } else {
            vst1_u8(cb8 + x, vdup_n_u8(128));
            vst1_u8(cr8 + x, vdup_n_u8(128));
        }
    }
#undef RK_FX_LEVEL
#endif
    for (; x < g_decode_width; x++) {
        int32_t yy = ycol[x], u = ucol ? ucol[x] : 0, v = vcol ? vcol[x] : 0;
        y8[x] = (uint8_t)rk_fx_level(m->ky * yy + m->ku * u + m->kv * v, m, 16, 16, 235);
        cb8[x] = ucol ? (uint8_t)rk_fx_level(m->bu * u + m->bv * v, m, 128, 16, 240) : 128u;
        cr8[x] = ucol ? (uint8_t)rk_fx_level(m->ru * u + m->rv * v, m, 128, 16, 240) : 128u;
    }
}

/* p, q (chroma on the free-running subcarrier) onto the burst: u = p bc2 + q bs2,
 * v = +-(p bs2 - q bc2), Q12 (vneg: PAL's V the right way up).
 * |u|, |v| <= 45000 without a clamp: (p, q) is a low-passed chroma of at most 18200 (the FIR's
 * L1 norm times pi) at some phase, and (bc2, bs2) is at most 2.45 long. */
static inline int32_t rk_fx_rot_u(int32_t p, int32_t q, int32_t bc2, int32_t bs2)
{
    return (p * bc2 + q * bs2 + 2048) >> 12;
}
static inline int32_t rk_fx_rot_v(int32_t p, int32_t q, int32_t bc2, int32_t bs2, int vneg)
{
    const int32_t v = (p * bs2 - q * bc2 + 2048) >> 12;
    return vneg ? -v : v;
}
#if RK_NEON
struct rk_uv8 { int32x4_t ul, uh, vl, vh; };
/* vneg is a constant at each use, so NTSC and half of PAL's lines do not pay for the sign */
static inline __attribute__((always_inline)) struct rk_uv8 rk_fx_rot8(const int16_t *cp, const int16_t *cq,
                                                                      int16_t bc2, int16_t bs2, const int vneg)
{
    const int16x8_t p = vld1q_s16(cp), q = vld1q_s16(cq);
    struct rk_uv8 o;
    o.ul = vrshrq_n_s32(vmlal_n_s16(vmull_n_s16(vget_low_s16(p), bc2), vget_low_s16(q), bs2), 12);
    o.uh = vrshrq_n_s32(vmlal_high_n_s16(vmull_high_n_s16(p, bc2), q, bs2), 12);
    o.vl = vrshrq_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(p), bs2), vget_low_s16(q), bc2), 12);
    o.vh = vrshrq_n_s32(vmlsl_high_n_s16(vmull_high_n_s16(p, bs2), q, bc2), 12);
    if (vneg) { o.vl = vnegq_s32(o.vl); o.vh = vnegq_s32(o.vh); }
    return o;
}
#endif
/* u, v from the low-passed int16_t p, q: the burst rotation (bc2, bs2: Q12 x the gain), within +-65535
 * (|p|, |q| < 2^15 and |bc2|, |bs2| < 2^14, so each sum stays in 32 bits); vneg: V negated */
static void rk_fx_rotate(const int16_t *cp, const int16_t *cq, int32_t bc2, int32_t bs2, int vneg,
                         int32_t *ucol, int32_t *vcol)
{
    const int cols = rk_chroma_cols();
    int x = 0;
    const int32_t vs = vneg ? -1 : 1;
#if RK_NEON
    const int32x4_t hi = vdupq_n_s32(65535), lo = vdupq_n_s32(-65535);
    for (; x + 8 <= cols; x += 8) {
        int16x8_t p8 = vld1q_s16(cp + x), q8 = vld1q_s16(cq + x);
        /* Burst unit-vector coefficients are bounded by 2.45*4096; keep
         * the same 32-bit accumulator and round, without widening the inputs first. */
        int32x4_t ul = vrshrq_n_s32(vmlal_n_s16(vmull_n_s16(vget_low_s16(p8), (int16_t)bc2), vget_low_s16(q8), (int16_t)bs2), 12);
        int32x4_t uh = vrshrq_n_s32(vmlal_high_n_s16(vmull_high_n_s16(p8, (int16_t)bc2), q8, (int16_t)bs2), 12);
        int32x4_t vl = vrshrq_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(p8), (int16_t)bs2), vget_low_s16(q8), (int16_t)bc2), 12);
        int32x4_t vh = vrshrq_n_s32(vmlsl_high_n_s16(vmull_high_n_s16(p8, (int16_t)bs2), q8, (int16_t)bc2), 12);
        if (vneg) { vl = vnegq_s32(vl); vh = vnegq_s32(vh); }
        vst1q_s32(ucol + x,     vminq_s32(hi, vmaxq_s32(lo, ul)));
        vst1q_s32(ucol + x + 4, vminq_s32(hi, vmaxq_s32(lo, uh)));
        vst1q_s32(vcol + x,     vminq_s32(hi, vmaxq_s32(lo, vl)));
        vst1q_s32(vcol + x + 4, vminq_s32(hi, vmaxq_s32(lo, vh)));
    }
#endif
    for (; x < cols; x++) {
        int32_t u = ((int32_t)cp[x] * bc2 + (int32_t)cq[x] * bs2 + 2048) >> 12;
        int32_t v = vs * (((int32_t)cp[x] * bs2 - (int32_t)cq[x] * bc2 + 2048) >> 12);
        ucol[x] = u > 65535 ? 65535 : u < -65535 ? -65535 : u;
        vcol[x] = v > 65535 ? 65535 : v < -65535 ? -65535 : v;
    }
}

#if RK_NEON
/* rk_fx_level for the NV12 rows. SRSHL rounds as "+ half, >> shift" does; narrowing with
 * saturation before the offset and the clamp is exact, as every limit lies within a byte, and
 * leaves the offset 8 lanes and the clamp 16 lanes at a time. */
struct rk_fx_lev { int32x4_t sh; int16x8_t y_base, c_base; uint8x16_t lo, y_hi, c_hi; };
static inline struct rk_fx_lev rk_fx_lev_of(const struct rk_fx_mat *m)
{
    return (struct rk_fx_lev){ vdupq_n_s32(-m->shift), vdupq_n_s16(16), vdupq_n_s16(128),
                               vdupq_n_u8(16), vdupq_n_u8(235), vdupq_n_u8(240) };
}
static inline uint8x8_t rk_fx_level8(int32x4_t l, int32x4_t h, const struct rk_fx_lev *lv, int16x8_t base)
{
    /* At the matrix's maximum precision one instruction per half can
     * round, shift and narrow. Keep the variable shift for higher gains. */
    if (vgetq_lane_s32(lv->sh, 0) == -15) {
        const int16x8_t v = vqrshrn_high_n_s32(vqrshrn_n_s32(l, 15), h, 15);
        return vqmovun_s16(vqaddq_s16(v, base));
    }
    const int16x8_t v = vqmovn_high_s32(vqmovn_s32(vrshlq_s32(l, lv->sh)), vrshlq_s32(h, lv->sh));
    return vqmovun_s16(vqaddq_s16(v, base));
}
/* 16 chroma levels clamped, each pair as its rounded mean */
static inline uint8x8_t rk_fx_pairs(uint8x8_t l, uint8x8_t h, const struct rk_fx_lev *lv)
{
    return vrshrn_n_u16(vpaddlq_u8(vminq_u8(lv->c_hi, vmaxq_u8(lv->lo, vcombine_u8(l, h)))), 1);
}
#endif

/* The row's chroma pairs x .. x + 15 into o->uv, with the even row above where there is one. */
#if RK_NEON
static inline void rk_nv12_pairs8(struct rk_nv12_out *o, int x, uint8x8x2_t uv)
{
    if (o->top) {
        uint8x8x2_t h = vld2_u8(o->hist + x);
        uv.val[0] = vrhadd_u8(h.val[0], uv.val[0]);
        uv.val[1] = vrhadd_u8(h.val[1], uv.val[1]);
    } else if (o->hist) {
        vst2_u8(o->hist + x, uv);
    }
    vst2_u8(o->uv + x, uv);
}
#endif

/* rk_fx_yuv_nv12 with one u, v per pixel pair (rk_chroma_half) */
static void rk_fx_yuv_nv12_half(const int16_t *ycol, const int32_t *ucol, const int32_t *vcol,
                                const struct rk_fx_mat *m, struct rk_nv12_out *o)
{
    int x = 0;
#if RK_NEON
    const struct rk_fx_lev lv = rk_fx_lev_of(m);
    for (; x + 16 <= g_decode_width; x += 16) {
        const int32x4_t ul = vld1q_s32(ucol + x / 2), uh = vld1q_s32(ucol + x / 2 + 4);
        const int32x4_t vl = vld1q_s32(vcol + x / 2), vh = vld1q_s32(vcol + x / 2 + 4);
        const int32x4_t kl = vmlaq_n_s32(vmulq_n_s32(ul, m->ku), vl, m->kv);     /* the pairs' share of Y */
        const int32x4_t kh = vmlaq_n_s32(vmulq_n_s32(uh, m->ku), vh, m->kv);
        const int16x8_t y0 = vld1q_s16(ycol + x), y1 = vld1q_s16(ycol + x + 8);
        const int16_t ky = (int16_t)m->ky;
        const uint8x8_t a = rk_fx_level8(vmlal_n_s16(vzip1q_s32(kl, kl), vget_low_s16(y0), ky),
                                         vmlal_high_n_s16(vzip2q_s32(kl, kl), y0, ky), &lv, lv.y_base);
        const uint8x8_t b = rk_fx_level8(vmlal_n_s16(vzip1q_s32(kh, kh), vget_low_s16(y1), ky),
                                         vmlal_high_n_s16(vzip2q_s32(kh, kh), y1, ky), &lv, lv.y_base);
        vst1q_u8(o->y + x, vminq_u8(lv.y_hi, vmaxq_u8(lv.lo, vcombine_u8(a, b))));
        const uint8x8_t cb = rk_fx_level8(vmlaq_n_s32(vmulq_n_s32(ul, m->bu), vl, m->bv),
                                          vmlaq_n_s32(vmulq_n_s32(uh, m->bu), vh, m->bv), &lv, lv.c_base);
        const uint8x8_t cr = rk_fx_level8(vmlaq_n_s32(vmulq_n_s32(ul, m->ru), vl, m->rv),
                                          vmlaq_n_s32(vmulq_n_s32(uh, m->ru), vh, m->rv), &lv, lv.c_base);
        const uint8x16_t c = vminq_u8(lv.c_hi, vmaxq_u8(lv.lo, vcombine_u8(cb, cr)));
        rk_nv12_pairs8(o, x, (uint8x8x2_t){ { vget_low_u8(c), vget_high_u8(c) } });
    }
#endif
    for (; x + 2 <= g_decode_width; x += 2) {
        const int32_t u = ucol[x / 2], v = vcol[x / 2], k = m->ku * u + m->kv * v;
        uint32_t cb = rk_fx_level(m->bu * u + m->bv * v, m, 128, 16, 240);
        uint32_t cr = rk_fx_level(m->ru * u + m->rv * v, m, 128, 16, 240);
        o->y[x]     = (uint8_t)rk_fx_level(m->ky * ycol[x] + k, m, 16, 16, 235);
        o->y[x + 1] = (uint8_t)rk_fx_level(m->ky * ycol[x + 1] + k, m, 16, 16, 235);
        if (o->top) {
            cb = (o->hist[x] + cb + 1u) >> 1;
            cr = (o->hist[x + 1] + cr + 1u) >> 1;
        } else if (o->hist) {
            o->hist[x] = (uint8_t)cb;
            o->hist[x + 1] = (uint8_t)cr;
        }
        o->uv[x] = (uint8_t)cb;
        o->uv[x + 1] = (uint8_t)cr;
    }
}

/* Fused BT.709 matrix + NV12 4:2:0 subsampling: writes luma directly to o->y and interleaved
 * rounded-mean chroma directly to o->uv (eliminates y8/cb8/cr8 intermediate buffers and memcpy). */
static void rk_fx_yuv_nv12(const int16_t *ycol, const int32_t *ucol, const int32_t *vcol,
                           const struct rk_fx_mat *m, struct rk_nv12_out *o)
{
    int x = 0;
    if (ucol && rk_chroma_half()) {
        rk_fx_yuv_nv12_half(ycol, ucol, vcol, m, o);
        return;
    }
#if RK_NEON
    const struct rk_fx_lev lv = rk_fx_lev_of(m);
    const uint8x8_t m128 = vdup_n_u8(128);
    for (; x + 16 <= g_decode_width; x += 16) {
        uint8x8_t yl[2], cbl[2], crl[2];
        RK_UNROLL_ALL
        for (int g = 0; g < 2; g++) {
            const int xg = x + g * 8;
            int16x8_t yy = vld1q_s16(ycol + xg);
            int32x4_t al = vmull_n_s16(vget_low_s16(yy), (int16_t)m->ky);
            int32x4_t ah = vmull_high_n_s16(yy, (int16_t)m->ky);
            int32x4_t bl = vdupq_n_s32(0), bh = bl, cl = bl, ch = bl;
            if (ucol) {
                int32x4_t ul = vld1q_s32(ucol + xg), uh = vld1q_s32(ucol + xg + 4);
                int32x4_t vl = vld1q_s32(vcol + xg), vh = vld1q_s32(vcol + xg + 4);
                al = vmlaq_n_s32(vmlaq_n_s32(al, ul, m->ku), vl, m->kv);
                ah = vmlaq_n_s32(vmlaq_n_s32(ah, uh, m->ku), vh, m->kv);
                bl = vmlaq_n_s32(vmulq_n_s32(ul, m->bu), vl, m->bv);
                bh = vmlaq_n_s32(vmulq_n_s32(uh, m->bu), vh, m->bv);
                cl = vmlaq_n_s32(vmulq_n_s32(ul, m->ru), vl, m->rv);
                ch = vmlaq_n_s32(vmulq_n_s32(uh, m->ru), vh, m->rv);
            }
            yl[g] = rk_fx_level8(al, ah, &lv, lv.y_base);
            if (ucol) {
                cbl[g] = rk_fx_level8(bl, bh, &lv, lv.c_base);
                crl[g] = rk_fx_level8(cl, ch, &lv, lv.c_base);
            }
        }
        vst1q_u8(o->y + x, vminq_u8(lv.y_hi, vmaxq_u8(lv.lo, vcombine_u8(yl[0], yl[1]))));
        uint8x8x2_t uv;
        if (ucol) {
            uv.val[0] = rk_fx_pairs(cbl[0], cbl[1], &lv);
            uv.val[1] = rk_fx_pairs(crl[0], crl[1], &lv);
        } else {
            uv.val[0] = m128;
            uv.val[1] = m128;
        }
        rk_nv12_pairs8(o, x, uv);
    }
#endif
    for (; x + 2 <= g_decode_width; x += 2) {
        int32_t yy0 = ycol[x],     u0 = ucol ? ucol[x]     : 0, v0 = vcol ? vcol[x]     : 0;
        int32_t yy1 = ycol[x + 1], u1 = ucol ? ucol[x + 1] : 0, v1 = vcol ? vcol[x + 1] : 0;
        o->y[x]     = (uint8_t)rk_fx_level(m->ky * yy0 + m->ku * u0 + m->kv * v0, m, 16, 16, 235);
        o->y[x + 1] = (uint8_t)rk_fx_level(m->ky * yy1 + m->ku * u1 + m->kv * v1, m, 16, 16, 235);
        uint32_t cb, cr;
        if (ucol) {
            uint32_t cb0 = rk_fx_level(m->bu * u0 + m->bv * v0, m, 128, 16, 240);
            uint32_t cb1 = rk_fx_level(m->bu * u1 + m->bv * v1, m, 128, 16, 240);
            uint32_t cr0 = rk_fx_level(m->ru * u0 + m->rv * v0, m, 128, 16, 240);
            uint32_t cr1 = rk_fx_level(m->ru * u1 + m->rv * v1, m, 128, 16, 240);
            cb = (cb0 + cb1 + 1u) >> 1;
            cr = (cr0 + cr1 + 1u) >> 1;
        } else {
            cb = 128u;
            cr = 128u;
        }
        if (o->top) {
            o->uv[x]     = (uint8_t)((o->hist[x]     + cb + 1u) >> 1);
            o->uv[x + 1] = (uint8_t)((o->hist[x + 1] + cr + 1u) >> 1);
        } else {
            o->uv[x]     = (uint8_t)cb;
            o->uv[x + 1] = (uint8_t)cr;
            if (o->hist) {
                o->hist[x]     = (uint8_t)cb;
                o->hist[x + 1] = (uint8_t)cr;
            }
        }
    }
}

#if RK_NEON
/* rk_fx_yuv_nv12 from 16-bit u, v (rk_line_narrow), one per pixel or (half) per pair: the same
 * bytes. What a line does not change is a constant here: s15, the matrix at its usual shift;
 * hist, 0 no partner row, 1 the even row, 2 the odd row with its partner. */
static inline __attribute__((always_inline)) int16x8_t rk_fx_shift8(int32x4_t l, int32x4_t h, int32x4_t sh, const int s15)
{
    return s15 ? vqrshrn_high_n_s32(vqrshrn_n_s32(l, 15), h, 15)
               : vqmovn_high_s32(vqmovn_s32(vrshlq_s32(l, sh)), vrshlq_s32(h, sh));
}
static inline __attribute__((always_inline)) uint8x16_t rk_fx_bytes(int16x8_t l, int16x8_t h, int16x8_t base,
                                                                    uint8x16_t lo, uint8x16_t hi)
{
    return vminq_u8(hi, vmaxq_u8(lo, vqmovun_high_s16(vqmovun_s16(vqaddq_s16(l, base)), vqaddq_s16(h, base))));
}
static inline __attribute__((always_inline)) void rk_fx_yuv_nv12_16v(const int16_t *ycol, const int16_t *ucol, const int16_t *vcol,
                               const struct rk_fx_mat *m, struct rk_nv12_out *o, const int half, const int s15, const int hist)
{
    const struct rk_fx_lev lv = rk_fx_lev_of(m);
    const int16_t ky = (int16_t)m->ky, ku = (int16_t)m->ku, kv = (int16_t)m->kv;
    const int16_t bu = (int16_t)m->bu, bv = (int16_t)m->bv, ru = (int16_t)m->ru, rv = (int16_t)m->rv;
    uint8_t *oy = o->y, *ouv = o->uv, *oh = o->hist;
#define RK_LO(a, ka, b, kb) vmlal_n_s16(vmull_n_s16(vget_low_s16(a), ka), vget_low_s16(b), kb)
#define RK_HI(a, ka, b, kb) vmlal_high_n_s16(vmull_high_n_s16(a, ka), b, kb)
    RK_UNROLL2
    for (int x = 0; x < g_decode_width; x += 16) {
        const int16x8_t y0 = vld1q_s16(ycol + x), y1 = vld1q_s16(ycol + x + 8);
        const int16x8_t u0 = vld1q_s16(ucol + (half ? x / 2 : x)), v0 = vld1q_s16(vcol + (half ? x / 2 : x));
        const int16x8_t b0 = rk_fx_shift8(RK_LO(u0, bu, v0, bv), RK_HI(u0, bu, v0, bv), lv.sh, s15);
        const int16x8_t r0 = rk_fx_shift8(RK_LO(u0, ru, v0, rv), RK_HI(u0, ru, v0, rv), lv.sh, s15);
        int32x4_t a[4];
        uint8x16_t uv;
        if (half) {
            const int32x4_t kl = RK_LO(u0, ku, v0, kv), kh = RK_HI(u0, ku, v0, kv);
            a[0] = vzip1q_s32(kl, kl); a[1] = vzip2q_s32(kl, kl);
            a[2] = vzip1q_s32(kh, kh); a[3] = vzip2q_s32(kh, kh);
            const uint8x16_t c = rk_fx_bytes(b0, r0, lv.c_base, lv.lo, lv.c_hi);
            uv = vzip1q_u8(c, vextq_u8(c, c, 8));
        } else {
            const int16x8_t u1 = vld1q_s16(ucol + x + 8), v1 = vld1q_s16(vcol + x + 8);
            const int16x8_t b1 = rk_fx_shift8(RK_LO(u1, bu, v1, bv), RK_HI(u1, bu, v1, bv), lv.sh, s15);
            const int16x8_t r1 = rk_fx_shift8(RK_LO(u1, ru, v1, rv), RK_HI(u1, ru, v1, rv), lv.sh, s15);
            a[0] = RK_LO(u0, ku, v0, kv); a[1] = RK_HI(u0, ku, v0, kv);
            a[2] = RK_LO(u1, ku, v1, kv); a[3] = RK_HI(u1, ku, v1, kv);
            /* each pair's rounded mean: both in 16-bit lanes, Cr in the high bytes */
            const uint16x8_t b = vrshrq_n_u16(vpaddlq_u8(rk_fx_bytes(b0, b1, lv.c_base, lv.lo, lv.c_hi)), 1);
            const uint16x8_t c = vrshrq_n_u16(vpaddlq_u8(rk_fx_bytes(r0, r1, lv.c_base, lv.lo, lv.c_hi)), 1);
            uv = vreinterpretq_u8_u16(vsliq_n_u16(b, c, 8));
        }
        a[0] = vmlal_n_s16(a[0], vget_low_s16(y0), ky); a[1] = vmlal_high_n_s16(a[1], y0, ky);
        a[2] = vmlal_n_s16(a[2], vget_low_s16(y1), ky); a[3] = vmlal_high_n_s16(a[3], y1, ky);
        vst1q_u8(oy + x, rk_fx_bytes(rk_fx_shift8(a[0], a[1], lv.sh, s15), rk_fx_shift8(a[2], a[3], lv.sh, s15),
                                     lv.y_base, lv.lo, lv.y_hi));
        if (hist == 2) uv = vrhaddq_u8(vld1q_u8(oh + x), uv);
        else if (hist) vst1q_u8(oh + x, uv);
        vst1q_u8(ouv + x, uv);
    }
#undef RK_LO
#undef RK_HI
}
static void rk_fx_yuv_nv12_16(const int16_t *ycol, const int16_t *ucol, const int16_t *vcol,
                              const struct rk_fx_mat *m, struct rk_nv12_out *o)
{
    const int hist = o->top ? 2 : o->hist ? 1 : 0;
#define RK_YUV(H, S) do { \
        if (hist == 2) rk_fx_yuv_nv12_16v(ycol, ucol, vcol, m, o, H, S, 2); \
        else if (hist) rk_fx_yuv_nv12_16v(ycol, ucol, vcol, m, o, H, S, 1); \
        else rk_fx_yuv_nv12_16v(ycol, ucol, vcol, m, o, H, S, 0); \
    } while (0)
    if (m->shift != 15) {                       /* rare: a high gain */
        rk_fx_yuv_nv12_16v(ycol, ucol, vcol, m, o, rk_chroma_half(), 0, hist);
    } else if (rk_chroma_half()) RK_YUV(1, 1);
    else RK_YUV(0, 1);
#undef RK_YUV
}
#endif

/* Fused burst chroma rotation + BT.709 matrix + NV12 4:2:0 subsampling: skips the 5.12 KiB/line
 * ucol/vcol int32 intermediate buffers when no stateful chroma PQ filter sits between them.
 * Bit-exact against rk_fx_rot_u / _v followed by rk_fx_yuv_nv12(). */
static inline __attribute__((always_inline)) void rk_fx_rot_yuv_nv12(const int16_t *ycol, const int16_t *cp, const int16_t *cq,
                               int32_t bc2, int32_t bs2, const int vneg,
                               const struct rk_fx_mat *m, struct rk_nv12_out *o)
{
    int x = 0;
#if RK_NEON
    const struct rk_fx_lev lv = rk_fx_lev_of(m);
    for (; x + 16 <= g_decode_width; x += 16) {
        uint8x8_t yl[2], cbl[2], crl[2];
        RK_UNROLL_ALL
        for (int g = 0; g < 2; g++) {
            const int xg = x + g * 8;
            const struct rk_uv8 c = rk_fx_rot8(cp + xg, cq + xg, (int16_t)bc2, (int16_t)bs2, vneg);
            const int32x4_t ul = c.ul, uh = c.uh, vl = c.vl, vh = c.vh;

            int16x8_t yy = vld1q_s16(ycol + xg);
            int32x4_t al = vmlaq_n_s32(vmlaq_n_s32(vmull_n_s16(vget_low_s16(yy), (int16_t)m->ky), ul, m->ku), vl, m->kv);
            int32x4_t ah = vmlaq_n_s32(vmlaq_n_s32(vmull_high_n_s16(yy, (int16_t)m->ky), uh, m->ku), vh, m->kv);
            int32x4_t bl = vmlaq_n_s32(vmulq_n_s32(ul, m->bu), vl, m->bv);
            int32x4_t bh = vmlaq_n_s32(vmulq_n_s32(uh, m->bu), vh, m->bv);
            int32x4_t cl = vmlaq_n_s32(vmulq_n_s32(ul, m->ru), vl, m->rv);
            int32x4_t ch = vmlaq_n_s32(vmulq_n_s32(uh, m->ru), vh, m->rv);

            yl[g] = rk_fx_level8(al, ah, &lv, lv.y_base);
            cbl[g] = rk_fx_level8(bl, bh, &lv, lv.c_base);
            crl[g] = rk_fx_level8(cl, ch, &lv, lv.c_base);
        }
        vst1q_u8(o->y + x, vminq_u8(lv.y_hi, vmaxq_u8(lv.lo, vcombine_u8(yl[0], yl[1]))));
        uint8x8x2_t uv;
        uv.val[0] = rk_fx_pairs(cbl[0], cbl[1], &lv);
        uv.val[1] = rk_fx_pairs(crl[0], crl[1], &lv);
        rk_nv12_pairs8(o, x, uv);
    }
#endif
    for (; x + 2 <= g_decode_width; x += 2) {
        const int32_t u0 = rk_fx_rot_u(cp[x], cq[x], bc2, bs2), v0 = rk_fx_rot_v(cp[x], cq[x], bc2, bs2, vneg);
        const int32_t u1 = rk_fx_rot_u(cp[x + 1], cq[x + 1], bc2, bs2);
        const int32_t v1 = rk_fx_rot_v(cp[x + 1], cq[x + 1], bc2, bs2, vneg);
        o->y[x]     = (uint8_t)rk_fx_level(m->ky * (int32_t)ycol[x]     + m->ku * u0 + m->kv * v0, m, 16, 16, 235);
        o->y[x + 1] = (uint8_t)rk_fx_level(m->ky * (int32_t)ycol[x + 1] + m->ku * u1 + m->kv * v1, m, 16, 16, 235);
        uint32_t cb0 = rk_fx_level(m->bu * u0 + m->bv * v0, m, 128, 16, 240);
        uint32_t cb1 = rk_fx_level(m->bu * u1 + m->bv * v1, m, 128, 16, 240);
        uint32_t cr0 = rk_fx_level(m->ru * u0 + m->rv * v0, m, 128, 16, 240);
        uint32_t cr1 = rk_fx_level(m->ru * u1 + m->rv * v1, m, 128, 16, 240);
        uint32_t cb = (cb0 + cb1 + 1u) >> 1;
        uint32_t cr = (cr0 + cr1 + 1u) >> 1;
        if (o->top) {
            o->uv[x]     = (uint8_t)((o->hist[x]     + cb + 1u) >> 1);
            o->uv[x + 1] = (uint8_t)((o->hist[x + 1] + cr + 1u) >> 1);
        } else {
            o->uv[x]     = (uint8_t)cb;
            o->uv[x + 1] = (uint8_t)cr;
            if (o->hist) {
                o->hist[x]     = (uint8_t)cb;
                o->hist[x + 1] = (uint8_t)cr;
            }
        }
    }
}

/* One NV12 row: luma as is, each horizontal chroma pair as its rounded mean; an odd row with
 * its even partner in g_uv_hist writes the rounded mean of both rows' pairs. */
static __attribute__((unused)) void rk_nv12_row(struct rk_nv12_out *o, const uint8_t *y8, const uint8_t *cb8, const uint8_t *cr8)
{
    __builtin_memcpy(o->y, y8, g_decode_width);
    int k = 0;
#if RK_NEON
    for (; k + 16 <= g_decode_width / 2; k += 16) {
        uint8x16x2_t b = vld2q_u8(cb8 + 2 * k), c = vld2q_u8(cr8 + 2 * k);
        uint8x16x2_t uv = { { vrhaddq_u8(b.val[0], b.val[1]), vrhaddq_u8(c.val[0], c.val[1]) } };
        if (o->top) {
            uint8x16x2_t h = vld2q_u8(o->hist + 2 * k);
            uv.val[0] = vrhaddq_u8(h.val[0], uv.val[0]);
            uv.val[1] = vrhaddq_u8(h.val[1], uv.val[1]);
        } else if (o->hist) {
            vst2q_u8(o->hist + 2 * k, uv);
        }
        vst2q_u8(o->uv + 2 * k, uv);
    }
#endif
    for (; k < g_decode_width / 2; k++) {
        uint32_t cb = (cb8[2 * k] + cb8[2 * k + 1] + 1u) >> 1, cr = (cr8[2 * k] + cr8[2 * k + 1] + 1u) >> 1;
        if (o->top) {
            o->uv[2 * k] = (uint8_t)((o->hist[2 * k] + cb + 1u) >> 1);
            o->uv[2 * k + 1] = (uint8_t)((o->hist[2 * k + 1] + cr + 1u) >> 1);
            continue;
        }
        o->uv[2 * k] = (uint8_t)cb;
        o->uv[2 * k + 1] = (uint8_t)cr;
        if (o->hist) {
            o->hist[2 * k] = (uint8_t)cb;
            o->hist[2 * k + 1] = (uint8_t)cr;
        }
    }
}

static const uint8_t *rk_feed_bytes(uint64_t a0, int cnt, uint8_t *buf);
static void rk_feed_forget(void);

/* Decode thread only. Hold one black reference and gain throughout a field.
 * A line-by-line IIR turns a disturbed porch into a vertical brightness ramp.
 * Collect groups of five, then take the median of those medians at the next
 * field boundary. Only reference samples are retained, never video pixels. */
struct rk_reference {
    float group[5], medians[288 / 5], held;
};

static struct {
    struct rk_reference blank, span;
    uint64_t valid, last;
    uint32_t rate, field;
    int pal, invert, ready;
    unsigned count;
} g_levels;

/* NTSC black above blanking, of the span: see rk_ntsc_black. Decode thread only. */
static struct {
    uint16_t bins[64];
    unsigned patches;
    uint32_t field;
    float black;
} g_black = { .black = RK_ACC_SETUP };

static void rk_insert_level(float *values, unsigned n, float x)
{
    while (n && values[n-1] > x) {
        values[n] = values[n-1];
        --n;
    }
    values[n] = x;
}

static void rk_collect_level(struct rk_reference *s, float x, unsigned count)
{
    unsigned slot = count % 5;
    rk_insert_level(s->group, slot, x);
    if (slot == 4) rk_insert_level(s->medians, count / 5, s->group[2]);
    /* Bootstrap after acquisition or a sample gap. */
    if (!g_levels.ready && count < 5) s->held = s->group[slot / 2];
}

/* Dampen small field-to-field fluctuations. Accept a genuine large
 * reference shift at the boundary without a long exposure adjustment. */
static float rk_field_level(const struct rk_reference *s, unsigned groups, float limit)
{
    float next = s->medians[groups / 2], delta = next - s->held;
    if (!g_levels.ready || delta > limit || delta < -limit) return next;
    return s->held + 0.25f * delta;
}

static void rk_track_levels(const struct rk_line_rec *r, float *blank, float *inv)
{
    const int restart = r->sample_rate_hz != g_levels.rate || r->is_pal != g_levels.pal ||
        r->invert != g_levels.invert || r->start <= g_levels.last ||
        r->start - g_levels.last > r->sample_rate_hz / 2u;
    if (restart || r->valid != g_levels.valid ||
        r->start - g_levels.last > r->sample_rate_hz / 50u) {
        g_levels.ready = 0;
        g_levels.count = 0;
        if (restart) {
            g_black.patches = 0;
            g_black.black = RK_ACC_SETUP;
            __builtin_memset(g_black.bins, 0, sizeof g_black.bins);
        }
    }
    if (r->v.frames_completed != g_levels.field) {
        unsigned groups = g_levels.count / 5;
        if (groups >= 5) {
            float limit = g_levels.span.held * 0.08f;
            g_levels.blank.held = rk_field_level(&g_levels.blank, groups, limit);
            g_levels.span.held = rk_field_level(&g_levels.span, groups, limit);
            g_levels.ready = 1;
        }
        g_levels.count = 0;
    }
    if (g_levels.count < 288) {
        rk_collect_level(&g_levels.blank, *blank, g_levels.count);
        rk_collect_level(&g_levels.span, 1.0f / *inv, g_levels.count);
        ++g_levels.count;
    }
    *blank = g_levels.blank.held;
    *inv = 1.0f / g_levels.span.held;
    g_levels.field = r->v.frames_completed;
    g_levels.last = r->start;
    g_levels.valid = r->valid;
    g_levels.rate = r->sample_rate_hz;
    g_levels.pal = r->is_pal;
    g_levels.invert = r->invert;
}

/* The camera's black, from blanking (0) up to broadcast NTSC's 7.5 % setup. Many FPV cameras have
 * no setup, or less of it: taking 7.5 % off anyway turns their shadows solid black. The picture shows
 * it: nothing is darker than black. A level is the mean of 32 pixels, so noise does not pass for
 * black, and a field's black is the one 1/64 of its patches lie under. It is the camera's and not the
 * scene's: down over about a quarter of a second, up only over a minute, so the brightness does not
 * follow what is in view. */
static float rk_ntsc_black(const int16_t *y, int32_t blank, float inv, unsigned row, uint32_t field)
{
    if (g_setup_mode == 0) return 0.0f;
    if (g_setup_mode == 1 || (g_setup_mode < 0 && g_pq_mode != 1)) return RK_ACC_SETUP;
    if (field != g_black.field) {
        if (g_black.patches >= 256u) {
            unsigned b = 0, under = g_black.bins[0];
            while (under * 64u < g_black.patches && b < 63u) under += g_black.bins[++b];
            float at = ((float)b - 0.5f) * (1.0f / 512.0f);      /* the bin's lower edge */
            at = at < 0.0f ? 0.0f : at > RK_ACC_SETUP ? RK_ACC_SETUP : at;
            const float step = at - g_black.black;
            g_black.black += step * (step < 0.0f ? 1.0f / 8.0f : 1.0f / 4096.0f);
        }
        __builtin_memset(g_black.bins, 0, sizeof g_black.bins);
        g_black.patches = 0;
        g_black.field = field;
    }
    /* no blanking at the edges; every fourth row is plenty */
    if (g_levels.ready && row >= 16u && row < 224u && !(row & 3u)) {
        const float k = inv * (512.0f / (32.0f * 4096.0f));
        for (int x = 32; x + 32 <= g_decode_width - 32; x += 32) {
            int32_t sum = -32 * blank;
            for (int i = 0; i < 32; i++) sum += y[x + i];
            const int b = (int)((float)sum * k + 0.5f);
            g_black.bins[b < 0 ? 0 : b > 63 ? 63 : b]++;
            g_black.patches++;
        }
    }
    return g_black.black;
}

/* Picture: FM clicks filled by a straight line from the good sample before to the good one after
 * (the line's samples are all here: nothing waits). Returns the clicks (runs) repaired. */
static unsigned rk_pq_declick(const uint8_t *src, int16_t *dst, int cnt)
{
    unsigned clicks = 0;
    int j = 0;
#if RK_NEON
    const uint8x16_t thr = vdupq_n_u8((uint8_t)TX.first_click);
#endif
    while (j < cnt) {
#if RK_NEON
        if (j + 16 <= cnt) {
            uint8x16_t mag = vreinterpretq_u8_s8(vabsq_s8(vld1q_s8((const int8_t *)src + j)));
            if (vmaxvq_u8(vcgeq_u8(mag, thr)) == 0) { j += 16; continue; }
        }
#endif
        if (!TX.clk[src[j]]) { j++; continue; }
        int e = j;
        while (e < cnt && TX.clk[src[e]]) e++;
        const int32_t a = j ? dst[j - 1] : (e < cnt ? dst[e] : 0);
        const int32_t b = e < cnt ? dst[e] : a;
        const int32_t len = e - j + 1;
        for (int t = j; t < e; t++) dst[t] = (int16_t)(a + (b - a) * (t - j + 1) / len);
        clicks++;
        j = e;
    }
    return clicks;
}

/* Picture: chroma low-pass forward and then backward (zero phase: the colour stays on its pixels
 * instead of trailing ~2 pixels right). The pole is a shift, so the serial loop has no multiply:
 * 1/4 per pass, 1/8 from half the level up. With one column per pixel pair 3/8 and 1/4: over two
 * pixels a pole of 1/4 is 7/16, but 1/2 lets the mixer's 2 fsc product through on flat colour, and
 * one of 1/8 is 15/64. The pole in eighths. */
static inline int rk_pq_chroma_pole(int level)
{
    if (rk_chroma_half()) return level >= RK_PQ_ONE / 2 ? 2 : 3;
    return level >= RK_PQ_ONE / 2 ? 1 : 2;
}
/* 3/8: (h + (h >> 1) + 1) >> 1 with h = (x - f) >> 1; |x|, |f| <= 18200, so 16 bits hold it */
static inline int32_t rk_pq_chroma_step(int32_t f, int32_t x, int pole)
{
    if (pole != 3) return f + ((x - f + (pole == 1 ? 4 : 2)) >> (pole == 1 ? 3 : 2));
    const int32_t h = (x - f) >> 1;
    return f + ((h + (h >> 1) + 1) >> 1);
}
static inline __attribute__((always_inline)) void rk_pq_chroma_run(int16_t *ucol, int16_t *vcol, int level, int width)
{
    const int pole = rk_pq_chroma_pole(level);
    int32_t uf = 0, vf = 0;
    for (int x = 0; x < width; x++) {
        ucol[x] = (int16_t)(uf = rk_pq_chroma_step(uf, ucol[x], pole));
        vcol[x] = (int16_t)(vf = rk_pq_chroma_step(vf, vcol[x], pole));
    }
    for (int x = width - 1; x >= 0; x--) {
        ucol[x] = (int16_t)(uf = rk_pq_chroma_step(uf, ucol[x], pole));
        vcol[x] = (int16_t)(vf = rk_pq_chroma_step(vf, vcol[x], pole));
    }
}

/* rk_chroma_quarter: pairs to columns of four pixels, in place, for p and q. Eight pairs, symmetric
 * (Q15, twice each tap, sum 1). With the interpolation of rk_chroma_expand the response stays near
 * that of rk_pq_chroma_pole's 3/8 up to 1.3 MHz, and at most 0.015 of the mixer's 2 fsc product folds
 * back onto the colour (a mean of two pairs: 0.27, PAL at 1280 pixels). strong (from half the level
 * up): the mean of five columns as well, near its pole of 1/4. No recursion: nothing waits. */
#define RK_DEC_T0 11302
#define RK_DEC_T1 10276
#define RK_DEC_T2 7526
#define RK_DEC_T3 3664
#define RK_DEC_BOX 13107                    /* 2 / 5; the middle column gets the rest */
#if RK_NEON
struct rk_dec_v { int16x8_t e0, o0, e1, o1; };        /* even and odd pairs: the vector before, this one */
static inline __attribute__((always_inline)) int16x8_t rk_dec8(struct rk_dec_v *v, int16x8x2_t next)
{
    const int16x8_t e2 = next.val[0], o2 = next.val[1];
    const int16x8_t m0 = vhaddq_s16(v->e1, v->o1);
    const int16x8_t m1 = vhaddq_s16(vextq_s16(v->o0, v->o1, 7), vextq_s16(v->e1, e2, 1));
    const int16x8_t m2 = vhaddq_s16(vextq_s16(v->e0, v->e1, 7), vextq_s16(v->o1, o2, 1));
    const int16x8_t m3 = vhaddq_s16(vextq_s16(v->o0, v->o1, 6), vextq_s16(v->e1, e2, 2));
    v->e0 = v->e1; v->o0 = v->o1;
    v->e1 = e2; v->o1 = o2;
    return vaddq_s16(vaddq_s16(vqrdmulhq_n_s16(m0, RK_DEC_T0), vqrdmulhq_n_s16(m1, RK_DEC_T1)),
                     vaddq_s16(vqrdmulhq_n_s16(m2, RK_DEC_T2), vqrdmulhq_n_s16(m3, RK_DEC_T3)));
}
static inline __attribute__((always_inline)) int16x8_t rk_dec_box8(int16x8_t a, int16x8_t b, int16x8_t c)
{
    const int16x8_t m1 = vhaddq_s16(vextq_s16(a, b, 7), vextq_s16(b, c, 1));
    const int16x8_t m2 = vhaddq_s16(vextq_s16(a, b, 6), vextq_s16(b, c, 2));
    return vaddq_s16(vaddq_s16(vqrdmulhq_n_s16(m1, RK_DEC_BOX), vqrdmulhq_n_s16(m2, RK_DEC_BOX)),
                     vqrdmulhq_n_s16(b, 32768 - 2 * RK_DEC_BOX));
}
#endif
static __attribute__((noinline)) void rk_chroma_decimate(int16_t *cp, int16_t *cq, int cols, int strong)
{
#if RK_NEON
    const int16x8_t pe = vdupq_n_s16(cp[2 * cols - 1]), qe = vdupq_n_s16(cq[2 * cols - 1]);
    const int16x8x2_t pend = {{pe, pe}}, qend = {{qe, qe}};
    int16x8x2_t a = vld2q_s16(cp), b = vld2q_s16(cq);
    struct rk_dec_v p = { vdupq_n_s16(cp[0]), vdupq_n_s16(cp[0]), a.val[0], a.val[1] };
    struct rk_dec_v q = { vdupq_n_s16(cq[0]), vdupq_n_s16(cq[0]), b.val[0], b.val[1] };
    for (int x = 0; x < cols; x += 8) {
        const int more = x + 8 < cols;
        a = more ? vld2q_s16(cp + 2 * x + 16) : pend;
        b = more ? vld2q_s16(cq + 2 * x + 16) : qend;
        const int16x8_t u = rk_dec8(&p, a), v = rk_dec8(&q, b);
        vst1q_s16(cp + x, u);
        vst1q_s16(cq + x, v);
    }
    if (!strong) return;
    int16x8_t p0 = vdupq_n_s16(cp[0]), p1 = vld1q_s16(cp), q0 = vdupq_n_s16(cq[0]), q1 = vld1q_s16(cq);
    const int16x8_t pl = vdupq_n_s16(cp[cols - 1]), ql = vdupq_n_s16(cq[cols - 1]);
    for (int x = 0; x < cols; x += 8) {
        const int more = x + 8 < cols;
        const int16x8_t p2 = more ? vld1q_s16(cp + x + 8) : pl, q2 = more ? vld1q_s16(cq + x + 8) : ql;
        const int16x8_t u = rk_dec_box8(p0, p1, p2), v = rk_dec_box8(q0, q1, q2);
        vst1q_s16(cp + x, u);
        vst1q_s16(cq + x, v);
        p0 = p1; p1 = p2;
        q0 = q1; q1 = q2;
    }
#else
#define RK_MEAN(A, B) (((A) + (B)) >> 1)
#define RK_MULR(A, B) (((A) * (B) + 16384) >> 15)
    int16_t t[RK_FIELD_MAX_WIDTH + 6], *const w = t + 3;    /* the line with its ends repeated */
    for (int k = 0; k < 2; k++) {
        int16_t *const c = k ? cq : cp;
        __builtin_memcpy(w, c, (unsigned)(2 * cols) * sizeof *w);
        for (int x = 1; x <= 3; x++) { w[-x] = w[0]; w[2 * cols - 1 + x] = w[2 * cols - 1]; }
        for (int x = 0; x < cols; x++) {
            const int16_t *const m = w + 2 * x;
            c[x] = (int16_t)(RK_MULR(RK_MEAN(m[0], m[1]), RK_DEC_T0) + RK_MULR(RK_MEAN(m[-1], m[2]), RK_DEC_T1) +
                             RK_MULR(RK_MEAN(m[-2], m[3]), RK_DEC_T2) + RK_MULR(RK_MEAN(m[-3], m[4]), RK_DEC_T3));
        }
        if (!strong) continue;
        __builtin_memcpy(w, c, (unsigned)cols * sizeof *w);
        for (int x = 1; x <= 2; x++) { w[-x] = w[0]; w[cols - 1 + x] = w[cols - 1]; }
        for (int x = 0; x < cols; x++) {
            const int16_t *const m = w + x;
            c[x] = (int16_t)(RK_MULR(RK_MEAN(m[-1], m[1]), RK_DEC_BOX) + RK_MULR(RK_MEAN(m[-2], m[2]), RK_DEC_BOX) +
                             RK_MULR(m[0], 32768 - 2 * RK_DEC_BOX));
        }
    }
#undef RK_MEAN
#undef RK_MULR
#endif
}
/* ... and back: each pair lies a quarter column from its own column, linear between two. */
#define RK_EXPAND(A, B) ((A) + (((((B) - (A)) >> 1) + 1) >> 1))
#if RK_NEON
static __attribute__((noinline)) void rk_chroma_expand16(const int16_t *u, const int16_t *v, int16_t *uo, int16_t *vo, int cols)
{
    int16x8_t u0 = vdupq_n_s16(u[0]), u1 = vld1q_s16(u), v0 = vdupq_n_s16(v[0]), v1 = vld1q_s16(v);
    const int16x8_t uend = vdupq_n_s16(u[cols - 1]), vend = vdupq_n_s16(v[cols - 1]);
#define RK_EXP(A, B, C, L, R) \
        const int16x8_t L = vrsraq_n_s16(B, vhsubq_s16(vextq_s16(A, B, 7), B), 1); \
        const int16x8_t R = vrsraq_n_s16(B, vhsubq_s16(vextq_s16(B, C, 1), B), 1)
    int x = 0;
    for (; x + 24 <= cols; x += 16) {
        const int16x8_t u2 = vld1q_s16(u + x + 8), u3 = vld1q_s16(u + x + 16);
        const int16x8_t v2 = vld1q_s16(v + x + 8), v3 = vld1q_s16(v + x + 16);
        RK_EXP(u0, u1, u2, ul, ur);
        RK_EXP(v0, v1, v2, vl, vr);
        RK_EXP(u1, u2, u3, ul2, ur2);
        RK_EXP(v1, v2, v3, vl2, vr2);
        vst1q_s16(uo + 2 * x, vzip1q_s16(ul, ur)); vst1q_s16(uo + 2 * x + 8, vzip2q_s16(ul, ur));
        vst1q_s16(uo + 2 * x + 16, vzip1q_s16(ul2, ur2)); vst1q_s16(uo + 2 * x + 24, vzip2q_s16(ul2, ur2));
        vst1q_s16(vo + 2 * x, vzip1q_s16(vl, vr)); vst1q_s16(vo + 2 * x + 8, vzip2q_s16(vl, vr));
        vst1q_s16(vo + 2 * x + 16, vzip1q_s16(vl2, vr2)); vst1q_s16(vo + 2 * x + 24, vzip2q_s16(vl2, vr2));
        u0 = u2; u1 = u3;
        v0 = v2; v1 = v3;
    }
    for (; x < cols; x += 8) {                    /* cols: a multiple of 8 */
        const int16x8_t u2 = x + 8 < cols ? vld1q_s16(u + x + 8) : uend;
        const int16x8_t v2 = x + 8 < cols ? vld1q_s16(v + x + 8) : vend;
        RK_EXP(u0, u1, u2, ul, ur);
        RK_EXP(v0, v1, v2, vl, vr);
        vst1q_s16(uo + 2 * x, vzip1q_s16(ul, ur)); vst1q_s16(uo + 2 * x + 8, vzip2q_s16(ul, ur));
        vst1q_s16(vo + 2 * x, vzip1q_s16(vl, vr)); vst1q_s16(vo + 2 * x + 8, vzip2q_s16(vl, vr));
        u0 = u1; u1 = u2;
        v0 = v1; v1 = v2;
    }
#undef RK_EXP
}
#endif
static __attribute__((noinline)) void rk_chroma_expand32(const int32_t *c, int32_t *out, int cols)
{
    for (int x = 0; x < cols; x++) {
        const int32_t v = c[x], p = c[x ? x - 1 : 0], q = c[x + 1 < cols ? x + 1 : x];
        out[2 * x] = RK_EXPAND(v, p);
        out[2 * x + 1] = RK_EXPAND(v, q);
    }
}
#undef RK_EXPAND

/* Keep constant loop bounds at the default width and at 800 and 1600 pixels (800 columns). This also
 * lets clang unroll the serial filter when a worker gets just one row. */
static void rk_pq_chroma(int16_t *ucol, int16_t *vcol, int level)
{
    const int cols = rk_chroma_cols();
    if (cols == CVBS_OUT_W) rk_pq_chroma_run(ucol, vcol, level, CVBS_OUT_W);
    else if (cols == RK_FIELD_MAX_WIDTH / 2) rk_pq_chroma_run(ucol, vcol, level, RK_FIELD_MAX_WIDTH / 2);
    else rk_pq_chroma_run(ucol, vcol, level, cols);
}
#if RK_NEON
/* 8 x 8 transpose of 16-bit lanes */
static inline void rk_transpose8(int16x8_t v[8])
{
    const int16x8_t a0 = vtrn1q_s16(v[0], v[1]), a1 = vtrn2q_s16(v[0], v[1]);
    const int16x8_t a2 = vtrn1q_s16(v[2], v[3]), a3 = vtrn2q_s16(v[2], v[3]);
    const int16x8_t a4 = vtrn1q_s16(v[4], v[5]), a5 = vtrn2q_s16(v[4], v[5]);
    const int16x8_t a6 = vtrn1q_s16(v[6], v[7]), a7 = vtrn2q_s16(v[6], v[7]);
#define RK_TRN32(op, a, b) op(vreinterpretq_s32_s16(a), vreinterpretq_s32_s16(b))
    const int32x4_t b0 = RK_TRN32(vtrn1q_s32, a0, a2), b2 = RK_TRN32(vtrn2q_s32, a0, a2);
    const int32x4_t b1 = RK_TRN32(vtrn1q_s32, a1, a3), b3 = RK_TRN32(vtrn2q_s32, a1, a3);
    const int32x4_t b4 = RK_TRN32(vtrn1q_s32, a4, a6), b6 = RK_TRN32(vtrn2q_s32, a4, a6);
    const int32x4_t b5 = RK_TRN32(vtrn1q_s32, a5, a7), b7 = RK_TRN32(vtrn2q_s32, a5, a7);
#undef RK_TRN32
#define RK_TRN64(op, a, b) vreinterpretq_s16_s64(op(vreinterpretq_s64_s32(a), vreinterpretq_s64_s32(b)))
    v[0] = RK_TRN64(vtrn1q_s64, b0, b4); v[4] = RK_TRN64(vtrn2q_s64, b0, b4);
    v[1] = RK_TRN64(vtrn1q_s64, b1, b5); v[5] = RK_TRN64(vtrn2q_s64, b1, b5);
    v[2] = RK_TRN64(vtrn1q_s64, b2, b6); v[6] = RK_TRN64(vtrn2q_s64, b2, b6);
    v[3] = RK_TRN64(vtrn1q_s64, b3, b7); v[7] = RK_TRN64(vtrn2q_s64, b3, b7);
#undef RK_TRN64
}

/* rk_pq_chroma on eight columns (four lines' u and v) at once: the filter is serial along a line,
 * so the lines are the lanes. Same integers: with h = (x - f) >> 1 (SHSUB, cannot overflow),
 * (x - f + 2^(sh-1)) >> sh == (h + 2^(sh-2)) >> (sh - 1), a rounding shift (SRSRA).
 * Walk the width x 8 scratch forward and back to avoid recalculating
 * offsets for each lane at runtime widths. Duplicate columns are valid.
 * STEP(f, x): rk_pq_chroma_step at a pole of 1, 2 or 3 eighths. */
#define RK_CHROMA_STEP1(f, x) vrsraq_n_s16(f, vhsubq_s16(x, f), 2)
#define RK_CHROMA_STEP2(f, x) vrsraq_n_s16(f, vhsubq_s16(x, f), 1)
static inline int16x8_t rk_chroma_step3(int16x8_t f, int16x8_t x)
{
    const int16x8_t h = vhsubq_s16(x, f);
    return vrsraq_n_s16(f, vsraq_n_s16(h, h, 1), 1);
}
/* 16 columns a round: the filter is one long chain, and turning the next eight fills its waits. */
#define RK_CHROMA8(STEP) do { \
    for (int x = 0; x < width; x += 16) { \
        int16x8_t v[8], w[8]; \
        RK_UNROLL_ALL \
        for (int k = 0; k < 8; k++) { v[k] = vld1q_s16(col[k] + x); w[k] = vld1q_s16(col[k] + x + 8); } \
        rk_transpose8(v); \
        rk_transpose8(w); \
        RK_UNROLL_ALL \
        for (int k = 0; k < 8; k++) v[k] = f = STEP(f, v[k]); \
        RK_UNROLL_ALL \
        for (int k = 0; k < 8; k++) w[k] = f = STEP(f, w[k]); \
        RK_UNROLL_ALL \
        for (int k = 0; k < 8; k++) { vst1q_s16(tmp + 8 * k, v[k]); vst1q_s16(tmp + 64 + 8 * k, w[k]); } \
        tmp += 128; \
    } \
    for (int x = width - 16; x >= 0; x -= 16) { \
        int16x8_t v[8], w[8]; \
        tmp -= 128; \
        RK_UNROLL_ALL \
        for (int k = 7; k >= 0; k--) w[k] = f = STEP(f, vld1q_s16(tmp + 64 + 8 * k)); \
        RK_UNROLL_ALL \
        for (int k = 7; k >= 0; k--) v[k] = f = STEP(f, vld1q_s16(tmp + 8 * k)); \
        rk_transpose8(w); \
        rk_transpose8(v); \
        RK_UNROLL_ALL \
        for (int k = 0; k < 8; k++) { vst1q_s16(col[k] + x, v[k]); vst1q_s16(col[k] + x + 8, w[k]); } \
    } \
} while (0)
_Static_assert(RK_FIELD_MAX_WIDTH % 16 == 0, "rk_pq_chroma8 works on blocks of 16 columns");
static void rk_pq_chroma8(int16_t *const col[8], int16_t *tmp, int level)
{
    const int width = rk_chroma_cols();
    int16x8_t f = vdupq_n_s16(0);
    const int pole = rk_pq_chroma_pole(level);
    if (pole == 1) RK_CHROMA8(RK_CHROMA_STEP1);
    else if (pole == 2) RK_CHROMA8(RK_CHROMA_STEP2);
    else RK_CHROMA8(rk_chroma_step3);
}
#undef RK_CHROMA8
#undef RK_CHROMA_STEP1
#undef RK_CHROMA_STEP2
#endif

/* Picture: chroma noise is new on every line, so after the horizontal filter it still shows as
 * coloured stripes. Blend each line's chroma with the row above it in the same field (already
 * decoded: a recursive filter downwards, nothing waits). A row
 * that does not follow the last one (a gap, a new field) starts fresh. */
static struct {
    int32_t u[RK_FIELD_MAX_WIDTH], v[RK_FIELD_MAX_WIDTH];
    int row;
    uint32_t field;
    uint64_t valid;
} g_pq_vc = { .row = -9 };

/* The chroma of a line, rotated onto its burst (rk_fx_rot8) and filtered down the field. The
 * result is g_pq_vc.u / .v itself: this line's chroma and the next line's "row above". */
static inline __attribute__((always_inline)) void rk_pq_chroma_rows(const int16_t *cp, const int16_t *cq, int32_t bc2,
                                                                    int32_t bs2, const int vneg, const int mix,
                                                                    int32_t limit, int32_t keep)
{
    const int cols = rk_chroma_cols();
    int x = 0;
#if RK_NEON
    const int32x4_t vlim = vdupq_n_s32(limit);
#define RK_ROW4(U, V, X) do { \
        int32x4_t du = vsubq_s32(vld1q_s32(g_pq_vc.u + (X)), (U)), dv = vsubq_s32(vld1q_s32(g_pq_vc.v + (X)), (V)); \
        if (mix == 1) { \
            const int32x4_t m = vreinterpretq_s32_u32(vcltq_s32(vaddq_s32(vabsq_s32(du), vabsq_s32(dv)), vlim)); \
            (U) = vaddq_s32((U), vandq_s32(m, vrshrq_n_s32(du, 2))); \
            (V) = vaddq_s32((V), vandq_s32(m, vrshrq_n_s32(dv, 2))); \
        } else { \
            (U) = vrsraq_n_s32((U), vmulq_n_s32(du, keep), 14); \
            (V) = vrsraq_n_s32((V), vmulq_n_s32(dv, keep), 14); \
        } \
    } while (0)
    RK_UNROLL2
    for (; x + 8 <= cols; x += 8) {
        struct rk_uv8 o = rk_fx_rot8(cp + x, cq + x, (int16_t)bc2, (int16_t)bs2, vneg);
        if (mix) {
            RK_ROW4(o.ul, o.vl, x);
            RK_ROW4(o.uh, o.vh, x + 4);
        }
        vst1q_s32(g_pq_vc.u + x, o.ul); vst1q_s32(g_pq_vc.u + x + 4, o.uh);
        vst1q_s32(g_pq_vc.v + x, o.vl); vst1q_s32(g_pq_vc.v + x + 4, o.vh);
    }
#undef RK_ROW4
#endif
    for (; x < cols; x++) {
        int32_t u = rk_fx_rot_u(cp[x], cq[x], bc2, bs2), v = rk_fx_rot_v(cp[x], cq[x], bc2, bs2, vneg);
        const int32_t du = g_pq_vc.u[x] - u, dv = g_pq_vc.v[x] - v;
        if (mix == 1) {
            const int similar = __builtin_abs(du) + __builtin_abs(dv) < limit;
            u += similar ? (du + 2) >> 2 : 0;
            v += similar ? (dv + 2) >> 2 : 0;
        } else if (mix == 2) {
            u += (du * keep + 8192) >> 14;
            v += (dv * keep + 8192) >> 14;
        }
        g_pq_vc.u[x] = u;
        g_pq_vc.v[x] = v;
    }
}

#if RK_NEON
/* The same rows in 16 bits, for lines whose peak proves |u|, |v| <= 32700 (rk_line_narrow): twice
 * the lanes from here to the NV12 bytes, the same integers. (du + 2) >> 2 is ((du >> 1) + 1) >> 1. */
static struct { int16_t u[RK_FIELD_MAX_WIDTH], v[RK_FIELD_MAX_WIDTH]; int on; } g_pq_vc16;
static inline __attribute__((always_inline)) int16x8_t rk_row16_keep(int16x8_t u, int16x8_t prev, int32_t keep)
{
    const int16_t k = (int16_t)keep;
    const int32x4_t l = vmlsl_n_s16(vmull_n_s16(vget_low_s16(prev), k), vget_low_s16(u), k);
    const int32x4_t h = vmlsl_high_n_s16(vmull_high_n_s16(prev, k), u, k);
    return vaddq_s16(u, vrshrn_high_n_s32(vrshrn_n_s32(l, 14), h, 14));
}
static inline __attribute__((always_inline)) void rk_pq_chroma_rows16(const int16_t *cp, const int16_t *cq, int32_t bc2,
                                                                      int32_t bs2, const int vneg, const int mix,
                                                                      int32_t limit, int32_t keep)
{
    const int cols = rk_chroma_cols();
    const int16_t bc = (int16_t)bc2, bs = (int16_t)bs2;
    const uint16x8_t lim = vdupq_n_u16((uint16_t)(limit > 65535 ? 65535 : limit < 0 ? 0 : limit));
    int16_t *pu = g_pq_vc16.u, *pv = g_pq_vc16.v;
    RK_UNROLL4
    for (int x = 0; x < cols; x += 8) {
        const int16x8_t p = vld1q_s16(cp + x), q = vld1q_s16(cq + x);
        int16x8_t u = vrshrn_high_n_s32(
            vrshrn_n_s32(vmlal_n_s16(vmull_n_s16(vget_low_s16(p), bc), vget_low_s16(q), bs), 12),
            vmlal_high_n_s16(vmull_high_n_s16(p, bc), q, bs), 12);
        int16x8_t v = vrshrn_high_n_s32(
            vrshrn_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(p), bs), vget_low_s16(q), bc), 12),
            vmlsl_high_n_s16(vmull_high_n_s16(p, bs), q, bc), 12);
        if (vneg) v = vnegq_s16(v);
        if (mix) {
            const int16x8_t hu = vld1q_s16(pu + x), hv = vld1q_s16(pv + x);
            if (mix == 1) {
                const uint16x8_t d = vqaddq_u16(vreinterpretq_u16_s16(vabdq_s16(hu, u)), vreinterpretq_u16_s16(vabdq_s16(hv, v)));
                const int16x8_t m = vreinterpretq_s16_u16(vcltq_u16(d, lim));
                u = vaddq_s16(u, vandq_s16(m, vrshrq_n_s16(vhsubq_s16(hu, u), 1)));
                v = vaddq_s16(v, vandq_s16(m, vrshrq_n_s16(vhsubq_s16(hv, v), 1)));
            } else {
                u = rk_row16_keep(u, hu, keep);
                v = rk_row16_keep(v, hv, keep);
            }
        }
        vst1q_s16(pu + x, u);
        vst1q_s16(pv + x, v);
    }
}

/* The row above changes width with the line: always up, down only where it fits. */
static void rk_vc_widen(void)
{
    for (int x = 0; x < rk_chroma_cols(); x++) {
        g_pq_vc.u[x] = g_pq_vc16.u[x];
        g_pq_vc.v[x] = g_pq_vc16.v[x];
    }
    g_pq_vc16.on = 0;
}
static int rk_vc_narrow(void)
{
    int32_t top = 0;
    for (int x = 0; x < rk_chroma_cols(); x++) {
        const int32_t u = g_pq_vc.u[x], v = g_pq_vc.v[x];
        const int32_t au = u < 0 ? -u : u, av = v < 0 ? -v : v;
        top = top > au ? top : au;
        top = top > av ? top : av;
        g_pq_vc16.u[x] = (int16_t)u;
        g_pq_vc16.v[x] = (int16_t)v;
    }
    return top <= 32700;
}

#endif

/* narrow: the caller may take u, v from g_pq_vc16 if this returns 1. */
static int rk_pq_chroma_vertical_any(const int16_t *cp, const int16_t *cq, int32_t bc2, int32_t bs2, int vneg,
                                     const struct rk_line_rec *r, int level, float inv, int narrow);
static __attribute__((unused)) void rk_pq_chroma_vertical(const int16_t *cp, const int16_t *cq, int32_t bc2, int32_t bs2, int vneg,
                                  const struct rk_line_rec *r, int level, float inv)
{
    (void)rk_pq_chroma_vertical_any(cp, cq, bc2, bs2, vneg, r, level, inv, 0);
}

static int rk_pq_chroma_vertical_any(const int16_t *cp, const int16_t *cq, int32_t bc2, int32_t bs2, int vneg,
                                  const struct rk_line_rec *r, int level, float inv, int narrow)
{
    const struct rk_cvbs_line *v = &r->v;
    const int follows = (int)v->row == g_pq_vc.row + 1 && v->frames_completed == g_pq_vc.field &&
                        r->valid == g_pq_vc.valid;
    /* Even clean composite has alternating false colour on fine luma detail: below half the level
     * mix a quarter of the preceding line, only for similar hues (mix 1). Above it a share of the
     * line, Q14, up to 0.65; |u|, |v| <= 65535, so the product stays in 32 bits (mix 2). */
    const int mix = !follows ? 0 : level < RK_PQ_ONE / 2 ? 1 : 2;
    const int32_t limit = mix == 1 ? rk_fx_round(0.10f * 4096.0f / inv) : 0;
    const int32_t keep = mix == 2 ? (int32_t)level * 10650 / RK_PQ_ONE : 0;
#define RK_ROWS(F) do { \
        if (mix == 1) { if (vneg) F(cp, cq, bc2, bs2, 1, 1, limit, 0); else F(cp, cq, bc2, bs2, 0, 1, limit, 0); } \
        else if (mix) { if (vneg) F(cp, cq, bc2, bs2, 1, 2, 0, keep); else F(cp, cq, bc2, bs2, 0, 2, 0, keep); } \
        else if (vneg) F(cp, cq, bc2, bs2, 1, 0, 0, 0); \
        else F(cp, cq, bc2, bs2, 0, 0, 0, 0); \
    } while (0)
#if RK_NEON
    if (limit > 65535) narrow = 0;              /* past what the 16-bit difference saturates at */
    if (narrow && mix && !g_pq_vc16.on) narrow = rk_vc_narrow();
    if (!narrow && mix && g_pq_vc16.on) rk_vc_widen();
    g_pq_vc16.on = narrow;
    if (narrow) RK_ROWS(rk_pq_chroma_rows16);
    else
#else
    narrow = 0;
#endif
    RK_ROWS(rk_pq_chroma_rows);
#undef RK_ROWS
    g_pq_vc.row = (int)v->row;
    g_pq_vc.field = v->frames_completed;
    g_pq_vc.valid = r->valid;
    return narrow;
}

/* Auto: reduce grain on similar rows, tapering to zero across contrasting
 * edges. Keep only the preceding row of this field, never a displayed buffer. */
static struct {
    uint8_t y[RK_FIELD_MAX_WIDTH];
    unsigned next_row;
    uint32_t field;
    uint64_t valid;
} g_pq_y;

/* Half the difference up to t codes, then linearly less until 2t.
 * The adjustment always points towards the previous value, so it cannot clip. */
static void rk_pq_blend_y(uint8_t *y, const uint8_t *prev, int t)
{
#if RK_NEON
    const uint8x16_t span = vdupq_n_u8((uint8_t)(2 * t));
#define RK_BLEND(A, B) do { \
        const uint8x16_t d = vabdq_u8(A, B); \
        const uint8x16_t delta = vshrq_n_u8(vminq_u8(d, vqsubq_u8(span, d)), 1); \
        A = vbslq_u8(vcgtq_u8(A, B), vsubq_u8(A, delta), vaddq_u8(A, delta)); \
    } while (0)
    int x = 0;
    /* four vectors, loads before stores: their waits then overlap */
    for (; x + 64 <= g_decode_width; x += 64) {
        uint8x16_t a0 = vld1q_u8(y + x), a1 = vld1q_u8(y + x + 16), a2 = vld1q_u8(y + x + 32), a3 = vld1q_u8(y + x + 48);
        const uint8x16_t b0 = vld1q_u8(prev + x), b1 = vld1q_u8(prev + x + 16);
        const uint8x16_t b2 = vld1q_u8(prev + x + 32), b3 = vld1q_u8(prev + x + 48);
        RK_BLEND(a0, b0); RK_BLEND(a1, b1); RK_BLEND(a2, b2); RK_BLEND(a3, b3);
        vst1q_u8(y + x, a0); vst1q_u8(y + x + 16, a1); vst1q_u8(y + x + 32, a2); vst1q_u8(y + x + 48, a3);
    }
    for (; x < g_decode_width; x += 16) {
        uint8x16_t a = vld1q_u8(y + x);
        const uint8x16_t b = vld1q_u8(prev + x);
        RK_BLEND(a, b);
        vst1q_u8(y + x, a);
    }
#undef RK_BLEND
#else
    for (int x = 0; x < g_decode_width; x++) {
        int d = (int)prev[x] - y[x];
        int a = d < 0 ? -d : d;
        int w = a < t ? a : 2 * t - a;
        int delta = w > 0 ? w / 2 : 0;
        y[x] += d < 0 ? -delta : delta;
    }
#endif
}

/* Standard 960 only. Work on limited-range NV12 luma after noise reduction,
 * before publication. Gain falls from 1/8 to zero at half PQ. Keep the
 * previous original pixel across stores, including at the vector boundary. */
static void rk_detail960_y(uint8_t *y, int level)
{
    if (level >= RK_PQ_ONE / 2) return;
    const int gain = RK_PQ_ONE / 2 - level;
#if RK_NEON
    const int16x8_t limit = vdupq_n_s16(12);
    uint8x8_t cur = vld1_u8(y), prev = vdup_n_u8(y[0]);
    for (int x = 0; x < 960; x += 8) {
        const uint8x8_t next = x + 8 < 960 ? vld1_u8(y+x+8) : vdup_n_u8(y[959]);
        const uint16x8_t neighbours = vaddl_u8(vext_u8(prev, cur, 7), vext_u8(cur, next, 1));
        const int16x8_t center = vreinterpretq_s16_u16(vmovl_u8(cur));
        const int16x8_t d = vsubq_s16(vshlq_n_s16(center, 1), vreinterpretq_s16_u16(neighbours));
        /* Q15 rounded multiply implements (d * gain + 512) >> 10. */
        const int16x8_t scaled = vqrdmulhq_n_s16(d, (int16_t)(gain << 5));
        const int16x8_t boost = vmaxq_s16(vnegq_s16(limit), vminq_s16(limit, scaled));
        const uint8x8_t result = vqmovun_s16(vaddq_s16(center, boost));
        vst1_u8(y+x, vmax_u8(vdup_n_u8(16), vmin_u8(vdup_n_u8(235), result)));
        prev = cur;
        cur = next;
    }
#else
    int left = y[0];
    for (int x = 0; x < 960; ++x) {
        int c = y[x], right = x < 959 ? y[x+1] : c;
        int d = ((2*c - left - right) * gain + 512) >> 10;
        int v = c + (d < -12 ? -12 : d > 12 ? 12 : d);
        y[x] = (uint8_t)(v < 16 ? 16 : v > 235 ? 235 : v);
        left = c;
    }
#endif
}

static void rk_pq_vertical_y(uint8_t *y, const struct rk_line_rec *r, int level)
{
    if (g_pq_mode != 1 || level < RK_PQ_ONE / 2) {
        g_pq_y.next_row = 0;
        return;
    }
    /* SNR in hundredths of a dB. Bound the maximum correction to 2..12 Y codes. */
    const int snr = rk_cvbs_pq_snr_cdb();
    int t = (2600 - snr) / 80;
    if (t < 4) t = 4;
    if (t > 24) t = 24;
    if (r->v.row && g_pq_y.next_row == r->v.row &&
        g_pq_y.field == r->v.frames_completed && g_pq_y.valid == r->valid) {
        rk_pq_blend_y(y, g_pq_y.y, t);
    }
    __builtin_memcpy(g_pq_y.y, y, (unsigned)g_decode_width);
    g_pq_y.next_row = r->v.row + 1;
    g_pq_y.field = r->v.frames_completed;
    g_pq_y.valid = r->valid;
}

/* Picture Auto: colour grain in the dark. Chroma noise is as strong in the dark as in the light, but
 * the dark has little luma to hide it, and a camera in low light adds its own, which the sync tip
 * does not show. So it is measured where it is seen: the steps between the finished chroma rows on
 * dark ground, the lower quartile over a field's rows (an edge in the picture is in few of them).
 * There a finished row then takes up to 3/4 of the same row of the field before, as far as the two
 * differ by no more than that noise, and what is left fades to grey where it is no stronger than the
 * noise. Luma is not touched, light areas and a clean signal keep their bytes, nothing waits. */
#define RK_DARK_FULL  48.0f                 /* Y: in full below, not at all from RK_DARK_NONE */
#define RK_DARK_NONE  88.0f
#define RK_DARK_FLOOR 0.36f                 /* noise power (codes^2) up to which nothing happens */
#define RK_DARK_BLOCKS (RK_FIELD_MAX_WIDTH / 16)
#define RK_DARK_BINS  512u                  /* a quarter code^2 each */
#ifdef RK_N3
static int g_dark_colour;
#else
static int g_dark_colour = 1;               /* <ipc>/dark_colour */
#endif
static struct {
    int16_t uv[144][RK_FIELD_MAX_WIDTH];    /* the filtered rows, 1/32 code from grey */
    struct { uint32_t field; int width; } tag[144];     /* width 0: no row */
    uint8_t row_uv[RK_FIELD_MAX_WIDTH], row_light[RK_DARK_BLOCKS];  /* a chroma row as decoded */
    int row;
    uint16_t bins[RK_DARK_BINS];
    unsigned rows;
    uint32_t field;
    float noise;                            /* codes^2, of one of Cb, Cr */
} g_dark = { .row = -1 };

static void rk_dark_reset(void)
{
    __builtin_memset(&g_dark, 0, sizeof g_dark);
    g_dark.row = -1;
}
void rk_cvbs_set_dark_colour(int on)
{
    g_dark_colour = on != 0;
    rk_dark_reset();
}
unsigned rk_cvbs_dark_noise(void)           /* hundredths of a code, rms */
{
    float n;
    __atomic_load(&g_dark.noise, &n, __ATOMIC_RELAXED);
    return (unsigned)(rk_smart_color_sqrt(n) * 100.0f + 0.5f);
}

/* At a field's first finished chroma row: the noise of the field before. */
static void rk_dark_field(uint32_t field, int level)
{
    if (field == g_dark.field) return;
    float noise = g_dark.noise;
    if (g_dark.rows >= 8u) {
        unsigned b = 0, seen = g_dark.bins[0];
        while (seen * 4u < g_dark.rows && b + 1u < RK_DARK_BINS) seen += g_dark.bins[++b];
        /* Two rows of pairs share noise through rk_pq_chroma_vertical (a share k of the line above). */
        const float k = level < RK_PQ_ONE / 2 ? 0.2f : 0.65f * (float)level / (float)RK_PQ_ONE;
        const float now = ((float)b + 0.5f) * (0.25f / 4.0f) / (1.0f - 0.5f * k * (1.0f + k));
        noise = noise > 0.0f ? noise + 0.25f * (now - noise) : now;
    }
    __atomic_store(&g_dark.noise, &noise, __ATOMIC_RELAXED);
    __builtin_memset(g_dark.bins, 0, sizeof g_dark.bins);
    g_dark.rows = 0;
    g_dark.field = field;
    g_dark.row = -1;
}

static inline float rk_unit(float x) { return x < 0.0f ? 0.0f : x > 1.0f ? 1.0f : x; }

/* The mean luma of each block of 16; returns whether any is dark. */
static int rk_dark_light(const uint8_t *y, uint8_t *light, int blocks)
{
    int b;
#if RK_NEON
    uint8x8_t least = vdup_n_u8(255);
    for (int next = 0; next < blocks; next += 8) {
        b = next + 8 <= blocks ? next : blocks - 8;     /* the last eight may overlap the ones before */
        uint16x8_t h[8];
        RK_UNROLL_ALL
        for (int i = 0; i < 8; i++) h[i] = vpaddlq_u8(vld1q_u8(y + 16 * (b + i)));
        const uint16x8_t q0 = vpaddq_u16(vpaddq_u16(h[0], h[1]), vpaddq_u16(h[2], h[3]));
        const uint16x8_t q1 = vpaddq_u16(vpaddq_u16(h[4], h[5]), vpaddq_u16(h[6], h[7]));
        const uint8x8_t mean = vshrn_n_u16(vpaddq_u16(q0, q1), 4);
        least = vmin_u8(least, mean);
        vst1_u8(light + b, mean);
    }
    return vminv_u8(least) < (unsigned)RK_DARK_NONE;
#else
    int dark = 0;
    for (b = 0; b < blocks; b++) {
        unsigned sum = 0;
        for (int i = 0; i < 16; i++) sum += y[16 * b + i];
        light[b] = (uint8_t)(sum >> 4);
        dark |= light[b] < (unsigned)RK_DARK_NONE;
    }
    return dark;
#endif
}

/* The row as 1/32 code from grey, and per block the sums of its eight Cb and Cr (and of `past`). */
static void rk_dark_sums(const uint8_t *uv, const int16_t *past, int16_t *now, int16_t (*cs)[2], int16_t (*ps)[2], int blocks)
{
#if RK_NEON
    /* four blocks of [u v] x 8 in a[8] -> [u v] x 4: at most 8 x 3584 */
#define RK_DARK_SUM4(A, OUT) do { \
        const int64x2_t s0 = vreinterpretq_s64_s16(vaddq_s16((A)[0], (A)[1])), s1 = vreinterpretq_s64_s16(vaddq_s16((A)[2], (A)[3])); \
        const int64x2_t s2 = vreinterpretq_s64_s16(vaddq_s16((A)[4], (A)[5])), s3 = vreinterpretq_s64_s16(vaddq_s16((A)[6], (A)[7])); \
        const int32x4_t t0 = vreinterpretq_s32_s16(vaddq_s16(vreinterpretq_s16_s64(vzip1q_s64(s0, s1)), vreinterpretq_s16_s64(vzip2q_s64(s0, s1)))); \
        const int32x4_t t1 = vreinterpretq_s32_s16(vaddq_s16(vreinterpretq_s16_s64(vzip1q_s64(s2, s3)), vreinterpretq_s16_s64(vzip2q_s64(s2, s3)))); \
        vst1q_s16(OUT, vaddq_s16(vreinterpretq_s16_s32(vuzp1q_s32(t0, t1)), vreinterpretq_s16_s32(vuzp2q_s32(t0, t1)))); \
    } while (0)
    const int8x16_t grey = vdupq_n_s8(-128);
    for (int b = 0; b + 4 <= blocks; b += 4) {
        int16x8_t a[8];
        RK_UNROLL_ALL
        for (int i = 0; i < 4; i++) {
            const int8x16_t c = veorq_s8(vreinterpretq_s8_u8(vld1q_u8(uv + 16 * (b + i))), grey);
            a[2 * i] = vshll_n_s8(vget_low_s8(c), 5);
            a[2 * i + 1] = vshll_high_n_s8(c, 5);
            vst1q_s16(now + 16 * (b + i), a[2 * i]);
            vst1q_s16(now + 16 * (b + i) + 8, a[2 * i + 1]);
        }
        RK_DARK_SUM4(a, cs[b]);
        if (!past) continue;
        RK_UNROLL_ALL
        for (int i = 0; i < 8; i++) a[i] = vld1q_s16(past + 16 * b + 8 * i);
        RK_DARK_SUM4(a, ps[b]);
    }
#undef RK_DARK_SUM4
    for (int b = blocks & ~3; b < blocks; b++)
#else
    for (int b = 0; b < blocks; b++)
#endif
    {
        int c[2] = { 0, 0 }, q[2] = { 0, 0 };
        for (int i = 0; i < 16; i++) {
            now[16 * b + i] = (int16_t)(((int)uv[16 * b + i] - 128) * 32);
            c[i & 1] += now[16 * b + i];
            if (past) q[i & 1] += past[16 * b + i];
        }
        for (int i = 0; i < 2; i++) { cs[b][i] = (int16_t)c[i]; ps[b][i] = (int16_t)q[i]; }
    }
}

/* Per block (Q15): the share taken from the field before, and the colour kept. */
static void rk_dark_weights(const uint8_t *light, int16_t (*restrict cs)[2], int16_t (*restrict ps)[2],
                            int16_t *restrict mix, int16_t *restrict keep, int blocks, float noise, float on, float most)
{
#pragma clang fp contract(off)                      /* the same bits with and without vectors */
    const float code2 = 1.0f / (8.0f * 32.0f * 8.0f * 32.0f);      /* (sum of eight, 1/32 code)^2 */
    /* in full up to 1.5 x the noise, nothing from 3 x: a real change of colour */
    const float per = code2 / (3.0f * 2.25f * noise), grey = 0.35f * noise / code2;
    const float slope = on / (RK_DARK_NONE - RK_DARK_FULL);
    for (int b = 0; b < ((blocks + 3) & ~3); b++) {
        float share = (RK_DARK_NONE - (float)light[b]) * slope;
        share = share < 0.0f ? 0.0f : share;
        share = share > on ? on : share;
        float u = (float)cs[b][0], v = (float)cs[b][1];
        const float du = (float)ps[b][0] - u, dv = (float)ps[b][1] - v;
        const float d2 = du * du + dv * dv;
        float m = 4.0f / 3.0f - d2 * per;
        m = m < 0.0f ? 0.0f : m;
        m = m > 1.0f ? 1.0f : m;
        m = m * share * most;
        u = u + m * du;
        v = v + m * dv;
        const float power = u * u + v * v;
        const float gone = share * grey / (power + grey);
        mix[b] = (int16_t)(int32_t)(m * 32767.0f);
        keep[b] = (int16_t)(int32_t)((1.0f - gone) * 32767.0f);
    }
}

/* The weights change slowly and only act on what is as small as the noise: one for each half of a
 * block, on the straight line between the middles of the blocks. w: mix left, right, keep left, right. */
static void rk_dark_halves(const int16_t *mix, const int16_t *keep, int16_t (*w)[4], int blocks)
{
    int b = 0;
#if RK_NEON
    for (; b + 8 <= blocks; b += 8) {
        /* c + (side - c) / 4, rounded: never leaves 0 .. 32767 */
        const int16x8_t m = vld1q_s16(mix + b), k = vld1q_s16(keep + b);
        int16x8x4_t o;
        o.val[0] = vrsraq_n_s16(m, vsubq_s16(vld1q_s16(mix + b - 1), m), 2);
        o.val[1] = vrsraq_n_s16(m, vsubq_s16(vld1q_s16(mix + b + 1), m), 2);
        o.val[2] = vrsraq_n_s16(k, vsubq_s16(vld1q_s16(keep + b - 1), k), 2);
        o.val[3] = vrsraq_n_s16(k, vsubq_s16(vld1q_s16(keep + b + 1), k), 2);
        vst4q_s16(w[b], o);
    }
#endif
    for (; b < blocks; b++) {
        w[b][0] = (int16_t)(mix[b] + ((mix[b - 1] - mix[b] + 2) >> 2));
        w[b][1] = (int16_t)(mix[b] + ((mix[b + 1] - mix[b] + 2) >> 2));
        w[b][2] = (int16_t)(keep[b] + ((keep[b - 1] - keep[b] + 2) >> 2));
        w[b][3] = (int16_t)(keep[b] + ((keep[b + 1] - keep[b] + 2) >> 2));
    }
}

/* y: the luma of the row's odd line, uv: the finished chroma row (Cb, Cr pairs). */
static void rk_dark_chroma(const uint8_t *y, uint8_t *uv, const struct rk_line_rec *rec, int level)
{
    const int row = (int)(rec->v.row / 2u), width = g_decode_width, blocks = width / 16;
    const uint32_t field = rec->v.frames_completed;
    if (row >= 144) return;
    rk_dark_field(field, level);
    const float noise = g_dark.noise, on = rk_unit((noise - RK_DARK_FLOOR) * (1.0f / 1.08f));
    const int meter = (row & 3) < 2;                /* two rows of every four: enough for a quartile */
    if (!meter && !(on > 0.0f)) return;

    uint8_t light[RK_DARK_BLOCKS + 8];
    if (!rk_dark_light(y, light, blocks)) {
        g_dark.tag[row].width = 0;
        g_dark.row = -1;
        return;
    }

    if (meter && !(row & 1)) {
        __builtin_memcpy(g_dark.row_uv, uv, (unsigned)width);
        __builtin_memcpy(g_dark.row_light, light, (unsigned)blocks);
        g_dark.row = row;
    } else if (meter) {
        if (g_dark.row == row - 1) {
            uint32_t sum = 0;
            unsigned n = 0;
            for (int b = 0; b < blocks; b++) {
                if (light[b] >= 64u || g_dark.row_light[b] >= 64u) continue;
                n++;
#if RK_NEON
                const uint8x16_t d = vabdq_u8(vld1q_u8(uv + 16 * b), vld1q_u8(g_dark.row_uv + 16 * b));
                sum += vaddlvq_u16(vmull_u8(vget_low_u8(d), vget_low_u8(d))) + vaddlvq_u16(vmull_high_u8(d, d));
#else
                for (int i = 0; i < 16; i++) {
                    const int d = (int)uv[16 * b + i] - (int)g_dark.row_uv[16 * b + i];
                    sum += (uint32_t)(d * d);
                }
#endif
            }
            if (n >= 4u) {
                const uint32_t bin = sum / (2u * n);            /* n * 8 pairs, quarter codes^2 */
                g_dark.bins[bin < RK_DARK_BINS ? bin : RK_DARK_BINS - 1u]++;
                g_dark.rows++;
            }
        }
        g_dark.row = -1;
    }
    if (!(on > 0.0f)) return;

    int16_t *const past = g_dark.uv[row];
    const int have = g_dark.tag[row].width == width && field - g_dark.tag[row].field <= 2u;
    int16_t now[RK_FIELD_MAX_WIDTH], cs[RK_DARK_BLOCKS + 4][2], ps[RK_DARK_BLOCKS + 4][2];
    int16_t mixes[RK_DARK_BLOCKS + 6], keeps[RK_DARK_BLOCKS + 6], *const mix = mixes + 1, *const keep = keeps + 1;
    for (int b = blocks; b < ((blocks + 3) & ~3); b++) {
        light[b] = 255;
        cs[b][0] = cs[b][1] = ps[b][0] = ps[b][1] = 0;
    }
    rk_dark_sums(uv, have ? past : 0, now, cs, ps, blocks);
    rk_dark_weights(light, cs, have ? ps : cs, mix, keep, blocks, noise, on, have ? 0.75f : 0.0f);
    mix[-1] = mix[0]; keep[-1] = keep[0];
    mix[blocks] = mix[blocks - 1]; keep[blocks] = keep[blocks - 1];
    int16_t w[RK_DARK_BLOCKS][4];
    rk_dark_halves(mix, keep, w, blocks);

    for (int b = 0; b < blocks; b++) {
        const int16_t *const n = now + 16 * b;
        int16_t *const p = past + 16 * b;
        uint8_t *const o = uv + 16 * b;
        if (light[b] >= (unsigned)RK_DARK_NONE && keep[b - 1] == 32767 && keep[b + 1] == 32767) {
            __builtin_memcpy(p, n, 16 * sizeof *p);         /* light all around: only remembered */
            continue;
        }
#if RK_NEON
        const int16x4_t t = vld1_s16(w[b]);
        const int16x8_t n0 = vld1q_s16(n), n1 = vld1q_s16(n + 8);
        const int16x8_t h0 = vaddq_s16(n0, vqrdmulhq_lane_s16(vsubq_s16(vld1q_s16(p), n0), t, 0));
        const int16x8_t h1 = vaddq_s16(n1, vqrdmulhq_lane_s16(vsubq_s16(vld1q_s16(p + 8), n1), t, 1));
        vst1q_s16(p, h0);
        vst1q_s16(p + 8, h1);
        const int8x16_t c = vrshrn_high_n_s16(vrshrn_n_s16(vqrdmulhq_lane_s16(h0, t, 2), 5), vqrdmulhq_lane_s16(h1, t, 3), 5);
        vst1q_u8(o, veorq_u8(vreinterpretq_u8_s8(c), vdupq_n_u8(128)));
#else
        for (int i = 0; i < 16; i++) {
            const int32_t h = n[i] + (((p[i] - n[i]) * w[b][i >> 3] + 16384) >> 15);
            p[i] = (int16_t)h;
            o[i] = (uint8_t)(128 + ((((h * w[b][2 + (i >> 3)] + 16384) >> 15) + 16) >> 5));
        }
#endif
    }
    g_dark.tag[row].field = field;
    g_dark.tag[row].width = width;
}

/* Picture Auto: luma without the notch. rk_fx_comb's luma is (2 raw + prev + next) / 4 at half a
 * subcarrier cycle, cos^2(pi f / 2 fsc): 0.15 left at 2.7 MHz. Instead take the filtered colour
 * (u, v after the horizontal and vertical filters), modulate it back onto this line's own
 * subcarrier (the burst-locked carrier rk_fx_chroma demodulated with, so line timing jitter
 * cancels) and subtract it: luma keeps its full band where there is no colour, and loses only
 * what the colour filters take for colour. ccol = raw - luma, so luma + ccol - colour.
 * u, v come from u = ccol r_u (r_u = g cos, Q12), low-passed: (A g / 2) cos phi, so the colour
 * is 2 (u r_u + v r_v) / g^2 with g^2 4096^2 = bc2^2 + bs2^2. vneg: v is the right way up for
 * PAL, this line's carrier wants it back. */
static inline int32_t rk_sat16(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }
#if RK_NEON
/* With one colour per pixel pair (rk_chroma_half) the same sum turns the colour first, once a pair:
 * colour = c a + s b with a = u n_c + v n_s, b = u n_s - v n_c, and stays in 16 bits. u, v: / 4. */
struct rk_pair_colour { int16x8_t a, b; };
static inline __attribute__((always_inline)) struct rk_pair_colour rk_pair_colour8(int16x8_t u, int16x8_t v, int16_t bn,
                                                                                   int16_t sn, const int vneg)
{
    int32x4_t al = vmull_n_s16(vget_low_s16(u), bn), ah = vmull_high_n_s16(u, bn);
    int32x4_t bl = vmull_n_s16(vget_low_s16(u), sn), bh = vmull_high_n_s16(u, sn);
    if (vneg) {
        al = vmlsl_n_s16(al, vget_low_s16(v), sn); ah = vmlsl_high_n_s16(ah, v, sn);
        bl = vmlal_n_s16(bl, vget_low_s16(v), bn); bh = vmlal_high_n_s16(bh, v, bn);
    } else {
        al = vmlal_n_s16(al, vget_low_s16(v), sn); ah = vmlal_high_n_s16(ah, v, sn);
        bl = vmlsl_n_s16(bl, vget_low_s16(v), bn); bh = vmlsl_high_n_s16(bh, v, bn);
    }
    return (struct rk_pair_colour){ vqrshrn_high_n_s32(vqrshrn_n_s32(al, 9), ah, 9),
                                    vqrshrn_high_n_s32(vqrshrn_n_s32(bl, 9), bh, 9) };
}
/* y + (k - colour) keep / 256 for 8 pixels; the products give half the colour */
static inline __attribute__((always_inline)) int16x8_t rk_pair_detail8(int16x8_t y, int16x8_t k, int16x8_t c, int16x8_t s,
                                                                       int16x8_t a, int16x8_t b, int32_t keep)
{
    const int16x8_t h = vqaddq_s16(vqrdmulhq_s16(c, a), vqrdmulhq_s16(s, b));
    int16x8_t t = vqsubq_s16(vqsubq_s16(k, h), h);
    if (keep != RK_PQ_ONE) t = vqrdmulhq_n_s16(t, (int16_t)(keep << 7));
    return vqaddq_s16(y, t);
}
#endif
static inline __attribute__((always_inline)) void rk_pq_luma_detail_v(int16_t *ycol, const int16_t *ccol, const int16_t *cc, const int16_t *cs,
                              int short_x, int16_t short_c, int16_t short_s,
                              int16_t bc2, int16_t bs2, const int32_t *ucol, const int32_t *vcol, const int vneg,
                              int level, const int half)
{
    /* FM noise rises with frequency and the notch took the most of it: the detail comes back
     * in full on a clean field and fades out by half the level range */
    const int32_t keep = level >= RK_PQ_ONE / 2 ? 0 : (RK_PQ_ONE / 2 - level) * 2;   /* of 256 */
    const int64_t g2 = (int64_t)bc2 * bc2 + (int64_t)bs2 * bs2;
    /* In 16 x 16 bits: the carrier normalised per line, n = r 2^24 / g^2 (|n| < 2^15 needs
     * g > 512: a weaker burst keeps the notch), u and v / 4; colour = (u n_u + v n_v) / 2^9. */
    if (!keep || g2 < 263169) return;
    const int16_t bn = (int16_t)(((int64_t)bc2 << 24) / g2), sn = (int16_t)(((int64_t)bs2 << 24) / g2);
    const int16_t vs = vneg ? -1 : 1;
    const int lim = short_x < g_decode_width ? short_x : g_decode_width;
    int x = 0;
#if RK_NEON
    RK_UNROLL2
    for (; x + 8 <= lim; x += 8) {
        const int16x8_t c = vld1q_s16(cc + x), s = vld1q_s16(cs + x);
        const int16x8_t k = vld1q_s16(ccol + x), y = vld1q_s16(ycol + x);
        int32x4_t cl, ch;
        int16x8_t col;
        if (half) {
            const int16x8_t u = vrshrn_high_n_s32(vrshrn_n_s32(vld1q_s32(ucol + x / 2), 2), vdupq_n_s32(0), 2);
            const int16x8_t v = vrshrn_high_n_s32(vrshrn_n_s32(vld1q_s32(vcol + x / 2), 2), vdupq_n_s32(0), 2);
            const struct rk_pair_colour a = rk_pair_colour8(u, v, bn, sn, vneg);
            vst1q_s16(ycol + x, rk_pair_detail8(y, k, c, s, vzip1q_s16(a.a, a.a), vzip1q_s16(a.b, a.b), keep));
            continue;
        } else {
            const int16x8_t nu = vcombine_s16(vrshrn_n_s32(vmlal_n_s16(vmull_n_s16(vget_low_s16(c), bn), vget_low_s16(s), sn), 14),
                                              vrshrn_n_s32(vmlal_high_n_s16(vmull_high_n_s16(c, bn), s, sn), 14));
            const int16x8_t nv = vcombine_s16(vrshrn_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(c), sn), vget_low_s16(s), bn), 14),
                                              vrshrn_n_s32(vmlsl_high_n_s16(vmull_high_n_s16(c, sn), s, bn), 14));
            const int16x8_t u = vcombine_s16(vrshrn_n_s32(vld1q_s32(ucol + x), 2), vrshrn_n_s32(vld1q_s32(ucol + x + 4), 2));
            const int16x8_t v = vcombine_s16(vrshrn_n_s32(vld1q_s32(vcol + x), 2), vrshrn_n_s32(vld1q_s32(vcol + x + 4), 2));
            cl = vmull_s16(vget_low_s16(u), vget_low_s16(nu));
            ch = vmull_high_s16(u, nu);
            if (vneg) {
                cl = vmlsl_s16(cl, vget_low_s16(v), vget_low_s16(nv));
                ch = vmlsl_high_s16(ch, v, nv);
            } else {
                cl = vmlal_s16(cl, vget_low_s16(v), vget_low_s16(nv));
                ch = vmlal_high_s16(ch, v, nv);
            }
            col = vcombine_s16(vqrshrn_n_s32(cl, 9), vqrshrn_n_s32(ch, 9));
        }
        int32x4_t dl, dh;                  /* (k - col) * keep, rounded, / 256 */
        if (keep == RK_PQ_ONE) {
            dl = vsubl_s16(vget_low_s16(k), vget_low_s16(col));
            dh = vsubl_high_s16(k, col);
        } else {
            dl = vrshrq_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(k), (int16_t)keep), vget_low_s16(col), (int16_t)keep), 8);
            dh = vrshrq_n_s32(vmlsl_high_n_s16(vmull_high_n_s16(k, (int16_t)keep), col, (int16_t)keep), 8);
        }
        vst1q_s16(ycol + x, vcombine_s16(vqmovn_s32(vaddw_s16(dl, vget_low_s16(y))), vqmovn_s32(vaddw_high_s16(dh, y))));
    }
#endif
    for (; x < g_decode_width; x++) {
        const int16_t cx = x < lim ? cc[x] : short_c;
        const int16_t sx = x < lim ? cs[x] : short_s;
        const int16_t nu = (int16_t)((cx * bn + sx * sn + 8192) >> 14);
        const int16_t nv = (int16_t)((cx * sn - sx * bn + 8192) >> 14);
        const int cx2 = half ? x / 2 : x;
        const int16_t u = (int16_t)((ucol[cx2] + 2) >> 2), v = (int16_t)(vs * (int16_t)((vcol[cx2] + 2) >> 2));
        if (half) {
            const int32_t a = rk_sat16((u * bn + v * sn + 256) >> 9), b = rk_sat16((u * sn - v * bn + 256) >> 9);
            const int32_t h = rk_sat16(((cx * a + 16384) >> 15) + ((sx * b + 16384) >> 15));
            int32_t t = rk_sat16(rk_sat16(ccol[x] - h) - h);
            if (keep != RK_PQ_ONE) t = (t * keep + 128) >> 8;
            ycol[x] = (int16_t)rk_sat16(ycol[x] + t);
            continue;
        }
        int32_t col = (u * nu + v * nv + 256) >> 9;
        col = col > 32767 ? 32767 : col < -32768 ? -32768 : col;
        const int32_t y = ycol[x] + (((ccol[x] - col) * keep + 128) >> 8);
        ycol[x] = (int16_t)(y > 32767 ? 32767 : y < -32768 ? -32768 : y);
    }
}

static void rk_pq_luma_detail(int16_t *ycol, const int16_t *ccol, const int16_t *cc, const int16_t *cs,
                              int short_x, int16_t short_c, int16_t short_s,
                              int16_t bc2, int16_t bs2, const int32_t *ucol, const int32_t *vcol, int vneg,
                              int level)
{
#define RK_DETAIL(N, H) rk_pq_luma_detail_v(ycol, ccol, cc, cs, short_x, short_c, short_s, bc2, bs2, ucol, vcol, N, level, H)
    if (rk_chroma_half()) {
        if (vneg) RK_DETAIL(1, 1);
        else RK_DETAIL(0, 1);
    } else if (vneg) RK_DETAIL(1, 0);
    else RK_DETAIL(0, 0);
#undef RK_DETAIL
}

#if RK_NEON
/* rk_pq_luma_detail from 16-bit u, v (rk_line_narrow): the same integers. Full lines only. */
static inline __attribute__((always_inline)) void rk_pq_luma_detail16_v(int16_t *ycol, const int16_t *ccol, const int16_t *cc,
                              const int16_t *cs, int16_t bn, int16_t sn, const int16_t *ucol, const int16_t *vcol,
                              const int vneg, const int32_t keep, const int half)
{
    if (half) {
        RK_UNROLL2
        for (int x = 0; x < g_decode_width; x += 16) {
            const struct rk_pair_colour a = rk_pair_colour8(vrshrq_n_s16(vld1q_s16(ucol + x / 2), 2),
                                                            vrshrq_n_s16(vld1q_s16(vcol + x / 2), 2), bn, sn, vneg);
            const int16x8_t y0 = rk_pair_detail8(vld1q_s16(ycol + x), vld1q_s16(ccol + x), vld1q_s16(cc + x),
                                                 vld1q_s16(cs + x), vzip1q_s16(a.a, a.a), vzip1q_s16(a.b, a.b), keep);
            const int16x8_t y1 = rk_pair_detail8(vld1q_s16(ycol + x + 8), vld1q_s16(ccol + x + 8), vld1q_s16(cc + x + 8),
                                                 vld1q_s16(cs + x + 8), vzip2q_s16(a.a, a.a), vzip2q_s16(a.b, a.b), keep);
            vst1q_s16(ycol + x, y0);
            vst1q_s16(ycol + x + 8, y1);
        }
        return;
    }
    RK_UNROLL2
    for (int x = 0; x < g_decode_width; x += 8) {
        const int16x8_t c = vld1q_s16(cc + x), s = vld1q_s16(cs + x);
        const int16x8_t nu = vrshrn_high_n_s32(vrshrn_n_s32(vmlal_n_s16(vmull_n_s16(vget_low_s16(c), bn), vget_low_s16(s), sn), 14),
                                               vmlal_high_n_s16(vmull_high_n_s16(c, bn), s, sn), 14);
        const int16x8_t nv = vrshrn_high_n_s32(vrshrn_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(c), sn), vget_low_s16(s), bn), 14),
                                               vmlsl_high_n_s16(vmull_high_n_s16(c, sn), s, bn), 14);
        const int16x8_t u = vrshrq_n_s16(vld1q_s16(ucol + x), 2), v = vrshrq_n_s16(vld1q_s16(vcol + x), 2);
        int32x4_t cl = vmull_s16(vget_low_s16(u), vget_low_s16(nu)), ch = vmull_high_s16(u, nu);
        if (vneg) {
            cl = vmlsl_s16(cl, vget_low_s16(v), vget_low_s16(nv));
            ch = vmlsl_high_s16(ch, v, nv);
        } else {
            cl = vmlal_s16(cl, vget_low_s16(v), vget_low_s16(nv));
            ch = vmlal_high_s16(ch, v, nv);
        }
        const int16x8_t col = vqrshrn_high_n_s32(vqrshrn_n_s32(cl, 9), ch, 9);
        const int16x8_t k = vld1q_s16(ccol + x), y = vld1q_s16(ycol + x);
        if (keep == RK_PQ_ONE) {
            vst1q_s16(ycol + x, vqsubq_s16(vaddq_s16(y, k), col));      /* y + k = raw - blank fits */
        } else {
            const int32x4_t dl = vrshrq_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(k), (int16_t)keep), vget_low_s16(col), (int16_t)keep), 8);
            const int32x4_t dh = vrshrq_n_s32(vmlsl_high_n_s16(vmull_high_n_s16(k, (int16_t)keep), col, (int16_t)keep), 8);
            vst1q_s16(ycol + x, vqmovn_high_s32(vqmovn_s32(vaddw_s16(dl, vget_low_s16(y))), vaddw_high_s16(dh, y)));
        }
    }
}

static void rk_pq_luma_detail16(int16_t *ycol, const int16_t *ccol, const int16_t *cc, const int16_t *cs,
                                int16_t bc2, int16_t bs2, const int16_t *ucol, const int16_t *vcol, int vneg, int level)
{
    const int32_t keep = level >= RK_PQ_ONE / 2 ? 0 : (RK_PQ_ONE / 2 - level) * 2;
    const int64_t g2 = (int64_t)bc2 * bc2 + (int64_t)bs2 * bs2;
    if (!keep || g2 < 263169) return;
    const int16_t bn = (int16_t)(((int64_t)bc2 << 24) / g2), sn = (int16_t)(((int64_t)bs2 << 24) / g2);
#define RK_DETAIL(N, K, H) rk_pq_luma_detail16_v(ycol, ccol, cc, cs, bn, sn, ucol, vcol, N, K, H)
#define RK_DETAIL_K(N, H) do { if (keep == RK_PQ_ONE) RK_DETAIL(N, RK_PQ_ONE, H); else RK_DETAIL(N, keep, H); } while (0)
    if (rk_chroma_half()) {
        if (vneg) RK_DETAIL_K(1, 1);
        else RK_DETAIL_K(0, 1);
    } else if (vneg) RK_DETAIL_K(1, 0);
    else RK_DETAIL_K(0, 0);
#undef RK_DETAIL_K
#undef RK_DETAIL
}
#endif

/* docs/NEON-AUDIT.md, "Two decode workers": a line is decoded in two halves.
 *
 * rk_line_front: everything that needs only the line itself (its samples, the tables, the level
 * of its field): the samples, declick and FIR, the sync-tip and porch levels, the burst sums, the
 * pixel positions, the comb and the chroma, which is demodulated on the free-running subcarrier
 * (p = c cos, q = c sin) and low-passed along the line there. This is ~3/4 of the work, and the
 * decode workers run it for different lines at once.
 *
 * rk_line_back: what carries state from line to line, in line order: the field's picture level,
 * the colour killer and PAL switch, the black level, the burst rotation of the filtered p, q
 * into u, v (the filters are linear, so rotating after them is the same up to rounding), the
 * vertical filters, the matrix and the row. */
/* The front's working memory (one per worker, cache-line aligned; the back never reads it). */
struct rk_front_scratch {
    union {
        struct {
            int16_t lbuf[RK_FX_WARM + 2048 + 2], xbuf[RK_FX_WARM + 2048 + 2];
            uint8_t bbuf[RK_FX_WARM + 2048];
        };
        int16_t chroma[RK_FIELD_MAX_WIDTH * 8];             /* rk_front_chroma, after the fronts */
    };
} __attribute__((aligned(64)));

/* What the front leaves for the back (one per line of a worker's batch).
 * Up to ~12.8 KiB per line at 1600 pixels: cp/cq are int16_t (|p|,|q| < 2^15) and
 * short-line subcarrier clamping is represented by (short_x, short_c, short_s) instead of 2.5 KiB. */
struct rk_front {
    int16_t ya[RK_FIELD_MAX_WIDTH], ccol[RK_FIELD_MAX_WIDTH];       /* comb luma (blank not yet taken off), chroma */
    int16_t cp[RK_FIELD_MAX_WIDTH], cq[RK_FIELD_MAX_WIDTH];         /* chroma x cos / x sin, low-passed (rk_chroma_cols) */
    uint16_t top;                                   /* the line's largest |FM code|, 128: not known or clicks */
    uint16_t short_x;                               /* g_decode_width on nominal lines; clamp index if short */
    int16_t short_c, short_s;                       /* clamped subcarrier value for x >= short_x */
    float blank_f, inv;                             /* the line's own levels (C2) */
    float noise;                                    /* the sync tip's noise / span^2, or < 0 */
    unsigned clicks;
    int64_t sc, ss;                                 /* the burst sums */
    int cn;
    int level;                                      /* the picture level the line is decoded at */
    int chroma;                                     /* cp / cq hold the chroma */
    int lpf;                                        /* the picture low-pass is still to run on cp / cq */
} __attribute__((aligned(64)));

#if RK_NEON
/* Whether this line's u, v surely fit 16 bits. A line of codes up to top is at most
 * top 25939 / 256 in Q12, x 47242 / 32768 (the largest FIR's L1 norm) behind the FIR: lb. The comb's
 * chroma (2 raw - prev - next) / 4 and its two low-passed products (one vector of c, s) stay
 * within that; the burst turns and scales them by |(bc2, bs2)| / 4096. 24: the roundings.
 * y + chroma = raw - blank must fit as well (rk_pq_luma_detail16). */
static int rk_line_narrow(const struct rk_front *f, int32_t bc2, int32_t bs2, int32_t blank)
{
    if (f->top > 127) return 0;
    const int64_t lb = (int64_t)f->top * 25939 / 256 * 47242 / 32768 + 24;
    const int64_t lim = 32700ll * 4096;
    return lb * lb * ((int64_t)bc2 * bc2 + (int64_t)bs2 * bs2) < lim * lim && lb + (blank < 0 ? -blank : blank) < 32700;
}
#endif

#define RK_DECODE_WORKERS_MAX 4
/* Latency (2026-12-13): a worker takes up to RK_DECODE_BATCH queued lines at once, runs their
 * fronts, waits for its turn once and runs their backs. Four lines per batch, up to 1600 pixels per line. */
#define RK_DECODE_BATCH 4
static struct rk_front g_front[RK_DECODE_WORKERS_MAX][RK_DECODE_BATCH] __attribute__((aligned(64)));
static struct rk_front_scratch g_scratch[RK_DECODE_WORKERS_MAX] __attribute__((aligned(64)));
_Static_assert(RK_DECODE_WORKERS_MAX == RK_CVBS_WORKERS_MAX, "worker counts");
static uint64_t g_worker_ticks[RK_DECODE_WORKERS_MAX];   /* each worker adds to its own */

static void rk_worker_add(int me, uint64_t ticks)
{
    __atomic_fetch_add(&g_worker_ticks[me], ticks, __ATOMIC_RELAXED);
}

int rk_cvbs_worker_take(uint64_t out[RK_CVBS_WORKERS_MAX])
{
    static uint64_t last[RK_DECODE_WORKERS_MAX];
    int n = __atomic_load_n(&g_lq.workers, __ATOMIC_RELAXED);
    if (n > RK_DECODE_WORKERS_MAX) n = RK_DECODE_WORKERS_MAX;
    for (int i = 0; i < RK_DECODE_WORKERS_MAX; i++) {
        uint64_t total = __atomic_load_n(&g_worker_ticks[i], __ATOMIC_RELAXED);
        out[i] = total - last[i];
        last[i] = total;
    }
    return n;
}

/* The fronts' last step in the picture modes, for up to RK_DECODE_BATCH lines at once: the chroma
 * low-pass along each line (rk_front.lpf). */
static void rk_front_chroma(struct rk_front *const *f, unsigned n, struct rk_front_scratch *s)
{
    (void)s;
    for (unsigned i = 0; i < n; i++) {
        if (!f[i]->lpf) continue;
#if RK_NEON
        const int strong = f[i]->level >= RK_PQ_ONE / 2;
        int16_t *col[8];
        unsigned c = 0;
        for (unsigned k = i; k < n && c < 8; k++) {
            if (!f[k]->lpf || (f[k]->level >= RK_PQ_ONE / 2) != strong) continue;
            col[c++] = f[k]->cp;
            col[c++] = f[k]->cq;
            if (k != i) f[k]->lpf = 0;
        }
        if (c > 2) {
            for (unsigned k = c; k < 8; k++) col[k] = col[k - 2];
            rk_pq_chroma8(col, s->chroma, f[i]->level);
        } else
#endif
            rk_pq_chroma(f[i]->cp, f[i]->cq, f[i]->level);
        f[i]->lpf = 0;
    }
}

/* ycol = ya - blank, saturated (the comb's luma, as rk_fx_comb gave it before the split) */
static void rk_fx_unblank(const int16_t *ya, int32_t blank, int16_t *ycol)
{
    int x = 0;
#if RK_NEON
    const int16x8_t vb = vdupq_n_s16((int16_t)blank);
    RK_UNROLL4
    for (; x + 8 <= g_decode_width; x += 8) vst1q_s16(ycol + x, vqsubq_s16(vld1q_s16(ya + x), vb));
#endif
    for (; x < g_decode_width; x++) {
        int32_t yv = ya[x] - blank;
        ycol[x] = (int16_t)(yv > 32767 ? 32767 : yv < -32768 ? -32768 : yv);
    }
}

/* The video LPF at High and Full, where no detail filter follows the porch: the eight taps
 * a p^t factor into a (1 + p z^-1)(1 + p^2 z^-2)(1 + p^4 z^-4), three multiplies in 16-bit lanes
 * instead of eight in 32. Every sum stays below 12970 / alpha < 24400. Writes out[0..n-1] from
 * x[-7..n-1]; the NEON loop reads from x[-8]. */
static inline int32_t rk_fx_mulq15(int32_t a, int32_t b) { return (a * b + 16384) >> 15; }
static inline int32_t rk_fx_lpf2(const int16_t *x)
{
    const int32_t a = x[0] + rk_fx_mulq15(x[-1], TX.pole[0]), b = x[-2] + rk_fx_mulq15(x[-3], TX.pole[0]);
    return a + rk_fx_mulq15(b, TX.pole[1]);
}
static void rk_fx_lpf(const int16_t *x, int16_t *out, int n)
{
    int j = 0;
#if RK_NEON
    if (n >= 8) {
        const int16x8_t k = vcombine_s16(vld1_s16(TX.pole), vdup_n_s16(0));
        int16x8_t x0 = vld1q_s16(x - 8), z = vdupq_n_s16(0);
        /* the lanes these two still miss (x[-9] and before) reach no output */
        int16x8_t y0 = vaddq_s16(x0, vqrdmulhq_laneq_s16(vextq_s16(z, x0, 7), k, 0));
        int16x8_t w0 = vaddq_s16(y0, vqrdmulhq_laneq_s16(vextq_s16(z, y0, 6), k, 1));
#define RK_LPF4(D, S, P, B, K) do { /* D = S + pole K x the vector B lanes earlier (P: the one before S) */ \
            D##0 = vqrdmulhq_laneq_s16(vextq_s16(P, S##0, 8 - (B)), k, K); \
            D##1 = vqrdmulhq_laneq_s16(vextq_s16(S##0, S##1, 8 - (B)), k, K); \
            D##2 = vqrdmulhq_laneq_s16(vextq_s16(S##1, S##2, 8 - (B)), k, K); \
            D##3 = vqrdmulhq_laneq_s16(vextq_s16(S##2, S##3, 8 - (B)), k, K); \
            D##0 = vaddq_s16(S##0, D##0); D##1 = vaddq_s16(S##1, D##1); \
            D##2 = vaddq_s16(S##2, D##2); D##3 = vaddq_s16(S##3, D##3); \
        } while (0)
        /* stage by stage over four vectors: within a stage nothing waits for anything */
        for (; j + 32 <= n; j += 32) {
            const int16x8_t a0 = vld1q_s16(x + j), a1 = vld1q_s16(x + j + 8);
            const int16x8_t a2 = vld1q_s16(x + j + 16), a3 = vld1q_s16(x + j + 24);
            int16x8_t b0, b1, b2, b3, c0, c1, c2, c3, d0, d1, d2, d3;
            RK_LPF4(b, a, x0, 1, 0);
            RK_LPF4(c, b, y0, 2, 1);
            RK_LPF4(d, c, w0, 4, 2);
            d0 = vqrdmulhq_laneq_s16(d0, k, 3); d1 = vqrdmulhq_laneq_s16(d1, k, 3);
            d2 = vqrdmulhq_laneq_s16(d2, k, 3); d3 = vqrdmulhq_laneq_s16(d3, k, 3);
            vst1q_s16(out + j, d0); vst1q_s16(out + j + 8, d1);
            vst1q_s16(out + j + 16, d2); vst1q_s16(out + j + 24, d3);
            x0 = a3;
            y0 = b3;
            w0 = c3;
        }
#undef RK_LPF4
        for (; j + 8 <= n; j += 8) {
            const int16x8_t x1 = vld1q_s16(x + j);
            const int16x8_t y1 = vaddq_s16(x1, vqrdmulhq_laneq_s16(vextq_s16(x0, x1, 7), k, 0));
            const int16x8_t w1 = vaddq_s16(y1, vqrdmulhq_laneq_s16(vextq_s16(y0, y1, 6), k, 1));
            const int16x8_t v1 = vaddq_s16(w1, vqrdmulhq_laneq_s16(vextq_s16(w0, w1, 4), k, 2));
            vst1q_s16(out + j, vqrdmulhq_laneq_s16(v1, k, 3));
            x0 = x1;
            y0 = y1;
            w0 = w1;
        }
    }
#endif
    for (; j < n; j++)
        out[j] = (int16_t)rk_fx_mulq15(rk_fx_lpf2(x + j) + rk_fx_mulq15(rk_fx_lpf2(x + j - 4), TX.pole[2]), TX.pole[3]);
}

/* out[from..stop-1] = the eight-tap FIR h (Q15) over x; reads from x[from - 8]. */
static void rk_fx_fir(const int16_t *x, int16_t *out, int from, int stop, const int32_t *h)
{
    int j = from;
#if RK_NEON
    /* the taps stay in one register (by-element MACs), the loop over them is unrolled */
    const int16x8_t ht = vcombine_s16(vmovn_s32(vld1q_s32(h)), vmovn_s32(vld1q_s32(h + 4)));
    int16x8_t before = vld1q_s16(x + j - 8);     /* x is RK_FX_WARM samples into its buffer */
#define RK_FIR_TAP(T) do { \
        v0 = vextq_s16(before, x0, 8 - (T)); v1 = vextq_s16(x0, x1, 8 - (T)); \
        a0 = vmlal_laneq_s16(a0, vget_low_s16(v0), ht, (T)); a1 = vmlal_high_laneq_s16(a1, v0, ht, (T)); \
        a2 = vmlal_laneq_s16(a2, vget_low_s16(v1), ht, (T)); a3 = vmlal_high_laneq_s16(a3, v1, ht, (T)); \
    } while (0)
    /* two vectors at once: each sum is a chain of eight MACs, the other three fill its waits */
    for (; j + 8 <= stop; j += 16) {
        const int two = j + 16 <= stop;
        const int16x8_t x0 = vld1q_s16(x + j), x1 = two ? vld1q_s16(x + j + 8) : x0;
        int16x8_t v0, v1;
        int32x4_t a0 = vmull_laneq_s16(vget_low_s16(x0), ht, 0), a1 = vmull_high_laneq_s16(x0, ht, 0);
        int32x4_t a2 = vmull_laneq_s16(vget_low_s16(x1), ht, 0), a3 = vmull_high_laneq_s16(x1, ht, 0);
        RK_FIR_TAP(1); RK_FIR_TAP(2); RK_FIR_TAP(3); RK_FIR_TAP(4);
        RK_FIR_TAP(5); RK_FIR_TAP(6); RK_FIR_TAP(7);
        vst1q_s16(out + j, vrshrn_high_n_s32(vrshrn_n_s32(a0, 15), a1, 15));
        if (!two) { j += 8; break; }
        vst1q_s16(out + j + 8, vrshrn_high_n_s32(vrshrn_n_s32(a2, 15), a3, 15));
        before = x1;
    }
#undef RK_FIR_TAP
#endif
    for (; j < stop; j++) {
        int32_t acc = 16384;
        for (int t = 0; t < RK_FX_TAPS; t++) acc += h[t] * x[j - t];
        out[j] = (int16_t)(acc >> 15);
    }
}

static void rk_line_front(const struct rk_line_rec *r, struct rk_front *f, struct rk_front_scratch *s, int level)
{
    int16_t *lbuf = s->lbuf, *xbuf = s->xbuf;
    uint8_t *bbuf = s->bbuf;
    const int is_pal = r->is_pal;
    const int n = r->line_len;
    const float fs = (float)r->sample_rate_hz;
    const float us_to_s = fs * 1e-6f;
    const float fsc = is_pal ? 4433618.75f : 3579545.45f;
    const float sc_half_f = 0.5f * fs / fsc;
    const int pq_on = g_pq_mode != 0;
    unsigned pq_clicks = 0;
    f->level = level;
    f->chroma = 0;
    f->lpf = 0;
    f->cn = 0;
    f->noise = -1.0f;
    f->clicks = 0;
    f->top = 128;

    /* 1. the line's samples: FM_S8 -> Q12 radians, declick, the video LPF. Only the stretch the
     * burst and the pixels read: [lo, hi). The eight-tap FIR has no feedback
     * between output samples; the declick is a forward fill (a click repeats the last good value). */
    int16_t *lb = lbuf + RK_FX_WARM;
    const int declick = g_st.declick;
    const int32_t sgn = r->invert ? -25939 : 25939;            /* pi / 127 in Q20 (Q12 << 8) */
    /* from the sync tip: its level is measured again here (relevel) */
    int lo = (int)(0.8f * us_to_s);
    int hi = (int)(TX.last + sc_half_f) + 3;
    if (hi > n) hi = n;
    if (lo > hi) lo = hi;
    uint64_t a = r->start + (uint64_t)lo;
    uint64_t a0 = a >= r->valid + RK_FX_WARM ? a - RK_FX_WARM : r->valid;
    if (a0 > a) a0 = a;
    int16_t *xs = xbuf + RK_FX_WARM;                           /* xs[j]: sample lo + j */
    int head = (int)(a - a0);
    int32_t last = 0;
    int cnt = hi - lo + head;
    int small = 0;                            /* no code over RK_FX_SMALL_PEAK on the line */
    {
        const uint8_t *src = rk_feed_bytes(a0, cnt, bbuf);
        int16_t *dst = xs - head;
        int j = 0, click = 0;                 /* any sample of the line clicks: most have none */
#if RK_NEON
        uint8x16_t peak = vdupq_n_u8(0);
        for (; j + 16 <= cnt; j += 16) {
            const int8x16_t b = vld1q_s8((const int8_t *)src + j);
            peak = vmaxq_u8(peak, vreinterpretq_u8_s8(vabsq_s8(b)));
            vst1q_s16(dst + j, rk_decode_q12x8(vget_low_s8(b), (int16_t)sgn));
            vst1q_s16(dst + j + 8, rk_decode_q12x8(vget_high_s8(b), (int16_t)sgn));
        }
        if (j < cnt && cnt >= 16) {
            /* The last vector may overlap the preceding one. Neither
             * the maximum nor the element-wise conversion depends on order. */
            const int8x16_t b = vld1q_s8((const int8_t *)src + cnt - 16);
            peak = vmaxq_u8(peak, vreinterpretq_u8_s8(vabsq_s8(b)));
            vst1q_s16(dst + cnt - 16, rk_decode_q12x8(vget_low_s8(b), (int16_t)sgn));
            vst1q_s16(dst + cnt - 8, rk_decode_q12x8(vget_high_s8(b), (int16_t)sgn));
            j = cnt;
        }
        const int top = (int)vmaxvq_u8(peak);
        click = top >= TX.first_click;
        small = cnt >= 16 && top <= RK_FX_SMALL_PEAK;
        if (cnt >= 16 && !click) f->top = (uint16_t)top;
#endif
        for (; j < cnt; j++) {
            dst[j] = rk_decode_q12(src[j], sgn);
            click |= TX.clk[src[j]];
        }
        if (!click) {
            /* nothing to repair */
        } else if (declick && TX.first_click <= 255 && pq_on) {
            pq_clicks = rk_pq_declick(src, dst, cnt);
        } else if (declick && TX.first_click <= 255) {
            j = 0;
#if RK_NEON
            /* 16 codes at a time; a block with a click is stepped through below */
            const uint8x16_t thr = vdupq_n_u8((uint8_t)TX.first_click);
            for (; j + 16 <= cnt; j += 16) {
                uint8x16_t mag = vreinterpretq_u8_s8(vabsq_s8(vld1q_s8((const int8_t *)src + j)));
                if (vmaxvq_u8(vcgeq_u8(mag, thr)) == 0) {
                    last = dst[j + 15];
                    continue;
                }
                for (int t = j; t < j + 16; t++) {
                    if (TX.clk[src[t]]) dst[t] = (int16_t)last;
                    else last = dst[t];
                }
            }
#endif
            for (; j < cnt; j++) {
                if (TX.clk[src[j]]) dst[j] = (int16_t)last;
                else last = dst[j];
            }
        }
        for (int j = head; j < (int)RK_FX_WARM; j++) xs[-j - 1] = dst[0];   /* before a gap: hold */
    }
    {
        /* At 15.36 MS/s keep the original sync/porch/burst response,
         * then use the same eight MACs to compensate the luma comb's
         * roll-off. Unity DC, peak 1.20 near 2 MHz, roll off above 5 MHz.
         * Row k is row 0 delayed by k/16 sample (rk_line_rec.delay), fitted up to 4.8 MHz: within
         * 4 % and 2 degrees of it there. rk_line_back takes the delay off the burst's phase.
         * Q15 L1 norm at most 47242, first-difference norm 59522 including ends.
         * With |xs| <= 12970 output and NEON lerp deltas fit int16. */
        static const int32_t detail[16][RK_FX_TAPS] = {
            { 19386, 16136, 2021, -1945, -2396, -1991, -266, 1823 },
            { 17687, 17819, 2081, -1720, -2380, -2144, -426, 1851 },
            { 16012, 19313, 2302, -1511, -2378, -2236, -625, 1891 },
            { 14375, 20603, 2680, -1314, -2388, -2271, -857, 1940 },
            { 12786, 21688, 3210, -1129, -2407, -2257, -1117, 1994 },
            { 11259, 22555, 3885, -951, -2433, -2198, -1398, 2049 },
            { 9803, 23204, 4696, -777, -2463, -2102, -1694, 2101 },
            { 8427, 23636, 5632, -604, -2495, -1976, -1998, 2146 },
            { 7140, 23850, 6679, -426, -2525, -1826, -2306, 2182 },
            { 5948, 23848, 7824, -238, -2552, -1658, -2610, 2206 },
            { 4855, 23643, 9049, -35, -2573, -1480, -2905, 2214 },
            { 3866, 23243, 10336, 189, -2586, -1296, -3188, 2204 },
            { 2982, 22656, 11667, 442, -2590, -1112, -3452, 2175 },
            { 2205, 21899, 13021, 728, -2582, -933, -3695, 2125 },
            { 1532, 20988, 14376, 1056, -2562, -762, -3913, 2053 },
            { 962, 19937, 15713, 1431, -2529, -603, -4102, 1959 },
        };
        int j = 0;
        if (r->sample_rate_hz != 15360000u) {
            rk_fx_lpf(xs, lb + lo, hi - lo);
            j = hi - lo;
        }
        while (j < hi - lo) {
            /* 128 + lo = sample 140, between porch end and first Y tap. */
            int active = j >= 128;
            int stop = !active && hi-lo > 128 ? 128 : hi-lo;
            const int32_t *h = active ? detail[r->delay] : TX.taps;
            rk_fx_fir(xs, lb + lo, j, stop, h);
            j = stop;
        }
    }
    for (int j = hi; j < n + 2; j++) lb[j] = lb[hi - 1 > lo ? hi - 1 : lo];
    for (int j = 0; j < lo; j++) lb[j] = lb[lo];
    float blank_f = r->blank_avg, inv = r->inv_video_span;
    {
        /* C2: rk_line_begin's levels, on these samples (Q12) instead of the sync stage's
         * 3.84 MS/s means: the same windows and the same blend as the float path */
        int st_s0 = (int)(0.8f * us_to_s), st_s1 = (int)(3.9f * us_to_s);
        int bs0 = r->bp_s0, bs1 = r->bp_s1;
        if (st_s1 >= n) st_s1 = n - 1;
        int64_t ss = 0, sb = 0;
        for (int i = st_s0; i < st_s1; i++) ss += lb[i];
        for (int i = bs0; i < bs1; i++) sb += lb[i];
        float sync_avg = st_s1 > st_s0 ? (float)ss / (4096.0f * (float)(st_s1 - st_s0)) : r->sync_level;
        blank_f = bs1 > bs0 ? (float)sb / (4096.0f * (float)(bs1 - bs0))
                            : sync_avg + 0.286f * (r->white_level - r->sync_level);
        float line_sync_h = blank_f - sync_avg, glob_span = r->glob_span;
        float video_span = glob_span * 0.7143f;
        if (line_sync_h > glob_span * 0.14f && line_sync_h < glob_span * 0.45f)
            video_span = 0.65f * (line_sync_h * 2.5f) + 0.35f * video_span;
        /* Auto: a dark scene may have no white at all. When sync exceeds
         * 45% of the envelope the blend drops out. Allow up to 1.25x
         * nominal gain at that boundary, tapering back toward 40 IRE
         * sync as the envelope shrinks to just the sync pulse. */
        else if (g_pq_mode == 1 && line_sync_h >= glob_span * 0.45f && line_sync_h <= glob_span) {
            video_span = 2.0f * line_sync_h + (line_sync_h - glob_span * 0.45f);
        }
        if (video_span < 0.04f) video_span = 0.04f;
        inv = 1.0f / video_span;
        /* picture: the noise on the sync tip (raw samples, xs[j] = sample lo + j), as a share of
         * the video span: half the mean squared step is the noise power of one sample */
        int m = (st_s1 < hi ? st_s1 : hi) - lo;
        if (m > 8) {
            int64_t q = 0;
            for (int j = 1; j < m; j++) {
                int32_t dlt = xs[j] - xs[j - 1];
                q += (int64_t)dlt * dlt;
            }
            const float per = (float)q / (2.0f * 16777216.0f * (float)(m - 1));
            f->noise = per * inv * inv;
            f->clicks = pq_clicks;
        }
    }
    f->blank_f = blank_f;
    f->inv = inv;
    int32_t blank = rk_fx_round(blank_f * 4096.0f);
    if (blank > 32767) blank = 32767;
    if (blank < -32768) blank = -32768;

    /* 2. the colour burst sums (the killer, in rk_line_back, judges them) */
    const int bp_s0 = r->bp_s0, bp_s1 = r->bp_s1;
    const int colour = r->enable_color && fs >= 10000000.0f && bp_s1 > bp_s0 + 12;
    if (colour) {
        int cb0 = (int)(5.3f * us_to_s);
        int cb1 = (int)(7.8f * us_to_s);
        if (cb1 > n - 1) cb1 = n - 1;
        if (cb1 > RK_FX_BURST) cb1 = RK_FX_BURST;
        int64_t sc = 0, ss = 0;
        int cn = 0;
        for (int i = cb0; i < cb1; i++) {
            int32_t v = lb[i] - blank;
            sc += (int64_t)v * TX.bc[i];
            ss += (int64_t)v * TX.bs[i];
            cn++;
        }
        f->sc = sc;
        f->ss = ss;
        f->cn = cn;
    }

    /* 3. pixel positions: the table, or clamped to this short line (as the float path).
     * Reuse invariant table entries for [0, x_clamp) and compute the clamped boundary once
     * instead of recomputing all trig pairs on every short line. */
    const int16_t *i0 = TX.i0, *ip = TX.ip, *in = TX.in, *f0 = TX.f0, *fp = TX.fp, *fn = TX.fn;
    const int16_t *cc = TX.c, *cs = TX.s;
    int16_t tail[8] = {0}; /* the one clamped position shared by the entire short suffix */
    const int sc_margin = (int)sc_half_f + 2;
    f->short_x = g_decode_width;
    f->short_c = 0;
    f->short_s = 0;
    if (TX.last > (float)(n - sc_margin - 2)) {
        const float w_sc = TWO_PI_F * fsc / fs;
        const float act_start = (is_pal ? 10.6f : 9.75f) * us_to_s;
        const float step = ((is_pal ? 52.0f : 52.4f) * us_to_s) / (float)g_decode_width;
        float fmax = (float)(n - sc_margin - 2);
        if (fmax < 0.0f) fmax = 0.0f;
        int x_clamp = 0;
        if (fmax >= (float)sc_margin) {
            if (fmax >= act_start) {
                x_clamp = (int)((fmax - act_start) / step);
                if (x_clamp > g_decode_width) x_clamp = g_decode_width;
                while (x_clamp < g_decode_width && act_start + (float)x_clamp * step <= fmax) x_clamp++;
                while (x_clamp > 0 && act_start + (float)(x_clamp - 1) * step > fmax) x_clamp--;
            }
        }
        if (x_clamp < g_decode_width) {
            rk_fx_pixel(fmax, sc_half_f, w_sc, 0, &tail[0], &tail[1], &tail[2], &tail[3],
                        &tail[4], &tail[5], &tail[6], &tail[7]);
            if (tail[2] < 0) { tail[2] = 0; tail[3] = 0; }
            if (tail[4] > n) { tail[4] = (int16_t)n; tail[5] = 0; }
            f->short_x = (uint16_t)x_clamp;
            f->short_c = tail[6];
            f->short_s = tail[7];
        }
    }

    /* 4. fused luma comb + chroma subcarrier mixing, then chroma LPF */
    const int do_chroma = colour && f->cn > 8 && g_pq_mode != 2;
    /* Detail restoration is the only consumer of ccol and returns at half PQ.
     * Keep mixing in registers but omit its redundant store when unnecessary. */
    const int keep_detail = do_chroma && pq_on && level < RK_PQ_ONE / 2;
    rk_fx_comb_chroma(lb, i0, f0, ip, fp, in, fn, (int)f->short_x, tail, cc, cs, f->ya, keep_detail ? f->ccol : 0,
                      do_chroma ? f->cp : 0, do_chroma ? f->cq : 0, small);
    if (do_chroma) {
        int16_t *cp = f->cp, *cq = f->cq;
        if (g_detail960 || rk_chroma_quarter()) {
            rk_chroma_decimate(cp, cq, rk_chroma_cols(), pq_on && level >= RK_PQ_ONE / 2);
        } else if (pq_on) {
            f->lpf = 1;   /* rk_front_chroma: with the batch's other lines */
        } else {
            /* the float path's 1-pole chroma LPF (0.70 / 0.30) */
            int32_t pf = 0, qf = 0;
            for (int x = 0; x < rk_chroma_cols(); x++) {
                pf += (((int32_t)cp[x] - pf) * 9830 + 16384) >> 15;
                qf += (((int32_t)cq[x] - qf) * 9830 + 16384) >> 15;
                cp[x] = (int16_t)pf;
                cq[x] = (int16_t)qf;
            }
        }
        f->chroma = 1;
    }
}

static void rk_line_back(fm_cvbs_demod_t *d, const struct rk_line_rec *r, struct rk_front *f, int nv12,
                         uint8_t *ny, uint8_t *nuv)
{
    int16_t *const ycol = f->ya;   /* reuse f->ya in-place after rk_ntsc_black() */
    static uint8_t y8[RK_FIELD_MAX_WIDTH], cb8[RK_FIELD_MAX_WIDTH], cr8[RK_FIELD_MAX_WIDTH];
    static int32_t urot[RK_FIELD_MAX_WIDTH], vrot[RK_FIELD_MAX_WIDTH];
    const int32_t *ucol = urot, *vcol = vrot;
#if RK_NEON
    const int16_t *u16 = g_pq_vc16.u, *v16 = g_pq_vc16.v;     /* narrow */
#endif
    /* rk_chroma_quarter: the colour of the line in pairs */
    static union { int16_t s[RK_FIELD_MAX_WIDTH / 2]; int32_t l[RK_FIELD_MAX_WIDTH / 2]; } upair, vpair;
    const int is_pal = r->is_pal;
    const int n = r->line_len;
    const float fs = (float)r->sample_rate_hz;
    uint32_t *row = nv12 ? 0 : &d->fb[r->v.row * CVBS_OUT_W];
    struct rk_nv12_out o;
    const float fsc = is_pal ? 4433618.75f : 3579545.45f;
    rk_pq_field(r->v.frames_completed);
    const int pq_on = g_pq_mode != 0, pq_level = f->level;
    if (f->noise >= 0.0f) {
        g_pq.acc += f->noise;
        g_pq.lines++;
        g_pq.clicks += f->clicks;
    }
    float blank_f = f->blank_f, inv = f->inv;

    /* 2. the colour burst, as rk_line_decode (amplitudes from the integer sums) */
    int use_chroma = 0, pal_vneg = 0;
    float burst_cos = 1.0f, burst_sin = 0.0f, acc_gain = 1.0f;
    if (f->cn > 8) {
        const float k = 2.0f * inv / (4096.0f * 16384.0f * (float)f->cn);
        float acc_c = (float)f->sc * k, acc_s = (float)f->ss * k;
        float amp2 = acc_c * acc_c + acc_s * acc_s;
        d->last_burst_amp = amp2;
        if (g_acc_on ? rk_acc_burst(&acc_c, &acc_s, amp2, r->start, is_pal, fs, fsc, n, &acc_gain, r->v.frames_completed, r->v.row)
                     : (amp2 > 0.014f && amp2 < 0.16f)) {
            amp2 = acc_c * acc_c + acc_s * acc_s;
            float rr = amp2;
            for (int it = 0; it < 5; it++) rr = 0.5f * (rr + amp2 / (rr + 1e-9f));
            float inv_amp = 1.0f / (rr + 1e-6f);
            burst_cos = -acc_c * inv_amp;
            burst_sin = -acc_s * inv_amp;
            if (is_pal) {
                /* back onto the mean burst axis (-U), and V the right way up */
                pal_vneg = rk_pal_switch(acc_c, acc_s, r->start, fs, fsc, n);
                const float h = 0.70710678f, sn = pal_vneg ? h : -h;
                const float rc = burst_cos * h - burst_sin * sn;
                burst_sin = burst_sin * h + burst_cos * sn;
                burst_cos = rc;
            }
            use_chroma = f->chroma;
            d->color_locked = 1;
        } else {
            d->color_locked = 0;
        }
    } else if (g_acc_on) {
        (void)rk_smart_color_update(&g_acc.regulation, 0, 0.0f, is_pal ? RK_ACC_NOM2_PAL : RK_ACC_NOM2_NTSC, (unsigned)g_acc_hold);
        d->color_locked = 0;
    }
    if (nv12 && !rk_nv12_begin(&o, &r->v, ny, nuv)) return;   /* no slot: burst only */

    /* Keep burst detection on the instantaneous reference. */
    rk_track_levels(r, &blank_f, &inv);
    int32_t blank = rk_fx_round(blank_f * 4096.0f);
    if (blank > 32767) blank = 32767;
    if (blank < -32768) blank = -32768;

    /* 4. the comb's luma off black, the colour, the matrix, the row */
    const float black = g_acc_on && !is_pal ?
        rk_ntsc_black(f->ya, blank, inv, r->v.row, r->v.frames_completed) : 0.0f;
    if (black > 0.0f) {
        /* NTSC: black above blanking (the burst read blanking itself) */
        int32_t b2 = blank + rk_fx_round(black / inv * 4096.0f);
        blank = b2 > 32767 ? 32767 : b2;
        inv *= 1.0f / (1.0f - black);
    }
    /* Noise-adaptive black pedestal (Auto/Rescue): on a noisy signal lift the black point by
     * a fraction of the span and rescale the video span, so white stays put and near-black
     * noise is compressed into dark grey instead of clipping to a flat Y=16 blotch. */
    if (pq_on && g_black_lift > 0.0f && pq_level > 0) {
        const float lift = g_black_lift * (float)pq_level * (1.0f / (float)RK_PQ_ONE);
        if (lift > 0.0f) {
            blank -= rk_fx_round(lift * 4096.0f / inv);
            inv *= 1.0f / (1.0f + lift);
        }
    }
    rk_fx_unblank(f->ya, blank, ycol);
    /* picture: the colour the level leaves (grey: no chroma at all); its luma low-pass below,
     * after the luma detail is back */
    const int pq_sat = rk_pq_sat();
    if (!pq_sat) use_chroma = 0;
    struct rk_fx_mat m;
    /* cvbs_acc: the ACC gain and the calibration go into the matrix (its shift has the room) */
    rk_fx_matrix(inv, (g_acc_on && use_chroma ? acc_gain * g_chroma * (is_pal ? RK_ACC_CAL_PAL : RK_ACC_CAL) : 1.0f) *
                      (pq_sat < 256 ? (float)pq_sat * (1.0f / 256.0f) : 1.0f), &m);
    int fused_rot = 0, narrow = 0;
    int32_t bc2_saved = 0, bs2_saved = 0;
    if (use_chroma) {
        /* 2.45 x the burst reference in Q12 (x the ACC gain) */
        const float cg = 2.45f * (1.0f - black);
        /* Match the burst axes to the active FIR. Its response relative
         * to TX.taps has phase -0.49826 (NTSC), -0.48802 (PAL) radians.
         * The burst projection uses the conjugate response. */
        if (r->sample_rate_hz == 15360000u) {
            float c = is_pal ? 0.88326f : 0.87842f;
            float s = is_pal ? 0.46888f : 0.47790f;
            if (r->delay) {   /* the pixels are read that much earlier than the burst */
                const float part = TWO_PI_F * fsc / fs * (float)r->delay * (1.0f / 16.0f);
                const float pc = fast_cosf(part), ps = fast_sinf(part), c0 = c;
                c = c * pc - s * ps;
                s = s * pc + c0 * ps;
            }
            float rotated = burst_cos * c - burst_sin * s;
            burst_sin = burst_sin * c + burst_cos * s;
            burst_cos = rotated;
        }
        const int32_t bc2 = rk_fx_round(cg * burst_cos * 4096.0f);
        const int32_t bs2 = rk_fx_round(cg * burst_sin * 4096.0f);
        if (nv12 && !pq_on && !rk_chroma_half()) {
            /* No stateful chroma PQ filter: fuse rotation directly into NV12 output (skips ucol/vcol). */
            bc2_saved = bc2;
            bs2_saved = bs2;
            fused_rot = 1;
        } else {
            /* PAL: V the right way up (the vertical filters mix rows) */
            if (pq_on) {
#if RK_NEON
                narrow = nv12 && f->short_x == g_decode_width && rk_line_narrow(f, bc2, bs2, blank);
#endif
                narrow = rk_pq_chroma_vertical_any(f->cp, f->cq, bc2, bs2, pal_vneg, r, pq_level, inv, narrow);
                ucol = g_pq_vc.u;
                vcol = g_pq_vc.v;
#if RK_NEON
                if (rk_chroma_quarter() && narrow) {
                    rk_chroma_expand16(u16, v16, upair.s, vpair.s, rk_chroma_cols());
                    u16 = upair.s;
                    v16 = vpair.s;
                } else
#endif
                if (rk_chroma_quarter()) {
                    rk_chroma_expand32(ucol, upair.l, rk_chroma_cols());
                    rk_chroma_expand32(vcol, vpair.l, rk_chroma_cols());
                    ucol = upair.l;
                    vcol = vpair.l;
                }
#if RK_NEON
                if (narrow)
                    rk_pq_luma_detail16(ycol, f->ccol, TX.c, TX.s, (int16_t)bc2, (int16_t)bs2,
                                        u16, v16, pal_vneg, pq_level);
                else
#endif
                rk_pq_luma_detail(ycol, f->ccol, TX.c, TX.s, (int)f->short_x, f->short_c, f->short_s,
                                  (int16_t)bc2, (int16_t)bs2, ucol, vcol, pal_vneg, pq_level);
            } else {
                rk_fx_rotate(f->cp, f->cq, bc2, bs2, pal_vneg, urot, vrot);
                if (rk_chroma_quarter()) {
                    rk_chroma_expand32(ucol, upair.l, rk_chroma_cols());
                    rk_chroma_expand32(vcol, vpair.l, rk_chroma_cols());
                    ucol = upair.l;
                    vcol = vpair.l;
                }
            }
        }
    }
    if (pq_level) rk_pq_luma(ycol, pq_level);
    if (nv12) {
        if (fused_rot && pal_vneg) rk_fx_rot_yuv_nv12(ycol, f->cp, f->cq, bc2_saved, bs2_saved, 1, &m, &o);
        else if (fused_rot) rk_fx_rot_yuv_nv12(ycol, f->cp, f->cq, bc2_saved, bs2_saved, 0, &m, &o);
#if RK_NEON
        else if (narrow) rk_fx_yuv_nv12_16(ycol, u16, v16, &m, &o);
#endif
        else rk_fx_yuv_nv12(ycol, use_chroma ? ucol : 0, use_chroma ? vcol : 0, &m, &o);
        if (pq_on && use_chroma && g_pq_core > 0 && pq_level > 0) {
            const int thr = (g_pq_core * pq_level + RK_PQ_ONE / 2) / RK_PQ_ONE;
            if (thr > 0) {
                for (int x = 0; x + 1 < g_decode_width; x += 2) {
                    int b = (int)o.uv[x] - 128, c = (int)o.uv[x + 1] - 128;
                    int ab = b < 0 ? -b : b, ac = c < 0 ? -c : c;
                    ab = ab > thr ? ab - thr : 0;
                    ac = ac > thr ? ac - thr : 0;
                    o.uv[x] = (uint8_t)(128 + (b < 0 ? -ab : ab));
                    o.uv[x + 1] = (uint8_t)(128 + (c < 0 ? -ac : ac));
                }
            }
        }
        if (g_dark_colour && g_pq_mode == 1 && o.top) {
            if (use_chroma) rk_dark_chroma(o.y, o.uv, r, pq_level);
            else if (r->v.row < 288u) g_dark.tag[r->v.row / 2u].width = 0;
        }
        rk_pq_vertical_y(o.y, r, pq_level);
        if (g_detail960) rk_detail960_y(o.y, pq_level);
    } else {
        rk_fx_yuv(ycol, use_chroma ? ucol : 0, use_chroma ? vcol : 0, &m, y8, cb8, cr8);
        if (pq_on && use_chroma && g_pq_core > 0 && pq_level > 0) {
            const int thr = (g_pq_core * pq_level + RK_PQ_ONE / 2) / RK_PQ_ONE;
            if (thr > 0) {
                for (int x = 0; x < g_decode_width; x++) {
                    int b = (int)cb8[x] - 128, c = (int)cr8[x] - 128;
                    int ab = b < 0 ? -b : b, ac = c < 0 ? -c : c;
                    ab = ab > thr ? ab - thr : 0;
                    ac = ac > thr ? ac - thr : 0;
                    cb8[x] = (uint8_t)(128 + (b < 0 ? -ab : ab));
                    cr8[x] = (uint8_t)(128 + (c < 0 ? -ac : ac));
                }
            }
        }
        rk_pq_vertical_y(y8, r, pq_level);
        for (int x = 0; x < CVBS_OUT_W; x++)
            row[x] = (uint32_t)y8[x] | (uint32_t)cb8[x] << 8 | (uint32_t)cr8[x] << 16;
    }
}

/* The sink after the pixels: one stage each for the profile, wherever the line runs. */
static uint64_t g_decode_ticks, g_scale_ticks;   /* decoded on the sync thread itself */
static uint64_t g_wait_ticks;                    /* the sync thread waited for the decode thread */
static void rk_line_finish(fm_cvbs_demod_t *d, struct rk_line_rec *r, int on_sync_thread,
                           struct rk_front *f, uint64_t t)
{
    uint8_t *ny = 0, *nuv = 0;
    int nv12 = g_nv12_target != 0;
    if (nv12 && !g_nv12_target(&r->v, &ny, &nuv)) ny = nuv = 0;
    rk_line_back(d, r, f, nv12, ny, nuv);
    r->v.color_locked = d->color_locked;
    uint64_t decoded = rk_tick();
    uint64_t scale = 0;
    if (g_line_sink) {
        g_line_sink(&r->v);
        scale = rk_tick() - decoded;
    }
    rk_prof_add(RK_CVBS_PROF_DECODE, decoded - t);
    rk_prof_add(RK_CVBS_PROF_SCALE, scale);
    if (on_sync_thread) {
        g_decode_ticks += decoded - t;
        g_scale_ticks += scale;
    }
}

/* Sleep until *word moves on from seen (count: how many sleep; the waker checks it after its store). */
static void rk_lq_sleep(uint32_t *word, uint32_t seen, int *count)
{
    __atomic_fetch_add(count, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(word, __ATOMIC_SEQ_CST) == seen) g_lq.wait(word, seen);
    __atomic_fetch_sub(count, 1, __ATOMIC_SEQ_CST);
}

/* Line n is decoded (field: it was a line of that field, else a field end): the next one's turn
 * (every sleeper on r looks again). */
static uint64_t (*g_now_us)(void);
void rk_cvbs_set_clock(uint64_t (*now_us)(void)) { g_now_us = now_us; }

/* After line n, the last of lines decoded since the call before: the time per line since then,
 * if the workers had more queued since then. */
static void rk_lq_rate(uint32_t n, uint32_t lines)
{
    const uint64_t t = g_now_us();
    if (g_lq.done_busy && g_lq.done_us && t > g_lq.done_us) {
        uint64_t ns = (t - g_lq.done_us) * 1000u / (lines ? lines : 1u);
        if (ns > 1000000u) ns = 1000000u;                  /* a stall counts as 1 ms */
        const uint32_t old = __atomic_load_n(&g_lq.line_ns, __ATOMIC_RELAXED);
        const uint32_t v = old ? (uint32_t)((int64_t)old + ((int64_t)ns - (int64_t)old) / 16) : (uint32_t)ns;
        __atomic_store_n(&g_lq.line_ns, v ? v : 1u, __ATOMIC_RELAXED);
    }
    g_lq.done_us = t;
    g_lq.done_busy = __atomic_load_n(&g_lq.w, __ATOMIC_SEQ_CST) - (n + 1u) > 0u;
}

static void (*g_rel_wake)(void);
void rk_cvbs_set_release_wake(void (*wake)(void)) { g_rel_wake = wake; }

static void rk_lq_wake_r(void)
{
    if (g_lq.mode == 2)
        for (int k = __atomic_load_n(&g_lq.waiting_r, __ATOMIC_SEQ_CST); k > 0; k--) g_lq.wake(&g_lq.r);
    if (g_rel_wake) g_rel_wake();
}

/* Line n decoded; rate_lines > 0: measure the rate over that many lines; wake: let the sleepers
 * on r look again (a batch wakes once, after its last back). */
static void rk_lq_done_n(uint32_t n, const uint32_t *field, uint32_t rate_lines, int wake)
{
    if (field && rate_lines && g_now_us) rk_lq_rate(n, rate_lines);
    if (field) {
        __atomic_store_n(&g_lq.bfield, *field, __ATOMIC_RELAXED);
        __atomic_store_n(&g_lq.bseen, 1, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&g_lq.r, n + 1u, __ATOMIC_SEQ_CST);
    if (wake) rk_lq_wake_r();
}

static void rk_lq_done(uint32_t n, const uint32_t *field)
{
    rk_lq_done_n(n, field, 1u, 1);
}

/* Queued line n, decoded on this thread with front f: its front as soon as its field's level is
 * known (Auto: once a line of its own field is decoded; else, with every line before it done,
 * it finishes the field before itself), then its back in line order. Same levels as at once. */
static void rk_lq_decode(uint32_t n, struct rk_front *f, int on_sync_thread)
{
    struct rk_line_rec *rec = &g_lq.rec[n % RK_LQ_N];
    if (rec->marker) {                       /* a field end: in line order, after its last line */
        if (g_lq.mode == 2) {
            for (;;) {
                const uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
                if (r == n) break;
                rk_lq_sleep(&g_lq.r, r, &g_lq.waiting_r);
            }
        }
        if (g_field_end) g_field_end(&rec->fe);
        rk_lq_done(n, 0);
        return;
    }
    const uint32_t field = rec->v.frames_completed;
    if (g_lq.mode != 2) {
        rk_pq_field(field);
    } else if (g_pq_mode == 1 && g_pq_force < 0) {
        for (;;) {
            const uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
            if (r == n) {                    /* the next back is this line's: no other runs */
                rk_pq_field(field);
                break;
            }
            if (__atomic_load_n(&g_lq.bseen, __ATOMIC_RELAXED) &&
                (int32_t)(__atomic_load_n(&g_lq.bfield, __ATOMIC_RELAXED) - field) >= 0) break;
            rk_lq_sleep(&g_lq.r, r, &g_lq.waiting_r);
        }
    }
    uint64_t t = rk_tick();
    rk_line_front(rec, f, &g_scratch[0], rk_pq_level_for(field));
    rk_front_chroma(&f, 1, &g_scratch[0]);
    uint64_t front = rk_tick() - t;
    if (g_lq.mode == 2) {
        for (;;) {
            const uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
            if (r == n) break;
            rk_lq_sleep(&g_lq.r, r, &g_lq.waiting_r);
        }
    }
    rk_line_finish(g_lq.d, rec, on_sync_thread, f, rk_tick() - front);
    rk_lq_done(n, &field);
}

static void rk_lq_run_one(void)
{
    const uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_RELAXED);
    __atomic_store_n(&g_lq.claim, r + 1u, __ATOMIC_SEQ_CST);
    rk_lq_decode(r, &g_front[0][0], g_lq.mode == 1);
}

/* The sync thread sleeps on r (queue full, or a drain): the time is the WAIT stage. */
static void rk_lq_sleep_sync(uint32_t r)
{
    uint64_t t = rk_tick();
    rk_lq_sleep(&g_lq.r, r, &g_lq.waiting_r);
    t = rk_tick() - t;
    g_wait_ticks += t;
    rk_prof_add(RK_CVBS_PROF_WAIT, t);
}

static void rk_lq_cancel_retire(void)
{
    if (__atomic_load_n(&g_lq.cancel_on, __ATOMIC_RELAXED)) {
        uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
        uint32_t to = __atomic_load_n(&g_lq.cancel_to, __ATOMIC_RELAXED);
        if ((int32_t)(r - to) >= 0)
            __atomic_store_n(&g_lq.cancel_on, 0, __ATOMIC_SEQ_CST);
    }
}

static struct rk_line_rec *rk_lq_slot(void)
{
    if (!g_lq.mode) return &g_line_now;
    rk_lq_cancel_retire();
    for (;;) {
        uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
        if (g_lq.w - r < RK_LQ_N) return &g_lq.rec[g_lq.w % RK_LQ_N];
        if (g_lq.mode == 1) rk_lq_run_one();        /* full: decode the oldest here */
        else rk_lq_sleep_sync(r);
    }
}

/* Not waiting (rk_cvbs_set_nonblocking): the sync goes on with every sample whatever the workers do. With
 * the queue full a line is left out, the lines already there stay, and the last few places are for
 * field ends, so that every field is still counted. */
#define RK_LQ_MARKS 8u
static struct rk_line_rec *rk_lq_try_slot(int marker)
{
    if (!g_lq.nonblocking || g_lq.mode != 2) return rk_lq_slot();
    rk_lq_cancel_retire();
    const uint32_t queued = g_lq.w - __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
    return queued < (marker ? RK_LQ_N : RK_LQ_N - RK_LQ_MARKS) ? &g_lq.rec[g_lq.w % RK_LQ_N] : 0;
}

/* A field just completed (frames_completed and last_rendered are set): with async field ends,
 * queue its field-end record behind its last line (see rk_cvbs_set_field_end). */
static int g_no_mark;   /* a flush (stop) ends no field the old way either */
static void rk_field_mark(fm_cvbs_demod_t *d)
{
    if (g_no_mark || !rk_cvbs_field_async()) return;
    struct rk_line_rec *r = rk_lq_try_slot(1);
    if (!r) {
        g_st.last_rendered = 0;
        return;
    }
    r->marker = 1;
    r->start = g_st.line_start;
    r->fe.frames_completed = d->frames_completed;
    r->fe.out_h = (unsigned)d->out_h;
    r->fe.rendered = g_st.last_rendered;
    r->fe.tag = g_field_tag;
    g_lq.d = d;
    __atomic_store_n(&g_lq.w, g_lq.w + 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&g_lq.waiting_w, __ATOMIC_SEQ_CST) > 0) g_lq.wake(&g_lq.w);
}

/* Phase C2: the sync stage's own window means (rk_fs_mean), from its 3.84 MS/s history. */
static float rk_fs_mean(uint64_t from, uint64_t to, float fallback);

/* The line comes from the 3.84 MS/s sync stage (rk_fs_run): its length is line_len, the level
 * windows come from the sync stage's history, and the pixel stage measures them again on its own
 * samples (relevel). */
/* A field's first rendered row (row y, starting at g_st.line_start): its height against the field
 * before, in quarter field lines (+ lower, - higher, 0 the same or unknown). Half the difference
 * of the two fields' phases: each is drawn half way towards where it really is, which puts the
 * pair a full difference apart. */
/* One misread field start moved its whole field by a quarter line and the next one back: the picture
 * hopped. The offsets of a camera repeat (0, or + and - in turn), so they are carried on, over
 * fields that were not drawn too. Only RK_PAR_ODD readings in a row that repeat in another way
 * replace them. */
#define RK_PAR_ODD 5
static void rk_field_parity(const fm_cvbs_demod_t *d, int y)
{
    const uint32_t ahead = d->frames_completed - g_st.par_field;
    g_st.par_field = d->frames_completed;
    const float line = d->nom_line_samples;
    int phi = -1;
    if (g_st.line_start > g_st.vp_series && line > 1.0f) {
        const float f = (float)(g_st.line_start - g_st.vp_series) / line;
        if (f < 80.0f) phi = (int)((f - (float)y) * 256.0f + 4096.5f);   /* + 16 lines: >= 0 */
    }
    int shift = ahead & 1u ? -g_st.vshift : g_st.vshift;
    if (phi >= 0 && ahead == 1u && g_st.par_prev >= 0) {
        int q = phi - g_st.par_prev;                      /* 1/256 line */
        q = (q >= 0 ? q + 64 : q - 64) / 128;             /* quarter lines, half the difference */
        if (q < -3 || q > 3) q = 0;
        g_st.par_odd = q == shift ? 0 : q == -g_st.par_seen ? g_st.par_odd + 1 : 1;
        if (g_st.par_first || g_st.par_odd >= RK_PAR_ODD) {
            g_st.par_first = g_st.par_odd = 0;
            shift = q;
        }
        g_st.par_seen = q;
    }
    g_st.par_prev = phi;
    g_st.vshift = shift;
}

/* Where the picture stage takes a line to start. The H-sync edge itself is a whole sample, 1.8
 * pixels of a 1440 wide picture, and noise moves it further: a straight upright edge came out as a
 * wave that ran through the picture. A camera's lines come evenly, so the start follows the measured
 * edges (rk_hp_edge) through a loop and is kept to 1/16 sample. The loop takes 1/8 of the error a line at first,
 * 1/32 from two fields on, and an eighth of that squared of its rate. The sync stage does not use it:
 * line count, field ends and the edges it reports are as before. */
#define RK_HP_OFF  (6 << 16)     /* Q16 samples: an edge further off is noise, or the camera moved */
#define RK_HP_PULL (3 << 15)     /* once settled no edge counts for more than this */
#define RK_HP_MOVED 4            /* so many of them in a row: it moved */
#define RK_HP_RATE 16384         /* 1/4 sample a line, ~250 ppm */
#define RK_HP_REACH 8            /* samples between it and the sync stage's own start */
static struct {
    int64_t pos;                 /* Q16 stream samples; n 0: none */
    int32_t rate, off, n;
    float nom;
    int real;                    /* the line in progress began at an H-sync edge, not on the flywheel */
} g_hp;

static void rk_hp_reset(void) { g_hp.n = 0; g_hp.rate = 0; g_hp.off = 0; g_hp.real = 0; }

static void rk_hp_line(const fm_cvbs_demod_t *d, int64_t edge, int valid)
{
    if (g_hp.nom != d->nom_line_samples) { g_hp.nom = d->nom_line_samples; rk_hp_reset(); }
    const int64_t due = g_hp.pos + (int64_t)(g_hp.nom * 65536.0f) + g_hp.rate;
    if (!valid) {
        g_hp.pos = due;
        return;
    }
    int64_t err = edge - due;
    if (g_hp.n && (err > RK_HP_OFF || err < -RK_HP_OFF) && ++g_hp.off < RK_HP_MOVED) {
        g_hp.pos = due;
        return;
    }
    if (!g_hp.n || g_hp.off >= RK_HP_MOVED) {
        g_hp.pos = edge;
        g_hp.off = 0;
        g_hp.n = 1;
        return;
    }
    g_hp.off = 0;
    if (g_hp.n < 8) {
        g_hp.pos = due + err / ++g_hp.n;
        return;
    }
    if (g_hp.n < 512) g_hp.n++;
    const int k = g_hp.n < 128 ? 3 : g_hp.n < 512 ? 4 : 5;
    if (k > 3) err = err > RK_HP_PULL ? RK_HP_PULL : err < -RK_HP_PULL ? -RK_HP_PULL : err;
    g_hp.pos = due + err / (1 << k);
    int32_t rate = g_hp.rate + (int32_t)(err / (1 << (2 * k + 3)));
    g_hp.rate = rate > RK_HP_RATE ? RK_HP_RATE : rate < -RK_HP_RATE ? -RK_HP_RATE : rate;
}

/* The middle of the H-sync edge near `edge`, Q16 samples; 0: not to be told. The sync stage finds the
 * edge where its slow low-pass meets a level some lines old, so a bright right side of the picture, or
 * a mean level that moves with the picture (AC coupling), shifted it: the picture bent with what it
 * showed. Here the area under the edge is taken between this line's own sync tip and back porch. In an
 * FM receiver such an area is a difference of two phases, so noise hardly grows with its width. */
#define RK_HP_BIAS -0.587f          /* samples: keeps the picture where v0.1.13 had it */
static float rk_fs_mean(uint64_t from, uint64_t to, float fallback);
static int64_t rk_hp_edge(const fm_cvbs_demod_t *d, uint64_t edge);

/* The line in progress ends: its start is now known. */
static void rk_hp_end(const fm_cvbs_demod_t *d)
{
    const int64_t edge = g_hp.real ? rk_hp_edge(d, g_st.line_start) : 0;
    rk_hp_line(d, edge, edge != 0);
}

/* The line's start for the pixel stage. High and Full have no filter that delays by a part of a
 * sample: they take the nearest one. */
static void rk_hp_start(struct rk_line_rec *r)
{
    r->start = g_st.line_start;
    r->delay = 0;
    if (!g_hp.n) return;
    const int fine = r->sample_rate_hz == 15360000u;
    const int64_t at = fine ? (g_hp.pos + 2048) >> 12 : ((g_hp.pos + 32768) >> 16) * 16;
    const int64_t whole = (at + 15) >> 4, apart = whole - (int64_t)g_st.line_start;
    if (whole < 0 || apart > RK_HP_REACH || apart < -RK_HP_REACH) return;
    r->start = (uint64_t)whole;
    r->delay = (int)(whole * 16 - at);
}

static void rk_line_begin_at(fm_cvbs_demod_t *d, int line_len)
{
    const int is_pal = (d->detected_std == CVBS_STD_PAL);
    const int first_active = is_pal ? 23 : 20;
    const int active_h     = is_pal ? 288 : 240;
    d->out_h = active_h;

    int y = d->cur_line - first_active;
    /* RAVEN STREAM: before the field origin is known (#18 raw video) the line is drawn anyway
     * on the flywheel's line count: static and a not-yet-placed field beat a blank screen. */
    if (y < 0 || y >= active_h || line_len < 64) return;

    const float fs = (float)d->sample_rate_hz;
    const float us_to_s = fs * 1e-6f;

    /* Standard video line geometry (measured from H-sync falling edge = 0 us):
     *   Sync tip:    0.0 ..  4.7 us
     *   Back porch:  4.7 ..  9.4 us  (color burst ~5.3 .. 7.8 us)
     *   Active video: 9.4 .. 62.0 us (NTSC, 52.6 us) / 10.5 .. 62.5 us (PAL, 52.0 us)
     */
    int bp_s0 = (int)(5.0f * us_to_s);
    int bp_s1 = (int)(8.8f * us_to_s);
    int st_s0 = (int)(0.8f * us_to_s);
    int st_s1 = (int)(3.9f * us_to_s);
    if (bp_s1 >= line_len) bp_s1 = line_len - 1;
    if (st_s1 >= line_len) st_s1 = line_len - 1;

    /* Per-line DC clamping using this line's sync-tip and back-porch averages */
    const uint64_t s0 = g_st.line_start;
    float sync_avg = rk_fs_mean(s0 + (uint64_t)st_s0, s0 + (uint64_t)st_s1, d->sync_level);
    float blank_avg = rk_fs_mean(s0 + (uint64_t)bp_s0, s0 + (uint64_t)bp_s1,
                                 sync_avg + 0.286f * (d->white_level - d->sync_level));

    /* Sync pulse height = 0.2857 of full composite swing (40 IRE / 140 IRE).
     * Blend per-line sync height with global envelope for noise immunity. */
    float line_sync_h = blank_avg - sync_avg;
    float glob_span   = d->white_level - d->sync_level;
    if (glob_span < 0.05f) glob_span = 0.05f;
    float video_span = glob_span * 0.7143f;
    if (line_sync_h > glob_span * 0.14f && line_sync_h < glob_span * 0.45f) {
        /* 40 IRE sync -> 100 IRE white = 2.5 * sync_h */
        video_span = 0.65f * (line_sync_h * 2.5f) + 0.35f * video_span;
        /* Anchor sync_thr_locked at exact 50% sync-to-blanking midpoint (20 IRE, bright-scene invariant) */
        if (d->hsync_locked) {
            float mid = 0.5f * (sync_avg + blank_avg);
            d->sync_thr_locked = (d->sync_thr_locked == 0.0f) ? mid : (0.75f * d->sync_thr_locked + 0.25f * mid);
        }
    }
    if (video_span < 0.04f) video_span = 0.04f;
    float inv_video_span = 1.0f / video_span;

    g_st.rendered_lines++;
    if (d->frames_completed != g_st.par_field) rk_field_parity(d, y);

    rk_fx_tables_sync(d, d->sample_rate_hz, is_pal);
    struct rk_line_rec *r = rk_lq_try_slot(0);
    if (!r) {
        g_st.render = 0;
        g_st.last_rendered = 0;
        __atomic_fetch_add(&g_lq.omitted_lines, 1u, __ATOMIC_RELAXED);
        return;
    }
    r->marker = 0;
    r->v.fb = d->fb;
    r->v.row = (unsigned)y;
    r->v.out_h = (unsigned)d->out_h;
    r->v.frames_completed = d->frames_completed;
    r->v.hsync_locked = d->hsync_locked;
    r->v.missed_hsync = d->missed_hsync;
    r->v.cur_line = d->cur_line;
    r->v.sample_rate_hz = d->sample_rate_hz;
    r->v.edge_valid = g_st.last_edge_valid;
    r->v.edge_samp = g_st.last_edge_samp;
    r->v.vshift = g_st.vshift;
    r->sample_rate_hz = d->sample_rate_hz;
    r->is_pal = is_pal;
    r->line_len = line_len;
    r->enable_color = d->enable_color;
    r->glob_span = glob_span;
    r->sync_level = d->sync_level;
    r->white_level = d->white_level;
    r->bp_s0 = bp_s0;
    r->bp_s1 = bp_s1;
    r->blank_avg = blank_avg;
    r->inv_video_span = inv_video_span;
    r->invert = d->invert_fm;
    rk_hp_start(r);
    r->valid = g_st.hist_valid;
    if (!g_lq.mode) {
        uint64_t t = rk_tick();
        rk_pq_field(r->v.frames_completed);
        rk_line_front(r, &g_front[0][0], &g_scratch[0], rk_pq_level_for(r->v.frames_completed));
        rk_front_chroma(&(struct rk_front *){ &g_front[0][0] }, 1, &g_scratch[0]);
        rk_line_finish(d, r, 1, &g_front[0][0], t);
        return;
    }
    g_lq.d = d;
    __atomic_store_n(&g_lq.w, g_lq.w + 1u, __ATOMIC_SEQ_CST);
    if (g_lq.mode == 2 && __atomic_load_n(&g_lq.waiting_w, __ATOMIC_SEQ_CST) > 0) g_lq.wake(&g_lq.w);
}


static inline int rk_lq_cancelled(uint32_t n)
{
    return __atomic_load_n(&g_lq.cancel_on, __ATOMIC_SEQ_CST) &&
           (int32_t)(__atomic_load_n(&g_lq.cancel_to, __ATOMIC_ACQUIRE) - n) > 0;
}

void rk_cvbs_decode_drain(void)
{
    for (;;) {
        uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
        if (r == g_lq.w) {
            rk_lq_cancel_retire();
            return;
        }
        if (g_lq.mode == 2) rk_lq_sleep_sync(r);
        else rk_lq_run_one();
    }
}

void rk_cvbs_decode_cancel(void)
{
    if (!g_lq.mode) return;
    const uint32_t target = g_lq.w;
    uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
    if (r == target) {
        rk_lq_cancel_retire();
        return;
    }
    if (g_lq.mode == 1) {
        uint32_t skipped = 0;
        for (uint32_t n = r; n != target; n++) {
            const struct rk_line_rec *rec = &g_lq.rec[n % RK_LQ_N];
            if (rec->marker) {
                if (g_field_end) {
                    struct rk_cvbs_field_end fe = rec->fe;
                    fe.rendered = 0;
                    g_field_end(&fe);
                }
            } else {
                skipped++;
            }
        }
        if (skipped) __atomic_fetch_add(&g_lq.cancelled_lines, skipped, __ATOMIC_RELAXED);
        __atomic_store_n(&g_lq.claim, target, __ATOMIC_SEQ_CST);
        __atomic_store_n(&g_lq.r, target, __ATOMIC_SEQ_CST);
        return;
    }
    rk_lq_cancel_retire();
    if (__atomic_load_n(&g_lq.cancel_on, __ATOMIC_RELAXED) &&
        (int32_t)(target - __atomic_load_n(&g_lq.cancel_to, __ATOMIC_RELAXED)) <= 0)
        return;
    __atomic_store_n(&g_lq.cancel_to, target, __ATOMIC_RELEASE);
    __atomic_store_n(&g_lq.cancel_on, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&g_lq.waiting_w, __ATOMIC_SEQ_CST) > 0) g_lq.wake(&g_lq.w);
    if (__atomic_load_n(&g_lq.waiting_r, __ATOMIC_SEQ_CST) > 0) g_lq.wake(&g_lq.r);
}

uint32_t rk_cvbs_decode_cancelled(void)
{
    return __atomic_load_n(&g_lq.cancelled_lines, __ATOMIC_RELAXED);
}

void rk_cvbs_set_nonblocking(int on)
{
    __atomic_store_n(&g_lq.nonblocking, on != 0, __ATOMIC_RELEASE);
}

uint32_t rk_cvbs_decode_omitted(void)
{
    return __atomic_load_n(&g_lq.omitted_lines, __ATOMIC_RELAXED);
}

int rk_cvbs_decode_async(int mode, void (*wait)(uint32_t *word, uint32_t seen), void (*wake)(uint32_t *word))
{
    rk_cvbs_decode_drain();
    if (mode == 2 && (!wait || !wake)) return -1;
    g_lq.wait = wait;
    g_lq.wake = wake;
    __atomic_store_n(&g_lq.claim, __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST), __ATOMIC_SEQ_CST);
    __atomic_store_n(&g_lq.mode, mode == 2 ? 2 : mode ? 1 : 0, __ATOMIC_SEQ_CST);
    return 0;
}

unsigned rk_cvbs_decode_pending(void)
{
    return __atomic_load_n(&g_lq.w, __ATOMIC_SEQ_CST) - __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
}

/* The queued lines in time: how long the decode workers take to clear them at their measured rate
 * (before it is measured, or without a clock: one line period each, 63.6 us). */
unsigned rk_cvbs_decode_backlog_us(void)
{
    const uint32_t ns = __atomic_load_n(&g_lq.line_ns, __ATOMIC_RELAXED);
    return (unsigned)((uint64_t)rk_cvbs_decode_pending() * (ns ? ns : 63600u) / 1000u);
}

unsigned rk_cvbs_decode_line_ns(void)
{
    return __atomic_load_n(&g_lq.line_ns, __ATOMIC_RELAXED);
}

/* A worker's batch: lines [start, start + done) have their fronts (or are field ends) and wait for
 * their backs. */
struct rk_lq_batch {
    uint32_t base;                           /* the batch's first line: line n's front is fr[n - base] */
    uint32_t start, done;
    uint8_t skipped[RK_DECODE_BATCH];
    uint64_t front_ticks[RK_DECODE_BATCH];
    uint64_t t, front_us, back_us;           /* work time (g_now_us), for rk_lq_work */
    uint32_t lines;
};

/* The decode rate from the workers' work, not from the time between decoded lines: that one
 * follows the line arrival (~64 us a line) whenever the workers keep up, so a backlog after a USB
 * hiccup looked several times its real size and fields were shed for nothing. A line costs its
 * front on any worker and its back in line order: the queue clears at max(back, (front + back) /
 * workers) a line. Averages over ~8 batches. */
static void rk_lq_work(uint64_t front_us, uint64_t back_us, uint32_t lines)
{
    if (!lines) return;
    int w = __atomic_load_n(&g_lq.workers, __ATOMIC_RELAXED);
    if (w < 1) w = 1;
    if (w > RK_DECODE_WORKERS_MAX) w = RK_DECODE_WORKERS_MAX;
    const uint64_t back = back_us * 1000u / lines, all = (front_us + back_us) * 1000u / lines;
    uint64_t ns = all / (uint64_t)w > back ? all / (uint64_t)w : back;
    if (ns > 1000000u) ns = 1000000u;
    if (!ns) ns = 1u;
    const uint32_t old = __atomic_load_n(&g_lq.line_ns, __ATOMIC_RELAXED);
    const uint32_t v = old ? (uint32_t)((int64_t)old + ((int64_t)ns - (int64_t)old) / 8) : (uint32_t)ns;
    __atomic_store_n(&g_lq.line_ns, v ? v : 1u, __ATOMIC_RELAXED);
}

/* What is left of the fronts of the batch so far: the chroma low-pass over all its lines. */
static void rk_lq_batch_chroma(struct rk_lq_batch *b, struct rk_front *fr, int me)
{
    struct rk_front *f[RK_DECODE_BATCH];
    unsigned nf = 0;
    uint32_t at[RK_DECODE_BATCH];
    for (uint32_t i = 0; i < b->done; i++) {
        const uint32_t n = b->start + i;
        if (g_lq.rec[n % RK_LQ_N].marker || b->skipped[i] || !fr[n - b->base].lpf) continue;
        at[nf] = i;
        f[nf++] = &fr[n - b->base];
    }
    if (!nf) return;
    const uint64_t t = rk_tick();
    rk_front_chroma(f, nf, &g_scratch[me]);
    const uint64_t spent = rk_tick() - t;
    for (unsigned k = 0; k < nf; k++) b->front_ticks[at[k]] += spent / nf;
    rk_worker_add(me, spent);
}

/* The backs of the batch so far, in line order: wait once for the turn of its first line, then
 * run them all and wake the sleepers on r once. */
static void rk_lq_batch_backs(struct rk_lq_batch *b, struct rk_front *fr, int me)
{
    if (!b->done) return;
    for (;;) {
        const uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
        if (r == b->start) break;
        rk_lq_sleep(&g_lq.r, r, &g_lq.waiting_r);
    }
    const uint64_t t0 = rk_tick();
    const uint64_t t0_us = g_now_us ? g_now_us() : 0;
    uint32_t lines = 0;
    for (uint32_t i = 0; i < b->done; i++) {
        const uint32_t n = b->start + i;
        struct rk_line_rec *rec = &g_lq.rec[n % RK_LQ_N];
        if (rec->marker) {
            if (g_field_end) {
                if (rk_lq_cancelled(n)) {
                    struct rk_cvbs_field_end fe = rec->fe;
                    fe.rendered = 0;
                    g_field_end(&fe);
                } else {
                    g_field_end(&rec->fe);
                }
            }
            rk_lq_done_n(n, 0, 0, 0);
            continue;
        }
        if (b->skipped[i] || rk_lq_cancelled(n)) {
            if (!b->skipped[i]) __atomic_fetch_add(&g_lq.cancelled_lines, 1u, __ATOMIC_RELAXED);
            rk_lq_done_n(n, 0, 0, 0);
            continue;
        }
        const uint32_t field = rec->v.frames_completed;
        rk_line_finish(g_lq.d, rec, 0, &fr[n - b->base], rk_tick() - b->front_ticks[i]);
        lines++;
        rk_lq_done_n(n, &field, 0u, 0);
    }
    if (g_now_us) b->back_us += g_now_us() - t0_us;
    b->lines += lines;
    rk_lq_wake_r();
    rk_worker_add(me, rk_tick() - t0);
    b->start += b->done;
    b->done = 0;
}

/* Worker me decodes lines [c, c + k): the fronts first, the backs in line order. Auto's level for
 * a field is taken as rk_lq_decode takes it: when a line of the field has its back done (bfield),
 * or at the field's first line once every line before it is done (r == n: here, after the backs
 * of the batch so far). */
static void rk_lq_decode_batch(uint32_t c, uint32_t k, int me)
{
    struct rk_front *fr = g_front[me];
    struct rk_lq_batch b = { .base = c, .start = c, .done = 0 };
    b.t = g_now_us ? g_now_us() : 0;
    const int auto_level = g_pq_mode == 1 && g_pq_force < 0;
    int have_field = 0;
    uint32_t level_field = 0;                /* the field whose level this worker took itself */
    for (uint32_t i = 0; i < k; i++) {
        const uint32_t n = c + i;
        struct rk_line_rec *rec = &g_lq.rec[n % RK_LQ_N];
        b.skipped[b.done] = 0;
        if (!rec->marker) {
            if (rk_lq_cancelled(n)) {
                b.skipped[b.done] = 1;
                b.front_ticks[b.done] = 0;
                __atomic_fetch_add(&g_lq.cancelled_lines, 1u, __ATOMIC_RELAXED);
                b.done++;
                continue;
            }
            const uint32_t field = rec->v.frames_completed;
            if (auto_level && !(have_field && level_field == field) &&
                !(__atomic_load_n(&g_lq.bseen, __ATOMIC_RELAXED) &&
                  (int32_t)(__atomic_load_n(&g_lq.bfield, __ATOMIC_RELAXED) - field) >= 0)) {
                rk_lq_batch_chroma(&b, fr, me);
                if (g_now_us) b.front_us += g_now_us() - b.t;
                rk_lq_batch_backs(&b, fr, me);   /* now r == n: no other back runs */
                for (;;) {
                    const uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
                    if (r == n) break;
                    rk_lq_sleep(&g_lq.r, r, &g_lq.waiting_r);
                }
                if (g_now_us) b.t = g_now_us();
                if (rk_lq_cancelled(n)) {
                    b.skipped[b.done] = 1;
                    b.front_ticks[b.done] = 0;
                    __atomic_fetch_add(&g_lq.cancelled_lines, 1u, __ATOMIC_RELAXED);
                    b.done++;
                    continue;
                }
                rk_pq_field(field);
                have_field = 1;
                level_field = field;
            }
            uint64_t t = rk_tick();
            rk_line_front(rec, &fr[i], &g_scratch[me], rk_pq_level_for(field));
            b.front_ticks[b.done] = rk_tick() - t;
            rk_worker_add(me, b.front_ticks[b.done]);
        } else {
            b.front_ticks[b.done] = 0;
        }
        b.done++;
    }
    rk_lq_batch_chroma(&b, fr, me);
    if (g_now_us) b.front_us += g_now_us() - b.t;
    rk_lq_batch_backs(&b, fr, me);
    if (g_now_us) rk_lq_work(b.front_us, b.back_us, b.lines);
}

void rk_cvbs_decode_worker(volatile int *quit)
{
    /* each worker its own front buffers; more workers than that share none (they would only wait) */
    const int me = __atomic_fetch_add(&g_lq.workers, 1, __ATOMIC_SEQ_CST);
    if (me >= RK_DECODE_WORKERS_MAX) return;
    while (!*quit) {
        /* Snapshot claim first. Otherwise a peer can consume newly published
         * work between loads, leaving claim beyond a stale w. The CAS below
         * rejects a claim that moved while we were reading w. */
        uint32_t c = __atomic_load_n(&g_lq.claim, __ATOMIC_SEQ_CST);
        uint32_t w = __atomic_load_n(&g_lq.w, __ATOMIC_SEQ_CST);
        if (c == w) {
            rk_lq_sleep(&g_lq.w, w, &g_lq.waiting_w);
            continue;
        }
        uint32_t k = w - c < RK_DECODE_BATCH ? w - c : RK_DECODE_BATCH;
        if (!__atomic_compare_exchange_n(&g_lq.claim, &c, c + k, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST))
            continue;
        rk_lq_decode_batch(c, k, me);
    }
}


/* RAVEN STREAM: jump over n samples that must not be demodulated (blanked by the power gate),
 * keeping the line count running on the flywheel so rows after the gap stay at the right
 * height. Sync detection restarts after the gap; nothing inside the gap is drawn. */
/* #21: one vote per V-sync train, from the time since the previous one. A field lasts 16.68 ms
 * (NTSC, 262.5 lines) or 20.00 ms (PAL, 312.5 lines); either within 0.6 ms is a vote for that
 * standard, anything else (a missed V-sync, interference) clears the votes. Three agreeing
 * fields that disagree with the current standard switch it; the switch makes the next V-sync
 * count wherever the old line clock stands, so the new standard starts on a field boundary. */
#define RK_STD_VOTES 3
static void rk_std_from_field_length(fm_cvbs_demod_t *d, float fs)
{
    uint64_t now = g_st.vp_samp;
    float dt = g_st.std_vs_samp ? (float)(now - g_st.std_vs_samp) / fs : 0.0f;
    if (g_st.std_vs_samp && dt < 0.010f) return;        /* the same train, or a stray pulse */
    g_st.std_vs_samp = now;
    int cand = -1;
    if (dt > 0.016083f && dt < 0.017283f) cand = CVBS_STD_NTSC;
    else if (dt > 0.0194f && dt < 0.0206f) cand = CVBS_STD_PAL;
    if (cand < 0) { g_st.std_votes = 0; return; }
    g_st.std_votes = cand == g_st.std_cand ? g_st.std_votes + 1 : 1;
    g_st.std_cand = cand;
    if (g_st.std_votes < RK_STD_VOTES || cand == (int)d->detected_std) return;
    d->detected_std = (cvbs_std_t)cand;
    d->nom_line_samples = fs / (cand == CVBS_STD_PAL ? 15625.0f : 15734.2657f);
    d->out_h = cand == CVBS_STD_PAL ? 288 : 240;
    d->vsync_cooldown = 0;
    if (g_st.on) g_st.vs_miss = 2;
}

static void rk_cvbs_skip(fm_cvbs_demod_t *d, uint32_t n)
{
    g_st.vp_samp += (uint64_t)n;
    g_st.vp_in_broad = 0;
    const int wrap = (d->detected_std == CVBS_STD_PAL) ? 313 : 263;
    float pos = d->line_pos + (float)n;
    int lines = (int)(pos / d->nom_line_samples);
    d->line_pos = pos - (float)lines * d->nom_line_samples;
    d->cur_line += lines;
    while (d->cur_line >= wrap) {
        d->cur_line -= wrap;
        if (g_st.on) {
            d->frames_completed++;
            g_st.vs_miss++;
            if (g_st.render && g_st.rendered_lines >= 60u) {
                rk_field_shed();
            } else {
                g_st.last_rendered = 0;
                g_st.rendered_lines = 0;
            }
            rk_field_mark(d);
        }
    }
    d->vsync_cooldown = d->vsync_cooldown > lines ? d->vsync_cooldown - lines : 0;
    d->line_len = 0;
    g_st.line_start = g_st.vp_samp;
    rk_hp_reset();
    d->in_sync = 0;
    d->sync_int = 0.0f;
    d->sync_run = 0;
    if (lines > 8) {
        d->hsync_locked = 0;
        if (lines > 260) d->sync_thr_locked = 0.0f;
        d->missed_hsync = 0;
    }
    d->prev_i = 0;
    d->prev_q = 0;
}

/* ---- Phase C2: the sync stage at 3.84 MS/s (Full: groups of 8, so 3.84 again; High: 5.12) ----
 *
 * The float sync (removed in C4) ran a 450 kHz low-pass, a level tracker and a leaky pulse
 * integrator on every one of the 15.36 M samples a second. Here each block's FM_S8 bytes become Q12 radians once (the
 * same declick), every 4 samples are averaged (a boxcar: the group, at 3.84 MS/s) and the same
 * state machine runs on the groups in integer arithmetic: the sync low-pass at the group rate
 * (the same pole over the same time), the levels (the same time constants), the threshold (the
 * locked 50 % sync/blank point or 14.5 % of the span), the integrator in full-rate units (+4 for
 * a group under the threshold, -8 over), the flywheel, the broad-pulse V-sync check and the
 * field-length standard vote. The H-sync edge is where the filtered groups cross the threshold,
 * interpolated between the two groups and moved back by the filter delay (RK_FS_DELAY), so it is
 * finer than the 4-sample group. Groups are counted from the stream start or the last gap; a
 * group a job boundary cuts waits for the next job, so jobs can end anywhere (#21 F11). */
#define RK_FS_RING  4096u            /* groups kept for the line level windows (~4.3 ms) */
#define RK_FS_DELAY 3.15f            /* samples at 15.36 MS/s: the float path's edge (calibrated) */
#define RK_FS_STEP_MAX 8u
static struct {
    int32_t sl, prev_sl;             /* sync low-pass, Q12 */
    int32_t slev, wlev;              /* sync tip and white, Q20 */
    int32_t init;                    /* level warm-up groups */
    uint32_t step;                   /* samples in a group: 4, or 8 at Full (30.72 MS/s) */
    int32_t a4;                      /* the 450 kHz pole at the group rate, Q15 */
    int32_t run;                     /* the pulse integrator, full-rate samples */
    uint64_t edge;                   /* stream index of the current run's threshold crossing,
                                      * rounded: integer, as a float loses whole samples past
                                      * 2^24 (~1.1 s) and its round-up could pass `now` */
    int16_t tail[RK_FS_STEP_MAX - 1u];   /* samples of a group a job boundary cut (Q12; codes at Full) */
    unsigned ntail;
    int32_t last;                    /* declick: the last good value, as tail */
    int16_t ring[RK_FS_RING];        /* group means: group k starts at base + step k */
    uint64_t base;                   /* stream index of group 0 (the stream start or a gap's end) */
    uint32_t groups;                 /* groups since base */
    int rebase;                      /* a gap: base moves to the next group */
    float thr_f;                     /* d->sync_thr_locked the Q12 copy was made from */
    int32_t thr_q;
    /* per standard (rk_fs_consts): the float path's limits, in samples */
    float k_nom, k_fly, k_ph_lock, k_ph_free, k_lock_win, k_vp_lo, k_vp_hi;
    int32_t k_min_hsync, k_broad, k_rearm, k_train;
    float delay;                     /* RK_FS_DELAY at this rate */
    uint32_t k_fs;
} g_fs = { .step = 4u, .a4 = 0, .rebase = 1 };
#define RK_FS_TILE_GROUPS 64u   /* 256 FM_S8 samples (Full: 512) -> 64 group means (128 B on stack; no g_fs_q) */

/* Mean of the group means whose samples all lie in [from, to), in radians. */
static float rk_fs_mean(uint64_t from, uint64_t to, float fallback)
{
    const uint32_t step = g_fs.step, sh = step == 8u ? 3u : 2u;
    if (g_fs.rebase || to <= from || to < g_fs.base + step) return fallback;
    uint64_t k0 = from > g_fs.base ? (from - g_fs.base + step - 1u) >> sh : 0u;
    uint64_t k1 = (to - g_fs.base) >> sh;
    if (k1 > g_fs.groups) k1 = g_fs.groups;
    if (g_fs.groups > RK_FS_RING && k0 < g_fs.groups - RK_FS_RING) k0 = g_fs.groups - RK_FS_RING;
    if (k0 >= k1) return fallback;
    int32_t sum = 0;
    for (uint64_t k = k0; k < k1; k++) sum += g_fs.ring[k & (RK_FS_RING - 1u)];
    return (float)sum / (4096.0f * (float)(k1 - k0));
}

static int64_t rk_hp_edge(const fm_cvbs_demod_t *d, uint64_t edge)
{
    const float us = (float)d->sample_rate_hz * 1e-6f;
    const uint32_t step = g_fs.step, side = (uint32_t)(1.05f * us / (float)step + 0.5f);
    if (g_fs.rebase || edge < g_fs.base + (uint64_t)step * side) return 0;
    const float tip = rk_fs_mean(edge + (uint64_t)(1.2f * us), edge + (uint64_t)(4.2f * us), 0.0f);
    const float porch = rk_fs_mean(edge + (uint64_t)(5.2f * us), edge + (uint64_t)(8.8f * us), tip);
    const float height = porch - tip, span = d->white_level - d->sync_level;
    if (height < 0.02f || height < span * 0.14f || height > span * 0.6f) return 0;
    const uint64_t from = g_fs.base + ((edge - g_fs.base) / step - side + 1u) * step;
    const float n = (float)(2u * side * step);
    const float at = (rk_fs_mean(from, from + 2u * side * step, tip) - tip) / height * n - 0.5f;
    const float off = at - (float)(int32_t)(edge - from);
    const float most = 0.3f * us;
    if (off < -most || off > most) return 0;
    return (int64_t)(edge << 16) + (int64_t)((off + RK_HP_BIAS * us * (1.0f / 15.36f)) * 65536.0f);
}

static void rk_fs_reset(void)
{
    g_fs.rebase = 1;
    g_fs.ntail = 0;
    g_fs.last = 0;
    g_fs.run = 0;
}

/* Single FM_S8 -> Q12 sample with declick carry (used for 0..3 tail samples and click fallback). */
static inline int16_t rk_fx_q12_one(uint8_t raw, int32_t sgn, int declick, int32_t *lastp)
{
    int16_t q = rk_decode_q12(raw, sgn);
    if (declick && TX.first_click <= 255 && TX.clk[raw]) return (int16_t)*lastp;
    *lastp = q;
    return q;
}

/* Stream FM_S8 -> Q12 + declick + 4-sample group mean directly into means[0..ng-1] without
 * materializing an intermediate Q12 sample buffer. Bit-exact against rk_fx_q12() followed by
 * (q[0] + q[1] + q[2] + q[3] + 2) >> 2. */
static inline void rk_fs_group_means(const uint8_t *src, int16_t *means, uint32_t ng,
                                     int32_t sgn, int declick, int32_t *lastp)
{
    const int check_clk = declick && TX.first_click <= 255;
    int32_t last = *lastp;
    uint32_t g = 0;
#if RK_NEON
    /* eight groups at once, one by one where a sample clicks */
    for (; g + 8u <= ng; g += 8u, src += 32) {
        const int8x16_t a = vld1q_s8((const int8_t *)src), b = vld1q_s8((const int8_t *)src + 16);
        const uint8x16_t top = vmaxq_u8(vreinterpretq_u8_s8(vabsq_s8(a)), vreinterpretq_u8_s8(vabsq_s8(b)));
        if (check_clk && (int)vmaxvq_u8(top) >= TX.first_click) {
            for (uint32_t k = 0; k < 8u; k++) {
                int32_t sum = 2;
                for (uint32_t i = 0; i < 4u; i++) sum += rk_fx_q12_one(src[4u * k + i], sgn, 1, &last);
                means[g + k] = (int16_t)(sum >> 2);
            }
            continue;
        }
        const int16x8_t a0 = rk_decode_q12x8(vget_low_s8(a), (int16_t)sgn), a1 = rk_decode_q12x8(vget_high_s8(a), (int16_t)sgn);
        const int16x8_t b0 = rk_decode_q12x8(vget_low_s8(b), (int16_t)sgn), b1 = rk_decode_q12x8(vget_high_s8(b), (int16_t)sgn);
        const int32x4_t p = vpaddq_s32(vpaddlq_s16(a0), vpaddlq_s16(a1)), q = vpaddq_s32(vpaddlq_s16(b0), vpaddlq_s16(b1));
        vst1q_s16(means + g, vrshrn_high_n_s32(vrshrn_n_s32(p, 2), q, 2));
        last = vgetq_lane_s16(b1, 7);
    }
    if (g + 4u <= ng) {
        const int8x16_t b = vld1q_s8((const int8_t *)src);
        if (!check_clk || (int)vmaxvq_u8(vreinterpretq_u8_s8(vabsq_s8(b))) < TX.first_click) {
            const int16x8_t q0 = rk_decode_q12x8(vget_low_s8(b), (int16_t)sgn), q1 = rk_decode_q12x8(vget_high_s8(b), (int16_t)sgn);
            vst1_s16(means + g, vrshrn_n_s32(vpaddq_s32(vpaddlq_s16(q0), vpaddlq_s16(q1)), 2));
            last = vgetq_lane_s16(q1, 7);
            g += 4u;
            src += 16;
        }
    }
#endif
    for (; g < ng; g++, src += 4) {
        int32_t q0 = rk_fx_q12_one(src[0], sgn, check_clk, &last);
        int32_t q1 = rk_fx_q12_one(src[1], sgn, check_clk, &last);
        int32_t q2 = rk_fx_q12_one(src[2], sgn, check_clk, &last);
        int32_t q3 = rk_fx_q12_one(src[3], sgn, check_clk, &last);
        means[g] = (int16_t)((q0 + q1 + q2 + q3 + 2) >> 2);
    }
    *lastp = last;
}

/* The same for groups of 8 (Full). The declick works on the signed codes and each group's sum is
 * scaled once: (sum * 25939 + 2^10) >> 11, Q12. sgn is +-1 here. */
#define RK_FS_CODE_Q12 25939
static inline int16_t rk_fs_mean8(int32_t sum) { return (int16_t)((sum * RK_FS_CODE_Q12 + 1024) >> 11); }
static inline void rk_fs_group_means8(const uint8_t *src, int16_t *means, uint32_t ng,
                                      int32_t sgn, int declick, int32_t *lastp)
{
    const int check_clk = declick && TX.first_click <= 255;
    int32_t last = *lastp;
    uint32_t g = 0;
    while (g < ng) {
        uint32_t end = ng;
#if RK_NEON
        if (g + 8u <= ng) {
            const int8x16_t a = vld1q_s8((const int8_t *)src), b = vld1q_s8((const int8_t *)src + 16);
            const int8x16_t c = vld1q_s8((const int8_t *)src + 32), e = vld1q_s8((const int8_t *)src + 48);
            const uint8x16_t top = vmaxq_u8(vmaxq_u8(vreinterpretq_u8_s8(vabsq_s8(a)), vreinterpretq_u8_s8(vabsq_s8(b))),
                                            vmaxq_u8(vreinterpretq_u8_s8(vabsq_s8(c)), vreinterpretq_u8_s8(vabsq_s8(e))));
            if (!check_clk || (int)vmaxvq_u8(top) < TX.first_click) {
                const int16x8_t s = vpaddq_s16(vpaddq_s16(vpaddlq_s8(a), vpaddlq_s8(b)),
                                               vpaddq_s16(vpaddlq_s8(c), vpaddlq_s8(e)));
                /* |sum| <= 1024, so sum << 4 fits and SQRDMULH is the scalar's rounded product */
                vst1q_s16(means + g, vqrdmulhq_n_s16(vshlq_n_s16(s, 4), (int16_t)(sgn * RK_FS_CODE_Q12)));
                last = sgn * (int8_t)src[63];
                g += 8u;
                src += 64;
                continue;
            }
            end = g + 8u;
        }
#endif
        for (; g < end; g++, src += 8) {
            int32_t sum = 0;
            for (int i = 0; i < 8; i++) sum += rk_fx_q12_one(src[i], sgn * 256, check_clk, &last);   /* x 256 >> 8: the code */
            means[g] = rk_fs_mean8(sum);
        }
    }
    *lastp = last;
}

/* The float path's limits for this rate and line length (they change with the standard). */
static void rk_fs_consts(const fm_cvbs_demod_t *d)
{
    if (g_fs.k_nom == d->nom_line_samples && g_fs.k_fs == d->sample_rate_hz) return;
    const float fs = (float)d->sample_rate_hz, nom = d->nom_line_samples;
    g_fs.k_nom = nom;
    g_fs.k_fs = d->sample_rate_hz;
    g_fs.delay = RK_FS_DELAY * (fs / 15360000.0f);
    g_fs.k_fly = nom * 1.06f;
    g_fs.k_ph_lock = nom * 0.78f;
    g_fs.k_ph_free = nom * 0.55f;
    g_fs.k_lock_win = fs * 3.0e-6f;
    g_fs.k_vp_lo = nom * 0.35f;
    g_fs.k_vp_hi = nom * 1.65f;
    g_fs.k_min_hsync = (int)(fs * 2.0e-6f);
    g_fs.k_broad = (int)(fs * 13.5e-6f);
    g_fs.k_rearm = (int)(fs * 9.0e-6f);
    g_fs.k_train = (int)(fs * 32.0e-6f);
}

/* A line ends at stream index end: hand it to the pixel stage. */
static void rk_fs_line(fm_cvbs_demod_t *d, uint64_t end)
{
    uint64_t len = end > g_st.line_start ? end - g_st.line_start : 0u;
    if (len > 2048u) len = 2048u;
    rk_line_begin_at(d, (int)len);
}

/* The sync low-pass and the level trackers for one group; returns the slice threshold. All
 * state in the caller's locals (rk_fs_groups keeps them in registers). */
static inline int32_t rk_fs_filter(int32_t x, int32_t *slp, int32_t *slevp, int32_t *wlevp, int32_t a4,
                                   int32_t thr_lock)
{
    int32_t sl = *slp + (((x - *slp) * a4 + 16384) >> 15);
    *slp = sl;
    const int32_t vs20 = sl * 256;
    int32_t slev = *slevp, wlev = *wlevp;
    /* levels: the float path's per-sample constants over 4 samples (Q24) */
    if (__builtin_expect(g_fs.init < 32, 0)) {
        if (g_fs.init == 0) {
            slev = vs20;
            wlev = vs20 + (int32_t)(0.2f * 1048576.0f);
        } else {
            if (vs20 < slev) slev = vs20;
            if (vs20 > wlev) wlev = vs20;
        }
        g_fs.init++;
    } else {
        int64_t ds = vs20 - slev;
        if (ds < -367002) ds = -367002;                       /* -0.35 rad, Q20 */
        slev += (int32_t)((ds * (vs20 < slev ? 1924460 : 2013)) >> 24);
        int64_t dw = vs20 - wlev;
        if (dw > 367002) dw = 367002;
        wlev += (int32_t)((dw * (vs20 > wlev ? 984155 : 1342)) >> 24);
    }
    *slevp = slev;
    *wlevp = wlev;
    if (thr_lock != INT32_MIN) return thr_lock;
    int32_t span = wlev - slev;
    if (span < 83886) span = 83886;                           /* 0.08 rad */
    return (int32_t)(((int64_t)slev + (((int64_t)span * 9503) >> 16)) >> 8);
}

/* The locked 50 % sync/blank threshold in Q12, or INT32_MIN when the tracked one applies. */
static inline int32_t rk_fs_thr_lock(const fm_cvbs_demod_t *d)
{
    if (!d->hsync_locked || d->sync_thr_locked == 0.0f) return INT32_MIN;
    if (d->sync_thr_locked != g_fs.thr_f) {
        g_fs.thr_f = d->sync_thr_locked;
        g_fs.thr_q = rk_fx_round(d->sync_thr_locked * 4096.0f);
    }
    return g_fs.thr_q;
}

/* The rest of one group, after rk_fs_filter (g_fs.sl, prev_sl, slev, wlev and g_st.vp_samp
 * already advanced): the pulse integrator, H-sync, V-sync and the flywheel. */
static void rk_fs_event(fm_cvbs_demod_t *d, int32_t thr)
{
    const uint64_t now = g_st.vp_samp;
    const int32_t vs = g_fs.sl, step = (int32_t)g_fs.step;
    const float fstep = (float)step;

    if (vs < thr) {
        if (g_fs.run == 0) {
            /* the run starts: where the filtered groups crossed the threshold */
            float t = 1.0f;
            if (g_fs.prev_sl > thr && g_fs.prev_sl != vs)
                t = (float)(g_fs.prev_sl - thr) / (float)(g_fs.prev_sl - vs);
            /* the crossing relative to now - step, rounded to the nearest sample (floor of +0.5) */
            const float rel = fstep * t - 0.5f * (fstep + 1.0f) - g_fs.delay + 0.5f;
            int32_t k = (int32_t)rel;
            if ((float)k > rel) k--;
            const uint64_t back = (uint64_t)((int32_t)g_fs.step - k);   /* step 4: rel in -5.15..-1.15, back 6..10 */
            g_fs.edge = now >= back ? now - back : 0u;
        }
        g_fs.run += step;
        d->sync_run = g_fs.run;
        if (!d->in_sync && g_fs.run >= g_fs.k_min_hsync) {
            d->in_sync = 1;
            int min_phase_ok = d->line_pos > (d->hsync_locked ? g_fs.k_ph_lock : g_fs.k_ph_free);
            uint64_t edge = g_fs.edge;
            if (edge < g_st.line_start) edge = g_st.line_start;
            if (edge > now) edge = now;
            if (d->hsync_locked && min_phase_ok && d->hsync_count >= 8u && d->vsync_count >= 2u &&
                d->missed_hsync == 0) {
                float pred_pos = d->line_pos + fstep - (float)(now - edge);
                float err = pred_pos - g_fs.k_nom;
                if (err < -g_fs.k_lock_win || err > g_fs.k_lock_win)
                    min_phase_ok = 0;
            }
            if (min_phase_ok) {
                g_st.last_edge_samp = edge;
                g_st.last_edge_valid = 1;
                d->sync_level = (float)g_fs.slev * (1.0f / 1048576.0f);
                d->white_level = (float)g_fs.wlev * (1.0f / 1048576.0f);
                rk_hp_end(d);
                if (d->hsync_locked && g_st.render) rk_fs_line(d, edge);
                g_st.line_start = edge;
                g_hp.real = 1;
                d->line_pos = (float)(now - edge) - fstep;    /* + step below */
                d->cur_line++;
                if (g_st.on && d->cur_line >= (d->detected_std == CVBS_STD_PAL ? 313 : 263)) {
                    d->cur_line = 0;
                    g_st.vs_miss++;
                    d->frames_completed++;
                    rk_field_shed();
                    rk_field_mark(d);
                }
                d->hsync_count++;
                d->hsync_locked = 1;
                d->missed_hsync = 0;
                if (d->vsync_cooldown > 0) d->vsync_cooldown--;
            } else if (!d->hsync_locked) {
                d->line_pos = (float)(now - edge) - fstep;    /* re-phase the flywheel (RAVEN FIX) */
            }
        }
        int vsync_hit = (g_fs.run >= g_fs.k_train);
        if (!g_st.vp_in_broad && g_fs.run >= g_fs.k_broad) {
            g_st.vp_in_broad = 1;
            if (d->vsync_cooldown == 0) {
                uint64_t p0 = now >= (uint64_t)g_fs.run ? now - (uint64_t)g_fs.run : 0u;
                if (!g_st.vp_armed || p0 <= g_st.last_vp_start ||
                    (float)(p0 - g_st.last_vp_start) > g_fs.k_vp_hi)
                    g_st.vp_series = p0;
                if (g_st.vp_armed && p0 > g_st.last_vp_start) {
                    float dt = (float)(p0 - g_st.last_vp_start);
                    if (dt >= g_fs.k_vp_lo && dt <= g_fs.k_vp_hi) vsync_hit = 1;
                }
                g_st.last_vp_start = p0;
                g_st.vp_armed = 1;
            }
        }
        if (vsync_hit && d->force_std == CVBS_STD_AUTO) {
            const float fs = (float)d->sample_rate_hz;
            rk_std_from_field_length(d, fs);
            rk_fs_consts(d);
        }
        if (vsync_hit && d->vsync_cooldown == 0 &&
            (!g_st.on || g_st.vs_miss >= 2 ||
             d->cur_line >= (d->detected_std == CVBS_STD_PAL ? 312 : 262) - 12)) {
            if (g_st.on) { g_st.synced = 1; g_st.vs_miss = 0; }
            d->vsync_count++;
            d->lines_last_field = d->cur_line;
            /* A stream goes by three field lengths in a row (rk_std_from_field_length). Its line count
             * wraps at the standard it already has, so here one false V-sync in a weak PAL picture
             * could only ever say NTSC. */
            if (!g_st.on && d->force_std == CVBS_STD_AUTO && d->cur_line > 200 && d->cur_line < 350) {
                const float fs = (float)d->sample_rate_hz;
                if (d->cur_line > 285) {
                    d->detected_std = CVBS_STD_PAL;
                    d->nom_line_samples = fs / 15625.0f;
                    d->out_h = 288;
                } else {
                    d->detected_std = CVBS_STD_NTSC;
                    d->nom_line_samples = fs / 15734.2657f;
                    d->out_h = 240;
                }
            }
            if (d->cur_line > 100) {
                d->frames_completed++;
                rk_field_shed();
                rk_field_mark(d);
            }
            d->cur_line = 0;
            d->vsync_cooldown = 180;
            g_st.vp_armed = 0;

            rk_fs_consts(d);
        }
    } else {
        g_fs.run -= 2 * step;
        if (g_fs.run <= 0) {
            g_fs.run = 0;
            d->in_sync = 0;
            g_st.vp_in_broad = 0;
        } else if (g_fs.run < g_fs.k_rearm) {
            g_st.vp_in_broad = 0;
        }
        d->sync_run = g_fs.run;
    }
    d->sync_int = (float)g_fs.run;

    /* the flywheel: a line without an H-sync ends at 1.06 lines */
    d->line_pos += fstep;
    if (d->line_pos >= g_fs.k_fly) {
        g_st.last_edge_valid = 0;
        d->sync_level = (float)g_fs.slev * (1.0f / 1048576.0f);
        d->white_level = (float)g_fs.wlev * (1.0f / 1048576.0f);
        d->line_pos -= d->nom_line_samples;
        /* Place the synthetic boundary at the nominal 1.0H point (now - line_pos),
         * not at 1.06H, so the following line's sync/porch/burst windows stay aligned. */
        uint64_t back = d->line_pos > 0.0f ? (uint64_t)(d->line_pos + 0.5f) : 0u;
        uint64_t fly_end = (now > back && now - back > g_st.line_start) ? (now - back) : now;
        rk_hp_end(d);
        if (g_st.render) rk_fs_line(d, fly_end);
        g_st.line_start = fly_end;
        g_hp.real = 0;
        d->cur_line++;
        d->missed_hsync++;
        if (d->missed_hsync >= 10) {
            d->hsync_locked = 0;
            d->sync_thr_locked = 0.0f;
        }
        if (d->vsync_cooldown > 0) d->vsync_cooldown--;
        if (d->cur_line >= (d->detected_std == CVBS_STD_PAL ? 313 : 263)) {
            d->cur_line = 0;
            g_st.vp_armed = 0;
            if (g_st.on) g_st.vs_miss++;
            d->frames_completed++;
            rk_field_shed();
            rk_field_mark(d);
        }
    }
}

/* The quiet stretch of a locked line: up to n groups with no pulse running and the locked
 * threshold, the levels past their warm-up. rk_fs_filter's arithmetic, without what cannot change
 * here. Stops after the first group under thr; returns the groups taken, *prev: sl before the
 * last one. */
static inline uint32_t rk_fs_quiet(const int16_t *means, uint32_t n, int32_t a4, int32_t thr, int32_t *slp,
                                   int32_t *slevp, int32_t *wlevp, float *line_pos, int32_t *prev,
                                   float fstep)
{
    int32_t sl = *slp, slev = *slevp, wlev = *wlevp, was = sl;
    float pos = *line_pos;
#if RK_NEON
    /* Track sync and white together. The gains are Q24 shifted to Q31
     * so SQDMULH gives the same signed shift without rounding. All gains
     * are below one, so the multiply cannot saturate. */
    int32x2_t levels = {slev, wlev};
    const int32x2_t lower = {-367002, INT32_MIN}, upper = {INT32_MAX, 367002};
    const int32x2_t down = {1924460 << 7, 1342 << 7}, up = {2013 << 7, 984155 << 7};
#else
    /* in registers: the compiler would build them again for every group */
    int32_t c_up = 2013, c_down = 1924460, w_up = 984155, w_down = 1342, lim = 367002;
    __asm__("" : "+r"(c_up), "+r"(c_down), "+r"(w_up), "+r"(w_down), "+r"(lim));
#endif
    uint32_t i = 0;
    while (i < n) {
        was = sl;
        sl += ((means[i++] - sl) * a4 + 16384) >> 15;
#if RK_NEON
        int32x2_t delta = vsub_s32(vdup_n_s32(sl * 256), levels);
        const int32x2_t coeff = vbsl_s32(vcltz_s32(delta), down, up);
        delta = vmin_s32(upper, vmax_s32(lower, delta));
        levels = vadd_s32(levels, vqdmulh_s32(delta, coeff));
#else
        const int32_t vs20 = sl * 256;
        int32_t ds = vs20 - slev, dw = vs20 - wlev;
        const int32_t kd = ds < 0 ? c_down : c_up, kw = dw > 0 ? w_up : w_down;
        if (ds < -lim) ds = -lim;
        if (dw > lim) dw = lim;
        slev += (int32_t)(((int64_t)ds * kd) >> 24);
        wlev += (int32_t)(((int64_t)dw * kw) >> 24);
#endif
        if (sl < thr) break;               /* rk_fs_event moves the line position for this one */
        pos += fstep;
    }
#if RK_NEON
    slev = vget_lane_s32(levels, 0);
    wlev = vget_lane_s32(levels, 1);
#endif
    *slp = sl;
    *slevp = slev;
    *wlevp = wlev;
    *line_pos = pos;
    *prev = was;
    return i;
}

/* ng precomputed Q12 group means. The common group (no pulse running, above the
 * threshold, the flywheel not due) only filters and counts; anything else goes through rk_fs_event. */
static void rk_fs_groups(fm_cvbs_demod_t *d, const int16_t *means, uint32_t ng)
{
    int32_t sl = g_fs.sl, slev = g_fs.slev, wlev = g_fs.wlev;
    const int32_t a4 = g_fs.a4;
    int32_t thr_lock = rk_fs_thr_lock(d);
    float line_pos = d->line_pos;
    const uint32_t step = g_fs.step;
    const float fstep = (float)step, per_step = 1.0f / fstep;
    float fly = g_fs.k_fly - fstep;
    uint32_t gi = g_fs.groups;
    uint64_t vp = g_st.vp_samp;
    int quiet = g_fs.run == 0;
    /* The tile's means go into the ring up front: rk_fs_mean reads groups before g_fs.groups, within
     * a line or two, and a tile overwrites only what is RK_FS_RING - RK_FS_TILE_GROUPS back. */
    for (uint32_t i = 0; i < ng;) {
        const uint32_t at = (gi + i) & (RK_FS_RING - 1u);
        const uint32_t k = ng - i < RK_FS_RING - at ? ng - i : RK_FS_RING - at;
        __builtin_memcpy(&g_fs.ring[at], means + i, k * sizeof(int16_t));
        i += k;
    }
    for (uint32_t i = 0; i < ng;) {
        int32_t prev, thr;
        if (quiet && thr_lock != INT32_MIN && g_fs.init >= 32 && line_pos < fly) {
            /* groups that surely stay short of the flywheel (one spare for the float's rounding) */
            const uint32_t room = (uint32_t)((fly - line_pos) * per_step), left = ng - i;
            if (room > 1u) {
                const uint32_t n = rk_fs_quiet(means + i, room - 1u < left ? room - 1u : left, a4, thr_lock,
                                               &sl, &slev, &wlev, &line_pos, &prev, fstep);
                i += n;
                gi += n;
                vp += step * n;
                if (sl >= thr_lock) continue;
                thr = thr_lock;
                goto event;
            }
        }
        gi++;
        vp += step;
        prev = sl;
        thr = rk_fs_filter(means[i++], &sl, &slev, &wlev, a4, thr_lock);
        if (quiet && sl >= thr && line_pos < fly) {
            line_pos += fstep;
            continue;
        }
    event:
        g_fs.sl = sl;
        g_fs.prev_sl = prev;
        g_fs.slev = slev;
        g_fs.wlev = wlev;
        g_fs.groups = gi;
        g_st.vp_samp = vp;
        d->line_pos = line_pos;
        rk_fs_event(d, thr);
        line_pos = d->line_pos;
        thr_lock = rk_fs_thr_lock(d);
        fly = g_fs.k_fly - fstep;   /* the standard can change */
        quiet = g_fs.run == 0;
    }
    g_fs.sl = sl;
    g_fs.slev = slev;
    g_fs.wlev = wlev;
    g_fs.groups = gi;
    g_st.vp_samp = vp;
    d->line_pos = line_pos;
}

/* A job's FM_S8 bytes through the C2 sync stage (fused streaming conversion + decimation + sync). */
static void rk_fs_run(fm_cvbs_demod_t *d, const uint8_t *p, uint32_t n)
{
    rk_fx_tables_sync(d, d->sample_rate_hz, d->detected_std == CVBS_STD_PAL);
    if (!g_fs.a4 || g_fs.k_fs != d->sample_rate_hz) {
        const float pole = 1.0f - d->sync_lpf_alpha, p4 = pole * pole * pole * pole;
        g_fs.step = d->sample_rate_hz > 25000000u ? 8u : 4u;
        g_fs.a4 = rk_fx_round((1.0f - (g_fs.step == 8u ? p4 * p4 : p4)) * 32768.0f);
    }
    uint64_t td = rk_tick();
    uint64_t decode_before = g_decode_ticks, scale_before = g_scale_ticks, wait_before = g_wait_ticks;
    if (g_fs.rebase) {   /* the stream start or a gap: the ring starts again here */
        g_fs.rebase = 0;
        g_fs.base = g_st.vp_samp;
        g_fs.groups = 0;
    }
    rk_fs_consts(d);
    const uint32_t step = g_fs.step;
    const int full = step == 8u;                /* tail and last hold codes, not Q12 */
    const int32_t one = d->invert_fm ? -1 : 1;
    const int32_t sgn = one * (full ? 256 : RK_FS_CODE_Q12);
    const int declick = g_st.declick;
    uint32_t k = 0;
    if (g_fs.ntail) {
        while (g_fs.ntail < step - 1u && k < n)
            g_fs.tail[g_fs.ntail++] = rk_fx_q12_one(p[k++], sgn, declick, &g_fs.last);
        if (k == n) {
            uint64_t total = rk_tick() - td;
            rk_prof_add(RK_CVBS_PROF_SYNC, total - (g_decode_ticks - decode_before) -
                                               (g_scale_ticks - scale_before) - (g_wait_ticks - wait_before));
            return;
        }
        int32_t sum = rk_fx_q12_one(p[k++], sgn, declick, &g_fs.last);
        for (uint32_t i = 0; i < step - 1u; i++) sum += g_fs.tail[i];
        g_fs.ntail = 0;
        const int16_t m0 = full ? rk_fs_mean8(sum) : (int16_t)((sum + 2) >> 2);
        rk_fs_groups(d, &m0, 1);
    }
    int16_t means[RK_FS_TILE_GROUPS];
    uint32_t ng = (n - k) / step;
    while (ng) {
        uint32_t cg = ng < RK_FS_TILE_GROUPS ? ng : RK_FS_TILE_GROUPS;
        if (full) rk_fs_group_means8(p + k, means, cg, one, declick, &g_fs.last);
        else rk_fs_group_means(p + k, means, cg, sgn, declick, &g_fs.last);
        rk_fs_groups(d, means, cg);
        k += cg * step;
        ng -= cg;
    }
    for (; k < n; k++) g_fs.tail[g_fs.ntail++] = rk_fx_q12_one(p[k], sgn, declick, &g_fs.last);
    uint64_t total = rk_tick() - td;
    rk_prof_add(RK_CVBS_PROF_SYNC, total - (g_decode_ticks - decode_before) - (g_scale_ticks - scale_before) -
                                       (g_wait_ticks - wait_before));
}

/* ---- RAVEN STREAM: the continuous stream (rk_cvbs_stream.h) ---- */
void rk_cvbs_stream_begin(fm_cvbs_demod_t *d)
{
    rk_cvbs_decode_drain();   /* queued lines belong to the stream that ends here */
    g_pq_y.next_row = 0;
    g_pq_vc.row = -9;
    rk_dark_reset();
    __builtin_memset(&g_acc, 0, sizeof(g_acc));   /* the colour killer's votes and the ACC mean */
    __builtin_memset(&g_levels, 0, sizeof(g_levels));
    g_st.behind = 0;
    g_st.render = 1;
    g_st.last_rendered = 1;
    g_st.skip_run = 0;
    g_st.rendered_lines = 0;
    g_st.vp_samp = 0;
    g_st.last_vp_start = 0;
    g_st.vp_armed = 0;
    g_st.vp_in_broad = 0;
    g_st.par_field = 0;
    g_st.par_prev = -1;
    g_st.vshift = 0;
    g_st.par_odd = g_st.par_seen = 0;
    g_st.par_first = 1;             /* the first reading counts at once */
    rk_hp_reset();
    g_st.last_edge_samp = 0;
    g_st.last_edge_valid = 0;
    g_st.std_vs_samp = 0;
    g_st.std_votes = 0;
    rk_fs_reset();
    g_fs.init = 0;
    rk_feed_forget();
    g_st.on = 1;
    g_st.synced = 0;
    g_st.vs_miss = 99;
    d->hsync_locked = 0;
    d->sync_thr_locked = 0.0f;
    d->missed_hsync = 0;
    d->line_pos = 0.0f;
    d->line_len = 0;
    g_st.line_start = 0;
    g_st.hist_w = 0;
    g_st.hist_valid = 0;
    d->in_sync = 0;
    d->sync_int = 0.0f;
    d->sync_run = 0;
    d->vsync_cooldown = 0;
    d->cur_line = 0;
}

int rk_cvbs_stream_synced(void)
{
    return g_st.on && g_st.synced;
}

int rk_cvbs_sync_current(void)
{
    return rk_cvbs_stream_synced() && g_st.vs_miss < 3;
}

/* ---- Phase C3: the caller's blocks are the history (rk_cvbs_feed) ----
 *
 * The sync stage runs on each block where the caller received it, and the pixel stage reads a
 * line's bytes from the blocks by pointer: no job copy, no history copy. g_fmap lists the blocks
 * fed since the stream start, by stream sample index; a block is released (rk_cvbs_feed_released)
 * once the line in progress and every queued line start after it. Only the sync thread writes
 * the map; the decode thread reads entries no queued line can have released. */
#define RK_FEED_MAP 128u           /* > the caller's ring (SB_N in the daemon); a power of two */
static struct rk_fmap { uint64_t start; uint32_t n; const uint8_t *p; } g_fmap[RK_FEED_MAP];
static uint32_t g_fmap_w, g_fmap_r;   /* blocks fed / released (free-running) */

static void rk_feed_forget(void)
{
    __atomic_store_n(&g_fmap_r, g_fmap_w, __ATOMIC_SEQ_CST);
}

static const uint8_t *rk_feed_bytes(uint64_t a0, int cnt, uint8_t *buf)
{
    const uint32_t w = __atomic_load_n(&g_fmap_w, __ATOMIC_ACQUIRE);
    const uint32_t r = __atomic_load_n(&g_fmap_r, __ATOMIC_ACQUIRE);
    uint32_t k = w;
    while (k != r && g_fmap[(k - 1u) % RK_FEED_MAP].start > a0) k--;   /* newest at or before a0 */
    int got = 0;
    for (k = k != r ? k - 1u : w; k != w && got < cnt; k++) {
        const struct rk_fmap *b = &g_fmap[k % RK_FEED_MAP];
        uint64_t at = a0 + (uint64_t)got;
        if (at < b->start || at >= b->start + b->n) break;   /* not there: a bug, see below */
        uint32_t off = (uint32_t)(at - b->start), take = b->n - off;
        if (take > (uint32_t)(cnt - got)) take = (uint32_t)(cnt - got);
        if (!got && take == (uint32_t)cnt) return b->p + off;   /* inside one block */
        __builtin_memcpy(buf + got, b->p + off, take);
        got += (int)take;
    }
    /* Lines never reach past the sync stage or before a gap, so this does not happen; if it
     * did, the missing bytes read as 0 (blank-ish) rather than another block's memory. */
    if (got < cnt) __builtin_memset(buf + got, 0, (unsigned long)(cnt - got));
    return buf;
}

/* The first stream sample a line still needs: the one in progress and the oldest queued. */
static uint64_t rk_feed_need(void)
{
    uint64_t need = g_st.line_start;
    uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
    while (r != g_lq.w && g_lq.rec[r % RK_LQ_N].marker) r++;
    if (r != g_lq.w) {
        const struct rk_line_rec *o = &g_lq.rec[r % RK_LQ_N];
        if (o->start < need) need = o->start;
    }
    return need > RK_FX_WARM ? need - RK_FX_WARM : 0u;
}

uint32_t rk_cvbs_feed_released(void)
{
    const uint64_t need = rk_feed_need();
    uint32_t r = g_fmap_r;
    while (r != g_fmap_w) {
        const struct rk_fmap *b = &g_fmap[r % RK_FEED_MAP];
        if (b->start + b->n > need) break;
        r++;
    }
    __atomic_store_n(&g_fmap_r, r, __ATOMIC_RELEASE);
    return r;
}

uint32_t rk_cvbs_feed_count(void) { return g_fmap_w; }

int rk_cvbs_feed(fm_cvbs_demod_t *d, const uint8_t *p, uint32_t n, int begin, uint32_t gap)
{
    int f0 = d->frames_completed;
    if (begin || !g_st.on) {
        rk_cvbs_stream_begin(d);
    } else if (gap) {
        uint32_t tail = g_fs.ntail;   /* a cut group is dropped with the gap */
        rk_fs_reset();
        rk_cvbs_skip(d, gap + tail);
        g_st.hist_w += gap;
        g_st.hist_valid = g_st.hist_w;
    }
    if (n) {
        /* room in the map: lines still queued may need the oldest block */
        while (g_fmap_w - rk_cvbs_feed_released() >= RK_FEED_MAP) {
            if (g_lq.mode == 2) rk_lq_cancel_retire();
            uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
            if (r == g_lq.w) break;   /* only the line in progress: a block shorter than a line */
            if (g_lq.mode == 1) rk_lq_run_one();
            else rk_lq_sleep_sync(r);
        }
        if (g_fmap_w - g_fmap_r >= RK_FEED_MAP) {
            /* one line spans the whole map (tiny blocks): end it here as at a gap */
            rk_cvbs_skip(d, g_fs.ntail);
            rk_fs_reset();
            g_st.hist_valid = g_st.hist_w;
            rk_cvbs_feed_released();
        }
        struct rk_fmap *b = &g_fmap[g_fmap_w % RK_FEED_MAP];
        b->start = g_st.hist_w;
        b->n = n;
        b->p = p;
        __atomic_store_n(&g_fmap_w, g_fmap_w + 1u, __ATOMIC_RELEASE);
        g_st.hist_w += n;
        rk_fs_run(d, p, n);
    }
    if (d->frames_completed != (uint32_t)f0 && !rk_cvbs_field_async()) rk_cvbs_decode_drain();
    rk_cvbs_feed_released();
    return d->frames_completed - f0;
}

void rk_cvbs_feed_flush(fm_cvbs_demod_t *d)
{
    rk_cvbs_decode_drain();
    if (g_st.on) {
        g_no_mark = 1;
        rk_cvbs_skip(d, g_fs.ntail);   /* the line in progress ends here, as at a gap */
        g_no_mark = 0;
        rk_fs_reset();
        g_st.hist_valid = g_st.hist_w;
    }
    rk_feed_forget();
}

void rk_cvbs_stream_declick(int on)
{
    g_st.declick = on;
}

void rk_cvbs_stream_tune(float click_rad)
{
    g_st.click_rad = click_rad;
}

void rk_cvbs_set_load(int behind)
{
    g_st.behind = behind;
}

int rk_cvbs_last_rendered(void)
{
    return g_st.last_rendered;
}

unsigned rk_cvbs_fields_skipped(void)
{
    return g_st.fields_skipped;
}

int rk_cvbs_last_line_edge(uint64_t *out_sample)
{
    if (!g_st.last_edge_valid) return 0;
    if (out_sample) *out_sample = g_st.last_edge_samp;
    return 1;
}
