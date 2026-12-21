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
#include "rk_decode_math.h"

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
    int      par_prev, vshift;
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
#define RK_PQ_CLICK_W   0.02f        /* noise power one click per line adds (span^2 units) */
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

/* Horizontal luma low-pass, per level step: symmetric 7 taps (Q14, sum 16384) on the 640 pixels
 * (12.2 MHz pixel rate). Gaussian, sigma 0.30 .. 1.10 pixels: -3 dB from ~5.4 down to ~1.5 MHz. */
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
    /* Edge-padded L1-hot buffer avoids loop-carried dependencies and enables branchless 8-wide NEON. */
    int16_t src[CVBS_OUT_W + 6];
    __builtin_memcpy(src + 3, ycol, CVBS_OUT_W * sizeof(int16_t));
    src[0] = src[1] = src[2] = ycol[0];
    src[CVBS_OUT_W + 3] = src[CVBS_OUT_W + 4] = src[CVBS_OUT_W + 5] = ycol[CVBS_OUT_W - 1];
    const int16_t *s = src + 3;
    const unsigned pairs = rk_decode_luma_pairs((int16_t)t2, (int16_t)t3);
    int x = 0;
#if RK_NEON
    /* Specialize once per line, not per pixel. Zero coefficients were previously
     * still loaded and multiplied at the low picture levels. */
#define RK_LUMA_KERNEL(PAIRS) do { \
    for (; x + 8 <= CVBS_OUT_W; x += 8) { \
        int16x8_t c0 = vld1q_s16(s + x); \
        int32x4_t al = vmull_n_s16(vget_low_s16(c0), (int16_t)t0); \
        int32x4_t ah = vmull_high_n_s16(c0, (int16_t)t0); \
        RK_LUMA_PAIR(1, t1); \
        if ((PAIRS) >= 2) { RK_LUMA_PAIR(2, t2); } \
        if ((PAIRS) >= 3) { RK_LUMA_PAIR(3, t3); } \
        vst1q_s16(ycol + x, vcombine_s16(vrshrn_n_s32(al, 14), vrshrn_n_s32(ah, 14))); \
    } \
} while (0)
#define RK_LUMA_PAIR(N, T) do { \
    int16x8_t m = vld1q_s16(s + x - (N)), p = vld1q_s16(s + x + (N)); \
    al = vmlal_n_s16(vmlal_n_s16(al, vget_low_s16(m), (int16_t)(T)), vget_low_s16(p), (int16_t)(T)); \
    ah = vmlal_high_n_s16(vmlal_high_n_s16(ah, m, (int16_t)(T)), p, (int16_t)(T)); \
} while (0)
    if (pairs == 1u) { RK_LUMA_KERNEL(1); }
    else if (pairs == 2u) { RK_LUMA_KERNEL(2); }
    else { RK_LUMA_KERNEL(3); }
#undef RK_LUMA_PAIR
#undef RK_LUMA_KERNEL
#endif
    for (; x < CVBS_OUT_W; x++) {
        int32_t a = t0 * s[x] + t1 * (s[x - 1] + s[x + 1]);
        if (pairs >= 2u) a += t2 * (s[x - 2] + s[x + 2]);
        if (pairs >= 3u) a += t3 * (s[x - 3] + s[x + 3]);
        ycol[x] = (int16_t)((a + 8192) >> 14);
    }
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

#define RK_SHED_MAX 2u       /* skip at most this many fields in a row (floor ~1/3 of fields) */

/* decide render/skip for the NEXT field at a real field boundary (not for gap-ended fields) */
static inline void rk_field_shed(void)
{
    g_st.last_rendered = g_st.render;
    g_st.rendered_lines = 0;
    if (!g_st.behind || g_st.skip_run >= RK_SHED_MAX) {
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
}

/* Phase B: native NV12 rows. The decoder writes each pixel's luma straight into the row the
 * target gave it and each horizontal chroma pair (rounded mean of two pixels) into the field's
 * NV12 chroma row row / 2. An even row keeps its chroma pairs in a one-row history; the odd row
 * of the same field writes the rounded mean of that history and its own pairs (the same numbers
 * the packed fb path gave after the sink's vertical average). A row whose partner row is missing
 * in this field writes its own pairs alone. Only the decode thread (or the sync thread in mode
 * 0, never both) touches the history. */
static uint8_t g_uv_hist[CVBS_OUT_W];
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
    uint64_t valid;                /* real samples from here (after a gap) */
    int invert;                    /* the FM sign */
    float glob_span, sync_level, white_level;   /* the envelope when the line ended */
    int marker;                    /* 1: not a line, a field end (fe) */
    struct rk_cvbs_field_end fe;
};

#define RK_LQ_N 384u               /* queued lines: more than a field plus a job (263 + 160) */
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
 * measures the burst and decodes the 640 pixels with the float path's sample positions and
 * filters in integer arithmetic. They equalled the float path (removed in C4) within rounding;
 * integer only, so NEON and plain-C builds give the same bytes. */
#define RK_FX_WARM   16u
#define RK_FX_TAPS   8
#define RK_FX_BURST  256                   /* burst samples tabulated (cb1 at 15.36 MS/s: 119) */

static inline int32_t rk_fx_round(float v) { return (int32_t)(v + (v < 0.0f ? -0.5f : 0.5f)); }

static struct {
    uint32_t fs;
    int pal;
    float cr;                              /* click radius the click table was made for */
    float last;                            /* the last pixel's position: the line must reach it */
    int16_t i0[CVBS_OUT_W], ip[CVBS_OUT_W], in[CVBS_OUT_W];
    int16_t f0[CVBS_OUT_W], fp[CVBS_OUT_W], fn[CVBS_OUT_W];   /* Q15 fractions */
    int16_t c[CVBS_OUT_W], s[CVBS_OUT_W];                     /* Q14 subcarrier at the pixel */
    int16_t bc[RK_FX_BURST], bs[RK_FX_BURST];                 /* Q14 subcarrier at sample i */
    int32_t alpha;                                            /* video LPF, Q15 */
    int32_t taps[RK_FX_TAPS];                                 /* its first taps, Q15, sum 1 */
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
    if (TX.cr == g_st.click_rad && TX.alpha && TX.fs == fs_hz && TX.pal == is_pal) return;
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
    }
    if (TX.fs == fs_hz && TX.pal == is_pal) return;
    const float fs = (float)fs_hz, us_to_s = fs * 1e-6f;
    const float fsc = is_pal ? 4433618.75f : 3579545.45f;
    const float w_sc = TWO_PI_F * fsc / fs;
    const float act_start = (is_pal ? 10.6f : 9.75f) * us_to_s;
    const float act_dur = (is_pal ? 52.0f : 52.4f) * us_to_s;
    const float step = act_dur / (float)CVBS_OUT_W;
    const float sc_half_f = 0.5f * fs / fsc;
    const int sc_margin = (int)sc_half_f + 2;
    for (int x = 0; x < CVBS_OUT_W; x++) {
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
 * the three positions) from lb[base[g] .. base[g] + 24) with one 48-byte table lookup each. */
static struct {
    uint32_t fs;
    int pal, ok;
    int16_t base[CVBS_OUT_W / 8];
    uint8_t idx[CVBS_OUT_W / 8][6][16];
} TN;

static void rk_fx_gather_tables(void)
{
    TN.ok = 1;
    for (int g = 0; g < CVBS_OUT_W / 8; g++) {
        int base = TX.ip[8 * g] < TX.i0[8 * g] ? TX.ip[8 * g] : TX.i0[8 * g];
        TN.base[g] = (int16_t)base;
        for (int k = 0; k < 8; k++) {
            const int x = 8 * g + k;
            const int pos[3] = { TX.i0[x], TX.ip[x], TX.in[x] };
            for (int j = 0; j < 3; j++) {
                for (int h = 0; h < 2; h++) {
                    int e = pos[j] + h - base;          /* element 0..23 of the window */
                    if (e < 0 || e > 23 || base + 24 > 2048) TN.ok = 0;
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
 * already in NEON registers, avoiding a second 1,280 B pass over ccol. */
static void rk_fx_comb_chroma(const int16_t *lb, const int16_t *i0, const int16_t *f0, const int16_t *ip,
                              const int16_t *fp, const int16_t *in, const int16_t *fn,
                              int prefix, const int16_t tail[8], const int16_t *cc, const int16_t *cs,
                              int16_t *ycol, int16_t *ccol, int16_t *cp, int16_t *cq)
{
    int x = 0;
#if RK_NEON
    if (TN.ok) {
        for (int g = 0; x + 8 <= prefix; g++, x += 8) {
            const uint8_t *w = (const uint8_t *)(lb + TN.base[g]);
            uint8x16x3_t t = { { vld1q_u8(w), vld1q_u8(w + 16), vld1q_u8(w + 32) } };
            int16x8_t v[6];
            for (int j = 0; j < 6; j++) v[j] = vreinterpretq_s16_u8(vqtbl3q_u8(t, vld1q_u8(TN.idx[g][j])));
            int16x8_t raw = vaddq_s16(v[0], vqrdmulhq_s16(vsubq_s16(v[1], v[0]), vld1q_s16(f0 + x)));
            int16x8_t rp = vaddq_s16(v[2], vqrdmulhq_s16(vsubq_s16(v[3], v[2]), vld1q_s16(fp + x)));
            int16x8_t rn = vaddq_s16(v[4], vqrdmulhq_s16(vsubq_s16(v[5], v[4]), vld1q_s16(fn + x)));
            int32x4_t sl = vaddq_s32(vaddl_s16(vget_low_s16(rp), vget_low_s16(rn)), vshll_n_s16(vget_low_s16(raw), 1));
            int32x4_t sh = vaddq_s32(vaddl_high_s16(rp, rn), vshll_high_n_s16(raw, 1));
            int16x8_t ya = vcombine_s16(vmovn_s32(vrshrq_n_s32(sl, 2)), vmovn_s32(vrshrq_n_s32(sh, 2)));
            int16x8_t k = vsubq_s16(raw, ya);
            vst1q_s16(ycol + x, ya);
            if (ccol) vst1q_s16(ccol + x, k);
            if (cp) {
                int16x8_t c = vld1q_s16(cc + x), s = vld1q_s16(cs + x);
                vst1q_s16(cp + x, vcombine_s16(vqrshrn_n_s32(vmull_s16(vget_low_s16(k), vget_low_s16(c)), 14),
                                               vqrshrn_n_s32(vmull_high_s16(k, c), 14)));
                vst1q_s16(cq + x, vcombine_s16(vqrshrn_n_s32(vmull_s16(vget_low_s16(k), vget_low_s16(s)), 14),
                                               vqrshrn_n_s32(vmull_high_s16(k, s), 14)));
            }
        }
    }
#endif
    for (; x < CVBS_OUT_W; x++) {
        const int use_tail = x >= prefix;
        int32_t raw = rk_fx_lerp(lb, use_tail ? tail[0] : i0[x], use_tail ? tail[1] : f0[x]);
        int32_t rp = rk_fx_lerp(lb, use_tail ? tail[2] : ip[x], use_tail ? tail[3] : fp[x]);
        int32_t rn = rk_fx_lerp(lb, use_tail ? tail[4] : in[x], use_tail ? tail[5] : fn[x]);
        int32_t ya = (2 * raw + rp + rn + 2) >> 2;
        int16_t k = (int16_t)(raw - ya);
        ycol[x] = (int16_t)ya;
        if (ccol) ccol[x] = k;
        if (cp) {
            int32_t pv = ((int32_t)k * (use_tail ? tail[6] : cc[x]) + 8192) >> 14;
            int32_t qv = ((int32_t)k * (use_tail ? tail[7] : cs[x]) + 8192) >> 14;
            cp[x] = (int16_t)(pv > 32767 ? 32767 : pv < -32768 ? -32768 : pv);
            cq[x] = (int16_t)(qv > 32767 ? 32767 : qv < -32768 ? -32768 : qv);
        }
    }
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
    for (; x + 8 <= CVBS_OUT_W; x += 8) {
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
    for (; x < CVBS_OUT_W; x++) {
        int32_t yy = ycol[x], u = ucol ? ucol[x] : 0, v = vcol ? vcol[x] : 0;
        y8[x] = (uint8_t)rk_fx_level(m->ky * yy + m->ku * u + m->kv * v, m, 16, 16, 235);
        cb8[x] = ucol ? (uint8_t)rk_fx_level(m->bu * u + m->bv * v, m, 128, 16, 240) : 128u;
        cr8[x] = ucol ? (uint8_t)rk_fx_level(m->ru * u + m->rv * v, m, 128, 16, 240) : 128u;
    }
}

/* Fused BT.709 matrix + NV12 4:2:0 subsampling: writes luma directly to o->y and interleaved
 * rounded-mean chroma directly to o->uv (eliminates y8/cb8/cr8 intermediate buffers and memcpy). */
static void rk_fx_yuv_nv12(const int16_t *ycol, const int32_t *ucol, const int32_t *vcol,
                           const struct rk_fx_mat *m, struct rk_nv12_out *o)
{
    int x = 0;
#if RK_NEON
    const int32x4_t sh = vdupq_n_s32(-m->shift), half = vdupq_n_s32(m->half);
    const int32x4_t y16 = vdupq_n_s32(16), y235 = vdupq_n_s32(235), c128 = vdupq_n_s32(128);
    const int32x4_t c16 = vdupq_n_s32(16), c240 = vdupq_n_s32(240);
    const uint8x8_t m128 = vdup_n_u8(128);
#define RK_FX_LEVEL(acc, base, lo, hi) \
    vminq_s32(hi, vmaxq_s32(lo, vaddq_s32(base, vshlq_s32(vaddq_s32(acc, half), sh))))
    for (; x + 16 <= CVBS_OUT_W; x += 16) {
        uint8x8_t bv_lo, bv_hi, cv_lo, cv_hi;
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
            uint16x8_t l = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(al, y16, y16, y235))),
                                        vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(ah, y16, y16, y235))));
            vst1_u8(o->y + xg, vmovn_u16(l));
            if (ucol) {
                uint16x8_t b = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(bl, c128, c16, c240))),
                                            vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(bh, c128, c16, c240))));
                uint16x8_t c = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(cl, c128, c16, c240))),
                                            vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(ch, c128, c16, c240))));
                if (!g) { bv_lo = vmovn_u16(b); cv_lo = vmovn_u16(c); }
                else    { bv_hi = vmovn_u16(b); cv_hi = vmovn_u16(c); }
            }
        }
        uint8x8x2_t uv;
        if (ucol) {
            uint8x16_t b16 = vcombine_u8(bv_lo, bv_hi);
            uint8x16_t c16v = vcombine_u8(cv_lo, cv_hi);
            uv.val[0] = vget_low_u8(vrhaddq_u8(vuzp1q_u8(b16, b16), vuzp2q_u8(b16, b16)));
            uv.val[1] = vget_low_u8(vrhaddq_u8(vuzp1q_u8(c16v, c16v), vuzp2q_u8(c16v, c16v)));
        } else {
            uv.val[0] = m128;
            uv.val[1] = m128;
        }
        if (o->top) {
            uint8x8x2_t h = vld2_u8(o->hist + x);
            uv.val[0] = vrhadd_u8(h.val[0], uv.val[0]);
            uv.val[1] = vrhadd_u8(h.val[1], uv.val[1]);
        } else if (o->hist) {
            vst2_u8(o->hist + x, uv);
        }
        vst2_u8(o->uv + x, uv);
    }
#undef RK_FX_LEVEL
#endif
    for (; x + 2 <= CVBS_OUT_W; x += 2) {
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

/* Fused burst chroma rotation + BT.709 matrix + NV12 4:2:0 subsampling: skips the 5.12 KiB/line
 * ucol/vcol int32 intermediate buffers when no stateful chroma PQ filter sits between them.
 * Bit-exact against rk_fx_rotate() followed by rk_fx_yuv_nv12(). */
static void rk_fx_rot_yuv_nv12(const int16_t *ycol, const int16_t *cp, const int16_t *cq,
                               int32_t bc2, int32_t bs2, int vneg,
                               const struct rk_fx_mat *m, struct rk_nv12_out *o)
{
    int x = 0;
    const int32_t vs = vneg ? -1 : 1;
#if RK_NEON
    const int32x4_t hi65 = vdupq_n_s32(65535), lo65 = vdupq_n_s32(-65535);
    const int32x4_t sh = vdupq_n_s32(-m->shift), half = vdupq_n_s32(m->half);
    const int32x4_t y16 = vdupq_n_s32(16), y235 = vdupq_n_s32(235), c128 = vdupq_n_s32(128);
    const int32x4_t c16 = vdupq_n_s32(16), c240 = vdupq_n_s32(240);
#define RK_FX_LEVEL(acc, base, lo, hi) \
    vminq_s32(hi, vmaxq_s32(lo, vaddq_s32(base, vshlq_s32(vaddq_s32(acc, half), sh))))
    for (; x + 16 <= CVBS_OUT_W; x += 16) {
        uint8x8_t bv_lo, bv_hi, cv_lo, cv_hi;
        for (int g = 0; g < 2; g++) {
            const int xg = x + g * 8;
            int16x8_t p8 = vld1q_s16(cp + xg), q8 = vld1q_s16(cq + xg);
            /* Burst unit-vector coefficients are bounded by 2.45*4096; keep
             * the same 32-bit accumulator and round, without widening the inputs first. */
            int32x4_t ul = vrshrq_n_s32(vmlal_n_s16(vmull_n_s16(vget_low_s16(p8), (int16_t)bc2), vget_low_s16(q8), (int16_t)bs2), 12);
            int32x4_t uh = vrshrq_n_s32(vmlal_high_n_s16(vmull_high_n_s16(p8, (int16_t)bc2), q8, (int16_t)bs2), 12);
            int32x4_t vl = vrshrq_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(p8), (int16_t)bs2), vget_low_s16(q8), (int16_t)bc2), 12);
            int32x4_t vh = vrshrq_n_s32(vmlsl_high_n_s16(vmull_high_n_s16(p8, (int16_t)bs2), q8, (int16_t)bc2), 12);
            if (vneg) { vl = vnegq_s32(vl); vh = vnegq_s32(vh); }
            ul = vminq_s32(hi65, vmaxq_s32(lo65, ul));
            uh = vminq_s32(hi65, vmaxq_s32(lo65, uh));
            vl = vminq_s32(hi65, vmaxq_s32(lo65, vl));
            vh = vminq_s32(hi65, vmaxq_s32(lo65, vh));

            int16x8_t yy = vld1q_s16(ycol + xg);
            int32x4_t al = vmlaq_n_s32(vmlaq_n_s32(vmull_n_s16(vget_low_s16(yy), (int16_t)m->ky), ul, m->ku), vl, m->kv);
            int32x4_t ah = vmlaq_n_s32(vmlaq_n_s32(vmull_high_n_s16(yy, (int16_t)m->ky), uh, m->ku), vh, m->kv);
            int32x4_t bl = vmlaq_n_s32(vmulq_n_s32(ul, m->bu), vl, m->bv);
            int32x4_t bh = vmlaq_n_s32(vmulq_n_s32(uh, m->bu), vh, m->bv);
            int32x4_t cl = vmlaq_n_s32(vmulq_n_s32(ul, m->ru), vl, m->rv);
            int32x4_t ch = vmlaq_n_s32(vmulq_n_s32(uh, m->ru), vh, m->rv);

            uint16x8_t l = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(al, y16, y16, y235))),
                                        vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(ah, y16, y16, y235))));
            vst1_u8(o->y + xg, vmovn_u16(l));
            uint16x8_t b = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(bl, c128, c16, c240))),
                                        vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(bh, c128, c16, c240))));
            uint16x8_t c = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(cl, c128, c16, c240))),
                                        vmovn_u32(vreinterpretq_u32_s32(RK_FX_LEVEL(ch, c128, c16, c240))));
            if (!g) { bv_lo = vmovn_u16(b); cv_lo = vmovn_u16(c); }
            else    { bv_hi = vmovn_u16(b); cv_hi = vmovn_u16(c); }
        }
        uint8x16_t b16 = vcombine_u8(bv_lo, bv_hi);
        uint8x16_t c16v = vcombine_u8(cv_lo, cv_hi);
        uint8x8x2_t uv;
        uv.val[0] = vget_low_u8(vrhaddq_u8(vuzp1q_u8(b16, b16), vuzp2q_u8(b16, b16)));
        uv.val[1] = vget_low_u8(vrhaddq_u8(vuzp1q_u8(c16v, c16v), vuzp2q_u8(c16v, c16v)));
        if (o->top) {
            uint8x8x2_t h = vld2_u8(o->hist + x);
            uv.val[0] = vrhadd_u8(h.val[0], uv.val[0]);
            uv.val[1] = vrhadd_u8(h.val[1], uv.val[1]);
        } else if (o->hist) {
            vst2_u8(o->hist + x, uv);
        }
        vst2_u8(o->uv + x, uv);
    }
#undef RK_FX_LEVEL
#endif
    for (; x + 2 <= CVBS_OUT_W; x += 2) {
        int32_t u0 = ((int32_t)cp[x]     * bc2 + (int32_t)cq[x]     * bs2 + 2048) >> 12;
        int32_t v0 = vs * (((int32_t)cp[x]     * bs2 - (int32_t)cq[x]     * bc2 + 2048) >> 12);
        int32_t u1 = ((int32_t)cp[x + 1] * bc2 + (int32_t)cq[x + 1] * bs2 + 2048) >> 12;
        int32_t v1 = vs * (((int32_t)cp[x + 1] * bs2 - (int32_t)cq[x + 1] * bc2 + 2048) >> 12);
        if (u0 > 65535) u0 = 65535; else if (u0 < -65535) u0 = -65535;
        if (v0 > 65535) v0 = 65535; else if (v0 < -65535) v0 = -65535;
        if (u1 > 65535) u1 = 65535; else if (u1 < -65535) u1 = -65535;
        if (v1 > 65535) v1 = 65535; else if (v1 < -65535) v1 = -65535;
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
    __builtin_memcpy(o->y, y8, CVBS_OUT_W);
    int k = 0;
#if RK_NEON
    for (; k + 16 <= CVBS_OUT_W / 2; k += 16) {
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
    for (; k < CVBS_OUT_W / 2; k++) {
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
    unsigned low_rows, rows_seen, low_fields;
} g_levels;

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
        if (restart) g_levels.low_rows = g_levels.rows_seen = g_levels.low_fields = 0;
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

static int rk_ntsc_setup(const int16_t *y, int32_t blank, unsigned row)
{
    if (g_setup_mode == 0) return 0;
    if (g_setup_mode == 1) return 1;
    if (g_setup_mode < 0 && g_pq_mode != 1) return 1;
    if (g_levels.low_fields == 2) return 0;
    /* Ignore blanking at the edges. Average 32-sample patches so the FM noise on N3
     * does not turn a black level at 7.5 IRE into a false zero-setup hit. */
    if (g_levels.ready && row >= 16 && row < 224) {
        const int pn = 32;
        const int limit = rk_fx_round(g_levels.span.held * (4096.0f * (float)pn * 0.035f));
        int hits = 0;
        for (int x = 32; x + pn <= CVBS_OUT_W - 32; x += 32) {
            int sum = -pn * blank;
            for (int i = 0; i < pn; i++) sum += y[x+i];
            if (sum <= limit && ++hits == 2) {
                g_levels.low_rows++;
                break;
            }
        }
        if (++g_levels.rows_seen >= 416) {
            if (g_levels.low_fields < 2)
                g_levels.low_fields = g_levels.low_rows >= 40 ? g_levels.low_fields + 1 : 0;
            g_levels.low_rows = 0;
            g_levels.rows_seen = 0;
            if (g_levels.low_fields >= 2) return 0;
        }
    }
    return 1;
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
 * 1/4 per pass, 1/8 from half the level up. */
static void rk_pq_chroma(int16_t *ucol, int16_t *vcol, int level)
{
    const int sh = level >= RK_PQ_ONE / 2 ? 3 : 2, rnd = 1 << (sh - 1);
    int32_t uf = 0, vf = 0;
    for (int x = 0; x < CVBS_OUT_W; x++) {
        uf += ((int32_t)ucol[x] - uf + rnd) >> sh;
        vf += ((int32_t)vcol[x] - vf + rnd) >> sh;
        ucol[x] = (int16_t)uf;
        vcol[x] = (int16_t)vf;
    }
    for (int x = CVBS_OUT_W - 1; x >= 0; x--) {
        uf += ((int32_t)ucol[x] - uf + rnd) >> sh;
        vf += ((int32_t)vcol[x] - vf + rnd) >> sh;
        ucol[x] = (int16_t)uf;
        vcol[x] = (int16_t)vf;
    }
}

/* Picture: chroma noise is new on every line, so after the horizontal filter it still shows as
 * coloured stripes. Blend each line's chroma with the row above it in the same field (already
 * decoded: a recursive filter downwards, nothing waits). A row
 * that does not follow the last one (a gap, a new field) starts fresh. */
static struct {
    int32_t u[CVBS_OUT_W], v[CVBS_OUT_W];
    int row;
    uint32_t field;
    uint64_t valid;
} g_pq_vc = { .row = -9 };

static void rk_pq_chroma_vertical(int32_t *ucol, int32_t *vcol, const struct rk_line_rec *r, int level, float inv)
{
    const struct rk_cvbs_line *v = &r->v;
    const int follows = (int)v->row == g_pq_vc.row + 1 && v->frames_completed == g_pq_vc.field &&
                        r->valid == g_pq_vc.valid;
    if (follows && level < RK_PQ_ONE / 2) {
        /* Even clean composite has alternating false colour on fine luma
         * detail. Mix a quarter of the preceding line only for similar hues. */
        const int limit = rk_fx_round(0.10f * 4096.0f / inv);
        int x = 0;
#if RK_NEON
        const int32x4_t vlim = vdupq_n_s32(limit);
        for (; x + 4 <= CVBS_OUT_W; x += 4) {
            int32x4_t u = vld1q_s32(ucol + x), vv = vld1q_s32(vcol + x);
            int32x4_t pu = vld1q_s32(g_pq_vc.u + x), pv = vld1q_s32(g_pq_vc.v + x);
            int32x4_t du = vsubq_s32(pu, u), dv = vsubq_s32(pv, vv);
            int32x4_t m = vreinterpretq_s32_u32(vcltq_s32(vaddq_s32(vabsq_s32(du), vabsq_s32(dv)), vlim));
            u  = vaddq_s32(u,  vandq_s32(m, vrshrq_n_s32(du, 2)));
            vv = vaddq_s32(vv, vandq_s32(m, vrshrq_n_s32(dv, 2)));
            vst1q_s32(ucol + x, u);      vst1q_s32(g_pq_vc.u + x, u);
            vst1q_s32(vcol + x, vv);     vst1q_s32(g_pq_vc.v + x, vv);
        }
#endif
        for (; x < CVBS_OUT_W; x++) {
            int du = g_pq_vc.u[x] - ucol[x], dv = g_pq_vc.v[x] - vcol[x];
            int similar = __builtin_abs(du) + __builtin_abs(dv) < limit;
            int32_t nu = ucol[x] + (similar ? (du + 2) >> 2 : 0);
            int32_t nv = vcol[x] + (similar ? (dv + 2) >> 2 : 0);
            ucol[x] = g_pq_vc.u[x] = nu;
            vcol[x] = g_pq_vc.v[x] = nv;
        }
    } else if (follows) {
        /* Q14, up to 0.65; |u|, |v| <= 65535, so the product stays in 32 bits */
        const int32_t keep = (int32_t)level * 10650 / RK_PQ_ONE;
        int x = 0;
#if RK_NEON
        for (; x + 4 <= CVBS_OUT_W; x += 4) {
            int32x4_t u = vld1q_s32(ucol + x), vv = vld1q_s32(vcol + x);
            int32x4_t pu = vld1q_s32(g_pq_vc.u + x), pv = vld1q_s32(g_pq_vc.v + x);
            int32x4_t du = vsubq_s32(pu, u), dv = vsubq_s32(pv, vv);
            u  = vaddq_s32(u,  vrshrq_n_s32(vmulq_n_s32(du, keep), 14));
            vv = vaddq_s32(vv, vrshrq_n_s32(vmulq_n_s32(dv, keep), 14));
            vst1q_s32(ucol + x, u);      vst1q_s32(g_pq_vc.u + x, u);
            vst1q_s32(vcol + x, vv);     vst1q_s32(g_pq_vc.v + x, vv);
        }
#endif
        for (; x < CVBS_OUT_W; x++) {
            int32_t nu = ucol[x] + (((g_pq_vc.u[x] - ucol[x]) * keep + 8192) >> 14);
            int32_t nv = vcol[x] + (((g_pq_vc.v[x] - vcol[x]) * keep + 8192) >> 14);
            ucol[x] = g_pq_vc.u[x] = nu;
            vcol[x] = g_pq_vc.v[x] = nv;
        }
    } else {
        __builtin_memcpy(g_pq_vc.u, ucol, sizeof g_pq_vc.u);
        __builtin_memcpy(g_pq_vc.v, vcol, sizeof g_pq_vc.v);
    }
    g_pq_vc.row = (int)v->row;
    g_pq_vc.field = v->frames_completed;
    g_pq_vc.valid = r->valid;
}

/* Auto: reduce grain on similar rows, tapering to zero across contrasting
 * edges. Keep only the preceding row of this field, never a displayed buffer. */
static struct {
    uint8_t y[CVBS_OUT_W];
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
    for (int x = 0; x < CVBS_OUT_W; x += 16) {
        uint8x16_t a = vld1q_u8(y + x), b = vld1q_u8(prev + x);
        uint8x16_t d = vabdq_u8(a, b);
        uint8x16_t delta = vshrq_n_u8(vminq_u8(d, vqsubq_u8(span, d)), 1);
        vst1q_u8(y + x, vbslq_u8(vcgtq_u8(a, b), vsubq_u8(a, delta), vaddq_u8(a, delta)));
    }
#else
    for (int x = 0; x < CVBS_OUT_W; x++) {
        int d = (int)prev[x] - y[x];
        int a = d < 0 ? -d : d;
        int w = a < t ? a : 2 * t - a;
        int delta = w > 0 ? w / 2 : 0;
        y[x] += d < 0 ? -delta : delta;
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
    __builtin_memcpy(g_pq_y.y, y, sizeof g_pq_y.y);
    g_pq_y.next_row = r->v.row + 1;
    g_pq_y.field = r->v.frames_completed;
    g_pq_y.valid = r->valid;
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
static void rk_pq_luma_detail(int16_t *ycol, const int16_t *ccol, const int16_t *cc, const int16_t *cs,
                              int short_x, int16_t short_c, int16_t short_s,
                              int16_t bc2, int16_t bs2, const int32_t *ucol, const int32_t *vcol, int vneg,
                              int level)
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
    const int lim = short_x < CVBS_OUT_W ? short_x : CVBS_OUT_W;
    int x = 0;
#if RK_NEON
    const int16x8_t vk = vdupq_n_s16((int16_t)keep);
    for (; x + 8 <= lim; x += 8) {
        const int16x8_t c = vld1q_s16(cc + x), s = vld1q_s16(cs + x);
        const int16x8_t nu = vcombine_s16(vrshrn_n_s32(vmlal_n_s16(vmull_n_s16(vget_low_s16(c), bn), vget_low_s16(s), sn), 14),
                                          vrshrn_n_s32(vmlal_high_n_s16(vmull_high_n_s16(c, bn), s, sn), 14));
        const int16x8_t nv = vcombine_s16(vrshrn_n_s32(vmlsl_n_s16(vmull_n_s16(vget_low_s16(c), sn), vget_low_s16(s), bn), 14),
                                          vrshrn_n_s32(vmlsl_high_n_s16(vmull_high_n_s16(c, sn), s, bn), 14));
        const int16x8_t u = vcombine_s16(vrshrn_n_s32(vld1q_s32(ucol + x), 2), vrshrn_n_s32(vld1q_s32(ucol + x + 4), 2));
        int16x8_t v = vcombine_s16(vrshrn_n_s32(vld1q_s32(vcol + x), 2), vrshrn_n_s32(vld1q_s32(vcol + x + 4), 2));
        if (vneg) v = vnegq_s16(v);
        const int16x8_t col = vcombine_s16(vqrshrn_n_s32(vmlal_s16(vmull_s16(vget_low_s16(u), vget_low_s16(nu)), vget_low_s16(v), vget_low_s16(nv)), 9),
                                           vqrshrn_n_s32(vmlal_high_s16(vmull_high_s16(u, nu), v, nv), 9));
        const int16x8_t k = vld1q_s16(ccol + x), y = vld1q_s16(ycol + x);
        const int32x4_t dl = vrshrq_n_s32(vmulq_s32(vsubl_s16(vget_low_s16(k), vget_low_s16(col)), vmovl_s16(vget_low_s16(vk))), 8);
        const int32x4_t dh = vrshrq_n_s32(vmulq_s32(vsubl_high_s16(k, col), vmovl_high_s16(vk)), 8);
        vst1q_s16(ycol + x, vcombine_s16(vqmovn_s32(vaddw_s16(dl, vget_low_s16(y))), vqmovn_s32(vaddw_high_s16(dh, y))));
    }
#endif
    for (; x < CVBS_OUT_W; x++) {
        const int16_t cx = x < lim ? cc[x] : short_c;
        const int16_t sx = x < lim ? cs[x] : short_s;
        const int16_t nu = (int16_t)((cx * bn + sx * sn + 8192) >> 14);
        const int16_t nv = (int16_t)((cx * sn - sx * bn + 8192) >> 14);
        const int16_t u = (int16_t)((ucol[x] + 2) >> 2), v = (int16_t)(vs * (int16_t)((vcol[x] + 2) >> 2));
        int32_t col = (u * nu + v * nv + 256) >> 9;
        col = col > 32767 ? 32767 : col < -32768 ? -32768 : col;
        const int32_t y = ycol[x] + (((ccol[x] - col) * keep + 128) >> 8);
        ycol[x] = (int16_t)(y > 32767 ? 32767 : y < -32768 ? -32768 : y);
    }
}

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
    int16_t lbuf[RK_FX_WARM + 2048 + 2], xbuf[RK_FX_WARM + 2048 + 2];
    uint8_t bbuf[RK_FX_WARM + 2048];
} __attribute__((aligned(64)));

/* What the front leaves for the back (one per line of a worker's batch).
 * Compact ~5.1 KiB working set (down from ~10.3 KiB): cp/cq are int16_t (|p|,|q| < 2^15) and
 * short-line subcarrier clamping is represented by (short_x, short_c, short_s) instead of 2.5 KiB. */
struct rk_front {
    int16_t ya[CVBS_OUT_W], ccol[CVBS_OUT_W];       /* comb luma (blank not yet taken off), chroma */
    int16_t cp[CVBS_OUT_W], cq[CVBS_OUT_W];         /* chroma x cos / x sin, low-passed */
    uint16_t short_x;                               /* CVBS_OUT_W on nominal lines; clamp index if short */
    int16_t short_c, short_s;                       /* clamped subcarrier value for x >= short_x */
    float blank_f, inv;                             /* the line's own levels (C2) */
    float noise;                                    /* the sync tip's noise / span^2, or < 0 */
    unsigned clicks;
    int64_t sc, ss;                                 /* the burst sums */
    int cn;
    int level;                                      /* the picture level the line is decoded at */
    int chroma;                                     /* cp / cq hold the chroma */
} __attribute__((aligned(64)));

#define RK_DECODE_WORKERS_MAX 4
/* Latency (2026-12-13): a worker takes up to RK_DECODE_BATCH queued lines at once, runs their
 * fronts, waits for its turn once and runs their backs. ~5.1 KB a line: 8 lines x 2 workers ~81 KB. */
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

/* u, v from the low-passed int16_t p, q: the burst rotation (bc2, bs2: Q12 x the gain), within +-65535
 * (|p|, |q| < 2^15 and |bc2|, |bs2| < 2^14, so each sum stays in 32 bits); vneg: V negated */
static void rk_fx_rotate(const int16_t *cp, const int16_t *cq, int32_t bc2, int32_t bs2, int vneg,
                         int32_t *ucol, int32_t *vcol)
{
    int x = 0;
    const int32_t vs = vneg ? -1 : 1;
#if RK_NEON
    const int32x4_t hi = vdupq_n_s32(65535), lo = vdupq_n_s32(-65535);
    for (; x + 8 <= CVBS_OUT_W; x += 8) {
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
    for (; x < CVBS_OUT_W; x++) {
        int32_t u = ((int32_t)cp[x] * bc2 + (int32_t)cq[x] * bs2 + 2048) >> 12;
        int32_t v = vs * (((int32_t)cp[x] * bs2 - (int32_t)cq[x] * bc2 + 2048) >> 12);
        ucol[x] = u > 65535 ? 65535 : u < -65535 ? -65535 : u;
        vcol[x] = v > 65535 ? 65535 : v < -65535 ? -65535 : v;
    }
}

/* ycol = ya - blank, saturated (the comb's luma, as rk_fx_comb gave it before the split) */
static void rk_fx_unblank(const int16_t *ya, int32_t blank, int16_t *ycol)
{
    int x = 0;
#if RK_NEON
    const int16x8_t vb = vdupq_n_s16((int16_t)blank);
    for (; x + 8 <= CVBS_OUT_W; x += 8) vst1q_s16(ycol + x, vqsubq_s16(vld1q_s16(ya + x), vb));
#endif
    for (; x < CVBS_OUT_W; x++) {
        int32_t yv = ya[x] - blank;
        ycol[x] = (int16_t)(yv > 32767 ? 32767 : yv < -32768 ? -32768 : yv);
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
    f->cn = 0;
    f->noise = -1.0f;
    f->clicks = 0;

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
    {
        const uint8_t *src = rk_feed_bytes(a0, cnt, bbuf);
        int16_t *dst = xs - head;
        int j = 0;
#if RK_NEON
        for (; j + 8 <= cnt; j += 8)
            vst1q_s16(dst + j, rk_decode_q12x8(vld1_s8((const int8_t *)src + j), (int16_t)sgn));
#endif
        for (; j < cnt; j++) dst[j] = rk_decode_q12(src[j], sgn);
        if (declick && TX.first_click <= 255 && pq_on) {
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
         * Q15 L1 norm 45964, first-difference norm 47210 including ends.
         * With |xs| <= 12970 output and NEON lerp deltas fit int16. */
        static const int32_t detail[RK_FX_TAPS] = {
            19386, 16136, 2021, -1945, -2396, -1991, -266, 1823
        };
        int j = 0;
        while (j < hi - lo) {
            /* 128 + lo = sample 140, between porch end and first Y tap. */
            int active = r->sample_rate_hz == 15360000u && j >= 128;
            int stop = !active && r->sample_rate_hz == 15360000u && hi-lo > 128 ? 128 : hi-lo;
            const int32_t *h = active ? detail : TX.taps;
#if RK_NEON
            for (; j + 8 <= stop; j += 8) {
                int32x4_t al = vdupq_n_s32(0), ah = al;
                for (int t = 0; t < RK_FX_TAPS; t++) {
                    int16x8_t v = vld1q_s16(xs + j - t);
                    al = vmlal_n_s16(al, vget_low_s16(v), (int16_t)h[t]);
                    ah = vmlal_high_n_s16(ah, v, (int16_t)h[t]);
                }
                vst1q_s16(lb + lo + j, vcombine_s16(vrshrn_n_s32(al, 15), vrshrn_n_s32(ah, 15)));
            }
#endif
            for (; j < stop; j++) {
                int32_t acc = 16384;
                for (int t = 0; t < RK_FX_TAPS; t++) acc += h[t] * xs[j - t];
                lb[lo + j] = (int16_t)(acc >> 15);
            }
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
     * instead of recomputing 640 trig pairs on every short line. */
    const int16_t *i0 = TX.i0, *ip = TX.ip, *in = TX.in, *f0 = TX.f0, *fp = TX.fp, *fn = TX.fn;
    const int16_t *cc = TX.c, *cs = TX.s;
    int16_t tail[8] = {0}; /* the one clamped position shared by the entire short suffix */
    const int sc_margin = (int)sc_half_f + 2;
    f->short_x = CVBS_OUT_W;
    f->short_c = 0;
    f->short_s = 0;
    if (TX.last > (float)(n - sc_margin - 2)) {
        const float w_sc = TWO_PI_F * fsc / fs;
        const float act_start = (is_pal ? 10.6f : 9.75f) * us_to_s;
        const float step = ((is_pal ? 52.0f : 52.4f) * us_to_s) / (float)CVBS_OUT_W;
        float fmax = (float)(n - sc_margin - 2);
        if (fmax < 0.0f) fmax = 0.0f;
        int x_clamp = 0;
        if (fmax >= (float)sc_margin) {
            if (fmax >= act_start) {
                x_clamp = (int)((fmax - act_start) / step);
                if (x_clamp > CVBS_OUT_W) x_clamp = CVBS_OUT_W;
                while (x_clamp < CVBS_OUT_W && act_start + (float)x_clamp * step <= fmax) x_clamp++;
                while (x_clamp > 0 && act_start + (float)(x_clamp - 1) * step > fmax) x_clamp--;
            }
        }
        if (x_clamp < CVBS_OUT_W) {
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
                      do_chroma ? f->cp : 0, do_chroma ? f->cq : 0);
    if (do_chroma) {
        int16_t *cp = f->cp, *cq = f->cq;
        if (pq_on) {
            rk_pq_chroma(cp, cq, level);
        } else {
            /* the float path's 1-pole chroma LPF (0.70 / 0.30) */
            int32_t pf = 0, qf = 0;
            for (int x = 0; x < CVBS_OUT_W; x++) {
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
    int16_t *const ycol = f->ya;   /* reuse f->ya in-place after rk_ntsc_setup() */
    static uint8_t y8[CVBS_OUT_W], cb8[CVBS_OUT_W], cr8[CVBS_OUT_W];
    static int32_t ucol[CVBS_OUT_W], vcol[CVBS_OUT_W];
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
    const int setup = g_acc_on && !is_pal && rk_ntsc_setup(f->ya, blank, r->v.row);
    if (setup) {
        /* NTSC setup: black is 7.5 % of the span above blanking (the burst read blanking itself) */
        int32_t b2 = blank + rk_fx_round(RK_ACC_SETUP / inv * 4096.0f);
        blank = b2 > 32767 ? 32767 : b2;
        inv *= 1.0f / (1.0f - RK_ACC_SETUP);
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
    int fused_rot = 0;
    int32_t bc2_saved = 0, bs2_saved = 0;
    if (use_chroma) {
        /* 2.45 x the burst reference in Q12 (x the ACC gain) */
        const float cg = 2.45f * (setup ? 1.0f - RK_ACC_SETUP : 1.0f);
        /* Match the burst axes to the active FIR. Its response relative
         * to TX.taps has phase -0.49826 (NTSC), -0.48802 (PAL) radians.
         * The burst projection uses the conjugate response. */
        if (r->sample_rate_hz == 15360000u) {
            float c = is_pal ? 0.88326f : 0.87842f;
            float s = is_pal ? 0.46888f : 0.47790f;
            float rotated = burst_cos * c - burst_sin * s;
            burst_sin = burst_sin * c + burst_cos * s;
            burst_cos = rotated;
        }
        const int32_t bc2 = rk_fx_round(cg * burst_cos * 4096.0f);
        const int32_t bs2 = rk_fx_round(cg * burst_sin * 4096.0f);
        if (nv12 && !pq_on) {
            /* No stateful chroma PQ filter: fuse rotation directly into NV12 output (skips ucol/vcol). */
            bc2_saved = bc2;
            bs2_saved = bs2;
            fused_rot = 1;
        } else {
            /* PAL: V the right way up (the vertical filters mix rows) */
            rk_fx_rotate(f->cp, f->cq, bc2, bs2, pal_vneg, ucol, vcol);
            if (pq_on) {
                rk_pq_chroma_vertical(ucol, vcol, r, pq_level, inv);
                rk_pq_luma_detail(ycol, f->ccol, TX.c, TX.s, (int)f->short_x, f->short_c, f->short_s,
                                  (int16_t)bc2, (int16_t)bs2, ucol, vcol, pal_vneg, pq_level);
            }
        }
    }
    if (pq_level) rk_pq_luma(ycol, pq_level);
    if (nv12) {
        if (fused_rot) rk_fx_rot_yuv_nv12(ycol, f->cp, f->cq, bc2_saved, bs2_saved, pal_vneg, &m, &o);
        else rk_fx_yuv_nv12(ycol, use_chroma ? ucol : 0, use_chroma ? vcol : 0, &m, &o);
        if (pq_on && use_chroma && g_pq_core > 0 && pq_level > 0) {
            const int thr = (g_pq_core * pq_level + RK_PQ_ONE / 2) / RK_PQ_ONE;
            if (thr > 0) {
                for (int x = 0; x + 1 < CVBS_OUT_W; x += 2) {
                    int b = (int)o.uv[x] - 128, c = (int)o.uv[x + 1] - 128;
                    int ab = b < 0 ? -b : b, ac = c < 0 ? -c : c;
                    ab = ab > thr ? ab - thr : 0;
                    ac = ac > thr ? ac - thr : 0;
                    o.uv[x] = (uint8_t)(128 + (b < 0 ? -ab : ab));
                    o.uv[x + 1] = (uint8_t)(128 + (c < 0 ? -ac : ac));
                }
            }
        }
        rk_pq_vertical_y(o.y, r, pq_level);
    } else {
        rk_fx_yuv(ycol, use_chroma ? ucol : 0, use_chroma ? vcol : 0, &m, y8, cb8, cr8);
        if (pq_on && use_chroma && g_pq_core > 0 && pq_level > 0) {
            const int thr = (g_pq_core * pq_level + RK_PQ_ONE / 2) / RK_PQ_ONE;
            if (thr > 0) {
                for (int x = 0; x < CVBS_OUT_W; x++) {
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

static struct rk_line_rec *rk_lq_try_slot(void)
{
    if (!g_lq.mode) return &g_line_now;
    rk_lq_cancel_retire();
    uint32_t r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
    if (g_lq.w - r < RK_LQ_N) return &g_lq.rec[g_lq.w % RK_LQ_N];
    if (!g_lq.nonblocking || g_lq.mode != 2) return rk_lq_slot();
    rk_cvbs_decode_cancel();
    r = __atomic_load_n(&g_lq.r, __ATOMIC_SEQ_CST);
    if (g_lq.w - r < RK_LQ_N) return &g_lq.rec[g_lq.w % RK_LQ_N];
    return 0;
}

/* A field just completed (frames_completed and last_rendered are set): with async field ends,
 * queue its field-end record behind its last line (see rk_cvbs_set_field_end). */
static int g_no_mark;   /* a flush (stop) ends no field the old way either */
static void rk_field_mark(fm_cvbs_demod_t *d)
{
    if (g_no_mark || !rk_cvbs_field_async()) return;
    struct rk_line_rec *r = rk_lq_try_slot();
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
static void rk_field_parity(const fm_cvbs_demod_t *d, int y)
{
    const int fresh = d->frames_completed == g_st.par_field + 1u;
    g_st.par_field = d->frames_completed;
    const float line = d->nom_line_samples;
    int phi = -1;
    if (g_st.line_start > g_st.vp_series && line > 1.0f) {
        const float f = (float)(g_st.line_start - g_st.vp_series) / line;
        if (f < 80.0f) phi = (int)((f - (float)y) * 256.0f + 4096.5f);   /* + 16 lines: >= 0 */
    }
    int shift = 0;
    if (phi >= 0 && fresh && g_st.par_prev >= 0) {
        int q = phi - g_st.par_prev;                      /* 1/256 line */
        q = (q >= 0 ? q + 64 : q - 64) / 128;             /* quarter lines, half the difference */
        if (q >= -3 && q <= 3) shift = q;
    }
    g_st.par_prev = phi;
    g_st.vshift = shift;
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
    struct rk_line_rec *r = rk_lq_try_slot();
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
    r->start = g_st.line_start;
    r->valid = g_st.hist_valid;
    if (!g_lq.mode) {
        uint64_t t = rk_tick();
        rk_pq_field(r->v.frames_completed);
        rk_line_front(r, &g_front[0][0], &g_scratch[0], rk_pq_level_for(r->v.frames_completed));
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

/* ---- Phase C2: the sync stage at 3.84 MS/s ----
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
#define RK_FS_DELAY 3.15f            /* full-rate samples: the float path's edge (calibrated) */
static struct {
    int32_t sl, prev_sl;             /* sync low-pass, Q12 */
    int32_t slev, wlev;              /* sync tip and white, Q20 */
    int32_t init;                    /* level warm-up groups */
    int32_t a4;                      /* the 450 kHz pole at the group rate, Q15 */
    int32_t run;                     /* the pulse integrator, full-rate samples */
    uint64_t edge;                   /* stream index of the current run's threshold crossing,
                                      * rounded: integer, as a float loses whole samples past
                                      * 2^24 (~1.1 s) and its round-up could pass `now` */
    int16_t tail[3];                 /* samples of a group a job boundary cut */
    unsigned ntail;
    int32_t last;                    /* declick: the last good Q12 value */
    int16_t ring[RK_FS_RING];        /* group means: group k covers base + 4k .. base + 4k + 3 */
    uint64_t base;                   /* stream index of group 0 (the stream start or a gap's end) */
    uint32_t groups;                 /* groups since base */
    int rebase;                      /* a gap: base moves to the next group */
    float thr_f;                     /* d->sync_thr_locked the Q12 copy was made from */
    int32_t thr_q;
    /* per standard (rk_fs_consts): the float path's limits, in samples */
    float k_nom, k_fly, k_ph_lock, k_ph_free, k_lock_win, k_vp_lo, k_vp_hi;
    int32_t k_min_hsync, k_broad, k_rearm, k_train;
    uint32_t k_fs;
} g_fs = { .a4 = 0, .rebase = 1 };
#define RK_FS_TILE_GROUPS 64u   /* 256 FM_S8 samples -> 64 group means (128 B on stack; no g_fs_q) */

/* Mean of the group means whose 4 samples lie in [from, to), in radians. */
static float rk_fs_mean(uint64_t from, uint64_t to, float fallback)
{
    if (g_fs.rebase || to <= from || to < g_fs.base + 4u) return fallback;
    uint64_t k0 = from > g_fs.base ? (from - g_fs.base + 3u) >> 2 : 0u;
    uint64_t k1 = (to - g_fs.base) >> 2;
    if (k1 > g_fs.groups) k1 = g_fs.groups;
    if (g_fs.groups > RK_FS_RING && k0 < g_fs.groups - RK_FS_RING) k0 = g_fs.groups - RK_FS_RING;
    if (k0 >= k1) return fallback;
    int32_t sum = 0;
    for (uint64_t k = k0; k < k1; k++) sum += g_fs.ring[k & (RK_FS_RING - 1u)];
    return (float)sum / (4096.0f * (float)(k1 - k0));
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
    const uint8x16_t thr = vdupq_n_u8((uint8_t)(check_clk ? TX.first_click : 255));
    for (; g + 4u <= ng; g += 4u, src += 16) {
        int8x16_t b = vld1q_s8((const int8_t *)src);
        if (check_clk && vmaxvq_u8(vcgeq_u8(vreinterpretq_u8_s8(vabsq_s8(b)), thr)) != 0) {
            for (uint32_t k = 0; k < 4u; k++) {
                const uint8_t *s = src + k * 4u;
                int32_t q0 = rk_fx_q12_one(s[0], sgn, 1, &last);
                int32_t q1 = rk_fx_q12_one(s[1], sgn, 1, &last);
                int32_t q2 = rk_fx_q12_one(s[2], sgn, 1, &last);
                int32_t q3 = rk_fx_q12_one(s[3], sgn, 1, &last);
                means[g + k] = (int16_t)((q0 + q1 + q2 + q3 + 2) >> 2);
            }
            continue;
        }
        int16x8_t q0 = rk_decode_q12x8(vget_low_s8(b), (int16_t)sgn);
        int16x8_t q1 = rk_decode_q12x8(vget_high_s8(b), (int16_t)sgn);
        int32x4_t p0 = vpaddlq_s16(q0);
        int32x4_t p1 = vpaddlq_s16(q1);
        vst1_s16(means + g, vrshrn_n_s32(vpaddq_s32(p0, p1), 2));
        last = vgetq_lane_s16(q1, 7);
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

/* The float path's limits for this rate and line length (they change with the standard). */
static void rk_fs_consts(const fm_cvbs_demod_t *d)
{
    if (g_fs.k_nom == d->nom_line_samples && g_fs.k_fs == d->sample_rate_hz) return;
    const float fs = (float)d->sample_rate_hz, nom = d->nom_line_samples;
    g_fs.k_nom = nom;
    g_fs.k_fs = d->sample_rate_hz;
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
    const int32_t vs = g_fs.sl;

    if (vs < thr) {
        if (g_fs.run == 0) {
            /* the run starts: where the filtered groups crossed the threshold */
            float t = 1.0f;
            if (g_fs.prev_sl > thr && g_fs.prev_sl != vs)
                t = (float)(g_fs.prev_sl - thr) / (float)(g_fs.prev_sl - vs);
            /* the crossing relative to now - 4, rounded to the nearest sample (floor of +0.5) */
            const float rel = 4.0f * t - 2.5f - RK_FS_DELAY + 0.5f;
            int32_t k = (int32_t)rel;
            if ((float)k > rel) k--;
            const uint64_t back = (uint64_t)(4 - k);   /* rel in -5.15..-1.15: back 6..10 */
            g_fs.edge = now >= back ? now - back : 0u;
        }
        g_fs.run += 4;
        d->sync_run = g_fs.run;
        if (!d->in_sync && g_fs.run >= g_fs.k_min_hsync) {
            d->in_sync = 1;
            int min_phase_ok = d->line_pos > (d->hsync_locked ? g_fs.k_ph_lock : g_fs.k_ph_free);
            uint64_t edge = g_fs.edge;
            if (edge < g_st.line_start) edge = g_st.line_start;
            if (edge > now) edge = now;
            if (d->hsync_locked && min_phase_ok && d->hsync_count >= 8u && d->vsync_count >= 2u &&
                d->missed_hsync == 0) {
                float pred_pos = d->line_pos + 4.0f - (float)(now - edge);
                float err = pred_pos - g_fs.k_nom;
                if (err < -g_fs.k_lock_win || err > g_fs.k_lock_win)
                    min_phase_ok = 0;
            }
            if (min_phase_ok) {
                g_st.last_edge_samp = edge;
                g_st.last_edge_valid = 1;
                d->sync_level = (float)g_fs.slev * (1.0f / 1048576.0f);
                d->white_level = (float)g_fs.wlev * (1.0f / 1048576.0f);
                if (d->hsync_locked && g_st.render) rk_fs_line(d, edge);
                g_st.line_start = edge;
                d->line_pos = (float)(now - edge) - 4.0f;     /* +4 below */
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
                d->line_pos = (float)(now - edge) - 4.0f;     /* re-phase the flywheel (RAVEN FIX) */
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
            if (d->force_std == CVBS_STD_AUTO && d->cur_line > 200 && d->cur_line < 350) {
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
        g_fs.run -= 8;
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
    d->line_pos += 4.0f;
    if (d->line_pos >= g_fs.k_fly) {
        g_st.last_edge_valid = 0;
        d->sync_level = (float)g_fs.slev * (1.0f / 1048576.0f);
        d->white_level = (float)g_fs.wlev * (1.0f / 1048576.0f);
        d->line_pos -= d->nom_line_samples;
        /* Place the synthetic boundary at the nominal 1.0H point (now - line_pos),
         * not at 1.06H, so the following line's sync/porch/burst windows stay aligned. */
        uint64_t back = d->line_pos > 0.0f ? (uint64_t)(d->line_pos + 0.5f) : 0u;
        uint64_t fly_end = (now > back && now - back > g_st.line_start) ? (now - back) : now;
        if (g_st.render) rk_fs_line(d, fly_end);
        g_st.line_start = fly_end;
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

/* ng precomputed 4-sample Q12 group means. The common group (no pulse running, above the
 * threshold, the flywheel not due) only filters and counts; anything else goes through rk_fs_event. */
static void rk_fs_groups(fm_cvbs_demod_t *d, const int16_t *means, uint32_t ng)
{
    int32_t sl = g_fs.sl, slev = g_fs.slev, wlev = g_fs.wlev;
    const int32_t a4 = g_fs.a4;
    int32_t thr_lock = rk_fs_thr_lock(d);
    float line_pos = d->line_pos;
    float fly = g_fs.k_fly - 4.0f;
    uint32_t gi = g_fs.groups;
    uint64_t vp = g_st.vp_samp;
    int quiet = g_fs.run == 0;
    for (uint32_t i = 0; i < ng; i++) {
        const int32_t x = means[i];
        g_fs.ring[gi++ & (RK_FS_RING - 1u)] = (int16_t)x;
        vp += 4u;
        const int32_t prev = sl;
        const int32_t thr = rk_fs_filter(x, &sl, &slev, &wlev, a4, thr_lock);
        if (quiet && sl >= thr && line_pos < fly) {
            line_pos += 4.0f;
            continue;
        }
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
        fly = g_fs.k_fly - 4.0f;   /* the standard can change */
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
    if (!g_fs.a4) {
        const float pole = 1.0f - d->sync_lpf_alpha;
        g_fs.a4 = rk_fx_round((1.0f - pole * pole * pole * pole) * 32768.0f);
    }
    uint64_t td = rk_tick();
    uint64_t decode_before = g_decode_ticks, scale_before = g_scale_ticks, wait_before = g_wait_ticks;
    if (g_fs.rebase) {   /* the stream start or a gap: the ring starts again here */
        g_fs.rebase = 0;
        g_fs.base = g_st.vp_samp;
        g_fs.groups = 0;
    }
    rk_fs_consts(d);
    const int32_t sgn = d->invert_fm ? -25939 : 25939;
    const int declick = g_st.declick;
    uint32_t k = 0;
    if (g_fs.ntail) {
        int16_t grp[4];
        unsigned t = g_fs.ntail;
        for (unsigned i = 0; i < t; i++) grp[i] = g_fs.tail[i];
        while (t < 4u && k < n) grp[t++] = rk_fx_q12_one(p[k++], sgn, declick, &g_fs.last);
        if (t < 4u) {
            for (unsigned i = g_fs.ntail; i < t; i++) g_fs.tail[i] = grp[i];
            g_fs.ntail = t;
            uint64_t total = rk_tick() - td;
            rk_prof_add(RK_CVBS_PROF_SYNC, total - (g_decode_ticks - decode_before) -
                                               (g_scale_ticks - scale_before) - (g_wait_ticks - wait_before));
            return;
        }
        g_fs.ntail = 0;
        int16_t m0 = (int16_t)((grp[0] + grp[1] + grp[2] + grp[3] + 2) >> 2);
        rk_fs_groups(d, &m0, 1);
    }
    int16_t means[RK_FS_TILE_GROUPS];
    uint32_t ng = (n - k) / 4u;
    while (ng) {
        uint32_t cg = ng < RK_FS_TILE_GROUPS ? ng : RK_FS_TILE_GROUPS;
        rk_fs_group_means(p + k, means, cg, sgn, declick, &g_fs.last);
        rk_fs_groups(d, means, cg);
        k += cg * 4u;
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
#define RK_FEED_MAP 64u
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
    g_st.behind = behind ? 1 : 0;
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
