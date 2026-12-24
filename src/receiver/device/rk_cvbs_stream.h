/* Raven: continuous-stream interface of the FM-CVBS demodulator (rk_cvbs_demod.c).
 *
 * The hook sends the stream as 32 KB blocks with headers; the daemon feeds each block's FM_S8
 * samples to the demodulator where they lie (rk_cvbs_feed), which finds sync, places rows and
 * decodes the picture in fixed point. A gap of known length keeps the line count running on the
 * flywheel; a gap of unknown length restarts it.
 * One demodulator per process uses stream mode (the anchor state is file-static).
 *
 * Copyright (C) 2026 the Raven authors. AGPL-3.0-or-later (see ../NOTICE).
 */
#ifndef RK_CVBS_STREAM_H
#define RK_CVBS_STREAM_H

#include "fm_cvbs_demod.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Set once after installing the NV12 target, before starting the workers.
 * Returns the active stride in bytes (one luma byte per pixel). */
unsigned rk_cvbs_set_width(unsigned width);
/* After width and colour selection, before workers. Returns actual chroma columns. */
unsigned rk_cvbs_set_detail960(int on);
/* From 1280 pixels: filter the colour once per four pixels instead of two. Before the first feed. */
void rk_cvbs_set_chroma_quarter(int on);

/* ---- The hook's CMD_IQ_STREAM_BLK stream ----
 * fmt 5 (FM_S8): one byte per sample, the signed FM discriminator output of the M7, 127 codes per
 * pi radians. It is the only stream format the decoder takes. */
#define RK_FMT_FM_S8 5u

/* Start (or restart after a gap of unknown length). rk_cvbs_feed calls it for begin. */
void rk_cvbs_stream_begin(fm_cvbs_demod_t *d);
/* Declick threshold: a phase step beyond click_rad is an FM click (default 2.4 rad). */
void rk_cvbs_stream_tune(float click_rad);
/* 1 once a V-sync was accepted since the last stream_begin. */
int rk_cvbs_stream_synced(void);
/* Current receiver lock, allowing two missing field boundaries for recovery. */
int rk_cvbs_sync_current(void);
/* Field-granular load shed (behind: rk_cvbs_behind; 2 skips without a floor): behind=1 makes the demod skip whole fields' decode (sync keeps
 * running) so the picture drops to a lower rate instead of tearing when the decode saturates. */
void rk_cvbs_set_load(int behind);
/* How much longer (us) to wait before a field is shed or samples are skipped. After a USB hiccup
 * the input comes in at once, and workers that need well under a line's time for a line clear it
 * by themselves. Shedding then costs a field and gains nothing (host, 31 us a line, a 20 ms hiccup
 * every 100 ms: 1..5 fields of 120 shed, now 0, p99 delay ~10.5 ms either way). A slow decoder, or
 * one whose rate is not known yet, gets nothing: there the delay would only grow. Nor does a block
 * ring too short to hold the input meanwhile. */
#define RK_CVBS_SPARE_LINE_NS 40000u
#define RK_CVBS_SPARE_RING_US 48000u
#define RK_CVBS_PATIENCE_US   8000u
/* Once a block. *mean_ns: the caller's, 0 at the start. The measured rate is that of ~16 lines and
 * swings most in the very burst this is about, so ~0.3 s of blocks decide. */
static inline unsigned rk_cvbs_patience_us(unsigned *mean_ns, unsigned line_ns, unsigned ring_us)
{
    if (!line_ns) return 0u;
    if (!*mean_ns) *mean_ns = line_ns;
    *mean_ns = (unsigned)((int)*mean_ns + ((int)line_ns - (int)*mean_ns) / 256);
    return *mean_ns <= RK_CVBS_SPARE_LINE_NS && ring_us >= RK_CVBS_SPARE_RING_US ? RK_CVBS_PATIENCE_US : 0u;
}
/* 1: too far behind, draw no picture of the next field. backlog_us: the queued lines
 * (rk_cvbs_decode_backlog_us); `waiting` blocks of block_lines lines each follow them. What counts
 * is the time they take to clear, not how long ago they came in: the burst after a hiccup is gone in
 * a few ms. Three quarters of the ring full is too far in any case.
 * 2: the queued lines alone take twice the limit. The sync does not wait for them, so drawing must
 * stop until they are gone: whole fields left out instead of a queue that fills up. */
static inline int rk_cvbs_behind(unsigned backlog_us, unsigned waiting, unsigned ring,
                                 unsigned block_lines, unsigned line_ns, unsigned limit_us)
{
    if (backlog_us > 2u * limit_us) return 2;
    return waiting > ring * 3u / 4u ||
           backlog_us + (uint64_t)waiting * block_lines * (line_ns ? line_ns : 63600u) / 1000u > limit_us;
}
/* Colour: ACC, phase colour killer, NTSC setup (1, default) or the old colour path (0). */
void rk_cvbs_set_acc(int on);
int rk_cvbs_acc(void);
void rk_cvbs_set_chroma_pct(unsigned pct);
void rk_cvbs_set_narrow(int narrow);   /* 1: 10 MHz RF, limit the ACC boost (default 0) */
void rk_cvbs_set_acc_hold(int v);
void rk_cvbs_set_pq_col_lo(float v);
void rk_cvbs_set_pq_col_hi(float v);
void rk_cvbs_set_pq_click_w(unsigned permille);
void rk_cvbs_set_black_lift(unsigned permille);
void rk_cvbs_set_pq_core(unsigned codes);
void rk_cvbs_set_dark_colour(int on);  /* Picture Auto: less colour grain in the dark (default 1) */
unsigned rk_cvbs_dark_noise(void);     /* the colour noise measured there, hundredths of a code */
void rk_cvbs_set_setup_mode(int mode);
unsigned rk_cvbs_chroma_pct(void);
/* Picture: noise-adaptive filtering (docs/PICTURE-PLAN.md). Mode 0 sharp (the old pixels, bit for
 * bit), 1 auto (the level follows the measured noise), 2 rescue (the strongest level, no colour).
 * The level runs 0 (clean: nothing extra is computed) to RK_PQ_ONE (rescue). force >= 0 pins the
 * level in auto (tests and calibration); -1 lets the meter drive it. */
#define RK_PQ_ONE 256
void rk_cvbs_set_picture(int mode);
int rk_cvbs_picture(void);
void rk_cvbs_force_level(int level);
int rk_cvbs_pq_level(void);          /* the level the current field is decoded with */
int rk_cvbs_pq_snr_cdb(void);        /* the last field's measured picture SNR, centi-dB */
unsigned rk_cvbs_pq_clicks(void);    /* FM clicks repaired in the last field */
/* 1 if the field that just completed was decoded (the caller should commit it to the display). */
int rk_cvbs_last_rendered(void);
/* Total fields skipped by the load shed. */
unsigned rk_cvbs_fields_skipped(void);
/* Optional sink called after an active line has finished decoding. Without an NV12 target, fb
 * holds packed limited-range Y, U and V byte samples (Y | U << 8 | V << 16). The sink gets the demod
 * state as it was when the line ended (with queued decoding the demod has moved on since). */
struct rk_cvbs_line {
    const uint32_t *fb;             /* the demod's framebuffer; the row is fb + row * CVBS_OUT_W
                                     * (not written in NV12 target mode) */
    unsigned row, out_h;
    uint32_t frames_completed;
    int hsync_locked, missed_hsync, cur_line;
    uint32_t sample_rate_hz;
    int edge_valid;                 /* edge_samp: H-sync edge that ended the line (else flywheel) */
    uint64_t edge_samp;
    int color_locked;               /* after this line's burst */
    int vshift;                     /* field parity: this field's vertical offset in quarter
                                     * field lines, +1 lower / -1 higher, 0 progressive or unsure */
};
void rk_cvbs_set_line_sink(void (*sink)(const struct rk_cvbs_line *l));
/* Phase B: native NV12 output. With a target set, the decoder asks target(l, &y, &uv) for each
 * line's destination on the thread that decodes it (before the sink): y is the active-width luma row,
 * uv the equally wide interleaved Cb/Cr row (row / 2) of the same NV12 field. It writes them directly
 * (BT.709 limited range, chroma = rounded mean of the pixel pair and of the field's even/odd row
 * pair; a row whose partner is missing writes its own chroma alone) and never writes fb. Return
 * 0 for no destination: the line's burst is still measured, its pixels are skipped. 0 = off
 * (the packed YUV fb path, kept for the tests). */
void rk_cvbs_set_nv12_target(int (*target)(const struct rk_cvbs_line *l, uint8_t **y, uint8_t **uv));

/* #6/#11 decode thread. mode 0 (default): each line is decoded where it ends, in the sync loop.
 * mode 1: lines are queued and decoded by rk_cvbs_decode_drain on the caller's thread (tests).
 * mode 2: a worker thread runs rk_cvbs_decode_worker; wait(word, seen) sleeps while *word ==
 * seen (a futex), wake(word) wakes it. Rows are bit-identical in all modes. A feed that completes
 * a field (rk_cvbs_feed returns > 0) drains first, so fb and the sink are complete for it;
 * otherwise call rk_cvbs_decode_drain before touching what the sink writes. */
int rk_cvbs_decode_async(int mode, void (*wait)(uint32_t *word, uint32_t seen), void (*wake)(uint32_t *word));
/* Latency (2026-12-13): with mode 2 and a field-end callback set, a completed field no longer
 * drains the decode thread (the sync thread stalled up to a field there, and the blocks it did
 * not take meanwhile were skipped). The sync stage queues a field-end record right where the
 * field ends instead; the decode thread calls field_end(f) when it gets there, after the field's
 * last line, on its own thread. tag is the value rk_cvbs_set_field_tag gave before the feed
 * that ended the field. rendered = 0: the field was shed. Other modes: the drain, as before. */
struct rk_cvbs_field_end {
    uint32_t frames_completed;
    unsigned out_h;
    int rendered;
    uint64_t tag;
};
void rk_cvbs_set_field_end(void (*field_end)(const struct rk_cvbs_field_end *f));
void rk_cvbs_set_field_tag(uint64_t tag);
int rk_cvbs_field_async(void);   /* 1 when field ends go to the callback (no drain) */
void rk_cvbs_set_release_wake(void (*wake)(void));
void rk_cvbs_decode_drain(void);
/* Bounded overload recovery: cancel queued obsolete pixel work while letting any
 * in-flight worker batch finish safely so sample/buffer ownership stays exact. */
void rk_cvbs_decode_cancel(void);
uint32_t rk_cvbs_decode_cancelled(void);
void rk_cvbs_set_nonblocking(int on);
uint32_t rk_cvbs_decode_omitted(void);
unsigned rk_cvbs_decode_pending(void);
/* The queued lines as time on the screen: pending lines x the workers' measured time per line
 * (rk_cvbs_set_clock gives the clock; without one, or before a measurement, a line period).
 * A burst of blocks after a USB hiccup queues many lines that the workers clear in a few ms;
 * shedding on this instead of the line count drops a field only when the backlog is real. */
void rk_cvbs_set_clock(uint64_t (*now_us)(void));
unsigned rk_cvbs_decode_backlog_us(void);
unsigned rk_cvbs_decode_line_ns(void);   /* the measured time per line (0: not yet) */
void rk_cvbs_decode_worker(volatile int *quit);
/* Monotonic stream sample index of the H-sync falling edge that terminated the most recently
 * decoded scanline (returns 1 when driven by a real H-sync pulse, 0 on flywheel free-run). */
int rk_cvbs_last_line_edge(uint64_t *out_sample);
/* Declick (default on): a click (phase step beyond click_rad) holds the previous discriminator
 * value instead of a full-height spike in the video. */
void rk_cvbs_stream_declick(int on);

/* The stream API (Phase C3): the caller's receive blocks are the decoder's history. rk_cvbs_feed runs the sync stage on one block of n FM_S8 samples where
 * it lies, after a restart (begin) or a known gap of gap samples, and returns fields completed.
 * The decoder keeps a pointer to the block: its bytes must stay unchanged until it is released.
 * Blocks are released in feed order; rk_cvbs_feed_released returns how many of the blocks fed so
 * far (rk_cvbs_feed_count, free-running) are released. Call it from the feeding thread; feed
 * updates it too. rk_cvbs_feed_flush ends the line in progress (as at a gap), decodes every
 * queued line and releases every block. */
int rk_cvbs_feed(fm_cvbs_demod_t *d, const uint8_t *p, uint32_t n, int begin, uint32_t gap);
uint32_t rk_cvbs_feed_released(void);
uint32_t rk_cvbs_feed_count(void);
void rk_cvbs_feed_flush(fm_cvbs_demod_t *d);

enum rk_cvbs_prof_stage {
    RK_CVBS_PROF_FM,
    RK_CVBS_PROF_GATE,
    RK_CVBS_PROF_SYNC,
    RK_CVBS_PROF_DECODE,
    RK_CVBS_PROF_SCALE,
    RK_CVBS_PROF_WAIT,              /* sync thread waiting for the decode thread */
    RK_CVBS_PROF_COUNT
};

/* One status reader samples work completed since its last call. Tick rate is 0 when unknown. */
void rk_cvbs_prof_take(uint64_t out[RK_CVBS_PROF_COUNT], uint64_t *hz);

/* Work per decode worker since the last call (fronts, backs, sink, field ends; not the waits for
 * a turn or for lines), in the same ticks. Returns the number of workers (0: the lines are decoded on
 * the sync thread). One status reader. */
#define RK_CVBS_WORKERS_MAX 4
int rk_cvbs_worker_take(uint64_t out[RK_CVBS_WORKERS_MAX]);

#ifdef __cplusplus
}
#endif

#endif /* RK_CVBS_STREAM_H */
