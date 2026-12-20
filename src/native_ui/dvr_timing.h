/*
 * dvr_timing.h — rational DVR cadence selection, lifecycle timing state helpers,
 * and read-only capture/container duration auditing (no service patching or frame stretching).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_DVR_TIMING_H
#define RK_DVR_TIMING_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

enum {
    DVR_STD_NONE = 0,
    DVR_STD_NTSC = 1,
    DVR_STD_PAL  = 2,
};

#define DVR_NTSC_FPS_NUM    60000u
#define DVR_NTSC_FPS_DEN    1001u
#define DVR_PAL_FPS_NUM     50u
#define DVR_PAL_FPS_DEN     1u
#define DVR_DJI_DEFAULT_NUM 60u
#define DVR_DJI_DEFAULT_DEN 1u

enum {
    DVR_CADENCE_SHORT     = 0,
    DVR_CADENCE_FULL      = 1,
    DVR_CADENCE_HALF      = 2,
    DVR_CADENCE_IRREGULAR = 3,
};

struct dvr_audit_result {
    int cadence;                /* DVR_CADENCE_* (based on unique_fps if known, else encoded sample rate) */
    int monotonic_ok;           /* 1 if all timestamps/deltas are strictly positive */
    int duration_ok;            /* 1 if container/captured duration matches elapsed wall time */
    int unique_content_known;   /* 1 only if unique_frames was independently measured from pixels/hashes */
    int timing_is_dts;          /* 1 when derived from MOV stts decode-sample durations rather than PTS */
    uint32_t frames;            /* total encoded samples */
    uint32_t unique_frames;     /* distinct frame contents observed (0 when !unique_content_known) */
    uint32_t dropped_intervals; /* intervals exceeding 1.5x expected frame period */
    uint32_t repeated_frames;   /* frames - unique_frames when unique_content_known && unique <= frames */
    uint32_t non_monotonic;     /* count of non-increasing timestamp steps */
    uint32_t timescale;         /* MOV mdhd timescale (0 if N/A) */
    double wall_s;              /* elapsed monotonic capture time (s) */
    double container_s;         /* duration declared by timestamps/container (s) */
    double measured_fps;        /* encoded sample rate: frames / wall_s */
    double unique_fps;          /* distinct content rate: unique_frames / wall_s (0.0 if unknown) */
    double nominal_fps;         /* expected camera cadence (50 or 59.94) */
    double duration_err_ms;     /* (container_s - wall_s) * 1000 */
};

static inline double dvr_nominal_fps(int standard)
{
    if (standard == DVR_STD_PAL) return (double)DVR_PAL_FPS_NUM / (double)DVR_PAL_FPS_DEN;
    if (standard == DVR_STD_NTSC) return (double)DVR_NTSC_FPS_NUM / (double)DVR_NTSC_FPS_DEN;
    return 0.0;
}

/* Parse rk_analogd (`standard=0/1/2`) or text (`standard=NTSC/PAL`) status safely. */
static inline int dvr_parse_standard(const char *status)
{
    if (!status) return DVR_STD_NONE;
    const char *p = NULL;
    if (!strncmp(status, "standard=", 9)) p = status + 9;
    else {
        p = strstr(status, "\nstandard=");
        if (p) p += 10;
    }
    if (!p) return DVR_STD_NONE;
    if (p[0] == '1' && (p[1] == '\n' || p[1] == '\r' || p[1] == '\0')) return DVR_STD_NTSC;
    if (p[0] == '2' && (p[1] == '\n' || p[1] == '\r' || p[1] == '\0')) return DVR_STD_PAL;
    if (!strncmp(p, "NTSC", 4) && (p[4] == '\n' || p[4] == '\r' || p[4] == '\0')) return DVR_STD_NTSC;
    if (!strncmp(p, "PAL", 3) && (p[3] == '\n' || p[3] == '\r' || p[3] == '\0')) return DVR_STD_PAL;
    return DVR_STD_NONE;
}

static inline int dvr_same_fps(uint32_t a_num, uint32_t a_den, uint32_t b_num, uint32_t b_den)
{
    return a_den && b_den && (uint64_t)a_num * b_den == (uint64_t)b_num * a_den;
}

/* Exact rational rates requested by Raven (distinct from DJI's fixed-point 65536 denominator). */
static inline int dvr_is_ours_rate(uint32_t num, uint32_t den)
{
    return (num == DVR_NTSC_FPS_NUM && den == DVR_NTSC_FPS_DEN) ||
           (num == DVR_PAL_FPS_NUM && den == DVR_PAL_FPS_DEN);
}

/* Compute next recorder frame-rate adjustment (1 = set to *to_num / *to_den, 0 = leave untouched).
 * Distinguishes start requests (requiring known camera standard) from idle restoration of
 * DJI's previously saved rate (or 60/1 default if unread). */
static inline int dvr_select_rate(int start, int standard, int idle, int pending,
                                  uint32_t dji_num, uint32_t dji_den,
                                  uint32_t cur_num, uint32_t cur_den,
                                  uint32_t *to_num, uint32_t *to_den)
{
    if (!cur_den) return 0;
    if (start) {
        if (!standard) return 0;
        *to_num = (standard == DVR_STD_NTSC) ? DVR_NTSC_FPS_NUM : DVR_PAL_FPS_NUM;
        *to_den = (standard == DVR_STD_NTSC) ? DVR_NTSC_FPS_DEN : DVR_PAL_FPS_DEN;
        return !dvr_same_fps(cur_num, cur_den, *to_num, *to_den);
    }
    if (!idle || pending || !dvr_is_ours_rate(cur_num, cur_den)) return 0;
    *to_num = dji_den ? dji_num : DVR_DJI_DEFAULT_NUM;
    *to_den = dji_den ? dji_den : DVR_DJI_DEFAULT_DEN;
    return !dvr_same_fps(cur_num, cur_den, *to_num, *to_den);
}

/* Offline/diagnostic capture cadence audit against wall-clock duration and camera standard.
 * Pass unique_frames == 0 when distinct image content was not independently measured; never
 * synthesizes unique content cadence from PTS sample counts alone. */
static inline void dvr_audit_capture(const uint64_t *pts_ns, uint32_t frames, uint32_t unique_frames,
                                     double wall_s, int standard, struct dvr_audit_result *out)
{
    memset(out, 0, sizeof *out);
    out->frames = frames;
    out->unique_content_known = (unique_frames > 0u) ? 1 : 0;
    out->unique_frames = unique_frames;
    out->timing_is_dts = 0;
    out->wall_s = wall_s;
    out->nominal_fps = dvr_nominal_fps(standard);
    out->repeated_frames = (out->unique_content_known && frames > unique_frames)
                         ? (frames - unique_frames) : 0u;
    out->monotonic_ok = 1;

    if (frames < 10u || wall_s < 0.25 || out->nominal_fps <= 0.0) {
        out->cadence = DVR_CADENCE_SHORT;
        return;
    }

    double nominal_dt_ns = 1.0e9 / out->nominal_fps;
    if (pts_ns && frames >= 2u) {
        uint64_t first = pts_ns[0], last = pts_ns[0];
        for (uint32_t i = 1u; i < frames; i++) {
            if (pts_ns[i] <= pts_ns[i - 1u]) {
                out->monotonic_ok = 0;
                out->non_monotonic++;
            } else {
                double dt = (double)(pts_ns[i] - pts_ns[i - 1u]);
                if (dt > 1.5 * nominal_dt_ns) out->dropped_intervals++;
            }
            if (pts_ns[i] > last) last = pts_ns[i];
        }
        /* Estimate span covering `frames` slots using nominal trailing frame duration. */
        out->container_s = (last >= first) ? ((double)(last - first) + nominal_dt_ns) * 1.0e-9 : 0.0;
    } else {
        out->container_s = (double)frames / out->nominal_fps;
    }

    out->measured_fps = (double)frames / wall_s;
    out->unique_fps = out->unique_content_known ? ((double)unique_frames / wall_s) : 0.0;
    out->duration_err_ms = (out->container_s - wall_s) * 1000.0;
    double rel_dur_err = fabs(out->container_s - wall_s) / wall_s;
    out->duration_ok = (out->monotonic_ok && (rel_dur_err <= 0.03 || fabs(out->duration_err_ms) <= 150.0));

    double cadence_fps = out->unique_content_known ? out->unique_fps : out->measured_fps;
    double ratio = cadence_fps / out->nominal_fps;
    if (!out->monotonic_ok) out->cadence = DVR_CADENCE_IRREGULAR;
    else if (ratio >= 0.94 && ratio <= 1.06 && out->dropped_intervals <= frames / 20u)
        out->cadence = DVR_CADENCE_FULL;
    else if (ratio >= 0.44 && ratio <= 0.56)
        out->cadence = DVR_CADENCE_HALF;
    else
        out->cadence = DVR_CADENCE_IRREGULAR;
}

static inline uint32_t dvr_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static inline uint64_t dvr_be64(const uint8_t *p)
{
    return ((uint64_t)dvr_be32(p) << 32) | dvr_be32(p + 4);
}

static inline int dvr_pread_exact(int fd, void *buf, size_t n, uint64_t off)
{
    uint8_t *p = (uint8_t *)buf;
    size_t got = 0u;
    while (got < n) {
        ssize_t r = pread(fd, p + got, n - got, (off_t)(off + got));
        if (r <= 0) return -1;
        got += (size_t)r;
    }
    return 0;
}

/* Parse MOV top-level -> moov -> trak -> mdia (mdhd timescale/duration, hdlr vide, stbl -> stts)
 * strictly read-only. Returns 0 on valid video track parsed, -1 otherwise. */
static inline int dvr_scan_boxes(int fd, uint64_t start, uint64_t end,
                                 uint32_t *out_timescale, uint64_t *out_dur,
                                 uint32_t *out_samples, uint64_t *out_stts_ticks,
                                 int *out_has_zero_dt, int *out_is_video)
{
    uint64_t pos = start;
    while (pos + 8u <= end) {
        uint8_t hdr[16];
        if (dvr_pread_exact(fd, hdr, 8u, pos) < 0) return -1;
        uint64_t sz = dvr_be32(hdr);
        uint64_t hlen = 8u;
        if (sz == 1u) {
            if (pos + 16u > end || dvr_pread_exact(fd, hdr + 8, 8u, pos + 8u) < 0) return -1;
            sz = dvr_be64(hdr + 8);
            hlen = 16u;
        } else if (sz == 0u) {
            sz = end - pos;
        }
        if (sz < hlen || pos + sz > end) return -1;
        const uint8_t *tag = hdr + 4;
        if (!memcmp(tag, "moov", 4) || !memcmp(tag, "mdia", 4) ||
            !memcmp(tag, "minf", 4) || !memcmp(tag, "stbl", 4)) {
            dvr_scan_boxes(fd, pos + hlen, pos + sz, out_timescale, out_dur,
                           out_samples, out_stts_ticks, out_has_zero_dt, out_is_video);
        } else if (!memcmp(tag, "trak", 4)) {
            uint32_t ts = 0, samp = 0;
            uint64_t dur = 0, ticks = 0;
            int zdt = 0, is_vid = 0;
            dvr_scan_boxes(fd, pos + hlen, pos + sz, &ts, &dur, &samp, &ticks, &zdt, &is_vid);
            if (is_vid && ts && samp) {
                *out_timescale = ts;
                *out_dur = dur;
                *out_samples = samp;
                *out_stts_ticks = ticks;
                *out_has_zero_dt = zdt;
                *out_is_video = 1;
                return 0;
            }
        } else if (!memcmp(tag, "hdlr", 4) && sz >= hlen + 12u) {
            uint8_t b[12];
            if (dvr_pread_exact(fd, b, sizeof b, pos + hlen) == 0 && !memcmp(b + 8, "vide", 4))
                *out_is_video = 1;
        } else if (!memcmp(tag, "mdhd", 4) && sz >= hlen + 24u) {
            uint8_t b[32];
            size_t want = sz - hlen >= 32u ? 32u : 24u;
            if (dvr_pread_exact(fd, b, want, pos + hlen) == 0) {
                if (b[0] == 0u) {
                    *out_timescale = dvr_be32(b + 12);
                    *out_dur = dvr_be32(b + 16);
                } else if (b[0] == 1u && want >= 32u) {
                    *out_timescale = dvr_be32(b + 20);
                    *out_dur = dvr_be64(b + 24);
                }
            }
        } else if (!memcmp(tag, "stts", 4) && sz >= hlen + 8u) {
            uint8_t b[8];
            if (dvr_pread_exact(fd, b, 8u, pos + hlen) == 0) {
                uint32_t entries = dvr_be32(b + 4);
                uint64_t avail = (sz - hlen - 8u) / 8u;
                if (entries > avail) entries = (uint32_t)avail;
                uint64_t total_samp = 0, total_ticks = 0;
                for (uint32_t i = 0u; i < entries && i < 65536u; i++) {
                    uint8_t e[8];
                    if (dvr_pread_exact(fd, e, 8u, pos + hlen + 8u + (uint64_t)i * 8u) < 0) break;
                    uint32_t cnt = dvr_be32(e), dt = dvr_be32(e + 4);
                    if (cnt && !dt) *out_has_zero_dt = 1;
                    total_samp += cnt;
                    total_ticks += (uint64_t)cnt * dt;
                }
                *out_samples = (uint32_t)total_samp;
                *out_stts_ticks = total_ticks;
            }
        }
        pos += sz;
    }
    return 0;
}

/* Explicit offline/diagnostic MOV container audit. Container stts/stsz sample tables measure
 * encoded sample rate and decode-duration timing (timing_is_dts = 1), NOT unique image contents
 * or presentation PTS; leave unique_frames/unique_fps unknown (unique_content_known = 0). */
static inline int dvr_audit_mov_fd(int fd, uint64_t file_size, double wall_s, int standard,
                                   struct dvr_audit_result *out)
{
    memset(out, 0, sizeof *out);
    if (fd < 0 || file_size < 16u) return -1;
    uint32_t ts = 0, samples = 0;
    uint64_t mdhd_dur = 0, stts_ticks = 0;
    int zdt = 0, is_vid = 0;
    if (dvr_scan_boxes(fd, 0u, file_size, &ts, &mdhd_dur, &samples, &stts_ticks, &zdt, &is_vid) < 0 ||
        !is_vid || !ts || !samples)
        return -1;

    out->timescale = ts;
    out->frames = samples;
    out->unique_content_known = 0;
    out->unique_frames = 0u;
    out->unique_fps = 0.0;
    out->timing_is_dts = 1;
    out->wall_s = wall_s;
    out->nominal_fps = dvr_nominal_fps(standard);
    uint64_t ticks = stts_ticks ? stts_ticks : mdhd_dur;
    out->container_s = (double)ticks / (double)ts;
    out->monotonic_ok = !zdt;
    if (!out->monotonic_ok) out->non_monotonic = 1u;

    if (wall_s >= 0.25 && out->nominal_fps > 0.0) {
        out->measured_fps = (double)samples / wall_s;
        out->duration_err_ms = (out->container_s - wall_s) * 1000.0;
        double rel = fabs(out->container_s - wall_s) / wall_s;
        out->duration_ok = out->monotonic_ok && (rel <= 0.05 || fabs(out->duration_err_ms) <= 250.0);
        double ratio = out->measured_fps / out->nominal_fps;
        if (!out->monotonic_ok) out->cadence = DVR_CADENCE_IRREGULAR;
        else if (samples < 10u) out->cadence = DVR_CADENCE_SHORT;
        else if (ratio >= 0.94 && ratio <= 1.06) out->cadence = DVR_CADENCE_FULL;
        else if (ratio >= 0.44 && ratio <= 0.56) out->cadence = DVR_CADENCE_HALF;
        else out->cadence = DVR_CADENCE_IRREGULAR;
    } else {
        out->cadence = DVR_CADENCE_SHORT;
    }
    return 0;
}

#endif
