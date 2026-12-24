/*
 * rk_analogd.c — Raven receiver daemon for the Goggles 3 E3T (aarch64 Linux).
 *
 * Copyright (C) 2026 Raven contributors. AGPL-3.0-or-later.
 * The Sparrow2 usbfs transport and wire protocol follow OpenDJI's s2_sdr_daemon.c
 * (MIT, Copyright (c) 2026 LAP87); the FM-CVBS demodulator is OpenDJI's fm_cvbs_demod.c,
 * linked unmodified from ../third_party/opendji/sdr/.
 *
 * Freestanding: no libc, raw syscalls, static binary. Single thread.
 *
 *   Sparrow2 die (rk_s2_hook, usb0bulk10 = 2ca3:1020 iface 10, ep 0x0b / 0x8b)
 *        |  CMD_SET_CFG / TUNE / SCAN_CH / IQ_CAPTURE / RESTORE_DIGITAL
 *        v
 *   rk_analogd
 *     - live loop: capture 16 ms of 15.36 MSPS I/Q -> FM-CVBS demod -> 640x360 OSD canvas
 *     - <ipc>/analog.cmd  (on-goggle UI commands: set-mode, set-demod, search, live, etc.)
 *     - <ipc>/analog.status, <ipc>/scan-results.txt, <ipc>/sdr-canvas.bin ("OSDR")
 *
 * Receive-only. Every write to the die goes through the hook's guarded commands.
 */

typedef unsigned char      u8;
typedef signed char        s8;
typedef unsigned short     u16;
typedef short              s16;
typedef unsigned int       u32;
typedef int                s32;
typedef unsigned long long u64;
typedef long long          s64;
typedef unsigned long      size_t;
#define NULL ((void *)0)

#include "fm_cvbs_demod.h"
#include "rk_cvbs_stream.h"
#include "../s2/rk_smart_gain.h"
#include "../s2/rk_demod_mode.h"
#include "../s2/rk_bench.h"
#include "../s2/rk_stream_math.h"
#include "../s2/rk_canvas.h"
#include "../s2/rk_fm_preview.h"
#include "rk_sync_probe.h"
#include "../s2/rk_cp_fusion.h"
#include "../s2/rk_bw_ctrl.h"

#define RK_VERSION "1.0.0"

/* ------------------------------------------------------------------ syscalls */
#define SYS_ioctl         29
#define SYS_mkdirat       34
#define SYS_unlinkat      35
#define SYS_renameat      38
#define SYS_openat        56
#define SYS_close         57
#define SYS_pipe2         59
#define SYS_getdents64    61
#define SYS_lseek         62
#define SYS_read          63
#define SYS_write         64
#define SYS_ppoll         73
#define SYS_futex         98
#define SYS_nanosleep     101
#define SYS_clock_gettime 113
#define SYS_mmap          222
#define SYS_munmap        215

#define AT_FDCWD    (-100)
#define O_RDONLY    0
#define O_WRONLY    1
#define O_RDWR      2
#define O_CREAT     0100
#define O_TRUNC     01000
#define O_DIRECTORY 040000
#define O_NOFOLLOW  0100000
#define O_CLOEXEC   02000000
#define O_NONBLOCK  04000

#define USBDEVFS_BULK             0xc0185502UL
#define USBDEVFS_CLAIMINTERFACE   0x8004550fUL
#define USBDEVFS_RELEASEINTERFACE 0x80045510UL
#define USBDEVFS_SUBMITURB        0x8038550aUL
#define USBDEVFS_DISCARDURB       0x0000550bUL
#define USBDEVFS_REAPURBNDELAY    0x4008550dUL
#define USBDEVFS_URB_TYPE_BULK    3
#define EAGAIN_ 11

struct usbdevfs_bulktransfer { u32 ep; u32 len; u32 timeout; u32 pad; void *data; };
struct usbdevfs_urb {
    u8 type; u8 endpoint; u8 pad0[2]; s32 status; u32 flags; u32 pad1;
    void *buffer; s32 buffer_length; s32 actual_length; s32 start_frame;
    s32 number_of_packets; s32 error_count; u32 signr; void *usercontext;
};
struct timespec { s64 tv_sec; s64 tv_nsec; };
struct linux_dirent64 { u64 d_ino; s64 d_off; u16 d_reclen; u8 d_type; char d_name[]; };
struct pollfd { s32 fd; s16 events; s16 revents; };

static inline s64 sc6(u64 nr, u64 a0, u64 a1, u64 a2, u64 a3, u64 a4, u64 a5)
{
    register u64 x8 __asm__("x8") = nr;
    register u64 x0 __asm__("x0") = a0;
    register u64 x1 __asm__("x1") = a1;
    register u64 x2 __asm__("x2") = a2;
    register u64 x3 __asm__("x3") = a3;
    register u64 x4 __asm__("x4") = a4;
    register u64 x5 __asm__("x5") = a5;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x5) : "memory");
    return (s64)x0;
}

static s64 sys_open(const char *p, int f, int m) { return sc6(SYS_openat, (u64)AT_FDCWD, (u64)p, (u64)f, (u64)m, 0, 0); }
static s64 sys_close(int fd) { return sc6(SYS_close, (u64)fd, 0, 0, 0, 0, 0); }
static s64 sys_read(int fd, void *b, size_t n) { return sc6(SYS_read, (u64)fd, (u64)b, n, 0, 0, 0); }
static s64 sys_write(int fd, const void *b, size_t n) { return sc6(SYS_write, (u64)fd, (u64)b, n, 0, 0, 0); }
static s64 sys_ioctl(int fd, u64 req, void *a) { return sc6(SYS_ioctl, (u64)fd, req, (u64)a, 0, 0, 0); }
static s64 sys_getdents64(int fd, void *b, size_t n) { return sc6(SYS_getdents64, (u64)fd, (u64)b, n, 0, 0, 0); }
static s64 sys_rename(const char *o, const char *n) { return sc6(SYS_renameat, (u64)AT_FDCWD, (u64)o, (u64)AT_FDCWD, (u64)n, 0, 0); }
static s64 sys_unlink(const char *p) { return sc6(SYS_unlinkat, (u64)AT_FDCWD, (u64)p, 0, 0, 0, 0); }
static s64 sys_mkdir(const char *p, int m) { return sc6(SYS_mkdirat, (u64)AT_FDCWD, (u64)p, (u64)m, 0, 0, 0); }

static u64 now_us(void)
{
    struct timespec ts;
    sc6(SYS_clock_gettime, 1 /* MONOTONIC */, (u64)&ts, 0, 0, 0, 0);
    return (u64)ts.tv_sec * 1000000ull + (u64)ts.tv_nsec / 1000ull;
}

static u64 now_ms(void)
{
    struct timespec ts;
    sc6(SYS_clock_gettime, 1 /* MONOTONIC */, (u64)&ts, 0, 0, 0, 0);
    return (u64)ts.tv_sec * 1000ull + (u64)ts.tv_nsec / 1000000ull;
}

/* The compiler may emit these for struct copies even in freestanding mode.
 * Copy 32 bytes per iteration via unaligned-safe 64-bit loads/stores (ldp/stp on AArch64). */
typedef u64 rk_u64_ua __attribute__((aligned(1)));
__attribute__((used)) void *memset(void *d, int c, size_t n)
{
    u8 *p = (u8 *)d;
    u64 v = (u64)(u8)c * 0x0101010101010101ull;
    while (n >= 32u) {
        ((rk_u64_ua *)p)[0] = v; ((rk_u64_ua *)p)[1] = v;
        ((rk_u64_ua *)p)[2] = v; ((rk_u64_ua *)p)[3] = v;
        p += 32u; n -= 32u;
    }
    while (n >= 8u) { *(rk_u64_ua *)p = v; p += 8u; n -= 8u; }
    while (n--) *p++ = (u8)c;
    return d;
}
__attribute__((used)) void *memcpy(void *d, const void *s, size_t n)
{
    u8 *a = (u8 *)d;
    const u8 *b = (const u8 *)s;
    while (n >= 32u) {
        u64 w0 = ((const rk_u64_ua *)b)[0], w1 = ((const rk_u64_ua *)b)[1];
        u64 w2 = ((const rk_u64_ua *)b)[2], w3 = ((const rk_u64_ua *)b)[3];
        ((rk_u64_ua *)a)[0] = w0; ((rk_u64_ua *)a)[1] = w1;
        ((rk_u64_ua *)a)[2] = w2; ((rk_u64_ua *)a)[3] = w3;
        a += 32u; b += 32u; n -= 32u;
    }
    while (n >= 8u) { *(rk_u64_ua *)a = *(const rk_u64_ua *)b; a += 8u; b += 8u; n -= 8u; }
    while (n--) *a++ = *b++;
    return d;
}
__attribute__((used)) void *memmove(void *d, const void *s, size_t n)
{
    u8 *a = (u8 *)d; const u8 *b = (const u8 *)s;
    if (a < b) { while (n--) *a++ = *b++; }
    else { a += n; b += n; while (n--) *--a = *--b; }
    return d;
}

/* ------------------------------------------------------------------ strings */
static size_t slen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }
static int streq(const char *a, const char *b) { while (*a && *a == *b) { a++; b++; } return *a == *b; }
static int starts_with(const char *s, const char *p) { while (*p) { if (*s++ != *p++) return 0; } return 1; }
static void scpy(char *d, const char *s) { while ((*d++ = *s++) != 0) {} }
static void scat(char *d, const char *s) { while (*d) d++; scpy(d, s); }
static int has_char(const char *s, char c) { while (*s) { if (*s++ == c) return 1; } return 0; }

static char *p_str(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }
static char *p_u64(char *p, u64 v)
{
    char t[24]; int n = 0;
    do { t[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *p++ = t[--n];
    *p = 0;
    return p;
}
static char *p_s64(char *p, s64 v) { if (v < 0) { *p++ = '-'; v = -v; } return p_u64(p, (u64)v); }
static char *p_fixed2_x100(char *p, u32 x100)
{
    p = p_u64(p, x100 / 100u);
    *p++ = '.';
    *p++ = (char)('0' + (x100 / 10u) % 10u);
    *p++ = (char)('0' + x100 % 10u);
    *p = 0;
    return p;
}
static char *p_hex4(char *p, u32 v)
{
    static const char hx[] = "0123456789abcdef";
    for (int i = 3; i >= 0; i--) *p++ = hx[(v >> (i * 4)) & 0xfu];
    *p = 0;
    return p;
}

static u32 parse_u32(const char *s, const char **end)
{
    u32 v = 0;
    while (*s == ' ') s++;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
        for (;; s++) {
            char c = *s;
            if (c >= '0' && c <= '9') v = v * 16u + (u32)(c - '0');
            else if (c >= 'a' && c <= 'f') v = v * 16u + (u32)(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') v = v * 16u + (u32)(c - 'A' + 10);
            else break;
        }
    } else {
        while (*s >= '0' && *s <= '9') v = v * 10u + (u32)(*s++ - '0');
    }
    if (end) *end = s;
    return v;
}

static u32 parse_hex_plain(const char *s)
{
    u32 v = 0;
    for (;; s++) {
        char c = *s;
        if (c >= '0' && c <= '9') v = v * 16u + (u32)(c - '0');
        else if (c >= 'a' && c <= 'f') v = v * 16u + (u32)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') v = v * 16u + (u32)(c - 'A' + 10);
        else break;
    }
    return v;
}

static void out_str(const char *s) { sys_write(2, s, slen(s)); }

/* ------------------------------------------------------------------ files */
static int read_file(const char *path, void *buf, size_t max)
{
    s64 fd = sys_open(path, O_RDONLY | O_CLOEXEC, 0);
    if (fd < 0) return -1;
    size_t got = 0;
    while (got < max) {
        s64 n = sys_read((int)fd, (u8 *)buf + got, max - got);
        if (n <= 0) break;
        got += (size_t)n;
    }
    sys_close((int)fd);
    return (int)got;
}

static int write_file_atomic(const char *final_path, const void *buf, size_t len)
{
    char tmp[256];
    scpy(tmp, final_path); scat(tmp, ".tmp");
    s64 fd = sys_open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    size_t off = 0;
    while (off < len) {
        s64 n = sys_write((int)fd, (const u8 *)buf + off, len - off);
        if (n <= 0) { sys_close((int)fd); return -1; }
        off += (size_t)n;
    }
    sys_close((int)fd);
    return (int)sys_rename(tmp, final_path);
}

/* ------------------------------------------------------------------ math (no libm) */

/* log10 via IEEE-754 exponent + mantissa polynomial (|err| < 0.01 dB-scale) */
static float k_log10f(float x)
{
    if (x <= 1e-20f) return -20.0f;
    union { float f; u32 u; } v = { x };
    s32 e = (s32)((v.u >> 23) & 0xffu) - 127;
    v.u = (v.u & 0x007fffffu) | 0x3f800000u;     /* m in [1, 2) */
    float m = v.f;
    float t = (m - 1.0f) / (m + 1.0f), t2 = t * t;
    float ln_m = 2.0f * t * (1.0f + t2 * (1.0f / 3.0f + t2 * (1.0f / 5.0f + t2 * (1.0f / 7.0f))));
    return ((float)e * 0.69314718f + ln_m) * 0.43429448f;
}

/* ------------------------------------------------------------------ Sparrow2 link */
#define VID_DJI       0x2ca3u
#define PID_SPARROW2  0x1020u
#define IFACE_BULK10  10u
#define EP_OUT        0x0bu
#define EP_IN         0x8bu

#define ODJI_MAGIC          0x494a444fu
#define CMD_R32             2u   /* a0 address, a1 words */
#define CMD_W32_BATCH       8u   /* a0 pairs; payload: (address, value) pairs; status: pairs written */
#define CMD_IQ_CAPTURE      5u   /* one-shot dump: a0 format word, a1 bytes, a2 antenna mask */
#define CMD_TUNE_5G         9u
#define CMD_SET_BW          10u
#define CMD_SCAN_CH         11u
#define CMD_RESTORE_DIGITAL 14u
#define CMD_SET_CFG         15u
#define CMD_INFO            16u
#define CMD_IQ_STREAM_BLK   18u  /* Raven hook: a0 ant, a1 fmt, a2 bytes, a3 modes */
#define CMD_SET_AGC         19u  /* Raven hook: a0 DTCM address of the AGC gain state, a1 shift, a2 mask */
#define CMD_GATEB           20u  /* Raven hook: gate B. a0 = 1 arm / 0 disarm (re-park analog tune) */
#define CMD_SEARCH_HOLD     22u  /* Raven hook: G3 search-hold (a0 = 1 hold, 0 release) */
#define CMD_DC_CAL          23u  /* Raven hook: G3 DC cal (a0 = 1 slow-track, 0 stock) */
#define CMD_USB_TX_POOL     26u  /* Raven hook (RK_USB_TX_POOL): a0 = usb0bulk10 TX buffer bytes, 0 = stock */

struct __attribute__((packed)) odji_req { u32 magic, cmd, a0, a1, a2, a3; };
struct __attribute__((packed)) odji_rsp { u32 magic, cmd, status, len; };

#define RK_CFG_BYTES 60u  /* struct rk_cfg in rk_s2_hook.c: 15 x u32 */

static int g_usb = -1;
static int g_cfg_sent;

static struct { u32 addr, shift, mask; int have, sent; } g_agc_src;
/* Larger S2 TX buffers: 32 KiB by default (<ipc>/usb_tx_pool in KiB overrides: 8, 16, 32;
 * 0 = stock 2 KiB). Sent once while the stream is parked; the hook reports what it applied, and
 * a hook built without RK_USB_TX_POOL answers ST_UNKNOWN (stock buffers, logged once). */
static struct { u32 want, bytes, status; int have, sent; } g_usb_pool = { 32768u, 0u, 0u, 1, 0 };
static s32 g_agc_cdb[128];               /* gain of state code (state + 1), centi-dB */
static u8  g_agc_cdb_ok[128];
static void load_agc_files(void);
static u32 g_lvl;                        /* demod thread -> main: level | code << 8 | seq << 16 */
static u8  g_cfg_blob[RK_CFG_BYTES];
static int g_cfg_have;

static int read_sys_str(const char *path, char *buf, size_t max)
{
    int n = read_file(path, buf, max - 1);
    if (n <= 0) return -1;
    buf[n] = 0;
    return 0;
}

static void fmt3(char *d, u32 v) { d[0] = (char)('0' + (v / 100u) % 10u); d[1] = (char)('0' + (v / 10u) % 10u); d[2] = (char)('0' + v % 10u); d[3] = 0; }

static int usb_open(void)
{
    s64 dfd = sys_open("/sys/bus/usb/devices", O_RDONLY | O_DIRECTORY | O_CLOEXEC, 0);
    if (dfd < 0) return -1;
    static u8 dbuf[8192];
    char devpath[64]; devpath[0] = 0;
    for (;;) {
        s64 n = sys_getdents64((int)dfd, dbuf, sizeof(dbuf));
        if (n <= 0) break;
        for (s64 pos = 0; pos < n;) {
            struct linux_dirent64 *de = (struct linux_dirent64 *)(dbuf + pos);
            pos += de->d_reclen;
            const char *name = de->d_name;
            if (name[0] == '.' || has_char(name, ':')) continue;
            char p[160], t[32];
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/idVendor");
            if (read_sys_str(p, t, sizeof(t)) || parse_hex_plain(t) != VID_DJI) continue;
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/idProduct");
            if (read_sys_str(p, t, sizeof(t)) || parse_hex_plain(t) != PID_SPARROW2) continue;
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/busnum");
            if (read_sys_str(p, t, sizeof(t))) continue;
            u32 bus = parse_u32(t, NULL);
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/devnum");
            if (read_sys_str(p, t, sizeof(t))) continue;
            u32 dev = parse_u32(t, NULL);
            char b3[4], d3[4]; fmt3(b3, bus); fmt3(d3, dev);
            scpy(devpath, "/dev/bus/usb/"); scat(devpath, b3); scat(devpath, "/"); scat(devpath, d3);
            break;
        }
        if (devpath[0]) break;
    }
    sys_close((int)dfd);
    if (!devpath[0]) return -1;
    s64 fd = sys_open(devpath, O_RDWR | O_CLOEXEC, 0);
    if (fd < 0) return -1;
    u32 iface = IFACE_BULK10;
    if (sys_ioctl((int)fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) { sys_close((int)fd); return -1; }
    /* A daemon that died with a capture on the wire leaves the hook blocked mid-send: read out
     * whatever it still has queued (up to ~3 s) so the next request starts clean. */
    static u8 flush_buf[65536];
    u64 end = now_ms() + 3000u;
    while (now_ms() < end) {
        struct usbdevfs_bulktransfer bt = { EP_IN, sizeof(flush_buf), 100, 0, flush_buf };
        if (sys_ioctl((int)fd, USBDEVFS_BULK, &bt) < 0) break;   /* timeout: nothing queued */
    }
    return (int)fd;
}

static void usb_close(void)
{
    if (g_usb < 0) return;
    u32 iface = IFACE_BULK10;
    sys_ioctl(g_usb, USBDEVFS_RELEASEINTERFACE, &iface);
    sys_close(g_usb);
    g_usb = -1;
    g_cfg_sent = 0;
}

static s64 bulk(u32 ep, void *buf, u32 len, u32 tmo)
{
    struct usbdevfs_bulktransfer bt = { ep, len, tmo, 0, buf };
    return sys_ioctl(g_usb, USBDEVFS_BULK, &bt);
}

static int bulk_read_exact(u8 *dst, u32 total, u32 tmo)
{
    u32 got = 0;
    while (got < total) {
        u32 rem = total - got;
        s64 n = bulk(EP_IN, dst + got, rem > 65536u ? 65536u : rem, tmo);
        if (n < 0) return -1;
        got += (u32)n;
    }
    return 0;
}

static volatile int g_quit;   /* SIGTERM/SIGINT (on_term) */
static int stream_pause(void);
/* Send a request (optionally with an inline payload) and read the response + payload. */
static int s2_cmd(u32 cmd, u32 a0, u32 a1, u32 a2, u32 a3, const void *extra, u32 extra_len,
                  struct odji_rsp *rsp, void *payload, u32 max_len, u32 tmo)
{
    if (stream_pause() != 0) return -1;  /* the reader still owns USB */
    if (g_usb < 0) return -1;
    static u8 req_buf[sizeof(struct odji_req) + 256];
    struct odji_req req = { ODJI_MAGIC, cmd, a0, a1, a2, a3 };
    memcpy(req_buf, &req, sizeof(req));
    if (extra_len > 256u) return -1;
    if (extra_len) memcpy(req_buf + sizeof(req), extra, extra_len);
    u32 out_len = (u32)sizeof(req) + extra_len;
    if (bulk(EP_OUT, req_buf, out_len, 2000) != (s64)out_len) return -1;
    if (bulk_read_exact((u8 *)rsp, sizeof(*rsp), tmo)) return -1;
    if (rsp->magic != ODJI_MAGIC || rsp->cmd != cmd) return -1;
    if (rsp->len) {
        if (!payload || rsp->len > max_len) return -1;
        if (bulk_read_exact((u8 *)payload, rsp->len, tmo)) return -1;
    }
    return 0;
}

static int s2_ensure(void)
{
    if (g_usb < 0) {
        g_usb = usb_open();
        if (g_usb < 0) return -1;
    }
    if (!g_cfg_sent && g_cfg_have) {
        struct odji_rsp rsp; u32 ok = 0;
        if (s2_cmd(CMD_SET_CFG, 0, 0, 0, 0, g_cfg_blob, RK_CFG_BYTES, &rsp, &ok, 4, 3000) == 0 &&
            rsp.status == 0) {
            g_cfg_sent = 1;
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ RF state */
#define MODE_DIGITAL  0u
#define MODE_ANALOG   1u
#define MODE_SCANNING 2u

#ifdef RAVEN_TG_MOD
/* Require the mod-scoped --ipc path from analog_view. No standalone fallback. */
#define RK_VOLATILE_IPC ""
#else
#define RK_VOLATILE_IPC "/dev/raven-analog"
#endif
static char g_ipc_dir[160] = RK_VOLATILE_IPC;
static int  g_band4_expanded;              /* from <ipc>/band4 written by bringup */

static struct {
    u32 mode;
    u32 freq_mhz;
    u32 nf;
    u32 ant;            /* Fixed chain or the fallback for automatic selection:
                         * 0/1 = RXDFE2/3, 5/6 = RXDFE0/1. */
    u32 color;
    s32 dbm;
    u32 agc, level;     /* hook block: AGC state code (state + 1, 0 = none), level 8 log2 <|x|^2> */
    u32 hsync;          /* 0..100 sync confidence */
    u32 frames;
    u32 locked;
    u32 std;            /* 0 none, 1 NTSC, 2 PAL (what the demod is decoding) */
    u32 std_mode;       /* 0 auto (the demodulator decides), 1 force NTSC, 2 force PAL */
    u32 lock_ms;
    u32 live;           /* render the on-goggle canvas continuously */
    u64 t_start;
    u32 last_err;
    /* render timing, summed since the last status write (us) */
    u64 t_render;
    u32 n_frames;
} S;

#define MAX_SCAN 96
static struct { u16 mhz; s16 dbm; u32 rms; s16 sync_pm; u8 probed; } g_scan[MAX_SCAN];
static u32 g_scan_check, g_scan_check_n;   /* video check: candidates done / to do */
static u32 g_scan_n;
static u64 g_scan_shown_until;   /* canvas shows the scanner panel until this time */
static s32 g_tune_error;

/* 5.8 GHz band table (same as OpenDJI analog-menu / standard VTX tables) */
static const char BAND_NAMES[] = "ABEFRLH";
static const u16 BAND_FREQ[7][8] = {
    {5865,5845,5825,5805,5785,5765,5745,5725}, /* A */
    {5733,5752,5771,5790,5809,5828,5847,5866}, /* B */
    {5705,5685,5665,5645,5885,5905,5925,5945}, /* E */
    {5740,5760,5780,5800,5820,5840,5860,5880}, /* F */
    {5658,5695,5732,5769,5806,5843,5880,5917}, /* R */
    {5362,5399,5436,5473,5510,5547,5584,5621}, /* L */
    {5653,5703,5753,5803,5853,5903,5953,6003}, /* H */
};

static void freq_label(u32 mhz, char *out)
{
    for (u32 b = 0; b < 7u; b++)
        for (u32 c = 0; c < 8u; c++)
            if (BAND_FREQ[b][c] == mhz) { out[0] = BAND_NAMES[b]; out[1] = (char)('1' + c); out[2] = 0; return; }
    out[0] = '-'; out[1] = '-'; out[2] = 0;
}

/* NF raster: f = 5470.5 + (nf - 0x8ec) MHz (expanded band 4), stock band 4 is 0x9eb..0xa80 */
static u32 mhz_to_nf(u32 mhz)
{
    u32 nf = 0;
    if (mhz >= 5470u && mhz <= 5969u) nf = 0x08ecu + (mhz - 5470u);
    else if (mhz >= 5130u && mhz <= 5249u) nf = 0x0810u + (mhz - 5130u);
    if (!nf) return 0;
    if (!g_band4_expanded && nf >= 0x08ecu && (nf < 0x09ebu || nf > 0x0a80u)) return 0; /* would assert L1C */
    return nf;
}

static s32 rms_to_dbm(float rms)
{
    /* Same rough calibration as OpenDJI (rms 3 -> ~-102 dBm, rms 1000 -> ~-52 dBm). Estimate only. */
    s32 d = (s32)(-122.0f + 20.0f * k_log10f(rms * 10.0f + 1.0f));
    if (d < -115) d = -115;
    if (d > -20) d = -20;
    return d;
}

/* ------------------------------------------------------------------ capture + DSP */
/* Rate and decoder change together only after the previous stream drains.
 * The viewer keeps the session width, including on a rate fallback. */
static u32 g_sample_hz = 15360000u;
static u32 g_sampling, g_sampling_flags, g_sampling_fallback, g_sampling_epoch;
static struct rk_sampling_guard g_sampling_guard;

static fm_cvbs_demod_t g_demod;
static int g_demod_init;
static int g_beam_enabled;
/* Phase A (docs/PIPELINE-SIMPLIFICATION-PLAN.md): one display path. The decoder writes native
 * height NV12 rows straight into a slot of the shared canvas; the <ipc>/direct_field and
 * <ipc>/native_height switches are gone. Without a viewer the canvas is private memory and
 * only a low-rate ARGB copy goes to <ipc>/sdr-canvas.bin. */
static int g_canvas_viewer;   /* the shared canvas came from analog_view (--canvas-fd) */
static u32 g_gateb_cfg;        /* <ipc>/gateb: 1 = arm gate B after a tune (stop the RX steal) */

/* Reserve space for legacy firmware. Each URB requests one negotiated FM block directly
 * into a slot from the unified 80-slot USB + FM ring pool (32 USB URBs + 48 FM-ring slots =
 * same 2.5 MB RAM as separate buffers, zero-copy when a full block lands in one URB). */
#define CAP_URBS   32u
#define SB_BYTES   RK_FM_BLOCK_MAX
#define SB_N       48u                    /* ~26 ms at 8 KiB, ~51 ms at 16 KiB */
#define SB_POOL    (CAP_URBS + SB_N)      /* 80 shared slots: 32 in USB + up to 48 in FM ring */
static u32 g_stream_modes;
static inline u32 ld_acq(const u32 *p) { return __atomic_load_n(p, __ATOMIC_ACQUIRE); }
static int g_usb_kib = 16;       /* set-usb-blocks 4|8|16 (G3 menu): each halving doubles the block rate */
static int g_short_blocks = -1;  /* <ipc>/short_blocks overrides it: 3 = 4 KiB, 2 = 8 KiB (~0.53 ms), 1 = 16 KiB (~1.07 ms), 0 = 32 KiB */
#define SB_HDR     32u
#define SB_MAGIC   0x31424b52u   /* RKB1 */
static struct usbdevfs_urb g_urb[CAP_URBS];
static u8  g_urb_slot[CAP_URBS];          /* pool slot currently owned by each USB URB */
static u8  g_free_stack[SB_POOL];         /* reader-thread-only free slot stack */
static u32 g_free_n;
static u32 g_reclaimed;                   /* mirrors g_sr as reader reclaims released FM-ring slots */
static int g_pool_inited;
static u8  g_sring[SB_POOL][SB_BYTES] __attribute__((aligned(8)));
static u8  g_sring_idx[SB_N];             /* pool slot index for each FM-ring entry */
static u32 g_sreq[SB_N];
static u64 g_sring_rx_us[SB_N];
static u8  g_sscratch[SB_BYTES] __attribute__((aligned(8)));
static u32 g_sw, g_sr;
static u64 g_usb_copy_bytes;
static u32 g_cap_inflight;   /* URBs on the wire (shared by cap_submit / cap_reap_one) */
static struct usbdevfs_urb g_cap_out;
static struct odji_req g_cap_request;
static int g_cap_out_busy;
static u32 g_usb_windows, g_usb_prefetches; /* written only by the reader thread */

static void cap_pool_init(void)
{
    if (g_pool_inited) return;
    for (u32 i = 0; i < CAP_URBS; i++) g_urb_slot[i] = (u8)i;
    g_free_n = 0u;
    for (u32 i = CAP_URBS; i < SB_POOL; i++) g_free_stack[g_free_n++] = (u8)i;
    g_reclaimed = ld_acq(&g_sr);
    g_pool_inited = 1;
}

static void cap_reclaim(void)
{
    u32 sr = ld_acq(&g_sr);
    while (g_reclaimed != sr) {
        g_free_stack[g_free_n++] = g_sring_idx[g_reclaimed % SB_N];
        g_reclaimed++;
    }
}

static void cap_log(const char *what, s64 v)
{
    static u32 n;
    if (n >= 40u) return;   /* don't flood the log */
    n++;
    char b[96], *p = b;
    p = p_str(p, "cap: "); p = p_str(p, what); p = p_str(p, " "); p = p_s64(p, v); p = p_str(p, "\n");
    *p = 0;
    out_str(b);
}

static int cap_submit(u32 i)
{
    struct usbdevfs_urb *u = &g_urb[i];
    memset(u, 0, sizeof(*u));
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = (u8)EP_IN;
    u->buffer = g_sring[g_urb_slot[i]];
    u->buffer_length = (s32)rk_fm_block_bytes(ld_acq(&g_stream_modes));
    s64 r = sys_ioctl(g_usb, USBDEVFS_SUBMITURB, u);
    if (r < 0) { cap_log("submit errno", r); return -1; }
    g_cap_inflight++;
    return 0;
}

/* Wait for one URB. 1 = got one (*out), 0 = timeout, -1 = error. */
static int cap_reap_one(u64 end, struct usbdevfs_urb **out)
{
    for (;;) {
        struct usbdevfs_urb *u = 0;
        s64 r = sys_ioctl(g_usb, USBDEVFS_REAPURBNDELAY, &u);
        if (r == 0 && u) {
            if (u == &g_cap_out) g_cap_out_busy = 0;
            else g_cap_inflight--;
            *out = u;
            return 1;
        }
        if (r != -EAGAIN_) { cap_log("reap errno", r); return -1; }
        u64 now = now_ms();
        if (now >= end) return 0;
        struct pollfd pf = { g_usb, 4 /* POLLOUT: URB done */, 0 };
        struct timespec to = { 0, (s64)(end - now > 20u ? 20u : end - now) * 1000000 };
        sc6(SYS_ppoll, (u64)&pf, 1, (u64)&to, 0, 8, 0);
    }
}

/* Cancel what is still queued and collect it back (no data is expected in it). */
static void cap_cancel_all(void)
{
    for (u32 i = 0; i < CAP_URBS; i++) sys_ioctl(g_usb, USBDEVFS_DISCARDURB, &g_urb[i]);
    if (g_cap_out_busy) sys_ioctl(g_usb, USBDEVFS_DISCARDURB, &g_cap_out);
    u64 end = now_ms() + 500u;
    struct usbdevfs_urb *u;
    while ((g_cap_inflight || g_cap_out_busy) && cap_reap_one(end, &u) == 1) { }
    if (g_cap_inflight || g_cap_out_busy) usb_close();
    g_cap_inflight = 0;
    g_cap_out_busy = 0;
}

#define SB_DEFAULT_BLOCKS 64u                 /* ~34 ms at 8 KiB, one request queued ahead */
static u32 g_usb_window_blocks = SB_DEFAULT_BLOCKS;
static u64 g_usb_last_block_us;
static struct {
    u64 intervals, sum_us, max_us;
} g_usb_spacing[2]; /* same response, next response */
#define RENDER_MIN_US 4000u                  /* never drop 50 / 60 Hz fields on wakeup jitter */
/* Behind by more than g_sb_skip blocks: jump to the newest g_sb_keep (a known gap). Every block
 * the decoder is behind is delay on the screen, but a skip throws samples away, so the limit
 * stays a last resort; the decoder keeps up instead (two decode workers, no field-end drain).
 * <ipc>/backlog_skip = 2..40 blocks sets it for A/B tests (6 tried 2026-12-13). */
#define SB_SKIP_DEFAULT 24u                  /* ~13 ms at 8 KiB */
#define SB_KEEP_DEFAULT 8u                   /* ~4 ms at 8 KiB */
#define SB_SKIP_US_DEFAULT 12000u            /* coherent source-age budget before overload skip (~23 @ 8 KiB, ~12 @ 16 KiB) */
#define SB_KEEP_US_DEFAULT  4500u            /* retained window after an overload skip (~9 @ 8 KiB, ~5 @ 16 KiB) */
#define SB_SHED_US_DEFAULT  8500u            /* unread input budget before shedding next field (~16 @ 8 KiB, ~8 @ 16 KiB) */
static u32 g_sb_skip = SB_SKIP_DEFAULT, g_sb_keep = SB_KEEP_DEFAULT;
static u32 g_sb_skip_us = SB_SKIP_US_DEFAULT, g_sb_keep_us = SB_KEEP_US_DEFAULT;
static u32 g_sb_shed_us = SB_SHED_US_DEFAULT;
static int g_sb_skip_override;
/* Queue delay on the goggles: how long a block waited in g_sring before the sync stage took it,
 * and how many blocks were waiting then. Max and sum per status second (demod thread writes,
 * write_status swaps them to 0). */
static u32 g_q_age_max_us, g_q_blocks_max, g_q_age_n;
static u64 g_q_age_sum_us;
static u64 g_q_total_n, g_q_total_sum_us, g_q_total_max_us;   /* since start, for bench.status */
/* Bounded per-stage latency histograms (250 us bins, swapped to 0 each status second):
 * separates USB input queue age from CVBS decode backlog and demod iteration cost. */
static u32 g_q_age_hist[RK_STAGE_HIST_BINS];
static u32 g_usb_late_hist[RK_STAGE_HIST_BINS];
static u32 g_dec_backlog_hist[RK_STAGE_HIST_BINS];
static u32 g_demod_it_hist[RK_STAGE_HIST_BINS];
/* Why the decoder skips (per status second, swapped to 0 by write_status):
 * skip events, how many of them came after a burst (the waiting blocks arrived within half
 * their real-time span), the longest arrival span of a skipped run; decoder iterations over
 * 2 ms and the longest; USB arrival gaps over 3 ms and the longest. */
static u32 g_sk_events, g_sk_burst, g_sk_span_max_us, g_it_slow, g_it_max_us, g_rx_gap3, g_rx_gap_max_us;
static u64 g_rx_last_us;
static void max_u32(u32 *v, u64 x) { if (x > 0xffffffffu) x = 0xffffffffu;
    if ((u32)x > __atomic_load_n(v, __ATOMIC_RELAXED)) __atomic_store_n(v, (u32)x, __ATOMIC_RELAXED); }

static int g_stream_want;
static int g_reader_busy;
static int g_stream_ok = 1;
/* QuadFusion: the four chains as IQ8X4 records in the hook's ring, fused on the Sparrow2 CP,
 * the FM phase on its AP; the hook sends FM_S8 blocks (rk_s2_hook.c run_iq_stream_blk). The hook
 * aligns the antennas' path modes and checks the ring's rate and byte layout before it streams;
 * a refused window (no signal yet, say) is retried once a second. A hook without the CP Fusion
 * capability, or a stream the hook rejects otherwise, stops the receiver (demod=unavailable). */
static int g_quad_failed;         /* written by the reader and the main thread */
static u32 g_stream_reject;       /* status of the last request the hook refused */
static u32 g_quad_dbg[32];        /* the hook's DMA probe detail + the refused window's first records */
static u32 g_quad_retries;        /* refused CP Fusion starts, retried once a second */
static u64 g_quad_retry_at;       /* the next start, after a refusal (main thread) */
static int g_quad_dbg_have;
static u32 g_s2_bench_modes;

/* dc_slow on by default: the radio's fast DC estimate takes an FM signal's short-term mean for
 * an offset and removes 14 % of it on average, up to 55 % (upstream tinkerglass, fw 1600;
 * reported by another implementation). Slow tracking only. `set-dc-cal 0` restores stock.
 * search_hold on by default too: holding the O4 search stops it pulling the receiver away, and
 * also freezes the gain its window opened with. The daemon's gain control (set-gain) handles
 * that: every gain write opens a new window while held (GAIN_STATE). So the hold applies only
 * while that control drives the tables (gain auto or fixed); with `set-gain stock`, or tables
 * this firmware doesn't have, the stock search runs so its sweep keeps the gain moving.
 * `set-search-hold 0` turns it off. g_search_held: the hook confirmed the hold. */
static int g_search_hold_cfg = 1, g_dc_slow_cfg = 1;
static u32 g_bw_cur;              /* the code the last tune sent, 0 before the first */
static int g_bw20_cap;            /* the hook advertises RK_FM_CAP_BW20 (qualified profile) */
static int g_bw_mode;             /* RK_BW_MODE_*: the user's choice */
static int g_search_held;
/* Fast gain (hook RK_FAST_GAIN, rk_fast_gain.h, after upstream tinkerglass PR #125): with the
 * search held and the gain on auto, the hook writes the radio chips' gain registers itself, block
 * by block, without a new receive window. Each block reports the gain it ran at (rk_blk_hdr cvr
 * bits 24-31); while it does, the table loop below (gain_frame) stands still and only opens the
 * window at tune. While the hook says it is off (RK_FG_WHY_*), it gets RK_FG_GRACE_US to come
 * back by itself, then up to RK_FG_REOPENS new receive windows under the running stream
 * (agc_block); only in between and after those does that loop take over. `set-fast-gain 0`
 * turns it off. */
#define RK_FG_GRACE_US 250000u
#define RK_FG_REOPENS  3u
static int g_fg_requested;            /* reader: the last stream request asked for it */
static int g_fg_why;                  /* RK_FG_WHY_* of the last block, 0 while active */
static int g_gain_reopen;             /* demod -> reader: open a new receive window, the stream runs on */
static u32 g_fg_session;              /* reset_video: the attempts count again */
static u32 g_fg_reopens;
static int g_fast_gain_cfg = 1;
static int g_fast_gain_cap;           /* the hook has RK_FM_CAP_FAST_GAIN */
static int g_search_hold_cap;         /* the hook has RK_FM_CAP_SEARCH_HOLD (profile site) */
static int g_fg_active, g_fg_db;      /* from the last block (reader thread) */
static u32 g_fg_blocks, g_fg_handoffs, g_fg_watchdog;
/* Each count is advanced by one worker and sampled by the main task. */
static u32 st_blocks, st_drops, st_fields, st_resync, st_req_err, st_skipped;
static u32 st_gap_overrun, st_gap_away, st_gap_other;
static u32 g_rx_blocks, g_rx_empty, g_prep_blocks;
static unsigned g_bench;
static u64 g_bench_usb_samples, g_bench_demod_cpu_us;
static struct rk_bench_meter {
    u32 sampled, valid, clipped, selected, power_sum;
} g_meter[RK_BENCH_AGC_CODES][4];
/* RX-away fence: the stock modem periodically pulls the shared receiver off our channel to hunt
 * for a digital link; those blocks are noise. The hook reports a per-block level (FM-S8), so we
 * detect the drop and turn the away window into a known gap: the demod free-wheels the V-sync
 * timebase and holds the last field instead of chewing noise and re-locking when it returns.
 * Catches every cause (search, IQ cal, GFSK keying, hop), unlike a controller-announced retune. */
static u32 st_rx_away;                 /* blocks fenced as receiver-away */
static u32 st_shed;                    /* whole fields skipped (decode could not keep real time) */
static u32 g_fence_drop = 0u;          /* #18: off by default. A level drop is not proof that the
                                        * receiver left the channel (fading looks the same), and the
                                        * fence turned received samples into a fake gap. <ipc>/rx_fence
                                        * = N (0.376 dB codes, 40 = the old default) for A/B only. */
static u32 g_sig_ref_q9;               /* slow carrier level estimate with nine fractional bits */
static u32 g_sig_seen;                 /* good blocks seen (arm the fence only once established) */
static u64 st_demod_us;
static int g_stream_synced;
/* <ipc>/low_latency_jobs = 1: the reader wakes the demod thread with a futex instead of the demod
 * thread polling every 250 us (the name is from the job queue that C4 removed) */
static int g_low_latency_jobs = 1;
/* <ipc>/sync_field_end = 1: the old field end (the sync thread drains the decode thread), A/B */
static int g_sync_field_end;
/* Shed the next field when the decode workers are behind by more than g_shed_us of screen time:
 * the queued lines at their measured rate (rk_cvbs_decode_backlog_us). Counting lines (Stan,
 * 2026-12-13: shed_lines 160, ~10 ms of signal) also shed after the burst of blocks that follows
 * a USB hiccup, although those samples are late anyway and shedding gains ~2 ms of p95; with a
 * slow decoder 160 lines are far more than 10 ms, so the delay grew. Host, real time, 2 workers
 * (test_shedding_on_backlog_time): 20 ms hiccups every 100 ms shed 20 fields of 120 by line
 * count, 4 at 12 ms; overloaded (70..90 us a line) p99 delay 34..38 ms by line count, 15..16 ms
 * at 12 ms (8 ms sheds more on hiccups, 16 ms lets the delay grow).
 * <ipc>/shed_us = N (0 = off); <ipc>/shed_lines = N > 0 brings back the line count, for A/B. */
static u32 g_shed_us = 12000u;
static u32 g_shed_lines;
static u32 g_backlog_max_us;   /* the largest backlog seen this status second (demod thread) */

static inline void st_rel(u32 *p, u32 v) { __atomic_store_n(p, v, __ATOMIC_RELEASE); }
static inline int ldi(const int *p) { return __atomic_load_n(p, __ATOMIC_ACQUIRE); }
static inline void sti(int *p, int v) { __atomic_store_n(p, v, __ATOMIC_RELEASE); }

/* Each counter has a single writer. Status readers take deltas without resetting it. */
static void count_work(u32 *counter, u32 n)
{
    u32 value = __atomic_load_n(counter, __ATOMIC_RELAXED);
    __atomic_store_n(counter, value + n, __ATOMIC_RELAXED);
}

static u32 work_delta(const u32 *counter, u32 *last)
{
    u32 now = __atomic_load_n(counter, __ATOMIC_RELAXED);
    u32 delta = now - *last;
    *last = now;
    return delta;
}

static void bench_update_cpu(u64 *counter)
{
    struct timespec ts;
    if (sc6(SYS_clock_gettime, 3 /* THREAD_CPUTIME_ID */, (u64)&ts, 0, 0, 0, 0) == 0) {
        u64 us = (u64)ts.tv_sec * 1000000u + (u64)ts.tv_nsec / 1000u;
        __atomic_store_n(counter, us, __ATOMIC_RELAXED);
    }
}

static void bench_count_meter(u32 seq, u32 info)
{
    if (!(seq & RK_BENCH_METER_TAG)) return;
    unsigned chain = (seq >> 25) & 3u;
    struct rk_bench_meter *m = &g_meter[info >> 25][chain];
    count_work(&m->sampled, 1u);
    if ((seq >> 29) & 1u) {
        count_work(&m->valid, 1u);
        count_work(&m->power_sum, (seq >> 17) & 255u);
    }
    if ((seq >> 30) & 1u) count_work(&m->clipped, 1u);
    if (((seq >> 27) & 3u) == chain) count_work(&m->selected, 1u);
}

/* Phase B: the decoder writes each scanline as native-height NV12 straight into a reserved
 * slot of the shared canvas (rk_canvas_shared.frames): nv12_line_target hands it the slot's luma
 * and chroma rows, the decoder fills them (rk_cvbs_set_nv12_target), no packed framebuffer and no
 * copy between them. A completed field is handed to the main thread (g_canvas_ready), which
 * publishes it unchanged: no OSD drawing into published rows (the viewer draws the OSD from
 * rk_osd_state).
 *
 * Missing rows (a lost block, no slot for a line): finish_direct_field copies them from the
 * previous finished field, which the decoder keeps held (RK_CANVAS_HOLD) until the next one is
 * finished; after a restart or a standard change (no previous field of that height) they are
 * black. A chroma row with one of its two luma rows missing carries that row's own chroma. */
static struct rk_canvas_shared *g_shared_canvas;
static u32 g_disp_seq;
static u32 g_disp_slot_seq[RK_CANVAS_SLOTS], g_disp_slot_height[RK_CANVAS_SLOTS];
static int g_disp_slot_vshift[RK_CANVAS_SLOTS], g_field_vshift;   /* field parity (rk_cvbs_line) */
static u64 g_disp_rx_us[RK_CANVAS_SLOTS];

static int g_field_work = -1;
static u32 g_field_source_id;
static int g_field_height;
static int g_field_prev = -1;          /* the previous finished field (held), or -1 */
static u32 g_canvas_reserved[RK_CANVAS_SLOTS], g_canvas_ready, g_canvas_no_slot;
static u8 g_field_written[288];
static u64 g_canvas_frame_copy_bytes;
/* The shared field stride is fixed before worker creation. Preview and file
 * canvases keep their original 640 x 360 geometry. */
static u32 g_field_width = RK_CANVAS_WIDTH, g_chroma_columns = RK_CANVAS_WIDTH;
static u32 g_rows_from_prev, g_rows_black, g_bridged_pairs;

static int begin_direct_field(u32 source_id)
{
    if (g_field_work < 0) {
        unsigned shared = rk_canvas_reserve(g_shared_canvas, g_canvas_reserved);
        if (!shared) return -1;
        g_field_work = (int)shared - 1;
        g_field_source_id = source_id;
        memset(g_field_written, 0, sizeof(g_field_written));
    }
    return g_field_work;
}

static struct rk_nv12_pixels *direct_field_pixels(unsigned slot)
{
    return &g_shared_canvas->frames[slot].pixels;
}

static void discard_work_field(void)
{
    if (g_field_work >= 0)
        rk_canvas_release_slot(g_canvas_reserved, (unsigned)g_field_work + 1u);
    g_field_work = -1;
    g_field_source_id = 0u;
}

static void drop_prev_field(void)
{
    if (g_field_prev >= 0) rk_canvas_drop_hold(g_canvas_reserved, (unsigned)g_field_prev + 1u);
    g_field_prev = -1;
}

/* A standard change (240 <-> 288 rows) starts a new field with no previous one. */
static void reset_scaled_field(int out_h)
{
    discard_work_field();
    drop_prev_field();
    g_field_height = out_h;
}

static void beam_break_field(void);

/* The NV12 target: runs where the line is decoded (the decode thread with
 * rk_cvbs_decode_async 2). It reads only the line's own view l, never g_demod. */
static int nv12_line_target(const struct rk_cvbs_line *l, u8 **y, u8 **uv)
{
    unsigned row = l->row;
    if ((int)l->out_h != g_field_height) reset_scaled_field((int)l->out_h);
    if (g_field_work >= 0 && l->frames_completed != g_field_source_id) {
        discard_work_field();
        beam_break_field();
    }
    if (row >= l->out_h || row >= sizeof(g_field_written)) return 0;
    int slot = begin_direct_field(l->frames_completed);
    if (slot < 0) return 0;
    struct rk_nv12_pixels *pixels = direct_field_pixels((unsigned)slot);
    *y = pixels->y + row * g_field_width;
    *uv = pixels->uv + (row / 2u) * g_field_width;
    g_field_written[row] = 1u;
    return 1;
}

static int g_canvas_event = -1;
static u32 g_beam_field;
static unsigned g_beam_row;
static u32 g_beam_source_frame;
static int g_beam_growing;
static struct rk_beam_skew g_beam_skew;
static struct rk_beam_rate g_beam_rate;
static u32 g_beam_unlocked_fields;

static void beam_break_field(void)
{
    if (g_beam_growing) {
        st_rel(&g_shared_canvas->beam.invalid_field, g_beam_field);
        g_beam_growing = 0;
    }
}

static void beam_update_camera_rate(const struct rk_cvbs_line *l, unsigned row, unsigned height)
{
    if (row != 24u || !l->hsync_locked || l->missed_hsync || !g_shared_canvas) return;
    if (!l->edge_valid) return;
    uint64_t edge_samp = l->edge_samp;
    int is_pal = (height == 288u);
    double nom_line = (double)l->sample_rate_hz / (is_pal ? 15625.0 : 15734.2657);
    double origin = (double)edge_samp - (double)(l->cur_line + 1) * nom_line;
    u32 field_ns = 0, warm_x100 = 0;
    if (rk_beam_rate_add_field(&g_beam_rate, origin, is_pal, l->sample_rate_hz,
                               &field_ns, &warm_x100)) {
        __atomic_store_n(&g_shared_canvas->beam.field_ns, field_ns, __ATOMIC_RELAXED);
        __atomic_store_n(&g_shared_canvas->beam.warm_ppm_x100, warm_x100, __ATOMIC_RELAXED);
    }
}

/* The chroma row is complete after its second luma row. Publish a zero-copy
 * ready-row watermark descriptor referencing the growing NV12 decode slot directly. */
static void beam_offer_row(const struct rk_cvbs_line *l, unsigned slot_idx,
                           unsigned row, unsigned height, u32 field)
{
    int locked = l->hsync_locked && ldi(&g_stream_synced);
    int enabled = ld_acq(&g_shared_canvas->beam.enabled) != 0u;
    /* Invalidate stale rate evidence on a lasting loss or a change of standard. Ten missed lines at
     * the start of a field are a fade: dropping the rate there cost PhaseLock its front for ~0.5 s.
     * The camera estimator runs independently of the display stripe ring. */
    if (g_beam_enabled && row == 0u && (rk_beam_rate_expired(&g_beam_unlocked_fields, locked) ||
        (g_beam_rate.have_origins && g_beam_rate.is_pal != (height == 288u)))) {
        rk_beam_rate_reset(&g_beam_rate);
        __atomic_store_n(&g_shared_canvas->beam.first_ready_us, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_shared_canvas->beam.field_ns, 0u, __ATOMIC_RELEASE);
    }
    if (g_beam_enabled && locked && (height == 240u || height == 288u))
        beam_update_camera_rate(l, row, height);
    /* Capture phase even before the viewer enables stripe consumption. */
    if (g_beam_enabled && row == RK_BEAM_ROWS - 1u)
        __atomic_store_n(&g_shared_canvas->beam.first_ready_us,
                         locked && !l->missed_hsync ? (u32)now_us() : 0u, __ATOMIC_RELEASE);
    /* Wait for clean camera lock before starting; once enabled, keep streaming through
     * transient static/noise (tinkerglass philosophy: never tear down the display pipeline). */
    if (!g_beam_enabled || !enabled || (!locked && !g_beam_growing && !g_beam_field)) {
        beam_break_field();
        return;
    }
    if (!row) {
        beam_break_field();
        if (++g_beam_field == 0u) g_beam_field++;
        g_beam_row = 0u;
        g_beam_source_frame = field;
        g_beam_growing = 1;
    }
    if (!g_beam_growing) return;
    if (row != g_beam_row || field != g_beam_source_frame || (height != 240u && height != 288u)) {
        beam_break_field();
        return;
    }
    g_beam_row++;
    if (g_beam_row % RK_BEAM_ROWS) return;
    struct rk_beam_stripe *stripe = rk_beam_reserve(&g_shared_canvas->beam);
    if (!stripe) {
        beam_break_field();
        return;
    }
    unsigned first = g_beam_row - RK_BEAM_ROWS;
    stripe->field = g_beam_field;
    stripe->slot = (u16)(slot_idx + 1u);
    stripe->slot_gen = __atomic_load_n(&g_shared_canvas->beam.slot_gen[slot_idx], __ATOMIC_RELAXED);
    stripe->row = (u16)first;
    stripe->end = (u16)g_beam_row;
    stripe->height = (u16)height;
    stripe->vshift = l->vshift;
    stripe->ready_us = now_us();
    uint32_t prev_write = g_shared_canvas->beam.write;
    rk_beam_submit(&g_shared_canvas->beam);
    int field_end = (g_beam_row == height);
    if (field_end) g_beam_growing = 0;
    /* Coalesce eventfd wakeups when the consumer already has unread stripes queued;
     * always signal when transitioning from empty or at field completion. */
    if (prev_write == __atomic_load_n(&g_shared_canvas->beam.read, __ATOMIC_SEQ_CST) || field_end) {
        u64 wake = 1u;
        (void)sys_write(g_canvas_event, &wake, sizeof(wake));
    }
}

/* Publish canonical two-row micro-spans into bounded per-band metadata
 * independently of FIFO order, field boundaries, or VTX sync lock (preserves real static). */
static void jit_offer_row(const struct rk_cvbs_line *l, unsigned slot_idx,
                          unsigned row, unsigned height, u32 field)
{
    if (!g_shared_canvas || (height != 240u && height != 288u) || row >= height) return;
    if (!ld_acq(&g_shared_canvas->jit.enabled)) return;
    /* While locked to a video signal, never overwrite clean panel bands with
     * post-gap or flywheel-drifted lines that lack valid H-sync lock. */
    const int synced = ldi(&g_stream_synced);
    if (synced && (!l->hsync_locked || l->missed_hsync >= 2)) return;
    /* Canonical two-row bands avoid mixed-size overlapping metadata across fields. */
    const uint32_t span = RK_JIT_SPAN_ROWS_MIN;
    unsigned end = row + 1u;
    if ((end % span) != 0u && end != height) return;
    unsigned first = (row / span) * span;
    if (first >= end || !rk_jit_pair_ready(g_field_written, height, first, end)) return;
    unsigned band_idx = first / RK_JIT_SPAN_ROWS_MIN;
    if (band_idx >= RK_JIT_MAX_BANDS) return;

    const u8 *cur_y = direct_field_pixels(slot_idx)->y;
    const u8 *prev_y = (g_field_prev >= 0) ? direct_field_pixels((unsigned)g_field_prev)->y : NULL;
    uint16_t sad = prev_y ? rk_jit_luma_sad(cur_y, prev_y, first, end, g_field_width) : 0u;
    struct rk_jit_band b = {
        .field = field,
        .slot_gen = __atomic_load_n(&g_shared_canvas->beam.slot_gen[slot_idx], __ATOMIC_RELAXED),
        .slot = (u16)(slot_idx + 1u),
        .row = (u16)first,
        .end = (u16)end,
        .height = (u16)height,
        .vshift = (int16_t)l->vshift,
        .luma_sad = sad,
        .locked = (uint8_t)(l->hsync_locked && ldi(&g_stream_synced) ? 1u : 0u),
        .bw20 = g_bw_cur == RK_BW_CODE_20M,
        .pair_only = !rk_jit_rows_ready(g_field_written, height, first, end),
        .ready_us = now_us(),
    };
    rk_jit_band_write(&g_shared_canvas->jit, band_idx, &b);
    if (g_canvas_event >= 0) {
        u64 wake = 1u;
        (void)sys_write(g_canvas_event, &wake, sizeof(wake));
    }
}

/* The line sink, after the decoder wrote the row (same thread as nv12_line_target). */
static void scale_decoded_line(const struct rk_cvbs_line *l)
{
    unsigned row = l->row;
    g_field_vshift = l->vshift;
    if (g_field_work < 0 || row >= l->out_h || row >= sizeof(g_field_written) || !g_field_written[row])
        return;
    beam_offer_row(l, (unsigned)g_field_work, row, l->out_h, l->frames_completed);
    /* A skipped pair normally leaves the old panel strip until the next field.
     * Repair before offering its lower neighbour so no reader sees partial UV. */
    if (g_bw_cur == RK_BW_CODE_20M && (row & 1u) && row >= 5u &&
        l->hsync_locked && l->missed_hsync < 2 && ldi(&g_stream_synced) &&
        rk_canvas_bridge_pair(direct_field_pixels((unsigned)g_field_work),
                              g_field_written, l->out_h, row - 3u, g_field_width)) {
        __atomic_add_fetch(&g_bridged_pairs, 1u, __ATOMIC_RELAXED);
        jit_offer_row(l, (unsigned)g_field_work, row - 2u, l->out_h, l->frames_completed);
    }
    jit_offer_row(l, (unsigned)g_field_work, row, l->out_h, l->frames_completed);
}

/* Fill the rows this field missed (see above), hold the field as the next one's source. */
static int finish_direct_field(unsigned out_h, u32 source_id)
{
    int slot = begin_direct_field(source_id);
    if (slot < 0) return -1;
    struct rk_nv12_pixels *pixels = direct_field_pixels((unsigned)slot);
    const struct rk_nv12_pixels *prev = g_field_prev >= 0 ? direct_field_pixels((unsigned)g_field_prev) : 0;
    unsigned height = out_h;
    if (height > sizeof(g_field_written)) height = sizeof(g_field_written);
    for (unsigned row = 0; row < height; row++) {
        if (g_field_written[row]) continue;
        u8 *y = pixels->y + row * g_field_width;
        if (prev) memcpy(y, prev->y + row * g_field_width, g_field_width);
        else memset(y, 16, g_field_width);
        if (prev) g_rows_from_prev++;
        else g_rows_black++;
        /* the chroma row once, when neither of its luma rows was decoded */
        if ((row & 1u) && !g_field_written[row - 1u]) {
            u8 *uv = pixels->uv + (row / 2u) * g_field_width;
            if (prev) memcpy(uv, prev->uv + (row / 2u) * g_field_width, g_field_width);
            else memset(uv, 128, g_field_width);
        }
    }
    drop_prev_field();
    rk_canvas_hold_slot(g_canvas_reserved, (unsigned)slot + 1u);
    g_field_prev = slot;
    g_field_work = -1;
    return slot;
}

static void bench_count_copy(u64 *counter, u64 bytes)
{
    u64 total = __atomic_load_n(counter, __ATOMIC_RELAXED);
    __atomic_store_n(counter, total + bytes, __ATOMIC_RELAXED);
}

/* ---- threads without libc: clone(2) on a static stack; the child calls fn() and exits */
#define CLONE_THREAD_FLAGS 0x50f00ul   /* VM | FS | FILES | SIGHAND | THREAD | SYSVSEM */
static s64 thread_spawn(void (*fn)(void), void *stack_top)
{
    register u64 x0 __asm__("x0") = CLONE_THREAD_FLAGS;
    register u64 x1 __asm__("x1") = (u64)stack_top;
    register u64 x2 __asm__("x2") = 0, x3 __asm__("x3") = 0, x4 __asm__("x4") = 0;
    register u64 x8 __asm__("x8") = 220;   /* clone */
    register u64 x9 __asm__("x9") = (u64)fn;
    __asm__ volatile("svc #0\n\t"
                     "cbnz x0, 1f\n\t"
                     "blr x9\n\t"
                     "mov x0, #0\n\t"
                     "mov x8, #93\n\t"       /* exit (this thread only) */
                     "svc #0\n"
                     "1:"
                     : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x8), "r"(x9)
                     : "x30", "memory", "cc");
    return (s64)x0;
}
static u8 g_reader_stack[256 * 1024] __attribute__((aligned(16)));
static u8 g_demod_stack[512 * 1024] __attribute__((aligned(16)));
#define DECODE_WORKERS_MAX 4                 /* RK_DECODE_WORKERS_MAX in rk_cvbs_demod.c */
static u8 g_decode_stack[DECODE_WORKERS_MAX][256 * 1024] __attribute__((aligned(16)));
/* #6/#11: scanline decode + scaling on their own threads (rk_cvbs_decode_async). <ipc>/decode_thread
 * = the number of decode workers: 2 by default (docs/NEON-AUDIT.md, "Two decode workers": the
 * fronts of two lines at once, the backs in line order), 1 the single decode thread before, 0 the
 * decode in the demod thread (the old path, for A/B). */
static int g_decode_thread = 2;

/* The receive threads (reader, demod, decode workers) run SCHED_FIFO at this priority; <ipc>/rt_prio
 * sets it, 0 leaves them SCHED_OTHER. Measured 2026-12-13 (PAL, Auto at level ~200): at nice 0
 * dji_media_serve's background-record polling (~0.5 core in bursts every ~3 s) and the GUI took
 * the cores from the decode workers mid-field: 44.9 fields/s, ~5 shed/s, backlog 20-50 ms. At
 * FIFO 1: 50.0 fields/s, 0 shed, backlog ~1 ms. Every one of these threads blocks (futex, USB
 * reap, nanosleep) and the kernel's RT throttling (950 ms / 1 s) bounds a runaway. */
static int g_rt_prio = 1;
static int g_rt_ok;   /* how many receive threads got it (status rt_threads) */
#define SYS_sched_setscheduler 119
static void rt_self(void)
{
    if (g_rt_prio <= 0) return;
    struct { int prio; } sp = { g_rt_prio > 10 ? 10 : g_rt_prio };
    if (sc6(SYS_sched_setscheduler, 0, 1 /* SCHED_FIFO */, (u64)&sp, 0, 0, 0) == 0)
        __atomic_fetch_add(&g_rt_ok, 1, __ATOMIC_RELAXED);
}

static void nap_us(u32 us)
{
    struct timespec ts = { 0, (s64)us * 1000 };
    sc6(SYS_nanosleep, (u64)&ts, 0, 0, 0, 0, 0);
}

/* The word is also the publication counter. FUTEX_WAIT compares it in the
 * kernel, so a publication between checking the queue and sleeping cannot be lost. */
static void notify_worker(u32 *published)
{
    if (g_low_latency_jobs) sc6(SYS_futex, (u64)published, 129 /* WAKE_PRIVATE */, 1, 0, 0, 0);
}

static void wait_worker(u32 *published, u32 seen)
{
    if (!g_low_latency_jobs) { nap_us(250); return; }
    struct timespec timeout = {0, 50000000}; /* periodically check shutdown */
    s64 result = sc6(SYS_futex, (u64)published, 128 /* WAIT_PRIVATE */, seen, (u64)&timeout, 0, 0);
    if (result == -38 || result == -1) nap_us(250); /* ENOSYS or EPERM */
}

static u32 g_demod_signal;
static u32 g_demod_wait_rel;
static u32 g_disp_epoch = 1u;
static struct rk_fm_preview g_preview;

static void wake_demod(void)
{
    __atomic_add_fetch(&g_demod_signal, 1u, __ATOMIC_SEQ_CST);
    notify_worker(&g_demod_signal);
}

/* main thread: stop the reader (it finishes the request on the wire: a cut-off transfer wedges
 * the hook) and wait until it has let go of the USB */
static int stream_pause(void)
{
    sti(&g_stream_want, 0);
    __atomic_add_fetch(&g_disp_epoch, 1u, __ATOMIC_SEQ_CST);
    wake_demod();
    u64 end = now_ms() + 3500u;
    while (ldi(&g_reader_busy) && now_ms() < end) nap_us(1000);
    return ldi(&g_reader_busy) ? -1 : 0;
}

/* ---- receive gain (G3 01.00.1600) ----
 * The O4 search listens with three gains in turn, taken from its gain tables when it opens a
 * receive window; a held search keeps its window and with it the gain it had. So all three
 * entries become the gain we want, and the held search is sent to its state 1, which opens a new
 * window with that gain on the same channel (gapless). Addresses, stock values and the gapless
 * state write as upstream tinkerglass mods/analog/view/radio.c (AGPL-3.0-or-later, Zuim and
 * contributors; NOTICE); the same tables as doc 13's sweep table (2026-12-07). RAM only:
 * go_digital and stop put the stock gains back.
 *
 * The loop runs on the hook's per-block level (FM-S8 info bits 16-23: 8 log2 of the mean |x|^2,
 * 0.376 dB a code, so ~20 log10 of the carrier's amplitude). The thresholds are in
 * rk_smart_gain.h: a change tears a field, and a quad moving close by swings 40 dB. */
#define GAIN_NONE      0x7fff
#define GAIN_MIN       (-40)
#define GAIN_MAX       30
#define GAIN_TABLES    5u
#define GAIN_STATE_G3  0x71248f40u    /* G3 1600 held search's state: 2; 1 opens a new window */
#define GAIN_STATE_N3  0u             /* N3 0900: direct state poke trips L1C assert 0x232/0x2123; re-hold instead */
static const u32 k_gain_addr_g3[GAIN_TABLES] = { 0x71277468u, 0x712775a4u, 0x712776e0u, 0x7127781cu, 0x71277958u };
static const u32 k_gain_addr_n3[GAIN_TABLES] = { 0x7127da2cu, 0x7127db68u, 0x7127dca4u, 0x7127dde0u, 0x7127df1cu };
static const u32 *g_gain_addr = k_gain_addr_g3;
static u32 g_gain_state = GAIN_STATE_G3;
static const u32 k_gain_a = 0x0aec1900u;            /* .. .. g0 g1 (stock -20, 10) */
static const u32 k_gain_b[GAIN_TABLES] = { 0x06121e2du, 0x06121e2du, 0x06121e2du, 0x06121e28u, 0x06121e2du };
static int g_gain_ok;                 /* the tables are this firmware's */
static int g_gain_mode = 1;           /* 1 auto, 0 stock, 2 fixed (g_gain_fixed) */
static int g_gain_fixed;
static int g_gain_want = GAIN_NONE;   /* demod / main thread -> reader */
static int g_gain_now = GAIN_NONE;    /* what the tables hold */
static u32 g_gain_changes, g_gain_fast;
static struct rk_smartagc_window G; /* Same SmartAGC engine as the fast block path. */
static u32 g_gain_level_cdb;          /* last block level, 0.1 dB */

struct gain_msg { struct odji_req q; u32 kv[2u * GAIN_TABLES + 1u][2]; };
static struct gain_msg g_gain_msg;

/* S2 profiler readout (`s2prof 1` or <ipc>/s2prof = 1): once a second the reader sends
 * CMD_PROF_STATS a0=2 between two stream windows. The hook keeps the stream session over that
 * command (it parks on any other), so its cycle counters keep running; status shows the share
 * of the S2 AP clock per stage over the last reading. An older hook parks: each reading then
 * restarts the stream and the counters (s2_valid=0). */
#define CMD_PROF_STATS 21u
struct rk_prof_v2 {
    u32 version, flags, usb_drops, overlap_blocks, missed_halves, guard_samples, max_backlog_bytes, cpt;
    u64 inv, demod, clean, usb, wait;
};
_Static_assert(sizeof(struct rk_prof_v2) == 72u, "hook v2 profiler layout");
static int g_s2prof_on;                  /* main thread */
static int g_s2prof_want;                /* main -> reader: read once between two windows */
static struct rk_prof_v2 g_s2prof_snap;  /* reader -> main, published by g_s2prof_seq */
static u64 g_s2prof_us;
static u32 g_s2prof_seq;
static u32 g_s2prof_err;

/* The writes for gain db (GAIN_NONE: stock); open: also open a new window (search held). */
static u32 gain_msg_fill(struct gain_msg *m, int db, int open)
{
    u32 n = 0, g = (u32)(u8)(s8)db;
    for (u32 i = 0; i < GAIN_TABLES; i++) {
        int stock = db == GAIN_NONE;
        m->kv[n][0] = g_gain_addr[i];
        m->kv[n++][1] = stock ? k_gain_a : (k_gain_a & 0xffffu) | g << 16 | g << 24;
        m->kv[n][0] = g_gain_addr[i] + 4u;
        m->kv[n++][1] = stock ? k_gain_b[i] : (k_gain_b[i] & ~0xffu) | g;
    }
    if (open && g_gain_state) { m->kv[n][0] = g_gain_state; m->kv[n++][1] = 1u; }
    m->q = (struct odji_req){ ODJI_MAGIC, CMD_W32_BATCH, n, 0, 0, 0 };
    return n;
}

static int gain_clamp(int db) { return db < GAIN_MIN ? GAIN_MIN : db > GAIN_MAX ? GAIN_MAX : db; }

/* One block's level (code) and real ADC clip probe count (clip_cnt) for ns samples received
 * at gain `now`: the gain to want next. */
static int gain_frame(u32 code, u32 ns, int now, u32 clip_cnt)
{
    if (now == GAIN_NONE || !ns) return now;
    int to = rk_smartagc_window_update(&G, ns, code, clip_cnt, now,
                                        GAIN_MIN, GAIN_MAX, g_sample_hz);
    if (to < now && (code >= RK_SG_HARD || clip_cnt >= RK_SG_CLIP_HARD))
        g_gain_fast++;
    return to;
}

/* The N3's gain, where every change needs a new window and a fresh start of the stream (~0.6 s
 * without picture). FM keeps its picture over a wide range of levels, so only a signal at the
 * limit for 20 ms, or a second of one 14 dB under the aim, is worth that; then in one step. */
#define GAIN_RARE_LOW    120u
#define GAIN_RARE_HIGH_N (g_sample_hz / 50u)
#define GAIN_RARE_LOW_N  g_sample_hz
static u32 g_rare_high, g_rare_low;
static int gain_frame_rare(u32 code, u32 ns, int now, u32 clip_cnt)
{
    const int high = code >= RK_SG_HARD || clip_cnt >= RK_SG_CLIP_HARD;
    g_rare_high = high ? rk_smartgain_add_sat(g_rare_high, ns) : 0u;
    g_rare_low = !high && code < GAIN_RARE_LOW ? rk_smartgain_add_sat(g_rare_low, ns) : 0u;
    int to = now;
    if (g_rare_high >= GAIN_RARE_HIGH_N) to = now - 12;
    else if (g_rare_low >= GAIN_RARE_LOW_N) to = now + (int)((RK_SG_AIM - code) * 376u / 1000u);
    else return now;
    g_rare_high = g_rare_low = 0u;
    return to < GAIN_MIN ? GAIN_MIN : to > GAIN_MAX ? GAIN_MAX : to;
}

static void gain_reset_loop(void) { g_rare_high = g_rare_low = 0u; rk_smartagc_window_init(&G); }

/* Main thread, idle (no stream): are these the tables we know (G3 1600 or N3 0900)? */
static int gain_check_set(const u32 *addrs)
{
    struct odji_rsp rsp;
    for (u32 i = 0; i < GAIN_TABLES; i++) {
        u32 w[2] = { 0, 0 };
        if (s2_cmd(CMD_R32, addrs[i], 2, 0, 0, NULL, 0, &rsp, w, sizeof(w), 1000) != 0 || rsp.status)
            return 0;
        if ((w[0] & 0xffffu) != (k_gain_a & 0xffffu) || (w[1] & ~0xffu) != (k_gain_b[i] & ~0xffu)) return 0;
    }
    return 1;
}

static int gain_check(void)
{
    if (gain_check_set(k_gain_addr_g3)) {
        g_gain_addr = k_gain_addr_g3;
        g_gain_state = GAIN_STATE_G3;
        return 1;
    }
    if (gain_check_set(k_gain_addr_n3)) {
        g_gain_addr = k_gain_addr_n3;
        g_gain_state = GAIN_STATE_N3;
        return 1;
    }
    return 0;
}

/* Main thread, idle: write gain db now (GAIN_NONE: stock). */
static int gain_write_idle(int db)
{
    if (!g_gain_ok) return -1;
    struct gain_msg m;
    u32 n = gain_msg_fill(&m, db, ldi(&g_search_held));
    struct odji_rsp rsp;
    if (s2_cmd(CMD_W32_BATCH, n, 0, 0, 0, m.kv, n * 8u, &rsp, NULL, 0, 1000) != 0 || rsp.status != n) return -1;
    sti(&g_gain_now, db);
    return 0;
}

/* The gain to start a stream with. */
static int gain_initial(void)
{
    if (!g_gain_ok || g_gain_mode == 0) return GAIN_NONE;
    if (g_gain_mode == 2) return gain_clamp(g_gain_fixed);
    /* N3 (!g_gain_state): start at +20 dB so empty channels stay above the 1-LSB IQ8X4
     * noise floor (avoiding layout-probe repeated-record rejects) and distant VTXs start
     * near optimal SNR; the loop turns down at once if a close VTX clips. */
    return !g_gain_state ? GAIN_MAX : 0;
}

static int cap_send_stream_request(void)
{
    u32 modes = ld_acq(&g_stream_modes);
    struct odji_req req = { ODJI_MAGIC, CMD_IQ_STREAM_BLK, 3u, RK_FMT_FM_S8,
                            g_usb_window_blocks * rk_fm_block_bytes(modes),
                            1u | RK_FM_AUTO_LAYOUT_FLAG | RK_FM_IQ8X4_FLAG | modes };
    if (g_fast_gain_cfg && ldi(&g_fast_gain_cap) && ldi(&g_search_held) &&
        (g_gain_ok ? g_gain_mode == 1 : 1))
        req.a3 |= RK_FM_FAST_GAIN_FLAG;
    sti(&g_fg_requested, (req.a3 & RK_FM_FAST_GAIN_FLAG) != 0u);
    g_cap_request = req;
    g_cap_out = (struct usbdevfs_urb){ .type = USBDEVFS_URB_TYPE_BULK, .endpoint = EP_OUT,
                                      .buffer = &g_cap_request, .buffer_length = sizeof(req) };
    s64 r = sys_ioctl(g_usb, USBDEVFS_SUBMITURB, &g_cap_out);
    if (r < 0) { cap_log("submit stream request", r); return -1; }
    g_cap_out_busy = 1;
    return 0;
}

/* A completion can end mid-header or contain bytes from the next response. Retain its
 * cursor until all bytes have been consumed, then immediately return its buffer to USB. */
struct cap_reader { struct usbdevfs_urb *in; u32 offset; };

static struct usbdevfs_urb *cap_reap_in(u64 deadline)
{
    for (;;) {
        struct usbdevfs_urb *u;
        if (cap_reap_one(deadline, &u) != 1) return NULL;
        if (u == &g_cap_out) {
            if (u->status || u->actual_length != u->buffer_length) return NULL;
            continue;
        }
        if (u->status || u->actual_length < 0 || u->actual_length > u->buffer_length) {
            cap_log("stream: IN completion", u->status);
            return NULL;
        }
        return u;
    }
}

static int cap_read_exact(struct cap_reader *reader, void *buffer, u32 left, u64 deadline)
{
    u8 *dst = buffer;
    while (left) {
        if (!reader->in) {
            struct usbdevfs_urb *u = cap_reap_in(deadline);
            if (!u) return -1;
            reader->in = u;
            reader->offset = 0;
        }
        struct usbdevfs_urb *u = reader->in;
        u32 available = (u32)u->actual_length - reader->offset;
        u32 take = available < left ? available : left;
        memcpy(dst, (const u8 *)u->buffer + reader->offset, take);
        dst += take;
        left -= take;
        reader->offset += take;
        if (reader->offset == (u32)u->actual_length) {
            reader->in = 0;
            if (cap_submit((u32)(u - g_urb)) != 0) return -1;
        }
        if (!take && now_ms() >= deadline) return -1;
    }
    return 0;
}

/* Reader results: 0 complete, -1 transport error, 1 refused. */
static int stream_request(struct cap_reader *reader, u32 req_no, int *next)
{
    struct odji_rsp hdr;
    /* At most 256 blocks (~546 ms nominal). Even with one prefetched response,
     * both reads have a deadline before the park handshake: two seconds, as a QuadFusion
     * start aligns the antennas and holds the search again in a fresh window (up to ~0.64 s)
     * before its layout probe. */
    u64 deadline = now_ms() + 2000u;
    *next = 0;
    if (cap_read_exact(reader, &hdr, sizeof(hdr), deadline) < 0) return -1;
    if (hdr.magic != ODJI_MAGIC || hdr.cmd != CMD_IQ_STREAM_BLK) {
        cap_log("stream: bad header cmd", hdr.cmd);
        return -1;
    }
    const u32 bytes = rk_fm_block_bytes(ld_acq(&g_stream_modes));
    if (hdr.status || hdr.len != g_usb_window_blocks * bytes) {
        if (hdr.status && hdr.len == sizeof(g_quad_dbg)) {
            /* an IQ8X4 refusal with the hook's DMA probe detail (debug, 2026-12-12) */
            if (cap_read_exact(reader, g_quad_dbg, sizeof(g_quad_dbg), deadline) < 0) return -1;
            sti(&g_quad_dbg_have, 1);
        } else if (hdr.len) return -1;
        /* retried once a second: log a refusal only when its reason changes */
        if (ld_acq(&g_stream_reject) != hdr.status) cap_log("CP Fusion stream status", hdr.status);
        st_rel(&g_stream_reject, hdr.status);
        return 1;
    }
    if (ld_acq(&g_stream_reject)) st_rel(&g_stream_reject, 0);   /* streaming: no refusal to show */

    int wrong_format = 0;
    for (u32 at = 0; at < hdr.len; at += bytes) {
        /* Keep the same prefetch lead as the baseline even in a longer window.
         * Stop requests arriving before that point only drain the current response. */
        if (hdr.len - at <= SB_DEFAULT_BLOCKS * bytes && ldi(&g_gain_want) == ldi(&g_gain_now) &&
            !ldi(&g_gain_reopen) && !ldi(&g_s2prof_want) && !*next && !g_cap_out_busy && !wrong_format && !g_quit && ldi(&g_stream_want)) {
            if (cap_send_stream_request() < 0) return -1;
            *next = 1;
            st_rel(&g_usb_prefetches, ld_acq(&g_usb_prefetches) + 1u);
        }
        cap_reclaim();
        u32 w = g_sw;
        int save = !wrong_format && w - ld_acq(&g_sr) < SB_N && g_free_n > 0u;
        u8 *slot = NULL;
        u8 slot_idx = 0;
        int zero_copy = 0;
        /* Zero-copy fast path: when no partial URB is buffered and the next IN URB delivers
         * one complete FM block, either swap its slot straight into the FM ring (save) or
         * inspect and re-submit its own slot on drop (!save) with zero memcpy. */
        if (!reader->in) {
            struct usbdevfs_urb *u = cap_reap_in(deadline);
            if (!u) {
                cap_log("stream: incomplete payload at", at);
                return -1;
            }
            if (u->actual_length == (s32)bytes) {
                u32 ui = (u32)(u - g_urb);
                if (save) {
                    slot_idx = g_urb_slot[ui];
                    slot = g_sring[slot_idx];
                    g_urb_slot[ui] = g_free_stack[--g_free_n];
                    if (cap_submit(ui) != 0) {
                        g_free_stack[g_free_n++] = slot_idx;
                        return -1;
                    }
                    zero_copy = 1;
                } else {
                    const u32 *dh = (const u32 *)(const void *)g_sring[g_urb_slot[ui]];
                    int bad = dh[0] != SB_MAGIC || dh[6] > bytes - SB_HDR;
                    int wf = (dh[7] & 0xffu) != RK_FMT_FM_S8;
                    u32 dns = dh[6];
                    if (cap_submit(ui) != 0) return -1;
                    if (bad) return -1;
                    count_work(&g_rx_blocks, 1u);
                    if (!dns) count_work(&g_rx_empty, 1u);
                    if (wf) wrong_format = 1;
                    if (!wrong_format) count_work(&st_drops, 1u);
                    continue;
                }
            } else {
                reader->in = u;
                reader->offset = 0;
            }
        }
        if (!zero_copy) {
            if (save) {
                slot_idx = g_free_stack[--g_free_n];
                slot = g_sring[slot_idx];
            } else {
                slot = g_sscratch;
            }
            if (cap_read_exact(reader, slot, bytes, deadline) < 0) {
                if (save) g_free_stack[g_free_n++] = slot_idx;
                cap_log("stream: incomplete payload at", at);
                return -1;
            }
            if (g_bench) bench_count_copy(&g_usb_copy_bytes, bytes);
        }
        const u32 *h = (const u32 *)(const void *)slot;
        int valid_magic = h[0] == SB_MAGIC;
        u32 ns = h[6], info = h[7];
        if (!valid_magic || ns > bytes - SB_HDR) {
            if (save) g_free_stack[g_free_n++] = slot_idx;
            return -1;
        }
        count_work(&g_rx_blocks, 1u);
        if (!ns) count_work(&g_rx_empty, 1u);
        if ((info & 0xffu) != RK_FMT_FM_S8) wrong_format = 1;
        if (wrong_format) {
            if (save) g_free_stack[g_free_n++] = slot_idx;
            continue;
        }
        if (g_bench && ns && ((info >> 8) & 0xffu) == 1u) {
            u64 samples = __atomic_load_n(&g_bench_usb_samples, __ATOMIC_RELAXED);
            __atomic_store_n(&g_bench_usb_samples, samples + ns, __ATOMIC_RELAXED);
            bench_count_meter(h[1], info);
        }
        u64 received = save || g_bench ? now_us() : 0u;
        if (g_bench) {
            unsigned boundary = at == 0u;
            if (g_usb_last_block_us) {
                u64 spacing = received - g_usb_last_block_us;
                bench_count_copy(&g_usb_spacing[boundary].intervals, 1u);
                bench_count_copy(&g_usb_spacing[boundary].sum_us, spacing);
                if (spacing > __atomic_load_n(&g_usb_spacing[boundary].max_us, __ATOMIC_RELAXED))
                    __atomic_store_n(&g_usb_spacing[boundary].max_us, spacing, __ATOMIC_RELAXED);
            }
            g_usb_last_block_us = received;
        }
        if (received) {
            if (g_rx_last_us) {
                u64 gap = received - g_rx_last_us;
                if (gap > 3000u) __atomic_add_fetch(&g_rx_gap3, 1u, __ATOMIC_RELAXED);
                max_u32(&g_rx_gap_max_us, gap);
            }
            g_rx_last_us = received;
        }
        if (save) {
            g_sring_idx[w % SB_N] = slot_idx;
            g_sreq[w % SB_N] = req_no;
            g_sring_rx_us[w % SB_N] = received;
            st_rel(&g_sw, w + 1u);
            wake_demod();
        } else {
            count_work(&st_drops, 1u);
        }
    }
    st_rel(&g_usb_windows, ld_acq(&g_usb_windows) + 1u);
    return wrong_format ? 1 : 0;
}

static void reader_main(void)
{
    u32 req_no = 0;
    rt_self();
    while (!g_quit) {
        if (!ldi(&g_stream_want) || g_usb < 0) { sti(&g_reader_busy, 0); nap_us(2000); continue; }
        sti(&g_reader_busy, 1);
        if (!ldi(&g_stream_want)) { sti(&g_reader_busy, 0); continue; }
        int r = 0, next = 0;
        cap_pool_init();
        cap_reclaim();
        for (u32 i = 0; i < CAP_URBS; i++) {
            if (cap_submit(i) == 0) continue;
            r = -1;
            break;
        }
        if (!r && !g_quit && ldi(&g_stream_want)) {
            r = cap_send_stream_request();
            next = r == 0;
        }
        struct cap_reader reader = {0};
        g_usb_last_block_us = 0u;
        while (next && r >= 0) {
            r = stream_request(&reader, ++req_no, &next);
            if (r == 1) {
                if (ld_acq(&g_stream_reject) == RK_FM_STATUS_RATE) {
                    st_rel(&g_sampling_fallback, 1u);
                    sti(&g_stream_want, 0);
                } else if ((ld_acq(&g_stream_reject) & 0xff0000ffu) == RK_FM_STATUS_LAYOUT) {
                    /* the probe found no usable IQ8X4 window (silent antennas, no signal yet,
                     * DMA not running): keep the hook and the session, try again in a second */
                    st_rel(&g_quad_retries, ld_acq(&g_quad_retries) + 1u);
                    __atomic_store_n(&g_quad_retry_at, now_ms() + 1000u, __ATOMIC_RELEASE);
                    sti(&g_stream_want, 0);
                    if (ld_acq(&g_quad_retries) == 1u) out_str("CP Fusion: probe refused the window; retrying every second\n");
                } else {
                    sti(&g_quad_failed, 1);
                    sti(&g_stream_ok, 0);
                    sti(&g_stream_want, 0);
                    out_str("CP Fusion stream rejected; receiver stopped\n");
                }
            }
            /* A stop can race the prefetch. Read the one queued response before releasing USB. */
            if (r == 0 && !next && !g_quit && ldi(&g_stream_want) && !g_cap_out_busy &&
                (ldi(&g_gain_want) != ldi(&g_gain_now) || ldi(&g_gain_reopen))) {
                /* between two windows: the gain, then the next window (no prefetch was sent) */
                int want = ldi(&g_gain_want);
                u32 n = gain_msg_fill(&g_gain_msg, want, ldi(&g_search_held));
                /* the G3's stream runs on over the write, always */
                if (g_gain_state) g_gain_msg.q.a1 = RK_W32_KEEP_STREAM;
                sti(&g_gain_reopen, 0);
                g_cap_out = (struct usbdevfs_urb){ .type = USBDEVFS_URB_TYPE_BULK, .endpoint = EP_OUT,
                                                  .buffer = &g_gain_msg,
                                                  .buffer_length = (int)(sizeof(g_gain_msg.q) + n * 8u) };
                struct odji_rsp grsp;
                if (sys_ioctl(g_usb, USBDEVFS_SUBMITURB, &g_cap_out) < 0) { r = -1; break; }
                g_cap_out_busy = 1;
                if (cap_read_exact(&reader, &grsp, sizeof(grsp), now_ms() + 1000u) < 0 ||
                    grsp.magic != ODJI_MAGIC || grsp.cmd != CMD_W32_BATCH || grsp.status != n || grsp.len) {
                    cap_log("gain: write failed", grsp.status);
                    r = -1;
                    break;
                }
                sti(&g_gain_now, want);
                st_rel(&g_gain_changes, g_gain_changes + 1u);
                /* N3: the write parked the stream, and the start of the next one releases the
                 * search and holds it again in a fresh window, which takes the new table */
                if (cap_send_stream_request() < 0) { r = -1; break; }
                next = 1;
            }
            if (r == 0 && !next && !g_quit && ldi(&g_stream_want) && !g_cap_out_busy &&
                ldi(&g_s2prof_want)) {
                /* between two windows: the S2 profile, then the next window */
                static struct odji_req preq;
                static u8 pbuf[256];
                preq = (struct odji_req){ ODJI_MAGIC, CMD_PROF_STATS, 2u, 0, 0, 0 };
                g_cap_out = (struct usbdevfs_urb){ .type = USBDEVFS_URB_TYPE_BULK, .endpoint = EP_OUT,
                                                  .buffer = &preq, .buffer_length = (int)sizeof(preq) };
                struct odji_rsp prsp = {0};
                if (sys_ioctl(g_usb, USBDEVFS_SUBMITURB, &g_cap_out) < 0) { r = -1; break; }
                g_cap_out_busy = 1;
                int hr = cap_read_exact(&reader, &prsp, sizeof(prsp), now_ms() + 1000u);
                if (hr < 0 ||
                    prsp.magic != ODJI_MAGIC || prsp.cmd != CMD_PROF_STATS || prsp.len > sizeof(pbuf) ||
                    (prsp.len && cap_read_exact(&reader, pbuf, prsp.len, now_ms() + 1000u) < 0)) {
                    /* which step: header read (hr), then what came instead of the answer */
                    cap_log("s2prof: read failed hr", hr);
                    cap_log("s2prof: magic", (s64)prsp.magic);
                    cap_log("s2prof: cmd", (s64)prsp.cmd);
                    cap_log("s2prof: len", (s64)prsp.len);
                    r = -1;
                    break;
                }
                if (!prsp.status && prsp.len == sizeof(g_s2prof_snap)) {
                    memcpy(&g_s2prof_snap, pbuf, sizeof(g_s2prof_snap));
                    g_s2prof_us = now_us();
                    st_rel(&g_s2prof_seq, ld_acq(&g_s2prof_seq) + 1u);
                } else {
                    st_rel(&g_s2prof_err, ld_acq(&g_s2prof_err) + 1u);
                }
                sti(&g_s2prof_want, 0);
                if (cap_send_stream_request() < 0) { r = -1; break; }
                next = 1;
            }
        }
        cap_cancel_all();
        if (r < 0) {
            count_work(&st_req_err, 1u);
            sti(&g_stream_want, 0);
            usb_close();   /* usb_open drains any incomplete stream before sending control commands */
        }
        sti(&g_reader_busy, 0);
    }
    sti(&g_reader_busy, 0);
}

static u32 g_fusion_weights;

static void agc_block(const u32 *h)
{
    static const u32 reopen_us[RK_FG_REOPENS] = { RK_FG_GRACE_US, 2000000u, 8000000u };
    static u32 seq, session, off_us, slow_us = RK_FG_GRACE_US, reopens, on_us;
    static int was_fg;
    u32 info = h[7];
    st_rel(&g_fusion_weights, h[4]);
    u32 lv = (info >> 16) & 0xffu, gn = info >> 25;
    st_rel(&g_lvl, lv | (gn << 8) | ((++seq & 0xffffu) << 16));
    g_gain_level_cdb = (lv * 3760u + 500u) / 1000u;
    u32 clip_cnt = (h[5] >> 16) & 0xffu;
    u32 fg = h[5] >> 24;
    int fg_on = (fg & 0x80u) != 0u;
    sti(&g_fg_active, fg_on);
    sti(&g_fg_why, fg_on ? 0 : (int)fg);
    if (session != ld_acq(&g_fg_session)) {
        session = ld_acq(&g_fg_session);
        off_us = reopens = 0u;
        slow_us = RK_FG_GRACE_US;
    }
    if (fg_on && !was_fg) {
        /* One SmartAGC owner at a time: fast telemetry confirms the block controller. */
        gain_reset_loop();
        was_fg = 1;
        g_fg_handoffs++;
    }
    if (fg_on) {                  /* the hook owns the gain: cancel stale auto SW writes, keep manual/stock */
        off_us = 0u;
        slow_us = RK_FG_GRACE_US;
        on_us = rk_smartgain_add_sat(on_us, (u32)((u64)h[6] * 1000000u / g_sample_hz));
        if (on_us >= 10000000u) reopens = 0u;    /* 10 s of it: a later loss is a new one */
        if (g_gain_mode == 1) sti(&g_gain_reopen, 0);
        int now = ldi(&g_gain_now);
        if (g_gain_mode == 1 && now != GAIN_NONE && ldi(&g_gain_want) != now) sti(&g_gain_want, now);
        sti(&g_fg_db, (int)(fg & 0x7fu) - 64);
        g_fg_blocks++;
        return;
    }
    on_us = 0u;
    if (g_gain_mode != 1 || ldi(&g_gain_reopen)) return;
    if (ldi(&g_fg_requested)) {
        /* The hook should own the gain. It looks again at every request, so a block or a few
         * without it are not an ownership transfer: do not let the slow-window controller
         * contend. Then another window; with the amplifier off, at the gain a stream starts with. */
        off_us = rk_smartgain_add_sat(off_us, (u32)((u64)h[6] * 1000000u / g_sample_hz));
        if (g_gain_ok && g_gain_state && reopens < RK_FG_REOPENS && off_us >= reopen_us[reopens]) {
            reopens++;
            g_fg_reopens++;
            slow_us = off_us + RK_FG_GRACE_US;
            gain_reset_loop();
            if (fg == RK_FG_WHY_AMP) sti(&g_gain_want, gain_initial());
            sti(&g_gain_reopen, 1);
            return;
        }
        if (off_us < slow_us) return;
    }
    if (was_fg) {
        gain_reset_loop();
        was_fg = 0;
        g_fg_handoffs++;
        g_fg_watchdog++;
    }
    int now = ldi(&g_gain_now);
    if (now != GAIN_NONE && ldi(&g_gain_want) == now) {
        int to = g_gain_state ? gain_frame(lv, h[6], now, clip_cnt)
                              : gain_frame_rare(lv, h[6], now, clip_cnt);
        if (to != now) sti(&g_gain_want, to);
    }
}

static int g_wake_fd[2] = { -1, -1 };

static void wake_main_loop(void)
{
    if (g_wake_fd[1] >= 0) {
        u8 b = 1u;
        (void)sys_write(g_wake_fd[1], &b, 1);
    }
}

static u32 g_canvas_seq;
static u32 g_disp_direct_seq;
static struct rk_canvas_pub_state g_canvas_pub = { .epoch = 1u };

static void canvas_pub_lock(void)
{
    u32 expected = 0u;
    if (__atomic_compare_exchange_n(&g_canvas_pub.lock, &expected, 1u, 0,
                                    __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
        return;
    do {
        if (expected == 2u ||
            __atomic_compare_exchange_n(&g_canvas_pub.lock, &expected, 2u, 0,
                                          __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
            struct timespec ts = { 0, 50000000 };
            s64 r = sc6(SYS_futex, (u64)&g_canvas_pub.lock, 128 /* WAIT_PRIVATE */, 2u, (u64)&ts, 0, 0);
            if (r == -38 || r == -1) nap_us(50);
        }
        expected = 0u;
    } while (!__atomic_compare_exchange_n(&g_canvas_pub.lock, &expected, 2u, 0,
                                          __ATOMIC_ACQUIRE, __ATOMIC_RELAXED));
}

static void canvas_pub_unlock(void)
{
    if (__atomic_exchange_n(&g_canvas_pub.lock, 0u, __ATOMIC_RELEASE) != 1u)
        sc6(SYS_futex, (u64)&g_canvas_pub.lock, 129 /* WAKE_PRIVATE */, 1, 0, 0, 0);
}

static void canvas_pub_snapshot(u32 *epoch_out, u32 *seq_out)
{
    canvas_pub_lock();
    *epoch_out = __atomic_load_n(&g_disp_epoch, __ATOMIC_SEQ_CST);
    *seq_out = g_canvas_pub.have_live ? g_canvas_pub.seq : 0u;
    canvas_pub_unlock();
}

static int canvas_publish_monotonic(u32 slot, u32 epoch, u32 seq,
                                    int expected_seq_valid, u32 expected_seq)
{
    int ok = 0;
    canvas_pub_lock();
    if (rk_canvas_can_publish(&g_canvas_pub, epoch, seq, expected_seq_valid, expected_seq)) {
        rk_canvas_pub_commit(&g_canvas_pub, epoch, seq);
        rk_canvas_publish(g_shared_canvas, slot);
        ok = 1;
    }
    canvas_pub_unlock();
    return ok;
}

/* A field is complete and every one of its lines decoded: hand it to the display. Runs where
 * the sink runs (the decode thread with async field ends, else the sync thread after the drain).
 * In shared-canvas viewer mode, publishes directly to shared->front and signals g_canvas_event
 * without an extra pipe wakeup + nice-0 main-thread hop. */
static void field_done(u32 frames_completed, unsigned out_h, int rendered, u64 rx_us)
{
    u32 line_field_id = frames_completed - 1u;
    if (g_beam_growing && line_field_id != g_beam_source_frame) beam_break_field();
    if (!rendered) {
        if (g_field_work >= 0 && g_field_source_id == line_field_id) {
            discard_work_field();
            beam_break_field();
        }
        count_work(&st_shed, 1u);   /* field completed but was not decoded: keep the last full field */
        return;
    }
    count_work(&st_fields, 1u);
    if (g_field_height != (int)out_h) reset_scaled_field((int)out_h);
    if (g_field_work >= 0 && g_field_source_id != line_field_id) {
        discard_work_field();
        beam_break_field();
    }
    /* An empty flywheel field would be entirely black or copied from the
     * previous field. Leave room for the live FM preview instead. */
    if (g_field_work < 0) return;
    int nx = finish_direct_field(out_h, line_field_id);
    if (nx >= 0) {
        u32 seq = ld_acq(&g_disp_seq) + 1u;
        if (!seq) seq = 1u;
        g_disp_slot_seq[nx] = seq;
        g_disp_slot_height[nx] = out_h;
        g_disp_slot_vshift[nx] = g_field_vshift;
        g_disp_rx_us[nx] = rx_us;
        u32 epoch = __atomic_load_n(&g_disp_epoch, __ATOMIC_SEQ_CST);
        int synced = ldi(&g_stream_synced);
        if (g_canvas_viewer && g_shared_canvas && __atomic_load_n(&S.live, __ATOMIC_RELAXED) &&
            __atomic_load_n(&S.mode, __ATOMIC_RELAXED) == MODE_ANALOG) {
            u32 slot = (u32)nx + 1u;
            u32 source = synced ? seq : 0u;
            struct rk_canvas_header *header = &g_shared_canvas->frames[nx].hdr;
            header->magic = RK_NV12_MAGIC;
            header->w = g_field_width;
            header->h = out_h;
            header->seq = __atomic_add_fetch(&g_canvas_seq, 1u, __ATOMIC_RELAXED);
            header->mode = MODE_ANALOG;
            header->freq_mhz = __atomic_load_n(&S.freq_mhz, __ATOMIC_RELAXED);
            header->signal_db = __atomic_load_n(&S.dbm, __ATOMIC_RELAXED);
            header->ant_sel = __atomic_load_n(&S.ant, __ATOMIC_RELAXED) + 1u;
            header->hsync_score = synced ? 100u : 0u;
            header->published_ms = now_ms();
            header->reserved[RK_CANVAS_FIELD_SEQ] = source;
            header->reserved[RK_CANVAS_FIELD_META] = RK_CANVAS_FIELD_TAG;
            header->reserved[RK_CANVAS_PQ] = rk_canvas_pq(rk_cvbs_picture(), rk_cvbs_pq_level(), g_field_vshift);
            if (g_bw_cur == RK_BW_CODE_20M) header->reserved[RK_CANVAS_PQ] |= RK_CANVAS_PQ_BW20;
            rk_canvas_set_rx_us(header, (g_bench && synced) ? rx_us : 0u);
            if (canvas_publish_monotonic(slot, epoch, seq, 0, 0u)) {
                u64 wake = 1u;
                (void)sys_write(g_canvas_event, &wake, sizeof(wake));
                st_rel(&g_disp_direct_seq, seq);
            }
            rk_canvas_release_slot(g_canvas_reserved, slot);
            st_rel(&g_disp_seq, seq);
            return;
        }
        unsigned old = __atomic_exchange_n(&g_canvas_ready, (unsigned)nx + 1u, __ATOMIC_SEQ_CST);
        rk_canvas_release_slot(g_canvas_reserved, old);
        st_rel(&g_disp_seq, seq);
        wake_main_loop();
    } else {
        count_work(&g_canvas_no_slot, 1u);
    }
}

static void field_end_async(const struct rk_cvbs_field_end *f)
{
    field_done(f->frames_completed, f->out_h, f->rendered, f->tag);
}

/* After a run of the sync stage: count it. Without async field ends, f > 0 means the run drained
 * the decode thread, and the finished field goes to the display here. */
static void demod_publish(int f, u32 blocks, u64 rx_us)
{
    count_work(&st_blocks, blocks);
    if (f > 0 && !rk_cvbs_field_async()) {
        if (!rk_cvbs_last_rendered())
            for (int i = 0; i < f; i++) field_done(g_demod.frames_completed, (unsigned)g_demod.out_h, 0, rx_us);
        else
            field_done(g_demod.frames_completed, (unsigned)g_demod.out_h, 1, rx_us);
    }
    int synced = rk_cvbs_sync_current();
    sti(&g_stream_synced, synced);
}

/* How much later than the promptest block of the last seconds a block arrived. PhaseLock's lead
 * covers the worst of this in every field, so it is delay on the screen: the Sparrow2 waiting a
 * tick for its other tasks, USB scheduling, the reader's wakeup. */
static void usb_late_add(u64 first_sample, u64 rx_us, int restart)
{
    static s64 best, next;
    static u32 n;
    const s64 d = (s64)rx_us - (s64)(first_sample * 25u / (g_sample_hz / 40000u));
    if (restart || !n) { best = next = d; n = 0u; }
    if (d < best) best = d;
    if (d < next) next = d;
    __atomic_add_fetch(&g_usb_late_hist[rk_stage_hist_bin((u64)(d - best))], 1u, __ATOMIC_RELAXED);
    if (++n >= 4096u) { best = next; next = d; n = 1u; }   /* ~2 s: follow the two clocks' drift */
}

/* demod thread (Phase C3, the only path since C4): no prep thread and no job queue. It reads
 * g_sring itself, block by block (restarts, known gaps, the RX-away fence, AGC and beam-skew
 * bookkeeping), and feeds each block to the decoder where it lies (rk_cvbs_feed). The decoder
 * reads the lines' bytes from the ring slots, so a slot goes back to the reader (g_sr) only once
 * the decoder has released it: g_sr trails this thread's cursor by the line in progress and the
 * queued lines. When the stream stops and everything is consumed, the line in progress is ended
 * (rk_cvbs_feed_flush) so every slot returns. */
#define FEED_FIFO 64u                      /* > SB_N: one entry per fed, unreleased block */
static u32 g_feed_slot[FEED_FIFO];         /* ring index of fed block k (k % FEED_FIFO) */

static void direct_release(u32 fed, u32 rd)
{
    u32 rel = rk_cvbs_feed_released();
    u32 to = rel == fed ? rd : g_feed_slot[rel % FEED_FIFO];
    u32 sr = g_sr;
    if (to != sr && to - sr <= SB_N) st_rel(&g_sr, to);
}

/* `record <MB>` (1..64): the next MB of the FM_S8 stream as the demod thread takes it, for
 * replaying it through the decoder on a PC (python -m raven_analog.fmrec). The file
 * <ipc>/rec.fmrec holds records [u64 abs sample index][u32 n][u32 info] + n FM_S8 bytes, in the
 * order the decoder was fed, also the blocks it skipped as "away".
 * Allocation (mmap) and file finalization (write_file_atomic + munmap) stay off demod_main:
 * main thread arms a preallocated bounded buffer, demod_main only copies into it and hands it back. */
#define REC_MAX_MB 64u
enum { REC_IDLE = 0, REC_ARMED = 1, REC_DONE = 2 };
static u32 g_rec_state;
static u8 *g_rec_buf;
static u32 g_rec_len, g_rec_cap;

static void rec_arm(u32 want)
{
    if (!want || ld_acq(&g_rec_state) != REC_IDLE) return;
    s64 a = sc6(SYS_mmap, 0, want, 3, 0x22, (u64)-1, 0);
    if (a <= 0) return;
    g_rec_buf = (u8 *)(uintptr_t)a;
    g_rec_cap = want;
    g_rec_len = 0;
    st_rel(&g_rec_state, REC_ARMED);
}

static void rec_service(void)
{
    if (ld_acq(&g_rec_state) != REC_DONE) return;
    if (g_rec_buf && g_rec_len) {
        char path[200]; scpy(path, g_ipc_dir); scat(path, "/rec.fmrec");
        (void)write_file_atomic(path, g_rec_buf, g_rec_len);
        out_str("record: written\n");
    }
    if (g_rec_buf) (void)sc6(SYS_munmap, (u64)(uintptr_t)g_rec_buf, g_rec_cap, 0, 0, 0, 0);
    g_rec_buf = 0;
    g_rec_cap = g_rec_len = 0;
    st_rel(&g_rec_state, REC_IDLE);
}

static void rec_block(const u32 *h, const u8 *data, u32 ns)
{
    if (ld_acq(&g_rec_state) != REC_ARMED) return;
    if (g_rec_len + 16u + ns <= g_rec_cap) {
        u8 *o = g_rec_buf + g_rec_len;
        __builtin_memcpy(o, &h[2], 8);           /* abs index, little endian */
        __builtin_memcpy(o + 8, &ns, 4);
        __builtin_memcpy(o + 12, &h[7], 4);
        __builtin_memcpy(o + 16, data, ns);
        g_rec_len += 16u + ns;
        return;
    }
    st_rel(&g_rec_state, REC_DONE);
    wake_main_loop();
}

static void demod_main(void)
{
    u64 next_abs = 0;
    u32 cur_req = 0, rd = g_sr, epoch = 0;
    int pend_begin = 1;
    u32 pend_gap = 0;
    u32 fed = rk_cvbs_feed_count();
    rt_self();
    rk_beam_skew_init(&g_beam_skew, 0);
    while (!g_quit) {
        u32 sig = __atomic_load_n(&g_demod_signal, __ATOMIC_SEQ_CST);
        direct_release(fed, rd);
        u32 rel0 = rk_cvbs_feed_released();
        u32 w = ld_acq(&g_sw);
        if (w == rd) {
            if (!ldi(&g_stream_want) && rel0 != fed) {
                rk_cvbs_feed_flush(&g_demod);   /* stopped: give every slot back */
                direct_release(fed, rd);
                rel0 = rk_cvbs_feed_released();
            }
            if (rel0 != fed && rk_cvbs_decode_pending() > 0u) {
                __atomic_store_n(&g_demod_wait_rel, 1u, __ATOMIC_SEQ_CST);
                if (ld_acq(&g_sw) != w || rk_cvbs_feed_released() != rel0 ||
                    rk_cvbs_decode_pending() == 0u || g_quit || !ldi(&g_stream_want)) {
                    __atomic_store_n(&g_demod_wait_rel, 0u, __ATOMIC_RELEASE);
                    continue;
                }
            }
            wait_worker(&g_demod_signal, sig);
            __atomic_store_n(&g_demod_wait_rel, 0u, __ATOMIC_RELEASE);
            continue;
        }
        const u32 block_bytes = rk_fm_block_bytes(ld_acq(&g_stream_modes));
        const u32 sb_skip = g_sb_skip_override
            ? g_sb_skip
            : rk_fm_budget_blocks(g_sb_skip_us, block_bytes, g_sample_hz, 2u, SB_N / 2u);
        const u32 sb_keep = g_sb_skip_override
            ? g_sb_keep
            : rk_fm_budget_blocks(g_sb_keep_us, block_bytes, g_sample_hz, 2u, sb_skip / 2u ? sb_skip / 2u : 1u);
        const u32 sb_shed = rk_fm_budget_blocks(g_sb_shed_us, block_bytes, g_sample_hz, 4u, SB_N / 2u);
        g_sb_skip = sb_skip;
        g_sb_keep = sb_keep;

        u64 pre_rx = g_sring_rx_us[rd % SB_N];
        u64 pre_age = pre_rx ? now_us() - pre_rx : 0u;
        if (pre_age > 1000000u) pre_age = 1000000u;
        {
            u32 waiting = w - rd;
            if ((u32)pre_age > __atomic_load_n(&g_q_age_max_us, __ATOMIC_RELAXED))
                __atomic_store_n(&g_q_age_max_us, (u32)pre_age, __ATOMIC_RELAXED);
            if (waiting > __atomic_load_n(&g_q_blocks_max, __ATOMIC_RELAXED))
                __atomic_store_n(&g_q_blocks_max, waiting, __ATOMIC_RELAXED);
            __atomic_add_fetch(&g_q_age_sum_us, pre_age, __ATOMIC_RELAXED);
            __atomic_add_fetch(&g_q_age_n, 1u, __ATOMIC_RELAXED);
            __atomic_add_fetch(&g_q_age_hist[rk_stage_hist_bin(pre_age)], 1u, __ATOMIC_RELAXED);
            if (g_bench) {
                __atomic_store_n(&g_q_total_n, g_q_total_n + 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&g_q_total_sum_us, g_q_total_sum_us + pre_age, __ATOMIC_RELAXED);
                if (pre_age > g_q_total_max_us) __atomic_store_n(&g_q_total_max_us, pre_age, __ATOMIC_RELAXED);
            }
        }
        int overload_skip = 0;
        if (w - rd > sb_skip || (!g_sb_skip_override && pre_age > g_sb_skip_us * 2u && w - rd > sb_keep)) {
            /* behind: on to the newest few (a known gap) */
            u64 first_rx = g_sring_rx_us[rd % SB_N], last_rx = g_sring_rx_us[(w - 1u) % SB_N];
            u64 span = first_rx && last_rx >= first_rx ? last_rx - first_rx : 0u;
            __atomic_add_fetch(&g_sk_events, 1u, __ATOMIC_RELAXED);
            if (span * 2u * g_sample_hz < (u64)(w - rd - 1u) * (block_bytes - SB_HDR) * 1000000u) __atomic_add_fetch(&g_sk_burst, 1u, __ATOMIC_RELAXED);
            max_u32(&g_sk_span_max_us, span);
            count_work(&st_skipped, w - sb_keep - rd);
            rd = w - sb_keep;
            overload_skip = 1;
        }
        u64 t0 = now_us();
        u8 *b = g_sring[g_sring_idx[rd % SB_N]];
        const u32 *h = (const u32 *)(const void *)b;
        u64 ab = (u64)h[2] | ((u64)h[3] << 32);
        u32 req = g_sreq[rd % SB_N], ns = h[6];
        u32 slot = rd++;
        /* Run gain & RF telemetry on every valid radio block header, independent of video lock,
         * IQ layout acceptance, or RX-away fencing. */
        if (h[0] == SB_MAGIC && ns && ns <= SB_BYTES - SB_HDR) agc_block(h);
        if (h[0] != SB_MAGIC || (h[7] & 0xffu) != RK_FMT_FM_S8 || !ns || ns > SB_BYTES - SB_HDR ||
            ((h[7] >> 8) & 0xffu) != 1u) {
            /* not ours (an empty block: the hook lost its window, a gap anyway): the line in
             * progress ends here, or it keeps its slot and every block after it in the ring;
             * with a run of empties (CP Fusion overruns) the ring filled and the reader dropped
             * every block after (st_drops == st_usb_blocks, on actual Raven hardware) */
            if (rk_cvbs_feed_released() != fed) {
                rk_cvbs_feed_flush(&g_demod);
                pend_begin = 1;
            }
            continue;
        }
        /* A new rate can restart at any absolute index, even next_abs. */
        u32 generation = ld_acq(&g_sampling_epoch);
        if (generation != epoch) {
            epoch = generation;
            pend_begin = 1;
            pend_gap = 0;
            next_abs = ab;
            g_sig_ref_q9 = g_sig_seen = 0;
            rk_beam_skew_init(&g_beam_skew, 0);
        }
        if (ab != next_abs) {                     /* a restart or a known gap */
            if (ab < next_abs || ab - next_abs > g_sample_hz) {
                if (cur_req) count_work(&st_resync, 1u);
                pend_begin = 1;
                g_sig_ref_q9 = 0;
                g_sig_seen = 0;
            } else {
                u32 gap = (u32)(ab - next_abs);
                if ((h[7] >> 24) & 1u) {
                    count_work(&st_gap_overrun, gap);
                }
                else count_work(&st_gap_other, gap);
                pend_gap += gap;
            }
            cur_req = req;
            rk_beam_skew_gap(&g_beam_skew);
        }
        rec_block(h, b + SB_HDR, ns);
        u32 level = (h[7] >> 16) & 0xffu;
        u32 reference_q9 = g_sig_ref_q9;
        int away = rk_stream_level_away(&reference_q9, level, g_fence_drop);
        g_sig_ref_q9 = reference_q9;
        if (ab == next_abs && g_sig_seen >= 64u && away) {
            next_abs = ab + ns;
            rk_beam_skew_gap(&g_beam_skew);
            count_work(&st_rx_away, 1u);
            count_work(&st_gap_away, ns);
            pend_gap += ns;
            continue;
        }
        if (g_sig_seen < 64u) g_sig_seen++;
        next_abs = ab + ns;
        u64 rx_us = g_sring_rx_us[slot % SB_N];
        if (rx_us) usb_late_add(ab, rx_us, pend_begin);
        if (g_beam_enabled && rx_us &&
            rk_beam_skew_add(&g_beam_skew, (double)ns * (1000000.0 / (double)g_sample_hz), (double)rx_us) &&
            g_shared_canvas) {
            __atomic_store_n(&g_shared_canvas->beam.skew_ppm_x100, rk_beam_skew_ppm_x100(&g_beam_skew),
                             __ATOMIC_RELAXED);
        }
        int begin = pend_begin;
        u32 gap = begin ? 0u : pend_gap;
        if (begin || gap) {
            /* Latency-driven skip: cancel obsolete queued pixel work instead of draining it. */
            if (overload_skip && !begin) rk_cvbs_decode_cancel();
            else rk_cvbs_decode_drain();            /* the sink's beam state is ours again */
        }
        if (begin) rk_beam_rate_reset(&g_beam_rate);
        if (begin || gap) beam_break_field();
        g_demod.enable_color = (int)S.color;
        /* shed the next field when the blocks or the decode thread's lines are behind: every
         * queued line is delay on the screen (2026-12-13: with async field ends the decode
         * thread's queue, up to 384 lines, is where a backlog builds) */
        {
            const unsigned backlog = rk_cvbs_decode_backlog_us();
            if (backlog > g_backlog_max_us) g_backlog_max_us = backlog;
            __atomic_add_fetch(&g_dec_backlog_hist[rk_stage_hist_bin(backlog)], 1u, __ATOMIC_RELAXED);
            const int lines_behind = g_shed_lines ? rk_cvbs_decode_pending() > g_shed_lines
                                                  : g_shed_us && backlog > g_shed_us;
            rk_cvbs_set_load(ld_acq(&g_sw) - rd > sb_shed || lines_behind);
        }
        count_work(&g_prep_blocks, 1u);
        g_feed_slot[fed % FEED_FIFO] = slot;
        rk_cvbs_set_field_tag(rx_us);
        /* Only validated, non-away blocks, while the USB slot is still ours. */
        if (begin || !ldi(&g_stream_synced))
            rk_preview_feed(&g_preview, b + SB_HDR, ns, ld_acq(&g_disp_epoch), t0, begin);
        int f = rk_cvbs_feed(&g_demod, b + SB_HDR, ns, begin, gap);
        fed++;
        pend_begin = 0;
        pend_gap = 0;
        demod_publish(f, 1u, rx_us);
        {
            u64 it = now_us() - t0;
            if (it > 2000u) __atomic_add_fetch(&g_it_slow, 1u, __ATOMIC_RELAXED);
            max_u32(&g_it_max_us, it);
            __atomic_add_fetch(&g_demod_it_hist[rk_stage_hist_bin(it)], 1u, __ATOMIC_RELAXED);
        }
        st_demod_us += now_us() - t0;
        if (g_bench && (fed & 31u) == 0u) bench_update_cpu(&g_bench_demod_cpu_us);
    }
}

/* the decode thread's futex (it and the demod thread sleep on the line queue's counters) */
static void lq_wait(uint32_t *word, uint32_t seen)
{
    struct timespec timeout = {0, 50000000}; /* periodically check shutdown */
    s64 result = sc6(SYS_futex, (u64)word, 128 /* WAIT_PRIVATE */, seen, (u64)&timeout, 0, 0);
    if (result == -38 || result == -1) nap_us(100); /* ENOSYS or EPERM */
}
static void lq_wake(uint32_t *word)
{
    sc6(SYS_futex, (u64)word, 129 /* WAKE_PRIVATE */, 1, 0, 0, 0);
}
static void lq_rel_wake(void)
{
    if (__atomic_load_n(&g_demod_wait_rel, __ATOMIC_SEQ_CST))
        wake_demod();
}
static uint64_t decoder_clock_us(void) { return (uint64_t)now_us(); }   /* u64 is not uint64_t */
static void decode_main(void)
{
    rt_self();
    rk_cvbs_decode_worker(&g_quit);
}

static int g_threads_up;
static void stream_threads_start(void)
{
    if (g_threads_up) return;
    g_threads_up = 1;
    thread_spawn(reader_main, g_reader_stack + sizeof(g_reader_stack));
    rk_cvbs_set_clock(decoder_clock_us);
    rk_cvbs_set_release_wake(lq_rel_wake);
    if (g_decode_thread && rk_cvbs_decode_async(2, lq_wait, lq_wake) == 0) {
        rk_cvbs_set_nonblocking(1);
        for (int k = 0; k < g_decode_thread; k++)
            thread_spawn(decode_main, g_decode_stack[k] + sizeof(g_decode_stack[k]));
    } else {
        g_decode_thread = 0;
    }
    thread_spawn(demod_main, g_demod_stack + sizeof(g_demod_stack));
}

/* live mode on the stream: is it the path to use right now? */
static int stream_live(void)
{
    return S.live && S.mode == MODE_ANALOG && ldi(&g_stream_ok) && g_cfg_sent;
}

static void apply_std(u32 std) /* 0 auto (demod decides), 1 NTSC, 2 PAL */
{
    if (!g_demod_init) return;
    if (std == 0u) { g_demod.force_std = CVBS_STD_AUTO; return; }
    g_demod.force_std = std == 2u ? CVBS_STD_PAL : CVBS_STD_NTSC;
    if ((u32)g_demod.detected_std != std) {
        g_demod.detected_std = g_demod.force_std;
        g_demod.nom_line_samples = (float)g_sample_hz / (std == 2u ? 15625.0f : 15734.2657f);
    }
}

static int pause_video(void)
{
    if (stream_pause() != 0) return -1;
    u64 deadline = now_ms() + 1000u;
    while (ld_acq(&g_sr) != ld_acq(&g_sw) || rk_cvbs_decode_pending()) {
        if (now_ms() >= deadline) return -1;
        nap_us(1000u);
    }
    return 0;
}

static void reset_video(void)
{
    __atomic_add_fetch(&g_fg_session, 1u, __ATOMIC_RELEASE);
    sti(&g_gain_reopen, 0);
    beam_break_field();
    rk_beam_rate_reset(&g_beam_rate);
    g_beam_unlocked_fields = 0u;
    if (g_beam_enabled && g_shared_canvas) {
        __atomic_store_n(&g_shared_canvas->beam.field_ns, 0u, __ATOMIC_RELAXED);
        __atomic_add_fetch(&g_shared_canvas->beam.reset, 1u, __ATOMIC_RELEASE);
    }
    discard_work_field();
    drop_prev_field();
    unsigned ready = __atomic_exchange_n(&g_canvas_ready, 0u, __ATOMIC_SEQ_CST);
    rk_canvas_release_slot(g_canvas_reserved, ready);
    g_demod_init = 0;
    g_field_height = 0;
    S.locked = 0;
    S.hsync = 0;
    sti(&g_stream_synced, 0);
}

/* Demod capability byte in CMD_INFO word 2. */
static u32 hook_caps(void)
{
    struct odji_rsp rsp;
    u32 info[12];
    /* one lost answer must not cost the stream its search hold and fast gain */
    for (int tries = 0; tries < 2; tries++) {
        if (s2_ensure() != 0) return 0;
        if (s2_cmd(CMD_INFO, 0, 0, 0, 0, NULL, 0, &rsp, info, sizeof(info), 2000) == 0 && !rsp.status &&
            rsp.len >= 12u) return info[2] >> 8;
    }
    return 0;
}

/* Gate B: tell the hook to re-park the analog tune every block so the stock re-acquisition
 * cannot steal the shared receiver. Armed right after a tune (the hook snapshots the analog
 * slot values then); disarmed before going digital. Off unless <ipc>/gateb is set, and the
 * hook only arms when it has the board's slot config (CMD_SET_CFG). */
static void gateb_set(u32 on)
{
    if (!g_gateb_cfg) return;
    struct odji_rsp rsp; u32 rb = 0;
    (void)s2_cmd(CMD_GATEB, on ? 1u : 0u, 0, 0, 0, NULL, 0, &rsp, &rb, 4, 1000);
}

/* Hold the O4 search while our gain control sets the gain, or on a firmware whose gain table
 * is not ported (N3): there the STRONG window's gain is kept and the hold is the only way to
 * stop the stock search. The hook refuses (ST_BAD_CFG) when its profile has no guarded site. */
static int search_hold_wanted(void)
{
    if (!g_search_hold_cfg || !ldi(&g_search_hold_cap)) return 0;
    return g_gain_ok ? (g_gain_mode != 0) : 1;
}

static void search_hold_set(u32 on)
{
    if (on && !search_hold_wanted()) on = 0;
    if (!on && !ldi(&g_search_held) && !g_search_hold_cfg) return;
    struct odji_rsp rsp; u8 rb = 0;
    /* the hook waits for the tune and then two receive windows: up to ~1.04 s */
    int r = s2_cmd(CMD_SEARCH_HOLD, on ? 1u : 0u, 0, 0, 0, NULL, 0, &rsp, &rb, 1, 2000);
    sti(&g_search_held, on && r == 0 && rsp.status == 0u ? 1 : 0);
}

static void dc_cal_set(u32 slow)
{
    if (!g_dc_slow_cfg && slow) return;
    struct odji_rsp rsp; u8 rb = 0;
    (void)s2_cmd(CMD_DC_CAL, slow ? 1u : 0u, 0, 0, 0, NULL, 0, &rsp, &rb, 1, 1000);
}

/* The hook accepted this bandwidth. The N3 has no 20 MHz to compare with: its colour stays. */
static void bw_applied(u32 bw)
{
    g_bw_cur = bw;
    rk_cvbs_set_narrow(g_bw20_cap && bw == RK_BW_CODE_10M);
}

/* Switch active RF bandwidth (4 = 10 MHz Rescue, 5 = 20 MHz) cleanly mid-stream without
 * leaking stale samples or frozen video frames across the transition. */
static int apply_bw(u32 target_bw)
{
    if (target_bw != RK_BW_CODE_10M && target_bw != RK_BW_CODE_20M) return -1;
    if (target_bw == RK_BW_CODE_20M && !g_bw20_cap) target_bw = RK_BW_CODE_10M;
    if (target_bw == g_bw_cur) return 0;
    if (s2_ensure() != 0) return -1;
    if (pause_video() != 0) return -6;
    search_hold_set(0);
    struct odji_rsp rsp;
    u32 rb = 0u;
    if (s2_cmd(CMD_SET_BW, target_bw, 0, 0, 0, NULL, 0, &rsp, &rb, 4, 3000) != 0 || rsp.status) {
        if (g_search_hold_cfg) search_hold_set(1);
        return -3;
    }
    bw_applied(target_bw);
    dc_cal_set(1);
    gain_reset_loop();
    if (g_gain_ok && !g_gain_state) {
        int g0 = gain_initial();
        if (gain_write_idle(g0) == 0) sti(&g_gain_want, g0);
    }
    search_hold_set(1);
    if (g_gain_ok && g_gain_state) {
        int g0 = gain_initial();
        if (gain_write_idle(g0) == 0) sti(&g_gain_want, g0);
    }
    reset_video();
    return 0;
}

static int tune_to(u32 mhz)
{
    u32 nf = mhz_to_nf(mhz);
    if (!nf) return -2;
    if (pause_video() != 0) return -6;
    if (s2_ensure() != 0) return -1;
    u32 caps = hook_caps();
    g_bw20_cap = (caps & RK_FM_CAP_BW20) != 0u;
    struct odji_rsp rsp;
    u32 rb = 0, res[2] = { 0, 0 };
    const u32 bw = rk_bw_code(g_bw_mode, g_bw20_cap);
    if (s2_cmd(CMD_SET_BW, bw, 0, 0, 0, NULL, 0, &rsp, &rb, 4, 3000) != 0 || rsp.status) return -3;
    if (bw != g_bw_cur) sti(&g_search_held, 0);   /* the hook let a held window go */
    bw_applied(bw);
    /* N3 (g_gain_state == 0): hold before the tune. The hook releases and re-holds inside
     * CMD_TUNE_5G, so the stock search cannot overwrite the slots between the tune write and
     * the lock. G3 keeps its post-tune order (the gain write there opens the held window). */
    if (!g_gain_ok) g_gain_ok = gain_check();
    sti(&g_search_hold_cap, (caps & RK_FM_CAP_SEARCH_HOLD) != 0u);
    if (g_gain_ok && !g_gain_state) search_hold_set(1);
    if (s2_cmd(CMD_TUNE_5G, nf, 0, 0, 0, NULL, 0, &rsp, res, sizeof(res), 3000) != 0) return -4;
    if (rsp.status != 0) return -5;
    S.freq_mhz = mhz;
    S.nf = nf;
    S.lock_ms = res[1];
    S.mode = MODE_ANALOG;
    gateb_set(1);             /* re-park this tune against the stock re-acquisition steal */
    dc_cal_set(1);
    if (!g_gain_ok) g_gain_ok = gain_check();
    sti(&g_search_hold_cap, (hook_caps() & RK_FM_CAP_SEARCH_HOLD) != 0u);
    gain_reset_loop();
    {   /* N3 (g_gain_state == 0): write initial gain before holding so search_hold settles into it */
        int g0 = gain_initial();
        if (g_gain_ok && !g_gain_state && gain_write_idle(g0) == 0) sti(&g_gain_want, g0);
    }
    search_hold_set(1);       /* after gain_check: the hold needs our gain control (or N3) */
    {   /* G3 held: this write also opens the window the hold keeps, with our gain */
        int g0 = gain_initial();
        if (g_gain_ok && g_gain_state && gain_write_idle(g0) == 0) sti(&g_gain_want, g0);
    }
    reset_video();
    return 0;
}

static void render_canvas(int preview_only);
static int go_digital(void)
{
    if (s2_ensure() != 0) return -1;
    gateb_set(0);             /* release the tune before the stock values go back */
    if (g_gain_ok && gain_write_idle(GAIN_NONE) == 0) sti(&g_gain_want, GAIN_NONE);
    search_hold_set(0);
    dc_cal_set(0);
    struct odji_rsp rsp; u32 rb = 0;
    int r = s2_cmd(CMD_RESTORE_DIGITAL, 0, 0, 0, 0, NULL, 0, &rsp, &rb, 4, 3000);
    if (g_usb_pool.bytes > 2048u) {   /* back to the stock 2 KiB driver buffers */
        u32 out[4] = {0};
        if (s2_cmd(CMD_USB_TX_POOL, 0, 0, 0, 0, NULL, 0, &rsp, out, sizeof(out), 2000) == 0 &&
            rsp.status == 0u) { g_usb_pool.bytes = out[0]; g_usb_pool.sent = 0; }
    }
    S.mode = MODE_DIGITAL;
    S.live = 0;
    S.locked = 0;
    __atomic_add_fetch(&g_disp_epoch, 1u, __ATOMIC_SEQ_CST);
    render_canvas(0);          /* mode digital in the canvas */
    return r;
}

/* a carrier well above the scan's noise floor */
static int scan_hit(u32 rms, u32 noise_rms)
{
    return rms >= 250u && (u64)rms * 10u >= (u64)noise_rms * 18u;
}

/* Video check after the power scan: the strongest carriers (up to SYNC_PROBE_N) get a 4 ms
 * two-chain raw capture (RXDFE2/3) each, scored for the line rhythm of analog video
 * (rk_sync_probe.h). Power alone puts a close quad's neighbours above its own channel; sync
 * doesn't. The scores go to <ipc>/scan-sync.txt. */
#define SYNC_PROBE_N     5u
#define SYNC_PROBE_REC   61440u            /* 4 ms at 15.36 MS/s, 8-byte records */
#define SYNC_VIDEO_PM    250               /* score_pm: video ~600+, noise / bare carrier ~0 */
static u8 g_sp_raw[SYNC_PROBE_REC * 8u];
static float g_sp_work[RK_SP_MAX];

static void write_scan_file(int all, u32 noise_rms, u32 error, const char *name, u32 done, u32 total);
static void scan_keepalive(void);
static int scan_cancelled(void);

static int scan_sync_check(int all, u32 noise, u32 total)
{
    static char log[1024];
    char *lp = p_str(log, "# mhz rms line_pm off_pm score_pm lag lane (lane 0/1 = the two-chain capture, RXDFE2/3)\n");
    int cancelled = 0;
    g_scan_check_n = 0;
    for (u32 i = 0; i < g_scan_n; i++) {
        g_scan[i].probed = 0;
        g_scan[i].sync_pm = 0;
        if (scan_hit(g_scan[i].rms, noise) && g_scan_check_n < SYNC_PROBE_N) g_scan_check_n++;
    }
    g_scan_check = 0;
    for (u32 r = 0; r < g_scan_check_n && !g_quit; r++) {
        s32 bi = -1;
        for (u32 i = 0; i < g_scan_n; i++)
            if (!g_scan[i].probed && scan_hit(g_scan[i].rms, noise) && (bi < 0 || g_scan[i].rms > g_scan[bi].rms))
                bi = (s32)i;
        if (bi < 0) break;
        g_scan[bi].probed = 1;
        struct odji_rsp rsp; u32 res[2] = { 0, 0 };
        struct rk_sync_score best = { -1000, 0, -1000, 0 };
        u32 lane_best = 0;
        if (s2_cmd(CMD_TUNE_5G, mhz_to_nf(g_scan[bi].mhz), 0, 0, 0, NULL, 0, &rsp, res, sizeof(res), 3000) == 0 &&
            !rsp.status &&
            /* two-chain capture (RXDFE2/3), not two live chains */
            s2_cmd(CMD_IQ_CAPTURE, 0x00103100u, sizeof(g_sp_raw), 0x0cu, 0xffffu, NULL, 0, &rsp, g_sp_raw,
                   sizeof(g_sp_raw), 3000) == 0) {
            u32 n = rsp.len / 8u;
            for (u32 lane = 0; lane < 2u; lane++) {
                struct rk_sync_score sc;
                if (rk_sync_probe((const int16_t *)g_sp_raw, n, lane, g_sp_work, &sc) == 0 && sc.score_pm > best.score_pm) {
                    best = sc;
                    lane_best = lane;
                }
            }
        }
        g_scan[bi].sync_pm = (s16)(best.score_pm < -1000 ? -1000 : best.score_pm);
        if ((size_t)(lp - log) < sizeof(log) - 96u) {
            lp = p_u64(lp, g_scan[bi].mhz); *lp++ = ' ';
            lp = p_fixed2_x100(lp, g_scan[bi].rms); *lp++ = ' ';
            lp = p_s64(lp, best.line_pm); *lp++ = ' ';
            lp = p_s64(lp, best.off_pm); *lp++ = ' ';
            lp = p_s64(lp, best.score_pm); *lp++ = ' ';
            lp = p_s64(lp, best.lag); *lp++ = ' ';
            lp = p_u64(lp, lane_best); *lp++ = '\n';
        }
        g_scan_check = r + 1u;
        write_scan_file(all, noise, 0, "scan-progress.txt", total, total);
        scan_keepalive();
        if (scan_cancelled()) { cancelled = 1; break; }
    }
    char path[200]; scpy(path, g_ipc_dir); scat(path, "/scan-sync.txt");
    (void)write_file_atomic(path, log, (size_t)(lp - log));
    return cancelled;
}

/* scan-results.txt (final), or scan-progress.txt while scanning: the same rows for the channels
 * done so far, under a "# progress=done/total" line (the RAVEN scan screen draws it live). */
static void write_scan_file(int all, u32 noise_rms, u32 error, const char *name, u32 done, u32 total)
{
    static char out[4096];
    char *p = out;
    if (name[5] == 'p') {
        p = p_str(p, "# progress=");
        p = p_u64(p, done); *p++ = '/';
        p = p_u64(p, total);
        if (g_scan_check_n) {
            p = p_str(p, " check=");
            p = p_u64(p, g_scan_check); *p++ = '/';
            p = p_u64(p, g_scan_check_n);
        }
        *p++ = '\n';
    }
    if (error) {
        p = p_str(p, "# error=");
        p = p_u64(p, error);
        *p++ = '\n';
    }
    p = p_str(p, "# band ch freq_mhz nf_hex rms est_dbm hit (1 carrier, 2 video: line sync found)\n");
    for (u32 b = 0; b < 7u; b++) {
        if (!all && (BAND_NAMES[b] == 'L' || BAND_NAMES[b] == 'H')) continue;
        for (u32 c = 0; c < 8u; c++) {
            u16 f = BAND_FREQ[b][c];
            u32 nf = mhz_to_nf(f);
            if (!nf) continue;
            s32 idx = -1;
            for (u32 i = 0; i < g_scan_n; i++) {
                if (g_scan[i].mhz == f) { idx = (s32)i; break; }
            }
            if (idx < 0) continue;
            u32 rms = g_scan[idx].rms;
            int hit = scan_hit(rms, noise_rms);
            if (hit && g_scan[idx].probed && g_scan[idx].sync_pm >= SYNC_VIDEO_PM) hit = 2;
            if ((size_t)(p - out) > sizeof(out) - 96u) break;
            *p++ = BAND_NAMES[b]; *p++ = ' ';
            *p++ = (char)('1' + c); *p++ = ' ';
            p = p_u64(p, f); p = p_str(p, " 0x");
            p = p_hex4(p, nf); *p++ = ' ';
            p = p_fixed2_x100(p, rms); *p++ = ' ';
            p = p_s64(p, g_scan[idx].dbm); *p++ = ' ';
            *p++ = (char)('0' + hit); *p++ = '\n';
        }
    }
    *p = 0;
    char path[200]; scpy(path, g_ipc_dir); scat(path, "/"); scat(path, name);
    write_file_atomic(path, out, (size_t)(p - out));
}

static void write_scan_results(int all, u32 noise_rms, u32 error)
{
    write_scan_file(all, noise_rms, error, "scan-results.txt", 0, 0);
}

static void scan_keepalive(void);

/* <ipc>/scan.cancel (made by the viewer's BACK) stops a running scan; the last result stays.
 * Whoever asks for a search removes an old one first (a cancel can come before the scan starts). */
static int scan_cancelled(void)
{
    char path[200]; scpy(path, g_ipc_dir); scat(path, "/scan.cancel");
    return sys_unlink(path) == 0;
}

/* Hardware power scan of a list of frequencies (CMD_SCAN_CH: tune + 2 ms capture + RMS on die). */
static void scan_list(const u16 *list, u32 n, int all)
{
    u32 prev_mode = S.mode;
    S.mode = MODE_SCANNING;
    g_scan_n = 0;
    u32 error = 0, noise = 100u;
    int cancelled = 0;
    g_scan_check = g_scan_check_n = 0;
    for (u32 i = 0; i < MAX_SCAN; i++) g_scan[i].probed = 0;
    write_scan_file(all, 100u, 0, "scan-progress.txt", 0, n);
    scan_keepalive();
    /* pause_video() stops the preview pipeline; on N3 it can fail while the VIDEO0 plane is
     * active, but the scan only needs the hook. Do not abort the scan on it. */
    /* The second little-endian word of rk_cfg is the layout (N3=1, G3=2). */
    const int n3 = g_cfg_have && g_cfg_blob[4] == 1 && !g_cfg_blob[5] && !g_cfg_blob[6] && !g_cfg_blob[7];
    if (n3) (void)pause_video();
    if (s2_ensure() != 0 || !g_cfg_sent) { error = 1; goto done; }
    struct odji_rsp rsp; u32 rb = 0;
    if (s2_cmd(CMD_SET_BW, 4u, 0, 0, 0, NULL, 0, &rsp, &rb, 4, 3000) != 0 || rsp.status) {
        error = 2;
        goto done;
    }
    if (g_bw_cur != 4u) sti(&g_search_held, 0);
    bw_applied(4u);
    /* Hold a single constant gain (+10 dB) across all 3 L1C search slots during scan so
     * channels aren't randomly measured across stock's [-20, +10, +45] dB sweep. */
    if (n3) {
        if (g_gain_ok && !g_gain_state && gain_write_idle(10) == 0)
            sti(&g_gain_want, 10);
        search_hold_set(0);  /* give each capture a live RX window */
    }
    for (u32 i = 0; i < n && !g_quit && g_scan_n < MAX_SCAN; i++) {
        u32 nf = mhz_to_nf(list[i]);
        if (!nf) continue;
        u32 res[8];
        if (s2_cmd(CMD_SCAN_CH, nf, 0x0003c000u, 0, 0, NULL, 0, &rsp, res, sizeof(res), 4000) != 0) {
            error = 3;
            break;
        }
        if (rsp.status || rsp.len != sizeof(res) || !res[2]) continue;
        u32 rms_x100 = res[4] > res[6] ? res[4] : res[6];
        g_scan[g_scan_n].mhz = (u16)list[i];
        g_scan[g_scan_n].rms = rms_x100;
        g_scan[g_scan_n].dbm = (s16)rms_to_dbm((float)rms_x100 / 100.0f);
        g_scan_n++;
        write_scan_file(all, 100u, 0, "scan-progress.txt", i + 1u, n);
        scan_keepalive();
        if (scan_cancelled()) { cancelled = 1; break; }
    }
    if (g_scan_n) {
        u32 sorted[MAX_SCAN];
        for (u32 i = 0; i < g_scan_n; i++) sorted[i] = g_scan[i].rms;
        for (u32 i = 1; i < g_scan_n; i++) {
            u32 v = sorted[i], j = i;
            while (j > 0 && sorted[j - 1u] > v) { sorted[j] = sorted[j - 1u]; j--; }
            sorted[j] = v;
        }
        noise = sorted[g_scan_n / 4u];
        if (noise < 100u) noise = 100u;
        if (!cancelled && !error) cancelled = scan_sync_check(all, noise, n);
    } else if (!error) {
        error = 4;
    }
done:
    S.mode = prev_mode;
    if (g_quit) return;
    g_scan_shown_until = now_ms() + 6000u;
    if (S.mode == MODE_ANALOG && S.freq_mhz && tune_to(S.freq_mhz) != 0 && !error) error = 5;
    if (cancelled) {
        g_scan_shown_until = 0;
        return;
    }
    write_scan_results(all, noise, error);
}

static u32 build_band_list(u16 *out, int all)
{
    u32 n = 0;
    for (u32 b = 0; b < 7u; b++) {
        if (!all && (BAND_NAMES[b] == 'L' || BAND_NAMES[b] == 'H')) continue;
        for (u32 c = 0; c < 8u; c++) {
            u16 f = BAND_FREQ[b][c];
            int dup = 0;
            for (u32 i = 0; i < n; i++) if (out[i] == f) dup = 1;
            if (!dup && mhz_to_nf(f)) out[n++] = f;
        }
    }
    return n;
}

/* ------------------------------------------------------------------ canvas (on-goggle OSD) */
#define CW RK_CANVAS_WIDTH
#define CH RK_CANVAS_HEIGHT

static char g_canvas_path[200];
static void canvas_path_setup(void)
{
    scpy(g_canvas_path, g_ipc_dir);
    scat(g_canvas_path, "/sdr-canvas.bin");
}

static struct rk_canvas_frame g_file_canvas;   /* standalone only: <ipc>/sdr-canvas.bin */
#define FILE_CANVAS_MIN_MS 100u                 /* standalone preview: at most 10 per second */

static u32 g_canvas_seq;
static u32 g_published_field_seq;
static u64 g_rx_to_publish_us;
static u64 g_bench_latency_max_us;
static u32 g_bench_latency[RK_BENCH_LATENCY_BINS];
static u32 g_canvas_published;

/* ARGB drawing for the standalone file canvas (the viewer draws the OSD into VIDEO0 itself) */
static void file_fill(void *ctx, u32 x, u32 y, u32 w, u32 h, u32 argb)
{
    (void)ctx;
    for (u32 j = y; j < y + h && j < CH; j++)
        for (u32 i = x; i < x + w && i < CW; i++) g_file_canvas.argb[j * CW + i] = argb;
}

static void file_shade(void *ctx, u32 x, u32 y, u32 w, u32 h) /* darken to ~35 % */
{
    (void)ctx;
    for (u32 j = y; j < y + h && j < CH; j++)
        for (u32 i = x; i < x + w && i < CW; i++) {
            u32 p = g_file_canvas.argb[j * CW + i];
            u32 r = ((p >> 16) & 0xffu) * 90u / 256u, g = ((p >> 8) & 0xffu) * 90u / 256u, b = (p & 0xffu) * 90u / 256u;
            g_file_canvas.argb[j * CW + i] = 0xff000000u | (r << 16) | (g << 8) | b;
        }
}

static u8 clamp255(s32 v) { return (u8)(v < 0 ? 0 : v > 255 ? 255 : v); }

/* A published NV12 slot (BT.709 limited range) to the 640 x 360 ARGB file canvas, nearest row. */
static void slot_to_argb(const struct rk_nv12_pixels *px, u32 height)
{
    for (u32 y = 0; y < CH; y++) {
        u32 sy = y * height / CH;
        const u8 *yr = px->y + sy * CW, *uvr = px->uv + (sy / 2u) * CW;
        u32 *out = g_file_canvas.argb + y * CW;
        for (u32 x = 0; x < CW; x++) {
            s32 c = 298 * ((s32)yr[x] - 16);
            s32 u = (s32)uvr[x & ~1u] - 128, v = (s32)uvr[x | 1u] - 128;
            u8 r = clamp255((c + 459 * v + 128) >> 8);
            u8 g = clamp255((c - 55 * u - 136 * v + 128) >> 8);
            u8 b = clamp255((c + 541 * u + 128) >> 8);
            out[x] = 0xff000000u | (u32)r << 16 | (u32)g << 8 | b;
        }
    }
}

static void blank_slot(struct rk_nv12_pixels *px)   /* the NO VIDEO background */
{
    u8 y, u, v;
    rk_osd_argb_yuv(0xff0b0f12u, &y, &u, &v);
    memset(px->y, y, sizeof(px->y));
    for (u32 i = 0; i < sizeof(px->uv); i += 2) { px->uv[i] = u; px->uv[i + 1] = v; }
}

/* the receive path, not a channel: "A2" alone read like Boscam band A channel 2 */
static const char *osd_antenna(void)
{
    return "QUADFUSION";
}

static void copy_str(char *dst, u32 size, const char *src)
{
    u32 i = 0;
    for (; i + 1u < size && src[i]; i++) dst[i] = src[i];
    for (; i < size; i++) dst[i] = 0;
}

static void osd_state(struct rk_osd_state *o, u32 show_lock, u32 show_std)
{
    o->flags = RK_OSD_VALID | (show_lock ? RK_OSD_LOCK : 0u);
    o->freq_mhz = S.freq_mhz;
    o->std = show_std;
    o->dbm = S.dbm;
    char lab[4];
    freq_label(S.freq_mhz, lab);
    copy_str(o->band, sizeof(o->band), lab);
    copy_str(o->ant, sizeof(o->ant), osd_antenna());
    {
        u32 fw = ld_acq(&g_fusion_weights);
        o->fusion_weights[0] = (u8)(fw & 0xffu);
        o->fusion_weights[1] = (u8)((fw >> 8) & 0xffu);
        o->fusion_weights[2] = (u8)((fw >> 16) & 0xffu);
        o->fusion_weights[3] = (u8)((fw >> 24) & 0xffu);
#ifdef RK_N3
        o->fusion_lanes = 2u;
#else
        o->fusion_lanes = 4u;
#endif
        if (!show_lock) {
            o->signal_pct = 0u;
        } else {
            /* Overall signal quality percentage (0..100) derived from dBm,
             * independent of relative fusion weights. */
            s32 q = ((S.dbm + 95) * 100) / 45;
            if (q < 0) q = 0;
            if (q > 100) q = 100;
            o->signal_pct = (u8)q;
        }
    }
    o->scan_n = 0;
    if (g_scan_n && now_ms() < g_scan_shown_until) {
        u32 n = g_scan_n < RK_OSD_SCAN_MAX ? g_scan_n : RK_OSD_SCAN_MAX;
        s32 best = -200;
        u32 bi = 0;
        for (u32 i = 0; i < n; i++) {
            o->scan_dbm[i] = g_scan[i].dbm;
            if (g_scan[i].dbm > best) { best = g_scan[i].dbm; bi = i; }
        }
        char b[32], l2[4], *p;
        freq_label(g_scan[bi].mhz, l2);
        p = p_str(b, "BEST "); p = p_str(p, l2); p = p_str(p, " "); p = p_u64(p, g_scan[bi].mhz); p_str(p, "MHZ");
        copy_str(o->best, sizeof(o->best), b);
        o->scan_n = n;
        o->scan_best = bi;
        o->flags |= RK_OSD_SCAN;
    }
}

/* While a scan runs no field is decoded, but the viewer draws its scan screen over the picture
 * and only presents on a new canvas: republish the last picture, dimmed once (mode SCANNING
 * marks a copy that is already dimmed), at most every 50 ms. */
static void scan_keepalive(void)
{
    static u64 last;
    if (!g_shared_canvas || !g_canvas_viewer) return;
    u64 t = now_ms();
    if (last && t - last < 50u) return;
    last = t;
    u32 obs_epoch = 0u, obs_seq = 0u;
    canvas_pub_snapshot(&obs_epoch, &obs_seq);
    u32 front = __atomic_load_n(&g_shared_canvas->front, __ATOMIC_SEQ_CST);
    u32 slot = rk_canvas_reserve(g_shared_canvas, g_canvas_reserved);
    if (!slot) return;
    struct rk_nv12_frame *f = &g_shared_canvas->frames[slot - 1u];
    u32 h = RK_CANVAS_HEIGHT, w = CW;
    if (front && front <= RK_CANVAS_SLOTS && front != slot) {
        const struct rk_nv12_frame *src = &g_shared_canvas->frames[front - 1u];
        h = rk_canvas_valid_height(src->hdr.h) ? src->hdr.h : RK_CANVAS_HEIGHT;
        w = h == RK_CANVAS_HEIGHT ? CW : g_field_width;
        int dim = src->hdr.mode != MODE_SCANNING;
        const u8 *sy = src->pixels.y, *suv = src->pixels.uv;
        u8 *dy = f->pixels.y, *duv = f->pixels.uv;
        for (u32 i = 0; i < h * w; i++) dy[i] = dim ? (u8)(16 + ((int)sy[i] - 16) * 2 / 5) : sy[i];
        for (u32 i = 0; i < h / 2u * w; i++) duv[i] = dim ? (u8)(128 + ((int)suv[i] - 128) * 2 / 5) : suv[i];
    } else {
        blank_slot(&f->pixels);
    }
    struct rk_canvas_header *header = &f->hdr;
    header->magic = RK_NV12_MAGIC;
    header->w = w;
    header->h = h;
    header->seq = __atomic_add_fetch(&g_canvas_seq, 1u, __ATOMIC_RELAXED);
    header->mode = MODE_SCANNING;
    header->freq_mhz = S.freq_mhz;
    header->signal_db = S.dbm;
    header->ant_sel = S.ant + 1u;
    header->hsync_score = 0;
    header->published_ms = t;
    header->reserved[RK_CANVAS_FIELD_SEQ] = 0;
    header->reserved[RK_CANVAS_FIELD_META] = RK_CANVAS_FIELD_TAG;
    header->reserved[RK_CANVAS_PQ] = 0;
    rk_canvas_set_rx_us(header, 0u);
    if (canvas_publish_monotonic(slot, obs_epoch, 0u, 1, obs_seq)) {
        u64 wake = 1u;
        (void)sys_write(g_canvas_event, &wake, sizeof(wake));
    }
    rk_canvas_release_slot(g_canvas_reserved, slot);
}

/* Publish the newest decoded field as received (locked or raw unlocked receiver output)
 * instead of blanking or freezing the last frame on sync loss. */
static void render_canvas(int preview_only)
{
    static int video_slot = -1;
    u32 obs_epoch = 0u, obs_seq = 0u;
    canvas_pub_snapshot(&obs_epoch, &obs_seq);
    u32 slot = __atomic_exchange_n(&g_canvas_ready, 0u, __ATOMIC_SEQ_CST);
    if (slot) {
        video_slot = (int)slot - 1;
    } else {
        slot = rk_canvas_reserve(g_shared_canvas, g_canvas_reserved);
        if (!slot) return;
        video_slot = -1;
        struct rk_nv12_pixels *px = &g_shared_canvas->frames[slot - 1u].pixels;
        if (!stream_live() || ldi(&g_stream_synced) ||
            !rk_preview_take(&g_preview, px, obs_epoch, now_us())) {
            if (preview_only) {
                rk_canvas_release_slot(g_canvas_reserved, slot);
                return;
            }
            blank_slot(px);
        }
    }
    struct rk_nv12_frame *frame = &g_shared_canvas->frames[slot - 1u];
    u32 has_video = video_slot >= 0;
    u32 show_lock = has_video && S.locked;
    u32 show_std = S.locked ? S.std : 0u;
    u32 height = has_video ? g_disp_slot_height[video_slot] : RK_CANVAS_HEIGHT;

    struct rk_osd_state *osd = &g_shared_canvas->osd;
    rk_osd_write_begin(osd);
    osd_state(osd, show_lock, show_std);
    rk_osd_write_end(osd);

    struct rk_canvas_header *header = &frame->hdr;
    header->magic = RK_NV12_MAGIC;
    header->w = has_video ? g_field_width : CW;
    header->h = height;
    header->seq = __atomic_add_fetch(&g_canvas_seq, 1u, __ATOMIC_RELAXED);
    header->mode = S.mode;
    header->freq_mhz = S.freq_mhz;
    header->signal_db = S.dbm;
    header->ant_sel = S.ant + 1u;
    header->hsync_score = S.hsync;
    header->published_ms = now_ms();
    u32 source = show_lock ? g_disp_slot_seq[video_slot] : 0u;
    u32 pub_seq = has_video ? g_disp_slot_seq[video_slot] : 0u;
    header->reserved[RK_CANVAS_FIELD_SEQ] = source;
    header->reserved[RK_CANVAS_FIELD_META] = RK_CANVAS_FIELD_TAG;
    header->reserved[RK_CANVAS_PQ] = rk_canvas_pq(rk_cvbs_picture(), rk_cvbs_pq_level(),
                                                  has_video ? g_disp_slot_vshift[video_slot] : 0);
    if (g_bw_cur == RK_BW_CODE_20M) header->reserved[RK_CANVAS_PQ] |= RK_CANVAS_PQ_BW20;
    rk_canvas_set_rx_us(header, g_bench && source ? g_disp_rx_us[video_slot] : 0u);
    if (canvas_publish_monotonic(slot, obs_epoch, pub_seq, pub_seq == 0u, obs_seq)) {
        if (g_canvas_viewer) {
            u64 wake = 1u;
            (void)sys_write(g_canvas_event, &wake, sizeof(wake));
        } else {
            static u64 last_file_ms;
            u64 t = now_ms();
            if (!last_file_ms || t - last_file_ms >= FILE_CANVAS_MIN_MS) {
                last_file_ms = t;
                slot_to_argb(&frame->pixels, height);
                struct rk_osd_ops ops = { 0, file_fill, file_shade };
                rk_osd_draw(osd, &ops);
                g_file_canvas.hdr = *header;
                g_file_canvas.hdr.magic = RK_CANVAS_MAGIC;
                g_file_canvas.hdr.h = CH;
                if (g_bench) bench_count_copy(&g_canvas_frame_copy_bytes, sizeof(g_file_canvas.argb));
                (void)write_file_atomic(g_canvas_path, &g_file_canvas, sizeof(g_file_canvas));
            }
        }
        if (source && source != g_published_field_seq) {
            g_published_field_seq = source;
            g_canvas_published++;
            u64 received = g_disp_rx_us[video_slot];
            g_rx_to_publish_us = received ? now_us() - received : 0u;
            if (g_bench && received) {
                g_bench_latency[rk_bench_latency_bin(g_rx_to_publish_us)]++;
                if (g_rx_to_publish_us > g_bench_latency_max_us)
                    g_bench_latency_max_us = g_rx_to_publish_us;
            }
        }
    }
    rk_canvas_release_slot(g_canvas_reserved, slot);
}

static void write_bench_status(void)
{
    /* A sparse CSV row has at most seven 32-bit numbers. Keep the buffer off the stack. */
    static char buf[3360u + RK_BENCH_LATENCY_BINS * 22u + RK_BENCH_AGC_CODES * 4u * 80u];
    char *p = buf;
    p = p_str(p, "schema=1\nstarted_ms="); p = p_u64(p, S.t_start);
    p = p_str(p, "\nmonotonic_ms="); p = p_u64(p, now_ms());
    p = p_str(p, "\nmode="); p = p_str(p, S.mode == MODE_ANALOG ? "analog" : "inactive");
    p = p_str(p, "\nstream="); p = p_u64(p, (u64)(g_threads_up && ldi(&g_stream_want)));
    p = p_str(p, "\ninput_hz="); p = p_u64(p, g_sample_hz);
    p = p_str(p, "\nfrequency_mhz="); p = p_u64(p, S.freq_mhz);
    /* Phase A: always the direct native-height slot path; no stage copy. Kept for the bench report. */
    p = p_str(p, "\ndirect_field=2\nnative_height=1\nstage_frame_copy_bytes=0");
    p = p_str(p, "\nnv12_rows_from_prev="); p = p_u64(p, __atomic_load_n(&g_rows_from_prev, __ATOMIC_RELAXED));
    p = p_str(p, "\nnv12_rows_black="); p = p_u64(p, __atomic_load_n(&g_rows_black, __ATOMIC_RELAXED));
    p = p_str(p, "\ncanvas_frame_copy_bytes="); p = p_u64(p, __atomic_load_n(&g_canvas_frame_copy_bytes, __ATOMIC_RELAXED));
    if (g_canvas_viewer) {
        p = p_str(p, "\nbeam_fields="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.shown));
        p = p_str(p, "\nbeam_misses="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.misses));
        p = p_str(p, "\nbeam_late_stripes="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.late_stripes));
        p = p_str(p, "\nbeam_lost_phase="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.lost[RK_BEAM_LOST_PHASE]));
        p = p_str(p, "\nbeam_lost_signal="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.lost[RK_BEAM_LOST_SIGNAL]));
        p = p_str(p, "\nbeam_lost_clock="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.lost[RK_BEAM_LOST_CLOCK]));
        p = p_str(p, "\nbeam_lost_covered="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.lost[RK_BEAM_LOST_COVERED]));
        p = p_str(p, "\nbeam_lost_stall="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.lost[RK_BEAM_LOST_STALL]));
        p = p_str(p, "\nbeam_panel_syncs="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.panel_syncs));
        p = p_str(p, "\nbeam_panel_hz_milli="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.panel_hz_milli));
        p = p_str(p, "\nbeam_lead_us=");
        p = p_s64(p, __atomic_load_n(&g_shared_canvas->beam.lead_us, __ATOMIC_RELAXED));
        p = p_str(p, "\nbeam_skew_ppm_x100=");
        p = p_s64(p, __atomic_load_n(&g_shared_canvas->beam.skew_ppm_x100, __ATOMIC_RELAXED));
        p = p_str(p, "\nbeam_field_ns="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.field_ns));
        p = p_str(p, "\nbeam_overflow="); p = p_u64(p, ld_acq(&g_shared_canvas->beam.overflow));
    }
    p = p_str(p, "\ncanvas_no_slot="); p = p_u64(p, ld_acq(&g_canvas_no_slot));
    p = p_str(p, "\nstandard="); p = p_u64(p, S.std);
    p = p_str(p, "\ndecoded="); p = p_u64(p, ld_acq(&st_fields));
    p = p_str(p, "\npublished="); p = p_u64(p, g_canvas_published);
    if (g_canvas_viewer) {
        p = p_str(p, "\nvideo0="); p = p_u64(p, ld_acq(&g_shared_canvas->submitted));
    }
    p = p_str(p, "\nshed="); p = p_u64(p, ld_acq(&st_shed));
    p = p_str(p, "\nusb_blocks="); p = p_u64(p, ld_acq(&g_rx_blocks));
    p = p_str(p, "\nusb_window_blocks="); p = p_u64(p, g_usb_window_blocks);
    p = p_str(p, "\ndecode_width="); p = p_u64(p, g_field_width);
    p = p_str(p, "\nchroma_columns="); p = p_u64(p, g_chroma_columns);
    p = p_str(p, "\nusb_block_bytes="); p = p_u64(p, rk_fm_block_bytes(ld_acq(&g_stream_modes)));
    p = p_str(p, "\nusb_windows="); p = p_u64(p, ld_acq(&g_usb_windows));
    const char *spacing_prefix[] = {"usb_within", "usb_boundary"};
    for (unsigned i = 0; i < 2; i++) {
        *p++ = '\n'; p = p_str(p, spacing_prefix[i]); p = p_str(p, "_intervals=");
        p = p_u64(p, __atomic_load_n(&g_usb_spacing[i].intervals, __ATOMIC_RELAXED));
        *p++ = '\n'; p = p_str(p, spacing_prefix[i]); p = p_str(p, "_sum_us=");
        p = p_u64(p, __atomic_load_n(&g_usb_spacing[i].sum_us, __ATOMIC_RELAXED));
        *p++ = '\n'; p = p_str(p, spacing_prefix[i]); p = p_str(p, "_max_since_start_us=");
        p = p_u64(p, __atomic_load_n(&g_usb_spacing[i].max_us, __ATOMIC_RELAXED));
    }
    p = p_str(p, "\nusb_tx_pool_bytes="); p = p_u64(p, g_usb_pool.bytes);
    p = p_str(p, "\nusb_tx_pool_status="); p = p_u64(p, g_usb_pool.status);
    p = p_str(p, "\nusb_copy_bytes="); p = p_u64(p, __atomic_load_n(&g_usb_copy_bytes, __ATOMIC_RELAXED));
    p = p_str(p, "\nusb_samples="); p = p_u64(p, __atomic_load_n(&g_bench_usb_samples, __ATOMIC_RELAXED));
    p = p_str(p, "\ndemod_cpu_us="); p = p_u64(p, __atomic_load_n(&g_bench_demod_cpu_us, __ATOMIC_RELAXED));
    p = p_str(p, "\nusb_empty="); p = p_u64(p, ld_acq(&g_rx_empty));
    p = p_str(p, "\ndropped_blocks="); p = p_u64(p, ld_acq(&st_drops));
    p = p_str(p, "\nskipped_blocks="); p = p_u64(p, ld_acq(&st_skipped));
    p = p_str(p, "\nresyncs="); p = p_u64(p, ld_acq(&st_resync));
    p = p_str(p, "\nrequest_errors="); p = p_u64(p, ld_acq(&st_req_err));
    p = p_str(p, "\ngap_overrun="); p = p_u64(p, ld_acq(&st_gap_overrun));
    p = p_str(p, "\ngap_away="); p = p_u64(p, ld_acq(&st_gap_away));
    p = p_str(p, "\nlow_latency_jobs="); p = p_u64(p, (u64)g_low_latency_jobs);
    p = p_str(p, "\ngap_other="); p = p_u64(p, ld_acq(&st_gap_other));
    p = p_str(p, "\nrx_to_publish_max_since_start_us="); p = p_u64(p, g_bench_latency_max_us);
    /* goggles queue: USB arrival to the sync stage, per block */
    p = p_str(p, "\nqueue_age_intervals="); p = p_u64(p, __atomic_load_n(&g_q_total_n, __ATOMIC_RELAXED));
    p = p_str(p, "\nqueue_age_sum_us="); p = p_u64(p, __atomic_load_n(&g_q_total_sum_us, __ATOMIC_RELAXED));
    p = p_str(p, "\nqueue_age_max_since_start_us=");
    p = p_u64(p, __atomic_load_n(&g_q_total_max_us, __ATOMIC_RELAXED));
    p = p_str(p, "\nbacklog_skip="); p = p_u64(p, g_sb_skip);
    p = p_str(p, "\nrx_to_publish_hist_ms=");
    for (unsigned i = 0; i < RK_BENCH_LATENCY_BINS; i++) {
        if (i) p = p_str(p, ",");
        p = p_u64(p, g_bench_latency[i]);
    }
    if (g_canvas_viewer) {
        const char *video0_stages[] = {"video0_prepare", "video0_push", "video0_return"};
        for (unsigned i = 0; i < RK_VIDEO0_BENCH_STAGES; i++) {
            const struct rk_video0_timing *t = &g_shared_canvas->video0_timing[i];
            *p++ = '\n'; p = p_str(p, video0_stages[i]); p = p_str(p, "_intervals=");
            p = p_u64(p, __atomic_load_n(&t->count, __ATOMIC_ACQUIRE));
            *p++ = '\n'; p = p_str(p, video0_stages[i]); p = p_str(p, "_sum_us=");
            p = p_u64(p, __atomic_load_n(&t->sum_us, __ATOMIC_RELAXED));
            *p++ = '\n'; p = p_str(p, video0_stages[i]); p = p_str(p, "_max_since_start_us=");
            p = p_u64(p, __atomic_load_n(&t->max_us, __ATOMIC_RELAXED));
        }
        p = p_str(p, "\nrx_to_video0_max_since_start_us=");
        p = p_u64(p, ld_acq(&g_shared_canvas->rx_to_video0_max_us));
        p = p_str(p, "\nrx_to_video0_hist_ms=");
        for (unsigned i = 0; i < RK_BENCH_LATENCY_BINS; i++) {
            if (i) p = p_str(p, ",");
            p = p_u64(p, ld_acq(&g_shared_canvas->rx_to_video0_hist[i]));
        }
    }
    for (unsigned agc = 0; agc < RK_BENCH_AGC_CODES; agc++) {
        for (unsigned chain = 0; chain < 4u; chain++) {
            const struct rk_bench_meter *m = &g_meter[agc][chain];
            u32 sampled = ld_acq(&m->sampled);
            if (!sampled) continue;
            const u32 columns[] = {chain, sampled, ld_acq(&m->valid), ld_acq(&m->clipped),
                                   ld_acq(&m->selected), ld_acq(&m->power_sum)};
            p = p_str(p, "\nmeter="); p = p_u64(p, agc);
            for (unsigned i = 0; i < sizeof(columns) / sizeof(columns[0]); i++) {
                p = p_str(p, ","); p = p_u64(p, columns[i]);
            }
        }
    }
    p = p_str(p, "\n");
    char path[200]; scpy(path, g_ipc_dir); scat(path, "/bench.status");
    write_file_atomic(path, buf, (size_t)(p - buf));
}

/* permille as "12.3" */
static char *p_pm(char *p, u32 pm)
{
    p = p_u64(p, pm / 10u);
    *p++ = '.';
    return p_u64(p, pm % 10u);
}

/* Main thread, once a second: ask the reader for a reading and print the last two apart. */
static char *p_s2prof(char *p)
{
    static struct rk_prof_v2 a;
    static u64 a_us;
    static u32 seen, pm[6], missed, overlap, drops, backlog, flags, mhz, ms;
    static int have, valid;
    p = p_str(p, "\ns2prof="); p = p_u64(p, (u64)g_s2prof_on);
    if (!g_s2prof_on) { have = valid = 0; return p; }
    if (ldi(&g_stream_want) && !ldi(&g_s2prof_want)) sti(&g_s2prof_want, 1);
    u32 seq = ld_acq(&g_s2prof_seq);
    if (seq != seen) {
        struct rk_prof_v2 b = g_s2prof_snap;
        u64 b_us = g_s2prof_us;
        seen = seq;
        valid = have && b.cpt && b_us > a_us && b.inv >= a.inv && b.demod >= a.demod &&
                b.clean >= a.clean && b.usb >= a.usb && b.wait >= a.wait;
        if (valid) {
            u64 cyc = (b_us - a_us) * b.cpt / 1000u;   /* cpt = DWT cycles per 1 ms RTOS tick */
            u64 d[5] = { b.demod - a.demod, b.inv - a.inv, b.clean - a.clean, b.usb - a.usb, b.wait - a.wait };
            u32 sum = 0;
            for (u32 i = 0; i < 5u; i++) { pm[i] = cyc ? (u32)(d[i] * 1000u / cyc) : 0u; sum += pm[i]; }
            pm[5] = sum < 1000u ? 1000u - sum : 0u;
            missed = b.missed_halves - a.missed_halves;
            overlap = b.overlap_blocks - a.overlap_blocks;
            drops = b.usb_drops - a.usb_drops;
            backlog = b.max_backlog_bytes;
            flags = b.flags;
            mhz = b.cpt / 1000u;
            ms = (u32)((b_us - a_us) / 1000u);
        }
        a = b; a_us = b_us; have = 1;
    }
    p = p_str(p, "\ns2_valid="); p = p_u64(p, (u64)valid);
    p = p_str(p, "\ns2_readings="); p = p_u64(p, seq);
    p = p_str(p, "\ns2_read_err="); p = p_u64(p, ld_acq(&g_s2prof_err));
    if (!valid) return p;
    p = p_str(p, "\ns2_mhz="); p = p_u64(p, mhz);
    p = p_str(p, "\ns2_span_ms="); p = p_u64(p, ms);
    p = p_str(p, "\ns2_demod_pct="); p = p_pm(p, pm[0]);
    p = p_str(p, "\ns2_inv_pct="); p = p_pm(p, pm[1]);
    p = p_str(p, "\ns2_clean_pct="); p = p_pm(p, pm[2]);
    p = p_str(p, "\ns2_usb_pct="); p = p_pm(p, pm[3]);
    p = p_str(p, "\ns2_wait_pct="); p = p_pm(p, pm[4]);
    p = p_str(p, "\ns2_other_pct="); p = p_pm(p, pm[5]);
    p = p_str(p, "\ns2_missed_halves="); p = p_u64(p, missed);
    p = p_str(p, "\ns2_overlap_blocks="); p = p_u64(p, overlap);
    p = p_str(p, "\ns2_usb_drops="); p = p_u64(p, drops);
    p = p_str(p, "\ns2_max_backlog="); p = p_u64(p, backlog);
    p = p_str(p, "\ns2_flags="); p = p_u64(p, flags);
    return p;
}

static u32 sampling_losses(void)
{
    return ld_acq(&g_rx_empty) + ld_acq(&st_drops) + ld_acq(&st_skipped) + ld_acq(&st_shed);
}

static u32 sampling_gaps(void)
{
    return ld_acq(&st_gap_overrun) + ld_acq(&st_gap_other);
}

static void write_status(void)
{
    static u32 last_published, last_submitted, last_windows, last_prefetches;
    static u32 last_rx, last_empty, last_prep;
    static u32 last_blocks, last_fields, last_drops, last_resync, last_rx_away, last_gap_overrun;
    static u32 last_gap_away, last_gap_other, last_shed, last_req_err, last_skipped;
    /* Each scan entry can use five frequency digits, a signed 16-bit level and separators. */
    char buf[4832 + MAX_SCAN * sizeof("65535:-32768,")], *p = buf;
    p = p_str(p, "mode="); p = p_str(p, S.mode == MODE_ANALOG ? "analog" : (S.mode == MODE_SCANNING ? "scanning" : "digital"));
    p = p_str(p, "\ndemod=");
    p = p_str(p, ldi(&g_quad_failed) ? "unavailable" : "quadversity");
    /* CP Fusion retries a probe refusal: show the last one's detail and the refused window */
    p = p_str(p, "\nquad_retries="); p = p_u64(p, ld_acq(&g_quad_retries));
    if ((ld_acq(&g_stream_reject) & 0xff0000ffu) == RK_FM_STATUS_LAYOUT) {
        /* the hook's refusal detail: why (s2 quad8_layout_why) / stride seen / log2 level */
        p = p_str(p, "\nquad_reject=");
        p = p_hex4(p, (ld_acq(&g_stream_reject) >> 8) & 0xffffu);
        if (ldi(&g_quad_dbg_have)) {
            /* base ring len probe_ms, then pointer before/after each 1 ms attempt */
            p = p_str(p, "\nquad_dma=");
            for (int i = 0; i < 16; i++) {
                if (i) *p++ = ',';
                p = p_hex4(p, g_quad_dbg[i] >> 16);
                p = p_hex4(p, g_quad_dbg[i] & 0xffffu);
            }
            /* the refused window's first records, as the ring holds them (8 bytes: I0 Q0 .. I3 Q3) */
            p = p_str(p, "\nquad_snap=");
            for (int i = 16; i < 32; i++) {
                if (i > 16) *p++ = ',';
                p = p_hex4(p, g_quad_dbg[i] >> 16);
                p = p_hex4(p, g_quad_dbg[i] & 0xffffu);
            }
        }
    }
    p = p_str(p, "\nquad_path=cp\nfm_demod=ap\ncvbs_decode=e3t");
    p = p_str(p, "\nfreq_mhz="); p = p_u64(p, S.freq_mhz);
    p = p_str(p, "\ntune_error="); p = p_s64(p, g_tune_error);
    p = p_str(p, "\nlink="); p = p_u64(p, S.locked);
    p = p_str(p, "\nsignal_db="); p = p_s64(p, S.dbm);
    p = p_str(p, "\nhsync="); p = p_u64(p, S.hsync);
    p = p_str(p, "\nframes="); p = p_u64(p, S.frames);
    p = p_str(p, "\nuptime_s="); p = p_u64(p, (now_ms() - S.t_start) / 1000u);
    p = p_str(p, "\nusb="); p = p_u64(p, g_usb >= 0 ? 1u : 0u);
    p = p_str(p, "\ncfg="); p = p_u64(p, (u64)g_cfg_sent);
    /* render time since the last status (~1 s) */
    u32 nr = S.n_frames ? S.n_frames : 1u;
    p = p_str(p, "\nrender_ms="); p = p_u64(p, S.t_render / nr / 1000u);
    S.t_render = 0; S.n_frames = 0;
    /* stream since the last status: blocks demodulated, fields, dropped blocks, restarts, demod
     * thread busy (% of one core) */
    p = p_str(p, "\nstream="); p = p_u64(p, (u64)(g_threads_up && ldi(&g_stream_want)));
    p = p_str(p, "\nst_blocks="); p = p_u64(p, work_delta(&st_blocks, &last_blocks));
    p = p_str(p, "\nst_fields="); p = p_u64(p, work_delta(&st_fields, &last_fields));
    p = p_str(p, "\ncanvas="); p = p_str(p, g_canvas_viewer ? "shared-nv12" : "file-argb");
    p = p_str(p, "\nst_published="); p = p_u64(p, g_canvas_published - last_published);
    last_published = g_canvas_published;
    if (g_canvas_viewer) {
        u32 submitted = __atomic_load_n(&g_shared_canvas->submitted, __ATOMIC_RELAXED);
        p = p_str(p, "\nst_video0="); p = p_u64(p, submitted - last_submitted);
        last_submitted = submitted;
    }
    u32 windows = __atomic_load_n(&g_usb_windows, __ATOMIC_RELAXED);
    u32 prefetches = __atomic_load_n(&g_usb_prefetches, __ATOMIC_RELAXED);
    p = p_str(p, "\nst_usb_windows="); p = p_u64(p, windows - last_windows);
    p = p_str(p, "\nst_usb_prefetch="); p = p_u64(p, prefetches - last_prefetches);
    last_windows = windows;
    last_prefetches = prefetches;
    p = p_str(p, "\nst_usb_blocks="); p = p_u64(p, work_delta(&g_rx_blocks, &last_rx));
    p = p_str(p, "\nst_usb_empty="); p = p_u64(p, work_delta(&g_rx_empty, &last_empty));
    p = p_str(p, "\nst_prep_blocks="); p = p_u64(p, work_delta(&g_prep_blocks, &last_prep));   /* fed */
    p = p_str(p, "\nrx_to_publish_us="); p = p_u64(p, g_rx_to_publish_us);
    u32 d_drops = work_delta(&st_drops, &last_drops);
    u32 d_gap_ov = work_delta(&st_gap_overrun, &last_gap_overrun);
    p = p_str(p, "\nst_drops="); p = p_u64(p, d_drops);
    p = p_str(p, "\nst_resync="); p = p_u64(p, work_delta(&st_resync, &last_resync));
    p = p_str(p, "\nst_rx_away="); p = p_u64(p, work_delta(&st_rx_away, &last_rx_away));
    p = p_str(p, "\nst_gap_overrun="); p = p_u64(p, d_gap_ov);
    p = p_str(p, "\nst_gap_away="); p = p_u64(p, work_delta(&st_gap_away, &last_gap_away));
    p = p_str(p, "\nst_gap_other="); p = p_u64(p, work_delta(&st_gap_other, &last_gap_other));
    p = p_str(p, "\nantenna_policy=quadfusion");
    p = p_str(p, "\ninput_hz="); p = p_u64(p, g_sample_hz);
    p = p_str(p, "\nsampling_requested="); p = p_u64(p, g_sampling);
    p = p_str(p, "\nsampling_fallback="); p = p_u64(p, ld_acq(&g_sampling_fallback));
    p = p_str(p, "\ndecode_width="); p = p_u64(p, g_field_width);
    p = p_str(p, "\nchroma_columns="); p = p_u64(p, g_chroma_columns);
    p = p_str(p, "\nbw_mhz="); p = p_u64(p, g_bw_cur == RK_BW_CODE_20M ? 20u : (g_bw_cur == RK_BW_CODE_10M ? 10u : 0u));
    p = p_str(p, "\nbw20_bridged_pairs="); p = p_u64(p, ld_acq(&g_bridged_pairs));
    if (g_shared_canvas) {
        p = p_str(p, "\njit_deferred="); p = p_u64(p, ld_acq(&g_shared_canvas->jit.deferred_spans));
        p = p_str(p, "\njit_coalesced="); p = p_u64(p, ld_acq(&g_shared_canvas->jit.coalesced_spans));
        p = p_str(p, "\njit_bilinear="); p = p_u64(p, ld_acq(&g_shared_canvas->jit.bilinear_spans));
    }
    p = p_str(p, "\nbw_cfg="); p = p_str(p, g_bw_mode == RK_BW_MODE_20M ? "20" : "10");
    p = p_str(p, "\nbw_cap_20="); p = p_u64(p, (u64)(g_bw20_cap ? 1u : 0u));
    p = p_str(p, "\nbw_cfg_mhz="); p = p_u64(p, rk_bw_code(g_bw_mode, g_bw20_cap) == RK_BW_CODE_20M ? 20u : 10u);
    p = p_str(p, "\nsearch_hold="); p = p_u64(p, (u64)g_search_hold_cfg);
    p = p_str(p, "\nsearch_held="); p = p_u64(p, (u64)ldi(&g_search_held));
    p = p_str(p, "\nfast_gain="); p = p_str(p, !g_fast_gain_cfg ? "off" : !ldi(&g_fast_gain_cap) ? "unsupported" :
                                            ldi(&g_fg_active) ? "active" : "standby");
    p = p_str(p, "\nfast_gain_db="); p = p_s64(p, ldi(&g_fg_db));
    p = p_str(p, "\nfast_gain_blocks="); p = p_u64(p, g_fg_blocks);
    p = p_str(p, "\nfast_gain_handoffs="); p = p_u64(p, g_fg_handoffs);
    p = p_str(p, "\nfast_gain_watchdog="); p = p_u64(p, g_fg_watchdog);
    {
        static const char *const why[] = { "none", "hold", "amp", "steps", "table", "byte", "bus" };
        const u32 w = (u32)ldi(&g_fg_why);
        p = p_str(p, "\nfast_gain_why="); p = p_str(p, w < sizeof(why) / sizeof(why[0]) ? why[w] : "unknown");
    }
    p = p_str(p, "\nfast_gain_reopens="); p = p_u64(p, g_fg_reopens);
    p = p_str(p, "\ndc_slow="); p = p_u64(p, (u64)g_dc_slow_cfg);
    p = p_str(p, "\nst_shed="); p = p_u64(p, work_delta(&st_shed, &last_shed));
    p = p_str(p, "\nst_backlog_max_us="); p = p_u64(p, __atomic_exchange_n(&g_backlog_max_us, 0u, __ATOMIC_RELAXED));
    p = p_str(p, "\nst_line_ns="); p = p_u64(p, rk_cvbs_decode_line_ns());
    u32 d_req_err = work_delta(&st_req_err, &last_req_err);
    p = p_str(p, "\nst_req_err="); p = p_u64(p, d_req_err);
    p = p_str(p, "\nst_demod_pct="); p = p_u64(p, st_demod_us / 10000u);
    p = p_str(p, "\nst_synced="); p = p_u64(p, (u64)g_stream_synced);
    p = p_str(p, "\nst_skipped="); p = p_u64(p, work_delta(&st_skipped, &last_skipped));
    {   /* goggles queue delay over the last status second (see g_q_age_max_us) */
        u32 qn = __atomic_exchange_n(&g_q_age_n, 0u, __ATOMIC_RELAXED);
        u64 qsum = __atomic_exchange_n(&g_q_age_sum_us, 0u, __ATOMIC_RELAXED);
        p = p_str(p, "\nst_queue_age_avg_us="); p = p_u64(p, qn ? qsum / qn : 0u);
        p = p_str(p, "\nst_queue_age_max_us=");
        p = p_u64(p, __atomic_exchange_n(&g_q_age_max_us, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nst_queue_blocks_max=");
        p = p_u64(p, __atomic_exchange_n(&g_q_blocks_max, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nbacklog_skip="); p = p_u64(p, g_sb_skip);
        p = p_str(p, "\nst_skip_events="); p = p_u64(p, __atomic_exchange_n(&g_sk_events, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nst_skip_burst="); p = p_u64(p, __atomic_exchange_n(&g_sk_burst, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nst_skip_span_max_us="); p = p_u64(p, __atomic_exchange_n(&g_sk_span_max_us, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nst_iter_slow="); p = p_u64(p, __atomic_exchange_n(&g_it_slow, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nst_iter_max_us="); p = p_u64(p, __atomic_exchange_n(&g_it_max_us, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nst_rx_gap3="); p = p_u64(p, __atomic_exchange_n(&g_rx_gap3, 0u, __ATOMIC_RELAXED));
        p = p_str(p, "\nst_rx_gap_max_us="); p = p_u64(p, __atomic_exchange_n(&g_rx_gap_max_us, 0u, __ATOMIC_RELAXED));
        {
            u32 qh[RK_STAGE_HIST_BINS], bh[RK_STAGE_HIST_BINS], ih[RK_STAGE_HIST_BINS], lh[RK_STAGE_HIST_BINS];
            for (unsigned i = 0; i < RK_STAGE_HIST_BINS; i++) {
                qh[i] = __atomic_exchange_n(&g_q_age_hist[i], 0u, __ATOMIC_RELAXED);
                lh[i] = __atomic_exchange_n(&g_usb_late_hist[i], 0u, __ATOMIC_RELAXED);
                bh[i] = __atomic_exchange_n(&g_dec_backlog_hist[i], 0u, __ATOMIC_RELAXED);
                ih[i] = __atomic_exchange_n(&g_demod_it_hist[i], 0u, __ATOMIC_RELAXED);
            }
            p = p_str(p, "\nst_usb_late_p50_us="); p = p_u64(p, rk_stage_hist_pct_us(lh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 50u));
            p = p_str(p, "\nst_usb_late_p95_us="); p = p_u64(p, rk_stage_hist_pct_us(lh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 95u));
            p = p_str(p, "\nst_usb_late_p99_us="); p = p_u64(p, rk_stage_hist_pct_us(lh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 99u));
            p = p_str(p, "\nst_q_age_p50_us="); p = p_u64(p, rk_stage_hist_pct_us(qh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 50u));
            p = p_str(p, "\nst_q_age_p95_us="); p = p_u64(p, rk_stage_hist_pct_us(qh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 95u));
            p = p_str(p, "\nst_q_age_p99_us="); p = p_u64(p, rk_stage_hist_pct_us(qh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 99u));
            p = p_str(p, "\nst_dec_backlog_p50_us="); p = p_u64(p, rk_stage_hist_pct_us(bh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 50u));
            p = p_str(p, "\nst_dec_backlog_p95_us="); p = p_u64(p, rk_stage_hist_pct_us(bh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 95u));
            p = p_str(p, "\nst_dec_backlog_p99_us="); p = p_u64(p, rk_stage_hist_pct_us(bh, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 99u));
            p = p_str(p, "\nst_iter_p95_us="); p = p_u64(p, rk_stage_hist_pct_us(ih, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 95u));
            p = p_str(p, "\nst_iter_p99_us="); p = p_u64(p, rk_stage_hist_pct_us(ih, RK_STAGE_HIST_BINS, RK_STAGE_HIST_STEP_US, 99u));
            p = p_str(p, "\nst_dec_cancelled="); p = p_u64(p, rk_cvbs_decode_cancelled());
        }
        if (g_shared_canvas) {
            p = p_str(p, "\nbeam_shown="); p = p_u64(p, __atomic_load_n(&g_shared_canvas->beam.shown, __ATOMIC_RELAXED));
            p = p_str(p, "\nbeam_misses="); p = p_u64(p, __atomic_load_n(&g_shared_canvas->beam.misses, __ATOMIC_RELAXED));
            p = p_str(p, "\nbeam_late="); p = p_u64(p, __atomic_load_n(&g_shared_canvas->beam.late_stripes, __ATOMIC_RELAXED));
            p = p_str(p, "\nbeam_syncs="); p = p_u64(p, __atomic_load_n(&g_shared_canvas->beam.panel_syncs, __ATOMIC_RELAXED));
            /* PhaseLock: fronts given up since the start, by reason (each is ~3 whole fields, a
             * refresh later), and this second's age of the rows at their predicted scanout */
            {
                u32 ah[RK_BEAM_AGE_BINS];
                const u32 *lost = g_shared_canvas->beam.lost;
                p = p_str(p, "\nbeam_lost_phase="); p = p_u64(p, __atomic_load_n(&lost[RK_BEAM_LOST_PHASE], __ATOMIC_RELAXED));
                p = p_str(p, "\nbeam_lost_signal="); p = p_u64(p, __atomic_load_n(&lost[RK_BEAM_LOST_SIGNAL], __ATOMIC_RELAXED));
                p = p_str(p, "\nbeam_lost_clock="); p = p_u64(p, __atomic_load_n(&lost[RK_BEAM_LOST_CLOCK], __ATOMIC_RELAXED));
                p = p_str(p, "\nbeam_lost_covered="); p = p_u64(p, __atomic_load_n(&lost[RK_BEAM_LOST_COVERED], __ATOMIC_RELAXED));
                p = p_str(p, "\nbeam_lost_stall="); p = p_u64(p, __atomic_load_n(&lost[RK_BEAM_LOST_STALL], __ATOMIC_RELAXED));
                for (unsigned i = 0; i < RK_BEAM_AGE_BINS; i++)
                    ah[i] = __atomic_exchange_n(&g_shared_canvas->beam.age_hist[i], 0u, __ATOMIC_RELAXED);
                p = p_str(p, "\nst_beam_age_p50_us="); p = p_u64(p, rk_stage_hist_pct_us(ah, RK_BEAM_AGE_BINS, RK_BEAM_AGE_BIN_US, 50u));
                p = p_str(p, "\nst_beam_age_p99_us="); p = p_u64(p, rk_stage_hist_pct_us(ah, RK_BEAM_AGE_BINS, RK_BEAM_AGE_BIN_US, 99u));
            }
            p = p_str(p, "\nbeam_lead_us="); p = p_s64(p, (s64)__atomic_load_n(&g_shared_canvas->beam.lead_us, __ATOMIC_RELAXED));
        }
    }
    p = p_str(p, "\nagc_state="); p = p_u64(p, S.agc ? S.agc - 1u : 0u);
    p = p_str(p, "\nagc_level="); p = p_u64(p, S.level);
    p = p_str(p, "\ngain_mode="); p = p_str(p, !g_gain_ok ? "unavailable" : g_gain_mode == 1 ? "auto" :
                                              g_gain_mode == 2 ? "fixed" : "stock");
    {
        int gnow = ldi(&g_gain_now);
        p = p_str(p, "\ngain_db=");
        if (gnow == GAIN_NONE) p = p_str(p, "stock"); else p = p_s64(p, gnow);
    }
    p = p_str(p, "\ngain_level_cdb="); p = p_u64(p, g_gain_level_cdb);
    p = p_str(p, "\ngain_changes="); p = p_u64(p, g_gain_changes);
    p = p_str(p, "\ngain_fast="); p = p_u64(p, g_gain_fast);
    p = p_s2prof(p);
    p = p_str(p, "\nst_fmt="); p = p_u64(p, RK_FMT_FM_S8);
    p = p_str(p, "\nst_reject="); p = p_u64(p, ld_acq(&g_stream_reject));
    p = p_str(p, "\nrx_fence="); p = p_u64(p, g_fence_drop);
    p = p_str(p, "\nstandard="); p = p_u64(p, S.std);                          /* #21: 0 none, 1 NTSC, 2 PAL */
    {   /* Prep and demod stages, each expressed as a percentage of one core. */
        uint64_t pf[RK_CVBS_PROF_COUNT], hz = 0;
        rk_cvbs_prof_take(pf, &hz);
        if (hz == 0u) hz = 1u;
        p = p_str(p, "\nst_fm_pct="); p = p_u64(p, pf[RK_CVBS_PROF_FM] * 100u / hz);
        p = p_str(p, "\nst_loop_pct="); p = p_u64(p, pf[RK_CVBS_PROF_SYNC] * 100u / hz);
        p = p_str(p, "\nst_dec_pct="); p = p_u64(p, pf[RK_CVBS_PROF_DECODE] * 100u / hz);
        p = p_str(p, "\nst_scale_pct="); p = p_u64(p, pf[RK_CVBS_PROF_SCALE] * 100u / hz);
        p = p_str(p, "\nst_wait_pct="); p = p_u64(p, pf[RK_CVBS_PROF_WAIT] * 100u / hz);
        /* st_dec_pct adds up every worker (up to 100 % a worker); this is each one's own load */
        uint64_t wk[RK_CVBS_WORKERS_MAX];
        int nw = rk_cvbs_worker_take(wk);
        p = p_str(p, "\nst_dec_workers="); p = p_u64(p, (uint64_t)nw);
        p = p_str(p, "\nst_dec_worker_pct=");
        for (int i = 0; i < nw; i++) {
            if (i) p = p_str(p, ",");
            p = p_u64(p, wk[i] * 100u / hz);
        }
        p = p_str(p, "\ndecode_thread="); p = p_u64(p, (u64)g_decode_thread);
        p = p_str(p, "\nrt_prio="); p = p_u64(p, (u64)(g_rt_prio > 0 ? g_rt_prio : 0));
        p = p_str(p, "\nrt_threads="); p = p_u64(p, (u64)__atomic_load_n(&g_rt_ok, __ATOMIC_RELAXED));
        p = p_str(p, "\ncvbs_acc="); p = p_u64(p, (u64)rk_cvbs_acc());
        p = p_str(p, "\npicture="); p = p_str(p, rk_cvbs_picture() == 0 ? "sharp" : rk_cvbs_picture() == 2 ? "rescue" : "auto");
        p = p_str(p, "\npq_level="); p = p_u64(p, (u64)rk_cvbs_pq_level());
        p = p_str(p, "\npq_snr_cdb="); p = p_s64(p, (s64)rk_cvbs_pq_snr_cdb());
        p = p_str(p, "\npq_clicks="); p = p_u64(p, (u64)rk_cvbs_pq_clicks());
        p = p_str(p, "\nchroma_pct="); p = p_u64(p, (u64)rk_cvbs_chroma_pct());
    }
    st_demod_us = 0;
    p = p_str(p, "\nscan=");
    for (u32 i = 0; i < g_scan_n; i++) {
        p = p_u64(p, g_scan[i].mhz); p = p_str(p, ":"); p = p_s64(p, g_scan[i].dbm);
        if (i + 1u < g_scan_n) p = p_str(p, ",");
    }
    p = p_str(p, "\n");
    char path[200]; scpy(path, g_ipc_dir); scat(path, "/analog.status");
    write_file_atomic(path, buf, (size_t)(p - buf));
    if (g_bench) write_bench_status();
}

/* ------------------------------------------------------------------ on-goggle command file */
/* Vocabulary (OpenDJI analog-menu compatible subset):
 *   set-mode analog [band X ch N] freq F | set-mode digital | search common | search all
 *   set-color 0|1 | live on|off
 *   set-gain auto|stock|<dB> | set-search-hold 0|1 | set-fast-gain 0|1 | set-dc-cal 0|1 |
 *   set-picture auto|sharp|rescue
 *   set-usb-blocks 4|8|16       KiB, G3 only */
static void handle_line_cmd(const char *line)
{
    if (streq(line, "cp-status")) {
        /* the CP mailbox, the bench counters and the CP's stock MPU map, to the log (no cap_log:
         * that stops after 40 lines) */
        struct odji_rsp rsp;
        u32 w[16 + RK_CP_D_N + RK_CP_MPU_DUMP_WORDS];
        u32 *job = w, *diag = w + 16, *mpu = diag + RK_CP_D_N;
        static const char *const names[RK_CP_D_N] = {
            "AP cp not ready", "AP push timeout", "AP job error", "AP drain timeout",
            "AP overrun", "AP dma timeout", "AP wait max cycles", "AP jobs",
            "CP last job cycles", "CP max job cycles", "CP jobs", "CP last job samples",
            "CP min job cycles (1024)", "AP phase last", "AP phase max", "AP push gap last",
            "AP push gap max" };
        if (pause_video() != 0) return;
        int ok = s2_cmd(CMD_R32, RK_CP_MAILBOX, 14, 0, 0, NULL, 0, &rsp, job, 14 * 4, 2000) == 0 &&
                 !rsp.status && rsp.len == 14 * 4 &&
                 s2_cmd(CMD_R32, RK_CP_DIAG, RK_CP_D_N, 0, 0, NULL, 0, &rsp, diag, RK_CP_D_N * 4,
                        2000) == 0 && !rsp.status && rsp.len == RK_CP_D_N * 4 &&
                 s2_cmd(CMD_R32, RK_CP_MPU_DUMP, RK_CP_MPU_DUMP_WORDS, 0, 0, NULL, 0, &rsp, mpu,
                        RK_CP_MPU_DUMP_WORDS * 4, 2000) == 0 && !rsp.status &&
                 rsp.len == RK_CP_MPU_DUMP_WORDS * 4;
        if (!ok) { out_str("cp-status: read failed\n"); reset_video(); return; }
        char b[128], *p;
        static const char *const jn[4] = { "ready", "request", "done", "error" };
        for (int i = 0; i < 4; i++) {
            p = p_str(b, "cp-status: job "); p = p_str(p, jn[i]); p = p_str(p, " 0x");
            p = p_hex4(p, job[i] >> 16); p = p_hex4(p, job[i] & 0xffffu); p = p_str(p, "\n"); *p = 0; out_str(b);
        }
        for (int i = 0; i < RK_CP_D_N; i++) {
            p = p_str(b, "cp-status: "); p = p_str(p, names[i]); p = p_str(p, " ");
            p = p_s64(p, diag[i]); p = p_str(p, "\n"); *p = 0; out_str(b);
        }
        static const char *const mn[4] = { "MPU_TYPE", "MPU_CTRL", "CCR", "RNR" };
        for (int i = 0; i < 4; i++) {
            p = p_str(b, "cp-status: CP "); p = p_str(p, mn[i]); p = p_str(p, " 0x");
            p = p_hex4(p, mpu[i] >> 16); p = p_hex4(p, mpu[i] & 0xffffu); p = p_str(p, "\n"); *p = 0; out_str(b);
        }
        for (int r = 0; r < 16; r++) {
            p = p_str(b, "cp-status: CP MPU region "); p = p_s64(p, r);
            p = p_str(p, " RBAR 0x"); p = p_hex4(p, mpu[4 + 2 * r] >> 16); p = p_hex4(p, mpu[4 + 2 * r] & 0xffffu);
            p = p_str(p, " RASR 0x"); p = p_hex4(p, mpu[5 + 2 * r] >> 16); p = p_hex4(p, mpu[5 + 2 * r] & 0xffffu);
            p = p_str(p, "\n"); *p = 0; out_str(b);
        }
        /* the AP's own map: RNR selects, RBAR/RASR read it (the stream is paused, so the hook's
         * cache code is not using RNR); RNR back to 12 as the hook leaves it */
        u32 ctrl[2];
        if (s2_cmd(CMD_R32, 0xe000ed94u, 1, 0, 0, NULL, 0, &rsp, ctrl, 4, 2000) == 0 && !rsp.status &&
            s2_cmd(CMD_R32, 0xe000ed14u, 1, 0, 0, NULL, 0, &rsp, ctrl + 1, 4, 2000) == 0 && !rsp.status) {
            p = p_str(b, "cp-status: AP MPU_CTRL 0x"); p = p_hex4(p, ctrl[0] >> 16); p = p_hex4(p, ctrl[0] & 0xffffu);
            p = p_str(p, " CCR 0x"); p = p_hex4(p, ctrl[1] >> 16); p = p_hex4(p, ctrl[1] & 0xffffu);
            p = p_str(p, "\n"); *p = 0; out_str(b);
        }
        for (u32 r = 0; r < 16; r++) {
            u32 kv[2] = { 0xe000ed98u, r }, rr[2];
            if (s2_cmd(CMD_W32_BATCH, 1, 0, 0, 0, kv, 8, &rsp, NULL, 0, 1000) != 0 || rsp.status != 1 ||
                s2_cmd(CMD_R32, 0xe000ed9cu, 2, 0, 0, NULL, 0, &rsp, rr, 8, 2000) != 0 || rsp.status) {
                out_str("cp-status: AP MPU read failed\n");
                break;
            }
            p = p_str(b, "cp-status: AP MPU region "); p = p_s64(p, r);
            p = p_str(p, " RBAR 0x"); p = p_hex4(p, rr[0] >> 16); p = p_hex4(p, rr[0] & 0xffffu);
            p = p_str(p, " RASR 0x"); p = p_hex4(p, rr[1] >> 16); p = p_hex4(p, rr[1] & 0xffffu);
            p = p_str(p, "\n"); *p = 0; out_str(b);
        }
        {
            u32 kv[2] = { 0xe000ed98u, 12u };
            s2_cmd(CMD_W32_BATCH, 1, 0, 0, 0, kv, 8, &rsp, NULL, 0, 1000);
        }
        reset_video();
        return;
    }
    if (starts_with(line, "set-gain ")) {
        /* set-gain auto | stock | <dB -40..20> */
        const char *a = line + 9;
        int db = GAIN_NONE;
        if (streq(a, "auto")) { g_gain_mode = 1; gain_reset_loop(); db = gain_initial(); }
        else if (streq(a, "stock")) { g_gain_mode = 0; }
        else {
            int neg = *a == '-';
            int v = (int)parse_u32(neg ? a + 1 : a, NULL);
            g_gain_mode = 2;
            g_gain_fixed = gain_clamp(neg ? -v : v);
            db = g_gain_fixed;
        }
        if (g_gain_ok && S.mode == MODE_ANALOG) {
            /* stock gain: release the hold so the stock sweep runs; back from stock: hold
             * first, then the write below opens the held window with the new gain */
            if (search_hold_wanted() != ldi(&g_search_held)) search_hold_set((u32)search_hold_wanted());
            if (ldi(&g_stream_want)) sti(&g_gain_want, db);   /* the reader writes it between windows */
            else if (gain_write_idle(db) == 0) sti(&g_gain_want, db);
        }
    } else if (starts_with(line, "s2prof ")) {
        g_s2prof_on = parse_u32(line + 7, NULL) != 0u;
    } else if (starts_with(line, "record ")) {
        u32 mb = parse_u32(line + 7, NULL);
        if (mb >= 1u && mb <= REC_MAX_MB) rec_arm(mb << 20);
    } else if (starts_with(line, "set-mode analog")) {
        const char *f = line;
        u32 mhz = 0;
        for (; *f; f++) if (starts_with(f, "freq ")) { mhz = parse_u32(f + 5, NULL); break; }
        g_tune_error = tune_to(mhz);
        if (!g_tune_error) S.live = 1;
    } else if (starts_with(line, "set-mode digital")) {
        g_tune_error = 0;
        go_digital();
    } else if (starts_with(line, "search")) {
        static u16 list[MAX_SCAN];
        int all = starts_with(line, "search all");
        int no_tune = 0;
        for (const char *q = line; *q; q++) if (starts_with(q, "no-tune")) { no_tune = 1; break; }
        u32 n = build_band_list(list, all);
        scan_list(list, n, all);
        if (!no_tune && g_scan_n && S.mode != MODE_ANALOG) {
            s32 best = -200; u32 bi = 0;
            for (u32 i = 0; i < g_scan_n; i++) if (g_scan[i].dbm > best) { best = g_scan[i].dbm; bi = i; }
            if (tune_to(g_scan[bi].mhz) == 0) S.live = 1;
        }
    } else if (starts_with(line, "set-picture ")) {
        /* docs/PICTURE-PLAN.md: sharp = the old pixels, auto = noise-adaptive, rescue = grey and
         * the strongest filter */
        const char *a = line + 12;
        rk_cvbs_set_picture(starts_with(a, "sharp") ? 0 : starts_with(a, "rescue") ? 2 : 1);
    } else if (starts_with(line, "set-bw ")) {
        const char *a = line + 7;
        g_bw_mode = starts_with(a, "10") ? RK_BW_MODE_10M : RK_BW_MODE_20M;
        u32 next_bw = rk_bw_code(g_bw_mode, g_bw20_cap);
        if (S.mode == MODE_ANALOG && next_bw != g_bw_cur) (void)apply_bw(next_bw);
    } else if (starts_with(line, "set-usb-blocks ")) {
        const u32 requested = parse_u32(line + 15, NULL);
        const int kib = requested == 4u || requested == 8u ? (int)requested : 16;
        if (kib != g_usb_kib) {
            g_usb_kib = kib;
            /* the main loop starts the stream again, with the new size */
            if (S.mode == MODE_ANALOG && S.live && pause_video() == 0) reset_video();
        }
    } else if (starts_with(line, "set-std ")) {
        S.std_mode = starts_with(line + 8, "pal") ? 2u : (starts_with(line + 8, "ntsc") ? 1u : 0u);
        apply_std(S.std_mode);
    } else if (starts_with(line, "set-fast-gain ")) {
        g_fast_gain_cfg = parse_u32(line + 14, NULL) ? 1 : 0;   /* from the next stream request */
    } else if (starts_with(line, "set-search-hold ")) {
        g_search_hold_cfg = parse_u32(line + 16, NULL) ? 1 : 0;
        if (S.mode == MODE_ANALOG) search_hold_set((u32)g_search_hold_cfg);
    } else if (starts_with(line, "set-dc-cal ")) {
        g_dc_slow_cfg = parse_u32(line + 11, NULL) ? 1 : 0;
        if (S.mode == MODE_ANALOG) dc_cal_set((u32)g_dc_slow_cfg);
    } else if (starts_with(line, "set-color ")) {
        S.color = parse_u32(line + 10, NULL) ? 1u : 0u;
    } else if (starts_with(line, "live on")) {
        S.live = 1;
    } else if (starts_with(line, "live off")) {
        S.live = 0;
    }
}

static void poll_cmd_file(void)
{
    char path[200]; scpy(path, g_ipc_dir); scat(path, "/analog.cmd");
    static char buf[2048];
    int n = read_file(path, buf, sizeof(buf) - 1);
    if (n <= 0) return;
    buf[n] = 0;
    if (sys_unlink(path) != 0) return;
    char *s = buf;
    while (*s) {
        char *e = s;
        while (*e && *e != '\n') e++;
        char save = *e; *e = 0;
        if (*s) handle_line_cmd(s);
        if (!save) break;
        s = e + 1;
    }
}

/* ------------------------------------------------------------------ main */
static s32 parse_s32(const char *s, const char **end)
{
    while (*s == ' ') s++;
    int neg = (*s == '-');
    if (neg) s++;
    u32 v = parse_u32(s, end);
    return neg ? -(s32)v : (s32)v;
}

/* <ipc>/agc_src "addr shift mask", <ipc>/agc_table lines "state centi-dB" */
static void load_agc_files(void)
{
    static char t[4096];
    char path[200];
    scpy(path, g_ipc_dir); scat(path, "/agc_src");
    int n = read_file(path, t, 63);
    if (n > 0) {
        t[n] = 0;
        const char *q = t;
        u32 a = parse_u32(q, &q), sh = parse_u32(q, &q), m = parse_u32(q, NULL);
        if (a) {
            if (a != g_agc_src.addr || sh != g_agc_src.shift || m != g_agc_src.mask) g_agc_src.sent = 0;
            g_agc_src.addr = a; g_agc_src.shift = sh; g_agc_src.mask = m ? m : 0xffu; g_agc_src.have = 1;
        }
    }
    scpy(path, g_ipc_dir); scat(path, "/agc_table");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        for (u32 i = 0; i < 128u; i++) { g_agc_cdb_ok[i] = 0; g_agc_cdb[i] = 0; }
        const char *q = t;
        while (*q) {
            while (*q == ' ' || *q == '\n' || *q == '\r') q++;
            if (!*q) break;
            if (*q == '#') { while (*q && *q != '\n') q++; continue; }
            u32 st = parse_u32(q, &q);
            s32 cdb = parse_s32(q, &q);
            if (st < 127u) { g_agc_cdb[st + 1u] = cdb; g_agc_cdb_ok[st + 1u] = 1; }
            while (*q && *q != '\n') q++;
        }
    }
}

static void load_config_files(void)
{
    char path[200];
    scpy(path, g_ipc_dir); scat(path, "/l1c.cfg");
    if (read_file(path, g_cfg_blob, RK_CFG_BYTES) == (int)RK_CFG_BYTES) g_cfg_have = 1;
    scpy(path, g_ipc_dir); scat(path, "/band4");
    char t[32];
    int n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_band4_expanded = starts_with(t, "expanded"); }
    load_agc_files();
    /* gateb: 1 = arm gate B (re-park the analog tune) after each tune; 0 = off (default). */
    scpy(path, g_ipc_dir); scat(path, "/gateb");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_gateb_cfg = parse_u32(t, NULL) ? 1u : 0u; }
    /* decim: 2 = half-rate mono demod to shed ~half the decode CPU; 1 = off (default). Takes
     * effect at the next analog start (reset_video drains the threads before re-init). */
    scpy(path, g_ipc_dir); scat(path, "/bench");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        g_bench = parse_u32(t, NULL) != 0;
        if (g_bench) g_s2_bench_modes |= RK_FM_BENCH_FLAG;
    }
    scpy(path, g_ipc_dir); scat(path, "/s2_async_usb");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; if (parse_u32(t, NULL)) g_s2_bench_modes |= RK_FM_ASYNC_USB_FLAG; }
    scpy(path, g_ipc_dir); scat(path, "/s2_dma_halves");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; if (parse_u32(t, NULL)) g_s2_bench_modes |= RK_FM_DMA_HALVES_FLAG; }
    scpy(path, g_ipc_dir); scat(path, "/low_latency_jobs");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_low_latency_jobs = parse_u32(t, NULL) != 0; }
    scpy(path, g_ipc_dir); scat(path, "/sync_field_end");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_sync_field_end = parse_u32(t, NULL) != 0; }
    scpy(path, g_ipc_dir); scat(path, "/shed_lines");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; u32 v = parse_u32(t, NULL); if (v <= 380u) g_shed_lines = v; }
    scpy(path, g_ipc_dir); scat(path, "/shed_us");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; u32 v = parse_u32(t, NULL); if (v <= 100000u) g_shed_us = v; }
    scpy(path, g_ipc_dir); scat(path, "/backlog_skip");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        u32 blocks = parse_u32(t, NULL);
        if (blocks >= 2u && blocks <= 40u) {
            g_sb_skip = blocks;
            g_sb_keep = blocks / 3u ? blocks / 3u : 1u;
            g_sb_skip_override = 1;
        }
    }
    scpy(path, g_ipc_dir); scat(path, "/backlog_skip_us");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        u32 us = parse_u32(t, NULL);
        if (us >= 2000u && us <= 100000u) g_sb_skip_us = us;
    }
    scpy(path, g_ipc_dir); scat(path, "/short_blocks");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_short_blocks = (int)parse_u32(t, NULL); }
    scpy(path, g_ipc_dir); scat(path, "/usb_window_blocks");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        u32 blocks = parse_u32(t, NULL);
        if (blocks == 128u || blocks == 256u) g_usb_window_blocks = blocks;
    }
    scpy(path, g_ipc_dir); scat(path, "/s2prof");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_s2prof_on = parse_u32(t, NULL) != 0u; }
    scpy(path, g_ipc_dir); scat(path, "/usb_tx_pool");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        u32 kib = parse_u32(t, NULL);
        if (kib == 0u || kib == 8u || kib == 16u || kib == 32u) {
            if (!g_usb_pool.have || g_usb_pool.want != kib * 1024u) g_usb_pool.sent = 0;
            g_usb_pool.want = kib * 1024u;
            g_usb_pool.have = 1;
        }
    }
    /* The viewer arms beam.enabled only after matching the panel clock. */
    g_beam_enabled = g_canvas_viewer;
    scpy(path, g_ipc_dir); scat(path, "/decode_thread");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        u32 k = parse_u32(t, NULL);
        g_decode_thread = (int)(k > DECODE_WORKERS_MAX ? DECODE_WORKERS_MAX : k);
    }
    scpy(path, g_ipc_dir); scat(path, "/rt_prio");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_rt_prio = (int)parse_u32(t, NULL); }
    /* colour: 1 (default) ACC + phase colour killer + NTSC setup, 0 the old colour path */
    scpy(path, g_ipc_dir); scat(path, "/cvbs_acc");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_acc(parse_u32(t, NULL) != 0); }
    /* colour level in percent of the calibrated one (cvbs_acc=1), 10..300, default 100 */
    scpy(path, g_ipc_dir); scat(path, "/chroma_pct");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_chroma_pct(parse_u32(t, NULL)); }
    /* Noisy-signal colour: ACC hold in lines and the PQ colour floor in tenths of a dB.
     * Defaults 60 / 5.0 dB (G3); the N3 bench uses 240 / 2.0 dB. */
    scpy(path, g_ipc_dir); scat(path, "/acc_hold");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_acc_hold((int)parse_u32(t, NULL)); }
    scpy(path, g_ipc_dir); scat(path, "/pq_col_lo");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_pq_col_lo((float)parse_u32(t, NULL) / 10.0f); }
    scpy(path, g_ipc_dir); scat(path, "/pq_col_hi");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_pq_col_hi((float)parse_u32(t, NULL) / 10.0f); }
    scpy(path, g_ipc_dir); scat(path, "/pq_click_w");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_pq_click_w(parse_u32(t, NULL)); }
    scpy(path, g_ipc_dir); scat(path, "/black_lift");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_black_lift(parse_u32(t, NULL)); }
    scpy(path, g_ipc_dir); scat(path, "/pq_core");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; rk_cvbs_set_pq_core(parse_u32(t, NULL)); }
    scpy(path, g_ipc_dir); scat(path, "/ntsc_setup");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) {
        t[n] = 0;
        if (starts_with(t, "off") || t[0] == '0') rk_cvbs_set_setup_mode(0);
        else if (starts_with(t, "on") || t[0] == '1') rk_cvbs_set_setup_mode(1);
        else rk_cvbs_set_setup_mode(2);
    }
    /* RX-away fence threshold in level codes (0.376 dB each); 0 disables. Default g_fence_drop. */
    scpy(path, g_ipc_dir); scat(path, "/rx_fence");
    n = read_file(path, t, sizeof(t) - 1);
    if (n > 0) { t[n] = 0; g_fence_drop = parse_u32(t, NULL); }

}

static void usage(void)
{
    out_str("rk_analogd " RK_VERSION " - Raven receiver daemon (receive-only)\n"
            "  rk_analogd [--ipc DIR] [--freq MHZ] [--live] [--band4]\n"
            "  DIR holds l1c.cfg, band4, analog.cmd, analog.status, scan-results.txt, sdr-canvas.bin\n");
}

/* SIGTERM/SIGINT: finish the capture on the wire before exiting. */
static void on_term(int sig) { (void)sig; g_quit = 1; }
struct k_sigaction { void (*handler)(int); u64 flags; void (*restorer)(void); u64 mask; };

int c_main(int argc, char **argv)
{
    u32 start_freq = 0u;
    int canvas_fd = -1;
    u32 decode_width = RK_CANVAS_WIDTH, chroma_quarter = 0;
    for (int i = 1; i < argc; i++) {
        if (streq(argv[i], "--ipc") && i + 1 < argc) {
            if (slen(argv[i + 1]) >= sizeof(g_ipc_dir)) return 2;
            scpy(g_ipc_dir, argv[++i]);
        }
        else if (streq(argv[i], "--help")) { usage(); return 0; }
        else if (streq(argv[i], "--freq") && i + 1 < argc) { start_freq = parse_u32(argv[++i], NULL); }
        else if (streq(argv[i], "--chroma-quarter") && i + 1 < argc) { chroma_quarter = parse_u32(argv[++i], NULL); }
        else if (streq(argv[i], "--sampling") && i + 1 < argc) { g_sampling = parse_u32(argv[++i], NULL); }
        else if (streq(argv[i], "--decode-width") && i + 1 < argc) { decode_width = parse_u32(argv[++i], NULL); }
        else if (streq(argv[i], "--canvas-fd") && i + 1 < argc) { canvas_fd = (int)parse_u32(argv[++i], NULL); }
        else if (streq(argv[i], "--canvas-event") && i + 1 < argc) { g_canvas_event = (int)parse_u32(argv[++i], NULL); }
        else if (streq(argv[i], "--live")) { S.live = 1; }
        else if (streq(argv[i], "--band4")) { g_band4_expanded = 1; }
        else { usage(); return 1; }
    }
    /* Any absolute directory is accepted: the N3 /dev is a read-only devtmpfs, and the
     * standalone runtime's run root (and /data/local/tmp for a bench run) is on the data
     * partition. The files are ephemeral either way; the absolute-path check and O_NOFOLLOW
     * keep the old guarantees. */
    if (g_ipc_dir[0] != '/') {
        out_str("error: --ipc must be an absolute path\n");
        return 2;
    }
    sys_mkdir(g_ipc_dir, 0700);
    {
        s64 dir = sys_open(g_ipc_dir, O_RDONLY | O_CLOEXEC | O_DIRECTORY | O_NOFOLLOW, 0);
        if (dir < 0) {
            out_str("error: IPC directory is not usable\n");
            return 2;
        }
        sys_close((int)dir);
    }
    {
        struct k_sigaction sa = { on_term, 0, 0, 0 };
        sc6(134 /* rt_sigaction */, 15 /* SIGTERM */, (u64)&sa, 0, 8, 0, 0);
        sc6(134 /* rt_sigaction */, 2 /* SIGINT */, (u64)&sa, 0, 8, 0, 0);
    }
    S.t_start = now_ms();
    S.dbm = -115;
    S.ant = 0u;
    S.color = 1u;
    if (canvas_fd > 2 && g_canvas_event > 2 && canvas_fd != g_canvas_event) {
        s64 size = sc6(SYS_lseek, canvas_fd, 0, 2 /* SEEK_END */, 0, 0, 0);
        if (size == (s64)sizeof(*g_shared_canvas)) {
            s64 address = sc6(SYS_mmap, 0, sizeof(*g_shared_canvas), 3 /* read/write */,
                              1 /* shared */, canvas_fd, 0);
            if (address > 0) g_shared_canvas = (struct rk_canvas_shared *)(uintptr_t)address;
        }
        sys_close(canvas_fd);
    }
    if (g_shared_canvas) {
        g_canvas_viewer = 1;
    } else {
        if (g_canvas_event > 2) sys_close(g_canvas_event);
        g_canvas_event = -1;
        /* no viewer: the same slots in private memory; only a preview goes to the file canvas */
        s64 address = sc6(SYS_mmap, 0, sizeof(*g_shared_canvas), 3 /* read/write */,
                          0x22 /* private anonymous */, (u64)-1, 0);
        if (address <= 0) { out_str("rk_analogd: cannot allocate the field canvas\n"); return 1; }
        g_shared_canvas = (struct rk_canvas_shared *)(uintptr_t)address;
    }
    canvas_path_setup();
    rk_cvbs_set_line_sink(scale_decoded_line);
    rk_cvbs_set_nv12_target(nv12_line_target);
    if (g_canvas_viewer) g_field_width = rk_cvbs_set_width(decode_width);
    rk_cvbs_set_chroma_quarter(chroma_quarter != 0u);
    /* Match the requested session, never switch filters on a live rate fallback. */
    g_chroma_columns = rk_cvbs_set_detail960(g_canvas_viewer && !g_sampling && g_field_width == 960u);
    load_config_files();
    if (!g_sync_field_end) rk_cvbs_set_field_end(field_end_async);
    if (!g_cfg_have) out_str("warning: no l1c.cfg yet - RF commands wait for l1c.cfg\n");

    (void)sc6(SYS_pipe2, (u64)g_wake_fd, O_NONBLOCK | O_CLOEXEC, 0, 0, 0, 0);
    out_str("rk_analogd " RK_VERSION " started\n");

    if (s2_ensure() != 0) out_str("warning: Sparrow2 bulk10 not available yet (hook not running?)\n");
    if (start_freq && tune_to(start_freq) != 0) out_str("warning: initial tune failed\n");

    u64 last_cmd_poll = 0, last_status = 0, retry_usb_at = 0;
    while (!g_quit) {
        if (g_wake_fd[0] >= 0) {
            struct pollfd pf = { g_wake_fd[0], 1, 0 };
            struct timespec to = { 0, stream_live() ? 5000000 : 50000000 };
            if (sc6(SYS_ppoll, (u64)&pf, 1, (u64)&to, 0, 8, 0) > 0 && (pf.revents & 1)) {
                u8 drain[32];
                while (sys_read(g_wake_fd[0], drain, sizeof(drain)) > 0) {}
            }
        } else {
            nap_us(stream_live() ? 5000u : 50000u);
        }
        u64 t = now_ms();
        /* Publish completed fields before periodic command/status/capture file I/O so
         * filesystem latency on /dev or /data never delays canvas handoff to analog_view. */
        if (stream_live()) {
            /* continuous stream: the threads do the work, the main thread draws */
            static u32 seen_seq, rendered_seq, seen_epoch;
            static u64 last_render, last_field_ms;
            static u32 seen_gain_changes;
            if (seen_gain_changes != ld_acq(&g_gain_changes)) {
                /* the gap of our own gain write is not overload: no fallback to Standard for it */
                seen_gain_changes = ld_acq(&g_gain_changes);
                g_sampling_guard = (struct rk_sampling_guard){t, sampling_gaps(), sampling_losses(), 0};
            }
            if (g_sampling_flags && ldi(&g_stream_want) &&
                rk_sampling_overloaded(&g_sampling_guard, t, sampling_gaps(), sampling_losses()))
                st_rel(&g_sampling_fallback, 1u);
            if (g_sampling_flags && ld_acq(&g_sampling_fallback)) {
                if (pause_video() != 0) continue;
                reset_video();
                g_sampling_flags = 0;
                out_str("Sampling: returning to Standard for this session\n");
            }
            if (g_demod_init && S.std_mode) apply_std(S.std_mode);
            if (!ldi(&g_stream_want) && !ldi(&g_reader_busy) &&
                t >= __atomic_load_n(&g_quad_retry_at, __ATOMIC_ACQUIRE)) {
                u32 caps = hook_caps();
                sti(&g_fast_gain_cap, (caps & RK_FM_CAP_FAST_GAIN) != 0u);
                sti(&g_search_hold_cap, (caps & RK_FM_CAP_SEARCH_HOLD) != 0u);
                if (!(caps & RK_FM_CAP_CP_FUSION) || ldi(&g_quad_failed)) {
                    out_str("CP Fusion unavailable or stream failed; receiver stopped\n");
                    sti(&g_quad_failed, 1);
                    S.live = 0;
                    continue;
                }
                /* the hold did not take at the tune: again, fast gain needs it */
                if (search_hold_wanted() && !ldi(&g_search_held)) search_hold_set(1);
                /* all four chains as IQ8X4 records; the hook checks rate and layout first.
                 * The N3 always uses 8 KiB USB blocks, the G3 the menu's choice: 8/4 KiB double/quadruple
                 * the drains relative to 16 KiB, and at 20 MHz the Sparrow2 has the least room for them. */
                int blocks = !g_bw20_cap ? 2 : g_usb_kib == 4 ? 3 : g_usb_kib == 8 ? 2 : 1;
                if (g_short_blocks >= 0) blocks = g_short_blocks;
                int wide = g_canvas_viewer && g_bw20_cap && g_bw_cur == RK_BW_CODE_20M;
                if (wide && g_sampling && !(caps & RK_FM_CAP_SAMPLING))
                    st_rel(&g_sampling_fallback, 1u);
                u32 flags = rk_fm_select_rate(g_sampling, caps, wide, ld_acq(&g_sampling_fallback));
                if (g_demod_init && g_sample_hz != rk_fm_rate(flags)) {
                    if (pause_video() != 0) continue;
                    reset_video();
                }
                /* Full fills a block twice as fast: one size up keeps the block's time (16 KiB at Standard,
                 * 32 KiB at Full: 1.07 ms) and halves the Sparrow2's work per block. */
                if ((flags & RK_FM_FULL_FLAG) && g_short_blocks < 0 && blocks > 0) blocks--;
                g_sampling_flags = flags;
                if (!g_demod_init) {
                    g_sample_hz = rk_fm_rate(flags);
                    fm_cvbs_init(&g_demod, g_sample_hz, (int)S.color);
                    g_demod_init = 1;
                    if (S.std_mode) apply_std(S.std_mode);
                    __atomic_add_fetch(&g_sampling_epoch, 1u, __ATOMIC_RELEASE);
                }
                g_sampling_guard = (struct rk_sampling_guard){t, sampling_gaps(), sampling_losses(), 0};
                st_rel(&g_stream_modes, g_s2_bench_modes | rk_fm_block_mode(caps, blocks) | flags);
                if (g_agc_src.have && !g_agc_src.sent) {
                    struct odji_rsp rsp;
                    u32 e = 0;
                    if (s2_cmd(CMD_SET_AGC, g_agc_src.addr, g_agc_src.shift, g_agc_src.mask, 0, NULL, 0,
                               &rsp, &e, sizeof(e), 2000) == 0 && rsp.status == 0u) g_agc_src.sent = 1;
                    else { g_agc_src.have = 0; out_str("agc: hook rejected the AGC source\n"); }
                }
                if (g_usb_pool.have && !g_usb_pool.sent) {
                    struct odji_rsp rsp;
                    u32 out[4] = {0};
                    g_usb_pool.sent = 1;   /* once per setting: an old hook answers ST_UNKNOWN */
                    if (s2_cmd(CMD_USB_TX_POOL, g_usb_pool.want, 0, 0, 0, NULL, 0,
                               &rsp, out, sizeof(out), 2000) == 0) {
                        g_usb_pool.status = rsp.status;
                        if (rsp.status == 0u) g_usb_pool.bytes = out[0];
                        else out_str("usb_tx_pool: hook kept the stock driver buffers\n");
                    } else {
                        g_usb_pool.status = 0xffffffffu;
                    }
                }
                stream_threads_start();
                sti(&g_stream_want, 1);
            }
            u32 sq = __atomic_load_n(&g_disp_seq, __ATOMIC_ACQUIRE);
            u64 nu = now_us();
            u32 epoch = ld_acq(&g_disp_epoch);
            if (seen_epoch != epoch) {
                seen_epoch = epoch;
                last_field_ms = 0;
            }
            if (sq != seen_seq) { last_field_ms = now_ms(); seen_seq = sq; }
            S.locked = (ldi(&g_stream_synced) && last_field_ms && now_ms() - last_field_ms < 500u) ? 1u : 0u;
            {   /* signal from the hook's block level (+ the AGC table when there is one) */
                static u32 last_seq;
                static u64 lvl_ms;
                u32 lw = ld_acq(&g_lvl);
                if ((lw >> 16) != last_seq) { last_seq = lw >> 16; lvl_ms = now_ms(); }
                if (lw && now_ms() - lvl_ms < 500u) {
                    u32 lv = lw & 0xffu, gc = (lw >> 8) & 0x7fu;
                    /* level = 8 log2 <|x|^2> -> dB = lv * 3.0103 / 8; rms_to_dbm ~ -102 + 20 log10 rms */
                    s32 cdb = (s32)lv * 37629 / 1000 - 10200;          /* centi-dBm */
                    if (gc && g_agc_cdb_ok[gc]) cdb -= g_agc_cdb[gc];
                    s32 d = cdb / 100;
                    S.dbm = d < -115 ? -115 : (d > -20 ? -20 : d);
                    S.agc = gc;
                    S.level = lv;
                } else {
                    S.dbm = -115;
                }
            }
            S.hsync = S.locked ? 100u : 0u;
            S.std = S.locked ? (u32)g_demod.detected_std : 0u;
            /* A decoded field (including weak, unlocked video) wins over raw FM.
             * Drop unused previews promptly so they cannot survive a retune. */
            int preview = rk_preview_ready(&g_preview);
            if (preview && (S.locked || (last_field_ms && now_ms() - last_field_ms < 40u))) {
                rk_preview_release(&g_preview);
                preview = 0;
            }
            if (S.live && sq != rendered_seq && nu - last_render >= RENDER_MIN_US) {
                rendered_seq = sq;
                last_render = nu;
                u32 dsq = ld_acq(&g_disp_direct_seq);
                if (g_canvas_viewer && dsq && (s32)(dsq - sq) >= 0) {
                    /* Field already published directly by field_done(); only refresh OSD state. */
                    struct rk_osd_state *osd = &g_shared_canvas->osd;
                    rk_osd_write_begin(osd);
                    osd_state(osd, S.locked, S.std);
                    rk_osd_write_end(osd);
                    S.n_frames++;
                    S.frames++;
                } else {
                    render_canvas(0);
                    S.t_render += now_us() - nu; S.n_frames++;
                    S.frames++;
                }
            } else if (S.live && preview && nu - last_render >= RENDER_MIN_US) {
                last_render = nu;
                render_canvas(1);
            } else if (S.live && now_ms() - last_field_ms > 300u && nu - last_render >= 200000u) {
                last_render = nu;          /* no fields: keep the canvas fresh while waiting on stream */
                render_canvas(0);
            }
        } else if (ldi(&g_stream_want)) {
            stream_pause();
            st_rel(&g_disp_direct_seq, 0u);
            S.locked = 0;
            S.hsync = 0;
        }
        if (!stream_live() && S.live && S.mode == MODE_ANALOG) {
            /* stream not up yet (or lost): still publish the analog canvas (NO VIDEO) so the viewer
             * shows our OSD instead of its own "waiting" screen */
            static u64 last_wait_us;
            u64 nw = now_us();
            if (nw - last_wait_us >= 200000u) {
                last_wait_us = nw;
                S.locked = 0;
                S.hsync = 0;
                render_canvas(0);
            }
        }
        if (t - last_cmd_poll >= 100u) { last_cmd_poll = t; poll_cmd_file(); }
        if (S.live && S.mode == MODE_ANALOG && !ldi(&g_reader_busy) && g_usb < 0 && t >= retry_usb_at) {
            retry_usb_at = t + 1000u;
            if (tune_to(S.freq_mhz) < 0) usb_close();
        }
        rec_service();
        if (t - last_status >= 1000u) {
            last_status = t;
            write_status();
        }
    }
    stream_pause();
    usb_close();
    out_str("rk_analogd: stopped\n");
    return 0;
}

__attribute__((naked)) void _start(void)
{
    __asm__ volatile(
        "ldr x0, [sp]\n"
        "add x1, sp, #8\n"
        "bl c_main\n"
        "mov x8, #94\n"
        "svc #0\n");
}
