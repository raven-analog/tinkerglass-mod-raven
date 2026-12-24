/*
 * video0_plane.h — Present Raven directly on DJI's native VIDEO0 NV12 plane
 * beneath DJI's GRAPH0 OSD/menus (core.display gui_hide lease with alpha=255).
 *
 * HAL struct offsets & ION/VIDEO0 sequence from Tinkerglass mods/analog/view/screen.c
 * (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_VIDEO0_PLANE_H
#define RK_VIDEO0_PLANE_H

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/system_properties.h>
#include <time.h>
#include <unistd.h>
#ifdef __aarch64__
#include <arm_neon.h>
#endif
#include "tg_contract.h"
#include "rk_canvas.h"
#include "ui/raven_overlay.h"

#define V0_PANEL_W 1920
#define V0_PANEL_H 1080
#define V0_VIDEO0  4
#define V0_BUFS    5
#define V0_FRM_SZ  0x330
#define V0_MODE_OWN   1000u
#define V0_MODE_PANEL 0u
enum { V0_T_WORDS = 13, V0_T_H = 4, V0_T_VSYNC = 7, V0_T_VSYNC_END = 8, V0_T_V = 9 };
#define V0_U32(p, o) (*(uint32_t *)((uint8_t *)(p) + (o)))
#define V0_PTR(p, o) (*(void **)((uint8_t *)(p) + (o)))
enum {
    V0_FRM_MEM = 0x20, V0_FRM_FMT = 0x28, V0_FRM_W = 0x38, V0_FRM_H = 0x3c,
    V0_FRM_STRIDE = 0x40, V0_FRM_LUMA_H = 0x4c, V0_FRM_LUMA_SZ = 0x50,
    V0_FRM_UV_STRIDE = 0x5c, V0_FRM_UV_OFF = 0x60, V0_FRM_UV_H = 0x68,
    V0_FRM_UV_SZ = 0x6c, V0_FRM_PLANES = 0xb0, V0_FMT_NV12 = 2
};

typedef struct { const char *name; void *attach, *detach, *rsv; } v0_hal_dev_t;
typedef struct __attribute__((packed)) {
    uint8_t enable, global_alpha, pre_blend, pad0;
    uint32_t alpha;
    uint8_t alg, order, pad1[2];
    uint32_t pos;
    int32_t x, y;
} v0_blend_t;
typedef int (*v0_pop_cb_t)(void *inst, int8_t plane, void *fb, void *user);

enum { V0_FREE = 0, V0_OURS, V0_QUEUED, V0_BEAM_FRONT };
typedef struct {
    void *y;
    uint8_t *uv;
    uint32_t stride;
    void *fb;
    int state;
    uint32_t seq;
    uint64_t submit_us;
} v0_buf_t;

static struct {
    int (*initialize)(v0_hal_dev_t *);
    int (*device_open)(const char *, void *, void **);
    int (*device_start)(void *, void *);
    int (*device_close)(void *);
    int (*mem_alloc)(void *, void **, uint32_t, uint32_t, uint32_t, uint32_t);
    int (*mem_map)(void *, void **);
    int (*mem_sync)(void *, uint32_t);
    int (*display_open)(void *, void **, uint8_t);
    int (*display_close)(void *, void **);
    int (*aquire_plane)(void *, uint8_t, int8_t *);
    int (*release_plane)(void *, int8_t);
    int (*on_frame_cycle)(void *, int8_t, v0_pop_cb_t, void *);
    int (*push_frame)(void *, int8_t, void *);
    int (*blending_set)(void *, int8_t, void *);
    int (*wait_sync)(void *);
    int (*output_ctrl)(void *, uint8_t);
    int (*timing_get)(void *, void *);
    int (*timing_set)(void *, void *);
    int (*mode_get)(void *, void *);
    int (*mode_set)(void *, void *);
} V0H;

static struct {
    void *hal, *ion, *dev, *disp;
    int8_t plane;
    v0_buf_t buf[V0_BUFS];
    pthread_mutex_t mu;
    pthread_mutex_t push_mu;
    uint32_t pushed, returned;
    int lease;
    int standalone;               /* RAM viewer has completed its one GUI negotiation */
    uint64_t marker_until_us;
    int gui_hidden;               /* the GUI plane was hidden directly (no core.display here) */
    int active;
    int return_fd, waiting_for_buffer;
    uint32_t saved_mode;
    int timing_ready;
    int timing_modified;
    struct rk_canvas_shared *bench;
    char lease_path[256], ack_path[256];
    char lease_keys[40];          /* claimed button codes, "28,158" */
} V0 = { .plane = -1, .mu = PTHREAD_MUTEX_INITIALIZER, .push_mu = PTHREAD_MUTEX_INITIALIZER, .lease = -1, .return_fd = -1 };

static char v0_error[128];

static int v0_fail(const char *step, int rc)
{
    snprintf(v0_error, sizeof v0_error, "VIDEO0 %s failed (%d).", step, rc);
    return -1;
}

static uint64_t v0_now_us(void)
{
    struct timespec time;
    if (clock_gettime(CLOCK_MONOTONIC, &time) != 0) return 0u;
    return (uint64_t)time.tv_sec * 1000000u + (uint64_t)time.tv_nsec / 1000u;
}

/* Disable under the callback lock before closing the fd or unmapping the canvas. */
static void v0_observe_returns(int fd, struct rk_canvas_shared *bench)
{
    pthread_mutex_lock(&V0.mu);
    V0.return_fd = fd;
    V0.waiting_for_buffer = 0;
    V0.bench = bench;
    pthread_mutex_unlock(&V0.mu);
}

static int v0_on_pop(void *inst, int8_t plane, void *fb, void *user)
{
    (void)inst; (void)plane; (void)user;
    pthread_mutex_lock(&V0.mu);
    for (int i = 0; i < V0_BUFS; i++) {
        if (V0.buf[i].fb != fb || V0.buf[i].state != V0_QUEUED) continue;
        const uint32_t seq = V0.buf[i].seq;
        __atomic_add_fetch(&V0.returned, 1u, __ATOMIC_RELAXED);
        if (V0.bench && V0.buf[i].submit_us)
            rk_video0_timing_add(&V0.bench->video0_timing[RK_VIDEO0_RETURN],
                                 V0.buf[i].submit_us, v0_now_us());
        V0.buf[i].state = V0_FREE;
        for (int k = 0; k < V0_BUFS; k++) {
            if (V0.buf[k].state == V0_QUEUED && (int32_t)(V0.buf[k].seq - seq) < 0)
                V0.buf[k].state = V0_FREE;
        }
        if (V0.waiting_for_buffer && V0.return_fd >= 0) {
            V0.waiting_for_buffer = 0;
            uint64_t wake = 1u;
            (void)write(V0.return_fd, &wake, sizeof(wake));
        }
        break;
    }
    pthread_mutex_unlock(&V0.mu);
    return 0;
}

/* The lease line: "<pid> alpha=N keys=C,C..." in a fixed 64 bytes, so a rewrite never leaves
 * a tail. keys: the button codes core.display keeps from DJI's UI while it is not busy.
 * Default alpha=255 keeps DJI's OSD over VIDEO0 (G3 with native_ui); RK_GUI_ALPHA=0 hides the
 * stock OSD completely while keeping dji_glasses and omc_keys (5D joystick) alive. */
static ssize_t v0_lease_line(int fd, const char *keys)
{
    char line[64];
    memset(line, ' ', sizeof line);
    const char *ae = getenv("RK_GUI_ALPHA");
    int alpha = (ae && *ae) ? atoi(ae) : 255;
    if (alpha < 0) alpha = 0;
    if (alpha > 255) alpha = 255;
    int n = snprintf(line, sizeof line, "%d alpha=%d keys=%s", (int)getpid(), alpha, keys ? keys : "");
    if (n < 0 || n >= (int)sizeof line - 1) return -1;
    line[n] = ' ';
    line[sizeof line - 1] = '\n';
    return pwrite(fd, line, sizeof line, 0);
}

/* Change the claimed buttons of a held lease (core.display rereads it every loop). */
static inline int v0_lease_keys(const char *keys)
{
    snprintf(V0.lease_keys, sizeof V0.lease_keys, "%s", keys ? keys : "");
    if (V0.lease < 0) return 0;
    return v0_lease_line(V0.lease, V0.lease_keys) == 64 ? 0 : -1;
}

/* The N3 RAM trial runs analog_view on its own: core.display is not in this process, so nobody
 * would acknowledge the GUI lease. Hide DJI's GUI plane directly with the same blending_set
 * core.display uses (alpha 0, per-pixel alpha off), and put it back on exit. */
static int v0_gui_hide_direct(void)
{
    if (V0.gui_hidden) return 0;
    if (!V0H.blending_set || !V0.disp) return -1;
    int ok = 0;
    for (int plane = 5; plane <= 6; plane++) {          /* GRAP0/GRAP1: the stock GUI planes */
        v0_blend_t b = { .enable = 1, .global_alpha = 1, .alpha = 0,
                         .order = (uint8_t)(plane == 6 ? 1 : 2) };
        if (V0H.blending_set(V0.disp, (int8_t)plane, &b) == 0) ok = 1;
    }
    if (ok) V0.gui_hidden = 1;
    return ok ? 0 : -1;
}

static void v0_gui_restore_direct(void)
{
    if (!V0.gui_hidden) return;
    for (int plane = 5; plane <= 6; plane++) {
        v0_blend_t b = { .enable = 1, .global_alpha = 0, .alpha = 255,
                         .order = (uint8_t)(plane == 6 ? 1 : 2) };
        (void)V0H.blending_set(V0.disp, (int8_t)plane, &b);
    }
    V0.gui_hidden = 0;
}

static int v0_lease_take(void)
{
    const char *root = getenv("TG_RUN_ROOT");
    if (!root || !*root) root = TG_PATH_RUN;
    snprintf(V0.lease_path, sizeof V0.lease_path, "%s/%s", root, TG_FILE_GUI_HIDE);
    snprintf(V0.ack_path, sizeof V0.ack_path, "%s/%s", root, TG_FILE_GUI_HIDDEN);
    for (int tries = 0; tries < 10; tries++) {
        int fd = open(V0.lease_path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
        if (fd < 0) return v0_fail("open GUI lease", errno);
        if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
            int rc = errno;
            close(fd);
            return v0_fail("lock GUI lease", rc);
        }
        struct stat a, b;
        if (fstat(fd, &a) || stat(V0.lease_path, &b) || a.st_ino != b.st_ino || a.st_dev != b.st_dev) {
            close(fd);
            continue;
        }
        ssize_t written = ftruncate(fd, 0) < 0 ? -1 : v0_lease_line(fd, V0.lease_keys);
        if (written != 64) {
            int rc = written < 0 ? errno : EIO;
            unlink(V0.lease_path);
            close(fd);
            return v0_fail("write GUI lease", rc);
        }
        for (int i = 0; i < 50; i++) {
            if (access(V0.ack_path, F_OK) == 0) { V0.lease = fd; return 0; }
            usleep(20000);
        }
#ifdef RAVEN_TG_MOD
        unlink(V0.lease_path);
        close(fd);
        return v0_fail("core.display lease timeout", ETIMEDOUT);
#else
        /* No core.display here (N3 RAM trial). Try to hide the GUI ourselves; if the plane is
         * owned by DJI's UI that fails, and the video still presents when the UI is not drawing
         * over it (the flasher stops the stock UI for the trial). Never abort on the lease. */
        (void)v0_gui_hide_direct();
        unlink(V0.lease_path);
        close(fd);
        return 0;
#endif
    }
    return v0_fail("open GUI lease", EAGAIN);
}

static void v0_lease_give(void)
{
    V0.standalone = 0;
    V0.marker_until_us = 0;
    v0_gui_restore_direct();
    if (V0.lease < 0) return;
    unlink(V0.lease_path);
    close(V0.lease);
    V0.lease = -1;
}

/* Called only after VIDEO0 accepted a frame. A standalone viewer without
 * core.display will never own a lease fd. Do not retry its one-second wait
 * for each picture, and do not invent a lease for the menu. */
static int v0_after_submit(void)
{
    if (V0.lease >= 0 || V0.standalone) return 0;
    int rc = v0_lease_take();
#ifdef RK_N3
    if (!rc && !getenv("TG_MOD_ID")) {
        V0.standalone = 1;
        fprintf(stderr, "VIDEO0: standalone, GUI lease=%d, direct blend=%d\n",
                V0.lease >= 0, V0.gui_hidden);
    }
#endif
    return rc;
}

static inline int v0_menu_allowed(void)
{
    if (!V0.active) return 0;
    if (!V0.standalone) return V0.lease >= 0;
    /* A submitted buffer is no evidence that the stock UI has let go of the
     * buttons. Unknown service state must also keep the menu closed. */
    char state[PROP_VALUE_MAX] = "";
    return __system_property_get("init.svc.dji_glasses", state) > 0 && !strcmp(state, "stopped");
}

static int v0_load_hal(void)
{
    if (V0.hal) return 0;
    void *h = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL);
    if (!h) return v0_fail("load display library", ENOENT);
#define V0L(f, n) do { if (!(*(void **)&V0H.f = dlsym(h, n))) return v0_fail(n, ENOSYS); } while (0)
    V0L(initialize, "duss_hal_initialize");
    V0L(device_open, "duss_hal_device_open");
    V0L(device_start, "duss_hal_device_start");
    V0L(device_close, "duss_hal_device_close");
    V0L(mem_alloc, "duss_hal_mem_alloc");
    V0L(mem_map, "duss_hal_mem_map");
    V0L(mem_sync, "duss_hal_mem_sync");
    V0L(display_open, "duss_hal_display_open");
    V0L(display_close, "duss_hal_display_close");
    V0L(aquire_plane, "duss_hal_display_aquire_plane");
    V0L(release_plane, "duss_hal_display_release_plane");
    V0L(on_frame_cycle, "duss_hal_display_register_frame_cycle_callback");
    V0L(push_frame, "duss_hal_display_push_frame");
    V0L(blending_set, "duss_hal_display_plane_blending_set");
#undef V0L
    *(void **)&V0H.wait_sync   = dlsym(h, "duss_hal_display_wait_sync_signal");
    *(void **)&V0H.output_ctrl = dlsym(h, "duss_hal_display_output_ctrl");
    *(void **)&V0H.timing_get  = dlsym(h, "duss_hal_display_timing_detail_get");
    *(void **)&V0H.timing_set  = dlsym(h, "duss_hal_display_timing_detail_set");
    *(void **)&V0H.mode_get    = dlsym(h, "duss_hal_display_timing_get");
    *(void **)&V0H.mode_set    = dlsym(h, "duss_hal_display_timing_set");
    static v0_hal_dev_t devs[3];
    devs[0] = (v0_hal_dev_t){ "/dev/ion0", dlsym(h, "duss_hal_attach_ion_mem"), dlsym(h, "duss_hal_detach_ion_mem"), NULL };
    devs[1] = (v0_hal_dev_t){ "/dev/dji_display", dlsym(h, "duss_hal_attach_disp"), dlsym(h, "duss_hal_detach_disp"), NULL };
    if (!devs[0].attach || !devs[1].attach) return v0_fail("resolve display devices", ENOSYS);
    int rc = V0H.initialize(devs);
    if (rc) return v0_fail("initialize display library", rc);
    uint32_t zero = 0;
    rc = V0H.device_open("/dev/ion0", &zero, &V0.ion);
    if (!rc) rc = V0H.device_start(V0.ion, &zero);
    if (rc) return v0_fail("open display buffers", rc);
    const uint32_t stride = (uint32_t)(V0_PANEL_W + 255) & ~255u;
    const uint32_t size = (stride * V0_PANEL_H * 3u / 2u + 4095u) & ~4095u;
    for (int i = 0; i < V0_BUFS; i++) {
        uint8_t *f = calloc(1, V0_FRM_SZ);
        void *va = NULL;
        if (!f || V0H.mem_alloc(V0.ion, &V0_PTR(f, V0_FRM_MEM), size, 0x80, 0, 0) ||
            V0H.mem_map(V0_PTR(f, V0_FRM_MEM), &va) || !va)
            return v0_fail("allocate display buffers", ENOMEM);
        V0_U32(f, V0_FRM_FMT) = V0_FMT_NV12;
        V0_U32(f, V0_FRM_W) = V0_PANEL_W;
        V0_U32(f, V0_FRM_H) = V0_PANEL_H;
        V0_U32(f, V0_FRM_STRIDE) = stride;
        V0_U32(f, V0_FRM_LUMA_H) = V0_PANEL_H;
        V0_U32(f, V0_FRM_LUMA_SZ) = stride * V0_PANEL_H;
        V0_U32(f, V0_FRM_UV_STRIDE) = stride;
        V0_U32(f, V0_FRM_UV_OFF) = stride * V0_PANEL_H;
        V0_U32(f, V0_FRM_UV_H) = V0_PANEL_H / 2u;
        V0_U32(f, V0_FRM_UV_SZ) = stride * V0_PANEL_H / 2u;
        V0_U32(f, V0_FRM_PLANES) = 2;
        V0.buf[i] = (v0_buf_t){ va, (uint8_t *)va + stride * V0_PANEL_H, stride, f, V0_FREE, 0, 0 };
    }
    V0.hal = h;
    return 0;
}

/* Custom panel timings set DJI's display mode to MODE_OWN (1000). Restoring the saved
 * mode (MODE_PANEL = 0 -> stock 100 Hz) before closing prevents DJI's Album/media player
 * from returning to MODE_OWN with zeroed parameters. */
static void v0_restore_panel_mode(void)
{
    if (!V0.disp) return;
    if (V0.timing_modified && V0H.mode_set) {
        uint32_t w[64] = { V0.saved_mode };
        (void)V0H.mode_set(V0.disp, w);
        V0.timing_modified = 0;
    }
    /* Always guarantee panel output is enabled on restore so OLED never stays black. */
    if (V0H.output_ctrl) (void)V0H.output_ctrl(V0.disp, 1);
}

static void v0_init_panel_timing_state(void)
{
    V0.saved_mode = V0_MODE_PANEL;
    V0.timing_ready = 0;
    V0.timing_modified = 0;
    char build[PROP_VALUE_MAX] = {0};
    if (!__system_property_get("ro.build.version.incremental", build) || strcmp(build, "38460") != 0)
        return;
    if (!V0.disp || !V0H.timing_get || !V0H.timing_set || !V0H.mode_get ||
        !V0H.mode_set || !V0H.output_ctrl || !V0H.wait_sync)
        return;
    uint32_t mw[64] = {0};
    if (V0H.mode_get(V0.disp, mw) == 0) {
        if (mw[0] == V0_MODE_OWN) {
            V0.saved_mode = V0_MODE_PANEL;
            V0.timing_modified = 1;
        } else {
            V0.saved_mode = mw[0];
        }
    }
    uint32_t tw[64] = {0};
    if (V0H.timing_get(V0.disp, tw) != 0) return;
    if (tw[V0_T_H] == 0u) {
        uint32_t def[64] = { V0_MODE_PANEL };
        (void)V0H.mode_set(V0.disp, def);
        usleep(200000);
        memset(tw, 0, sizeof(tw));
        if (V0H.timing_get(V0.disp, tw) != 0) return;
    }
    if (tw[0] == RK_BEAM_PIXEL_KHZ && tw[1] == V0_PANEL_W && tw[6] == V0_PANEL_H)
        V0.timing_ready = 1;
}

static v0_buf_t *v0_borrow_free_buf(void)
{
    if (!V0.active) return NULL;
    v0_buf_t *b = NULL;
    pthread_mutex_lock(&V0.mu);
    for (int i = 0; i < V0_BUFS && !b; i++) {
        if (V0.buf[i].state == V0_FREE && V0.buf[i].y && V0.buf[i].uv && V0.buf[i].stride) {
            V0.buf[i].state = V0_OURS;
            b = &V0.buf[i];
        }
    }
    pthread_mutex_unlock(&V0.mu);
    return b;
}

static void v0_return_free_buf(v0_buf_t *b)
{
    if (!b) return;
    pthread_mutex_lock(&V0.mu);
    if (b->state == V0_OURS)
        b->state = V0_FREE;
    pthread_mutex_unlock(&V0.mu);
}

static inline uint32_t v0_returned_count(void)
{
    return __atomic_load_n(&V0.returned, __ATOMIC_RELAXED);
}

/* Indirectly confirm `front` (submitted when V0.returned == push_ret at push_us) should now
 * be active on scanout: all older V0_QUEUED buffers were popped AND either a pop occurred after
 * push or a panel VSync edge elapsed. (V0H exposes no scanout-FB register, so validate on HW.) */
static int v0_beam_front_active(const v0_buf_t *front, uint64_t push_us,
                                uint32_t push_ret, uint64_t edge_us)
{
    if (!front) return 0;
    if (!V0.active)
        return edge_us > push_us;
    int older_queued = 0;
    uint32_t ret = 0u;
    pthread_mutex_lock(&V0.mu);
    ret = V0.returned;
    for (int i = 0; i < V0_BUFS; i++) {
        if (V0.buf[i].state == V0_QUEUED && (int32_t)(V0.buf[i].seq - front->seq) < 0) {
            older_queued = 1;
            break;
        }
    }
    pthread_mutex_unlock(&V0.mu);
    if (older_queued) return 0;
    return (ret != push_ret) || (edge_us > push_us);
}

/* 1 when a buffer pushed after `front` is on screen or about to be. */
static int v0_beam_front_covered(const v0_buf_t *front)
{
    int covered = 0;
    pthread_mutex_lock(&V0.mu);
    for (int i = 0; i < V0_BUFS && !covered; i++)
        covered = V0.buf[i].state == V0_QUEUED && (int32_t)(V0.buf[i].seq - front->seq) > 0;
    pthread_mutex_unlock(&V0.mu);
    return covered;
}

/* push_mu around both the sequence number and the push: seq is the order the panel gets them in. */
static int v0_push_stage_ex(v0_buf_t *b, int as_front, v0_buf_t *old_front,
                            uint64_t *out_push_us, uint32_t *out_ret)
{
    if (!b || !V0.active || !V0.disp || !V0H.push_frame) return -1;
    if (V0H.mem_sync && b->fb) V0H.mem_sync(V0_PTR(b->fb, V0_FRM_MEM), 1);
    uint64_t submit = v0_now_us();
    pthread_mutex_lock(&V0.push_mu);
    pthread_mutex_lock(&V0.mu);
    if (old_front && old_front->state == V0_BEAM_FRONT)
        old_front->state = V0_QUEUED;
    b->state = as_front ? V0_BEAM_FRONT : V0_QUEUED;
    b->seq = V0.pushed++;
    b->submit_us = submit;
    uint32_t ret_before = V0.returned;
    pthread_mutex_unlock(&V0.mu);
    int r = V0H.push_frame(V0.disp, V0.plane, b->fb);
    pthread_mutex_unlock(&V0.push_mu);
    if (r != 0) {
        pthread_mutex_lock(&V0.mu);
        b->state = V0_FREE;
        if (old_front && old_front->state == V0_QUEUED)
            old_front->state = V0_BEAM_FRONT;
        pthread_mutex_unlock(&V0.mu);
        return -1;
    }
    if (out_push_us) *out_push_us = v0_now_us();
    if (out_ret) *out_ret = ret_before;
    return 0;
}

static int v0_push_stage_frame(v0_buf_t *b)
{
    return v0_push_stage_ex(b, 0, NULL, NULL, NULL);
}

/* Hand a retired beam-raced front buffer back to V0_QUEUED so v0_on_pop reclaims it
 * cleanly at the exact hardware VSync flip when the next whole-field buffer presents. */
static void v0_retire_beam_front(v0_buf_t *front)
{
    if (!front) return;
    pthread_mutex_lock(&V0.mu);
    if (front->state == V0_BEAM_FRONT)
        front->state = V0_QUEUED;
    pthread_mutex_unlock(&V0.mu);
}

static void v0_close_plane(void)
{
    v0_gui_restore_direct();      /* before the display handle goes away */
    if (V0.disp) {
        v0_restore_panel_mode();
        if (V0.plane >= 0) V0H.release_plane(V0.disp, V0.plane);
        V0H.display_close(V0.dev, &V0.disp);
    }
    if (V0.dev) V0H.device_close(V0.dev);
    V0.disp = V0.dev = NULL;
    V0.plane = -1;
    V0.active = 0;
    V0.timing_ready = 0;
    V0.timing_modified = 0;
    v0_lease_give();
}

static int v0_open_plane(int (*should_stop)(void))
{
    if (V0.active) return 0;
    if (v0_load_hal() < 0) return -1;
    uint32_t zero = 0;
    int r = V0H.device_open("/dev/dji_display", &zero, &V0.dev);
    if (!r) r = V0H.display_open(V0.dev, &V0.disp, 0);
    if (r || !V0.disp) { v0_close_plane(); return v0_fail("open display", r ? r : ENODEV); }
    /* DJI's liveview can keep VIDEO0 for several seconds after the O4 link drops. */
    r = -1;
    for (int tries = 0; tries < 125; tries++) {
        if (should_stop && should_stop()) { v0_close_plane(); return -1; }
        int8_t plane = V0_VIDEO0;
        r = V0H.aquire_plane(V0.disp, 6, &plane);
        if (!r && plane == V0_VIDEO0) { V0.plane = plane; break; }
        if (!r) {
            if (plane >= 0) V0H.release_plane(V0.disp, plane);
            r = ENODEV;
            break;
        }
        usleep(200000);
    }
    if (V0.plane != V0_VIDEO0) { v0_close_plane(); return v0_fail("acquire video plane", r); }
    v0_blend_t b = { .enable = 1, .global_alpha = 1, .alpha = 255, .x = 0, .y = 0 };
    r = V0H.blending_set(V0.disp, V0.plane, &b);
    if (!r) r = V0H.on_frame_cycle(V0.disp, V0.plane, v0_on_pop, NULL);
    if (r) {
        v0_close_plane();
        return v0_fail("set up video plane", r);
    }
    pthread_mutex_lock(&V0.mu);
    for (int i = 0; i < V0_BUFS; i++) V0.buf[i].state = V0_FREE;
    __atomic_store_n(&V0.returned, 0u, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&V0.mu);
    v0_init_panel_timing_state();
    V0.active = 1;
#ifdef RK_N3
    if (!getenv("TG_MOD_ID")) V0.marker_until_us = v0_now_us() + 5000000u;
#endif
    return 0;
}

/* Direct 640x360 ARGB -> 1920x1080 NV12 (3x scale directly into ION buffer, zero intermediate copy). */
static void v0_scale3_nv12(const uint32_t *argb, uint8_t *dst_y, uint8_t *dst_uv, uint32_t stride)
{
#ifdef __aarch64__
    const uint8x8_t k_yb = vdup_n_u8(16), k_yg = vdup_n_u8(157), k_yr = vdup_n_u8(47);
    const uint16x8_t k_16 = vdupq_n_u16(16), k_128 = vdupq_n_u16(128);
    for (int y = 0; y < 360; y += 2) {
        const uint8_t *r0 = (const uint8_t *)(argb + y * 640);
        const uint8_t *r1 = (const uint8_t *)(argb + (y + 1) * 640);
        uint8_t *dy = dst_y + (size_t)(y * 3) * stride;
        uint8_t *duv = dst_uv + (size_t)((y / 2) * 3) * stride;
        for (int x = 0; x < 640; x += 8) {
            uint8x8x4_t p0 = vld4_u8(r0 + x * 4);
            uint8x8x4_t p1 = vld4_u8(r1 + x * 4);
            uint8x8_t l0 = vqmovn_u16(vaddq_u16(k_16, vshrq_n_u16(
                vmlal_u8(vmlal_u8(vmlal_u8(k_128, p0.val[0], k_yb), p0.val[1], k_yg), p0.val[2], k_yr), 8)));
            uint8x8_t l1 = vqmovn_u16(vaddq_u16(k_16, vshrq_n_u16(
                vmlal_u8(vmlal_u8(vmlal_u8(k_128, p1.val[0], k_yb), p1.val[1], k_yg), p1.val[2], k_yr), 8)));
            uint8x8x3_t t0 = {{ l0, l0, l0 }}, t1 = {{ l1, l1, l1 }};
            int dx = x * 3;
            vst3_u8(dy + dx, t0);
            vst3_u8(dy + stride + dx, t0);
            vst3_u8(dy + 2 * stride + dx, t0);
            vst3_u8(dy + 3 * stride + dx, t1);
            vst3_u8(dy + 4 * stride + dx, t1);
            vst3_u8(dy + 5 * stride + dx, t1);

            uint16x4_t b4 = vpadd_u16(vget_low_u16(vaddl_u8(p0.val[0], p1.val[0])), vget_high_u16(vaddl_u8(p0.val[0], p1.val[0])));
            uint16x4_t g4 = vpadd_u16(vget_low_u16(vaddl_u8(p0.val[1], p1.val[1])), vget_high_u16(vaddl_u8(p0.val[1], p1.val[1])));
            uint16x4_t r4 = vpadd_u16(vget_low_u16(vaddl_u8(p0.val[2], p1.val[2])), vget_high_u16(vaddl_u8(p0.val[2], p1.val[2])));
            int32x4_t base = vdupq_n_s32(131584);
            int32x4_t rs = vreinterpretq_s32_u32(vmovl_u16(r4));
            int32x4_t gs = vreinterpretq_s32_u32(vmovl_u16(g4));
            int32x4_t bs = vreinterpretq_s32_u32(vmovl_u16(b4));
            uint8x8_t uv8 = vqmovun_s16(vcombine_s16(
                vqmovn_s32(vshrq_n_s32(vmlaq_n_s32(vmlsq_n_s32(vmlsq_n_s32(base, rs, 26), gs, 86), bs, 112), 10)),
                vqmovn_s32(vshrq_n_s32(vmlsq_n_s32(vmlsq_n_s32(vmlaq_n_s32(base, rs, 112), gs, 102), bs, 10), 10))));
            uint8x8x2_t z = vzip_u8(uv8, vext_u8(uv8, uv8, 4));
            uint16x4_t uv16 = vreinterpret_u16_u8(z.val[0]);
            uint16_t pairs[4];
            vst1_u16(pairs, uv16);
            uint16_t *o0 = (uint16_t *)(duv + dx);
            uint16_t *o1 = (uint16_t *)(duv + stride + dx);
            uint16_t *o2 = (uint16_t *)(duv + 2 * stride + dx);
            for (int k = 0; k < 4; k++) {
                uint16_t p = pairs[k];
                o0[k * 3 + 0] = o0[k * 3 + 1] = o0[k * 3 + 2] = p;
                o1[k * 3 + 0] = o1[k * 3 + 1] = o1[k * 3 + 2] = p;
                o2[k * 3 + 0] = o2[k * 3 + 1] = o2[k * 3 + 2] = p;
            }
        }
    }
#else
    for (int y = 0; y < 360; y += 2) {
        for (int x = 0; x < 640; x += 2) {
            int red = 0, green = 0, blue = 0;
            for (int dy = 0; dy < 2; dy++) {
                for (int dx = 0; dx < 2; dx++) {
                    uint32_t px = argb[(y + dy) * 640 + x + dx];
                    int r = (px >> 16) & 255, g = (px >> 8) & 255, b = px & 255;
                    uint8_t l = (uint8_t)(16 + ((47 * r + 157 * g + 16 * b + 128) >> 8));
                    int oy = (y + dy) * 3, ox = (x + dx) * 3;
                    for (int sy = 0; sy < 3; sy++) {
                        uint8_t *row = dst_y + (size_t)(oy + sy) * stride + ox;
                        row[0] = row[1] = row[2] = l;
                    }
                    red += r; green += g; blue += b;
                }
            }
            uint8_t u = (uint8_t)((131584 - 26 * red - 86 * green + 112 * blue) >> 10);
            uint8_t v = (uint8_t)((131584 + 112 * red - 102 * green - 10 * blue) >> 10);
            int ouy = (y / 2) * 3, oux = x * 3;
            for (int sy = 0; sy < 3; sy++) {
                uint8_t *row = dst_uv + (size_t)(ouy + sy) * stride + oux;
                for (int k = 0; k < 6; k += 2) { row[k] = u; row[k + 1] = v; }
            }
        }
    }
#endif
}

/* The OSD to compose while scaling (see s2/rk_osd.h), or NULL. Set by the viewer before each
 * present; the daemon no longer draws it into the published field. */
static const struct rk_osd_raster *v0_osd;
/* The RAVEN menu (mod/ui/raven_overlay.h) to blend over everything, or NULL. Published by the
 * viewer's menu thread (view_menu.h); v0_menu_reading is the one a present is blending now (a
 * hazard pointer: the menu thread never rebuilds that one). */
static const struct raven_ovl *v0_menu;
static const struct raven_ovl *v0_menu_reading;

static const struct raven_ovl *v0_menu_take(void)
{
    const struct raven_ovl *p;
    do {
        p = __atomic_load_n(&v0_menu, __ATOMIC_SEQ_CST);
        __atomic_store_n(&v0_menu_reading, p, __ATOMIC_SEQ_CST);
    } while (__atomic_load_n(&v0_menu, __ATOMIC_SEQ_CST) != p);
    return p;
}

static void v0_menu_drop(void) { __atomic_store_n(&v0_menu_reading, NULL, __ATOMIC_SEQ_CST); }
_Static_assert(V0_PANEL_H == 3 * RK_OSD_H && V0_PANEL_W == 3 * RK_OSD_W, "OSD maps 3:1 onto the panel");

static inline void v0_triple_y(const uint8_t *in, uint8_t *out)
{
#ifdef __aarch64__
    for (unsigned x = 0; x < RK_CANVAS_WIDTH; x += 16) {
        uint8x16_t pixels = vld1q_u8(in + x);
        uint8x16x3_t tripled = {{pixels, pixels, pixels}};
        vst3q_u8(out + 3u * x, tripled);
    }
#else
    for (unsigned x = 0; x < RK_CANVAS_WIDTH; x++)
        out[3u * x] = out[3u * x + 1u] = out[3u * x + 2u] = in[x];
#endif
}

static inline void v0_triple_uv(const uint8_t *in, uint8_t *out)
{
#ifdef __aarch64__
    for (unsigned x = 0; x < RK_CANVAS_WIDTH; x += 16) {
        uint16x8_t pairs = vld1q_u16((const uint16_t *)(in + x));
        uint16x8x3_t tripled = {{pairs, pairs, pairs}};
        vst3q_u16((uint16_t *)(out + 3u * x), tripled);
    }
#else
    for (unsigned x = 0; x < RK_CANVAS_WIDTH; x += 2) {
        for (unsigned copy = 0; copy < 3u; copy++)
            memcpy(out + 3u * x + 2u * copy, in + x, 2);
    }
#endif
}

#include "video0_scale.h"

struct v0_layers {
    const struct rk_osd_raster *osd;
    const struct raven_ovl *menu;
    int marker;
};

/* Short bench marker on the actual NV12 output, even without fonts or buttons.
 * Blend only the rows being written, including partial updates in beam mode. */
static int v0_marker_active(void)
{
#ifdef RK_N3
    if (V0.marker_until_us && v0_now_us() >= V0.marker_until_us) V0.marker_until_us = 0;
    return V0.marker_until_us != 0;
#else
    return 0;
#endif
}

#ifdef RK_N3
enum { MARK_LEFT = 48, MARK_TOP = 100, MARK_SCALE = 4, MARK_W = 208, MARK_H = 44 };
static void v0_marker_row(uint8_t *row, unsigned line, unsigned uv)
{
    unsigned r = line - MARK_TOP;
    if (r >= MARK_H) return;
    memset(row + MARK_LEFT, uv ? 128 : 16, MARK_W);
    if (uv || r < 8 || r >= 8 + 7 * MARK_SCALE) return;
    static const char label[] = "RAVEN N3";
    for (unsigned i = 0; i < sizeof(label) - 1; i++) {
        uint8_t bits = rk_osd_glyph(label[i])[(r - 8) / MARK_SCALE];
        for (unsigned c = 0; c < 5; c++)
            if (bits & (0x10u >> c))
                memset(row + MARK_LEFT + 8 + (6*i + c) * MARK_SCALE, 235, MARK_SCALE);
    }
}
#endif

static unsigned v0_width = V0_PANEL_W;

/* 0: nothing lies over this row. 1: v0_blend is needed. More: it is, and only this many panel pixels
 * from the left on can still show video; the rest of the picture is behind the opaque menu card. */
static int v0_active(void *ctx, unsigned y, unsigned uv)
{
    const struct v0_layers *l = ctx;
#ifdef RK_N3
    if (l->marker && (y << uv) - MARK_TOP < MARK_H) return 1;
#endif
    if (l->osd && rk_osd_row_active(l->osd, (y << uv) / 3)) return 1;
    if (!(uv ? raven_ovl_uv_active(l->menu, y) : raven_ovl_y_active(l->menu, y))) return 0;
    return (int)raven_ovl_shown(l->menu, y, uv, (V0_PANEL_W + v0_width) / 2u);
}

static void v0_blend(void *ctx, unsigned y, unsigned uv, uint8_t *row)
{
    const struct v0_layers *l = ctx;
    unsigned o = (y << uv) / 3;
    if (l->osd && rk_osd_row_active(l->osd, o)) {
        /* Legacy OSD uses 640 logical columns irrespective of the view width. */
        uint8_t composed[RK_CANVAS_WIDTH];
        for (unsigned i = 0; i < RK_CANVAS_WIDTH; ++i)
            composed[i] = row[3 * (i >> uv << uv) + (1u << uv) + (i & uv)];
        if (uv) {
            rk_osd_compose_uv(l->osd, o, composed);
            v0_triple_uv(composed, row);
        } else {
            rk_osd_compose_y(l->osd, o, composed);
            v0_triple_y(composed, row);
        }
    }
    if (uv) {
        if (raven_ovl_uv_active(l->menu, y)) raven_ovl_uv_row(l->menu, y, row);
    } else if (raven_ovl_y_active(l->menu, y)) raven_ovl_y_row(l->menu, y, row);
#ifdef RK_N3
    if (l->marker) v0_marker_row(row, y << uv, uv);
#endif
}

/* The cubic scaler costs ~5 ms of A53 time per whole field (measured 2026-12-13, 1620 output
 * rows of 1920 bytes), all of it delay before the field reaches the screen. Whole fields are
 * therefore split by output row over this thread and one helper thread: the helper takes the
 * chroma plane and the top luma rows, half the rows in all. Every output row is computed by
 * the same code from the same inputs, so the picture is bit-identical to one thread. Small
 * spans (beam stripes) stay on the calling thread. */
static struct v0_filter v0_filter_g;

struct v0_scale_job {
    const uint8_t *src_y, *src_uv;
    const uint8_t *base_y, *base_uv; /* optional full-field base pointers for zero-copy lookahead */
    unsigned height, first, end, avail_end;
    unsigned top[2], bottom[2];   /* output rows per plane */
    unsigned split;               /* luma rows [top[0], split) go to the helper */
    uint8_t *y_plane, *uv_plane;
    uint32_t stride;
    struct v0_layers *layers;
    struct v0_row_cache *cache;   /* optional 2-plane caller-owned horizontal cache (beam mode) */
    uint32_t gen;                 /* field generation for cache validation */
};

static void v0_scale_plane(const struct v0_scale_job *j, unsigned uv, unsigned from, unsigned to)
{
    if (from >= to) return;
    v0_resample_cached(&v0_filter_g, uv ? j->src_uv : j->src_y, j->height >> uv, j->first >> uv,
                       j->end >> uv, j->avail_end >> uv, from, to, uv, uv ? j->uv_plane : j->y_plane,
                       j->stride, j->layers, v0_active, v0_blend,
                       j->cache ? &j->cache[uv] : NULL, j->gen,
                       uv ? j->base_uv : j->base_y);
}

static struct {
    pthread_mutex_t mu;
    pthread_cond_t cv;
    int state;                    /* 0 none, 1 idle, 2 job posted, 3 job done, -1 failed */
    const struct v0_scale_job *job;
} v0_helper = { PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0, NULL };

static void *v0_helper_main(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&v0_helper.mu);
    for (;;) {
        while (v0_helper.state != 2) pthread_cond_wait(&v0_helper.cv, &v0_helper.mu);
        const struct v0_scale_job *j = v0_helper.job;
        pthread_mutex_unlock(&v0_helper.mu);
        v0_scale_plane(j, 1u, j->top[1], j->bottom[1]);
        v0_scale_plane(j, 0u, j->top[0], j->split);
        pthread_mutex_lock(&v0_helper.mu);
        v0_helper.state = 3;
        pthread_cond_broadcast(&v0_helper.cv);
    }
    return NULL;
}

static int v0_helper_ready(void)
{
    if (v0_helper.state == 0) {
        pthread_t th;
        pthread_attr_t a;
        pthread_attr_init(&a);
        pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
        v0_helper.state = pthread_create(&th, &a, v0_helper_main, NULL) == 0 ? 1 : -1;
        pthread_attr_destroy(&a);
    }
    return v0_helper.state == 1;
}

/* <ipc>/scale_threads = 1 keeps the whole scale on one thread (A/B). */
static int v0_scale_one_thread;

/* Render explicit luma [top_y, bot_y) and chroma [top_uv, bot_uv) destination spans directly
 * from a growing full-field NV12 buffer with true bicubic lookahead up to avail_end. */
static void v0_scale_nv12_span_cached(const uint8_t *base_y, const uint8_t *base_uv,
                                      unsigned height, unsigned avail_end,
                                      unsigned top_y, unsigned bot_y,
                                      unsigned top_uv, unsigned bot_uv,
                                      uint8_t *y_plane, uint8_t *uv_plane, uint32_t stride,
                                      struct v0_row_cache cache[2], uint32_t gen)
{
    v0_filter_init(&v0_filter_g, v0_width);
    struct v0_layers layers = {__atomic_load_n(&v0_osd, __ATOMIC_ACQUIRE), v0_menu_take(), v0_marker_active()};
    struct v0_scale_job j = { base_y, base_uv, base_y, base_uv, height, 0u, avail_end, avail_end,
                              {top_y, top_uv}, {bot_y, bot_uv}, 0u,
                              y_plane, uv_plane, stride, &layers, cache, gen };
    v0_scale_plane(&j, 0u, top_y, bot_y);
    v0_scale_plane(&j, 1u, top_uv, bot_uv);
    v0_menu_drop();
}

#ifndef V0_CLEAN_LINE
#if defined(__aarch64__)
#define V0_CLEAN_LINE(p) __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory")
#define V0_CLEAN_DONE()  __asm__ volatile("dsb sy" ::: "memory")
#else
#define V0_CLEAN_LINE(p) (void)(p)
#define V0_CLEAN_DONE()  (void)0
#endif
#endif

/* Write rows back to memory for the display. `bars`: see v0_bilinear_rows; side bars that are in
 * memory already are left out. */
static void v0_flush_rows(const uint8_t *plane, unsigned stride, unsigned first, unsigned end, uint8_t *bars)
{
    const unsigned pad = (V0_PANEL_W - v0_width) / 2u;
    for (unsigned row = first; row < end; row++) {
        const unsigned skip = bars && bars[row] == 2u ? pad : 0u;
        for (unsigned x = skip & ~63u; x < V0_PANEL_W - skip; x += 64u)
            V0_CLEAN_LINE(plane + (size_t)row * stride + x);
        if (bars && bars[row]) bars[row] = 2u;
    }
    V0_CLEAN_DONE();
}

static struct v0_bilinear_map v0_bilinear_filter_g;

/* G3: bilinear at 10 MHz too, as at 20 MHz. It takes under half the cubic scaler's work (ARM-emulated).
 * The N3 only runs at 10 MHz and keeps the cubic scaler it was tuned with. */
#ifdef RK_N3
#define V0_BILINEAR_ALWAYS 0
#else
#define V0_BILINEAR_ALWAYS 1
#endif

static void v0_scale_nv12_span_bilinear_cached(const uint8_t *base_y, const uint8_t *base_uv,
                                        unsigned height, unsigned avail_first, unsigned avail_end,
                                        unsigned top_y, unsigned bot_y,
                                        unsigned top_uv, unsigned bot_uv,
                                        uint8_t *y_plane, uint8_t *uv_plane, uint32_t stride,
                                        struct v0_bilinear_rows cache[2], uint32_t gen)
{
    struct v0_layers layers = {__atomic_load_n(&v0_osd, __ATOMIC_ACQUIRE), v0_menu_take(), v0_marker_active()};
    v0_resample_bilinear_with_cache(v0_width, base_y, height, avail_first, avail_end, top_y, bot_y, 0u,
                                    y_plane, stride, &layers, v0_active, v0_blend, &v0_bilinear_filter_g,
                                    cache ? &cache[0] : NULL, gen);
    v0_resample_bilinear_with_cache(v0_width, base_uv, height / 2u, avail_first / 2u, (avail_end + 1u) / 2u, top_uv, bot_uv, 1u,
                                    uv_plane, stride, &layers, v0_active, v0_blend, &v0_bilinear_filter_g,
                                    cache ? &cache[1] : NULL, gen);
    v0_menu_drop();
}

static void v0_scale_nv12_span_bilinear(const uint8_t *base_y, const uint8_t *base_uv,
                                        unsigned height, unsigned avail_first, unsigned avail_end,
                                        unsigned top_y, unsigned bot_y,
                                        unsigned top_uv, unsigned bot_uv,
                                        uint8_t *y_plane, uint8_t *uv_plane, uint32_t stride)
{
    v0_scale_nv12_span_bilinear_cached(base_y, base_uv, height, avail_first, avail_end,
                                       top_y, bot_y, top_uv, bot_uv, y_plane, uv_plane, stride, NULL, 0u);
}

static void v0_scale_nv12_span_causal(const uint8_t *base_y, const uint8_t *base_uv,
                                        unsigned height, unsigned first, unsigned end,
                                        unsigned top_y, unsigned bot_y,
                                        unsigned top_uv, unsigned bot_uv,
                                        uint8_t *y_plane, uint8_t *uv_plane, uint32_t stride)
{
    struct v0_layers layers = {__atomic_load_n(&v0_osd, __ATOMIC_ACQUIRE), v0_menu_take(), v0_marker_active()};
    v0_resample_causal(v0_width, base_y, height, first, end, top_y, bot_y, 0u,
                       y_plane, stride, &layers, v0_active, v0_blend, &v0_bilinear_filter_g);
    v0_resample_causal(v0_width, base_uv, height/2u, first/2u, end/2u, top_uv, bot_uv, 1u,
                       uv_plane, stride, &layers, v0_active, v0_blend, &v0_bilinear_filter_g);
    v0_menu_drop();
}

static void v0_scale_nv12_rows_cached(const uint8_t *src_y, const uint8_t *src_uv,
                                      unsigned height, unsigned first, unsigned end, unsigned top_mask,
                                      uint8_t *y_plane, uint8_t *uv_plane, uint32_t stride,
                                      struct v0_row_cache cache[2], uint32_t gen,
                                      const uint8_t *base_y, const uint8_t *base_uv, unsigned avail_end)
{
    v0_filter_init(&v0_filter_g, v0_width);
    struct v0_layers layers = {__atomic_load_n(&v0_osd, __ATOMIC_ACQUIRE), v0_menu_take(), v0_marker_active()};
    struct v0_scale_job j = { src_y, src_uv, base_y, base_uv, height, first, end,
                              avail_end > end ? avail_end : end,
                              {0, 0}, {0, 0}, 0, y_plane, uv_plane, stride, &layers, cache, gen };
    for (unsigned uv = 0; uv <= 1; ++uv) {
        unsigned h = height >> uv, panel = V0_PANEL_H >> uv;
        unsigned top = rk_scale_row_start(first >> uv, h, panel);
        unsigned bottom = rk_scale_row_start(end >> uv, h, panel);
        if (top < (top_mask >> uv)) top = top_mask >> uv;
        j.top[uv] = top;
        j.bottom[uv] = bottom > top ? bottom : top;
    }
    unsigned luma = j.bottom[0] - j.top[0], chroma = j.bottom[1] - j.top[1];
    unsigned half = (luma + chroma) / 2u;
    j.split = j.top[0] + (half > chroma ? half - chroma : 0u);
    if (v0_scale_one_thread || luma < 256u || cache != NULL || !v0_helper_ready()) {
        v0_scale_plane(&j, 0u, j.top[0], j.bottom[0]);
        v0_scale_plane(&j, 1u, j.top[1], j.bottom[1]);
    } else {
        pthread_mutex_lock(&v0_helper.mu);
        v0_helper.job = &j;
        v0_helper.state = 2;
        pthread_cond_broadcast(&v0_helper.cv);
        pthread_mutex_unlock(&v0_helper.mu);
        v0_scale_plane(&j, 0u, j.split, j.bottom[0]);
        pthread_mutex_lock(&v0_helper.mu);
        while (v0_helper.state != 3) pthread_cond_wait(&v0_helper.cv, &v0_helper.mu);
        v0_helper.state = 1;
        pthread_mutex_unlock(&v0_helper.mu);
    }
    v0_menu_drop();
}

static void v0_scale_nv12_rows(const uint8_t *src_y, const uint8_t *src_uv,
                               unsigned height, unsigned first, unsigned end, unsigned top_mask,
                               uint8_t *y_plane, uint8_t *uv_plane, uint32_t stride)
{
    v0_scale_nv12_rows_cached(src_y, src_uv, height, first, end, top_mask,
                              y_plane, uv_plane, stride, NULL, 0u, NULL, NULL, end);
}

/* present-step timings (us, summed; view.stats prints and clears them) */
static uint64_t v0_t_scale, v0_t_overlay, v0_t_sync, v0_t_push;
/* Presentation policy only: keep the HAL's allocated pool and retirement semantics intact. */
static int v0_double_buffer;

/* Called under V0.mu: count every outstanding owner, including a retired Beam front. */
static int v0_double_buffer_available(void)
{
    unsigned busy = 0u;
    for (unsigned i = 0; i < V0_BUFS; ++i)
        busy += V0.buf[i].state != V0_FREE;
    return busy < 2u;
}

typedef void (*v0_overlay_fn)(const void *context, uint8_t *y, uint8_t *uv,
                              uint32_t stride, unsigned x_scale, unsigned height);

static int v0_present_frame(const uint32_t *argb, const struct rk_nv12_pixels *nv12,
                            unsigned height, unsigned crop, v0_overlay_fn overlay, const void *context,
                            int measure, v0_buf_t **beam_front, int bw20)
{
    if (!V0.active) return v0_fail("present to video plane", ENODEV);
    v0_buf_t *b = NULL;
    pthread_mutex_lock(&V0.mu);
    if (!v0_double_buffer || v0_double_buffer_available()) {
        for (int i = 0; i < V0_BUFS && !b; i++) {
            if (V0.buf[i].state == V0_FREE) { V0.buf[i].state = V0_OURS; b = &V0.buf[i]; }
        }
    }
    /* Arm under the same lock as the return callback. No eventfd traffic
     * on the usual path where a free buffer is already available. */
    V0.waiting_for_buffer = !b;
    pthread_mutex_unlock(&V0.mu);
    if (!b) return 1; /* plane busy; skip without blocking */
    uint64_t started = measure ? v0_now_us() : 0u;
    uint64_t t0 = v0_now_us();
    if (nv12 && height == RK_CANVAS_HEIGHT && v0_src_width != RK_CANVAS_WIDTH) {
        /* No-signal and scan previews are still 640x360. Never interpret them
         * using the wide video stride, or change the workers' live tap maps. */
        struct v0_layers layers = {__atomic_load_n(&v0_osd, __ATOMIC_ACQUIRE), v0_menu_take(), v0_marker_active()};
        for (unsigned r = 0; r < V0_PANEL_H; ++r) {
            uint8_t *yrow = b->y + r * b->stride;
            v0_triple_y(nv12->y + (r / 3u) * RK_CANVAS_WIDTH, yrow);
            if (v0_active(&layers, r, 0)) v0_blend(&layers, r, 0, yrow);
            if (!(r & 1u)) {
                uint8_t *uvrow = b->uv + (r / 2u) * b->stride;
                v0_triple_uv(nv12->uv + (r / 6u) * RK_CANVAS_WIDTH, uvrow);
                if (v0_active(&layers, r / 2u, 1)) v0_blend(&layers, r / 2u, 1, uvrow);
            }
        }
        v0_menu_drop();
    } else if (nv12) {
        height -= 2 * crop;
        const uint8_t *y = nv12->y + crop * v0_src_width;
        const uint8_t *uv = nv12->uv + (crop / 2) * v0_src_width;
        if (bw20) {
            /* Match the fixed JIT filter on startup, zoom and whole fields. */
            v0_bilinear_map_init(&v0_bilinear_filter_g, v0_width);
            v0_scale_nv12_span_bilinear(y, uv, height, 0u, height,
                                         0u, V0_PANEL_H, 0u, V0_PANEL_H / 2u,
                                         b->y, b->uv, b->stride);
        } else {
            v0_scale_nv12_rows(y, uv, height, 0, height, 0, b->y, b->uv, b->stride);
        }
    } else {
        v0_scale3_nv12(argb, b->y, b->uv, b->stride);
#ifdef RK_N3
        /* The file canvas skips the normal NV12 scaler and its menu blend. */
        struct v0_layers layers = {NULL, v0_menu_take(), v0_marker_active()};
        if (layers.menu || layers.marker) {
            for (unsigned r = 0; r < V0_PANEL_H; r++) {
                v0_blend(&layers, r, 0, (uint8_t *)b->y + r * b->stride);
                if (!(r & 1u)) v0_blend(&layers, r / 2, 1, b->uv + (r / 2) * b->stride);
            }
        }
        v0_menu_drop();
#endif
    }
    uint64_t t1 = v0_now_us();
    if (overlay) overlay(context, b->y, b->uv, b->stride, 3u, V0_PANEL_H);
    uint64_t t2 = v0_now_us();
    V0H.mem_sync(V0_PTR(b->fb, V0_FRM_MEM), 1);
    uint64_t t3 = v0_now_us();
    v0_t_scale += t1 - t0;
    v0_t_overlay += t2 - t1;
    v0_t_sync += t3 - t2;
    uint64_t submit = started ? v0_now_us() : 0u;
    uint64_t t4 = v0_now_us();
    pthread_mutex_lock(&V0.push_mu);
    pthread_mutex_lock(&V0.mu);
    b->state = beam_front ? V0_BEAM_FRONT : V0_QUEUED;
    b->seq = V0.pushed++;
    b->submit_us = submit;
    pthread_mutex_unlock(&V0.mu);
    int r = V0H.push_frame(V0.disp, V0.plane, b->fb);
    pthread_mutex_unlock(&V0.push_mu);
    v0_t_push += v0_now_us() - t4;
    if (r != 0) {
        pthread_mutex_lock(&V0.mu);
        b->state = V0_FREE;
        pthread_mutex_unlock(&V0.mu);
        return v0_fail("submit frame", r);
    }
    if (beam_front) *beam_front = b;
    if (V0.bench && submit) {
        uint64_t finished = v0_now_us();
        rk_video0_timing_add(&V0.bench->video0_timing[RK_VIDEO0_PREPARE], started, submit);
        rk_video0_timing_add(&V0.bench->video0_timing[RK_VIDEO0_PUSH], submit, finished);
    }
    return 0;
}

#endif
