/*
 * stock_ui — adapt DJI's OSD/Status/Notifications while Raven is active
 * (Goggles 3, fw 01.00.1600).
 * Adapted from Tinkerglass mods/analog/stock_ui.c (AGPL-3.0-or-later).
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "bgsupp.h"
#include "record.h"
#include "stock_ui.h"
#include "entry.h"

#define EXPORT __attribute__((visibility("default")))
#define REAL(ret, name, ...) \
    static ret (*real)(__VA_ARGS__); \
    if (!real) real = (ret (*)(__VA_ARGS__))dlsym(RTLD_NEXT, name)

#define LINE_CAPTION 0x48
#define NOTE_CAPTION 0x58
#define NOTE_LEVEL   0x78
#define NOTE_KIND    0x80
#define NOTE_CODE    0x84

static int is_note(const void *n, int kind, int code)
{
    return n && *(const int32_t *)((const char *)n + NOTE_KIND) == kind &&
           *(const int32_t *)((const char *)n + NOTE_CODE) == code;
}

#define CONNECTING(n)     is_note(n, 6, 16)
#define CONNECT_FAILED(n) is_note(n, 8, 12)

static const tg_host *H;
static const tg_display_api *g_display;
static volatile int g_on, g_pending;
static void *volatile g_root;
static int g_row = -1;

int stock_ui_analog(void) { return __atomic_load_n(&g_on, __ATOMIC_RELAXED); }
void stock_ui_row(int row) { g_row = row; }

static void (*g_set_visible)(void *, unsigned char);
static void *(*g_new_str)(const char *);
static int g_connecting, g_connecting_next;
static char g_message[STOCK_UI_MESSAGE], g_message_next[STOCK_UI_MESSAGE];

EXPORT void DuNotificationViewCapsule_UpdateCaption(void *self, void *note)
{
    REAL(void, "DuNotificationViewCapsule_UpdateCaption", void *, void *);
    void *ours[0x100 / sizeof(void *)] = { 0 };
    if (stock_ui_analog() && g_set_visible && CONNECTING(note)) {
        void *s = g_connecting && g_new_str ? g_new_str("Connecting to Analog") : NULL;
        if (!s) { g_set_visible(self, 0); return; }
        ours[LINE_CAPTION / sizeof(void *)] = s;
        memcpy((char *)ours + NOTE_LEVEL, (char *)note + NOTE_LEVEL, 4);
        note = ours;
    }
    if (real) real(self, note);
}

static void *g_toast_class;
static int64_t g_refused;

EXPORT void DuNotificationViewToast_PopUpWithNotification(void *self, void *note)
{
    REAL(void, "DuNotificationViewToast_PopUpWithNotification", void *, void *);
    void *ours[0x100 / sizeof(void *)] = { 0 };
    if (g_refused && *(void **)self == g_toast_class && !stock_ui_analog()) {
        if (g_new_str && (ours[NOTE_CAPTION / sizeof(void *)] = g_new_str("Disarm the aircraft before switching to Analog"))) note = ours;
    } else if (stock_ui_analog() && (CONNECT_FAILED(note) || (!note && *(void **)self == g_toast_class))) {
        note = NULL;
        if (g_message[0] && g_new_str && (ours[NOTE_CAPTION / sizeof(void *)] = g_new_str(g_message))) note = ours;
    }
    if (real) real(self, note);
}

static __thread int t_title;

EXPORT void DuStatusMenuStatusMenuDataSource_onUavType(void *self, void *sender)
{
    REAL(void, "DuStatusMenuStatusMenuDataSource_onUavType", void *, void *);
    t_title = stock_ui_analog();
    if (real) real(self, sender);
    t_title = 0;
}

EXPORT void *DuUAVUAV__GetName(void *self)
{
    REAL(void *, "DuUAVUAV__GetName", void *);
    void *s = t_title && g_new_str ? g_new_str(RAVEN_AIRCRAFT_NAME) : NULL;
    return s ? s : real ? real(self) : NULL;
}

#define ITEM_VALUE 0x20
#define ITEM_TITLE 0x80
static __thread int t_row;
static __thread void *t_note;
static void *(*g_share_str)(void *);
static void (*g_set_frame)(void *value, const void *ref);

EXPORT void *MxContainerObjectList_At(void *list, int i)
{
    REAL(void *, "MxContainerObjectList_At", void *, int);
    void *o = real ? real(list, i) : NULL;
    if (t_row) t_note = o;
    return o;
}

EXPORT void *DuStatusMenuStatusMenuDataSource_At(void *self, int i)
{
    REAL(void *, "DuStatusMenuStatusMenuDataSource_At", void *, int);
    static const void *const none[3];
    t_note = NULL;
    t_row = stock_ui_analog();
    char *item = real ? real(self, i) : NULL;
    const int ours = t_row && item && g_share_str && g_set_frame && CONNECTING(t_note);
    t_row = 0;
    void *s = ours ? g_new_str("Press 5D to select a channel") : NULL;
    if (s) {
        *(void **)(item + ITEM_TITLE) = g_share_str(s);
        if (*(void **)(item + ITEM_VALUE)) g_set_frame(*(void **)(item + ITEM_VALUE), none);
    }
    return item;
}

EXPORT int DuStatusMenuUavSwitchDataSource_OnGetToSetUavType(void *self)
{
    REAL(int, "DuStatusMenuUavSwitchDataSource_OnGetToSetUavType", void *);
    int index = real ? real(self) : -1;
    return aircraft_selected_row(index, stock_ui_analog() ? g_row : -1);
}

#define RADIO_SETTLE 12
static __thread int t_commit;
static volatile int g_type_waits;
static int g_type;
static void *(*g_auto_object)(void *, void *);
static void *g_product, *g_product_class;

EXPORT void DeviceMiscProductType_OnSetValue(void *self, int type)
{
    REAL(void, "DeviceMiscProductType_OnSetValue", void *, int);
    if (t_commit && stock_ui_analog() && g_auto_object && request_digital()) {
        g_type = type;
        __atomic_store_n(&g_type_waits, 1, __ATOMIC_RELEASE);
        return;
    }
    if (real) real(self, type);
}

EXPORT void DuStatusMenuUavSwitchDataSource_onCommit(void *self, void *box)
{
    REAL(void, "DuStatusMenuUavSwitchDataSource_onCommit", void *, void *);
    t_commit = 1;
    if (real) real(self, box);
    t_commit = 0;
}

static void set_type(void *arg)
{
    (void)arg;
    TG_LOG(H, TG_INFO, "stock radio restored: switching to aircraft type %d", g_type);
    DeviceMiscProductType_OnSetValue(g_auto_object(g_product, g_product_class), g_type);
}

static void watch_aircraft(void *root);
EXPORT int CoreRoot__DoesNeedUpdate(void *root)
{
    REAL(int, "CoreRoot__DoesNeedUpdate", void *);
    __atomic_store_n(&g_root, root, __ATOMIC_RELAXED);
    watch_aircraft(root);
    return real ? real(root) : 0;
}

static int g_rec;

EXPORT void DuOSDRecordIndicators_hideBothRec(void *self)
{
    REAL(void, "DuOSDRecordIndicators_hideBothRec", void *);
    if (real && !g_rec) real(self);
}

EXPORT int DuQuickBarRecordCaptureItem_configFrameNumber(void *self)
{
    REAL(int, "DuQuickBarRecordCaptureItem_configFrameNumber", void *);
    return stock_ui_analog() || !real ? 0 : real(self);
}

EXPORT void DuQuickBarRecordCaptureItem_OnSetActive(void *self, unsigned char active)
{
    REAL(void, "DuQuickBarRecordCaptureItem_OnSetActive", void *, unsigned char);
    if (real) real(self, stock_ui_analog() ? (unsigned char)record_runs() : active);
}

EXPORT void DuQuickBarRecordCaptureItem_onTap(void *self, void *sender)
{
    REAL(void, "DuQuickBarRecordCaptureItem_onTap", void *, void *);
    if (record_press(RECORD_BY_QUICK_BAR, 0)) DuQuickBarRecordCaptureItem_OnSetActive(self, 0);
    else if (real) real(self, sender);
}

static struct {
    int (*count)(void *);
    void *(*at)(void *, int);
    int (*get_opacity)(void *);
    void (*set_opacity)(void *, int);
    void (*capsule_event)(void *, void *), (*toast_event)(void *, void *);
    void *osd, *record, *indicators, *notes, *capsule, *toast, *sd;
    void *(*create_bmp)(int, uint64_t, uint64_t, int);
    void *(*lock_bmp)(void *, int, uint64_t, uint64_t, int, int);
    void (*unlock_bmp)(void *);
    void *(*new_obj)(const void *, long);
    void *res_bmp;
    void (*rec_flicker)(void *, void *, unsigned char);
    void *(*load_str)(const void *), *rec_literals;
    void *idle, *idle_class;
    void (*become_busy)(void *), (*leave_busy)(void *);
    int (*idle_state)(void *), (*has_reason)(void *);
} U;

static const char *const HIDE[] = {
    "__vmt_DuOSDUavBatteryGroup", "__vmt_DuOSDSignalStrengthGroup", "__vmt_DuOSDHDSignalStrengthGroup",
    "__vmt_DuOSDFPVBitRateVertical", "__vmt_DuOSDFPVBitRate",
};
#define NHIDE ((int)(sizeof HIDE / sizeof HIDE[0]))
static void *g_hide[NHIDE];
static struct { void *view; bg_supp s; } g_views[NHIDE + 2];

#define REC_OF_GOGGLES 0x5e0
static void show_rec(void *indicators, int rec)
{
    if (!indicators || rec == g_rec || !U.rec_flicker) return;
    g_rec = rec;
    if (rec) U.rec_flicker(indicators, U.load_str((char *)U.rec_literals + REC_OF_GOGGLES), 0);
    else DuOSDRecordIndicators_hideBothRec(indicators);
}

static void *vmt_of(void *o) { return o ? *(void **)o : NULL; }

static void *child(void *group, void *vmt, int nth)
{
    void *found = NULL;
    int k = 0;
    for (int i = 0, n = group ? U.count(group) : 0; i < n; i++) {
        void *v = U.at(group, i);
        if (vmt_of(v) != vmt) continue;
        if (nth < 0) { if (k++) found = v; }
        else if (k++ == nth) return v;
    }
    return found;
}

enum { ACTIVE = 0, SCREENSAVER = 1, BUSY = 3, AWAY = 4 };
static void stay_awake(int on)
{
    static int held;
    if ((!on && !held) || !U.become_busy || !g_auto_object) return;
    void *idle = g_auto_object(U.idle, U.idle_class);
    if (!idle) return;
    const int state = U.idle_state(idle);
    if (on && (state == ACTIVE || state == SCREENSAVER || state == AWAY)) {
        if (state == SCREENSAVER) TG_LOG(H, TG_INFO, "screensaver closed");
        U.become_busy(idle);
    }
    if (!on && state == BUSY && !(U.has_reason(idle) & 0xff)) U.leave_busy(idle);
    held = on;
}

static int g_flying;
static struct { void *status, *status_class; int (*connected)(void *), (*motors)(void *); } A;

static int64_t mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void toast_again(void *root)
{
    void *t = child(child(root, U.notes, 0), U.toast, 0);
    if (t) U.toast_event(t, t);
}

static void watch_aircraft(void *root)
{
    static int64_t next, until;
    const int64_t now = mono_ms();
    if (now < next || !A.motors || !g_auto_object || !root || !child(root, U.osd, 0)) return;
    next = now + 250;
    if (g_refused && now >= g_refused) { g_refused = 0; toast_again(root); }
    void *s = stock_ui_analog() ? NULL : g_auto_object(A.status, A.status_class);
    __atomic_store_n(&g_flying, s ? stock_ui_is_flying(A.connected(s) & 0xff, A.motors(s) & 0xff, now, &until) : 0, __ATOMIC_RELAXED);
}

int stock_ui_flying(void) { return __atomic_load_n(&g_flying, __ATOMIC_RELAXED); }

void stock_ui_refuse(void)
{
    void *root = __atomic_load_n(&g_root, __ATOMIC_RELAXED);
    g_refused = mono_ms() + 6000;
    if (root && U.toast_event) toast_again(root);
}

static void apply(void *arg)
{
    static int was;
    void *root = __atomic_load_n(&g_root, __ATOMIC_RELAXED);
    const int on = stock_ui_analog();
    (void)arg;
    void *osd = root ? child(root, U.osd, 0) : NULL;
    stay_awake(on);
    if (osd) {
        void *indicators = child(child(osd, U.record, 0), U.indicators, 0);
        const int rec = on && U.rec_flicker && record_runs();
        for (int i = 0; i <= NHIDE + 1; i++) {
            void *v = i < NHIDE ? (g_hide[i] ? child(osd, g_hide[i], 0) : NULL) : child(indicators, U.sd, i == NHIDE ? -1 : 0);
            if (v != g_views[i].view) { g_views[i].view = v; g_views[i].s = (bg_supp){ 0, 0 }; }
            bgsupp_tick(&g_views[i].s, i <= NHIDE ? on : rec, v, U.get_opacity, U.set_opacity);
        }
        show_rec(indicators, rec);
        const int said = strcmp(g_message, g_message_next) != 0;
        if (said) memcpy(g_message, g_message_next, sizeof g_message);
        const int line = on != was || g_connecting != g_connecting_next;
        g_connecting = g_connecting_next;
        if (line || said) {
            void *notes = child(root, U.notes, 0), *c = child(notes, U.capsule, 0), *t = child(notes, U.toast, 0);
            if (c && line) U.capsule_event(c, c);
            if (t) U.toast_event(t, t);
            if (on != was) TG_LOG(H, TG_INFO, "stock UI O4 cards %s", on ? "hidden" : "restored");
            was = on;
        }
    }
    __atomic_store_n(&g_pending, 0, __ATOMIC_RELEASE);
}

void stock_ui_set(int analog, int connecting, const char *message)
{
    static int settled = 1, digital;
    if (!g_display) return;
    digital = analog ? 0 : digital + 1;
    if (digital >= RADIO_SETTLE && __atomic_load_n(&g_type_waits, __ATOMIC_ACQUIRE) && g_display->ui_post(set_type, NULL) == 0)
        __atomic_store_n(&g_type_waits, 0, __ATOMIC_RELAXED);
    if (analog != g_on) { __atomic_store_n(&g_on, analog, __ATOMIC_RELAXED); settled = 0; }
    if ((!analog && settled) || __atomic_load_n(&g_pending, __ATOMIC_ACQUIRE)) return;
    g_connecting_next = analog && connecting;
    snprintf(g_message_next, sizeof g_message_next, "%s", analog ? message : "");
    __atomic_store_n(&g_pending, 1, __ATOMIC_RELAXED);
    if (g_display->ui_post(apply, NULL) < 0) __atomic_store_n(&g_pending, 0, __ATOMIC_RELAXED);
    else if (!analog) settled = 1;
}

#define TILE_W 200
#define TILE_H 120
#define MORE_ICON 104
static unsigned char g_icon[TILE_W * TILE_H * 4];
static int g_icon_ok;
static uint64_t xy(int x, int y) { return (uint32_t)x | (uint64_t)(uint32_t)y << 32; }

/* Read an NC01 asset centred into a w x h premultiplied BGRA picture. */
static int nc01_load(const char *name, unsigned char *out, int tw, int th)
{
    static unsigned char line[256 * 4];
    unsigned char h[12];
    char p[256];
    int ok = 0;
    if (H->path(TG_PATH_KIND_FILES, NULL, p, (int)sizeof p - 40) < 0) return 0;
    strcat(p, "/assets/");
    strcat(p, name);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    if (read(fd, h, 12) == 12 && !memcmp(h, "NC01", 4)) {
        const int w = h[4] | h[5] << 8, n = h[8] | h[9] << 8, x0 = (tw - w) / 2, y0 = (th - n) / 2;
        ok = w > 0 && n > 0 && w <= tw && n <= th && w <= 256;
        for (int y = 0; ok && y < n; y++) {
            if (read(fd, line, (size_t)w * 4) != w * 4) { ok = 0; break; }
            for (int x = 0; x < w; x++) {
                unsigned char *d = out + ((y0 + y) * tw + x0 + x) * 4;
                const unsigned a = line[4 * x + 3];
                for (int c = 0; c < 3; c++) d[c] = (unsigned char)((line[4 * x + 2 - c] * a + 127) / 255);
                d[3] = (unsigned char)a;
            }
        }
    }
    close(fd);
    return ok;
}

static void icon_load(void)
{
    g_icon_ok = nc01_load("tile.rgba", g_icon, TILE_W, TILE_H);
}

/* A ResourcesBitmap holding a w x h picture from nc01_load. */
static void *make_bitmap(const unsigned char *pic, int w, int h)
{
    unsigned char *raw = U.create_bmp(0, xy(w, h), 0, 1);
    unsigned char *lk = raw ? U.lock_bmp(raw, 0, 0, xy(w, h), 0, 1) : NULL;
    if (!lk) return NULL;
    unsigned char *px = *(unsigned char **)lk;
    const int dx = *(int *)(lk + 8), dy = *(int *)(lk + 12), ok = px && dx == 4 && dy >= w * 4;
    for (int y = 0; ok && y < h; y++) memcpy(px + (long)y * dy, pic + y * w * 4, (size_t)w * 4);
    U.unlock_bmp(lk);
    unsigned char *o = ok ? U.new_obj(U.res_bmp, 0) : NULL;
    if (!o) return NULL;
    *(void **)(o + 40) = raw;
    memcpy(o + 48, raw + 12, 4);
    memcpy(o + 52, raw + 20, 4);
    memcpy(o + 56, raw + 4, 8);
    o[65] = 1;
    return o;
}

void *stock_ui_icon(void)
{
    return g_icon_ok ? make_bitmap(g_icon, TILE_W, TILE_H) : NULL;
}

#ifdef RAVEN_STANDALONE
/* More menu adapter derived from Tinkerglass device/core/menu/menu.c
 * (Zuim and contributors, based on natartos by grom-labs, AGPL-3.0-or-later).
 * Each row needs its own backing objects for the lifetime of the menu. */
struct more_row {
    uintptr_t item[32], action[8];
    unsigned char icon[MORE_ICON * MORE_ICON * 4];   /* white OEM-style line icon */
    int icon_ok;
};
static struct {
    void *menu_class;
    void (*add)(void *, void *);
    void (*refresh)(void *);
    void (*set_count)(void *, int);
    struct more_row stock, uninstall;
} more;

static void back_to_stock(void *context)
{
    if (context != &more.stock || stock_ui_flying() || stock_ui_analog()) return;
    /* The session supervisor handles normal shutdown and restores the DJI UI.
     * The boot preference lives separately and stays armed across this stop. */
    int fd = open(TG_PATH_RUN "/" TG_FILE_STOP_REQ,
                  O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd >= 0) close(fd);
    else TG_LOG(H, TG_WARN, "Could not request a return to the stock UI");
}

#ifndef RK_N3
static void request_uninstall(void *context)
{
    if (context == &more.uninstall) analog_confirm_uninstall();
}
#endif

static void more_add_row(void *self, const uintptr_t *model, struct more_row *row,
                         const char *title, const char *detail, void (*select)(void *))
{
    void *label = g_new_str(title);
    if (!label) return;
    void *subtitle = detail ? g_new_str(detail) : NULL;
    memcpy(row->item, model, sizeof row->item);
    memcpy(row->action, (void *)model[4], sizeof row->action);
    row->action[4] = (uintptr_t)row;
    row->action[5] = (uintptr_t)select;
    row->action[6] = (uintptr_t)subtitle;
    row->item[4] = (uintptr_t)row->action;
    row->item[16] = (uintptr_t)label;
    row->item[17] = (uintptr_t)subtitle;
    /* Without its own icon the row keeps the stock template's. */
    void *icon = row->icon_ok ? make_bitmap(row->icon, MORE_ICON, MORE_ICON) : NULL;
    if (icon) row->item[5] = (uintptr_t)icon;
    more.add(self, row->item);
}

EXPORT void MxBindableAbstractMenu_Reload(void *self)
{
    REAL(void, "MxBindableAbstractMenu_Reload", void *);
    if (!real) return;
    real(self);
    if (!self || !more.menu_class || *(void **)self != more.menu_class ||
        !more.add || !more.refresh || !more.set_count || !g_new_str ||
        stock_ui_analog() || stock_ui_flying()) return;

    void *data = ((void **)self)[73];
    if (!data) return;
    void **methods = *(void ***)data;
    if (!methods || !methods[11] || !methods[12]) return;
    int (*count)(void *) = (int (*)(void *))methods[11];
    uintptr_t *(*item)(void *, int) = (uintptr_t *(*)(void *, int))methods[12];
    int n = count(data);
    if (n <= 0) return;
    uintptr_t *model = item(data, n - 1);
    if (!model || !model[4]) return;
#ifdef RK_N3
    more_add_row(self, model, &more.stock, "Back to stock till next reboot",
                 "To uninstall Raven, use the web flasher", back_to_stock);
#else
    more_add_row(self, model, &more.stock, "Back to stock till next reboot", NULL, back_to_stock);
    more_add_row(self, model, &more.uninstall, "Uninstall Raven", NULL, request_uninstall);
#endif
    more.set_count(self, 0);
    more.refresh(self);
}
#endif

int stock_ui_start(const tg_host *host)
{
    H = host;
    int ok = 1;
#define S(f, n) (ok &= (*(void **)&(f) = dlsym(RTLD_DEFAULT, n)) != NULL)
    S(U.count, "CoreGroup_CountViews"); S(U.at, "CoreGroup_GetViewAtIndex");
    S(U.get_opacity, "CoreGroup_OnGetOpacity"); S(U.set_opacity, "CoreGroup__OnSetOpacity");
    S(U.capsule_event, "DuNotificationViewCapsule_onEvent"); S(U.toast_event, "DuNotificationViewToast_onEvent");
    S(U.toast, "__vmt_DuNotificationViewToast");
    S(U.osd, "__vmt_DuOSDView"); S(U.record, "__vmt_DuOSDRecordAndCapture"); S(U.indicators, "__vmt_DuOSDRecordIndicators");
    S(U.sd, "__vmt_DuOSDSDStateGroup"); S(U.notes, "__vmt_DuNotificationViewView"); S(U.capsule, "__vmt_DuNotificationViewCapsule");
    S(U.create_bmp, "EwCreateBitmap"); S(U.lock_bmp, "EwLockBitmap"); S(U.unlock_bmp, "EwUnlockBitmap");
    S(U.new_obj, "EwNewObjectIndirect"); S(U.res_bmp, "__vmt_ResourcesBitmap");
    S(g_set_visible, "CoreGroup__OnSetVisible"); S(g_new_str, "EwNewStringAnsi");
    S(g_share_str, "EwShareString"); S(g_set_frame, "MxBindableMenuItemIndexedImageValue_OnSetValueRef");
#undef S
    if (dlsym(RTLD_DEFAULT, "DeviceMiscgProductType") && dlsym(RTLD_DEFAULT, "__vmt_DeviceMiscProductType")) {
        g_product = dlsym(RTLD_DEFAULT, "DeviceMiscgProductType");
        g_product_class = dlsym(RTLD_DEFAULT, "__vmt_DeviceMiscProductType");
        *(void **)&g_auto_object = dlsym(RTLD_DEFAULT, "EwGetAutoObject");
    }
    A.status = dlsym(RTLD_DEFAULT, "DuOSDgCommonStatus");
    A.status_class = dlsym(RTLD_DEFAULT, "__vmt_DuOSDCommonStatus");
    *(void **)&A.connected = dlsym(RTLD_DEFAULT, "DuOSDCommonStatus_OnGetIsUavConnectedProp");
    if (A.status && A.status_class && A.connected) *(void **)&A.motors = dlsym(RTLD_DEFAULT, "DuOSDCommonStatus_OnGetIsMotorUpProp");
    if (!A.motors) TG_LOG(H, TG_WARN, "armed-aircraft status symbols unavailable");
    U.idle = dlsym(RTLD_DEFAULT, "DuPowerManagementgIdleManager");
    U.idle_class = dlsym(RTLD_DEFAULT, "__vmt_DuPowerManagementIdleManager");
    *(void **)&U.idle_state = dlsym(RTLD_DEFAULT, "MxPowerManagementIdleManager_OnGetState");
    *(void **)&U.has_reason = dlsym(RTLD_DEFAULT, "MxPowerManagementIdleManager_Busy");
    *(void **)&U.leave_busy = dlsym(RTLD_DEFAULT, "MxPowerManagementIdleManager_onLeaveBusy");
    if (U.idle && U.idle_class && U.idle_state && U.has_reason && U.leave_busy)
        *(void **)&U.become_busy = dlsym(RTLD_DEFAULT, "MxPowerManagementIdleManager_onBecomeBusy");
    *(void **)&U.load_str = dlsym(RTLD_DEFAULT, "EwLoadString");
    U.rec_literals = dlsym(RTLD_DEFAULT, "__vmt_DuOSDRecStateGroup");
    if (U.load_str && U.rec_literals) *(void **)&U.rec_flicker = dlsym(RTLD_DEFAULT, "DuOSDRecordIndicators_flickerTopRec");
    for (int i = 0; i < NHIDE; i++) g_hide[i] = dlsym(RTLD_DEFAULT, HIDE[i]);
    const tg_display_api *d = host->service_get(TG_SERVICE_DISPLAY, 2);
    if (!ok || !d) { TG_LOG(H, TG_WARN, "stock UI hooks disabled: missing %s", d ? "symbols" : "core.display"); return -1; }
    g_toast_class = U.toast;
    icon_load();
#ifdef RAVEN_STANDALONE
    *(void **)&more.add = dlsym(RTLD_DEFAULT, "MxBindableAbstractMenu_AddItemFromData");
    *(void **)&more.refresh = dlsym(RTLD_DEFAULT, "MxBindableAbstractMenu_Postreload");
    *(void **)&more.set_count = dlsym(RTLD_DEFAULT, "CoreVerticalList_OnSetNoOfItems");
    more.menu_class = dlsym(RTLD_DEFAULT, "__vmt_DuThemedControlsMoreMenu");
    more.stock.icon_ok = nc01_load("more_stock.rgba", more.stock.icon, MORE_ICON, MORE_ICON);
#ifndef RK_N3
    more.uninstall.icon_ok = nc01_load("more_uninstall.rgba", more.uninstall.icon, MORE_ICON, MORE_ICON);
#endif
#endif
    g_display = d;
    return A.motors && g_auto_object ? 0 : -1;
}
