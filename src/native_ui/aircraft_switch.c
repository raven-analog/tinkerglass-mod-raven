/*
 * aircraft_switch — add ANALOG row to DJI's Select Aircraft menu
 * (Goggles 3, fw 01.00.1600 build 38460).
 * Adapted from Tinkerglass mods/analog/aircraft_switch.c (AGPL-3.0-or-later)
 * for the mod loader (tg_mod_init / tg_host) and Raven.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "tg.h"
#ifdef RAVEN_TG_MOD
#include "../tg_guard.h"
#endif
#include "aircraft_order.h"
#include "entry.h"
#include "playback.h"
#include "record.h"
#include "stock_ui.h"

TG_MOD("twotoz_analog");

#define BUILD_LINE "ro.build.version.incremental=38460"   /* fw 01.00.1600 */
#define SET_GOT_FROM_VMT 0x2bb80

#define SLOT_SIZE 11
#define SLOT_AT   12

#define TILE_VALUE 32
#define TILE_TITLE 128
#define TILE_IDENT 136
#define TILE_TYPE  144
#define TILE_TYPE_UAV_SWITCH 0x17
#define UAV_INDEX 0x230

typedef struct { void *obj; void *fn; } slot_t;

typedef struct {
    void **ds_vmt;
    void **set_slot;
    int   (*size)(void *ds);
    void *(*at)(void *ds, int index);
    void  (*set)(void *self, int index);
    void  *dismiss;
    const void *value_class;
    void *(*new_str)(const char *);
    void *(*share_str)(void *);
    int   (*compare_str)(const void *, const void *);
    void *(*new_obj)(const void *cls, long arg);
    void *(*copy_tile)(void *tile);
    void  (*post)(slot_t slot, void *sender);
    void  (*set_bitmap)(void *value, void *bitmap);
} ew_syms_t;

static const tg_host *H;
static char g_dir[192] = "";
static ew_syms_t g_ew;
static int g_row = -1;
#ifdef RAVEN_TG_MOD
static int g_priority_menu; /* Leave DJI and Aircraft List in charge of ordering. */
#else
static int g_priority_menu = 1;   /* O4 Pro, O4, ANALOG first; aircraft_priority=0 turns it off */
#endif
static __thread int t_stock_index;
static struct rk_aircraft_order g_order = { .o4 = -1, .pro = -1 };
static void *g_order_ds;

#define NOTE(lvl, ...) do { if (H) TG_LOG(H, lvl, __VA_ARGS__); } while (0)

static int write_file(const char *path, const char *text)
{
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
    if (fd < 0) return 0;
    ssize_t len = (ssize_t)strlen(text);
    int ok = write(fd, text, (size_t)len) == len;
    close(fd);
    return ok;
}

static int request_analog(void)
{
    char enter[224], tmp[224], cmd[224];
    snprintf(enter, sizeof enter, "%s/analog-enter", g_dir);
    snprintf(tmp, sizeof tmp, "%s/menu.cmd.tmp", g_dir);
    snprintf(cmd, sizeof cmd, "%s/menu.cmd", g_dir);
    if (write_file(enter, "1\n") && write_file(tmp, "analog\n") &&
        rename(tmp, cmd) == 0)
        return 1;
    unlink(enter);
    return 0;
}

int request_digital(void)
{
    char leave[224];
    snprintf(leave, sizeof leave, "%s/analog-leave", g_dir);
    if (write_file(leave, "1\n")) return 1;
    NOTE(TG_WARN, "aircraft chosen, but leave marker cannot be written");
    return 0;
}

static void *make_tile(void *ds)
{
    char *stock = g_ew.at(ds, 0);
#ifdef RAVEN_TG_MOD
    /* Aircraft List can hide row zero. Use the first visible stock tile. */
    for (int i = 1; !stock && i < g_order.count; i++) stock = g_ew.at(ds, i);
#endif
    if (!stock || *(int32_t *)(stock + TILE_TYPE) != TILE_TYPE_UAV_SWITCH)
        return NULL;
    void *title = g_ew.new_str(RAVEN_AIRCRAFT_NAME);
    void *value = g_ew.new_obj(g_ew.value_class, 0);
    void *icon = value && g_ew.set_bitmap ? stock_ui_icon() : NULL;
    if (icon) g_ew.set_bitmap(value, icon);
    char *tile = title && value ? g_ew.copy_tile(stock) : NULL;
    if (!tile) return NULL;
    title = g_ew.share_str(title);
    *(void **)(tile + TILE_TITLE) = title;
    *(void **)(tile + TILE_IDENT) = title;
    *(void **)(tile + TILE_VALUE) = value;
    return tile;
}

static int title_matches(const void *title, void *const names[3])
{
    for (unsigned i = 0; i < 3; i++)
        if (names[i] && g_ew.compare_str(title, names[i]) == 0) return 1;
    return 0;
}

static struct rk_aircraft_order aircraft_order(void *ds, int n)
{
    struct rk_aircraft_order order = { n, -1, -1 };
    if (!g_priority_menu || !g_ew.compare_str || n < 2 || n > 32) return order;
    void *o4_names[3] = { g_ew.new_str("DJI O4 Air Unit"), g_ew.new_str("O4 Air Unit"),
                          g_ew.new_str("O4") };
    void *pro_names[3] = { g_ew.new_str("DJI O4 Air Unit Pro"), g_ew.new_str("O4 Air Unit Pro"),
                           g_ew.new_str("O4 Pro") };
    t_stock_index++;
    for (int i = 0; i < n; i++) {
        const char *tile = g_ew.at(ds, i);
        if (!tile || *(const int32_t *)(tile + TILE_TYPE) != TILE_TYPE_UAV_SWITCH) continue;
        const void *title = *(void *const *)(tile + TILE_TITLE);
        if (!title) continue;
        if (title_matches(title, o4_names))
            order.o4 = order.o4 == -1 ? i : -2;
        else if (title_matches(title, pro_names))
            order.pro = order.pro == -1 ? i : -2;
    }
    t_stock_index--;
    return order;
}

/* The interposed DJI selection getter returns stock indices by default. */
int aircraft_selected_row(int index, int analog_row)
{
    if (t_stock_index) return index;
    if (analog_row >= 0) return analog_row;
    return rk_aircraft_view_row(&g_order, index);
}

static void update_aircraft_order(void *ds, int n)
{
    struct rk_aircraft_order updated = aircraft_order(ds, n);
    if (ds != g_order_ds || updated.count != g_order.count ||
        updated.o4 != g_order.o4 || updated.pro != g_order.pro)
        g_row = -1;
    g_order = updated;
    g_order_ds = ds;
    stock_ui_row(rk_aircraft_analog_row(&g_order));
}

static int hook_size(void *ds)
{
    int n = g_ew.size(ds);
    if (t_stock_index) return n;
    update_aircraft_order(ds, n);
    return n > 0 ? n + 1 : n;
}

static void *hook_at(void *ds, int index)
{
    if (t_stock_index) return g_ew.at(ds, index);
    int n = g_ew.size(ds);
    if (g_order_ds != ds || n != g_order.count) update_aircraft_order(ds, n);
    if (index < 0 || index > n || n <= 0) return g_ew.at(ds, index);
    if (index != rk_aircraft_analog_row(&g_order)) {
        int stock = rk_aircraft_stock_row(&g_order, index);
        t_stock_index++;
        void *tile = g_ew.at(ds, stock);
        t_stock_index--;
        return tile;
    }
    t_stock_index++;
    void *tile = make_tile(ds);
    t_stock_index--;
    g_row = tile ? index : -1;
    if (!tile) NOTE(TG_INFO, "no ANALOG row: tile not built");
    return tile;
}

static void hook_set(void *self, int index)
{
    if (t_stock_index) { g_ew.set(self, index); return; }
    if (g_row < 0 || index != g_row) {
        int stock = index;
        if (rk_aircraft_priority(&g_order)) {
            stock = rk_aircraft_stock_row(&g_order, index);
            if (stock < 0) return;
        }
        int analog = stock_ui_analog();
        if (!analog || *(int32_t *)((char *)self + UAV_INDEX) != stock) {
            t_stock_index++;
            g_ew.set(self, stock);
            t_stock_index--;
            if (analog) return;
        } else {
            g_ew.post((slot_t){ self, g_ew.dismiss }, self);
        }
        request_digital();
        return;
    }
    if (stock_ui_flying()) {
        NOTE(TG_INFO, "ANALOG refused: aircraft is armed");
        stock_ui_refuse();
        g_ew.post((slot_t){ self, g_ew.dismiss }, self);
        return;
    }
    if (!request_analog()) {
        NOTE(TG_WARN, "ANALOG pressed, but command files cannot be written");
        return;
    }
    NOTE(TG_INFO, "ANALOG selected -> menu.cmd");
    g_ew.post((slot_t){ self, g_ew.dismiss }, self);
}

static int poke(void **slot, void *value)
{
    uintptr_t ps = (uintptr_t)sysconf(_SC_PAGESIZE);
    void *page = (void *)((uintptr_t)slot & ~(ps - 1));
    if (mprotect(page, ps, PROT_READ | PROT_WRITE) != 0) return 0;
    __atomic_store_n(slot, value, __ATOMIC_RELEASE);
    mprotect(page, ps, PROT_READ);
    return 1;
}

static int install(const ew_syms_t *s)
{
    if (!s->ds_vmt || !s->set_slot || !s->size || !s->at || !s->set ||
        !s->dismiss || !s->value_class || !s->new_str || !s->share_str ||
        !s->new_obj || !s->copy_tile || !s->post) {
        NOTE(TG_WARN, "Select Aircraft hook not installed: missing symbol");
        return 0;
    }
    void **size = &s->ds_vmt[SLOT_SIZE], **at = &s->ds_vmt[SLOT_AT];
    if (*size != (void *)s->size || *at != (void *)s->at ||
        *s->set_slot != (void *)s->set) {
        NOTE(TG_WARN, "Select Aircraft hook not installed: unexpected class layout");
        return 0;
    }
    g_ew = *s;
    if (!poke(s->set_slot, (void *)hook_set) ||
        !poke(at, (void *)hook_at) ||
        !poke(size, (void *)hook_size)) {
        NOTE(TG_ERROR, "Select Aircraft hook not installed: mprotect failed");
        return 0;
    }
    NOTE(TG_INFO, "installed: ANALOG added to Select Aircraft");
    return 1;
}

static int build_ok(const char *prop)
{
    size_t len = strlen(BUILD_LINE);
    while (prop) {
        if (!strncmp(prop, BUILD_LINE, len) &&
            (prop[len] == 0 || prop[len] == '\n' || prop[len] == '\r'))
            return 1;
        prop = strchr(prop, '\n');
        if (prop) prop++;
    }
    return 0;
}

static void resolve(void *h, ew_syms_t *s)
{
    memset(s, 0, sizeof *s);
#define SYM(field, name) (*(void **)(&s->field) = dlsym(h, name))
    SYM(ds_vmt, "__vmt_DuStatusMenuUavSwitchItemMenuDataSource");
    SYM(size, "DuStatusMenuUavSwitchItemMenuDataSource_Size");
#ifdef RAVEN_TG_MOD
    /* Preserve the Aircraft List wrapper if the loader has installed it. */
    *(void **)(&s->at) = dlsym(RTLD_DEFAULT, "DuStatusMenuUavSwitchItemMenuDataSource_At");
#else
    SYM(at, "DuStatusMenuUavSwitchItemMenuDataSource_At");
#endif
    SYM(set, "DuStatusMenuUavSwitchDataSource_OnSetToSetUavType");
    SYM(dismiss, "DuStatusMenuUavSwitchDataSource_DismissCurrentMenu");
    SYM(value_class, "__vmt_MxBindableMenuItemIndexedImageValue");
    SYM(new_str, "EwNewStringAnsi");
    SYM(share_str, "EwShareString");
    SYM(compare_str, "EwCompString");
    SYM(new_obj, "EwNewObjectIndirect");
    SYM(copy_tile, "MxBindableMenuItemData_CreateCopy");
    SYM(post, "EwPostSignal");
    SYM(set_bitmap, "MxBindableMenuItemIndexedImageValue_OnSetBitmap");
#undef SYM
    if (s->ds_vmt)
        s->set_slot = (void **)((char *)s->ds_vmt + SET_GOT_FROM_VMT);
}

static void *worker(void *arg)
{
    (void)arg;
    for (int i = 0; i < 160; i++) {
        void *h = dlopen("libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (!h) h = dlopen("/system/lib64/libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (h) {
            ew_syms_t s;
            resolve(h, &s);
            if (install(&s)) {
                record_start(H);
                playback_start(H, g_dir);
#ifdef RAVEN_TG_MOD
                if (stock_ui_start(H) != 0) {
                    NOTE(TG_WARN, "Raven Analog unavailable: stock UI symbols missing");
                    return NULL;
                }
                /* A stale file cannot grant access after the host UI exits. */
                int ready = open(RAVEN_READY, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
                /* Readable by the channel and view programs, which may run as another user. */
                if (ready >= 0) (void)fchmod(ready, 0644);
                if (ready < 0) NOTE(TG_WARN, "Raven Analog unavailable: cannot create %s (errno %d)", RAVEN_READY, errno);
                else if (flock(ready, LOCK_EX | LOCK_NB) != 0) {
                    NOTE(TG_WARN, "Raven Analog unavailable: cannot lock %s (errno %d)", RAVEN_READY, errno);
                    close(ready);
                } else NOTE(TG_INFO, "Raven Analog ready");
            } else {
                NOTE(TG_WARN, "Select Aircraft hook not installed: symbols missing");
#else
                stock_ui_start(H);
#endif
            }
            return NULL;
        }
        usleep(250 * 1000);
    }
    NOTE(TG_WARN, "Select Aircraft hook not installed: libew_gls.so never loaded");
    return NULL;
}

__attribute__((visibility("default")))
int tg_mod_init(const tg_host *host)
{
    H = host;
#ifdef RAVEN_TG_MOD
    char why[200], text[320];
    const char *blocked = raven_conflict_why(RAVEN_SESSION_LOCK, RAVEN_MODS_DIR, why, sizeof why);
    if (blocked) {
        raven_block_text(text, sizeof text, blocked, why);
        TG_LOG(H, TG_WARN, "Raven Analog disabled: %s", text);
        return 0;
    }
#endif
    if (host->path(TG_PATH_KIND_RUN, NULL, g_dir, sizeof g_dir) < 0)
        snprintf(g_dir, sizeof g_dir, "%s/%s", TG_PATH_RUN, host->mod_id);
    mkdir(g_dir, 0771);
    char priority_path[224];
    snprintf(priority_path, sizeof priority_path, "%s/aircraft_priority", g_dir);
    int cfg = open(priority_path, O_RDONLY | O_CLOEXEC);
    if (cfg >= 0) {
        char enabled;
        if (read(cfg, &enabled, 1) == 1) g_priority_menu = enabled != '0';
        close(cfg);
    }

    char buf[16384];
    int fd = open("/system/build.prop", O_RDONLY | O_CLOEXEC);
    ssize_t n = fd >= 0 ? read(fd, buf, sizeof buf - 1) : -1;
    if (fd >= 0) close(fd);
    buf[n > 0 ? n : 0] = 0;
    if (!build_ok(buf)) {
        TG_LOG(H, TG_WARN, "Select Aircraft hook skipped: requires fw 01.00.1600 (build 38460)");
        return 0;
    }

    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &a, worker, NULL);
    pthread_attr_destroy(&a);
    if (r != 0) TG_LOG(H, TG_ERROR, "no Select Aircraft worker thread");
    if (analog_entry_start(host, g_dir) != 0)
        TG_LOG(H, TG_ERROR, "no entry worker thread");
    return 0;
}
