/*
 * bgrec_cache — session-aware, thread-safe cache for DJI's background clip
 * metadata query on Goggles 3 firmware 01.00.1600 (build 38460):
 *   int media_recorder_get_param(void *handle, void *param);
 *
 * Parameter structure (600 bytes on fw 01.00.1600):
 *   offset 0 (uint32_t): query mask (0x10 = background clip metadata)
 *   offset 4 (uint32_t): recorder ID (1 = background recorder)
 *
 * Prevents dji_media_serve from repeatedly opening 0.mov..9.mov and running
 * avformat_find_stream_info every ~3 s while analog is active and idle.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RK_NATIVE_BGREC_CACHE_H
#define RK_NATIVE_BGREC_CACHE_H

#include <stdint.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif

#define BGREC_CLIP_QUERY_MASK    0x10u
#define BGREC_RECORDER_ID        1u
#define BGREC_PARAM_SIZE         600u
#define BGREC_GAP_INVALIDATE_MS  15000

typedef int (*bgrec_real_fn)(void *handle, void *param);

struct bgrec_cache {
#ifdef _WIN32
    CRITICAL_SECTION lock;
    int lock_init;
#else
    pthread_mutex_t lock;
#endif
    int enabled;                 /* 1 only on verified G3 fw 01.00.1600 (build 38460) */
    int valid;
    void *handle;                /* recorder handle identity for cached entry */
    uint32_t gen;                /* bumped on every invalidation to prevent stale fill races */
    int64_t cached_at_ms;
    int64_t last_hit_ms;
    uint32_t hits;
    uint32_t misses;
    uint32_t passthroughs;
    uint32_t invalidations;
    uint8_t data[BGREC_PARAM_SIZE];
};

static inline void bgrec_lock_init(struct bgrec_cache *c)
{
#ifdef _WIN32
    if (!c->lock_init) {
        InitializeCriticalSection(&c->lock);
        c->lock_init = 1;
    }
#else
    pthread_mutex_init(&c->lock, NULL);
#endif
}

static inline void bgrec_lock(struct bgrec_cache *c)
{
#ifdef _WIN32
    EnterCriticalSection(&c->lock);
#else
    pthread_mutex_lock(&c->lock);
#endif
}

static inline void bgrec_unlock(struct bgrec_cache *c)
{
#ifdef _WIN32
    LeaveCriticalSection(&c->lock);
#else
    pthread_mutex_unlock(&c->lock);
#endif
}

static inline void bgrec_cache_init(struct bgrec_cache *c, int enabled)
{
    memset(c, 0, sizeof(*c));
    bgrec_lock_init(c);
    c->enabled = enabled ? 1 : 0;
}

static inline void bgrec_cache_invalidate(struct bgrec_cache *c)
{
    bgrec_lock(c);
    if (c->valid) c->invalidations++;
    c->valid = 0;
    c->handle = NULL;
    c->gen++;
    bgrec_unlock(c);
}

/* Intercept `media_recorder_get_param(void *handle, void *param)`.
 * Reads (mask @ offset 0, recorder_id @ offset 4) from `param` and includes `handle` in the
 * cache key. Never holds the mutex across `real()` so Binder IPC cannot deadlock. */
static inline int bgrec_cache_get_param(struct bgrec_cache *c, bgrec_real_fn real,
                                        int analog_active, int recording_active, int64_t now_ms,
                                        void *handle, void *param)
{
    if (!real) return -1;

    uint32_t mask = 0u, recorder_id = 0u;
    int readable_param = (handle != NULL && param != NULL && (uintptr_t)param >= 0x10000u);
    if (readable_param) {
        memcpy(&mask, (const uint8_t *)param + 0u, sizeof(mask));
        memcpy(&recorder_id, (const uint8_t *)param + 4u, sizeof(recorder_id));
    }

    const int is_bg_clip_query =
        c->enabled &&
        analog_active &&
        !recording_active &&
        readable_param &&
        mask == BGREC_CLIP_QUERY_MASK &&
        recorder_id == BGREC_RECORDER_ID;

    if (!is_bg_clip_query) {
        bgrec_lock(c);
        c->passthroughs++;
        if (!analog_active || recording_active) {
            if (c->valid) c->invalidations++;
            c->valid = 0;
            c->handle = NULL;
            c->gen++;
        }
        bgrec_unlock(c);
        return real(handle, param);
    }

    uint32_t observed_gen = 0u;
    bgrec_lock(c);
    if (c->valid && c->handle == handle) {
        if (now_ms >= c->last_hit_ms && (now_ms - c->last_hit_ms) <= BGREC_GAP_INVALIDATE_MS) {
            memcpy(param, c->data, BGREC_PARAM_SIZE);
            c->last_hit_ms = now_ms;
            c->hits++;
            bgrec_unlock(c);
            return 0;
        }
        /* Extended polling interruption: invalidate and refresh from upstream. */
        c->valid = 0;
        c->handle = NULL;
        c->gen++;
        c->invalidations++;
    }
    observed_gen = c->gen;
    c->misses++;
    bgrec_unlock(c);

    int ret = real(handle, param);

    bgrec_lock(c);
    if (ret == 0 && c->gen == observed_gen) {
        memcpy(c->data, param, BGREC_PARAM_SIZE);
        c->handle = handle;
        c->cached_at_ms = now_ms;
        c->last_hit_ms = now_ms;
        c->valid = 1;
    } else if (ret != 0) {
        /* Failed query (e.g. SD card removed or media error): never cache and clear stale entry. */
        if (c->valid) c->invalidations++;
        c->valid = 0;
        c->handle = NULL;
        c->gen++;
    }
    bgrec_unlock(c);
    return ret;
}

#endif
