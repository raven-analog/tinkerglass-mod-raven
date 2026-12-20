/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RK_USB_TX_H
#define RK_USB_TX_H

#include <stdint.h>

enum rk_tx_state { RK_TX_FREE, RK_TX_FILLING, RK_TX_READY, RK_TX_IN_FLIGHT };

struct rk_tx_queue {
    uint32_t slot[2]; /* low two bits are state, the rest is the producer ticket */
};

static inline uint32_t rk_tx_word(uint32_t ticket, enum rk_tx_state state)
{
    return ticket * 4u + (uint32_t)state;
}

static inline int rk_tx_move(uint32_t *slot, uint32_t before, uint32_t after)
{
    return __atomic_compare_exchange_n(slot, &before, after, 0,
                                       __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
}

static inline int rk_tx_oldest_ready(const uint32_t slots[2])
{
    int a = (slots[0] & 3u) == RK_TX_READY;
    int b = (slots[1] & 3u) == RK_TX_READY;
    return a && (!b || (int32_t)(slots[0] - slots[1]) < 0) ? 0 : b ? 1 : -1;
}

static inline int rk_tx_reserve(struct rk_tx_queue *q, uint32_t ticket, unsigned *dropped)
{
    for (;;) {
        uint32_t a = __atomic_load_n(&q->slot[0], __ATOMIC_ACQUIRE);
        uint32_t b = __atomic_load_n(&q->slot[1], __ATOMIC_ACQUIRE);
        uint32_t slots[2] = {a, b};
        int i = a == RK_TX_FREE ? 0 : b == RK_TX_FREE ? 1 : rk_tx_oldest_ready(slots);
        if (i < 0) return -1;
        if (rk_tx_move(&q->slot[i], slots[i], rk_tx_word(ticket, RK_TX_FILLING))) {
            *dropped += (slots[i] & 3u) == RK_TX_READY;
            return i;
        }
    }
}

static inline void rk_tx_publish(struct rk_tx_queue *q, unsigned i, uint32_t ticket)
{
    __atomic_store_n(&q->slot[i], rk_tx_word(ticket, RK_TX_READY), __ATOMIC_RELEASE);
}

static inline int rk_tx_take(struct rk_tx_queue *q)
{
    for (;;) {
        uint32_t slots[2] = {
            __atomic_load_n(&q->slot[0], __ATOMIC_ACQUIRE),
            __atomic_load_n(&q->slot[1], __ATOMIC_ACQUIRE)
        };
        int i = rk_tx_oldest_ready(slots);
        if (i < 0) return -1;
        if (rk_tx_move(&q->slot[i], slots[i], (slots[i] & ~3u) | RK_TX_IN_FLIGHT)) return i;
    }
}

static inline void rk_tx_release(struct rk_tx_queue *q, unsigned i)
{
    __atomic_store_n(&q->slot[i], RK_TX_FREE, __ATOMIC_RELEASE);
}

#endif
