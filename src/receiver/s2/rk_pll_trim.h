/* SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * Continuous fractional PLL clock trimming for Goggles 3 (media0_pll / 10).
 * Informed by Tinkerglass PR #84 / tinkerglass-mod-analog view/trim.c
 * (AGPL-3.0-or-later): writes only the 24-bit fractional register F of
 * media0_pll via /dev/mem after strict device-tree & register validation,
 * letting the OLED panel clock smoothly follow the camera without output_ctrl(0)
 * blackouts.
 */
#ifndef RK_PLL_TRIM_H
#define RK_PLL_TRIM_H

#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>
#ifndef _WIN32
#include <sys/mman.h>
#endif

#define RK_PLL_TRIM_NODE     "/proc/device-tree/clocks/media0_pll/"
#define RK_PLL_TRIM_TCXO     "/proc/device-tree/clocks/clk_tcxo/clock-frequency"
#define RK_PLL_TRIM_MEM      "/dev/mem"
#define RK_PLL_TRIM_FIXED    "dji,no-change-rate"
#define RK_PLL_TRIM_VERSION  32u
#define RK_PLL_TRIM_BASE_PPM 100.0       /* the PLL must have room for this, or no trim at all */
#define RK_PLL_TRIM_MAX_PPM  300.0       /* the menu's largest; t->max_ppm is what this PLL has room for */
#define RK_PLL_TRIM_FRAC_ON  (1u << 27)

struct rk_pll_trim {
    volatile uint32_t *reg;
    void *map;
    size_t size;
    double whole;
    double own;
    double max_ppm;
};

static inline int rk_pll_read_be_words(const char *path, uint32_t *out, int count)
{
    uint8_t buf[32];
    if (count <= 0 || count > 8) return -1;
    int fd = open(path, O_RDONLY);
    if (fd < 0) return -1;
    ssize_t got = read(fd, buf, (size_t)count * 4u);
    close(fd);
    if (got != (ssize_t)count * 4) return -1;
    for (int i = 0; i < count; i++) {
        out[i] = ((uint32_t)buf[4 * i] << 24) | ((uint32_t)buf[4 * i + 1] << 16) |
                 ((uint32_t)buf[4 * i + 2] << 8) | (uint32_t)buf[4 * i + 3];
    }
    return 0;
}

static inline double rk_pll_trim_absd(double x) { return x < 0.0 ? -x : x; }

/* Only the fraction is written, so the trim ends where the fraction would leave 0..1. */
static inline double rk_pll_trim_room(double whole, double own)
{
    double room = (own < 1.0 - own ? own : 1.0 - own) / (whole + own) * 1.0e6;
    return room < RK_PLL_TRIM_MAX_PPM ? room : RK_PLL_TRIM_MAX_PPM;
}

static inline void rk_pll_trim_set(struct rk_pll_trim *t, double ppm)
{
    if (!t || !t->reg || !(rk_pll_trim_absd(ppm) <= t->max_ppm)) return;
    double f = ((t->whole + t->own) * (1.0 + ppm * 1.0e-6) - t->whole) * 16777216.0;
    if (f < 0.0 || f >= 16777215.5) return;
    uint32_t frac = (uint32_t)(f + 0.5);
    uint32_t was = t->reg[2];
    uint32_t next = (was & 0xff000000u) | (frac & 0x00ffffffu);
    if (next != was) t->reg[2] = next;
}

static inline int rk_pll_trim_open(struct rk_pll_trim *t)
{
    if (!t) return -1;
    *t = (struct rk_pll_trim){0};
#ifdef _WIN32
    return -1;
#else
    uint32_t reg[2] = {0}, shift[4] = {0}, version = 0, rate = 0, tcxo = 0;
    if (rk_pll_read_be_words(RK_PLL_TRIM_NODE "reg", reg, 2) ||
        rk_pll_read_be_words(RK_PLL_TRIM_NODE "dji,reg-shift", shift, 4) ||
        rk_pll_read_be_words(RK_PLL_TRIM_NODE "dji,clk-version", &version, 1) ||
        rk_pll_read_be_words(RK_PLL_TRIM_NODE "dji,def-rate", &rate, 1) ||
        rk_pll_read_be_words(RK_PLL_TRIM_TCXO, &tcxo, 1) ||
        version != RK_PLL_TRIM_VERSION || !tcxo || !rate ||
        access(RK_PLL_TRIM_NODE RK_PLL_TRIM_FIXED, F_OK) != 0 ||
        (reg[0] & 0xfffu) || reg[1] < 16u || reg[1] > 0x10000u ||
        (shift[0] & 3u) || shift[0] > reg[1] - 16u ||
        shift[2] != shift[0] + 8u || shift[3] != shift[0] + 12u) {
        return -1;
    }

    int fd = open(RK_PLL_TRIM_MEM, O_RDWR | O_SYNC | O_CLOEXEC);
    void *m = (fd < 0) ? MAP_FAILED
                       : mmap(NULL, reg[1], PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)reg[0]);
    if (fd >= 0) close(fd);
    if (m == MAP_FAILED) return -1;

    volatile uint32_t *r = (volatile uint32_t *)((uint8_t *)m + shift[0]);
    uint32_t a = r[0], f = r[2] & 0x00ffffffu;
    uint32_t M = a & 0xfffu, N = (a >> 12) & 0x3fu, P1 = (a >> 18) & 7u, P2 = (a >> 21) & 7u;
    double own = (N && P1 && P2) ? ((double)rate * N * P1 * P2 / (double)tcxo - (double)M) : -1.0;
    double now = (N && P1 && P2) ? ((double)tcxo * ((double)M + (double)f / 16777216.0) / N / P1 / P2) : 0.0;
    double span = ((double)M + own) * RK_PLL_TRIM_BASE_PPM * 1.0e-6;
    if (!(a & RK_PLL_TRIM_FRAC_ON) || own < span || own > 1.0 - span ||
        rk_pll_trim_absd(now / (double)rate - 1.0) > (RK_PLL_TRIM_MAX_PPM + 100.0) * 1.0e-6) {
        munmap(m, reg[1]);
        return -1;
    }
    t->reg = r;
    t->map = m;
    t->size = reg[1];
    t->whole = (double)M;
    t->own = own;
    t->max_ppm = rk_pll_trim_room((double)M, own);
    rk_pll_trim_set(t, 0.0);
    return 0;
#endif
}

static inline void rk_pll_trim_close(struct rk_pll_trim *t)
{
    if (!t || !t->reg) return;
    rk_pll_trim_set(t, 0.0);
#ifndef _WIN32
    if (t->map && t->size) munmap(t->map, t->size);
#endif
    *t = (struct rk_pll_trim){0};
}

#endif
