/* SPDX-License-Identifier: AGPL-3.0-or-later
 * SmartColor: one coherent burst confidence and amplitude controller.
 * No phase decoder or hardware access here; the existing PAL/NTSC phase model supplies
 * coherent burst observations. All gains are relative to the calibrated nominal burst. */
#ifndef RK_SMART_COLOR_H
#define RK_SMART_COLOR_H
#include <stdint.h>

#define RK_SC_ONE 256u
#define RK_SC_FULL_CONF 192u
#define RK_SC_MAX_GAIN 4.0f

enum rk_sc_narrow { RK_SC_WIDE = 0, RK_SC_NARROW_NTSC, RK_SC_NARROW_PAL };

struct rk_smart_color {
    unsigned confidence, locked, sat_q8;
    float amplitude, gain;
    enum rk_sc_narrow narrow;   /* 10 MHz reception: see rk_smart_color_gain */
};

static inline float rk_smart_color_sqrt(float value)
{
    if (!(value > 0.0f)) return 0.0f;
    float x = value > 1.0f ? value : 1.0f;
    for (unsigned i = 0; i < 5u; ++i) x = 0.5f * (x + value / x);
    return x;
}

static inline void rk_smart_color_reset(struct rk_smart_color *c)
{
    *c = (struct rk_smart_color){.narrow = c->narrow};
}

/* ACC gain for a burst of `amplitude` x nominal. The burst sits at blanking, so at 10 MHz the
 * channel filter can cut one of its two FM sidebands, which halves it, while chroma on mid-grey
 * keeps both. Full ACC then up to doubles the picture's colour. A burst between half and nominal
 * can be that or a really weak one, so at 10 MHz correct only part of it (in dB) over that range,
 * and in full below it: half for NTSC, three quarters for PAL, whose 4.43 MHz subcarrier is so
 * near the filter's edge that the picture mostly loses a sideband too. 20 MHz passes both
 * sidebands and keeps the plain ACC. */
static inline float rk_smart_color_gain(float amplitude, enum rk_sc_narrow narrow)
{
    float gain = 1.0f / amplitude;
    if (narrow != RK_SC_WIDE && amplitude < 1.0f) {
        const float root = rk_smart_color_sqrt(amplitude > 0.5f ? amplitude : 0.5f);
        gain *= narrow == RK_SC_NARROW_PAL ? rk_smart_color_sqrt(root) : root;
    }
    return gain > RK_SC_MAX_GAIN ? RK_SC_MAX_GAIN : gain;
}

/* Only a normal vertical blank between adjacent complete fields may retain
 * confidence and amplitude. The caller handles standard-specific phase continuity. */
static inline int rk_smart_color_field_blank(unsigned last_field, unsigned last_row,
                                             unsigned field, unsigned row,
                                             unsigned height, uint64_t elapsed_lines)
{
    return height >= 4u && field == last_field + 1u &&
           last_row >= height - 4u && last_row < height && row < 4u &&
           elapsed_lines >= 3u && elapsed_lines <= 40u;
}

/* A short mid-field gap (e.g. a 20 MHz DMA overrun or dropped block) interrupts
 * line-to-line burst phase tracking, not the transmitter's burst amplitude or
 * colour presence. Retain locked ACC amplitude/confidence across bounded gaps
 * while the caller resets its phase flywheel and re-seeds on the next burst. */
static inline int rk_smart_color_short_gap(unsigned last_field, unsigned last_row,
                                           unsigned field, unsigned row,
                                           unsigned height, uint64_t elapsed_lines)
{
    if (height < 4u || elapsed_lines == 0u || elapsed_lines > 40u) return 0;
    if (field == last_field) return row > last_row && row < height;
    return field == last_field + 1u && row < height && last_row < height;
}

/* Acquire after eight coherent observations; after lock, tolerate brief corruption,
 * fade chroma continuously as evidence decays and unlock at zero. The hold setting
 * remains a line-evidence budget; a bad line costs twice as much as recovery did in
 * the legacy killer. ACC is asymmetrical: suppress excess amplitude promptly,
 * increase gain slowly to avoid boosting a temporarily noisy or weak burst. */
static inline int rk_smart_color_update(struct rk_smart_color *c, int usable,
                                         float amp2, float nominal2, unsigned hold)
{
    if (hold == 0u) hold = 1u;
    if (hold > 10000u) hold = 10000u;
    if (!usable || !(amp2 > 0.0f) || !(nominal2 > 0.0f)) {
        const unsigned decay = c->locked ? (2u * RK_SC_ONE + hold - 1u) / hold : 64u;
        c->confidence = c->confidence > decay ? c->confidence - decay : 0u;
        if (!c->confidence) {
            rk_smart_color_reset(c);
            return 0;
        }
    } else {
        const unsigned add = c->locked ? 16u : 32u;
        c->confidence = c->confidence + add > RK_SC_ONE ? RK_SC_ONE : c->confidence + add;
        float ratio = amp2 / nominal2;
        if (ratio > 6.0f) ratio = 6.0f;
        const float amplitude = rk_smart_color_sqrt(ratio);
        if (!(c->amplitude > 0.0f)) c->amplitude = amplitude;
        else {
            const float alpha = amplitude > c->amplitude ? 0.25f : 0.0625f;
            c->amplitude += alpha * (amplitude - c->amplitude);
        }
        if (c->confidence == RK_SC_ONE) c->locked = 1u;
    }
    if (!c->locked || !(c->amplitude > 0.0f)) {
        c->sat_q8 = 0u;
        c->gain = 0.0f;
        return 0;
    }
    c->sat_q8 = c->confidence >= RK_SC_FULL_CONF ? RK_SC_ONE
                 : c->confidence * RK_SC_ONE / RK_SC_FULL_CONF;
    c->gain = rk_smart_color_gain(c->amplitude, c->narrow);
    return 1;
}

static inline float rk_smart_color_strength(const struct rk_smart_color *c)
{
    return c->gain * ((float)c->sat_q8 * (1.0f / 256.0f));
}
#endif
