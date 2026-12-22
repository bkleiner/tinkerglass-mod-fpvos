/*
 * fpvos_rx_gain.h — receive gain control: how far to turn the radio's RX gain down.
 *
 * The stock firmware picks a gain for its own signals and holds it while we receive; a near air unit then
 * overdrives the converter. This decides, from the peak of the received bursts, how many of the gain table's
 * 2 dB steps to go below that. It never goes above it.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_RX_GAIN_H
#define FPVOS_RX_GAIN_H

#include <stdint.h>

/* Converter counts, full scale 2047. The RFIC itself saturates at ~1600 (s2-docs, chapter 04). */
#define FPVOS_GAIN_HIGH        1400.0f
#define FPVOS_GAIN_LOW         450.0f
#define FPVOS_GAIN_TARGET      900.0f
#define FPVOS_GAIN_CLIP_STEPS  4    /* clipped: the true level is unknown, 8 dB at once */
#define FPVOS_GAIN_MAX_DOWN    20
#define FPVOS_GAIN_MIN_BURSTS  8u   /* per decision */
#define FPVOS_GAIN_MAX_UP      2    /* a step up too far costs more than a slow recovery */

typedef struct {
    int      down;       /* 2 dB steps below the stock gain */
    int      settle;     /* the bursts of the next look may still be at the old gain */
    uint32_t changes;
} fpvos_rx_gain;

/* `peak`: mean over the last bursts of each burst's largest sample. Returns nonzero when `down` changed. */
static inline int fpvos_rx_gain_step(fpvos_rx_gain *g, float peak, uint32_t bursts) {
    if (bursts < FPVOS_GAIN_MIN_BURSTS) return 0;
    if (g->settle) {
        g->settle = 0;
        return 0;
    }
    int d = 0;
    if (peak >= 1900.0f) {
        d = FPVOS_GAIN_CLIP_STEPS;
    } else if (peak > FPVOS_GAIN_HIGH) {
        for (float p = peak; p > FPVOS_GAIN_TARGET && d < FPVOS_GAIN_CLIP_STEPS; p *= 0.794f) d++;
    } else if (peak < FPVOS_GAIN_LOW) {
        for (float p = peak * 1.259f; p < FPVOS_GAIN_TARGET && d > -FPVOS_GAIN_MAX_UP; p *= 1.259f) d--;
    }
    int down = g->down + d;
    if (down < 0) down = 0;
    if (down > FPVOS_GAIN_MAX_DOWN) down = FPVOS_GAIN_MAX_DOWN;
    if (down == g->down) return 0;
    g->down = down;
    g->settle = 1;
    g->changes++;
    return 1;
}

#endif /* FPVOS_RX_GAIN_H */
