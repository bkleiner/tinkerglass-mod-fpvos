/* Why does a wide link lose half bursts? The log has a line a second, which tells that some failed, not what was before: fewer and fewer in
 * reserve, a burst that was not there, an overrun of ours, or nothing at all. So the last ones are kept, and once some fail, those before
 * and after go to the log together. And of those that failed, with the ones next to them, what the DSP measured: was the burst misread (timing,
 * carrier, a weight), or was something else on the air for some symbols?
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_FALL_H
#define FPVOS_FALL_H

#include "fpvos_burst.h"
#include "fpvos_wide.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define FPVOS_FALL_KEPT    56u
#define FPVOS_FALL_AFTER   24u      /* so many of them come after it */
#define FPVOS_FALL_AMONG   16u      /* two failed among so many: a fall */
#define FPVOS_FALL_POWERS  8u       /* power and gain for every so many */
#define FPVOS_FALL_TEXT    2600u
#define FPVOS_FALL_CLOSE   16u      /* so many half bursts in detail */
#define FPVOS_FALL_REST    400u     /* a second without another report */
#define FPVOS_FALL_MOST    200u     /* reports: some 400 KB of log */

typedef struct {
    uint8_t  mhz, mcs, half, failed, passes, over, missed; /* mcs: + 2, 0: not decoded; failed: pairs; over, missed: since the one before */
    uint8_t  gain[4];               /* steps down */
    uint32_t power[2];
    /* The DSP's: symbol 0 along its values (%), 1/16 samples behind the place, the carrier the symbols were turned back by, the antennas'
     * weights (%), and of each data symbol the pilots' sum: its size (8: as the channel says) and its angle (1/16 turn) */
    uint8_t  fit, weight[4], size[FPVOS_BURST_HALF], angle[FPVOS_BURST_HALF];
    int32_t  late, step;
} fpvos_fall_half;

typedef struct {
    fpvos_fall_half e[FPVOS_FALL_KEPT];
    uint32_t n, last_bad, end;      /* half bursts so far; 1 + the last one that failed; 1 + where the report ends, 0: none is due */
    uint32_t over, missed;
    uint32_t rest, reports;         /* no report before n is there; so many so far */
} fpvos_falls;

static inline void fpvos_fall_look(fpvos_fall_half *e, const uint32_t *slot, const uint32_t comb[2]) {
    const uint32_t *num = slot + 16;
    fpvos_wide_track t;
    memset(&t, 0, sizeof t);
    for (int i = 0; i < 4; i++) {
        const uint32_t w = (comb[i / 2] >> 16 * (i & 1) & 0xffffu) * 100u >> 15;
        e->weight[i] = (uint8_t)(w < 255u ? w : 255u);
    }
    e->step = (int32_t)slot[8];
    if (fpvos_wide_shape_of(e->mhz, &t.s)) return;
    const int32_t all = (int32_t)num[FPVOS_BURST_ALL];
    const double fit = all > 0 ? 100.0 * (int32_t)num[FPVOS_BURST_ALONG] / all : 0.0, due = 16.0 * t.s.m * (int32_t)num[FPVOS_BURST_DUE];
    e->fit = (uint8_t)(fit < 0.0 ? 0.0 : fit > 255.0 ? 255.0 : fit);
    t.at = slot[4];
    e->late = fpvos_wide_late(&t, num);
    for (uint32_t s = 0u; s < FPVOS_BURST_HALF; s++) {
        const uint32_t *p = num + FPVOS_BURST_SUMS + 4u * (s + (e->half ? FPVOS_BURST_HALF : 0u));
        const double x = (int32_t)p[0], y = (int32_t)p[1], size = due > 0.0 ? 64.0 * (x * x + y * y) / (due * due) : 0.0; /* 8 times the size, squared */
        while (e->size[s] < 15u && (e->size[s] + 0.5) * (e->size[s] + 0.5) < size) e->size[s]++;
        e->angle[s] = (uint8_t)(((uint32_t)fpvos_angle((int32_t)p[0], (int32_t)p[1]) + 0x08000000u) >> 28);
    }
}

/* A slot from a wide link, with its head, the gain words of the four antennas and how much of each was in the sum. Nonzero: there is a report, and nothing more is to be
 * put in until fpvos_fall_done() */
static inline int fpvos_fall_put(fpvos_falls *f, const uint32_t *slot, const uint32_t gain[4], const uint32_t comb[2]) {
    static const uint8_t mcs[FPVOS_BURST_RATES + 1] = { 0, 8, 10, 5, 7, 2, 1, 12 };  /* MCS 6, 8, 3, 5, 0, -1, 10 */
    const uint32_t *h = slot + 16 + FPVOS_BURST_HEAD, rate = h[FPVOS_BURST_H_RATE], pairs = h[FPVOS_BURST_H_PAIRS];
    const uint32_t over = slot[14] & 0xffffffu, missed = slot[9] & 0xffffu;
    fpvos_fall_half *e = &f->e[f->n % FPVOS_FALL_KEPT];
    memset(e, 0, sizeof *e);
    e->mhz = (uint8_t)slot[6];
    if (rate <= FPVOS_BURST_RATES && pairs <= FPVOS_BURST_PAIRS) {
        uint32_t took = 0u;
        e->mcs = mcs[rate];
        e->half = (uint8_t)(h[FPVOS_BURST_H_HALF] & 1u);
        for (uint32_t p = 0u; rate && p < pairs; p++) took += fpvos_burst_took(h[FPVOS_BURST_H_FAILS + p]), e->failed += fpvos_burst_fails(h[FPVOS_BURST_H_FAILS + p]) != 0u;
        e->passes = (uint8_t)(took < 255u ? took : 255u);
        if (rate) fpvos_fall_look(e, slot, comb);
    }
    if (f->n) {
        const uint32_t o = (over - f->over) & 0xffffffu;
        e->over = (uint8_t)(o < 9u ? o : 9u);
        e->missed = missed > f->missed;
    }
    f->over = over;
    f->missed = missed;
    for (int i = 0; i < 4; i++) e->gain[i] = (uint8_t)(gain[i] >> 24 & 0x7fu);
    e->power[0] = slot[12];
    e->power[1] = slot[13];
    f->n++;
    if (e->failed || e->missed) {
        if (!f->end && f->n >= f->rest && f->reports < FPVOS_FALL_MOST && f->last_bad && f->n - f->last_bad < FPVOS_FALL_AMONG) f->end = f->n + FPVOS_FALL_AFTER;
        f->last_bad = f->n;
    }
    return f->end && f->n >= f->end;
}

/* The report: each half burst's passes; "M8" where the rate is another, "x3" three pairs failed, "o" we were too slow, "-" no burst */
static inline void fpvos_fall_say(const fpvos_falls *f, char *to, size_t size) {
    const uint32_t from = f->n > FPVOS_FALL_KEPT ? f->n - FPVOS_FALL_KEPT : 0u;
    int mcs = -1;
    size_t at = 0u;
#define FALL_ADD(...) do { const int w_ = snprintf(to + at, size - at, __VA_ARGS__); if (w_ < 0 || (size_t)w_ >= size - at) return; at += (size_t)w_; } while (0)
    FALL_ADD("%u MHz:", f->e[from % FPVOS_FALL_KEPT].mhz);
    for (uint32_t i = from; i < f->n; i++) {
        const fpvos_fall_half *e = &f->e[i % FPVOS_FALL_KEPT];
        FALL_ADD(" ");
        if (e->over) FALL_ADD("o");
        if (e->missed || !e->mcs) {
            FALL_ADD("-");
            continue;
        }
        if (e->mcs != mcs) FALL_ADD("M%d:", e->mcs - 2);
        mcs = e->mcs;
        FALL_ADD("%u", e->passes);
        if (e->failed) FALL_ADD("x%u", e->failed);
    }
    FALL_ADD(" | power, steps down:");
    for (uint32_t i = from; i < f->n; i += FPVOS_FALL_POWERS) {
        const fpvos_fall_half *e = &f->e[i % FPVOS_FALL_KEPT];
        FALL_ADD(" %u/%u,%u/%u/%u/%u", e->power[0], e->power[1], e->gain[0], e->gain[1], e->gain[2], e->gain[3]);
    }
    /* #place in the list, h: second half: fit, late, step; weights; pilots' sizes and angles */
    FALL_ADD(" | close:");
    for (uint32_t i = from, n = 0u; i < f->n && n < FPVOS_FALL_CLOSE; i++) {
        const fpvos_fall_half *e = &f->e[i % FPVOS_FALL_KEPT];
        int near = 0;
        for (uint32_t k = i > from + 2u ? i - 2u : from; k <= i + 2u && k < f->n; k++) near |= f->e[k % FPVOS_FALL_KEPT].failed != 0u;
        if (!near || !e->mcs) continue;
        n++;
        FALL_ADD(" #%u%s:%u,%d,%d;%u/%u/%u/%u;", i - from, e->half ? "h" : "", e->fit, e->late, e->step, e->weight[0], e->weight[1], e->weight[2], e->weight[3]);
        for (uint32_t s = 0u; s < FPVOS_BURST_HALF; s++) FALL_ADD("%x", e->size[s]);
        FALL_ADD(",");
        for (uint32_t s = 0u; s < FPVOS_BURST_HALF; s++) FALL_ADD("%x", e->angle[s]);
    }
#undef FALL_ADD
}
static inline void fpvos_fall_done(fpvos_falls *f) {
    f->end = f->last_bad = 0u;
    f->rest = f->n + FPVOS_FALL_REST;
    f->reports++;
}

#endif
