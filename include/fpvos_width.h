/*
 * fpvos_width.h — how wide a signal the air unit is asked for, and at which rate when that is more than 5 MHz.
 *
 * The receiver chooses, as Open8030's does. Every link begins at 5 MHz, where fpvos_rate.h has the rates. From there it goes up
 * step by step as far as the user's setting allows: 20 MHz at MCS 6, at MCS 8, 40 MHz at MCS 8. (10 MHz only if that is the most
 * allowed: it needs another DSP image, and with room for 20 there is no use for it.)
 *
 * What is left in reserve is told by the error correction: its passes for a pair of code words, long before one fails. In the
 * simulator (test/ar8030_burst_test.c's bursts, two antennas, 5 and 20 MHz alike), dB over the point where half bursts fail:
 *     passes   3.3   2.4   2.0   1.6   1.2   1.0        0.9   0.5   0.2
 *     MCS 8    0.5   1.5   2.5   3.5   4.5   5.5..8     8.5   9.5   10.5
 *     MCS 6    0.7   1.7   3     5     6     7..10      10.5  12    13
 * MCS 8 needs about 2.2 dB more than MCS 6. Twice the width is 3 dB less signal in each tone.
 *
 * Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_WIDTH_H
#define FPVOS_WIDTH_H

#include <stdint.h>
#include <string.h>

#define FPVOS_WIDTH_STEPS      4
#define FPVOS_WIDTH_UP_US      1000000u  /* with enough in reserve for so long: up */
#define FPVOS_WIDTH_DOWN_US    200000u   /* looked at so often for going down */
#define FPVOS_WIDTH_FIXED_US   1000000u  /* the same with a fixed width */
#define FPVOS_WIDTH_LEAST_N    32u       /* half bursts for a look */
#define FPVOS_WIDTH_WAIT_US    3000000u  /* not there by then: given up */
#define FPVOS_WIDTH_BLOCK_US   5000000u  /* a step that did not hold is not tried for so long, then twice as long ... */
#define FPVOS_WIDTH_BLOCK_MAX  80000000u
#define FPVOS_WIDTH_HOLDS_US   10000000u /* held for so long: the next time counts as the first again */

/* What is on the air. The counters go on counting, over all rates */
typedef struct {
    int      linked;
    int      mhz;       /* 5 if no other */
    int      sure;      /* its bursts are followed and answered */
    int      mcs;       /* as the last ones came */
    uint64_t halves, bad, passes;
} fpvos_width_seen;

typedef struct {
    int      most;      /* MHz */
    int      fixed;     /* bench: that width and no other, at the rate there is; back only when much fails */
    int      steps;
    struct { int mhz, mcs; } at[FPVOS_WIDTH_STEPS]; /* [0]: 5 MHz, any rate */
    int      step;      /* the one wanted */
    int      waits;     /* it was asked for and is not there yet */
    int      from;      /* the one before */
    uint64_t since;     /* asked for, or there, since then */
    int      mcs;       /* the windows are of this rate */
    uint64_t up_t0, up_n0, up_bad0, up_passes0, down_t0, down_n0, down_bad0, down_passes0;
    uint64_t blocked_until[FPVOS_WIDTH_STEPS];
    uint32_t block_us[FPVOS_WIDTH_STEPS];
} fpvos_width;

static inline int fpvos_width_ok(int mhz) { return mhz == 5 || mhz == 10 || mhz == 20 || mhz == 40; }

/* Up to `most` MHz from now on, also while linked. One step down at a time is left to fpvos_width_step(). */
static inline void fpvos_width_most(fpvos_width *w, int most) {
    w->most = most;
    w->at[0].mhz = 5;
    w->at[0].mcs = -1;
    w->steps = 1;
    if (w->fixed) {
        w->at[w->steps].mhz = most;
        w->at[w->steps++].mcs = 6;
        return;
    }
    if (most < 10) return;
    for (int mcs = 6; mcs <= 8; mcs += 2) {
        w->at[w->steps].mhz = most < 20 ? 10 : 20;
        w->at[w->steps++].mcs = mcs;
    }
    if (most < 40) return;
    w->at[w->steps].mhz = 40;
    w->at[w->steps++].mcs = 8;
}

static inline void fpvos_width_init(fpvos_width *w, int most, int fixed) {
    memset(w, 0, sizeof *w);
    w->fixed = fixed;
    w->mcs = -99;
    fpvos_width_most(w, most);
}

static inline void fpvos_width_windows(fpvos_width *w, uint64_t now, const fpvos_width_seen *s) {
    w->mcs = s->mcs;
    w->up_t0 = w->down_t0 = now;
    w->up_n0 = w->down_n0 = s->halves;
    w->up_bad0 = w->down_bad0 = s->bad;
    w->up_passes0 = w->down_passes0 = s->passes;
}

static inline void fpvos_width_go(fpvos_width *w, int step, uint64_t now, const fpvos_width_seen *s) {
    w->from = w->step;
    w->step = step;
    w->waits = 1;
    w->since = now;
    fpvos_width_windows(w, now, s);
}

static inline void fpvos_width_block(fpvos_width *w, int i, uint64_t now) {
    w->block_us[i] = !w->block_us[i] ? FPVOS_WIDTH_BLOCK_US
                   : w->block_us[i] >= FPVOS_WIDTH_BLOCK_MAX / 2u ? FPVOS_WIDTH_BLOCK_MAX : w->block_us[i] * 2u;
    w->blocked_until[i] = now + w->block_us[i];
}

/* 1/100 passes a pair up to which there is enough for the next step; -1: any number will do, 0: none */
static inline int fpvos_width_up(const fpvos_width *w, int mcs) {
    if (w->fixed) return mcs == 6 || mcs == 8 ? -1 : 0;
    if (w->step == 0) { /* 3 or 6 dB, and 1 */
        const int twice = w->at[1].mhz == 10;
        return mcs == 6 ? (twice ? 160 : 105) : mcs == 8 ? (twice ? 200 : 130) : mcs == 10 ? -1 : 0;
    }
    return w->step == 1 ? 170 : 90;  /* MCS 6 to 8: 2.2 dB and 2; 20 to 40 MHz: 3 dB and 5 */
}
/* ... from which on there is too little: 1 dB is left, at 40 MHz 3.5: there is little to lose there */
static inline int fpvos_width_down(const fpvos_width *w) { return w->at[w->step].mhz == 40 ? 160 : w->at[w->step].mcs == 8 ? 275 : 300; }

/* About every 50 ms. Nonzero: something else is wanted from now on, at[step] */
static inline int fpvos_width_step(fpvos_width *w, uint64_t now, const fpvos_width_seen *s) {
    if (!s->linked) { /* a login takes 5 MHz */
        const int was = w->step;
        if (was) fpvos_width_block(w, was, now);
        w->step = w->from = w->waits = 0;
        w->since = now;
        fpvos_width_windows(w, now, s);
        return was != 0;
    }
    if (w->step >= w->steps) { /* the setting has changed */
        fpvos_width_go(w, w->steps - 1, now, s);
        return 1;
    }
    const int mhz = w->at[w->step].mhz;
    if (w->waits) {
        if (s->mhz == mhz && s->sure && (w->step == 0 || s->mcs == w->at[w->step].mcs)) {
            w->waits = 0;
            w->since = now;
            fpvos_width_windows(w, now, s);
        } else if (now - w->since >= FPVOS_WIDTH_WAIT_US) {
            if (w->step > w->from) fpvos_width_block(w, w->step, now);
            int to = w->step;
            while (to > 0 && (to == w->step || w->at[to].mhz != s->mhz)) to--;
            fpvos_width_go(w, to, now, s);
            return 1;
        }
        return 0;
    }
    if (w->step && s->mhz != mhz) { /* lost */
        fpvos_width_block(w, w->step, now);
        fpvos_width_go(w, 0, now, s);
        return 1;
    }
    if (s->mcs != w->mcs || (w->step && s->mcs != w->at[w->step].mcs)) {
        fpvos_width_windows(w, now, s);
        return 0;
    }
    if (now - w->since >= FPVOS_WIDTH_HOLDS_US) w->block_us[w->step] = 0u;

    const uint64_t pairs = 4u * (uint64_t)(mhz == 40 ? 4 : mhz / 5);
    uint64_t n = s->halves - w->down_n0, bad = s->bad - w->down_bad0, passes = s->passes - w->down_passes0;
    if (w->step && now - w->down_t0 >= (w->fixed ? FPVOS_WIDTH_FIXED_US : FPVOS_WIDTH_DOWN_US) && n >= FPVOS_WIDTH_LEAST_N) {
        if (w->fixed ? 4u * bad > n : 8u * bad > n || 100u * passes > (uint64_t)fpvos_width_down(w) * pairs * n) {
            const int two = w->step == 3 && 2u * bad > n;
            fpvos_width_block(w, w->step, now);
            fpvos_width_go(w, w->step - (two ? 2 : 1), now, s);
            return 1;
        }
        w->down_t0 = now;
        w->down_n0 = s->halves;
        w->down_bad0 = s->bad;
        w->down_passes0 = s->passes;
    }
    if (now - w->up_t0 < FPVOS_WIDTH_UP_US) return 0;
    n = s->halves - w->up_n0, bad = s->bad - w->up_bad0, passes = s->passes - w->up_passes0;
    const int most = fpvos_width_up(w, s->mcs);
    const int good = n >= FPVOS_WIDTH_LEAST_N && 200u * bad <= n && most && (most < 0 || 100u * passes <= (uint64_t)most * pairs * n);
    w->up_t0 = now;
    w->up_n0 = s->halves;
    w->up_bad0 = s->bad;
    w->up_passes0 = s->passes;
    if (!good || !s->sure || w->step + 1 >= w->steps || now < w->blocked_until[w->step + 1]) return 0;
    if (w->fixed) w->at[1].mcs = s->mcs;
    fpvos_width_go(w, w->step + 1, now, s);
    return 1;
}

/* The replies follow the bursts by so many us more than at 5 MHz. At 10 MHz it is the same. At 20 a burst begins 40 us sooner than at 10, the
 * replies stay. At 40 the time there is for the burst is 1,400 us shorter, and symbol 0, from which we count, comes 89 us sooner in it. */
static inline int fpvos_width_shift(int mhz) { return mhz == 40 ? 40 - 1400 + 89 : mhz == 20 ? 40 : 0; }

/* The setting: "20 MHz" as in mod.json; 0: it is none of them */
static inline int fpvos_width_parse(const char *v) {
    int mhz = 0;
    while (*v >= '0' && *v <= '9' && mhz < 100) mhz = 10 * mhz + *v++ - '0';
    return fpvos_width_ok(mhz) && (!*v || *v == '\n' || *v == '\r' || !strncmp(v, " MHz", 4)) ? mhz : 0;
}

#endif /* FPVOS_WIDTH_H */
