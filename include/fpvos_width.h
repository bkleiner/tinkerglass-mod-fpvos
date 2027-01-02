/*
 * fpvos_width.h — how wide a signal the air unit is asked for.
 *
 * The receiver chooses, as Open8030's does. Every link begins at 5 MHz. From there it goes up one step at a time as far as the user's
 * setting allows: 20 MHz, 40 MHz. (10 MHz only if that is the most allowed: with room for 20 there is no use for it. By the table below
 * the same bits take no less signal there: 20 MHz do at MCS 0 with 0.7 dB less than 10 MHz at MCS 3, at MCS -1 with as much as 10 MHz at
 * MCS 0, and what is weaker 5 MHz carry as well.) The rate has its own policy, fpvos_rate.h, which works at every width: a signal that gets
 * weaker costs rate first. At
 * 20 MHz MCS 0 does with as much as MCS 5 at 5 MHz and carries more, so 5 MHz is only for what MCS 0 does not hold at 20.
 *
 * What is left in reserve is told by the error correction: its passes for a pair of code words, long before one fails. In the
 * simulator (test/ar8030_burst_test.c's bursts, two antennas, 20 MHz; dB are each antenna's):
 *     passes            3.0   2.5   2.0   1.5   1.0     half bursts fail below
 *     MCS -1           -3.1  -2.6  -1.4  -0.5   2.0     -4.5 dB
 *     MCS 0             0.3   0.9   2.6   4.1   6.5     -1.5
 *     MCS 3             3.3   4.0   5.6   7.2   9.0      2.2
 *     MCS 5             5.3   5.8   6.8   8.0  10        4.5
 *     MCS 6             9.2  10.0  11.8  13.5  15.5      8.7
 *     MCS 8            11.5  12.0  13.1  14.4  17        11.3
 * (1 % of the half bursts, with the 57 passes there is time for in one at 20 MHz. At 40 MHz it is 42, and MCS 6 fails below 10.2, MCS 8 below 12.2.)
 * Twice the width is 3 dB less signal in each tone.
 *
 * It runs on the modem (fpvos_reply_loop.h), which sees the bursts and changes over with the air unit.
 * Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_WIDTH_H
#define FPVOS_WIDTH_H

#include <stddef.h>
#include <stdint.h>
#ifndef FPVOS_RATE_BARE     /* the modem's bridge has no C library: it leaves out what reads text */
#include <string.h>
#else
void *memset(void *dst, int c, size_t n);
#endif

#define FPVOS_WIDTH_STEPS      3
#define FPVOS_WIDTH_UP_US      1000000u  /* with enough in reserve for so long: up */
#define FPVOS_WIDTH_DOWN_US    200000u   /* 40 MHz with too little for so long: 20 */
/* A dip: half bursts fail at 40 MHz and the rate falls to MCS 6, which is as good as MCS 8 at 20, or to MCS 3 if nothing came for
 * 150 ms. MCS 8 is back half a second later, a second after MCS 3. Going to 20 MHz for each cost 2, 4, 8 and 16 s of 40 MHz in a flight whose signal was strong again at once (2026-12-25). */
#define FPVOS_WIDTH_DIP_US     1200000u  /* not back at MCS 8 by then: 20 MHz */
#define FPVOS_WIDTH_DIP_ASK_US 400000u   /* so long MCS 8 may still come, and fail, before the air unit has changed */
#define FPVOS_WIDTH_DIPS       3u        /* so many, each within DIPS_US of the one before: 20 MHz too, for each breaks a picture */
#define FPVOS_WIDTH_DIPS_US    5000000u
#define FPVOS_WIDTH_LOW_US     500000u   /* 20 MHz where not even MCS 0 holds, for so long: 5 */
#define FPVOS_WIDTH_LOST_US    1000000u  /* most of so long failed, and the rate stays the same: 5 MHz. The air unit may not hear us ask for a lower one */
#define FPVOS_WIDTH_ROW        5         /* with less in reserve while the rate changes, for so many of the first: up as well */
#define FPVOS_WIDTH_LEAST_N    32u       /* half bursts for a look */
#define FPVOS_WIDTH_WAIT_US    3000000u  /* not there by then: given up */
#define FPVOS_WIDTH_BLOCK_US   2000000u  /* a step that did not hold is not tried for so long, then twice as long ... */
#define FPVOS_WIDTH_BLOCK_MAX  32000000u
#define FPVOS_WIDTH_AGAIN_US   60000000u /* ... if it fails again so soon after that; else it counts as the first time */

/* What is on the air. The counters go on counting, over all rates */
typedef struct {
    int      linked;
    int      mhz;       /* 5 if no other */
    int      sure;      /* its bursts are followed and answered */
    int      mcs;       /* as the last ones came */
    int      held;      /* the rate is a fixed one */
    int      snr;       /* 1/10 dB over thermal noise (0: unknown) */
    uint64_t halves, bad, passes;
    uint64_t halves1, bad1, passes1; /* of these the bursts' first halves */
} fpvos_width_seen;

typedef struct {
    int      most;      /* MHz */
    int      fixed;     /* bench: that width and no other; back only when much fails */
    int      steps, at[FPVOS_WIDTH_STEPS]; /* MHz; [0]: 5 */
    int      step;      /* the one wanted */
    int      moved;     /* by the setting its width is another one now */
    int      mcs;       /* and the rate to begin with there */
    int      waits;     /* it was asked for and is not there yet */
    int      from;      /* the one before */
    uint64_t since;     /* asked for, or there, since then */
    int      seen_mcs;  /* the windows are of this rate */
    uint64_t up_t0, up_n0, up_bad0, up_passes0, down_t0, down_n0, down_bad0, down_passes0;
    uint64_t sum_t0, sum_n0, sum_bad0, sum_passes0; /* the last look at 5 MHz, and since sum_t0, over all rates: */
    uint64_t sum_n, sum_bad, sum_took, sum_most, sum_loose;
    int      row;       /* that many times on end it was enough by the loose measure */
    uint64_t low_t0;    /* since then nothing above MCS -1 has held */
    uint64_t lost_t0, lost_n0, lost_bad0;
    int      lost_mcs;
    uint64_t blocked_until[FPVOS_WIDTH_STEPS];
    uint32_t block_us[FPVOS_WIDTH_STEPS];
    uint64_t dip_t0, dip_last;  /* 40 MHz: the dip we are in began, 0: none; the last one did */
    uint32_t dips;              /* in a row */
} fpvos_width;

static inline int fpvos_width_ok(int mhz) { return mhz == 5 || mhz == 10 || mhz == 20 || mhz == 40; }

/* Up to `most` MHz from now on, also while linked. The way down is left to fpvos_width_step(). */
static inline void fpvos_width_most(fpvos_width *w, int most) {
    const int was = w->step > 0 && w->step < w->steps ? w->at[w->step] : 0;
    w->most = most;
    w->steps = 0;
    w->at[w->steps++] = 5;
    if (most >= 10) w->at[w->steps++] = w->fixed ? most : most < 20 ? 10 : 20;
    if (most >= 40 && !w->fixed) w->at[w->steps++] = 40;
    if (was && w->step > 0 && w->step < w->steps && w->at[w->step] != was) w->moved = 1; /* 10 MHz to 20, or back */
}

static inline void fpvos_width_init(fpvos_width *w, int most, int fixed) {
    memset(w, 0, sizeof *w);
    w->fixed = fixed;
    w->seen_mcs = -99;
    fpvos_width_most(w, most);
}

static inline void fpvos_width_windows(fpvos_width *w, uint64_t now, const fpvos_width_seen *s) {
    w->seen_mcs = s->mcs;
    w->up_t0 = w->down_t0 = now;
    w->up_n0 = w->down_n0 = s->halves;
    w->up_bad0 = w->down_bad0 = s->bad;
    w->up_passes0 = w->down_passes0 = s->passes;
}

static inline void fpvos_width_sum_from(fpvos_width *w, uint64_t now) {
    w->sum_t0 = now;
    w->sum_n = w->sum_bad = w->sum_took = w->sum_most = w->sum_loose = 0u;
}

static inline void fpvos_width_lost_from(fpvos_width *w, uint64_t now, const fpvos_width_seen *s) {
    w->lost_t0 = now;
    w->lost_mcs = s->mcs;
    w->lost_n0 = s->halves;
    w->lost_bad0 = s->bad;
}

static inline void fpvos_width_go(fpvos_width *w, int step, int mcs, uint64_t now, const fpvos_width_seen *s) {
    w->from = w->step;
    w->step = step;
    w->mcs = mcs;
    w->waits = 1;
    w->since = w->low_t0 = now;
    w->dip_t0 = 0u;
    w->dips = 0u;
    fpvos_width_windows(w, now, s);
    fpvos_width_lost_from(w, now, s);
}

static inline void fpvos_width_block(fpvos_width *w, int i, uint64_t now) {
    w->block_us[i] = !w->block_us[i] || now >= w->blocked_until[i] + FPVOS_WIDTH_AGAIN_US ? FPVOS_WIDTH_BLOCK_US
                   : w->block_us[i] >= FPVOS_WIDTH_BLOCK_MAX / 2u ? FPVOS_WIDTH_BLOCK_MAX : w->block_us[i] * 2u;
    w->blocked_until[i] = now + w->block_us[i];
}

/* Twice the pairs of code words in a half burst */
static inline uint64_t fpvos_width_pairs2(int mhz, int mcs) {
    const uint64_t m = mhz == 40 ? 4u : (uint64_t)mhz / 5u;
    return m * (mcs == 10 ? 12u : mcs >= 6 ? 8u : mcs >= 3 ? 4u : mcs == 0 || m == 1u ? 2u : 1u);
}

#define FPVOS_WIDTH_UP40_10    250       /* the same at MCS 10: 2.50 pass/pair (60/half), still <= 0.5% loss */
#define FPVOS_WIDTH_UP40       50u       /* 1/100 passes a pair at MCS 8 up to which 40 MHz are tried: 8 a half burst */
/* At high thermal SNR (>= 36 dB, >= 15 dB link margin) the air unit's PA self-EVM ceiling (esp. fixed 26 dBm on
 * Ascent Lite+) floors 20 MHz MCS 8 at ~9-17 passes/half-burst even when 40 MHz decodes at ~4 passes/half-burst. */
#define FPVOS_WIDTH_SNR40      360       /* 1/10 dB thermal SNR above which passes are EVM-limited, not noise-limited */
#define FPVOS_WIDTH_UP40_STRONG 115u     /* 1/100 passes a pair at MCS 8 when SNR >= 36 dB: 18.4 a half burst */
/* 1/100 passes a pair up to which there is enough for the next step, and the rate to begin with there; -1: any number will do, 0: none.
 * 20 MHz are 6 dB, and then MCS 3 has 2.5 left; 10 MHz are 3 */
static inline int fpvos_width_up(const fpvos_width *w, int mcs, int snr, int *first) {
    *first = w->step && !w->fixed && mcs == 10 ? 8 : mcs;
    if (w->fixed) return -1;
    if (w->step == 0) {
        *first = w->at[1] == 10 ? 5 : 3;
        return mcs == 6 ? 200 : mcs == 8 ? 240 : mcs == 10 ? -1 : 0;
    }
    /* 20 to 40 MHz: 3 dB. With 0.9 it went up at 12 to 15 passes a half burst and came back four times in 30 s, a keyframe and lost
     * blocks each time (2026-12-25, the air unit at 25 mW); a strong signal has 0.1 to 0.5, unless PA-EVM limited at high SNR */
    return mcs == 8 ? (snr >= FPVOS_WIDTH_SNR40 ? (int)FPVOS_WIDTH_UP40_STRONG : (int)FPVOS_WIDTH_UP40) : mcs == 10 ? FPVOS_WIDTH_UP40_10 : 0; /* (from MCS 10 on with 8) */
}
#define FPVOS_WIDTH_ENOUGH0          140u      /* 1/100 passes at MCS -1 up to which MCS 0 holds */
#define FPVOS_WIDTH_DOWN40           160u      /* 1/100 passes at MCS 8 from which on 40 MHz are too much: 2.5 dB are left */
#define FPVOS_WIDTH_DOWN40_SNR       300       /* 1/10 dB thermal SNR above which error-free passes are PA-EVM / AGC limited */
#define FPVOS_WIDTH_DOWN40_STRONG    225u      /* 1/100 passes at MCS 8 when SNR >= 30 dB and zero errors: 36.0 a half burst */
#define FPVOS_WIDTH_DOWN40_STRONG_US 500000u   /* sustained window for error-free high-SNR passes-only demotion */

/* Nonzero: there have been too many */
static inline int fpvos_width_dip(fpvos_width *w, uint64_t now) {
    w->dips = w->dips && now - w->dip_last < FPVOS_WIDTH_DIPS_US ? w->dips + 1u : 1u;
    w->dip_t0 = w->dip_last = now;
    return w->dips >= FPVOS_WIDTH_DIPS;
}

/* At 40 MHz, at MCS `was` at the last look, `n` half bursts into this one, `bad` of them failed. Nonzero: it is too much */
static inline int fpvos_width_leaves40(fpvos_width *w, uint64_t now, const fpvos_width_seen *s, int was, uint64_t n, uint64_t bad) {
    if (was == 6 && s->mcs < 6) return 1; /* that does not hold either */
    if (s->mcs < 8 && !w->dip_t0 && fpvos_width_dip(w, now)) return 1;
    if (s->mcs < 8 && now - w->dip_t0 >= FPVOS_WIDTH_DIP_US) return 1;
    if (s->mcs > 8) return 0;             /* the rate goes first, always */
    if (now - w->down_t0 < FPVOS_WIDTH_DOWN_US || n < FPVOS_WIDTH_LEAST_N) return 0;
    const int much = 8u * bad > n;
    if (s->mcs < 8) return much;
    const int strong = !bad && s->snr >= FPVOS_WIDTH_DOWN40_SNR;
    const uint64_t limit = strong ? FPVOS_WIDTH_DOWN40_STRONG : FPVOS_WIDTH_DOWN40;
    if (much || 200u * (s->passes - w->down_passes0) > limit * fpvos_width_pairs2(40, 8) * n) {
        if (!bad) return !strong || now - w->down_t0 >= FPVOS_WIDTH_DOWN40_STRONG_US;
        return w->dip_t0 ? now - w->dip_t0 >= FPVOS_WIDTH_DIP_ASK_US : fpvos_width_dip(w, now); /* the rate goes first */
    }
    w->dip_t0 = 0u; /* over */
    return 0;
}

/* The same at 5 MHz while the rate goes up and down. There the channel is measured once a burst. On the move among reflections it is another
 * one by the burst's end, so the faster rates lose half bursts however strong the signal is, no rate stays for a second, and 20 MHz, which
 * follow the channel, would never be tried. So here the second goes on over the changes, and only the bursts' first halves are looked at:
 * the channel is still nearly right in them, while a signal too weak shows in both alike. Each brings what its rate may take, as above, and
 * all of them together are to have done with that. The slower rates have to have a lot left (`most`), for much of what they take may be a
 * signal too weak; or somewhat less (`loose`) for 5 s on end. One that failed counts FPVOS_WIDTH_FAILED passes a pair on top, for a
 * hopeless one takes none. MCS 10 tells nothing about MCS 8 and is left out. (What came in the look in which the rate changes counts for the
 * new one: one in some ten.) Not at a fixed rate, which would have to hold there */
#define FPVOS_WIDTH_FAILED     4u
static inline int fpvos_width_moving(fpvos_width *w, uint64_t now, const fpvos_width_seen *s) {
    static const struct { int mcs; uint64_t most, loose; } k[] = { { 0, 0u, 70u }, { 3, 30u, 110u }, { 5, 30u, 75u }, { 6, 200u, 200u }, { 8, 240u, 240u } };
    const uint64_t n = s->halves1 - w->sum_n0, bad = s->bad1 - w->sum_bad0, passes = s->passes1 - w->sum_passes0;
    w->sum_n0 = s->halves1;
    w->sum_bad0 = s->bad1;
    w->sum_passes0 = s->passes1;
    if (w->step || w->waits || w->fixed || w->steps < 2 || s->held || !s->sure || s->mhz != 5 || s->mcs < 0) {
        fpvos_width_sum_from(w, now);
        w->row = 0;
        return 0;
    }
    const uint64_t pairs2 = fpvos_width_pairs2(5, s->mcs);
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++) {
        if (k[i].mcs != s->mcs) continue;
        w->sum_n += n;
        w->sum_bad += bad;
        w->sum_took += 200u * passes + 100u * FPVOS_WIDTH_FAILED * pairs2 * bad;
        w->sum_most += k[i].most * pairs2 * n;
        w->sum_loose += k[i].loose * pairs2 * n;
    }
    if (now - w->sum_t0 < FPVOS_WIDTH_UP_US) return 0;
    const int some = w->sum_n >= FPVOS_WIDTH_LEAST_N && 8u * w->sum_bad <= w->sum_n;
    w->row = some && w->sum_took <= w->sum_loose ? w->row + 1 : 0;
    const int good = some && (w->sum_took <= w->sum_most || w->row >= FPVOS_WIDTH_ROW);
    fpvos_width_sum_from(w, now);
    return good && now >= w->blocked_until[1];
}

/* About every 50 ms. Nonzero: something else is wanted from now on, at[step], to begin with `mcs` */
static inline int fpvos_width_step(fpvos_width *w, uint64_t now, const fpvos_width_seen *s) {
    const int moving = s->linked && fpvos_width_moving(w, now, s);
    if (!s->linked) { /* a login takes 5 MHz */
        const int was = w->step;
        if (was) fpvos_width_block(w, was, now);
        w->step = w->from = w->waits = w->moved = 0;
        w->since = w->low_t0 = now;
        fpvos_width_windows(w, now, s);
        fpvos_width_lost_from(w, now, s);
        fpvos_width_sum_from(w, now);
        w->sum_n0 = s->halves1, w->sum_bad0 = s->bad1, w->sum_passes0 = s->passes1;
        w->row = 0;
        return was != 0;
    }
    if (w->step >= w->steps) { /* the setting has changed */
        fpvos_width_go(w, w->steps - 1, s->mcs > 8 ? 8 : s->mcs, now, s);
        w->moved = 0;
        return 1;
    }
    if (w->moved) {
        const int up = w->at[w->step] > s->mhz; /* 3 dB less in each tone: a rate that needs that much less */
        w->moved = 0;
        fpvos_width_go(w, w->step, !up ? (s->mcs > 8 ? 8 : s->mcs) : s->mcs >= 8 ? 6 : s->mcs == 6 ? 5 : s->mcs == 5 ? 3 : s->mcs == 3 ? 0 : -1, now, s);
        return 1;
    }
    /* Too weak for any wide link, or our requests do not get through (2026-12-24: 40 s without a picture).
     * Toggling between base rates MCS 0 and MCS -1 under >50% loss does not reset the timer. */
    const int base_pair = s->mcs >= -1 && s->mcs <= 0 && w->lost_mcs >= -1 && w->lost_mcs <= 0;
    if (!w->step || s->mhz == 5 || (!base_pair && s->mcs != w->lost_mcs)) {     /* (or the rate still changes) */
        fpvos_width_lost_from(w, now, s);
    } else if (now - w->lost_t0 >= FPVOS_WIDTH_LOST_US) {
        const uint64_t all = s->halves - w->lost_n0, lost = s->bad - w->lost_bad0;
        if (all >= FPVOS_WIDTH_LEAST_N && 2u * lost > all) {
            fpvos_width_block(w, w->step, now);
            fpvos_width_go(w, 0, 0, now, s);
            return 1;
        }
        fpvos_width_lost_from(w, now, s);
    }
    if (moving) { /* (at 5 MHz) */
        fpvos_width_go(w, 1, s->mcs >= 5 ? 3 : 0, now, s);
        return 1;
    }
    const int mhz = w->at[w->step];
    if (w->waits) {
        if (s->mhz == mhz && s->sure) {
            w->waits = 0;
            w->since = w->low_t0 = now;
            fpvos_width_windows(w, now, s);
        } else if (now - w->since >= FPVOS_WIDTH_WAIT_US) {
            if (w->step > w->from) fpvos_width_block(w, w->step, now);
            int to = w->step;
            while (to > 0 && (to == w->step || w->at[to] != s->mhz)) to--;
            fpvos_width_go(w, to, to ? s->mcs : 0, now, s);
            return 1;
        }
        return 0;
    }
    if (w->step && s->mhz != mhz) { /* lost */
        fpvos_width_block(w, w->step, now);
        fpvos_width_go(w, 0, 0, now, s);
        return 1;
    }

    uint64_t n = s->halves - w->down_n0, bad = s->bad - w->down_bad0;
    /* (at MCS -1 with enough for MCS 0, that is only not tried again yet) */
    const int enough = s->mcs == -1 && n && 200u * (s->passes - w->down_passes0) <= FPVOS_WIDTH_ENOUGH0 * fpvos_width_pairs2(mhz, -1) * n;
    if (s->mcs > 0 || ((s->mcs == 0 || enough) && 8u * bad <= n)) w->low_t0 = now;
    if (w->step && !w->fixed && now - w->low_t0 >= FPVOS_WIDTH_LOW_US) {
        fpvos_width_block(w, w->step, now);
        /* Always enter 5 MHz at base rate MCS 0 (never MCS 3): base-rate bursts always arrive on 5 MHz even if
         * the air unit has not yet heard the 5 MHz width order, preventing a 20 MHz / 5 MHz deaf blackout. */
        fpvos_width_go(w, 0, 0, now, s);
        return 1;
    }
    const int was = w->seen_mcs;
    if (s->mcs != was) {
        fpvos_width_windows(w, now, s);
        if (w->step < 2) return 0;
        n = bad = 0u;
    }
    if (w->step == 2 && fpvos_width_leaves40(w, now, s, was, n, bad)) {
        fpvos_width_block(w, w->step, now);
        fpvos_width_go(w, 1, s->mcs > 3 && 2u * bad > n ? 3 : s->mcs, now, s);
        return 1;
    }
    const uint32_t down_us = (w->step == 2 && s->mcs == 8 && !bad && s->snr >= FPVOS_WIDTH_DOWN40_SNR
        && 200u * (s->passes - w->down_passes0) > FPVOS_WIDTH_DOWN40_STRONG * fpvos_width_pairs2(40, 8) * n)
        ? FPVOS_WIDTH_DOWN40_STRONG_US : FPVOS_WIDTH_DOWN_US;
    if (now - w->down_t0 >= down_us && n >= FPVOS_WIDTH_LEAST_N) {
        w->down_t0 = now;
        w->down_n0 = s->halves;
        w->down_bad0 = s->bad;
        w->down_passes0 = s->passes;
    }
    if (now - w->up_t0 < FPVOS_WIDTH_UP_US) return 0;
    n = s->halves - w->up_n0, bad = s->bad - w->up_bad0;
    const uint64_t passes = s->passes - w->up_passes0;
    int first;
    const int most = fpvos_width_up(w, s->mcs, s->snr, &first);
    const int good = n >= FPVOS_WIDTH_LEAST_N && 200u * bad <= n && most && (most < 0 || 200u * passes <= (uint64_t)most * fpvos_width_pairs2(mhz, s->mcs) * n);
    w->up_t0 = now;
    w->up_n0 = s->halves;
    w->up_bad0 = s->bad;
    w->up_passes0 = s->passes;
    if (!good || !s->sure || w->step + 1 >= w->steps || now < w->blocked_until[w->step + 1]) return 0;
    fpvos_width_go(w, w->step + 1, first, now, s);
    return 1;
}

/* Back at 5 MHz the base rates tell nothing about the air unit's width: they come at 5 MHz whatever it is set to, and the first faster
 * burst is a wide one again, which nobody listens to (2026-12-24: minutes at MCS 0 with a strong signal). So it is asked for 5 MHz
 * until faster ones have come right there. */
#define FPVOS_WIDTH_OWED_N     8u        /* half bursts, right ones */
#define FPVOS_WIDTH_OWED_US    250000u   /* asked so often, after the first 2 s: */
#define FPVOS_WIDTH_OWED_SLOW  1000000u
typedef struct {
    int      on;
    uint64_t since, last, right0;
} fpvos_width_owed;

static inline void fpvos_width_owe(fpvos_width_owed *o, uint64_t now, uint64_t right) {
    o->on = 1;
    o->since = o->last = now;
    o->right0 = right;
}

/* About every 50 ms. `narrow`: 5 MHz is wanted and nothing wide comes in; `right`: half bursts at MCS 3 and up without an error, all so
 * far. Nonzero: ask for 5 MHz now */
static inline int fpvos_width_owes(fpvos_width_owed *o, uint64_t now, int linked, int wanted5, int narrow, uint64_t right) {
    if (!linked || !wanted5) o->on = 0; /* a login takes 5 MHz; or it is to be wide again, for which faster ones were right */
    if (!o->on) return 0;
    if (!narrow) o->right0 = right;     /* these are still the wide ones */
    if (right - o->right0 >= FPVOS_WIDTH_OWED_N) {
        o->on = 0;
        return 0;
    }
    if (now - o->last < (now - o->since < 2000000u ? FPVOS_WIDTH_OWED_US : FPVOS_WIDTH_OWED_SLOW)) return 0;
    o->last = now;
    return 1;
}

/* The replies follow the bursts by so many us more than at 5 MHz. At 10 MHz it is the same. At 20 a burst begins 40 us sooner than at 10, the
 * replies stay. At 40 the time there is for the burst is 1,400 us shorter, and symbol 0, from which we count, comes 89 us sooner in it. */
static inline int fpvos_width_shift(int mhz) { return mhz == 40 ? 40 - 1400 + 89 : mhz == 20 ? 40 : 0; }

#ifndef FPVOS_RATE_BARE
/* The setting: "20 MHz" as in mod.json; 0: it is none of them */
static inline int fpvos_width_parse(const char *v) {
    int mhz = 0;
    while (*v >= '0' && *v <= '9' && mhz < 100) mhz = 10 * mhz + *v++ - '0';
    return fpvos_width_ok(mhz) && (!*v || *v == '\n' || *v == '\r' || !strncmp(v, " MHz", 4)) ? mhz : 0;
}
#endif

#endif /* FPVOS_WIDTH_H */
