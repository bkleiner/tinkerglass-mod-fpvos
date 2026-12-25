/* What an air unit's transmitter does to a wide link's signal, taken back (20 and 40 MHz, the DSP's other program, fpvos_burst.h):
 *
 * - At full power its amplifier squashes the peaks (23 dBm: 5.6 dB over the mean are left of 8.7), which by itself takes 16-QAM to 10 to 16
 *   passes a half burst. Undone on the samples by a curve over the size, one family for all air units and widths, chosen by how squashed a
 *   burst is: mean(|x|^4) / mean(|x|^2)^2 is 1.95 for the signal as it was made, and less.
 * - Its phase moves within a symbol, by whatever gets into its oscillator: a camera's lines, the motors' controllers. No frequency is looked for.
 *   Such a movement puts a part of each tone on those beside it, the same everywhere, and a symbol's own points tell which:
 *   ar8030_burst_still(), at MCS 6, 8 and 10. Here is only how many tones away it looks.
 *
 * The first works on the antennas' sum, a sample v at a time: v + v (a u + b u^2), u = |v|^2 / mean. The DSP also makes the sums. The bridge
 * makes the factors out of these, in whole numbers; the host tests run the same code. service/ar8030_burst.c has the DSP's part in C.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_BEND_H
#define FPVOS_BEND_H

#include "fpvos_combine.h"
#include "fpvos_wide.h"

/* What bridge and DSP share, in words */
#define FPVOS_BEND_HOW        0      /* bits: */
#define FPVOS_BEND_ON         1u     /* correct */
#define FPVOS_BEND_SIZES      2u     /* sum up the sizes of symbols 3 and 4 */
#define FPVOS_BEND_UP         1      /* |v|^2 / 2^15 is shifted up by this, to 2,560 .. 5,119 in the mean */
#define FPVOS_BEND_UP_SUMS    2      /* and for the sums by this */
#define FPVOS_BEND_A          3      /* v's factor less 1, 2^11 is 1: p (A + B p), p = |v|^2 so shifted. Q << 16 | I */
#define FPVOS_BEND_B          4
#define FPVOS_BEND_LIMIT      5      /* from this |v|^2 / 2^15 on there is no curve; 1 << 16 | that */
#define FPVOS_BEND_NEAR       6      /* the phase within a symbol: from the tones up to twice so many away, 0: left as it is */
#define FPVOS_BEND_SIZE       8      /* [2][2]: the sums of p and of p^2 / 2^15 */
#define FPVOS_BEND_WORDS      12

#define FPVOS_BEND_NEAR_20    6      /* 131 kHz, tones being 10.9 apart */
#define FPVOS_BEND_NEAR_40    4      /* 175 kHz, 21.9 */
#define FPVOS_BEND_CLEAN      7987       /* 1.95, 2^12 is 1 */
#define FPVOS_BEND_LEAST      410        /* 0.1: less squashed is left as it is */
#define FPVOS_BEND_MOST       1843       /* 0.45: nothing more squashed has been seen */

typedef struct {
    uint32_t mhz;
    uint32_t sizes;             /* bursts whose size is known, up to 8 */
    int32_t  squashed;          /* 2^12 is 1 */
    uint32_t ratio;             /* a data symbol's size to what the antennas' sums say, 2^12 is 1 */
    uint32_t size_due, up_sums; /* what the DSP has been told for this burst */
    uint32_t on, near;          /* the curve is; FPVOS_BEND_NEAR */
} fpvos_bend;

static inline uint32_t fpvos_bend_word(int32_t re, int32_t im) { return ((uint32_t)re & 0xffffu) | (uint32_t)im << 16; }

/* A width begins. What is known of the air unit stays. */
static inline void fpvos_bend_width(fpvos_bend *b, const fpvos_wide_shape *s) {
    b->mhz = s->mhz;
    b->on = 0u;
    if (b->ratio == 0u) b->ratio = 4096u;
}

/* The size of the antennas' sum, |v|^2 / 2^15 in the mean, times 64: from what they have together and their weights */
static inline uint32_t fpvos_bend_power(const fpvos_comb_cov *r, const int32_t w[][2], uint32_t ants, uint32_t times) {
    int64_t all = 0;
    for (uint32_t i = 0u, k = 0u; i < ants; i++) {
        all += (int64_t)r->p[i] * (w[i][0] * w[i][0] + w[i][1] * w[i][1]);
        for (uint32_t j = i + 1u; j < ants; j++, k++) {
            const int32_t re = w[i][0] * w[j][0] + w[i][1] * w[j][1], im = w[i][1] * w[j][0] - w[i][0] * w[j][1];
            all += 2 * ((int64_t)r->x[k][0] * re - (int64_t)r->x[k][1] * im);
        }
    }
    return all <= 0 ? 0u : (uint32_t)((all >> 16) * (1 << 2u * times) >> 23) / 88u;
}

/* The factors for the next burst; `power` is fpvos_bend_power()'s, 0: it is left as it is */
static inline void fpvos_bend_due(fpvos_bend *b, uint32_t power, volatile uint32_t *to) {
    uint32_t up = 1u, how = 0u, size = (uint32_t)((uint64_t)power * b->ratio >> 12);
    b->size_due = power;
    while (up < 7u && size << up < (2560u << 6)) up++;
    size <<= up;
    b->on = 0u;
    for (uint32_t i = FPVOS_BEND_A; i <= FPVOS_BEND_B; i++) to[i] = 0u;
    if (b->mhz >= 20u && size >= (2560u << 6) && size < (5120u << 6)) {
        how = FPVOS_BEND_SIZES;
        b->up_sums = up - 1u;
        to[FPVOS_BEND_UP] = up;
        to[FPVOS_BEND_UP_SUMS] = up - 1u;
        const uint32_t six = 6u * size >> 6;
        to[FPVOS_BEND_LIMIT] = fpvos_bend_word((int32_t)((six < 32767u ? six : 32767u) >> up) + 1, 1);
        if (b->sizes && b->squashed >= FPVOS_BEND_LEAST) {
            const int32_t q = b->squashed < FPVOS_BEND_MOST ? b->squashed : FPVOS_BEND_MOST, qq = q * q / 4, u = (int32_t)size, y = u / 16;
            const int32_t a = 1151 * q - (qq * 1362 >> 8), re = (qq * 501 >> 8) - 72 * q, im = -(qq * 64 >> 8); /* 2^24 is 1 */
            to[FPVOS_BEND_A] = fpvos_bend_word(a * 256 / u, 0);
            to[FPVOS_BEND_B] = fpvos_bend_word(re * 256 / y * 8192 / y, im * 256 / y * 8192 / y);
            b->on = 1u;
        }
    }
    b->near = power == 0u ? 0u : b->mhz == 40u ? FPVOS_BEND_NEAR_40 : b->mhz == 20u ? FPVOS_BEND_NEAR_20 : 0u;
    to[FPVOS_BEND_NEAR] = b->near;
    to[FPVOS_BEND_HOW] = how | (b->on ? FPVOS_BEND_ON : 0u);
}

/* For the report: FPVOS_BURST_BEND */
static inline uint32_t fpvos_bend_tell(const fpvos_bend *b) { return ((uint32_t)b->squashed & 0xffffu) | b->on << 16 | b->near << 24; }

/* The burst was the air unit's: what its sums say */
static inline void fpvos_bend_heard(fpvos_bend *b, const volatile uint32_t *from) {
    const uint32_t how = from[FPVOS_BEND_HOW], n = 4096u;
    if (how & FPVOS_BEND_SIZES) { /* (the DSP rounds down, by half a unit in the mean) */
        const uint32_t p = from[FPVOS_BEND_SIZE] + from[FPVOS_BEND_SIZE + 2] + (n / 2u << b->up_sums), pp = from[FPVOS_BEND_SIZE + 1] + from[FPVOS_BEND_SIZE + 3] + n / 2u;
        const uint32_t mean = p >> 8, square = (uint32_t)((uint64_t)mean * mean >> 12);
        if (square && pp >> 4 < 1u << 17 && b->size_due) {
            const int32_t squashed = FPVOS_BEND_CLEAN - (int32_t)((pp >> 4 << 15) / square);
            const uint32_t ratio = (p >> b->up_sums << 6) / b->size_due; /* p / 4096 * 64 / size_due * 4096 */
            if (b->sizes < 8u) b->sizes++;
            b->squashed += (squashed - b->squashed) / (int32_t)b->sizes;
            b->ratio += (uint32_t)(((int32_t)ratio - (int32_t)b->ratio) / (int32_t)b->sizes);
        }
    }
}

#endif
