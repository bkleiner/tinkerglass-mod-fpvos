/* The other program in the Sparrow2 radio DSP's image (dsp/ceva/build_fpvos_burst.py): for the wide links it takes a burst symbol by
 * symbol straight out of the sample ring, as they arrive, not in blocks of 1 ms. What it, the AP bridge and the host agree on.
 * A link of 5, 10 or 20 MHz has m = 1, 2 or 4 times 432 used tones; 40 MHz is the signal of 20 MHz played twice as fast.
 * service/ar8030_burst.c is the same in C, bit for bit.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_BURST_H
#define FPVOS_BURST_H

#include <stdint.h>

#include "fpvos_track.h"

#define FPVOS_BURST_TONES     432    /* times m: a symbol's used tones, a row */
#define FPVOS_BURST_PILOTS    24     /* times m, of a data symbol */
#define FPVOS_BURST_HALF      12     /* data symbols of a half burst, which has up to 6 m pairs of code words */
#define FPVOS_BURST_PAIRS     24     /* at MCS 10; 16 at 6 and 8 */
#define FPVOS_BURST_ANTS      2
#define FPVOS_BURST_ANTS_MOST 4      /* with all four, 16 bits each, an antenna has a ring of its own */

/* A symbol's window begins in the middle of its prefix. The samples' turn, conjugated, is made of two parts for each antenna:
 * sample 64 c + b by FINE[b] times COARSE[antenna][c], which has the antenna's weight in it. The bridge makes them; the header
 * symbols' LEAD brings those into step with symbol 0. */
#define FPVOS_BURST_FINE      0      /* [64] */
#define FPVOS_BURST_COARSE    64     /* [2][32] */
#define FPVOS_BURST_LEAD      128    /* [3] */
#define FPVOS_BURST_TIMES     131    /* the samples' shift up, before their offsets come off: fpvos_burst_times() */
#define FPVOS_BURST_TURN_WORDS 132
#define FPVOS_BURST_COARSE2   136    /* [2][32]: antennas 2 and 3, when there are four. (The four words before are the offsets') */
#define FPVOS_BURST_TURN_WORDS4 200

/* The DSP's numbers of a burst, in words, by the header and then for each data symbol: the pilots' sum (2), that as used, how
 * often it was doubled for that */
#define FPVOS_BURST_UP        0      /* how far symbol 0 was shifted up (< 0: down) */
#define FPVOS_BURST_SIGNS     1      /* which symbol 0: fpvos_burst_sym0() */
#define FPVOS_BURST_SLOPE     2      /* the sum of the channel's products from tone to tone */
#define FPVOS_BURST_POWER     4      /* the channel's */
#define FPVOS_BURST_ALONG     5      /* of symbol 0 what lies along its values, and the size of all of it */
#define FPVOS_BURST_ALL       6
#define FPVOS_BURST_RATE      7      /* 1 + the place in ar8030_rates_wide[]: MCS 6, 8, 3, 5, 0, -1, 10 */
#define FPVOS_BURST_LESS      8      /* the soft values' factor and shift, by the channel */
#define FPVOS_BURST_SHIFT     9
#define FPVOS_BURST_DUE       10     /* what the pilots' sum / 16 m should be by the channel */
#define FPVOS_BURST_BEND      11     /* from the bridge: how squashed the bursts are | 1 << 16 if that is corrected | FPVOS_BEND_NEAR << 24 */
#define FPVOS_BURST_SUMS      16     /* [24][4] */
#define FPVOS_BURST_NUM_WORDS 112

/* A half burst on its way to the host: these numbers, a head, then the pairs' bits, packed as ar8030_words_bits() reads them */
#define FPVOS_BURST_HEAD      FPVOS_BURST_NUM_WORDS
#define FPVOS_BURST_H_RATE    0      /* 0: not decoded */
#define FPVOS_BURST_H_HALF    1
#define FPVOS_BURST_H_PAIRS   2
#define FPVOS_BURST_H_FAILS   16     /* [24]: failing checks of a pair's words, the later one's << 16 | passes << 12: fpvos_burst_fails(), fpvos_burst_took() */
#define FPVOS_BURST_HEAD_WORDS 48
#define FPVOS_BURST_BITS      (4 * (FPVOS_BURST_HEAD + FPVOS_BURST_HEAD_WORDS)) /* bytes */
#define FPVOS_BURST_BYTES     (FPVOS_BURST_BITS + 24 * 6 * 64) /* the most: MCS 10 at 20 and 40 MHz */
#define FPVOS_BURST_MOST      12     /* passes for a pair, if there is time: 15 fit in the head */
#define FPVOS_BURST_MOST_BASE 12     /* at MCS 0 and -1 */
#define FPVOS_BURST_RATES     7

/* Soft values in DMEM: [I, Q, how far their sizes are over the border between points][symbol][tone], a word each: this
 * symbol's in the low half, that of the one six on in the high one, which is the same bit of the pair's other word.
 * MCS 10 has six planes, too many for that: they have the first six symbols only. A bit in one of the last six is in the high half there,
 * its other word's in the low one. A tone's bits are 0 = I, 1 = its size over the border, 2 = that from the next border, 3 to 5 = the same
 * of Q; the planes are bits 0, 2, 4, 1, 3, 5. */
#define FPVOS_BURST_PLANES    0x2c000
/* Which of them is a pair's bit: 16 bits each, 32 bits' in 16 words, those of bits 16 to 31 in the upper halves. By the number in the planes, but
 * at MCS 6, 8 and 10 by that in either half of them: a bit's place in its word tells which half, FPVOS_BURST_ODD. At MCS 10 | 0x8000
 * if it is in one of the last six symbols. These three lie at dsp_burst_cells_base, the others at dsp_burst_thin_base; at MCS -1, where a bit is
 * on two tones, a pair has two tables. */
#define FPVOS_BURST_THIN      1152   /* words, a pair's */
#define FPVOS_BURST_THIN_ALL  (24 * FPVOS_BURST_THIN)
#define FPVOS_BURST_CELLS_ALL (56 * FPVOS_BURST_THIN)
/* Bit i of a word, before its column is turned: is it a tone's bit 1, 3 or 5? */
#define FPVOS_BURST_ODD(i)    (~(i) & 1)

/* Where they are in DMEM, besides the 5 MHz program's mailbox: jobs 1 (a0 = 1,408 samples in the ring, a2 = its end, a3 = its size: what the
 * antennas have together, as fpvos_comb_measure() has it), 2 (a0 = symbol k's window there, a1 = k | how many << 8 | 1 << 16: the channel follows the pilots, 20 and 40 MHz only; a2, a3), 3 (a0 = pair p's
 * cells, a1 = p | how many << 8, a2 = where the bits go, a3 = passes there are left for it, a4 = where the numbers and the head go, or 0), 6, and 9: back to the 5 MHz program, whose job 9
 * comes here. Each fetches its own constants, which stay in the image in SHARERAM */
#define FPVOS_BURST_AT_NUM    0x200
#define FPVOS_BURST_AT_HEAD   0x3c0
#define FPVOS_BURST_AT_COV    0x480
#define FPVOS_BURST_AT_TURNS  0x4c0
#define FPVOS_BURST_AT_DC     0x6d0   /* [2], or [4] */
/* Four antennas, 16 bits each, a ring an antenna (FPVOS_BURST_STRIDE bytes from one to the next): AT_QUAD is not 0. Jobs 1 and 2 then have
 * antenna 0's address, its ring's end and size; AT_LANES: how many bytes later each antenna's own sample is (0 or more; the capture's
 * lanes are a sample apart). Job 1 leaves what fpvos_comb_read_n(, 4,) reads at AT_COV4. The turn's table has FPVOS_BURST_TURN_WORDS4. */
#define FPVOS_BURST_AT_QUAD   0x138
#define FPVOS_BURST_AT_LANES  0x140   /* [4] */
#define FPVOS_BURST_AT_COV4   0x2300  /* [29] */
#define FPVOS_BURST_STRIDE    179200
#define FPVOS_BURST_STASH_FROM 15     /* job 2's a1 | FPVOS_BURST_KEEP: only keep these symbols' samples (four antennas); | FPVOS_BURST_KEPT: go on from those */
#define FPVOS_BURST_KEEP      0x10000
#define FPVOS_BURST_KEPT      0x20000
#define FPVOS_BURST_AT_SYM0   0x7e80 /* the two symbols 0 there are, a row each: the air unit's own, the one without a link */
#define FPVOS_BURST_AT_SAID   0x36800 /* the three header symbols by the channel, row after row, until the next symbols come */
#define FPVOS_BURST_AT_BEND   0x2b540 /* the transmitter's flaws, 20 and 40 MHz: fpvos_bend.h */
#define FPVOS_BURST_MAGIC     0xb    /* times the other one's, bit by bit */
#define FPVOS_BURST_VECS(rate) ((rate) == 2u || (rate) == 4u ? 7u : (rate) == 7u ? 6u : 5u) /* 64 bytes each, a pair's bits */
static inline uint32_t fpvos_burst_pairs(uint32_t rate, uint32_t m) { return rate < 1u || rate > FPVOS_BURST_RATES ? 0u : rate == 7u ? 6u * m : rate < 3u ? 4u * m : rate < 5u ? 2u * m : rate == 5u ? m : m / 2u; }
/* A pair's word at H_FAILS */
static inline uint32_t fpvos_burst_fails(uint32_t word) { return word & 0xffff0fffu; }
static inline uint32_t fpvos_burst_took(uint32_t word) { return word >> 12 & 15u; }
static inline uint32_t fpvos_burst_high(uint32_t rate) { return rate < 3u || rate == 7u; } /* MCS 6, 8, 10 */
/* Where a pair's cells are: bytes from dsp_burst_cells_base (fpvos_burst_high()), or from dsp_burst_thin_base */
static inline uint32_t fpvos_burst_cells(uint32_t rate, uint32_t pair) {
    return 4u * FPVOS_BURST_THIN * (rate == 1u || rate == 3u ? pair : rate == 2u ? 16u + pair : rate == 7u ? 32u + pair : rate == 4u ? 8u + pair : rate == 5u ? 16u + pair : 20u + 2u * pair);
}

/* A half burst's slot on USB: 64 bytes of head as ever, the numbers and bits, the bridge's words, the sequence number again */
#define FPVOS_BURST_SLOT      10240
#define FPVOS_BURST_SLOT_TLM  9984
typedef char fpvos_burst_fits[64 + FPVOS_BURST_BYTES <= FPVOS_BURST_SLOT_TLM ? 1 : -1];
#define FPVOS_BURST_MARK      0x42000000u /* in the head's word 6, | the link's MHz */
/* The order: this | MHz, 0 = back to 5 MHz and its program. The bridge changes over once the air unit has. With it goes how many
 * ticks (122.88 MHz, signed) later than at 5 MHz the replies follow the bursts. */
#define FPVOS_BURST_ORDER     0x100u
#define FPVOS_BURST_ORDER_NOW 0x200u /* bench: at once */
#define FPVOS_BURST_ORDER_LEAVE 0x400u /* back to 5 MHz, once the air unit has gone there. An order for 20 MHz at 40, or for 40 at 20, is
                                        * carried out in the same way: these have one program */
/* The bridge gives itself these orders (fpvos_reply_loop.h). From the host comes only, once for each width: a0 = this | MHz, a1 as above */
#define FPVOS_BURST_ORDER_SHIFT 0x1000u

/* The channel follows the pilots within a burst on a link of `mhz`: the program for 20 and 40 MHz does it, that for 10 MHz cannot. */
static inline uint32_t fpvos_burst_follows(uint32_t mhz) { return mhz >= 20u; }
/* Job 2's a1 for `n` symbols from k on */
static inline uint32_t fpvos_burst_windows(uint32_t k, uint32_t n) { return k | n << 8; }

/* Symbol 0 has the even tones only. Its signs are two shift registers' sum, whose distance is the air unit's: `id` is the XOR of its
 * 4 address bytes, 0 while it has no link. Its value is turned by 33.6 degrees against the pilots. Row place t (0 .. 432 m - 1);
 * 0: not sent. The sequences: fpvos_burst_seq(). */
#define FPVOS_BURST_PERIOD    2047
static inline void fpvos_burst_seq(uint8_t u[FPVOS_BURST_PERIOD], uint8_t v[FPVOS_BURST_PERIOD]) {
    for (int i = 0; i < FPVOS_BURST_PERIOD; i++) {
        u[i] = i < 11 ? i == 10 : u[i - 9] ^ u[i - 11];
        v[i] = i < 11 ? i == 10 : v[i - 3] ^ v[i - 6] ^ v[i - 9] ^ v[i - 11];
    }
}
static inline int fpvos_burst_sym0(const uint8_t *u, const uint8_t *v, int m, int id, int t) {
    const int start = m == 1 ? 818 : m == 2 ? 602 : 170, at = (start + 1024 * t) % FPVOS_BURST_PERIOD;
    const int tone = t - 216 * m + (t >= 216 * m);
    return tone % 2 ? 0 : u[at] ^ v[(at + 1361 + 1023 * id) % FPVOS_BURST_PERIOD] ? 1 : -1;
}
#define FPVOS_BURST_ID_BUILT  0x0f /* in the image as it is built; the host puts the air unit's there before it asks for a width */
#define FPVOS_BURST_SYM0_RE   27287
#define FPVOS_BURST_SYM0_IM   18143
/* The two header symbols after it are turned by the same angle, 1/2^32 of a turn: so in 191 recorded bursts at 10, 20 and 40 MHz. (The 5 MHz
 * link's program has a table of its own; there neither is turned.) Left in until 2026-12-25: they then fitted symbol 0 only just, and not at
 * all if the carrier was 300 to 600 Hz higher than thought. */
#define FPVOS_BURST_SYM0_TURN 401099233u

/* The shift for samples of this power (the mean of I^2 + Q^2, the louder antenna's): as far up as five times their size fits, turned
 * and through the transform's first stage; a sample at the converter's end (2047) fits at 3. */
static inline uint32_t fpvos_burst_times(uint32_t power) {
    uint32_t s = 8u;
    while (s > 3u && power > (84000000u >> (2u * s))) s--;
    return s;
}

/* Where antenna a's part of the turn is */
static inline uint32_t fpvos_burst_coarse(uint32_t a) { return a < 2u ? FPVOS_BURST_COARSE + 32u * a : FPVOS_BURST_COARSE2 + 32u * (a - 2u); }

/* The turn for a carrier `step` (1/2^32 of a turn a sample), the weights w of `ants` antennas (2 or 4; 2^15 is 1), symbols of `symbol`
 * samples. With four it is FPVOS_BURST_TURN_WORDS4 words. */
static inline void fpvos_burst_turns_n(int32_t step, const int32_t w[][2], uint32_t ants, uint32_t symbol, uint32_t times, volatile uint32_t *to) {
    to[FPVOS_BURST_TIMES] = times;
    for (uint32_t b = 0u; b < 64u; b++) to[FPVOS_BURST_FINE + b] = fpvos_turn16(0u - (uint32_t)step * b, 32767);
    for (uint32_t c = 0u; c < 32u; c++) {
        int32_t re, im;
        fpvos_turn(0u - (uint32_t)step * 64u * c, &re, &im);
        re >>= 15, im >>= 15;
        for (uint32_t a = 0u; a < ants; a++) {
            const int32_t x = (re * w[a][0] - im * w[a][1] + (1 << 14)) >> 15, y = (re * w[a][1] + im * w[a][0] + (1 << 14)) >> 15;
            to[fpvos_burst_coarse(a) + c] = ((uint32_t)x & 0xffffu) | (uint32_t)y << 16;
        }
    }
    for (uint32_t k = 0u; k < 3u; k++) to[FPVOS_BURST_LEAD + k] = fpvos_turn16((uint32_t)step * k * symbol + (k ? FPVOS_BURST_SYM0_TURN : 0u), 16384);
}
static inline void fpvos_burst_turns(int32_t step, const int32_t w[FPVOS_BURST_ANTS][2], uint32_t symbol, uint32_t times, volatile uint32_t *to) {
    fpvos_burst_turns_n(step, w, FPVOS_BURST_ANTS, symbol, times, to);
}

#endif
