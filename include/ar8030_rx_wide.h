/*
 * ar8030_rx_wide.h — the bursts of a 10, 20 or 40 MHz link, from samples to corrected data bits (MCS 6 and 8, at 10 MHz 10 too).
 *
 * For now this is a reference for tests and recordings, no part of fpvos_view: the DSP is to do this work. The soft values'
 * scale and the decoder's passes are those of our DSP image, so that the passes it counts are the DSP's.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_RX_WIDE_H
#define FPVOS_AR8030_RX_WIDE_H

#include "ar8030_dsp_rx.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    AR8030_PLACES_MOST = 1730, AR8030_DATA_MOST = 1536, AR8030_PILOTS_MOST = 96, AR8030_FFT_MOST = 2048, /* 20 and 40 MHz */
    AR8030_WORDS_WIDE = 48,     /* a half burst's code words, at most: 20 and 40 MHz; at 10 MHz 16, and 24 at MCS 10 */
    AR8030_BYTES_WIDE = 9216    /* its data, at most */
};

typedef struct {
    int places, mid;            /* place = tone + mid; place 0 and DC (mid) are not used */
    int fft, cp, data, pilots;  /* samples, at 1.12 times the width; of a symbol */
} ar8030_width;
const ar8030_width *ar8030_width_of(int mhz); /* 10, 20 or 40, else NULL. 40 MHz is the signal of 20, played twice as fast */

/* As ar8030_interleaver(): where on air a rate's code bits are, for 12 data symbols. Returns the words, 0 for a rate
 * there is none for. All of MCS -1, 0, 3, 5, 6, 8 and 10 were received at 10 and 20 MHz, 3, 8 and 10 at 40. */
int  ar8030_interleaver_wide(int mhz, int mcs, uint32_t *at);
/* Places of each symbol's pilots and data tones, the pilots' signs, and what the data tones' signs are turned by */
void ar8030_tones_wide(int mhz, uint16_t *pilots, int8_t *signs, uint16_t *data, uint8_t *in_phase, uint8_t *quadrature);
/* Header symbol 1's tones that tell the rates apart at 10 MHz, and at 20 and 40. `positive`: at ar8030_rates_wide[r] (bit r) */
#define AR8030_MARKS_10M 27
#define AR8030_MARKS_20M 56
#define AR8030_RATES_WIDE 7
extern const int8_t ar8030_rates_wide[AR8030_RATES_WIDE]; /* 6, 8, 3, 5, 0, -1, 10 */
typedef struct { int16_t tone; uint8_t positive; } ar8030_mark_wide;
extern const ar8030_mark_wide ar8030_marks_10m[AR8030_MARKS_10M];
extern const ar8030_mark_wide ar8030_marks_20m[AR8030_MARKS_20M];

typedef struct {
    int    mcs, words;          /* words of half a burst */
    int    at;                  /* where symbol 0's prefix begins */
    float  carrier;             /* offset in tones */
    float  snr_db;              /* by the pilots */
    float  coherence;           /* the pilots', 0..1 */
    int    marks_wrong;
    int8_t sym0[AR8030_PLACES_MOST]; /* symbol 0's signs, by place */
    float  sym0_fit;            /* its power along them, of all: 1 = clean */
    int    fails[2][AR8030_WORDS_WIDE];      /* checks that fail at the end */
    int    passes[2][AR8030_WORDS_WIDE / 2]; /* a pair's (words w and w + words / 2) */
    uint8_t data[2][AR8030_BYTES_WIDE];      /* as sent, the scrambler taken off */
} ar8030_burst_wide;

/* `x`: 11.2 MS/s at 10 MHz, 22.4 at 20, 44.8 at 40, the link's carrier near 0. Symbol 0 begins within `reach` of `at`. Returns 0, or -1 if there is no such burst.
 * `pair_passes`: at most so many for a pair of words, 0: as the DSP (6). */
int ar8030_receive_wide(int mhz, const ar8030_cf *x, int n, int at, int reach, int pair_passes, ar8030_burst_wide *b);

#ifdef __cplusplus
}
#endif
#endif
