/* Which symbols the DSP transforms in each 1 ms block (op 3 of dsp/ceva/build_fpvos_dsp.py). Runs on the bridge; the host
 * tests run the same code. Positions are samples at 5.6 MS/s, counted from the block's first resampled one. */
#ifndef FPVOS_BINS_SCHED_H
#define FPVOS_BINS_SCHED_H

#include <stdint.h>

#define FPVOS_BINS_BLOCK    5600
#define FPVOS_BINS_SYMBOL   544
#define FPVOS_BINS_WINDOW   512
#define FPVOS_BINS_HIST     576   /* samples of the block before that a window can begin in */
#define FPVOS_BINS_SYMS     27    /* of a burst */
#define FPVOS_BINS_MAX      11    /* of a block */
#define FPVOS_BINS_TURN     562   /* the DSP's table: one word a sample, for a window starting anywhere in the cycle of 35 */

/* What the host tells the DSP, in words: the samples' turns, symbol 0's signs, the header symbols' turns by the window's place
 * in the cycle of 35, where in SHARERAM the code words' tables are (ar8030_words_table(), rate after rate; 0: do not correct)
 * and the header tones that tell the rate: each one's place (symbol 1's 432 tones, then symbol 2's) * 4, and bit 16 + i if it is
 * negative at the rate i. For the bridge: whether to go on to soft values, and the bursts' period. */
#define FPVOS_TAB_SYM0      576
#define FPVOS_TAB_LEAD      1008  /* [3][35] */
#define FPVOS_TAB_MAPS      1113
#define FPVOS_TAB_MARKS     1114
#define FPVOS_MARKS         12
#define FPVOS_TAB_SOFT      (FPVOS_TAB_MARKS + FPVOS_MARKS)
#define FPVOS_TAB_PERIOD    (FPVOS_TAB_SOFT + 1)
#define FPVOS_TAB_WORDS     (FPVOS_TAB_SOFT + 2)

/* A soft slot's payload: for each symbol its pilots' sum (2 words) and that as used (one more), the channel, the three header
 * symbols, then a row of tones a symbol; all complex int16. */
#define FPVOS_SOFT_UP       33    /* word: how far the burst was shifted up (< 0: down) */
#define FPVOS_SOFT_HEAD     256   /* bytes */
#define FPVOS_SOFT_ROW      1728
#define FPVOS_SOFT_ROWS     (FPVOS_SOFT_HEAD + 4 * FPVOS_SOFT_ROW)

/* Behind them in the slot: half a burst's data bits, corrected, if the block has its last symbol. Words: the rate (0: nothing
 * here), which half, how many pairs of code words; from 4 on each pair's failing checks (the later word's << 16), from 8 on
 * the passes it took. Then ar8030_words_bits(). */
#define FPVOS_WORDS_AT      26240 /* in the payload */
#define FPVOS_WORDS_HEAD    64
#define FPVOS_WORDS_BYTES   (FPVOS_WORDS_HEAD + 20 * 64)
#define FPVOS_WORDS_WIDE    3     /* MCS 3, 5 and 6: 1, 2, 3, which the header tells apart */
#define FPVOS_WORDS_RATES   5     /* MCS 0: 4, MCS -1: 5 */
#define FPVOS_MAPS_WORDS    (11 * 1152) /* 2 for MCS 3, 2 for 5, 4 for 6, 1 for 0, 2 for -1 */

typedef struct {
    uint32_t on, run, hist;       /* ordered; the DSP makes bins; it has the block before */
    uint32_t seq;                 /* last block */
    int32_t  pos_q8, period_q8;   /* window of symbol 0 of the burst that is due */
    uint32_t k, burst;            /* its next symbol */
    uint32_t renew;               /* a newer position waits for the end of the burst */
    uint32_t new_seq;
    int32_t  new_q8;
} fpvos_bins_sched;

typedef struct {
    int32_t  pos;                 /* symbol 0's window */
    uint32_t k, count, burst;     /* symbols k .. k + count - 1 are in this block */
    int32_t  first;               /* symbol k's window, and its place in the resampler's cycle */
    uint32_t place;
} fpvos_bins_step;

/* Symbol 0's window of some burst lies at at_q8 / 256 of block `seq`. */
static inline void fpvos_bins_order(fpvos_bins_sched *s, uint32_t seq, int32_t at_q8, int32_t period_q8) {
    if (period_q8 < FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL * 256 || seq == 0u) {
        s->on = s->run = s->renew = 0u;
        return;
    }
    s->period_q8 = period_q8;
    s->new_seq = seq;
    s->new_q8 = at_q8;
    s->renew = 1u;
}

/* Block `seq` is next. Returns 0 if it is to stay samples. */
static inline int fpvos_bins_next(fpvos_bins_sched *s, uint32_t seq, fpvos_bins_step *o) {
    const int32_t block = FPVOS_BINS_BLOCK * 256;
    int32_t gone = (int32_t)(seq - s->seq);
    s->seq = seq;
    if (s->on) {
        if (gone < 1 || gone > 256) s->on = s->run = 0u; /* the host orders anew */
        else s->pos_q8 -= gone * block;
        if (gone != 1) s->hist = 0u;
    }
    if (s->renew && (!s->on || s->k == 0u)) {
        int32_t age = (int32_t)(seq - s->new_seq);
        s->renew = 0u;
        if (age > -256 && age < 256) {
            int32_t at = s->new_q8 - age * block, least = s->on ? s->pos_q8 - s->period_q8 / 2 : block;
            while (at < least) at += s->period_q8;
            while (at >= least + s->period_q8) at -= s->period_q8;
            s->pos_q8 = at;
            if (!s->on) s->on = 1u, s->run = s->hist = s->k = 0u;
        }
    }
    if (!s->on || (!s->run && s->pos_q8 >= 2 * block)) return 0;
    s->run = 1u;
    while (s->pos_q8 + FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL * 256 < 0) { /* blocks were lost */
        s->pos_q8 += s->period_q8;
        s->k = 0u;
        s->burst++;
    }
    o->pos = s->pos_q8 >> 8;
    o->first = o->pos + (int32_t)s->k * FPVOS_BINS_SYMBOL;
    while (s->k < FPVOS_BINS_SYMS && o->first < (s->hist ? -FPVOS_BINS_HIST : 0)) {
        s->k++;
        o->first += FPVOS_BINS_SYMBOL;
    }
    o->k = s->k;
    o->burst = s->burst;
    o->count = 0u;
    while (s->k < FPVOS_BINS_SYMS && o->count < FPVOS_BINS_MAX &&
           o->first + (int32_t)o->count * FPVOS_BINS_SYMBOL + FPVOS_BINS_WINDOW <= FPVOS_BINS_BLOCK) {
        o->count++;
        s->k++;
    }
    o->place = (uint32_t)((o->first % 35 + 35) % 35);
    if (s->k == FPVOS_BINS_SYMS) {
        s->pos_q8 += s->period_q8;
        s->k = 0u;
        s->burst++;
    }
    s->hist = 1u;
    return 1;
}

#endif
