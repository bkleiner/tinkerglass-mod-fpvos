/* Finding the air unit's bursts without the host. For each 1 ms block the DSP gives a few numbers (FPVOS_SEEK_*): how loud each
 * 40 us are, and where symbols seem to begin, from their cyclic prefix. The bridge finds a burst in some 7 ms of that, and
 * has the tracker (fpvos_track.h) try it: whether it is the air unit is told by symbol 0 and the pilots, as ever. What the
 * numbers leave open, which symbol is the first and the carrier offset in whole tones, is tried in turn, a burst each.
 * Whole numbers only, on the bridge; the host tests run the same code.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_SEARCH_H
#define FPVOS_SEARCH_H

#include "fpvos_track.h"

#ifndef FPVOS_SEARCH_FN
#define FPVOS_SEARCH_FN     static inline
#endif

/* The DSP's numbers, in words. The products are x[n + 512] conj(x[n]) of samples at 5.6 MS/s, shifted up so that the largest has
 * 12 bits, one symbol's length upon the other for 10 of them from FPVOS_BINS_HIST ahead of the block on, / 8, and then summed over
 * 32. The last word is the shift again: the job is done. */
#define FPVOS_SEEK_UP       0     /* the shift */
#define FPVOS_SEEK_AT       1     /* 0 .. 543: where the sum is largest */
#define FPVOS_SEEK_RE       2
#define FPVOS_SEEK_IM       3
#define FPVOS_SEEK_BEST     4     /* its square, and all 544 of them together, / 1024 each */
#define FPVOS_SEEK_ALL      5
#define FPVOS_SEEK_POWER    8     /* [25]: the power of 224 samples each */
#define FPVOS_SEEK_PIECES   25
#define FPVOS_SEEK_PIECE    224
#define FPVOS_SEEK_WORDS    64

#define FPVOS_SEEK_BLOCKS   8
#define FPVOS_SEEK_HAVE     (FPVOS_SEEK_BLOCKS * FPVOS_SEEK_PIECES)
#define FPVOS_SEEK_BURST    70    /* pieces */
#define FPVOS_SEEK_LEAD     1010  /* samples of a burst before symbol 0 */
#define FPVOS_SEEK_PERIOD   129229590 /* 5,633.963 us, the air unit's, in samples / 4096 */
#define FPVOS_SEEK_TONE     (-1)  /* where the carrier is, in tones: the receiver's tables are one off */
#define FPVOS_SEEK_TRIES    15    /* 3 first symbols x 5 tones */
#define FPVOS_SEEK_WAIT     4u    /* bursts that fit, for one of them to have its data right */
#define FPVOS_SEEK_LOST     12u   /* bursts in a row that were not the air unit's: search again */

#define FPVOS_SEEK_ING      0u    /* the DSP is to give its numbers */
#define FPVOS_SEEK_TRY      1u    /* a burst is found, and being tried */
#define FPVOS_SEEK_HAS      2u    /* it is the air unit: the tracker follows it */

typedef struct {
    uint32_t have;                /* blocks in a row */
    uint32_t seq;                 /* the newest */
    uint32_t p[FPVOS_SEEK_HAVE];  /* oldest first */
    struct { uint32_t best, all; int32_t at, re, im; } s[FPVOS_SEEK_BLOCKS];
    uint32_t state;               /* FPVOS_SEEK_ING, _TRY, _HAS */
    uint32_t tried;               /* which of the FPVOS_SEEK_TRIES */
    uint32_t at_seq;
    int32_t  at, step, good;      /* samples / 4096 from block at_seq on; the offset within a tone; the last one that was right, 0: none */
} fpvos_seek;

/* Begin anew; `good` stays */
FPVOS_SEARCH_FN void fpvos_seek_reset(fpvos_seek *s, fpvos_bins_sched *b) {
    s->have = s->state = s->tried = 0u;
    b->on = b->run = b->renew = 0u;
}

/* Has the tracker try `tried`, from block `seq` on. The likely ones first: the tone that was right the last time, or the usual
 * one, and the symbol where the burst seems to begin. */
FPVOS_SEARCH_FN void fpvos_seek_try(fpvos_seek *s, uint32_t seq, fpvos_bins_sched *b, fpvos_track *t) {
    static const int8_t sym[3] = { 0, -1, 1 }, tone[5] = { 0, -1, 1, -2, 2 };
    const int32_t near = s->good ? s->good : FPVOS_SEEK_TONE * FPVOS_STEP_TONE - FPVOS_STEP_TONE / 4;
    int32_t step = s->step;
    while (step - near > FPVOS_STEP_TONE / 2) step -= FPVOS_STEP_TONE;
    while (near - step > FPVOS_STEP_TONE / 2) step += FPVOS_STEP_TONE;
    while (s->at_seq != seq) { /* the same place in a later burst */
        s->at_seq++;
        s->at -= FPVOS_BINS_BLOCK * FPVOS_BINS_ONE;
        if (s->at < 0) s->at += FPVOS_SEEK_PERIOD;
    }
    s->state = FPVOS_SEEK_TRY;
    fpvos_track_start(t, step + tone[s->tried / 3u] * FPVOS_STEP_TONE);
    fpvos_bins_order(b, seq, s->at + sym[s->tried % 3u] * FPVOS_BINS_SYMBOL * FPVOS_BINS_ONE, FPVOS_SEEK_PERIOD);
}

/* Did any code word come out right? `head`: FPVOS_WORDS_HEAD's words */
FPVOS_SEARCH_FN int fpvos_words_right(const volatile uint32_t *head) {
    for (uint32_t i = 0u; head[0] && i < head[2] && i < FPVOS_WORDS_PAIRS; i++)
        if ((head[FPVOS_WORDS_FAILS + i] & 0xffffu) == 0u || head[FPVOS_WORDS_FAILS + i] >> 16 == 0u) return 1;
    return 0;
}

/* The tracker has had another burst (fpvos_track_burst()), in block `seq`; `right`: fpvos_words_right(). Returns nonzero if the
 * air unit is lost. */
FPVOS_SEARCH_FN int fpvos_seek_burst(fpvos_seek *s, uint32_t seq, fpvos_bins_sched *b, fpvos_track *t, int right) {
    if (s->state == FPVOS_SEEK_HAS) {
        if (t->missed < FPVOS_SEEK_LOST) {
            if (t->missed == 0u) s->good = t->step;
            return 0;
        }
        fpvos_seek_reset(s, b);
        return 1;
    }
    if (s->state != FPVOS_SEEK_TRY) return 0;
    /* Another pair's air unit has the same pilots, and if it is strong, its symbol 0 fits as well as ours does when weak. But
     * its data does not come out right. */
    if (t->taken && t->missed == 0u && right) s->state = FPVOS_SEEK_HAS;
    else if (t->taken && t->taken < FPVOS_SEEK_WAIT && t->missed == 0u) return 0;
    else if (++s->tried < FPVOS_SEEK_TRIES) fpvos_seek_try(s, seq, b, t);
    else fpvos_seek_reset(s, b);
    return 0;
}

/* The numbers of block `seq`. Returns nonzero once there is something to try: fpvos_seek_try(). */
FPVOS_SEARCH_FN int fpvos_seek_block(fpvos_seek *s, uint32_t seq, const volatile uint32_t *num) {
    const uint32_t last = FPVOS_SEEK_HAVE - FPVOS_SEEK_PIECES;
    if (s->have && seq != s->seq + 1u) s->have = 0u;
    s->seq = seq;
    for (uint32_t i = 0u; i < last; i++) s->p[i] = s->p[i + FPVOS_SEEK_PIECES];
    for (uint32_t i = 0u; i + 1u < FPVOS_SEEK_BLOCKS; i++) s->s[i] = s->s[i + 1u];
    const int32_t down = 2 * (6 - (int32_t)num[FPVOS_SEEK_UP]) - 8; /* the same measure for all; at most 20 + 16 - 8 bits */
    for (uint32_t i = 0u; i < FPVOS_SEEK_PIECES; i++) {
        const uint32_t v = num[FPVOS_SEEK_POWER + i];
        s->p[last + i] = down >= 0 ? v << down : v >> -down;
    }
    s->s[FPVOS_SEEK_BLOCKS - 1].best = num[FPVOS_SEEK_BEST];
    s->s[FPVOS_SEEK_BLOCKS - 1].all = num[FPVOS_SEEK_ALL];
    s->s[FPVOS_SEEK_BLOCKS - 1].at = (int32_t)num[FPVOS_SEEK_AT];
    s->s[FPVOS_SEEK_BLOCKS - 1].re = (int32_t)num[FPVOS_SEEK_RE];
    s->s[FPVOS_SEEK_BLOCKS - 1].im = (int32_t)num[FPVOS_SEEK_IM];
    if (s->have < FPVOS_SEEK_BLOCKS) s->have++;
    if (s->have < FPVOS_SEEK_BLOCKS) return 0;

    /* The loudest stretch as long as a burst, against as much of the time around it as there is */
    uint64_t sum = 0u, most = 0u;
    uint32_t from = 0u;
    for (uint32_t i = 0u; i < FPVOS_SEEK_HAVE; i++) {
        sum += s->p[i];
        if (i >= FPVOS_SEEK_BURST) sum -= s->p[i - FPVOS_SEEK_BURST];
        if (i + 1u >= FPVOS_SEEK_BURST && sum > most) most = sum, from = i + 1u - FPVOS_SEEK_BURST;
    }
    if (from == 0u || from == FPVOS_SEEK_HAVE - FPVOS_SEEK_BURST) return 0; /* it goes on where nothing is known */
    uint64_t quiet = 0u;
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < 16u; i++) { /* the pauses next to it: a burst before or after is 71 pieces away */
        if (from >= 2u + i) quiet += s->p[from - 2u - i], n++;
        if (from + FPVOS_SEEK_BURST + 1u + i < FPVOS_SEEK_HAVE) quiet += s->p[from + FPVOS_SEEK_BURST + 1u + i], n++;
    }
    if (n < 8u || most * n * 4u < quiet * (FPVOS_SEEK_BURST * 5u)) return 0; /* 1 dB louder at least */

    /* Where its symbols begin, and the carrier: the block within it that says so most clearly */
    const int32_t begin = (int32_t)(from * FPVOS_SEEK_PIECE) + FPVOS_SEEK_LEAD, end = begin + FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL;
    uint32_t top = FPVOS_SEEK_BLOCKS;
    for (uint32_t b = 0u; b < FPVOS_SEEK_BLOCKS; b++) {
        const int32_t a = (int32_t)b * FPVOS_BINS_BLOCK - FPVOS_BINS_HIST;
        if (a < begin - FPVOS_BINS_SYMBOL || a + 11 * FPVOS_BINS_SYMBOL > end + 2 * FPVOS_BINS_SYMBOL) continue;
        if (s->s[b].best < s->s[b].all / 64u) continue; /* 8 times the mean */
        if (top == FPVOS_SEEK_BLOCKS || (uint64_t)s->s[b].best * s->s[top].all > (uint64_t)s->s[top].best * s->s[b].all) top = b;
    }
    if (top == FPVOS_SEEK_BLOCKS) return 0;
    int32_t at = (int32_t)top * FPVOS_BINS_BLOCK - FPVOS_BINS_HIST + s->s[top].at; /* the beginning of some symbol */
    while (at > begin + FPVOS_BINS_SYMBOL / 2) at -= FPVOS_BINS_SYMBOL;
    while (at < begin - FPVOS_BINS_SYMBOL / 2) at += FPVOS_BINS_SYMBOL;
    s->at_seq = seq - (FPVOS_SEEK_BLOCKS - 1u);
    s->at = (at + FPVOS_BINS_SYMBOL - FPVOS_BINS_WINDOW - 16) * FPVOS_BINS_ONE; /* the window: behind the prefix, but for 16 */
    /* The resampler has left a turn of -3 / 35 a sample, 512 of them here */
    const uint32_t phase = (uint32_t)fpvos_angle(s->s[top].re, s->s[top].im) + 3804113891u;
    s->step = (int32_t)phase >> 9;
    s->tried = 0u;
    return 1;
}

#endif /* FPVOS_SEARCH_H */
