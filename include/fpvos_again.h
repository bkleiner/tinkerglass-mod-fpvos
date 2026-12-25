/*
 * fpvos_again.h — a burst that could not be read: have the air unit send it again.
 *
 * Its radio sends a block again until a reply comes that it can read. The replies go out by the clock, and are ordered up to 2 ms ahead,
 * before the burst is over. So the one that belongs to such a burst is spoilt while it is on the air, just before its header.
 * What the air unit then sends is not that burst again, but the second half of the one before it and its first half (measured in flight
 * 2026-12-25: of 40 bursts that were copies only, all 40). So a second half comes again if the reply to the burst after it is spoilt, and
 * there is time to know of it. Before that was known, 6 of 7 single first halves came back and 2 of 8 second ones.
 * What came right and comes again is thrown away by its number (fpvos_rx.c).
 *
 * Pure logic with no I/O, shared with the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AGAIN_H
#define FPVOS_AGAIN_H

#include <stdint.h>

/* us after the burst's begin, at 5 to 20 MHz; at 40 the reply and with it all of this is 1,311 us sooner (fpvos_width_shift), which the
 * caller adds. The reply is on the air from 3,285 on, its header from 3,560; by 2,600 the L1C has taken it */
#define FPVOS_AGAIN_FROM    2600
#define FPVOS_AGAIN_TO      3500
#define FPVOS_AGAIN_MOST    8u      /* in a row, 45 ms: without any reply the air unit gives the link up after 1 s */

typedef struct {
    uint32_t bad[2], at[2];         /* the reply to the burst at `at` is still to be spoilt: for its own first half; for the second half of the one before */
    uint32_t row, times;            /* so many in a row; ever */
} fpvos_again;

/* `half` of the burst at `at` could not be read; the next burst is at `next` */
static inline void fpvos_again_bad(fpvos_again *a, uint32_t half, uint32_t at, uint32_t next) {
    a->bad[half & 1u] = 1u;
    a->at[half & 1u] = half & 1u ? next : at;
}
static inline void fpvos_again_good(fpvos_again *a) { a->row = 0u; }
static inline void fpvos_again_none(fpvos_again *a) { a->bad[0] = a->bad[1] = a->row = 0u; }

/* `us` since the burst at at[i] began. 1: spoil the reply now, if one is on its way */
static inline int fpvos_again_due(fpvos_again *a, uint32_t i, int32_t us, uint32_t playing) {
    if (!a->bad[i] || us < FPVOS_AGAIN_FROM) return 0;
    if (us <= FPVOS_AGAIN_TO && !playing) return 0;
    a->bad[i] = 0u;
    if (us > FPVOS_AGAIN_TO) return 0;
    if (a->bad[i ^ 1u] && a->at[i ^ 1u] == a->at[i]) a->bad[i ^ 1u] = 0u; /* it is for both */
    if (a->row >= FPVOS_AGAIN_MOST) return 0;
    a->row++;
    a->times++;
    return 1;
}

#endif /* FPVOS_AGAIN_H */
