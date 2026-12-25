/*
 * fpvos_again.h — a burst that could not be read: have the air unit send it again.
 *
 * Its radio sends a block again until a reply comes that it can read. The replies go out by the clock, and are ordered up to 2 ms ahead,
 * before the burst is over. So the one that belongs to such a burst is spoilt while it is on the air, just before its header.
 * What came right and comes again is thrown away by its number (fpvos_rx.c).
 *
 * Pure logic with no I/O, shared with the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AGAIN_H
#define FPVOS_AGAIN_H

#include <stdint.h>

/* us after the burst's begin. The reply is on the air from 3,285 on, its header from 3,560; by 2,600 the L1C has taken it */
#define FPVOS_AGAIN_FROM    2600
#define FPVOS_AGAIN_TO      3500
#define FPVOS_AGAIN_MOST    8u      /* in a row, 45 ms: without any reply the air unit gives the link up after 1 s */

typedef struct {
    uint32_t bad, at;               /* the burst at `at` could not be read, and its reply is still to be spoilt */
    uint32_t row, times;            /* so many in a row; ever */
} fpvos_again;

static inline void fpvos_again_bad(fpvos_again *a, uint32_t at) {
    a->bad = 1u;
    a->at = at;
}
static inline void fpvos_again_good(fpvos_again *a) { a->row = 0u; }

/* `us` since that burst began. 1: spoil the reply now, if one is on its way */
static inline int fpvos_again_due(fpvos_again *a, int32_t us, uint32_t playing) {
    if (!a->bad || us < FPVOS_AGAIN_FROM) return 0;
    if (us <= FPVOS_AGAIN_TO && !playing) return 0;
    a->bad = 0u;
    if (us > FPVOS_AGAIN_TO || a->row >= FPVOS_AGAIN_MOST) return 0;
    a->row++;
    a->times++;
    return 1;
}

#endif /* FPVOS_AGAIN_H */
