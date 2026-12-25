/*
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fpvos_again.h"

#define PERIOD 5634

/* The air unit as recorded: bursts of two numbers. A reply that does not come has it send again the second half of the burst before the
 * one it belongs to, and that one's first half. Burst b's half h is damaged if hurt[b] has bit h; returns the packets that never came right. */
static int link_run(const uint8_t *hurt, int bursts, int *spoilt) {
    fpvos_again a;
    memset(&a, 0, sizeof a);
    int next = 0, before[2] = { -1, -1 }, now[2], n = 0, has[512] = { 0 }, again = 0;
    for (int b = 0; b < bursts; b++) {
        if (again) now[0] = before[0], now[1] = before[1];
        else now[0] = next, now[1] = next + 1, next += 2;
        static int last_second;
        if (b == 0) last_second = -1;
        const uint32_t at = (uint32_t)b * PERIOD;
        if (hurt[b] & 1u) fpvos_again_bad(&a, 0u, at, at + PERIOD); else if (now[0] >= 0) has[now[0]] = 1;
        again = 0;
        for (int us = 1500; us < 3600; us += 50) /* the second half is done after that */
            for (uint32_t i = 0u; i < 2u; i++) again |= fpvos_again_due(&a, i, (int32_t)((uint32_t)b * PERIOD + (uint32_t)us - a.at[i]), us >= 2800);
        if (hurt[b] & 2u) fpvos_again_bad(&a, 1u, at, at + PERIOD); else if (now[1] >= 0) has[now[1]] = 1;
        if (!hurt[b]) fpvos_again_good(&a);
        before[0] = last_second, before[1] = now[0];
        last_second = now[1];
    }
    for (int i = 0; i < next - 8; i++) n += !has[i];
    *spoilt = (int)a.times;
    return n;
}

int main(void) {
    fpvos_again a;
    memset(&a, 0, sizeof a);
    assert(!fpvos_again_due(&a, 0u, 3000, 1u));
    /* a first half: the reply to its own burst, once it is on its way */
    fpvos_again_bad(&a, 0u, 77u, 99u);
    assert(a.at[0] == 77u && !fpvos_again_due(&a, 0u, 500, 1u) && !fpvos_again_due(&a, 0u, 2700, 0u));
    assert(fpvos_again_due(&a, 0u, 2800, 1u) && !fpvos_again_due(&a, 0u, 2810, 1u) && a.times == 1u);
    /* too late */
    fpvos_again_bad(&a, 0u, 78u, 99u);
    assert(!fpvos_again_due(&a, 0u, FPVOS_AGAIN_TO + 1, 1u) && !a.bad[0] && a.times == 1u);
    /* a second half: the reply to the next burst, which has not begun yet */
    fpvos_again_bad(&a, 1u, 78u, 99u);
    assert(a.at[1] == 99u && !fpvos_again_due(&a, 1u, -2000, 1u) && a.bad[1]);
    /* that one's first half is damaged too: one reply for both */
    fpvos_again_bad(&a, 0u, 99u, 120u);
    assert(fpvos_again_due(&a, 0u, 3000, 1u) && !a.bad[1] && a.times == 2u);
    /* not for ever */
    fpvos_again_none(&a);
    for (uint32_t n = 0u; n < 12u; n++) {
        fpvos_again_bad(&a, 0u, n, n + 1u);
        assert(fpvos_again_due(&a, 0u, 3000, 1u) == (n < FPVOS_AGAIN_MOST));
    }
    fpvos_again_good(&a);
    fpvos_again_bad(&a, 0u, 0u, 1u);
    assert(fpvos_again_due(&a, 0u, FPVOS_AGAIN_FROM, 1u));

    /* with that air unit: a first half, a second half, a whole burst: all come right in the end */
    for (unsigned what = 1u; what <= 3u; what++) {
        uint8_t hurt[40] = { 0 };
        int spoilt;
        hurt[10] = (uint8_t)what;
        assert(link_run(hurt, 40, &spoilt) == 0 && spoilt == (what == 3u ? 2 : 1));
        hurt[20] = 2u; hurt[21] = 1u; /* side by side: one reply is enough */
        assert(link_run(hurt, 40, &spoilt) == 0);
    }
    /* one half in ten, whichever */
    unsigned r = 1u;
    uint8_t hurt[200];
    int spoilt, lost = 0, all = 0;
    for (int run = 0; run < 50; run++) {
        for (int i = 0; i < 200; i++) {
            hurt[i] = 0u;
            for (unsigned h = 1u; h <= 2u; h++) { r = r * 1103515245u + 12345u; if ((r >> 16) % 10u == 0u) hurt[i] |= (uint8_t)h, all++; }
        }
        lost += link_run(hurt, 200, &spoilt);
    }
    printf("fpvos_again: of %d damaged half bursts %d did not come right\n", all, lost);
    assert(lost * 10 < all);
    puts("fpvos_again: ok");
    return 0;
}
