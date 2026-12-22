/*
 * fpvos_rate_test.c — the rate requests against a stand-in air unit that follows them, some of them late or never.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>

#include "fpvos_rate.h"

static struct {
    uint64_t now, n[FPVOS_RATES], bad[FPVOS_RATES], when;
    int      rate, wanted, limit; /* above `limit` a third of the blocks fails */
    int      deaf, silent, moves;
    unsigned acc;
} A;

static void begin(fpvos_rate *r, const char *arg, int rate, int limit) {
    memset(&A, 0, sizeof A);
    A.now = 1000000u;
    A.rate = A.wanted = rate;
    A.limit = limit;
    assert(fpvos_rate_parse(r, arg) == 0);
}

static void run(fpvos_rate *r, double seconds, int linked) {
    for (int k = 0; k < (int)(seconds * 20.0); k++) {
        A.now += 50000u;
        if (A.when && A.now >= A.when) { A.moves += A.rate != A.wanted; A.rate = A.wanted; A.when = 0u; }
        for (int i = 0; i < 15 && !A.silent; i++) {
            A.n[k_fpvos_rate[A.rate].stat]++;
            if (A.rate > A.limit && ++A.acc % 3u == 0u) A.bad[k_fpvos_rate[A.rate].stat]++;
        }
        const int ask = fpvos_rate_step(r, A.now, A.n, A.bad, linked);
        assert(ask <= r->max);
        if (ask >= 0 && !A.deaf) { A.wanted = ask; A.when = A.now + 100000u; }
    }
}

int main(void) {
    fpvos_rate r;
    /* options */
    static const char *const wrong[] = { "", "1", "2", "7", "-2", "3x", "auto:", "auto:4", "auto3", "x" };
    for (unsigned i = 0; i < sizeof wrong / sizeof wrong[0]; i++) assert(fpvos_rate_parse(&r, wrong[i]) == -1 && !r.on);
    assert(fpvos_rate_parse(&r, "-1") == 0 && r.max == 0 && !r.automatic);
    assert(fpvos_rate_parse(&r, "auto") == 0 && r.max == 4 && r.automatic);
    assert(fpvos_rate_parse(&r, "auto:3") == 0 && r.max == 2 && r.automatic);

    /* the recording's requests: all left out of the loop, in the handshake only those above the maximum */
    for (int hs = 0; hs < 2; hs++)
        for (uint32_t i = 0; i < FPVOS_RATE_JOIN_COUNT; i++) {
            const uint32_t p = fpvos_rate_reply(&r, i, hs);
            assert(p < FPVOS_RATE_JOIN_COUNT);
            int asks = -1, was = -1;
            for (int k = 0; k < FPVOS_RATES; k++) {
                if (p - k_fpvos_rate[k].reply < 3u) asks = k;
                if (i - k_fpvos_rate[k].reply < 3u) was = k;
            }
            assert(asks <= (hs ? r.max : -1));
            if (was < 0 || (hs && was <= r.max)) assert(p == i);
        }
    memset(&r, 0, sizeof r); /* without the option nothing changes */
    for (uint32_t i = 0; i < FPVOS_RATE_JOIN_COUNT; i++) assert(fpvos_rate_reply(&r, i, 0) == i);
    assert(fpvos_rate_step(&r, 1u, A.n, A.bad, 1) == -1);

    /* fixed, from either side; nothing is asked during the handshake or once it is right */
    for (int from = 0; from < FPVOS_RATES; from += 4) {
        begin(&r, "3", from, 4);
        run(&r, 1, 0);
        assert(r.requests == 0u && A.rate == from);
        run(&r, 1, 1);
        assert(A.rate == 2 && A.moves == 1 && r.requests == 1u);
        run(&r, 10, 1);
        assert(r.requests == 1u);
        A.rate = A.wanted = 0; /* the air unit starts over */
        run(&r, 1, 1);
        assert(A.rate == 2);
    }
    /* fixed and bad: it stays all the same, and keeps asking an air unit that does not answer */
    begin(&r, "6", 4, 1);
    run(&r, 10, 1);
    assert(A.rate == 4 && r.requests == 0u);
    begin(&r, "0", 4, 4);
    A.deaf = 1;
    run(&r, 10, 1);
    assert(r.requests >= 38u && r.requests <= 41u);

    /* automatic, good signal: up to the maximum, and then quiet */
    begin(&r, "auto", 0, 4);
    run(&r, 12, 1);
    assert(A.rate == 4 && A.moves == 4);
    run(&r, 60, 1);
    assert(A.moves == 4);
    begin(&r, "auto:3", 4, 4); /* above it at the start */
    run(&r, 1, 1);
    assert(A.rate == 2);
    run(&r, 30, 1);
    assert(A.rate == 2 && A.moves == 1);

    /* the signal gets worse: down within half a second a step. The next rate is tried again, but ever more rarely */
    begin(&r, "auto", 4, 4);
    run(&r, 5, 1);
    A.limit = 1;
    run(&r, 1.5, 1);
    assert(A.rate == 1);
    A.moves = 0;
    run(&r, 300, 1);
    assert(A.moves >= 4 && A.moves <= 16);
    A.limit = 4; /* and better again */
    run(&r, 100, 1);
    assert(A.rate == 4);

    /* a rate the air unit does not give: back to what it sends, no endless requests */
    begin(&r, "auto", 2, 4);
    A.deaf = 1;
    run(&r, 60, 1);
    assert(r.requests <= 8u * 6u);

    /* nothing decoded: down to the lowest */
    begin(&r, "auto", 4, 4);
    run(&r, 1, 1);
    A.silent = 1;
    run(&r, 2, 1);
    assert(r.target == 0 && A.wanted == 0);

    assert(fpvos_rate_quality(0, 0) == 0 && fpvos_rate_quality(300, 0) == 100 && fpvos_rate_quality(100, 1) == 80);
    assert(fpvos_rate_quality(100, 5) == 55 && fpvos_rate_quality(100, 100) == 1);
    for (int b = 1; b <= 300; b++) assert(fpvos_rate_quality(300, (uint64_t)b) <= fpvos_rate_quality(300, (uint64_t)b - 1u));
    printf("fpvos_rate_test: ok\n");
    return 0;
}
