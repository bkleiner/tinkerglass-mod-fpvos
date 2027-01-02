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
    uint64_t now, n[FPVOS_RATE_STATS], bad[FPVOS_RATE_STATS], when;
    int      rate, wanted, limit; /* above `limit` a third of the blocks fails */
    int      deaf, silent, moves, held;
    int      honest;  /* the passes at `limit` show that it is the limit; else 3/4 of what the next rate may have */
    int      plenty;  /* the passes at `limit` show plenty in reserve though the next rate does not hold */
    uint64_t passes;
    unsigned acc;
    int      wide;    /* in 5 MHz, 0: 1 */
    int      spots;   /* above `limit` only one block in so many looks (50 ms each) fails, not a third */
    int      burst;   /* then two at once: both halves of a burst */
    unsigned looks, seen_at; /* bit i: rate i was on the air */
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
            if (A.rate > A.limit && !A.spots && ++A.acc % 3u == 0u) A.bad[k_fpvos_rate[A.rate].stat]++;
        }
        A.seen_at |= 1u << A.rate;
        if (A.spots && A.rate > A.limit && ++A.looks % (unsigned)A.spots == 0u) A.bad[k_fpvos_rate[A.rate].stat] += A.burst ? 2u : 1u;
        if (A.held) { fpvos_rate_hold(r, A.now, A.n, A.bad); continue; }
        if (A.rate >= A.limit && !A.silent) A.passes += (A.honest ? 200u : k_fpvos_reserve[A.rate].up * (A.plenty ? 1u : 3u) / 4u) * k_fpvos_reserve[A.rate].pairs2 * 15u / 200u * (A.wide ? (unsigned)A.wide : 1u);
        fpvos_rate_width(r, A.now, A.wide ? (uint32_t)A.wide : r->wide, A.passes);
        const int ask = fpvos_rate_step(r, A.now, A.n, A.bad, linked);
        assert(ask <= r->max);
        if (ask >= 0 && !A.deaf) { A.wanted = ask; A.when = A.now + 100000u; }
    }
}

int main(void) {
    fpvos_rate r;
    /* options */
    static const char *const wrong[] = { "", "1", "2", "7", "-2", "3x", "auto:", "auto:4", "auto3", "x", "9", "11" };
    for (unsigned i = 0; i < sizeof wrong / sizeof wrong[0]; i++) assert(fpvos_rate_parse(&r, wrong[i]) == -1 && !r.on);
    assert(fpvos_rate_parse(&r, "-1") == 0 && r.max == 0 && !r.automatic);
    assert(fpvos_rate_parse(&r, "auto") == 0 && r.max == 6 && r.automatic);
    assert(fpvos_rate_parse(&r, "8") == 0 && r.max == 5 && !r.automatic);
    assert(fpvos_rate_parse(&r, "auto:8") == 0 && r.max == 5 && r.automatic);
    assert(fpvos_rate_parse(&r, "10") == 0 && r.max == 6 && !r.automatic);
    assert(fpvos_rate_parse(&r, "auto:10") == 0 && r.max == 6 && r.automatic);
    assert(fpvos_rate_parse(&r, "auto:3") == 0 && r.max == 2 && r.automatic);

    memset(&r, 0, sizeof r); /* without the option nothing is asked */
    assert(fpvos_rate_step(&r, 1u, A.n, A.bad, 1) == -1);

    /* fixed, from either side; nothing is asked during the handshake or once it is right */
    for (int from = 0; from < FPVOS_RATES; from += from ? 1 : 4) {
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
    begin(&r, "auto", 0, 6);
    run(&r, 18, 1);
    assert(A.rate == 6 && A.moves == 6);
    run(&r, 60, 1);
    assert(A.moves == 6);
    begin(&r, "auto", 0, 5); /* MCS 10 is too much though the passes hardly show it: tried again ever more rarely */
    run(&r, 300, 1);
    assert(A.rate == 5 && A.moves >= 7 && A.moves <= 5 + 2 * 14);
    begin(&r, "auto", 0, 3); /* short disturbances: they say plenty. Once more after 1 s, then 2, 4 and 8, not at once each time */
    A.plenty = 1;
    run(&r, 100, 1);
    assert(A.rate == 3 && A.moves >= 3 + 2 * 8 && A.moves <= 3 + 2 * 16);
    A.limit = 6; /* over: back within the 8 s, and that is forgotten */
    run(&r, 14, 1);
    assert(A.rate == 6 && !r.soon[4]);
    begin(&r, "auto", 0, 5); /* they do: never tried */
    A.honest = 1;
    run(&r, 300, 1);
    assert(A.rate == 5 && A.moves == 5);
    begin(&r, "auto:6", 0, 5);
    run(&r, 60, 1);
    assert(A.rate == 4 && A.moves == 4);
    begin(&r, "auto:3", 4, 4); /* above it at the start */
    run(&r, 1, 1);
    assert(A.rate == 2);
    run(&r, 30, 1);
    assert(A.rate == 2 && A.moves == 1);

    /* a wide link: past MCS 5 both ways */
    begin(&r, "auto", 2, 5);
    A.wide = 4;
    A.honest = 1;
    run(&r, 10, 1);
    assert(A.rate == 5 && !(A.seen_at & 1u << 3) && A.moves == 2);
    assert(fpvos_rate_watch(&r, 1) == 5 && fpvos_rate_lower(&r, 4) == 2);
    A.limit = 2;
    run(&r, 2, 1);
    assert(A.rate == 2 && !(A.seen_at & 1u << 3));
    r.target = 4;
    assert(fpvos_rate_fell(&r, 4, A.now) == 1 && r.target == 2); /* the modem, too */
    /* MCS 8 loses a single block each 0.6 s, too few for a window: down after three, and it is not tried again and again */
    begin(&r, "auto", 4, 4);
    A.wide = 4;
    A.spots = 12;
    run(&r, 100, 1);
    assert(A.moves >= 2 && A.moves <= 12);
    A.limit = 5; /* it holds again: found within its longest wait */
    run(&r, 34, 1);
    assert(A.rate == 5);

    /* single bursts lost whole, one every 2.5 s, are no reason on a wide link; at MCS 10 and at 5 MHz they are, and there three in a row at once */
    for (int k = 0; k < 4; k++) {
        const int rate = k == 1 ? 6 : 5;
        begin(&r, "auto", rate, rate - 1);
        A.wide = k == 2 ? 1 : 4;
        A.spots = k == 3 ? 24 : 50;
        A.burst = 1;
        run(&r, 20, 1);
        assert(k ? A.moves > 0 : A.moves == 0 && A.rate == 5);
    }

    /* the modem has gone down by itself: we follow, ask no more for the higher rate at once, and try it again later */
    begin(&r, "auto", 6, 6);
    assert(fpvos_rate_watch(&r, 1) == -1); /* not known yet what comes */
    run(&r, 5, 1);
    assert(fpvos_rate_watch(&r, 1) == 6 && fpvos_rate_watch(&r, 0) == -1);
    assert(fpvos_rate_fell(&r, 5, A.now) == 0 && fpvos_rate_fell(&r, -1, A.now) == 0 && r.target == 6); /* that was before */
    A.wanted = 5;
    A.when = A.now + 60000u;
    assert(fpvos_rate_fell(&r, 6, A.now) == 1 && fpvos_rate_fell(&r, 6, A.now) == 0 && r.target == 5);
    A.limit = 5;
    run(&r, 0.8, 1);
    assert(A.rate == 5 && A.moves == 1 && fpvos_rate_watch(&r, 1) == 5);
    A.limit = 6;
    run(&r, 1, 1);
    assert(A.rate == 6);
    begin(&r, "8", 5, 5);
    run(&r, 1, 1);
    assert(fpvos_rate_watch(&r, 1) == -1 && fpvos_rate_fell(&r, 5, A.now) == 0); /* fixed is fixed */
    begin(&r, "auto", 1, 1);
    run(&r, 1, 1);
    assert(fpvos_rate_watch(&r, 1) == -1); /* the base rates are left to the policy here */

    /* the signal gets worse: down within half a second a step. The next rate is tried again, but ever more rarely */
    begin(&r, "auto:6", 4, 4);
    run(&r, 5, 1);
    A.limit = 1;
    run(&r, 1.5, 1);
    assert(A.rate == 1);
    A.moves = 0;
    run(&r, 300, 1);
    assert(A.moves >= 4 && A.moves <= 2 * 14);
    A.limit = 4; /* and better again */
    run(&r, 100, 1);
    assert(A.rate == 4);

    /* a rate the air unit does not give: back to what it sends, no endless requests */
    begin(&r, "auto", 2, 4);
    A.deaf = 1;
    run(&r, 60, 1);
    assert(r.requests <= 8u * 7u);

    /* nothing decoded: down to the lowest */
    begin(&r, "auto", 4, 4);
    run(&r, 1, 1);
    A.silent = 1;
    run(&r, 2, 1);
    assert(r.target == 0 && A.wanted == 0);

    /* silence while the width changes is no mark against the rate: after the new login it is back as quickly as at first */
    begin(&r, "auto", 1, 4);
    run(&r, 12, 1);
    assert(A.rate == 4 && r.received == 4);
    A.silent = A.held = 1;
    run(&r, 1.2, 1);
    assert(r.target == 4 && !r.block_us[4] && !r.blocked_until[4]);
    A.held = 0;
    run(&r, 0.3, 0);
    A.silent = 0;
    A.rate = A.wanted = 1;
    run(&r, 12, 1);
    assert(A.rate == 4);

    /* a wide link (test/fpvos_width_test.c has the rest): what failed at another width does not count there */
    begin(&r, "auto", 6, 6);
    run(&r, 3, 1);
    fpvos_rate_go(&r, 6, A.now);
    fpvos_rate_block(&r, 5, A.now);
    fpvos_rate_width(&r, A.now, 2u, 0u);
    assert(!r.blocked_until[5] && !r.block_us[5]);
    run(&r, 1, 1);
    assert(r.target == 6 && A.rate == 6);
    fpvos_rate_width(&r, A.now, 1u, 0u);
    run(&r, 12, 1);
    assert(A.rate == 6);

    /* the profiles: how high automatic goes, and how soon it steps down */
    begin(&r, "auto", 6, 6);
    assert(r.profile == FPVOS_PROFILE_BALANCED);
    for (int profile = FPVOS_PROFILE_BALANCED; profile <= FPVOS_PROFILE_QUALITY; profile++) {
        r.profile = profile;                        /* automatic 40 MHz MCS 10 is reserved for Quality */
        r.at40 = 0;
        assert(fpvos_rate_top(&r) == 6);
        r.at40 = 1;
        assert(fpvos_rate_top(&r) == (profile == FPVOS_PROFILE_QUALITY ? 6 : 5));
    }
    r.profile = FPVOS_PROFILE_LOW;
    run(&r, 3, 1);
    assert(r.target == 5 && A.rate == 5);
    r.max = 3;                                      /* a lower "Max MCS" counts there as well */
    assert(fpvos_rate_top(&r) == 3);
    r.max = 6;
    r.at40 = 0;
    for (uint32_t us = FPVOS_RATE_LOW_FIRST, i = 0; i < 6u; i++, us = us < FPVOS_RATE_LOW_MAX ? 2u * us : us) {
        fpvos_rate_block(&r, 5, A.now);
        assert(r.block_us[5] == us && us <= FPVOS_RATE_LOW_MAX);
    }
    r.profile = FPVOS_PROFILE_BALANCED;
    r.max = 3;                                      /* "Max MCS" lowered as the link runs */
    run(&r, 3, 1);
    assert(r.target == 3 && A.rate == 3);
    begin(&r, "10", 6, 6);                          /* a fixed rate is not the profile's matter */
    r.profile = FPVOS_PROFILE_LOW;
    r.at40 = 1;
    assert(fpvos_rate_top(&r) == 6);
    for (int profile = FPVOS_PROFILE_BALANCED; profile <= FPVOS_PROFILE_QUALITY; profile++)
        for (uint32_t lost = 1u; lost <= 3u; lost++) { /* so many half bursts of a window */
            uint64_t n[FPVOS_RATE_STATS] = { 0 }, bad[FPVOS_RATE_STATS] = { 0 };
            fpvos_rate_parse(&r, "auto");
            r.profile = profile;
            const int stat = k_fpvos_rate[4].stat;
            r.received = 4;
            fpvos_rate_go(&r, 4, 1000000u);
            r.last_block = r.fine = 1000000u;
            uint64_t now = 1000000u;
            for (uint32_t i = 0; i < 6u && r.target == 4; i++) {
                now += 50000u;
                n[stat] += 12u;
                if (i < lost) bad[stat] += 1u;
                (void)fpvos_rate_step(&r, now, n, bad, 1);
            }
            assert((r.target < 4) == (lost > (profile == FPVOS_PROFILE_LOW ? 0u : profile == FPVOS_PROFILE_BALANCED ? 1u : 2u)));
        }

    /* a keyframe once a gap is over, not for a few lost ones and not while more get lost */
    fpvos_gap g = { 0 };
    assert(!fpvos_gap_over(&g, 18u, 0u) && !fpvos_gap_over(&g, 36u, 7u) && !fpvos_gap_over(&g, 54u, 7u));
    assert(!fpvos_gap_over(&g, 72u, 12u) && !fpvos_gap_over(&g, 90u, 16u) && !fpvos_gap_over(&g, 90u, 16u) && !fpvos_gap_over(&g, 108u, 17u));
    assert(fpvos_gap_over(&g, 126u, 17u) && !fpvos_gap_over(&g, 144u, 17u));

    /* a damaged picture: a keyframe is asked for at once, again until one has come, and not for each picture lost */
    fpvos_key k = { 0 };
    assert(!fpvos_key_due(&k, 1000000u) && fpvos_key_whole(&k, 1000000u) == 0u);
    fpvos_key_broken(&k, 1000000u);
    assert(fpvos_key_due(&k, 1000000u) && !fpvos_key_due(&k, 1000001u));
    fpvos_key_broken(&k, 1020000u);
    assert(!fpvos_key_due(&k, 1149999u) && fpvos_key_due(&k, 1150000u) && fpvos_key_due(&k, 1300000u));
    assert(!fpvos_key_due(&k, 1450000u) && fpvos_key_due(&k, 1800000u)); /* three in vain: less often */
    assert(fpvos_key_whole(&k, 1880000u) == 880000u && !fpvos_key_due(&k, 9000000u));
    fpvos_key_broken(&k, 1890000u); /* it was damaged itself, or the next one is */
    assert(!fpvos_key_due(&k, 1890000u) && fpvos_key_due(&k, 1950000u));

    assert(fpvos_rate_quality(0, 0) == 0 && fpvos_rate_quality(300, 0) == 100 && fpvos_rate_quality(100, 1) == 80);
    assert(fpvos_rate_quality(100, 5) == 55 && fpvos_rate_quality(100, 100) == 1);
    for (int b = 1; b <= 300; b++) assert(fpvos_rate_quality(300, (uint64_t)b) <= fpvos_rate_quality(300, (uint64_t)b - 1u));

    /* Low latency on a clean 20 MHz link: an escalated 80 s backoff on MCS 0 must not hold MCS -1 for 80 s */
    begin(&r, "auto:8", 0, 5);
    A.wide = 4;
    A.plenty = 1;
    r.profile = FPVOS_PROFILE_LOW;
    fpvos_rate_width(&r, A.now, 4u, 0u);
    for (int i = 0; i < 4; i++) fpvos_rate_block(&r, 1, A.now);
    assert(r.block_us[1] == FPVOS_RATE_LOW_MAX);
    run(&r, 4.0, 1); /* clean streak < 5 s: still held at MCS -1, telemetry shows active backoff + clean streak */
    assert(A.rate == 0 && r.target == 0 && r.clean_since != 0u);
    {
        const uint32_t rep = fpvos_rate_block_report(&r, A.now);
        assert((rep & 0xfu) == 2u); /* up = idx 1 (MCS 0) => up + 1 = 2 */
        assert(((rep >> 4) & 0xfffu) > 700u && ((rep >> 4) & 0xfffu) <= 800u);
        assert(((rep >> 16) & 0xffu) == 80u);
        assert(((rep >> 24) & 0xfu) == 0u);
        assert(((rep >> 28) & 1u) == 0u);
        assert(((rep >> 29) & 1u) == 1u); /* clean streak active */
        assert(((rep >> 30) & 3u) == (uint32_t)FPVOS_PROFILE_LOW);
    }
    run(&r, 3.0, 1); /* after >5 s clean plenty streak, leaves MCS -1 and climbs */
    assert(A.rate >= 4);
    run(&r, 14.0, 1); /* holding a higher rate clears stale backoff on lower rates climbed past */
    assert(A.rate == 5 && r.block_us[1] == 0u && r.blocked_until[1] == 0u && r.soon[1] == 0u);
    assert(fpvos_rate_block_report(&r, A.now) == 0u);

    /* Low latency at t > 0 (MCS 6 -> MCS 8) still respects the 10 s minimum wait, but caps 80 s to 10 s on a clean link */
    begin(&r, "auto:8", 4, 5);
    A.wide = 4;
    A.plenty = 1;
    r.profile = FPVOS_PROFILE_LOW;
    fpvos_rate_width(&r, A.now, 4u, 0u);
    for (int i = 0; i < 4; i++) fpvos_rate_block(&r, 5, A.now);
    assert(r.block_us[5] == FPVOS_RATE_LOW_MAX);
    run(&r, 7.0, 1);
    assert(A.rate == 4 && r.target == 4);
    run(&r, 4.0, 1);
    assert(A.rate == 5);

    /* Low latency on a marginal link (good, 0 bad, but passes not plenty): keeps full 80 s backoff */
    begin(&r, "auto:8", 0, 0);
    A.wide = 4;
    A.plenty = 0; /* 3/4 of threshold at A.rate == A.limit => good, not plenty */
    r.profile = FPVOS_PROFILE_LOW;
    fpvos_rate_width(&r, A.now, 4u, 0u);
    for (int i = 0; i < 4; i++) fpvos_rate_block(&r, 1, A.now);
    run(&r, 78.0, 1);
    assert(A.rate == 0 && r.clean_since == 0u);
    A.limit = 1;
    run(&r, 4.0, 1);
    assert(A.rate >= 1);

    /* Low latency with repeated immediate step-up failures on a clean link: caps at 20 s without spamming */
    begin(&r, "auto", 0, 0);
    A.wide = 4;
    A.plenty = 1;
    r.profile = FPVOS_PROFILE_LOW;
    fpvos_rate_width(&r, A.now, 4u, 0u);
    run(&r, 120.0, 1);
    assert(A.rate == 0 && r.soon[1] >= 2u && A.moves >= 2 * 4 && A.moves <= 2 * 10);
    A.limit = 5;
    run(&r, 23.0, 1); /* recovers within 20 s cap, not 80 s */
    assert(A.rate >= 4);

    /* Refused rate is never early-probed even with plenty reserve, and telemetry sets the refused bit */
    begin(&r, "auto", 0, 5);
    A.wide = 4;
    A.plenty = 1;
    r.profile = FPVOS_PROFILE_LOW;
    fpvos_rate_width(&r, A.now, 4u, 0u);
    for (int i = 0; i < 4; i++) fpvos_rate_block(&r, 1, A.now);
    r.refused |= 1u << 1;
    run(&r, 20.0, 1);
    assert(A.rate == 0 && ((fpvos_rate_block_report(&r, A.now) >> 28) & 1u) == 1u);

    /* Telemetry returns 0 when off, fixed, or already at top */
    begin(&r, "6", 4, 4);
    assert(fpvos_rate_block_report(&r, A.now) == 0u);
    begin(&r, "auto:6", 4, 4);
    r.target = 4;
    assert(fpvos_rate_block_report(&r, A.now) == 0u);

    /* Wide-link MCS 6 -> 8 hysteresis: 1.50 passes/pair (24/half) does not promote (needs <= 1.35),
     * and a single 200 ms plenty window does not cancel a 4 s backoff (needs 2 consecutive clean windows, >= 130 ms after first). */
    {
        uint64_t n[FPVOS_RATE_STATS] = { 0 }, bad[FPVOS_RATE_STATS] = { 0 };
        fpvos_rate_parse(&r, "auto:8");
        r.received = 4;
        fpvos_rate_go(&r, 4, 1000000u);
        r.last_block = r.fine = 1000000u;
        fpvos_rate_width(&r, 1000000u, 4u, 0u);
        const int stat = k_fpvos_rate[4].stat;
        uint64_t now = 1000000u;
        for (int i = 0; i < 12; i++) {
            now += 50000u;
            n[stat] += 18u;
            r.passes += 18u * 24u; /* 1.50 passes/pair at 20 MHz MCS 6 */
            (void)fpvos_rate_step(&r, now, n, bad, 1);
        }
        assert(r.target == 4);
        fpvos_rate_block(&r, 5, now); /* 4 s backoff on MCS 8 */
        assert(r.block_us[5] == FPVOS_RATE_WIDE_FIRST);
        for (int i = 0; i < 4; i++) { /* 1st full 72-block plenty window (200 ms): arms clean_since, holds MCS 6 */
            now += 50000u;
            n[stat] += 18u;
            r.passes += 18u * 2u;
            (void)fpvos_rate_step(&r, now, n, bad, 1);
        }
        assert(r.target == 4 && r.clean_since != 0u);
        for (int i = 0; i < 4; i++) { /* 2nd consecutive 72-block plenty window (+200 ms >= 130 ms): unlocks MCS 8 */
            now += 50000u;
            n[stat] += 18u;
            r.passes += 18u * 2u;
            (void)fpvos_rate_step(&r, now, n, bad, 1);
        }
        assert(r.target == 5);
    }

    printf("fpvos_rate_test: ok\n");
    return 0;
}
