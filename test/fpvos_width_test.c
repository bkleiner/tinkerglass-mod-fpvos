/*
 * fpvos_width_test.c — the choice of the signal's width against a link whose reserve is known: passes and failures as the
 * simulator had them (include/fpvos_width.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_width.h"

#include <assert.h>
#include <stdio.h>

typedef struct {
    fpvos_width w;
    fpvos_width_seen s;
    uint64_t now;
    double db;        /* over what MCS 6 needs at 5 MHz */
    int refuses;      /* the air unit does not go there, MHz */
    int moves;        /* changes asked for */
    uint64_t done;    /* when the last one gets on air */
    int mhz, mcs;     /* it will be this */
    double part_n, part_bad, part_passes;
} link;

/* The simulator's numbers, MCS 6 and 8, from 0 dB on (half of the half bursts fail a little below) in steps of 1 dB */
static double passes_at(int mcs, double over) {
    static const double p[2][16] = { { 3.7, 3.0, 2.35, 2.06, 1.88, 1.56, 1.22, 1.06, 1.01, 1.0, 0.96, 0.77, 0.42, 0.16, 0.03, 0.0 },
                                     { 3.9, 2.9, 2.2, 1.81, 1.42, 1.13, 1.03, 1.0, 0.92, 0.69, 0.35, 0.11, 0.02, 0.0, 0.0, 0.0 } };
    if (over <= 0.0) return 4.2;
    if (over >= 15.0) return 0.0;
    const int i = (int)over;
    return p[mcs == 8][i] + (over - i) * (p[mcs == 8][i + 1] - p[mcs == 8][i]);
}
static double over(const link *l) {
    return l->db - (l->s.mhz == 40 ? 9.0 : l->s.mhz == 20 ? 6.0 : l->s.mhz == 10 ? 3.0 : 0.0) - (l->s.mcs == 8 ? 2.2 : l->s.mcs == 10 ? 6.5 : 0.0);
}

static void start(link *l, int most, int fixed, double db) {
    memset(l, 0, sizeof *l);
    fpvos_width_init(&l->w, most, fixed);
    l->s = (fpvos_width_seen){ .linked = 1, .mhz = 5, .sure = 1, .mcs = 6 };
    l->now = 1000000u;
    l->db = db;
}

static void run(link *l, double seconds) {
    for (const uint64_t end = l->now + (uint64_t)(seconds * 1e6); l->now < end; l->now += 50000u) {
        if (l->done && l->now >= l->done) {
            l->done = 0u;
            if (l->mhz != l->refuses) l->s.mhz = l->mhz, l->s.mcs = l->mcs;
        }
        const double n = l->s.mhz == 40 ? 23.6 : 17.7, o = over(l), pairs = 4.0 * (l->s.mhz == 40 ? 4 : l->s.mhz / 5);
        l->part_n += n;
        l->part_bad += o < 0.0 ? n : o < 0.7 ? n * 0.1 : 0.0;
        l->part_passes += n * pairs * passes_at(l->s.mcs, o);
        l->s.halves = (uint64_t)l->part_n;
        l->s.bad = (uint64_t)l->part_bad;
        l->s.passes = (uint64_t)l->part_passes;
        if (fpvos_width_step(&l->w, l->now, &l->s)) {
            l->moves++;
            l->mhz = l->w.at[l->w.step].mhz;
            l->mcs = l->w.step ? l->w.at[l->w.step].mcs : 6;
            l->done = l->now + 100000u;
        }
    }
}

int main(void) {
    link l;
    /* A strong signal: as far as the setting goes, and no further */
    static const struct { int most, mhz, mcs, moves; } far[] = { { 5, 5, 6, 0 }, { 10, 10, 8, 2 }, { 20, 20, 8, 2 }, { 40, 40, 8, 3 } };
    for (int i = 0; i < 4; i++) {
        start(&l, far[i].most, 0, 40.0);
        run(&l, 6.0);
        assert(l.s.mhz == far[i].mhz && l.s.mcs == far[i].mcs && l.moves == far[i].moves);
        run(&l, 120.0);
        assert(l.moves == far[i].moves);
    }
    /* Any steady signal: it settles. After the first seconds a step is at most tried again now and then, and never one that fails */
    int widest = 0;
    for (double db = 1.0; db < 26.0; db += 0.25) {
        start(&l, 40, 0, db);
        run(&l, 10.0);
        const int early = l.moves;
        run(&l, 300.0);
        assert(over(&l) >= 0.7 && l.moves - early <= 2);
        assert(l.s.mhz >= widest);
        widest = l.s.mhz;
    }
    assert(widest == 40);
    /* It fades slowly and comes back: down without a failed half burst, and up again */
    start(&l, 40, 0, 26.0);
    run(&l, 8.0);
    assert(l.s.mhz == 40);
    for (; l.db > 2.0; l.db -= 0.1) run(&l, 0.2);
    assert(l.s.mhz == 5 && l.s.bad == 0u);
    for (; l.db < 26.0; l.db += 0.1) run(&l, 0.2);
    run(&l, 30.0);
    assert(l.s.mhz == 40);
    /* It drops: two steps at once from 40 MHz, 5 MHz within a second */
    l.db = 3.0;
    run(&l, 1.1);
    assert(l.s.mhz == 5);
    /* The air unit does not go to 40 MHz: 20 goes on, asked again ever more rarely */
    start(&l, 40, 0, 40.0);
    l.refuses = 40;
    run(&l, 200.0);
    assert(l.s.mhz == 20 && l.s.mcs == 8 && l.moves <= 2 + 2 * 6);
    /* The wide link is gone, or the login: 5 MHz, and wide again later */
    start(&l, 20, 0, 40.0);
    run(&l, 6.0);
    l.s.mhz = 5, l.s.mcs = 6;
    run(&l, 0.1);
    assert(l.w.step == 0);
    run(&l, 9.0);
    assert(l.s.mhz == 20);
    l.s.linked = 0;
    run(&l, 0.1);
    assert(l.w.step == 0);
    /* The setting changes on the way */
    start(&l, 40, 0, 40.0);
    run(&l, 6.0);
    fpvos_width_most(&l.w, 20);
    run(&l, 0.3);
    assert(l.s.mhz == 20 && l.s.mcs == 8);
    fpvos_width_most(&l.w, 5);
    run(&l, 0.3);
    assert(l.s.mhz == 5);
    run(&l, 20.0);
    assert(l.s.mhz == 5);
    fpvos_width_most(&l.w, 40);
    run(&l, 6.0);
    assert(l.s.mhz == 40);
    /* A fixed one (bench): at the rate there is, also with little in reserve */
    start(&l, 40, 1, 12.0);
    l.s.mcs = 8;
    run(&l, 3.0);
    assert(l.s.mhz == 40 && l.s.mcs == 8 && l.moves == 1);
    l.db = 5.0;
    run(&l, 1.3);
    assert(l.s.mhz == 5);

    assert(fpvos_width_parse("20 MHz") == 20 && fpvos_width_parse("5 MHz\n") == 5 && fpvos_width_parse("40") == 40);
    assert(fpvos_width_parse("") == 0 && fpvos_width_parse("15 MHz") == 0 && fpvos_width_parse("20x") == 0);
    puts("fpvos_width_test: ok");
    return 0;
}
