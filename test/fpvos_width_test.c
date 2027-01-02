/*
 * fpvos_width_test.c — the choice of the signal's width and rate against an air unit whose signal is known: passes and failures as the
 * simulator had them (include/fpvos_width.h). Both policies together, as service/fpvos_join.c has them, and the modem's quick step down.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include "fpvos_rate.h"
#include "fpvos_width.h"

#include <assert.h>
#include <stdio.h>

typedef struct {
    fpvos_width w;
    fpvos_rate r;
    fpvos_width_seen s;
    uint64_t now, n[FPVOS_RATE_STATS], bad[FPVOS_RATE_STATS];
    double db;            /* in each tone at 5 MHz */
    int refuses;          /* the air unit does not go there, MHz */
    int deaf;             /* it changes no rate */
    int no10;             /* MCS 10 fails on a wide link, whatever MCS 8 says */
    int tens, tens20;     /* so often it went to MCS 10 on a wide link; at 20 MHz */
    double lost10;        /* half bursts that failed there */
    double ages;          /* it moves among reflections: lost of the half bursts at 5 MHz for each rate from MCS 3 on, however strong it is */
    int moves, falls;     /* widths asked for; the modem's own steps down */
    uint64_t wide_at, rate_at; /* when what was asked for gets on air */
    int mhz, rate;        /* it will be this */
    int is;               /* the rate now, an index */
    int watch, fell;
    double part_n, part_bad, part_passes, part_n1, part_bad1, part_passes1; /* 1: the bursts' first halves */
} link;

/* From where on half bursts are right, and the passes for a pair from there on in steps of 1 dB. MCS 10 as MCS 8, 3 dB later; at 20 and 40 MHz
 * from recordings with noise added (fpvos_rate.h), which there is less and less time for: 60 passes a half burst, and 30 */
static const double k_from[FPVOS_RATES] = { -4.3, -1.2, 2.7, 4.7, 8.2, 11.2, 14.2 };
static const double k_passes[FPVOS_RATES][12] = {
    { 6.0, 3.3, 2.3, 1.95, 1.7, 1.2, 1.03, 0.97, 0.6, 0.3, 0.1, 0.0 }, { 5.8, 3.3, 2.4, 2.1, 1.93, 1.5, 1.12, 1.02, 1.0, 0.9, 0.6, 0.2 },
    { 3.7, 2.65, 2.15, 1.94, 1.65, 1.2, 1.0, 0.97, 0.8, 0.5, 0.2, 0.0 }, { 3.9, 2.5, 2.0, 1.6, 1.12, 1.0, 0.97, 0.88, 0.5, 0.2, 0.0, 0.0 },
    { 3.9, 2.95, 2.35, 2.05, 1.9, 1.6, 1.25, 1.06, 1.01, 1.0, 0.96, 0.77 }, { 3.3, 2.2, 1.9, 1.6, 1.13, 1.02, 0.97, 0.95, 0.75, 0.4, 0.1, 0.0 },
    { 3.3, 2.2, 1.9, 1.6, 1.13, 1.02, 0.97, 0.95, 0.75, 0.4, 0.1, 0.0 },
};
static double over(const link *l) { return l->db - (l->s.mhz == 40 ? 9.0 : l->s.mhz == 20 ? 6.0 : l->s.mhz == 10 ? 3.0 : 0.0) - k_from[l->is]; }
static double ten_at(double db) { /* 18 dB, 19 ... 26 */
    static const double p[] = { 2.5, 2.05, 1.7, 1.27, 1.08, 1.03, 0.95, 0.64, 0.3 };
    return db <= 18.0 ? 12.0 : db >= 27.0 ? 0.0 : db >= 26.0 ? 0.3 * (27.0 - db) : p[(int)db - 18] + (db - (int)db) * (p[(int)db - 17] - p[(int)db - 18]);
}
static double passes_at(int i, double o) {
    if (o <= 0.0) return i < 2 ? 12.0 : 5.0;
    if (o >= 11.0) return 0.0;
    return k_passes[i][(int)o] + (o - (int)o) * (k_passes[i][(int)o + 1] - k_passes[i][(int)o]);
}

static void start(link *l, int most, int fixed, const char *rate, double db) {
    memset(l, 0, sizeof *l);
    fpvos_width_init(&l->w, most, fixed);
    assert(fpvos_rate_parse(&l->r, rate) == 0);
    l->s = (fpvos_width_seen){ .linked = 1, .mhz = 5, .sure = 1, .mcs = 0 };
    l->s.held = !l->r.automatic;
    l->is = l->rate = 1;
    l->mhz = 5;
    l->watch = -1;
    l->now = 1000000u;
    l->db = db;
}

static void ask_rate(link *l, int i) {
    if (l->deaf) return;
    l->rate = i;
    l->rate_at = l->now + 60000u;
}

static void run(link *l, double seconds) {
    for (const uint64_t end = l->now + (uint64_t)(seconds * 1e6); l->now < end;) {
        l->now += 50000u;
        if (l->rate_at && l->now >= l->rate_at) l->rate_at = 0u, l->tens += l->rate == 6 && l->is != 6 && l->s.mhz >= 20, l->tens20 += l->rate == 6 && l->is != 6 && l->s.mhz == 20, l->is = l->rate;
        if (l->wide_at && l->now >= l->wide_at) {
            l->wide_at = 0u;
            if (l->mhz != l->refuses) l->s.mhz = l->mhz;
        }
        const int mcs = k_fpvos_rate[l->is].mcs, stat = k_fpvos_rate[l->is].stat;
        const double n = l->s.mhz == 40 ? 23.6 : 17.7, o = over(l);
        const int ten = mcs == 10 && l->s.mhz >= 20;
        const double took = ten ? ten_at(o + k_from[l->is] + 0.7) : passes_at(l->is, o), time = l->s.mhz == 40 ? 75.0 / 24.0 : 100.0 / 24.0;
        const double weak = ten && l->no10 ? 1.0 : ten ? (took > time ? 1.0 : took > 0.9 * time ? 0.1 : 0.0) : o < 0.0 ? 1.0 : o < 0.3 ? 0.1 : 0.0;
        const double aged = l->s.mhz == 5 && l->is > 1 ? l->ages * (l->is - 1) : 0.0, lost = weak > aged ? weak : aged;
        {
            const uint64_t n0 = (uint64_t)l->part_n, bad0 = (uint64_t)l->part_bad;
            l->part_n += n;
            l->part_bad += n * lost;
            if (ten) l->lost10 += n * lost;
            l->part_passes += n * (ten && took > time ? time : took) * (double)fpvos_width_pairs2(l->s.mhz, mcs) / 2.0;
            l->n[stat] += (uint64_t)l->part_n - n0;
            l->bad[stat] += (uint64_t)l->part_bad - bad0;
        }
        l->part_n1 += n / 2.0;              /* of what ages the second ones have four fifths */
        l->part_bad1 += n / 2.0 * (weak > 0.4 * aged ? weak : 0.4 * aged);
        l->part_passes1 += n / 2.0 * passes_at(l->is, o) * (double)fpvos_width_pairs2(l->s.mhz, mcs) / 2.0;
        l->s.halves1 = (uint64_t)l->part_n1;
        l->s.bad1 = (uint64_t)l->part_bad1;
        l->s.passes1 = (uint64_t)l->part_passes1;
        l->s.halves = (uint64_t)l->part_n;
        l->s.bad = (uint64_t)l->part_bad;
        l->s.passes = (uint64_t)l->part_passes;
        l->s.mcs = l->r.received >= 0 ? k_fpvos_rate[l->r.received].mcs : -99;
        /* the modem, some 10 ms after it got too weak: it has asked for the next lower rate before this look */
        if (l->fell) (void)fpvos_rate_fell(&l->r, l->fell, l->now), l->fell = 0;
        if (l->watch > 0 && l->is == l->watch && (lost > 0.5 || took > (ten ? (l->s.mhz == 40 ? 1.75 : 2.0) : 3.0))) l->fell = l->watch, l->falls++, ask_rate(l, l->watch - 1), l->watch = -1;
        /* join_width() */
        if (fpvos_width_step(&l->w, l->now, &l->s)) {
            const int first = fpvos_rate_index(l->w.mcs), most = l->r.max;
            l->moves++;
            l->mhz = l->w.at[l->w.step];
            l->wide_at = l->now + 100000u;
            if (l->s.linked) {
                fpvos_rate_go(&l->r, !l->r.automatic || first < 0 || first > most ? most : first, l->now);
                ask_rate(l, l->r.target);
            }
        }
        l->r.at40 = l->w.step && l->w.at[l->w.step] == 40;
        fpvos_rate_width(&l->r, l->now, l->w.step && !l->w.waits ? (uint32_t)(l->w.at[l->w.step] == 40 ? 4 : l->w.at[l->w.step] / 5) : 1u, l->s.passes);
        if (l->w.waits) {
            fpvos_rate_hold(&l->r, l->now, l->n, l->bad);
            l->watch = -1;
        } else {
            const int ask = fpvos_rate_step(&l->r, l->now, l->n, l->bad, l->s.linked);
            if (ask >= 0) ask_rate(l, ask);
            if (!l->fell) l->watch = fpvos_rate_watch(&l->r, l->s.linked);
        }
    }
}
static int mcs(const link *l) { return k_fpvos_rate[l->is].mcs; }

int main(void) {
    link l;
    /* A strong signal: as far as the setting goes, and no further (Balanced caps 40 MHz at MCS 8) */
    static const struct { int most, mhz, mcs, moves; } far[] = { { 5, 5, 10, 0 }, { 10, 10, 10, 1 }, { 20, 20, 10, 1 }, { 40, 40, 8, 2 } };
    for (int i = 0; i < 4; i++) {
        start(&l, far[i].most, 0, "auto", 45.0);
        run(&l, 18.0);
        assert(l.s.mhz == far[i].mhz && mcs(&l) == far[i].mcs && l.moves == far[i].moves);
        run(&l, 120.0);
        assert(l.moves == far[i].moves && mcs(&l) == far[i].mcs && l.falls == 0);
    }
    /* Any steady signal: it settles, at a rate that holds, and the wider the stronger */
    int widest = 0;
    for (double db = -3.5; db < 32.0; db += 0.25) {
        start(&l, 40, 0, "auto", db);
        run(&l, 30.0);
        const int early = l.moves;
        const uint64_t n = l.s.halves, bad = l.s.bad;
        run(&l, 300.0);
        assert(l.moves - early <= 2);
        assert(50u * (l.s.bad - bad) <= l.s.halves - n);
        assert(l.s.mhz >= widest);
        widest = l.s.mhz;
    }
    assert(widest == 40);
    /* MCS 10: 40 MHz come first, and it only then (Quality profile), at a signal that is enough for it */
    start(&l, 40, 0, "auto", 45.0);
    l.r.profile = FPVOS_PROFILE_QUALITY;
    run(&l, 60.0);
    assert(l.s.mhz == 40 && mcs(&l) == 10 && l.tens == 1 && l.tens20 == 0 && l.lost10 == 0.0);
    /* Balanced and Low latency cap 40 MHz at MCS 8 */
    for (int p = FPVOS_PROFILE_BALANCED; p <= FPVOS_PROFILE_LOW; p++) {
        start(&l, 40, 0, "auto", 45.0);
        l.r.profile = p;
        run(&l, 60.0);
        assert(l.s.mhz == 40 && mcs(&l) == 8 && l.tens == 0);
    }
    /* whatever the signal: few trials, and each costs little */
    int most = 0;
    double cost = 0.0;
    for (int width = 20; width <= 40; width += 20) for (double db = 20.0; db < 45.0; db += 0.25) {
        start(&l, width, 0, "auto", db);
        if (width == 40) l.r.profile = FPVOS_PROFILE_QUALITY;
        run(&l, 300.0);
        if (l.tens > most) most = l.tens;
        if (l.lost10 > cost) cost = l.lost10;
        assert(l.moves <= 2 + 2 * 6 && l.lost10 <= 6.0 * l.tens);
    }
    /* in flight with MCS 8 taking >5 passes/half (>0.31/pair): MCS 10 is not tried; at nearby signal (~2.6 passes/half) it climbs and holds */
    for (int width = 20; width <= 40; width += 20) for (double o = 0.5; o < 9.3; o += 0.25) {
        start(&l, width, 0, "auto", k_from[5] + (width == 40 ? 9.0 : 6.0) + o);
        if (width == 40) l.r.profile = FPVOS_PROFILE_QUALITY;
        run(&l, 300.0);
        assert(l.tens == 0);
    }
    for (int width = 20; width <= 40; width += 20) {
        start(&l, width, 0, "auto", k_from[5] + (width == 40 ? 9.0 : 6.0) + 9.8);
        if (width == 40) l.r.profile = FPVOS_PROFILE_QUALITY;
        run(&l, 30.0);
        assert(l.s.mhz == width && mcs(&l) == 10 && l.tens == 1 && l.lost10 == 0.0);
    }
    /* it never holds, though MCS 8 takes no passes at all: 12 s without it, then 24, 48, 96, 120 ... */
    start(&l, 40, 0, "auto", 45.0);
    l.r.profile = FPVOS_PROFILE_QUALITY;
    l.no10 = 1;
    run(&l, 300.0);
    printf("MCS 10 on a wide link: at most %d times in 5 minutes at any signal, %.0f half bursts lost; %d and %.0f if it never holds\n", most, cost, l.tens, l.lost10);
    assert(l.s.mhz == 40 && mcs(&l) == 8 && l.moves == 2 && l.tens == 5);
    /* It fades slowly and comes back: the rate goes first, 20 MHz stay down to where 5 have MCS 3, and hardly a half burst fails */
    start(&l, 40, 0, "auto", 30.0);
    run(&l, 15.0);
    assert(l.s.mhz == 40);
    l.moves = 0;
    uint64_t bad = l.s.bad, all = l.s.halves;
    double left20 = 99.0, left40 = 99.0;
    for (; l.db > 0.0; l.db -= 0.1) {
        run(&l, 0.2);
        if (l.s.mhz == 40) left40 = l.db;
        if (l.s.mhz == 20) left20 = l.db;
    }
    assert(l.s.mhz == 5 && l.moves == 2 && left40 > 21.0 && left20 > 1.0 && left20 < 5.0);
    assert(100u * (l.s.bad - bad) <= l.s.halves - all);
    for (; l.db < 30.0; l.db += 0.1) run(&l, 0.2);
    run(&l, 10.0);
    assert(l.s.mhz == 40 && mcs(&l) == 8 && l.moves <= 6);
    /* It drops at once by 6 to 12 dB, wherever in a look: still 20 MHz, right again within 0.6 s, and back at MCS 8 3 s after it is */
    for (double by = 6.0; by <= 12.0; by += 2.0) {
        for (int i = 0; i < 8; i++) {
            start(&l, 20, 0, "auto", 20.5);
            run(&l, 14.0 + 0.05 * i);
            assert(l.s.mhz == 20 && mcs(&l) == 8);
            l.moves = 0;
            l.db -= by;
            run(&l, 0.6);
            bad = l.s.bad;
            run(&l, 3.0);
            assert(l.s.mhz == 20 && l.moves == 0 && l.s.bad - bad <= 8u);
            l.db += by;
            run(&l, 3.5);
            assert(l.s.mhz == 20 && mcs(&l) == 8 && l.moves == 0);
        }
    }
    /* Gaps of 0.25 s every 3 s: back at MCS 8 at least before each, however many there have been */
    start(&l, 20, 0, "auto", 30.0);
    run(&l, 14.0);
    l.moves = 0;
    for (int i = 0; i < 20; i++) {
        assert(l.s.mhz == 20 && mcs(&l) >= 8 && l.moves == 0);
        l.db -= 60.0;
        run(&l, 0.25);
        l.db += 60.0;
        run(&l, 2.75);
    }
    /* A dip at 40 MHz, wherever in a look, too deep for MCS 8 and not for MCS 6: it stays, and MCS 8 is back within 1.2 s */
    for (int ms = 50; ms <= 250; ms += 50) for (int i = 0; i < 8; i++) {
        start(&l, 40, 0, "auto", 29.0);
        run(&l, 14.0 + 0.05 * i);
        assert(l.s.mhz == 40 && mcs(&l) == 8);
        l.moves = 0;
        for (int k = 0; k < 6; k++) { /* one every 7 s: each is the first */
            l.db = 19.7;
            run(&l, 0.001 * ms);
            l.db = 29.0;
            run(&l, 1.2);
            assert(l.s.mhz == 40 && mcs(&l) == 8 && l.moves == 0);
            run(&l, 5.0 + 0.05 * (i + 3 * k));
        }
    }
    /* One a second: given up at the third at the latest, and 40 MHz come back once it is quiet */
    start(&l, 40, 0, "auto", 29.0);
    run(&l, 14.0);
    l.moves = 0;
    for (int k = 0; k < 3; k++) {
        l.db = 19.7;
        run(&l, 0.15);
        l.db = 29.0;
        run(&l, 0.85);
    }
    assert(l.moves >= 1 && l.w.step == 1);
    run(&l, 8.0);
    assert(l.s.mhz == 40 && mcs(&l) == 8);
    /* It stays as weak as that: 20 MHz within 1.7 s, also where MCS 6 does not hold, and little is lost while it waits */
    for (int weak = 0; weak < 2; weak++) {
        start(&l, 40, 0, "auto", 30.0);
        run(&l, 14.0);
        l.moves = 0;
        l.db = weak ? 15.0 : 19.7;
        run(&l, 0.4);
        bad = l.s.bad;
        run(&l, 1.3);
        assert(l.s.bad - bad <= 8u);
        assert(l.s.mhz == 20 && l.moves == 1);
    }
    /* So deep that nothing holds at 20 MHz: 5 within 2 s. A bad moment is not enough for that */
    start(&l, 20, 0, "auto", 30.0);
    run(&l, 14.0);
    l.db = 1.0;
    l.moves = 0;
    run(&l, 2.0);
    assert(l.s.mhz == 5 && l.moves == 1);
    start(&l, 20, 0, "auto", 30.0);
    run(&l, 14.0);
    l.db = 1.0;
    l.moves = 0;
    run(&l, 0.4);
    l.db = 30.0;
    run(&l, 5.0);
    assert(l.s.mhz == 20 && mcs(&l) == 8 && l.moves == 0);
    /* The air unit does not hear that it should send slower: 5 MHz are asked for */
    start(&l, 20, 0, "auto", 30.0);
    run(&l, 14.0);
    l.deaf = 1;
    l.db = 10.0;
    run(&l, 2.6);
    assert(l.w.step == 0);
    /* Strong, but on the move, where 5 MHz lose some at every faster rate: 20 MHz all the same, which follow the channel, and they stay */
    for (double ages = 0.01; ages < 0.045; ages += 0.01) for (double db = 14.0; db < 40.0; db += 2.0) {
        start(&l, 20, 0, "auto", db);
        l.ages = ages;
        run(&l, 12.0);
        assert(l.s.mhz == 20 && l.moves == 1);
        run(&l, 60.0);
        assert(l.s.mhz == 20 && l.moves == 1);
        /* and 10 MHz, if those are the most */
        start(&l, 10, 0, "auto", db);
        l.ages = ages;
        run(&l, 60.0);
        assert(l.s.mhz == 10 && l.moves == 1);
        /* A fixed rate would have to hold there: as if nothing moved, MCS 3 is not enough */
        start(&l, 20, 0, "3", db);
        l.ages = ages;
        run(&l, 30.0);
        assert(l.s.mhz == 5 && l.moves == 0);
    }
    /* Also when it loses many: a quarter of the half bursts at MCS 8 */
    for (double db = 14.0; db < 40.0; db += 2.0) {
        start(&l, 20, 0, "auto", db);
        l.ages = 0.06;
        run(&l, 12.0);
        assert(l.s.mhz == 20 && l.moves == 1);
    }
    /* Too weak for 20 MHz it stays at 5, moving or not */
    for (double ages = 0.0; ages < 0.045; ages += 0.02) {
        start(&l, 20, 0, "auto", 2.0);
        l.ages = ages;
        run(&l, 60.0);
        assert(l.s.mhz == 5 && l.moves == 0);
    }
    /* A weak one that comes and goes, 4 dB either way every 1.1 to 1.4 s: not wide again and again */
    for (int half = 11; half <= 14; half++) for (double db = 5.0; db < 7.5; db += 1.0) {
        start(&l, 20, 0, "auto", db);
        for (int i = 0; i < 600; i++) {
            l.db = db + (i / half % 2 ? -4.0 : 4.0);
            run(&l, 0.1);
        }
        assert(l.moves == 0);
    }
    /* It does not go to 40 MHz: 20 goes on, asked again ever more rarely */
    start(&l, 40, 0, "auto", 45.0);
    l.refuses = 40;
    run(&l, 200.0);
    assert(l.s.mhz == 20 && mcs(&l) >= 8 && l.moves <= 1 + 2 * 10);
    /* The wide link is gone, or the login: 5 MHz, and wide again later */
    start(&l, 20, 0, "auto", 45.0);
    run(&l, 14.0);
    l.s.mhz = 5;
    run(&l, 0.1);
    assert(l.w.step == 0);
    run(&l, 12.0);
    assert(l.s.mhz == 20);
    l.s.linked = 0;
    run(&l, 0.1);
    assert(l.w.step == 0);
    /* The setting changes on the way */
    start(&l, 40, 0, "auto", 45.0);
    run(&l, 14.0);
    fpvos_width_most(&l.w, 20);
    run(&l, 0.4);
    assert(l.s.mhz == 20 && mcs(&l) == 8);
    fpvos_width_most(&l.w, 5);
    run(&l, 0.4);
    assert(l.s.mhz == 5);
    run(&l, 20.0);
    assert(l.s.mhz == 5);
    fpvos_width_most(&l.w, 40);
    run(&l, 8.0);
    assert(l.s.mhz == 40);
    /* also to 10 MHz and from there, without 5 in between */
    for (int from = 20; from <= 40; from += 20) for (double db = 20.0; db < 46.0; db += 5.0) {
        start(&l, from, 0, "auto", db);
        run(&l, 14.0);
        const int was = l.s.mhz;
        assert(was >= 20);
        l.moves = 0;
        fpvos_width_most(&l.w, 10);
        run(&l, 0.4);
        assert(l.s.mhz == 10 && l.moves == 1);
        run(&l, 20.0);
        assert(l.s.mhz == 10 && l.moves == 1);
        const uint64_t lost = l.s.bad;
        fpvos_width_most(&l.w, from);
        run(&l, 0.4);
        assert(l.s.mhz == 20 && l.moves == 2);
        run(&l, 20.0);
        assert(l.s.mhz == was && l.s.bad - lost <= 8u);
    }
    /* Fixed ones (bench): each rate at each width, also with little in reserve.*/
    static const char *const rates[FPVOS_RATES] = { "-1", "0", "3", "5", "6", "8", "10" };
    for (int width = 10; width <= 40; width *= 2) for (int i = 0; i < FPVOS_RATES; i++) {
        start(&l, width, 1, rates[i], 9.0 + k_from[i] + (i == 6 ? 11.0 : 1.0));
        run(&l, 5.0);
        assert(l.s.mhz == width && l.is == i && l.moves == 1);
        l.db -= i == 6 ? 22.0 : 12.0;
        run(&l, 3.0);
        assert(l.w.step == 0 || l.moves > 1);
    }
    start(&l, 20, 0, "10", 45.0);
    run(&l, 14.0);
    assert(l.s.mhz == 20 && mcs(&l) == 10);

    /* Back at 5 MHz: asked for until faster half bursts have come right there, however long only base rates do */
    fpvos_width_owed o = { 0 };
    uint64_t t = 1000000u, right = 500u;
    int asks = 0;
    assert(!fpvos_width_owes(&o, t, 1, 1, 1, right));
    fpvos_width_owe(&o, t, right);
    for (int i = 0; i < 4; i++) right += 18u, assert(!fpvos_width_owes(&o, t += 50000u, 1, 1, 0, right)); /* the last wide ones */
    for (int i = 0; i < 36; i++) asks += fpvos_width_owes(&o, t += 50000u, 1, 1, 1, right);
    assert(asks == 7);
    for (int i = 0; i < 200; i++) asks += fpvos_width_owes(&o, t += 50000u, 1, 1, 1, right);
    assert(asks == 17 && o.on);
    right += FPVOS_WIDTH_OWED_N;
    assert(!fpvos_width_owes(&o, t += 50000u, 1, 1, 1, right) && !o.on);
    fpvos_width_owe(&o, t, right); /* a login, or wide again */
    assert(!fpvos_width_owes(&o, t += 900000u, 0, 1, 1, right) && !o.on);
    fpvos_width_owe(&o, t, right);
    assert(!fpvos_width_owes(&o, t += 900000u, 1, 0, 1, right) && !o.on);

    /* High thermal SNR (PA-EVM floor at 26 dBm): 14 passes/half-burst (0.875/pair) at 20 MHz MCS 8 promotes to 40 MHz
     * when thermal SNR >= 36 dB, but stays at 20 MHz when noise-limited (SNR < 36 dB). */
    {
        fpvos_width w;
        fpvos_width_init(&w, 40, 0);
        w.step = 1;
        fpvos_width_seen s = { .linked = 1, .mhz = 20, .sure = 1, .mcs = 8, .snr = 220 };
        uint64_t t = 1000000u;
        fpvos_width_windows(&w, t, &s);
        for (int i = 0; i < 25; i++) {
            s.halves += 18u;
            s.passes += 18u * 14u;
            assert(!fpvos_width_step(&w, t += 50000u, &s));
        }
        assert(w.step == 1);
        s.snr = 480;
        int moved = 0;
        for (int i = 0; i < 25 && !moved; i++) {
            s.halves += 18u;
            s.passes += 18u * 14u;
            moved = fpvos_width_step(&w, t += 50000u, &s);
        }
        assert(moved && w.step == 2 && w.at[w.step] == 40);
    }
    /* High-SNR 40 MHz PA-EVM hold: at SNR >= 30 dB with zero errors, 28 passes/half-burst stays locked on 40 MHz,
     * a brief 250 ms spike to 40 passes/half-burst does not drop 40 MHz, sustained 500 ms at 40 passes/half-burst
     * drops cleanly to 20 MHz, and at range (SNR < 30 dB) 28 passes/half-burst still drops after 200 ms. */
    {
        fpvos_width w;
        fpvos_width_init(&w, 40, 0);
        w.step = 2;
        fpvos_width_seen s = { .linked = 1, .mhz = 40, .sure = 1, .mcs = 8, .snr = 470 };
        uint64_t t = 1000000u;
        fpvos_width_windows(&w, t, &s);
        /* 28 passes/half-burst for 2 s at 47 dB SNR, 0 errors -> stays on 40 MHz */
        for (int i = 0; i < 40; i++) {
            s.halves += 12u;
            s.passes += 12u * 28u;
            assert(!fpvos_width_step(&w, t += 50000u, &s));
        }
        assert(w.step == 2);
        /* Brief 250 ms spike to 40 passes/half-burst then back to 20 -> stays on 40 MHz */
        for (int i = 0; i < 5; i++) {
            s.halves += 12u;
            s.passes += 12u * 40u;
            assert(!fpvos_width_step(&w, t += 50000u, &s));
        }
        for (int i = 0; i < 10; i++) {
            s.halves += 12u;
            s.passes += 12u * 20u;
            assert(!fpvos_width_step(&w, t += 50000u, &s));
        }
        assert(w.step == 2);
        /* Sustained 500 ms at 40 passes/half-burst -> cleanly steps down to 20 MHz */
        int left = 0;
        for (int i = 0; i < 15 && !left; i++) {
            s.halves += 12u;
            s.passes += 12u * 40u;
            left = fpvos_width_step(&w, t += 50000u, &s);
        }
        assert(left && w.step == 1);
        /* At range (SNR = 20 dB < 30 dB), 28 passes/half-burst still hands off to 20 MHz in 200 ms */
        fpvos_width_init(&w, 40, 0);
        w.step = 2;
        s = (fpvos_width_seen){ .linked = 1, .mhz = 40, .sure = 1, .mcs = 8, .snr = 200 };
        t = 1000000u;
        fpvos_width_windows(&w, t, &s);
        left = 0;
        for (int i = 0; i < 6 && !left; i++) {
            s.halves += 12u;
            s.passes += 12u * 28u;
            left = fpvos_width_step(&w, t += 50000u, &s);
        }
        assert(left && w.step == 1);
    }
    /* Toggling between MCS 0 and MCS -1 under >50% loss still rescues to 5 MHz in 1.0 s */
    {
        fpvos_width w;
        fpvos_width_init(&w, 20, 0);
        w.step = 1;
        fpvos_width_seen s = { .linked = 1, .mhz = 20, .sure = 1, .mcs = 0 };
        uint64_t t = 1000000u;
        fpvos_width_windows(&w, t, &s);
        fpvos_width_lost_from(&w, t, &s);
        int rescued = 0;
        for (int i = 0; i < 25 && !rescued; i++) {
            s.mcs = (i & 1) ? -1 : 0;
            s.halves += 10u;
            s.bad += 6u;
            rescued = fpvos_width_step(&w, t += 50000u, &s);
        }
        assert(rescued && w.step == 0);
    }

    assert(fpvos_width_parse("20 MHz") == 20 && fpvos_width_parse("5 MHz\n") == 5 && fpvos_width_parse("40") == 40);
    assert(fpvos_width_parse("") == 0 && fpvos_width_parse("15 MHz") == 0 && fpvos_width_parse("20x") == 0);
    puts("fpvos_width_test: ok");
    return 0;
}
