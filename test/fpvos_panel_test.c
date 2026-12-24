/*
 * fpvos_panel_test.c — a made-up camera, radio and panel, each with its own clock, against fpvos_panel.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#include "fpvos_panel.h"

#define LEAD 500.0
#define MOST 100000

static unsigned g_seed;
static double rnd(void) { g_seed = g_seed * 1103515245u + 12345u; return ((g_seed >> 8) & 0xffffu) / 65536.0; }
static int by_size(const void *a, const void *b) { const double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

typedef struct { double median, p90, seen; int locks; } result;

/* `seconds` of 90 pictures a second, the camera `cam` ppm off and the panel `pan`. Counts from `from` s on. With `follow` the
 * panel is at 90 Hz too and gets locked, else it is at 100 Hz and takes the newest. */
static result play(int seconds, int from, double cam, double pan, int follow) {
    static fpvos_panel p;
    static double age[MOST];
    result r = { 0 };
    assert(fpvos_panel_init(&p, 90, LEAD) == 0);
    const double Tc = 1e6 / 90 * (1 + cam * 1e-6);
    double T = (follow ? fpvos_panel_period(p.h, p.v) : 1e6 / 100.08) * (1 + pan * 1e-6), refresh = 5e6 + 1234, next_ready[2];
    double wait_cap[600], wait_ready[600];
    int n = 0, given = 0, waiting = 0, k = 0;
    g_seed = 7u;
#define READY(c) ((c) + 15000 + rnd() * 3000 + 5600 * rnd() + 4000 + (rnd() < 0.02 ? 9000 : 0))
    double cap = 5e6, before = 0;
    next_ready[0] = READY(cap);
    for (; k < seconds * 90;) {
        while (next_ready[0] <= refresh - (follow ? LEAD : 0) && k < seconds * 90) {
            if (follow) fpvos_panel_picture(&p, cap * (1 - 11e-6) + 3e9, next_ready[0]); /* the air unit's clock */
            wait_cap[waiting] = cap; wait_ready[waiting++] = next_ready[0];
            assert(waiting < 600);
            if (cap > 5e6 + from * 1e6) given++;
            cap += Tc; k++;
            before = next_ready[0];
            next_ready[0] = READY(cap);
            if (next_ready[0] < before + 500) next_ready[0] = before + 500; /* one after the other */
        }
        if (p.want) { /* as panel_out_align() does it */
            const double Tn = fpvos_panel_period(p.h, p.v) * (1 + pan * 1e-6), done = refresh + T + 12000;
            refresh = p.at + ceil((done - p.at) / Tn) * Tn + rnd() * 60;
            T = Tn;
            fpvos_panel_done(&p, refresh, refresh);
            r.locks++;
        } else refresh += T;
        if (follow) fpvos_panel_refresh(&p, refresh + (rnd() < 0.05 ? rnd() * 1200 : rnd() * 60));
        int take = 0;
        while (take < waiting && wait_ready[take] <= refresh - (follow ? LEAD : 0) && (!p.locked || fpvos_panel_due(&p, wait_cap[take] * (1 - 11e-6) + 3e9, refresh))) take++;
        if (!take) continue;
        if (wait_cap[take - 1] > 5e6 + from * 1e6 && n < MOST) age[n++] = refresh - wait_cap[take - 1];
        waiting -= take;
        for (int i = 0; i < waiting; i++) { wait_cap[i] = wait_cap[i + take]; wait_ready[i] = wait_ready[i + take]; }
    }
    qsort(age, (size_t)n, sizeof age[0], by_size);
    r.median = age[n / 2] / 1e3; r.p90 = age[n * 9 / 10] / 1e3; r.seen = 100.0 * n / given;
    return r;
}

static void show(const char *what, result r) {
    printf("%-40s median %4.1f, 90%% %4.1f ms, %5.1f %% seen, locked %d times\n", what, r.median, r.p90, r.seen, r.locks);
}

int main(void) {
    fpvos_panel p;
    int h = 0, v = 0;

    /* only what was tried on the panel, and close to the rate */
    for (double hz = 85; hz <= 99; hz += 0.37) {
        assert(fpvos_panel_timing(1e6 / hz, &h, &v) == 0 && h >= FPVOS_PANEL_H_MIN && v >= 1112 && v <= 1320);
        assert(fabs(fpvos_panel_period(h, v) * hz / 1e6 - 1) < 60e-6);
    }
    assert(fpvos_panel_init(&p, 90, LEAD) == 0);
    assert(fpvos_panel_init(&p, 60, LEAD) == -1 && fpvos_panel_init(&p, 100, LEAD) == -1 && fpvos_panel_init(&p, 120, LEAD) == -1 && fpvos_panel_init(&p, 0, LEAD) == -1);

    const result free_run = play(120, 20, 0, 0, 0);
    show("100 Hz, not locked", free_run);
    const double cams[] = { -40, 0, 35 }, pans[] = { -20, 18 };
    for (int a = 0; a < 3; a++) for (int b = 0; b < 2; b++) {
        char what[64];
        snprintf(what, sizeof what, "locked, camera %+.0f, panel %+.0f ppm", cams[a], pans[b]);
        const result r = play(900, 20, cams[a], pans[b], 1);
        show(what, r);
        fflush(stdout);
        assert(r.seen > free_run.seen && r.seen > 95 && r.p90 < free_run.p90 + 1.5 && r.locks >= 1 && r.locks <= 8);
    }

    /* not at the rate it claims: never locked */
    assert(fpvos_panel_init(&p, 90, LEAD) == 0);
    for (int k = 0; k < 1200; k++) fpvos_panel_picture(&p, 1e9 + k * 16667.0, 2e6 + k * 16667.0);
    assert(!p.want && !p.locked);

    /* the link has just begun: pictures come up to 200 ms late for some seconds. Not locked to that. */
    assert(fpvos_panel_init(&p, 90, LEAD) == 0);
    double ready = 0;
    int k0 = 0;
    for (; k0 < 1800 && !p.want; k0++) {
        const double cap = 1e9 + k0 * 11111.1, late = k0 < 450 && k0 % 50 < 15 ? 200000 - (k0 % 50) * 11000 : rnd() * 9000;
        ready = fmax(ready, 2e6 + k0 * 11111.1 + late);
        fpvos_panel_picture(&p, cap, ready);
    }
    assert(p.want && k0 > 700 && k0 < 1000 && p.want_latency < 2e6 - 1e9 + 9000 + 1500 + 500);
    /* all come three refreshes sooner: shown sooner as well, without a new start; five later: the same */
    fpvos_panel_done(&p, p.at, ready);
    const double was = p.latency;
    for (int k = k0; k < k0 + 900; k++) {
        const double at = 2e6 + k * 11111.1 + rnd() * 9000 - 3 * 11111.1;
        fpvos_panel_refresh(&p, fpvos_panel_next(&p, at) + rnd() * 40);
        fpvos_panel_picture(&p, 1e9 + k * 11111.1, at);
        assert(!p.want);
    }
    assert(fabs(p.latency - was + 3 * 11111.1) < 50);

    /* only two pictures in three have their time: still locked */
    assert(fpvos_panel_init(&p, 90, LEAD) == 0);
    for (int k = 0; k < 900 && !p.want; k++) if (k % 3) fpvos_panel_picture(&p, 1e9 + k * 11111.1, 2e6 + k * 11111.1);
    assert(p.want);

    /* locked, then the air unit starts anew: let go at once, and locked again some seconds later */
    assert(fpvos_panel_init(&p, 90, LEAD) == 0);
    int k = 0;
    for (; k < 900 && !p.want; k++) fpvos_panel_picture(&p, 1e9 + k * 11111.1, 2e6 + k * 11111.1);
    assert(p.want && k > 400);
    fpvos_panel_done(&p, p.at, 2e6 + k * 11111.1);
    assert(p.locked && !p.want && fpvos_panel_due(&p, p.last, p.refresh) && !fpvos_panel_due(&p, p.last + 11111.1, p.refresh));
    assert(fabs(fpvos_panel_next(&p, p.refresh + 5) - p.refresh - fpvos_panel_period(p.h, p.v)) < 1e-3);
    fpvos_panel_picture(&p, 5e6, 2e7);
    assert(!p.locked && !p.want);
    fpvos_panel_done(&p, 1.0, 2e7); /* an answer that comes too late */
    assert(!p.locked);
    for (k = 1; k < 900 && !p.want; k++) fpvos_panel_picture(&p, 5e6 + k * 11111.1, 2e7 + k * 11111.1);
    assert(p.want);

    /* refreshes told late now and then: the rhythm stays; another one is taken in the end */
    fpvos_panel_done(&p, 1000, 0);
    const double T = fpvos_panel_period(p.h, p.v);
    double at = 1000;
    for (int i = 0; i < 2000; i++, at += T) {
        fpvos_panel_refresh(&p, at + (rnd() < 0.2 ? 500 + rnd() * 2500 : rnd() * 60));
        assert(fabs(p.refresh - at) < 200 || i == 0 || fabs(remainder(p.refresh - at, T)) < 200);
    }
    for (int i = 0; i < 40; i++, at += T) fpvos_panel_refresh(&p, at + 4000);
    assert(fabs(remainder(p.refresh - at - 4000, T)) < 200);

    /* the panel stays at 100 Hz, whatever its driver says: noticed within a second, and the same is wanted again */
    p.want = 0;
    fpvos_panel_done(&p, 1000, 0);
    assert(!fpvos_panel_astray(&p));
    for (int i = 0; i < 90; i++) fpvos_panel_refresh(&p, 1000 + i * 9992.1);
    const double l = p.latency;
    assert(fpvos_panel_astray(&p) && p.want && p.want_latency == l);
    fpvos_panel_done(&p, 1000, 0);
    for (int i = 0; i < 90; i++) fpvos_panel_refresh(&p, 1000 + i * T + (i % 4 ? rnd() * 5000 : rnd() * 100)); /* woken late */
    assert(!fpvos_panel_astray(&p) && !p.want);
    printf("fpvos_panel_test: ok\n");
    return 0;
}
