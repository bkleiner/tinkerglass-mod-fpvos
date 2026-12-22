/*
 * fpvos_latency_test.c — pictures of known age through fpvos_latency.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "fpvos_latency.h"

static fpvos_latency L;

static int near(double a, double b) { return fabs(a - b) <= 0.26; }

/* Pictures at 60 a second whose radio time runs through 3..8 ms, on an air unit's clock `ahead` of ours, `ppm` fast */
static void play(uint64_t from, int n, int64_t ahead, double ppm) {
    for (int i = 0; i < n; i++) {
        const uint64_t cap = from + (uint64_t)i * 16667u, radio = 3000u + (uint64_t)(i % 6) * 1000u;
        const uint64_t now = cap + 18000u + radio;
        const uint64_t theirs = (uint64_t)((int64_t)cap + ahead + (int64_t)((double)i * 16667.0 * ppm * 1e-6));
        fpvos_lat_arrived(&L, now, theirs, 18000u, now);
        assert(fpvos_lat_shown(&L, now, 6000u, 1000u + (uint32_t)(i % 10) * 1000u) == 1);
    }
}

int main(void) {
    /* the stages, whatever the two clocks say */
    const int64_t ahead[] = { 0, 123456789, -900000 };
    for (int k = 0; k < 3; k++) {
        memset(&L, 0, sizeof L);
        play(1000000u, 600, ahead[k], 0.0);
        assert(L.run.n == 600u && L.last.n == 600u);
        assert(near(fpvos_lat_ms(&L.run, FPVOS_LAT_AIR, 50), 18.0));
        assert(near(fpvos_lat_ms(&L.run, FPVOS_LAT_RADIO, 50), 2.84 + 2.0));
        assert(near(fpvos_lat_ms(&L.run, FPVOS_LAT_RADIO, 99), 2.84 + 5.0));
        assert(near(fpvos_lat_ms(&L.run, FPVOS_LAT_DECODER, 50), 6.0));
        assert(near(fpvos_lat_ms(&L.run, FPVOS_LAT_PANEL, 99), 10.0));
        assert(L.run.worst[FPVOS_LAT_SUM] <= 18000u + 7840u + 6000u + 10000u);
        assert(L.run.worst[FPVOS_LAT_RADIO] == 7840u);
    }

    /* clocks 40 ppm apart for two minutes: never off by more than ten seconds of that */
    for (int sign = -1; sign <= 1; sign += 2) {
        memset(&L, 0, sizeof L);
        play(1000000u, 7200, 5000, sign * 40.0);
        assert(L.run.worst[FPVOS_LAT_RADIO] <= 7840u + 450u);
    }

    /* the air unit restarts, its clock with it: no picture gets hours old */
    memset(&L, 0, sizeof L);
    play(1000000000u, 100, 0, 0.0);
    play(1003000000u, 100, -900000000, 0.0);
    assert(L.run.n == 200u && L.run.worst[FPVOS_LAT_RADIO] <= 7840u);

    /* a second's numbers are cleared, the run's stay */
    fpvos_lat_clear(&L.last);
    assert(L.last.n == 0u && L.run.n == 200u && fpvos_lat_ms(&L.last, FPVOS_LAT_SUM, 50) == 0.0);

    /* unknown, shown twice, and dropped pictures count for nothing */
    assert(fpvos_lat_shown(&L, 0u, 1u, 1u) == 0 && fpvos_lat_shown(&L, 77u, 1u, 1u) == 0);
    for (uint64_t i = 0; i < 1000u; i++) fpvos_lat_arrived(&L, 5000000000u + i, 1u, 0u, 5000000000u + i);
    assert(fpvos_lat_shown(&L, 5000000000u, 1u, 1u) == 0);
    assert(fpvos_lat_shown(&L, 5000000999u, 1u, 1u) == 1 && fpvos_lat_shown(&L, 5000000999u, 1u, 1u) == 0);

    /* longer than the histogram */
    fpvos_lat_clear(&L.last);
    fpvos_lat_arrived(&L, 5000001500u, 1501u, 0u, 5000001500u);
    assert(fpvos_lat_shown(&L, 5000001500u, 400000u, 0u) == 1);
    assert(L.last.worst[FPVOS_LAT_DECODER] == 400000u && fpvos_lat_ms(&L.last, FPVOS_LAT_DECODER, 50) > 249.0);

    printf("fpvos_latency_test: ok\n");
    return 0;
}
