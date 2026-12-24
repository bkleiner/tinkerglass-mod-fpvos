/*
 * fpvos_wide_test.c — the bridge's part of a wide link, with the burst DSP image's C model as the DSP: time, the bursts' place
 * and carrier from a wrong start, the replies' time.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "ar8030_burst.h"
#include "fpvos_wide.h"

enum { LEAD = 2048, LEN = LEAD + 27 * 2176 + 512 };
int burst_test_make(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                    ar8030_ci16 (*x)[2], uint8_t (*sent)[AR8030_LDPC_N]);

static void test_time(uint32_t mhz) {
    fpvos_wide_shape s;
    assert(fpvos_wide_shape_of(mhz, &s) == 0 && s.wrap % (16u * FPVOS_WIDE_RING) == 0u);
    const double unit = 122880.0 / s.per_ms / 16.0; /* ticks */
    for (uint32_t i = 0u; i < 20000u; i++) {
        const uint32_t ticks = (uint32_t)(((uint64_t)i * 2654435761u) % FPVOS_SCHED_WRAP), u = fpvos_wide_time(&s, ticks);
        uint32_t frac;
        assert(u < s.wrap && fabs(u * unit - ticks) <= unit);
        const uint32_t back = fpvos_wide_ticks(&s, u, &frac);
        assert(frac < 256u && fabs(back + frac / 256.0 - u * unit) < 0.01);
    }
    assert(fpvos_wide_from(&s, 5u, s.wrap - 5u) == 10 && fpvos_wide_from(&s, s.wrap - 5u, 5u) == -10);
    assert(fpvos_wide_add(&s, 5u, -10) == s.wrap - 5u && fpvos_wide_add(&s, s.wrap - 5u, 10) == 5u);
    assert(fabs(fpvos_wide_us(&s, 1000) - 16.0 * s.per_ms) < 1.0 && fabs(fpvos_wide_us(&s, 3300) - 52.8 * s.per_ms) < 32.0);
    fpvos_wide_track t = { .s = s };
    fpvos_wide_start(&t, 0u, 0);
    assert(fabs((double)fpvos_wide_period_ticks(&t) - s.period_q8) < 4.0);
}

/* `at`: samples the start is wrong by; `tones`: the carrier is. `well`: the burst from which on all is well */
static void test_track(uint32_t mhz, int mcs, double snr_db, double at, double tones, int well) {
    static ar8030_burst_tables tab;
    static ar8030_burst_state st;
    static ar8030_ci16 x[LEN][2], row[AR8030_BURST_TONES];
    static uint8_t sent[2 * AR8030_BURST_WORDS][AR8030_LDPC_N], packed[FPVOS_BURST_BYTES - FPVOS_BURST_BITS];
    uint32_t turns[FPVOS_BURST_TURN_WORDS], head[FPVOS_BURST_HEAD_WORDS];
    fpvos_wide_track t;
    assert(fpvos_wide_shape_of(mhz, &t.s) == 0);
    if (tab.m != (int)t.s.m) assert(ar8030_burst_tables_make(&tab, (int)t.s.m) == 0);
    const double carrier = -480062.5 / (1000.0 * t.s.per_ms) + 0.31 / t.s.fft; /* turns a sample */
    const double period = 16.0 * t.s.period_q8 / 256.0 / 122880.0 * t.s.per_ms + 1.3;
    double due = t.s.wrap - 2.5 * period; /* round the clock's end */
    fpvos_wide_start(&t, (uint32_t)(due + 16.0 * at), fpvos_wide_step(&t.s, (int32_t)lround((0.31 + tones) / t.s.fft * (t.s.per_ms / 5600u) * 4294967296.0)));
    int bad = 0;
    double late = 0.0, off = 0.0;
    for (int n = 0; n < 40; n++) {
        (void)burst_test_make(&tab, mcs, n & 1, snr_db, carrier * t.s.fft, 200.0, 11u + (uint32_t)n, x, sent);
        const double back = -carrier * (t.s.fft / 2u) * 2.0 * 3.14159265358979323846; /* symbol 0 goes on ahead of itself, as on the air */
        for (int i = LEAD - 1; i >= LEAD - (int)t.s.fft / 2; i--) {
            const ar8030_ci16 *v = x[i + (int)t.s.fft / 2];
            for (int a = 0; a < 2; a++) x[i][a] = (ar8030_ci16){ (int16_t)lround(v[a].i * cos(back) - v[a].q * sin(back)), (int16_t)lround(v[a].i * sin(back) + v[a].q * cos(back)) };
        }
        static const int32_t w[2][2] = { { 14000, 0 }, { 0, 0 } };
        const uint32_t times = fpvos_burst_times(40000u);
        const ar8030_ci16 dc[2] = { { (int16_t)(-7 * (1 << times)), (int16_t)(3 * (1 << times)) }, { 0, 0 } };
        fpvos_burst_turns(t.step, w, t.s.symbol, times, turns);
        int left = 0;
        for (uint32_t k = 0u; k < FPVOS_WIDE_SYMS; k++) {
            const uint32_t from = 16u * fpvos_wide_window(&t, k) % t.s.wrap;
            const int first = LEAD + (int)lround(fpvos_wide_from(&t.s, from, (uint32_t)fmod(due, t.s.wrap)) / 16.0);
            assert(first >= 0 && first + (int)t.s.fft <= LEN);
            ar8030_burst_row(&tab, turns, dc, (const ar8030_ci16 (*)[2])x + first, row);
            ar8030_burst_symbol(&tab, &st, turns, (int)k, row);
            if (k == 14u || k == 26u) left += ar8030_burst_decode(&tab, &st, k == 26u, 6 * 4 * (int)t.s.m, head, packed);
        }
        const fpvos_wide_found f = fpvos_wide_look(&t, (const uint32_t *)st.num);
        const double e = remainder(t.at + t.at_q8 / 256.0 - due, t.s.wrap) / 16.0, c = (t.step / 4294967296.0 - carrier) * t.s.fft;
        if (n < 3 || n == 39) printf("%2u MHz burst %2d: %+.2f samples off, says %+.2f; carrier %+.4f tones off, says %+.4f; %d words wrong%s\n", mhz, n, e, -f.late / 16.0, c,
                                     -f.step / 4294967296.0 * t.s.fft, left, f.ours ? "" : ", not ours");
        if (n >= well) {
            assert(f.ours && !f.half);
            bad += left;
            late = fmax(late, fabs(e));
            off = fmax(off, fabs(c));
        }
        fpvos_wide_next(&t, &f);
        due = fmod(due + period, t.s.wrap);
    }
    printf("%2u MHz: from burst %d on at most %.2f samples and %.4f tones off, %d words wrong\n", mhz, well, late, off, bad);
    assert(late < 8.0 && off < 0.01 && bad == 0 && t.taken >= 40u - (uint32_t)well && t.missed == 0u);
    uint32_t frac;
    const uint32_t tx = fpvos_wide_reply(&t, 1000u, &frac);
    assert(fabs(remainder(tx + frac / 256.0 - 1000.0 - (t.at / 16.0) * 122880.0 / t.s.per_ms, FPVOS_SCHED_WRAP)) < 0.02);
    st.num[FPVOS_BURST_ALONG] = st.num[FPVOS_BURST_ALL] / 2; /* someone else's */
    assert(!fpvos_wide_look(&t, (const uint32_t *)st.num).ours);
}

int main(void) {
    const uint32_t mhz[4] = { 5u, 10u, 20u, 40u };
    fpvos_wide_shape s;
    assert(fpvos_wide_shape_of(30u, &s) != 0);
    for (int i = 0; i < 4; i++) test_time(mhz[i]);
    test_track(5u, 6, 14.0, 20.0, 0.02, 2);
    test_track(10u, 8, 20.0, -25.0, -0.02, 2);
    test_track(20u, 6, 16.0, 45.0, 0.03, 2);
    test_track(40u, 8, 20.0, -60.0, -0.03, 2);
    test_track(5u, 6, 14.0, -512.0 + 9.0, 0.02, 3); /* half a symbol early */
    test_track(10u, 8, 20.0, -512.0 - 12.0, -0.02, 3);
    test_track(20u, 8, 20.0, -1024.0 + 15.0, 0.03, 3);
    test_track(40u, 8, 20.0, -1024.0 - 20.0, -0.03, 3);
    puts("fpvos_wide_test: ok");
    return 0;
}
