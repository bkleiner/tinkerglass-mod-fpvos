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
#include <string.h>

#include "ar8030_burst.h"
#include "fpvos_wide.h"

enum { LEAD = 2048, LEN = LEAD + 27 * 2176 + 512 };
int burst_test_make(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                    ar8030_ci16 (*x)[2], uint8_t (*sent)[AR8030_LDPC_N]);

/* symbol 0 so many samples behind the window, by two antennas' worth of channel: it says how far */
static void test_aligned(uint32_t mhz) {
    static uint8_t u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD];
    static uint32_t row[2][1728], sym0[2][1728];
    fpvos_wide_shape s;
    assert(fpvos_wide_shape_of(mhz, &s) == 0);
    fpvos_burst_seq(u, v);
    const int half = 216 * (int)s.m, edge = (int)s.fft / 4;
    for (int which = 0; which < 2; which++) for (int t = 0; t < 2 * half; t++) {
        const int sign = fpvos_burst_sym0(u, v, (int)s.m, which ? 0 : 0x8c, t);
        sym0[which][t] = ((uint32_t)(sign * FPVOS_BURST_SYM0_RE) & 0xffffu) | (uint32_t)(sign * FPVOS_BURST_SYM0_IM) << 16;
    }
    for (int by = -edge + 24; by <= edge - 24; by += 8) {
        for (int t = 0; t < 2 * half; t++) {
            const int tone = t - half + (t >= half), sign = fpvos_burst_sym0(u, v, (int)s.m, 0x8c, t);
            const double turn = -2.0 * 3.14159265358979323846 * tone * by / s.fft + 0.7, size = 1400.0 * (1.0 + 0.4 * cos(tone * 0.01));
            const double re = sign * size * cos(turn) + rand() % 601 - 300, im = sign * size * sin(turn) + rand() % 601 - 300;
            row[0][t] = ((uint32_t)lround(re) & 0xffffu) | (uint32_t)lround(im) << 16;
            row[1][t] = ((uint32_t)(rand() % 2801 - 1400) & 0xffffu) | (uint32_t)(rand() % 2801 - 1400) << 16;
        }
        int32_t late = 9999;
        assert(fpvos_wide_aligned(row[0], sym0[0], &s, &late) && abs(late - by) <= 12);
        assert(!fpvos_wide_aligned(row[0], sym0[1], &s, &late) && !fpvos_wide_aligned(row[1], sym0[0], &s, &late));
    }
}

/* A burst of 5 MHz in the wide one's tones, by a channel with fades and with noise; the wide link's own ones, and noise, are not it */
static void test_only5(uint32_t mhz) {
    static uint32_t row[1728];
    fpvos_wide_shape s;
    assert(fpvos_wide_shape_of(mhz, &s) == 0);
    const int half = 216 * (int)s.m, in = mhz == 40u ? 108 : 216;
    for (int what = 0; what < 4; what++) for (int n = 0; n < 200; n++) {
        for (int t = 0; t < 2 * half; t++) {
            const int off = t < half ? half - t : t - half + 1, on = what == 0 ? off <= in : what == 1 ? t % 2 : what == 2;
            const double size = on ? 2000.0 * (1.0 + 0.5 * cos(t * 0.004 * (1 + n % 7) + n)) : 0.0, a = t * 2.399963 + n;
            row[t] = ((uint32_t)lround(size * cos(a) + rand() % 601 - 300) & 0xffffu) | (uint32_t)lround(size * sin(a) + rand() % 601 - 300) << 16;
        }
        assert(fpvos_wide_only5(row, &s) == (what == 0));
    }
    assert(fpvos_wide_shape_of(5u, &s) == 0 && !fpvos_wide_only5(row, &s));
}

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
    static uint8_t sent[2 * AR8030_BURST_WORDS][AR8030_LDPC_N], packed[FPVOS_BURST_PAIRS * 7 * 64];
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
        const fpvos_wide_found f = fpvos_wide_look(&t, (const uint32_t *)st.num, 0);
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
    assert(!fpvos_wide_look(&t, (const uint32_t *)st.num, 0).ours);
}

/* The air unit's carrier sways by `hz` either way, `often` times a second. `follows`: as the bridge does it (ap_fpvos.c), else one carrier for
 * the whole burst. Returns the words that came out wrong, all of them for a burst not taken for the air unit's. */
static int sways(uint32_t mhz, int mcs, double snr_db, double hz, double often, int follows) {
    static ar8030_burst_tables tab;
    static ar8030_burst_state st;
    static ar8030_ci16 x[LEN][2], row[AR8030_BURST_TONES];
    static uint8_t sent[2 * AR8030_BURST_WORDS][AR8030_LDPC_N], packed[FPVOS_BURST_PAIRS * 7 * 64];
    static uint32_t said[3 * AR8030_BURST_TONES];
    static const int32_t w[2][2] = { { 14000, 0 }, { 0, 0 } };
    const double pi = 3.14159265358979323846;
    fpvos_wide_track t;
    assert(fpvos_wide_shape_of(mhz, &t.s) == 0);
    if (tab.m != (int)t.s.m) assert(ar8030_burst_tables_make(&tab, (int)t.s.m) == 0);
    const double rate = 1000.0 * t.s.per_ms, carrier = -480062.5 / rate;
    const uint32_t times = fpvos_burst_times(40000u);
    const ar8030_ci16 dc[2] = { { (int16_t)(-7 * (1 << times)), (int16_t)(3 * (1 << times)) }, { 0, 0 } };
    int left = 0, twice = 0, others = 0, all = 0;
    double off = 0.0;
    fpvos_wide_start(&t, 16u * 100000u, (int32_t)llround(carrier * 4294967296.0));
    for (int n = 0; n < 24; n++) {
        uint32_t turns[FPVOS_BURST_TURN_WORDS], head[FPVOS_BURST_HEAD_WORDS];
        fpvos_sway sway;
        (void)burst_test_make(&tab, mcs, 0, snr_db, carrier * t.s.fft, 200.0, 77u + (uint32_t)n, x, sent);
        const double from = n * 0.005634; /* s */
        for (int i = 0; i < LEN; i++) {
            const double a = hz / often * (cos(2.0 * pi * often * from) - cos(2.0 * pi * often * (from + (i - LEAD) / rate))), c = cos(a), d = sin(a);
            const double re = x[i][0].i + 7.0, im = x[i][0].q - 3.0; /* the converter's offset stays where it is */
            x[i][0] = (ar8030_ci16){ (int16_t)lround(re * c - im * d - 7.0), (int16_t)lround(re * d + im * c + 3.0) };
        }
        int32_t turned = t.step;
        int swayed = 0, again = 0;
        all = 2 * 4 * (int)t.s.m;
        fpvos_burst_turns(turned, w, t.s.symbol, times, turns);
        fpvos_sway_begin(&sway, turned);
        for (uint32_t k = 0u, count; k < FPVOS_WIDE_SYMS; k += count) {
            count = k ? 4u : 3u;
            if (swayed && k) {
                turned = fpvos_sway_due(&sway, k, count);
                fpvos_burst_turns(turned, w, t.s.symbol, times, turns);
            }
            for (uint32_t i = k; i < k + count; i++) {
                sway.step[i] = turned;
                ar8030_burst_row(&tab, turns, dc, (const ar8030_ci16 (*)[2])x + LEAD + fpvos_wide_from(&t.s, 16u * fpvos_wide_window(&t, i) % t.s.wrap, t.at) / 16, row);
                ar8030_burst_symbol(&tab, &st, turns, (int)i, row);
                if (i == 14u || i == 26u) left += ar8030_burst_decode(&tab, &st, i == 26u, 6 * 4 * (int)t.s.m, head, packed);
            }
            if (swayed && k) fpvos_sway_heard(&sway, &t.s, (const uint32_t *)st.num, k, count);
            if (k || !follows) continue;
            for (uint32_t i = 0u; i < 3u; i++) memcpy(said + i * 432u * t.s.m, st.said[i], 432u * t.s.m * 4u);
            sway.points = 0u;
            swayed = fpvos_sway_head(&sway, &t.s, said);
            assert(swayed);
            const int32_t step = fpvos_sway_due(&sway, 0u, 3u);
            const double is = hz * sin(2.0 * pi * often * (from + 1.5 * t.s.symbol / rate));
            off = fmax(off, fabs((step / 4294967296.0 - carrier) * rate - is));
            if (!again && abs(step - turned) > 76695) {
                again = 1, twice++, count = 0u; /* from the header on once more */
                turned = step;
                fpvos_burst_turns(turned, w, t.s.symbol, times, turns);
            }
        }
        const fpvos_wide_found f = fpvos_wide_look(&t, (const uint32_t *)st.num, swayed ? &sway : 0);
        others += !f.ours;
        if (!follows) continue;
        assert(f.ours && !f.half && f.swayed);
    }
    printf("%2u MHz, carrier sways %4.0f Hz %3.0f times a second, %s: %d words wrong, %d bursts not taken, header at most %.0f Hz off, read twice in %d of 24 bursts\n", mhz, hz, often, follows ? "followed" : "not followed", left, others, off, twice);
    return left + others * all;
}

/* The clock goes on over a change of width: whole cycles at the new width from the reply the first burst would have had */
static void test_carry(void) {
    const uint32_t mhz[4] = { 5u, 10u, 20u, 40u };
    for (uint32_t n = 0u; n < 16u * 200u; n++) {
        const uint32_t from = mhz[n % 4u], to = mhz[n / 4u % 4u], now = (uint32_t)((uint64_t)n * 2654435761u % FPVOS_SCHED_WRAP);
        const uint32_t tx = (now + n * 211u) % FPVOS_SCHED_WRAP, frac0 = n & 255u, least = 491520u + n;
        fpvos_wide_shape s;
        assert(fpvos_wide_shape_of(to, &s) == 0);
        uint32_t frac = frac0;
        const uint32_t got = fpvos_wide_carry(from, to, tx, &frac, now, least), away = fpvos_sched_sub(got, now);
        assert(frac < 256u && got < FPVOS_SCHED_WRAP && away >= least && away <= least + s.period_q8 / 256u + 1u);
        const double first = tx + frac0 / 256.0 + 122.88 * 1400.0 * ((from == 40u) - (to == 40u)) + fpvos_wide_stops(from, to) * 12288u / 100u, cycles = (got + frac / 256.0 - first) / (s.period_q8 / 256.0);
        const double wraps = (got + frac / 256.0 - first + FPVOS_SCHED_WRAP) / (s.period_q8 / 256.0);
        assert(fabs(cycles - round(cycles)) < 1e-4 || fabs(wraps - round(wraps)) < 1e-4);
    }
}

/* The header that says it: enough of its tones turned round, and no other */
static void test_says(void) {
    static uint32_t row[2u * 1728u];
    const uint32_t mhz[3] = { 5u, 20u, 40u };
    for (int k = 0; k < 3; k++) {
        const uint16_t *at = k ? k_fpvos_says20 : k_fpvos_says5;
        const int n = k ? 32 : 6, spare = k ? 4 : 1;
        for (int turned = 0; turned <= n; turned++) {
            for (uint32_t i = 0u; i < 2u * 1728u; i++) row[i] = i % 3u ? 0x7fff8123u : 0x80000123u; /* the upper half has no say */
            for (int i = 0; i < n; i++) row[at[i] & 0x7fffu] = (at[i] >> 15 != 0) != (i < turned) ? 0xfedcu : 0x0123u;
            assert(fpvos_wide_says(mhz[k], row) == (turned >= n - spare));
        }
    }
    assert(!fpvos_wide_says(10u, row));
    int32_t at = 0;
    for (uint32_t i = 0u; i < 10u; i++) {
        at += fpvos_wide_aside(i);
        assert(at == (i & 1u ? -1 : 1) * (int32_t)(i / 2u + 1u));
    }
    for (int deg = 0; deg < 90; deg += 5) { /* bits along an axis so many degrees off, and half a symbol early, anywhere */
        for (uint32_t i = 0u; i < 1728u; i++) {
            const double a = deg * 3.14159265358979323846 / 180.0 + (i * 7u % 5u < 2u ? 3.14159265358979323846 : 0.0), b = i * 2.399963;
            row[i] = ((uint32_t)lround(9000.0 * cos(a)) & 0xffffu) | (uint32_t)lround(9000.0 * sin(a)) << 16;
            row[1728u + i] = ((uint32_t)lround(9000.0 * cos(b)) & 0xffffu) | (uint32_t)lround(9000.0 * sin(b)) << 16;
        }
        assert(deg > 25 || !fpvos_wide_half(row, deg % 2 ? 1u : 4u));
    }
    assert(fpvos_wide_half(row + 1728, 4u) && fpvos_wide_half(row + 1728, 1u));
}

/* What the bridge puts into the DSP's job, and where the channel follows the pilots: at 20 and 40 MHz */
static void test_follows(void) {
    assert(fpvos_burst_windows(15u, 4u) == (15u | 4u << 8));
    assert(fpvos_burst_follows(20u) && fpvos_burst_follows(40u) && !fpvos_burst_follows(10u) && !fpvos_burst_follows(5u));
}

/* A burst at 40 MHz with four antennas, as the bridge does it: jobs of two pairs, 12 us a pair and 17.6 a pass, `want` passes a pair (12 or more:
 * it stays wrong). Returns how many us before the next burst it is done */
static double share(uint32_t pairs, const int want[2], int symbols, int fails[2], int passes[2]) {
    double t = 27 * 48.6 + 150.0;
    for (int h = 0; h < 2; h++) {
        if (h) t += symbols;
        fails[h] = passes[h] = 0;
        for (uint32_t p = 0u; p < pairs; p += 2u) {
            int32_t left = (int32_t)(4234.0 - t) - 150;
            if (!h) left = fpvos_wide_first(left, 830, pairs, 12, 20);
            int n = (int)fpvos_wide_passes(left, pairs - p, 12u * pairs, 12, 20);
            for (int i = 0; i < 2; i++) {
                const int got = want[h] < n ? (want[h] < 12 ? want[h] : 12) : n < 12 ? n : 12;
                n -= got;
                passes[h] += got;
                fails[h] += got < want[h] || want[h] >= 12;
                t += 12.0 + 17.6 * got;
            }
        }
    }
    return 4234.0 - t;
}
static void test_share(void) {
    int fails[2], passes[2];
    for (int symbols = 700; symbols <= 1000; symbols += 100) {
        for (int first = 0; first <= 20; first++) for (int second = 0; second <= 20; second++) {
            assert(share(16u, (const int[2]){ first, second }, symbols, fails, passes) > 100.0); /* never late, whatever they take */
            if (first <= 3) assert(!fails[0]);
            if (second <= 1 && symbols <= 800) assert(!fails[1]); /* also after a first half that cannot be saved */
            if (first <= 1 && second <= 3) assert(!fails[1]);
            assert(share(24u, (const int[2]){ first, second }, symbols, fails, passes) > 100.0); /* MCS 10 */
            if (first <= 1) assert(!fails[0]);
            if (second == 0 || (second == 1 && symbols <= 800)) assert(!fails[1]);
        }
    }
    assert(share(16u, (const int[2]){ 99, 1 }, 830, fails, passes) > 100.0 && fails[0] == 16 && !fails[1] && passes[0] > 50 && passes[0] < 70);
    assert(fpvos_wide_passes(-500, 16u, 192u, 12, 20) == 0u && fpvos_wide_passes(100000, 16u, 192u, 12, 20) == 192u);
}

int main(void) {
    test_share();
    test_only5(10u);
    test_only5(20u);
    test_only5(40u);
    test_follows();
    test_carry();
    test_says();
    const uint32_t mhz[4] = { 5u, 10u, 20u, 40u };
    fpvos_wide_shape s;
    assert(fpvos_wide_shape_of(30u, &s) != 0);
    for (int i = 0; i < 4; i++) test_time(mhz[i]);
    for (int i = 1; i < 4; i++) test_aligned(mhz[i]);
    test_track(5u, 6, 14.0, 20.0, 0.02, 2);
    test_track(10u, 8, 20.0, -25.0, -0.02, 2);
    test_track(20u, 6, 16.0, 45.0, 0.03, 2);
    test_track(40u, 8, 20.0, -60.0, -0.03, 2);
    test_track(5u, 6, 14.0, -512.0 + 9.0, 0.02, 3); /* half a symbol early */
    test_track(10u, 8, 20.0, -512.0 - 12.0, -0.02, 3);
    test_track(20u, 8, 20.0, -1024.0 + 15.0, 0.03, 3);
    test_track(40u, 8, 20.0, -1024.0 - 20.0, -0.03, 3);
    /* Whole turns of the pilots off, 0.157 tones each. With two of them and half a symbol early nothing could be read, and it stayed so
     * (flight of 2026-12-25) */
    for (int side = -1; side <= 1; side += 2) {
        test_track(5u, 6, 14.0, 9.0, side * 0.157, 2);
        test_track(10u, 8, 20.0, -512.0, side * 0.314, 3);
        test_track(20u, 3, 16.0, 0.0, side * 0.12, 2);
        test_track(20u, 8, 20.0, 0.0, side * 0.314, 3);
        test_track(20u, 3, 16.0, -1024.0, side * 0.314, 3);
        test_track(20u, -1, 10.0, -1024.0, side * 0.314, 3);
        test_track(40u, 8, 20.0, -1024.0, side * 0.314, 3);
        test_track(20u, 3, 16.0, 0.0, side * 0.09 + 0.157, 3); /* half a turn off no burst is known: what a search tries next */
        test_track(20u, 3, 16.0, 0.0, side * 0.09 - 0.157, 3);
    }
    for (int i = 0; i < 4; i++) {
        assert(fpvos_wide_shape_of(mhz[i], &s) == 0);
        const int32_t turn = fpvos_wide_turn(&s);
        assert(fabs(turn / 4294967296.0 * s.fft - 0.15686) < 1e-4);
        for (int by = -29; by <= 29; by++) { /* tenths of a turn */
            const int32_t good = 184000000, step = good + by * (turn / 10);
            assert(fpvos_wide_near(&s, good, step) == step && fpvos_wide_near(&s, good, step + 6 * turn) == step && fpvos_wide_near(&s, good, step - 6 * turn) == step);
        }
        for (uint32_t n = 0u; n < 12u; n++) assert(fpvos_wide_try(&s, -77, n) == -77 + (n % 4u == 2u ? turn : n % 4u == 3u ? -turn : 0));
    }
    assert(sways(20u, 6, 25.0, 1000.0, 250.0, 0) > 0 && sways(20u, 6, 25.0, 1000.0, 250.0, 1) == 0);
    assert(sways(20u, 8, 25.0, 1600.0, 250.0, 0) > 400 && sways(20u, 8, 25.0, 1600.0, 250.0, 1) == 0);
    assert(sways(20u, 6, 25.0, 1600.0, 400.0, 1) == 0);
    assert(sways(10u, 6, 25.0, 1000.0, 250.0, 1) == 0 && sways(40u, 8, 25.0, 1600.0, 250.0, 1) == 0);
    assert(sways(20u, 6, 13.0, 0.0, 250.0, 0) == 0 && sways(20u, 6, 13.0, 0.0, 250.0, 1) == 0); /* and it does no harm */
    puts("fpvos_wide_test: ok");
    return 0;
}
