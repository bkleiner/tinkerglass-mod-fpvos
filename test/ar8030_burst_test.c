/*
 * ar8030_burst_test.c — bursts of two or four antennas' samples, made here, through the burst DSP image's C model. The image's own
 * check (dsp/ceva/build_fpvos_burst.py) takes its bursts from here too.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_burst.h"
#include "ar8030_rx_wide.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846

enum { L = AR8030_LDPC_N, Z = AR8030_LDPC_Z, LEAD = 2048, LEN = LEAD + 27 * 2176 + 512, WORDS = AR8030_BURST_WORDS, PACKED = FPVOS_BURST_PAIRS * 7 * 64 };

static uint32_t g_seed = 1u;
static uint32_t rnd(void) {
    g_seed ^= g_seed << 13;
    g_seed ^= g_seed >> 17;
    g_seed ^= g_seed << 5;
    return g_seed;
}
static float noise(void) {
    float sum = -6.0f;
    for (int i = 0; i < 12; i++) sum += (float)(rnd() / 4294967296.0);
    return sum;
}

/* Parity bits: the first of its columns by the sum of all rows, the others one row after the other */
static void encode(ar8030_ldpc_rate rate, uint8_t *word) {
    const int checks = ar8030_ldpc_checks(rate), rows = checks / Z, k = L - checks;
    uint8_t sum[AR8030_LDPC_CHECKS], unit[AR8030_LDPC_CHECKS], one[L] = { 0 };
    memset(word + k, 0, (size_t)checks);
    (void)ar8030_ldpc_syndrome_at(rate, word, NULL, sum);
    one[k] = 1u;
    (void)ar8030_ldpc_syndrome_at(rate, one, NULL, unit);
    int left = -1; /* the turn that does not cancel */
    for (int i = 0; i < Z; i++) {
        int odd = 0;
        for (int r = 0; r < rows; r++) odd ^= unit[r * Z + i];
        if (odd) left = i;
    }
    assert(left >= 0);
    for (int i = 0; i < Z; i++) for (int r = 0; r < rows; r++) word[k + (i - left + Z) % Z] ^= sum[r * Z + i];
    (void)ar8030_ldpc_syndrome_at(rate, word, NULL, sum);
    for (int r = 0; r + 1 < rows; r++) {
        for (int i = 0; i < Z; i++) word[k + (r + 1) * Z + i] = sum[r * Z + i] ^ (r ? word[k + r * Z + i] : 0u);
    }
    assert(ar8030_ldpc_syndrome_at(rate, word, NULL, NULL) == 0);
}

static int rate_of(int mcs) {
    int r = 0;
    while (ar8030_rates_wide[r] != mcs) r++;
    return r + 1;
}
static ar8030_ldpc_rate code_of(int mcs) { return mcs == 10 ? AR8030_LDPC_R23 : mcs == 5 || mcs == 8 ? AR8030_LDPC_R34 : AR8030_LDPC_R12; }

/* A burst as it is sent, from sample LEAD on; `echo`: through a channel with an echo of 6 samples. `sent`: its code words' data bits, a
 * byte a bit, half by half. `which`: symbol 0. Returns the samples. */
int burst_test_air(const ar8030_burst_tables *t, int mcs, int which, int echo, uint32_t seed, ar8030_cf *air, uint8_t (*sent)[L]);
int burst_test_air(const ar8030_burst_tables *t, int mcs, int which, int echo, uint32_t seed, ar8030_cf *air, uint8_t (*sent)[L]) {
    static ar8030_cf bins[2048];
    static float point[24][AR8030_BURST_TONES][2];
    static uint8_t is_data[24][AR8030_BURST_TONES], high[24][AR8030_BURST_TONES][2];
    const int n = t->tones, fft = t->fft, cp = fft / 16, rate_no = rate_of(mcs), pairs = (int)fpvos_burst_pairs((uint32_t)rate_no, (uint32_t)t->m), r = rate_no - 1, len = LEAD + 27 * t->symbol + 512;
    const ar8030_ldpc_rate rate = code_of(mcs);
    const int data = L - ar8030_ldpc_checks(rate);
    int turn[AR8030_LDPC_COLS];
    g_seed = seed;
    ar8030_ldpc_turns(rate, turn);
    memset(is_data, 0, sizeof is_data);
    memset(high, 0, sizeof high);
    for (int d = 0; d < 24; d++) for (int i = 0; i < n; i++) point[d][i][0] = point[d][i][1] = 1.0f;
    for (int half = 0; half < 2; half++) {
        for (int w = 0; w < 2 * pairs; w++) {
            uint8_t *word = sent[half * 2 * pairs + w];
            for (int i = 0; i < data; i++) word[i] = (uint8_t)(rnd() >> 31);
            encode(rate, word);
            for (int i = 0; i < L; i++) {
              for (int again = 0; again <= (mcs == -1); again++) {
                const int at = ar8030_burst_cell(t, rate_no, w % pairs, again, i), bit = i / Z * Z + (i % Z + turn[i / Z]) % Z;
                const int plane = at / (12 * n), d = half * 12 + (at / n + (w < pairs ? 0 : 6)) % 12, tone = at % n, a = plane % 2;
                const int up = word[bit] ^ (bit >= data); /* the soft value is above 0 */
                is_data[d][tone] = mcs > 0;
                if (mcs == 3 || mcs == 5) point[d][tone][a] = 1.0f / sqrtf(2.0f);
                if (plane < 2) point[d][tone][a] *= (up ^ t->turned[d][tone] ^ (a == 0 && d % 2 == 0)) ? 1.0f : -1.0f;
                else if (mcs == 10) high[d][tone][a] |= (uint8_t)(up << (plane / 2 - 1)); /* 1: over 4; 2: more than 2 away from that */
                else point[d][tone][a] *= (up ? 3.0f : 1.0f) / sqrtf(10.0f);
              }
            }
        }
    }
    static const float k_size6[4] = { 3.0f, 5.0f, 1.0f, 7.0f };
    for (int d = 0; mcs == 10 && d < 24; d++) for (int i = 0; i < n; i++) for (int a = 0; a < 2; a++) point[d][i][a] *= k_size6[high[d][i][a]] / sqrtf(42.0f);
    memset(air, 0, (size_t)len * sizeof *air);
    for (int s = 0; s < 27; s++) {
        memset(bins, 0, sizeof bins);
        for (int i = 0; i < n; i++) {
            ar8030_cf *to = &bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1];
            if (s == 0) *to = (ar8030_cf){ (float)t->sym0[which][i] * 1.25f, (float)t->sym0[which][i] * 0.83f };
            else if (s < 3) to->re = rnd() >> 31 ? 1.0f : -1.0f;
            else *to = (ar8030_cf){ point[s - 3][i][0], is_data[s - 3][i] ? point[s - 3][i][1] : 0.0f };
        }
        if (s >= 3) {
            for (int j = 0; j < 24 * t->m; j++) {
                const int i = t->pilots[s - 3][j];
                assert(!is_data[s - 3][i]);
                bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1] = (ar8030_cf){ t->signs[s - 3][j], 0.0f };
            }
        }
        for (int m = 0; m < t->marks; m++) {
            const int i = t->mark[m].at % n;
            if (s == 1 + t->mark[m].at / n) bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1].re = t->mark[m].positive >> r & 1 ? 1.0f : -1.0f;
        }
        for (int k = 0; (s == 1 || s == 2) && k < fft; k++) bins[k] = (ar8030_cf){ bins[k].re * 0.8327f, bins[k].re * 0.5537f }; /* as symbol 0 */
        for (int k = 0; echo && k < fft; k++) {
            const double a = 2.0 * PI_D * (k < fft / 2 ? k : k - fft) / (double)fft;
            const ar8030_cf h = { (float)(1.0 + 0.4 * cos(6.0 * a + 1.0)), (float)(-0.4 * sin(6.0 * a + 1.0)) }, v = bins[k];
            bins[k] = (ar8030_cf){ v.re * h.re - v.im * h.im, v.re * h.im + v.im * h.re };
        }
        ar8030_ifft(bins, fft);
        for (int i = 0; i < t->symbol; i++) air[LEAD + s * t->symbol + i] = bins[(i + fft - cp) % fft];
    }
    return len;
}

/* How the antennas differ: the signal's size and phase, and the offset */
static const double k_size[FPVOS_BURST_ANTS_MOST] = { 1.0, 0.7, 0.9, 0.5 }, k_phase[FPVOS_BURST_ANTS_MOST] = { 0.7, 2.1, -1.3, 2.9 };
static const double k_off[FPVOS_BURST_ANTS_MOST][2] = { { -7.0, 3.0 }, { 11.0, -5.0 }, { 4.0, -9.0 }, { -6.0, 8.0 } };

/* The same as 12-bit samples of `ants` antennas, `loud` in the mean on antenna 0 (0.7, 0.9 and 0.5 times that on the others), the noise
 * `snr_db` below that on each. Antenna a's sample i is x[a][i * stride]. */
int burst_test_make_n(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                      ar8030_ci16 *const *x, int ants, int stride, uint8_t (*sent)[L]);
int burst_test_make_n(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                      ar8030_ci16 *const *x, int ants, int stride, uint8_t (*sent)[L]) {
    static ar8030_cf air[LEN];
    const int n = t->tones, fft = t->fft, len = burst_test_air(t, mcs, which, 1, seed, air, sent);
    double power = 0.0;
    for (int i = LEAD; i < LEAD + 27 * t->symbol; i++) power += air[i].re * air[i].re + air[i].im * air[i].im;
    const double size = loud / sqrt(power / (27.0 * t->symbol)), hiss = loud * pow(10.0, -snr_db / 20.0) * sqrt((double)fft / n / 2.0);
    for (int i = 0; i < len; i++) {
        for (int a = 0; a < ants; a++) {
            const double turned = 2.0 * PI_D * carrier * i / fft + k_phase[a], c = cos(turned) * size * k_size[a], d = sin(turned) * size * k_size[a];
            const double re = air[i].re * c - air[i].im * d + hiss * noise() + k_off[a][0], im = air[i].re * d + air[i].im * c + hiss * noise() + k_off[a][1];
            x[a][i * stride].i = (int16_t)lround(re > 2047.0 ? 2047.0 : re < -2048.0 ? -2048.0 : re);
            x[a][i * stride].q = (int16_t)lround(im > 2047.0 ? 2047.0 : im < -2048.0 ? -2048.0 : im);
        }
    }
    return len;
}

/* Two antennas, one sample after the other, as the ring has them */
int burst_test_make(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                    ar8030_ci16 (*x)[2], uint8_t (*sent)[L]);
int burst_test_make(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                    ar8030_ci16 (*x)[2], uint8_t (*sent)[L]) {
    ar8030_ci16 *const each[2] = { &x[0][0], &x[0][1] };
    return burst_test_make_n(t, mcs, which, snr_db, carrier, loud, seed, each, 2, 2, sent);
}

/* What the bridge tells the DSP for such a burst. The offsets are burst_test_make()'s. */
void burst_test_turns(double carrier, double loud, const int32_t w[2][2], int symbol, uint32_t *turns, ar8030_ci16 dc[2]);
void burst_test_turns_n(double carrier, double loud, const int32_t w[][2], int ants, int symbol, uint32_t *turns, ar8030_ci16 *dc);
void burst_test_turns_n(double carrier, double loud, const int32_t w[][2], int ants, int symbol, uint32_t *turns, ar8030_ci16 *dc) {
    const int one = 1 << fpvos_burst_times((uint32_t)(loud * loud));
    fpvos_burst_turns_n((int32_t)llround(carrier * 4294967296.0), w, (uint32_t)ants, (uint32_t)symbol, fpvos_burst_times((uint32_t)(loud * loud)), turns);
    for (int a = 0; a < ants; a++) dc[a] = (ar8030_ci16){ (int16_t)(k_off[a][0] * one), (int16_t)(k_off[a][1] * one) };
}
void burst_test_turns(double carrier, double loud, const int32_t w[2][2], int symbol, uint32_t *turns, ar8030_ci16 dc[2]) {
    burst_test_turns_n(carrier, loud, w, 2, symbol, turns, dc);
}

/* What the bridge tells the DSP of a transmitter so squashed (2^12 is 1), for bursts as above whose weights come to `weight` */
void burst_test_bend(int mhz, double loud, double weight, int squashed, uint32_t *to);
void burst_test_bend(int mhz, double loud, double weight, int squashed, uint32_t *to) {
    fpvos_wide_shape s;
    fpvos_bend b;
    memset(&b, 0, sizeof b);
    assert(fpvos_wide_shape_of((uint32_t)mhz, &s) == 0);
    fpvos_bend_width(&b, &s);
    b.sizes = 8u;
    b.squashed = squashed;
    const double v = loud * weight * (1 << fpvos_burst_times((uint32_t)(loud * loud)));
    memset(to, 0, 4 * FPVOS_BEND_WORDS);
    fpvos_bend_due(&b, (uint32_t)(v * v / 32768.0 * 64.0), to);
}

/* A burst with a reflection of `size`, 6 samples late, that turns once in it against the direct path: the header's channel does not last.
 * 0: none. In data symbol `gone` (< 0: none) there is hardly a signal. On antenna 0 alone; the carrier is right, its size is 300. */
int burst_test_moving(const ar8030_burst_tables *t, int mcs, double size, double snr_db, int gone, uint32_t seed, ar8030_ci16 (*x)[2], uint8_t (*sent)[L]) {
    static ar8030_cf air[LEN];
    const int len = burst_test_air(t, mcs, 0, 0, seed, air, sent);
    double power = 0.0;
    for (int i = LEAD; i < LEAD + 27 * t->symbol; i++) power += air[i].re * air[i].re + air[i].im * air[i].im;
    const double loud = 300.0, by = loud / sqrt(power / (27.0 * t->symbol)), hiss = loud * pow(10.0, -snr_db / 20.0) * sqrt((double)t->fft / t->tones / 2.0);
    for (int i = 0; i < len; i++) {
        const double a = 2.0 * PI_D * i / (27.0 * t->symbol), c = size * cos(a), d = size * sin(a), z = i >= LEAD && (i - LEAD) / t->symbol == 3 + gone ? by / 20.0 : by;
        const ar8030_cf e = i >= 6 ? air[i - 6] : (ar8030_cf){ 0.0f, 0.0f };
        x[i][0].i = (int16_t)lround((air[i].re + e.re * c - e.im * d) * z + hiss * noise() - 7.0);
        x[i][0].q = (int16_t)lround((air[i].im + e.re * d + e.im * c) * z + hiss * noise() + 3.0);
        x[i][1] = (ar8030_ci16){ 11, -5 };
    }
    return len;
}

#ifndef FPVOS_BURST_LIB
static ar8030_burst_tables g_tab;

static void test_tables(void) {
    static uint16_t map[8 * L];
    static ar8030_words_tab w;
    static int8_t same[FPVOS_BURST_TONES];
    assert(ar8030_burst_tables_make(&g_tab, 3) == -1 && ar8030_burst_tables_make(&g_tab, 1) == 0);
    for (int r = 0; r < 2; r++) { /* at 5 MHz as the other image has them */
        assert(ar8030_interleaver(r ? 8 : 6, map) == 8 && ar8030_words_table(&w, map, 8, r ? AR8030_LDPC_R34 : AR8030_LDPC_R12, 4) == 0);
        for (int p = 0; p < 4; p++) for (int i = 0; i < L; i++) {
            const uint32_t at = w.idx[p * AR8030_PAIR_IDX + i / 32 * 16 + i % 16] >> (i % 32 / 16 * 16) & 0xffffu;
            assert(ar8030_burst_cell(&g_tab, r + 1, p, 0, i) == (int)at);
        }
    }
    int used = 0, differ = 0; /* either symbol 0 has every other tone, half of them with other signs */
    for (int i = 0; i < FPVOS_BURST_TONES; i++) same[i] = g_tab.sym0[0][i] == g_tab.sym0[1][i], used += g_tab.sym0[0][i] != 0, differ += !same[i];
    assert(used == 216 && differ > 80 && differ < 136);
}

/* Symbol 0 as it was received from an air unit whose address bytes give 0x8c, with a link and without: a bit a tone, 1: positive */
static void test_sym0(void) {
    static const uint8_t k_heard[2][27] = {
        { 0x5f, 0xff, 0x89, 0x85, 0x10, 0x90, 0x17, 0x94, 0x23, 0x72, 0xc8, 0xa2, 0xaa, 0x80, 0x2b, 0xc6, 0x42, 0x62, 0x39, 0xc5, 0xb1, 0xc6, 0x95, 0x74, 0x9d, 0x65, 0x38 },
        { 0x38, 0x45, 0x65, 0x05, 0x22, 0x8c, 0x39, 0x82, 0x7b, 0x36, 0xb9, 0x6d, 0xfa, 0x69, 0x17, 0xd6, 0xcf, 0x9f, 0x6e, 0xfa, 0x6b, 0x3b, 0xd0, 0x7b, 0xc2, 0xae, 0x00 },
    };
    static uint8_t u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD];
    static uint32_t row[AR8030_BURST_TONES];
    fpvos_burst_seq(u, v);
    for (int w = 0; w < 2; w++) {
        int n = 0;
        for (int t = 0; t < FPVOS_BURST_TONES; t++) {
            const int sign = fpvos_burst_sym0(u, v, 1, w ? 0 : 0x8c, t);
            if (sign) assert(sign == (k_heard[w][n / 8] >> n % 8 & 1 ? 1 : -1)), n++;
        }
        assert(n == 216);
    }
    for (int m = 1; m <= 4; m *= 2) { /* the row for the image: where the one it was built with is not alike */
        assert(ar8030_burst_tables_make(&g_tab, m) == 0);
        for (int id = 0; id < 256; id++) {
            int same = 0;
            assert(ar8030_burst_sym0_row(m, (uint8_t)id, row) == m * FPVOS_BURST_TONES);
            for (int t = 0; t < m * FPVOS_BURST_TONES; t++) {
                const int s = g_tab.sym0[id == 0][t], as_built = (int16_t)(row[t] & 0xffffu) == s * FPVOS_BURST_SYM0_RE && (int16_t)(row[t] >> 16) == s * FPVOS_BURST_SYM0_IM;
                assert(!(row[t] & 0xffffu) == !s);
                same += s && as_built;
            }
            if (id == 0 || id == FPVOS_BURST_ID_BUILT) assert(same == 216 * m);
            else assert(same < 216 * m * 7 / 10);
        }
    }
}

/* `lost`: this data symbol is not there */
static void test_burst(int m, int mcs, int which, double snr_db, double carrier, double loud, int lost) {
    static ar8030_ci16 x[LEN][2], row[AR8030_BURST_TONES];
    static uint8_t sent[2 * WORDS][L], packed[PACKED], bits[WORDS * L];
    static ar8030_burst_state st;
    uint32_t turns[FPVOS_BURST_TURN_WORDS], head[FPVOS_BURST_HEAD_WORDS];
    if (g_tab.m != m) assert(ar8030_burst_tables_make(&g_tab, m) == 0);
    (void)burst_test_make(&g_tab, mcs, which, snr_db, carrier, loud, 7u + (uint32_t)m, x, sent);
    if (lost) memset(x + LEAD + (3 + lost) * g_tab.symbol, 0, (size_t)g_tab.symbol * sizeof *x);
    const int32_t w[2][2] = { { 11000, 0 }, { (int32_t)(5300 * cos(1.4)), (int32_t)(-5300 * sin(1.4)) } };
    ar8030_ci16 dc[2];
    burst_test_turns(carrier / g_tab.fft, loud, w, g_tab.symbol, turns, dc);
    st.signs = !which && snr_db > 20.0; /* it finds the other one by itself */
    for (int k = 0; k < 27; k++) {
        ar8030_burst_row(&g_tab, turns, dc, (const ar8030_ci16 (*)[2])x + LEAD + 8 + g_tab.fft / 32 + k * g_tab.symbol, row);
        ar8030_burst_symbol(&g_tab, &st, turns, k, row);
        if (k == 2) assert(st.num[FPVOS_BURST_RATE] == rate_of(mcs) && st.num[FPVOS_BURST_SIGNS] == which);
        if (k != 14 && k != 26) continue;
        const int half = k == 26, pairs = (int)fpvos_burst_pairs((uint32_t)rate_of(mcs), (uint32_t)m), data = L - ar8030_ldpc_checks(code_of(mcs));
        const int left = ar8030_burst_decode(&g_tab, &st, half, 12 * pairs, head, packed);
        int passes = 0;
        ar8030_words_bits(packed, code_of(mcs), pairs, bits);
        for (int p = 0; p < pairs; p++) passes += (int)fpvos_burst_took(head[FPVOS_BURST_H_FAILS + p]);
        printf("m %d, MCS %d, %.0f dB, half %d: %d words wrong, %d passes\n", m, mcs, snr_db, half, left, passes);
        assert(left == 0 && head[0] == (uint32_t)rate_of(mcs) && head[1] == (uint32_t)half && head[2] == (uint32_t)pairs);
        for (int v = 0; v < 2 * pairs; v++) assert(memcmp(bits + v * data, sent[half * 2 * pairs + v], (size_t)data) == 0);
    }
}

/* Four antennas, each in a ring of its own, at a noise that one of them alone cannot be read through. Returns the words left wrong with
 * the weights `w`. */
static int four(int m, int mcs, double snr_db, double carrier, const int32_t w[FPVOS_BURST_ANTS_MOST][2]) {
    static ar8030_ci16 x[FPVOS_BURST_ANTS_MOST][LEN], row[AR8030_BURST_TONES];
    static uint8_t sent[2 * WORDS][L], packed[PACKED], bits[WORDS * L];
    static ar8030_burst_state st;
    ar8030_ci16 *const to[FPVOS_BURST_ANTS_MOST] = { x[0], x[1], x[2], x[3] };
    const ar8030_ci16 *from[FPVOS_BURST_ANTS_MOST];
    uint32_t turns[FPVOS_BURST_TURN_WORDS4], head[FPVOS_BURST_HEAD_WORDS];
    ar8030_ci16 dc[FPVOS_BURST_ANTS_MOST];
    int wrong = 0;
    if (g_tab.m != m) assert(ar8030_burst_tables_make(&g_tab, m) == 0);
    (void)burst_test_make_n(&g_tab, mcs, 0, snr_db, carrier, 300.0, 21u + (uint32_t)m, to, FPVOS_BURST_ANTS_MOST, 1, sent);
    burst_test_turns_n(carrier / g_tab.fft, 300.0, w, FPVOS_BURST_ANTS_MOST, g_tab.symbol, turns, dc);
    memset(&st, 0, sizeof st);
    st.signs = 1;
    for (int k = 0; k < 27; k++) {
        for (int a = 0; a < FPVOS_BURST_ANTS_MOST; a++) from[a] = x[a] + LEAD + 8 + g_tab.fft / 32 + k * g_tab.symbol;
        ar8030_burst_row_n(&g_tab, turns, dc, from, FPVOS_BURST_ANTS_MOST, 1, row);
        ar8030_burst_symbol(&g_tab, &st, turns, k, row);
        if (k != 14 && k != 26) continue;
        const int half = k == 26, pairs = (int)fpvos_burst_pairs((uint32_t)rate_of(mcs), (uint32_t)m), data = L - ar8030_ldpc_checks(code_of(mcs));
        const int left = ar8030_burst_decode(&g_tab, &st, half, 12 * pairs, head, packed);
        wrong += left;
        if (left) continue;
        ar8030_words_bits(packed, code_of(mcs), pairs, bits);
        for (int v = 0; v < 2 * pairs; v++) assert(memcmp(bits + v * data, sent[half * 2 * pairs + v], (size_t)data) == 0);
    }
    return wrong;
}

static void test_four(void) {
    static const struct { int m, mcs; double snr_db, carrier; } k[] = { { 2, 6, 6.0, 1.2 }, { 4, 6, 6.0, -22.6 }, { 4, 8, 9.0, -44.4 }, { 4, 10, 12.0, -22.6 } };
    int32_t all[FPVOS_BURST_ANTS_MOST][2], one[FPVOS_BURST_ANTS_MOST][2] = { { 16384, 0 } };
    double sum = 0.0;
    for (int a = 0; a < FPVOS_BURST_ANTS_MOST; a++) sum += k_size[a];
    for (int a = 0; a < FPVOS_BURST_ANTS_MOST; a++) { /* each by its size, all turned to antenna 0's phase */
        const double size = 16384.0 * k_size[a] / sum, by = k_phase[0] - k_phase[a];
        all[a][0] = (int32_t)lround(size * cos(by)), all[a][1] = (int32_t)lround(size * sin(by));
    }
    for (unsigned i = 0; i < sizeof k / sizeof *k; i++) {
        const int alone = four(k[i].m, k[i].mcs, k[i].snr_db, k[i].carrier, (const int32_t (*)[2])one), together = four(k[i].m, k[i].mcs, k[i].snr_db, k[i].carrier, (const int32_t (*)[2])all);
        printf("m %d, MCS %d, %.0f dB: %d words wrong with antenna 0 alone, %d with all four\n", k[i].m, k[i].mcs, k[i].snr_db, alone, together);
        assert(alone > 0 && together == 0);
    }
}

/* The reference receiver reads the same */
static void test_reference(int m, int mcs) {
    static ar8030_ci16 x[LEN][2];
    static ar8030_cf y[LEN];
    static uint8_t sent[2 * WORDS][L], white[WORDS * L];
    static ar8030_burst_wide b;
    if (g_tab.m != m) assert(ar8030_burst_tables_make(&g_tab, m) == 0);
    const int n = burst_test_make(&g_tab, mcs, 0, 25.0, 0.3, 500.0, 3u, x, sent), words = 2 * (int)fpvos_burst_pairs((uint32_t)rate_of(mcs), (uint32_t)m), data = L - ar8030_ldpc_checks(code_of(mcs));
    for (int i = 0; i < n; i++) y[i] = (ar8030_cf){ x[i][0].i + 7.0f, x[i][0].q - 3.0f };
    assert(ar8030_receive_wide(5 * m, y, n, LEAD + 60, 200, 0, &b) == 0 && b.mcs == mcs && b.words == words);
    ar8030_data_scrambler(white, (size_t)(words * data));
    for (int h = 0; h < 2; h++) for (int i = 0; i < words * data; i++) {
        assert((b.data[h][i / 8] >> (7 - i % 8) & 1) == (sent[h * words + i / data][i % data] ^ white[i]));
    }
}

/* Returns the words left wrong */
static int moving(int m, int mcs, double size, double snr_db, int follow) {
    static ar8030_ci16 x[LEN][2], row[AR8030_BURST_TONES];
    static uint8_t sent[2 * WORDS][L], packed[PACKED];
    static ar8030_burst_state st;
    uint32_t turns[FPVOS_BURST_TURN_WORDS], head[FPVOS_BURST_HEAD_WORDS];
    if (g_tab.m != m) assert(ar8030_burst_tables_make(&g_tab, m) == 0);
    burst_test_moving(&g_tab, mcs, size, snr_db, -9, 11u, x, sent);
    const int32_t w[2][2] = { { 16384, 0 }, { 0, 0 } };
    ar8030_ci16 dc[2];
    int left = 0;
    burst_test_turns(0.0, 300.0, w, g_tab.symbol, turns, dc);
    memset(&st, 0, sizeof st);
    st.follow = follow;
    for (int k = 0; k < 27; k++) {
        ar8030_burst_row(&g_tab, turns, dc, (const ar8030_ci16 (*)[2])x + LEAD + 8 + g_tab.fft / 32 + k * g_tab.symbol, row);
        ar8030_burst_symbol(&g_tab, &st, turns, k, row);
        if (k == 14 || k == 26) left += ar8030_burst_decode(&g_tab, &st, k == 26, 24 * m, head, packed);
    }
    return left;
}

static void test_follow(void) {
    static const struct { int m, mcs; double size, snr_db; int lost; } k[] = {
        { 1, 8, 0.5, 30.0, 0 }, { 2, 8, 0.5, 30.0, 1 }, { 4, 6, 0.5, 30.0, 1 }, { 4, 8, 0.5, 30.0, 1 }, { 4, 10, 0.4, 32.0, 1 }, /* `lost`: without following */
        { 1, 8, 0.0, 13.0, 0 }, { 4, 6, 0.0, 10.5, 0 }, { 4, 8, 0.0, 13.0, 0 },                        /* near the least there must be */
    };
    for (unsigned i = 0; i < sizeof k / sizeof *k; i++) {
        const int a = moving(k[i].m, k[i].mcs, k[i].size, k[i].snr_db, 0), b = moving(k[i].m, k[i].mcs, k[i].size, k[i].snr_db, 1);
        printf("m %d, MCS %d, a moving reflection of %.1f, %.1f dB: %d words wrong, following the pilots %d\n", k[i].m, k[i].mcs, k[i].size, k[i].snr_db, a, b);
        assert(b == 0 && (!k[i].lost || a > 0));
    }
}

int main(void) {
    test_tables();
    test_sym0();
    test_four();
    test_burst(1, 6, 0, 30.0, -1.4, 500.0, 0);
    test_burst(1, 8, 1, 17.0, 0.3, 60.0, 0);
    test_burst(1, 6, 1, 25.0, 0.3, 60.0, 5);
    test_burst(2, 6, 0, 13.0, 1.2, 400.0, 0);
    test_burst(2, 8, 0, 30.0, 0.0, 700.0, 0);
    test_burst(4, 6, 0, 13.0, -44.4, 300.0, 0);
    test_burst(4, 6, 1, 25.0, -22.6, 20.0, 9);
    test_burst(4, 8, 0, 30.0, -44.4, 800.0, 0);
    test_burst(4, 8, 1, 17.0, -22.6, 300.0, 0);
    /* The slower rates, each where it still has to work */
    test_burst(1, 3, 0, 10.0, 0.3, 300.0, 0);
    test_burst(1, 5, 1, 14.0, 0.3, 300.0, 0);
    test_burst(2, -1, 0, 1.0, 1.2, 300.0, 0);
    test_burst(2, 0, 1, 4.0, 1.2, 300.0, 0);
    test_burst(2, 3, 0, 7.0, 1.2, 300.0, 0);
    test_burst(2, 5, 0, 11.0, 1.2, 300.0, 0);
    test_burst(4, -1, 1, 1.0, -44.4, 300.0, 0);
    test_burst(4, 0, 0, 4.0, -22.6, 300.0, 0);
    test_burst(4, 3, 1, 7.0, -44.4, 300.0, 0);
    test_burst(4, 5, 0, 11.0, -22.6, 300.0, 0);
    test_burst(4, 3, 0, 25.0, -44.4, 60.0, 5);
    static const int k_slow[4] = { -1, 0, 3, 5 };
    for (int m = 2; m <= 4; m += 2) for (int i = 0; i < 4; i++) test_reference(m, k_slow[i]);
    /* 64-QAM */
    test_burst(1, 10, 0, 30.0, 0.3, 300.0, 0);
    test_burst(2, 10, 1, 20.0, 1.2, 300.0, 0);
    test_burst(4, 10, 0, 30.0, -44.4, 500.0, 0);
    test_burst(4, 10, 1, 19.0, -22.6, 300.0, 0);
    test_burst(4, 10, 0, 28.0, -22.6, 60.0, 7);
    test_follow();
    test_reference(2, 10);
    test_reference(4, 10);
    test_reference(2, 6);
    test_reference(4, 8);
    puts("ar8030_burst_test: ok");
    return 0;
}
#endif
