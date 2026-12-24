/*
 * ar8030_burst_test.c — bursts of two antennas' samples, made here, through the burst DSP image's C model. The image's own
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

enum { L = AR8030_LDPC_N, Z = AR8030_LDPC_Z, LEAD = 2048, LEN = LEAD + 27 * 2176 + 512, WORDS = AR8030_BURST_WORDS };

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

/* A burst from sample LEAD on, 12-bit samples, `loud` in the mean on antenna 0 (0.7 times that on 1), the noise `snr_db` below it on
 * each. `sent`: its code words' data bits, a byte a bit, half by half. `which`: symbol 0. Returns the samples. */
int burst_test_make(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                    ar8030_ci16 (*x)[2], uint8_t (*sent)[L]);
int burst_test_make(const ar8030_burst_tables *t, int mcs, int which, double snr_db, double carrier, double loud, uint32_t seed,
                    ar8030_ci16 (*x)[2], uint8_t (*sent)[L]) {
    static ar8030_cf bins[2048], air[LEN];
    static float point[24][AR8030_BURST_TONES][2];
    static uint8_t is_data[24][AR8030_BURST_TONES];
    const int n = t->tones, fft = t->fft, cp = fft / 16, pairs = 4 * t->m, r = mcs == 8, len = LEAD + 27 * t->symbol + 512;
    const ar8030_ldpc_rate rate = r ? AR8030_LDPC_R34 : AR8030_LDPC_R12;
    const int data = L - ar8030_ldpc_checks(rate);
    int turn[AR8030_LDPC_COLS];
    g_seed = seed;
    ar8030_ldpc_turns(rate, turn);
    memset(is_data, 0, sizeof is_data);
    for (int d = 0; d < 24; d++) for (int i = 0; i < n; i++) point[d][i][0] = point[d][i][1] = 1.0f;
    for (int half = 0; half < 2; half++) {
        for (int w = 0; w < 2 * pairs; w++) {
            uint8_t *word = sent[half * 2 * pairs + w];
            for (int i = 0; i < data; i++) word[i] = (uint8_t)(rnd() >> 31);
            encode(rate, word);
            for (int i = 0; i < L; i++) {
                const int at = (int)(t->cells[r][w % pairs * L + i] - FPVOS_BURST_PLANES) / 4, bit = i / Z * Z + (i % Z + turn[i / Z]) % Z;
                const int plane = at / (12 * n), d = half * 12 + (at / n + (w < pairs ? 0 : 6)) % 12, tone = at % n, a = plane % 2;
                const int up = word[bit] ^ (bit >= data); /* the soft value is above 0 */
                is_data[d][tone] = 1u;
                if (plane < 2) point[d][tone][a] *= (up ^ t->turned[d][tone] ^ (a == 0 && d % 2 == 0)) ? 1.0f : -1.0f;
                else point[d][tone][a] *= (up ? 3.0f : 1.0f) / sqrtf(10.0f);
            }
        }
    }
    memset(air, 0, sizeof air);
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
        for (int k = 0; k < fft; k++) { /* a channel with an echo of 6 samples */
            const double a = 2.0 * PI_D * (k < fft / 2 ? k : k - fft) / (double)fft;
            const ar8030_cf h = { (float)(1.0 + 0.4 * cos(6.0 * a + 1.0)), (float)(-0.4 * sin(6.0 * a + 1.0)) }, v = bins[k];
            bins[k] = (ar8030_cf){ v.re * h.re - v.im * h.im, v.re * h.im + v.im * h.re };
        }
        ar8030_ifft(bins, fft);
        for (int i = 0; i < t->symbol; i++) air[LEAD + s * t->symbol + i] = bins[(i + fft - cp) % fft];
    }
    double power = 0.0;
    for (int i = LEAD; i < LEAD + 27 * t->symbol; i++) power += air[i].re * air[i].re + air[i].im * air[i].im;
    const double size = loud / sqrt(power / (27.0 * t->symbol)), hiss = loud * pow(10.0, -snr_db / 20.0) * sqrt((double)fft / n / 2.0);
    for (int i = 0; i < len; i++) {
        for (int a = 0; a < 2; a++) {
            const double turned = 2.0 * PI_D * carrier * i / fft + (a ? 2.1 : 0.7), c = cos(turned) * size * (a ? 0.7 : 1.0), d = sin(turned) * size * (a ? 0.7 : 1.0);
            const double re = air[i].re * c - air[i].im * d + hiss * noise() + (a ? 11.0 : -7.0), im = air[i].re * d + air[i].im * c + hiss * noise() + (a ? -5.0 : 3.0);
            x[i][a].i = (int16_t)lround(re > 2047.0 ? 2047.0 : re < -2048.0 ? -2048.0 : re);
            x[i][a].q = (int16_t)lround(im > 2047.0 ? 2047.0 : im < -2048.0 ? -2048.0 : im);
        }
    }
    return len;
}

/* What the bridge tells the DSP for such a burst. The offsets are burst_test_make()'s. */
void burst_test_turns(double carrier, double loud, const int32_t w[2][2], int symbol, uint32_t *turns, ar8030_ci16 dc[2]);
void burst_test_turns(double carrier, double loud, const int32_t w[2][2], int symbol, uint32_t *turns, ar8030_ci16 dc[2]) {
    const int one = 1 << fpvos_burst_times((uint32_t)(loud * loud));
    fpvos_burst_turns((int32_t)llround(carrier * 4294967296.0), w, (uint32_t)symbol, fpvos_burst_times((uint32_t)(loud * loud)), turns);
    dc[0] = (ar8030_ci16){ (int16_t)(-7 * one), (int16_t)(3 * one) };
    dc[1] = (ar8030_ci16){ (int16_t)(11 * one), (int16_t)(-5 * one) };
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
            assert(g_tab.cells[r][p * L + i] == FPVOS_BURST_PLANES + 4u * at);
        }
    }
    int used = 0, differ = 0; /* either symbol 0 has every other tone, half of them with other signs */
    for (int i = 0; i < FPVOS_BURST_TONES; i++) same[i] = g_tab.sym0[0][i] == g_tab.sym0[1][i], used += g_tab.sym0[0][i] != 0, differ += !same[i];
    assert(used == 216 && differ > 80 && differ < 136);
}

/* `lost`: this data symbol is not there */
static void test_burst(int m, int mcs, int which, double snr_db, double carrier, double loud, int lost) {
    static ar8030_ci16 x[LEN][2], row[AR8030_BURST_TONES];
    static uint8_t sent[2 * WORDS][L], packed[FPVOS_BURST_BYTES - FPVOS_BURST_BITS], bits[WORDS * L];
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
        if (k == 2) assert(st.num[FPVOS_BURST_RATE] == (mcs == 8 ? 2 : 1) && st.num[FPVOS_BURST_SIGNS] == which);
        if (k != 14 && k != 26) continue;
        const int half = k == 26, pairs = 4 * m, data = L - ar8030_ldpc_checks(mcs == 8 ? AR8030_LDPC_R34 : AR8030_LDPC_R12);
        const int left = ar8030_burst_decode(&g_tab, &st, half, 6 * pairs, head, packed);
        int passes = 0;
        ar8030_words_bits(packed, mcs == 8 ? AR8030_LDPC_R34 : AR8030_LDPC_R12, pairs, bits);
        for (int p = 0; p < pairs; p++) passes += (int)head[FPVOS_BURST_H_TOOK + p];
        printf("m %d, MCS %d, %.0f dB, half %d: %d words wrong, %d passes\n", m, mcs, snr_db, half, left, passes);
        assert(left == 0 && head[0] == (mcs == 8 ? 2u : 1u) && head[1] == (uint32_t)half && head[2] == (uint32_t)pairs);
        for (int v = 0; v < 2 * pairs; v++) assert(memcmp(bits + v * data, sent[half * 2 * pairs + v], (size_t)data) == 0);
    }
}

/* The reference receiver reads the same */
static void test_reference(int m, int mcs) {
    static ar8030_ci16 x[LEN][2];
    static ar8030_cf y[LEN];
    static uint8_t sent[2 * WORDS][L], white[WORDS * L];
    static ar8030_burst_wide b;
    if (g_tab.m != m) assert(ar8030_burst_tables_make(&g_tab, m) == 0);
    const int n = burst_test_make(&g_tab, mcs, 0, 25.0, 0.3, 500.0, 3u, x, sent), words = 8 * m, data = mcs == 8 ? 1728 : 1152;
    for (int i = 0; i < n; i++) y[i] = (ar8030_cf){ x[i][0].i + 7.0f, x[i][0].q - 3.0f };
    assert(ar8030_receive_wide(5 * m, y, n, LEAD + 60, 200, 0, &b) == 0 && b.mcs == mcs && b.words == words);
    ar8030_data_scrambler(white, (size_t)(words * data));
    for (int h = 0; h < 2; h++) for (int i = 0; i < words * data; i++) {
        assert((b.data[h][i / 8] >> (7 - i % 8) & 1) == (sent[h * words + i / data][i % data] ^ white[i]));
    }
}

int main(void) {
    test_tables();
    test_burst(1, 6, 0, 30.0, -1.4, 500.0, 0);
    test_burst(1, 8, 1, 17.0, 0.3, 60.0, 0);
    test_burst(1, 6, 1, 25.0, 0.3, 60.0, 5);
    test_burst(2, 6, 0, 13.0, 1.2, 400.0, 0);
    test_burst(2, 8, 0, 30.0, 0.0, 700.0, 0);
    test_burst(4, 6, 0, 13.0, -44.4, 300.0, 0);
    test_burst(4, 6, 1, 25.0, -22.6, 20.0, 9);
    test_burst(4, 8, 0, 30.0, -44.4, 800.0, 0);
    test_burst(4, 8, 1, 17.0, -22.6, 300.0, 0);
    test_reference(2, 6);
    test_reference(4, 8);
    puts("ar8030_burst_test: ok");
    return 0;
}
#endif
