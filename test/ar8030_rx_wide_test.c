/*
 * ar8030_rx_wide_test.c — bursts of a 10, 20 or 40 MHz link, made here and received by ar8030_receive_wide().
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_rx_wide.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846

enum { L = AR8030_LDPC_N, Z = AR8030_LDPC_Z, D = AR8030_DATA_MOST, P = AR8030_PILOTS_MOST, LEAD = 2200, LEN = LEAD + 27 * 2176 + 400 };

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

/* Parity bits for any of the codes: the first of its columns by the sum of all rows, the others one row after the other */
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

static void test_order(void) {
    static uint32_t at[AR8030_WORDS_WIDE * L];
    static uint8_t seen[AR8030_WORDS_WIDE * L];
    static const int k_mhz[3] = { 10, 20, 40 }, k_words[AR8030_RATES_WIDE] = { 32, 32, 16, 16, 8, 4, 48 }; /* at 20 and 40 MHz */
    static const uint64_t k_sum[2][AR8030_RATES_WIDE] = { /* FNV-1a, of the orders that decoded the recordings */
        { 0xbaaba86a0fd6ba85ull, 0xbaaba86a0fd6ba85ull, 0x871a7e904a572225ull, 0x871a7e904a572225ull,
          0xe2d7c7fd88e9a26dull, 0x17da08ce9f80e995ull, 0x352db39d3888f455ull },
        { 0xb334121fce61b965ull, 0xb334121fce61b965ull, 0xa8e8c0a8bd579dc5ull, 0xa8e8c0a8bd579dc5ull,
          0x14fb86a0b1e3a2e5ull, 0xe2d7c7fd88e9a26dull, 0xa3fd57807c9ed145ull },
    };
    for (int m = 0; m < 3; m++) for (int r = 0; r < AR8030_RATES_WIDE; r++) {
        const int words = m ? k_words[r] : k_words[r] / 2, n = words * L;
        assert(ar8030_interleaver_wide(k_mhz[m], ar8030_rates_wide[r], at) == words);
        memset(seen, 0, sizeof seen);
        uint64_t sum = 0xcbf29ce484222325ull;
        for (int i = 0; i < n; i++) {
            assert((int)at[i] < n && !seen[at[i]]);
            seen[at[i]] = 1u;
            sum = ((sum ^ (at[i] & 0xffu)) * 0x100000001b3ull ^ (uint64_t)(at[i] >> 8)) * 0x100000001b3ull;
            if (i < n / 2) assert(((int)at[i] + n / 2) % n == (int)at[i + n / 2]); /* words in pairs, six symbols apart, as at 5 MHz */
        }
        assert(sum == k_sum[m > 0][r]);
    }
    assert(ar8030_interleaver_wide(10, 4, at) == 0 && ar8030_interleaver_wide(40, 7, at) == 0 && ar8030_interleaver_wide(5, 6, at) == 0);
}

static void test_burst(int mhz, int mcs, double snr_db, double carrier, int bad_at) {
    static uint16_t pilots[24 * P], data[24 * D];
    static uint32_t map[AR8030_WORDS_WIDE * L];
    static int8_t signs[24 * P];
    static uint8_t in_phase[24 * D], quadrature[24 * D], word[AR8030_WORDS_WIDE][L], air[AR8030_WORDS_WIDE * L], white[AR8030_BYTES_WIDE * 8], sent[2][AR8030_BYTES_WIDE];
    static ar8030_cf x[LEN], bins[AR8030_FFT_MOST];
    static ar8030_burst_wide b;
    const ar8030_width *wd = ar8030_width_of(mhz);
    const int fft = wd->fft, cp = wd->cp, sym = fft + cp, mid = wd->mid, places = wd->places, tones = wd->data, np = wd->pilots;
    const ar8030_ldpc_rate rate = mcs == 6 ? AR8030_LDPC_R12 : mcs == 8 ? AR8030_LDPC_R34 : AR8030_LDPC_R23;
    const int k = L - ar8030_ldpc_checks(rate), words = ar8030_interleaver_wide(mhz, mcs, map), held = words * L / (12 * tones);
    const float size = (float)(sqrt(places / 2.0) * pow(10.0, -snr_db / 20.0));
    int index = 0;
    while (ar8030_rates_wide[index] != mcs) index++;
    ar8030_tones_wide(mhz, pilots, signs, data, in_phase, quadrature);
    ar8030_data_scrambler(white, (size_t)(words * k));
    memset(sent, 0, sizeof sent);
    memset(x, 0, sizeof x);
    for (int s = 0; s < 27; s++) {
        memset(bins, 0, sizeof bins);
        for (int t = 1; t < places && s < 3; t++) if (t != mid && (s || t % 2)) bins[(t - mid + fft) % fft].re = rnd() >> 31 ? 1.0f : -1.0f;
        const ar8030_mark_wide *mark = mhz >= 20 ? ar8030_marks_20m : ar8030_marks_10m;
        for (int m = 0; m < (mhz >= 20 ? AR8030_MARKS_20M : AR8030_MARKS_10M) && s == 1; m++)
            bins[(mark[m].tone + fft) % fft].re = mark[m].positive >> index & 1 ? 1.0f : -1.0f;
        if (s >= 3) {
            const int d = s - 3, half = d / 12;
            if (d % 12 == 0) {
                for (int w = 0; w < words; w++) {
                    for (int i = 0; i < k; i++) word[w][i] = (uint8_t)(rnd() >> 31), sent[half][(w * k + i) / 8] |= (uint8_t)((word[w][i] ^ white[w * k + i]) << (7 - (w * k + i) % 8));
                    encode(rate, word[w]);
                    for (int i = 0; i < L; i++) air[map[w * L + i]] = word[w][i] ^ (i < k); /* the data bits inverted */
                }
            }
            for (int j = 0; j < np; j++) bins[(pilots[d * np + j] - mid + fft) % fft].re = signs[d * np + j];
            for (int j = 0; j < tones; j++) {
                const uint8_t *bit = air + ((d % 12) * tones + j) * held;
                float v[2];
                for (int a = 0; a < 2; a++, bit += held / 2) {
                    const float all = held == 4 ? (bit[1] ? 1.0f : 3.0f) / sqrtf(10.0f) : (bit[1] ? (bit[2] ? 3.0f : 1.0f) : bit[2] ? 5.0f : 7.0f) / sqrtf(42.0f);
                    v[a] = (bit[0] != (a ? quadrature : in_phase)[d * tones + j]) ? all : -all;
                }
                bins[(data[d * tones + j] - mid + fft) % fft] = (ar8030_cf){ v[0], v[1] };
            }
        }
        for (int t = 0; t < fft; t++) { /* a channel with an echo of 6 samples */
            const double a = 2.0 * PI_D * (t < fft / 2 ? t : t - fft) / (double)fft;
            const ar8030_cf h = { (float)(1.0 + 0.4 * cos(6.0 * a + 1.0)), (float)(-0.4 * sin(6.0 * a + 1.0)) }, v = bins[t];
            bins[t] = (ar8030_cf){ v.re * h.re - v.im * h.im, v.re * h.im + v.im * h.re };
        }
        ar8030_ifft(bins, fft);
        for (int i = 0; i < sym; i++) x[LEAD + s * sym + i] = bins[(i + fft - cp) % fft];
    }
    float loud = 0.0f;
    for (int i = LEAD; i < LEAD + 27 * sym; i++) loud += x[i].re * x[i].re + x[i].im * x[i].im;
    const float unit = sqrtf(loud / (27.0f * (float)sym) / 2.0f) * size / sqrtf(places / 2.0f) * sqrtf((float)fft / (float)(places - 2));
    for (int i = 0; i < LEN; i++) {
        const double a = 2.0 * PI_D * carrier * i / (double)fft + 0.7;
        const ar8030_cf v = x[i];
        x[i] = (ar8030_cf){ (float)(v.re * cos(a) - v.im * sin(a)) + unit * noise(), (float)(v.re * sin(a) + v.im * cos(a)) + unit * noise() };
    }
    if (bad_at) for (int i = bad_at; i < bad_at + sym; i++) x[i] = (ar8030_cf){ 0.0f, 0.0f }; /* one symbol lost */
    assert(ar8030_receive_wide(mhz, x, LEAD + 27 * sym + 400, LEAD + 60, 200, 0, &b) == 0);
    assert(abs(b.at - LEAD) <= 8 && fabs(b.carrier - carrier) < 0.03 && b.mcs == mcs && b.words == words && b.marks_wrong == 0);
    for (int h = 0; h < 2; h++) {
        int passes = 0;
        for (int w = 0; w < words; w++) assert(b.fails[h][w] == 0);
        for (int p = 0; p < words / 2; p++) passes += b.passes[h][p];
        assert(memcmp(b.data[h], sent[h], (size_t)(words * k / 8)) == 0);
        printf("%d MHz, MCS %d, %.0f dB, half %d: right, %d passes\n", mhz, mcs, snr_db, h, passes);
    }
}

int main(void) {
    test_order();
    test_burst(10, 6, 30.0, -1.39, 0);
    test_burst(10, 8, 30.0, 0.3, 0);
    test_burst(10, 10, 32.0, 1.2, 0);
    test_burst(10, 6, 13.0, -0.2, 0);
    test_burst(10, 8, 16.0, -1.4, 0);
    test_burst(10, 10, 22.0, -1.4, 0);
    test_burst(10, 6, 25.0, -1.39, LEAD + 9 * 1088);
    test_burst(20, 6, 30.0, -1.39, 0);
    test_burst(20, 6, 13.0, 0.4, 0);
    test_burst(20, 6, 25.0, 1.2, LEAD + 9 * 2176);
    test_burst(20, 8, 16.0, 0.4, 0);
    test_burst(40, 6, 13.0, -0.3, 0);
    test_burst(40, 8, 30.0, 1.2, 0);
    test_burst(20, 10, 22.0, -0.7, 0);
    test_burst(40, 10, 24.0, 0.9, 0);
    static ar8030_cf quiet[LEN];
    static ar8030_burst_wide b;
    for (int i = 0; i < LEN; i++) quiet[i] = (ar8030_cf){ noise(), noise() };
    assert(ar8030_receive_wide(10, quiet, LEN, LEAD, 200, 0, &b) == -1 && ar8030_receive_wide(20, quiet, LEN, LEAD, 200, 0, &b) == -1);
    puts("ar8030_rx_wide_test: ok");
    return 0;
}
