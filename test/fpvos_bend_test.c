/* fpvos_bend.h, the bridge's part with the DSP's as ar8030_burst.c has it: a transmitter that squashes its peaks, one whose phase moves within
 * a symbol, and one that does neither.
 *
 * cc -std=c11 -O2 -Wall -Wextra -Werror -Iinclude -Igen service/ar8030_burst.c service/ar8030_rx_wide.c service/ar8030_dsp_rx.c service/ar8030_ldpc.c test/fpvos_bend_test.c -lm
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ar8030_burst.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI_D 3.14159265358979323846

static uint64_t g_seed = 88172645463325252ull;
static double rnd(void) {
    g_seed ^= g_seed << 13;
    g_seed ^= g_seed >> 7;
    g_seed ^= g_seed << 17;
    return ((double)(g_seed >> 11) + 0.5) * 0x1p-53;
}
static void gauss(double z[2]) {
    const double r = sqrt(-log(rnd())), a = 2.0 * PI_D * rnd();
    z[0] = r * cos(a), z[1] = r * sin(a);
}

/* A symbol's error against what was meant, dB, whatever its size and phase */
static double error_db(double (*x)[2], const ar8030_ci16 *v, int n) {
    double c[2] = { 0, 0 }, xx = 0, vv = 0;
    for (int i = 0; i < n; i++) {
        c[0] += v[i].i * x[i][0] + v[i].q * x[i][1], c[1] += v[i].q * x[i][0] - v[i].i * x[i][1];
        xx += x[i][0] * x[i][0] + x[i][1] * x[i][1], vv += (double)v[i].i * v[i].i + (double)v[i].q * v[i].q;
    }
    const double kept = (c[0] * c[0] + c[1] * c[1]) / xx;
    return 10.0 * log10((vv - kept) / kept);
}

typedef struct { double before, after; fpvos_bend b; } result;

/* `bursts` at `mhz` (all but every ninth of them the air unit's); the last 20 count */
static void run(fpvos_bend *b, int mhz, int bursts, double top, double size, result *r) {
    fpvos_wide_shape s;
    static uint32_t words[FPVOS_BEND_WORDS];
    static double x[2048][2];
    static ar8030_ci16 v[2048];
    static const uint8_t k_syms[] = { 0, 3, 4, 20 };
    assert(fpvos_wide_shape_of((uint32_t)mhz, &s) == 0);
    fpvos_bend_width(b, &s);
    const double hiss = pow(10.0, -28.0 / 20.0), turn[2] = { cos(0.7), sin(0.7) };
    double before = 0, after = 0;
    int counted = 0;
    for (int n = 0; n < bursts; n++) {
        fpvos_bend_due(b, (uint32_t)(size * size / 32768.0 * 64.0 * 1.07), words);
        if (n % 9 == 8) continue; /* measured, but nothing was there */
        for (unsigned j = 0; j < sizeof k_syms; j++) {
            for (int i = 0; i < 2048; i++) {
                gauss(x[i]);
                const double less = top > 0 ? pow(1.0 + pow(hypot(x[i][0], x[i][1]) / top, 4.0), -0.25) : 1.0;
                double z[2];
                gauss(z);
                v[i].i = (int16_t)lround(size * ((x[i][0] * turn[0] - x[i][1] * turn[1]) * less + hiss * z[0]));
                v[i].q = (int16_t)lround(size * ((x[i][0] * turn[1] + x[i][1] * turn[0]) * less + hiss * z[1]));
            }
            const double was = error_db(x, v, 2048);
            ar8030_burst_bend(v, k_syms[j], words);
            if (n >= bursts - 20) before += was, after += error_db(x, v, 2048), counted++;
        }
        fpvos_bend_heard(b, words);
    }
    r->before = before / counted, r->after = after / counted, r->b = *b;
    printf("%d MHz: error %.1f dB, corrected %.1f; squashed %.3f, on %u\n", mhz, r->before, r->after, b->squashed / 4096.0, b->on);
}

/* 16-QAM, or 64-QAM (`six`), on 1,728 tones whose phase moves within the symbol as `wave` says (radians, 0 .. 2,048 samples at `mhz`), with noise: the points' error
 * before and after ar8030_burst_still(), dB. No tone in the middle, the size 0.6 to 1.4 along the tones. */
static void still(int near, int six, const double *phase, double snr, double out[2]) {
    enum { N = 1728, F = 2048 };
    static ar8030_cf z[F];
    static double sent[N][2];
    static int16_t power[N];
    static ar8030_ci16 x[N];
    double sum[2] = { 0, 0 };
    const int32_t f = 16000;
    for (int symbol = 0; symbol < 6; symbol++) {
        memset(z, 0, sizeof z);
        for (int i = 0; i < N; i++) {
            for (int a = 0; a < 2; a++) sent[i][a] = six ? ((int)(rnd() * 8.0) * 2 - 7) / sqrt(42.0) : ((int)(rnd() * 4.0) * 2 - 3) / sqrt(10.0);
            z[i < N / 2 ? F - N / 2 + i : i - N / 2 + 1] = (ar8030_cf){ (float)sent[i][0], (float)-sent[i][1] }; /* back to samples: the transform of the conjugates */
        }
        ar8030_fft(z, F);
        for (int k = 0; k < F; k++) {
            const double c = cos(phase[k]), s = sin(phase[k]), re = z[k].re, im = -z[k].im;
            z[k] = (ar8030_cf){ (float)(re * c - im * s), (float)(re * s + im * c) };
        }
        ar8030_fft(z, F);
        double mean[2] = { 0, 0 }, all = 0, off[2] = { 0, 0 };
        for (int i = 0; i < N; i++) {
            const ar8030_cf y = z[i < N / 2 ? F - N / 2 + i : i - N / 2 + 1];
            mean[0] += y.re * sent[i][0] + y.im * sent[i][1], mean[1] += y.im * sent[i][0] - y.re * sent[i][1], all += sent[i][0] * sent[i][0] + sent[i][1] * sent[i][1];
        }
        mean[0] /= all, mean[1] /= all;
        const double size = mean[0] * mean[0] + mean[1] * mean[1];
        for (int i = 0; i < N; i++) {
            const ar8030_cf y = z[i < N / 2 ? F - N / 2 + i : i - N / 2 + 1];
            double n[2];
            gauss(n);
            power[i] = (int16_t)(230.0 * (1.0 + 0.4 * sin(i / 90.0)));
            const double border = power[i] * f / 32768.0, one = six ? border / 4.0 * sqrt(42.0) : border / 2.0 * sqrt(10.0), noise = pow(10.0, -snr / 20.0);
            x[i] = (ar8030_ci16){ (int16_t)lround(one * ((y.re * mean[0] + y.im * mean[1]) / size + noise * n[0])), (int16_t)lround(one * ((y.im * mean[0] - y.re * mean[1]) / size + noise * n[1])) };
        }
        for (int part = 0; part < 2; part++) {
            for (int i = 0; i < N; i++) {
                const double one = power[i] * f / 65536.0 * (six ? sqrt(42.0) / 2.0 : sqrt(10.0));
                off[part] += pow(x[i].i / one - sent[i][0], 2) + pow(x[i].q / one - sent[i][1], 2);
            }
            sum[part] += off[part] / all;
            if (!part) ar8030_burst_still(N, near, six, power, f, x);
        }
    }
    for (int part = 0; part < 2; part++) out[part] = 10.0 * log10(sum[part] / 6.0);
}

int main(void) {
    fpvos_bend b;
    result r;
    for (int mhz = 20; mhz <= 40; mhz += 20) {
        memset(&b, 0, sizeof b); /* at two sizes */
        run(&b, mhz, 60, 1.7, 2400.0, &r);
        assert(r.b.on && r.after < r.before - 5.0 && r.after < -23.0);
        run(&b, 60 - mhz, 40, 1.7, 4500.0, &r); /* on to the other width: what is known of the air unit stays */
        assert(r.b.on && r.after < r.before - 5.0 && r.after < -23.0);
        memset(&b, 0, sizeof b); /* not squashed: nothing is touched */
        run(&b, mhz, 60, 0.0, 2400.0, &r);
        assert(!r.b.on && r.after == r.before);
        memset(&b, 0, sizeof b); /* no signal to speak of */
        run(&b, mhz, 30, 0.0, 100.0, &r);
        assert(!r.b.on && r.after == r.before);

        /* The phase within a symbol: tones anywhere up to 130 kHz, several, none, and little signal */
        const int near = mhz == 20 ? FPVOS_BEND_NEAR_20 : FPVOS_BEND_NEAR_40;
        static const struct { double khz[3], degrees, snr, before, gain; } k_moves[] = {
            { { 30, 30, 30 }, 8.0, 30.0, -19.0, 4.5 }, { { 67.5, 67.5, 67.5 }, 8.0, 30.0, -19.0, 4.5 }, { { 95, 95, 95 }, 8.0, 30.0, -19.0, 4.5 }, { { 125, 125, 125 }, 8.0, 30.0, -19.0, 3.5 },
            { { 41, 77, 118 }, 5.0, 30.0, -18.0, 4.5 }, { { 95, 95, 95 }, 8.0, 14.0, -12.0, 0.5 }, { { 0, 0, 0 }, 0.0, 30.0, -25.0, -0.7 }, { { 0, 0, 0 }, 0.0, 12.0, -11.0, -0.2 },
            { { 0, 0, 0 }, 0.0, 6.0, -5.0, -0.2 },
        };
        for (unsigned j = 0; j < sizeof k_moves / sizeof *k_moves; j++) {
            static double phase[2048];
            const int same = k_moves[j].khz[0] == k_moves[j].khz[1];
            double e[2];
            for (int k = 0; k < 2048; k++) {
                phase[k] = 0;
                for (int m = 0; m < (same ? 1 : 3); m++) phase[k] += k_moves[j].degrees * PI_D / 180.0 * cos(2.0 * PI_D * k_moves[j].khz[m] * k / (1120.0 * mhz) + 1.0 + m);
            }
            still(near, 0, phase, k_moves[j].snr, e);
            printf("%d MHz: %3.0f %3.0f %3.0f kHz, %.0f degrees, noise at -%2.0f dB: error %.1f dB, then %.1f\n", mhz, k_moves[j].khz[0], k_moves[j].khz[1], k_moves[j].khz[2], k_moves[j].degrees, k_moves[j].snr, e[0], e[1]);
            assert(e[0] < k_moves[j].before && e[1] < e[0] - k_moves[j].gain);
            still(near, 1, phase, k_moves[j].snr, e);
            printf("%d MHz, 64-QAM: %3.0f %3.0f %3.0f kHz, %.0f degrees, noise at -%2.0f dB: error %.1f dB, then %.1f\n", mhz, k_moves[j].khz[0], k_moves[j].khz[1], k_moves[j].khz[2], k_moves[j].degrees, k_moves[j].snr, e[0], e[1]);
            assert(e[0] < k_moves[j].before && e[1] < e[0] - (k_moves[j].snr < 20.0 ? -0.2 : k_moves[j].gain)); /* its points are closer: at 14 dB most decisions are wrong */
        }
    }
    /* Two antennas' sum as fpvos_bend_power() has it from what they have together */
    fpvos_comb_cov c;
    memset(&c, 0, sizeof c);
    const int32_t w[2][2] = { { 9000, 0 }, { 0, -7000 } }; /* antenna 1 a quarter turn ahead of 0, both 200 in size */
    c.p[0] = c.p[1] = 40000 * 88;
    c.x[0][0] = 0, c.x[0][1] = -40000 * 88;
    const double sum = 200.0 * 16.0 * (9000.0 + 7000.0) / 32768.0;
    assert(fabs(fpvos_bend_power(&c, w, 2u, 4u) / (sum * sum / 32768.0 * 64.0) - 1.0) < 0.01);
    puts("fpvos_bend_test: ok");
    return 0;
}
