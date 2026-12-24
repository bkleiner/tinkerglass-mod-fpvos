/*
 * ar8030_burst_fade.c — not a test but a measurement: bursts through reflections that move, into the burst receiver's C model.
 * How many half bursts are lost at which speed, the first and the second halves apart, and the passes a pair of code words: as the
 * receiver is without following the pilots, with the right channel for every symbol, and as it is with following them.
 *
 * The air unit moves at a steady speed. There is one direct path and `PATHS` reflections, each from a direction of its own, late by
 * an exponentially distributed time; `k_db` is the direct path over all reflections together. The two antennas get the same paths with
 * other phases. The antennas' weights are the bridge's (fpvos_comb_weigh()), measured where it does, in symbol 0, and kept for the burst.
 * The carrier follows the paths' mean Doppler, as the tracker does from burst to burst.
 *
 *   cc -std=c11 -O2 -Iinclude -DFPVOS_BURST_LIB service/ar8030_burst.c service/ar8030_rx_wide.c service/ar8030_dsp_rx.c \
 *      service/ar8030_ldpc.c test/ar8030_burst_test.c test/ar8030_burst_fade.c -lm -o fade
 *   ./fade MHZ MCS K_DB SPREAD_NS SNR_DB BURSTS SPEED...
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_burst.h"
#include "fpvos_combine.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D    3.14159265358979323846
#define LAMBDA  (299792458.0 / 5839.0e6)

enum { L = AR8030_LDPC_N, LEAD = 2048, LEN = LEAD + 27 * 2176 + 512, WORDS = AR8030_BURST_WORDS, PATHS = 8, TAPS = 16, TAKEN = 1408 };

int  burst_test_air(const ar8030_burst_tables *t, int mcs, int which, int echo, uint32_t seed, ar8030_cf *air, uint8_t (*sent)[L]);
void burst_test_turns(double carrier, double loud, const int32_t w[2][2], int symbol, uint32_t *turns, ar8030_ci16 dc[2]);

typedef struct { double re, im; } cd;
typedef struct {
    double delay, hz;       /* samples, against the direct path */
    cd     gain[2];
} path;

static uint64_t g_rng;
static double uniform(void) {
    g_rng ^= g_rng << 13, g_rng ^= g_rng >> 7, g_rng ^= g_rng << 17;
    return (double)(g_rng >> 11) / 9007199254740992.0;
}
static double normal(void) { return sqrt(-2.0 * log(1.0 - uniform())) * cos(2.0 * PI_D * uniform()); }
static cd     turn(double a) { return (cd){ cos(a), sin(a) }; }
static cd     mul(cd a, cd b) { return (cd){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; }

static void paths_make(path p[1 + PATHS], double k_db, double spread, double speed) {
    const double k = pow(10.0, k_db / 10.0), direct = k / (1.0 + k);
    double all = 0.0, mean = 0.0, power[1 + PATHS];
    p[0].delay = 0.0;
    power[0] = direct;
    for (int i = 1; i <= PATHS; i++) p[i].delay = -spread * log(1.0 - uniform()), all += power[i] = -log(1.0 - uniform());
    for (int i = 0; i <= PATHS; i++) {
        if (i) power[i] *= (1.0 - direct) / all;
        p[i].hz = speed / LAMBDA * cos(2.0 * PI_D * uniform());
        mean += power[i] * p[i].hz;
        for (int a = 0; a < 2; a++) {
            const cd c = turn(2.0 * PI_D * uniform());
            p[i].gain[a] = (cd){ c.re * sqrt(power[i]), c.im * sqrt(power[i]) };
        }
    }
    for (int i = 0; i <= PATHS; i++) p[i].hz -= mean;
}

/* Antenna a's channel at sample n and tone frequency f (turns a sample) */
static cd channel_at(const path *p, int a, double n, double f, double rate) {
    cd h = { 0.0, 0.0 };
    for (int i = 0; i <= PATHS; i++) {
        const cd v = mul(p[i].gain[a], turn(2.0 * PI_D * (p[i].hz / rate * n - f * p[i].delay)));
        h.re += v.re, h.im += v.im;
    }
    return h;
}

/* The burst by all paths, at antenna a. Late by parts of a sample: a windowed sinc. */
static void through(const ar8030_cf *air, int len, const path *p, int a, double rate, cd *y) {
    memset(y, 0, (size_t)len * sizeof *y);
    for (int i = 0; i <= PATHS; i++) {
        const int whole = (int)floor(p[i].delay);
        const double part = p[i].delay - whole;
        double tap[TAPS];
        for (int k = 0; k < TAPS; k++) {
            const double at = k - (TAPS / 2 - 1) - part;
            tap[k] = (fabs(at) < 1e-9 ? 1.0 : sin(PI_D * at) / (PI_D * at)) * (0.5 + 0.5 * cos(2.0 * PI_D * at / TAPS));
        }
        cd c = p[i].gain[a];
        const cd step = turn(2.0 * PI_D * p[i].hz / rate);
        for (int n = 0; n < len; n++) {
            double re = 0.0, im = 0.0;
            for (int k = 0; k < TAPS; k++) {
                const int from = n - whole - (k - (TAPS / 2 - 1));
                if (from < 0 || from >= len) continue;
                re += tap[k] * air[from].re, im += tap[k] * air[from].im;
            }
            y[n].re += re * c.re - im * c.im;
            y[n].im += re * c.im + im * c.re;
            c = mul(c, step);
        }
    }
}

/* As the DSP measures: counts^2 / 16, summed over TAKEN samples */
static void covariance(const ar8030_ci16 (*x)[2], fpvos_comb_cov *r) {
    double p[2] = { 0.0, 0.0 }, c[2] = { 0.0, 0.0 };
    memset(r, 0, sizeof *r);
    for (int n = 0; n < TAKEN; n++) {
        double v[2][2];
        for (int a = 0; a < 2; a++) {
            v[a][0] = x[n][a].i - (a ? 11.0 : -7.0), v[a][1] = x[n][a].q - (a ? -5.0 : 3.0);
            p[a] += v[a][0] * v[a][0] + v[a][1] * v[a][1];
        }
        c[0] += v[0][0] * v[1][0] + v[0][1] * v[1][1];
        c[1] += v[0][1] * v[1][0] - v[0][0] * v[1][1];
    }
    for (int a = 0; a < 2; a++) r->p[a] = (int32_t)(p[a] / 16.0), r->x[0][a] = (int32_t)(c[a] / 16.0);
}

typedef struct { int half[2]; long passes; } lost;

enum { AS_IS, KNOWN, PILOTS, WAYS };

/* The receiver gets another channel, turned and shaped as it is now but as strong in all as the header's. So the pilots' sum goes on
 * telling how loud a symbol is, for the borders of 16-QAM and for how much the symbol counts. */
static void put(ar8030_burst_state *st, const cd *h, int n, double was) {
    double is = 1e-9;
    for (int i = 0; i < n; i++) is += h[i].re * h[i].re + h[i].im * h[i].im;
    const double by = sqrt(was / is);
    for (int i = 0; i < n; i++) {
        st->h[i].i = (int16_t)lround(fmax(-32000.0, fmin(32000.0, h[i].re * by)));
        st->h[i].q = (int16_t)lround(fmax(-32000.0, fmin(32000.0, h[i].im * by)));
        st->power[i] = (int16_t)((st->h[i].i * st->h[i].i + st->h[i].q * st->h[i].q) >> 15);
    }
}

static void receive(const ar8030_burst_tables *t, const ar8030_ci16 (*x)[2], const uint32_t *turns, const ar8030_ci16 dc[2], const int32_t w[2][2],
                    const path *p, double rate, int way, lost *to) {
    static ar8030_ci16 row[AR8030_BURST_TONES];
    static ar8030_burst_state st;
    static uint8_t packed[FPVOS_BURST_BYTES - FPVOS_BURST_BITS];
    static cd h[AR8030_BURST_TONES];
    uint32_t head[FPVOS_BURST_HEAD_WORDS];
    const int n = t->tones, pairs = 4 * t->m;
    double was = 0.0;
    memset(&st, 0, sizeof st);
    st.follow = way == PILOTS;
    for (int k = 0; k < 27; k++) {
        ar8030_burst_row(t, turns, dc, x + LEAD + 8 + t->fft / 32 + k * t->symbol, row);
        if (k == 3) for (int i = 0; i < n; i++) h[i] = (cd){ st.h[i].i, st.h[i].q }, was += h[i].re * h[i].re + h[i].im * h[i].im;
        if (k >= 3 && way == KNOWN) { /* for the weights there are, in the middle of the window */
            const double at = LEAD + 8 + t->fft / 32 + k * t->symbol + t->fft / 2;
            for (int i = 0; i < n; i++) {
                const double f = (i - n / 2 + (i >= n / 2)) / (double)t->fft;
                /* the window begins 8 samples behind the prefix's middle, and the row is turned back by half a prefix */
                const cd late = turn(2.0 * PI_D * f * (8.0 - t->fft / 32.0 + t->fft / 32.0));
                h[i] = (cd){ 0.0, 0.0 };
                for (int a = 0; a < 2; a++) {
                    const cd v = mul(mul(channel_at(p, a, at, f, rate), late), (cd){ w[a][0], w[a][1] });
                    h[i].re += v.re, h[i].im += v.im;
                }
            }
            put(&st, h, n, was);
        }
        ar8030_burst_symbol(t, &st, turns, k, row);
        if (k != 14 && k != 26) continue;
        to->half[k == 26] += ar8030_burst_decode(t, &st, k == 26, 6 * pairs, head, packed) != 0;
        for (int i = 0; i < pairs; i++) to->passes += head[FPVOS_BURST_H_TOOK + i];
    }
}

int main(int argc, char **argv) {
    static ar8030_burst_tables t;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static cd y[2][LEN];
    static ar8030_ci16 x[LEN][2];
    if (argc < 8) {
        fprintf(stderr, "fade MHZ MCS K_DB SPREAD_NS SNR_DB BURSTS SPEED...\n");
        return 2;
    }
    const int mhz = atoi(argv[1]), mcs = atoi(argv[2]), bursts = atoi(argv[6]);
    const double k_db = atof(argv[3]), spread = atof(argv[4]), snr_db = atof(argv[5]), rate = mhz == 40 ? 44.8e6 : mhz == 20 ? 22.4e6 : 11.2e6;
    if (ar8030_burst_tables_make(&t, mhz == 40 ? 4 : mhz / 5) != 0) return 2;
    for (int v = 7; v < argc; v++) {
        const double speed = atof(argv[v]);
        lost got[WAYS];
        memset(got, 0, sizeof got);
        g_rng = 0x9e3779b97f4a7c15ull; /* the same reflections at every speed */
        for (int b = 0; b < bursts; b++) {
            path p[1 + PATHS];
            const int len = burst_test_air(&t, mcs, 0, 0, 100u + (uint32_t)b, air, sent);
            double sum = 0.0, most = 0.0;
            for (int i = LEAD; i < LEAD + 27 * t.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
            const double size = 1.0 / sqrt(sum / (27.0 * t.symbol));
            for (int i = 0; i < len; i++) air[i].re = (float)(air[i].re * size), air[i].im = (float)(air[i].im * size);
            paths_make(p, k_db, spread * 1e-9 * rate, speed);
            for (int a = 0; a < 2; a++) {
                double all = 0.0;
                through(air, len, p, a, rate, y[a]);
                for (int i = LEAD; i < LEAD + 27 * t.symbol; i++) all += y[a][i].re * y[a][i].re + y[a][i].im * y[a][i].im;
                most = fmax(most, all / (27.0 * t.symbol));
            }
            /* The noise is that of the mean signal, the gain that for the louder antenna */
            const double loud = 300.0, gain = loud / sqrt(most), hiss = pow(10.0, -snr_db / 20.0) * sqrt((double)t.fft / t.tones / 2.0);
            for (int i = 0; i < len; i++) for (int a = 0; a < 2; a++) {
                const double re = (y[a][i].re + hiss * normal()) * gain + (a ? 11.0 : -7.0), im = (y[a][i].im + hiss * normal()) * gain + (a ? -5.0 : 3.0);
                x[i][a].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, re)));
                x[i][a].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, im)));
            }
            fpvos_comb c;
            fpvos_comb_cov quiet, burst;
            fpvos_comb_init_n(&c, 2u, 0u);
            covariance((const ar8030_ci16 (*)[2])x + 256, &quiet);
            covariance((const ar8030_ci16 (*)[2])x + LEAD + 512, &burst);
            c.least[0] = (int64_t)quiet.p[0] + quiet.p[1] + 1;
            c.quiet[0] = quiet;
            fpvos_comb_weigh(&c, &burst, 3);
            uint32_t turns[FPVOS_BURST_TURN_WORDS];
            ar8030_ci16 dc[2];
            const int32_t w[2][2] = { { c.w[0][0], c.w[0][1] }, { c.w[1][0], c.w[1][1] } };
            burst_test_turns(0.0, sqrt((double)(burst.p[0] > burst.p[1] ? burst.p[0] : burst.p[1]) / 88.0), w, t.symbol, turns, dc);
            for (int way = 0; way < WAYS; way++) receive(&t, (const ar8030_ci16 (*)[2])x, turns, dc, w, p, rate, way, &got[way]);
        }
        const double all = 100.0 / bursts, pairs = 2.0 * 4.0 * t.m * bursts;
        printf("%2d MHz MCS %d K %+3.0f dB %4.0f ns SNR %4.1f dB %3.0f m/s |", mhz, mcs, k_db, spread, snr_db, speed);
        for (int way = 0; way < WAYS; way++) {
            printf(" %s %5.1f %5.1f %% %4.2f%s", way == AS_IS ? "as it is" : way == KNOWN ? "known" : "by pilots", all * got[way].half[0],
                   all * got[way].half[1], (double)got[way].passes / pairs, way + 1 < WAYS ? " |" : "\n");
        }
        fflush(stdout);
    }
    return 0;
}
