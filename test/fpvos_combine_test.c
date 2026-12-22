/* Combining antennas (include/fpvos_combine.h) on made-up bursts: how much of the signal over noise that is there comes out,
 * judged as the receiver does it, with one channel for a whole burst. */
#include "fpvos_combine.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define IN 15360
static uint64_t g_rnd = 1;
static double uni(void) {
    g_rnd ^= g_rnd << 13, g_rnd ^= g_rnd >> 7, g_rnd ^= g_rnd << 17;
    return (double)(g_rnd >> 11) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2.0 * log(uni() + 1e-300)) * cos(6.283185307179586 * uni()); }

typedef struct {
    double snr;        /* of an average antenna, dB, in the signal's band */
    double noise;      /* counts a part */
    double doppler;    /* Hz */
    double level[4];   /* dB: antennas are not alike */
    double nf[4];      /* dB: nor is their noise */
    double dc;         /* counts */
    int    known;      /* where the bursts are */
    uint32_t form;
} scene;

typedef struct { double best, ideal, got; int bursts; uint32_t worst_size; } result;

static int clamp(double v, int least, int most) { v = floor(v + 0.5); return v < least ? least : v > most ? most : (int)v; }

static result run(const scene *sc, int blocks) {
    enum { NT = 31, PATHS = 12 };
    static double sig[IN][2];
    static uint8_t ring[IN * 8];
    double tap[NT], tail[NT][2] = { { 0 } };
    for (int i = 0; i < NT; i++) { /* 5 MHz of 15.36 */
        const double t = i - NT / 2, x = 3.14159265358979 * t * 5.0 / 15.36;
        tap[i] = (t == 0 ? 1.0 : sin(x) / x) * 5.0 / 15.36 * (0.54 + 0.46 * cos(6.283185307 * t / NT));
    }
    const uint32_t n = sc->form == FPVOS_COMB_FOUR ? 4u : 2u;
    double fd[4][PATHS], ph[4][PATHS], amp[4], ns[4], power = 0;
    for (int i = 0; i < NT; i++) power += tap[i] * tap[i];
    for (uint32_t a = 0; a < 4; a++) {
        ns[a] = sc->noise * pow(10, sc->nf[a] / 20);
        /* the noise in the signal's band is a third of all of it */
        amp[a] = pow(10, (sc->snr + sc->level[a]) / 20) * sc->noise * sqrt(5.0 / 15.36) / sqrt(power);
        for (int p = 0; p < PATHS; p++) fd[a][p] = cos(6.283185307 * uni()), ph[a][p] = uni();
    }
    fpvos_comb c;
    fpvos_comb_init(&c, n, 1u);
    /* per burst: the sums for a fit with one channel, of each antenna, of the best sum there could be, of ours */
    double xy[6][2] = { { 0 } }, yy[6] = { 0 }, xx = 0, mean[2] = { 0 }, count = 0;
    result res = { 0, 0, 0, 0, 0 };
    const double cycle = 5.6 * 15360, len = 27 * 544 / 5.6e6 * 15.36e6;
    double due = 9000;
    for (int b = 0; b < blocks; b++) {
        const double t0 = (double)b * IN;
        static double hs[IN / 64][4][2], bb[IN][5][2];
        for (int k = 0; k < IN / 64; k++) for (uint32_t a = 0; a < 4; a++) {
            hs[k][a][0] = hs[k][a][1] = 0;
            for (int p = 0; p < PATHS; p++) {
                const double f = 6.283185307 * (ph[a][p] + fd[a][p] * sc->doppler * (t0 + 64 * k) / 15.36e6);
                hs[k][a][0] += cos(f) / sqrt(PATHS), hs[k][a][1] += sin(f) / sqrt(PATHS);
            }
        }
        for (int k = 0; k < IN; k++) {
            memmove(tail, tail[1], sizeof tail - sizeof tail[0]);
            const int on = t0 + k >= due && t0 + k < due + len;
            tail[NT - 1][0] = on ? gauss() : 0, tail[NT - 1][1] = on ? gauss() : 0;
            sig[k][0] = sig[k][1] = 0;
            for (int i = 0; i < NT; i++) sig[k][0] += tap[i] * tail[i][0], sig[k][1] += tap[i] * tail[i][1];
            double sum[2] = { 0, 0 };
            for (uint32_t a = 0; a < n; a++) {
                const double *h = hs[k / 64][a], g = amp[a];
                const double nr = ns[a] * gauss(), ni = ns[a] * gauss();
                const double re = g * (h[0] * sig[k][0] - h[1] * sig[k][1]) + nr, im = g * (h[0] * sig[k][1] + h[1] * sig[k][0]) + ni;
                const double w = g / (ns[a] * ns[a]);
                sum[0] += w * (h[0] * re + h[1] * im), sum[1] += w * (h[0] * im - h[1] * re);
                bb[k][a][0] = re, bb[k][a][1] = im;
                const int i = clamp(re + sc->dc * (1 + a), -2048, 2047), q = clamp(im - sc->dc, -2048, 2047);
                if (n == 4u) ring[8 * k + 2 * (int)a] = (uint8_t)(i >> 4), ring[8 * k + 2 * (int)a + 1] = (uint8_t)(q >> 4);
                else ring[8 * k + 4 * (int)a] = (uint8_t)i, ring[8 * k + 4 * (int)a + 1] = (uint8_t)(i >> 8),
                     ring[8 * k + 4 * (int)a + 2] = (uint8_t)q, ring[8 * k + 4 * (int)a + 3] = (uint8_t)(q >> 8);
            }
            /* the best sum, with the channel made whole: fit it with a power of the channel that changes */
            bb[k][4][0] = sum[0], bb[k][4][1] = sum[1];
        }
        fpvos_comb_cov r[4];
        int32_t w[4][4][2];
        fpvos_comb_measure(ring, sc->form, r);
        int32_t from = 1, to = 0;
        if (sc->known) from = (int32_t)((due - t0) * 5.6 / 15.36), to = from + 27 * 544;
        if (sc->known && from >= 5600) from = to = 6000;
        fpvos_comb_block(&c, r, from, to, w);
        for (int k = 0; k < 4; k++) {
            const uint32_t size = (uint32_t)fpvos_comb_size((const int32_t (*)[2])w[k], 4);
            if (size > res.worst_size) res.worst_size = size;
        }
        for (int k = 0; k < IN; k++) {
            if (t0 + k < due || t0 + k >= due + len) continue;
            int16_t y[2];
            fpvos_comb_add(ring + 8 * k, sc->form, (const int32_t (*)[2])w[k / 3840], y);
            const double sr = sig[k][0], si = sig[k][1];
            mean[0] += y[0], mean[1] += y[1], count++; /* the receiver takes DC off */
            xx += sr * sr + si * si;
            for (uint32_t a = 0; a < 6; a++) {
                const double vr = a < 5 ? bb[k][a][0] : y[0], vi = a < 5 ? bb[k][a][1] : y[1];
                if (a < 4 && a >= n) continue;
                xy[a][0] += vr * sr + vi * si, xy[a][1] += vi * sr - vr * si, yy[a] += vr * vr + vi * vi;
            }
        }
        if (t0 + IN >= due + len) {
            double snr[6], best = 0;
            if (count > 0) yy[5] -= (mean[0] * mean[0] + mean[1] * mean[1]) / count;
            for (uint32_t a = 0; a < 6; a++) {
                const double s = xx > 0 ? (xy[a][0] * xy[a][0] + xy[a][1] * xy[a][1]) / xx : 0;
                snr[a] = yy[a] > s ? s / (yy[a] - s) * 15.36 / 5 : 0; /* in the band */
                if (a < n && snr[a] > best) best = snr[a];
            }
            if (b > 20) {
                res.best += 10 * log10(best + 1e-9), res.ideal += 10 * log10(snr[4] + 1e-9), res.got += 10 * log10(snr[5] + 1e-9);
                res.bursts++;
            }
            memset(xy, 0, sizeof xy), memset(yy, 0, sizeof yy), xx = mean[0] = mean[1] = count = 0;
            due += cycle;
        }
    }
    res.best /= res.bursts, res.ideal /= res.bursts, res.got /= res.bursts;
    return res;
}

static int g_bad, g_only = -1, g_case; /* an argument: only that case */
static void check(const char *name, scene sc, double lose, double win) {
    double best = 0, ideal = 0, got = 0;
    uint32_t size = 0;
    if (g_only >= 0 && g_case++ != g_only) return;
    enum { RUNS = 6 };
    for (int i = 0; i < RUNS; i++) {
        g_rnd = 88172645463325252ull + 977ull * (uint64_t)i;
        const result r = run(&sc, 200);
        best += r.best / RUNS, ideal += r.ideal / RUNS, got += r.got / RUNS;
        if (r.worst_size > size) size = r.worst_size;
    }
    const int ok = got >= ideal - lose && got >= best + win && size < 32768u;
    printf("%-34s best antenna %5.1f dB, ideal sum %5.1f, ours %5.1f (sizes to %u)%s\n", name, best, ideal, got, size, ok ? "" : "  BAD");
    g_bad |= !ok;
}

int main(int argc, char **argv) {
    if (argc > 1) g_only = atoi(argv[1]);
    const scene two = { 5, 8, 40, { 0 }, { 0 }, 0, 1, FPVOS_COMB_TWO }, four = { 5, 24, 40, { 0 }, { 0 }, 0, 1, FPVOS_COMB_FOUR };
    scene s;
    check("two, 5 dB", two, 1.0, 0.5);
    s = two, s.snr = 15; check("two, 15 dB", s, 1.0, 1.0);
    s = two, s.noise = 1.3; check("two, noise of 1.3 counts", s, 1.0, 0.5);
    s = two, s.known = 0; check("two, bursts not known", s, 1.2, 0.3);
    check("four, 5 dB", four, 1.0, 1.5);
    s = four, s.snr = 0; check("four, 0 dB", s, 1.5, 1.0);
    s = four, s.snr = 15; check("four, 15 dB", s, 1.0, 2.0);
    s = four, s.doppler = 400; check("four, 20 m/s", s, 3.8, 4.0); /* the weights stay for 250 us: that costs some 3 dB here */
    s = four, s.doppler = 0; check("four, still", s, 1.0, 1.5);
    s = four, s.level[1] = -3, s.level[2] = -10, s.level[3] = -20; check("four, 0 -3 -10 -20 dB", s, 1.0, 0.5);
    s = four, s.nf[0] = 12; check("four, one with 12 dB more noise", s, 1.2, 1.0);
    s = four, s.dc = 12; check("four, DC offset", s, 1.5, 1.0);
    s = four, s.noise = 10.4; check("four, noise of 10 counts", s, 1.5, 1.0);
    return g_bad;
}
