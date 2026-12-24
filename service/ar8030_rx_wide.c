/*
 * ar8030_rx_wide.c — the bursts of a 10, 20 or 40 MHz link in C. See ar8030_rx_wide.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_rx_wide.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846

enum { N = AR8030_PLACES_MOST, FFT = AR8030_FFT_MOST, D = AR8030_DATA_MOST, P = AR8030_PILOTS_MOST, S = 12, L = AR8030_LDPC_N };

const ar8030_width *ar8030_width_of(int mhz) {
    static const ar8030_width k_10 = { 866, 433, 1024, 64, 768, 48 }, k_20 = { 1730, 865, 2048, 128, 1536, 96 };
    return mhz == 10 ? &k_10 : mhz == 20 || mhz == 40 ? &k_20 : NULL;
}

const int8_t ar8030_rates_wide[AR8030_RATES_WIDE] = { 6, 8, 3, 5, 0, -1, 10 };

/* From recordings of all seven rates, 6 to 63 bursts each at 10 MHz and 60 to 89 at 20 and 40 (24 of MCS 8): no other tone differs
 * between them in every burst. */
const ar8030_mark_wide ar8030_marks_10m[AR8030_MARKS_10M] = {
    { -391, 117 }, { -371, 10 }, { -349, 10 }, { -243, 117 }, { -184, 64 }, { -158, 117 }, { -155, 51 },
    { -112, 32 }, { -84, 60 }, { -60, 117 }, { 59, 76 }, { 73, 32 }, { 85, 60 }, { 164, 10 }, { 172, 60 },
    { 210, 10 }, { 284, 63 }, { 289, 117 }, { 299, 60 }, { 300, 76 }, { 309, 95 }, { 335, 76 }, { 355, 117 },
    { 363, 63 }, { 369, 64 }, { 381, 10 }, { 400, 32 },
};

const ar8030_mark_wide ar8030_marks_20m[AR8030_MARKS_20M] = {
    { 16, 10 }, { 42, 51 }, { 55, 117 }, { 57, 117 }, { 63, 76 }, { 84, 51 }, { 117, 10 }, { 119, 10 },
    { 132, 117 }, { 172, 117 }, { 189, 10 }, { 190, 51 }, { 248, 32 }, { 254, 117 }, { 264, 32 }, { 275, 76 },
    { 282, 67 }, { 317, 10 }, { 318, 95 }, { 321, 67 }, { 343, 117 }, { 382, 63 }, { 464, 60 }, { 474, 51 },
    { 475, 10 }, { 484, 117 }, { 505, 67 }, { 536, 10 }, { 556, 63 }, { 561, 63 }, { 565, 10 }, { 581, 10 },
    { 600, 63 }, { 605, 32 }, { 614, 64 }, { 618, 10 }, { 626, 10 }, { 637, 117 }, { 640, 63 }, { 641, 117 },
    { 652, 10 }, { 685, 64 }, { 688, 10 }, { 693, 95 }, { 697, 67 }, { 698, 32 }, { 708, 95 }, { 711, 10 },
    { 741, 60 }, { 787, 76 }, { 794, 67 }, { 813, 51 }, { 819, 117 }, { 828, 64 }, { 832, 67 }, { 841, 95 },
};

static ar8030_cf mul(ar8030_cf a, ar8030_cf b) { return (ar8030_cf){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; }
static ar8030_cf conj_mul(ar8030_cf a, ar8030_cf b) { return (ar8030_cf){ a.re * b.re + a.im * b.im, a.re * b.im - a.im * b.re }; }
static ar8030_cf turn(double angle) { return (ar8030_cf){ (float)cos(angle), (float)sin(angle) }; }

/* The pilots follow ar8030_gen_pilots_5m()'s rule; their signs start 144 places on at 5 MHz, 96 at 10, 0 at 20 and 40. The data tones'
 * signs are ar8030_tone_signs()'s sequence at (tone - symbol), at 20 and 40 MHz 432 places before. */
void ar8030_tones_wide(int mhz, uint16_t *pilots, int8_t *signs, uint16_t *data, uint8_t *in_phase, uint8_t *quadrature) {
    const ar8030_width *w = ar8030_width_of(mhz);
    const int start = mhz >= 20 ? 0 : 96, before = mhz >= 20 ? 432 : 0;
    enum { PERIOD = 2047 };
    uint8_t a[PERIOD] = { 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0 }, b[PERIOD] = { 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0 };
    for (int i = 11; i < PERIOD; i++) {
        a[i] = a[i - 2] ^ a[i - 3] ^ a[i - 10] ^ a[i - 11];
        b[i] = b[i - 11] ^ b[i - 2];
    }
    for (int s = 0; s < 24; s++) {
        const int j = s + 2, p = j / 2, even = j % 2 == 0;
        const int phi = even ? 1903 + 1364 * p / 3 : 1903 + 1364 * (p - 1) / 3 - (p % 3 == 1);
        const int parity = even ? p % 3 != 2 : p % 3 == 2;
        int m = 0, np = 0, nd = 0;
        for (int t = 1 - w->mid; t < w->mid; t++) {
            if (t == 0) continue;
            if ((t + 864) % 9 == (8 + 3 * p) % 9) {
                if ((t + 864) % 2 == parity && np < w->pilots) {
                    pilots[s * w->pilots + np] = (uint16_t)(t + w->mid);
                    signs[s * w->pilots + np++] = a[(phi + start + m) % PERIOD] ? 1 : -1;
                }
                m++;
            } else {
                const uint8_t q = b[(t - s - before + PERIOD) % PERIOD];
                data[s * w->data + nd] = (uint16_t)(t + w->mid);
                quadrature[s * w->data + nd] = q;
                in_phase[s * w->data + nd++] = q ^ (uint8_t)(s % 2 == 0);
            }
        }
    }
}

/* The prefixes' sums over symbols 1..26: the best place, and the fraction of a tone the carrier is off by */
static int find_symbols(const ar8030_width *w, const ar8030_cf *x, int n, int at, int reach, float *eps) {
    const int sym = w->fft + w->cp;
    float best = 0.0f;
    int found = -1;
    for (int o = at - reach < 0 ? 0 : at - reach; o <= at + reach && o + 27 * sym <= n; o++) {
        double re = 0.0, im = 0.0;
        for (int s = 1; s < 27; s++) {
            const ar8030_cf *v = x + o + s * sym;
            for (int i = 0; i < w->cp; i += 2) {
                const ar8030_cf c = conj_mul(v[i], v[i + w->fft]);
                re += c.re;
                im += c.im;
            }
        }
        const float power = (float)(re * re + im * im);
        if (power > best) best = power, found = o, *eps = (float)(atan2(im, re) / (2.0 * PI_D));
    }
    return found;
}

/* The channel from the two header symbols, whose squares do not depend on their bits. Its sign stays open. */
static void channel(const ar8030_width *wd, const ar8030_cf (*y)[N], int dc, ar8030_cf h[N]) {
    static const float k_window[6] = { 1.0f, 0.93301f, 0.75f, 0.5f, 0.25f, 0.06699f };
    static ar8030_cf q[N], smooth[N];
    static float p[N], p_out[N];
    for (int t = 0; t < wd->places; t++) {
        const ar8030_cf a = mul(y[1][t], y[1][t]), b = mul(y[2][t], y[2][t]);
        const int none = t == 0 || t == wd->mid || abs(t - dc) < 3; /* not sent, or the radio's own DC */
        q[t] = none ? (ar8030_cf){ 0.0f, 0.0f } : (ar8030_cf){ a.re + b.re, a.im + b.im };
        p[t] = hypotf(q[t].re, q[t].im) / 2.0f;
    }
    for (int t = 0; t < wd->places; t++) {
        float power = 0.0f, by = 0.0f;
        smooth[t] = (ar8030_cf){ 0.0f, 0.0f };
        for (int k = -5; k <= 5; k++) {
            if (t + k < 0 || t + k >= wd->places || p[t + k] == 0.0f) continue;
            const float w = k_window[abs(k)];
            smooth[t].re += w * q[t + k].re;
            smooth[t].im += w * q[t + k].im;
            power += w * p[t + k];
            by += w;
        }
        p_out[t] = sqrtf(by > 0.0f ? power / by : 0.0f);
    }
    double last = atan2(smooth[0].im, smooth[0].re), angle = last;
    for (int t = 0; t < wd->places; t++) {
        const double now = atan2(smooth[t].im, smooth[t].re);
        angle += remainder(now - last, 2.0 * PI_D);
        last = now;
        const ar8030_cf u = turn(angle / 2.0);
        h[t] = (ar8030_cf){ p_out[t] * u.re, p_out[t] * u.im };
    }
}

static int decode_half(int mhz, const ar8030_cf (*z)[N], const float weight[N], const float *size, int half, int pair_passes, const uint16_t *data, const uint8_t *in_phase,
                       const uint8_t *quadrature, ar8030_burst_wide *b) {
    static uint32_t map[AR8030_WORDS_WIDE * L];
    static int16_t air[AR8030_WORDS_WIDE * L];
    static uint8_t white[AR8030_BYTES_WIDE * 8];
    const int tones = ar8030_width_of(mhz)->data, words = ar8030_interleaver_wide(mhz, b->mcs, map);
    const int own = b->mcs == -1 ? tones / 2 : tones, held = words * L / (S * own), each = held / 2; /* MCS -1: each bit on two tones */
    const ar8030_ldpc_rate rate = b->mcs == 10 ? AR8030_LDPC_R23 : b->mcs == 8 || b->mcs == 5 ? AR8030_LDPC_R34 : AR8030_LDPC_R12;
    const int k = L - ar8030_ldpc_checks(rate), hopeless = b->mcs <= 0 ? 500 : rate == AR8030_LDPC_R12 ? 440 : rate == AR8030_LDPC_R34 ? 260 : 330;
    /* The outer point to 3/4 of the DSP's limit */
    const float outer = held == 1 ? 1.0f : held == 2 ? 1.0f / sqrtf(2.0f) : held == 4 ? 3.0f / sqrtf(10.0f) : 7.0f / sqrtf(42.0f), border = held == 4 ? 2.0f / sqrtf(10.0f) : 4.0f / sqrtf(42.0f);
    memset(air, 0, sizeof air);
    b->words = words;
    for (int s = 0; s < S; s++) {
        for (int j = 0; j < tones; j++) {
            const int at = (s + half * S) * tones + j, t = data[at];
            const float scale = 0.75f * AR8030_SOFT_LIMIT / outer * weight[t] * size[s + half * S];
            for (int a = 0; a < 2; a++) {
                const float v = a ? z[s + half * S][t].im : z[s + half * S][t].re, over = fabsf(v) - border;
                if (held == 1) {
                    const float x = (in_phase[at] ? v : -v) * scale;
                    if (a == 0) air[s * own + j % own] += (int16_t)lroundf(x > AR8030_SOFT_LIMIT ? AR8030_SOFT_LIMIT : x < -AR8030_SOFT_LIMIT ? -AR8030_SOFT_LIMIT : x);
                    continue;
                }
                const float soft[3] = { (a ? quadrature : in_phase)[at] ? v : -v, over, fabsf(over) - border / 2.0f };
                for (int i = 0; i < each; i++) {
                    const float x = soft[i] * scale;
                    air[(s * tones + j) * held + a * each + i] = (int16_t)lroundf(x > AR8030_SOFT_LIMIT ? AR8030_SOFT_LIMIT : x < -AR8030_SOFT_LIMIT ? -AR8030_SOFT_LIMIT : x);
                }
            }
        }
    }
    ar8030_data_scrambler(white, (size_t)(words * k));
    memset(b->data[half], 0, sizeof b->data[half]);
    int left = 0;
    for (int p = 0; p < words / 2; p++) {
        int16_t llr[2][L];
        uint8_t bits[2][L];
        int first[2], most = pair_passes, took = 0;
        for (int v = 0; v < 2; v++) {
            const uint32_t *m = map + (p + v * words / 2) * L;
            for (int i = 0; i < L; i++) {
                llr[v][i] = i < k ? (int16_t)-air[m[i]] : air[m[i]];
                bits[v][i] = llr[v][i] < 0;
            }
            first[v] = ar8030_ldpc_syndrome_at(rate, bits[v], NULL, NULL);
        }
        if (first[0] > hopeless && first[1] > hopeless) most = 0;
        for (int v = 0; v < 2; v++) {
            const int w = p + v * words / 2;
            int fails = first[v], n = 0;
            while (fails && n < most) {
                n++;
                fails = ar8030_ldpc_decode_word_at(rate, llr[v], NULL, n, bits[v], NULL);
            }
            took = n > took ? n : took;
            b->fails[half][w] = fails;
            left += fails != 0;
            for (int i = 0; i < k; i++) b->data[half][(w * k + i) / 8] |= (uint8_t)((bits[v][i] ^ white[w * k + i]) << (7 - (w * k + i) % 8));
        }
        b->passes[half][p] = took;
    }
    return left;
}

int ar8030_receive_wide(int mhz, const ar8030_cf *x, int n, int at, int reach, int pair_passes, ar8030_burst_wide *b) {
    static uint16_t pilots[24 * P], data[24 * D];
    static int8_t signs[24 * P];
    static uint8_t in_phase[24 * D], quadrature[24 * D];
    static int ready;
    static ar8030_cf bins[27][FFT], y[27][N], h[N], best_h[N];
    static float weight[N];
    const ar8030_width *w = ar8030_width_of(mhz);
    if (!w) return -1;
    const int sym = w->fft + w->cp, places = w->places, mid = w->mid, np = w->pilots;
    const int own = mhz == 40 ? 22 : 44; /* the radio's DC, 480 kHz above the link's carrier */
    if (ready != mhz) ar8030_tones_wide(mhz, pilots, signs, data, in_phase, quadrature);
    ready = mhz;
    float eps = 0.0f;
    const int o = find_symbols(w, x, n, at, reach, &eps);
    if (o < 0) return -1;
    for (int s = 0; s < 27; s++) {
        const int from = o + s * sym + w->cp / 2;
        for (int i = 0; i < w->fft; i++) bins[s][i] = mul(x[from + i], turn(-2.0 * PI_D * eps * (from + i - o) / w->fft));
        ar8030_fft(bins[s], w->fft);
    }
    /* Which whole tone, by the pilots */
    b->coherence = 0.0f;
    int whole = 0;
    for (int shift = -2; shift <= 2; shift++) {
        for (int s = 0; s < 27; s++) for (int t = 0; t < places; t++) y[s][t] = mul(bins[s][(t - mid + shift + w->fft) % w->fft], turn(2.0 * PI_D * (t - mid) * (w->cp / 2) / w->fft));
        channel(w, (const ar8030_cf (*)[N])y, mid + own - shift, h);
        double got = 0.0, all = 1e-20;
        for (int s = 0; s < 24; s++) {
            ar8030_cf sum = { 0.0f, 0.0f };
            for (int j = s * np; j < (s + 1) * np; j++) {
                const ar8030_cf v = conj_mul(h[pilots[j]], y[3 + s][pilots[j]]);
                sum.re += signs[j] * v.re;
                sum.im += signs[j] * v.im;
                all += hypotf(v.re, v.im);
            }
            got += hypotf(sum.re, sum.im);
        }
        if (got / all > b->coherence) b->coherence = (float)(got / all), whole = shift, memcpy(best_h, h, sizeof h);
    }
    if (b->coherence < 0.4f) return -1;
    b->at = o;
    b->carrier = eps + (float)whole;
    float mean = 1e-20f;
    for (int t = 0; t < places; t++) mean += (weight[t] = best_h[t].re * best_h[t].re + best_h[t].im * best_h[t].im) / places;
    for (int s = 0; s < 27; s++) {
        for (int t = 0; t < places; t++) {
            const ar8030_cf v = conj_mul(best_h[t], mul(bins[s][(t - mid + whole + w->fft) % w->fft], turn(2.0 * PI_D * (t - mid) * (w->cp / 2) / w->fft)));
            y[s][t] = (ar8030_cf){ v.re / (weight[t] + mean * 1e-3f), v.im / (weight[t] + mean * 1e-3f) };
        }
    }
    const int dc = mid + own - whole;
    for (int t = 0; t < places; t++) { /* what is left of the radio's DC spoils the tones beside it, by up to 19 dB */
        const int away = abs(t - dc);
        weight[t] = weight[t] / mean > 2.0f ? 2.0f : weight[t] / mean;
        weight[t] *= away < 2 ? 0.0f : away < 4 ? 0.25f : 1.0f;
    }
    /* Each symbol's turn, tilt and size by its pilots; the burst's sign too */
    double sign = 0.0, noise = 0.0;
    float sizes[24], most_size = 1e-20f;
    for (int s = 0; s < 24; s++) {
        ar8030_cf sum = { 0.0f, 0.0f };
        for (int j = s * np; j < (s + 1) * np; j++) sum.re += signs[j] * y[3 + s][pilots[j]].re, sum.im += signs[j] * y[3 + s][pilots[j]].im;
        const double size = hypot(sum.re, sum.im) / np + 1e-6, angle = atan2(sum.im, sum.re);
        sizes[s] = (float)size;
        most_size = sizes[s] > most_size ? sizes[s] : most_size;
        if (s == 0) sign = sum.re < 0.0f ? -1.0 : 1.0;
        double xx = 0.0, xa = 0.0;
        for (int j = s * np; j < (s + 1) * np; j++) {
            const ar8030_cf v = mul(y[3 + s][pilots[j]], turn(-angle));
            const double f = pilots[j] - mid;
            xx += f * f;
            xa += f * signs[j] * v.im / size;
        }
        for (int t = 0; t < places; t++) {
            const ar8030_cf v = mul(y[3 + s][t], turn(-angle - xa / xx * (t - mid)));
            y[3 + s][t] = (ar8030_cf){ (float)(v.re / size), (float)(v.im / size) };
        }
    }
    double along = 0.0, all_of = 1e-20;
    for (int t = 0; t < places; t++) {
        const ar8030_cf v = y[0][t];
        const double by = weight[t];
        b->sym0[t] = t == 0 || t == mid ? 0 : sign * v.re < 0.0 ? -1 : 1;
        along += by * v.re * v.re;
        all_of += by * (v.re * v.re + v.im * v.im);
    }
    b->sym0_fit = (float)(along / all_of);
    /* What the header's channel left at each tone: the pilots of the burst, a third of the tones have one, over 9 tones */
    static ar8030_cf rest[N];
    for (int t = 0; t < places; t++) {
        ar8030_cf sum = { 0.0f, 0.0f };
        int count = 0;
        for (int j = 0; j < 24 * np; j++) {
            if (abs(pilots[j] - t) > 4) continue;
            sum.re += signs[j] * y[3 + j / np][pilots[j]].re;
            sum.im += signs[j] * y[3 + j / np][pilots[j]].im;
            count++;
        }
        const float size = (sum.re * sum.re + sum.im * sum.im) / (float)(count ? count : 1) + 1e-9f;
        rest[t] = (ar8030_cf){ sum.re / size, sum.im / size };
    }
    for (int s = 0; s < 24; s++) for (int t = 0; t < places; t++) y[3 + s][t] = conj_mul(rest[t], y[3 + s][t]);
    for (int j = 0; j < 24 * np; j++) {
        const ar8030_cf v = y[3 + j / np][pilots[j]];
        noise += (signs[j] * v.re - 1.0) * (signs[j] * v.re - 1.0) + v.im * v.im;
    }
    b->snr_db = (float)(-10.0 * log10(noise / (24 * np) + 1e-9));
    for (int s = 0; s < 24; s++) sizes[s] = sizes[s] * sizes[s] / (most_size * most_size); /* a weaker symbol counts less, as on the DSP */
    double most = -1e9;
    const ar8030_mark_wide *mark = mhz >= 20 ? ar8030_marks_20m : ar8030_marks_10m;
    for (int r = 0; r < AR8030_RATES_WIDE; r++) {
        double score = 0.0;
        int wrong = 0;
        for (int m = 0; m < (mhz >= 20 ? AR8030_MARKS_20M : AR8030_MARKS_10M); m++) {
            const double v = sign * y[1][mark[m].tone + mid].re * (mark[m].positive >> r & 1 ? 1.0 : -1.0);
            score += v;
            wrong += v < 0.0;
        }
        if (score > most) most = score, b->mcs = ar8030_rates_wide[r], b->marks_wrong = wrong;
    }
    for (int half = 0; half < 2; half++) (void)decode_half(mhz, (const ar8030_cf (*)[N])y + 3, weight, sizes, half, pair_passes ? pair_passes : 6, data, in_phase, quadrature, b);
    return 0;
}
