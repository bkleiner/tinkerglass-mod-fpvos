/*
 * ar8030_dsp_rx.c — Fixed-point-ready AR8030 OFDM RX & direct uplink TX DSP chain.
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/phy.cpp & decode.cpp
 * (GPL-2.0-or-later), extended to 4-antenna MRC and Q15 polyphase resampling
 * for the DJI Goggles 3 Sparrow2 (C5) CEVA-XC DSP.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_dsp_rx.h"
#include "ar8030_fastmath.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#define PI_D 3.14159265358979323846

static double bessel_i0(double x) {
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 40; k++) {
        double v = x / (2.0 * (double)k);
        term *= v * v;
        sum += term;
    }
    return sum;
}

int ar8030_resampler_init(ar8030_resampler *r, int up, int down, int taps_per_phase) {
    if (!r || up <= 0 || down <= 0 || taps_per_phase < 4) return -1;
    memset(r, 0, sizeof *r);

    int total = up * taps_per_phase;
    if ((total & 1) == 0) total++;
    int half = total / 2;
    double max_ud = (double)(up > down ? up : down);
    double fc = 0.90 / max_ud; /* slight guard against aliasing near Nyquist */
    double beta = 7.5;
    double i0b = bessel_i0(beta);

    double *proto = calloc((size_t)total, sizeof(double));
    if (!proto) return -2;

    double sum = 0.0;
    for (int i = 0; i < total; i++) {
        double m = (double)(i - half);
        double a = PI_D * fc * m;
        double sinc = (m == 0.0) ? 1.0 : (sin(a) / a);
        double u = 2.0 * (double)i / (double)(total - 1) - 1.0;
        double arg = 1.0 - u * u;
        double win = bessel_i0(beta * sqrt(arg > 0.0 ? arg : 0.0)) / i0b;
        proto[i] = fc * sinc * win;
        sum += proto[i];
    }

    r->phase_q15 = calloc((size_t)up * (size_t)taps_per_phase, sizeof(int16_t));
    if (!r->phase_q15) {
        free(proto);
        return -3;
    }

    /* Normalize each polyphase branch to unity DC gain in Q15 (sum == 32768). */
    for (int p = 0; p < up; p++) {
        double psum = 0.0;
        for (int k = 0; k < taps_per_phase; k++) {
            int idx = k * up + p;
            if (idx < total) psum += proto[idx];
        }
        double scale = (psum > 1e-12) ? (32768.0 / psum) : (32768.0 * (double)up / sum);
        for (int k = 0; k < taps_per_phase; k++) {
            int idx = k * up + p;
            double v = (idx < total) ? (proto[idx] * scale) : 0.0;
            long q = lround(v);
            if (q > 32767) q = 32767;
            if (q < -32768) q = -32768;
            r->phase_q15[(size_t)p * (size_t)taps_per_phase + (size_t)k] = (int16_t)q;
        }
    }

    free(proto);
    r->up = up;
    r->down = down;
    r->taps_per_phase = taps_per_phase;
    r->half_taps = half;
    return 0;
}

void ar8030_resampler_free(ar8030_resampler *r) {
    if (!r) return;
    free(r->phase_q15);
    memset(r, 0, sizeof *r);
}

size_t ar8030_resample_ci16_to_cf(const ar8030_resampler *r,
                                  const ar8030_ci16 *in, size_t in_len,
                                  ar8030_cf *out, size_t out_cap) {
    if (!r || !r->phase_q15 || !in || !out || !in_len || !out_cap) return 0;

    size_t max_out = (size_t)(((uint64_t)in_len * (uint64_t)r->up) / (uint64_t)r->down);
    if (max_out > out_cap) max_out = out_cap;

    const int up = r->up;
    const int down = r->down;
    const int nt = r->taps_per_phase;
    const int half = r->half_taps;
    const float inv_q15 = 1.0f / 32768.0f;

    for (size_t m = 0; m < max_out; m++) {
        int64_t t = (int64_t)m * (int64_t)down + half;
        /* Center input index + polyphase branch */
        int64_t base_k = t / up;
        int phase = (int)(t - base_k * up);
        const int16_t *h = r->phase_q15 + (size_t)phase * (size_t)nt;

        int64_t acc_i = 0, acc_q = 0;
        for (int k = 0; k < nt; k++) {
            int64_t idx = base_k - k;
            if (idx >= 0 && (size_t)idx < in_len) {
                int32_t tap = h[k];
                acc_i += (int64_t)in[idx].i * tap;
                acc_q += (int64_t)in[idx].q * tap;
            }
        }
        out[m].re = (float)acc_i * inv_q15;
        out[m].im = (float)acc_q * inv_q15;
    }
    return max_out;
}

size_t ar8030_resample_cf_to_ci16(const ar8030_resampler *r,
                                  const ar8030_cf *in, size_t in_len,
                                  ar8030_ci16 *out, size_t out_cap,
                                  float gain) {
    if (!r || !r->phase_q15 || !in || !out || !in_len || !out_cap) return 0;

    size_t max_out = (size_t)(((uint64_t)in_len * (uint64_t)r->up) / (uint64_t)r->down);
    if (max_out > out_cap) max_out = out_cap;

    const int up = r->up;
    const int down = r->down;
    const int nt = r->taps_per_phase;
    const int half = r->half_taps;
    const double scale = (double)gain / 32768.0;

    for (size_t m = 0; m < max_out; m++) {
        int64_t t = (int64_t)m * (int64_t)down + half;
        int64_t base_k = t / up;
        int phase = (int)(t - base_k * up);
        const int16_t *h = r->phase_q15 + (size_t)phase * (size_t)nt;

        double acc_i = 0.0, acc_q = 0.0;
        for (int k = 0; k < nt; k++) {
            int64_t idx = base_k - k;
            if (idx >= 0 && (size_t)idx < in_len) {
                double tap = (double)h[k];
                acc_i += (double)in[idx].re * tap;
                acc_q += (double)in[idx].im * tap;
            }
        }
        long qi = lround(acc_i * scale);
        long qq = lround(acc_q * scale);
        if (qi > 32767) qi = 32767;
        if (qi < -32768) qi = -32768;
        if (qq > 32767) qq = 32767;
        if (qq < -32768) qq = -32768;
        out[m].i = (int16_t)qi;
        out[m].q = (int16_t)qq;
    }
    return max_out;
}

void ar8030_nco_shift_ci16(ar8030_ci16 *iq, size_t len, double freq_hz, double fs_hz) {
    if (!iq || len == 0 || fs_hz <= 0.0 || freq_hz == 0.0) return;
    const double step = 2.0 * PI_D * freq_hz / fs_hz;
    const double cr_step = cos(step);
    const double ci_step = sin(step);
    double cr = 1.0, ci = 0.0;

    for (size_t n = 0; n < len; n++) {
        if ((n & 1023u) == 0u && n > 0u) {
            double phi = step * (double)n;
            cr = cos(phi);
            ci = sin(phi);
        }
        double xr = (double)iq[n].i;
        double xi = (double)iq[n].q;
        long yr = lround(xr * cr - xi * ci);
        long yi = lround(xr * ci + xi * cr);
        if (yr > 32767) yr = 32767;
        if (yr < -32768) yr = -32768;
        if (yi > 32767) yi = 32767;
        if (yi < -32768) yi = -32768;
        iq[n].i = (int16_t)yr;
        iq[n].q = (int16_t)yi;

        double ncr = cr * cr_step - ci * ci_step;
        double nci = cr * ci_step + ci * cr_step;
        cr = ncr;
        ci = nci;
    }
}

int ar8030_ddc_init(ar8030_ddc *d, int up, int down, int taps) {
    if (!d || up <= 0 || down <= 0 || taps < 8 || taps > 256 || (taps & 7)) return -1;
    memset(d, 0, sizeof *d);
    int total = up * taps + 1;
    int half = up * taps / 2;
    double fc = 1.0 / (double)(up > down ? up : down);
    const double beta = 4.5;
    const double i0b = bessel_i0(beta);
    d->h = calloc((size_t)up * (size_t)taps, sizeof(int16_t));
    d->work = calloc(2u * ((size_t)taps + 1024u + 8u), sizeof(int16_t));
    if (!d->h || !d->work) {
        ar8030_ddc_free(d);
        return -2;
    }
    for (int p = 0; p < up; p++) {
        double v[256], sum = 0.0;
        for (int k = 0; k < taps; k++) {
            double m = (double)(k * up + p - half);
            double a = PI_D * fc * m;
            double u = 2.0 * m / (double)(total - 1);
            double arg = 1.0 - u * u;
            v[k] = (m == 0.0 ? 1.0 : sin(a) / a) * bessel_i0(beta * sqrt(arg > 0.0 ? arg : 0.0)) / i0b;
            sum += v[k];
        }
        for (int k = 0; k < taps; k++) d->h[p * taps + (taps - 1 - k)] = (int16_t)lround(32767.0 * v[k] / sum);
    }
    d->up = up;
    d->down = down;
    d->taps = taps;
    d->half = half;
    return 0;
}

void ar8030_ddc_free(ar8030_ddc *d) {
    if (!d) return;
    free(d->h);
    free(d->work);
    memset(d, 0, sizeof *d);
}

static inline int16_t sat16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v)); }

/* 64 samples times a Q15 turn, scaled up by `sh` bits, into separate I and Q rows. */
static void ddc_mix64(const ar8030_ci16 *restrict v, size_t n, int sh, float cr, float ci,
                      const float *restrict tr, const float *restrict ti,
                      int16_t *restrict yr, int16_t *restrict yi) {
    int16_t pr[64], pi[64];
    for (int k = 0; k < 64; k++) {
        pr[k] = (int16_t)((cr * tr[k] - ci * ti[k]) * 32767.0f);
        pi[k] = (int16_t)((cr * ti[k] + ci * tr[k]) * 32767.0f);
    }
    size_t k = 0;
#ifdef __ARM_NEON
    const int16x8_t up = vdupq_n_s16((int16_t)sh);
    for (; k + 8u <= n; k += 8u) {
        int16x8x2_t x = vld2q_s16(&v[k].i);
        int16x8_t xr = vshlq_s16(x.val[0], up), xi = vshlq_s16(x.val[1], up);
        int16x8_t wr = vld1q_s16(pr + k), wi = vld1q_s16(pi + k);
        vst1q_s16(yr + k, vqsubq_s16(vqrdmulhq_s16(xr, wr), vqrdmulhq_s16(xi, wi)));
        vst1q_s16(yi + k, vqaddq_s16(vqrdmulhq_s16(xr, wi), vqrdmulhq_s16(xi, wr)));
    }
#endif
    for (; k < n; k++) {
        int32_t xr = v[k].i * (1 << sh), xi = v[k].q * (1 << sh);
        yr[k] = sat16(((xr * pr[k] + 16384) >> 15) - ((xi * pi[k] + 16384) >> 15));
        yi[k] = sat16(((xr * pi[k] + 16384) >> 15) + ((xi * pr[k] + 16384) >> 15));
    }
    for (; k < 64u; k++) yr[k] = yi[k] = 0;
}

static void ddc_fir(const int16_t *restrict r, const int16_t *restrict i, const int16_t *restrict h, int nt,
                    int32_t *sr, int32_t *si) {
#ifdef __ARM_NEON
    int32x4_t r0 = vdupq_n_s32(0), r1 = r0, i0 = r0, i1 = r0;
    for (int k = 0; k < nt; k += 8) {
        int16x8_t c = vld1q_s16(h + k), a = vld1q_s16(r + k), b = vld1q_s16(i + k);
        r0 = vmlal_s16(r0, vget_low_s16(a), vget_low_s16(c));
        i0 = vmlal_s16(i0, vget_low_s16(b), vget_low_s16(c));
        r1 = vmlal_s16(r1, vget_high_s16(a), vget_high_s16(c));
        i1 = vmlal_s16(i1, vget_high_s16(b), vget_high_s16(c));
    }
    int32x4_t rs = vaddq_s32(r0, r1), is = vaddq_s32(i0, i1);
    int32x2_t t = vpadd_s32(vpadd_s32(vget_low_s32(rs), vget_high_s32(rs)),
                            vpadd_s32(vget_low_s32(is), vget_high_s32(is)));
    *sr = vget_lane_s32(t, 0);
    *si = vget_lane_s32(t, 1);
#else
    int32_t a = 0, b = 0;
    for (int k = 0; k < nt; k++) {
        a += (int32_t)r[k] * h[k];
        b += (int32_t)i[k] * h[k];
    }
    *sr = a;
    *si = b;
#endif
}

size_t ar8030_ddc_run(ar8030_ddc *d, const ar8030_ci16 *in, size_t in_len, double nco_hz, double fs_hz,
                      ar8030_cf *out, size_t out_cap) {
    enum { BLK = 64, CHUNK = 1024 };
    if (!d || !d->h || !in || !out || in_len == 0 || fs_hz <= 0.0) return 0;
    const int nt = d->taps;
    int16_t *restrict xr = d->work;
    int16_t *restrict xi = d->work + nt + CHUNK + 8;
    memset(xr, 0, (size_t)nt * sizeof *xr);
    memset(xi, 0, (size_t)nt * sizeof *xi);

    /* Use the 16 bits: the converter gives 12, and the mixer can grow a component by sqrt(2). */
    int lo = 0, hi = 0;
    const int16_t *raw = &in[0].i;
    for (size_t k = 0; k < 2u * in_len; k++) {
        int v = raw[k];
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    int peak = -lo > hi ? -lo : hi, sh = 0;
    d->peak = peak;
    int mlo = 0, mhi = 0;
    for (size_t k = 2u * (in_len / 4u); k < 2u * (in_len - in_len / 4u); k++) {
        int v = raw[k];
        if (v < mlo) mlo = v;
        if (v > mhi) mhi = v;
    }
    d->peak_mid = -mlo > mhi ? -mlo : mhi;
    while (sh < 6 && (peak << (sh + 1)) < 23000) sh++;
    const float scale = 1.0f / (32767.0f * (float)(1 << sh));

    const double step = 2.0 * PI_D * nco_hz / fs_hz;
    float tr[BLK], ti[BLK];
    for (int k = 0; k < BLK; k++) {
        tr[k] = (float)cos(step * k);
        ti[k] = (float)sin(step * k);
    }

    size_t n_out = (size_t)(((uint64_t)in_len * (uint64_t)d->up) / (uint64_t)d->down);
    if (n_out > out_cap) n_out = out_cap;
    int64_t base = d->half / d->up; /* newest input sample of output m */
    int phase = d->half % d->up;
    const int dq = d->down / d->up, dr = d->down % d->up;
    size_t m = 0;
    /* A cache-sized piece of input at a time, `nt` samples of history kept in front of it. */
    for (size_t c0 = 0; m < n_out; c0 += CHUNK) {
        for (size_t b = 0; b < CHUNK; b += BLK) {
            size_t at = c0 + b;
            size_t n = at >= in_len ? 0 : (in_len - at < BLK ? in_len - at : BLK);
            if (n) {
                float cr, ci;
                ar8030_fast_sincos((float)remainder(step * (double)at, 2.0 * PI_D), &ci, &cr);
                ddc_mix64(in + at, n, sh, cr, ci, tr, ti, xr + nt + b, xi + nt + b);
            } else {
                memset(xr + nt + b, 0, BLK * sizeof *xr);
                memset(xi + nt + b, 0, BLK * sizeof *xi);
            }
        }
        const int64_t last = (int64_t)(c0 + CHUNK);
        for (; m < n_out && base < last; m++) {
            const int64_t at = base - (int64_t)c0 + 1;
            int32_t sr, si;
            ddc_fir(xr + at, xi + at, d->h + (size_t)phase * (size_t)nt, nt, &sr, &si);
            out[m].re = (float)sr * scale;
            out[m].im = (float)si * scale;
            base += dq;
            phase += dr;
            if (phase >= d->up) {
                phase -= d->up;
                base++;
            }
        }
        memmove(xr, xr + CHUNK, (size_t)nt * sizeof *xr);
        memmove(xi, xi + CHUNK, (size_t)nt * sizeof *xi);
    }
    return n_out;
}

void ar8030_slot_ddc_init(ar8030_slot_ddc *d) {
    enum { UP = AR8030_SLOT_PHASES, NT = AR8030_SLOT_TAPS };
    const double beta = 4.5, i0b = bessel_i0(beta);
    for (int p = 0; p < UP; p++) {
        double v[NT], sum = 0.0;
        for (int k = 0; k < NT; k++) {
            double m = (double)k - 0.5 * (NT - 1), a = PI_D * m / 2.0, u = 2.0 * m / NT;
            v[k] = sin(a) / a * bessel_i0(beta * sqrt(1.0 - u * u)) / i0b;
            sum += v[k];
        }
        d->first[p] = 2 * p - (NT - 1);
        /* Up by 480 kHz, less the turn that is left for later (fpvos_tab_word() has it too: 96 / 35 / 32 a sample, in whole
         * 32nds); conjugated */
        const int at = p * 96 / 35 % 32;
        for (int k = 0; k < NT; k++) {
            double w = 2.0 * PI_D * (3.0 * (d->first[p] + k) / 70.0 - at / 32.0), g = 32767.0 * v[k] / sum;
            d->c_re[p][k] = (int16_t)floor(g * cos(w) + 0.5);
            d->c_im[p][k] = (int16_t)floor(-g * sin(w) + 0.5);
        }
        d->rot_re[p] = (float)cos(2.0 * PI_D * at / 32.0);
        d->rot_im[p] = (float)sin(2.0 * PI_D * at / 32.0);
    }
}

void ar8030_slot_ddc_run(const ar8030_slot_ddc *d, const ar8030_ci16 *in, ar8030_ci16 out[AR8030_SLOT_OUT]) {
    for (int t = 0; t < AR8030_SLOT_IN / AR8030_SLOT_PIECE; t++) {
        for (int p = 0; p < AR8030_SLOT_PHASES; p++) {
            for (int n = 0; n < AR8030_SLOT_LANES; n++) {
                const ar8030_ci16 *x = in + t * AR8030_SLOT_PIECE + n * AR8030_SLOT_STEP + d->first[p];
                int sr = 0, si = 0;
                for (int k = 0; k < AR8030_SLOT_TAPS; k++) {
                    int xr = x[k].i * AR8030_SLOT_DDC_GAIN, xi = x[k].q * AR8030_SLOT_DDC_GAIN;
                    int cr = d->c_re[p][k], ci = d->c_im[p][k];
                    sr += (xr * cr + xi * ci) >> 15;
                    si += (xi * cr - xr * ci) >> 15;
                }
                out->i = (int16_t)sr;
                out->q = (int16_t)si;
                out++;
            }
        }
    }
}

static int16_t round16(double v) {
    v = floor(v + 0.5);
    return (int16_t)(v > 32767.0 ? 32767.0 : v < -32768.0 ? -32768.0 : v);
}

void ar8030_slot_table(int32_t step, uint32_t tab[FPVOS_TAB_WORDS]) {
    for (uint32_t i = 0u; i < FPVOS_TAB_MAPS; i++) tab[i] = fpvos_tab_word(step, i);
}

void ar8030_slot_bins(const uint32_t tab[FPVOS_TAB_WORDS], ar8030_ci16 time[FPVOS_BINS_HIST + AR8030_SLOT_OUT],
                      const ar8030_ci16 packed[AR8030_SLOT_OUT], int first, int count, int place, int words, ar8030_ci16 *bins) {
    enum { P = AR8030_SLOT_PHASES, N = AR8030_SLOT_LANES };
    int64_t si = 0, sq = 0;
    for (int k = 0; k < AR8030_SLOT_OUT; k++) {
        si += packed[k].i;
        sq += packed[k].q;
    }
    const int mi = (int)floor((double)si / AR8030_SLOT_OUT), mq = (int)floor((double)sq / AR8030_SLOT_OUT);
    memmove(time, time + AR8030_SLOT_OUT, FPVOS_BINS_HIST * sizeof *time);
    for (int k = 0; k < AR8030_SLOT_OUT; k++) {
        const ar8030_ci16 *v = packed + k / (P * N) * (P * N) + k % P * N + k / P % N;
        time[FPVOS_BINS_HIST + k].i = (int16_t)(v->i - mi);
        time[FPVOS_BINS_HIST + k].q = (int16_t)(v->q - mq);
    }
    for (int s = 0; s < count; s++) {
        const ar8030_ci16 *x = time + FPVOS_BINS_HIST + first + s * FPVOS_BINS_SYMBOL;
        const uint32_t *w = tab + (place + s * FPVOS_BINS_SYMBOL) % P;
        ar8030_cf z[AR8030_FFT_5M];
        for (int k = 0; k < (int)AR8030_FFT_5M; k++) {
            const float c = (float)(int16_t)(w[k] & 0xffffu) / 32768.0f, i = (float)(int16_t)(w[k] >> 16) / 32768.0f;
            const int to = words ? (k - (int)AR8030_CP_5M / 2) & ((int)AR8030_FFT_5M - 1) : k;
            z[to].re = floorf((float)x[k].i * c + (float)x[k].q * i + 0.5f);
            z[to].im = floorf((float)x[k].q * c - (float)x[k].i * i + 0.5f);
        }
        ar8030_fft(z, AR8030_FFT_5M);
        for (int k = 0; k < (int)AR8030_FFT_5M; k++) {
            const float g = 1.0f / (AR8030_SLOT_DDC_GAIN * AR8030_BINS_SCALE);
            bins[s * (int)AR8030_FFT_5M + k].i = round16((double)(z[k].re * g));
            bins[s * (int)AR8030_FFT_5M + k].q = round16((double)(z[k].im * g));
        }
    }
}

void ar8030_sym0_words(const int8_t sign[AR8030_TONES_5M], uint32_t out[AR8030_TONES_5M]) {
    for (int t = 0; t < (int)AR8030_TONES_5M; t++) out[t] = (uint32_t)(sign[t] * 32767) & 0xffffu;
}

/* The DSP's complex product, a * conj(b) / 32768, rounded down */
static inline ar8030_ci16 mulc16(ar8030_ci16 a, ar8030_ci16 b) {
    const ar8030_ci16 r = { (int16_t)((a.i * b.i + a.q * b.q) >> 15), (int16_t)((a.q * b.i - a.i * b.q) >> 15) };
    return r;
}

/* What the DSP tells of a block while the air unit is not found yet (fpvos_search.h): `time` as ar8030_slot_bins() leaves it. */
void ar8030_slot_seek(const ar8030_ci16 time[FPVOS_BINS_HIST + AR8030_SLOT_OUT], uint32_t num[FPVOS_SEEK_WORDS]) {
    enum { S = AR8030_SYM_5M, ALL = FPVOS_BINS_HIST + AR8030_SLOT_OUT };
    ar8030_ci16 x[ALL], c[S + 64] = { { 0, 0 } };
    int seen = 0, up;
    for (int k = 0; k < ALL; k++) seen |= (time[k].i ^ (time[k].i >> 15)) | (time[k].q ^ (time[k].q >> 15));
    up = seen >= 16384 ? -3 : seen >= 8192 ? -2 : seen >= 4096 ? -1 : 0;
    for (; up < 6 && seen < 2048; up++) seen *= 2;
    for (int k = 0; k < ALL; k++) {
        x[k].i = up < 0 ? (int16_t)(time[k].i >> -up) : (int16_t)(uint16_t)((uint32_t)time[k].i << up);
        x[k].q = up < 0 ? (int16_t)(time[k].q >> -up) : (int16_t)(uint16_t)((uint32_t)time[k].q << up);
    }
    memset(num, 0, FPVOS_SEEK_WORDS * sizeof *num);
    for (int k = 0; k < AR8030_SLOT_OUT; k++) {
        num[FPVOS_SEEK_POWER + k / FPVOS_SEEK_PIECE] += (uint32_t)mulc16(x[FPVOS_BINS_HIST + k], x[FPVOS_BINS_HIST + k]).i;
    }
    for (int k = 0; k < 10 * S; k++) {
        const ar8030_ci16 p = mulc16(x[k + AR8030_FFT_5M], x[k]);
        c[k % S].i = (int16_t)(c[k % S].i + p.i);
        c[k % S].q = (int16_t)(c[k % S].q + p.q);
    }
    for (int k = 0; k < S; k++) c[k].i >>= 3, c[k].q >>= 3;
    memcpy(c + S, c, 64 * sizeof *c);
    for (int by = 1; by < 32; by *= 2) {
        for (int k = 0; k + by < S + 64; k++) c[k].i = (int16_t)(c[k].i + c[k + by].i), c[k].q = (int16_t)(c[k].q + c[k + by].q);
    }
    int32_t best = -1;
    for (int k = 0; k < S; k++) {
        const int32_t m = (int32_t)(((uint32_t)(c[k].i * c[k].i) + (uint32_t)(c[k].q * c[k].q)) >> 10);
        num[FPVOS_SEEK_ALL] += (uint32_t)m;
        if (m > best) best = m, num[FPVOS_SEEK_AT] = (uint32_t)k;
    }
    num[FPVOS_SEEK_UP] = num[FPVOS_SEEK_WORDS - 1] = (uint32_t)up;
    num[FPVOS_SEEK_BEST] = (uint32_t)best;
    num[FPVOS_SEEK_RE] = (uint32_t)(int32_t)c[num[FPVOS_SEEK_AT]].i;
    num[FPVOS_SEEK_IM] = (uint32_t)(int32_t)c[num[FPVOS_SEEK_AT]].q;
}

/* A raised cosine over 11 tones, sum 2, mirrored at the ends */
static void smooth16(const ar8030_ci16 x[AR8030_TONES_5M], ar8030_ci16 y[AR8030_TONES_5M]) {
    static const int16_t w[6] = { 10922, 10191, 8192, 5461, 2731, 732 };
    enum { N = AR8030_TONES_5M };
    for (int t = 0; t < N; t++) {
        const ar8030_ci16 c = { w[0], 0 };
        ar8030_ci16 sum = mulc16(x[t], c);
        for (int i = 1; i < 6; i++) {
            const ar8030_ci16 a = x[t - i < 0 ? i - t : t - i], b = x[t + i >= N ? 2 * N - 2 - t - i : t + i], ci = { w[i], 0 };
            const ar8030_ci16 v = { (int16_t)(a.i + b.i), (int16_t)(a.q + b.q) }, p = mulc16(v, ci);
            sum.i = (int16_t)(sum.i + p.i);
            sum.q = (int16_t)(sum.q + p.q);
        }
        y[t] = sum;
    }
}

/* The channel by symbol 0 with these signs tells the other two's, then all three together give it again. */
static void soft_channel(ar8030_soft_state *st, const uint32_t sym0[AR8030_TONES_5M], int32_t *num) {
    enum { N = AR8030_TONES_5M };
    ar8030_ci16 h[N], first[N], sum[N];
    for (int t = 0; t < N; t++) {
        ar8030_ci16 sg;
        memcpy(&sg, &sym0[t], sizeof sg);
        first[t] = mulc16(st->head[0][t], sg);
    }
    smooth16(first, h);
    memcpy(sum, first, sizeof sum);
    for (int s = 1; s < 3; s++) {
        for (int t = 0; t < N; t++) {
            const ar8030_ci16 v = st->head[s][t];
            const int m = mulc16(v, h[t]).i < 0 ? -1 : 0;
            sum[t].i = (int16_t)(sum[t].i + (v.i ^ m) - m);
            sum[t].q = (int16_t)(sum[t].q + (v.q ^ m) - m);
        }
    }
    smooth16(sum, st->h);
    memset(&num[FPVOS_NUM_HEAD], 0, FPVOS_NUM_HEAD_WORDS * sizeof *num);
    for (int t = 0; t < N; t++) {
        const ar8030_ci16 none = { 0, 0 }, slope = mulc16(t + 1 < N ? st->h[t + 1] : none, st->h[t]);
        for (int s = 0; s < 3; s++) st->said[s][t] = mulc16(s ? st->head[s][t] : first[t], st->h[t]);
        num[FPVOS_NUM_SLOPE] += slope.i;
        num[FPVOS_NUM_SLOPE + 1] += slope.q;
        num[FPVOS_NUM_POWER] += mulc16(st->h[t], st->h[t]).i;
        num[FPVOS_NUM_ALONG] += st->said[0][t].i;
        num[FPVOS_NUM_ALL] += abs(st->said[0][t].i) + abs(st->said[0][t].q);
    }
}

/* Which symbol 0 is it? The one of the burst before, if that is clear, else the one that fits better. */
static void soft_header(ar8030_soft_state *st, const uint32_t *sym0, int32_t *num) {
    enum { N = AR8030_TONES_5M };
    soft_channel(st, sym0 + st->signs * N, num);
    const int32_t along = num[FPVOS_NUM_ALONG], all = num[FPVOS_NUM_ALL];
    if (FPVOS_SYM0_SURE(along, all)) return;
    st->signs ^= 1;
    soft_channel(st, sym0 + st->signs * N, num);
    if ((num[FPVOS_NUM_ALONG] >> 9) * (all >> 9) >= (along >> 9) * (num[FPVOS_NUM_ALL] >> 9)) return;
    st->signs ^= 1;
    soft_channel(st, sym0 + st->signs * N, num);
}

void ar8030_slot_soft(ar8030_soft_state *st, const uint32_t tab[FPVOS_TAB_WORDS], const uint32_t maps[FPVOS_MAPS_WORDS],
                      const ar8030_ci16 *bins, int k, int count, int place, uint8_t out[FPVOS_WORDS_END]) {
    enum { N = AR8030_TONES_5M, HALF = N / 2, FFT = AR8030_FFT_5M };
    static uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    static int8_t signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    if (!signs[0]) ar8030_gen_pilots_5m(pilots, signs, NULL);
    int32_t num[FPVOS_NUM_BYTES / 4] = { 0 };
    memset(out, 0, FPVOS_WORDS_END);
    for (int n = 0; n < count; n++, k++, bins += FFT) {
        const int r = (place + n * (int)AR8030_SYM_5M) % AR8030_SLOT_PHASES;
        ar8030_ci16 x[N];
        for (int t = 0; t < N; t++) x[t] = bins[t < HALF ? FFT - HALF + t : t - HALF + 1];
        if (k == 0) { /* the highest bit in symbol 0 to bit 12 */
            int seen = 0;
            for (int t = 0; t < N; t++) seen |= (x[t].i ^ (x[t].i >> 15)) | (x[t].q ^ (x[t].q >> 15));
            st->up = seen >= 16384 ? -2 : seen >= 8192 ? -1 : 0;
            for (; st->up < 6 && seen < 4096; st->up++) seen *= 2;
        }
        for (int t = 0; t < N; t++) {
            x[t].i = st->up < 0 ? (int16_t)(x[t].i >> -st->up) : (int16_t)(uint16_t)((uint32_t)x[t].i << st->up);
            x[t].q = st->up < 0 ? (int16_t)(x[t].q >> -st->up) : (int16_t)(uint16_t)((uint32_t)x[t].q << st->up);
        }
        if (k < 3) {
            ar8030_ci16 lead;
            memcpy(&lead, &tab[FPVOS_TAB_LEAD + k * AR8030_SLOT_PHASES + r], sizeof lead);
            for (int t = 0; t < N; t++) st->head[k][t] = mulc16(x[t], lead);
            if (k == 2) soft_header(st, &tab[FPVOS_TAB_SYM0], num);
            num[FPVOS_NUM_SIGNS] = st->signs;
        } else {
            const int row = (k - 3) % AR8030_HALF_SYMS;
            int32_t c[2] = { 0, 0 };
            for (int t = 0; t < N; t++) x[t] = mulc16(x[t], st->h[t]);
            for (int j = (k - 3) * AR8030_WIDE_PILOTS; j < (k - 2) * AR8030_WIDE_PILOTS; j++) {
                c[0] += x[pilots[j]].i * signs[j];
                c[1] += x[pilots[j]].q * signs[j];
            }
            int32_t re = c[0] >> 4, im = c[1] >> 4, seen = (re ^ (re >> 31)) | (im ^ (im >> 31));
            for (st->twice[row] = 0; st->twice[row] < 6 && seen < 8192; st->twice[row]++) {
                seen *= 2;
                re *= 2;
                im *= 2;
            }
            const ar8030_ci16 by = { (int16_t)re, (int16_t)im };
            for (int t = 0; t < N; t++) st->kept[row][t] = mulc16(x[t], by);
            st->by[row] = by;
            num[3 * n] = c[0];
            num[3 * n + 1] = c[1];
            memcpy(&num[3 * n + 2], &by, sizeof by);
        }
        ar8030_slot_words(st, tab, maps, k, out);
    }
    num[FPVOS_NUM_UP] = st->up;
    memcpy(out, num, sizeof num);
}

int ar8030_words_table(ar8030_words_tab *w, const uint16_t *map, int words, int rate, int bits) {
    enum { N = AR8030_TONES_5M, D = AR8030_WIDE_DATA_TONES, Z = AR8030_LDPC_Z };
    static uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS], data[AR8030_DL_DATA_SYMBOLS * D];
    static int8_t signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    ar8030_gen_pilots_5m(pilots, signs, data);
    const int twice = words == 1, used = twice ? D / 2 : D;     /* tones a symbol with bits of their own */
    const int half = twice ? 1 : words / 2, all = AR8030_HALF_SYMS * used * bits;
    if (words * AR8030_LDPC_N != all || half > AR8030_PAIRS_MAX || (words % 2 && !twice)) return -1;
    memset(w, 0, sizeof *w);
    w->pairs = half;
    w->bits = bits;
    w->rate = rate;
    w->twice = twice;
    int turn[AR8030_LDPC_COLS];
    ar8030_ldpc_turns((ar8030_ldpc_rate)rate, turn);
    for (int p = 0; p < half + twice; p++) {
        for (int i = 0; i < AR8030_LDPC_N; i++) {
            const int c = i / Z, from = c * Z + (i % Z + turn[c]) % Z;
            const int at = map[(twice ? 0 : p * AR8030_LDPC_N) + from];
            if (at >= all || (!twice && map[(p + half) * AR8030_LDPC_N + from] != (at + all / 2) % all)) return -1;
            const int s = at / (used * bits), j = at % (used * bits) / bits + (twice ? p * used : 0), b = at % bits;
            const uint32_t place = (uint32_t)(((bits == 4 ? b >> 1 | (b & 1) << 1 : b) * AR8030_HALF_SYMS + s) * N + data[s * D + j]);
            w->idx[p * AR8030_PAIR_IDX + i / 32 * 16 + i % 16] |= place << (i % 32 / 16 * 16);
        }
    }
    return 0;
}

typedef int16_t soft_planes[4][AR8030_HALF_SYMS][AR8030_TONES_5M]; /* I, Q, their sizes */

/* All tones' soft values, alike in scale and without their signs. See ar8030_soft_words(). Returns the symbols' limits, added up. */
static int32_t soft_points(int half, const ar8030_ci16 (*z)[AR8030_TONES_5M], const ar8030_ci16 *by, const int *twice,
                        const ar8030_ci16 h[AR8030_TONES_5M], soft_planes v) {
    enum { N = AR8030_TONES_5M, S = AR8030_HALF_SYMS, PERIOD = 2047 };
    uint8_t seq[PERIOD] = { 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0 };  /* ar8030_tone_signs() */
    for (int i = 11; i < PERIOD; i++) seq[i] = seq[i - 11] ^ seq[i - 2];

    /* The mean channel's power, as a factor (2 / sqrt(10) * 2^15 / (2^15 * 24 / 16) * 2^24 * 432 / 2^4) */
    int16_t power[N];
    int32_t sum = 0;
    for (int t = 0; t < N; t++) sum += power[t] = mulc16(h[t], h[t]).i;
    const int32_t less = sum >> 4 > 5829 ? 191010960 / (sum >> 4) : 32767;
    int32_t limits = 0;
    /* The strongest symbol's outer point to 170..341: the others follow, a weaker one counts less */
    uint32_t size[S], most = 0u;
    for (int s = 0; s < S; s++) most |= size[s] = (uint32_t)(by[s].i * by[s].i + by[s].q * by[s].q) >> (2 * twice[s]);
    int up = -8;
    for (most >>= 8; up < 15 && most < 1u << 23; up++) most <<= 1;
    for (int s = 0; s < S; s++) {
        const int n = up - twice[s];
        const uint32_t q = up < 0 ? size[s] >> -up : size[s] << up;
        const int32_t f = (int32_t)(q >> 9) * less >> 15, limit = (int32_t)(q >> 9) * AR8030_SOFT_LIMIT >> 15;
        limits += limit;
        for (int t = 0; t < N; t++) {
            const int m = -(int)!seq[(t + (t >= N / 2) + PERIOD - s - half * S) % PERIOD];
            const int x[2] = { n < 0 ? z[s][t].i >> -n : (int16_t)(z[s][t].i << n), n < 0 ? z[s][t].q >> -n : (int16_t)(z[s][t].q << n) };
            const int border = power[t] * f >> 15;
            for (int a = 0; a < 2; a++) {
                const int mm = (a == 0 && s % 2 == 0 ? ~m : m) ^ (x[a] < 0 ? -1 : 0);
                const int all = x[a] < 0 ? -x[a] : x[a], over = all - border;
                const int amount = all < limit ? all : limit;   /* interference must not outvote the others */
                v[a][s][t] = (int16_t)((amount ^ mm) - mm);
                v[2 + a][s][t] = (int16_t)(over < limit ? over : limit);
            }
        }
    }
    return limits;
}

static int16_t soft_at(const ar8030_words_tab *w, const soft_planes v, int p, int i, int later) {
    enum { N = AR8030_TONES_5M, S = AR8030_HALF_SYMS };
    const int at = w->idx[p * AR8030_PAIR_IDX + i / 32 * 16 + i % 16] >> (i % 32 / 16 * 16) & 0xffffu;
    return v[at / (S * N)][(at / N % S + (later ? S / 2 : 0)) % S][at % N];
}

/* The code words' bits out of them */
static void soft_gather(const ar8030_words_tab *w, const soft_planes v, int16_t (*llr)[AR8030_LDPC_N]) {
    enum { Z = AR8030_LDPC_Z };
    int turn[AR8030_LDPC_COLS];
    ar8030_ldpc_turns((ar8030_ldpc_rate)w->rate, turn);
    const int data = AR8030_LDPC_N - ar8030_ldpc_checks((ar8030_ldpc_rate)w->rate);
    for (int p = 0; p < w->pairs; p++) {
        for (int i = 0; i < AR8030_LDPC_N; i++) {
            const int c = i / Z, to = c * Z + (i % Z + turn[c]) % Z;
            const int sg = to < data ? -1 : 1, one = soft_at(w, v, p, i, 0);
            llr[p][to] = (int16_t)(sg * (w->twice ? one + soft_at(w, v, p + 1, i, 0) : one));
            llr[p + w->pairs][to] = w->twice ? llr[p][to] : (int16_t)(sg * soft_at(w, v, p, i, 1));
        }
    }
}

void ar8030_soft_words(const ar8030_words_tab *w, int half, const ar8030_ci16 (*z)[AR8030_TONES_5M], const ar8030_ci16 *by,
                       const int *twice, const ar8030_ci16 h[AR8030_TONES_5M], int16_t (*llr)[AR8030_LDPC_N]) {
    soft_planes v;
    (void)soft_points(half, z, by, twice, h, v);
    soft_gather(w, (const int16_t (*)[AR8030_HALF_SYMS][AR8030_TONES_5M])v, llr);
}

/* Is it a base rate? Then its number, else the one from the header. There the signal is on I, and noise is as strong on Q. The
 * pilots are on I at every rate: they are taken off as if all of them were as large as the limit. What is left is at most 1.03
 * times Q at the faster rates, and at least 1.08 times at MCS 0 down to an SNR of -3 dB. MCS -1 shows better in its two copies:
 * their sum is 1.9 times their difference at -5 dB, and otherwise at most 1.1 times. */
static int soft_rate(const soft_planes v, int32_t limits, const uint32_t maps[FPVOS_MAPS_WORDS], int named) {
    enum { N = AR8030_TONES_5M, S = AR8030_HALF_SYMS };
    int32_t on = -AR8030_WIDE_PILOTS * limits, off = 0, same = 0, differ = 0;
    for (int i = 0; i < S * N; i++) on += abs(v[0][i / N][i % N]), off += abs(v[1][i / N][i % N]);
    if (on <= off) return named;
    static ar8030_words_tab w;
    memcpy(w.idx, maps + 9 * AR8030_PAIR_IDX, 2 * AR8030_PAIR_IDX * sizeof *maps);
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        const int a = soft_at(&w, v, 0, i, 0), b = soft_at(&w, v, 1, i, 0);
        same += abs(a + b);
        differ += abs(a - b);
    }
    return 4 * same > 5 * differ ? 5 : 16 * on > 17 * off ? 4 : named;
}

void ar8030_words_bits(const uint8_t *packed, int rate, int pairs, uint8_t *data) {
    /* 16 vectors' signs in one, a row of them each: the vectors went to these in turn, the last ones have the highest bits */
    const int bits = AR8030_LDPC_N - ar8030_ldpc_checks((ar8030_ldpc_rate)rate), from = bits / 16, to = (from + 15) / 16;
    for (int p = 0; p < pairs; p++, packed += to * 64) {
        uint16_t in[7 * 32];
        memcpy(in, packed, (size_t)to * 64u);
        for (int q = 0; q < from; q++) {
            const int row = q % to, bit = 16 - (from - row + to - 1) / to + q / to;
            for (int i = 0; i < 16; i++) {
                data[p * bits + q * 16 + i] = (uint8_t)(in[row * 32 + 2 * i] >> bit & 1);
                data[(p + pairs) * bits + q * 16 + i] = (uint8_t)(in[row * 32 + 2 * i + 1] >> bit & 1);
            }
        }
    }
}

void ar8030_slot_words(ar8030_soft_state *st, const uint32_t tab[FPVOS_TAB_WORDS], const uint32_t maps[FPVOS_MAPS_WORDS],
                       int k, uint8_t *out) {
    enum { N = AR8030_TONES_5M, S = AR8030_HALF_SYMS, L = AR8030_LDPC_N };
    /* `hopeless`: so many checks fail at first in noise, or at another rate. The base rates leave time for more passes. */
    static const struct { int pairs, bits, rate, hopeless, passes; } kind[FPVOS_WORDS_RATES] = {
        { 2, 2, AR8030_LDPC_R12, 440, 6 }, { 2, 2, AR8030_LDPC_R34, 260, 6 }, { 4, 4, AR8030_LDPC_R12, 440, 6 },
        { 1, 1, AR8030_LDPC_R12, 500, 12 }, { 1, 1, AR8030_LDPC_R12, 500, 12 } };
    if (k == 0) st->rate = 0;
    if (k == 2) {
        int64_t sum[FPVOS_WORDS_WIDE] = { 0 };
        for (int m = 0; m < FPVOS_MARKS; m++) {
            const uint32_t w = tab[FPVOS_TAB_MARKS + m], at = (w & 0xffffu) / 4u;
            const int i = st->said[1 + at / N][at % N].i;
            for (int r = 0; r < FPVOS_WORDS_WIDE; r++) sum[r] += w >> (16 + r) & 1 ? -i : i;
        }
        st->rate = 1;
        for (int r = 1; r < FPVOS_WORDS_WIDE; r++) if (sum[r] > sum[st->rate - 1]) st->rate = r + 1;
    }
    const int s = k - 3, half = s / S;
    if (s < 0 || s % S != S - 1 || !tab[FPVOS_TAB_MAPS] || !st->rate) return;
    uint32_t head[FPVOS_WORDS_HEAD / 4] = { 0 };
    soft_planes v;
    const int16_t (*soft)[S][N] = (const int16_t (*)[S][N])v;
    static ar8030_words_tab w;
    const int32_t limits = soft_points(half, (const ar8030_ci16 (*)[N])(const void *)st->kept, st->by, st->twice, st->h, v);
    const int r = soft_rate(soft, limits, maps, st->rate) - 1;
    const int pairs = kind[r].pairs, bits = L - ar8030_ldpc_checks((ar8030_ldpc_rate)kind[r].rate);
    const int from = bits / 16, to = (from + 15) / 16;
    int16_t llr[2 * AR8030_PAIRS_MAX][L];
    uint16_t (*packed)[32] = (uint16_t (*)[32])(void *)(out + FPVOS_WORDS_AT + FPVOS_WORDS_HEAD);
    w.pairs = pairs;
    w.bits = kind[r].bits;
    w.rate = kind[r].rate;
    w.twice = r == 4;
    memcpy(w.idx, maps + (r < 3 ? 2 * r : r + 5) * AR8030_PAIR_IDX, (size_t)(pairs + w.twice) * AR8030_PAIR_IDX * sizeof *maps);
    soft_gather(&w, soft, llr);
    for (int x = 0; x < 2 * pairs; x++) {
        uint8_t word[L];
        for (int i = 0; i < L; i++) word[i] = llr[x][i] < 0;
        int fails = ar8030_ldpc_syndrome_at((ar8030_ldpc_rate)w.rate, word, NULL, NULL);
        if (fails && fails <= kind[r].hopeless) {
            (void)ar8030_ldpc_decode_word_at((ar8030_ldpc_rate)w.rate, llr[x], NULL, kind[r].passes, word, NULL);
            fails = ar8030_ldpc_syndrome_at((ar8030_ldpc_rate)w.rate, word, NULL, NULL);
        }
        head[4 + x % pairs] |= (uint32_t)fails << (x < pairs ? 0 : 16);
        for (int i = 0; i < bits; i++) {
            uint16_t *p = &packed[x % pairs * to + i / 16 % to][2 * (i % 16) + x / pairs];
            *p = (uint16_t)(*p >> 1 | word[i] << 15);
        }
    }
    head[0] = (uint32_t)r + 1u;
    head[1] = (uint32_t)half;
    head[2] = (uint32_t)pairs;
    memcpy(out + FPVOS_WORDS_AT, head, sizeof head);
}

void ar8030_gen_pilots_5m(uint16_t pilots_out[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          int8_t   signs_out[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          uint16_t data_out[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES]) {
    uint8_t seq[2047] = { 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0 };
    for (int n = 11; n < 2047; n++) {
        seq[n] = (uint8_t)(seq[n - 2] ^ seq[n - 3] ^ seq[n - 10] ^ seq[n - 11]);
    }
    for (int s = 0; s < (int)AR8030_DL_DATA_SYMBOLS; s++) {
        int j = s + 2;
        int p = j / 2;
        int phi, parity;
        if ((j & 1) == 0) {
            phi = 1903 + (1364 * p) / 3;
            parity = (p % 3 != 2) ? 1 : 0;
        } else {
            phi = 1903 + (1364 * (p - 1)) / 3 - ((p % 3 == 1) ? 1 : 0);
            parity = (p % 3 == 2) ? 1 : 0;
        }
        int want9 = (8 + 3 * p) % 9;
        int m = 0, np = 0, nd = 0;
        for (int t = -216; t <= 216; t++) {
            if (t == 0) continue;
            uint16_t idx = (uint16_t)((t < 0) ? (t + 216) : (t + 215));
            int tmod9 = ((t % 9) + 9) % 9;
            if (tmod9 == want9) {
                if ((t & 1) == parity && np < AR8030_WIDE_PILOTS) {
                    if (pilots_out) pilots_out[s * AR8030_WIDE_PILOTS + np] = idx;
                    if (signs_out) signs_out[s * AR8030_WIDE_PILOTS + np] = seq[(phi + 144 + m) % 2047] ? 1 : -1;
                    np++;
                }
                m++;
            } else if (data_out && nd < AR8030_WIDE_DATA_TONES) {
                data_out[s * AR8030_WIDE_DATA_TONES + nd++] = idx;
            }
        }
    }
}

static int shift_tone_idx_5m(uint16_t idx, int shift) {
    int t = ar8030_tone_5m((int)idx) + shift;
    if (t == 0 || t < -216 || t > 216) return -1;
    return (t < 0) ? (t + 216) : (t + 215);
}

void ar8030_pilot_equalize_symbol_5m(const ar8030_cf *const sym_in[AR8030_MAX_ANT], int n_ant,
                                     const uint16_t pilots[AR8030_WIDE_PILOTS],
                                     const int8_t   signs[AR8030_WIDE_PILOTS],
                                     int tone_shift,
                                     ar8030_cf y_out[AR8030_TONES_5M]) {
    if (!sym_in || !pilots || !signs || !y_out || n_ant <= 0 || n_ant > AR8030_MAX_ANT) return;

    int p_idx[AR8030_WIDE_PILOTS];
    int p_t[AR8030_WIDE_PILOTS];
    float p_sg[AR8030_WIDE_PILOTS];
    int np = 0;

    for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
        int idx = shift_tone_idx_5m(pilots[j], tone_shift);
        if (idx < 0) continue;
        p_idx[np] = idx;
        p_t[np] = ar8030_tone_5m(idx);
        p_sg[np] = (float)signs[j];
        np++;
    }
    if (np < 2) {
        memset(y_out, 0, sizeof(ar8030_cf) * AR8030_TONES_5M);
        return;
    }

    /* Insertion sort by subcarrier index p_t (normally already ascending). */
    for (int i = 1; i < np; i++) {
        int ti = p_t[i], ii = p_idx[i];
        float si = p_sg[i];
        int k = i - 1;
        while (k >= 0 && p_t[k] > ti) {
            p_t[k + 1] = p_t[k];
            p_idx[k + 1] = p_idx[k];
            p_sg[k + 1] = p_sg[k];
            k--;
        }
        p_t[k + 1] = ti;
        p_idx[k + 1] = ii;
        p_sg[k + 1] = si;
    }

    ar8030_cf H[AR8030_MAX_ANT][AR8030_TONES_5M];
    for (int a = 0; a < n_ant; a++) {
        double pmag[AR8030_WIDE_PILOTS];
        double pang[AR8030_WIDE_PILOTS];
        double prev = 0.0, unwrapped = 0.0;
        for (int k = 0; k < np; k++) {
            ar8030_cf v = sym_in[a][p_idx[k]];
            double re = (double)v.re * (double)p_sg[k];
            double im = (double)v.im * (double)p_sg[k];
            pmag[k] = sqrt(re * re + im * im);
            double ang = atan2(im, re);
            if (k == 0) {
                prev = ang;
                unwrapped = ang;
            } else {
                double d = ang - prev;
                while (d > PI_D) d -= 2.0 * PI_D;
                while (d < -PI_D) d += 2.0 * PI_D;
                unwrapped += d;
                prev = ang;
            }
            pang[k] = unwrapped;
        }
        int seg = 0;
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            int t = ar8030_tone_5m(i);
            double mag, ang;
            if (t <= p_t[0]) {
                mag = pmag[0];
                ang = pang[0];
            } else if (t >= p_t[np - 1]) {
                mag = pmag[np - 1];
                ang = pang[np - 1];
            } else {
                while (seg + 1 < np - 1 && p_t[seg + 1] < t) seg++;
                double frac = (double)(t - p_t[seg]) / (double)(p_t[seg + 1] - p_t[seg]);
                mag = pmag[seg] + frac * (pmag[seg + 1] - pmag[seg]);
                ang = pang[seg] + frac * (pang[seg + 1] - pang[seg]);
            }
            H[a][i].re = (float)(mag * cos(ang));
            H[a][i].im = (float)(mag * sin(ang));
        }
    }

    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        float den = 1e-20f;
        float sr = 0.0f, si = 0.0f;
        for (int a = 0; a < n_ant; a++) {
            ar8030_cf h = H[a][i];
            ar8030_cf s = sym_in[a][i];
            den += h.re * h.re + h.im * h.im;
            /* s * conj(h) */
            sr += s.re * h.re + s.im * h.im;
            si += s.im * h.re - s.re * h.im;
        }
        y_out[i].re = sr / den;
        y_out[i].im = si / den;
    }
}

void ar8030_pilot_drift_5m(const ar8030_cf *tones, int n_sym, const uint16_t *pilots, const int8_t *signs, int tone_shift,
                           int ds_off, float *delay, float *eps) {
    enum { P = AR8030_WIDE_PILOTS, HALF = AR8030_TONES_5M / 2, APART = 6 };
    double tr = 0.0, ti = 0.0, er = 0.0, ei = 0.0;
    int step = 0;
    for (int s = 0; s < n_sym; s++) {
        const int ds = s + ds_off;
        if (ds < 0 || ds >= (int)AR8030_DL_DATA_SYMBOLS) continue;
        const ar8030_cf *x = tones + (size_t)s * AR8030_TONES_5M;
        const uint16_t *at = pilots + ds * P;
        const int8_t *sg = signs + ds * P;
        ar8030_cf last = { 0.0f, 0.0f };
        int last_c = 0, have = 0;
        for (int j = 0; j < P; j++) {
            const int i = shift_tone_idx_5m(at[j], tone_shift);
            if (i < 0) { have = 0; continue; }
            const int c = i < HALF ? i - HALF : i - HALF + 1;
            const ar8030_cf v = { x[i].re * (float)sg[j], x[i].im * (float)sg[j] };
            if (have && (!step || c - last_c == step)) { /* neighbours: the slope over the carriers */
                step = c - last_c;
                tr += (double)(v.re * last.re + v.im * last.im);
                ti += (double)(v.im * last.re - v.re * last.im);
            }
            last = v;
            last_c = c;
            have = 1;
            if (ds + APART < (int)AR8030_DL_DATA_SYMBOLS && s + APART < n_sym) { /* the same carrier again */
                const ar8030_cf w = x[i + APART * (int)AR8030_TONES_5M];
                const float g = (float)sg[j + APART * P];
                er += (double)((w.re * v.re + w.im * v.im) * g);
                ei += (double)((w.im * v.re - w.re * v.im) * g);
            }
        }
    }
    *delay = step ? (float)(-atan2(ti, tr) * AR8030_FFT_5M / (2.0 * PI_D * step)) : 0.0f;
    double a = atan2(ei, er) / (2.0 * PI_D) - (double)(tone_shift * APART * (int)AR8030_CP_5M) / (double)AR8030_FFT_5M;
    a -= floor(a + 0.5); /* (the shift alone turns the carriers by its prefixes) */
    *eps = (float)(a * AR8030_FFT_5M / (APART * AR8030_SYM_5M));
}

float ar8030_pilot_score_5m(const ar8030_cf *sym_ant0, int avail_syms,
                            const uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                            const int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                            int tone_shift, int ds_off) {
    if (!sym_ant0 || !pilots || !signs) return 0.0f;
    double sum_re = 0.0, sum_im = 0.0, sum_abs = 0.0;
    int pairs = 0;
    for (int s = 0; s + 6 < avail_syms; s++) {
        int ds = s + ds_off;
        if (ds < 0 || ds + 6 >= (int)AR8030_DL_DATA_SYMBOLS) continue;
        const ar8030_cf *s0 = sym_ant0 + (size_t)s * AR8030_TONES_5M;
        const ar8030_cf *s6 = sym_ant0 + (size_t)(s + 6) * AR8030_TONES_5M;
        for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
            int idx = shift_tone_idx_5m(pilots[ds * AR8030_WIDE_PILOTS + j], tone_shift);
            if (idx < 0) continue;
            float sg = (float)(signs[(ds + 6) * AR8030_WIDE_PILOTS + j] * signs[ds * AR8030_WIDE_PILOTS + j]);
            /* s6 * conj(s0) * sg */
            float pr = (s6[idx].re * s0[idx].re + s6[idx].im * s0[idx].im) * sg;
            float pi = (s6[idx].im * s0[idx].re - s6[idx].re * s0[idx].im) * sg;
            sum_re += (double)pr;
            sum_im += (double)pi;
            sum_abs += sqrt((double)pr * (double)pr + (double)pi * (double)pi);
            pairs++;
        }
    }
    if (pairs < 96 || sum_abs <= 1e-12) return 0.0f;
    return (float)(sqrt(sum_re * sum_re + sum_im * sum_im) / sum_abs);
}

float ar8030_find_pilot_lock_5m(const ar8030_cf *sym_ant0, int avail_syms,
                                const uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                                const int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                                int tone_shift,
                                int *out_ds_off) {
    if (!sym_ant0 || !pilots || !signs || avail_syms < 7) return 0.0f;

    float best_score = 0.0f;
    int best_off = 0;
    for (int ds_off = -6; ds_off <= 17; ds_off++) {
        float score = ar8030_pilot_score_5m(sym_ant0, avail_syms, pilots, signs, tone_shift, ds_off);
        if (score > best_score) {
            best_score = score;
            best_off = ds_off;
        }
    }
    if (out_ds_off) *out_ds_off = best_off;
    return best_score;
}

static float qam_level(float x, int four, float inner, float border) {
    float a = (four && fabsf(x) > border) ? (3.0f * inner) : inner;
    return (x < 0.0f) ? -a : a;
}

static inline int8_t clamp_i8(float v) { /* written so that a loop of it vectorizes */
    v = v > 127.0f ? 127.0f : (v < -127.0f ? -127.0f : v);
    return (int8_t)(int)(v + (v < 0.0f ? -0.5f : 0.5f));
}

/* One symbol's equalised tones to hard bits (first bit = MSB) and soft values (> 0: bit 1). Returns the number of
 * tones close to a decision border. */
static int demap_16qam(const float *restrict re, const float *restrict im, const float *restrict scale,
                       float border, float margin, uint8_t *restrict bits, int8_t *restrict soft) {
    uint8_t nib[AR8030_WIDE_DATA_TONES];
    int bad = 0;
    for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
        float ar = fabsf(re[j]), ai = fabsf(im[j]);
        bad += (ar < margin) | (fabsf(ar - border) < margin) | (ai < margin) | (fabsf(ai - border) < margin);
    }
    for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
        nib[j] = (uint8_t)((re[j] > 0.0f ? 8 : 0) | (fabsf(re[j]) < border ? 4 : 0) |
                           (im[j] > 0.0f ? 2 : 0) | (fabsf(im[j]) < border ? 1 : 0));
    }
    if (bits) {
        for (int j = 0; j < AR8030_WIDE_DATA_TONES / 2; j++) bits[j] = (uint8_t)(nib[2 * j] << 4 | nib[2 * j + 1]);
    }
    if (soft) {
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            soft[4 * j]     = clamp_i8(re[j] * scale[j]);
            soft[4 * j + 1] = clamp_i8((border - fabsf(re[j])) * scale[j]);
            soft[4 * j + 2] = clamp_i8(im[j] * scale[j]);
            soft[4 * j + 3] = clamp_i8((border - fabsf(im[j])) * scale[j]);
        }
    }
    return bad;
}

static int demap_qpsk(const float *restrict re, const float *restrict im, const float *restrict scale,
                      float margin, uint8_t *restrict bits, int8_t *restrict soft) {
    uint8_t two[AR8030_WIDE_DATA_TONES];
    int bad = 0;
    for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) bad += (fabsf(re[j]) < margin) | (fabsf(im[j]) < margin);
    for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) two[j] = (uint8_t)((re[j] > 0.0f ? 2 : 0) | (im[j] > 0.0f ? 1 : 0));
    if (bits) {
        for (int j = 0; j < AR8030_WIDE_DATA_TONES / 4; j++)
            bits[j] = (uint8_t)(two[4 * j] << 6 | two[4 * j + 1] << 4 | two[4 * j + 2] << 2 | two[4 * j + 3]);
    }
    if (soft) {
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            soft[2 * j]     = clamp_i8(re[j] * scale[j]);
            soft[2 * j + 1] = clamp_i8(im[j] * scale[j]);
        }
    }
    return bad;
}

void ar8030_demod_wide_5m(const ar8030_cf y_in[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                          const float sure[AR8030_TONES_5M],
                          const uint16_t data_tones[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES],
                          const uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          const int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          int bits_per_tone,
                          uint8_t *block_bits_out[2],
                          int8_t  *soft_out[2],
                          int      bad_out[2]) {
    if (!y_in || !data_tones || !pilots || !signs || (bits_per_tone != 2 && bits_per_tone != 4)) return;

    const int four = (bits_per_tone == 4);
    const float inner = four ? (float)(1.0 / sqrt(10.0)) : (float)(1.0 / sqrt(2.0));
    const float border = four ? (2.0f * inner) : 0.0f;
    const float margin = inner / 6.0f;

    const size_t n_data = (size_t)AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES;
    float *zr = malloc(2u * n_data * sizeof *zr), *zi = zr ? zr + n_data : NULL;
    if (!zr) return;
    float sym_power[AR8030_DL_DATA_SYMBOLS];
    int near_k = -1, best_k = 200;

    for (int s = 0; s < (int)AR8030_DL_DATA_SYMBOLS; s++) {
        const ar8030_cf *y = y_in + (size_t)(s + 3) * AR8030_TONES_5M;
        ar8030_cf q[AR8030_WIDE_PILOTS];
        float pt[AR8030_WIDE_PILOTS];
        for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
            uint16_t pidx = pilots[s * AR8030_WIDE_PILOTS + j];
            float sg = (float)signs[s * AR8030_WIDE_PILOTS + j];
            q[j].re = y[pidx].re * sg;
            q[j].im = y[pidx].im * sg;
            pt[j] = (float)ar8030_tone_5m((int)pidx);
        }

        /* Pilot slope search (401 slopes, step 5e-5 rad/tone). Within a burst the slope hardly moves, so
         * look next to the last symbol's first; coarse-to-fine over all only when that runs off its edge. */
        float best_mag2 = -1.0f;
        float best_re = 1.0f, best_im = 0.0f;
        for (int pass = near_k >= 0 ? 0 : 1; pass < 3; pass++) {
            int span = pass == 0 ? 4 : 19;
            int mid = pass == 0 ? near_k : best_k;
            int k_lo = pass == 1 ? 0 : (mid - span > 0 ? mid - span : 0);
            int k_hi = pass == 1 ? 400 : (mid + span < 400 ? mid + span : 400);
            int k_step = pass == 1 ? 20 : 1;
            if (pass == 1) best_mag2 = -1.0f;
            for (int k = k_lo; k <= k_hi; k += k_step) {
                AR8030_FP_REASSOC
                float sl = 5e-5f * (float)(k - 200);
                float sr = 0.0f, si = 0.0f;
                for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
                    float c, sn;
                    ar8030_fast_sincos(-sl * pt[j], &sn, &c);
                    sr += q[j].re * c - q[j].im * sn;
                    si += q[j].re * sn + q[j].im * c;
                }
                float m2 = sr * sr + si * si;
                if (m2 > best_mag2) {
                    best_mag2 = m2;
                    best_k = k;
                    best_re = sr;
                    best_im = si;
                }
            }
            if (pass == 0 && best_k > k_lo && best_k < k_hi) break;
        }
        near_k = best_k;
        float slope = 5e-5f * (float)(best_k - 200);
        float phase = ar8030_fast_atan2(best_im, best_re);

        /* I and Q of the data tones in separate rows, so that each step below vectorizes. */
        const uint16_t *tlist = data_tones + (size_t)s * AR8030_WIDE_DATA_TONES;
        float *restrict dr = zr + (size_t)s * AR8030_WIDE_DATA_TONES, *restrict di = zi + (size_t)s * AR8030_WIDE_DATA_TONES;
        float x[AR8030_WIDE_DATA_TONES];
        float power = 1e-20f;
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            x[j] = (float)ar8030_tone_5m((int)tlist[j]);
            dr[j] = y[tlist[j]].re;
            di[j] = y[tlist[j]].im;
        }
        {
            AR8030_FP_REASSOC
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) power += dr[j] * dr[j] + di[j] * di[j];
        }
        sym_power[s] = power / (float)AR8030_WIDE_DATA_TONES;
        float gain = 1.0f / sqrtf(sym_power[s]);
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            float c, sn;
            ar8030_fast_sincos(-(phase + slope * x[j]), &sn, &c);
            float nr = (dr[j] * c - di[j] * sn) * gain;
            di[j] = (dr[j] * sn + di[j] * c) * gain;
            dr[j] = nr;
        }

        /* 2 iterations of decision-directed phase, tilt, and amplitude refinement. What is left after the pilots is a
         * small angle: its sine, times the distance from the origin, does for the angle itself. */
        for (int it = 0; it < 2; it++) {
            float wa[AR8030_WIDE_DATA_TONES], wt[AR8030_WIDE_DATA_TONES];
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                float rr = qam_level(dr[j], four, inner, border);
                float ri = qam_level(di[j], four, inner, border);
                wt[j] = rr * rr + ri * ri;
                wa[j] = di[j] * rr - dr[j] * ri;
            }
            float sw = 0.0f, sx = 0.0f, sa = 0.0f, sxx = 0.0f, sxa = 0.0f;
            {
                AR8030_FP_REASSOC
                for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                    sw += wt[j];
                    sx += wt[j] * x[j];
                    sa += wa[j];
                    sxx += wt[j] * x[j] * x[j];
                    sxa += x[j] * wa[j];
                }
            }
            float denom = sw * sxx - sx * sx;
            float tilt = (fabsf(denom) > 1e-12f) ? ((sw * sxa - sx * sa) / denom) : 0.0f;
            float shift = (sw > 1e-12f) ? ((sa - tilt * sx) / sw) : 0.0f;

            float along = 0.0f, size = 0.0f;
            {
                AR8030_FP_REASSOC
                for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                    float c, sn;
                    ar8030_small_sincos(-(shift + tilt * x[j]), &sn, &c);
                    float nr = dr[j] * c - di[j] * sn;
                    float ni = dr[j] * sn + di[j] * c;
                    dr[j] = nr;
                    di[j] = ni;
                    float rr = qam_level(nr, four, inner, border);
                    float ri = qam_level(ni, four, inner, border);
                    along += rr * nr + ri * ni;
                    size += rr * rr + ri * ri;
                }
            }
            if (along > 1e-9f) {
                float back = size / along;
                for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                    dr[j] *= back;
                    di[j] *= back;
                }
            }
        }
    }

    float mean_sure = 1.0f;
    if (sure) {
        double ms = 1e-20;
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) ms += (double)sure[i];
        mean_sure = (float)(ms / (double)AR8030_TONES_5M);
    }

    /* Median symbol power to erase dropped/corrupted symbols. */
    float sp_sorted[AR8030_DL_DATA_SYMBOLS];
    memcpy(sp_sorted, sym_power, sizeof sp_sorted);
    for (int i = 1; i < (int)AR8030_DL_DATA_SYMBOLS; i++) {
        float v = sp_sorted[i];
        int k = i - 1;
        while (k >= 0 && sp_sorted[k] > v) { sp_sorted[k + 1] = sp_sorted[k]; k--; }
        sp_sorted[k + 1] = v;
    }
    float usual_power = sp_sorted[AR8030_DL_DATA_SYMBOLS / 2];

    const size_t sym_bytes = (size_t)AR8030_WIDE_DATA_TONES * (size_t)bits_per_tone / 8u;
    float weight[AR8030_TONES_5M];
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        float w = sure ? sure[i] / mean_sure : 1.0f;
        weight[i] = (w > 2.0f ? 2.0f : w) * (32.0f / inner);
    }

    for (int h = 0; h < 2; h++) {
        const int half = (int)AR8030_DL_DATA_SYMBOLS / 2;
        int bad = 0;
        for (int k = 0; k < half; k++) {
            const int s = h * half + k;
            const size_t at = (size_t)s * AR8030_WIDE_DATA_TONES;
            uint8_t *bits = block_bits_out && block_bits_out[h] ? block_bits_out[h] + (size_t)k * sym_bytes : NULL;
            int8_t  *soft = soft_out && soft_out[h] ? soft_out[h] + (size_t)k * sym_bytes * 8u : NULL;
            const float keep = sym_power[s] < 0.6f * usual_power ? 0.0f : 1.0f;
            float scale[AR8030_WIDE_DATA_TONES];
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) scale[j] = keep * weight[data_tones[at + (size_t)j]];
            bad += four ? demap_16qam(zr + at, zi + at, scale, border, margin, bits, soft)
                        : demap_qpsk(zr + at, zi + at, scale, margin, bits, soft);
        }
        if (bad_out) bad_out[h] = bad;
    }
    free(zr);
}

static void fft_core(ar8030_cf *x, int n, int inverse) {
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            ar8030_cf tmp = x[i];
            x[i] = x[j];
            x[j] = tmp;
        }
    }
    double dir = inverse ? 1.0 : -1.0;
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1;
        double ang = dir * 2.0 * PI_D / (double)len;
        float wr_step = (float)cos(ang);
        float wi_step = (float)sin(ang);
        for (int i = 0; i < n; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int j = 0; j < half; j++) {
                ar8030_cf u = x[i + j];
                ar8030_cf b = x[i + j + half];
                float vr = b.re * wr - b.im * wi;
                float vi = b.re * wi + b.im * wr;
                x[i + j].re = u.re + vr;
                x[i + j].im = u.im + vi;
                x[i + j + half].re = u.re - vr;
                x[i + j + half].im = u.im - vi;
                float nwr = wr * wr_step - wi * wi_step;
                float nwi = wr * wi_step + wi * wr_step;
                wr = nwr;
                wi = nwi;
            }
        }
    }
    if (inverse) {
        float inv_n = 1.0f / (float)n;
        for (int i = 0; i < n; i++) {
            x[i].re *= inv_n;
            x[i].im *= inv_n;
        }
    }
}

/* 512-point forward transform on separate I/Q rows with the turns of each stage in a table. */
static struct {
    float    wr[AR8030_FFT_5M], wi[AR8030_FFT_5M]; /* stage of half-length h: entries h..2h-1 */
    uint16_t rev[AR8030_FFT_5M];
    float    pre_re[AR8030_FFT_5M], pre_im[AR8030_FFT_5M]; /* half-prefix window turn, by bin */
} g_fft512;

__attribute__((constructor)) static void fft512_tables(void) {
    const int n = (int)AR8030_FFT_5M;
    for (int h = 1; h < n; h *= 2) {
        for (int j = 0; j < h; j++) {
            g_fft512.wr[h + j] = (float)cos(-PI_D * j / h);
            g_fft512.wi[h + j] = (float)sin(-PI_D * j / h);
        }
    }
    for (int i = 0; i < n; i++) {
        int r = 0;
        for (int b = 1, v = i; b < n; b <<= 1, v >>= 1) r = (r << 1) | (v & 1);
        g_fft512.rev[i] = (uint16_t)r;
        double a = 2.0 * PI_D * (double)((i * (int)(AR8030_CP_5M / 2u)) % n) / n;
        g_fft512.pre_re[i] = (float)cos(a);
        g_fft512.pre_im[i] = (float)sin(a);
    }
}

static void fft512(float *restrict re, float *restrict im) { /* input already in bit-reversed order */
    const int n = (int)AR8030_FFT_5M;
    for (int i = 0; i < n; i += 4) { /* first two stages: turns are 1 and -j */
        float ar = re[i] + re[i + 1], ai = im[i] + im[i + 1];
        float br = re[i] - re[i + 1], bi = im[i] - im[i + 1];
        float cr = re[i + 2] + re[i + 3], ci = im[i + 2] + im[i + 3];
        float dr = re[i + 2] - re[i + 3], di = im[i + 2] - im[i + 3];
        re[i] = ar + cr;
        im[i] = ai + ci;
        re[i + 1] = br + di;
        im[i + 1] = bi - dr;
        re[i + 2] = ar - cr;
        im[i + 2] = ai - ci;
        re[i + 3] = br - di;
        im[i + 3] = bi + dr;
    }
    for (int h = 4; h < n; h *= 2) {
        const float *restrict wr = g_fft512.wr + h;
        const float *restrict wi = g_fft512.wi + h;
        for (int i = 0; i < n; i += 2 * h) {
            float *restrict ar = re + i;
            float *restrict ai = im + i;
            float *restrict br = re + i + h;
            float *restrict bi = im + i + h;
            for (int j = 0; j < h; j++) {
                float vr = br[j] * wr[j] - bi[j] * wi[j];
                float vi = br[j] * wi[j] + bi[j] * wr[j];
                br[j] = ar[j] - vr;
                bi[j] = ai[j] - vi;
                ar[j] += vr;
                ai[j] += vi;
            }
        }
    }
}

void ar8030_symbol_bins_5m(const ar8030_cf *in, int sym0, int n_sym, float eps, ar8030_cf *bins) {
    const int n = (int)AR8030_FFT_5M;
    const float step = (float)(-2.0 * PI_D * (double)eps / n);
    float cr[AR8030_FFT_5M], ci[AR8030_FFT_5M];
    for (int i = 0; i < n; i++) ar8030_fast_sincos(step * (float)i, &ci[i], &cr[i]);
    for (int s = 0; s < n_sym; s++) {
        int at = s * (int)AR8030_SYM_5M + (int)(AR8030_CP_5M / 2u);
        const ar8030_cf *x = in + sym0 + at;
        float pr, pi, tr[AR8030_FFT_5M], ti[AR8030_FFT_5M], re[AR8030_FFT_5M], im[AR8030_FFT_5M];
        ar8030_fast_sincos(step * (float)at, &pi, &pr);
        for (int i = 0; i < n; i++) {
            float wr = cr[i] * pr - ci[i] * pi, wi = cr[i] * pi + ci[i] * pr;
            tr[i] = x[i].re * wr - x[i].im * wi;
            ti[i] = x[i].re * wi + x[i].im * wr;
        }
        for (int i = 0; i < n; i++) {
            re[i] = tr[g_fft512.rev[i]];
            im[i] = ti[g_fft512.rev[i]];
        }
        fft512(re, im);
        ar8030_cf *o = bins + (size_t)s * AR8030_FFT_5M;
        for (int i = 0; i < n; i++) {
            o[i].re = re[i];
            o[i].im = im[i];
        }
    }
}

void ar8030_tones_from_bins_5m(const ar8030_cf *bins, int n_sym, int k, ar8030_cf *tones) {
    const int n = (int)AR8030_FFT_5M, half = (int)AR8030_TONES_5M / 2;
    for (int s = 0; s < n_sym; s++) {
        int at = s * (int)AR8030_SYM_5M + (int)(AR8030_CP_5M / 2u);
        double a = -2.0 * PI_D * (double)((k * at) & (n - 1)) / (double)n;
        const float kr = (float)cos(a), ki = (float)sin(a);
        /* used tones -216..-1, then 1..216 */
        for (int side = 0; side < 2; side++) {
            const int t0 = side ? 1 : -half;
            const float *restrict qr = g_fft512.pre_re + (side ? 1 : n - half);
            const float *restrict qi = g_fft512.pre_im + (side ? 1 : n - half);
            ar8030_cf *restrict o = tones + (size_t)s * AR8030_TONES_5M + (side ? half : 0);
            const ar8030_cf *restrict row = bins + (size_t)s * AR8030_FFT_5M;
            const int b0 = (t0 + k) & (n - 1);
            int run = n - b0 < half ? n - b0 : half; /* the bins may wrap once */
            for (int part = 0, i0 = 0; part < 2; part++) {
                const ar8030_cf *restrict v = part ? row : row + b0;
                const int m = part ? half - run : run;
                for (int i = 0; i < m; i++) {
                    float wr = qr[i0 + i] * kr - qi[i0 + i] * ki, wi = qr[i0 + i] * ki + qi[i0 + i] * kr;
                    o[i0 + i].re = v[i].re * wr - v[i].im * wi;
                    o[i0 + i].im = v[i].re * wi + v[i].im * wr;
                }
                i0 += m;
            }
        }
    }
}

float ar8030_guard_noise_5m(const ar8030_cf *bins, int n_sym) {
    double quiet = 0.0;
    int n = 0;
    for (int s = 1; s < n_sym; s++) {
        const ar8030_cf *x = bins + (size_t)s * AR8030_FFT_5M;
        for (int t = 221; t < 250; t++) {
            int m = (int)AR8030_FFT_5M - t;
            quiet += (double)(x[t].re * x[t].re + x[t].im * x[t].im + x[m].re * x[m].re + x[m].im * x[m].im);
            n += 2;
        }
    }
    return n ? (float)(quiet / n) + 1e-12f : 1e-12f;
}

void ar8030_fft(ar8030_cf *x, int n) {
    fft_core(x, n, 0);
}

void ar8030_ifft(ar8030_cf *x, int n) {
    fft_core(x, n, 1);
}

int ar8030_cp_sync_5m(const ar8030_cf *const ant[AR8030_MAX_ANT], int n_ant, size_t ant_len,
                      int search_start, int search_len,
                      int *out_offset, float *out_eps) {
    if (!ant || n_ant <= 0 || n_ant > AR8030_MAX_ANT || search_start < 0 || search_len <= 0) return -1;
    size_t need = (size_t)(search_start + search_len) + (size_t)AR8030_DL_SYMBOLS * (size_t)AR8030_SYM_5M;
    if (ant_len < need) return -2;

    int best_off = search_start;
    float best_mag2 = -1.0f;
    float best_re = 0.0f, best_im = 0.0f;

    for (int o = search_start; o < search_start + search_len; o++) {
        float re = 0.0f, im = 0.0f;
        for (int a = 0; a < n_ant; a++) {
            const ar8030_cf *y = ant[a];
            for (int s = 1; s < (int)AR8030_DL_SYMBOLS; s++) {
                const ar8030_cf *head = y + o + s * (int)AR8030_SYM_5M;
                const ar8030_cf *tail = head + AR8030_FFT_5M;
                for (int i = 0; i < (int)AR8030_CP_5M; i++) {
                    re += tail[i].re * head[i].re + tail[i].im * head[i].im;
                    im += tail[i].re * head[i].im - tail[i].im * head[i].re;
                }
            }
        }
        float mag2 = re * re + im * im;
        if (mag2 > best_mag2) {
            best_mag2 = mag2;
            best_off = o;
            best_re = re;
            best_im = im;
        }
    }

    if (out_offset) *out_offset = best_off;
    if (out_eps) *out_eps = (float)(-atan2((double)best_im, (double)best_re) / (2.0 * PI_D));
    return 0;
}

int ar8030_extract_symbols_5m(const ar8030_cf *const ant[AR8030_MAX_ANT], int n_ant, size_t ant_len,
                              int sym0_offset, float eps,
                              ar8030_cf *sym_out[AR8030_MAX_ANT],
                              float noise_out[AR8030_MAX_ANT]) {
    if (!ant || !sym_out || !noise_out || n_ant <= 0 || n_ant > AR8030_MAX_ANT || sym0_offset < 0) return -1;
    size_t need = (size_t)sym0_offset + (size_t)AR8030_DL_SYMBOLS * (size_t)AR8030_SYM_5M;
    if (ant_len < need) return -2;

    ar8030_cf prefix_turn[AR8030_TONES_5M];
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        double a = 2.0 * PI_D * (double)ar8030_tone_5m(i) * (double)(AR8030_CP_5M / 2u) / (double)AR8030_FFT_5M;
        prefix_turn[i].re = (float)cos(a);
        prefix_turn[i].im = (float)sin(a);
    }

    const double step = -2.0 * PI_D * (double)eps / (double)AR8030_FFT_5M;
    const ar8030_cf turn = { (float)cos(step), (float)sin(step) };

    for (int a = 0; a < n_ant; a++) {
        const ar8030_cf *y = ant[a];
        ar8030_cf *dst = sym_out[a];
        double quiet = 0.0;
        int quiet_n = 0;

        for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
            ar8030_cf x[AR8030_FFT_5M];
            int at = s * (int)AR8030_SYM_5M + (int)(AR8030_CP_5M / 2u);
            double phi0 = step * (double)at;
            ar8030_cf osc = { (float)cos(phi0), (float)sin(phi0) };

            for (int i = 0; i < (int)AR8030_FFT_5M; i++) {
                ar8030_cf v = y[sym0_offset + at + i];
                x[i].re = v.re * osc.re - v.im * osc.im;
                x[i].im = v.re * osc.im + v.im * osc.re;
                float nre = osc.re * turn.re - osc.im * turn.im;
                float nim = osc.re * turn.im + osc.im * turn.re;
                osc.re = nre;
                osc.im = nim;
            }
            ar8030_fft(x, (int)AR8030_FFT_5M);

            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                int bin = (ar8030_tone_5m(i) + (int)AR8030_FFT_5M) & (int)(AR8030_FFT_5M - 1u);
                ar8030_cf v = x[bin];
                ar8030_cf pt = prefix_turn[i];
                dst[s * (int)AR8030_TONES_5M + i].re = v.re * pt.re - v.im * pt.im;
                dst[s * (int)AR8030_TONES_5M + i].im = v.re * pt.im + v.im * pt.re;
            }
            if (s > 0) {
                for (int t = 221; t < 250; t++) {
                    int nt = (int)AR8030_FFT_5M - t;
                    quiet += (double)(x[t].re * x[t].re + x[t].im * x[t].im);
                    quiet += (double)(x[nt].re * x[nt].re + x[nt].im * x[nt].im);
                    quiet_n += 2;
                }
            }
        }
        noise_out[a] = (float)(quiet / (double)quiet_n) + 1e-12f;
    }
    return 0;
}

static void smooth_cf(const ar8030_cf *x, ar8030_cf *y, const float *h, int m, int count) {
    int half = (m - 1) / 2;
    for (int i = 0; i < count; i++) {
        float sr = 0.0f, si = 0.0f;
        for (int j = 0; j < m; j++) {
            int at = i + half - j;
            if (at >= 0 && at < count) {
                sr += x[at].re * h[j];
                si += x[at].im * h[j];
            }
        }
        y[i].re = sr;
        y[i].im = si;
    }
}

static void smooth_f(const float *x, float *y, const float *h, int m, int count) {
    int half = (m - 1) / 2;
    for (int i = 0; i < count; i++) {
        float s = 0.0f;
        for (int j = 0; j < m; j++) {
            int at = i + half - j;
            if (at >= 0 && at < count) s += x[at] * h[j];
        }
        y[i] = s;
    }
}

void ar8030_mrc_equalize_5m(const ar8030_cf *const sym_in[AR8030_MAX_ANT],
                            const float noise[AR8030_MAX_ANT], int n_ant,
                            ar8030_cf y_out[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                            float sure_out[AR8030_TONES_5M]) {
    if (!sym_in || !noise || n_ant <= 0 || n_ant > AR8030_MAX_ANT) return;

    float hann[11], box[15];
    for (int i = 0; i < 11; i++) hann[i] = (float)(0.5 - 0.5 * cos(2.0 * PI_D * (double)i / 10.0));
    for (int i = 0; i < 15; i++) box[i] = 1.0f / 15.0f;

    ar8030_cf H[AR8030_MAX_ANT][AR8030_TONES_5M];
    float sign[AR8030_MAX_ANT];

    for (int a = 0; a < n_ant; a++) {
        const ar8030_cf *X1 = sym_in[a] + 1 * AR8030_TONES_5M;
        const ar8030_cf *X2 = sym_in[a] + 2 * AR8030_TONES_5M;
        ar8030_cf q[AR8030_TONES_5M], qs[AR8030_TONES_5M];
        float p[AR8030_TONES_5M], ps[AR8030_TONES_5M];

        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            /* Square BPSK tones to strip data bits: X1^2 + X2^2 */
            q[i].re = (X1[i].re * X1[i].re - X1[i].im * X1[i].im)
                    + (X2[i].re * X2[i].re - X2[i].im * X2[i].im);
            q[i].im = 2.0f * (X1[i].re * X1[i].im + X2[i].re * X2[i].im);
            p[i] = 0.5f * (X1[i].re * X1[i].re + X1[i].im * X1[i].im
                         + X2[i].re * X2[i].re + X2[i].im * X2[i].im);
        }
        smooth_cf(q, qs, hann, 11, (int)AR8030_TONES_5M);
        smooth_f(p, ps, box, 15, (int)AR8030_TONES_5M);

        double phase = (double)ar8030_fast_atan2(qs[0].im, qs[0].re);
        double unwrapped = phase;
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            double now = (double)ar8030_fast_atan2(qs[i].im, qs[i].re);
            double d = now - phase;
            while (d > PI_D) d -= 2.0 * PI_D;
            while (d < -PI_D) d += 2.0 * PI_D;
            unwrapped += d;
            phase = now;
            float mag = sqrtf(ps[i] > 0.0f ? ps[i] : 0.0f), sn, cs;
            ar8030_fast_sincos((float)(unwrapped * 0.5), &sn, &cs);
            H[a][i].re = mag * cs;
            H[a][i].im = mag * sn;
        }
        sign[a] = 1.0f;
    }

    /* Align each additional antenna's +/-1 phase ambiguity against antenna 0 on header symbol 1. */
    for (int a = 1; a < n_ant; a++) {
        double agree = 0.0;
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            ar8030_cf x0 = sym_in[0][AR8030_TONES_5M + i];
            ar8030_cf xa = sym_in[a][AR8030_TONES_5M + i];
            ar8030_cf h0 = H[0][i], ha = H[a][i];
            float d0 = h0.re * h0.re + h0.im * h0.im + 1e-20f;
            float da = ha.re * ha.re + ha.im * ha.im + 1e-20f;
            /* z0 = x0 / h0, za = xa / ha; real(conj(z0) * za) */
            float z0r = (x0.re * h0.re + x0.im * h0.im) / d0;
            float z0i = (x0.im * h0.re - x0.re * h0.im) / d0;
            float zar = (xa.re * ha.re + xa.im * ha.im) / da;
            float zai = (xa.im * ha.re - xa.re * ha.im) / da;
            agree += (double)(z0r * zar + z0i * zai);
        }
        sign[a] = (agree < 0.0) ? -1.0f : 1.0f;
    }

    static const int n = (int)AR8030_TONES_5M;
    ar8030_cf w[AR8030_MAX_ANT][AR8030_TONES_5M];
    for (int i = 0; i < n; i++) {
        float den = 1e-20f;
        for (int a = 0; a < n_ant; a++)
            den += (H[a][i].re * H[a][i].re + H[a][i].im * H[a][i].im) / noise[a];
        if (sure_out) sure_out[i] = den;
        for (int a = 0; a < n_ant; a++) {
            float scale = sign[a] / (noise[a] * den);
            w[a][i].re =  H[a][i].re * scale;
            w[a][i].im = -H[a][i].im * scale;
        }
    }
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
        ar8030_cf *restrict y = y_out + s * n;
        for (int a = 0; a < n_ant; a++) {
            const ar8030_cf *restrict v = sym_in[a] + s * n;
            const ar8030_cf *restrict g = w[a];
            if (a == 0) memset(y, 0, (size_t)n * sizeof *y);
            for (int i = 0; i < n; i++) {
                y[i].re += v[i].re * g[i].re - v[i].im * g[i].im;
                y[i].im += v[i].re * g[i].im + v[i].im * g[i].re;
            }
        }
    }
}

int ar8030_wide_layout_load(ar8030_wide_layout *l, const char *path) {
    if (!l || !path) return -1;
    memset(l, 0, sizeof *l);
    FILE *f = fopen(path, "rb");
    if (!f) return -2;

    char magic[8];
    uint16_t hdr[3] = { 0 };
    int ok = fread(magic, 1, 8, f) == 8 && memcmp(magic, "AR8030W2", 8) == 0 &&
             fread(hdr, 2, 3, f) == 3;
    ok = ok && (hdr[1] == 2 || hdr[1] == 4) && hdr[2] > 4 && hdr[2] <= AR8030_WIDE_MAX_PAYLOAD;
    if (!ok) {
        fclose(f);
        return -3;
    }

    l->mcs = hdr[0];
    l->bits_per_tone = hdr[1];
    l->payload_bytes = hdr[2];

    size_t nbits = (size_t)l->payload_bytes * 8u;
    ok = fread(l->tones, 2, sizeof(l->tones) / 2, f) == sizeof(l->tones) / 2 &&
         fread(l->pilots, 2, sizeof(l->pilots) / 2, f) == sizeof(l->pilots) / 2 &&
         fread(l->signs, 1, sizeof(l->signs), f) == sizeof(l->signs);

    uint16_t marks = 0;
    ok = ok && fread(&marks, 2, 1, f) == 1 && marks > 0 && marks <= 2u * AR8030_TONES_5M;
    if (ok) {
        l->header_count = marks;
        l->header = calloc(marks, sizeof(*l->header));
        l->bit_at = calloc(nbits, sizeof(uint16_t));
        l->bit_inv[0] = calloc(nbits, sizeof(uint8_t));
        l->bit_inv[1] = calloc(nbits, sizeof(uint8_t));
        if (!l->header || !l->bit_at || !l->bit_inv[0] || !l->bit_inv[1]) ok = 0;
    }
    for (size_t i = 0; ok && i < l->header_count; i++) {
        ok = fread(&l->header[i].at, 2, 1, f) == 1 &&
             fread(&l->header[i].bit, 1, 1, f) == 1 &&
             l->header[i].at < 2u * AR8030_TONES_5M;
    }
    if (ok) {
        ok = fread(l->bit_at, 2, nbits, f) == nbits &&
             fread(l->bit_inv[0], 1, nbits, f) == nbits &&
             fread(l->bit_inv[1], 1, nbits, f) == nbits;
    }
    fclose(f);

    size_t max_block_bit = (size_t)(AR8030_DL_DATA_SYMBOLS / 2u) * AR8030_WIDE_DATA_TONES * (size_t)l->bits_per_tone;
    for (size_t i = 0; ok && i < sizeof(l->tones) / 2; i++) ok = l->tones[i] < AR8030_TONES_5M;
    for (size_t i = 0; ok && i < sizeof(l->pilots) / 2; i++) ok = l->pilots[i] < AR8030_TONES_5M;
    for (size_t i = 0; ok && i < nbits; i++) ok = l->bit_at[i] < max_block_bit;

    if (!ok) {
        ar8030_wide_layout_free(l);
        return -4;
    }
    return 0;
}

void ar8030_wide_layout_free(ar8030_wide_layout *l) {
    if (!l) return;
    free(l->header);
    free(l->bit_at);
    free(l->bit_inv[0]);
    free(l->bit_inv[1]);
    memset(l, 0, sizeof *l);
}

size_t ar8030_wide_layout_apply(const ar8030_wide_layout *l, int block,
                                const uint8_t *block_bits,
                                uint8_t payload[AR8030_WIDE_MAX_PAYLOAD]) {
    if (!l || !block_bits || !payload || (block != 0 && block != 1) || l->payload_bytes <= 0) return 0;
    memset(payload, 0, (size_t)l->payload_bytes);
    int nbits = l->payload_bytes * 8;
    for (int i = 0; i < nbits; i++) {
        uint16_t at = l->bit_at[i];
        uint8_t v = (uint8_t)(((block_bits[at >> 3] >> (7 - (at & 7))) & 1u) ^ l->bit_inv[block][i]);
        if (v) payload[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
    }
    if (payload[0] == 0xfeu && payload[1] == 0xa5u) return (size_t)l->payload_bytes; /* telemetry packet */
    int len = l->payload_bytes;
    while (len > 0 && payload[len - 1] == 0u) len--;
    if (len == 0) return 0;
    return (l->payload_bytes - len >= 4) ? (size_t)len : (size_t)l->payload_bytes;
}

int ar8030_select_wide_layout(const ar8030_wide_layout *const *layouts,
                              size_t count,
                              const ar8030_cf hdr_syms[2 * AR8030_TONES_5M],
                              int sign_known,
                              int *out_sign) {
    if (!layouts || count == 0u || !hdr_syms) return -1;
    int best_idx = -1;
    int best_sign = 1;
    float best_score = 0.0f;
    const int n_signs = sign_known ? 1 : 2;
    for (size_t i = 0u; i < count; i++) {
        const ar8030_wide_layout *w = layouts[i];
        if (!w || w->header_count == 0u || !w->header) continue;
        for (int si = 0; si < n_signs; si++) {
            int sg = (si == 0) ? 1 : -1;
            float score = 0.0f;
            int wrong = 0;
            for (size_t m = 0u; m < w->header_count; m++) {
                uint16_t at = w->header[m].at;
                if (at >= 2u * AR8030_TONES_5M) {
                    wrong += 2;
                    break;
                }
                float expect = w->header[m].bit ? 1.0f : -1.0f;
                float v = hdr_syms[at].re * expect * (float)sg;
                score += v;
                if (v < 0.0f) wrong++;
            }
            if (wrong <= 1 && (best_idx < 0 || score > best_score)) {
                best_idx = (int)i;
                best_score = score;
                best_sign = sg;
            }
        }
    }
    if (out_sign) *out_sign = best_sign;
    return best_idx;
}

static int read_l1_check(FILE *f, ar8030_l1_check *c) {
    uint16_t n = 0;
    if (fread(&n, 2, 1, f) != 1 || n > AR8030_BASE_BLOCK_BITS) return -1;
    c->len = n;
    c->at = n ? malloc((size_t)n * sizeof(uint16_t)) : NULL;
    if (n && !c->at) return -2;
    if ((n && fread(c->at, 2, n, f) != n) || fread(c->parity, 1, 2, f) != 2) {
        free(c->at);
        c->at = NULL;
        c->len = 0;
        return -3;
    }
    for (size_t i = 0; i < c->len; i++) {
        if (c->at[i] >= AR8030_BASE_BLOCK_BITS) {
            free(c->at);
            c->at = NULL;
            c->len = 0;
            return -4;
        }
    }
    return 0;
}

int ar8030_base_layout_load(ar8030_base_layout *l, const char *path) {
    if (!l || !path) return -1;
    memset(l, 0, sizeof *l);
    FILE *f = fopen(path, "rb");
    if (!f) return -2;

    char magic[8];
    int ok = fread(magic, 1, 8, f) == 8 && memcmp(magic, "AR8030L1", 8) == 0 &&
             fread(l->reference, sizeof(ar8030_cf), AR8030_TONES_5M, f) == AR8030_TONES_5M &&
             fread(l->pattern, 1, sizeof l->pattern, f) == sizeof l->pattern &&
             fread(l->tones, 2, sizeof(l->tones) / 2, f) == sizeof(l->tones) / 2 &&
             fread(l->bit_at, 2, AR8030_BASE_PAYLOAD * 8, f) == AR8030_BASE_PAYLOAD * 8 &&
             fread(l->bit_inv[0], 1, AR8030_BASE_PAYLOAD * 8, f) == AR8030_BASE_PAYLOAD * 8 &&
             fread(l->bit_inv[1], 1, AR8030_BASE_PAYLOAD * 8, f) == AR8030_BASE_PAYLOAD * 8;

    uint16_t n_unsent = 0;
    ok = ok && fread(&n_unsent, 2, 1, f) == 1 && n_unsent <= AR8030_BASE_PAYLOAD * 8;
    if (ok && n_unsent > 0) {
        l->unsent = calloc(n_unsent, sizeof(*l->unsent));
        if (!l->unsent) ok = 0;
        else l->unsent_count = n_unsent;
    }
    for (size_t i = 0; ok && i < l->unsent_count; i++) {
        uint8_t nc = 0;
        ok = fread(&l->unsent[i].bit, 2, 1, f) == 1 &&
             fread(&nc, 1, 1, f) == 1 &&
             l->unsent[i].bit < AR8030_BASE_PAYLOAD * 8;
        if (ok && nc > 0) {
            l->unsent[i].checks = calloc(nc, sizeof(ar8030_l1_check));
            if (!l->unsent[i].checks) ok = 0;
            else l->unsent[i].check_count = nc;
            for (size_t j = 0; ok && j < l->unsent[i].check_count; j++) {
                if (read_l1_check(f, &l->unsent[i].checks[j]) != 0) ok = 0;
            }
        }
    }

    uint16_t n_video = 0;
    ok = ok && fread(&n_video, 2, 1, f) == 1 && n_video < 1000;
    if (ok && n_video > 0) {
        l->video = calloc(n_video, sizeof(ar8030_l1_check));
        if (!l->video) ok = 0;
        else l->video_count = n_video;
        for (size_t i = 0; ok && i < l->video_count; i++) {
            if (read_l1_check(f, &l->video[i]) != 0) ok = 0;
        }
    }
    fclose(f);

    for (size_t i = 0; ok && i < sizeof(l->tones) / 2; i++) ok = l->tones[i] < AR8030_TONES_5M;
    for (size_t i = 0; ok && i < AR8030_BASE_PAYLOAD * 8; i++) ok = l->bit_at[i] < AR8030_BASE_BLOCK_BITS;

    if (!ok) {
        ar8030_base_layout_free(l);
        return -3;
    }
    return 0;
}

void ar8030_base_layout_free(ar8030_base_layout *l) {
    if (!l) return;
    for (size_t i = 0; i < l->unsent_count; i++) {
        for (size_t j = 0; j < l->unsent[i].check_count; j++) free(l->unsent[i].checks[j].at);
        free(l->unsent[i].checks);
    }
    free(l->unsent);
    for (size_t i = 0; i < l->video_count; i++) free(l->video[i].at);
    free(l->video);
    memset(l, 0, sizeof *l);
}

static inline int l1_bit_of(const uint8_t *bits, uint16_t i) {
    return (bits[i >> 3] >> (7 - (i & 7))) & 1;
}

static int l1_check_parity(const ar8030_l1_check *c, const uint8_t *bits, int block) {
    int p = 0;
    for (size_t i = 0; i < c->len; i++) p ^= l1_bit_of(bits, c->at[i]);
    return p ^ (int)c->parity[block];
}

size_t ar8030_base_layout_apply(const ar8030_base_layout *l, int block,
                                const uint8_t block_bits[AR8030_BASE_BLOCK_BITS / 8],
                                int require_video_checks,
                                uint8_t payload[AR8030_BASE_PAYLOAD]) {
    if (!l || !block_bits || !payload || (block != 0 && block != 1)) return 0;

    int failed[8] = { 0 };
    int shorter = 0;
    for (size_t i = 0; i < l->video_count; i++) {
        int f = l1_check_parity(&l->video[i], block_bits, block);
        if (i < 8) {
            failed[i] = f;
            shorter |= f;
        } else if (f && require_video_checks) {
            return 0;
        }
    }
    if (!require_video_checks) shorter = 1;

    memset(payload, 0, AR8030_BASE_PAYLOAD);
    for (int i = 0; i < AR8030_BASE_PAYLOAD * 8; i++) {
        int v = l1_bit_of(block_bits, l->bit_at[i]) ^ (int)l->bit_inv[block][i];
        if (v) payload[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
    }

    for (size_t i = 0; i < l->unsent_count; i++) {
        const ar8030_l1_unsent *u = &l->unsent[i];
        size_t ones = 0;
        for (size_t j = 0; j < u->check_count; j++) {
            ones += (size_t)l1_check_parity(&u->checks[j], block_bits, block);
        }
        int v = (ones * 2u > u->check_count) ? 1 : 0;
        if (shorter) {
            if (u->bit == 63 * 8 + 7 && u->check_count > 3) v = l1_check_parity(&u->checks[3], block_bits, block);
            if (u->bit == 82 * 8 + 7 && u->check_count > 1) v = l1_check_parity(&u->checks[1], block_bits, block) ^ failed[2];
            if (u->bit == 117 * 8 + 3 && u->check_count > 0) v = l1_check_parity(&u->checks[0], block_bits, block);
        }
        uint8_t mask = (uint8_t)(0x80u >> (u->bit & 7));
        if (v) payload[u->bit >> 3] |= mask;
        else payload[u->bit >> 3] &= (uint8_t)(~mask);
    }

    size_t len = AR8030_BASE_PAYLOAD;
    if (shorter) {
        for (size_t i = 0; i < l->unsent_count; i++) {
            uint16_t b = l->unsent[i].bit;
            size_t byte = b >> 3;
            uint8_t mask = (uint8_t)(0x80u >> (b & 7));
            if (byte >= 3 && payload[byte] == mask &&
                !payload[byte - 1] && !payload[byte - 2] && !payload[byte - 3]) {
                payload[byte] = 0;
            }
        }
        while (len > 0 && payload[len - 1] == 0) len--;
    }
    if (len == 0) return 0;
    if (payload[0] == 0xfeu && payload[1] == 0xa5u) return AR8030_BASE_PAYLOAD;
    return len;
}

int ar8030_ldpc_map_load(ar8030_ldpc_map *m, const char *path) {
    if (!m || !path) return -1;
    memset(m, 0, sizeof *m);
    FILE *f = fopen(path, "rb");
    if (!f) return -2;

    char magic[8];
    if (fread(magic, 1, 8, f) != 8 || memcmp(magic, "AR8030C1", 8) != 0) {
        fclose(f);
        return -3;
    }
    size_t cap = (size_t)AR8030_LDPC_MAX_WORDS * (size_t)AR8030_LDPC_N;
    uint16_t *buf = malloc(cap * sizeof(uint16_t));
    if (!buf) {
        fclose(f);
        return -4;
    }
    size_t got = fread(buf, sizeof(uint16_t), cap, f);
    fclose(f);
    if (got == 0 || (got % (size_t)AR8030_LDPC_N) != 0) {
        free(buf);
        return -5;
    }
    m->words = (int)(got / (size_t)AR8030_LDPC_N);
    m->map = buf;
    return 0;
}

void ar8030_ldpc_map_free(ar8030_ldpc_map *m) {
    if (!m) return;
    free(m->map);
    memset(m, 0, sizeof *m);
}

void ar8030_synth_uplink_symbols(const int16_t tone_bins[AR8030_UL_TONES],
                                 const ar8030_cf symbols[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES],
                                 ar8030_cf out[AR8030_UL_DATA_SYMBOLS * AR8030_SYM_5M]) {
    ar8030_cf freq[AR8030_FFT_5M];
    for (int s = 0; s < (int)AR8030_UL_DATA_SYMBOLS; s++) {
        memset(freq, 0, sizeof freq);
        const ar8030_cf *src = symbols + s * AR8030_UL_TONES;
        for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
            int bin = ((int)tone_bins[j] + (int)AR8030_FFT_5M) & (int)(AR8030_FFT_5M - 1u);
            freq[bin] = src[j];
        }
        ar8030_ifft(freq, (int)AR8030_FFT_5M);
        ar8030_cf *dst = out + s * (int)AR8030_SYM_5M;
        /* Prepend 32-sample cyclic prefix from end of IFFT output */
        memcpy(dst, freq + (AR8030_FFT_5M - AR8030_CP_5M), AR8030_CP_5M * sizeof(ar8030_cf));
        memcpy(dst + AR8030_CP_5M, freq, AR8030_FFT_5M * sizeof(ar8030_cf));
    }
}
