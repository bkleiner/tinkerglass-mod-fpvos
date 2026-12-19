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

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

float ar8030_find_pilot_lock_5m(const ar8030_cf *sym_ant0, int avail_syms,
                                const uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                                const int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                                int tone_shift,
                                int *out_ds_off) {
    if (!sym_ant0 || !pilots || !signs || avail_syms < 7) return 0.0f;

    float best_score = 0.0f;
    int best_off = 0;

    for (int ds_off = -6; ds_off <= 17; ds_off++) {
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
                double sg = (double)signs[(ds + 6) * AR8030_WIDE_PILOTS + j] *
                            (double)signs[ds * AR8030_WIDE_PILOTS + j];
                /* s6 * conj(s0) * sg */
                double pr = (s6[idx].re * s0[idx].re + s6[idx].im * s0[idx].im) * sg;
                double pi = (s6[idx].im * s0[idx].re - s6[idx].re * s0[idx].im) * sg;
                sum_re += pr;
                sum_im += pi;
                sum_abs += sqrt(pr * pr + pi * pi);
                pairs++;
            }
        }
        if (pairs < 96 || sum_abs <= 1e-12) continue;
        float score = (float)(sqrt(sum_re * sum_re + sum_im * sum_im) / sum_abs);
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

static int8_t clamp_i8(float v) {
    if (v > 127.0f) return 127;
    if (v < -127.0f) return -127;
    return (int8_t)lroundf(v);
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

    ar8030_cf *z = calloc((size_t)AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES, sizeof(ar8030_cf));
    if (!z) return;
    float sym_power[AR8030_DL_DATA_SYMBOLS];

    for (int s = 0; s < (int)AR8030_DL_DATA_SYMBOLS; s++) {
        const ar8030_cf *y = y_in + (size_t)(s + 3) * AR8030_TONES_5M;
        ar8030_cf q[AR8030_WIDE_PILOTS];
        int pt[AR8030_WIDE_PILOTS];
        for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
            uint16_t pidx = pilots[s * AR8030_WIDE_PILOTS + j];
            float sg = (float)signs[s * AR8030_WIDE_PILOTS + j];
            q[j].re = y[pidx].re * sg;
            q[j].im = y[pidx].im * sg;
            pt[j] = ar8030_tone_5m((int)pidx);
        }

        /* Coarse-to-fine pilot slope search (401 slopes, step 5e-5 rad/tone). */
        int best_k = 200;
        float best_mag2 = -1.0f;
        float best_re = 1.0f, best_im = 0.0f;
        for (int pass = 0; pass < 2; pass++) {
            int k_lo = (pass == 0) ? 0 : (best_k - 19 > 0 ? best_k - 19 : 0);
            int k_hi = (pass == 0) ? 400 : (best_k + 19 < 400 ? best_k + 19 : 400);
            int k_step = (pass == 0) ? 20 : 1;
            for (int k = k_lo; k <= k_hi; k += k_step) {
                double sl = 5e-5 * (double)(k - 200);
                double sr = 0.0, si = 0.0;
                for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
                    double a = -sl * (double)pt[j];
                    double c = cos(a), sn = sin(a);
                    sr += (double)q[j].re * c - (double)q[j].im * sn;
                    si += (double)q[j].re * sn + (double)q[j].im * c;
                }
                float m2 = (float)(sr * sr + si * si);
                if (m2 > best_mag2) {
                    best_mag2 = m2;
                    best_k = k;
                    best_re = (float)sr;
                    best_im = (float)si;
                }
            }
        }
        double slope = 5e-5 * (double)(best_k - 200);
        double phase = atan2((double)best_im, (double)best_re);

        ar8030_cf *d = z + (size_t)s * AR8030_WIDE_DATA_TONES;
        const uint16_t *tlist = data_tones + (size_t)s * AR8030_WIDE_DATA_TONES;
        float power = 1e-20f;
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            int t = ar8030_tone_5m((int)tlist[j]);
            double a = -(phase + slope * (double)t);
            float c = (float)cos(a), sn = (float)sin(a);
            ar8030_cf v = y[tlist[j]];
            d[j].re = v.re * c - v.im * sn;
            d[j].im = v.re * sn + v.im * c;
            power += d[j].re * d[j].re + d[j].im * d[j].im;
        }
        sym_power[s] = power / (float)AR8030_WIDE_DATA_TONES;
        float gain = 1.0f / sqrtf(sym_power[s]);
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            d[j].re *= gain;
            d[j].im *= gain;
        }

        /* 2 iterations of decision-directed phase, tilt, and amplitude refinement. */
        for (int it = 0; it < 2; it++) {
            double sw = 0.0, sx = 0.0, sa = 0.0, sxx = 0.0, sxa = 0.0;
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                float rr = qam_level(d[j].re, four, inner, border);
                float ri = qam_level(d[j].im, four, inner, border);
                double wt = (double)(rr * rr + ri * ri);
                double err_re = (double)d[j].re * (double)rr + (double)d[j].im * (double)ri;
                double err_im = (double)d[j].im * (double)rr - (double)d[j].re * (double)ri;
                double a = atan2(err_im, err_re);
                double x = (double)ar8030_tone_5m((int)tlist[j]);
                sw += wt;
                sx += wt * x;
                sa += wt * a;
                sxx += wt * x * x;
                sxa += wt * x * a;
            }
            double denom = sw * sxx - sx * sx;
            double tilt = (fabs(denom) > 1e-12) ? ((sw * sxa - sx * sa) / denom) : 0.0;
            double shift = (sw > 1e-12) ? ((sa - tilt * sx) / sw) : 0.0;

            double along = 0.0, size = 0.0;
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                double a = -(shift + tilt * (double)ar8030_tone_5m((int)tlist[j]));
                float c = (float)cos(a), sn = (float)sin(a);
                float nr = d[j].re * c - d[j].im * sn;
                float ni = d[j].re * sn + d[j].im * c;
                d[j].re = nr;
                d[j].im = ni;
                float rr = qam_level(nr, four, inner, border);
                float ri = qam_level(ni, four, inner, border);
                along += (double)(rr * nr + ri * ni);
                size += (double)(rr * rr + ri * ri);
            }
            if (along > 1e-9) {
                float back = (float)(size / along);
                for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                    d[j].re *= back;
                    d[j].im *= back;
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

    const size_t blk_tones = (AR8030_DL_DATA_SYMBOLS / 2u) * AR8030_WIDE_DATA_TONES;
    const size_t blk_bytes = (blk_tones * (size_t)bits_per_tone) / 8u;

    for (int h = 0; h < 2; h++) {
        uint8_t *bits = block_bits_out ? block_bits_out[h] : NULL;
        int8_t  *soft = soft_out ? soft_out[h] : NULL;
        if (bits) memset(bits, 0, blk_bytes);
        int bad = 0;
        size_t nb = 0;

        for (size_t k = 0; k < blk_tones; k++) {
            size_t idx = (size_t)h * blk_tones + k;
            float re = z[idx].re;
            float im = z[idx].im;
            int d_re = fabsf(re) < margin || (four && fabsf(fabsf(re) - border) < margin);
            int d_im = fabsf(im) < margin || (four && fabsf(fabsf(im) - border) < margin);
            if (d_re || d_im) bad++;

            float snr_w = sure ? (sure[data_tones[idx]] / mean_sure) : 1.0f;
            if (snr_w > 2.0f) snr_w = 2.0f;
            int sym_idx = (int)(idx / AR8030_WIDE_DATA_TONES);
            float scale = (sym_power[sym_idx] < 0.6f * usual_power) ? 0.0f : (snr_w * (32.0f / inner));

            if (bits && re > 0.0f) bits[nb >> 3] |= (uint8_t)(0x80u >> (nb & 7u));
            if (soft) soft[nb] = clamp_i8(re * scale);
            nb++;
            if (four) {
                if (bits && fabsf(re) < border) bits[nb >> 3] |= (uint8_t)(0x80u >> (nb & 7u));
                if (soft) soft[nb] = clamp_i8((border - fabsf(re)) * scale);
                nb++;
            }
            if (bits && im > 0.0f) bits[nb >> 3] |= (uint8_t)(0x80u >> (nb & 7u));
            if (soft) soft[nb] = clamp_i8(im * scale);
            nb++;
            if (four) {
                if (bits && fabsf(im) < border) bits[nb >> 3] |= (uint8_t)(0x80u >> (nb & 7u));
                if (soft) soft[nb] = clamp_i8((border - fabsf(im)) * scale);
                nb++;
            }
        }
        if (bad_out) bad_out[h] = bad;
    }
    free(z);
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

        double phase = atan2((double)qs[0].im, (double)qs[0].re);
        double unwrapped = phase;
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            double now = atan2((double)qs[i].im, (double)qs[i].re);
            double d = now - phase;
            while (d > PI_D) d -= 2.0 * PI_D;
            while (d < -PI_D) d += 2.0 * PI_D;
            unwrapped += d;
            phase = now;
            float mag = sqrtf(ps[i] > 0.0f ? ps[i] : 0.0f);
            float ang = (float)(unwrapped * 0.5);
            H[a][i].re = mag * cosf(ang);
            H[a][i].im = mag * sinf(ang);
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

    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        float den = 1e-20f;
        for (int a = 0; a < n_ant; a++) {
            float h2 = H[a][i].re * H[a][i].re + H[a][i].im * H[a][i].im;
            den += h2 / noise[a];
        }
        if (sure_out) sure_out[i] = den;

        ar8030_cf w[AR8030_MAX_ANT];
        for (int a = 0; a < n_ant; a++) {
            float scale = sign[a] / (noise[a] * den);
            w[a].re =  H[a][i].re * scale;
            w[a].im = -H[a][i].im * scale;
        }
        for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
            float sr = 0.0f, si = 0.0f;
            for (int a = 0; a < n_ant; a++) {
                ar8030_cf v = sym_in[a][s * (int)AR8030_TONES_5M + i];
                sr += v.re * w[a].re - v.im * w[a].im;
                si += v.re * w[a].im + v.im * w[a].re;
            }
            y_out[s * (int)AR8030_TONES_5M + i].re = sr;
            y_out[s * (int)AR8030_TONES_5M + i].im = si;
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
