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
    if (payload[0] == 0xfeu && payload[1] == 0xa5u) return 0; /* telemetry packet */
    int len = l->payload_bytes;
    while (len > 0 && payload[len - 1] == 0u) len--;
    if (len == 0) return 0;
    return (l->payload_bytes - len >= 4) ? (size_t)len : (size_t)l->payload_bytes;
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
