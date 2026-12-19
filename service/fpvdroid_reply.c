/*
 * fpvdroid_reply.c — fpvDROID reply body -> 802.11n HT data waveform -> Sparrow2 uplink IQ.
 *
 * Implemented from IEEE 802.11-2016 clause 19 (HT PHY), 20 MHz, 1 stream, MCS 7,
 * short GI. Only the data field is synthesized: the reply sits inside it.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvdroid_reply.h"

#define _GNU_SOURCE
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#define PI_D        3.14159265358979323846
#define HT_NDBPS    260u
#define HT_NCBPS    312u
#define HT_NSD      52
#define FS_WIFI     20e6

/* Resampler 20 -> 15.4375 MS/s = 247/320 (FPVDROID_TX_FS_HZ: the Goggles 3 TX DAC runs at 247 MHz,
 * 16x interpolation). Overridable so host tools can synthesize at the RX rate (96/125 = 15.36 MS/s). */
#ifndef RS_UP
#define RS_UP       247
#define RS_DOWN     320
#endif
#define FS_S2       (FS_WIFI * RS_UP / RS_DOWN)
#define RS_HALF     96          /* taps per phase = 2 * RS_HALF (9.6 us span @ 20 MS/s) */
#define RS_CUTOFF   1.5e6       /* reply occupies +-1.18 MHz (+77 kHz); LS-shaped band is [-1.68, +1.53] MHz */
#define RS_BETA     7.0

static const uint8_t k_hdr[FPVDROID_HDR_BYTES] = {
    0x40, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x02, 0x46,
    0x50, 0x56, 0x00, 0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00,
};

void fpvdroid_reply_default_cfg(fpvdroid_reply_cfg *cfg) {
    cfg->chan_off_hz = 4e6;
    cfg->dl_hz       = -480062.5;
    cfg->ul_rel_hz   = 77e3;
    cfg->target_rms  = 500.0f;
    cfg->conj        = 0;
}

uint32_t fpvdroid_crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffffu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c & 1u) ? (c >> 1) ^ 0xedb88320u : c >> 1;
    }
    return ~c;
}

void fpvdroid_pilot_polarity(int8_t out[127]) {
    /* p_0..p_126: x^7 + x^4 + 1 scrambler with all-ones seed, 0 -> +1, 1 -> -1 */
    uint8_t r = 0x7fu;
    for (int i = 0; i < 127; i++) {
        uint8_t b = (uint8_t)(((r >> 6) ^ (r >> 3)) & 1u);
        r = (uint8_t)(((r << 1) | b) & 0x7fu);
        out[i] = b ? -1 : 1;
    }
}

void fpvdroid_ht20_interleave_perm(uint16_t perm[312]) {
    /* HT 20 MHz, N_COL = 13, N_ROW = 4 * N_BPSCS (24), s = 3 */
    for (unsigned k = 0; k < HT_NCBPS; k++) {
        unsigned i = 24u * (k % 13u) + k / 13u;
        unsigned j = 3u * (i / 3u) + (i + HT_NCBPS - (13u * i) / HT_NCBPS) % 3u;
        perm[k] = (uint16_t)j;
    }
}

/* In-place radix-2 inverse FFT of 64 complex points (unnormalized), static twiddles. */
static float g_tw_re[32], g_tw_im[32];
static int g_tw_ready;

static void ifft64(float *re, float *im) {
    if (!g_tw_ready) {
        for (int k = 0; k < 32; k++) {
            g_tw_re[k] = (float)cos(2.0 * PI_D * k / 64.0);
            g_tw_im[k] = (float)sin(2.0 * PI_D * k / 64.0);
        }
        g_tw_ready = 1;
    }
    for (unsigned i = 1, j = 0; i < 64; i++) {
        unsigned bit = 32;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (unsigned len = 2, step = 32; len <= 64; len <<= 1, step >>= 1) {
        for (unsigned i = 0; i < 64; i += len) {
            for (unsigned k = 0; k < len / 2; k++) {
                float wr = g_tw_re[k * step], wi = g_tw_im[k * step];
                unsigned a = i + k, b = i + k + len / 2;
                float vr = re[b] * wr - im[b] * wi;
                float vi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - vr; im[b] = im[a] - vi;
                re[a] += vr;        im[a] += vi;
            }
        }
    }
}

/* Multiply n complex samples by exp(j*2*pi*f*k/fs) using a renormalised phasor recurrence. */
static void mix_inplace(float *x, size_t n, double f, double fs) {
    const double a = 2.0 * PI_D * f / fs;
    const double sr = cos(a), si = sin(a);
    double pr = 1.0, pi = 0.0;
    for (size_t k = 0; k < n; k++) {
        float c = (float)pr, s = (float)pi;
        float r = x[2 * k], i = x[2 * k + 1];
        x[2 * k]     = r * c - i * s;
        x[2 * k + 1] = r * s + i * c;
        double nr = pr * sr - pi * si;
        pi = pr * si + pi * sr;
        pr = nr;
        if ((k & 1023u) == 1023u) {
            double m = 1.0 / sqrt(pr * pr + pi * pi);
            pr *= m;
            pi *= m;
        }
    }
}

int fpvdroid_body_to_wifi(const uint8_t body[FPVDROID_BODY_BYTES], float *iq20_out) {
    if (!body || !iq20_out) return -1;
    const size_t nbits = (size_t)FPVDROID_DATA_SYMS * HT_NDBPS;          /* 123,240 */
    const size_t ncoded = (size_t)FPVDROID_DATA_SYMS * HT_NCBPS;         /* 147,888 */
    uint8_t *psdu = malloc(FPVDROID_PSDU_BYTES);
    uint8_t *bits = calloc(nbits, 1);
    uint8_t *coded = malloc(ncoded);
    if (!psdu || !bits || !coded) { free(psdu); free(bits); free(coded); return -1; }

    memcpy(psdu, k_hdr, FPVDROID_HDR_BYTES);
    memcpy(psdu + FPVDROID_HDR_BYTES, body, FPVDROID_BODY_BYTES);
    uint32_t fcs = fpvdroid_crc32(psdu, FPVDROID_HDR_BYTES + FPVDROID_BODY_BYTES);
    for (int i = 0; i < 4; i++) psdu[FPVDROID_HDR_BYTES + FPVDROID_BODY_BYTES + i] = (uint8_t)(fcs >> (8 * i));

    /* SERVICE (16 zero bits) + PSDU (LSB first) + 6 tail + pad, then scramble.
     * Scrambler output starts 1,1,1,1,0,0,0 (seed as fpvDROID's driver produces it). */
    for (size_t i = 0; i < FPVDROID_PSDU_BYTES; i++)
        for (int k = 0; k < 8; k++) bits[16 + i * 8 + k] = (uint8_t)((psdu[i] >> k) & 1u);
    {
        uint8_t s[7] = {1, 1, 1, 1, 0, 0, 0};
        for (size_t n = 0; n < nbits; n++) {
            uint8_t sb = (n < 7) ? s[n] : 0u;
            if (n >= 7) {
                sb = s[(n - 7) % 7] ^ s[(n - 4) % 7];
                s[n % 7] = sb;
            }
            bits[n] ^= sb;
        }
        size_t tail = 16u + (size_t)FPVDROID_PSDU_BYTES * 8u;
        for (int k = 0; k < 6; k++) bits[tail + k] = 0u; /* tail bits forced to zero after scrambling */
    }

    /* K=7 BCC (133, 171), punctured to 5/6 with A1 B1 A2 . . B3 A4 . . B5 per 5 input bits. */
    {
        static const uint8_t pun[10] = {1, 1, 1, 0, 0, 1, 1, 0, 0, 1};
        unsigned reg = 0;
        size_t o = 0;
        for (size_t t = 0; t < nbits; t++) {
            unsigned full = ((unsigned)bits[t] << 6) | reg;
            uint8_t a = (uint8_t)__builtin_parity(full & 0133u);
            uint8_t b = (uint8_t)__builtin_parity(full & 0171u);
            reg = full >> 1;
            if (pun[(2 * t) % 10]) coded[o++] = a;
            if (pun[(2 * t + 1) % 10]) coded[o++] = b;
        }
        if (o != ncoded) { free(psdu); free(bits); free(coded); return -2; }
    }

    uint16_t perm[HT_NCBPS];
    fpvdroid_ht20_interleave_perm(perm);
    int8_t pol[127];
    fpvdroid_pilot_polarity(pol);
    static const float lv[8] = {-7, -5, -1, -3, 7, 5, 1, 3};
    const float qn = 1.0f / sqrtf(42.0f);

    uint8_t sent[HT_NCBPS];
    float re[64], im[64];
    for (unsigned s = 0; s < FPVDROID_DATA_SYMS; s++) {
        const uint8_t *cs = coded + (size_t)s * HT_NCBPS;
        for (unsigned k = 0; k < HT_NCBPS; k++) sent[perm[k]] = cs[k];
        memset(re, 0, sizeof re);
        memset(im, 0, sizeof im);
        int j = 0;
        for (int sc = -28; sc <= 28; sc++) {
            if (sc == 0) continue;
            unsigned bin = (unsigned)((sc + 64) % 64);
            int m = (sc == -21) ? 0 : (sc == -7) ? 1 : (sc == 7) ? 2 : (sc == 21) ? 3 : -1;
            if (m >= 0) {
                static const int sg[4] = {1, 1, 1, -1};
                re[bin] = (float)(sg[(m + (int)s) % 4] * pol[(s + 3u) % 127u]);
                continue;
            }
            const uint8_t *v = &sent[j * 6];
            re[bin] = lv[v[0] * 4 + v[1] * 2 + v[2]] * qn;
            im[bin] = lv[v[3] * 4 + v[4] * 2 + v[5]] * qn;
            j++;
        }
        ifft64(re, im);
        float *dst = iq20_out + (size_t)s * FPVDROID_SYM_SAMPLES * 2u;
        const float sc = 1.0f / 8.0f;
        for (int i = 0; i < 8; i++) {
            dst[2 * i]     = re[56 + i] * sc;
            dst[2 * i + 1] = im[56 + i] * sc;
        }
        for (int i = 0; i < 64; i++) {
            dst[2 * (8 + i)]     = re[i] * sc;
            dst[2 * (8 + i) + 1] = im[i] * sc;
        }
    }
    free(psdu);
    free(bits);
    free(coded);
    return 0;
}

static double bessel_i0(double x) {
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 50; k++) {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
    }
    return sum;
}

/* h[p][t], t = 0..2*RS_HALF-1 ; tap t weights input n0 - RS_HALF + 1 + t at phase p. */
static float *rs_table(void) {
    static float *tab = NULL;
    if (tab) return tab;
    float *t = malloc(sizeof(float) * RS_UP * 2 * RS_HALF);
    if (!t) return NULL;
    const double fcn = 2.0 * RS_CUTOFF / FS_WIFI;
    const double i0b = bessel_i0(RS_BETA);
    for (int p = 0; p < RS_UP; p++) {
        double sum = 0.0;
        for (int k = 0; k < 2 * RS_HALF; k++) {
            /* distance (input samples) between output instant and tap */
            double d = (double)p / RS_UP + (double)(RS_HALF - 1 - k);
            double x = PI_D * fcn * d;
            double sinc = fabs(x) < 1e-12 ? 1.0 : sin(x) / x;
            double r = d / (double)RS_HALF;
            double w = fabs(r) >= 1.0 ? 0.0 : bessel_i0(RS_BETA * sqrt(1.0 - r * r)) / i0b;
            double h = fcn * sinc * w;
            t[p * 2 * RS_HALF + k] = (float)h;
            sum += h;
        }
        for (int k = 0; k < 2 * RS_HALF; k++) t[p * 2 * RS_HALF + k] /= (float)sum; /* unity DC gain */
    }
    tab = t;
    return tab;
}

size_t fpvdroid_wifi_to_s2(const float *iq20, size_t n20,
                           const fpvdroid_reply_cfg *cfg_in,
                           ar8030_ci16 *out, size_t out_cap) {
    if (!iq20 || !out || out_cap < FPVDROID_OUT_SAMPLES) return 0;
    fpvdroid_reply_cfg cfg;
    if (cfg_in) cfg = *cfg_in; else fpvdroid_reply_default_cfg(&cfg);
    const float *h = rs_table();
    float *x = malloc(sizeof(float) * 2u * n20);
    float *y = malloc(sizeof(float) * 2u * FPVDROID_OUT_SAMPLES);
    if (!h || !x || !y) { free(x); free(y); return 0; }
    memcpy(x, iq20, sizeof(float) * 2u * n20);

    /* Reply centre (Wi-Fi frame) -> DC. */
    mix_inplace(x, n20, -(cfg.chan_off_hz + cfg.ul_rel_hz), FS_WIFI);

    /* Polyphase low-pass + resample; output 0 at input FPVDROID_REPLY_LEAD - lead. */
    const long in0_up = (long)(FPVDROID_REPLY_LEAD - FPVDROID_OUT_LEAD_US * 20.0) * RS_UP;
    const double f_out = cfg.dl_hz + cfg.ul_rel_hz;
    double pw = 0.0;
    size_t pw_n = 0;
    const size_t reply_from = (size_t)(FPVDROID_OUT_LEAD_US * FS_S2 * 1e-6);
    const size_t reply_to = reply_from + (size_t)(FPVDROID_REPLY_US * FS_S2 * 1e-6);
    for (size_t m = 0; m < FPVDROID_OUT_SAMPLES; m++) {
        long tu = in0_up + (long)m * RS_DOWN;
        long n0 = tu / RS_UP;
        int p = (int)(tu % RS_UP);
        const float *hp = h + p * 2 * RS_HALF;
        long k0 = n0 - RS_HALF + 1;
        int klo = k0 < 0 ? (int)-k0 : 0;
        int khi = 2 * RS_HALF;
        if (k0 + khi > (long)n20) khi = (int)((long)n20 - k0);
        float ar = 0.0f, ai = 0.0f;
        if (khi > klo) {
            const float *xp = x + 2 * k0;
            for (int k = klo; k < khi; k++) {
                ar += hp[k] * xp[2 * k];
                ai += hp[k] * xp[2 * k + 1];
            }
        }
        y[2 * m] = ar;
        y[2 * m + 1] = ai;
    }
    mix_inplace(y, FPVDROID_OUT_SAMPLES, f_out, FS_S2);
    for (size_t m = 0; m < FPVDROID_OUT_SAMPLES; m++) {
        if (cfg.conj) y[2 * m + 1] = -y[2 * m + 1];
        if (m >= reply_from && m < reply_to) {
            pw += (double)y[2 * m] * y[2 * m] + (double)y[2 * m + 1] * y[2 * m + 1];
            pw_n++;
        }
    }
    float g = pw_n ? cfg.target_rms / (float)sqrt(pw / (double)pw_n) : 1.0f;
    for (size_t m = 0; m < FPVDROID_OUT_SAMPLES; m++) {
        long vi = lrintf(y[2 * m] * g), vq = lrintf(y[2 * m + 1] * g);
        if (vi > 2047) vi = 2047;
        if (vi < -2047) vi = -2047;
        if (vq > 2047) vq = 2047;
        if (vq < -2047) vq = -2047;
        out[m].i = (int16_t)vi;
        out[m].q = (int16_t)vq;
    }
    free(x);
    free(y);
    return FPVDROID_OUT_SAMPLES;
}

size_t fpvdroid_body_to_s2(const uint8_t body[FPVDROID_BODY_BYTES],
                           const fpvdroid_reply_cfg *cfg,
                           ar8030_ci16 *out, size_t out_cap) {
    if (!body || !out) return 0;
    float *x = malloc(sizeof(float) * 2u * FPVDROID_WIFI_SAMPLES);
    if (!x) return 0;
    size_t n = 0;
    if (fpvdroid_body_to_wifi(body, x) == 0) n = fpvdroid_wifi_to_s2(x, FPVDROID_WIFI_SAMPLES, cfg, out, out_cap);
    free(x);
    return n;
}

int fpvdroid_reply_file_load(const char *path, fpvdroid_reply_file *f) {
    if (!path || !f) return -1;
    memset(f, 0, sizeof *f);
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;
    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return -1; }
    long sz = ftell(fp);
    rewind(fp);
    if (sz <= 0 || (size_t)sz % FPVDROID_BODY_BYTES != 0u) { fclose(fp); return -2; }
    f->data = malloc((size_t)sz);
    if (!f->data) { fclose(fp); return -1; }
    if (fread(f->data, 1, (size_t)sz, fp) != (size_t)sz) {
        fclose(fp);
        free(f->data);
        f->data = NULL;
        return -1;
    }
    fclose(fp);
    f->count = (size_t)sz / FPVDROID_BODY_BYTES;
    return 0;
}

void fpvdroid_reply_file_free(fpvdroid_reply_file *f) {
    if (!f) return;
    free(f->data);
    f->data = NULL;
    f->count = 0;
}

/* ---- precomputed IQ cache ---- */
#define CACHE_MAGIC 0x32534446u /* 'FDS2' */
#define CACHE_HDR   64u

typedef struct {
    uint32_t magic, version, count, samples;
    double   chan_off_hz, dl_hz, ul_rel_hz;
    float    target_rms;
    int32_t  conj;
    uint8_t  pad[CACHE_HDR - 48];
} cache_hdr;

static void cache_hdr_fill(cache_hdr *h, size_t count, const fpvdroid_reply_cfg *cfg) {
    memset(h, 0, sizeof *h);
    h->magic = CACHE_MAGIC;
    h->version = 2u; /* 2: 15.4375 MS/s (version 1 caches were 15.36 MS/s) */
    h->count = (uint32_t)count;
    h->samples = FPVDROID_OUT_SAMPLES;
    h->chan_off_hz = cfg->chan_off_hz;
    h->dl_hz = cfg->dl_hz;
    h->ul_rel_hz = cfg->ul_rel_hz;
    h->target_rms = cfg->target_rms;
    h->conj = cfg->conj;
}

typedef struct {
    const fpvdroid_reply_file *f;
    const fpvdroid_reply_cfg  *cfg;
    ar8030_ci16               *dst;
    size_t                     next;
    int                        err;
    pthread_mutex_t            mu;
} cache_job;

static void *cache_worker(void *arg) {
    cache_job *j = arg;
    for (;;) {
        pthread_mutex_lock(&j->mu);
        size_t i = j->next++;
        pthread_mutex_unlock(&j->mu);
        if (i >= j->f->count) break;
        if (fpvdroid_body_to_s2(fpvdroid_reply_body(j->f, i), j->cfg, j->dst + i * FPVDROID_OUT_SAMPLES,
                                FPVDROID_OUT_SAMPLES) != FPVDROID_OUT_SAMPLES) {
            pthread_mutex_lock(&j->mu);
            j->err = 1;
            pthread_mutex_unlock(&j->mu);
        }
    }
    return NULL;
}

int fpvdroid_reply_cache_build(const char *path, const fpvdroid_reply_file *f,
                               const fpvdroid_reply_cfg *cfg_in, int n_threads) {
    if (!path || !f || !f->count) return -1;
    fpvdroid_reply_cfg cfg;
    if (cfg_in) cfg = *cfg_in; else fpvdroid_reply_default_cfg(&cfg);
    size_t iq_bytes = f->count * (size_t)FPVDROID_OUT_SAMPLES * sizeof(ar8030_ci16);
    ar8030_ci16 *buf = malloc(iq_bytes);
    if (!buf) return -1;
    (void)rs_table(); /* build the shared filter and twiddle tables before threads start */
    {
        float zr[64] = {0}, zi[64] = {0};
        ifft64(zr, zi);
    }
    if (n_threads < 1) n_threads = 1;
    if (n_threads > 8) n_threads = 8;
    cache_job j = { .f = f, .cfg = &cfg, .dst = buf, .next = 0, .err = 0 };
    pthread_mutex_init(&j.mu, NULL);
    pthread_t th[8];
    int started = 0;
    for (int t = 0; t < n_threads; t++)
        if (pthread_create(&th[t], NULL, cache_worker, &j) == 0) started++;
    if (started == 0) cache_worker(&j);
    for (int t = 0; t < started; t++) pthread_join(th[t], NULL);
    pthread_mutex_destroy(&j.mu);
    int rc = j.err ? -1 : 0;
    if (rc == 0) {
        char tmp[1024];
        snprintf(tmp, sizeof tmp, "%s.tmp", path);
        FILE *fp = fopen(tmp, "wb");
        cache_hdr h;
        cache_hdr_fill(&h, f->count, &cfg);
        if (!fp || fwrite(&h, sizeof h, 1, fp) != 1 || fwrite(buf, 1, iq_bytes, fp) != iq_bytes) rc = -1;
        if (fp && fclose(fp) != 0) rc = -1;
        if (rc == 0 && rename(tmp, path) != 0) rc = -1;
        if (rc != 0) unlink(tmp);
    }
    free(buf);
    return rc;
}

int fpvdroid_reply_cache_open(const char *path, const fpvdroid_reply_file *f,
                              const fpvdroid_reply_cfg *cfg_in, fpvdroid_reply_cache *c) {
    if (!path || !f || !c) return -1;
    memset(c, 0, sizeof *c);
    fpvdroid_reply_cfg cfg;
    if (cfg_in) cfg = *cfg_in; else fpvdroid_reply_default_cfg(&cfg);
    int fd = open(path, O_RDONLY);
    if (fd < 0) return -1;
    struct stat st;
    size_t want = CACHE_HDR + f->count * (size_t)FPVDROID_OUT_SAMPLES * sizeof(ar8030_ci16);
    if (fstat(fd, &st) != 0 || (size_t)st.st_size != want) { close(fd); return -1; }
    void *m = mmap(NULL, want, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED) return -1;
    cache_hdr want_h, *h = m;
    cache_hdr_fill(&want_h, f->count, &cfg);
    if (memcmp(h, &want_h, sizeof want_h) != 0) { munmap(m, want); return -1; }
    c->map = m;
    c->map_len = want;
    c->count = f->count;
    c->iq = (const ar8030_ci16 *)((const uint8_t *)m + CACHE_HDR);
    return 0;
}

void fpvdroid_reply_cache_close(fpvdroid_reply_cache *c) {
    if (c && c->map) munmap(c->map, c->map_len);
    if (c) memset(c, 0, sizeof *c);
}
