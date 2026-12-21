/*
 * fpvdroid_reply_test.c — host checks for the fpvDROID reply -> Sparrow2 IQ synthesizer.
 *
 * Always: CRC-32, 802.11 pilot polarity, HT20 interleaver bijection, output sizing.
 * With FPVDROID_REF=<dir> (burst.cf32 + body.bin made by fpvDROID's own reply_make.h from
 * its recorded carrier): the body's synthesized waveform must match the target burst in the
 * reply band as well as fpvDROID's least-squares fit claims (about -12 dB).
 * With FPVDROID_ASSETS=<private-assets/fpvos>: join.bin/bind.bin replies synthesize, and those
 * with a clean AR8030 cyclic-prefix structure fit entirely inside the TX window.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvdroid_reply.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #c); \
            g_fail++;                                                    \
        }                                                                \
    } while (0)

/* Best complex scale a -> b over [from, to); returns residual power ratio in dB. */
static double fit_err_db(const ar8030_ci16 *a, const ar8030_ci16 *b, size_t from, size_t to) {
    double nr = 0, ni = 0, aa = 0, bb = 0;
    for (size_t i = from; i < to; i++) {
        double ar = a[i].i, ai = a[i].q, br = b[i].i, bi = b[i].q;
        nr += ar * br + ai * bi; /* conj(a) * b */
        ni += ar * bi - ai * br;
        aa += ar * ar + ai * ai;
        bb += br * br + bi * bi;
    }
    if (aa <= 0 || bb <= 0) return 99.0;
    double gr = nr / aa, gi = ni / aa, e = 0;
    for (size_t i = from; i < to; i++) {
        double pr = gr * a[i].i - gi * a[i].q, pi = gr * a[i].q + gi * a[i].i;
        double dr = b[i].i - pr, di = b[i].q - pi;
        e += dr * dr + di * di;
    }
    return 10.0 * log10(e / bb);
}

static void *read_all(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    rewind(f);
    void *p = malloc((size_t)n);
    if (p && fread(p, 1, (size_t)n, f) != (size_t)n) { free(p); p = NULL; }
    fclose(f);
    if (p) *len = (size_t)n;
    return p;
}

#define TX_MSPS    (FPVDROID_TX_FS_HZ * 1e-6)
#define SYM_TX     (544.0 * TX_MSPS / 5.6) /* one OFDM symbol (512 + 32 @ 5.6 MS/s) in TX samples */
#define REPLY_FROM ((size_t)(FPVDROID_OUT_LEAD_US * TX_MSPS))
#define REPLY_TO   (REPLY_FROM + (size_t)(FPVDROID_REPLY_US * TX_MSPS))

/* Recorded carrier (as burst.cf32 from reply_make) moved into the Wi-Fi frame (+10 MHz = (-1)^n). */
static int ref_to_s2(const char *dir, const fpvdroid_reply_cfg *cfg, ar8030_ci16 *out) {
    char p[1024];
    size_t len = 0;
    snprintf(p, sizeof p, "%s/burst.cf32", dir);
    float *burst = read_all(p, &len);
    if (!burst) return -1;
    size_t n = len / 8u;
    for (size_t i = 1; i < n; i += 2) { burst[2 * i] = -burst[2 * i]; burst[2 * i + 1] = -burst[2 * i + 1]; }
    size_t got = fpvdroid_wifi_to_s2(burst, n, cfg, out, FPVDROID_OUT_SAMPLES);
    free(burst);
    return got == FPVDROID_OUT_SAMPLES ? 0 : -1;
}

static void test_basics(void) {
    CHECK(fpvdroid_crc32((const uint8_t *)"123456789", 9) == 0xcbf43926u);

    int8_t pol[127];
    fpvdroid_pilot_polarity(pol);
    static const int8_t want[16] = {1, 1, 1, 1, -1, -1, -1, 1, -1, -1, -1, -1, 1, 1, -1, 1};
    CHECK(memcmp(pol, want, sizeof want) == 0);

    uint16_t perm[312];
    uint8_t seen[312] = {0};
    fpvdroid_ht20_interleave_perm(perm);
    for (int k = 0; k < 312; k++) {
        CHECK(perm[k] < 312);
        if (perm[k] < 312) seen[perm[k]]++;
    }
    for (int k = 0; k < 312; k++) CHECK(seen[k] == 1);

    uint8_t body[FPVDROID_BODY_BYTES];
    for (size_t i = 0; i < sizeof body; i++) body[i] = (uint8_t)(i * 37u + 11u);
    ar8030_ci16 *out = calloc(FPVDROID_OUT_SAMPLES, sizeof *out);
    CHECK(fpvdroid_body_to_s2(body, NULL, out, FPVDROID_OUT_SAMPLES - 1u) == 0u);
    CHECK(fpvdroid_body_to_s2(body, NULL, out, FPVDROID_OUT_SAMPLES) == FPVDROID_OUT_SAMPLES);
    free(out);
}

static void test_reference(const char *dir) {
    fpvdroid_reply_cfg cfg;
    fpvdroid_reply_default_cfg(&cfg);
    ar8030_ci16 *ref = calloc(FPVDROID_OUT_SAMPLES, sizeof *ref);
    ar8030_ci16 *syn = calloc(FPVDROID_OUT_SAMPLES, sizeof *syn);
    char p[1024];
    size_t len = 0;
    snprintf(p, sizeof p, "%s/body.bin", dir);
    uint8_t *body = read_all(p, &len);
    CHECK(body && len == FPVDROID_BODY_BYTES);
    CHECK(ref_to_s2(dir, &cfg, ref) == 0);
    if (body && len == FPVDROID_BODY_BYTES) {
        CHECK(fpvdroid_body_to_s2(body, &cfg, syn, FPVDROID_OUT_SAMPLES) == FPVDROID_OUT_SAMPLES);
        double e = fit_err_db(syn, ref, REPLY_FROM, REPLY_TO);
        printf("reference: body -> S2 vs recorded reply: %.2f dB\n", e);
        CHECK(e < -9.0);

        /* A one-sample shift of the body must break the match (sanity of the metric). */
        double e_shift = fit_err_db(syn + 1, ref, REPLY_FROM, REPLY_TO - 1);
        printf("reference: same, 1 sample off: %.2f dB\n", e_shift);
        CHECK(e_shift > e + 3.0);
    }
    free(body);
    free(ref);
    free(syn);
}

/* Normalised CP autocorrelation of an AR8030 OFDM symbol (NFFT 512, CP 32 @ 5.6 MS/s) at n0. */
static double cp_metric(const ar8030_ci16 *y, size_t n0) {
    const size_t L = 1411, C = 88; /* 512 and 32 samples @ 5.6 MS/s, at 15.4375 MS/s */
    double r = 0, i = 0, e = 0;
    for (size_t k = 0; k < C; k++) {
        double ar = y[n0 + k].i, ai = y[n0 + k].q, br = y[n0 + k + L].i, bi = y[n0 + k + L].q;
        r += ar * br + ai * bi;
        i += ai * br - ar * bi;
        e += 0.5 * (ar * ar + ai * ai + br * br + bi * bi);
    }
    return e > 0 ? sqrt(r * r + i * i) / e : 0.0;
}

/* Count OFDM symbols (SYM_TX samples each) with a clear cyclic prefix. The symbol grid is the
 * phase whose symbols correlate best in total: the single strongest CP peak is not a symbol
 * start (the ~83 us sync preamble repeats and wins), and a grid placed on it misses every
 * data symbol, also in fpvDROID's recorded goggles reply. */
static int cp_symbols(const ar8030_ci16 *y, size_t *first) {
    enum { N = FPVDROID_OUT_SAMPLES - 1411 - 88, W = 4 };
    static double m[N];
    for (size_t n = 0; n < (size_t)N; n++) m[n] = cp_metric(y, n);
    double best_sum = -1.0, f = W;
    for (double ph = W; ph < SYM_TX + W; ph += 1.0) {
        double sum = 0;
        for (double sd = ph; sd + W < (double)N; sd += SYM_TX) {
            size_t s = (size_t)lrint(sd);
            double bm = 0;
            for (size_t d = s - W; d <= s + W; d++) if (m[d] > bm) bm = m[d];
            sum += bm;
        }
        if (sum > best_sum) { best_sum = sum; f = ph; }
    }
    int strong = 0;
    for (double sd = f; sd + W < (double)N; sd += SYM_TX) {
        size_t s = (size_t)lrint(sd);
        double bm = 0;
        for (size_t d = s - W; d <= s + W; d++) if (m[d] > bm) bm = m[d];
        strong += bm > 0.6;
    }
    if (first) *first = (size_t)f;
    return strong;
}

static void test_assets(const char *assets) {
    fpvdroid_reply_cfg cfg;
    fpvdroid_reply_default_cfg(&cfg);
    ar8030_ci16 *syn = calloc(FPVDROID_OUT_SAMPLES, sizeof *syn);
    static const char *files[] = {"join.bin", "bind.bin"};
    for (int fi = 0; fi < 2; fi++) {
        char p[1024];
        snprintf(p, sizeof p, "%s/%s", assets, files[fi]);
        fpvdroid_reply_file f;
        if (fpvdroid_reply_file_load(p, &f) != 0) {
            printf("assets: %s missing, skipped\n", p);
            continue;
        }
        size_t step = f.count > 48 ? f.count / 48 : 1, n = 0, clean = 0, last_end = 0;
        for (size_t i = 0; i < f.count; i += step, n++) {
            CHECK(fpvdroid_body_to_s2(fpvdroid_reply_body(&f, i), &cfg, syn, FPVDROID_OUT_SAMPLES) ==
                  FPVDROID_OUT_SAMPLES);
            size_t first = 0;
            int k = cp_symbols(syn, &first);
            if (k >= 12) {
                clean++;
                /* the whole 16-symbol burst must fit in the TX window */
                size_t end = first + (size_t)(16.0 * SYM_TX);
                if (end > last_end) last_end = end;
                CHECK(end <= FPVDROID_OUT_SAMPLES);
            }
        }
        printf("assets: %s %zu replies, %zu checked, %zu with >= 12 clean CP symbols, latest burst end %.1f us\n",
               files[fi], f.count, n, clean, (double)last_end / TX_MSPS);
        CHECK(clean == n); /* every reply must come out as a clean AR8030 OFDM burst */
        fpvdroid_reply_file_free(&f);
    }
    free(syn);
}

int main(void) {
    test_basics();
    const char *ref = getenv("FPVDROID_REF");
    const char *assets = getenv("FPVDROID_ASSETS");
    if (ref) test_reference(ref);
    if (assets) test_assets(assets);
    if (g_fail) {
        fprintf(stderr, "fpvdroid_reply_test: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("fpvdroid_reply_test: OK\n");
    return 0;
}
