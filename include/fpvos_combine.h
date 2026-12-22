/* Several antennas to one signal, before the resampler. For each quarter of a block the DSP measures how the antennas' samples
 * go together (ops 4 and up of dsp/ceva/build_fpvos_dsp.py), the bridge makes a weight for each antenna from it, and the DSP
 * adds them up with these. Whole numbers only: the weights are made on the bridge; the host tests run the same code, and
 * fpvos_comb_measure() and fpvos_comb_add() are the DSP's part in C, bit for bit.
 *
 * What the quarter has more than the quietest one of late is the signal: that takes the noise, a DC offset and a steady
 * interferer out of the measurement. The weights are for the most signal over noise, and they are turned and sized so that the
 * signal goes on through the change as it was: the receiver learns the channel once a burst.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_COMBINE_H
#define FPVOS_COMBINE_H

#include <stdint.h>

#ifndef FPVOS_COMB_FN
#define FPVOS_COMB_FN       static inline
#endif
#define FPVOS_COMB_ANT      4
#define FPVOS_COMB_PARTS    4         /* of a block */
#define FPVOS_COMB_PART     1400      /* samples at 5.6 MS/s */
#define FPVOS_COMB_LEAST    200       /* of a burst's in a part, to measure it there */
#define FPVOS_COMB_AGE      128u      /* blocks, after which the quietest part is looked for anew */
#define FPVOS_COMB_SUM      22938     /* the weights' sizes together at a burst's start: 0.7. Never above 1: nothing can overflow */
#define FPVOS_COMB_FLOOR    16        /* the least noise believed in */
/* The ring's forms: two antennas at 16 bits, or four at 8 */
#define FPVOS_COMB_TWO      1u
#define FPVOS_COMB_FOUR     2u

/* A part as the DSP measures it, in words: the powers; then of the antennas i < j the sum of x_i conj(x_j): 01 02 03 12 13 23 */
typedef struct {
    int32_t p[4];
    int32_t x[6][2];
} fpvos_comb_cov;
#define FPVOS_COMB_COV_WORDS 16

typedef struct {
    uint32_t n;                       /* antennas: 2 or 4 */
    uint32_t in_burst, age;
    int32_t  w[FPVOS_COMB_ANT][2];    /* the last weights, 2^15 is 1; the sum of w x is the signal */
    int64_t  least[2];                /* the quietest part's power: until now since the last change, and before that */
    fpvos_comb_cov quiet[2];
} fpvos_comb;

FPVOS_COMB_FN void fpvos_comb_init(fpvos_comb *c, uint32_t n, uint32_t first) {
    c->n = n;
    c->in_burst = c->age = 0u;
    c->least[0] = c->least[1] = INT64_MAX;
    for (uint32_t i = 0u; i < FPVOS_COMB_ANT; i++) c->w[i][0] = i == first ? FPVOS_COMB_SUM : 0, c->w[i][1] = 0;
}

/* sum of |v|, a little too much at most */
FPVOS_COMB_FN int32_t fpvos_comb_size(const int32_t (*v)[2], uint32_t n) {
    int32_t s = 0;
    for (uint32_t i = 0u; i < n; i++) {
        const int32_t a = v[i][0] < 0 ? -v[i][0] : v[i][0], b = v[i][1] < 0 ? -v[i][1] : v[i][1];
        s += a > b ? a + b / 2 : b + a / 2;
    }
    return s;
}

/* t to v, so that the largest part has 14 bits. 0: nothing there */
FPVOS_COMB_FN int fpvos_comb_norm(const int64_t (*t)[2], int32_t (*v)[2], uint32_t n) {
    int64_t all = 0;
    for (uint32_t i = 0u; i < n; i++) for (uint32_t k = 0u; k < 2u; k++) all |= t[i][k] < 0 ? -t[i][k] : t[i][k];
    if (all == 0) return 0;
    int s = 0;
    while (all >= (1 << 14)) all >>= 1, s++;
    while (all < (1 << 13)) all <<= 1, s--;
    for (uint32_t i = 0u; i < n; i++) for (uint32_t k = 0u; k < 2u; k++) v[i][k] = (int32_t)(s >= 0 ? t[i][k] >> s : t[i][k] * (1 << -s));
    return 1;
}

/* t = S v */
FPVOS_COMB_FN void fpvos_comb_times(const fpvos_comb_cov *s, const int32_t (*v)[2], int64_t (*t)[2], uint32_t n) {
    for (uint32_t i = 0u; i < n; i++) t[i][0] = (int64_t)s->p[i] * v[i][0], t[i][1] = (int64_t)s->p[i] * v[i][1];
    for (uint32_t i = 0u, k = 0u; i < 4u; i++) for (uint32_t j = i + 1u; j < 4u; j++, k++) {
        if (j >= n) continue;
        const int32_t re = s->x[k][0], im = s->x[k][1];
        t[i][0] += (int64_t)re * v[j][0] - (int64_t)im * v[j][1];
        t[i][1] += (int64_t)re * v[j][1] + (int64_t)im * v[j][0];
        t[j][0] += (int64_t)re * v[i][0] + (int64_t)im * v[i][1];
        t[j][1] += (int64_t)re * v[i][1] - (int64_t)im * v[i][0];
    }
}

/* New weights from a part of a burst; `start`: its first */
FPVOS_COMB_FN void fpvos_comb_weigh(fpvos_comb *c, const fpvos_comb_cov *r, uint32_t share, int start) {
    const uint32_t n = c->n;
    const fpvos_comb_cov *q = &c->quiet[c->least[1] < c->least[0]];
    if (c->least[0] == INT64_MAX && c->least[1] == INT64_MAX) return;
    fpvos_comb_cov s;
    int32_t g[4], v[4][2], u[4][2];
    int64_t t[4][2];
    int32_t low = INT32_MAX, best = 0;
    uint32_t top = 0u, all = 0u;
    for (uint32_t i = 0u; i < n; i++) if (q->p[i] < low) low = q->p[i];
    if (low < FPVOS_COMB_FLOOR) low = FPVOS_COMB_FLOOR;
    for (uint32_t i = 0u; i < 4u; i++) {
        s.p[i] = i < n ? r->p[i] - q->p[i] * (int32_t)share : 0;
        if (s.p[i] < 0) s.p[i] = 0;
        all |= (uint32_t)s.p[i];
    }
    for (uint32_t k = 0u; k < 6u; k++) for (uint32_t m = 0u; m < 2u; m++) {
        s.x[k][m] = n == 4u || k == 0u ? r->x[k][m] - q->x[k][m] * (int32_t)share : 0;
        all |= (uint32_t)(s.x[k][m] < 0 ? -s.x[k][m] : s.x[k][m]);
    }
    while (all >= (1u << 17)) {
        all >>= 1;
        for (uint32_t i = 0u; i < 4u; i++) s.p[i] >>= 1;
        for (uint32_t k = 0u; k < 6u; k++) s.x[k][0] >>= 1, s.x[k][1] >>= 1;
    }
    for (uint32_t i = 0u; i < n; i++) { /* less noise counts for more */
        g[i] = (int32_t)(((int64_t)low << 12) / (q->p[i] > low ? q->p[i] : low));
        const int32_t snr = (int32_t)(((int64_t)s.p[i] * g[i]) >> 12);
        if (snr > best) best = snr, top = i;
    }
    if (best == 0) return;
    for (uint32_t i = 0u; i < 4u; i++) v[i][0] = i == top ? 1 << 13 : 0, v[i][1] = 0;
    for (int k = 0; k < 4; k++) { /* the first round: how each goes with the best one */
        fpvos_comb_times(&s, (const int32_t (*)[2])v, t, n);
        if (k == 3) break;
        for (uint32_t i = 0u; i < n; i++) t[i][0] *= g[i], t[i][1] *= g[i];
        if (!fpvos_comb_norm((const int64_t (*)[2])t, v, n)) return;
    }
    if (!fpvos_comb_norm((const int64_t (*)[2])t, u, n)) return; /* the channel, but for its phase */
    int32_t f[2] = { 1 << 14, 0 };
    if (!start) { /* f v* u = w u, the last weights */
        int64_t a = 0, b[2] = { 0, 0 };
        for (uint32_t i = 0u; i < n; i++) {
            a += (int64_t)v[i][0] * u[i][0] + (int64_t)v[i][1] * u[i][1];
            b[0] += (int64_t)c->w[i][0] * u[i][0] - (int64_t)c->w[i][1] * u[i][1];
            b[1] += (int64_t)c->w[i][0] * u[i][1] + (int64_t)c->w[i][1] * u[i][0];
        }
        const int32_t by = (int32_t)(a >> 16);
        if (by <= 0) return;
        f[0] = (int32_t)(b[0] >> 2) / by;
        f[1] = (int32_t)(b[1] >> 2) / by;
    }
    for (uint32_t i = 0u; i < n; i++) {
        t[i][0] = (int64_t)f[0] * v[i][0] + (int64_t)f[1] * v[i][1];
        t[i][1] = (int64_t)f[1] * v[i][0] - (int64_t)f[0] * v[i][1];
        for (uint32_t m = 0u; m < 2u; m++) u[i][m] = (int32_t)(t[i][m] >> 14);
    }
    const int32_t size = fpvos_comb_size((const int32_t (*)[2])u, n);
    int32_t to = start ? FPVOS_COMB_SUM : size > 32000 ? 32000 : size < 2048 ? 2048 : size;
    if (size == 0) return;
    for (uint32_t i = 0u; i < n; i++) for (uint32_t m = 0u; m < 2u; m++)
        c->w[i][m] = to == size ? u[i][m] : (int32_t)((int64_t)u[i][m] * to / size);
}

/* A block's weights. The burst is in the samples from .. to (at 5.6 MS/s, from the block's first on); from > to: it is not known
 * where, and a part half as loud again as the quietest is taken for one. */
FPVOS_COMB_FN void fpvos_comb_block(fpvos_comb *c, const fpvos_comb_cov r[FPVOS_COMB_PARTS], int32_t from, int32_t to,
                                    int32_t w[FPVOS_COMB_PARTS][FPVOS_COMB_ANT][2]) {
    uint32_t in = 0u;
    if (++c->age >= FPVOS_COMB_AGE) {
        c->age = 0u;
        if (c->least[0] != INT64_MAX) c->least[1] = c->least[0], c->quiet[1] = c->quiet[0];
        c->least[0] = INT64_MAX;
    }
    for (int32_t k = 0; k < FPVOS_COMB_PARTS; k++) {
        int64_t all = 0;
        for (uint32_t i = 0u; i < c->n; i++) all += r[k].p[i];
        const int64_t least = c->least[0] < c->least[1] ? c->least[0] : c->least[1];
        if (all < c->least[0]) c->least[0] = all, c->quiet[0] = r[k];
        const int32_t a = k * FPVOS_COMB_PART, b = a + FPVOS_COMB_PART;
        if (from > to ? least != INT64_MAX && 2 * all > 3 * least : (to < b ? to : b) - (from > a ? from : a) >= FPVOS_COMB_LEAST) in |= 1u << k;
    }
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        if (in >> k & 1u) {
            fpvos_comb_cov two;
            const fpvos_comb_cov *use = &r[k];
            const uint32_t more = !c->in_burst && k + 1u < FPVOS_COMB_PARTS && (in >> (k + 1u) & 1u);
            if (more) { /* a burst's first part may have little of it */
                for (uint32_t i = 0u; i < 4u; i++) two.p[i] = r[k].p[i] / 2 + r[k + 1u].p[i] / 2;
                for (uint32_t i = 0u; i < 6u; i++) for (uint32_t m = 0u; m < 2u; m++) two.x[i][m] = r[k].x[i][m] / 2 + r[k + 1u].x[i][m] / 2;
                use = &two;
            }
            fpvos_comb_weigh(c, use, 1u, !c->in_burst);
        }
        c->in_burst = in >> k & 1u;
        for (uint32_t i = 0u; i < 4u; i++) w[k][i][0] = c->w[i][0], w[k][i][1] = c->w[i][1];
    }
}

/* ---- The DSP's part ---- */
#define FPVOS_COMB_PART_BYTES 30720   /* of the ring, a part: 3,840 samples */
#define FPVOS_COMB_SKIP_TWO  4u       /* one vector of 64 bytes in so many is measured */
#define FPVOS_COMB_SKIP_FOUR 8u

/* The antennas' samples at 16 times the converter's counts */
static inline void fpvos_comb_unpack(const uint8_t *s, uint32_t form, int32_t x[4][2]) {
    for (uint32_t i = 0u; i < 4u; i++) for (uint32_t m = 0u; m < 2u; m++) {
        if (form == FPVOS_COMB_FOUR) x[i][m] = (int8_t)s[2u * i + m] * 256 + 128; /* the middle of the step */
        else x[i][m] = i < 2u ? (int16_t)(uint16_t)((s[4u * i + 2u * m] | s[4u * i + 2u * m + 1u] << 8) << 4) : 0;
    }
}

static inline void fpvos_comb_measure(const uint8_t *block, uint32_t form, fpvos_comb_cov r[FPVOS_COMB_PARTS]) {
    static const uint8_t pair[10][2] = { { 0, 0 }, { 1, 1 }, { 2, 2 }, { 3, 3 }, { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };
    const uint32_t step = 64u * (form == FPVOS_COMB_FOUR ? FPVOS_COMB_SKIP_FOUR : FPVOS_COMB_SKIP_TWO);
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        int32_t sum[10][2][8] = { { { 0 } } }; /* by the sample's place in the vector */
        uint32_t low[10][2][8] = { { { 0 } } };
        for (uint32_t o = 0u; o < FPVOS_COMB_PART_BYTES; o += step) for (uint32_t m = 0u; m < 8u; m++) {
            int32_t x[4][2];
            fpvos_comb_unpack(block + k * FPVOS_COMB_PART_BYTES + o + 8u * m, form, x);
            for (uint32_t c = 0u; c < 10u; c++) {
                const int32_t *a = x[pair[c][0]], *b = x[pair[c][1]];
                const int64_t re = (int64_t)a[0] * b[0] + (int64_t)a[1] * b[1], im = (int64_t)a[1] * b[0] - (int64_t)a[0] * b[1];
                sum[c][0][m] += c < 4u ? (int32_t)(uint16_t)(re >> 16) : (int16_t)(re >> 16);
                sum[c][1][m] += (int16_t)(im >> 16);
                low[c][0][m] += (uint32_t)(re >> 4) & 0xfffu;
                low[c][1][m] += (uint32_t)(im >> 4) & 0xfffu;
            }
        }
        for (uint32_t c = 0u; c < 10u; c++) for (uint32_t h = 0u; h < 2u; h++) {
            int32_t all = 0;
            for (uint32_t m = 0u; m < 8u; m++) all += sum[c][h][m] * 32 + (int32_t)(low[c][h][m] >> 7);
            if (c >= 4u) r[k].x[c - 4u][h] = all;
            else if (h == 0u) r[k].p[c] = all;
        }
    }
}

/* One of the block's 15,360 samples, at eight times the counts for a weight of a half */
static inline void fpvos_comb_add(const uint8_t *s, uint32_t form, const int32_t w[FPVOS_COMB_ANT][2], int16_t out[2]) {
    int32_t x[4][2], re = 0, im = 0;
    fpvos_comb_unpack(s, form, x);
    for (uint32_t i = 0u; i < (form == FPVOS_COMB_FOUR ? 4u : 2u); i++) {
        re += (int32_t)(((int64_t)x[i][0] * w[i][0] - (int64_t)x[i][1] * w[i][1]) >> 15);
        im += (int32_t)(((int64_t)x[i][0] * w[i][1] + (int64_t)x[i][1] * w[i][0]) >> 15);
    }
    out[0] = (int16_t)(uint16_t)re;
    out[1] = (int16_t)(uint16_t)im;
}

#endif /* FPVOS_COMBINE_H */
