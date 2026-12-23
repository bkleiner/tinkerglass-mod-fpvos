/* Two antennas to one signal, before the resampler. For each quarter of a block the DSP measures how the antennas' samples go
 * together (op 5 of dsp/ceva/build_fpvos_dsp.py), the bridge makes a weight for each antenna from it, and the DSP adds them up
 * with these. Whole numbers only, and no 64-bit division: the weights are made on the bridge; the host tests run the same code, and
 * fpvos_comb_measure() and fpvos_comb_add() are the DSP's part in C, bit for bit.
 *
 * Each antenna has a DC offset of its own, up to ten times the noise at low gain and different from block to block. It is taken
 * out of the measurement and of the sum: with weights that change within a block it would jump, and spread over all tones.
 *
 * What the quarter has more than the quietest one of late is the signal: that takes the noise and a steady interferer out of
 * the measurement. The weights are for the most signal over noise, and they are turned and sized so that the
 * signal goes on through the change as it was: the receiver learns the channel once a burst.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_COMBINE_H
#define FPVOS_COMBINE_H

#include <stdint.h>

#ifndef FPVOS_COMB_FN
#define FPVOS_COMB_FN       static inline
#endif
#define FPVOS_COMB_PARTS    4         /* of a block */
#define FPVOS_COMB_PART     1400      /* samples at 5.6 MS/s */
#define FPVOS_COMB_LEAST    200       /* of a burst's in the block's last part, to measure it there */
#define FPVOS_COMB_AGE      128u      /* blocks, after which the quietest part is looked for anew */
#define FPVOS_COMB_FIRST    16384     /* the weights' sizes together at a burst's start: as loud as one antenna without weights */
#define FPVOS_COMB_MOST     24000     /* and at most. Below 2^15 nothing can overflow */
#define FPVOS_COMB_FLOOR    48        /* the least noise believed in */

/* A part as the DSP measures it: samples times 2^up, products / 2^15, summed; x: of x0 conj(x1); and the samples' own sums */
#define FPVOS_COMB_RAW_WORDS 9        /* up, p0, p1, x, sum0, sum1 */
#define FPVOS_COMB_TAKEN     1408     /* samples in these sums */
typedef struct {
    int32_t p[2], x[2];               /* the same in counts^2 / 16, whatever `up` was */
} fpvos_comb_cov;

typedef struct {
    uint32_t in_burst, age;
    int32_t  w[2][2];                 /* the last weights, 2^15 is 1; the sum of w x is the signal */
    int64_t  least[2];                /* the quietest part's power: until now since the last change, and before that */
    fpvos_comb_cov quiet[2];
} fpvos_comb;

/* The noise is no longer what it was (another gain) */
FPVOS_COMB_FN void fpvos_comb_forget(fpvos_comb *c) {
    c->age = 0u;
    c->least[0] = c->least[1] = INT64_MAX;
}

FPVOS_COMB_FN void fpvos_comb_init(fpvos_comb *c, uint32_t first) {
    fpvos_comb_forget(c);
    c->in_burst = 0u;
    for (uint32_t i = 0u; i < 2u; i++) c->w[i][0] = i == first ? FPVOS_COMB_FIRST : 0, c->w[i][1] = 0;
}

FPVOS_COMB_FN void fpvos_comb_read(const volatile int32_t raw[FPVOS_COMB_RAW_WORDS], fpvos_comb_cov *r) {
    const int32_t s = 11 - 2 * raw[0];
    for (uint32_t i = 0u; i < 4u; i++) {
        const int32_t v = raw[1u + i], u = s >= 0 ? v * (1 << s) : v >> -s;
        if (i < 2u) r->p[i] = u;
        else r->x[i - 2u] = u;
    }
    /* less the offset's share. The means times 1024 */
    int32_t m[4];
    for (uint32_t i = 0u; i < 4u; i++) m[i] = raw[5u + i] * 8 / (FPVOS_COMB_TAKEN / 128);
    const int64_t dc[4] = { (int64_t)m[0] * m[0] + (int64_t)m[1] * m[1], (int64_t)m[2] * m[2] + (int64_t)m[3] * m[3],
                            (int64_t)m[0] * m[2] + (int64_t)m[1] * m[3], (int64_t)m[1] * m[2] - (int64_t)m[0] * m[3] };
    for (uint32_t i = 0u; i < 4u; i++) {
        const int32_t u = (int32_t)((dc[i] * (FPVOS_COMB_TAKEN / 16)) >> 20);
        if (i < 2u) r->p[i] = r->p[i] > u ? r->p[i] - u : 0;
        else r->x[i - 2u] -= u;
    }
}

/* What a block's offsets come to in each part of the sum, for fpvos_comb_add() */
FPVOS_COMB_FN void fpvos_comb_offset(const volatile int32_t raw[FPVOS_COMB_PARTS][FPVOS_COMB_RAW_WORDS], uint32_t deaf,
                                     const int32_t w[FPVOS_COMB_PARTS][2][2], int32_t less[FPVOS_COMB_PARTS][2]) {
    const uint32_t all = (1u << FPVOS_COMB_PARTS) - 1u;
    int32_t m[4] = { 0, 0, 0, 0 }, n = 0;
    if ((deaf & all) == all) deaf = 0u;
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        if (deaf >> k & 1u) continue;
        for (uint32_t i = 0u; i < 4u; i++) m[i] += raw[k][5u + i];
        n++;
    }
    for (uint32_t i = 0u; i < 4u; i++) m[i] = m[i] * 8 / (n * (FPVOS_COMB_TAKEN / 128));
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        int64_t re = 1 << 20, im = 1 << 20; /* rounded */
        for (uint32_t i = 0u; i < 2u; i++) {
            re += (int64_t)m[2u * i] * w[k][i][0] - (int64_t)m[2u * i + 1u] * w[k][i][1];
            im += (int64_t)m[2u * i] * w[k][i][1] + (int64_t)m[2u * i + 1u] * w[k][i][0];
        }
        less[k][0] = (int32_t)(re >> 21);
        less[k][1] = (int32_t)(im >> 21);
    }
}

/* sum of |v|, a little too much at most */
FPVOS_COMB_FN int32_t fpvos_comb_size(const int32_t v[2][2]) {
    int32_t s = 0;
    for (uint32_t i = 0u; i < 2u; i++) {
        const int32_t a = v[i][0] < 0 ? -v[i][0] : v[i][0], b = v[i][1] < 0 ? -v[i][1] : v[i][1];
        s += a > b ? a + b / 2 : b + a / 2;
    }
    return s;
}

/* t to v, so that the largest part has 14 bits. 0: nothing there */
FPVOS_COMB_FN int fpvos_comb_norm(int64_t t[2][2], int32_t v[2][2]) {
    int64_t all = 0;
    for (uint32_t i = 0u; i < 4u; i++) all |= t[i >> 1][i & 1u] < 0 ? -t[i >> 1][i & 1u] : t[i >> 1][i & 1u];
    if (all == 0) return 0;
    /* one by one: the bridge has no 64-bit shift by a variable either */
    for (; all >= 1 << 14; all >>= 1) for (uint32_t i = 0u; i < 4u; i++) t[i >> 1][i & 1u] >>= 1;
    for (; all < 1 << 13; all *= 2) for (uint32_t i = 0u; i < 4u; i++) t[i >> 1][i & 1u] *= 2;
    for (uint32_t i = 0u; i < 4u; i++) v[i >> 1][i & 1u] = (int32_t)t[i >> 1][i & 1u];
    return 1;
}

/* t = S v */
FPVOS_COMB_FN void fpvos_comb_times(const fpvos_comb_cov *s, int32_t v[2][2], int64_t t[2][2]) {
    const int32_t re = s->x[0], im = s->x[1];
    t[0][0] = (int64_t)s->p[0] * v[0][0] + (int64_t)re * v[1][0] - (int64_t)im * v[1][1];
    t[0][1] = (int64_t)s->p[0] * v[0][1] + (int64_t)re * v[1][1] + (int64_t)im * v[1][0];
    t[1][0] = (int64_t)s->p[1] * v[1][0] + (int64_t)re * v[0][0] + (int64_t)im * v[0][1];
    t[1][1] = (int64_t)s->p[1] * v[1][1] + (int64_t)re * v[0][1] - (int64_t)im * v[0][0];
}

/* New weights from a part of a burst; `start`: its first */
FPVOS_COMB_FN void fpvos_comb_weigh(fpvos_comb *c, const fpvos_comb_cov *r, int start) {
    const fpvos_comb_cov *q = &c->quiet[c->least[1] < c->least[0]];
    if (c->least[0] == INT64_MAX && c->least[1] == INT64_MAX) return;
    fpvos_comb_cov s;
    int32_t g[2], v[2][2], u[2][2];
    int64_t t[2][2];
    int32_t low = q->p[0] < q->p[1] ? q->p[0] : q->p[1], best = 0;
    uint32_t top = 0u, all = 0u;
    if (low < FPVOS_COMB_FLOOR) low = FPVOS_COMB_FLOOR;
    for (uint32_t i = 0u; i < 2u; i++) {
        s.p[i] = r->p[i] > q->p[i] ? r->p[i] - q->p[i] : 0;
        s.x[i] = r->x[i] / 2 - q->x[i] / 2; /* halves: the difference of two could be too large */
        s.p[i] /= 2;
        all |= (uint32_t)s.p[i] | (uint32_t)(s.x[i] < 0 ? -s.x[i] : s.x[i]);
    }
    for (; all >= (1u << 17); all >>= 1) for (uint32_t i = 0u; i < 2u; i++) s.p[i] >>= 1, s.x[i] >>= 1;
    for (uint32_t i = 0u; i < 2u; i++) { /* less noise counts for more */
        int32_t mine = q->p[i] > low ? q->p[i] : low, least = low;
        for (; mine >= 1 << 19; mine >>= 1) least >>= 1;
        g[i] = (least << 12) / mine;
        const int32_t snr = (int32_t)(((int64_t)s.p[i] * g[i]) >> 12);
        if (snr > best) best = snr, top = i;
    }
    if (best == 0) return;
    for (uint32_t i = 0u; i < 2u; i++) v[i][0] = i == top ? 1 << 13 : 0, v[i][1] = 0;
    for (int k = 0; k < 4; k++) { /* the first round: how the other goes with the best one */
        fpvos_comb_times(&s, v, t);
        if (k == 3) break;
        for (uint32_t i = 0u; i < 2u; i++) t[i][0] *= g[i], t[i][1] *= g[i];
        if (!fpvos_comb_norm(t, v)) return;
    }
    if (!fpvos_comb_norm(t, u)) return; /* the channel, but for its phase */
    int32_t f[2] = { 1 << 14, 0 };
    if (!start) { /* f v* u = w u, the last weights */
        int64_t a = 0, b[2] = { 0, 0 };
        for (uint32_t i = 0u; i < 2u; i++) {
            a += (int64_t)v[i][0] * u[i][0] + (int64_t)v[i][1] * u[i][1];
            b[0] += (int64_t)c->w[i][0] * u[i][0] - (int64_t)c->w[i][1] * u[i][1];
            b[1] += (int64_t)c->w[i][0] * u[i][1] + (int64_t)c->w[i][1] * u[i][0];
        }
        const int32_t by = (int32_t)(a >> 16);
        if (by <= 0) return;
        f[0] = (int32_t)(b[0] >> 2) / by;
        f[1] = (int32_t)(b[1] >> 2) / by;
    }
    for (uint32_t i = 0u; i < 2u; i++) {
        u[i][0] = (int32_t)(((int64_t)f[0] * v[i][0] + (int64_t)f[1] * v[i][1]) >> 14);
        u[i][1] = (int32_t)(((int64_t)f[1] * v[i][0] - (int64_t)f[0] * v[i][1]) >> 14);
    }
    int32_t size = fpvos_comb_size((const int32_t (*)[2])u);
    for (; size >= 1 << 16; size = fpvos_comb_size((const int32_t (*)[2])u)) for (uint32_t i = 0u; i < 4u; i++) u[i >> 1][i & 1u] /= 2;
    const int32_t to = start ? FPVOS_COMB_FIRST : size > FPVOS_COMB_MOST ? FPVOS_COMB_MOST : size < 2048 ? 2048 : size;
    if (size == 0) return;
    for (uint32_t i = 0u; i < 4u; i++) {
        const int32_t w = u[i >> 1][i & 1u];
        c->w[i >> 1][i & 1u] = to == size ? w : w * to / size;
    }
}

/* A block's weights. The burst is in the samples from .. to (at 5.6 MS/s, from the block's first on); from > to: it is not known
 * where, and a part half as loud again as the quietest is taken for one. `deaf`: a bit for each part in which our reply had the
 * receivers off: what they give then is not the noise. */
FPVOS_COMB_FN void fpvos_comb_block(fpvos_comb *c, const fpvos_comb_cov r[FPVOS_COMB_PARTS], int32_t from, int32_t to, uint32_t deaf,
                                    int32_t w[FPVOS_COMB_PARTS][2][2]) {
    uint32_t in = 0u, few = 0u;
    if (++c->age >= FPVOS_COMB_AGE) {
        c->age = 0u;
        if (c->least[0] != INT64_MAX) c->least[1] = c->least[0], c->quiet[1] = c->quiet[0];
        c->least[0] = INT64_MAX;
    }
    for (int32_t k = 0; k < FPVOS_COMB_PARTS; k++) {
        const int64_t all = (int64_t)r[k].p[0] + r[k].p[1], least = c->least[0] < c->least[1] ? c->least[0] : c->least[1];
        if (all < c->least[0] && !(deaf >> k & 1u)) c->least[0] = all, c->quiet[0] = r[k];
        const int32_t a = k * FPVOS_COMB_PART, b = a + FPVOS_COMB_PART, some = (to < b ? to : b) - (from > a ? from : a);
        if (from > to ? least != INT64_MAX && 2 * all > 3 * least : some > 0) in |= 1u << k;
        if (from <= to && some < FPVOS_COMB_LEAST) few |= 1u << k;
    }
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        if (in >> k & 1u) {
            const uint32_t next = k + 1u < FPVOS_COMB_PARTS && (in >> (k + 1u) & 1u);
            if (!c->in_burst && next) { /* a burst's first part may have little of it */
                fpvos_comb_cov two;
                for (uint32_t i = 0u; i < 2u; i++) {
                    two.p[i] = r[k].p[i] / 2 + r[k + 1u].p[i] / 2;
                    two.x[i] = r[k].x[i] / 2 + r[k + 1u].x[i] / 2;
                }
                fpvos_comb_weigh(c, &two, 1);
            } else if (!(few >> k & 1u)) { /* too few: the last ones stay, and at a start their phase holds for the burst */
                fpvos_comb_weigh(c, &r[k], !c->in_burst);
            }
        }
        c->in_burst = in >> k & 1u;
        for (uint32_t i = 0u; i < 4u; i++) w[k][i >> 1][i & 1u] = c->w[i >> 1][i & 1u];
    }
}

/* ---- The DSP's part ---- */
#define FPVOS_COMB_IN        2800u    /* of the ring's samples, a part; 16 of each 32 are measured */

/* `s`: a part in the ring, I and Q of antenna 0, then of 1 */
static inline void fpvos_comb_measure(const int16_t (*s)[4], int32_t raw[FPVOS_COMB_RAW_WORDS]) {
    uint32_t seen = 0u;
    int32_t up = 3;
    for (uint32_t k = 0u; k < FPVOS_COMB_IN; k++) for (uint32_t i = 0u; i < 4u && k % 32u < 16u; i++) {
        seen |= (uint32_t)(s[k][i] < 0 ? ~s[k][i] : s[k][i]);
    }
    while (up < 9 && seen < 1024u) up++, seen *= 2u; /* to 14 bits */
    for (uint32_t i = 0u; i < FPVOS_COMB_RAW_WORDS; i++) raw[i] = i ? 0 : up;
    for (uint32_t k = 0u; k < FPVOS_COMB_IN; k++) {
        if (k % 32u >= 16u) continue;
        int32_t x[4];
        for (uint32_t i = 0u; i < 4u; i++) x[i] = s[k][i] * (1 << up), raw[5u + i] += s[k][i];
        raw[1] += (x[0] * x[0] + x[1] * x[1]) >> 15;
        raw[2] += (x[2] * x[2] + x[3] * x[3]) >> 15;
        raw[3] += (x[0] * x[2] + x[1] * x[3]) >> 15;
        raw[4] += (x[1] * x[2] - x[0] * x[3]) >> 15;
    }
}

/* One of the block's 11,200 samples, at eight times the counts for a weight of a half */
static inline void fpvos_comb_add(const int16_t s[4], const int32_t w[2][2], const int32_t less[2], int16_t out[2]) {
    int32_t re = -less[0], im = -less[1];
    for (uint32_t i = 0u; i < 2u; i++) {
        const int32_t a = s[2u * i] * 16, b = s[2u * i + 1u] * 16;
        re += (int32_t)(((int64_t)a * w[i][0] - (int64_t)b * w[i][1]) >> 15);
        im += (int32_t)(((int64_t)a * w[i][1] + (int64_t)b * w[i][0]) >> 15);
    }
    out[0] = (int16_t)re;
    out[1] = (int16_t)im;
}

#endif /* FPVOS_COMBINE_H */
