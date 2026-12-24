/*
 * ar8030_burst.c — our burst DSP image's work in C. See ar8030_burst.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_burst.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_rx_wide.h"

enum { L = AR8030_LDPC_N, Z = AR8030_LDPC_Z, S = FPVOS_BURST_HALF, MOST = AR8030_BURST_TONES };

static ar8030_ldpc_rate rate_code(int rate) { return rate == 2 || rate == 4 ? AR8030_LDPC_R34 : AR8030_LDPC_R12; }

int ar8030_burst_tables_make(ar8030_burst_tables *t, int m) {
    static uint16_t pilots[24 * AR8030_BURST_PILOTS], data[24 * AR8030_DATA_MOST];
    static int8_t signs[24 * AR8030_BURST_PILOTS];
    static uint8_t in_phase[24 * AR8030_DATA_MOST], quadrature[24 * AR8030_DATA_MOST];
    static uint32_t map[AR8030_BURST_WORDS * L];
    static uint16_t narrow[8 * L];
    if (m != 1 && m != 2 && m != 4) return -1;
    memset(t, 0, sizeof *t);
    t->m = m;
    t->tones = m * FPVOS_BURST_TONES;
    t->fft = m == 4 ? 2048 : 1024;
    t->symbol = t->fft + t->fft / 16;
    const int np = m * FPVOS_BURST_PILOTS, nd = m * AR8030_WIDE_DATA_TONES, mhz = 5 * m, mid = 216 * m + 1;
    if (m == 1) ar8030_gen_pilots_5m(pilots, signs, data);
    else ar8030_tones_wide(mhz, pilots, signs, data, in_phase, quadrature);
    if (m > 1) { /* places to a row's: without the first, which is not used, and the middle */
        for (int i = 0; i < 24 * np; i++) pilots[i] = (uint16_t)(pilots[i] - 1 - (pilots[i] > mid));
        for (int i = 0; i < 24 * nd; i++) data[i] = (uint16_t)(data[i] - 1 - (data[i] > mid));
    }
    uint8_t seq[FPVOS_BURST_PERIOD] = { 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0 }, u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD]; /* ar8030_tone_signs() */
    for (int i = 11; i < FPVOS_BURST_PERIOD; i++) seq[i] = seq[i - 11] ^ seq[i - 2];
    const int before = m == 1 ? -216 : m == 2 ? 0 : 432;
    for (int s = 0; s < 24; s++) {
        for (int i = 0; i < np; i++) t->pilots[s][i] = pilots[s * np + i], t->signs[s][i] = signs[s * np + i];
        for (int i = 0; i < t->tones; i++) {
            const int tone = i - t->tones / 2 + (i >= t->tones / 2);
            t->turned[s][i] = !seq[(tone - s - before + 2 * FPVOS_BURST_PERIOD) % FPVOS_BURST_PERIOD];
        }
    }
    fpvos_burst_seq(u, v);
    for (int w = 0; w < 2; w++) for (int i = 0; i < t->tones; i++) t->sym0[w][i] = (int8_t)fpvos_burst_sym0(u, v, m, w ? 0 : FPVOS_BURST_ID_BUILT, i);
    if (m == 1) {
        t->rates = 0x4f;
        for (int i = 0; i < FPVOS_MARKS; i++) { /* there: 3, 5, 6, 8, 10 */
            const unsigned was = ar8030_rate_marks[i].positive;
            t->mark[t->marks].at = ar8030_rate_marks[i].at;
            t->mark[t->marks++].positive = (uint8_t)((was >> 2 & 3u) | (was & 3u) << 2 | (was >> 4 & 1u) << 6);
        }
    } else {
        t->rates = 0x7f;
        const ar8030_mark_wide *k = m == 4 ? ar8030_marks_20m : ar8030_marks_10m;
        for (int i = 0; i < (m == 4 ? AR8030_MARKS_20M : AR8030_MARKS_10M); i++) {
            t->mark[t->marks].at = (uint16_t)(k[i].tone + 216 * m - (k[i].tone > 0));
            t->mark[t->marks++].positive = k[i].positive;
        }
    }
    for (int r = 0; r < FPVOS_BURST_RATES; r++) {
        if (!(t->rates >> r & 1)) continue;
        const int mcs = ar8030_rates_wide[r], pairs = (int)fpvos_burst_pairs((uint32_t)r + 1u, (uint32_t)m), words = 2 * pairs, twice = mcs == -1;
        const int bits = r < 2 ? 4 : r < 4 ? 2 : 1, own = twice ? nd / 2 : nd, all = S * own * bits, each = bits > 1 ? bits / 2 : 1;
        int turn[AR8030_LDPC_COLS];
        ar8030_ldpc_turns(rate_code(r + 1), turn);
        if (m == 1) {
            if (ar8030_interleaver(mcs, narrow) != words) return -1;
            for (int i = 0; i < words * L; i++) map[i] = narrow[i];
        } else if (ar8030_interleaver_wide(mhz, mcs, map) != words) return -1;
        for (int p = 0; p < pairs; p++) {
            for (int i = 0; i < L; i++) {
                const int from = p * L + i / Z * Z + (i % Z + turn[i / Z]) % Z, at = (int)map[from], s = at / (own * bits), b = at % bits;
                if ((int)map[from + pairs * L] != (at + all / 2) % all) return -1;
                for (int half = 0; half <= twice; half++) {
                    const int j = at / bits % own + half * own;
                    if (data[s * nd + j] != data[(s + 12) * nd + j]) return -1;
                    const uint32_t cell = (uint32_t)(((b % each * 2 + b / each) * S + s) * t->tones + data[s * nd + j]);
                    if (r < 2) t->cells[r][p * L + i] = FPVOS_BURST_PLANES + 4u * cell;
                    else t->thin[fpvos_burst_cells((uint32_t)r + 1u, (uint32_t)p) / 4u + (uint32_t)(half * FPVOS_BURST_THIN + i / 32 * 16 + i % 16)] |= cell << (i % 32 / 16 * 16);
                }
            }
        }
    }
    return 0;
}

int ar8030_burst_cell(const ar8030_burst_tables *t, int rate, int pair, int half, int i) {
    if (rate < 3) return (int)(t->cells[rate - 1][pair * L + i] - FPVOS_BURST_PLANES) / 4;
    return (int)(t->thin[fpvos_burst_cells((uint32_t)rate, (uint32_t)pair) / 4u + (uint32_t)(half * FPVOS_BURST_THIN + i / 32 * 16 + i % 16)] >> (i % 32 / 16 * 16) & 0xffffu);
}

int ar8030_burst_sym0_row(int m, uint8_t id, uint32_t row[MOST]) {
    uint8_t u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD];
    fpvos_burst_seq(u, v);
    for (int i = 0; i < m * FPVOS_BURST_TONES; i++) {
        const int sign = fpvos_burst_sym0(u, v, m, id, i);
        row[i] = ((uint32_t)(sign * FPVOS_BURST_SYM0_RE) & 0xffffu) | (uint32_t)(sign * FPVOS_BURST_SYM0_IM) << 16;
    }
    return m * FPVOS_BURST_TONES;
}

static ar8030_ci16 half_word(uint32_t w) { return (ar8030_ci16){ (int16_t)(w & 0xffffu), (int16_t)(w >> 16) }; }
/* a * conj(b) / 32768 and a * b / 32768, rounded down */
static ar8030_ci16 mulc16(ar8030_ci16 a, ar8030_ci16 b) {
    return (ar8030_ci16){ (int16_t)((a.i * b.i + a.q * b.q) >> 15), (int16_t)((a.q * b.i - a.i * b.q) >> 15) };
}
static ar8030_ci16 mul16(ar8030_ci16 a, ar8030_ci16 b) {
    return (ar8030_ci16){ (int16_t)((a.i * b.i - a.q * b.q) >> 15), (int16_t)((a.i * b.q + a.q * b.i) >> 15) };
}
static int16_t clip16(float v) { return (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : (int)floorf(v + 0.5f)); }

void ar8030_burst_row(const ar8030_burst_tables *t, const uint32_t turns[FPVOS_BURST_TURN_WORDS], const ar8030_ci16 dc[2], const ar8030_ci16 (*x)[2], ar8030_ci16 *row) {
    static ar8030_cf z[2048];
    const int n = t->fft, half = t->tones / 2, times = 1 << turns[FPVOS_BURST_TIMES];
    for (int k = 0; k < n; k++) {
        ar8030_cf *to = &z[(k - n / 32) & (n - 1)];
        int re = 0, im = 0;
        for (int a = 0; a < 2; a++) {
            const ar8030_ci16 v = { (int16_t)(x[k][a].i * times - dc[a].i), (int16_t)(x[k][a].q * times - dc[a].q) };
            const ar8030_ci16 w = mul16(half_word(turns[FPVOS_BURST_FINE + k % 64]), half_word(turns[FPVOS_BURST_COARSE + 32 * a + k / 64])), p = mul16(v, w);
            re += p.i, im += p.q;
        }
        to->re = (float)re, to->im = (float)im;
    }
    ar8030_fft(z, n);
    for (int i = 0; i < t->tones; i++) {
        const ar8030_cf v = z[i < half ? n - half + i : i - half + 1];
        row[i] = (ar8030_ci16){ clip16(v.re * 8.0f / (float)n), clip16(v.im * 8.0f / (float)n) };
    }
}

/* A raised cosine over 11 tones, sum 2, mirrored at the ends */
static void smooth(const ar8030_ci16 *x, ar8030_ci16 *y, int n) {
    static const int16_t w[6] = { 10922, 10191, 8192, 5461, 2731, 732 };
    for (int t = 0; t < n; t++) {
        ar8030_ci16 sum = mulc16(x[t], (ar8030_ci16){ w[0], 0 });
        for (int i = 1; i < 6; i++) {
            const ar8030_ci16 a = x[t - i < 0 ? i - t : t - i], b = x[t + i >= n ? 2 * n - 2 - t - i : t + i];
            const ar8030_ci16 p = mulc16((ar8030_ci16){ (int16_t)(a.i + b.i), (int16_t)(a.q + b.q) }, (ar8030_ci16){ w[i], 0 });
            sum.i = (int16_t)(sum.i + p.i);
            sum.q = (int16_t)(sum.q + p.q);
        }
        y[t] = sum;
    }
}

static void channel(const ar8030_burst_tables *t, ar8030_burst_state *st) {
    static ar8030_ci16 first[MOST], sum[MOST], h[MOST];
    const int n = t->tones;
    int32_t *num = st->num;
    for (int i = 0; i < n; i++) {
        const int s = t->sym0[st->signs][i];
        first[i] = mulc16(st->head[0][i], (ar8030_ci16){ (int16_t)(s * FPVOS_BURST_SYM0_RE), (int16_t)(s * FPVOS_BURST_SYM0_IM) });
    }
    smooth(first, h, n);
    memcpy(sum, first, sizeof sum);
    for (int s = 1; s < 3; s++) {
        for (int i = 0; i < n; i++) {
            const ar8030_ci16 v = st->head[s][i];
            const int m = mulc16(v, h[i]).i < 0 ? -1 : 0;
            sum[i].i = (int16_t)(sum[i].i + (v.i ^ m) - m);
            sum[i].q = (int16_t)(sum[i].q + (v.q ^ m) - m);
        }
    }
    smooth(sum, st->h, n);
    num[FPVOS_BURST_SLOPE] = num[FPVOS_BURST_SLOPE + 1] = num[FPVOS_BURST_POWER] = num[FPVOS_BURST_ALONG] = num[FPVOS_BURST_ALL] = 0;
    for (int i = 0; i < n; i++) {
        const ar8030_ci16 slope = mulc16(i + 1 < n ? st->h[i + 1] : (ar8030_ci16){ 0, 0 }, st->h[i]);
        for (int s = 0; s < 3; s++) st->said[s][i] = mulc16(s ? st->head[s][i] : first[i], st->h[i]);
        num[FPVOS_BURST_SLOPE] += slope.i;
        num[FPVOS_BURST_SLOPE + 1] += slope.q;
        num[FPVOS_BURST_POWER] += st->power[i] = mulc16(st->h[i], st->h[i]).i;
        num[FPVOS_BURST_ALONG] += st->said[0][i].i;
        num[FPVOS_BURST_ALL] += abs(st->said[0][i].i) + abs(st->said[0][i].q);
    }
}

static void header(const ar8030_burst_tables *t, ar8030_burst_state *st) {
    int32_t *num = st->num;
    channel(t, st);
    const int32_t along = num[FPVOS_BURST_ALONG], all = num[FPVOS_BURST_ALL];
    if (!FPVOS_SYM0_SURE(along, all)) { /* the other symbol 0, if it fits better */
        st->signs ^= 1;
        channel(t, st);
        if ((num[FPVOS_BURST_ALONG] >> 11) * (all >> 11) < (along >> 11) * (num[FPVOS_BURST_ALL] >> 11)) {
            st->signs ^= 1;
            channel(t, st);
        }
    }
    num[FPVOS_BURST_SIGNS] = st->signs;
    int32_t sum[AR8030_RATES_WIDE] = { 0 }, most = INT32_MIN;
    for (int k = 0; k < t->marks; k++) {
        const int at = t->mark[k].at, v = st->said[1 + at / t->tones][at % t->tones].i;
        for (int r = 0; r < AR8030_RATES_WIDE; r++) sum[r] += t->mark[k].positive >> r & 1 ? v : -v;
    }
    for (int r = 0; r < AR8030_RATES_WIDE; r++) if ((t->rates >> r & 1) && sum[r] > most) most = sum[r], num[FPVOS_BURST_RATE] = r + 1;
    /* The points' scale, by the channel's power: the pilots' sum should be a 792nd of it. As in ar8030_soft_words(), where the
     * strongest symbol gives it; so one may be louder here, by half in power and still scaled in full. */
    const int32_t power = num[FPVOS_BURST_POWER] / t->m, mean = power >> 4, due = (power >> 9) * 21183 >> 15;
    num[FPVOS_BURST_LESS] = mean > 5829 ? 191010960 / mean : 32767;
    int up = -8;
    for (uint32_t high = ((uint32_t)(due * due) + (uint32_t)(due * due) / 2u) >> 8; up < 15 && high < 1u << 23; up++) high <<= 1;
    num[FPVOS_BURST_SHIFT] = up;
}

void ar8030_burst_symbol(const ar8030_burst_tables *t, ar8030_burst_state *st, const uint32_t turns[FPVOS_BURST_TURN_WORDS], int k, ar8030_ci16 *x) {
    const int n = t->tones;
    int32_t *num = st->num;
    if (k == 0) { /* its highest bit to bit 12 */
        int seen = 0, up;
        for (int i = 0; i < n; i++) seen |= (x[i].i ^ (x[i].i >> 15)) | (x[i].q ^ (x[i].q >> 15));
        up = seen >= 16384 ? -2 : seen >= 8192 ? -1 : 0;
        for (; up < 6 && seen < 4096; up++) seen *= 2;
        num[FPVOS_BURST_UP] = up;
    }
    const int up = num[FPVOS_BURST_UP];
    for (int i = 0; i < n; i++) {
        x[i].i = up < 0 ? (int16_t)(x[i].i >> -up) : (int16_t)(uint16_t)((uint32_t)x[i].i << up);
        x[i].q = up < 0 ? (int16_t)(x[i].q >> -up) : (int16_t)(uint16_t)((uint32_t)x[i].q << up);
    }
    if (k < 3) {
        for (int i = 0; i < n; i++) st->head[k][i] = mulc16(x[i], half_word(turns[FPVOS_BURST_LEAD + k]));
        if (k == 2) header(t, st);
        return;
    }
    const int d = k - 3, s = d % S, np = t->m * FPVOS_BURST_PILOTS, by_m = t->m / 2;
    int32_t c[2] = { 0, 0 }, twice = 0;
    for (int i = 0; i < n; i++) x[i] = mulc16(x[i], st->h[i]);
    for (int j = 0; j < np; j++) {
        c[0] += x[t->pilots[d][j]].i * t->signs[d][j];
        c[1] += x[t->pilots[d][j]].q * t->signs[d][j];
    }
    int32_t re = c[0] >> (4 + by_m), im = c[1] >> (4 + by_m), seen = (re ^ (re >> 31)) | (im ^ (im >> 31));
    const uint32_t size = (uint32_t)(re * re + im * im);
    for (; twice < 6 && seen < 8192; twice++) seen *= 2, re *= 2, im *= 2;
    const ar8030_ci16 by = { (int16_t)re, (int16_t)im };
    int32_t *out = num + FPVOS_BURST_SUMS + 4 * d;
    out[0] = c[0];
    out[1] = c[1];
    out[2] = (int32_t)(((uint32_t)re & 0xffffu) | (uint32_t)im << 16);
    out[3] = twice;

    const int shift = num[FPVOS_BURST_SHIFT], left = shift - twice;
    const uint32_t scaled = shift < 9 ? size >> (9 - shift) : size << (shift - 9);
    const int32_t q = scaled >> 15 ? 32767 : (int32_t)scaled;
    const int32_t f = q * num[FPVOS_BURST_LESS] >> 15, limit = q * AR8030_SOFT_LIMIT >> 15;
    for (int i = 0; i < n; i++) {
        const ar8030_ci16 z = mulc16(x[i], by);
        const int m = -(int)t->turned[d][i], border = st->power[i] * f >> 15;
        const int v[2] = { left < 0 ? z.i >> -left : (int16_t)(uint16_t)((uint32_t)z.i << left), left < 0 ? z.q >> -left : (int16_t)(uint16_t)((uint32_t)z.q << left) };
        for (int a = 0; a < 2; a++) {
            const int mm = (a == 0 && s % 2 == 0 ? ~m : m) ^ (v[a] < 0 ? -1 : 0), all = abs(v[a]), over = all - border, amount = all < limit ? all : limit;
            st->soft[a][s][i] = (int16_t)((amount ^ mm) - mm);
            st->soft[2 + a][s][i] = (int16_t)(over < limit ? over : limit);
        }
    }
}

void ar8030_burst_llr(const ar8030_burst_tables *t, const ar8030_burst_state *st, int pair, int16_t llr[2][L]) {
    const int rate = st->num[FPVOS_BURST_RATE], data = L - ar8030_ldpc_checks(rate_code(rate));
    int turn[AR8030_LDPC_COLS];
    ar8030_ldpc_turns(rate_code(rate), turn);
    for (int i = 0; i < L; i++) {
        const int to = i / Z * Z + (i % Z + turn[i / Z]) % Z;
        int sum[2] = { 0, 0 };
        for (int half = 0; half <= (rate == 6); half++) {
            const int at = ar8030_burst_cell(t, rate, pair, half, i);
            const int plane = at / (S * t->tones), s = at / t->tones % S, tone = at % t->tones;
            for (int w = 0; w < 2; w++) sum[w] += st->soft[plane][(s + 6 * w) % S][tone];
        }
        for (int w = 0; w < 2; w++) llr[w][to] = (int16_t)(to < data ? -sum[w] : sum[w]);
    }
}

int ar8030_burst_decode(const ar8030_burst_tables *t, const ar8030_burst_state *st, int half, int passes, uint32_t *head, uint8_t *out) {
    const int r = st->num[FPVOS_BURST_RATE] - 1, pairs = (int)fpvos_burst_pairs((uint32_t)r + 1u, (uint32_t)t->m);
    const int hopeless = r >= 4 ? 500 : r % 2 ? 260 : 440, tries = r >= 4 ? FPVOS_BURST_MOST_BASE : FPVOS_BURST_MOST;
    const ar8030_ldpc_rate rate = rate_code(r + 1);
    const int bits = L - ar8030_ldpc_checks(rate), from = bits / 16, to = (from + 15) / 16;
    uint16_t (*packed)[32] = (uint16_t (*)[32])(void *)out;
    int left = 0;
    memset(head, 0, FPVOS_BURST_HEAD_WORDS * sizeof *head);
    memset(out, 0, (size_t)(pairs * to) * sizeof *packed);
    for (int p = 0; p < pairs; p++) {
        int16_t llr[2][L];
        uint8_t word[2][L];
        int fails[2], most = passes < tries ? passes : tries, n = 0;
        ar8030_burst_llr(t, st, p, llr);
        for (int v = 0; v < 2; v++) {
            for (int i = 0; i < L; i++) word[v][i] = llr[v][i] < 0;
            fails[v] = ar8030_ldpc_syndrome_at(rate, word[v], NULL, NULL);
        }
        if (fails[0] > hopeless && fails[1] > hopeless) most = 0;
        for (; n < most && (fails[0] || fails[1]);) {
            n++;
            for (int v = 0; v < 2; v++) if (fails[v]) fails[v] = ar8030_ldpc_decode_word_at(rate, llr[v], NULL, n, word[v], NULL);
        }
        passes -= n;
        left += (fails[0] != 0) + (fails[1] != 0);
        head[FPVOS_BURST_H_FAILS + p] = (uint32_t)fails[0] | (uint32_t)fails[1] << 16;
        head[FPVOS_BURST_H_TOOK + p] = (uint32_t)n;
        for (int v = 0; v < 2; v++) {
            for (int i = 0; i < bits; i++) {
                uint16_t *w = &packed[p * to + i / 16 % to][2 * (i % 16) + v];
                *w = (uint16_t)(*w >> 1 | word[v][i] << 15);
            }
        }
    }
    head[FPVOS_BURST_H_RATE] = (uint32_t)r + 1u;
    head[FPVOS_BURST_H_HALF] = (uint32_t)half;
    head[FPVOS_BURST_H_PAIRS] = (uint32_t)pairs;
    return left;
}
