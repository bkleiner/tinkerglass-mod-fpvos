/*
 * ar8030_ldpc.c — IEEE 802.16e (WiMAX) QC-LDPC (n=2304, z=96), rates 1/2 and 3/4.
 *
 * Layered normalized min-sum decoder (0.75 normalization via x - (x >> 2))
 * using fixed-point int16_t arrays over z=96 lanes (matches 3x 512-bit CEVA-XC
 * VPU vectors). Derived from apoorv1in/fpvDROID native/ar8030/ldpc.cpp
 * (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_phy.h"

#include <string.h>

/* IEEE 802.16e rate-1/2 base matrix (12 x 24, z = 96; -1 = zero block). */
static const int8_t k_base[AR8030_LDPC_ROWS][AR8030_LDPC_COLS] = {
    {-1, 94, 73, -1, -1, -1, -1, -1, 55, 83, -1, -1,  7,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, 27, -1, -1, -1, 22, 79,  9, -1, -1, -1, 12, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1, -1, 24, 22, 81, -1, 33, -1, -1, -1,  0, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1},
    {61, -1, 47, -1, -1, -1, -1, -1, 65, 25, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1, 39, -1, -1, -1, 84, -1, -1, 41, 72, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1},
    {-1, -1, -1, -1, 46, 40, -1, 82, -1, -1, -1, 79,  0, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    {-1, -1, 95, 53, -1, -1, -1, -1, -1, 14, 18, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    {-1, 11, 73, -1, -1, -1,  2, -1, -1, 47, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    {12, -1, -1, -1, 83, 24, -1, 43, -1, -1, -1, 51, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1},
    {-1, -1, -1, -1, -1, 94, -1, 59, -1, -1, 70, 72, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    {-1, -1,  7, 65, -1, -1, -1, -1, 39, 49, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    {43, -1, -1, -1, -1, 66, -1, 41, -1, -1, -1, 26,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0},
};

/* The same standard's rate-3/4 matrix B. That the air unit's MCS 5 uses it, with the interleaver of MCS 3, shows in
 * recorded bursts: every check comes out the same in each of them (the code words are scrambled), with matrix A none does. */
static const int8_t k_base34[6][AR8030_LDPC_COLS] = {
    {-1, 81, -1, 28, -1, -1, 14, 25, 17, -1, -1, 85, 29, 52, 78, 95, 22, 92,  0,  0, -1, -1, -1, -1},
    {42, -1, 14, 68, 32, -1, -1, -1, -1, 70, 43, 11, 36, 40, 33, 57, 38, 24, -1,  0,  0, -1, -1, -1},
    {-1, -1, 20, -1, -1, 63, 39, -1, 70, 67, -1, 38,  4, 72, 47, 29, 60,  5, 80, -1,  0,  0, -1, -1},
    {64,  2, -1, -1, 63, -1, -1,  3, 51, -1, 81, 15, 94,  9, 85, 36, 14, 19, -1, -1, -1,  0,  0, -1},
    {-1, 53, 60, 80, -1, 26, 75, -1, -1, -1, -1, 86, 77,  1,  3, 72, 60, 25, -1, -1, -1, -1,  0,  0},
    {77, -1, -1, -1, 15, 28, -1, 35, -1, 72, 30, 68, 85, 84, 26, 64, 11, 89,  0, -1, -1, -1, -1,  0},
};

static const struct {
    int rows;
    const int8_t (*base)[AR8030_LDPC_COLS];
} k_code[2] = { { AR8030_LDPC_ROWS, k_base }, { 6, k_base34 } };

int ar8030_ldpc_checks(ar8030_ldpc_rate rate) {
    return k_code[rate].rows * AR8030_LDPC_Z;
}

void ar8030_ldpc_turns(ar8030_ldpc_rate rate, int turn[AR8030_LDPC_COLS]) {
    for (int r = 0; r < k_code[rate].rows; r++) {
        for (int c = 0; c < AR8030_LDPC_COLS; c++) {
            if (k_code[rate].base[r][c] >= 0) turn[c] = k_code[rate].base[r][c];
        }
    }
}

void ar8030_tone_signs(const uint16_t *tones, size_t per_symbol, uint8_t *in_phase, uint8_t *quadrature) {
    enum { PERIOD = 2047 };
    uint8_t seq[PERIOD] = { 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0 };
    for (int i = 11; i < PERIOD; i++) seq[i] = seq[i - 11] ^ seq[i - 2];
    for (size_t s = 0; s < AR8030_DL_DATA_SYMBOLS; s++) {
        for (size_t j = s * per_symbol; j < (s + 1u) * per_symbol; j++) {
            const size_t carrier = tones[j] + (size_t)(tones[j] >= AR8030_TONES_5M / 2u);
            quadrature[j] = seq[(carrier + PERIOD - s) % PERIOD];
            in_phase[j] = quadrature[j] ^ (uint8_t)(s % 2u == 0u);
        }
    }
}

void ar8030_data_scrambler(uint8_t *bits, size_t n) {
    static const uint8_t k_start[15] = { 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 1 };
    for (size_t i = 0; i < n; i++) {
        bits[i] = i < 15u ? k_start[i] : bits[i - 15u] ^ bits[i - 14u];
    }
}

static inline void rot_take_i16(const int16_t *in, int shift, int16_t *out) {
    int rem = AR8030_LDPC_Z - shift;
    memcpy(out, in + shift, (size_t)rem * sizeof(int16_t));
    if (shift > 0) memcpy(out + rem, in, (size_t)shift * sizeof(int16_t));
}

static inline void xor_rot_u8(uint8_t *dst, const uint8_t *src, int shift) {
    int rem = AR8030_LDPC_Z - shift;
    for (int i = 0; i < rem; i++) dst[i] ^= src[i + shift] & 1u;
    for (int i = rem; i < AR8030_LDPC_Z; i++) dst[i] ^= src[i - rem] & 1u;
}

static inline int16_t clamp_i16(int v, int lo, int hi) {
    if (v < lo) return (int16_t)lo;
    if (v > hi) return (int16_t)hi;
    return (int16_t)v;
}

int ar8030_ldpc_syndrome(const uint8_t bits[AR8030_LDPC_N], const uint8_t *target, uint8_t *out_sum) {
    return ar8030_ldpc_syndrome_at(AR8030_LDPC_R12, bits, target, out_sum);
}

int ar8030_ldpc_decode_word(const int16_t llr_in[AR8030_LDPC_N], const uint8_t *target, int max_iters,
                            uint8_t bits_out[AR8030_LDPC_N], int *flips_out) {
    return ar8030_ldpc_decode_word_at(AR8030_LDPC_R12, llr_in, target, max_iters, bits_out, flips_out);
}

int ar8030_ldpc_syndrome_at(ar8030_ldpc_rate rate, const uint8_t bits[AR8030_LDPC_N], const uint8_t *target, uint8_t *out_sum) {
    const int n_rows = k_code[rate].rows;
    const int8_t (*base)[AR8030_LDPC_COLS] = k_code[rate].base;
    int failing = 0;
    /* Each column twice in a row: a turned one is then in one piece. */
    uint8_t twice[AR8030_LDPC_COLS][2 * AR8030_LDPC_Z];
    for (int c = 0; c < AR8030_LDPC_COLS; c++) {
        memcpy(twice[c], bits + c * AR8030_LDPC_Z, AR8030_LDPC_Z);
        memcpy(twice[c] + AR8030_LDPC_Z, bits + c * AR8030_LDPC_Z, AR8030_LDPC_Z);
    }
    for (int r = 0; r < n_rows; r++) {
        uint8_t sum[AR8030_LDPC_Z];
        memset(sum, 0, sizeof sum);
        for (int c = 0; c < AR8030_LDPC_COLS; c++) {
            if (base[r][c] < 0) continue;
            const uint8_t *restrict turned = twice[c] + base[r][c];
            for (int i = 0; i < AR8030_LDPC_Z; i++) sum[i] ^= turned[i];
        }
        uint8_t wrong = 0; /* at most 96 */
        for (int i = 0; i < AR8030_LDPC_Z; i++) {
            sum[i] &= 1u;
            wrong = (uint8_t)(wrong + (sum[i] ^ (target ? (target[r * AR8030_LDPC_Z + i] & 1u) : 0u)));
        }
        failing += wrong;
        if (out_sum) memcpy(out_sum + r * AR8030_LDPC_Z, sum, sizeof sum);
    }
    return failing;
}

void ar8030_ldpc_encode_word(const uint8_t info[AR8030_LDPC_K],
                             uint8_t codeword[AR8030_LDPC_N]) {
    uint8_t s[AR8030_LDPC_ROWS][AR8030_LDPC_Z];
    memset(s, 0, sizeof s);

    for (int i = 0; i < AR8030_LDPC_K; i++) codeword[i] = info[i] & 1u;

    /* Compute info-part syndrome for each block row r = 0..11. */
    for (int r = 0; r < AR8030_LDPC_ROWS; r++) {
        for (int c = 0; c < 12; c++) {
            int sh = k_base[r][c];
            if (sh >= 0) xor_rot_u8(s[r], codeword + c * AR8030_LDPC_Z, sh);
        }
    }

    /* Sum of all 12 rows cancels dual-diagonal cols 13..23 and col 12 shift=7,
     * leaving only col 12 (p0) at shift 0 in row 5. */
    uint8_t *p = codeword + AR8030_LDPC_K;
    memset(p, 0, AR8030_LDPC_K);
    for (int r = 0; r < AR8030_LDPC_ROWS; r++) {
        for (int i = 0; i < AR8030_LDPC_Z; i++) p[i] ^= s[r][i];
    }

    /* Row 0: p1 = s[0] ^ rot(p0, 7). */
    memcpy(p + 1 * AR8030_LDPC_Z, s[0], AR8030_LDPC_Z);
    xor_rot_u8(p + 1 * AR8030_LDPC_Z, p, 7);

    /* Rows 1..10: propagate down the dual diagonal (row 5 also includes p0 at shift 0). */
    for (int r = 1; r < AR8030_LDPC_ROWS - 1; r++) {
        uint8_t *prev = p + r * AR8030_LDPC_Z;
        uint8_t *cur = p + (r + 1) * AR8030_LDPC_Z;
        for (int i = 0; i < AR8030_LDPC_Z; i++) cur[i] = (uint8_t)(s[r][i] ^ prev[i]);
        if (r == 5) {
            for (int i = 0; i < AR8030_LDPC_Z; i++) cur[i] ^= p[i];
        }
    }
}

void ar8030_ldpc_encode_short(const uint8_t *info, int n, int z, uint8_t *parity) {
    uint8_t sum[AR8030_LDPC_ROWS][AR8030_LDPC_Z] = { { 0 } };
    memset(parity, 0, (size_t)(AR8030_LDPC_ROWS * z));
    for (int r = 0; r < AR8030_LDPC_ROWS; r++) {
        for (int c = 0; c * z < n; c++) {
            if (k_base[r][c] < 0) continue;
            for (int i = 0; i < z; i++) {
                const int at = c * z + (i + k_base[r][c] * z / AR8030_LDPC_Z) % z;
                if (at < n) sum[r][i] ^= info[at];
            }
        }
        for (int i = 0; i < z; i++) parity[i] ^= sum[r][i]; /* all rows together leave only the first column */
    }
    for (int r = 0; r + 1 < AR8030_LDPC_ROWS; r++) {
        uint8_t *next = parity + (r + 1) * z;
        for (int i = 0; i < z; i++) {
            next[i] = sum[r][i] ^ (r ? parity[r * z + i] : parity[(i + 7 * z / AR8030_LDPC_Z) % z]) ^ (r == 5 ? parity[i] : 0u);
        }
    }
}

int ar8030_ldpc_decode_word_at(ar8030_ldpc_rate rate, const int16_t llr_in[AR8030_LDPC_N], const uint8_t *target,
                               int max_iters, uint8_t bits_out[AR8030_LDPC_N], int *flips_out) {
    const int n_rows = k_code[rate].rows;
    const int8_t (*base)[AR8030_LDPC_COLS] = k_code[rate].base;
    if (max_iters <= 0) max_iters = AR8030_LDPC_MAX_ITERS;

    int16_t llr[AR8030_LDPC_N];
    uint8_t init_hard[AR8030_LDPC_N];
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        llr[i] = clamp_i16(llr_in[i], -8000, 8000);
        init_hard[i] = (uint8_t)(llr_in[i] < 0 ? 1u : 0u);
    }

    int failing = ar8030_ldpc_syndrome_at(rate, init_hard, target, NULL);
    if (failing == 0) {
        memcpy(bits_out, init_hard, AR8030_LDPC_N);
        if (flips_out) *flips_out = 0;
        return 0;
    }

    int16_t said[AR8030_LDPC_ROWS][AR8030_LDPC_MAX_DEGREE][AR8030_LDPC_Z];
    memset(said, 0, (size_t)n_rows * sizeof said[0]);

    int col_idx[AR8030_LDPC_ROWS][AR8030_LDPC_MAX_DEGREE];
    int col_sh[AR8030_LDPC_ROWS][AR8030_LDPC_MAX_DEGREE];
    int row_deg[AR8030_LDPC_ROWS];
    int turned[AR8030_LDPC_COLS] = { 0 }; /* a column stays as the last row turned it */
    for (int r = 0; r < n_rows; r++) {
        int d = 0;
        for (int c = 0; c < AR8030_LDPC_COLS; c++) {
            if (base[r][c] >= 0) {
                col_idx[r][d] = c * AR8030_LDPC_Z;
                col_sh[r][d] = base[r][c];
                d++;
            }
        }
        row_deg[r] = d;
    }

    for (int iter = 0; iter < max_iters; iter++) {
        for (int r = 0; r < n_rows; r++) {
            int deg = row_deg[r];
            int16_t in[AR8030_LDPC_MAX_DEGREE][AR8030_LDPC_Z];
            int16_t least[AR8030_LDPC_Z], next[AR8030_LDPC_Z], odd[AR8030_LDPC_Z];

            for (int i = 0; i < AR8030_LDPC_Z; i++) {
                least[i] = 32000;
                next[i] = 32000;
                uint8_t exp = target ? (uint8_t)(target[r * AR8030_LDPC_Z + i] & 1u) : 0u;
                odd[i] = exp ? (int16_t)-1 : (int16_t)0;
            }

            for (int j = 0; j < deg; j++) {
                int *now = &turned[col_idx[r][j] / AR8030_LDPC_Z];
                rot_take_i16(llr + col_idx[r][j], (col_sh[r][j] - *now + AR8030_LDPC_Z) % AR8030_LDPC_Z, in[j]);
                *now = col_sh[r][j];
                for (int i = 0; i < AR8030_LDPC_Z; i++) {
                    /* 16 bits hold it all: |llr| <= 8000 after the first pass, |said| <= 3000 */
                    int16_t t = (int16_t)(in[j][i] - said[r][j][i]);
                    t = t < -4000 ? (int16_t)-4000 : t;
                    t = t > 4000 ? (int16_t)4000 : t;
                    in[j][i] = t;
                    int16_t a = (int16_t)(t < 0 ? -t : t);
                    int16_t up = a > least[i] ? a : least[i];
                    next[i] = up < next[i] ? up : next[i];
                    least[i] = a < least[i] ? a : least[i];
                    odd[i] = (int16_t)(odd[i] ^ (t >> 15));
                }
            }

            for (int j = 0; j < deg; j++) {
                int16_t *restrict out = llr + col_idx[r][j];
                for (int i = 0; i < AR8030_LDPC_Z; i++) {
                    int16_t t = in[j][i];
                    int16_t a = (int16_t)(t < 0 ? -t : t);
                    int16_t m = (a == least[i]) ? next[i] : least[i];
                    m = (int16_t)(m - (m >> 2)); /* 0.75 normalized min-sum */
                    int16_t neg = (int16_t)(odd[i] ^ (t >> 15));
                    int16_t msg = (int16_t)((m ^ neg) - neg);
                    said[r][j][i] = msg;
                    out[i] = (int16_t)(t + msg); /* within +/- 7000 */
                }
            }
        }

        for (int c = 0; c < AR8030_LDPC_COLS; c++) {
            int16_t col[AR8030_LDPC_Z];
            rot_take_i16(llr + c * AR8030_LDPC_Z, (AR8030_LDPC_Z - turned[c]) % AR8030_LDPC_Z, col);
            for (int i = 0; i < AR8030_LDPC_Z; i++) bits_out[c * AR8030_LDPC_Z + i] = (uint8_t)(col[i] < 0 ? 1u : 0u);
        }
        failing = ar8030_ldpc_syndrome_at(rate, bits_out, target, NULL);
        if (failing == 0) break;
    }

    if (flips_out) {
        int flips = 0;
        for (int i = 0; i < AR8030_LDPC_N; i++) {
            if (bits_out[i] != init_hard[i]) flips++;
        }
        *flips_out = flips;
    }
    return failing;
}
