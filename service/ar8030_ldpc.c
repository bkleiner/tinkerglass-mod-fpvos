/*
 * ar8030_ldpc.c — IEEE 802.16e (WiMAX) rate-1/2 QC-LDPC (n=2304, z=96).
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

static inline void rot_take_i16(const int16_t *in, int shift, int16_t *out) {
    int rem = AR8030_LDPC_Z - shift;
    memcpy(out, in + shift, (size_t)rem * sizeof(int16_t));
    if (shift > 0) memcpy(out + rem, in, (size_t)shift * sizeof(int16_t));
}

static inline void rot_give_i16(const int16_t *in, int shift, int16_t *out) {
    int rem = AR8030_LDPC_Z - shift;
    memcpy(out + shift, in, (size_t)rem * sizeof(int16_t));
    if (shift > 0) memcpy(out, in + rem, (size_t)shift * sizeof(int16_t));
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

int ar8030_ldpc_syndrome(const uint8_t bits[AR8030_LDPC_N],
                         const uint8_t *target,
                         uint8_t *out_sum) {
    int failing = 0;
    for (int r = 0; r < AR8030_LDPC_ROWS; r++) {
        uint8_t sum[AR8030_LDPC_Z];
        memset(sum, 0, sizeof sum);
        for (int c = 0; c < AR8030_LDPC_COLS; c++) {
            int sh = k_base[r][c];
            if (sh >= 0) xor_rot_u8(sum, bits + c * AR8030_LDPC_Z, sh);
        }
        for (int i = 0; i < AR8030_LDPC_Z; i++) {
            failing += sum[i] ^ (target ? (target[r * AR8030_LDPC_Z + i] & 1u) : 0u);
        }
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

int ar8030_ldpc_decode_word(const int16_t llr_in[AR8030_LDPC_N],
                            const uint8_t *target,
                            int max_iters,
                            uint8_t bits_out[AR8030_LDPC_N],
                            int *flips_out) {
    if (max_iters <= 0) max_iters = AR8030_LDPC_MAX_ITERS;

    int16_t llr[AR8030_LDPC_N];
    uint8_t init_hard[AR8030_LDPC_N];
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        llr[i] = clamp_i16(llr_in[i], -8000, 8000);
        init_hard[i] = (uint8_t)(llr_in[i] < 0 ? 1u : 0u);
    }

    int failing = ar8030_ldpc_syndrome(init_hard, target, NULL);
    if (failing == 0) {
        memcpy(bits_out, init_hard, AR8030_LDPC_N);
        if (flips_out) *flips_out = 0;
        return 0;
    }

    int16_t said[AR8030_LDPC_ROWS][AR8030_LDPC_MAX_DEGREE][AR8030_LDPC_Z];
    memset(said, 0, sizeof said);

    int col_idx[AR8030_LDPC_ROWS][AR8030_LDPC_MAX_DEGREE];
    int col_sh[AR8030_LDPC_ROWS][AR8030_LDPC_MAX_DEGREE];
    int row_deg[AR8030_LDPC_ROWS];
    for (int r = 0; r < AR8030_LDPC_ROWS; r++) {
        int d = 0;
        for (int c = 0; c < AR8030_LDPC_COLS; c++) {
            if (k_base[r][c] >= 0) {
                col_idx[r][d] = c * AR8030_LDPC_Z;
                col_sh[r][d] = k_base[r][c];
                d++;
            }
        }
        row_deg[r] = d;
    }

    for (int iter = 0; iter < max_iters; iter++) {
        for (int r = 0; r < AR8030_LDPC_ROWS; r++) {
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
                rot_take_i16(llr + col_idx[r][j], col_sh[r][j], in[j]);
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
                int16_t out[AR8030_LDPC_Z];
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
                rot_give_i16(out, col_sh[r][j], llr + col_idx[r][j]);
            }
        }

        for (int i = 0; i < AR8030_LDPC_N; i++) bits_out[i] = (uint8_t)(llr[i] < 0 ? 1u : 0u);
        failing = ar8030_ldpc_syndrome(bits_out, target, NULL);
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
