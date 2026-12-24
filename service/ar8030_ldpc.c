/*
 * ar8030_ldpc.c — IEEE 802.16e (WiMAX) QC-LDPC (n=2304, z=96), rates 1/2, 2/3 and 3/4.
 *
 * Layered normalized min-sum decoder (7/8 at rate 1/2, 3/4 at the others: x - (x >> k_code[].less))
 * using fixed-point int16_t arrays over z=96 lanes (matches 3x 512-bit CEVA-XC
 * VPU vectors). Derived from apoorv1in/fpvDROID native/ar8030/ldpc.cpp
 * (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_phy.h"
#include "ar8030_rx_wide.h"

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

/* And its rate-2/3 matrix A, for MCS 10: of a recording every check comes out the same in each burst, with matrix B they do not. */
static const int8_t k_base23[8][AR8030_LDPC_COLS] = {
    { 3,  0, -1, -1,  2,  0, -1,  3,  7, -1,  1,  1, -1, -1, -1, -1,  1,  0, -1, -1, -1, -1, -1, -1},
    {-1, -1,  1, -1, 36, -1, -1, 34, 10, -1, -1, 18,  2, -1,  3,  0, -1,  0,  0, -1, -1, -1, -1, -1},
    {-1, -1, 12,  2, -1, 15, -1, 40, -1,  3, -1, 15, -1,  2, 13, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    {-1, -1, 19, 24, -1,  3,  0, -1,  6, -1, 17, -1, -1, -1,  8, 39, -1, -1, -1,  0,  0, -1, -1, -1},
    {20, -1,  6, -1, -1, 10, 29, -1, -1, 28, -1, 14, -1, 38, -1, -1,  0, -1, -1, -1,  0,  0, -1, -1},
    {-1, -1, 10, -1, 28, 20, -1, -1,  8, -1, 36, -1,  9, -1, 21, 45, -1, -1, -1, -1, -1,  0,  0, -1},
    {35, 25, -1, 37, -1, 21, -1, -1,  5, -1, -1,  0, -1,  4, 20, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    {-1,  6,  6, -1, -1, -1,  4, -1, 14, 30, -1,  3, 36, -1, 14, -1,  1, -1, -1, -1, -1, -1, -1,  0},
};

static const struct {
    int rows;
    const int8_t (*base)[AR8030_LDPC_COLS];
    int less;   /* what a row says counts by 1/2^less less */
} k_code[3] = { { AR8030_LDPC_ROWS, k_base, 3 }, { 6, k_base34, 2 }, { 8, k_base23, 2 } };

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

/* The interleaver, place on air -> code bit. The places are taken in rows of 48 steps (MCS -1: 24); a step is one bit at
 * MCS 0 and a tone's 2, 4 or 6 bits at the faster rates. Every step goes 27/96 of the block further, and a row starts at
 * row_start(). That gives the third of a code word; the bit in it is this list's. Worked out from recordings: the list has no
 * rule that we know, all the rest is exact for the four rates (test_interleaver). */
static const uint16_t k_in_third[768] = {
    395,  30, 241,  72, 127, 646, 297, 540, 523, 614, 441, 168, 227,  18, 749, 320,  39,  14, 229, 592, 239, 406, 469, 220,
    139, 234, 137, 488, 403, 678, 637, 272, 427, 334, 289,  80, 495, 634,  85, 620, 707, 522, 193, 632,  87, 422, 541, 480,
    375, 558, 209, 180, 639, 438, 449,  44, 283, 102, 381, 404, 439, 586, 473, 136, 599, 574, 329, 328, 511, 198, 153, 572,
    667, 506, 141, 736, 475, 218, 417, 296, 183, 254, 657, 740, 655, 578, 705, 204, 339,  90, 733, 184, 179, 250, 361, 376,
    551, 214, 489, 648, 207, 602, 257,  92, 443, 710, 365, 432, 323, 398, 145, 672, 163, 566, 277, 720, 367, 518, 425, 508,
    167, 742,  45, 688,  83, 158, 213, 352, 363,  82, 681, 148, 111,  42, 697, 668, 471, 138, 653,  36, 615, 670, 641, 336,
    399, 342, 693, 324, 675, 394, 677, 588, 311, 682, 445, 440, 407, 494, 433, 128, 607, 482,  65,  48, 195, 538, 369,  76,
    307,  26, 525, 756,  19, 270, 553,   0, 255, 242, 341, 760, 563, 594, 737, 140, 379, 130, 557, 564, 103, 638, 561, 112,
     95,  58, 741, 316,  43, 310, 373, 544, 507,  22, 429, 536,  35, 382, 457, 436, 287, 426, 169, 364, 459, 754, 761, 340,
    731, 410, 685, 528, 247, 366, 501, 280, 351, 698, 597, 268, 571, 762, 581,   8, 647, 246,  13,   4, 387, 702,   9, 472,
    671, 106, 177, 636, 423,  66, 157,  20, 631, 114, 273, 356,  11, 622, 665, 408, 687, 662, 601, 172, 135,  86, 477, 744,
    119, 434, 105,  24, 499, 302, 485, 144, 415, 454, 465, 348, 359, 618, 589, 344, 295, 554, 101, 548, 259, 462,  89, 456,
    623, 370,  17, 236, 131, 186, 173, 752,  27, 606,  53, 640, 503, 450, 709, 224, 591, 598, 293, 700, 635, 294, 509, 704,
    727, 206, 225, 372, 467,  34, 421, 400, 431, 498,  49, 156, 455, 658, 413, 256,  67, 190,  97, 596, 327, 546, 725, 552,
    347, 706, 325, 460, 759,  98, 669, 288, 107, 350, 537, 160,  15, 282,  69,  64, 743, 418, 713, 524, 275, 514, 269, 696,
    659, 430, 409, 512, 303, 274, 753, 152, 343, 470,  33, 396, 267, 122, 461, 692, 155, 126, 337, 452, 143,  50, 513, 228,
    371, 362,  41, 196,  23, 210, 205, 312, 451,  78, 533, 676, 383, 486, 357, 716, 683, 610, 245, 660, 171, 534, 765, 176,
    315, 526,   5, 712, 223, 338, 645,  12, 679, 626, 745, 576, 215, 650, 493, 388, 519, 510, 649,  52,  31, 642, 161, 476,
    587,  38, 237, 120, 619, 170, 721, 644, 539, 238, 181, 560, 767,   6, 265, 252,  75,  70, 109, 104, 263, 550, 505,  16,
    187, 446, 377, 192, 191,   2, 673, 124, 535, 306, 189, 516,  91, 314, 729, 532, 583, 414, 497, 212, 527, 150, 401, 604,
    411, 354,  93, 260, 723, 750, 565,  56, 211, 194, 309, 200, 751, 162, 121,  60, 699, 502, 333, 728, 331, 734, 585, 504,
    651, 466, 661,  40, 575, 146, 393, 428, 555, 582, 253, 132, 603,  46, 481, 680, 115, 666, 529, 384, 447, 330, 233, 284,
    487, 346, 701,  68,  59, 686, 613, 600, 271, 690, 437, 484, 747, 202, 625, 188, 491, 562, 125, 496, 219, 590,  25, 580,
    175,  10, 545, 100,  99, 134, 113, 444,   7, 570, 621, 612, 531, 766, 281, 248, 479,  74, 345, 724, 663, 326, 549, 732,
    711, 722, 349, 500, 299, 318, 149, 216,  63, 458, 305, 652, 147, 154, 313, 664,  51, 178, 397, 116, 203,  94, 689, 656,
    543, 322, 389, 332, 763, 726,   1, 448, 579,  54, 285, 420, 567, 174, 593,  96, 559, 358,  37,  28, 595, 266, 609, 164,
    695, 674,  57, 392, 355, 654, 757,  84, 463, 278, 405, 412, 435, 694,  77, 208, 755, 390, 569, 616, 243, 222, 577, 568,
    159, 298, 249, 684, 391, 378,  61, 264, 279, 166, 385, 468,   3, 286,  73, 292, 703, 530, 197, 764, 123, 262, 301, 464,
    643, 142, 201, 276, 235, 490, 165, 360,  79, 386, 217, 108, 251, 442, 573, 416, 419, 478, 117, 424, 611, 758, 129, 240,
     47, 402,  21, 380, 715, 226, 717, 628, 231,  62, 517, 584, 691, 714, 633,  32, 719, 374, 185, 748, 739, 738, 605, 232,
    199, 110, 453, 308, 735, 258, 353,  88, 547, 118, 261, 556, 483, 474,  29, 520, 291, 542, 521, 368, 335, 290,  81, 708,
    151, 730, 617, 492,  55, 630, 221, 304,  71, 718, 629, 244, 319, 230, 321, 608, 627, 182, 133, 300, 515, 746, 317, 624,
};

static unsigned row_start(unsigned row, int slow) {
    const unsigned u = 34u + 8u * (row / 8u) - row % 8u;
    return u + (slow ? 24u * (u % 3u + 1u) : u % 3u != 1u ? 48u : 0u);
}

int ar8030_interleaver(int mcs, uint16_t *at) {
    enum { THIRD = 768, ROW = 48 };
    const int words = mcs == -1 ? 1 : mcs == 0 ? 2 : mcs == 3 || mcs == 5 ? 4 : mcs == 6 || mcs == 8 ? 8 : mcs == 10 ? 12 : 0;
    const unsigned held = words > 2 ? (unsigned)words / 2u : 1u; /* bits a step */
    for (unsigned p = 0; p < (unsigned)words * AR8030_LDPC_N; p++) {
        unsigned third, in;
        if (words == 1) { /* two steps share a sixteenth, and every other column is half a row away */
            const unsigned v = (row_start(p / 24u, 1) + 27u * (p % 24u)) % 96u / 2u, col = (p + (p % 2u ? 0u : 24u)) % ROW;
            third = v / 16u;
            in = (2u + 11u * col + 48u - v % 16u) % 16u * ROW + col;
        } else {
            const unsigned step = p / held;
            const unsigned v = (row_start(step / ROW, 0) + 27u * (step % ROW)) % 96u;
            in = held == 1u ? p % THIRD : (p + 384u + 240u * (held - 1u - p % held)) % THIRD;
            /* 6 bits a step: a 96th of the block does not lie in one third alone. The list's rows tell which sixteenth it is. */
            third = held == 6u ? (6u * v + 15u - (2u + 11u * (in % ROW) + 16u - in / ROW) % 16u) / 16u : v / (16u / held);
        }
        at[third * THIRD + k_in_third[in]] = (uint16_t)p;
    }
    return words;
}

/* The same at 10 and 20 MHz, and 40 is as 20: twice and four times the rows. The start is another, and the list is entered five or fifteen
 * rows further on with every step. MCS -1 has the order MCS 0 has at half the width. */
int ar8030_interleaver_wide(int mhz, int mcs, uint32_t *at) {
    enum { THIRD = 768, ROW = 48 };
    if (mhz != 10 && mhz != 20 && mhz != 40) return 0;
    if (mcs == -1) {
        static uint16_t narrow[2 * AR8030_LDPC_N];
        if (mhz >= 20) return ar8030_interleaver_wide(10, 0, at);
        const int words = ar8030_interleaver(0, narrow);
        for (int i = 0; i < words * AR8030_LDPC_N; i++) at[i] = narrow[i];
        return words;
    }
    const unsigned more = mhz >= 20 ? 2u : 1u, far = more == 2u ? 15u : 5u;
    const unsigned held = mcs == 0 ? 1u : mcs == 3 || mcs == 5 ? 2u : mcs == 6 || mcs == 8 ? 4u : mcs == 10 ? 6u : 0u, words = 4u * more * held;
    static uint8_t next[THIRD][97];
    memset(next, 0, sizeof next);
    /* A step's third goes by its rank among all with the same place in one. At 6 bits a step two may be alike: then the later one is first */
    for (int count = held == 6u; count >= 0; count--) {
        for (unsigned p = 0; p < words * AR8030_LDPC_N; p++) {
            const unsigned row = p / held / ROW, k = p / held % ROW;
            const unsigned v = (34u + 8u * (row / (16u * more)) - row % (16u * more) / (2u * more) + 48u * (row % 2u) + 27u * k) % 96u;
            const unsigned in = (p + 384u + 240u * (held - 1u - p % held) + far * ROW * held * (k + 1u)) % THIRD;
            if (count) next[in][v]++;
            else at[(held == 6u ? --next[in][v] : v * more * held / 8u) * THIRD + k_in_third[in]] = p;
        }
        for (unsigned in = 0; count && in < THIRD; in++) for (unsigned v = 1; v < 96u; v++) next[in][v] = (uint8_t)(next[in][v] + next[in][v - 1u]);
    }
    return (int)words;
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
    const int less = k_code[rate].less;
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
                    /* 16 bits hold it all: |llr| <= 8000 after the first pass, |said| <= 3500 */
                    int16_t t = (int16_t)(in[j][i] - said[r][j][i]);
                    t = t < -4001 ? (int16_t)-4001 : t;
                    t = t > 4000 ? (int16_t)4000 : t;
                    in[j][i] = t;
                    int16_t a = (int16_t)(t ^ (t >> 15)); /* a negative one's is 1 less: saves the DSP an operation */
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
                    int16_t a = (int16_t)(t ^ (t >> 15));
                    int16_t m = (a == least[i]) ? next[i] : least[i];
                    m = (int16_t)(m - (m >> less));
                    int16_t neg = (int16_t)(odd[i] ^ (t >> 15));
                    int16_t msg = (int16_t)(m ^ neg);
                    said[r][j][i] = msg;
                    out[i] = (int16_t)(t + msg); /* within +/- 7500 */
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
