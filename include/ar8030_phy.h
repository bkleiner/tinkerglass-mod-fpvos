/*
 * ar8030_phy.h — AR8030/fpvOS OFDM PHY constants and IEEE 802.16e QC-LDPC
 * (n=2304, z=96, rate 1/2) fixed-point reference decoder.
 *
 * The C11 int16_t layered normalized min-sum implementation here serves both as
 * a bit-exact golden reference for the Sparrow2 CEVA-XC 512-bit VPU kernel and
 * as an ARM64 host fallback during DSP bring-up.
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/ldpc.{h,cpp} and phy.h
 * (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_PHY_H
#define FPVOS_AR8030_PHY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Downlink OFDM geometry */
#define AR8030_RATE_5M_HZ       5600000u
#define AR8030_RATE_10M_HZ      11200000u
#define AR8030_FFT_5M           512u
#define AR8030_CP_5M            32u
#define AR8030_SYM_5M           (AR8030_FFT_5M + AR8030_CP_5M)
#define AR8030_TONES_5M         432u
#define AR8030_FFT_10M          1024u
#define AR8030_CP_10M           64u
#define AR8030_SYM_10M          (AR8030_FFT_10M + AR8030_CP_10M)
#define AR8030_TONES_10M        866u
#define AR8030_DL_SYMBOLS       27u   /* sym 0 ref, 1..2 BPSK hdr, 3..26 = 2x12 data */
#define AR8030_DL_DATA_SYMBOLS  24u
#define AR8030_DL_HDR_SYMBOLS   (AR8030_DL_SYMBOLS - AR8030_DL_DATA_SYMBOLS) /* 3: sym 0..2 */
#define AR8030_DL_PREAMBLE_5M   1010u /* preamble samples before sym 0 at 5.6 MS/s (or 2.8 MS/s in 2.5 MHz) */
#define AR8030_DL_DS0_FROM_ONSET_5M (AR8030_DL_PREAMBLE_5M + AR8030_DL_HDR_SYMBOLS * AR8030_SYM_5M) /* 2642 samples */
#define AR8030_UL_DATA_SYMBOLS  14u
#define AR8030_UL_TONES         216u
#define AR8030_TDD_CYCLE_US     5634u /* 5633.9 us exact */
#define AR8030_UL_OFFSET_US     3298u

/* IEEE 802.16e (WiMAX) rate-1/2 QC-LDPC parameters */
#define AR8030_LDPC_Z           96
#define AR8030_LDPC_ROWS        12
#define AR8030_LDPC_COLS        24
#define AR8030_LDPC_N           (AR8030_LDPC_COLS * AR8030_LDPC_Z) /* 2304 bits */
#define AR8030_LDPC_K           (12 * AR8030_LDPC_Z)               /* 1152 data bits */
#define AR8030_LDPC_CHECKS      (AR8030_LDPC_ROWS * AR8030_LDPC_Z) /* 1152 checks */
#define AR8030_LDPC_MAX_DEGREE  15
#define AR8030_LDPC_MAX_ITERS   12

/*
 * Check parity of a hard-decision 2304-bit codeword against `target` (1152
 * expected check parities, 0 or 1; pass NULL for all-zero unscrambled target).
 * `bits` is one bit per byte (0 or 1), length AR8030_LDPC_N.
 * Returns number of unsatisfied parity checks (0 = valid codeword).
 */
/* The code words' rate: MCS 3 and 6 use 1/2, MCS 5 and 8 use 3/4 (802.16e's matrix B, 1728 data bits, 576 checks), MCS 10 uses 2/3
 * (matrix A, 1536 and 768). */
typedef enum { AR8030_LDPC_R12 = 0, AR8030_LDPC_R34, AR8030_LDPC_R23 } ar8030_ldpc_rate;
int ar8030_ldpc_checks(ar8030_ldpc_rate rate);

/* What lies on top of the code words on air. Both sequences are the same at every rate, in every burst.
 * Signs: x^11 + x^9 + 1 along the carriers (DC counted), one carrier later with each of the 24 data symbols. It turns
 * both bits' signs; the in-phase one is inverted on even symbols. `tones` lists each symbol's carriers (0..431).
 * Data: x^15 + x + 1 over the block's data bits in order. */
void ar8030_tone_signs(const uint16_t *tones, size_t per_symbol, uint8_t *in_phase, uint8_t *quadrature);
void ar8030_data_scrambler(uint8_t *bits, size_t n);
/* How far the last row of a pass leaves each column turned. */
void ar8030_ldpc_turns(ar8030_ldpc_rate rate, int turn[AR8030_LDPC_COLS]);
int ar8030_ldpc_syndrome_at(ar8030_ldpc_rate rate, const uint8_t bits[AR8030_LDPC_N], const uint8_t *target, uint8_t *out_sum);
int ar8030_ldpc_decode_word_at(ar8030_ldpc_rate rate, const int16_t llr_in[AR8030_LDPC_N], const uint8_t *target,
                               int max_iters, uint8_t bits_out[AR8030_LDPC_N], int *flips_out);

#define AR8030_LDPC_MAX_WORDS 12 /* MCS 10 */
/* Where on air a rate's code bits are, for a block of 12 data symbols: at[code bit], counted over the block's code words.
 * Returns how many words those are, 0 for a rate it does not know. MCS 5 has the order of MCS 3. */
int ar8030_interleaver(int mcs, uint16_t *at);

/* The same at rate 1/2 */
int ar8030_ldpc_syndrome(const uint8_t bits[AR8030_LDPC_N],
                         const uint8_t *target,
                         uint8_t *out_sum);

/*
 * Decode a single 2304-bit WiMAX QC-LDPC codeword with layered normalized
 * min-sum (scale factor 0.75, matching fpvDROID and hardware-friendly shifts).
 *
 * `llr_in`: signed soft LLRs (positive = bit 0, negative = bit 1), len 2304.
 * `target`: expected parity for each of the 1152 checks (0 or 1), or NULL for 0.
 * `max_iters`: iteration cap (0 uses AR8030_LDPC_MAX_ITERS).
 * `bits_out`: decoded hard bits (0 or 1 per byte), length 2304.
 * `flips_out`: optional count of bits changed vs hard(llr_in).
 *
 * Returns 0 if all parity checks pass, >0 = remaining failing checks.
 */
int ar8030_ldpc_decode_word(const int16_t llr_in[AR8030_LDPC_N],
                            const uint8_t *target,
                            int max_iters,
                            uint8_t bits_out[AR8030_LDPC_N],
                            int *flips_out);

/*
 * Systematic IEEE 802.16e rate-1/2 encoder for 1152 info bits -> 2304 coded bits
 * (useful for self-tests and uplink / test-vector generation).
 */
void ar8030_ldpc_encode_word(const uint8_t info[AR8030_LDPC_K],
                             uint8_t codeword[AR8030_LDPC_N]);

/* The same code with blocks of `z` (at most 96, turns scaled down) and only its first `n` data bits sent, the rest zero.
 * Writes the 12 * z parity bits. */
void ar8030_ldpc_encode_short(const uint8_t *info, int n, int z, uint8_t *parity);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR8030_PHY_H */
