/*
 * Parts of this file are derived from fpvDROID (https://github.com/apoorv1in/fpvDROID): the places and signs of
 * the pilots, from native/ar8030/phy.cpp.
 * Copyright (C) 2026 apoorv1in and the fpvDROID contributors.
 * Those parts are free software under the GNU General Public License, version 2 or (at your option) any later
 * version, and come WITHOUT ANY WARRANTY. This mod uses them under version 3; see LICENSES/GPL-3.0-only.txt.
 * Changed for this mod since 2026-12-25.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-2.0-or-later
 */
/*
 * fpvos_cp_mrc.h — Per-subcarrier 4-antenna MRC + regularized 4x4 MMSE-IRC weight engine
 *                  and lock-free AP <-> CP (624 MHz Cortex-M7) shared-memory protocol.
 *
 * Pure freestanding C (no libc; uses single-precision float with hardware FPv5-SP on CP
 * and compiles identically on host C11 for unit tests and fade benchmarks).
 *
 * Signal & scaling contract (exact 1:1 match with service/ar8030_burst.c):
 *   - For each antenna a in 0..ants-1, the CEVA-XC DSP produces FFT tone bins Y_a[k]
 *     (shifted by a single burst-wide `up` determined from symbol 0 across active chains).
 *   - Header symbols 0..2 are scaled by LEAD (|LEAD| = 0.5) and smoothed over 11 tones
 *     with raised-cosine weights (sum = 2.0) -> per-antenna channel H_a[k].
 *   - Pre-burst quiet-gap 4x4 covariance R_nn (from OP_MEASURE) + clipping exclusion mask
 *     form the regularized spatial precision matrix Q = (R_nn + lambda * I)^-1 (MMSE-IRC)
 *     or diagonal inverse-noise Q = diag(1 / sigma_a^2) (pure MRC).
 *   - Per-subcarrier weights: W_a[k] = round(beta * (Q * h_k)_a) in Q15 int16.
 *   - CEVA-XC OP_MRC4_COMBINE computes:
 *       Z[k] = sum_a ((Y_a[k] * conj(W_a[k])) >> 15)
 *   - Effective matched-filter power:
 *       power[k] = sum_a ((H_a[k].i * W_a[k].i + H_a[k].q * W_a[k].q) >> 15) >= 0
 *   - Because E[Z[k] | s_k] = (1/c_h) * power[k] * s_k and Var(noise in Z[k]) = (beta/c_h^2) * power[k],
 *     Z[k] is ALREADY the exact SNR-weighted matched-filter equalized spectrum matching
 *     ar8030_burst.c's post-channel-multiply stage (for ants==1, Q=1, beta=1 it is bit-identical).
 *   - During the data symbols the weights stay the header's: the DSP follows the combined signal itself,
 *     ar8030_burst_rest().
 */
#ifndef FPVOS_CP_MRC_H
#define FPVOS_CP_MRC_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_bend.h"
#include "fpvos_burst.h"
#include "fpvos_combine.h"
#include "fpvos_hop.h"

#define FPVOS_CP_MRC_MAGIC        0x4d435046u /* 'FPCM' */
#define FPVOS_CP_MRC_VERSION      2u
#define FPVOS_CP_CLK_MHZ          624u        /* 1248 MHz / 2 via PMU 0x40004114 (stock cp_bllk 0xb8cc) */
#define FPVOS_CP_MRC_MAX_ANTS     4u
#define FPVOS_CP_MRC_MAX_TONES    (4u * FPVOS_BURST_TONES)  /* 1728 */

/* Uncached AP <-> CP control block in CP DTCM (624 MHz Cortex-M7 CP has 440 KiB DTCM). */
#define FPVOS_CP_CTRL_LOCAL       0x20000100u
#define FPVOS_CP_CTRL_GLOBAL      0x70200100u

/* CP request bitmask (written by AP before incrementing req_seq). */
#define FPVOS_CP_REQ_RESET        (1u << 0) /* reset state for new width/session */
#define FPVOS_CP_REQ_HEADER       (1u << 1) /* estimate H[a][k] from Y_head[3][4][tones] + build W_BUF */
#define FPVOS_CP_REQ_IQ_PACK      (1u << 2) /* pack 1 antenna circular DOOR2 ring span -> 8+8-bit IQ88 */

/* Mode flags in req_flags[31:16]. */
#define FPVOS_CP_F_IRC            (1u << 16) /* enable 4x4 regularized MMSE-IRC (else diagonal inverse-noise MRC) */
#define FPVOS_CP_F_NEED_HALF      (1u << 18) /* populate said[1] half-symbol check tones (first burst after width switch) */
#define FPVOS_CP_F_NEED_SAYS      (1u << 19) /* populate said[1] width-change says tones (width switch pending) */
#define FPVOS_CP_F_SKIP_SWAY      (1u << 20) /* skip said[0..2] 96-tone sway bins (sway disabled) */
#define FPVOS_CP_F_HOP_LATER      (1u << 21) /* of a hop's message only the command, the rest once the header is acknowledged: `said_seq` */
#define FPVOS_CP_F_CIR            (1u << 22) /* enable 128-pt float CIR denoiser in header (low/medium SNR) */

/* Bitmask of optional `said_out` tone sets computed by fpvos_cp_mrc_header_ex(). */
#define FPVOS_CP_SAID_SWAY        (1u << 0)
#define FPVOS_CP_SAID_HALF        (1u << 1)
#define FPVOS_CP_SAID_SAYS        (1u << 2)
#define FPVOS_CP_SAID_HOP         (1u << 3) /* said[1]: the control message's command, and all of it if that is a hop */
#define FPVOS_CP_SAID_HOP_LATER   (1u << 4) /* with it: the command only, fpvos_cp_said_hop() does the rest */
#define FPVOS_CP_SAID_ALL         (FPVOS_CP_SAID_SWAY | FPVOS_CP_SAID_HALF | FPVOS_CP_SAID_SAYS | FPVOS_CP_SAID_HOP)

/* Complex int16 matching ar8030_ci16 / CEVA-XC Q15 packing {int16 i, int16 q}. */
typedef struct {
    int16_t i;
    int16_t q;
} fpvos_cp_ci16;

/* Header mark descriptor (mirrors ar8030_burst_tables.mark). */
typedef struct {
    uint16_t at;
    uint8_t  positive;
    uint8_t  pad;
} fpvos_cp_mark;

/*
 * Lock-free AP <-> CP control mailbox in uncached CP DTCM (0x20000100 local / 0x70200100 global).
 * Strict single-writer per field: CP writes magic/ready/ack_seq/w_gen/out_*;
 * AP writes req_* only when req_seq == ack_seq.
 */
struct fpvos_cp_ctrl {
    volatile uint32_t magic;            /* +0x00: FPVOS_CP_MRC_MAGIC */
    volatile uint32_t version;          /* +0x04: FPVOS_CP_MRC_VERSION */
    volatile uint32_t ready;            /* +0x08: 1 once CP main loop is ready */
    volatile uint32_t heartbeat;        /* +0x0c: incremented in CP main loop */
    volatile uint32_t req_seq;          /* +0x10: AP increments after filling req_* */
    volatile uint32_t ack_seq;          /* +0x14: CP sets = req_seq after finishing job */
    volatile uint32_t w_gen;            /* +0x18: CP increments after writing W_BUF */
    volatile uint32_t unused0;          /* +0x1c */

    /* CP timing & health counters (624 MHz DWT cycles) */
    volatile uint32_t header_cnt;       /* +0x20 */
    volatile uint32_t unused1;          /* +0x24 */
    volatile uint32_t last_header_cyc;  /* +0x28 */
    volatile uint32_t max_header_cyc;   /* +0x2c */
    volatile uint32_t unused2;          /* +0x30 */
    volatile uint32_t irc_used_cnt;     /* +0x34: bursts where off-diag IRC was active */
    volatile uint32_t fault_cfsr;       /* +0x38 */
    volatile uint32_t fault_hfsr;       /* +0x3c */

    /* AP -> CP request arguments */
    uint32_t req_flags;                 /* +0x40: FPVOS_CP_REQ_* | FPVOS_CP_F_* */
    uint32_t req_m;                     /* +0x44: 2 (10 MHz) or 4 (20/40 MHz). A row in SHARERAM is 1,728 tones at either, the link's own from FPVOS_BURST_ON(m) on */
    uint32_t req_ants;                  /* +0x48: 1, 2, or 4 */
    uint32_t unused3;                   /* +0x4c */
    uint32_t req_signs_hint;            /* +0x50: last good sym0 sign table (0 or 1) */
    uint32_t req_clip_mask;             /* +0x54: bit a = antenna a clipped -> exclude */
    uint32_t req_air_id;                /* +0x58: air unit XOR id for sym0 table */
    uint32_t req_y_head_addr;           /* +0x5c: SHARERAM addr of Y_head[3][4][row] */
    uint32_t unused4;                   /* +0x60 */
    uint32_t req_w_buf_addr;            /* +0x64: SHARERAM addr of W_BUF */
    uint32_t unused5;                   /* +0x68 */
    uint32_t req_said_addr;             /* +0x6c: SHARERAM addr for output said[3][row] (0=skip) */
    uint32_t req_rates_mask;            /* +0x70: bitmask of allowed rates (0x7f) */
    uint32_t req_lead[3];               /* +0x74..+0x7f: packed Q15 header phase LEAD[0..2] */
    fpvos_comb_cov req_quiet;           /* +0x80: pre-burst 4x4 quiet covariance R_nn */

    /* CP -> AP burst header results (mirrors FPVOS_BURST_AT_NUM fields) */
    int32_t  out_signs;                 /* chosen sym0 table (0 or 1) */
    int32_t  out_slope[2];              /* tone-to-tone phase slope sum */
    int32_t  out_power_sum;             /* sum of effective power[0..tones-1] */
    int32_t  out_along;                 /* sym0 coherence real sum */
    int32_t  out_all;                   /* sym0 coherence L1 sum */
    int32_t  out_rate;                  /* detected rate 1..7 */
    int32_t  out_less;                  /* soft-value border scale factor */
    int32_t  out_shift;                 /* soft-value shift */
    int32_t  out_due;                   /* expected pilot sum / (16 * m) */
    uint32_t out_share_q8[4];           /* per-antenna average combining share (sum ~256) */
    int32_t  out_irc_active;            /* 1 if 4x4 MMSE-IRC off-diag whitening was active */
    volatile uint32_t said_seq;         /* FPVOS_CP_F_HOP_LATER: the header whose hop message is in said[1] in full */

    /* SFO lookahead & pilot telemetry (appended; preserves existing field offsets). */
    int32_t  req_sfo_q32;               /* AP -> CP: Q32 turns/tone/sym (+ when TX clock faster) */
    int32_t  req_sfo_lead;              /* AP -> CP: lookahead symbols for published W_BUF */
    int32_t  out_pil_sum[2];            /* CP -> AP: unshifted joint pilot sum (Re, Im) */
    uint32_t out_pil_sym_d;             /* CP -> AP: data symbol index d of out_pil_sum */
    int32_t  out_sfo_q32;               /* CP -> AP: current refined SFO estimate */

    /* Async sym0 sparse spur scanner & outlier SINR telemetry (appended; preserves offsets). */
    uint32_t out_spur;                  /* CP -> AP: d0 | (d1 << 16) in [13..431], 0 = off */
    uint32_t out_sym0_eo_q8;            /* CP -> AP: sym0 even/odd power ratio in Q8 (sat 0xffff) */
    uint32_t out_bad_tones;             /* CP -> AP: count of downweighted 8-tone groups */

    /* IQ Blackbox 8+8-bit saturating packer job (FPVOS_CP_REQ_IQ_PACK; appended, preserves offsets). */
    uint32_t req_iq_src;                /* SHARERAM base of this antenna's circular DOOR2 ring */
    uint32_t req_iq_ring_words;         /* ring length in 32-bit ci16 samples (e.g. 71680) */
    uint32_t req_iq_scan_start;         /* full-burst start index for uniform per-antenna peak scan */
    uint32_t req_iq_scan_count;         /* full-burst sample count (e.g. 61440) */
    uint32_t req_iq_start;              /* chunk start sample index in [0 .. ring_words - 1] */
    uint32_t req_iq_count;              /* chunk samples to pack (e.g. 30720 -> 61440 B) */
    uint32_t req_iq_dst;                /* SHARERAM destination (e.g. AP_BOUNCE_BASE + 64) */
    uint32_t out_iq_shift;              /* shift used: int8 v -> int16 (v << shift) */
    uint32_t out_iq_peak;               /* max(|I|, |Q|) before shift (16-bit scale) */
    uint32_t out_iq_cyc;                /* DWT cycles spent packing */
};

/*
 * SHARERAM W_BUF layout (64-byte aligned, written by CP + dcache_clean, read by CEVA-XC DDMA_IN):
 *   +0x0000: W[0][row]        (4 * row bytes; 6,912 B for m=4, stride 7,168 B = 0x1C00)
 *   +0x1C00: W[1][tones]
 *   +0x3800: W[2][tones]
 *   +0x5400: W[3][tones]
 *   +0x7000: power_dup[tones] (4 * tones bytes: each tone's int16 power duplicated in lo & hi 16b,
 *                              matching CEVA-XC DMEM POWER layout directly with zero DSP unpack!)
 *   Total: 0x8C00 = 35,840 B (rounded to 0x9000 = 36 KiB from 0x731a4000 on).
 */
#define FPVOS_CP_W_ANT_STRIDE     0x1c00u /* 7,168 B >= 4 * 1,728 = 6,912 B, 64B aligned */
#define FPVOS_CP_W_POWER_OFF      (4u * FPVOS_CP_W_ANT_STRIDE) /* 0x7000 */
#define FPVOS_CP_W_BYTES          0x9000u /* 36 KiB */

/* Private CP DTCM working state (~92 KiB; CP has 440 KiB DTCM). */
struct fpvos_cp_mrc_state {
    uint32_t m;
    uint32_t tones;
    uint32_t ants;
    uint32_t signs;
    uint32_t sure;                      /* the last header was the air unit's, by these signs */
    uint32_t air_id;
    uint32_t valid_tables;
    uint32_t irc_active;
    uint32_t excl_mask;

    /* Regularized 4x4 spatial inverse Q = (R_nn + lambda*I)^-1 (Hermitian: Q[i][j] = conj(Q[j][i])). */
    float    q_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    float    q_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    float    q_max;                     /* max |Q_ij| */
    float    beta;                      /* burst-wide real positive weight scale */
    int32_t  q_q12_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS]; /* Q normalized to [-4096, 4096] */
    int32_t  q_q12_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    uint32_t q_q12_conj[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS]; /* packed {re, -im} for SMLAD/SMLSDX */
    int32_t  bq_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];    /* beta * Q * 2^bq_shift in [-4096, 4096] */
    int32_t  bq_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    uint32_t bq_conj[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];  /* packed {re, -im} for SMLAD/SMLSDX */
    int32_t  bq_shift;                  /* right-shift to recover Q15 W_a[k] from bq * H */
    int32_t  due;                       /* expected pilot sum / (16 * m) */
    int32_t  sfo_q32;                   /* Q32 turns/tone/sym (+ when TX clock faster) */
    int32_t  sfo_lead;                  /* lookahead symbols applied to published W_BUF */
    int32_t  sfo_sym;                   /* symbol index st->h currently reflects */
    int32_t  w_sym;                     /* symbol index w_local currently reflects */
    int32_t  last_pil_sum[2];           /* last unshifted joint pilot sum from follow() */

    /* Sparse sym0 spur scanner hysteresis & per-8-tone-group outlier SINR weights. */
    uint16_t grp_w_q8[FPVOS_CP_MRC_MAX_TONES / 8u]; /* Q8 scale in [32..256], 256 = clean */
    uint16_t spur_cand[2];
    uint16_t spur_active[2];
    uint8_t  spur_hits;
    uint8_t  spur_miss;
    uint16_t bad_grps;
    uint32_t sym0_eo_q8;

    /* Per-antenna, per-subcarrier complex channel estimate H_a[k] (matching ar8030_burst.c scale). */
    fpvos_cp_ci16 h[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 h_dc[FPVOS_CP_MRC_MAX_ANTS]; /* denoised DC (q=0) channel estimate per antenna */
    uint32_t w_dc[FPVOS_CP_MRC_MAX_ANTS];      /* packed Q15 DC (q=0) combining weight (slope-invariant) */
    uint8_t  cir_enable;                       /* 1: run 128-pt float CIR denoiser in header (default 1) */
    uint8_t  cir_pad[3];

    /* DTCM .bss CIR denoiser tables (populated at boot in fpvos_cp_mrc_init_tables(); zero .rodata/.data). */
    float    cir_cos[128];
    float    cir_sin[128];
    uint8_t  cir_bitrev[128];
    float    cir_herm[19][4];
    float    cir_tukey[128];

    /* Cached burst geometry tables (regenerated only when m or air_id changes). */
    int8_t   sym0[2][FPVOS_CP_MRC_MAX_TONES];
    uint32_t n_marks;
    fpvos_cp_mark marks[56];

    /* Scratch buffers kept in CP DTCM .bss (440 KiB) so stack usage stays < 2 KiB and
     * all 1,728-tone inner loops run at 0-wait-state DTCM speed with zero SHARERAM thrashing. */
    fpvos_cp_ci16 w_local[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_head[3][FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_first[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_h0[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_sum[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_said[3][FPVOS_CP_MRC_MAX_TONES];
};

/* ---- Freestanding scalar & ARMv7E-M SIMD DSP helpers ---- */

static inline uint32_t fpvos_cp_pack(int16_t lo, int16_t hi) {
    return ((uint32_t)(uint16_t)lo) | ((uint32_t)(uint16_t)hi << 16);
}

static inline uint32_t fpvos_cp_ci_u(fpvos_cp_ci16 c) {
    return fpvos_cp_pack(c.i, c.q);
}

static inline fpvos_cp_ci16 fpvos_cp_half_word(uint32_t w) {
    fpvos_cp_ci16 c;
    c.i = (int16_t)(w & 0xffffu);
    c.q = (int16_t)(w >> 16);
    return c;
}

#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
static inline int16_t fpvos_cp_sat16(int32_t v) {
    int32_t r;
    __asm__("ssat %0, #16, %1" : "=r"(r) : "r"(v));
    return (int16_t)r;
}
static inline int32_t fpvos_cp_smuad(uint32_t a, uint32_t b) {
    int32_t r;
    __asm__("smuad %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
static inline int32_t fpvos_cp_smlad(uint32_t a, uint32_t b, int32_t acc) {
    int32_t r;
    __asm__("smlad %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(acc));
    return r;
}
static inline int32_t fpvos_cp_smusdx(uint32_t a, uint32_t b) {
    int32_t r;
    __asm__("smusdx %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
static inline int32_t fpvos_cp_smlsdx(uint32_t a, uint32_t b, int32_t acc) {
    int32_t r;
    __asm__("smlsdx %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(acc));
    return r;
}
static inline uint32_t fpvos_cp_pkhbt(int32_t lo, int32_t hi) {
    uint32_t r;
    __asm__("pkhbt %0, %1, %2, lsl #16" : "=r"(r) : "r"(lo), "r"(hi));
    return r;
}
static inline uint32_t fpvos_cp_qadd16(uint32_t a, uint32_t b) {
    uint32_t r;
    __asm__("qadd16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
static inline uint32_t fpvos_cp_qsub16(uint32_t a, uint32_t b) {
    uint32_t r;
    __asm__("qsub16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
static inline uint32_t fpvos_cp_shadd16(uint32_t a, uint32_t b) {
    uint32_t r;
    __asm__("shadd16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
#else
static inline int16_t fpvos_cp_sat16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}
static inline int32_t fpvos_cp_smuad(uint32_t a, uint32_t b) {
    int32_t ai = (int16_t)(a & 0xffffu), aq = (int16_t)(a >> 16);
    int32_t bi = (int16_t)(b & 0xffffu), bq = (int16_t)(b >> 16);
    return ai * bi + aq * bq;
}
static inline int32_t fpvos_cp_smlad(uint32_t a, uint32_t b, int32_t acc) {
    return acc + fpvos_cp_smuad(a, b);
}
static inline int32_t fpvos_cp_smusdx(uint32_t a, uint32_t b) {
    int32_t ai = (int16_t)(a & 0xffffu), aq = (int16_t)(a >> 16);
    int32_t bi = (int16_t)(b & 0xffffu), bq = (int16_t)(b >> 16);
    return ai * bq - aq * bi;
}
static inline int32_t fpvos_cp_smlsdx(uint32_t a, uint32_t b, int32_t acc) {
    return acc + fpvos_cp_smusdx(a, b);
}
static inline uint32_t fpvos_cp_pkhbt(int32_t lo, int32_t hi) {
    return ((uint32_t)(uint16_t)lo) | ((uint32_t)(uint16_t)hi << 16);
}
static inline uint32_t fpvos_cp_qadd16(uint32_t a, uint32_t b) {
    int32_t ri = (int16_t)(a & 0xffffu) + (int16_t)(b & 0xffffu);
    int32_t rq = (int16_t)(a >> 16) + (int16_t)(b >> 16);
    return fpvos_cp_pack(fpvos_cp_sat16(ri), fpvos_cp_sat16(rq));
}
static inline uint32_t fpvos_cp_qsub16(uint32_t a, uint32_t b) {
    int32_t ri = (int16_t)(a & 0xffffu) - (int16_t)(b & 0xffffu);
    int32_t rq = (int16_t)(a >> 16) - (int16_t)(b >> 16);
    return fpvos_cp_pack(fpvos_cp_sat16(ri), fpvos_cp_sat16(rq));
}
static inline uint32_t fpvos_cp_shadd16(uint32_t a, uint32_t b) {
    int32_t ri = ((int32_t)(int16_t)(a & 0xffffu) + (int32_t)(int16_t)(b & 0xffffu)) >> 1;
    int32_t rq = ((int32_t)(int16_t)(a >> 16) + (int32_t)(int16_t)(b >> 16)) >> 1;
    return fpvos_cp_pack((int16_t)ri, (int16_t)rq);
}
#endif

/* Packed complex conjugate multiply: (a * conj(b)) >> 15 in 5 cycles on Cortex-M7. */
static inline uint32_t fpvos_cp_mulc16_u(uint32_t a, uint32_t b) {
    const int32_t re = fpvos_cp_smuad(a, b) >> 15;
    const int32_t im = fpvos_cp_smusdx(b, a) >> 15;
    return fpvos_cp_pkhbt(re, im);
}

static inline fpvos_cp_ci16 fpvos_cp_mulc16(fpvos_cp_ci16 a, fpvos_cp_ci16 b) {
    return fpvos_cp_half_word(fpvos_cp_mulc16_u(fpvos_cp_ci_u(a), fpvos_cp_ci_u(b)));
}

static inline float fpvos_cp_fabsf(float x) { return x < 0.0f ? -x : x; }

static inline float fpvos_cp_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
#if defined(__arm__) && defined(__ARM_FP) && (__ARM_FP & 0x4)
    float r;
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
#else
    /* Fast IEEE-754 seed + 3 Newton-Raphson iterations (~24-bit precision, zero libm). */
    union { float f; uint32_t u; } u = { x };
    u.u = 0x1fbd1df5u + (u.u >> 1);
    float y = u.f;
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return y;
#endif
}

static inline int16_t fpvos_cp_round_i16(float x) {
#if defined(__arm__) && defined(__ARM_FP) && (__ARM_FP & 0x4)
    float tmp;
    int32_t v;
    __asm__("vcvtr.s32.f32 %0, %1" : "=t"(tmp) : "t"(x));
    __asm__("vmov %0, %1" : "=r"(v) : "t"(tmp));
    return fpvos_cp_sat16(v);
#else
    int32_t v = (int32_t)(x >= 0.0f ? (x + 0.5f) : (x - 0.5f));
    return fpvos_cp_sat16(v);
#endif
}

/* ---- Wide-link symbol 0 & rate-mark tables (freestanding, mirrors ar8030_rx_wide.c) ---- */

static inline void fpvos_cp_mrc_reset_spur(struct fpvos_cp_mrc_state *st) {
    for (uint32_t g = 0u; g < (FPVOS_CP_MRC_MAX_TONES / 8u); g++) st->grp_w_q8[g] = 256u;
    st->spur_cand[0] = st->spur_cand[1] = 0u;
    st->spur_active[0] = st->spur_active[1] = 0u;
    st->spur_hits = st->spur_miss = 0u;
    st->bad_grps = 0u;
    st->sym0_eo_q8 = 0u;
}

static inline void fpvos_cp_mrc_init_cir_tables(struct fpvos_cp_mrc_state *st) {
    /* 1. 128-entry full-circle float twiddle table [0, 2*pi) generated via fpvos_turn(). */
    const float inv_q30 = 1.0f / 1073741824.0f;
    for (uint32_t i = 0u; i < 64u; i++) {
        int32_t c, s;
        fpvos_turn(i << 25, &c, &s);
        const float cf = (float)c * inv_q30;
        const float sf = (float)s * inv_q30;
        st->cir_cos[i]       =  cf;
        st->cir_sin[i]       =  sf;
        st->cir_cos[i + 64u] = -cf;
        st->cir_sin[i + 64u] = -sf;
    }

    /* 2. 7-bit binary bit-reversal table for 128-pt radix-2 + 3x radix-4 DIT FFT. */
    for (uint32_t n = 0u; n < 128u; n++) {
        uint32_t x = n, r = 0u;
        for (uint32_t b = 0u; b < 7u; b++) {
            r = (r << 1) | (x & 1u);
            x >>= 1;
        }
        st->cir_bitrev[n] = (uint8_t)r;
    }

    /* 3. 19x4 C1 cubic Hermite basis weights across guard bins q = +55..+73 (L = 20).
     *    p(u) = h00*H[54] + h10*(L*m0) + h01*H[-54] + h11*(L*m1)
     *    with m0 = 0.5*(H[54]-H[53]), m1 = 0.5*(H[-53]-H[-54]) -> 0.5*L = 10.0f. */
    for (uint32_t g = 0u; g < 19u; g++) {
        const float u  = (float)(g + 1u) * 0.05f;
        const float u2 = u * u;
        const float u3 = u2 * u;
        const float h00 =  2.0f * u3 - 3.0f * u2 + 1.0f;
        const float h10 =  u3 - 2.0f * u2 + u;
        const float h01 = -2.0f * u3 + 3.0f * u2;
        const float h11 =  u3 - u2;
        const float c0  = 10.0f * h10;
        const float c1  = 10.0f * h11;
        st->cir_herm[g][0] = h00 + c0; /* H[+54] */
        st->cir_herm[g][1] = -c0;      /* H[+53] */
        st->cir_herm[g][2] = h01 - c1; /* H[-54] */
        st->cir_herm[g][3] = c1;       /* H[-53] */
    }

    /* 4. Smooth Tukey window over [-28..+40] with 8-tap raised-cosine tapers [-28..-21] & [+33..+40].
     *    Flat 1.0f on [-20..+32], 0.0f outside [-28..+40]; noise tail measured on [44..83]. */
    for (uint32_t n = 0u; n < 128u; n++) {
        const int32_t k = (n < 64u) ? (int32_t)n : ((int32_t)n - 128);
        if (k < -28 || k > 40) {
            st->cir_tukey[n] = 0.0f;
        } else if (k <= -21) {
            const float t = (float)(k + 29) * (1.0f / 9.0f);
            int32_t c, s;
            fpvos_turn((uint32_t)(t * 2147483648.0f), &c, &s);
            st->cir_tukey[n] = 0.5f * (1.0f - (float)c * inv_q30);
        } else if (k >= 33) {
            const float t = (float)(41 - k) * (1.0f / 9.0f);
            int32_t c, s;
            fpvos_turn((uint32_t)(t * 2147483648.0f), &c, &s);
            st->cir_tukey[n] = 0.5f * (1.0f - (float)c * inv_q30);
        } else {
            st->cir_tukey[n] = 1.0f;
        }
    }
}

static inline void fpvos_cp_mrc_init_tables(struct fpvos_cp_mrc_state *st, uint32_t m, uint32_t air_id,
                                            const fpvos_cp_mark *marks, uint32_t n_marks) {
    if (m != 1u && m != 2u && m != 4u) return;
    st->m = m;
    st->tones = m * FPVOS_BURST_TONES;
    st->air_id = air_id & 0xffu;
    st->sfo_q32 = 0;
    st->sfo_lead = 0;
    st->sfo_sym = 1;
    st->w_sym = 1;
    st->cir_enable = 1u;
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        st->h_dc[a].i = 0;
        st->h_dc[a].q = 0;
    }
    fpvos_cp_mrc_init_cir_tables(st);
    fpvos_cp_mrc_reset_spur(st);

    /* Symbol 0 reference signs (both paired air_id and unpaired id=0). */
    uint8_t u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD];
    fpvos_burst_seq(u, v);
    for (uint32_t w = 0u; w < 2u; w++) {
        int id = (w == 0u) ? (int)(air_id & 0xffu) : 0;
        for (uint32_t i = 0u; i < st->tones; i++) {
            st->sym0[w][i] = (int8_t)fpvos_burst_sym0(u, v, (int)m, id, (int)i);
        }
    }

    if (marks && n_marks <= 56u) {
        st->n_marks = n_marks;
        for (uint32_t i = 0u; i < n_marks; i++) st->marks[i] = marks[i];
    }
    st->valid_tables = 1u;
}

/* Built-in wide-link initializer (m = 2 for 10 MHz, m = 4 for 20/40 MHz) using exact ar8030_rx_wide.c marks. */
static inline void fpvos_cp_mrc_init_wide(struct fpvos_cp_mrc_state *st, uint32_t m, uint32_t air_id) {
    static const struct { int16_t tone; uint8_t pos; } k_marks_10m[27] = {
        { -391, 117 }, { -371, 10 }, { -349, 10 }, { -243, 117 }, { -184, 64 }, { -158, 117 }, { -155, 51 },
        { -112, 32 }, { -84, 60 }, { -60, 117 }, { 59, 76 }, { 73, 32 }, { 85, 60 }, { 164, 10 }, { 172, 60 },
        { 210, 10 }, { 284, 63 }, { 289, 117 }, { 299, 60 }, { 300, 76 }, { 309, 95 }, { 335, 76 }, { 355, 117 },
        { 363, 63 }, { 369, 64 }, { 381, 10 }, { 400, 32 },
    };
    static const struct { int16_t tone; uint8_t pos; } k_marks_20m[56] = {
        { 16, 10 }, { 42, 51 }, { 55, 117 }, { 57, 117 }, { 63, 76 }, { 84, 51 }, { 117, 10 }, { 119, 10 },
        { 132, 117 }, { 172, 117 }, { 189, 10 }, { 190, 51 }, { 248, 32 }, { 254, 117 }, { 264, 32 }, { 275, 76 },
        { 282, 67 }, { 317, 10 }, { 318, 95 }, { 321, 67 }, { 343, 117 }, { 382, 63 }, { 464, 60 }, { 474, 51 },
        { 475, 10 }, { 484, 117 }, { 505, 67 }, { 536, 10 }, { 556, 63 }, { 561, 63 }, { 565, 10 }, { 581, 10 },
        { 600, 63 }, { 605, 32 }, { 614, 64 }, { 618, 10 }, { 626, 10 }, { 637, 117 }, { 640, 63 }, { 641, 117 },
        { 652, 10 }, { 685, 64 }, { 688, 10 }, { 693, 95 }, { 697, 67 }, { 698, 32 }, { 708, 95 }, { 711, 10 },
        { 741, 60 }, { 787, 76 }, { 794, 67 }, { 813, 51 }, { 819, 117 }, { 828, 64 }, { 832, 67 }, { 841, 95 },
    };
    fpvos_cp_mark mk[56];
    uint32_t nm = 0u;
    if (m == 2u) {
        nm = 27u;
        for (uint32_t i = 0u; i < nm; i++) {
            int32_t t = k_marks_10m[i].tone;
            mk[i].at = (uint16_t)(t + 432 - (t > 0 ? 1 : 0));
            mk[i].positive = k_marks_10m[i].pos;
            mk[i].pad = 0u;
        }
    } else if (m == 4u) {
        nm = 56u;
        for (uint32_t i = 0u; i < nm; i++) {
            int32_t t = k_marks_20m[i].tone;
            mk[i].at = (uint16_t)(t + 864 - (t > 0 ? 1 : 0));
            mk[i].positive = k_marks_20m[i].pos;
            mk[i].pad = 0u;
        }
    }
    fpvos_cp_mrc_init_tables(st, m, air_id, mk, nm);
}

/* ---- Exact 4x4 Hermitian Cholesky & Regularized MMSE-IRC Spatial Precision Matrix ---- */

/*
 * Build regularized 4x4 spatial inverse Q = (R_nn + lambda*I)^-1 from pre-burst quiet covariance.
 * - Excludes antennas in `clip_mask` (row/col zeroed in Q -> guaranteed zero weight).
 * - If `irc_en == 0` or off-diagonal correlation is weak (< 0.12), uses clean diagonal inverse-noise
 *   Q = diag(1 / sigma_a^2) (exact inverse-noise MRC).
 * - Otherwise computes exact 4x4 Hermitian Cholesky L L^H = R_reg and solves L L^H Q = I.
 * Returns 1 if full off-diagonal MMSE-IRC is active, 0 if diagonal MRC was used.
 */
static inline uint32_t fpvos_cp_build_precision(const fpvos_comb_cov *quiet, uint32_t ants,
                                                uint32_t clip_mask, int irc_en,
                                                float q_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS],
                                                float q_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS]) {
    if (ants > FPVOS_CP_MRC_MAX_ANTS) ants = FPVOS_CP_MRC_MAX_ANTS;
    for (uint32_t i = 0u; i < FPVOS_CP_MRC_MAX_ANTS; i++) {
        for (uint32_t j = 0u; j < FPVOS_CP_MRC_MAX_ANTS; j++) {
            q_re[i][j] = 0.0f;
            q_im[i][j] = 0.0f;
        }
    }
    if (!quiet || ants == 0u) {
        for (uint32_t i = 0u; i < ants; i++) {
            if (!(clip_mask & (1u << i))) q_re[i][i] = 1.0f;
        }
        return 0u;
    }

    /* Safety guard: never exclude every antenna. */
    uint32_t active_mask = ((1u << ants) - 1u) & ~clip_mask;
    if (active_mask == 0u) active_mask = (1u << ants) - 1u;

    float r_re[4][4], r_im[4][4];
    float max_d = 0.0f;
    for (uint32_t i = 0u; i < 4u; i++) {
        for (uint32_t j = 0u; j < 4u; j++) { r_re[i][j] = 0.0f; r_im[i][j] = 0.0f; }
    }
    for (uint32_t i = 0u; i < ants; i++) {
        if (!(active_mask & (1u << i))) continue;
        float d = (float)(quiet->p[i] > FPVOS_COMB_FLOOR ? quiet->p[i] : FPVOS_COMB_FLOOR);
        r_re[i][i] = d;
        if (d > max_d) max_d = d;
    }
    if (max_d <= 0.0f) {
        for (uint32_t i = 0u; i < ants; i++) {
            if (active_mask & (1u << i)) q_re[i][i] = 1.0f;
        }
        return 0u;
    }

    /* Normalize R_nn by max_d so all entries are O(1). */
    const float inv_max = 1.0f / max_d;
    for (uint32_t i = 0u; i < ants; i++) {
        if (active_mask & (1u << i)) {
            r_re[i][i] *= inv_max;
            if (r_re[i][i] < 0.02f) r_re[i][i] = 0.02f; /* prevent extreme single-chain boost */
        }
    }

    float max_rho2 = 0.0f;
    for (uint32_t i = 0u, k = 0u; i < ants; i++) {
        for (uint32_t j = i + 1u; j < ants; j++, k++) {
            if (!(active_mask & (1u << i)) || !(active_mask & (1u << j))) continue;
            float xr = (float)quiet->x[k][0] * inv_max;
            float xi = (float)quiet->x[k][1] * inv_max;
            /* Clamp cross-term magnitude strictly below Cauchy-Schwarz bound sqrt(r_ii * r_jj). */
            float mag2 = xr * xr + xi * xi;
            float bound2 = r_re[i][i] * r_re[j][j];
            if (bound2 > 1e-12f) {
                float rho2 = mag2 / bound2;
                if (rho2 > max_rho2) max_rho2 = rho2;
                if (rho2 > 0.999f) {
                    float sc = fpvos_cp_sqrtf(0.999f / rho2);
                    xr *= sc;
                    xi *= sc;
                }
            }
            /* Note: fpvos_comb_cov stores x[k] = E[x_i * conj(x_j)] = R_{ij}. */
            r_re[i][j] = xr;  r_im[i][j] = xi;
            r_re[j][i] = xr;  r_im[j][i] = -xi;
        }
    }

    /* If IRC disabled, single antenna, or negligible spatial correlation (rho < 0.12), use diagonal MRC. */
    if (!irc_en || ants < 2u || max_rho2 < 0.0144f) {
        for (uint32_t i = 0u; i < ants; i++) {
            if (active_mask & (1u << i)) q_re[i][i] = 1.0f / r_re[i][i];
        }
        return 0u;
    }

    /* Diagonal loading (regularized MMSE-IRC): R_reg = R_nn + lambda * I.
     * Small loading (0.5% of strongest noise variance) preserves >25 dB interferer nulling
     * while guaranteeing positive-definiteness even under rank-1 interference. */
    const float diag_load = 0.005f;
    for (uint32_t i = 0u; i < ants; i++) {
        if (active_mask & (1u << i)) r_re[i][i] += diag_load;
        else                         r_re[i][i] = 1.0f; /* identity dummy on excluded chain */
    }

    /* Hermitian Cholesky: R_reg = L * L^H (lower triangular L, real positive diagonal). */
    float l_re[4][4], l_im[4][4];
    for (uint32_t i = 0u; i < 4u; i++) {
        for (uint32_t j = 0u; j < 4u; j++) { l_re[i][j] = 0.0f; l_im[i][j] = 0.0f; }
    }
    for (uint32_t i = 0u; i < ants; i++) {
        for (uint32_t j = 0u; j <= i; j++) {
            float sr = r_re[i][j];
            float si = r_im[i][j];
            for (uint32_t p = 0u; p < j; p++) {
                /* -= L[i][p] * conj(L[j][p]) */
                sr -= l_re[i][p] * l_re[j][p] + l_im[i][p] * l_im[j][p];
                si -= l_im[i][p] * l_re[j][p] - l_re[i][p] * l_im[j][p];
            }
            if (i == j) {
                if (sr <= 1e-6f) {
                    /* Numerically singular -> fall back cleanly to diagonal inverse-noise MRC. */
                    for (uint32_t a = 0u; a < ants; a++) {
                        if (active_mask & (1u << a)) q_re[a][a] = 1.0f / r_re[a][a];
                    }
                    return 0u;
                }
                l_re[i][i] = fpvos_cp_sqrtf(sr);
                l_im[i][i] = 0.0f;
            } else {
                float inv_d = 1.0f / l_re[j][j];
                l_re[i][j] = sr * inv_d;
                l_im[i][j] = si * inv_d;
            }
        }
    }

    /* Solve L * L^H * q_col = e_c for each active column c. */
    for (uint32_t c = 0u; c < ants; c++) {
        if (!(active_mask & (1u << c))) continue;
        float yr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        float yi[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        /* Forward solve: L * y = e_c */
        for (uint32_t i = c; i < ants; i++) {
            float sr = (i == c) ? 1.0f : 0.0f;
            float si = 0.0f;
            for (uint32_t p = c; p < i; p++) {
                sr -= l_re[i][p] * yr[p] - l_im[i][p] * yi[p];
                si -= l_re[i][p] * yi[p] + l_im[i][p] * yr[p];
            }
            float inv_d = 1.0f / l_re[i][i];
            yr[i] = sr * inv_d;
            yi[i] = si * inv_d;
        }
        /* Backward solve: L^H * x = y */
        float xr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        float xi[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        for (int i = (int)ants - 1; i >= 0; i--) {
            float sr = yr[i];
            float si = yi[i];
            for (uint32_t p = (uint32_t)i + 1u; p < ants; p++) {
                /* (L^H)[i][p] = conj(L[p][i]) */
                sr -= l_re[p][i] * xr[p] + l_im[p][i] * xi[p];
                si -= l_re[p][i] * xi[p] - l_im[p][i] * xr[p];
            }
            float inv_d = 1.0f / l_re[i][i];
            xr[i] = sr * inv_d;
            xi[i] = si * inv_d;
        }
        for (uint32_t i = 0u; i < ants; i++) {
            if (active_mask & (1u << i)) {
                q_re[i][c] = xr[i];
                q_im[i][c] = xi[i];
            }
        }
    }
    return 1u;
}

/* ---- 11-tone raised-cosine smoother (sum = 2.0, exact match to ar8030_burst.c) ---- */

static inline void fpvos_cp_smooth11_point(const fpvos_cp_ci16 *x, fpvos_cp_ci16 *y, uint32_t n, uint32_t t) {
    static const int16_t w[6] = { 10922, 10191, 8192, 5461, 2731, 732 };
    int32_t sr = ((int32_t)x[t].i * w[0]) >> 15;
    int32_t sq = ((int32_t)x[t].q * w[0]) >> 15;
    for (uint32_t i = 1u; i < 6u; i++) {
        uint32_t lo = (t >= i) ? (t - i) : (i - t);
        uint32_t hi = (t + i < n) ? (t + i) : (2u * n - 2u - t - i);
        sr += (((int32_t)x[lo].i + (int32_t)x[hi].i) * w[i]) >> 15;
        sq += (((int32_t)x[lo].q + (int32_t)x[hi].q) * w[i]) >> 15;
    }
    y[t].i = fpvos_cp_sat16(sr);
    y[t].q = fpvos_cp_sat16(sq);
}

/* Step-4 11-tone raised-cosine smoother + 2-level 1-cycle SHADD16 linear interpolation.
 * An 11-tone raised cosine has cutoff f_s / 11, so sampling every 4 tones (f_s / 4) is still
 * 2.75x above Nyquist with <0.05 dB error even across 18-sample multipath delay spread! */
static inline void fpvos_cp_smooth11_step4(const fpvos_cp_ci16 *x, fpvos_cp_ci16 *y, uint32_t n, int fill_all) {
    if (n < 32u || (n & 3u)) {
        for (uint32_t t = 0u; t < n; t++) fpvos_cp_smooth11_point(x, y, n, t);
        return;
    }
    fpvos_cp_smooth11_point(x, y, n, 0u);
    fpvos_cp_smooth11_point(x, y, n, 4u);
    for (uint32_t t = 8u; t + 5u < n; t += 4u) {
        int32_t sr = ((int32_t)x[t].i * 10922) >> 15;
        int32_t sq = ((int32_t)x[t].q * 10922) >> 15;
        sr += (((int32_t)x[t - 1u].i + (int32_t)x[t + 1u].i) * 10191) >> 15;
        sq += (((int32_t)x[t - 1u].q + (int32_t)x[t + 1u].q) * 10191) >> 15;
        sr += ((int32_t)x[t - 2u].i + (int32_t)x[t + 2u].i) >> 2;
        sq += ((int32_t)x[t - 2u].q + (int32_t)x[t + 2u].q) >> 2;
        sr += (((int32_t)x[t - 3u].i + (int32_t)x[t + 3u].i) * 5461) >> 15;
        sq += (((int32_t)x[t - 3u].q + (int32_t)x[t + 3u].q) * 5461) >> 15;
        sr += (((int32_t)x[t - 4u].i + (int32_t)x[t + 4u].i) * 2731) >> 15;
        sq += (((int32_t)x[t - 4u].q + (int32_t)x[t + 4u].q) * 2731) >> 15;
        sr += (((int32_t)x[t - 5u].i + (int32_t)x[t + 5u].i) * 732) >> 15;
        sq += (((int32_t)x[t - 5u].q + (int32_t)x[t + 5u].q) * 732) >> 15;
        y[t].i = fpvos_cp_sat16(sr);
        y[t].q = fpvos_cp_sat16(sq);
    }
    fpvos_cp_smooth11_point(x, y, n, n - 4u);
    if (fill_all) {
        uint32_t *yu = (uint32_t *)(void *)y;
        for (uint32_t t = 0u; t + 4u < n; t += 4u) {
            const uint32_t a = yu[t], b = yu[t + 4u];
            const uint32_t m = fpvos_cp_shadd16(a, b);
            yu[t + 2u] = m;
            yu[t + 1u] = fpvos_cp_shadd16(a, m);
            yu[t + 3u] = fpvos_cp_shadd16(m, b);
        }
        const uint32_t last = yu[n - 4u];
        yu[n - 3u] = last;
        yu[n - 2u] = last;
        yu[n - 1u] = last;
    }
}

/* Step-4 11-tone smoother specialized for sym0 `first` (half of tones are identically 0,
 * flipping parity at DC `n/2`): 100% bit-exact at every anchor t = 0, 4, 8, ... with 1/4 the work! */
static inline void fpvos_cp_smooth11_sym0_step4(const fpvos_cp_ci16 *x, fpvos_cp_ci16 *y, uint32_t n) {
    const uint32_t half = n >> 1;
    if (n < 32u || (n & 3u)) {
        fpvos_cp_smooth11_step4(x, y, n, 0);
        return;
    }
    fpvos_cp_smooth11_point(x, y, n, 0u);
    fpvos_cp_smooth11_point(x, y, n, 4u);
    for (uint32_t t = 8u; t < half - 4u; t += 4u) {
        int32_t sr = ((int32_t)x[t].i * 10922) >> 15;
        int32_t sq = ((int32_t)x[t].q * 10922) >> 15;
        sr += ((int32_t)x[t - 2u].i + (int32_t)x[t + 2u].i) >> 2;
        sq += ((int32_t)x[t - 2u].q + (int32_t)x[t + 2u].q) >> 2;
        sr += (((int32_t)x[t - 4u].i + (int32_t)x[t + 4u].i) * 2731) >> 15;
        sq += (((int32_t)x[t - 4u].q + (int32_t)x[t + 4u].q) * 2731) >> 15;
        y[t].i = fpvos_cp_sat16(sr);
        y[t].q = fpvos_cp_sat16(sq);
    }
    for (uint32_t t = half - 4u; t <= half + 4u; t += 4u) {
        fpvos_cp_smooth11_point(x, y, n, t);
    }
    for (uint32_t t = half + 8u; t + 5u < n; t += 4u) {
        int32_t sr = (((int32_t)x[t - 1u].i + (int32_t)x[t + 1u].i) * 10191) >> 15;
        int32_t sq = (((int32_t)x[t - 1u].q + (int32_t)x[t + 1u].q) * 10191) >> 15;
        sr += (((int32_t)x[t - 3u].i + (int32_t)x[t + 3u].i) * 5461) >> 15;
        sq += (((int32_t)x[t - 3u].q + (int32_t)x[t + 3u].q) * 5461) >> 15;
        sr += (((int32_t)x[t - 5u].i + (int32_t)x[t + 5u].i) * 732) >> 15;
        sq += (((int32_t)x[t - 5u].q + (int32_t)x[t + 5u].q) * 732) >> 15;
        y[t].i = fpvos_cp_sat16(sr);
        y[t].q = fpvos_cp_sat16(sq);
    }
    fpvos_cp_smooth11_point(x, y, n, n - 4u);
}

/* At the band's ends one neighbour is missing. The one inside taken twice pulls the channel its way by half a step, 11 degrees with the window's 1.4 a
 * tone, which 64-QAM does not take: a line through the last three instead, its value at the last. */
static inline uint32_t fpvos_cp_smooth3_end(uint32_t x0, uint32_t x1, uint32_t x2) {
    const fpvos_cp_ci16 a = fpvos_cp_half_word(x0), b = fpvos_cp_half_word(x1), c = fpvos_cp_half_word(x2);
    return fpvos_cp_pack(fpvos_cp_sat16((5 * (int32_t)a.i + 2 * (int32_t)b.i - c.i) * 5461 >> 15), fpvos_cp_sat16((5 * (int32_t)a.q + 2 * (int32_t)b.q - c.q) * 5461 >> 15));
}

/* Step-8/16 3-tap raised-cosine smoother over active sym0 tones (0, stp, ... below DC; half+1, half+1+stp, ... above DC).
 * Uses hardware 1-cycle SHADD16 to compute the exact [0.25, 0.50, 0.25] Hann raised-cosine filter in 2 cycles/anchor!
 *   scale_53 == 0: amplitude 1.0  (exact match to smooth11 on sym0 `first`)
 *   scale_53 == 1: amplitude 5/3  (exact 2.5*Y amplitude match to smooth11 on first+sym1+sym2)
 * Stores smoothed anchors at y[0], y[stp], y[2*stp], ..., y[n-stp] (108 anchors across 10/20/40 MHz). */
static inline void fpvos_cp_smooth3_active_step(const fpvos_cp_ci16 *x, fpvos_cp_ci16 *y, uint32_t n,
                                                uint32_t stp, int scale_53) {
    const uint32_t half = n >> 1;
    const uint32_t *xu = (const uint32_t *)(const void *)x;
    uint32_t *yu = (uint32_t *)(void *)y;
    for (uint32_t t = 0u; t < half; t += stp) {
        const uint32_t xm = (t >= stp) ? xu[t - stp] : xu[stp];
        const uint32_t xc = xu[t];
        const uint32_t xp = (t + stp < half) ? xu[t + stp] : xu[half + 1u];
        uint32_t v = t ? fpvos_cp_shadd16(xc, fpvos_cp_shadd16(xm, xp)) : fpvos_cp_smooth3_end(xc, xp, xu[2u * stp]);
        if (scale_53) {
            const int16_t vi = fpvos_cp_sat16(((int32_t)(int16_t)(v & 0xffffu) * 27307) >> 14);
            const int16_t vq = fpvos_cp_sat16(((int32_t)(int16_t)(v >> 16) * 27307) >> 14);
            v = fpvos_cp_pkhbt(vi, vq);
        }
        yu[t] = v;
    }
    for (uint32_t t = half; t < n; t += stp) {
        const uint32_t c  = t + 1u;
        const uint32_t xm = (c >= half + stp + 1u) ? xu[c - stp] : xu[half - stp];
        const uint32_t xc = xu[c];
        const uint32_t xp = (c + stp < n) ? xu[c + stp] : xu[c];
        uint32_t v = c + stp < n ? fpvos_cp_shadd16(xc, fpvos_cp_shadd16(xm, xp)) : fpvos_cp_smooth3_end(xc, xm, xu[c - 2u * stp]);
        if (scale_53) {
            const int16_t vi = fpvos_cp_sat16(((int32_t)(int16_t)(v & 0xffffu) * 27307) >> 14);
            const int16_t vq = fpvos_cp_sat16(((int32_t)(int16_t)(v >> 16) * 27307) >> 14);
            v = fpvos_cp_pkhbt(vi, vq);
        }
        yu[t] = v;
    }
}

static inline void fpvos_cp_smooth11(const fpvos_cp_ci16 *x, fpvos_cp_ci16 *y, uint32_t n) {
    fpvos_cp_smooth11_step4(x, y, n, 1);
}

/* ---- Quantize Q and (beta * Q) to fixed-point for pure-integer 1,728-tone inner loops ---- */

static inline void fpvos_cp_quantize_q(struct fpvos_cp_mrc_state *st) {
    float qm = 0.0f;
    for (uint32_t a = 0u; a < st->ants; a++) {
        for (uint32_t b = 0u; b < st->ants; b++) {
            float ar = fpvos_cp_fabsf(st->q_re[a][b]);
            float ai = fpvos_cp_fabsf(st->q_im[a][b]);
            if (ar > qm) qm = ar;
            if (ai > qm) qm = ai;
        }
    }
    if (qm < 1e-9f) qm = 1.0f;
    st->q_max = qm;
    const float sc = 4096.0f / qm;
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        for (uint32_t b = 0u; b < FPVOS_CP_MRC_MAX_ANTS; b++) {
            if (a < st->ants && b < st->ants) {
                float r = st->q_re[a][b] * sc;
                float i = st->q_im[a][b] * sc;
                int32_t qr = (int32_t)(r >= 0.0f ? (r + 0.5f) : (r - 0.5f));
                int32_t qi = (int32_t)(i >= 0.0f ? (i + 0.5f) : (i - 0.5f));
                st->q_q12_re[a][b] = qr;
                st->q_q12_im[a][b] = qi;
                st->q_q12_conj[a][b] = fpvos_cp_pack((int16_t)qr, (int16_t)(-qi));
            } else {
                st->q_q12_re[a][b] = 0;
                st->q_q12_im[a][b] = 0;
                st->q_q12_conj[a][b] = 0u;
            }
        }
    }
}

static inline void fpvos_cp_quantize_bq(struct fpvos_cp_mrc_state *st) {
    const float max_bq = st->beta * st->q_max;
    int32_t sh = 0;
    float sc = 1.0f;
    if (max_bq > 1e-12f) {
        while (max_bq * sc < 2048.0f && sh < 24) { sc *= 2.0f; sh++; }
        while (max_bq * sc > 4096.0f && sh > -8) { sc *= 0.5f; sh--; }
    }
    st->bq_shift = sh;
    const float bsc = st->beta * sc;
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        for (uint32_t b = 0u; b < FPVOS_CP_MRC_MAX_ANTS; b++) {
            if (a < st->ants && b < st->ants) {
                float r = st->q_re[a][b] * bsc;
                float i = st->q_im[a][b] * bsc;
                int32_t br = (int32_t)(r >= 0.0f ? (r + 0.5f) : (r - 0.5f));
                int32_t bi = (int32_t)(i >= 0.0f ? (i + 0.5f) : (i - 0.5f));
                st->bq_re[a][b] = br;
                st->bq_im[a][b] = bi;
                st->bq_conj[a][b] = fpvos_cp_pack((int16_t)br, (int16_t)(-bi));
            } else {
                st->bq_re[a][b] = 0;
                st->bq_im[a][b] = 0;
                st->bq_conj[a][b] = 0u;
            }
        }
    }
}

/* ---- Synthesize Q15 per-subcarrier W[ants][tones] + effective power[tones] from H + Q ---- */

/* Behind the last anchor there is no other one to go to: on as from the one before it to it. The channel turns there as everywhere (the window begins
 * within the prefix: 1.4 degrees a tone at least). Held at the last anchor's, the last tones were read wrong however clean the signal, one in nearly
 * every pair of code words: a pass each. */
static inline void fpvos_cp_weights_end(uint32_t *w, uint32_t n, uint32_t stp) {
    const fpvos_cp_ci16 a = fpvos_cp_half_word(w[n - 2u * stp]), b = fpvos_cp_half_word(w[n - stp]);
    const int32_t di = (int32_t)b.i - a.i, dq = (int32_t)b.q - a.q, by = (int32_t)(16u / stp);
    /* That way is a circle, not a line: at 22 degrees between two anchors a line ends 7 % too far out, and 64-QAM's points with it. So back by
     * |b - a|^2 / |b|^2 of b at a whole step, by the square of the way before. (Not by more than a quarter: then it is no turn, but a hole.) */
    const float size = (float)b.i * (float)b.i + (float)b.q * (float)b.q, step = (float)di * (float)di + (float)dq * (float)dq;
    const int32_t bent = 4.0f * step < size ? (int32_t)(step / size * 32768.0f) : 8192;
    const int32_t bi = b.i * bent >> 15, bq = b.q * bent >> 15;
    for (uint32_t i = 1u; i < stp; i++) {
        const int32_t f = (int32_t)i * by;
        w[n - stp + i] = fpvos_cp_pack(fpvos_cp_sat16(b.i + (di * f >> 4) - (bi * f * f >> 8)), fpvos_cp_sat16(b.q + (dq * f >> 4) - (bq * f * f >> 8)));
    }
}

/* Exact 108-anchor uniform active-sym0 grid (10/20/40 MHz):
 *   Lower half (even active tones): 0, stp, ..., half - stp   (54 anchors, q = -54..-1)
 *   Upper half (odd  active tones): half + stp - 1, ..., n - 1 (54 anchors, q = +1..+54)
 * Paired with st->h_dc[a] at q = 0 (tone = 0), every span is an exact uniform `stp`-tone
 * interval (16 for m=4, 8 for m=2) — zero irregular span14/span6, zero +1 shift, zero DC smear. */
static inline uint32_t fpvos_cp_build_anchors(uint32_t n, uint32_t stp, uint16_t anc[128]) {
    const uint32_t half = n >> 1;
    uint32_t na = 0u;
    for (uint32_t k = 0u; k < half; k += stp) anc[na++] = (uint16_t)k;
    for (uint32_t k = half + stp - 1u; k < n; k += stp) anc[na++] = (uint16_t)k;
    return na;
}

/* ---- 128-point single-precision float radix-2 + 3x radix-4 DIT FFT/IFFT ---- */

#if defined(__GNUC__) || defined(__clang__)
#define FPVOS_CP_ALWAYS_INLINE __attribute__((always_inline))
#define FPVOS_CP_NOINLINE      __attribute__((noinline, unused))
#else
#define FPVOS_CP_ALWAYS_INLINE
#define FPVOS_CP_NOINLINE
#endif

static inline void fpvos_cp_cir_twiddle(const struct fpvos_cp_mrc_state *st, uint32_t idx, float *c, float *s) {
    idx &= 127u;
    *c = st->cir_cos[idx];
    *s = st->cir_sin[idx];
}

/* In-place 128-point complex FFT (inv=0) or IFFT (inv=1).
 * Shared noinline body keeps CP ITCM comfortably under 64 KiB while retaining
 * specialized Stage 2 (q=2), j=0 zero-mul fast paths, and branchless cir_cos[128]. */
static FPVOS_CP_NOINLINE void fpvos_cp_cir_fft128(const struct fpvos_cp_mrc_state *st,
                                                  float re[128], float im[128], const int inv) {
    /* Bit-reversal permutation in place. */
    for (uint32_t i = 0u; i < 128u; i++) {
        const uint32_t j = st->cir_bitrev[i];
        if (j > i) {
            const float tr = re[i], ti = im[i];
            re[i] = re[j]; im[i] = im[j];
            re[j] = tr;    im[j] = ti;
        }
    }

    /* Stage 1: radix-2 (m = 2, half = 1) — pure add/sub, zero multiplies. */
    for (uint32_t i = 0u; i < 128u; i += 2u) {
        const float ar = re[i], ai = im[i];
        const float br = re[i + 1u], bi = im[i + 1u];
        re[i]      = ar + br; im[i]      = ai + bi;
        re[i + 1u] = ar - br; im[i + 1u] = ai - bi;
    }

    /* Stage 2: radix-4 (q = 2, m = 8, 16 groups) — zero twiddle table loads. */
    const float s2 = 0.7071067811865475244f;
    for (uint32_t i = 0u; i < 128u; i += 8u) {
        /* j = 0: pure add/sub, zero multiplies. */
        {
            const float a0r = re[i],      a0i = im[i];
            const float b1r = re[i + 2u], b1i = im[i + 2u];
            const float b2r = re[i + 4u], b2i = im[i + 4u];
            const float b3r = re[i + 6u], b3i = im[i + 6u];
            const float t0r = a0r + b1r, t0i = a0i + b1i;
            const float t1r = a0r - b1r, t1i = a0i - b1i;
            const float t2r = b2r + b3r, t2i = b2i + b3i;
            const float t3r = b2r - b3r, t3i = b2i - b3i;
            re[i]      = t0r + t2r; im[i]      = t0i + t2i;
            re[i + 4u] = t0r - t2r; im[i + 4u] = t0i - t2i;
            if (inv) {
                re[i + 2u] = t1r - t3i; im[i + 2u] = t1i + t3r;
                re[i + 6u] = t1r + t3i; im[i + 6u] = t1i - t3r;
            } else {
                re[i + 2u] = t1r + t3i; im[i + 2u] = t1i - t3r;
                re[i + 6u] = t1r - t3i; im[i + 6u] = t1i + t3r;
            }
        }
        /* j = 1: +/-j and +/-0.70710678f specialized. */
        {
            const uint32_t i0 = i + 1u;
            const float a0r = re[i0],      a0i = im[i0];
            const float x1r = re[i0 + 2u], x1i = im[i0 + 2u];
            const float x2r = re[i0 + 4u], x2i = im[i0 + 4u];
            const float x3r = re[i0 + 6u], x3i = im[i0 + 6u];
            float b1r, b1i, b2r, b2i, b3r, b3i;
            if (inv) {
                b1r = -x1i;               b1i =  x1r;
                b2r = (x2r - x2i) * s2;   b2i = (x2r + x2i) * s2;
                b3r = -(x3r + x3i) * s2;  b3i = (x3r - x3i) * s2;
            } else {
                b1r =  x1i;               b1i = -x1r;
                b2r = (x2r + x2i) * s2;   b2i = (x2i - x2r) * s2;
                b3r = (x3i - x3r) * s2;   b3i = -(x3r + x3i) * s2;
            }
            const float t0r = a0r + b1r, t0i = a0i + b1i;
            const float t1r = a0r - b1r, t1i = a0i - b1i;
            const float t2r = b2r + b3r, t2i = b2i + b3i;
            const float t3r = b2r - b3r, t3i = b2i - b3i;
            re[i0]      = t0r + t2r; im[i0]      = t0i + t2i;
            re[i0 + 4u] = t0r - t2r; im[i0 + 4u] = t0i - t2i;
            if (inv) {
                re[i0 + 2u] = t1r - t3i; im[i0 + 2u] = t1i + t3r;
                re[i0 + 6u] = t1r + t3i; im[i0 + 6u] = t1i - t3r;
            } else {
                re[i0 + 2u] = t1r + t3i; im[i0 + 2u] = t1i - t3r;
                re[i0 + 6u] = t1r - t3i; im[i0 + 6u] = t1i + t3r;
            }
        }
    }

    /* Stages 3 & 4: radix-4 (q = 8, tw_step = 4; q = 32, tw_step = 1). */
    for (uint32_t q = 8u, tw_step = 4u; q <= 32u; q <<= 2, tw_step >>= 2) {
        const uint32_t m = q << 2;
        const uint32_t tw2 = tw_step << 1;
        const uint32_t tw3 = tw_step + tw2;
        for (uint32_t i = 0u; i < 128u; i += m) {
            /* j = 0: zero-multiply fast path. */
            {
                const float a0r = re[i],          a0i = im[i];
                const float b1r = re[i + q],      b1i = im[i + q];
                const float b2r = re[i + 2u * q], b2i = im[i + 2u * q];
                const float b3r = re[i + 3u * q], b3i = im[i + 3u * q];
                const float t0r = a0r + b1r, t0i = a0i + b1i;
                const float t1r = a0r - b1r, t1i = a0i - b1i;
                const float t2r = b2r + b3r, t2i = b2i + b3i;
                const float t3r = b2r - b3r, t3i = b2i - b3i;
                re[i]          = t0r + t2r; im[i]          = t0i + t2i;
                re[i + 2u * q] = t0r - t2r; im[i + 2u * q] = t0i - t2i;
                if (inv) {
                    re[i + q]      = t1r - t3i; im[i + q]      = t1i + t3r;
                    re[i + 3u * q] = t1r + t3i; im[i + 3u * q] = t1i - t3r;
                } else {
                    re[i + q]      = t1r + t3i; im[i + q]      = t1i - t3r;
                    re[i + 3u * q] = t1r - t3i; im[i + 3u * q] = t1i + t3r;
                }
            }
            /* j = 1..q-1: t1 < 32, t2 < 64, t3 < 96 (no mask or branch needed). */
            uint32_t t1 = tw_step, t2 = tw2, t3 = tw3;
            for (uint32_t j = 1u; j < q; j++, t1 += tw_step, t2 += tw2, t3 += tw3) {
                const float c1 = st->cir_cos[t1], s1 = st->cir_sin[t1];
                const float c2 = st->cir_cos[t2], s2_t = st->cir_sin[t2];
                const float c3 = st->cir_cos[t3], s3 = st->cir_sin[t3];

                const uint32_t i0 = i + j;
                const uint32_t i1 = i0 + q;
                const uint32_t i2 = i1 + q;
                const uint32_t i3 = i2 + q;

                const float a0r = re[i0], a0i = im[i0];
                const float x1r = re[i1], x1i = im[i1];
                const float x2r = re[i2], x2i = im[i2];
                const float x3r = re[i3], x3i = im[i3];

                float b1r, b1i, b2r, b2i, b3r, b3i;
                if (inv) {
                    b1r = x1r * c2 - x1i * s2_t; b1i = x1r * s2_t + x1i * c2;
                    b2r = x2r * c1 - x2i * s1;   b2i = x2r * s1   + x2i * c1;
                    b3r = x3r * c3 - x3i * s3;   b3i = x3r * s3   + x3i * c3;
                } else {
                    b1r = x1r * c2 + x1i * s2_t; b1i = x1i * c2 - x1r * s2_t;
                    b2r = x2r * c1 + x2i * s1;   b2i = x2i * c1 - x2r * s1;
                    b3r = x3r * c3 + x3i * s3;   b3i = x3i * c3 - x3r * s3;
                }

                const float t0r = a0r + b1r, t0i = a0i + b1i;
                const float t1r = a0r - b1r, t1i = a0i - b1i;
                const float t2r = b2r + b3r, t2i = b2i + b3i;
                const float t3r = b2r - b3r, t3i = b2i - b3i;

                re[i0] = t0r + t2r; im[i0] = t0i + t2i;
                re[i2] = t0r - t2r; im[i2] = t0i - t2i;
                if (inv) {
                    re[i1] = t1r - t3i; im[i1] = t1i + t3r;
                    re[i3] = t1r + t3i; im[i3] = t1i - t3r;
                } else {
                    re[i1] = t1r + t3i; im[i1] = t1i - t3r;
                    re[i3] = t1r - t3i; im[i3] = t1i + t3r;
                }
            }
        }
    }

    if (inv) {
        const float inv_n = 1.0f / 128.0f;
        for (uint32_t i = 0u; i < 128u; i++) {
            re[i] *= inv_n;
            im[i] *= inv_n;
        }
    }
}

static inline void fpvos_cp_cir_fft128_fwd(const struct fpvos_cp_mrc_state *st,
                                           float re[128], float im[128]) {
    fpvos_cp_cir_fft128(st, re, im, 0);
}

static inline void fpvos_cp_cir_fft128_inv(const struct fpvos_cp_mrc_state *st,
                                           float re[128], float im[128]) {
    fpvos_cp_cir_fft128(st, re, im, 1);
}

/*
 * Fast 1-pass 128-pt float CIR denoiser for one antenna on the exact 108 uniform anchors + DC:
 *   1. Integer-bin derotation directly into re[128], im[128] (incremental index; skipped if k_shift == 0)
 *   2. 4-pt cubic DC fill: (-H[-2] + 9*H[-1] + 9*H[+1] - H[+2]) * 0.0625f
 *   3. C1 cubic Hermite bridge across the 19 guard bins q = +55..+73 mod 128
 *   4. Single-pass IFFT -> outer-tail noise floor [44..83] -> Tukey[-28..+40] * Wiener (alpha=1.25f) -> FFT
 *   5. Re-rotate by +k_shift back to original STO frame and write H[anc] + *h_dc.
 */
static inline void fpvos_cp_cir_denoise_ant_shift(const struct fpvos_cp_mrc_state *st,
                                                  fpvos_cp_ci16 *h_row, fpvos_cp_ci16 *h_dc,
                                                  uint32_t n, uint32_t stp, uint32_t k_shift) {
    const uint32_t half = n >> 1;
    const uint32_t hi_base = half + stp - 1u;
    float re[128], im[128];

    /* 1. Integer-bin derotate 108 anchors directly into re/im[1..54] and re/im[74..127]. */
    if (k_shift == 0u) {
        for (uint32_t q = 0u; q < 54u; q++) {
            const fpvos_cp_ci16 hv = h_row[hi_base + q * stp];
            re[1u + q] = (float)hv.i;
            im[1u + q] = (float)hv.q;
        }
        for (uint32_t q = 0u; q < 54u; q++) {
            const fpvos_cp_ci16 hv = h_row[q * stp];
            re[74u + q] = (float)hv.i;
            im[74u + q] = (float)hv.q;
        }
    } else {
        uint32_t idx = k_shift;
        for (uint32_t q = 0u; q < 54u; q++, idx = (idx + k_shift) & 127u) {
            const fpvos_cp_ci16 hv = h_row[hi_base + q * stp];
            const float hr = (float)hv.i, hi = (float)hv.q;
            const float c = st->cir_cos[idx], s = st->cir_sin[idx];
            re[1u + q] = hr * c + hi * s; /* * exp(-j * theta) */
            im[1u + q] = hi * c - hr * s;
        }
        idx = (74u * k_shift) & 127u;
        for (uint32_t q = 0u; q < 54u; q++, idx = (idx + k_shift) & 127u) {
            const fpvos_cp_ci16 hv = h_row[q * stp];
            const float hr = (float)hv.i, hi = (float)hv.q;
            const float c = st->cir_cos[idx], s = st->cir_sin[idx];
            re[74u + q] = hr * c + hi * s;
            im[74u + q] = hi * c - hr * s;
        }
    }

    /* 2. 4-pt cubic DC fill: (-H[-2] + 9*H[-1] + 9*H[+1] - H[+2]) * 0.0625f. */
    re[0] = (-re[126] + 9.0f * re[127] + 9.0f * re[1] - re[2]) * 0.0625f;
    im[0] = (-im[126] + 9.0f * im[127] + 9.0f * im[1] - im[2]) * 0.0625f;

    /* 3. C1 cubic Hermite bridge across guard bins [55..73]. */
    const float p54r = re[54], p54i = im[54];
    const float p53r = re[53], p53i = im[53];
    const float m54r = re[74], m54i = im[74];
    const float m53r = re[75], m53i = im[75];
    for (uint32_t g = 0u; g < 19u; g++) {
        const float w0 = st->cir_herm[g][0], w1 = st->cir_herm[g][1];
        const float w2 = st->cir_herm[g][2], w3 = st->cir_herm[g][3];
        re[55u + g] = w0 * p54r + w1 * p53r + w2 * m54r + w3 * m53r;
        im[55u + g] = w0 * p54i + w1 * p53i + w2 * m54i + w3 * m53i;
    }

    /* 4. Single-pass IFFT -> outer-tail noise floor [44..83] -> Tukey[-28..+40] * Wiener -> FFT. */
    fpvos_cp_cir_fft128_inv(st, re, im);

    float tail_sum = 0.0f;
    for (uint32_t k = 44u; k < 84u; k++) {
        tail_sum += re[k] * re[k] + im[k] * im[k];
    }
    const float thr = 1.25f * (tail_sum * 0.025f); /* alpha * mean(tail[44..83]) */

    /* Active support k = 0..40 (k = 0, 1 unshrunk). */
    for (uint32_t k = 2u; k <= 40u; k++) {
        const float wt = st->cir_tukey[k];
        const float p = re[k] * re[k] + im[k] * im[k];
        const float gain = (p > thr) ? (1.0f - thr / p) : 0.0f;
        const float w = wt * gain;
        re[k] *= w;
        im[k] *= w;
    }
    /* Zero out-of-window delay taps k = 41..99 directly. */
    for (uint32_t k = 41u; k < 100u; k++) {
        re[k] = 0.0f;
        im[k] = 0.0f;
    }
    /* Active support k = 100..127 (k = 127 unshrunk). */
    for (uint32_t k = 100u; k < 127u; k++) {
        const float wt = st->cir_tukey[k];
        const float p = re[k] * re[k] + im[k] * im[k];
        const float gain = (p > thr) ? (1.0f - thr / p) : 0.0f;
        const float w = wt * gain;
        re[k] *= w;
        im[k] *= w;
    }

    fpvos_cp_cir_fft128_fwd(st, re, im);

    /* 5. Re-rotate by +k_shift and write back the 108 denoised anchors + DC. */
    h_dc->i = fpvos_cp_round_i16(re[0]);
    h_dc->q = fpvos_cp_round_i16(im[0]);
    if (k_shift == 0u) {
        for (uint32_t q = 0u; q < 54u; q++) {
            const uint32_t pos = hi_base + q * stp;
            h_row[pos].i = fpvos_cp_round_i16(re[1u + q]);
            h_row[pos].q = fpvos_cp_round_i16(im[1u + q]);
        }
        for (uint32_t q = 0u; q < 54u; q++) {
            const uint32_t pos = q * stp;
            h_row[pos].i = fpvos_cp_round_i16(re[74u + q]);
            h_row[pos].q = fpvos_cp_round_i16(im[74u + q]);
        }
    } else {
        uint32_t idx = k_shift;
        for (uint32_t q = 0u; q < 54u; q++, idx = (idx + k_shift) & 127u) {
            const float ar = re[1u + q], ai = im[1u + q];
            const float c = st->cir_cos[idx], s = st->cir_sin[idx];
            const uint32_t pos = hi_base + q * stp;
            h_row[pos].i = fpvos_cp_round_i16(ar * c - ai * s); /* * exp(+j * theta) */
            h_row[pos].q = fpvos_cp_round_i16(ar * s + ai * c);
        }
        idx = (74u * k_shift) & 127u;
        for (uint32_t q = 0u; q < 54u; q++, idx = (idx + k_shift) & 127u) {
            const float ar = re[74u + q], ai = im[74u + q];
            const float c = st->cir_cos[idx], s = st->cir_sin[idx];
            const uint32_t pos = q * stp;
            h_row[pos].i = fpvos_cp_round_i16(ar * c - ai * s);
            h_row[pos].q = fpvos_cp_round_i16(ar * s + ai * c);
        }
    }
}

static inline void fpvos_cp_cir_slope_acc(const fpvos_cp_ci16 *h_row, uint32_t n, uint32_t stp,
                                          int64_t *sr_io, int64_t *si_io) {
    const uint32_t hi_base = (n >> 1) + stp - 1u;
    int64_t sr = *sr_io, si = *si_io;
    for (uint32_t q = 1u; q < 54u; q++) {
        const fpvos_cp_ci16 a = h_row[q * stp];
        const fpvos_cp_ci16 b = h_row[(q - 1u) * stp];
        sr += (int64_t)a.i * b.i + (int64_t)a.q * b.q;
        si += (int64_t)a.q * b.i - (int64_t)a.i * b.q;
    }
    for (uint32_t q = 1u; q < 54u; q++) {
        const fpvos_cp_ci16 a = h_row[hi_base + q * stp];
        const fpvos_cp_ci16 b = h_row[hi_base + (q - 1u) * stp];
        sr += (int64_t)a.i * b.i + (int64_t)a.q * b.q;
        si += (int64_t)a.q * b.i - (int64_t)a.i * b.q;
    }
    *sr_io = sr;
    *si_io = si;
}

static inline void fpvos_cp_cir_denoise_ant(const struct fpvos_cp_mrc_state *st,
                                            fpvos_cp_ci16 *h_row, fpvos_cp_ci16 *h_dc,
                                            uint32_t n, uint32_t stp) {
    int64_t sr = 0, si = 0;
    fpvos_cp_cir_slope_acc(h_row, n, stp, &sr, &si);
    const int32_t ang = fpvos_angle(sr, si);
    const uint32_t k_shift = (((uint32_t)ang + (1u << 24)) >> 25) & 127u;
    fpvos_cp_cir_denoise_ant_shift(st, h_row, h_dc, n, stp, k_shift);
}

static inline void fpvos_cp_cir_fill_dc_only(struct fpvos_cp_mrc_state *st, uint32_t a, uint32_t n, uint32_t stp) {
    const uint32_t half = n >> 1;
    const uint32_t hi_base = half + stp - 1u;
    const fpvos_cp_ci16 hm2 = st->h[a][half - 2u * stp];
    const fpvos_cp_ci16 hm1 = st->h[a][half - stp];
    const fpvos_cp_ci16 hp1 = st->h[a][hi_base];
    const fpvos_cp_ci16 hp2 = st->h[a][hi_base + stp];
    st->h_dc[a].i = fpvos_cp_sat16((-(int32_t)hm2.i + 9 * (int32_t)hm1.i + 9 * (int32_t)hp1.i - (int32_t)hp2.i + 8) >> 4);
    st->h_dc[a].q = fpvos_cp_sat16((-(int32_t)hm2.q + 9 * (int32_t)hm1.q + 9 * (int32_t)hp1.q - (int32_t)hp2.q + 8) >> 4);
}

static FPVOS_CP_NOINLINE void fpvos_cp_cir_denoise_all(struct fpvos_cp_mrc_state *st) {
    const uint32_t n = st->tones;
    if (n != 1728u && n != 864u) return;
    const uint32_t stp = (n == 1728u) ? 16u : 8u;
    if (!st->cir_enable) {
        for (uint32_t a = 0u; a < st->ants; a++) {
            if (st->excl_mask & (1u << a)) {
                st->h_dc[a].i = 0;
                st->h_dc[a].q = 0;
                continue;
            }
            fpvos_cp_cir_fill_dc_only(st, a, n, stp);
        }
        return;
    }
    int64_t sr = 0, si = 0;
    for (uint32_t a = 0u; a < st->ants; a++) {
        if (st->excl_mask & (1u << a)) continue;
        fpvos_cp_cir_slope_acc(st->h[a], n, stp, &sr, &si);
    }
    const int32_t ang = fpvos_angle(sr, si);
    const uint32_t k_shift = (((uint32_t)ang + (1u << 24)) >> 25) & 127u;
    for (uint32_t a = 0u; a < st->ants; a++) {
        if (st->excl_mask & (1u << a)) {
            st->h_dc[a].i = 0;
            st->h_dc[a].q = 0;
            continue;
        }
        fpvos_cp_cir_denoise_ant_shift(st, st->h[a], &st->h_dc[a], n, stp, k_shift);
    }
}

static inline void fpvos_cp_load3(const uint32_t *src, uint32_t dst[3]) {
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    __asm__ volatile(
        "ldmia %0, {r2, r3, r4}\n\t"
        "stmia %1, {r2, r3, r4}\n\t"
        : : "r"(src), "r"(dst) : "r2", "r3", "r4", "memory");
#else
    dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2];
#endif
}

static inline void fpvos_cp_load5(const uint32_t *src, uint32_t dst[5]) {
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    __asm__ volatile(
        "ldmia %0, {r2, r3, r4, r5, r6}\n\t"
        "stmia %1, {r2, r3, r4, r5, r6}\n\t"
        : : "r"(src), "r"(dst) : "r2", "r3", "r4", "r5", "r6", "memory");
#else
    dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3]; dst[4] = src[4];
#endif
}

static inline void fpvos_cp_load4(const uint32_t *src, uint32_t dst[4]) {
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    __asm__ volatile(
        "ldmia %0, {r2, r3, r4, r5}\n\t"
        "stmia %1, {r2, r3, r4, r5}\n\t"
        : : "r"(src), "r"(dst) : "r2", "r3", "r4", "r5", "memory");
#else
    dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3];
#endif
}

static inline uint32_t fpvos_cp_boost_q15(uint32_t v, int32_t b_q15) {
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    const int32_t b_q16 = b_q15 << 1;
    int32_t ri, rq;
    __asm__("sxth %0, %2\n\t"
            "asr  %1, %2, #16\n\t"
            "smlawb %0, %3, %2, %0\n\t"
            "smlawt %1, %3, %2, %1\n\t"
            "ssat %0, #16, %0\n\t"
            "ssat %1, #16, %1\n\t"
            : "=&r"(ri), "=&r"(rq) : "r"(v), "r"(b_q16));
    return fpvos_cp_pkhbt((int16_t)ri, (int16_t)rq);
#else
    int32_t vi = (int16_t)(v & 0xffffu), vq = (int16_t)(v >> 16);
    vi += (vi * b_q15 + 16384) >> 15;
    vq += (vq * b_q15 + 16384) >> 15;
    return fpvos_cp_pkhbt(fpvos_cp_sat16(vi), fpvos_cp_sat16(vq));
#endif
}

/* Division-free chord-sag boost in Q15: 1/cos(dphi/2) - 1 ~= |q - p|^2 / (4*(|p|^2 + |q|^2)),
 * capped at 0.12 (3932, up to ~75 deg/span). Uses 4-bit CLZ reciprocal LUT (zero UDIV). */
static inline int32_t fpvos_cp_span_boost_q15(uint32_t p, uint32_t q) {
    static const uint16_t k_inv[16] = {
        0, 0, 0, 0, 0, 0, 0, 0,
        15420, 13797, 12483, 11398, 10486, 9709, 9039, 8456
    }; /* round(131072 / (idx + 0.5)) for idx in 8..15 */
    const uint32_t d = fpvos_cp_qsub16(q, p);
    const uint32_t d2 = (uint32_t)fpvos_cp_smuad(d, d) >> 14;
    const uint32_t s2 = ((uint32_t)fpvos_cp_smuad(p, p) >> 14) + ((uint32_t)fpvos_cp_smuad(q, q) >> 14);
    if (s2 <= 8u || (d2 << 5) <= s2) return 0;
    if (d2 >= (s2 >> 1)) return 3932;
    const int32_t lz = __builtin_clz(s2);
    const int32_t sh = 28 - lz; /* s2 >> sh is in [8..15] */
    const uint32_t idx = s2 >> sh;
    const uint32_t b = (d2 * (uint32_t)k_inv[idx]) >> (uint32_t)(sh + 4);
    return (b > 3932u) ? 3932 : (int32_t)b;
}

static inline void fpvos_cp_interp_span16(uint32_t *wa, uint32_t k) {
    const uint32_t p = wa[k], q = wa[k + 16u];
    const int32_t b8 = fpvos_cp_span_boost_q15(p, q);
    uint32_t m8 = fpvos_cp_shadd16(p, q);
    uint32_t m4, m12;
    if (b8) {
        const int32_t b4 = b8 >> 2;
        m8  = fpvos_cp_boost_q15(m8, b8);
        m4  = fpvos_cp_boost_q15(fpvos_cp_shadd16(p, m8), b4);
        m12 = fpvos_cp_boost_q15(fpvos_cp_shadd16(m8, q), b4);
    } else {
        m4  = fpvos_cp_shadd16(p, m8);
        m12 = fpvos_cp_shadd16(m8, q);
    }
    const uint32_t m2  = fpvos_cp_shadd16(p, m4),   m6  = fpvos_cp_shadd16(m4, m8);
    const uint32_t m10 = fpvos_cp_shadd16(m8, m12), m14 = fpvos_cp_shadd16(m12, q);
    wa[k + 8u]  = m8;
    wa[k + 4u]  = m4;  wa[k + 12u] = m12;
    wa[k + 2u]  = m2;  wa[k + 6u]  = m6;  wa[k + 10u] = m10; wa[k + 14u] = m14;
    wa[k + 1u]  = fpvos_cp_shadd16(p, m2);
    wa[k + 3u]  = fpvos_cp_shadd16(m2, m4);
    wa[k + 5u]  = fpvos_cp_shadd16(m4, m6);
    wa[k + 7u]  = fpvos_cp_shadd16(m6, m8);
    wa[k + 9u]  = fpvos_cp_shadd16(m8, m10);
    wa[k + 11u] = fpvos_cp_shadd16(m10, m12);
    wa[k + 13u] = fpvos_cp_shadd16(m12, m14);
    wa[k + 15u] = fpvos_cp_shadd16(m14, q);
}

static inline void fpvos_cp_interp_span8(uint32_t *wa, uint32_t k) {
    const uint32_t p = wa[k], q = wa[k + 8u];
    const int32_t b4 = fpvos_cp_span_boost_q15(p, q);
    uint32_t m4 = fpvos_cp_shadd16(p, q);
    if (b4) m4 = fpvos_cp_boost_q15(m4, b4);
    const uint32_t m2 = fpvos_cp_shadd16(p, m4), m6 = fpvos_cp_shadd16(m4, q);
    wa[k + 4u] = m4;
    wa[k + 2u] = m2; wa[k + 6u] = m6;
    wa[k + 1u] = fpvos_cp_shadd16(p, m2);
    wa[k + 3u] = fpvos_cp_shadd16(m2, m4);
    wa[k + 5u] = fpvos_cp_shadd16(m4, m6);
    wa[k + 7u] = fpvos_cp_shadd16(m6, q);
}

/* Set SFO rate (Q32 turns/tone/sym) and lookahead (symbols) for subsequent header/follow calls. */
static inline void fpvos_cp_mrc_set_sfo(struct fpvos_cp_mrc_state *st, int32_t sfo_q32, int32_t lead_syms) {
    if (sfo_q32 > 365072) sfo_q32 = 365072;
    if (sfo_q32 < -365072) sfo_q32 = -365072;
    st->sfo_q32 = sfo_q32;
    st->sfo_lead = (lead_syms > 0 && lead_syms <= 8) ? lead_syms : 0;
}

/* Rotate packed complex Q15 value `v` by +tone * slope_q32 (Q32 turns). */
static inline uint32_t fpvos_cp_rot_tone_u(uint32_t v, int32_t tone, int32_t slope_q32) {
    const uint32_t ang = (uint32_t)(tone * slope_q32);
    const uint32_t rot = fpvos_turn16(0u - ang, 32767);
    return fpvos_cp_mulc16_u(v, rot);
}

/* Arc-boosted SHADD16 interpolation of 4-antenna weights from the 108 uniform anchors + w_dc[4].
 * Every single span across the entire band (including the two DC-adjacent spans) is exact length `stp`. */
static inline void fpvos_cp_interp_weights_fast4(uint32_t *warr[4], const uint32_t w_dc[4], uint32_t n, uint32_t stp) {
    const uint32_t half = n >> 1;
    uint32_t tmp[17];
    if (stp == 16u) {
        for (uint32_t a = 0u; a < 4u; a++) {
            uint32_t *wa = warr[a];
            for (uint32_t k = 0u; k + 16u < half; k += 16u) fpvos_cp_interp_span16(wa, k);
            /* Inner lower span [half - 16, DC] -> tones [-15..-1] at wa[half - 15 .. half - 1]. */
            tmp[0] = wa[half - 16u];
            tmp[16] = w_dc[a];
            fpvos_cp_interp_span16(tmp, 0u);
            for (uint32_t i = 1u; i < 16u; i++) wa[half - 16u + i] = tmp[i];
            /* Inner upper span [DC, half + 15] -> tones [+1..+15] at wa[half .. half + 14]. */
            tmp[0] = w_dc[a];
            tmp[16] = wa[half + 15u];
            fpvos_cp_interp_span16(tmp, 0u);
            for (uint32_t i = 1u; i < 16u; i++) wa[half - 1u + i] = tmp[i];
            for (uint32_t k = half + 15u; k + 16u < n; k += 16u) fpvos_cp_interp_span16(wa, k);
        }
    } else {
        for (uint32_t a = 0u; a < 4u; a++) {
            uint32_t *wa = warr[a];
            for (uint32_t k = 0u; k + 8u < half; k += 8u) fpvos_cp_interp_span8(wa, k);
            /* Inner lower span [half - 8, DC] -> tones [-7..-1] at wa[half - 7 .. half - 1]. */
            tmp[0] = wa[half - 8u];
            tmp[8] = w_dc[a];
            fpvos_cp_interp_span8(tmp, 0u);
            for (uint32_t i = 1u; i < 8u; i++) wa[half - 8u + i] = tmp[i];
            /* Inner upper span [DC, half + 7] -> tones [+1..+7] at wa[half .. half + 6]. */
            tmp[0] = w_dc[a];
            tmp[8] = wa[half + 7u];
            fpvos_cp_interp_span8(tmp, 0u);
            for (uint32_t i = 1u; i < 8u; i++) wa[half - 1u + i] = tmp[i];
            for (uint32_t k = half + 7u; k + 8u < n; k += 8u) fpvos_cp_interp_span8(wa, k);
        }
    }
}

/* Fast 2-call FPv5-SP float incremental phasor rotation across the 108 uniform fast4 anchors
 * (DC tone=0 is invariant). Replaces 108 fpvos_turn16() calls with 2 calls + FMA recurrences. */
static inline void fpvos_cp_rot_anchors_fast4(uint32_t *warr[4], uint32_t n, uint32_t stp, int32_t slope_q32) {
    const uint32_t half = n >> 1;
    const uint32_t s_step = fpvos_turn16(0u - (uint32_t)((int32_t)stp * slope_q32), 32767);
    const uint32_t r0 = fpvos_turn16(0u - (uint32_t)(-(int32_t)half * slope_q32), 32767);
    const float sr = (float)(int16_t)(s_step & 0xffffu) * (1.0f / 32767.0f);
    const float si = (float)(int16_t)(s_step >> 16) * (1.0f / 32767.0f);
    float cr = (float)(int16_t)(r0 & 0xffffu) * (1.0f / 32767.0f);
    float ci = (float)(int16_t)(r0 >> 16) * (1.0f / 32767.0f);
    for (uint32_t k = 0u; k < half; k += stp) {
        const uint32_t rot = fpvos_cp_pkhbt(fpvos_cp_round_i16(cr * 32767.0f), fpvos_cp_round_i16(ci * 32767.0f));
        warr[0][k] = fpvos_cp_mulc16_u(warr[0][k], rot);
        warr[1][k] = fpvos_cp_mulc16_u(warr[1][k], rot);
        warr[2][k] = fpvos_cp_mulc16_u(warr[2][k], rot);
        warr[3][k] = fpvos_cp_mulc16_u(warr[3][k], rot);
        const float nr = cr * sr - ci * si;
        ci = cr * si + ci * sr;
        cr = nr;
    }
    cr = sr;
    ci = si;
    for (uint32_t k = half + stp - 1u; k < n; k += stp) {
        const uint32_t rot = fpvos_cp_pkhbt(fpvos_cp_round_i16(cr * 32767.0f), fpvos_cp_round_i16(ci * 32767.0f));
        warr[0][k] = fpvos_cp_mulc16_u(warr[0][k], rot);
        warr[1][k] = fpvos_cp_mulc16_u(warr[1][k], rot);
        warr[2][k] = fpvos_cp_mulc16_u(warr[2][k], rot);
        warr[3][k] = fpvos_cp_mulc16_u(warr[3][k], rot);
        const float nr = cr * sr - ci * si;
        ci = cr * si + ci * sr;
        cr = nr;
    }
}

/* Rotate per-antenna channel/weight rows by tone-proportional SFO slope.
 * In fast4 mode rotates only the 108 uniform anchors (DC tone=0 is invariant) and optionally re-interpolates. */
static inline void fpvos_cp_rotate_anchors(const struct fpvos_cp_mrc_state *st,
                                           fpvos_cp_ci16 *const arr[FPVOS_CP_MRC_MAX_ANTS],
                                           int32_t slope_q32, int reinterp) {
    if (slope_q32 == 0) return;
    const uint32_t n = st->tones, half = n >> 1, ants = st->ants;
    const uint32_t stp = (n >= 1024u) ? 16u : 8u;
    const int fast4 = (ants == 4u && n >= 64u && (n & 15u) == 0u);
    if (fast4) {
        uint32_t *warr[4] = {
            (uint32_t *)(void *)arr[0], (uint32_t *)(void *)arr[1],
            (uint32_t *)(void *)arr[2], (uint32_t *)(void *)arr[3]
        };
        fpvos_cp_rot_anchors_fast4(warr, n, stp, slope_q32);
        if (reinterp) {
            /* Tone 0 is invariant under slope rotation: reuse exact cached st->w_dc[0..3]. */
            fpvos_cp_interp_weights_fast4(warr, st->w_dc, n, stp);
        }
    } else {
        for (uint32_t k = 0u; k < n; k++) {
            const int32_t tone = (k < half) ? ((int32_t)k - (int32_t)half) : ((int32_t)k - (int32_t)half + 1);
            const uint32_t rot = fpvos_turn16(0u - (uint32_t)(tone * slope_q32), 32767);
            for (uint32_t a = 0u; a < ants; a++) {
                uint32_t *wa = (uint32_t *)(void *)arr[a];
                wa[k] = fpvos_cp_mulc16_u(wa[k], rot);
            }
        }
    }
}

static inline int32_t fpvos_cp_synth_weights_rot(struct fpvos_cp_mrc_state *st, int recompute_beta,
                                                 fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                                 int16_t *power_out,
                                                 uint32_t share_q8[FPVOS_CP_MRC_MAX_ANTS],
                                                 int32_t rot_slope_q32) {
    const uint32_t n = st->tones, half = n >> 1, ants = st->ants;
    const uint32_t stp = (n >= 1024u) ? 16u : 8u;
    const int fast4 = (ants == 4u && n >= 64u && (n & 15u) == 0u);
    const int diag = !st->irc_active;
    uint16_t anc[128];
    const uint32_t na = fast4 ? fpvos_cp_build_anchors(n, stp, anc) : 0u;
    int32_t cached_ur[4][128];
    int32_t cached_ui[4][128];
    int have_u_cache = 0;

    if (recompute_beta) {
        /* Pure-integer peak scan over normalized Q (|q_q12| <= 4096 -> |u| <= 2^30, zero overflow).
         * For fast4 IRC, caches u = Q * H at the 110 exact anchors so we never multiply Q * H twice! */
        int32_t max_u = 1;
        int64_t max_g = 1;
        if (fast4 && !diag) {
            const uint32_t *h0 = (const uint32_t *)(const void *)st->h[0];
            const uint32_t *h1 = (const uint32_t *)(const void *)st->h[1];
            const uint32_t *h2 = (const uint32_t *)(const void *)st->h[2];
            const uint32_t *h3 = (const uint32_t *)(const void *)st->h[3];
            const uint32_t q00 = st->q_q12_conj[0][0], q01 = st->q_q12_conj[0][1], q02 = st->q_q12_conj[0][2], q03 = st->q_q12_conj[0][3];
            const uint32_t q10 = st->q_q12_conj[1][0], q11 = st->q_q12_conj[1][1], q12 = st->q_q12_conj[1][2], q13 = st->q_q12_conj[1][3];
            const uint32_t q20 = st->q_q12_conj[2][0], q21 = st->q_q12_conj[2][1], q22 = st->q_q12_conj[2][2], q23 = st->q_q12_conj[2][3];
            const uint32_t q30 = st->q_q12_conj[3][0], q31 = st->q_q12_conj[3][1], q32 = st->q_q12_conj[3][2], q33 = st->q_q12_conj[3][3];
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                const uint32_t v0 = h0[k], v1 = h1[k], v2 = h2[k], v3 = h3[k];
                int32_t ur, ui, au, av;
                int64_t gk = 0;

                ur = fpvos_cp_smlad(q03, v3, fpvos_cp_smlad(q02, v2, fpvos_cp_smlad(q01, v1, fpvos_cp_smuad(q00, v0))));
                ui = fpvos_cp_smlsdx(q03, v3, fpvos_cp_smlsdx(q02, v2, fpvos_cp_smlsdx(q01, v1, fpvos_cp_smusdx(q00, v0))));
                cached_ur[0][j] = ur; cached_ui[0][j] = ui;
                au = ur < 0 ? -ur : ur; av = ui < 0 ? -ui : ui;
                if (au > max_u) max_u = au;
                if (av > max_u) max_u = av;
                gk += (int64_t)(int16_t)(v0 & 0xffffu) * (ur >> 4) + (int64_t)(int16_t)(v0 >> 16) * (ui >> 4);

                ur = fpvos_cp_smlad(q13, v3, fpvos_cp_smlad(q12, v2, fpvos_cp_smlad(q11, v1, fpvos_cp_smuad(q10, v0))));
                ui = fpvos_cp_smlsdx(q13, v3, fpvos_cp_smlsdx(q12, v2, fpvos_cp_smlsdx(q11, v1, fpvos_cp_smusdx(q10, v0))));
                cached_ur[1][j] = ur; cached_ui[1][j] = ui;
                au = ur < 0 ? -ur : ur; av = ui < 0 ? -ui : ui;
                if (au > max_u) max_u = au;
                if (av > max_u) max_u = av;
                gk += (int64_t)(int16_t)(v1 & 0xffffu) * (ur >> 4) + (int64_t)(int16_t)(v1 >> 16) * (ui >> 4);

                ur = fpvos_cp_smlad(q23, v3, fpvos_cp_smlad(q22, v2, fpvos_cp_smlad(q21, v1, fpvos_cp_smuad(q20, v0))));
                ui = fpvos_cp_smlsdx(q23, v3, fpvos_cp_smlsdx(q22, v2, fpvos_cp_smlsdx(q21, v1, fpvos_cp_smusdx(q20, v0))));
                cached_ur[2][j] = ur; cached_ui[2][j] = ui;
                au = ur < 0 ? -ur : ur; av = ui < 0 ? -ui : ui;
                if (au > max_u) max_u = au;
                if (av > max_u) max_u = av;
                gk += (int64_t)(int16_t)(v2 & 0xffffu) * (ur >> 4) + (int64_t)(int16_t)(v2 >> 16) * (ui >> 4);

                ur = fpvos_cp_smlad(q33, v3, fpvos_cp_smlad(q32, v2, fpvos_cp_smlad(q31, v1, fpvos_cp_smuad(q30, v0))));
                ui = fpvos_cp_smlsdx(q33, v3, fpvos_cp_smlsdx(q32, v2, fpvos_cp_smlsdx(q31, v1, fpvos_cp_smusdx(q30, v0))));
                cached_ur[3][j] = ur; cached_ui[3][j] = ui;
                au = ur < 0 ? -ur : ur; av = ui < 0 ? -ui : ui;
                if (au > max_u) max_u = au;
                if (av > max_u) max_u = av;
                gk += (int64_t)(int16_t)(v3 & 0xffffu) * (ur >> 4) + (int64_t)(int16_t)(v3 >> 16) * (ui >> 4);

                if (gk > max_g) max_g = gk;
            }
            have_u_cache = 1;
        } else if (fast4 && diag) {
            int32_t qd[4];
            for (uint32_t a = 0u; a < 4u; a++) qd[a] = st->q_q12_re[a][a];
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                int64_t gk = 0;
                for (uint32_t a = 0u; a < 4u; a++) {
                    const int32_t hr = st->h[a][k].i, hi = st->h[a][k].q;
                    const int32_t ur = qd[a] * hr, ui = qd[a] * hi;
                    const int32_t au = ur < 0 ? -ur : ur;
                    const int32_t av = ui < 0 ? -ui : ui;
                    if (au > max_u) max_u = au;
                    if (av > max_u) max_u = av;
                    gk += (int64_t)hr * (ur >> 4) + (int64_t)hi * (ui >> 4);
                }
                if (gk > max_g) max_g = gk;
            }
        } else if (diag) {
            int32_t qd[4];
            for (uint32_t a = 0u; a < ants; a++) qd[a] = st->q_q12_re[a][a];
            for (uint32_t k = 0u; k < n; k++) {
                int64_t gk = 0;
                for (uint32_t a = 0u; a < ants; a++) {
                    const int32_t hr = st->h[a][k].i, hi = st->h[a][k].q;
                    const int32_t ur = qd[a] * hr, ui = qd[a] * hi;
                    const int32_t au = ur < 0 ? -ur : ur;
                    const int32_t av = ui < 0 ? -ui : ui;
                    if (au > max_u) max_u = au;
                    if (av > max_u) max_u = av;
                    gk += (int64_t)hr * (ur >> 4) + (int64_t)hi * (ui >> 4);
                }
                if (gk > max_g) max_g = gk;
            }
        } else {
            for (uint32_t k = 0u; k < n; k++) {
                int32_t hr[4], hi[4];
                for (uint32_t a = 0u; a < ants; a++) { hr[a] = st->h[a][k].i; hi[a] = st->h[a][k].q; }
                int64_t gk = 0;
                for (uint32_t a = 0u; a < ants; a++) {
                    const int32_t *qr = st->q_q12_re[a], *qi = st->q_q12_im[a];
                    int32_t ur = 0, ui = 0;
                    for (uint32_t b = 0u; b < ants; b++) {
                        ur += qr[b] * hr[b] - qi[b] * hi[b];
                        ui += qr[b] * hi[b] + qi[b] * hr[b];
                    }
                    const int32_t au = ur < 0 ? -ur : ur;
                    const int32_t av = ui < 0 ? -ui : ui;
                    if (au > max_u) max_u = au;
                    if (av > max_u) max_u = av;
                    gk += (int64_t)hr[a] * (ur >> 4) + (int64_t)hi[a] * (ui >> 4);
                }
                if (gk > max_g) max_g = gk;
            }
        }
        const float q_scale = st->q_max * (1.0f / 4096.0f);
        const float max_uf = (float)max_u * q_scale;
        const uint32_t mg_hi = (uint32_t)((uint64_t)max_g >> 32);
        const uint32_t mg_lo = (uint32_t)(uint64_t)max_g;
        const float max_gf = ((float)mg_hi * 4294967296.0f + (float)mg_lo) * (st->q_max * (1.0f / 256.0f));
        const float w_cap = (ants == 4u) ? 21000.0f : 22000.0f;
        const float p_cap = (ants == 4u) ? (22800.0f * 32768.0f) : (24000.0f * 32768.0f);
        const float b_w = w_cap / (max_uf > 1.0f ? max_uf : 1.0f);
        const float b_p = p_cap / (max_gf > 1.0f ? max_gf : 1.0f);
        st->beta = (b_w < b_p) ? b_w : b_p;
        if (ants == 1u && st->q_re[0][0] > 0.99f && st->q_re[0][0] < 1.01f && st->beta > 1.0f) {
            st->beta = 1.0f; /* exact unity identity with ar8030_burst.c for 1-ant */
        }
        fpvos_cp_quantize_bq(st);
    }

    const int32_t sh = st->bq_shift;
    const int32_t rnd = (sh > 0 && sh < 30) ? (1 << (sh - 1)) : 0;
    int32_t power_sum = 0;
    uint32_t ant_e[4] = { 0u, 0u, 0u, 0u };

    if (fast4 && sh > 0) {
        const uint32_t *h0 = (const uint32_t *)(const void *)st->h[0];
        const uint32_t *h1 = (const uint32_t *)(const void *)st->h[1];
        const uint32_t *h2 = (const uint32_t *)(const void *)st->h[2];
        const uint32_t *h3 = (const uint32_t *)(const void *)st->h[3];
        uint32_t *wo0 = (uint32_t *)(void *)w_out[0];
        uint32_t *wo1 = (uint32_t *)(void *)w_out[1];
        uint32_t *wo2 = (uint32_t *)(void *)w_out[2];
        uint32_t *wo3 = (uint32_t *)(void *)w_out[3];
        if (diag) {
            const int32_t d0 = st->bq_re[0][0], d1 = st->bq_re[1][1], d2 = st->bq_re[2][2], d3 = st->bq_re[3][3];
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                const uint32_t v0 = h0[k], v1 = h1[k], v2 = h2[k], v3 = h3[k];
                const uint32_t w0 = fpvos_cp_pkhbt(fpvos_cp_sat16((d0 * (int16_t)(v0 & 0xffffu) + rnd) >> sh),
                                                   fpvos_cp_sat16((d0 * (int16_t)(v0 >> 16) + rnd) >> sh));
                const uint32_t w1 = fpvos_cp_pkhbt(fpvos_cp_sat16((d1 * (int16_t)(v1 & 0xffffu) + rnd) >> sh),
                                                   fpvos_cp_sat16((d1 * (int16_t)(v1 >> 16) + rnd) >> sh));
                const uint32_t w2 = fpvos_cp_pkhbt(fpvos_cp_sat16((d2 * (int16_t)(v2 & 0xffffu) + rnd) >> sh),
                                                   fpvos_cp_sat16((d2 * (int16_t)(v2 >> 16) + rnd) >> sh));
                const uint32_t w3 = fpvos_cp_pkhbt(fpvos_cp_sat16((d3 * (int16_t)(v3 & 0xffffu) + rnd) >> sh),
                                                   fpvos_cp_sat16((d3 * (int16_t)(v3 >> 16) + rnd) >> sh));
                wo0[k] = w0; wo1[k] = w1; wo2[k] = w2; wo3[k] = w3;
                const int32_t c0 = fpvos_cp_smuad(v0, w0) >> 15;
                const int32_t c1 = fpvos_cp_smuad(v1, w1) >> 15;
                const int32_t c2 = fpvos_cp_smuad(v2, w2) >> 15;
                const int32_t c3 = fpvos_cp_smuad(v3, w3) >> 15;
                if (c0 > 0) ant_e[0] += (uint32_t)c0;
                if (c1 > 0) ant_e[1] += (uint32_t)c1;
                if (c2 > 0) ant_e[2] += (uint32_t)c2;
                if (c3 > 0) ant_e[3] += (uint32_t)c3;
                int32_t pk = c0 + c1 + c2 + c3;
                if (pk < 0) pk = 0;
                if (pk > 32767) pk = 32767;
                power_out[k] = (int16_t)pk;
            }
        } else if (have_u_cache) {
            /* Reuse cached u = Q * H from peak scan: single-cycle SMMUL scaling instead of a second 4x4 mat-vec! */
            float sf = st->beta * st->q_max * (1.0f / 4096.0f);
            int32_t ush = 31;
            if (sf > 1e-18f) {
                while (sf < 0.25f && ush < 56) { sf *= 2.0f; ush++; }
                while (sf >= 0.5f && ush > 0)  { sf *= 0.5f; ush--; }
            }
            const int32_t bmul = (int32_t)(sf * 2147483648.0f + 0.5f);
            if (ush >= 32) {
                const int32_t rsh = ush - 32;
                for (uint32_t j = 0u; j < na; j++) {
                    const uint32_t k = anc[j];
                    const uint32_t w0 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[0][j] * bmul) >> 32) >> rsh),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[0][j] * bmul) >> 32) >> rsh));
                    const uint32_t w1 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[1][j] * bmul) >> 32) >> rsh),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[1][j] * bmul) >> 32) >> rsh));
                    const uint32_t w2 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[2][j] * bmul) >> 32) >> rsh),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[2][j] * bmul) >> 32) >> rsh));
                    const uint32_t w3 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[3][j] * bmul) >> 32) >> rsh),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[3][j] * bmul) >> 32) >> rsh));
                    wo0[k] = w0; wo1[k] = w1; wo2[k] = w2; wo3[k] = w3;
                    const int32_t c0 = fpvos_cp_smuad(h0[k], w0) >> 15;
                    const int32_t c1 = fpvos_cp_smuad(h1[k], w1) >> 15;
                    const int32_t c2 = fpvos_cp_smuad(h2[k], w2) >> 15;
                    const int32_t c3 = fpvos_cp_smuad(h3[k], w3) >> 15;
                    if (c0 > 0) ant_e[0] += (uint32_t)c0;
                    if (c1 > 0) ant_e[1] += (uint32_t)c1;
                    if (c2 > 0) ant_e[2] += (uint32_t)c2;
                    if (c3 > 0) ant_e[3] += (uint32_t)c3;
                    int32_t pk = c0 + c1 + c2 + c3;
                    if (pk < 0) pk = 0;
                    if (pk > 32767) pk = 32767;
                    power_out[k] = (int16_t)pk;
                }
            } else {
                for (uint32_t j = 0u; j < na; j++) {
                    const uint32_t k = anc[j];
                    const uint32_t w0 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[0][j] * bmul) >> ush)),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[0][j] * bmul) >> ush)));
                    const uint32_t w1 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[1][j] * bmul) >> ush)),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[1][j] * bmul) >> ush)));
                    const uint32_t w2 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[2][j] * bmul) >> ush)),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[2][j] * bmul) >> ush)));
                    const uint32_t w3 = fpvos_cp_pkhbt(
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ur[3][j] * bmul) >> ush)),
                        fpvos_cp_sat16((int32_t)(((int64_t)cached_ui[3][j] * bmul) >> ush)));
                    wo0[k] = w0; wo1[k] = w1; wo2[k] = w2; wo3[k] = w3;
                    const int32_t c0 = fpvos_cp_smuad(h0[k], w0) >> 15;
                    const int32_t c1 = fpvos_cp_smuad(h1[k], w1) >> 15;
                    const int32_t c2 = fpvos_cp_smuad(h2[k], w2) >> 15;
                    const int32_t c3 = fpvos_cp_smuad(h3[k], w3) >> 15;
                    if (c0 > 0) ant_e[0] += (uint32_t)c0;
                    if (c1 > 0) ant_e[1] += (uint32_t)c1;
                    if (c2 > 0) ant_e[2] += (uint32_t)c2;
                    if (c3 > 0) ant_e[3] += (uint32_t)c3;
                    int32_t pk = c0 + c1 + c2 + c3;
                    if (pk < 0) pk = 0;
                    if (pk > 32767) pk = 32767;
                    power_out[k] = (int16_t)pk;
                }
            }
        } else {
            const uint32_t q00 = st->bq_conj[0][0], q01 = st->bq_conj[0][1], q02 = st->bq_conj[0][2], q03 = st->bq_conj[0][3];
            const uint32_t q10 = st->bq_conj[1][0], q11 = st->bq_conj[1][1], q12 = st->bq_conj[1][2], q13 = st->bq_conj[1][3];
            const uint32_t q20 = st->bq_conj[2][0], q21 = st->bq_conj[2][1], q22 = st->bq_conj[2][2], q23 = st->bq_conj[2][3];
            const uint32_t q30 = st->bq_conj[3][0], q31 = st->bq_conj[3][1], q32 = st->bq_conj[3][2], q33 = st->bq_conj[3][3];
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                const uint32_t v0 = h0[k], v1 = h1[k], v2 = h2[k], v3 = h3[k];
                int32_t ur, ui;
                ur = fpvos_cp_smlad(q03, v3, fpvos_cp_smlad(q02, v2, fpvos_cp_smlad(q01, v1, fpvos_cp_smuad(q00, v0))));
                ui = fpvos_cp_smlsdx(q03, v3, fpvos_cp_smlsdx(q02, v2, fpvos_cp_smlsdx(q01, v1, fpvos_cp_smusdx(q00, v0))));
                const uint32_t w0 = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
                ur = fpvos_cp_smlad(q13, v3, fpvos_cp_smlad(q12, v2, fpvos_cp_smlad(q11, v1, fpvos_cp_smuad(q10, v0))));
                ui = fpvos_cp_smlsdx(q13, v3, fpvos_cp_smlsdx(q12, v2, fpvos_cp_smlsdx(q11, v1, fpvos_cp_smusdx(q10, v0))));
                const uint32_t w1 = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
                ur = fpvos_cp_smlad(q23, v3, fpvos_cp_smlad(q22, v2, fpvos_cp_smlad(q21, v1, fpvos_cp_smuad(q20, v0))));
                ui = fpvos_cp_smlsdx(q23, v3, fpvos_cp_smlsdx(q22, v2, fpvos_cp_smlsdx(q21, v1, fpvos_cp_smusdx(q20, v0))));
                const uint32_t w2 = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
                ur = fpvos_cp_smlad(q33, v3, fpvos_cp_smlad(q32, v2, fpvos_cp_smlad(q31, v1, fpvos_cp_smuad(q30, v0))));
                ui = fpvos_cp_smlsdx(q33, v3, fpvos_cp_smlsdx(q32, v2, fpvos_cp_smlsdx(q31, v1, fpvos_cp_smusdx(q30, v0))));
                const uint32_t w3 = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
                wo0[k] = w0; wo1[k] = w1; wo2[k] = w2; wo3[k] = w3;
                const int32_t c0 = fpvos_cp_smuad(v0, w0) >> 15;
                const int32_t c1 = fpvos_cp_smuad(v1, w1) >> 15;
                const int32_t c2 = fpvos_cp_smuad(v2, w2) >> 15;
                const int32_t c3 = fpvos_cp_smuad(v3, w3) >> 15;
                if (c0 > 0) ant_e[0] += (uint32_t)c0;
                if (c1 > 0) ant_e[1] += (uint32_t)c1;
                if (c2 > 0) ant_e[2] += (uint32_t)c2;
                if (c3 > 0) ant_e[3] += (uint32_t)c3;
                int32_t pk = c0 + c1 + c2 + c3;
                if (pk < 0) pk = 0;
                if (pk > 32767) pk = 32767;
                power_out[k] = (int16_t)pk;
            }
        }
        /* Compute DC (q = 0) weight w_dc[0..3] & power_dc from st->h_dc[0..3] (tone 0 is slope-invariant). */
        uint32_t w_dc[4] = { 0u, 0u, 0u, 0u };
        int16_t power_dc = 0;
        {
            const uint32_t d0v = fpvos_cp_ci_u(st->h_dc[0]);
            const uint32_t d1v = fpvos_cp_ci_u(st->h_dc[1]);
            const uint32_t d2v = fpvos_cp_ci_u(st->h_dc[2]);
            const uint32_t d3v = fpvos_cp_ci_u(st->h_dc[3]);
            if (diag) {
                const int32_t dd0 = st->bq_re[0][0], dd1 = st->bq_re[1][1], dd2 = st->bq_re[2][2], dd3 = st->bq_re[3][3];
                w_dc[0] = fpvos_cp_pkhbt(fpvos_cp_sat16((dd0 * (int16_t)(d0v & 0xffffu) + rnd) >> sh),
                                         fpvos_cp_sat16((dd0 * (int16_t)(d0v >> 16) + rnd) >> sh));
                w_dc[1] = fpvos_cp_pkhbt(fpvos_cp_sat16((dd1 * (int16_t)(d1v & 0xffffu) + rnd) >> sh),
                                         fpvos_cp_sat16((dd1 * (int16_t)(d1v >> 16) + rnd) >> sh));
                w_dc[2] = fpvos_cp_pkhbt(fpvos_cp_sat16((dd2 * (int16_t)(d2v & 0xffffu) + rnd) >> sh),
                                         fpvos_cp_sat16((dd2 * (int16_t)(d2v >> 16) + rnd) >> sh));
                w_dc[3] = fpvos_cp_pkhbt(fpvos_cp_sat16((dd3 * (int16_t)(d3v & 0xffffu) + rnd) >> sh),
                                         fpvos_cp_sat16((dd3 * (int16_t)(d3v >> 16) + rnd) >> sh));
            } else {
                const uint32_t q00 = st->bq_conj[0][0], q01 = st->bq_conj[0][1], q02 = st->bq_conj[0][2], q03 = st->bq_conj[0][3];
                const uint32_t q10 = st->bq_conj[1][0], q11 = st->bq_conj[1][1], q12 = st->bq_conj[1][2], q13 = st->bq_conj[1][3];
                const uint32_t q20 = st->bq_conj[2][0], q21 = st->bq_conj[2][1], q22 = st->bq_conj[2][2], q23 = st->bq_conj[2][3];
                const uint32_t q30 = st->bq_conj[3][0], q31 = st->bq_conj[3][1], q32 = st->bq_conj[3][2], q33 = st->bq_conj[3][3];
                int32_t ur, ui;
                ur = fpvos_cp_smlad(q03, d3v, fpvos_cp_smlad(q02, d2v, fpvos_cp_smlad(q01, d1v, fpvos_cp_smuad(q00, d0v))));
                ui = fpvos_cp_smlsdx(q03, d3v, fpvos_cp_smlsdx(q02, d2v, fpvos_cp_smlsdx(q01, d1v, fpvos_cp_smusdx(q00, d0v))));
                w_dc[0] = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
                ur = fpvos_cp_smlad(q13, d3v, fpvos_cp_smlad(q12, d2v, fpvos_cp_smlad(q11, d1v, fpvos_cp_smuad(q10, d0v))));
                ui = fpvos_cp_smlsdx(q13, d3v, fpvos_cp_smlsdx(q12, d2v, fpvos_cp_smlsdx(q11, d1v, fpvos_cp_smusdx(q10, d0v))));
                w_dc[1] = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
                ur = fpvos_cp_smlad(q23, d3v, fpvos_cp_smlad(q22, d2v, fpvos_cp_smlad(q21, d1v, fpvos_cp_smuad(q20, d0v))));
                ui = fpvos_cp_smlsdx(q23, d3v, fpvos_cp_smlsdx(q22, d2v, fpvos_cp_smlsdx(q21, d1v, fpvos_cp_smusdx(q20, d0v))));
                w_dc[2] = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
                ur = fpvos_cp_smlad(q33, d3v, fpvos_cp_smlad(q32, d2v, fpvos_cp_smlad(q31, d1v, fpvos_cp_smuad(q30, d0v))));
                ui = fpvos_cp_smlsdx(q33, d3v, fpvos_cp_smlsdx(q32, d2v, fpvos_cp_smlsdx(q31, d1v, fpvos_cp_smusdx(q30, d0v))));
                w_dc[3] = fpvos_cp_pkhbt(fpvos_cp_sat16((ur + rnd) >> sh), fpvos_cp_sat16((ui + rnd) >> sh));
            }
            for (uint32_t a = 0u; a < 4u; a++) st->w_dc[a] = w_dc[a];
            int32_t pdc = (fpvos_cp_smuad(d0v, w_dc[0]) >> 15) + (fpvos_cp_smuad(d1v, w_dc[1]) >> 15)
                        + (fpvos_cp_smuad(d2v, w_dc[2]) >> 15) + (fpvos_cp_smuad(d3v, w_dc[3]) >> 15);
            if (pdc < 0) pdc = 0;
            if (pdc > 32767) pdc = 32767;
            power_dc = (int16_t)pdc;
        }
        /* Fuse optional SFO anchor rotation BEFORE the single interpolation pass. */
        uint32_t *warr[4] = { wo0, wo1, wo2, wo3 };
        if (rot_slope_q32 != 0) {
            fpvos_cp_rot_anchors_fast4(warr, n, stp, rot_slope_q32);
        }
        /* Arc-boosted SHADD16 interpolation on exact uniform `stp`-tone spans (including through DC). */
        fpvos_cp_interp_weights_fast4(warr, w_dc, n, stp);
        if (stp == 16u) {
            for (uint32_t k = 0u; k + 16u < half; k += 16u) {
                const int32_t p0 = power_out[k], p16 = power_out[k + 16u];
                const int32_t p8 = (p0 + p16) >> 1;
                const int32_t p4 = (p0 + p8) >> 1, p12 = (p8 + p16) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6  = (p4 + p8) >> 1;
                const int32_t p10 = (p8 + p12) >> 1, p14 = (p12 + p16) >> 1;
                power_out[k + 1u]  = (int16_t)((p0 + p2) >> 1);  power_out[k + 2u]  = (int16_t)p2;
                power_out[k + 3u]  = (int16_t)((p2 + p4) >> 1);  power_out[k + 4u]  = (int16_t)p4;
                power_out[k + 5u]  = (int16_t)((p4 + p6) >> 1);  power_out[k + 6u]  = (int16_t)p6;
                power_out[k + 7u]  = (int16_t)((p6 + p8) >> 1);  power_out[k + 8u]  = (int16_t)p8;
                power_out[k + 9u]  = (int16_t)((p8 + p10) >> 1); power_out[k + 10u] = (int16_t)p10;
                power_out[k + 11u] = (int16_t)((p10 + p12) >> 1); power_out[k + 12u] = (int16_t)p12;
                power_out[k + 13u] = (int16_t)((p12 + p14) >> 1); power_out[k + 14u] = (int16_t)p14;
                power_out[k + 15u] = (int16_t)((p14 + p16) >> 1);
                power_sum += 8 * (p0 + p16);
            }
            {
                const int32_t p0 = power_out[half - 16u], p16 = power_dc;
                const int32_t p8 = (p0 + p16) >> 1;
                const int32_t p4 = (p0 + p8) >> 1, p12 = (p8 + p16) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6  = (p4 + p8) >> 1;
                const int32_t p10 = (p8 + p12) >> 1, p14 = (p12 + p16) >> 1;
                power_out[half - 15u] = (int16_t)((p0 + p2) >> 1);   power_out[half - 14u] = (int16_t)p2;
                power_out[half - 13u] = (int16_t)((p2 + p4) >> 1);   power_out[half - 12u] = (int16_t)p4;
                power_out[half - 11u] = (int16_t)((p4 + p6) >> 1);   power_out[half - 10u] = (int16_t)p6;
                power_out[half - 9u]  = (int16_t)((p6 + p8) >> 1);   power_out[half - 8u]  = (int16_t)p8;
                power_out[half - 7u]  = (int16_t)((p8 + p10) >> 1);  power_out[half - 6u]  = (int16_t)p10;
                power_out[half - 5u]  = (int16_t)((p10 + p12) >> 1); power_out[half - 4u]  = (int16_t)p12;
                power_out[half - 3u]  = (int16_t)((p12 + p14) >> 1); power_out[half - 2u]  = (int16_t)p14;
                power_out[half - 1u]  = (int16_t)((p14 + p16) >> 1);
                for (uint32_t i = half - 16u; i < half; i++) power_sum += power_out[i];
            }
            {
                const int32_t p0 = power_dc, p16 = power_out[half + 15u];
                const int32_t p8 = (p0 + p16) >> 1;
                const int32_t p4 = (p0 + p8) >> 1, p12 = (p8 + p16) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6  = (p4 + p8) >> 1;
                const int32_t p10 = (p8 + p12) >> 1, p14 = (p12 + p16) >> 1;
                power_out[half + 0u]  = (int16_t)((p0 + p2) >> 1);   power_out[half + 1u]  = (int16_t)p2;
                power_out[half + 2u]  = (int16_t)((p2 + p4) >> 1);   power_out[half + 3u]  = (int16_t)p4;
                power_out[half + 4u]  = (int16_t)((p4 + p6) >> 1);   power_out[half + 5u]  = (int16_t)p6;
                power_out[half + 6u]  = (int16_t)((p6 + p8) >> 1);   power_out[half + 7u]  = (int16_t)p8;
                power_out[half + 8u]  = (int16_t)((p8 + p10) >> 1);  power_out[half + 9u]  = (int16_t)p10;
                power_out[half + 10u] = (int16_t)((p10 + p12) >> 1); power_out[half + 11u] = (int16_t)p12;
                power_out[half + 12u] = (int16_t)((p12 + p14) >> 1); power_out[half + 13u] = (int16_t)p14;
                power_out[half + 14u] = (int16_t)((p14 + p16) >> 1);
                for (uint32_t i = half; i < half + 15u; i++) power_sum += power_out[i];
            }
            for (uint32_t k = half + 15u; k + 16u < n; k += 16u) {
                const int32_t p0 = power_out[k], p16 = power_out[k + 16u];
                const int32_t p8 = (p0 + p16) >> 1;
                const int32_t p4 = (p0 + p8) >> 1, p12 = (p8 + p16) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6  = (p4 + p8) >> 1;
                const int32_t p10 = (p8 + p12) >> 1, p14 = (p12 + p16) >> 1;
                power_out[k + 1u]  = (int16_t)((p0 + p2) >> 1);  power_out[k + 2u]  = (int16_t)p2;
                power_out[k + 3u]  = (int16_t)((p2 + p4) >> 1);  power_out[k + 4u]  = (int16_t)p4;
                power_out[k + 5u]  = (int16_t)((p4 + p6) >> 1);  power_out[k + 6u]  = (int16_t)p6;
                power_out[k + 7u]  = (int16_t)((p6 + p8) >> 1);  power_out[k + 8u]  = (int16_t)p8;
                power_out[k + 9u]  = (int16_t)((p8 + p10) >> 1); power_out[k + 10u] = (int16_t)p10;
                power_out[k + 11u] = (int16_t)((p10 + p12) >> 1); power_out[k + 12u] = (int16_t)p12;
                power_out[k + 13u] = (int16_t)((p12 + p14) >> 1); power_out[k + 14u] = (int16_t)p14;
                power_out[k + 15u] = (int16_t)((p14 + p16) >> 1);
                power_sum += 8 * (p0 + p16);
            }
            power_sum += power_out[n - 1u];
        } else {
            for (uint32_t k = 0u; k + 8u < half; k += 8u) {
                const int32_t p0 = power_out[k], p8 = power_out[k + 8u];
                const int32_t p4 = (p0 + p8) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6 = (p4 + p8) >> 1;
                const int32_t p1 = (p0 + p2) >> 1, p3 = (p2 + p4) >> 1;
                const int32_t p5 = (p4 + p6) >> 1, p7 = (p6 + p8) >> 1;
                power_out[k + 1u] = (int16_t)p1; power_out[k + 2u] = (int16_t)p2;
                power_out[k + 3u] = (int16_t)p3; power_out[k + 4u] = (int16_t)p4;
                power_out[k + 5u] = (int16_t)p5; power_out[k + 6u] = (int16_t)p6;
                power_out[k + 7u] = (int16_t)p7;
                power_sum += p0 + p1 + p2 + p3 + p4 + p5 + p6 + p7;
            }
            {
                const int32_t p0 = power_out[half - 8u], p8 = power_dc;
                const int32_t p4 = (p0 + p8) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6 = (p4 + p8) >> 1;
                power_out[half - 7u] = (int16_t)((p0 + p2) >> 1); power_out[half - 6u] = (int16_t)p2;
                power_out[half - 5u] = (int16_t)((p2 + p4) >> 1); power_out[half - 4u] = (int16_t)p4;
                power_out[half - 3u] = (int16_t)((p4 + p6) >> 1); power_out[half - 2u] = (int16_t)p6;
                power_out[half - 1u] = (int16_t)((p6 + p8) >> 1);
                for (uint32_t i = half - 8u; i < half; i++) power_sum += power_out[i];
            }
            {
                const int32_t p0 = power_dc, p8 = power_out[half + 7u];
                const int32_t p4 = (p0 + p8) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6 = (p4 + p8) >> 1;
                power_out[half + 0u] = (int16_t)((p0 + p2) >> 1); power_out[half + 1u] = (int16_t)p2;
                power_out[half + 2u] = (int16_t)((p2 + p4) >> 1); power_out[half + 3u] = (int16_t)p4;
                power_out[half + 4u] = (int16_t)((p4 + p6) >> 1); power_out[half + 5u] = (int16_t)p6;
                power_out[half + 6u] = (int16_t)((p6 + p8) >> 1);
                for (uint32_t i = half; i < half + 7u; i++) power_sum += power_out[i];
            }
            for (uint32_t k = half + 7u; k + 8u < n; k += 8u) {
                const int32_t p0 = power_out[k], p8 = power_out[k + 8u];
                const int32_t p4 = (p0 + p8) >> 1;
                const int32_t p2 = (p0 + p4) >> 1, p6 = (p4 + p8) >> 1;
                const int32_t p1 = (p0 + p2) >> 1, p3 = (p2 + p4) >> 1;
                const int32_t p5 = (p4 + p6) >> 1, p7 = (p6 + p8) >> 1;
                power_out[k + 1u] = (int16_t)p1; power_out[k + 2u] = (int16_t)p2;
                power_out[k + 3u] = (int16_t)p3; power_out[k + 4u] = (int16_t)p4;
                power_out[k + 5u] = (int16_t)p5; power_out[k + 6u] = (int16_t)p6;
                power_out[k + 7u] = (int16_t)p7;
                power_sum += p0 + p1 + p2 + p3 + p4 + p5 + p6 + p7;
            }
            power_sum += power_out[n - 1u];
        }
    } else {
        for (uint32_t k = 0u; k < n; k++) {
            int32_t hr[4], hi[4];
            for (uint32_t a = 0u; a < ants; a++) {
                hr[a] = st->h[a][k].i;
                hi[a] = st->h[a][k].q;
            }
            int32_t pk = 0;
            for (uint32_t a = 0u; a < ants; a++) {
                int32_t ur = 0, ui = 0;
                for (uint32_t b = 0u; b < ants; b++) {
                    ur += st->bq_re[a][b] * hr[b] - st->bq_im[a][b] * hi[b];
                    ui += st->bq_re[a][b] * hi[b] + st->bq_im[a][b] * hr[b];
                }
                int16_t wi, wq;
                if (sh > 0) {
                    wi = fpvos_cp_sat16((ur + rnd) >> sh);
                    wq = fpvos_cp_sat16((ui + rnd) >> sh);
                } else if (sh < 0) {
                    int32_t ls = -sh;
                    int32_t vr = (ur > (32767 >> ls)) ? 32767 : (ur < (-32768 >> ls)) ? -32768 : (ur << ls);
                    int32_t vq = (ui > (32767 >> ls)) ? 32767 : (ui < (-32768 >> ls)) ? -32768 : (ui << ls);
                    wi = (int16_t)vr;
                    wq = (int16_t)vq;
                } else {
                    wi = fpvos_cp_sat16(ur);
                    wq = fpvos_cp_sat16(ui);
                }
                w_out[a][k].i = wi;
                w_out[a][k].q = wq;
                int32_t contrib = (hr[a] * wi + hi[a] * wq) >> 15;
                pk += contrib;
                if (contrib > 0) ant_e[a] += (uint32_t)contrib;
                if (rot_slope_q32 != 0) {
                    const int32_t tone = (k < half) ? ((int32_t)k - (int32_t)half) : ((int32_t)k - (int32_t)half + 1);
                    const uint32_t rot = fpvos_turn16(0u - (uint32_t)(tone * rot_slope_q32), 32767);
                    const uint32_t rw = fpvos_cp_mulc16_u(fpvos_cp_pkhbt(wi, wq), rot);
                    w_out[a][k].i = (int16_t)(rw & 0xffffu);
                    w_out[a][k].q = (int16_t)(rw >> 16);
                }
            }
            for (uint32_t a = ants; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
                if (w_out[a]) { w_out[a][k].i = 0; w_out[a][k].q = 0; }
            }
            if (pk < 0) pk = 0;
            if (pk > 32767) pk = 32767;
            power_out[k] = (int16_t)pk;
            power_sum += pk;
        }
    }

    if (st->bad_grps > 0u && (n & 7u) == 0u) {
        const uint32_t n_grp = n >> 3;
        for (uint32_t g = 0u; g < n_grp; g++) {
            const uint32_t rg = st->grp_w_q8[g];
            if (rg >= 256u) continue;
            const uint32_t k0 = g << 3;
            for (uint32_t j = 0u; j < 8u; j++) {
                const uint32_t k = k0 + j;
                for (uint32_t a = 0u; a < ants; a++) {
                    w_out[a][k].i = (int16_t)(((int32_t)w_out[a][k].i * (int32_t)rg) >> 8);
                    w_out[a][k].q = (int16_t)(((int32_t)w_out[a][k].q * (int32_t)rg) >> 8);
                }
                const int16_t op = power_out[k];
                const int16_t np_v = (int16_t)(((int32_t)op * (int32_t)rg) >> 8);
                power_out[k] = np_v;
                power_sum += (int32_t)np_v - (int32_t)op;
            }
        }
        if (power_sum < 0) power_sum = 0;
    }

    if (share_q8) {
        uint32_t tot = ant_e[0] + ant_e[1] + ant_e[2] + ant_e[3];
        for (uint32_t a = 0u; a < 4u; a++) {
            share_q8[a] = (tot > 0u) ? ((ant_e[a] * 256u + (tot >> 1)) / tot) : 0u;
        }
    }
    return power_sum;
}

static inline int32_t fpvos_cp_synth_weights(struct fpvos_cp_mrc_state *st, int recompute_beta,
                                             fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                             int16_t *power_out,
                                             uint32_t share_q8[FPVOS_CP_MRC_MAX_ANTS]) {
    return fpvos_cp_synth_weights_rot(st, recompute_beta, w_out, power_out, share_q8, 0);
}

/* ---- Single-pass per-subcarrier 4-ant MRC/IRC combiner (bit-exact C ref for CEVA-XC OP_MRC4_COMBINE) ---- */

static inline void fpvos_cp_mrc_combine_row(const fpvos_cp_ci16 *const y_in[FPVOS_CP_MRC_MAX_ANTS],
                                            const fpvos_cp_ci16 *const w_in[FPVOS_CP_MRC_MAX_ANTS],
                                            uint32_t ants, uint32_t n_tones,
                                            fpvos_cp_ci16 *z_out) {
    for (uint32_t k = 0u; k < n_tones; k++) {
        int32_t re = 0, im = 0;
        for (uint32_t a = 0u; a < ants; a++) {
            fpvos_cp_ci16 p = fpvos_cp_mulc16(y_in[a][k], w_in[a][k]);
            re += p.i;
            im += p.q;
        }
        z_out[k].i = fpvos_cp_sat16(re);
        z_out[k].q = fpvos_cp_sat16(im);
    }
}

/* ---- Full burst header estimation + weight synthesis (runs on CP once per burst) ---- */

struct fpvos_cp_header_out {
    int32_t  signs;
    int32_t  slope[2];
    int32_t  power_sum;
    int32_t  along;
    int32_t  all;
    int32_t  rate;
    int32_t  less;
    int32_t  shift;
    int32_t  due;
    uint32_t share_q8[4];
    uint32_t irc_active;
};

/* Internal helper: combine raw 4-ant tone `i` with Q15 weights `w[0..3][i]` and rotate once by `conj(rot)`.
 * Mathematically equivalent to sum_a((y_a * conj(rot)) * conj(w_a)) with 4x fewer rotations and zero intermediate sat. */
static inline uint32_t fpvos_cp_combine_lead4(const uint32_t *y0, const uint32_t *y1,
                                              const uint32_t *y2, const uint32_t *y3,
                                              const uint32_t *w0, const uint32_t *w1,
                                              const uint32_t *w2, const uint32_t *w3,
                                              uint32_t i, uint32_t rot) {
    const uint32_t u0 = w0[i], u1 = w1[i], u2 = w2[i], u3 = w3[i];
    const int32_t re = (fpvos_cp_smuad(y0[i], u0) >> 15) + (fpvos_cp_smuad(y1[i], u1) >> 15)
                     + (fpvos_cp_smuad(y2[i], u2) >> 15) + (fpvos_cp_smuad(y3[i], u3) >> 15);
    const int32_t im = (fpvos_cp_smusdx(u0, y0[i]) >> 15) + (fpvos_cp_smusdx(u1, y1[i]) >> 15)
                     + (fpvos_cp_smusdx(u2, y2[i]) >> 15) + (fpvos_cp_smusdx(u3, y3[i]) >> 15);
    const int32_t ri = (int16_t)(rot & 0xffffu), rq = (int16_t)(rot >> 16);
    return fpvos_cp_pkhbt(fpvos_cp_sat16((re * ri + im * rq) >> 15),
                          fpvos_cp_sat16((im * ri - re * rq) >> 15));
}

static const uint16_t k_fpvos_cp_says20_idx[32] = {
    885, 929, 942, 994, 998, 1004, 1018, 1048, 1104, 1131, 1134, 1277, 1297, 1305, 1323, 1342,
    1359, 1361, 1405, 1409, 1430, 1434, 1461, 1469, 1479, 1486, 1495, 1620, 1628, 1644, 1680, 1710,
};

typedef uint32_t __attribute__((may_alias)) fpvos_cp_word; /* two int16 read as one word */

/* Which of the two symbols 0 is it? `first` has symbol 0 at the anchors by the signs `is`. By the right ones an anchor and the next one turn alike all over
 * the band, whatever the channel; by the wrong ones, or without a burst, they do not. Takes the other ones only if they clearly fit, and turns `first`
 * and `sum` over for them. Only after a burst that was not surely the air unit's: the data's symbols come as fast as they are taken, so what the header
 * takes longer is never made up for, and at 40 MHz there are some 0.2 ms to spare. (Until 2026-12-28 the whole estimate was made anew for the other
 * signs, and for the first ones again: 0.85 and 1.35 ms in place of 0.5, so a single lost burst cost four and a search.) */
static inline uint32_t fpvos_cp_pick_signs(const struct fpvos_cp_mrc_state *st, fpvos_cp_ci16 (*first)[FPVOS_CP_MRC_MAX_TONES],
                                           fpvos_cp_ci16 (*sum)[FPVOS_CP_MRC_MAX_TONES], uint32_t is, uint32_t stp) {
    const uint32_t n = st->tones;
    uint16_t anc[128];
    const uint32_t na = fpvos_cp_build_anchors(n, stp, anc);
    const int8_t *s = st->sym0[is], *o = st->sym0[is ^ 1u];
    int32_t re[2] = { 0, 0 }, im[2] = { 0, 0 }, all = 0; /* of the pairs that the other signs leave as they are, and of those that they turn over */
    uint32_t was[4] = { 0u, 0u, 0u, 0u };
    int turned = 0;
    for (uint32_t ai = 0u; ai < na; ai++) {
        const uint32_t j = anc[ai];
        const int turns = s[j] != o[j], k = turns != turned;
        int32_t r = 0, q = 0, p = 0;
        for (uint32_t a = 0u; a < 4u; a++) {
            const uint32_t v = *(const fpvos_cp_word *)(const void *)&first[a][j];
            r += fpvos_cp_smuad(was[a], v) >> 10;
            q += fpvos_cp_smusdx(was[a], v) >> 10;
            p += fpvos_cp_smuad(v, v) >> 10;
            was[a] = v;
        }
        re[k] += r, im[k] += q, all += p;
        turned = turns;
    }
    const float r0 = (float)(re[0] + re[1]), q0 = (float)(im[0] + im[1]), r1 = (float)(re[0] - re[1]), q1 = (float)(im[0] - im[1]), whole = (float)all;
    const float by_is = r0 * r0 + q0 * q0, by_other = r1 * r1 + q1 * q1;
    if (!(by_other > 1.5f * by_is && by_other > 0.06f * whole * whole)) return is; /* a quarter of it: noise alone gets to a twentieth */
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t ai = 0u; ai < na; ai++) {
            const uint32_t j = anc[ai];
            if (s[j] == o[j]) continue;
            fpvos_cp_word *f = (fpvos_cp_word *)(void *)&first[a][j];
            *f = fpvos_cp_qsub16(0u, *f);
            *(fpvos_cp_word *)(void *)&sum[a][j] = *f;
        }
    }
    return is ^ 1u;
}

static inline uint32_t fpvos_cp_combine_lead4_sfo(const uint32_t *y0, const uint32_t *y1,
                                                  const uint32_t *y2, const uint32_t *y3,
                                                  const uint32_t *w0, const uint32_t *w1,
                                                  const uint32_t *w2, const uint32_t *w3,
                                                  uint32_t i, uint32_t rot,
                                                  uint32_t half, int32_t rot_slope_q32) {
    uint32_t z = fpvos_cp_combine_lead4(y0, y1, y2, y3, w0, w1, w2, w3, i, rot);
    if (rot_slope_q32 != 0) {
        const int32_t tone = (i < half) ? ((int32_t)i - (int32_t)half) : ((int32_t)i - (int32_t)half + 1);
        z = fpvos_cp_rot_tone_u(z, tone, rot_slope_q32);
    }
    return z;
}

/* Bits `from` to `to` of a hop's message, the antennas combined: to said[1] */
static inline void fpvos_cp_said_hop_rot(uint32_t m, const fpvos_cp_ci16 *const y1[4], const fpvos_cp_ci16 *const w[4],
                                         uint32_t lead1, uint32_t *so1, uint32_t from, uint32_t to,
                                         uint32_t half, int32_t rot_slope_q32) {
    const uint32_t *y1_0 = (const uint32_t *)(const void *)y1[0], *y1_1 = (const uint32_t *)(const void *)y1[1];
    const uint32_t *y1_2 = (const uint32_t *)(const void *)y1[2], *y1_3 = (const uint32_t *)(const void *)y1[3];
    const uint32_t *w0 = (const uint32_t *)(const void *)w[0], *w1 = (const uint32_t *)(const void *)w[1];
    const uint32_t *w2 = (const uint32_t *)(const void *)w[2], *w3 = (const uint32_t *)(const void *)w[3];
    const uint16_t (*at)[4] = fpvos_hop_places(5u * m);
    for (uint32_t b = from; b < to; b++) {
        for (uint32_t c = 0u; c < FPVOS_HOP_COPIES; c++) {
            const uint32_t idx = at[b][c] & 0x7fffu;
            so1[idx] = fpvos_cp_combine_lead4_sfo(y1_0, y1_1, y1_2, y1_3, w0, w1, w2, w3, idx, lead1, half, rot_slope_q32);
        }
    }
}

static inline void fpvos_cp_said_hop(uint32_t m, const fpvos_cp_ci16 *const y1[4], const fpvos_cp_ci16 *const w[4], uint32_t lead1, uint32_t *so1, uint32_t from, uint32_t to) {
    fpvos_cp_said_hop_rot(m, y1, w, lead1, so1, from, to, (m * FPVOS_BURST_TONES) >> 1, 0);
}

/* Internal helper: run channel estimation for one sym0 sign table (0 or 1).
 * For ants==4, operates strictly on the 864 active sym0 tones (even below DC, odd above DC)
 * for LEAD[0..2], BPSK voting, and 3-tap step-4 channel smoothing (~0.5 ms total on 624 MHz CP). */
static inline void fpvos_cp_est_header_once(struct fpvos_cp_mrc_state *st,
                                            const fpvos_cp_ci16 *const y_raw[3][FPVOS_CP_MRC_MAX_ANTS],
                                            const uint32_t lead[3],
                                            const fpvos_cp_ci16 *const head12[2][FPVOS_CP_MRC_MAX_ANTS],
                                            uint32_t signs, uint32_t said_mask,
                                            int32_t rot_slope_q32,
                                            fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                            int16_t *power_out,
                                            fpvos_cp_ci16 *said_out[3],
                                            struct fpvos_cp_header_out *res) {
    const uint32_t n = st->tones, half = n >> 1, ants = st->ants;
    fpvos_cp_ci16 (*first)[FPVOS_CP_MRC_MAX_TONES] = st->scratch_first;
    fpvos_cp_ci16 (*h0)[FPVOS_CP_MRC_MAX_TONES]    = st->scratch_h0;
    fpvos_cp_ci16 (*sum)[FPVOS_CP_MRC_MAX_TONES]   = st->scratch_sum;

    /* 1. Initial channel estimate per antenna from symbol 0 (fused LEAD[0] * sym0_ref on anchor tones only). */
    const int32_t l0i = (int16_t)(lead[0] & 0xffffu), l0q = (int16_t)(lead[0] >> 16);
    const int16_t p0i = (int16_t)((l0i * FPVOS_BURST_SYM0_RE - l0q * FPVOS_BURST_SYM0_IM) >> 15);
    const int16_t p0q = (int16_t)((l0i * FPVOS_BURST_SYM0_IM + l0q * FPVOS_BURST_SYM0_RE) >> 15);
    const uint32_t ref_pos = fpvos_cp_pack(p0i, p0q);
    const uint32_t ref_neg = fpvos_cp_pack((int16_t)(-p0i), (int16_t)(-p0q));
    const int8_t *s0 = st->sym0[signs];
    const int fast4 = (ants == 4u && n >= 64u && (n & 15u) == 0u);
    const uint32_t stp = (n >= 1024u) ? 16u : 8u;
    uint16_t anc[128];
    const uint32_t na = fast4 ? fpvos_cp_build_anchors(n, stp, anc) : 0u;

    const int diag = !st->irc_active;
    if (fast4) {
        /* 1. Only pre-load sym0 anchors when signs are not yet sure (skipped 99.9% of bursts!). */
        const uint32_t *y0_0 = (const uint32_t *)(const void *)y_raw[0][0];
        const uint32_t *y0_1 = (const uint32_t *)(const void *)y_raw[0][1];
        const uint32_t *y0_2 = (const uint32_t *)(const void *)y_raw[0][2];
        const uint32_t *y0_3 = (const uint32_t *)(const void *)y_raw[0][3];
        const uint32_t *y1_0 = (const uint32_t *)(const void *)y_raw[1][0];
        const uint32_t *y1_1 = (const uint32_t *)(const void *)y_raw[1][1];
        const uint32_t *y1_2 = (const uint32_t *)(const void *)y_raw[1][2];
        const uint32_t *y1_3 = (const uint32_t *)(const void *)y_raw[1][3];
        const uint32_t *y2_0 = (const uint32_t *)(const void *)y_raw[2][0];
        const uint32_t *y2_1 = (const uint32_t *)(const void *)y_raw[2][1];
        const uint32_t *y2_2 = (const uint32_t *)(const void *)y_raw[2][2];
        const uint32_t *y2_3 = (const uint32_t *)(const void *)y_raw[2][3];
        uint32_t *fa0 = (uint32_t *)(void *)first[0], *fa1 = (uint32_t *)(void *)first[1];
        uint32_t *fa2 = (uint32_t *)(void *)first[2], *fa3 = (uint32_t *)(void *)first[3];
        if (!st->sure || st->signs != signs) {
            for (uint32_t ai = 0u; ai < na; ai++) {
                const uint32_t i = anc[ai];
                const uint32_t r = s0[i] > 0 ? ref_pos : ref_neg;
                fa0[i] = fpvos_cp_mulc16_u(y0_0[i], r); fa1[i] = fpvos_cp_mulc16_u(y0_1[i], r);
                fa2[i] = fpvos_cp_mulc16_u(y0_2[i], r); fa3[i] = fpvos_cp_mulc16_u(y0_3[i], r);
            }
            signs = fpvos_cp_pick_signs(st, first, sum, signs, stp);
            s0 = st->sym0[signs];
        }

        /* 2. Burst-loaded (LDMIA) per-anchor local smoother + 4-ant BPSK vote at the 108 uniform anchors:
         *    - sym0: 5-word LDMIA per antenna over active tones (c-2, c, c+2)
         *    - sym1 & sym2: 3-word LDMIA per antenna over contiguous tones (c-1, c, c+1) so both even
         *      and odd tones are averaged with minimal phase-slope rolloff and 1 AXI burst per antenna!
         *    - 32-bit int32 accumulation for v0 + sm12 prevents any 16-bit QADD16 clipping at high power. */
        const uint32_t ld1 = lead[1], ld2 = lead[2];
        const uint32_t q00 = st->q_q12_conj[0][0], q01 = st->q_q12_conj[0][1], q02 = st->q_q12_conj[0][2], q03 = st->q_q12_conj[0][3];
        const uint32_t q10 = st->q_q12_conj[1][0], q11 = st->q_q12_conj[1][1], q12 = st->q_q12_conj[1][2], q13 = st->q_q12_conj[1][3];
        const uint32_t q20 = st->q_q12_conj[2][0], q21 = st->q_q12_conj[2][1], q22 = st->q_q12_conj[2][2], q23 = st->q_q12_conj[2][3];
        const uint32_t q30 = st->q_q12_conj[3][0], q31 = st->q_q12_conj[3][1], q32 = st->q_q12_conj[3][2], q33 = st->q_q12_conj[3][3];
        const int32_t d0 = st->q_q12_re[0][0], d1 = st->q_q12_re[1][1], d2 = st->q_q12_re[2][2], d3 = st->q_q12_re[3][3];
        uint32_t *ch0 = (uint32_t *)(void *)st->h[0], *ch1 = (uint32_t *)(void *)st->h[1];
        uint32_t *ch2 = (uint32_t *)(void *)st->h[2], *ch3 = (uint32_t *)(void *)st->h[3];

        for (uint32_t ai = 0u; ai < na; ai++) {
            const uint32_t c = anc[ai];
            const int is_hi = (c == (n - 1u));
            const int is_end = (c == 0u || is_hi);
            const uint32_t b0 = !is_end ? (c - 2u) : (is_hi ? (c - 4u) : c);
            uint32_t raw0[4][5];
            fpvos_cp_load5(y0_0 + b0, raw0[0]);
            fpvos_cp_load5(y0_1 + b0, raw0[1]);
            fpvos_cp_load5(y0_2 + b0, raw0[2]);
            fpvos_cp_load5(y0_3 + b0, raw0[3]);

            /* Active sym0 taps: interior {0,2,4} = {c-2,c,c+2}; lo {0,2,4} = {c,c+2,c+4}; hi {4,2,0} = {c,c-2,c-4}. */
            const uint32_t p_off[3] = {
                is_hi ? 4u : 0u,
                2u,
                is_hi ? 0u : 4u
            };
            uint32_t f_loc[3][4];
            for (uint32_t m = 0u; m < 3u; m++) {
                const uint32_t off = p_off[m];
                const uint32_t ref = s0[b0 + off] > 0 ? ref_pos : ref_neg;
                f_loc[m][0] = fpvos_cp_mulc16_u(raw0[0][off], ref);
                f_loc[m][1] = fpvos_cp_mulc16_u(raw0[1][off], ref);
                f_loc[m][2] = fpvos_cp_mulc16_u(raw0[2][off], ref);
                f_loc[m][3] = fpvos_cp_mulc16_u(raw0[3][off], ref);
            }
            /* Save anchor sym0 into first[0..3][c] for Step 4a coherence (zero extra SHARERAM reads!). */
            const uint32_t cm = is_end ? 0u : 1u;
            fa0[c] = f_loc[cm][0]; fa1[c] = f_loc[cm][1];
            fa2[c] = f_loc[cm][2]; fa3[c] = f_loc[cm][3];

            /* Smoothed sym0 reference at anchor c for joint 4-ant BPSK voting */
            uint32_t v0, v1, v2, v3;
            if (!is_end) {
                v0 = fpvos_cp_shadd16(f_loc[1][0], fpvos_cp_shadd16(f_loc[0][0], f_loc[2][0]));
                v1 = fpvos_cp_shadd16(f_loc[1][1], fpvos_cp_shadd16(f_loc[0][1], f_loc[2][1]));
                v2 = fpvos_cp_shadd16(f_loc[1][2], fpvos_cp_shadd16(f_loc[0][2], f_loc[2][2]));
                v3 = fpvos_cp_shadd16(f_loc[1][3], fpvos_cp_shadd16(f_loc[0][3], f_loc[2][3]));
            } else {
                v0 = fpvos_cp_smooth3_end(f_loc[0][0], f_loc[1][0], f_loc[2][0]);
                v1 = fpvos_cp_smooth3_end(f_loc[0][1], f_loc[1][1], f_loc[2][1]);
                v2 = fpvos_cp_smooth3_end(f_loc[0][2], f_loc[1][2], f_loc[2][2]);
                v3 = fpvos_cp_smooth3_end(f_loc[0][3], f_loc[1][3], f_loc[2][3]);
            }
            uint32_t u0, u1, u2, u3;
            if (diag) {
                u0 = fpvos_cp_pkhbt(fpvos_cp_sat16((d0 * (int16_t)(v0 & 0xffffu)) >> 13), fpvos_cp_sat16((d0 * (int16_t)(v0 >> 16)) >> 13));
                u1 = fpvos_cp_pkhbt(fpvos_cp_sat16((d1 * (int16_t)(v1 & 0xffffu)) >> 13), fpvos_cp_sat16((d1 * (int16_t)(v1 >> 16)) >> 13));
                u2 = fpvos_cp_pkhbt(fpvos_cp_sat16((d2 * (int16_t)(v2 & 0xffffu)) >> 13), fpvos_cp_sat16((d2 * (int16_t)(v2 >> 16)) >> 13));
                u3 = fpvos_cp_pkhbt(fpvos_cp_sat16((d3 * (int16_t)(v3 & 0xffffu)) >> 13), fpvos_cp_sat16((d3 * (int16_t)(v3 >> 16)) >> 13));
            } else {
                int32_t ur, ui;
                ur = fpvos_cp_smlad(q03, v3, fpvos_cp_smlad(q02, v2, fpvos_cp_smlad(q01, v1, fpvos_cp_smuad(q00, v0))));
                ui = fpvos_cp_smlsdx(q03, v3, fpvos_cp_smlsdx(q02, v2, fpvos_cp_smlsdx(q01, v1, fpvos_cp_smusdx(q00, v0))));
                u0 = fpvos_cp_pkhbt(fpvos_cp_sat16(ur >> 13), fpvos_cp_sat16(ui >> 13));
                ur = fpvos_cp_smlad(q13, v3, fpvos_cp_smlad(q12, v2, fpvos_cp_smlad(q11, v1, fpvos_cp_smuad(q10, v0))));
                ui = fpvos_cp_smlsdx(q13, v3, fpvos_cp_smlsdx(q12, v2, fpvos_cp_smlsdx(q11, v1, fpvos_cp_smusdx(q10, v0))));
                u1 = fpvos_cp_pkhbt(fpvos_cp_sat16(ur >> 13), fpvos_cp_sat16(ui >> 13));
                ur = fpvos_cp_smlad(q23, v3, fpvos_cp_smlad(q22, v2, fpvos_cp_smlad(q21, v1, fpvos_cp_smuad(q20, v0))));
                ui = fpvos_cp_smlsdx(q23, v3, fpvos_cp_smlsdx(q22, v2, fpvos_cp_smlsdx(q21, v1, fpvos_cp_smusdx(q20, v0))));
                u2 = fpvos_cp_pkhbt(fpvos_cp_sat16(ur >> 13), fpvos_cp_sat16(ui >> 13));
                ur = fpvos_cp_smlad(q33, v3, fpvos_cp_smlad(q32, v2, fpvos_cp_smlad(q31, v1, fpvos_cp_smuad(q30, v0))));
                ui = fpvos_cp_smlsdx(q33, v3, fpvos_cp_smlsdx(q32, v2, fpvos_cp_smlsdx(q31, v1, fpvos_cp_smusdx(q30, v0))));
                u3 = fpvos_cp_pkhbt(fpvos_cp_sat16(ur >> 13), fpvos_cp_sat16(ui >> 13));
            }

            /* Burst-load 3 contiguous tones of sym1 & sym2 (c-1, c, c+1; or c, c+1, c+2 / c-2, c-1, c at ends). */
            const uint32_t b12 = !is_end ? (c - 1u) : (is_hi ? (c - 2u) : c);
            uint32_t raw1[4][3], raw2[4][3];
            fpvos_cp_load3(y1_0 + b12, raw1[0]);
            fpvos_cp_load3(y1_1 + b12, raw1[1]);
            fpvos_cp_load3(y1_2 + b12, raw1[2]);
            fpvos_cp_load3(y1_3 + b12, raw1[3]);
            fpvos_cp_load3(y2_0 + b12, raw2[0]);
            fpvos_cp_load3(y2_1 + b12, raw2[1]);
            fpvos_cp_load3(y2_2 + b12, raw2[2]);
            fpvos_cp_load3(y2_3 + b12, raw2[3]);

            const uint32_t s_off[3] = {
                is_hi ? 2u : 0u,
                1u,
                is_hi ? 0u : 2u
            };
            int32_t s12_i[3][4], s12_q[3][4];
            for (uint32_t m = 0u; m < 3u; m++) {
                const uint32_t off = s_off[m];
                const uint32_t a0 = fpvos_cp_mulc16_u(raw1[0][off], ld1), a1 = fpvos_cp_mulc16_u(raw1[1][off], ld1);
                const uint32_t a2 = fpvos_cp_mulc16_u(raw1[2][off], ld1), a3 = fpvos_cp_mulc16_u(raw1[3][off], ld1);
                const int32_t v_1 = (fpvos_cp_smuad(a0, u0) >> 2) + (fpvos_cp_smuad(a1, u1) >> 2)
                                  + (fpvos_cp_smuad(a2, u2) >> 2) + (fpvos_cp_smuad(a3, u3) >> 2);
                const uint32_t b0v = fpvos_cp_mulc16_u(raw2[0][off], ld2), b1v = fpvos_cp_mulc16_u(raw2[1][off], ld2);
                const uint32_t b2v = fpvos_cp_mulc16_u(raw2[2][off], ld2), b3v = fpvos_cp_mulc16_u(raw2[3][off], ld2);
                const int32_t v_2 = (fpvos_cp_smuad(b0v, u0) >> 2) + (fpvos_cp_smuad(b1v, u1) >> 2)
                                  + (fpvos_cp_smuad(b2v, u2) >> 2) + (fpvos_cp_smuad(b3v, u3) >> 2);
                const uint32_t aa[4] = { a0, a1, a2, a3 };
                const uint32_t bb[4] = { b0v, b1v, b2v, b3v };
                for (uint32_t a = 0u; a < 4u; a++) {
                    int32_t ri = (int16_t)(aa[a] & 0xffffu), rq = (int16_t)(aa[a] >> 16);
                    if (v_1 < 0) { ri = -ri; rq = -rq; }
                    int32_t bi = (int16_t)(bb[a] & 0xffffu), bq = (int16_t)(bb[a] >> 16);
                    if (v_2 < 0) { ri -= bi; rq -= bq; } else { ri += bi; rq += bq; }
                    s12_i[m][a] = ri;
                    s12_q[m][a] = rq;
                }
            }
            /* Combine smoothed sym0 + smoothed sym1+sym2 in 32-bit int32 (zero intermediate QADD16 clipping),
             * scaled by 3 - sqrt(2) = 25982 / 16384 (exact smooth11 amplitude match). */
            const uint32_t v_arr[4] = { v0, v1, v2, v3 };
            uint32_t *ch_a[4] = { ch0, ch1, ch2, ch3 };
            for (uint32_t a = 0u; a < 4u; a++) {
                int32_t sm12_i, sm12_q;
                if (!is_end) {
                    sm12_i = (s12_i[0][a] + 2 * s12_i[1][a] + s12_i[2][a]) >> 2;
                    sm12_q = (s12_q[0][a] + 2 * s12_q[1][a] + s12_q[2][a]) >> 2;
                } else {
                    sm12_i = ((5 * s12_i[0][a] + 2 * s12_i[1][a] - s12_i[2][a]) * 5461) >> 15;
                    sm12_q = ((5 * s12_q[0][a] + 2 * s12_q[1][a] - s12_q[2][a]) * 5461) >> 15;
                }
                const int32_t tot_i = (int16_t)(v_arr[a] & 0xffffu) + sm12_i;
                const int32_t tot_q = (int16_t)(v_arr[a] >> 16) + sm12_q;
                const int16_t vi = fpvos_cp_sat16((tot_i * 25982) >> 14);
                const int16_t vq = fpvos_cp_sat16((tot_q * 25982) >> 14);
                ch_a[a][c] = fpvos_cp_pkhbt(vi, vq);
            }
        }
        /* 2b. Per-antenna 128-pt float CIR denoiser + 4-pt cubic DC fill (skips excluded antennas). */
        fpvos_cp_cir_denoise_all(st);
    } else {
        for (uint32_t a = 0u; a < ants; a++) {
            const uint32_t *h0in = (const uint32_t *)(const void *)y_raw[0][a];
            uint32_t *fa = (uint32_t *)(void *)first[a];
            uint32_t *sa = (uint32_t *)(void *)sum[a];
            for (uint32_t i = 0u; i < n; i++) {
                const int32_t sg = s0[i];
                if (sg == 0) {
                    fa[i] = 0u;
                    sa[i] = 0u;
                } else {
                    const uint32_t v = fpvos_cp_mulc16_u(h0in[i], sg > 0 ? ref_pos : ref_neg);
                    fa[i] = v;
                    sa[i] = v;
                }
            }
            fpvos_cp_smooth11_sym0_step4(first[a], h0[a], n);
        }
        for (uint32_t i = 0u; i < n; i++) {
            const uint32_t ei = i & ~3u;
            int32_t u0r[4], u0i[4];
            if (diag) {
                for (uint32_t a = 0u; a < ants; a++) {
                    const int32_t qd = st->q_q12_re[a][a];
                    u0r[a] = (qd * (int32_t)h0[a][ei].i) >> 12;
                    u0i[a] = (qd * (int32_t)h0[a][ei].q) >> 12;
                }
            } else {
                for (uint32_t a = 0u; a < ants; a++) {
                    const int32_t *qr = st->q_q12_re[a], *qi = st->q_q12_im[a];
                    int32_t ur = 0, ui = 0;
                    for (uint32_t b = 0u; b < ants; b++) {
                        const int32_t hr = h0[b][ei].i, hi = h0[b][ei].q;
                        ur += qr[b] * hr - qi[b] * hi;
                        ui += qr[b] * hi + qi[b] * hr;
                    }
                    u0r[a] = ur >> 12;
                    u0i[a] = ui >> 12;
                }
            }
            for (uint32_t s = 0u; s < 2u; s++) {
                int64_t vote = 0;
                for (uint32_t a = 0u; a < ants; a++) {
                    vote += (int64_t)head12[s][a][i].i * u0r[a] + (int64_t)head12[s][a][i].q * u0i[a];
                }
                const int neg = (vote < 0) ? 1 : 0;
                for (uint32_t a = 0u; a < ants; a++) {
                    int32_t vi = head12[s][a][i].i;
                    int32_t vq = head12[s][a][i].q;
                    if (neg) { vi = -vi; vq = -vq; }
                    sum[a][i].i = fpvos_cp_sat16((int32_t)sum[a][i].i + vi);
                    sum[a][i].q = fpvos_cp_sat16((int32_t)sum[a][i].q + vq);
                }
            }
        }
        for (uint32_t a = 0u; a < ants; a++) {
            fpvos_cp_smooth11_step4(sum[a], st->h[a], n, 1);
        }
        fpvos_cp_cir_denoise_all(st);
    }

    /* 3. Synthesize per-subcarrier Q15 MRC/IRC weights W[a][k] + effective power[k],
     *    fusing optional SFO lookahead rotation into the SINGLE 1,728x4 interpolation pass. */
    res->power_sum = fpvos_cp_synth_weights_rot(st, 1, w_out, power_out, res->share_q8, rot_slope_q32);

    /* 4. Combined header symbols `said[0..2]` (exact tones needed by AP sway/half/says/marks)
     *    + tone-to-tone slope + sym0 coherence (`along`/`all`).
     *    When rot_slope_q32 != 0, un-rotate sparse results by +tone * rot_slope_q32. */
    int32_t slope_r = 0, slope_i = 0, along = 0, all = 0;
    if (fast4) {
        const uint32_t *w0 = (const uint32_t *)(const void *)w_out[0];
        const uint32_t *w1 = (const uint32_t *)(const void *)w_out[1];
        const uint32_t *w2 = (const uint32_t *)(const void *)w_out[2];
        const uint32_t *w3 = (const uint32_t *)(const void *)w_out[3];
        const uint32_t *f0 = (const uint32_t *)(const void *)first[0];
        const uint32_t *f1 = (const uint32_t *)(const void *)first[1];
        const uint32_t *f2 = (const uint32_t *)(const void *)first[2];
        const uint32_t *f3 = (const uint32_t *)(const void *)first[3];
        const uint32_t *ch0 = (const uint32_t *)(const void *)st->h[0];
        const uint32_t *ch1 = (const uint32_t *)(const void *)st->h[1];
        const uint32_t *ch2 = (const uint32_t *)(const void *)st->h[2];
        const uint32_t *ch3 = (const uint32_t *)(const void *)st->h[3];
        uint32_t *so0 = (said_out && said_out[0]) ? (uint32_t *)(void *)said_out[0] : NULL;
        uint32_t *so1 = (said_out && said_out[1]) ? (uint32_t *)(void *)said_out[1] : NULL;
        uint32_t *so2 = (said_out && said_out[2]) ? (uint32_t *)(void *)said_out[2] : NULL;

        /* 4a. Symbol 0 coherence (108 uniform anchors) + exact same-half 1-tone channel slope (106 spans). */
        float ph_sr = 1.0f, ph_si = 0.0f, ph_cr = 1.0f, ph_ci = 0.0f;
        if (rot_slope_q32 != 0) {
            const uint32_t s_step = fpvos_turn16(0u - (uint32_t)((int32_t)stp * rot_slope_q32), 32767);
            const uint32_t r0 = fpvos_turn16(0u - (uint32_t)(-(int32_t)half * rot_slope_q32), 32767);
            ph_sr = (float)(int16_t)(s_step & 0xffffu) * (1.0f / 32767.0f);
            ph_si = (float)(int16_t)(s_step >> 16) * (1.0f / 32767.0f);
            ph_cr = (float)(int16_t)(r0 & 0xffffu) * (1.0f / 32767.0f);
            ph_ci = (float)(int16_t)(r0 >> 16) * (1.0f / 32767.0f);
        }
        for (uint32_t ai = 0u; ai < na; ai++) {
            const uint32_t j = anc[ai];
            uint32_t rot_u = 0u;
            if (rot_slope_q32 != 0) {
                if (j == half + stp - 1u) { ph_cr = ph_sr; ph_ci = ph_si; }
                rot_u = fpvos_cp_pkhbt(fpvos_cp_round_i16(ph_cr * 32767.0f), fpvos_cp_round_i16(ph_ci * 32767.0f));
                const float nr = ph_cr * ph_sr - ph_ci * ph_si;
                ph_ci = ph_cr * ph_si + ph_ci * ph_sr;
                ph_cr = nr;
            }
            const uint32_t u0 = w0[j], u1 = w1[j], u2 = w2[j], u3 = w3[j];
            const int32_t r0 = (fpvos_cp_smuad(f0[j], u0) >> 15) + (fpvos_cp_smuad(f1[j], u1) >> 15)
                             + (fpvos_cp_smuad(f2[j], u2) >> 15) + (fpvos_cp_smuad(f3[j], u3) >> 15);
            const int32_t q0 = (fpvos_cp_smusdx(u0, f0[j]) >> 15) + (fpvos_cp_smusdx(u1, f1[j]) >> 15)
                             + (fpvos_cp_smusdx(u2, f2[j]) >> 15) + (fpvos_cp_smusdx(u3, f3[j]) >> 15);
            uint32_t z0u = fpvos_cp_pkhbt(fpvos_cp_sat16(r0), fpvos_cp_sat16(q0));
            if (rot_slope_q32 != 0) z0u = fpvos_cp_mulc16_u(z0u, rot_u);
            const int16_t zi = (int16_t)(z0u & 0xffffu), zq = (int16_t)(z0u >> 16);
            if (so0) so0[j] = z0u;
            along += zi;
            all += (zi < 0 ? -zi : zi) + (zq < 0 ? -zq : zq);
            if (ai + 1u < na && anc[ai + 1u] == j + stp) {
                /* Exact same-half H[j+1] via 3- or 4-cycle SHADD16 linear step from span [j, j+stp]. */
                const uint32_t a0 = ch0[j], a1 = ch1[j], a2 = ch2[j], a3 = ch3[j];
                uint32_t n0 = fpvos_cp_shadd16(a0, fpvos_cp_shadd16(a0, fpvos_cp_shadd16(a0, ch0[j + stp])));
                uint32_t n1 = fpvos_cp_shadd16(a1, fpvos_cp_shadd16(a1, fpvos_cp_shadd16(a1, ch1[j + stp])));
                uint32_t n2 = fpvos_cp_shadd16(a2, fpvos_cp_shadd16(a2, fpvos_cp_shadd16(a2, ch2[j + stp])));
                uint32_t n3 = fpvos_cp_shadd16(a3, fpvos_cp_shadd16(a3, fpvos_cp_shadd16(a3, ch3[j + stp])));
                if (stp == 16u) {
                    n0 = fpvos_cp_shadd16(a0, n0); n1 = fpvos_cp_shadd16(a1, n1);
                    n2 = fpvos_cp_shadd16(a2, n2); n3 = fpvos_cp_shadd16(a3, n3);
                }
                int32_t sr_k = (fpvos_cp_smuad(n0, u0) >> 15) + (fpvos_cp_smuad(n1, u1) >> 15)
                             + (fpvos_cp_smuad(n2, u2) >> 15) + (fpvos_cp_smuad(n3, u3) >> 15);
                int32_t si_k = (fpvos_cp_smusdx(u0, n0) >> 15) + (fpvos_cp_smusdx(u1, n1) >> 15)
                             + (fpvos_cp_smusdx(u2, n2) >> 15) + (fpvos_cp_smusdx(u3, n3) >> 15);
                if (rot_slope_q32 != 0) {
                    const uint32_t sl_u = fpvos_cp_mulc16_u(fpvos_cp_pkhbt(fpvos_cp_sat16(sr_k), fpvos_cp_sat16(si_k)), rot_u);
                    sr_k = (int16_t)(sl_u & 0xffffu);
                    si_k = (int16_t)(sl_u >> 16);
                }
                slope_r += sr_k;
                slope_i += si_k;
            }
        }
        along *= (int32_t)(stp >> 1);
        all *= (int32_t)(stp >> 1);
        slope_r *= (int32_t)stp;
        slope_i *= (int32_t)stp;

        /* 4b. Sparse said[0..2]: combine raw y_head[s][0..3] with W[0..3] first, then rotate ONCE by lead[s]! */
        if (so1 && so2) {
            const uint32_t *y0_0 = (const uint32_t *)(const void *)y_raw[0][0];
            const uint32_t *y0_1 = (const uint32_t *)(const void *)y_raw[0][1];
            const uint32_t *y0_2 = (const uint32_t *)(const void *)y_raw[0][2];
            const uint32_t *y0_3 = (const uint32_t *)(const void *)y_raw[0][3];
            const uint32_t *y1_0 = (const uint32_t *)(const void *)y_raw[1][0];
            const uint32_t *y1_1 = (const uint32_t *)(const void *)y_raw[1][1];
            const uint32_t *y1_2 = (const uint32_t *)(const void *)y_raw[1][2];
            const uint32_t *y1_3 = (const uint32_t *)(const void *)y_raw[1][3];
            const uint32_t *y2_0 = (const uint32_t *)(const void *)y_raw[2][0];
            const uint32_t *y2_1 = (const uint32_t *)(const void *)y_raw[2][1];
            const uint32_t *y2_2 = (const uint32_t *)(const void *)y_raw[2][2];
            const uint32_t *y2_3 = (const uint32_t *)(const void *)y_raw[2][3];
            const uint32_t ld1 = lead[1], ld2 = lead[2];
            const int32_t rot4b = (rot_slope_q32 > 75000 || rot_slope_q32 < -75000) ? rot_slope_q32 : 0;
            for (uint32_t k = 0u; k < st->n_marks; k++) {
                const uint32_t at = st->marks[k].at;
                if (at < n) so1[at] = fpvos_cp_combine_lead4_sfo(y1_0, y1_1, y1_2, y1_3, w0, w1, w2, w3, at, ld1, half, rot4b);
                else        so2[at - n] = fpvos_cp_combine_lead4_sfo(y2_0, y2_1, y2_2, y2_3, w0, w1, w2, w3, at - n, ld2, half, rot4b);
            }
            if (said_mask & FPVOS_CP_SAID_SWAY) {
                for (uint32_t j = 0u; j < 96u; j++) {
                    uint32_t idx = (j * (n / 96u)) & ~1u;
                    if (idx >= half) idx++;
                    if (idx < n) {
                        if (so0) so0[idx] = fpvos_cp_combine_lead4_sfo(y0_0, y0_1, y0_2, y0_3, w0, w1, w2, w3, idx,
                                                                       s0[idx] > 0 ? ref_pos : ref_neg, half, rot4b);
                        so1[idx] = fpvos_cp_combine_lead4_sfo(y1_0, y1_1, y1_2, y1_3, w0, w1, w2, w3, idx, ld1, half, rot4b);
                        so2[idx] = fpvos_cp_combine_lead4_sfo(y2_0, y2_1, y2_2, y2_3, w0, w1, w2, w3, idx, ld2, half, rot4b);
                    }
                }
            }
            if (said_mask & FPVOS_CP_SAID_HALF) {
                const uint32_t half_base = 225u * st->m;
                for (uint32_t idx = half_base; idx < half_base + 128u && idx < n; idx++) {
                    so1[idx] = fpvos_cp_combine_lead4_sfo(y1_0, y1_1, y1_2, y1_3, w0, w1, w2, w3, idx, ld1, half, rot4b);
                }
            }
            if ((said_mask & FPVOS_CP_SAID_SAYS) && st->m == 4u) {
                for (uint32_t j = 0u; j < 32u; j++) {
                    const uint32_t idx = k_fpvos_cp_says20_idx[j];
                    so1[idx] = fpvos_cp_combine_lead4_sfo(y1_0, y1_1, y1_2, y1_3, w0, w1, w2, w3, idx, ld1, half, rot4b);
                }
            }
            if (said_mask & FPVOS_CP_SAID_HOP) {
                const fpvos_cp_ci16 *const w[4] = { w_out[0], w_out[1], w_out[2], w_out[3] };
                fpvos_cp_said_hop_rot(st->m, y_raw[1], w, ld1, so1, 8u, 12u, half, rot4b);
                if (!(said_mask & FPVOS_CP_SAID_HOP_LATER) && fpvos_hop_command(5u * st->m, so1) == FPVOS_HOP_COMMAND)
                    fpvos_cp_said_hop_rot(st->m, y_raw[1], w, ld1, so1, 0u, FPVOS_HOP_BITS, half, rot4b);
            }
        }
    } else {
        for (uint32_t i = 0u; i < n; i++) {
            const int32_t tone = (i < half) ? ((int32_t)i - (int32_t)half) : ((int32_t)i - (int32_t)half + 1);
            int32_t s0r = 0, s0i = 0, s1r = 0, s1i = 0, s2r = 0, s2i = 0;
            int32_t slr = 0, sli = 0;
            for (uint32_t a = 0u; a < ants; a++) {
                fpvos_cp_ci16 w = w_out[a][i];
                if (rot_slope_q32 != 0) {
                    w = fpvos_cp_half_word(fpvos_cp_rot_tone_u(fpvos_cp_ci_u(w), tone, 0 - rot_slope_q32));
                }
                const fpvos_cp_ci16 p0 = fpvos_cp_mulc16(first[a][i], w);
                const fpvos_cp_ci16 p1 = fpvos_cp_mulc16(head12[0][a][i], w);
                const fpvos_cp_ci16 p2 = fpvos_cp_mulc16(head12[1][a][i], w);
                s0r += p0.i; s0i += p0.q;
                s1r += p1.i; s1i += p1.q;
                s2r += p2.i; s2i += p2.q;
                if (i + 1u < n) {
                    const fpvos_cp_ci16 sl = fpvos_cp_mulc16(st->h[a][i + 1u], w);
                    slr += sl.i;
                    sli += sl.q;
                }
            }
            fpvos_cp_ci16 z0 = { fpvos_cp_sat16(s0r), fpvos_cp_sat16(s0i) };
            fpvos_cp_ci16 z1 = { fpvos_cp_sat16(s1r), fpvos_cp_sat16(s1i) };
            fpvos_cp_ci16 z2 = { fpvos_cp_sat16(s2r), fpvos_cp_sat16(s2i) };
            if (said_out && said_out[0]) said_out[0][i] = z0;
            if (said_out && said_out[1]) said_out[1][i] = z1;
            if (said_out && said_out[2]) said_out[2][i] = z2;
            slope_r += slr;
            slope_i += sli;
            along += z0.i;
            all += (z0.i < 0 ? -z0.i : z0.i) + (z0.q < 0 ? -z0.q : z0.q);
        }
    }
    res->signs = (int32_t)signs;
    res->slope[0] = slope_r;
    res->slope[1] = slope_i;
    res->along = along;
    res->all = all;
}

static inline void fpvos_cp_mrc_header_ex(struct fpvos_cp_mrc_state *st,
                                          const fpvos_cp_ci16 *const y_head[3][FPVOS_CP_MRC_MAX_ANTS],
                                          const uint32_t lead[3],
                                          const fpvos_comb_cov *quiet,
                                          uint32_t ants, uint32_t clip_mask, int irc_en,
                                          uint32_t signs_hint, uint32_t rates_mask,
                                          uint32_t said_mask,
                                          fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                          int16_t *power_out,
                                          fpvos_cp_ci16 *said_out[3],
                                          struct fpvos_cp_header_out *res) {
    const uint32_t n = st->tones;
    if (ants < 1u) ants = 1u;
    if (ants > FPVOS_CP_MRC_MAX_ANTS) ants = FPVOS_CP_MRC_MAX_ANTS;
    st->ants = ants;
    st->excl_mask = clip_mask;
    st->irc_active = fpvos_cp_build_precision(quiet, ants, clip_mask, irc_en, st->q_re, st->q_im);
    fpvos_cp_quantize_q(st);
    res->irc_active = st->irc_active;

    /* Apply header symbol phase LEAD[1..2] into scratch_head for non-fast4 paths (fast4 rotates in registers). */
    const fpvos_cp_ci16 *head12[2][FPVOS_CP_MRC_MAX_ANTS];
    const int fast4 = (ants == 4u && n >= 64u && (n & 15u) == 0u);
    if (!fast4) {
        for (uint32_t s = 1u; s < 3u; s++) {
            const uint32_t ld = lead[s];
            for (uint32_t a = 0u; a < ants; a++) {
                const uint32_t *ys = (const uint32_t *)(const void *)y_head[s][a];
                uint32_t *ds = (uint32_t *)(void *)st->scratch_head[s][a];
                for (uint32_t i = 0u; i < n; i++) ds[i] = fpvos_cp_mulc16_u(ys[i], ld);
                head12[s - 1u][a] = st->scratch_head[s][a];
            }
        }
    } else {
        for (uint32_t s = 0u; s < 2u; s++)
            for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++)
                head12[s][a] = y_head[s + 1u][a];
    }

    /* Scratch said buffer if caller didn't supply one (needed for rate mark detection). */
    fpvos_cp_ci16 *sp[3];
    for (uint32_t s = 0u; s < 3u; s++) {
        sp[s] = (said_out && said_out[s]) ? said_out[s] : st->scratch_said[s];
    }

    const int32_t rot_slope_q32 = (st->sfo_q32 != 0 && st->sfo_lead > 0) ? (st->sfo_lead * st->sfo_q32) : 0;
    uint32_t sg = signs_hint & 1u;
    fpvos_cp_est_header_once(st, y_head, lead, head12, sg, said_mask, rot_slope_q32, w_out, power_out, sp, res);
    sg = (uint32_t)res->signs;
    if (!fast4 && !FPVOS_SYM0_SURE(res->along, res->all)) { /* (four antennas have picked them: fpvos_cp_pick_signs()) */
        int32_t along0 = res->along, all0 = res->all;
        sg ^= 1u;
        fpvos_cp_est_header_once(st, y_head, lead, head12, sg, said_mask, rot_slope_q32, w_out, power_out, sp, res);
        if (FPVOS_SYM0_FITS(along0, all0) &&
            (int64_t)(res->along >> 11) * (all0 >> 11) < (int64_t)(along0 >> 11) * (res->all >> 11)) {
            sg ^= 1u;
            fpvos_cp_est_header_once(st, y_head, lead, head12, sg, said_mask, rot_slope_q32, w_out, power_out, sp, res);
        }
    }
    st->signs = sg;
    st->sure = FPVOS_SYM0_SURE(res->along, res->all) ? 1u : 0u;
    res->signs = (int32_t)sg;

    /* Rate detection from header marks (exact match to ar8030_burst.c header()). */
    int32_t rsum[FPVOS_BURST_RATES] = { 0, 0, 0, 0, 0, 0, 0 };
    int32_t best_r = -2147483647;
    res->rate = 1;
    for (uint32_t k = 0u; k < st->n_marks; k++) {
        uint32_t at = st->marks[k].at;
        int32_t v = sp[1u + at / n][at % n].i;
        for (uint32_t r = 0u; r < FPVOS_BURST_RATES; r++) {
            rsum[r] += ((st->marks[k].positive >> r) & 1u) ? v : -v;
        }
    }
    for (uint32_t r = 0u; r < FPVOS_BURST_RATES; r++) {
        if (((rates_mask >> r) & 1u) && rsum[r] > best_r) {
            best_r = rsum[r];
            res->rate = (int32_t)(r + 1u);
        }
    }

    /* Soft-value scaling factors (exact match to ar8030_burst.c header()). */
    /* (the DSP brings the row and the power to half their size, ar8030_burst_symbol_eq(); m = 1 is for the tests only) */
    const int32_t pwr = res->power_sum / (int32_t)st->m / (st->m > 1u ? 2 : 1);
    const int32_t mean = pwr >> 4;
    const int32_t due = ((pwr >> 9) * 21183) >> 15;
    int32_t less = (mean > 5829) ? (191010960 / mean) : 32767;
    if (res->rate == 7) less = (less * 31978) >> 15; /* MCS 10: 4/sqrt(42) */
    int32_t up = -8;
    uint64_t due2 = (uint64_t)(int64_t)due * (uint64_t)(int64_t)due;
    uint32_t high = (uint32_t)((due2 + due2 / 2u) >> 8);
    for (; up < 15 && high < (1u << 23); up++) high <<= 1;

    res->less = less;
    res->shift = up;
    res->due = due;
    st->due = due;

    /* H stays anchored at header centroid (symbol 1); published W_BUF already has sfo_lead
     * fused inside fpvos_cp_synth_weights_rot() with zero duplicate 1,728x4 interpolation. */
    st->sfo_sym = 1;
    st->w_sym = (rot_slope_q32 != 0) ? (1 + st->sfo_lead) : 1;
}

static inline void fpvos_cp_mrc_header(struct fpvos_cp_mrc_state *st,
                                       const fpvos_cp_ci16 *const y_head[3][FPVOS_CP_MRC_MAX_ANTS],
                                       const uint32_t lead[3],
                                       const fpvos_comb_cov *quiet,
                                       uint32_t ants, uint32_t clip_mask, int irc_en,
                                       uint32_t signs_hint, uint32_t rates_mask,
                                       fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                       int16_t *power_out,
                                       fpvos_cp_ci16 *said_out[3],
                                       struct fpvos_cp_header_out *res) {
    fpvos_cp_mrc_header_ex(st, y_head, lead, quiet, ants, clip_mask, irc_en,
                           signs_hint, rates_mask, FPVOS_CP_SAID_ALL,
                           w_out, power_out, said_out, res);
}

/* ---- Async sym0 full-band sparse spur scanner + per-8-tone-group outlier SINR weighting ---- */

static inline uint32_t fpvos_cp_median_u32(uint32_t *a, uint32_t n) {
    /* In-place Hoare quickselect (deterministic, O(n) avg, zero recursion/heap). */
    if (n == 0u) return 0u;
    uint32_t lo = 0u, hi = n - 1u, mid = n >> 1;
    while (lo < hi) {
        const uint32_t pivot = a[(lo + hi) >> 1];
        uint32_t i = lo, j = hi;
        while (i <= j) {
            while (a[i] < pivot) i++;
            while (a[j] > pivot) j--;
            if (i <= j) {
                const uint32_t t = a[i];
                a[i] = a[j];
                a[j] = t;
                i++;
                if (j == 0u) break;
                j--;
            }
        }
        if (j < mid) lo = i;
        if (mid < i) {
            if (j == 0u && mid == 0u) break;
            hi = j;
        }
    }
    return a[mid];
}

static inline int fpvos_cp_spur_near(const uint16_t a[2], const uint16_t b[2]) {
    if (a[0] == 0u && a[1] == 0u) return b[0] == 0u && b[1] == 0u;
    if (b[0] == 0u && b[1] == 0u) return 0;
    for (int i = 0; i < 2; i++) {
        if (a[i] == 0u) continue;
        int ok = 0;
        for (int j = 0; j < 2; j++) {
            if (b[j] == 0u) continue;
            int32_t df = (int32_t)a[i] - (int32_t)b[j];
            if (df >= -1 && df <= 1) { ok = 1; break; }
        }
        if (!ok) return 0;
    }
    return 1;
}

static inline void fpvos_cp_scan_spur(struct fpvos_cp_mrc_state *st,
                                      const fpvos_cp_ci16 *const y0[FPVOS_CP_MRC_MAX_ANTS],
                                      const fpvos_cp_ci16 *const y1[FPVOS_CP_MRC_MAX_ANTS],
                                      uint32_t lead0, uint32_t lead1,
                                      const fpvos_cp_ci16 *const w[FPVOS_CP_MRC_MAX_ANTS]) {
    if (st->tones != FPVOS_CP_MRC_MAX_TONES || !st->sure) return;
    const uint32_t n = st->tones, half = n >> 1, n_grp = n >> 3;
    const uint32_t *y0_0 = (const uint32_t *)(const void *)y0[0];
    const uint32_t *y0_1 = (const uint32_t *)(const void *)y0[1];
    const uint32_t *y0_2 = (const uint32_t *)(const void *)y0[2];
    const uint32_t *y0_3 = (const uint32_t *)(const void *)y0[3];
    const uint32_t *w0 = (const uint32_t *)(const void *)w[0];
    const uint32_t *w1 = (const uint32_t *)(const void *)w[1];
    const uint32_t *w2 = (const uint32_t *)(const void *)w[2];
    const uint32_t *w3 = (const uint32_t *)(const void *)w[3];
    fpvos_cp_ci16 *z0 = st->scratch_said[0];
    uint32_t *z0u = (uint32_t *)(void *)z0;

    uint64_t p_even = 0u, p_odd = 0u;
    for (uint32_t k = 0u; k < n; k++) {
        const uint32_t v = fpvos_cp_combine_lead4(y0_0, y0_1, y0_2, y0_3, w0, w1, w2, w3, k, lead0);
        z0u[k] = v;
        const int32_t re = (int16_t)(v & 0xffffu), im = (int16_t)(v >> 16);
        const uint64_t e = (uint64_t)(int64_t)(re * re + im * im);
        const int is_even = (k < half) ? ((k & 1u) == 0u) : ((k & 1u) == 1u);
        if (is_even) p_even += e;
        else p_odd += e;
    }

    uint32_t eo_q8 = 0xffffu;
    if (p_odd > 0u) {
        uint64_t pe = p_even, po = p_odd;
        while (pe > 0x00ffffffu || po > 0xffffffffu) { pe >>= 1; po >>= 1; }
        if (po == 0u) {
            eo_q8 = 0xffffu;
        } else {
            const uint32_t r = ((uint32_t)pe << 8) / (uint32_t)po;
            eo_q8 = (r > 0xffffu) ? 0xffffu : r;
        }
    }
    st->sym0_eo_q8 = eo_q8;

    /* Part A: Per-8-tone-group odd-tone outlier SINR weighting.
     * Broadband TX AM+PM spurs lift all groups uniformly (v[g] <= 8 * med), so no false downweight. */
    uint32_t g_var[FPVOS_CP_MRC_MAX_TONES / 8u];
    uint32_t g_tmp[FPVOS_CP_MRC_MAX_TONES / 8u];
    for (uint32_t g = 0u; g < n_grp; g++) {
        const uint32_t k0 = (g << 3) + (g < (half >> 3) ? 1u : 0u);
        uint32_t s = 0u;
        for (uint32_t j = 0u; j < 8u; j += 2u) {
            const int32_t re = z0[k0 + j].i, im = z0[k0 + j].q;
            s += ((uint32_t)(re * re + im * im)) >> 8;
        }
        g_var[g] = s;
        g_tmp[g] = s;
    }
    const uint32_t med_v = fpvos_cp_median_u32(g_tmp, n_grp);
    uint16_t bad = 0u;
    for (uint32_t g = 0u; g < n_grp; g++) {
        uint16_t rg = 256u;
        if (med_v > 0u && g_var[g] > 8u * med_v) {
            uint32_t q = (256u * med_v) / g_var[g];
            if (q < 32u) q = 32u;
            if (q > 256u) q = 256u;
            rg = (uint16_t)q;
            bad++;
        }
        st->grp_w_q8[g] = rg;
    }
    st->bad_grps = bad;

    /* Part B: Full-band sparse odd-lag spur scan on sym0 (d = 13, 15, ..., 431). */
    uint16_t cand[2] = { 0u, 0u };
    if (eo_q8 < 32768u && p_even > 0u && p_odd > 0u) {
        const int8_t *s0 = st->sym0[st->signs & 1u];
        uint16_t od_sub[216];
        uint32_t n_sub = 0u;
        for (uint32_t k = 1u; k < half; k += 8u) od_sub[n_sub++] = (uint16_t)k;
        for (uint32_t k = half; k < n; k += 8u) od_sub[n_sub++] = (uint16_t)k;

        uint64_t best_sc = 0u;
        uint16_t d_pk = 0u;
        uint32_t scores[210];
        uint32_t n_lag = 0u;
        for (uint32_t d = FPVOS_BEND_SPUR_MIN; d <= FPVOS_BEND_SPUR_MAX; d += 2u) {
            int32_t pr = 0, pi = 0, mr = 0, mi = 0;
            int32_t cp_cnt = 0, cm_cnt = 0;
            for (uint32_t i = 0u; i < n_sub; i++) {
                const uint32_t k = od_sub[i];
                const int lo_side = (k < half);
                const int32_t zr = z0[k].i, zi = z0[k].q;
                if (k + d < n && (lo_side == ((k + d) < half))) {
                    const int32_t sg = s0[k + d];
                    pr += zr * sg;
                    pi += zi * sg;
                    cp_cnt++;
                }
                if (k >= d && (lo_side == ((k - d) < half))) {
                    const int32_t sg = s0[k - d];
                    mr += zr * sg;
                    mi += zi * sg;
                    cm_cnt++;
                }
            }
            const int32_t p_re = cp_cnt ? (pr / cp_cnt) : 0;
            const int32_t p_im = cp_cnt ? (pi / cp_cnt) : 0;
            const int32_t m_re = cm_cnt ? (mr / cm_cnt) : 0;
            const int32_t m_im = cm_cnt ? (mi / cm_cnt) : 0;
            const uint64_t sc = (uint64_t)(int64_t)p_re * (uint64_t)(int64_t)p_re
                              + (uint64_t)(int64_t)p_im * (uint64_t)(int64_t)p_im
                              + (uint64_t)(int64_t)m_re * (uint64_t)(int64_t)m_re
                              + (uint64_t)(int64_t)m_im * (uint64_t)(int64_t)m_im;
            scores[n_lag++] = (sc > 0xffffffffu) ? 0xffffffffu : (uint32_t)sc;
            if (sc > best_sc) {
                best_sc = sc;
                d_pk = (uint16_t)d;
            }
        }
        const uint32_t med_sc = fpvos_cp_median_u32(scores, n_lag);
        if (d_pk >= FPVOS_BEND_SPUR_MIN && best_sc > 6u * (uint64_t)(med_sc ? med_sc : 1u)) {
            /* Tie-break adjacent even lag in {d_pk - 1, d_pk + 1} via sym1 BPSK residual. */
            const uint32_t *y1_0 = (const uint32_t *)(const void *)y1[0];
            const uint32_t *y1_1 = (const uint32_t *)(const void *)y1[1];
            const uint32_t *y1_2 = (const uint32_t *)(const void *)y1[2];
            const uint32_t *y1_3 = (const uint32_t *)(const void *)y1[3];
            fpvos_cp_ci16 *z1 = st->scratch_said[1];
            uint32_t *z1u = (uint32_t *)(void *)z1;
            int32_t sum_abs = 0;
            for (uint32_t k = 0u; k < n; k++) {
                z1u[k] = fpvos_cp_combine_lead4(y1_0, y1_1, y1_2, y1_3, w0, w1, w2, w3, k, lead1);
                const int32_t re = z1[k].i;
                sum_abs += re < 0 ? -re : re;
            }
            const int32_t mean_re = sum_abs / (int32_t)n;
            uint64_t best_adj = 0u;
            uint16_t d_adj = 0u;
            for (int side = -1; side <= 1; side += 2) {
                const int32_t dn = (int32_t)d_pk + side;
                if (dn < (int32_t)FPVOS_BEND_SPUR_MIN || dn > (int32_t)FPVOS_BEND_SPUR_MAX) continue;
                const uint32_t d = (uint32_t)dn;
                int32_t pr = 0, pi = 0, mr = 0, mi = 0;
                int32_t cp_cnt = 0, cm_cnt = 0;
                for (uint32_t k = 0u; k < half - d; k += 2u) {
                    const int32_t s_a = (z1[k].i >= 0) ? 1 : -1;
                    const int32_t s_b = (z1[k + d].i >= 0) ? 1 : -1;
                    const int32_t ra_r = z1[k].i - s_a * mean_re, ra_i = z1[k].q;
                    const int32_t rb_r = z1[k + d].i - s_b * mean_re, rb_i = z1[k + d].q;
                    pr += ra_r * s_b; pi += ra_i * s_b; cp_cnt++;
                    mr += rb_r * s_a; mi += rb_i * s_a; cm_cnt++;
                }
                for (uint32_t k = half; k < n - d; k += 2u) {
                    const int32_t s_a = (z1[k].i >= 0) ? 1 : -1;
                    const int32_t s_b = (z1[k + d].i >= 0) ? 1 : -1;
                    const int32_t ra_r = z1[k].i - s_a * mean_re, ra_i = z1[k].q;
                    const int32_t rb_r = z1[k + d].i - s_b * mean_re, rb_i = z1[k + d].q;
                    pr += ra_r * s_b; pi += ra_i * s_b; cp_cnt++;
                    mr += rb_r * s_a; mi += rb_i * s_a; cm_cnt++;
                }
                const int32_t p_re = cp_cnt ? (pr / cp_cnt) : 0;
                const int32_t p_im = cp_cnt ? (pi / cp_cnt) : 0;
                const int32_t m_re = cm_cnt ? (mr / cm_cnt) : 0;
                const int32_t m_im = cm_cnt ? (mi / cm_cnt) : 0;
                const uint64_t sc = (uint64_t)(int64_t)p_re * (uint64_t)(int64_t)p_re
                                  + (uint64_t)(int64_t)p_im * (uint64_t)(int64_t)p_im
                                  + (uint64_t)(int64_t)m_re * (uint64_t)(int64_t)m_re
                                  + (uint64_t)(int64_t)m_im * (uint64_t)(int64_t)m_im;
                if (sc > best_adj) {
                    best_adj = sc;
                    d_adj = (uint16_t)d;
                }
            }
            if (d_adj == 0u || d_pk < d_adj) { cand[0] = d_pk; cand[1] = d_adj; }
            else { cand[0] = d_adj; cand[1] = d_pk; }
        }
    }

    /* 2-scan hysteresis. */
    if (cand[0] == 0u && cand[1] == 0u) {
        st->spur_hits = 0u;
        st->spur_cand[0] = st->spur_cand[1] = 0u;
        if (st->spur_miss < 2u) st->spur_miss++;
        if (st->spur_miss >= 2u) st->spur_active[0] = st->spur_active[1] = 0u;
    } else {
        st->spur_miss = 0u;
        if (fpvos_cp_spur_near(cand, st->spur_cand) || fpvos_cp_spur_near(cand, st->spur_active)) {
            if (st->spur_hits < 2u) st->spur_hits++;
            if (st->spur_hits >= 2u || (st->spur_active[0] != 0u && fpvos_cp_spur_near(cand, st->spur_active))) {
                st->spur_active[0] = cand[0];
                st->spur_active[1] = cand[1];
            }
        } else {
            st->spur_hits = 1u;
        }
        st->spur_cand[0] = cand[0];
        st->spur_cand[1] = cand[1];
    }
}
#endif /* FPVOS_CP_MRC_H */
