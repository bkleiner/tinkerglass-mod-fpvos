/*
 * fpvos_rxdfe.h — Sparrow2 RXDFE descriptor helpers, HW DCOC/IQMC guards, and the RX offsets of rf_nvram.bin.
 *
 * Freestanding header (zero libc dependencies beyond stddef.h/stdint.h) shared by the
 * Cortex-M7 L1C bridge, fpvos_view join (--rxdfe-report), and host unit tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_RXDFE_H
#define FPVOS_RXDFE_H

#include <stddef.h>
#include <stdint.h>

#define FPVOS_RXDFE_DESC_WORDS     40u    /* 0xa0 bytes */
#define FPVOS_RXDFE_DESC_RING      32u    /* descriptors per path */
#define FPVOS_RXDFE_PATH_STRIDE    (FPVOS_RXDFE_DESC_RING * FPVOS_RXDFE_DESC_WORDS * 4u)
#define FPVOS_RXDFE_CAL_BANDS      3u     /* 2.4, 5.2, 5.8 GHz */
#define FPVOS_RXDFE_CAL_BAND_5G8   2u     /* Band 2 = 5.8 GHz */
#define FPVOS_RXDFE_CAL_WORDS      (FPVOS_RXDFE_CAL_BANDS * 0x120u / 4u + 0x24u) /* the last entry ends 0x90 bytes further on */

/* RXDFE descriptor word 6 (+0x18) & word 13 (+0x34) hardware DCOC / IQMC bits */
#define FPVOS_RXDFE_W6_DC_BYPASS   (1u << 22) /* 0x00400000: 0 = HW digital DCOC on, 1 = bypassed */
#define FPVOS_RXDFE_W6_IQ_BYPASS   (3u << 20) /* 0x00300000: 0 = HW IQMC on, 3 = bypassed */
#define FPVOS_RXDFE_W10_IDENTITY   0x01ff0000u /* 4-tap fractional delay FIR unity pass-through */
#define FPVOS_RXDFE_W13_IQ_EN      0x80000000u
#define FPVOS_RXDFE_IQ_G0_UNITY    2048u
#define FPVOS_RXDFE_IQ_G0_MIN      1024u  /* 0.5x unity: reject zero/corrupt boot calibration */
#define FPVOS_RXDFE_IQ_G0_MAX      3072u  /* 1.5x unity */

typedef struct {
    uint8_t  dc_bypass;     /* w[6] bit 22 */
    uint8_t  iq_bypass;     /* w[6] bits 20 and 21; 3 = no correction */
    uint8_t  iq_mode;       /* w[12][2:0] */
    uint8_t  out_mode;      /* w[7][31:29]: 6 = raw time-domain IQ banks, 7 = stock O4 */
    uint8_t  sh0, sh1, sh2, sh3; /* w[7] pipeline stage right-shifts */
    uint16_t c10, c11, c00, c01, coeff;
    int16_t  g1;            /* w[13][27:16], signed: I into Q, 2048 = 1 */
    uint16_t g0;            /* w[13][13:0]: gain of Q, 2048 = 1 */
    int16_t  dc_i, dc_q;    /* w[9]: start values */
} fpvos_rxdfe_info;

typedef struct {
    uint8_t  valid, mode;
    int16_t  g1;
    uint16_t g0;
} fpvos_rxdfe_cal;

static inline int16_t fpvos_rxdfe_s12(uint32_t v) { return (int16_t)((int32_t)((v & 0xfffu) ^ 0x800u) - 0x800); }

/* Offset of the descriptor a path was given last; next_idx is where the L1C will write the next one. */
static inline uint32_t fpvos_rxdfe_last_off(uint32_t path, uint32_t next_idx) {
    return path * FPVOS_RXDFE_PATH_STRIDE +
           ((next_idx + FPVOS_RXDFE_DESC_RING - 1u) % FPVOS_RXDFE_DESC_RING) * FPVOS_RXDFE_DESC_WORDS * 4u;
}

static inline void fpvos_rxdfe_decode(const uint32_t d[FPVOS_RXDFE_DESC_WORDS], fpvos_rxdfe_info *o) {
    o->dc_bypass = (uint8_t)((d[6] >> 22) & 1u);
    o->iq_bypass = (uint8_t)((d[6] >> 20) & 3u);
    o->iq_mode   = (uint8_t)(d[12] & 7u);
    o->out_mode  = (uint8_t)((d[7] >> 29) & 7u);
    o->sh0 = (uint8_t)((d[7] >> 12) & 0xfu);
    o->sh1 = (uint8_t)((d[7] >> 16) & 0xfu);
    o->sh2 = (uint8_t)((d[7] >> 20) & 0xfu);
    o->sh3 = (uint8_t)((d[7] >> 24) & 0xfu);
    o->c00 = (uint16_t)(d[10] & 0x3ffu); o->c01 = (uint16_t)((d[10] >> 16) & 0x3ffu);
    o->c10 = (uint16_t)(d[11] & 0x3ffu); o->c11 = (uint16_t)((d[11] >> 16) & 0x3ffu);
    o->coeff = (uint16_t)((d[12] >> 16) & 0x3fffu);
    o->g1 = fpvos_rxdfe_s12(d[13] >> 16);
    o->g0 = (uint16_t)(d[13] & 0x3fffu);
    o->dc_i = fpvos_rxdfe_s12(d[9]);
    o->dc_q = fpvos_rxdfe_s12(d[9] >> 16);
}

/* One entry of the boot calibration; t starts at TG_S2DSP_L1C_IQ_CAL_SHM. */
static inline void fpvos_rxdfe_cal_entry(const uint32_t t[FPVOS_RXDFE_CAL_WORDS], uint32_t band, uint32_t ant,
                                         fpvos_rxdfe_cal *o) {
    const uint32_t *e = t + (band * 0x120u + ant * 0x24u + 0x90u) / 4u;
    o->mode  = (uint8_t)(e[0] & 0xffu);
    o->g1    = fpvos_rxdfe_s12(e[5]);
    o->g0    = (uint16_t)(e[6] & 0x3fffu);
    o->valid = (e[8] & 0xffffu) != 0u;
}

static inline int fpvos_rxdfe_g0_sane(uint32_t g0) {
    return g0 >= FPVOS_RXDFE_IQ_G0_MIN && g0 <= FPVOS_RXDFE_IQ_G0_MAX;
}

static inline int fpvos_rxdfe_cal_valid(const fpvos_rxdfe_cal *cal) {
    return cal != NULL && cal->valid != 0u && fpvos_rxdfe_g0_sane(cal->g0);
}

/* Enforce HW RXDFE digital DCOC and boot-calibrated IQMC invariants on a live descriptor:
 *   - DCOC (d[6] bit 22): always enabled.
 *   - IQMC (d[6] bits 21:20, d[10..13]):
 *       * if stock L1C already enabled IQMC with sane g0, preserve stock's full d[10..13]
 *         (including its 4-tap fractional delay FIR);
 *       * if bypassed (or g0 is invalid/zero), populate d[10..13] from valid boot cal and enable;
 *       * if no valid boot cal exists, force IQMC bypass so hardware never multiplies Q by 0. */
static inline void fpvos_rxdfe_apply_hw_cal(volatile uint32_t *d, const fpvos_rxdfe_cal *cal) {
    uint32_t w6 = d[6] & ~FPVOS_RXDFE_W6_DC_BYPASS;

    if ((w6 & FPVOS_RXDFE_W6_IQ_BYPASS) == 0u && fpvos_rxdfe_g0_sane(d[13] & 0x3fffu)) {
        /* Stock L1C already populated valid IQMC + 4-tap fractional delay FIR: keep untouched. */
    } else if (fpvos_rxdfe_cal_valid(cal)) {
        d[10] = FPVOS_RXDFE_W10_IDENTITY;
        d[11] = 0u;
        d[12] = (d[12] & ~7u) | ((uint32_t)cal->mode & 7u);
        d[13] = FPVOS_RXDFE_W13_IQ_EN
              | (((uint32_t)(uint16_t)cal->g1 & 0xfffu) << 16)
              | ((uint32_t)cal->g0 & 0x3fffu);
        w6 &= ~FPVOS_RXDFE_W6_IQ_BYPASS;
    } else {
        w6 |= FPVOS_RXDFE_W6_IQ_BYPASS;
    }
    d[6] = w6;
}

/* Decode the 4 signed int8 Band 4 per-antenna RX offsets at rf_nvram.bin + 0x2c (0x7300282c). */
static inline void fpvos_rfnvram_b4_rx_off(uint32_t word, int8_t out[4]) {
    for (uint32_t a = 0u; a < 4u; a++) out[a] = (int8_t)((word >> (a * 8u)) & 0xffu);
}

#endif
