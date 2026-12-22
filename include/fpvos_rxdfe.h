/*
 * fpvos_rxdfe.h — the stock L1C's live RXDFE settings, read only (join --rxdfe-report).
 *
 * Which DC removal and IQ correction the receiver runs with is decided per slot by the stock L1C (s2-docs 05). These
 * read its last RXDFE descriptor of each path and the boot calibration the correction comes from.
 */
#ifndef FPVOS_RXDFE_H
#define FPVOS_RXDFE_H

#include <stdint.h>

#define FPVOS_RXDFE_DESC_WORDS   40u    /* 0xa0 bytes */
#define FPVOS_RXDFE_DESC_RING    32u    /* descriptors per path */
#define FPVOS_RXDFE_PATH_STRIDE  (FPVOS_RXDFE_DESC_RING * FPVOS_RXDFE_DESC_WORDS * 4u)
#define FPVOS_RXDFE_CAL_BANDS    3u     /* 2.4, 5.2, 5.8 GHz */
#define FPVOS_RXDFE_CAL_WORDS    (FPVOS_RXDFE_CAL_BANDS * 0x120u / 4u + 0x24u) /* the last entry ends 0x90 bytes further on */

typedef struct {
    uint8_t  dc_bypass;     /* w[6] bit 22 */
    uint8_t  iq_bypass;     /* w[6] bits 20 and 21; 3 = no correction */
    uint8_t  iq_mode;       /* w[12] */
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

#endif
