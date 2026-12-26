/*
 * fpvos_tx_cal.h — Zero-emission internal RFIC1 TX->RX loopback calibration
 *                  (TX LO leakage + TX IQMC with LO-flip TX/RX separation)
 *                  and stock-faithful TX safety audit CLI (`fpvos_view tx-safe`).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_TX_CAL_H
#define FPVOS_TX_CAL_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_l1c_lite.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  flags;        /* FPVOS_TX_CAL_* applied */
    int16_t  c_phase;      /* calibrated 12-bit signed TX IQMC phase cross-term */
    uint16_t g_q;          /* calibrated 14-bit TX IQMC Q-path amplitude */
    int16_t  dc_i;         /* calibrated 12-bit signed TX DC / LO-leakage I */
    int16_t  dc_q;         /* calibrated 12-bit signed TX DC / LO-leakage Q */
    double   lo_before_dbc;
    double   lo_after_dbc;
    double   irr_before_db;
    double   irr_after_db;
    double   rx_iq_floor_db;
} fpvos_tx_cal_result;

/* Format FPVOS_TX_REJ_* bitmask into a human-readable string ("OK" if 0). */
void fpvos_tx_fmt_reject(uint32_t rej, char *buf, size_t cap);

/* Parse region specifier ("auto", "ce", "fcc", or "0".."14").
 * For "auto", sets *is_auto = 1 and returns auto-detected block. Returns 0 on success. */
int fpvos_tx_parse_region(const char *s, uint32_t *out_blk, int *is_auto, char cc_out[4]);

/* Run zero-emission internal RFIC1 TX->RX loopback calibration (0x5200c814 == 0x00 verified
 * on every burst). Programs volatile TXDFE IQMC + TX DC trims into L1C and exits loopback.
 * Caller must re-tune normal RX afterwards. Returns 0 on success. */
int fpvos_tx_cal_run(uint8_t lane, int32_t rx_gain_db, int verbose, fpvos_tx_cal_result *out);

/* `fpvos_view tx-safe` subcommand (100% dry-run / PA-OFF audit, solver, and loopback cal). */
int cmd_tx_safe(int argc, char **argv);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_TX_CAL_H */
