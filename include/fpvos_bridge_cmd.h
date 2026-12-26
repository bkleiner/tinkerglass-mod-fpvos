/*
 * fpvos_bridge_cmd.h — the commands of our AP firmware over USB (dsp/m7/ap_fpvos.c), and which of them may be sent again.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_BRIDGE_CMD_H
#define FPVOS_BRIDGE_CMD_H

#include <stdint.h>

#define FPVS_MAGIC          0x53565046u
#define FPVS_CMD_RDSHM      2u
#define FPVS_CMD_TUNE_5G    4u
#define FPVS_CMD_WRSHM         8u
#define FPVS_CMD_TX_INFO       11u
#define FPVS_CMD_TX_STAGE      12u
#define FPVS_CMD_L1C_STAT      15u
#define FPVS_CMD_STREAM_FIQ    16u
#define FPVS_CMD_RFC_SPLICE    17u
#define FPVS_CMD_TX_STAGE_AT   18u
#define FPVS_CMD_SCHED_CTL     19u
#define FPVS_CMD_STREAM_DUPLEX 20u
#define FPVS_CMD_DSP_CTL       21u
#define FPVS_CMD_TX_PWR        22u
#define FPVS_TX_PWR_OP_QUERY   0u
#define FPVS_TX_PWR_OP_INIT    1u
#define FPVS_TX_PWR_OP_SET     2u
#define FPVS_TX_PWR_OP_CAL_SET 3u
#define FPVS_TX_PWR_OP_LOOPBACK 4u
#define FPVS_SCHED_OP_CONFIG   1u
#define FPVS_SCHED_OP_START    2u
#define FPVS_SCHED_OP_ANCHOR   3u
#define FPVS_SCHED_OP_STOP     4u
#define FPVS_SCHED_OP_STATUS   5u
#define FPVS_SCHED_OP_READY    6u
#define FPVS_DUPLEX_MAGIC      0x57505646u

/* How far a command got before it failed. */
enum {
    FPVS_FAIL_UNSENT = 0, /* the request did not leave: the AP knows nothing of it */
    FPVS_FAIL_DATA,       /* the request left, its data only in part: the AP waits 3 s for the rest and takes whatever comes for it */
    FPVS_FAIL_ANSWER      /* all of it left: the AP has most likely run it, and the answer was damaged or did not come */
};

/* For the AP's answer to a command whose data stopped (it gives up after 3000 ms). */
#define FPVS_DATA_GIVE_UP_MS 3500

/* A second run of the command does the same as the first: reads, and writes of the same bytes to the same place.
 * Not so the splice, and what sets the transmit scheduler: a second start moves the anchor of one that runs. */
static inline int fpvs_cmd_repeats(uint32_t cmd, uint32_t a0) {
    if (cmd == FPVS_CMD_RFC_SPLICE) return 0;
    if (cmd == FPVS_CMD_SCHED_CTL) return a0 == FPVS_SCHED_OP_STOP || a0 == FPVS_SCHED_OP_STATUS;
    if (cmd == FPVS_CMD_TX_PWR) return a0 != FPVS_TX_PWR_OP_LOOPBACK;
    return 1;
}

/* Whether to send a failed command again. Never right after its data stopped: the AP would take the new request for the rest
 * of the data and answer that all is well. */
static inline int fpvs_cmd_again(uint32_t cmd, uint32_t a0, int fail) {
    if (fail == FPVS_FAIL_UNSENT) return 1;
    if (fail == FPVS_FAIL_DATA) return 0;
    return fpvs_cmd_repeats(cmd, a0);
}

#endif
