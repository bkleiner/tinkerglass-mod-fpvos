/*
 * fpvos_bridge_cmd_test.c — which commands to the AP are sent again after a failure (include/fpvos_bridge_cmd.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include "fpvos_bridge_cmd.h"

#include <assert.h>
#include <stdio.h>

int main(void) {
    static const uint32_t all[] = { FPVS_CMD_RDSHM, FPVS_CMD_TUNE_5G, FPVS_CMD_WRSHM, FPVS_CMD_TX_INFO, FPVS_CMD_TX_STAGE,
                                    FPVS_CMD_L1C_STAT, FPVS_CMD_RFC_SPLICE, FPVS_CMD_TX_STAGE_AT, FPVS_CMD_SCHED_CTL,
                                    FPVS_CMD_DSP_CTL };
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; i++) {
        for (uint32_t op = 0; op < 8u; op++) {
            assert(fpvs_cmd_again(all[i], op, FPVS_FAIL_UNSENT)); /* the AP never saw it */
            assert(!fpvs_cmd_again(all[i], op, FPVS_FAIL_DATA));  /* it would take the request for the missing data */
        }
    }

    /* the answer was lost: the AP has run it once already */
    assert(fpvs_cmd_again(FPVS_CMD_RDSHM, 0x24000000u, FPVS_FAIL_ANSWER));
    assert(fpvs_cmd_again(FPVS_CMD_WRSHM, 0x24000000u, FPVS_FAIL_ANSWER));
    assert(fpvs_cmd_again(FPVS_CMD_TX_STAGE_AT, 0u, FPVS_FAIL_ANSWER));
    assert(fpvs_cmd_again(FPVS_CMD_DSP_CTL, 1u, FPVS_FAIL_ANSWER));
    assert(!fpvs_cmd_again(FPVS_CMD_RFC_SPLICE, 2u, FPVS_FAIL_ANSWER));
    assert(!fpvs_cmd_again(FPVS_CMD_SCHED_CTL, FPVS_SCHED_OP_CONFIG, FPVS_FAIL_ANSWER));
    assert(!fpvs_cmd_again(FPVS_CMD_SCHED_CTL, FPVS_SCHED_OP_START, FPVS_FAIL_ANSWER));
    assert(!fpvs_cmd_again(FPVS_CMD_SCHED_CTL, FPVS_SCHED_OP_ANCHOR, FPVS_FAIL_ANSWER));
    assert(!fpvs_cmd_again(FPVS_CMD_SCHED_CTL, FPVS_SCHED_OP_READY, FPVS_FAIL_ANSWER));
    assert(fpvs_cmd_again(FPVS_CMD_SCHED_CTL, FPVS_SCHED_OP_STOP, FPVS_FAIL_ANSWER));
    assert(fpvs_cmd_again(FPVS_CMD_SCHED_CTL, FPVS_SCHED_OP_STATUS, FPVS_FAIL_ANSWER));

    printf("fpvos_bridge_cmd_test: OK\n");
    return 0;
}
