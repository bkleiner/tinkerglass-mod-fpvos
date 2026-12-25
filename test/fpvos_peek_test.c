/* fpvos_peek.h: the samples' place in a slot, and that only a slot that has them says so
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fpvos_peek.h"

int main(void) {
    static uint32_t slot[FPVOS_BURST_SLOT / 4], kept[12 * 2048], bend[FPVOS_BEND_WORDS];
    static uint8_t seen[12 * 2048];
    const int32_t w[4][2] = { { 1, -2 }, { 3, -4 }, { 5, -6 }, { 7, -8 } }, p[4] = { 9, 10, 11, 12 };
    for (uint32_t i = 0; i < 12u * 2048u; i++) kept[i] = i;
    for (uint32_t i = 0; i < FPVOS_BEND_WORDS; i++) bend[i] = 1000u + i;
    for (uint32_t n = 0; n < 48u; n++) {
        const uint32_t where = fpvos_peek_where(n), k = where & 0xffffu, from = where >> 16;
        assert(k >= 15u && k < 27u && from + FPVOS_PEEK_SAMPLES <= 2048u);
        memset(slot, 0xee, sizeof slot);
        slot[0] = 77u + n, slot[7] = FPVOS_BURST_BYTES, slot[16 + FPVOS_BURST_RATE] = FPVOS_PEEK_RATE;
        assert(!fpvos_peek_there(slot));
        fpvos_peek_put(slot + 16, 77u + n, where, kept, bend, w, p, 5u, -6);
        assert(fpvos_peek_there(slot));
        const uint32_t *at = slot + 16 + FPVOS_PEEK_AT;
        for (uint32_t i = 0; i < FPVOS_PEEK_SAMPLES; i++) {
            assert(at[FPVOS_PEEK_INFO + i] == (k - 15u) * 2048u + from + i);
            seen[at[FPVOS_PEEK_INFO + i]] = 1u;
        }
        assert(at[FPVOS_PEEK_TIMES] == 5u && (int32_t)at[FPVOS_PEEK_STEP] == -6 && at[FPVOS_PEEK_BEND + FPVOS_BEND_WORDS - 1] == 999u + FPVOS_BEND_WORDS);
        assert((int32_t)at[FPVOS_PEEK_WEIGHTS + 7] == -8 && at[FPVOS_PEEK_POWERS + 3] == 12u);
        for (uint32_t i = 0; i < 16u + FPVOS_PEEK_AT; i++) assert(i == 0u || i == 7u || i == 16u + FPVOS_BURST_RATE || slot[i] == 0xeeeeeeeeu); /* the bits stay */
        for (uint32_t i = FPVOS_BURST_SLOT_TLM / 4; i < FPVOS_BURST_SLOT / 4; i++) assert(slot[i] == 0xeeeeeeeeu);
        slot[0]++; /* another half burst in the same place */
        assert(!fpvos_peek_there(slot));
    }
    uint32_t all = 0;
    for (uint32_t i = 0; i < 12u * 2048u; i++) all += seen[i];
    assert(all == 48u * FPVOS_PEEK_SAMPLES);
    puts("fpvos_peek_test: ok");
    return 0;
}
