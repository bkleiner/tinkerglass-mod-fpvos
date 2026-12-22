/* SPDX-License-Identifier: AGPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_rx_gain.h"

/* Peak seen at a true level (counts at the stock gain), with the converter's limit. */
static float seen(float level, int down) {
    float p = level * powf(10.0f, -2.0f * (float)down / 20.0f);
    return p > 2047.0f ? 2047.0f : p;
}

static void run(fpvos_rx_gain *g, float level, int looks) {
    for (int i = 0; i < looks; i++) (void)fpvos_rx_gain_step(g, seen(level, g->down), 30u);
}

int main(void) {
    /* From far too strong to weak: settles in the window (or at the stock gain) and then stays. */
    for (float level = 60.0f; level < 14000.0f; level *= 1.13f) {
        fpvos_rx_gain g;
        memset(&g, 0, sizeof g);
        run(&g, level, 12);
        uint32_t n = g.changes;
        float p = seen(level, g.down);
        assert(p <= FPVOS_GAIN_HIGH);
        assert(p >= FPVOS_GAIN_LOW || g.down == 0);
        run(&g, level, 50);
        assert(g.changes == n);
    }
    /* The air unit flies off: back to the stock gain, never above it. */
    fpvos_rx_gain g;
    memset(&g, 0, sizeof g);
    run(&g, 9000.0f, 12);
    assert(g.down >= 8);
    run(&g, 200.0f, 60);
    assert(g.down == 0);
    /* Too few bursts to judge by: hands off. */
    assert(fpvos_rx_gain_step(&g, 2047.0f, 3u) == 0 && g.down == 0);
    /* The look right after a change does not count. */
    assert(fpvos_rx_gain_step(&g, 2047.0f, 30u) == 1 && g.down == FPVOS_GAIN_CLIP_STEPS);
    assert(fpvos_rx_gain_step(&g, 2047.0f, 30u) == 0);
    assert(fpvos_rx_gain_step(&g, 2047.0f, 30u) == 1);
    printf("fpvos_rx_gain_test: OK\n");
    return 0;
}
