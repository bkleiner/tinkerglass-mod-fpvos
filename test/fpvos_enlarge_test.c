/*
 * fpvos_enlarge_test.c — the call to the 2D engine (a stand-in for DJI's library) and its errors.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_enlarge.h"

static int g_open = 0, g_draws, g_fail_at, g_result_at;
static int g_frame_from, g_frame_to;

int duss_hal_2d_device_open(void *cfg, void **dev);
int duss_hal_2d_create_instance(void *dev, const uint8_t *cfg, void **inst);
int duss_hal_2d_draw(void *inst, void *param);

int duss_hal_2d_device_open(void *cfg, void **dev) { assert(cfg); *dev = &g_open; return g_open; }
int duss_hal_2d_create_instance(void *dev, const uint8_t *cfg, void **inst) {
    assert(dev == &g_open && cfg[0] == 0u && cfg[1] == 1u && cfg[2] == 1u);
    *inst = &g_draws;
    return 0;
}
int duss_hal_2d_draw(void *inst, void *param) {
    assert(inst == &g_draws);
    uint32_t w[0xd8 / 4], out[4] = { 0u, 0u, 1920u, 1080u };
    memcpy(w, param, sizeof w);
    assert(w[0] == 0u && ((uint8_t *)param)[4] == 0u && ((uint8_t *)param)[5] == 1u && ((uint8_t *)param)[6] == 0u);
    assert(*(void **)((uint8_t *)param + 0x38) == &g_frame_from && *(void **)((uint8_t *)param + 0xc0) == &g_frame_to);
    assert(w[0x08 / 4] == 0u && w[0x78 / 4] == 2u && !memcmp(w + 0x7c / 4, out, sizeof out) && w[0x8c / 4] == 2u && w[0xb8 / 4] == 1u);
    g_draws++;
    if (g_draws == g_result_at) ((uint32_t *)param)[0xc8 / 4] = 7u;
    return g_draws == g_fail_at ? -5 : 0;
}

int main(void) {
    void *self = dlopen(NULL, RTLD_NOW);
    fpvos_enlarge e;
    assert(fpvos_enlarge_open(&e, self) == 0);
    assert(fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == 0 && fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == 0);
    assert(e.n == 2u && g_draws == 2 && e.us_worst <= e.us_sum);
    g_fail_at = 3; /* the call fails */
    assert(fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == -5 && e.n == 2u);
    g_result_at = 4; /* it works, but the kernel reports an error */
    assert(fpvos_enlarge_picture(&e, &g_frame_to, &g_frame_from) == 7 && e.n == 2u);
    g_open = -1;
    assert(fpvos_enlarge_open(&e, self) == -1);
    printf("fpvos_enlarge_test: ok\n");
    return 0;
}
