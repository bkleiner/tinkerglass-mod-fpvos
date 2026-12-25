/*
 * fpvos_fall_test.c — which half bursts of a wide link go to the log, and what it says of them.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include "fpvos_fall.h"

#include <assert.h>
#include <math.h>

static uint32_t slot[FPVOS_BURST_SLOT / 4];
static const uint32_t gain[4] = { 0x80000000u | 30u << 24, 0x80000000u | 31u << 24, 32u << 24, 33u << 24 };
static const uint32_t comb[2] = { 16384u | 32768u << 16, 0u };
static fpvos_falls f;

static int half(uint32_t rate, uint32_t passes, uint32_t failed) {
    uint32_t *h = slot + 16 + FPVOS_BURST_HEAD;
    slot[6] = 0x42000000u | 40u;
    h[FPVOS_BURST_H_RATE] = rate;
    h[FPVOS_BURST_H_HALF] = f.n & 1u;
    h[FPVOS_BURST_H_PAIRS] = 16u;
    for (uint32_t p = 0u; p < 16u; p++) {
        h[FPVOS_BURST_H_FAILS + p] = (uint32_t)(p < passes) << 12 | (p < failed ? 0x10001u : 0u);
    }
    return fpvos_fall_put(&f, slot, gain, comb);
}

int main(void) {
    char text[FPVOS_FALL_TEXT];
    /* The DSP's numbers: symbol 0 fits by 90 %, in its place; the pilots as large as they should be, a sixteenth of a turn further each symbol,
     * but in symbols 14 and 15 half and twice as large */
    uint32_t *num = slot + 16;
    num[FPVOS_BURST_ALONG] = 900u, num[FPVOS_BURST_ALL] = 1000u, num[FPVOS_BURST_SLOPE] = 1000u, num[FPVOS_BURST_DUE] = 1000u;
    slot[8] = (uint32_t)-4000;
    for (uint32_t s = 0u; s < 24u; s++) {
        const double size = 64000.0 * (s == 14u ? 0.5 : s == 15u ? 2.0 : 1.0);
        num[FPVOS_BURST_SUMS + 4u * s] = (uint32_t)(int32_t)(size * cos(s * 0.392699));
        num[FPVOS_BURST_SUMS + 4u * s + 1u] = (uint32_t)(int32_t)(size * sin(s * 0.392699));
    }
    slot[14] = 5u; /* overruns from before say nothing */
    /* All well, and single failures far apart: nothing */
    for (int i = 0; i < 1000; i++) assert(!half(2u, 5u, i % 40 == 0));
    /* Two close together, one after an overrun, a burst that is not there, the rate falls: a report 24 later, with the 32 up to them */
    slot[14] = 6u;
    assert(!half(2u, 9u, 3u) && !half(2u, 7u, 0u) && !half(2u, 16u, 16u));
    slot[9] = 1u;
    assert(!half(0u, 0u, 0u));
    slot[9] = 0u;
    for (int i = 0; i < 22; i++) assert(!half(1u, 2u, 0u));
    assert(half(1u, 2u, 0u));
    fpvos_fall_say(&f, text, sizeof text);
    assert(!strncmp(text, "40 MHz: M8:5 5 5 ", 17) && strstr(text, " 5 o9x3 7 16x16 - M6:2 2 2 ") && strstr(text, " | power, steps down: 0/0,30/31/32/33 "));
    /* in detail: those that failed and two on either side, the second half with its own symbols; not the burst that is not there */
    const char *close = strstr(text, " | close:");
    assert(close && strstr(close, ";50/100/0/0;888888888888,0123456789ab") && strstr(close, ",-4000;50/100/0/0;884f88888888,cdef01234567"));
    int many = 0;
    for (const char *c = close; (c = strchr(c, '#')); c++) many++;
    assert(many == 6 && !strstr(close, "#26") && strstr(close, " #27") && !strstr(close, "#32") && strstr(close, "h:90,0,"));
    fpvos_fall_done(&f);
    for (int i = 0; i < 100; i++) assert(!half(2u, 5u, 0u));
    /* On a link that loses many: one a second, and not for ever */
    int reports = 0;
    for (int i = 0; i < 4000; i++) if (half(2u, 16u, 1u)) reports++, fpvos_fall_done(&f);
    assert(reports >= 8 && reports <= 10);
    for (int i = 0; i < 100000; i++) if (half(2u, 16u, 1u)) fpvos_fall_done(&f);
    assert(f.reports == FPVOS_FALL_MOST);
    /* However large the numbers are, the text fits, and in less room it ends early */
    memset(&f, 0, sizeof f);
    slot[12] = slot[13] = 0xffffffffu;
    for (uint32_t i = 0; i < FPVOS_FALL_KEPT; i++) slot[14] += 9u, (void)half(1u + i % 2u, 16u, 16u);
    fpvos_fall_say(&f, text, sizeof text);
    assert(strlen(text) < sizeof text - 1u && strstr(text, " | power"));
    fpvos_fall_say(&f, text, 40u);
    assert(strlen(text) < 40u);
    /* Not a rate we know, more pairs than there are: not decoded */
    memset(&f, 0, sizeof f);
    slot[16 + FPVOS_BURST_HEAD + FPVOS_BURST_H_PAIRS] = 0xffffu;
    slot[16 + FPVOS_BURST_HEAD + FPVOS_BURST_H_RATE] = 2u;
    assert(!fpvos_fall_put(&f, slot, gain, comb) && !f.e[0].mcs);
    puts("fpvos_fall_test: ok");
    return 0;
}
