/*
 * fpvos_air_test.c — the air unit's power: when it is asked for another, how the request goes out, and what is shown.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_air.h"
#include "fpvos_link.h"

#define S 1000000u
static fpvos_air a;
static ar8030_air_report r;
static uint64_t now = 100u * S;
static int say, value;

static void fresh(int low, int setting, int mw, int temp) {
    memset(&a, 0, sizeof a);
    r = (ar8030_air_report){ .temp_c = temp, .power = (uint16_t)mw, .low_power = (int8_t)low, .low_setting = (int8_t)setting, .count = 9u };
}

static int step(fpvos_air_want w, int linked) { /* a second later */
    now += S;
    if (linked) r.count += 4u;
    return fpvos_air_step(&a, &w, &r, linked, now, &say, &value);
}

static void test_ask(void) {
    const fpvos_air_want keep = { 0, 1 }, w200 = { 200, 1 }, off = { 200, 0 };
    int n = 0;
    fresh(1, 1, 25, 50);
    for (int i = 0; i < 20; i++) assert(step(keep, i > 3) == 0);        /* as it is: nothing is sent */
    fresh(1, 1, 25, 50);
    assert(step(w200, 0) == 0);
    fpvos_air_want w = w200;
    now += S;
    assert(fpvos_air_step(&a, &w, &r, 1, now, &say, &value) == 0);      /* a report from before the link */
    for (int i = 0; i < 30; i++) {
        const int ask = step(w200, 1);
        assert(!ask || (ask == FPVOS_AIR_ASK_POWER && i % 3 == 0));
        n += ask != 0;
    }
    assert(n == (int)FPVOS_AIR_TRIES);                                  /* it does not take it: no more */
    assert(step(off, 1) == FPVOS_AIR_ASK_LOW);                          /* another setting, at once */
    r.low_setting = 0;
    r.power = 200;
    for (int i = 0; i < 10; i++) assert(step(off, 1) == 0);             /* taken */
    r.power = 25;                                                       /* another air unit, or it was set there */
    assert(step(off, 0) == 0 && step(off, 1) == FPVOS_AIR_ASK_POWER);
    fresh(1, -1, 25, 50);                                               /* it does not say what is set */
    for (int i = 0; i < 10; i++) assert(!(step(off, 1) & FPVOS_AIR_ASK_LOW));
}

static void quiet(fpvos_air_want w, int n) { while (n--) { step(w, 1); assert(say == FPVOS_AIR_SAY_NONE); } }

/* It gets hot: said once, again only after it has cooled down; and not on top of the message that says so already */
static void test_warm(void) {
    const fpvos_air_want on = { 0, 1 }, off = { 0, 0 };
    char text[64];
    fresh(1, 1, 200, 60);
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_LOW);
    quiet(on, 3);
    r.temp_c = 88;
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_WARM && value == 88 && fpvos_air_text(say, value, text, sizeof text) && !strcmp(text, "Air unit hot (88 C): video may stop"));
    r.temp_c = 95;
    quiet(on, 5);
    r.temp_c = 81;
    quiet(on, 2);
    r.temp_c = 92;
    quiet(on, 2);
    r.temp_c = 79;
    quiet(on, 2);
    r.temp_c = 90;
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_WARM);
    r.temp_c = AR8030_NO_TEMP;
    quiet(on, 2);
    fresh(1, 0, 200, 96); /* low power because of that */
    step(off, 1);
    assert(say == FPVOS_AIR_SAY_HOT);
    quiet(off, 5);
}

static void test_say(void) {
    const fpvos_air_want on = { 0, 1 }, off = { 0, 0 };
    fresh(1, 1, 200, 50);
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_LOW);
    quiet(on, 5);
    r.temp_c = 97;                                                      /* hot: it was at low power before */
    quiet(on, 5);
    r.low_power = 0;                                                    /* armed */
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_FULL && value == 200);
    quiet(on, 5);
    step(on, 0);                                                        /* a gap in the link: nothing new */
    quiet(on, 5);
    r.low_power = 1;
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_LOW);

    fresh(0, 0, 200, 50);                                               /* off from the start */
    quiet(off, 5);
    r.low_power = 1, r.temp_c = 95;
    step(off, 1);
    assert(say == FPVOS_AIR_SAY_HOT && value == 95);
    r.temp_c = 86;                                                      /* nearly over */
    quiet(off, 3);
    r.low_power = 0;
    step(off, 1);
    assert(say == FPVOS_AIR_SAY_FULL);
    r.low_power = 1, r.temp_c = 60;                                     /* switched on: the setting's report comes later */
    quiet(on, 2);
    r.low_setting = 1;
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_LOW);

    fresh(1, -1, 200, 50);                                              /* why is not known: it waits a little */
    quiet(on, 3);
    step(on, 1);
    assert(say == FPVOS_AIR_SAY_LOW);
    fresh(1, 1, 25, 50);                                                /* full power is no more than low */
    step(on, 1);
    r.low_power = 0;
    quiet(on, 5);
    fresh(-1, -1, 200, 50);
    quiet(on, 10);
}

static void test_text(void) {
    char t[64];
    assert(!fpvos_air_text(FPVOS_AIR_SAY_NONE, 0, t, sizeof t) && !t[0] && !fpvos_air_text(9, 0, t, sizeof t));
    assert(fpvos_air_text(FPVOS_AIR_SAY_LOW, 0, t, sizeof t) && !strcmp(t, "Air unit: low power until armed"));
    assert(fpvos_air_text(FPVOS_AIR_SAY_HOT, 96, t, sizeof t) && !strcmp(t, "Air unit hot (96 C): low power"));
    assert(fpvos_air_text(FPVOS_AIR_SAY_FULL, 200, t, sizeof t) && !strcmp(t, "Air unit: full power, 200 mW"));
    assert(fpvos_air_text(FPVOS_AIR_SAY_FULL, 201, t, sizeof t) && !strcmp(t, "Air unit: full power, up to 200 mW"));
    assert(fpvos_air_text(FPVOS_AIR_SAY_FULL, 317, t, sizeof t) && !strcmp(t, "Air unit: full power, up to 316 mW"));
}

/* Is `cmd` in the packet, with this content? */
static int has(const uint8_t *p, size_t len, uint8_t cmd, const uint8_t *pay, size_t n) {
    for (size_t i = 0; i + 7u + n <= len; i++)
        if (p[i] == 0xfeu && p[i + 1] == 0xa5u && p[i + 6] == cmd && !memcmp(p + i + 7, pay, n)) return p[i + 3] + 1; /* its number */
    return 0;
}

static void test_link(void) {
    const uint8_t ground[4] = { 1, 2, 3, 4 }, mw[2] = { 200, 0 }, off = 0;
    uint8_t seq, packet[FPVOS_REPLY_PACKET_MAX], ctl[7];
    fpvos_link l;
    fpvos_link_init(&l, ground, 15u, 0, 7u);
    l.have_air = 1;
    fpvos_link_ask_power(&l, 200u);
    fpvos_link_ask_low(&l, 0);
    fpvos_link_ask_keyframe(&l);
    assert(fpvos_link_commands(&l));
    const fpvos_link always = fpvos_link_always(&l);
    assert(!fpvos_link_commands(&always));
    for (unsigned i = 0; i < 3u * FPVOS_LINK_REPEAT; i++) {             /* the picture first */
        const size_t len = fpvos_link_next(&l, &seq, packet, ctl);
        const uint8_t one = 1u;
        if (i < FPVOS_LINK_REPEAT) assert(has(packet, len, AR8030_CMD_KEYFRAME, &one, 1u) == 10);
        else if (i < 2u * FPVOS_LINK_REPEAT) assert(has(packet, len, AR8030_CMD_POWER, mw, 2u) == 8);
        else assert(has(packet, len, AR8030_CMD_STANDBY, &off, 1u) == 9);
    }
    assert(!fpvos_link_commands(&l));
}

int main(void) {
    test_warm();
    test_ask();
    test_say();
    test_text();
    test_link();
    printf("fpvos_air_test: OK\n");
    return 0;
}
