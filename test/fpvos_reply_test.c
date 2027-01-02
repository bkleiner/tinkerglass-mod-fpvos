/*
 * fpvos_reply_test.c — the uplink burst made from its contents, taken apart again, and what the replies say.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_phy.h"
#include "fpvos_ground.h"
#include "fpvos_link.h"
#include "fpvos_reply.h"
#include "fpvos_reply_loop.h"

#define PI 3.14159265358979323846

static const uint8_t k_ground[4] = { 1, 2, 3, 4 }, k_air[4] = { 0x11, 0x22, 0x33, 0x0f };

/* Tone `f` (carriers from the centre) of the 512 samples of 5.6 MS/s from burst sample `at` on, straight from the output. */
static double tone(const ar8030_ci16 *w, double at, int f, double carrier, double *im) {
    const double per = FPVOS_REPLY_TX_HZ / 5.6e6, from = FPVOS_REPLY_LEAD_US * 1e-6 * FPVOS_REPLY_TX_HZ + at * per;
    const int a = (int)ceil(from), n = (int)(512.0 * per);
    double re = 0.0;
    *im = 0.0;
    for (int i = a; i < a + n; i++) {
        const double x = (i - from) / per, ph = -2.0 * PI * (f * x / 512.0 + carrier * (x + at) / 5.6e6);
        re += w[i].i * cos(ph) - w[i].q * sin(ph);
        *im += w[i].i * sin(ph) + w[i].q * cos(ph);
    }
    return re;
}

static uint32_t order(fpvos_reply_loop *l, uint32_t head) {
    l->in[FPVOS_LOOP_WORDS] = fpvos_loop_check(head, l->in);
    return fpvos_loop_order(l, head);
}

/* The modem's loop makes the same replies of the orders as we would */
static void test_loop(void) {
    static fpvos_reply_loop l;
    uint32_t want[FPVOS_LOOP_WORDS], got[FPVOS_LOOP_WORDS], no = 0u;
    fpvos_link k, a;
    fpvos_link_init(&k, k_ground, 15u, 0, 7u);
    assert(fpvos_link_message(&k, 0u, -493312.5, 500.0f, want) == -1);
    memcpy(k.air, k_air, 4u);
    k.have_air = k.login = 1;
    fpvos_loop_reset(&l);
    for (uint32_t b = 0u; b < FPVOS_SAY_BITS; b++) {
        fpvos_link x = k, y;
        if (b >= 8u) x.login = 0, x.start_left = 1u;
        y = x;
        assert(fpvos_link_message(&y, 0u, -493312.5, 500.0f, want) == 0);
        assert(fpvos_link_message(&x, (uint8_t)(1u << b % 8u), -493312.5, 500.0f, l.in) == 0);
        for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) l.in[i] ^= want[i];
        assert(order(&l, FPVOS_SAY_HEAD(b, 0u, ++no)) == 1u);
    }
    assert(order(&l, FPVOS_SAY_HEAD(0u, 0u, no)) == 0u && order(&l, FPVOS_SAY_HEAD(0u, 0u, no + 2u)) == 0u);
    k.login = 0;                /* the patterns are of the login, these replies are others */
    a = k;
    assert(fpvos_link_message(&a, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_ALWAYS, 0u, ++no)) == 1u);
    assert(!l.on && order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_GO, 250u, ++no)) == 1u && l.on);
    for (uint32_t n = 250u; n < 250u + 270u; n++) {
        assert(fpvos_link_message(&a, (uint8_t)n, -493312.5, 500.0f, want) == 0);
        fpvos_loop_next(&l, got);
        assert(memcmp(got, want, sizeof got) == 0);
    }
    /* a rate request three times and a keyframe twice between them */
    fpvos_link rate = k, key = k;
    rate.mcs = 5;
    rate.mcs_left = 100u;
    key.key_left = 100u;
    fpvos_link r = rate, q = key;
    assert(fpvos_link_message(&r, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_TIMES, 3u, ++no)) == 1u);
    assert(fpvos_link_message(&q, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_COMMAND, 2u, ++no)) == 1u);
    for (uint32_t i = 0u; i < 8u; i++) {
        const uint8_t n = (uint8_t)l.packet;
        assert(fpvos_link_message(i < 3u ? &rate : i < 5u ? &key : &a, n, -493312.5, 500.0f, want) == 0);
        fpvos_loop_next(&l, got);
        assert(memcmp(got, want, sizeof got) == 0);
    }
    /* A keyframe the modem asks for by itself. Not before there is a link. */
    fpvos_link kf = k, kq;
    kf.key_left = 100u;
    kf.key_no = 99u;
    kq = kf;
    assert(fpvos_link_message(&kq, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_WIDTH, FPVOS_SAY_KEY, ++no)) == 1u);
    fpvos_loop_ask_key(&l);
    assert(!l.key_left && !l.key_owed && !l.keys);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_POLICY, FPVOS_POLICY(0, 0, 0, 1), ++no)) == 1u);
    fpvos_loop_ask_key(&l);
    assert(l.key_left == FPVOS_KEY_TIMES && l.keys == 1u);
    for (uint32_t i = 0u; i < FPVOS_KEY_TIMES + 2u; i++) {
        assert(fpvos_link_message(i < FPVOS_KEY_TIMES ? &kf : &a, (uint8_t)l.packet, -493312.5, 500.0f, want) == 0);
        fpvos_loop_next(&l, got);
        assert(memcmp(got, want, sizeof got) == 0);
    }
    /* a block that is damaged is asked for again, and given up when no copy comes: no keyframe for that, the host sees what it damaged */
    assert(fpvos_loop_block(&l, 1, 10u, 1) == 0u && fpvos_loop_block(&l, 1, 11u, 0) != 0u);
    for (uint8_t n = 12u; n < 20u; n++) assert(fpvos_loop_block(&l, 1, n, 1) == 0u);
    assert(l.lost.gone == 1u && l.keys == 1u && !l.key_owed && !l.key_left);
    /* The packet is good for one request. The next waits for the host's next packet */
    fpvos_loop_ask_key(&l);
    assert(l.key_owed == 1u && !l.key_left && l.keys == 1u);
    kf.key_no = 100u;
    kq = kf;
    assert(fpvos_link_message(&kq, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_WIDTH, FPVOS_SAY_KEY, ++no)) == 1u);
    assert(l.key_left == FPVOS_KEY_TIMES && l.keys == 2u && !l.key_owed);
    /* the one after that comes while it is still being said: it does not change what is said */
    kq = kf;
    kq.key_no = 101u;
    assert(fpvos_link_message(&kq, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_WIDTH, FPVOS_SAY_KEY, ++no)) == 1u);
    for (uint32_t i = 0u; i < FPVOS_KEY_TIMES + 1u; i++) {
        assert(fpvos_link_message(i < FPVOS_KEY_TIMES ? &kf : &a, (uint8_t)l.packet, -493312.5, 500.0f, want) == 0);
        fpvos_loop_next(&l, got);
        assert(memcmp(got, want, sizeof got) == 0);
    }
    for (uint32_t i = 0u; i < FPVOS_LOOP_QUEUE; i++) assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_TIMES, 1u, ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_TIMES, 1u, no + 1u)) == 0u && l.last == no); /* full: once more later */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_STOP, 0u, ++no)) == 1u && !l.on && l.head == l.tail);
    /* a damaged one is not taken */
    const uint32_t head = FPVOS_SAY_HEAD(FPVOS_SAY_ALWAYS, 0u, no + 1u);
    l.in[FPVOS_LOOP_WORDS] = fpvos_loop_check(head, l.in);
    l.in[100] ^= 4u;
    assert(fpvos_loop_order(&l, head) == 0u && l.bad == 1u);
    l.in[100] ^= 4u;
    assert(fpvos_loop_order(&l, head) == 1u);
}

/* The modem chooses the rate. Its replies are what we would send ourselves, and it goes by what the DSP says of the half bursts */
static void test_rate(void) {
    static fpvos_reply_loop l;
    uint32_t want[FPVOS_LOOP_WORDS], got[FPVOS_LOOP_WORDS], no = 0u;
    uint64_t now = 1000000u;
    uint32_t mhz = 5u, state = FPVOS_LOOP_SURE | FPVOS_LOOP_SEEKS; /* what the bridge would see */
    fpvos_link k, x;
    fpvos_link_init(&k, k_ground, 15u, 0, 7u);
    memcpy(k.air, k_air, 4u);
    k.have_air = 1;
    fpvos_loop_reset(&l);
    for (uint32_t b = 0u; b < FPVOS_SAY_BITS; b++) {
        fpvos_link y = k;
        if (b >= 8u) y.start_left = 1u;
        x = y;
        assert(fpvos_link_message(&y, 0u, -493312.5, 500.0f, want) == 0);
        assert(fpvos_link_message(&x, (uint8_t)(1u << b % 8u), -493312.5, 500.0f, l.in) == 0);
        for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) l.in[i] ^= want[i];
        assert(order(&l, FPVOS_SAY_HEAD(b, 0u, ++no)) == 1u);
    }
    x = k;
    assert(fpvos_link_message(&x, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_ALWAYS, 0u, ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_GO, 0u, ++no)) == 1u);
    /* the patterns, as join makes them: a reply with the rate in it and the same one without */
    for (uint32_t at = 0u; at < FPVOS_SAY_RATE_SETS * FPVOS_RATES; at++) {
        const uint32_t rate = at % FPVOS_RATES, set = at / FPVOS_RATES;
        fpvos_link a = k, b;
        if (set & 2u) a.key_left = 1u;
        b = a;
        fpvos_link_ask_rate(&b, k_fpvos_rate[rate].mcs, set & 1u ? 0u : 1u);
        assert(fpvos_link_message(&a, 1u, -493312.5, 500.0f, want) == 0);
        assert(fpvos_link_message(&b, 1u, -493312.5, 500.0f, l.in) == 0);
        for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) l.in[i] ^= want[i];
        assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_RATE, FPVOS_SAY_RATE_AT(rate, set & 1u, set >> 1), ++no)) == 1u);
    }
    for (uint32_t i = 0u; i < FPVOS_SAY_RATE_SETS; i++) assert(l.have[i] == (1u << FPVOS_RATES) - 1u);
    for (uint32_t at = 0u; at < 2u * FPVOS_SAY_PWR_PARTS; at++) { /* and for the air unit's power */
        const uint32_t part = at % FPVOS_SAY_PWR_PARTS, command = at / FPVOS_SAY_PWR_PARTS;
        fpvos_link a = k, b;
        if (command) a.key_left = 1u;
        b = a;
        a.dbm = part ? 1 : 0;
        b.dbm = part ? 1 + (1 << (part - 1u)) : 1;
        assert(fpvos_link_message(&a, 1u, -493312.5, 500.0f, want) == 0);
        assert(fpvos_link_message(&b, 1u, -493312.5, 500.0f, l.in) == 0);
        for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) {
            l.in[i] ^= want[i];
            assert(i < FPVOS_LOOP_HEAD || !l.in[i]); /* all of it is in the header */
        }
        assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_RATE, FPVOS_SAY_PWR_AT(part, command), ++no)) == 1u);
    }
    assert(l.have_pwr[0] == 127u && l.have_pwr[1] == 127u && l.have[0] == (1u << FPVOS_RATES) - 1u);

    uint32_t w[FPVOS_WORDS_HEAD / 4u] = { 4u, 0u, 4u }; /* MCS 8 */
#define HALF(passes, fails) do { \
        for (uint32_t p = 0u; p < FPVOS_WORDS_PAIRS; p++) w[FPVOS_WORDS_FAILS + p] = 0u, w[FPVOS_WORDS_TOOK + p] = ((passes) + p) / 4u; \
        w[FPVOS_WORDS_FAILS + 1] = (fails); \
        fpvos_loop_heard(&l, w, w[1] ? 16u : 5u, 11u); \
        w[1] ^= 1u; \
    } while (0)
#define LOOK() fpvos_loop_policy(&l, now += 50000u, mhz, state)
/* the next reply is what `link` would say */
#define SAYS(link) do { \
        x = (link); \
        assert(fpvos_link_message(&x, (uint8_t)l.packet, -493312.5, 500.0f, want) == 0); \
        fpvos_loop_next(&l, got); \
        assert(memcmp(got, want, sizeof got) == 0); \
    } while (0)
    /* nobody has said who decides: nothing is asked, nothing left */
    for (int i = 0; i < 100; i++) HALF(20u, 50u);
    LOOK();
    assert(l.falls == 0u && l.rate.target == -1 && l.blocks[3] == 100u && l.failed[3] == 100u);
    for (uint32_t i = 0u; i < 4u; i++) SAYS(k);
    const int top = fpvos_rate_index(10);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_POLICY, FPVOS_POLICY(1, 1, top, 1), ++no)) == 1u);
    assert(l.rate.on && l.rate.automatic && l.rate.max == top && l.blocks[3] == 0u);
    for (int i = 0; i < 20; i++) HALF(4u, 0u);
    LOOK();
    assert(l.rate.target == fpvos_rate_index(8) && l.rate.received == l.rate.target && !l.ask_left);
    assert(FPVOS_RATE_REPORT(l.rate.target, l.rate.received, l.rate.requests, l.policy) == (6u | 6u << 4 | l.policy << 24));
    /* odd ones name the rate we have, whatever the number */
    fpvos_link high = k, low = k, lower = k;
    high.mcs = 8;
    fpvos_link_ask_rate(&low, 6, 100u);
    fpvos_link_ask_rate(&lower, 5, 100u);
    for (uint32_t i = 0u; i < 300u; i++) SAYS(high);

    for (int i = 0; i < 1000; i++) HALF(11u, 0u);
    assert(l.falls == 0u);
    for (int i = 0; i < 20; i++) {      /* one damaged burst now and then */
        for (int j = 0; j < 20; j++) HALF(4u, 0u);
        HALF(20u, 7u);
        HALF(20u, 7u);
    }
    assert(l.falls == 0u);
    fpvos_loop_heard(&l, w, 0u, 14u);   /* no half burst ends in these blocks: what is there is old */
    w[1] = 1u;
    fpvos_loop_heard(&l, w, 15u, 11u);
    w[1] = 0u;
    int n = 0;
    for (int j = 0; j < 40; j++) HALF(4u, 0u);
    for (; !l.falls; n++) HALF(0u, 500u); /* gone all at once: no hope, so no passes */
    assert(n == 3 && l.rate.target == fpvos_rate_index(6) && l.ask_left == FPVOS_FALL_TIMES);
    /* what the air unit still sends at the old rate fails too: that says nothing about the one we asked for */
    for (int j = 0; j < 30; j++) HALF(0u, 500u);
    assert(l.falls == 1u && l.rate.target == fpvos_rate_index(6));
    /* the next replies ask, also one with a command, and then every other one names the lower rate */
    fpvos_link key = low;
    key.key_left = 100u;
    x = key;
    assert(fpvos_link_message(&x, 0u, -493312.5, 500.0f, l.in) == 0);
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) l.in[i] ^= l.turn[2][fpvos_rate_index(6)][i]; /* the host's has no rate in it */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_COMMAND, 4u, ++no)) == 1u);
    for (uint32_t i = 0u; i < 3u; i++) SAYS(key);
    low.mcs_left = key.mcs_left = 0u;   /* said: from here on it is named */
    SAYS(key);
    for (uint32_t i = 0u; i < 9u; i++) SAYS(low);
    /* until the air unit follows it is asked for again, every 250 ms */
    w[0] = 4u;
    HALF(4u, 0u);
    LOOK();
    assert(l.ask_left == FPVOS_RATE_RUN && l.rate.requests == 1u);
    low.mcs_left = 100u;
    for (uint32_t i = 0u; i < 3u; i++) SAYS(low);
    for (int j = 0; j < 4; j++) { HALF(4u, 0u); LOOK(); }
    assert(!l.ask_left && l.rate.requests == 1u);
    HALF(4u, 0u);
    LOOK();
    assert(l.ask_left == FPVOS_RATE_RUN && l.rate.requests == 2u);
    while (l.ask_left) fpvos_loop_next(&l, got);
    w[0] = 3u;                          /* it has followed */
    for (int j = 0; j < 40; j++) HALF(4u, 0u);
    LOOK();
    assert(l.rate.received == fpvos_rate_index(6) && !l.ask_left);
    for (n = 0; l.falls == 1u; n++) HALF(15u, 0u); /* weaker and weaker, but nothing lost yet */
    printf("rate: left after %d half bursts at 15 passes\n", n);
    assert(n < 20 && l.rate.target == fpvos_rate_index(5));
    for (uint32_t i = 0u; i < 3u; i++) SAYS(lower);
    w[0] = 2u, w[2] = 2u;               /* MCS 5 has two pairs: at 3 passes each it is too much as well */
    for (int j = 0; j < 40; j++) HALF(8u, 0u);      /* 2 and 2 */
    LOOK();
    assert(l.falls == 2u && l.rate.target == fpvos_rate_index(5));
    for (int j = 0; j < 100 && l.falls == 2u; j++) HALF(14u, 0u);    /* 3 and 3 */
    assert(l.falls == 3u && l.rate.target == fpvos_rate_index(3));
    w[0] = 1u;
    for (int j = 0; j < 40; j++) HALF(8u, 0u);
    LOOK();
    const uint32_t before = l.falls;
    w[0] = 6u, w[1] = 0u, w[2] = 1u;    /* down at a base rate, and that fails too: nothing lower is asked for in a hurry */
    w[FPVOS_WORDS_FAILS] = 50u;
    for (int j = 0; j < 100; j++) fpvos_loop_heard(&l, w, 5u, 11u);
    assert(l.falls == before && l.blocks[5] == 100u && l.failed[5] == 100u);

    /* with a strong signal it goes up again, a step at a time, and stays */
    w[0] = 1u, w[2] = 2u;
    for (int t = 0; t < 400 && l.rate.target < top; t++) {
        const int at = l.rate.target;
        w[0] = (uint32_t)k_fpvos_rate[at].stat + 1u;
        w[2] = k_fpvos_reserve[at].pairs2 / 2u;
        for (int j = 0; j < 20; j++) HALF(w[2] - 1u, 0u); /* less than a pass a pair: MCS 10 takes that */
        LOOK();
        while (l.ask_left) fpvos_loop_next(&l, got);
    }
    printf("rate: MCS 10 again %.1f s later\n", (double)(now - 1000000u) / 1e6);
    assert(l.rate.target == top && l.falls == before);

    /* The width. The packets that ask for one, as join makes them, and how wide it may get */
    for (uint32_t code = 2u; code < 6u; code++) {
        x = k;
        fpvos_link_ask_width(&x, (uint8_t)code);
        assert(fpvos_link_message(&x, 0u, -493312.5, 500.0f, l.in) == 0);
        assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_WIDTH, code, ++no)) == 1u);
    }
    LOOK();
    assert(!l.width.steps && !l.go_new && l.rate.wide == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_WIDTHS, FPVOS_WIDTHS(1, 40, 0), ++no)) == 1u);
    assert(l.width.steps == 3 && l.width.at[1] == 20 && l.width.at[2] == 40);
/* a tick's half bursts as the air unit sends them: at 5 MHz at the rate we have, with `took` passes a pair */
#define NARROW(took) do { \
        const int at = l.rate.received < 0 ? top : l.rate.received; \
        w[0] = (uint32_t)k_fpvos_rate[at].stat + 1u, w[2] = (k_fpvos_reserve[at].pairs2 + 1u) / 2u; \
        for (int j = 0; j < 20; j++) HALF(4u * (took), 0u); \
    } while (0)
/* the same of a wide link, at MCS `mcs`: `bad` of the 20 fail */
#define WIDE(mcs, took, bad) do { \
        static const int in[FPVOS_BURST_RATES] = { 6, 8, 3, 5, 0, -1, 10 }; \
        uint32_t head[FPVOS_BURST_HEAD_WORDS] = { 0u }, r = 0u; \
        while (in[r] != (mcs)) r++; \
        head[FPVOS_BURST_H_RATE] = r + 1u; \
        head[FPVOS_BURST_H_PAIRS] = fpvos_burst_pairs(r + 1u, 4u); \
        for (uint32_t p = 0u; p < head[FPVOS_BURST_H_PAIRS]; p++) head[FPVOS_BURST_H_FAILS + p] = (took) << 12; \
        for (int j = 0; j < 20; j++) { \
            head[FPVOS_BURST_H_FAILS] = (took) << 12 | (j < (bad) ? 9u : 0u); \
            fpvos_loop_heard_wide(&l, head); \
        } \
    } while (0)
    /* without a way back it stays at 5 MHz, however good the signal */
    state = FPVOS_LOOP_SURE;
    for (int t = 0; t < 60; t++) { NARROW(0u); LOOK(); }
    assert(!l.width.step && !l.go_new);
    state |= FPVOS_LOOP_SEEKS;
    int t = 0;
    for (; t < 40 && !l.go_new; t++) { NARROW(0u); LOOK(); }
    printf("rate: 20 MHz wanted after %d ms at MCS 10\n", 50 * t);
    /* up: the bridge has its order, and the next replies ask for the width and the rate to begin with there */
    assert(l.go_new && l.go == (FPVOS_BURST_ORDER | 20u) && l.moves == 1u);
    assert(l.width.step == 1 && l.width.waits && l.rate.target == fpvos_rate_index(3));
    assert(l.width_left == FPVOS_WIDTH_TIMES && l.ask_left == FPVOS_RATE_RUN);
    assert(FPVOS_WIDTH_REPORT(l.width.at[l.width.step], l.width.at[l.width.from], l.width.waits, l.width.mcs, l.moves) ==
           (20u | 5u << 8 | 1u << 16 | 5u << 17 | 1u << 24));
    l.go_new = 0u;
    fpvos_link wider = k, asks;
    fpvos_link_ask_width(&wider, 4u);
    wider.width_left = 100u;
    wider.mcs = 3;
    asks = wider;
    asks.mcs_left = 100u;
    for (uint32_t i = 0u; i < FPVOS_WIDTH_TIMES; i++) SAYS(i < FPVOS_RATE_RUN ? asks : wider);
    wider.width_left = 0u;
    for (uint32_t i = 0u; i < 4u; i++) SAYS(wider);
    /* until it is there nothing counts against a rate, and it is asked for every 250 ms */
    const uint32_t fell = l.falls;
    for (t = 1; t <= 12; t++) {
        w[0] = 5u, w[2] = 6u;
        for (int j = 0; j < 20; j++) HALF(0u, 500u);
        LOOK();
        assert(l.rate.target == fpvos_rate_index(3) && l.falls == fell && !l.go_new);
        assert((l.width_left == FPVOS_WIDTH_TIMES) == (t % 5 == 0) && (l.ask_left == FPVOS_RATE_RUN) == (t % 5 == 0));
        while (l.width_left || l.ask_left) fpvos_loop_next(&l, got);
    }
    /* the air unit has changed and the bridge with it */
    mhz = 20u;
    WIDE(3, 1u, 0);
    LOOK();
    assert(!l.width.waits && l.rate.wide == 4u && l.rate.received == fpvos_rate_index(3) && !l.width_left);
    /* the other image counts the rates in another order, and has up to 24 pairs */
    static const int as[FPVOS_BURST_RATES] = { 6, 8, 3, 5, 0, -1, 10 };
    for (uint32_t i = 0u; i < FPVOS_BURST_RATES; i++) {
        const int at = fpvos_rate_index(as[i]), stat = k_fpvos_rate[at].stat;
        const uint64_t all = l.blocks[stat], bad = l.failed[stat], passes = l.passes;
        fpvos_rate_go(&l.rate, at, now);
        WIDE(as[i], 1u, 0);
        assert(l.blocks[stat] == all + 20u && l.failed[stat] == bad && l.passes == passes + 20u * fpvos_burst_pairs(i + 1u, 4u));
        const uint32_t is = l.falls, down = as[i] > 0;
        WIDE(as[i], 1u, 2);             /* one bad burst is nothing yet, three half bursts in a row are */
        assert(l.falls == is + (as[i] == 10)); /* (enough for that one) */
        WIDE(as[i], 1u, 3);
        assert(l.falls == is + down && l.failed[stat] == bad + 5u);
        assert(l.rate.target == (down ? fpvos_rate_lower(&l.rate, at) : at)); /* (a wide link does without MCS 5) */
    }
    /* MCS 10 at 20 MHz with passes above FPVOS_FALL_LIMIT6_20 (2.5/pair = 60/half): left at the fourth half burst.
     * One that goes by with less stays, also if it begins with a few more. */
    static const uint8_t k_flown[] = { 62, 62, 74, 66, 54, 58, 60, 56 }, k_holds[] = { 50, 46, 36, 32, 40, 42, 34, 38 };
    const uint32_t ten = (uint32_t)k_fpvos_rate[top].stat + 1u;
    for (int good = 0; good < 2; good++) {
        uint32_t left = 0u;
        fpvos_rate_go(&l.rate, top, now);
        l.watched = 0u;
        const uint32_t is = l.falls;
        for (uint32_t i = 0u; i < 40u && l.falls == is; i++, left++) fpvos_loop_half(&l, ten, 24u, (good ? k_holds : k_flown)[i % 8u], 0u);
        printf("rate: MCS 10 at 20 MHz, %s: %s after %u half bursts\n", good ? "with something in reserve" : "as flown", l.falls == is ? "still there" : "left", left);
        assert(good ? l.falls == is && left == 40u : l.falls == is + 1u && left == 4u);
    }
    fpvos_rate_go(&l.rate, fpvos_rate_index(8), now);
    fpvos_rate_go(&l.rate, top, now);
    LOOK();
    assert(l.rate.target == top);
    /* with a strong signal on to 40 MHz, once MCS 8 has some to spare */
    for (t = 0; t < 400 && l.width.step < 2; t++) {
        WIDE(k_fpvos_rate[l.rate.target].mcs, 0u, 0);
        LOOK();
        while (l.width_left || l.ask_left) fpvos_loop_next(&l, got);
    }
    printf("rate: 40 MHz wanted %.1f s after 20\n", 0.05 * t);
    assert(l.width.step == 2 && l.go_new && l.go == (FPVOS_BURST_ORDER | 40u) && l.width_code == 5u);
    assert(l.rate.at40 && l.rate.profile == FPVOS_PROFILE_BALANCED && fpvos_rate_top(&l.rate) == fpvos_rate_index(8)); /* Balanced caps 40 MHz at MCS 8 */
    l.rate.profile = FPVOS_PROFILE_QUALITY;
    assert(fpvos_rate_top(&l.rate) == fpvos_rate_index(10)); /* Quality allows automatic 40 MHz MCS 10 */
    l.rate.profile = FPVOS_PROFILE_LOW;
    assert(fpvos_rate_top(&l.rate) == fpvos_rate_index(8)); /* Low latency caps 40 MHz at MCS 8 */
    l.rate.profile = FPVOS_PROFILE_BALANCED;
    l.go_new = 0u;
    mhz = 40u;
    WIDE(8, 0u, 0);
    LOOK();
    assert(!l.width.waits && l.rate.wide == 4u);
    /* too weak for that: back to 20. What was lost on the way damages every picture after it: a keyframe once it is there, with the
     * host's next packet for one */
    const uint32_t keys = l.keys;
    l.key_owed = 0u;                /* (of the gaps above) */
    for (t = 0; t < 40 && !l.go_new; t++) { WIDE(8, 2u, 0); LOOK(); }
    assert(l.go_new && l.width.step == 1 && l.go == (FPVOS_BURST_ORDER | 20u) && l.width_code == 4u && !l.key_owed && l.keys == keys);
    assert(!l.rate.at40 && fpvos_rate_top(&l.rate) == fpvos_rate_index(10));
    l.go_new = 0u;
    mhz = 20u;
    WIDE(8, 1u, 0);
    LOOK();
    assert(!l.width.waits && l.key_owed == 1u);
    x = k;
    x.key_left = 1u;
    assert(fpvos_link_message(&x, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_WIDTH, FPVOS_SAY_KEY, ++no)) == 1u && l.keys == keys + 1u && l.key_left == FPVOS_KEY_TIMES);
    while (l.key_left) fpvos_loop_next(&l, got);
    /* a gap in the signal: one when it is over, not while nothing comes */
    for (t = 0; t < 4; t++) { WIDE(8, 1u, 20); LOOK(); assert(!l.key_owed); }
    WIDE(8, 1u, 0);
    LOOK();
    assert(l.key_owed == 1u && l.keys == keys + 1u);
    l.key_owed = 0u;
    fpvos_rate_go(&l.rate, fpvos_rate_index(8), now);    /* (the rate went down in it: back to where the test goes on) */
    for (t = 0; t < 4; t++) { WIDE(8, 1u, 0); LOOK(); }
    /* the setting says 5 MHz from now on: it leaves, and asks for 5 MHz until faster bursts have come right there */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_WIDTHS, FPVOS_WIDTHS(0, 40, 0), ++no)) == 1u);
    WIDE(8, 1u, 0);
    LOOK();
    assert(l.go_new && l.go == FPVOS_BURST_ORDER_LEAVE && !l.width.step && l.width.waits && l.owed.on && l.width_code == 2u);
    l.go_new = 0u;
    fpvos_link narrow = k;
    fpvos_link_ask_width(&narrow, 2u);
    narrow.width_left = 100u;
    narrow.mcs = k_fpvos_rate[l.rate.target].mcs;
    narrow.mcs_left = 100u;
    SAYS(narrow);
    while (l.width_left || l.ask_left) fpvos_loop_next(&l, got);
    mhz = 5u;
    w[0] = 6u, w[1] = 0u, w[2] = 1u;    /* the base rates come at 5 MHz whatever the air unit is set to: they do not tell */
    for (t = 0; t < 30; t++) {
        for (int j = 0; j < 20; j++) HALF(4u, 0u);
        LOOK();
        while (l.ask_left) fpvos_loop_next(&l, got);
    }
    assert(!l.width.waits && l.owed.on && l.width_left);
    NARROW(1u);
    l.rate.received = fpvos_rate_index(3);
    NARROW(1u);
    LOOK();
    assert(!l.owed.on);
    while (l.width_left || l.ask_left) fpvos_loop_next(&l, got);
    for (t = 0; t < 60; t++) { NARROW(0u); LOOK(); }
    assert(!l.width.step && !l.go_new && !l.width_left);
#undef NARROW
#undef WIDE

    /* always the same rate, for the bench */
    const uint32_t falls = l.falls;
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_POLICY, FPVOS_POLICY(1, 0, fpvos_rate_index(5), 1), ++no)) == 1u);
    assert(l.rate.target == -1 && !l.rate.automatic && !l.passes);
    w[0] = 3u, w[1] = 0u, w[2] = 4u;
    for (int j = 0; j < 20; j++) HALF(0u, 500u);
    LOOK();
    assert(l.rate.target == fpvos_rate_index(5) && l.ask_left == FPVOS_RATE_RUN && l.falls == falls);
    /* The air unit's power, as we would ask for it: never in a reply that asks for the rate or names it, nor in place of one */
    for (int command = 0; command < 2; command++) {
        fpvos_link q = k;
        q.mcs = 5;
        if (command) { /* and next to a command */
            fpvos_link y = q;
            y.mcs = FPVOS_LINK_NO_MCS;
            q.key_left = y.key_left = 100u;
            assert(fpvos_link_message(&y, 0u, -493312.5, 500.0f, l.in) == 0);
            assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_COMMAND, 20u, ++no)) == 1u);
        }
        l.ask_left = FPVOS_RATE_RUN;
        l.pwr_level = command ? 16u : 22u;
        l.pwr_left = 4u;
        int asked = 0, powers = 0;
        for (int i = 0; i < 20; i++) {
            const uint32_t left = l.pwr_left, tells = l.packet & 1u;
            q.mcs_left = l.ask_left;
            q.dbm = left ? 1 + (int)l.pwr_level : 0;
            asked += l.ask_left != 0u;
            const int free = !l.ask_left && !tells;
            SAYS(q);
            assert(l.pwr_left == left - (left && free));
            powers += l.pwr_left != left;
        }
        assert(asked == (int)FPVOS_RATE_RUN && powers == 4 && !l.pwr_left);
    }
    l.have_pwr[0] = 63u; /* a part has not come: nothing is asked */
    l.pwr_left = 4u;
    for (uint32_t i = 0u; i < 4u; i++) fpvos_loop_next(&l, got);
    assert(l.pwr_left == 4u);
    l.have_pwr[0] = 127u;
    l.pwr_left = 0u;
    /* It is the loop that decides, once the host has said how far it may go; a login ends it */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_MOST, 26u | 0x80u, ++no)) == 1u && l.pwr.most == 26 && l.pwr.rough);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_MOST, 22u, ++no)) == 1u && !l.pwr.rough);
    LOOK();
    assert(l.pwr.on && l.pwr.is == 22 && !l.pwr_left);
    for (n = 0; !l.pwr_left; n++) {
        assert(n < 200);
        for (uint64_t t = l.now; t < l.now + 50000u; t += 5600u) fpvos_pwr_burst(&l.pwr, t, 320);
        mhz = 20u;
        LOOK();
    }
    assert(l.pwr_level == 20u && l.pwr_left == FPVOS_PWR_DOWN_TIMES);
    assert(FPVOS_PWR_REPORT(l.pwr.is, l.pwr.asked, l.pwr.why, l.pwr.requests, l.pwr.last / 10) == (20u | 20u << 6 | 1u << 12 | 1u << 16 | 32u << 24));
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_FIXED, 17u, ++no)) == 1u);
    LOOK();
    for (n = 0; n < 40; n++) LOOK();
    assert(l.pwr_level == 17u && l.pwr_left == FPVOS_PWR_UP_TIMES);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_SAID, 91u, ++no)) == 1u && l.pwr.is == 22); /* it says 22.75 dBm: it has not heard us */
    mhz = 5u;
    /* a login: no rate is spoken of until the host says that it is over */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_STOP, 0u, ++no)) == 1u && !l.ask_left && !l.pwr_left);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_GO, 1u, ++no)) == 1u);
    for (uint32_t i = 0u; i < 4u; i++) SAYS(k);
    LOOK();
    assert(l.rate.target == -1);
    fpvos_loop_reset(&l);
    assert(l.falls == falls && !l.rate.on && l.have[3] && l.have_width == 15u && !l.width.steps && !l.key_owed); /* the host goes by its changes; the patterns stay */
#undef HALF
#undef LOOK
#undef SAYS
}

/* A reply that is spoilt takes no request with it, and the first one for a lower rate gets through; what is far from right skips a rate */
static void test_unsaid(void) {
    static fpvos_reply_loop l;
    uint32_t got[FPVOS_LOOP_WORDS], head[FPVOS_BURST_HEAD_WORDS] = { 0 };
    const int ten = fpvos_rate_index(10), eight = fpvos_rate_index(8), six = fpvos_rate_index(6), three = fpvos_rate_index(3);
    fpvos_loop_reset(&l);
    l.on = 1u;
    l.policy = FPVOS_POLICY(1, 1, ten, 1);
    l.rate.on = l.rate.automatic = 1;
    l.rate.max = ten;
    l.rate.wide = 4u;
    for (uint32_t i = 0u; i < FPVOS_SAY_RATE_SETS; i++) l.have[i] = (1u << FPVOS_RATES) - 1u;
    l.rate.received = eight, l.rate.target = six, l.ask_left = 3u;
    fpvos_loop_next(&l, got);
    assert(l.ask_left == 2u && fpvos_loop_unsaid(&l, 0u) && l.ask_left == 3u);  /* one burst: that comes again first */
    assert(fpvos_loop_unsaid(&l, 0u) && l.ask_left == 3u);                      /* given back once */
    fpvos_loop_next(&l, got);
    assert(!fpvos_loop_unsaid(&l, 2u) && l.ask_left == 2u && !l.less);          /* it came no better: this reply goes out */
    fpvos_loop_next(&l, got);
    assert(l.less == (uint32_t)six + 1u && fpvos_loop_unsaid(&l, 3u) && l.ask_left == 2u); /* it is out: the bursts are held again */
    l.rate.target = three;                                                      /* another one has to get through as well */
    l.gone = 1u;
    fpvos_loop_next(&l, got);
    assert(!fpvos_loop_unsaid(&l, 0u));
    l.rate.received = three;
    fpvos_loop_next(&l, got);
    assert(!l.less);
    l.rate.target = six, l.ask_left = 1u, l.gone = 0u;                          /* up: no hurry */
    fpvos_loop_next(&l, got);
    assert(!l.ask_left && fpvos_loop_unsaid(&l, 5u) && l.ask_left == 1u);
    l.rate.target = three, l.ask_left = 0u, l.key_left = 2u;
    fpvos_loop_next(&l, got);
    assert(l.key_left == 1u && fpvos_loop_unsaid(&l, 0u) && l.key_left == 2u && !l.ask_left);

    head[FPVOS_BURST_H_RATE] = 2u, head[FPVOS_BURST_H_PAIRS] = 16u;             /* MCS 8, 230 failing checks a pair, then 460 */
    for (int from = eight; from >= six; from -= eight - six) for (uint32_t checks = 115u; checks <= 230u; checks += 115u) {
        l.rate.received = eight, l.rate.target = from, l.ask_left = l.gone = 0u;
        for (uint32_t p = 0u; p < 16u; p++) head[FPVOS_BURST_H_FAILS + p] = checks | 3u << 12 | checks << 16;
        fpvos_loop_heard_wide(&l, head);
        assert(l.rate.target == from);
        fpvos_loop_heard_wide(&l, head);
        assert(l.rate.target == (checks > 115u ? three : from) && l.ask_left == (checks > 115u ? FPVOS_FALL_TIMES : 0u));
    }
    l.rate.automatic = 0, l.rate.target = eight;
    for (int i = 0; i < 9; i++) fpvos_loop_heard_wide(&l, head);
    assert(l.rate.target == eight);
}

static void test_wave(void) {
    static ar8030_ci16 w[FPVOS_REPLY_OUT_SAMPLES];
    static uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES];
    const double carrier = -493312.5;
    uint8_t packet[FPVOS_REPLY_PACKET_MAX], ctl[7], seq = 0u, train[FPVOS_REPLY_TONES];
    fpvos_link l;
    fpvos_link_init(&l, k_ground, 15u, 0, 0u);
    assert(fpvos_link_next(&l, &seq, packet, ctl) == 0u); /* nobody to answer yet */
    memcpy(l.air, k_air, 4u);
    l.have_air = 1;
    l.seq = 0x5bu;
    const size_t len = fpvos_link_next(&l, &seq, packet, ctl);
    assert(len == 24u && seq == 0x5bu && packet[4] == 0x5bu && packet[12] == 2u);
    assert(fpvos_reply_bits(seq, ctl, packet, FPVOS_REPLY_PACKET_MAX + 1u, bits) == -1);
    assert(fpvos_reply_bits(seq, ctl, packet, len, bits) == 0);
    const uint8_t id = fpvos_reply_identity(k_air);
    assert(id == 0x0fu);
    assert(fpvos_reply_wave(id, bits, carrier, 500.0f, w, FPVOS_REPLY_OUT_SAMPLES - 1u) == 0u);
    assert(fpvos_reply_wave(id, bits, carrier, 500.0f, w, FPVOS_REPLY_OUT_SAMPLES) == FPVOS_REPLY_OUT_SAMPLES);

    double e = 0.0;
    for (int i = 100; i < 9100; i++) e += (double)w[i].i * w[i].i + (double)w[i].q * w[i].q;
    assert(fabs(sqrt(e / 9000.0) - 500.0) < 15.0);
    for (int i = 0; i < 28; i++) assert(w[i].i == 0 && w[i].q == 0);
    for (int i = 28 + 9152; i < (int)FPVOS_REPLY_OUT_SAMPLES; i++) assert(w[i].i == 0 && w[i].q == 0);

    /* the DSP's symbols, made here from the message, are the same */
    static uint32_t turns[FPVOS_SLOT_SYM_SAMPLES], msg[FPVOS_SLOT_MSG_WORDS * FPVOS_SLOT_SYMBOLS];
    fpvos_reply_turns(carrier, turns);
    fpvos_reply_message(bits, carrier, 500.0f, msg);
    for (unsigned s = 0; s < FPVOS_SLOT_SYMBOLS; s += 13u) {
        const uint32_t *m = msg + s * FPVOS_SLOT_MSG_WORDS;
        for (int i = 0; i < (int)FPVOS_SLOT_SYM_SAMPLES; i += 7) {
            double re = 0.0, im = 0.0;
            for (int k = 0; k < 216; k++) {
                const uint32_t v = m[0] + ((m[2 + k / 27] >> (31 - k % 27)) & 1u ? m[1] : 0u);
                const double ph = -2.0 * PI * (k < 108 ? 1 + k : 296 + k) * (i - 32) / 512.0;
                const double a = (int16_t)v / 32.0, b = (int16_t)(v >> 16) / 32.0;
                re += a * cos(ph) - b * sin(ph);
                im += a * sin(ph) + b * cos(ph);
            }
            const double c = (int16_t)turns[i] / 32768.0, d = -(int16_t)(turns[i] >> 16) / 32768.0;
            const ar8030_ci16 *o = w + FPVOS_SLOT_SYM_AT / 4u + s * FPVOS_SLOT_SYM_SAMPLES + i;
            assert(fabs(re * c - im * d - o->i) < 2.0 && fabs(re * d + im * c - o->q) < 2.0);
        }
    }

    /* every tone's sign, against the training symbol's */
    fpvos_reply_gold(id, FPVOS_REPLY_TONES, train, sizeof train);
    for (int k = 0; k < (int)FPVOS_REPLY_TONES; k += 5) {
        const int f = k - 108 + (k >= 108);
        double im, re = tone(w, 512.0, f, carrier, &im);
        assert(train[k] == (re < 0.0) && fabs(im) < 0.15 * fabs(re));
        for (int s = 0; s < (int)FPVOS_REPLY_SYMBOLS; s++) {
            re = tone(w, 1536.0 + 544.0 * s + 32.0, f, carrier, &im);
            assert(bits[s * (int)FPVOS_REPLY_TONES + k] == (re < 0.0) && fabs(im) < 0.15 * fabs(re));
        }
    }

    /* the data are a code word with the parity turned over, and hold the packet */
    static uint8_t signs[FPVOS_REPLY_TONES * 14u], x[2047 + 11], flat[FPVOS_REPLY_DATA_BITS], word[AR8030_LDPC_N], white[AR8030_LDPC_K];
    const uint8_t q[11] = { 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0 };
    memcpy(x, q, sizeof q);
    for (int i = 11; i < 2047; i++) x[i] = x[i - 11] ^ x[i - 2];
    size_t n = 0;
    for (int s = 0; s < 14; s++)
        for (int k = 0; k < 216; k++) {
            const int c = k + (k >= 108);
            signs[s * 216 + k] = bits[s * 216 + k] ^ x[(c + 218 - s) % 2047];
            if (c % 9 == 8 - 3 * (s % 3)) assert(!signs[s * 216 + k]);
            else if (s >= 2) flat[n++] = signs[s * 216 + k];
        }
    assert(n == FPVOS_REPLY_DATA_BITS);
    static uint16_t at[AR8030_LDPC_N];
    assert(ar8030_interleaver(-1, at) == 1);
    for (unsigned i = 0; i < AR8030_LDPC_N; i++) word[i] = flat[at[i]] ^ (i >= AR8030_LDPC_K);
    assert(ar8030_ldpc_syndrome(word, NULL, NULL) == 0);
    ar8030_data_scrambler(white, sizeof white);
    uint8_t block[144] = { 0 };
    for (unsigned i = 0; i < AR8030_LDPC_K; i++) block[i >> 3] |= (uint8_t)((word[i] ^ white[i]) << (7u - (i & 7u)));
    assert(block[1] == 24u && block[4] == 0xb0u && !memcmp(block + 5, packet, len));
    assert(open8030_crc16(block, sizeof block) == 0u);
}

/* The short code is the long one with blocks of 24 and zeros in it */
static void test_short_code(void) {
    uint8_t info[AR8030_LDPC_K] = { 0 }, word[AR8030_LDPC_N], parity[AR8030_LDPC_K];
    for (int i = 0; i < 300; i++) info[i] = (uint8_t)((i * i / 7) & 1);
    ar8030_ldpc_encode_word(info, word);
    ar8030_ldpc_encode_short(info, 300, AR8030_LDPC_Z, parity);
    assert(!memcmp(parity, word + AR8030_LDPC_K, sizeof parity));
}

static size_t beacon(uint8_t *b, unsigned slot0, const uint8_t ground[4]) {
    memset(b, 0, 64u);
    b[3] = 0x40u; b[4] = 1u; b[6] = b[7] = 15u;
    memcpy(b + 8, k_air, 4u);
    b[12] = (uint8_t)slot0; b[13] = (uint8_t)(slot0 >> 8);
    size_t n = 32u;
    if ((slot0 & 7u) == 5u) { /* the login record */
        b[28] = 1u;
        b[n] = 1u; b[n + 1] = (uint8_t)(slot0 >> 8);
        memcpy(b + n + 3, ground, 4u);
        n += 11u;
    } else {
        b[28] = 4u;
        b[n] = 1u;
        memcpy(b + n + 1, ground, 4u);
        n += 5u;
    }
    b[28] |= 8u;
    b[n++] = 1u; b[n++] = 0x50u;
    b[0] = (uint8_t)n;
    uint8_t c = 0u;
    for (size_t i = 0; i < n; i++) c = open8030_crc8_step((uint8_t)(c ^ b[i]));
    b[2] = c;
    return n;
}

static int hear(fpvos_link *l, unsigned slot0, const uint8_t ground[4]) {
    uint8_t b[64];
    open8030_mac_packet p;
    memset(&p, 0, sizeof p);
    p.outband_len = (uint8_t)beacon(b, slot0, ground);
    p.outband = b;
    return fpvos_link_heard(l, &p);
}

static void test_link(void) {
    static const uint8_t other[4] = { 9, 9, 9, 9 };
    uint8_t packet[FPVOS_REPLY_PACKET_MAX], ctl[7], seq;
    open8030_mac_packet p;
    fpvos_link l;
    fpvos_link_init(&l, k_ground, 15u, 0, 7u);

    assert(hear(&l, 1u, other) == 0 && l.foreign && !l.have_air); /* paired to another ground */
    assert(hear(&l, 9u, k_ground) == 0 && !l.have_air);           /* in pairing mode, and we are not */
    assert(hear(&l, 1u, k_ground) == 1 && l.login && !l.foreign && !memcmp(l.air, k_air, 4u));
    assert(hear(&l, 1u, k_ground) == 0);
    assert(fpvos_link_next(&l, &seq, packet, ctl) == 24u && seq == 0u);
    assert(packet[12] == (1u | 8u << 2) && packet[13] == 15u && packet[14] == 0u && !memcmp(packet + 16, k_ground, 4u));
    assert(hear(&l, 0x4205u, other) == 0 && l.login);             /* it took another one */
    assert(hear(&l, 0x4205u, k_ground) == 2 && !l.login);
    assert(hear(&l, 0x4205u, k_ground) == 0);

    /* video on, a keyframe, then plain reports; a command keeps its number while it is repeated */
    for (int i = 0; i < 17; i++) {
        const size_t n = fpvos_link_next(&l, &seq, packet, ctl);
        assert(n && open8030_mac_parse(packet, n, &p) == 0 && seq == i + 1 && packet[p.payload_count ? 16 : 12] == 2u);
        assert(p.payload_count == (i < 16));
        if (i >= 16) break;
        assert(p.payloads[0].port == 3u && p.payloads[0].length == 13u);
        assert(p.payloads[0].data[6] == (i < 8 ? 0x28u : 0x20u) && p.payloads[0].data[3] == (i < 8 ? 7u : 8u));
    }

    /* another video mode: eight times under one number */
    fpvos_link_ask_mode(&l, 1280u, 720u, 90u);
    for (int i = 0; i < 9; i++) {
        assert(fpvos_link_commands(&l) == (i < 8));
        const size_t n = fpvos_link_next(&l, &seq, packet, ctl);
        assert(n && open8030_mac_parse(packet, n, &p) == 0 && p.payload_count == (i < 8));
        if (i < 8) assert(p.payloads[0].port == 3u && p.payloads[0].data[3] == 9u && !memcmp(p.payloads[0].data + 6, "\x08\0\0\5\xd0\2\x5a", 8));
    }

    fpvos_link_ask_rate(&l, 6, 3u);
    int asked = 0, held = 0;
    for (int i = 0; i < 11; i++) {
        (void)fpvos_link_next(&l, &seq, packet, ctl);
        asked += ctl[1] == 0xf3u && ctl[4] == 0xc8u && ctl[0] == 0x34u;
        held += ctl[1] == 0xf0u && ctl[4] == 0xc8u && ctl[0] == 0x38u;
        assert(i >= 3 || asked == i + 1);
    }
    assert(asked == 3 && held == 4);

    assert(hear(&l, 1u, k_ground) == 1 && l.login && l.mcs == FPVOS_LINK_NO_MCS); /* lost: from the start */

    /* one is remembered, and who is heard first is another's: nothing is linked, whatever is remembered */
    fpvos_link_init(&l, k_ground, 15u, 0, 0u);
    memset(l.air, 5, 4u);
    l.have_air = 1;
    assert(!l.ours && hear(&l, 1u, other) == 0 && l.foreign && !l.ours && l.air[0] == 5u);
    assert(hear(&l, 1u, k_ground) == 1 && !l.foreign && l.login && !memcmp(l.air, k_air, 4u)); /* a second one of ours */
    assert(hear(&l, 0x4205u, k_ground) == 2 && l.ours);
    /* a link of ours stands a stray packet of another one, but not when nothing else comes */
    for (int i = 0; i < 200; i++) assert(hear(&l, 1u, other) == 0 && !l.foreign && (i % 50 || hear(&l, 0x4205u, k_ground) == 0));
    fpvos_link_is_ours(&l);
    for (unsigned i = 1; i <= FPVOS_LINK_OTHERS; i++) assert(hear(&l, 1u, other) == 0 && l.foreign == (i == FPVOS_LINK_OTHERS) && l.ours == !l.foreign);
    assert(hear(&l, 0x4205u, k_ground) == 0 && l.ours && !l.foreign);

    fpvos_link_init(&l, k_ground, 15u, 1, 0u);
    assert(hear(&l, 1u, k_ground) == 0 && hear(&l, 9u, other) == 1);
    (void)fpvos_link_next(&l, &seq, packet, ctl);
    assert(packet[12] == (1u | 8u << 2 | 0x40u));
    assert(hear(&l, 0x420du, k_ground) == 2);
    assert(hear(&l, 9u, other) == 1 && l.bind);                   /* lost before it was done: pairing goes on */
    assert(hear(&l, 0x420du, k_ground) == 2 && l.bind);
    assert(hear(&l, 1u, other) == 0 && l.bind && !l.login);       /* not one that serves another ground */
    assert(hear(&l, 1u, k_ground) == 1 && !l.bind && l.login);    /* lost once it was: an ordinary login */
    (void)fpvos_link_next(&l, &seq, packet, ctl);
    assert(packet[12] == (1u | 8u << 2));
    assert(hear(&l, 9u, other) == 0 && hear(&l, 0x4305u, k_ground) == 2);

    fpvos_link_init(&l, k_ground, 15u, 1, 0u);                    /* its time was up while we logged in */
    assert(hear(&l, 9u, other) == 1);
    assert(hear(&l, 1u, other) == 0 && l.bind);                   /* without us: wait for the next pairing */
    assert(hear(&l, 0x4205u, other) == 0 && l.bind);
    assert(hear(&l, 0x4205u, k_ground) == 2 && !l.bind && l.linked);

    /* saved air unit from an earlier pairing: not linked until it gives slot 0 to our ground */
    fpvos_link_init(&l, k_ground, 15u, 0, 0u);
    memcpy(l.air, k_air, 4u);
    l.have_air = 1;
    assert(!l.linked && !l.login && !l.foreign);
    assert(hear(&l, 1u, other) == 0 && l.foreign && !l.linked);   /* air unit bound to another ground, unlinked */
    assert(fpvos_link_next(&l, &seq, packet, ctl) == 0u);
    assert(hear(&l, 0x4205u, other) == 0 && l.foreign && !l.linked); /* air unit linked to another ground */
    assert(fpvos_link_next(&l, &seq, packet, ctl) == 0u);
    assert(hear(&l, 0x4205u, k_ground) == 0 && !l.foreign && l.linked); /* resuming our own already-live link */
    assert(fpvos_link_next(&l, &seq, packet, ctl) > 0u);
    assert(hear(&l, 1u, k_ground) == 1 && l.login && !l.linked);  /* dropped back to login */
}

static void test_ground(void) {
    uint8_t a[4], b[4];
    assert(fpvos_ground_from_serial("1a2b3c4d5e6f708134", 18u, a) == 0);
    assert(a[0] == 0x1b && a[1] == 0x65 && a[2] == 0xbc && a[3] == 0x80); /* never to change, see fpvos_ground.h */
    assert(fpvos_ground_from_serial("1a2b3c4d5e6f708135", 18u, b) == 0 && memcmp(a, b, 4u) != 0);
    assert(fpvos_ground_from_cmdline("quiet x_chip_sn=1a2b3c4d5e6f708135 chip_sn=1a2b3c4d5e6f708134 board_sn=1\n", "chip_sn", b) == 0);
    assert(!memcmp(a, b, 4u));
    assert(fpvos_ground_from_cmdline("chip_sn=1a2b3c4d5e6f708134", "chip_sn", b) == 0 && !memcmp(a, b, 4u));
    assert(fpvos_ground_from_cmdline("quiet board_sn=1a2b3c4d5e6f708134", "chip_sn", b) == -1);
    assert(fpvos_ground_from_cmdline("chip_sn= quiet", "chip_sn", b) == -1);
    assert(fpvos_ground_from_cmdline("chip_sn=000000000000000000 quiet", "chip_sn", b) == -1);
}

/* A command reply as recorded from a real receiver, but for its address */
static void test_command_layout(void) {
    static const uint8_t want[] = { 0x58, 0, 0, 0, 0x5e, 0, 0x10, 1, 3, 0xe0, 0, 0 };
    open8030_dev_report rep = { .state = 2u, .rx_channel = 15u, .slot_value = 14u };
    uint8_t cmd[32], out[80];
    const uint8_t arg[2] = { 0x64, 0 };
    const int n = ar8030_build_air_cmd(8u, 0x22u, arg, 2u, cmd, sizeof cmd);
    static const uint8_t body[] = { 0xfe, 0xa5, 0x38, 0x08, 0x30, 0, 0x22, 0x64, 0, 0, 0xb5, 0xa0, 0x7e, 0x54 };
    assert(n == (int)sizeof body && !memcmp(cmd, body, sizeof body));
    assert(open8030_encode_dev_packet(0x5eu, &rep, OPEN8030_PORT_AIR_CMD, cmd, (size_t)n, out, sizeof out) == 42);
    out[2] = out[3] = 0u;
    assert(!memcmp(out, want, sizeof want) && !memcmp(out + 28, body, sizeof body));
}

/* Every header we send, against the ones made with the table that recordings gave */
static void test_headers(void) {
    static const int k_mcs[5] = { -1, 0, 3, 5, 6 };
    static uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES];
    uint64_t sum = 0xcbf29ce484222325ull; /* FNV-1a */
    for (int k = 0; k < 11; k++) {
        uint8_t ctl[7];
        if (!k) fpvos_reply_ctl_none(ctl);
        else fpvos_reply_ctl_rate(ctl, k_mcs[(k - 1) / 2], (k - 1) % 2);
        for (int seq = 0; seq < 16; seq++) {
            assert(fpvos_reply_bits((uint8_t)seq, ctl, ctl, 1u, bits) == 0);
            for (unsigned i = 0; i < 2u * FPVOS_REPLY_TONES; i++) sum = (sum ^ bits[i]) * 0x100000001b3ull;
        }
    }
    assert(sum == 0x307a24fb7a16c5b5ull);
}

/* AP-side TPC inside fpvos_reply_loop: limits via FPVOS_SAY_TX_*, lost-reply detection gated by fpvos_loop_spoilt(),
 * immediate air-unit power knowledge from fpvos_air_pwr, and downlink block-error immunity. */
static void test_loop_tpc(void) {
    static fpvos_reply_loop l;
    uint32_t no = 0u;
    fpvos_loop_reset(&l);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_GO, 0u, ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_POLICY, FPVOS_POLICY(0, 0, 0, 1), ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_TX_MIN, (uint8_t)FPVOS_TPC_MIN_HDB, ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_TX_CAP, (uint8_t)58, ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_TX_START, (uint8_t)25, ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_TX_MODE, 1u | (2u << 1), ++no)) == 1u);
    assert(l.tpc.enabled && l.tpc_ant == 2u && l.tpc.cur_hdb == 25);

    /* Air unit reports +20 dBm (80 quarter-dBm) via FPVOS_SAY_AIR_SAID even with air_pwr off. */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_SAID, 80u, ++no)) == 1u);
    assert(l.air_said == 80u);

    /* Close range (atten=31, rx_power=158000): steps down to +2.0 dBm even if downlink blocks fail and we spoil replies! */
    uint64_t now = 1000000u;
    uint8_t seq = 1u;
    for (int i = 0; i < 80; i++, now += 200000u) {
        if (i % 10 == 5) {
            /* Simulated downlink bad block -> we spoil the reply -> air unit repeats the adjacent whole block! */
            assert(fpvos_loop_block(&l, 1, seq, 1) == 0u);
            assert(fpvos_loop_block(&l, 1, (uint8_t)(seq + 1u), 0) != 0u);
            fpvos_loop_spoilt(&l);
            /* Repeated whole block arrives after spoilt reply -> MUST NOT count as lost reply! */
            assert(fpvos_loop_block(&l, 1, seq, 1) == 0u);
            assert(fpvos_loop_block(&l, 1, (uint8_t)(seq + 1u), 1) == 0u);
            seq = (uint8_t)(seq + 2u);
        } else {
            assert(fpvos_loop_block(&l, 1, seq++, 1) == 0u);
            assert(fpvos_loop_block(&l, 1, seq++, 1) == 0u);
        }
        (void)fpvos_loop_tpc(&l, now, 1, 31u, 158000u, 0, 0u, 58, 0);
    }
    assert(l.lost_replies == 0u);
    assert(l.tpc.cur_hdb == FPVOS_TPC_MIN_HDB);

    /* Now advance past spoilt window (12 blocks) with clean blocks, including an MCS-change +1/+2 repeat
     * (must NOT count as lost reply), then air unit repeats a block from +3 blocks earlier WITHOUT us spoiling! */
    for (int k = 0; k < 14; k++) assert(fpvos_loop_block(&l, 1, seq++, 1) == 0u);
    const uint8_t mcs_dup = (uint8_t)(seq - 1u);
    assert(fpvos_loop_block(&l, 1, mcs_dup, 1) == 0u); /* +1 */
    assert(fpvos_loop_block(&l, 1, mcs_dup, 1) == 0u); /* +2 */
    assert(l.lost_replies == 0u);
    for (int k = 0; k < 4; k++) assert(fpvos_loop_block(&l, 1, seq++, 1) == 0u);
    const uint8_t prev_seq = (uint8_t)(seq - 3u); /* +3 blocks back: genuine lost-reply repeat */
    assert(fpvos_loop_block(&l, 1, prev_seq, 1) == 0u);
    assert(fpvos_loop_block(&l, 1, (uint8_t)(prev_seq + 1u), 1) == 0u); /* second half of same repeated burst deduplicated */
    assert(l.lost_replies == 1u);

    now += 200000u;
    assert(fpvos_loop_tpc(&l, now, 1, 31u, 158000u, 0, 0u, 58, 0) == 1);
    assert(l.tpc_why == (uint32_t)FPVOS_TPC_WHY_REPLY);
    assert(l.tpc.cur_hdb == FPVOS_TPC_MIN_HDB + FPVOS_TPC_STEP_UP_HDB);

    /* Bursts missed while the width changes are not a fade, also if the change is over before the next look; the same ones without
     * a change are, and nothing heard (no power): +6 dB */
    l.tpc.cur_hdb = FPVOS_TPC_MIN_HDB;
    l.tpc.stress_hdb = 0;
    l.width.steps = 2;
    l.width.waits = 1;
    for (int k = 0; k < 3; k++) fpvos_loop_missed(&l);
    l.width.waits = 0;
    now += 200000u;
    assert(fpvos_loop_tpc(&l, now, 1, 31u, 0u, 0, 0u, 58, 0) == 0);
    assert(l.tpc.cur_hdb == FPVOS_TPC_MIN_HDB);
    for (int k = 0; k < 3; k++) fpvos_loop_missed(&l);
    now += 200000u;
    assert(fpvos_loop_tpc(&l, now, 1, 31u, 0u, 0, 0u, 58, 0) == 1);
    assert(l.tpc_why == (uint32_t)FPVOS_TPC_WHY_FADE && l.tpc.cur_hdb == FPVOS_TPC_MIN_HDB + FPVOS_TPC_STEP_FAST_HDB);
    l.width.steps = 0;

    /* A reply left out for another channel (the bridge's hop_step() says so): the burst that comes again is no lost reply */
    for (int k = 0; k < 14; k++) assert(fpvos_loop_block(&l, 1, seq++, 1) == 0u);
    fpvos_loop_spoilt(&l);
    for (int k = 0; k < 2; k++) assert(fpvos_loop_block(&l, 1, seq++, 1) == 0u);
    for (int k = 0; k < 2; k++) assert(fpvos_loop_block(&l, 1, (uint8_t)(seq - 4u + (uint8_t)k), 1) == 0u);
    assert(l.lost_replies == 1u);

    /* Verify FPVOS_TPC_REPORT packs and unpacks cleanly. */
    const uint32_t rep = FPVOS_TPC_REPORT(l.tpc.cur_hdb, l.tpc_why, l.tpc.updates, 38u, l.lost_replies);
    assert((int8_t)(rep & 0xffu) == l.tpc.cur_hdb);
    assert(((rep >> 8) & 15u) == (uint32_t)FPVOS_TPC_WHY_FADE);
    assert(((rep >> 20) & 0xffu) == 38u);
    assert(((rep >> 28) & 15u) == 1u);

    /* Air power: disarming into standby (FPVOS_AIR_MOST_STANDBY) must NOT queue a 26 dBm PHY restore,
     * whereas switching AUTO -> FIXED (count = 0) while stepped down DOES queue a one-shot restore. */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_MOST, 26u | FPVOS_AIR_MOST_ROUGH, ++no)) == 1u);
    assert(l.pwr.most == 26 && l.pwr.rough == 1u);
    fpvos_loop_policy(&l, now += 50000u, 20u, FPVOS_LOOP_SURE | FPVOS_LOOP_SEEKS);
    assert(l.pwr.on == 1u);
    l.pwr.is = 16; /* stepped down in flight */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_MOST, FPVOS_AIR_MOST_STANDBY, ++no)) == 1u);
    assert(l.pwr.restore == 0);
    fpvos_loop_policy(&l, now += 50000u, 20u, FPVOS_LOOP_SURE | FPVOS_LOOP_SEEKS);
    assert(l.pwr_left == 0u);
    /* Re-arm in AUTO on Lite+ (FPVOS_AIR_MOST_ROUGH), step down to 16 dBm, then switch live to FIXED (count = 0, rough cleared) */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_MOST, 26u | FPVOS_AIR_MOST_ROUGH, ++no)) == 1u);
    assert(l.pwr.rough == 1u);
    fpvos_loop_policy(&l, now += 50000u, 20u, FPVOS_LOOP_SURE | FPVOS_LOOP_SEEKS);
    assert(l.pwr.on == 1u);
    l.pwr.is = 16;
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_AIR_MOST, 0u, ++no)) == 1u);
    assert(l.pwr.restore == 26);
    fpvos_loop_policy(&l, now += 50000u, 20u, FPVOS_LOOP_SURE | FPVOS_LOOP_SEEKS);
    assert(l.pwr_level == 26u && l.pwr_left == FPVOS_PWR_UP_TIMES && l.pwr.why == FPVOS_PWR_FIXED);
}

int main(void) {
    test_short_code();
    test_headers();
    test_wave();
    test_loop();
    test_rate();
    test_unsaid();
    test_loop_tpc();
    test_link();
    test_ground();
    test_command_layout();
    printf("fpvos_reply_test: ok\n");
    return 0;
}
