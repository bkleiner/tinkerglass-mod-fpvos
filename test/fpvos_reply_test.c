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
        const uint32_t is = l.falls, down = as[i] > 0 && at <= FPVOS_RATE_WIDE_TOP; /* (MCS 10 is read on a wide link, but not wanted yet, nor watched) */
        WIDE(as[i], 1u, 2);             /* one bad burst is nothing yet, three half bursts in a row are */
        assert(l.falls == is);
        WIDE(as[i], 1u, 3);
        assert(l.falls == is + down && l.failed[stat] == bad + 5u);
        assert(l.rate.target == (down ? fpvos_rate_lower(&l.rate, at) : at)); /* (a wide link does without MCS 5) */
    }
    /* a wide link leaves MCS 10 at the next look */
    fpvos_rate_go(&l.rate, top, now);
    LOOK();
    assert(l.rate.target == FPVOS_RATE_WIDE_TOP);
    /* with a strong signal on to 40 MHz, once MCS 8 has some to spare */
    for (t = 0; t < 400 && l.width.step < 2; t++) {
        WIDE(k_fpvos_rate[l.rate.target].mcs, 0u, 0);
        LOOK();
        while (l.width_left || l.ask_left) fpvos_loop_next(&l, got);
    }
    printf("rate: 40 MHz wanted %.1f s after 20\n", 0.05 * t);
    assert(l.width.step == 2 && l.go_new && l.go == (FPVOS_BURST_ORDER | 40u) && l.width_code == 5u);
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
    fpvos_rate_go(&l.rate, FPVOS_RATE_WIDE_TOP, now);    /* (the rate went down in it: back to where the test goes on) */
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
    /* a login: no rate is spoken of until the host says that it is over */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_STOP, 0u, ++no)) == 1u && !l.ask_left);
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
    assert(hear(&l, 0x4205u, k_ground) == 2 && !l.bind);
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

int main(void) {
    test_short_code();
    test_headers();
    test_wave();
    test_loop();
    test_rate();
    test_link();
    test_ground();
    test_command_layout();
    printf("fpvos_reply_test: ok\n");
    return 0;
}
