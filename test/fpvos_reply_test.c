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

/* It asks for the lower rate by itself: what the DSP says of the half bursts, one by one */
static void test_fall(void) {
    static fpvos_reply_loop l;
    uint32_t want[FPVOS_LOOP_WORDS], got[FPVOS_LOOP_WORDS], no = 0u;
    fpvos_link k, high, low;
    fpvos_link_init(&k, k_ground, 15u, 0, 7u);
    memcpy(k.air, k_air, 4u);
    k.have_air = 1;
    high = low = k;
    fpvos_loop_reset(&l);
    for (uint32_t b = 0u; b < 8u; b++) {
        fpvos_link x = k, y = k;
        assert(fpvos_link_message(&y, 0u, -493312.5, 500.0f, want) == 0);
        assert(fpvos_link_message(&x, (uint8_t)(1u << b), -493312.5, 500.0f, l.in) == 0);
        for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) l.in[i] ^= want[i];
        assert(order(&l, FPVOS_SAY_HEAD(b, 0u, ++no)) == 1u);
    }
    fpvos_link x = k;
    assert(fpvos_link_message(&x, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_ALWAYS, 0u, ++no)) == 1u);
    high.mcs = 8;                       /* odd ones name the rate we have */
    x = high;
    assert(fpvos_link_message(&x, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_ODD, 0u, ++no)) == 1u);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_GO, 0u, ++no)) == 1u);

    uint32_t w[FPVOS_WORDS_HEAD / 4u] = { 4u, 0u, 4u };
#define HALF(passes, fails) do { \
        for (uint32_t p = 0u; p < FPVOS_WORDS_PAIRS; p++) w[FPVOS_WORDS_FAILS + p] = 0u, w[FPVOS_WORDS_TOOK + p] = ((passes) + p) / 4u; \
        w[FPVOS_WORDS_FAILS + 1] = (fails); \
        fpvos_loop_heard(&l, w, w[1] ? 16u : 5u, 11u); \
        w[1] ^= 1u; \
    } while (0)
    for (int i = 0; i < 100; i++) HALF(20u, 50u);
    assert(l.falls == 0u);              /* nothing to watch yet */
    fpvos_link_ask_rate(&low, 6, 200u);
    x = low;
    assert(fpvos_link_message(&x, 0u, -493312.5, 500.0f, l.in) == 0);
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_FALL, FPVOS_FALL_AT(4u, FPVOS_FALL_LIMIT), ++no)) == 1u);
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
    assert(n == 3);
    /* the next replies ask, whatever waits, and then none names the higher rate */
    const uint32_t head = FPVOS_SAY_HEAD(FPVOS_SAY_FALL, FPVOS_FALL_AT(3u, FPVOS_FALL_LIMIT), no + 1u);
    for (uint32_t i = 0u; i < 9u; i++) {
        const uint8_t s = (uint8_t)l.packet;
        if (i < 3u) assert(order(&l, head) == 0u); /* not while it is being said */
        x = i < 3u ? low : k;
        assert(fpvos_link_message(&x, s, -493312.5, 500.0f, want) == 0);
        fpvos_loop_next(&l, got);
        assert(memcmp(got, want, sizeof got) == 0);
    }
    for (int j = 0; j < 40; j++) HALF(4u, 0u);
    for (n = 0; l.falls == 1u; n++) HALF(15u, 0u); /* weaker and weaker, but nothing lost yet */
    printf("fall: %d half bursts at 15 passes\n", n);
    assert(n < 20);
    while (l.fall_left) fpvos_loop_next(&l, got);
    w[0] = 3u;                          /* the air unit has followed */
    for (int j = 0; j < 100; j++) HALF(16u, 0u);
    assert(l.falls == 2u);
    w[0] = 1u, w[2] = 2u;               /* two pairs: at 3 passes each it is too much as well */
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_FALL, FPVOS_FALL_AT(1u, FPVOS_FALL_LIMIT), ++no)) == 1u);
    for (int j = 0; j < 100; j++) HALF(8u, 0u);     /* 2 and 2 */
    assert(l.falls == 2u);
    for (int j = 0; j < 100; j++) HALF(14u, 0u);    /* 3 and 3 */
    assert(l.falls > 2u);
    while (l.fall_left) fpvos_loop_next(&l, got);
    const uint32_t before = l.falls;
    w[0] = 6u, w[1] = 0u, w[2] = 1u;    /* down at a base rate, and that fails too: the host's requests must get through */
    w[FPVOS_WORDS_FAILS] = 50u;
    for (int j = 0; j < 100; j++) fpvos_loop_heard(&l, w, 5u, 11u);
    assert(l.falls == before);
    /* another limit, for the bench */
    w[0] = 4u, w[2] = 4u;
    assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_FALL, FPVOS_FALL_AT(4u, 4u), ++no)) == 1u);
    for (int j = 0; j < 100; j++) HALF(3u, 0u);
    assert(l.falls == before);
    for (int j = 0; j < 100; j++) HALF(6u, 0u);
    assert(l.falls > before);
    /* a wide link: the other image counts its rates in another order, and has up to 16 pairs */
    static const uint32_t as[FPVOS_BURST_RATES][2] = { { 3u, 16u }, { 4u, 16u }, { 1u, 8u }, { 2u, 8u }, { 0u, 4u }, { 0u, 2u } }; /* MCS 6, 8, 3, 5, 0, -1 */
    for (uint32_t i = 0u; i < FPVOS_BURST_RATES; i++) {
        uint32_t wide[FPVOS_BURST_HEAD_WORDS] = { 0u };
        const uint32_t is = l.falls;
        wide[FPVOS_BURST_H_RATE] = i + 1u;
        wide[FPVOS_BURST_H_PAIRS] = as[i][1];
        while (l.fall_left) fpvos_loop_next(&l, got);
        assert(order(&l, FPVOS_SAY_HEAD(FPVOS_SAY_FALL, FPVOS_FALL_AT(as[i][0] ? as[i][0] : 1u, FPVOS_FALL_LIMIT), ++no)) == 1u);
        for (uint32_t p = 0u; p < as[i][1]; p++) wide[FPVOS_BURST_H_TOOK + p] = 1u;
        for (int j = 0; j < 100; j++) fpvos_loop_heard_wide(&l, wide);
        wide[FPVOS_BURST_H_FAILS + as[i][1] - 1u] = 9u; /* one bad burst is nothing yet, three half bursts in a row are */
        for (int j = 0; j < 2; j++) fpvos_loop_heard_wide(&l, wide);
        assert(l.falls == is);
        fpvos_loop_heard_wide(&l, wide);
        assert(l.falls == is + (as[i][0] != 0u));
    }
    fpvos_loop_reset(&l);
    assert(l.falls > 2u && !l.fall_rate); /* the host goes by its changes */
#undef HALF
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
    test_fall();
    test_link();
    test_ground();
    test_command_layout();
    printf("fpvos_reply_test: ok\n");
    return 0;
}
