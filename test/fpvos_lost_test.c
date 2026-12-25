/*
 * fpvos_lost_test.c — which blocks the modem asks for again, which it gives up, and the packet's number as it reads it.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_phy.h"
#include "fpvos_lost.h"
#include "fpvos_order.h"
#include "open8030_mac.h"

_Static_assert(FPVOS_LOST_WAIT == FPVOS_ORDER_WAIT, "the modem gives up when the host stops waiting");
_Static_assert(FPVOS_LOST_BACK == FPVOS_ORDER_BACK, "and both take the same for a new start");

static fpvos_lost L;
static uint32_t good(int s) { return fpvos_lost_block(&L, 1, (uint8_t)s, 1); }
static uint32_t hurt(int s) { return fpvos_lost_block(&L, 1, (uint8_t)s, 0); }
static uint32_t lost(void) { return fpvos_lost_block(&L, 0, 0u, 0); }

static void test_blocks(void) {
    fpvos_lost_init(&L);
    for (int s = 250; s < 300; s++) assert(good(s) == 0u);                  /* all well, over the end of the numbers */
    assert(!L.gone && !L.mended && !L.spared);

    /* damaged: again. Its copy comes two blocks later */
    assert(hurt(44) == FPVOS_LOST_AGAIN && good(45) == 0u && good(44) == 0u);
    assert(L.mended == 1u && L.n == 0u);
    /* the copy is damaged too: again, while another one can still come in time */
    assert(hurt(46) == FPVOS_LOST_AGAIN && good(47) == 0u);
    assert(hurt(46) == FPVOS_LOST_AGAIN && good(48) == 0u);                 /* 2 and 3 are left */
    assert(hurt(46) == 0u);                                                 /* 1: too late */
    assert(good(49) == FPVOS_LOST_GONE && L.gone == 1u && L.n == 0u);
    /* one that has come whole comes again, damaged: let it be */
    assert(hurt(48) == 0u && L.spared == 1u && good(50) == 0u && L.gone == 1u);
    /* the air unit leaves numbers out now and then: nothing is missing */
    assert(good(53) == 0u && good(54) == 0u);
    for (int s = 55; s < 62; s++) assert(good(s) == 0u);
    assert(L.gone == 1u);

    /* not even the number: again. It comes behind newer ones */
    assert(lost() == FPVOS_LOST_AGAIN && good(63) == 0u && good(62) == 0u && L.mended == 2u);
    for (int s = 64; s < 72; s++) assert(good(s) == 0u);
    assert(L.gone == 1u);
    /* the block that was lost was a copy itself: no number is left out */
    assert(lost() == FPVOS_LOST_AGAIN);
    for (int s = 72; s < 80; s++) assert(good(s) == 0u);
    assert(L.gone == 1u);
    /* it never comes */
    assert(lost() == FPVOS_LOST_AGAIN && good(81) == 0u && good(82) == 0u && good(83) == 0u && good(84) == 0u);
    assert(good(85) == FPVOS_LOST_GONE && L.gone == 2u);
    /* a whole burst, both come again as damaged copies, then whole */
    assert(lost() == FPVOS_LOST_AGAIN && lost() == FPVOS_LOST_AGAIN && good(88) == 0u);
    assert(hurt(86) == FPVOS_LOST_AGAIN && hurt(87) == FPVOS_LOST_AGAIN && good(86) == 0u && good(87) == 0u);
    for (int s = 89; s < 99; s++) assert(good(s) == 0u);
    assert(L.gone == 2u && L.mended == 4u && !L.n && !L.lost);
    /* the air unit starts anew: nothing of before counts */
    assert(hurt(99) == FPVOS_LOST_AGAIN && good(227) == 0u);
    for (int s = 228; s < 237; s++) assert(good(s) == 0u);
    assert(L.gone == 2u);
    /* a gap: given up once, and counted */
    for (int i = 0; i < 40; i++) assert(lost() & FPVOS_LOST_AGAIN);
    assert(good(240) == 0u && good(241) == 0u && good(242) == 0u && good(243) == 0u);
    assert(good(244) == FPVOS_LOST_GONE && L.gone > 2u);
}

/* The header's bits in the words as the DSP leaves them, by ar8030_words_bits() */
static void test_number(void) {
    for (int vecs = 5; vecs <= 7; vecs++) {
        const ar8030_ldpc_rate rate = vecs == 7 ? AR8030_LDPC_R34 : vecs == 6 ? AR8030_LDPC_R23 : AR8030_LDPC_R12;
        const int bits = AR8030_LDPC_N - ar8030_ldpc_checks(rate), pairs = 4;
        static uint8_t packed[4 * 7 * 64], data[8 * 2304], back[8 * 2304], scr[8 * 2304], raw[2304];
        static uint16_t words[4 * 7 * 32];
        ar8030_data_scrambler(scr, sizeof scr);
        for (int count = 0; count <= 17; count += count < 3 ? 1 : 7) {
            /* a block: the part's header, the packet's with `count` contents, anything behind it */
            for (size_t i = 0u; i < sizeof raw; i++) raw[i] = (uint8_t)rand();
            uint8_t *m = raw + 5;
            m[0] = OPEN8030_MAC_MAGIC, m[1] = 0u, m[2] = m[3] = 0u, m[4] = (uint8_t)(200 + count), m[6] = 0u, m[7] = (uint8_t)count;
            for (int i = 0; i < count; i++) m[8 + 4 * i] = 1u, m[9 + 4 * i] = m[10 + 4 * i] = m[11 + 4 * i] = 0u; /* nothing in them */
            const uint16_t crc = open8030_crc16(m, 8u + 4u * (size_t)count);
            m[2] = (uint8_t)crc, m[3] = (uint8_t)(crc >> 8);
            open8030_mac_packet pkt;
            assert((open8030_mac_parse(m, 600u, &pkt) == 0) == (count <= 16));
            for (int i = 0; i < 2 * pairs * bits; i++) data[i] = (uint8_t)((raw[i / 8] >> (7 - i % 8) & 1) ^ scr[i]);
            /* into the words: each bit where ar8030_words_bits() takes it from */
            memset(packed, 0, sizeof packed);
            for (size_t at = 0u; at < (size_t)pairs * (size_t)vecs * 64u * 8u; at++) { /* which data bit a bit of the words is */
                packed[at / 8u] = (uint8_t)(1u << at % 8u);
                ar8030_words_bits(packed, rate, pairs, back);
                packed[at / 8u] = 0u;
                int which = -1;
                for (int i = 0; i < 2 * pairs * bits; i++) if (back[i]) which = i;
                if (which >= 0 && data[which]) words[at / 16u] |= (uint16_t)(1u << at % 16u);
                if (which >= 0 && !data[which]) words[at / 16u] &= (uint16_t)~(1u << at % 16u);
            }
            ar8030_words_bits((const uint8_t *)words, rate, pairs, back);
            assert(memcmp(back, data, (size_t)(2 * pairs * bits)) == 0);
            uint8_t seq = 0u;
            const uint32_t kind = fpvos_lost_number(words, (uint32_t)vecs, &seq);
            assert(kind == (count > 16 ? 0u : count ? 1u : 2u) && (!kind || seq == 200 + count));
            /* a bit of the header wrong: none */
            for (int i = 8 * 5; i < 8 * (5 + 8 + 4 * count) && count <= 16; i += 7) {
                data[i] ^= 1u;
                for (size_t at = 0u; at < 16u * 32u * (size_t)vecs; at++) {
                    packed[at / 8u] = (uint8_t)(1u << at % 8u);
                    ar8030_words_bits(packed, rate, 1, back);
                    packed[at / 8u] = 0u;
                    if (back[i]) words[at / 16u] ^= (uint16_t)(1u << at % 16u);
                }
                assert(fpvos_lost_number(words, (uint32_t)vecs, &seq) == 0u);
                for (size_t at = 0u; at < 16u * 32u * (size_t)vecs; at++) {
                    packed[at / 8u] = (uint8_t)(1u << at % 8u);
                    ar8030_words_bits(packed, rate, 1, back);
                    packed[at / 8u] = 0u;
                    if (back[i]) words[at / 16u] ^= (uint16_t)(1u << at % 16u);
                }
                data[i] ^= 1u;
            }
        }
    }
}

int main(void) {
    test_blocks();
    test_number();
    printf("fpvos_lost_test: ok\n");
    return 0;
}
