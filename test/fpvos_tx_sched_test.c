/*
 * fpvos_tx_sched_test.c — host checks for the L1C one-reply-per-cycle TX scheduler math
 * (include/fpvos_tx_sched.h) and the AP CMD_SCHED_CTL safety gates against the real
 * ar8030_tx.c program / TXDFE descriptor builders.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_tx.h"
#include "fpvos_track.h"
#include "fpvos_tx_sched.h"

static int g_fail;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
            g_fail++;                                                    \
        }                                                                \
    } while (0)

_Static_assert(sizeof(struct fpvos_sched) == FPVOS_SCHED_SIZE, "sched block size");
_Static_assert(FPVOS_SCHED_BASE + FPVOS_SCHED_SIZE <= 0x733f8700u, "sched block inside zeroed range");

static void test_bb28(void) {
    CHECK(fpvos_sched_lin(0u) == 0u);
    CHECK(fpvos_sched_lin((1023u << 20) | 122879u) == FPVOS_SCHED_WRAP - 1u);
    for (uint32_t lin = 0u; lin < FPVOS_SCHED_WRAP; lin += 7919u * 13u)
        CHECK(fpvos_sched_lin(fpvos_sched_bb28(lin)) == lin);
    CHECK(fpvos_sched_sub(5u, 10u) == FPVOS_SCHED_WRAP - 5u);
    CHECK(fpvos_sched_sub(10u, 5u + FPVOS_SCHED_WRAP) == 5u);
}

static void test_split(void) {
    CHECK(FPVOS_SCHED_WAIT_WORDS == 4u && FPVOS_SCHED_WAIT_MIN == 4u);
    CHECK(FPVOS_SCHED_WAIT_MAX == 4u * 0xffffu);
    for (uint32_t w = FPVOS_SCHED_WAIT_MIN; w <= FPVOS_SCHED_WAIT_MAX; w++) {
        uint32_t ww[FPVOS_SCHED_WAIT_WORDS];
        fpvos_sched_split(w, ww);
        uint32_t sum = 0u;
        int bad = 0;
        for (uint32_t i = 0u; i < FPVOS_SCHED_WAIT_WORDS; i++) {
            if (ww[i] < 1u || ww[i] > 0xffffu) bad = 1;
            sum += ww[i];
        }
        if (bad || sum != w) {
            CHECK(0 && "split range");
            break;
        }
        uint32_t ref[AR8030_S2_RFC_WAIT_WORDS];
        if (ar8030_s2_rfc_split_wait(w, ref) != 0 ||
            ref[0] != ww[0] || ref[1] != ww[1] || ref[2] != ww[2] || ref[3] != ww[3]) {
            CHECK(0 && "agrees with ar8030_s2_rfc_split_wait range");
            break;
        }
    }
    CHECK(fpvos_sched_decide(3u) == FPVOS_SCHED_MISSED);
    CHECK(fpvos_sched_decide(4u) == FPVOS_SCHED_FIRE);
    CHECK(fpvos_sched_decide(FPVOS_SCHED_WAIT_MAX) == FPVOS_SCHED_FIRE);
    CHECK(fpvos_sched_decide(FPVOS_SCHED_WAIT_MAX + 1u) == FPVOS_SCHED_NOT_YET);
    CHECK(fpvos_sched_decide(FPVOS_SCHED_WRAP - 100u) == FPVOS_SCHED_MISSED);
}

/* Mimic l1c_bridge.c sched_slot() over many subframes: exactly one fire per cycle, each tick-exact
 * on air (sf base + lat_total + wait == target), across the 1024-sf bb28 wrap. */
static void test_schedule(double period_ticks, uint32_t lat_total, uint32_t start_sf) {
    uint32_t period_q8 = (uint32_t)llround(period_ticks * 256.0);
    uint32_t tx = (start_sf * FPVOS_SCHED_TICKS_SF + 400000u) % FPVOS_SCHED_WRAP, frac = 0u;
    double ideal = (double)tx;
    uint32_t fires = 0u, late = 0u;
    double max_err = 0.0;
    const uint32_t n_sf = 3u * 1024u + 17u;
    for (uint32_t i = 0; i < n_sf; i++) {
        uint32_t sf = (start_sf + i) & 1023u;
        uint32_t w = fpvos_sched_wait(tx, sf, lat_total);
        int d = fpvos_sched_decide(w);
        for (int g = 0; g < 4 && d == FPVOS_SCHED_MISSED; g++) {
            late++;
            fpvos_sched_advance(&tx, &frac, period_q8);
            ideal += period_ticks;
            w = fpvos_sched_wait(tx, sf, lat_total);
            d = fpvos_sched_decide(w);
        }
        if (d != FPVOS_SCHED_FIRE) continue;
        uint32_t on_air = (sf * FPVOS_SCHED_TICKS_SF + lat_total + w) % FPVOS_SCHED_WRAP;
        CHECK(on_air == tx);
        double e = (double)tx - fmod(ideal, (double)FPVOS_SCHED_WRAP);
        if (e > 0.5 * FPVOS_SCHED_WRAP) e -= FPVOS_SCHED_WRAP;
        if (e < -0.5 * FPVOS_SCHED_WRAP) e += FPVOS_SCHED_WRAP;
        double err = fabs(e);
        if (err > max_err) max_err = err;
        uint32_t hold = fpvos_sched_hold(lat_total, w, 204800u);
        CHECK(hold >= 3u && hold <= 7u);
        /* power-down is not before the burst end */
        CHECK((hold - 1u) * FPVOS_SCHED_TICKS_SF >= lat_total + w + 204800u ||
              hold == 7u);
        fires++;
        fpvos_sched_advance(&tx, &frac, period_q8);
        ideal += period_ticks;
    }
    double expect = (double)n_sf * FPVOS_SCHED_TICKS_SF / period_ticks;
    CHECK(fabs((double)fires - expect) <= 1.5);
    CHECK(late == 0u);
    CHECK(max_err < 1.5); /* integer tick (frac kept separately) + Q8 period rounding drift */
    printf("  schedule T=%.1f lat=%u: %u fires (expect %.1f) late=%u max_err=%.3f ticks\n",
           period_ticks, lat_total, fires, expect, late, max_err);
}

/* An anchor far in the past is caught up within a few RFC calls (4 cycles per call). */
static void test_catch_up(void) {
    uint32_t period_q8 = (uint32_t)llround(692293.6 * 256.0);
    uint32_t tx = 0u, frac = 0u, late = 0u;
    uint32_t sf = 40u; /* 4.9 M ticks ~ 7 cycles after the anchor */
    for (uint32_t call = 0; call < 4u; call++, sf++) {
        uint32_t w = fpvos_sched_wait(tx, sf, AR8030_S2_PRE_SLOT_ADVANCE);
        for (int g = 0; g < 4 && fpvos_sched_decide(w) == FPVOS_SCHED_MISSED; g++) {
            late++;
            fpvos_sched_advance(&tx, &frac, period_q8);
            w = fpvos_sched_wait(tx, sf, AR8030_S2_PRE_SLOT_ADVANCE);
        }
    }
    CHECK(late == 8u); /* cycles 0..7 lie before sf 40's commit: skipped, never fired */
    CHECK(tx > sf * FPVOS_SCHED_TICKS_SF);
}

/* Gain writes against the mute words of rx_mute, over whole cycles, across the timer's wrap and with next_tx either way round */
static void test_spi0_free(void) {
    const uint32_t pq8 = 177228834u, period = pq8 >> 8, burst = 221184u, G = FPVOS_SCHED_SPI0_GUARD;
    for (uint32_t start = 1000u; start < FPVOS_SCHED_WRAP; start += FPVOS_SCHED_WRAP / 7u) {
        uint32_t open = 0u, n = 0u;
        for (uint32_t t = 0u; t < period; t += 977u, n++) {
            const uint32_t now = (start + t) % FPVOS_SCHED_WRAP;
            const int want = t > burst + G && t < period - G;
            CHECK(fpvos_sched_spi0_free(now, start, pq8, burst) == want);                                  /* its own start */
            CHECK(fpvos_sched_spi0_free(now, (start + period) % FPVOS_SCHED_WRAP, pq8, burst) == want);     /* the one after */
            CHECK(fpvos_sched_spi0_free(now, (start + 2u * period) % FPVOS_SCHED_WRAP, pq8, burst) == want);
            open += (uint32_t)want;
        }
        CHECK(open > n / 2u);
    }
    CHECK(fpvos_sched_spi0_free(5u, 0u, 0u, 0u) == 1); /* no scheduler */
}

/* When no burst is on air, seen from any time in the cycle, before and after the block the place is given for */
static void test_pause(void) {
    fpvos_bins_sched s;
    memset(&s, 0, sizeof s);
    s.period = 129229504; /* 5633.96 us */
    s.pos = 1234 * 4096;
    const double at0 = 1234.0 * 122880 / 5600, period = 692301.0;
    for (uint32_t block = 5000u; block < FPVOS_SCHED_WRAP; block += FPVOS_SCHED_WRAP / 5u) {
        uint32_t open = 0u, n = 0u;
        for (int32_t t = -100000; t < 1500000; t += 1777, n++) {
            const uint32_t now = (uint32_t)(((int64_t)block + t + FPVOS_SCHED_WRAP) % FPVOS_SCHED_WRAP);
            double p = fmod(t - at0 + 4 * period, period);
            const int free_ = fpvos_track_pause(&s, block, now);
            if (p > 322331.0 + 7600 && p < period - 7600) CHECK(free_);
            if (p < 322331.0 + 7100 || p > period - 7100) CHECK(!free_);
            open += (uint32_t)free_;
        }
        CHECK(open > n * 4u / 10u);
    }
}

static void test_gates(void) {
    ar8030_s2_rfc_tx_prog p;
    uint16_t raw_on[32];
    uint32_t spi[64];
    for (uint8_t cm = 1u; cm <= 3u; cm++) {
        CHECK(ar8030_s2_build_rfc_tx_prog(0u, cm, AR8030_S2_TX_GAIN_SAFE_MIN, 0x20u, 204800u, &p) == 0);
        CHECK(p.spi_count <= 64u && p.desc_count >= 4u && p.desc_count <= 32u);
        CHECK(fpvos_sched_spi_safe(p.spi_words, p.spi_count));
        /* RFFE + RFIC strobe program must also pass the LIVE safety gate */
        ar8030_s2_rfc_tx_fe_opts fe;
        memset(&fe, 0, sizeof fe);
        fe.tx_strobe_reg[0] = 0x26u;
        fe.tx_strobe_reg[1] = 0x2eu;
        fe.rffe_en = 1u;
        fe.rffe_port = 0u;
        fe.rffe_usid = 0x5u;
        fe.rffe_tx_mode = 0x03u;
        fe.rffe_rx_mode = 0x01u;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, cm, AR8030_S2_TX_GAIN_SAFE_MIN, 0x20u, 204800u, &fe, &p) == 0);
        CHECK(p.spi_count <= 64u && p.desc_count <= 32u);
        CHECK(fpvos_sched_spi_safe(p.spi_words, p.spi_count));
        /* without the TX-off tail the TX chain stays on: must be rejected */
        size_t n_on = ar8030_s2_build_tx_on_spi(cm, AR8030_S2_TX_GAIN_SAFE_MIN, 0x20u, raw_on, 32u);
        for (uint32_t i = 0; i < n_on; i++) spi[i] = raw_on[i];
        CHECK(!fpvos_sched_spi_safe(spi, (uint32_t)n_on));
    }
    uint32_t hot[4] = { 0x0780u, 0x7c05u, 0x25ffu, 0x7c00u };
    CHECK(!fpvos_sched_spi_safe(hot, 4u));
    uint32_t hot0[3] = { 0x0780u, 0x7c00u, 0x2516u };
    CHECK(!fpvos_sched_spi_safe(hot0, 3u));
    uint32_t other[4] = { 0x0780u, 0x7c06u, 0x1080u, 0x7c00u };
    CHECK(!fpvos_sched_spi_safe(other, 4u));
    uint32_t bad_rffe[2] = { 0x02000001u, 0x01u };
    CHECK(!fpvos_sched_spi_safe(bad_rffe, 2u));
    /* TX registers: gain within the clamp, known enable/mode values, must end off */
    uint32_t ok_onoff[8] = { 0x0780u, 0x7c00u, 0x1715u, 0x160fu, 0x1007u, 0x166bu, 0x1000u, 0x160fu };
    CHECK(fpvos_sched_spi_safe(ok_onoff, 8u));
    uint32_t route_ok[9] = { 0x0780u, 0x7c00u, 0x110bu, 0x1715u, 0x160fu, 0x1007u, 0x166bu, 0x1000u, 0x160fu };
    CHECK(fpvos_sched_spi_safe(route_ok, 9u));
    uint32_t route_lb[3] = { 0x0780u, 0x7c00u, 0x114bu };
    CHECK(!fpvos_sched_spi_safe(route_lb, 3u));                  /* loopback route is not allowed */
    CHECK(!fpvos_sched_spi_safe(ok_onoff, 6u));                  /* TX left on */
    uint32_t hi_gain[3] = { 0x0780u, 0x7c00u, 0x1741u };
    CHECK(!fpvos_sched_spi_safe(hi_gain, 3u));                   /* above the bench clamp */
    uint32_t en6[4] = { 0x0780u, 0x7c00u, 0x1006u, 0x1000u };
    CHECK(!fpvos_sched_spi_safe(en6, 4u));                       /* unknown enable value */
    uint32_t rx_bad[3] = { 0x0780u, 0x7c00u, 0x2005u };
    CHECK(!fpvos_sched_spi_safe(rx_bad, 3u));                    /* unknown RX enable value */
    uint32_t rx_left_off[3] = { 0x0780u, 0x7c00u, 0x2000u };
    CHECK(!fpvos_sched_spi_safe(rx_left_off, 3u));               /* RX chain must be restored */
    uint32_t rx_ok[6] = { 0x0780u, 0x7c00u, 0x2000u, 0x2001u, 0x217du, 0x217cu };
    CHECK(fpvos_sched_spi_safe(rx_ok, 6u));
    uint32_t wake_ok[11] = { 0x0780u, 0x78c3u, 0x7c02u, 0x4269u, 0x7800u, 0x7c00u, 0x78c3u, 0x7c02u, 0x4268u, 0x7800u, 0x7c00u };
    CHECK(fpvos_sched_spi_safe(wake_ok, 11u));
    CHECK(!fpvos_sched_spi_safe(wake_ok, 4u));                   /* broadcast left on */
    uint32_t wake_bad[5] = { 0x0780u, 0x78c3u, 0x7c02u, 0x4566u, 0x7800u };
    CHECK(!fpvos_sched_spi_safe(wake_bad, 5u));                  /* only reg 0x42 in TX-bank broadcast */
    uint32_t bank3_ok[5] = { 0x0780u, 0x7c03u, 0x4500u, 0x4100u, 0x7c00u };
    CHECK(fpvos_sched_spi_safe(bank3_ok, 5u));
    CHECK(!fpvos_sched_spi_safe(bank3_ok, 4u));                  /* must return to bank 0 */
    uint32_t bank3_bad[4] = { 0x0780u, 0x7c03u, 0x46ffu, 0x7c00u };
    CHECK(!fpvos_sched_spi_safe(bank3_bad, 4u));                 /* non-stock bias value */
    uint32_t bc_rx[5] = { 0x0780u, 0x783cu, 0x7c02u, 0x4269u, 0x7800u };
    CHECK(!fpvos_sched_spi_safe(bc_rx, 5u));                     /* RX-bank broadcast is not ours */
    /* full programs with both options pass the gate */
    for (uint8_t cm = 1u; cm <= 3u; cm++) {
        ar8030_s2_rfc_tx_fe_opts fo; memset(&fo, 0, sizeof fo);
        fo.tx_wake = 1u; fo.rx_off = 1u; fo.tx_route = 0x0bu; fo.tx_bank_init = 2u;
        ar8030_s2_rfc_tx_prog pp;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, cm, 0x15u, 0x20u, 2000u, &fo, &pp) == 0);
        CHECK(fpvos_sched_spi_safe(pp.spi_words, pp.spi_count));
    }
    /* rx_mute: ant 0/1 (the other RFIC, SPI port 0) off during the burst; nothing else in the program moves */
    for (uint32_t v = 0u; v < 4u; v++) {
        const uint32_t burst = (v & 1u) ? 2000u : AR8030_S2_MAX_TX_BURST_TICKS;
        ar8030_s2_rfc_tx_fe_opts fo; memset(&fo, 0, sizeof fo);
        fo.fem_bank1_en = 1u; fo.fem_bank1_tx = 0x57u; fo.fem_bank1_rx = 0x4bu;
        if (v & 2u) { fo.fem_bank2_en = 1u; fo.fem_bank2_tx = 1u; fo.fem_bank2_rx = 2u; }
        ar8030_s2_rfc_tx_prog a, b;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(1u, 1u, 0x15u, 0x20u, burst, &fo, &a) == 0);
        fo.rx_mute = 1u;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(1u, 1u, 0x15u, 0x20u, burst, &fo, &b) == 0);
        CHECK(b.spi_count <= 64u && b.desc_count <= 32u);
        CHECK(fpvos_sched_spi_safe(b.spi_words, b.spi_count));
        CHECK(!fpvos_sched_spi_safe(b.spi_words, b.spi_count - 7u)); /* chains left off */

        static const uint32_t off_w[4] = { 0x0780u, 0x7c00u, 0x2000u, 0x2800u };
        static const uint32_t on_w[8] = { 0x0780u, 0x7c00u, 0x2001u, 0x217du, 0x217cu, 0x2801u, 0x297du, 0x297cu };
        uint32_t left[32], n = 0u, port0 = 0u, start = 0u, stop = 0u, off_at = 0u, on_at = 0u, tx_off_at = 0u;
        for (uint32_t i = 0u; i < b.desc_count; i++) {
            const uint32_t w = b.desc_words[i];
            if (w == 0x30110a8cu) start = i;
            if (w == 0x301001eau) stop = i;
            if ((w & 0xfe000000u) == 0x92000000u && stop) tx_off_at = i;
            if ((w & 0xfe000000u) == 0x90000000u) {
                const uint32_t cnt = ((w >> 19) & 0x3fu) + 2u, at = w & 0xffffu;
                if (port0++ == 0u) {
                    off_at = i;
                    CHECK(cnt == 4u && memcmp(&b.spi_words[at], off_w, sizeof off_w) == 0);
                } else {
                    on_at = i;
                    CHECK(cnt == 8u && memcmp(&b.spi_words[at], on_w, sizeof on_w) == 0);
                    CHECK(b.desc_words[i - 1u] == 6u * AR8030_S2_RFC_SPI_WORD_TICKS); /* the TX-off burst has ended */
                    n--;                                                          /* that wait is ours too */
                }
                continue;
            }
            left[n++] = w;
        }
        CHECK(port0 == 2u);
        CHECK(off_at == start + 1u);                             /* after the start strobe: on-air time unchanged */
        CHECK(stop > off_at && tx_off_at > stop && on_at == tx_off_at + 2u);
        CHECK(b.desc_words[on_at + 1u] == 0x0000000au);          /* then the stock tail */
        CHECK(n == a.desc_count && memcmp(left, a.desc_words, n * 4u) == 0);
        CHECK(memcmp(a.spi_words, b.spi_words, a.spi_count * 4u) == 0);
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, 1u, 0x15u, 0x20u, burst, &fo, &b) != 0); /* port 0 transmits */
    }
    /* stock's second enable variant: exact words only, still must end off */
    for (uint8_t cm = 1u; cm <= 3u; cm++) {
        ar8030_s2_rfc_tx_fe_opts fo; memset(&fo, 0, sizeof fo);
        fo.tx_aux = 1u;
        ar8030_s2_rfc_tx_prog pp;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, cm, 0x15u, 0x20u, 2000u, &fo, &pp) == 0);
        CHECK(fpvos_sched_spi_safe(pp.spi_words, pp.spi_count));
        fo.tx_wake = 1u; fo.rx_off = 1u; fo.tx_route = 0x0bu; fo.tx_bank_init = 2u;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, cm, 0x15u, 0x20u, 2000u, &fo, &pp) == 0);
        CHECK(pp.spi_count <= 64u && fpvos_sched_spi_safe(pp.spi_words, pp.spi_count));
    }
    uint32_t aux_ok[11] = { 0x0780u, 0x7c00u, 0x1715u, 0x160fu, 0x1007u, 0x7c03u, 0x7291u, 0x7c00u, 0x167bu, 0x1000u, 0x160fu };
    CHECK(fpvos_sched_spi_safe(aux_ok, 11u));
    CHECK(!fpvos_sched_spi_safe(aux_ok, 9u));                    /* TX left on */
    uint32_t aux_bad[4] = { 0x0780u, 0x7c03u, 0x72ffu, 0x7c00u };
    CHECK(!fpvos_sched_spi_safe(aux_bad, 4u));                   /* non-stock value */
    /* full stock deep wake: exact words only */
    for (uint8_t cm = 1u; cm <= 3u; cm++) {
        ar8030_s2_rfc_tx_fe_opts fo; memset(&fo, 0, sizeof fo);
        fo.tx_wake = 2u; fo.rx_off = 1u; fo.tx_route = 0x0bu; fo.tx_aux = 1u;
        ar8030_s2_rfc_tx_prog pp;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, cm, 0x15u, 0x20u, 2000u, &fo, &pp) == 0);
        CHECK(pp.spi_count <= 64u && fpvos_sched_spi_safe(pp.spi_words, pp.spi_count));
        fo.tx_bank_init = 1u;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, cm, 0x15u, 0x20u, 2000u, &fo, &pp) != 0);
    }
    uint32_t bank1_bad[4] = { 0x0780u, 0x7c01u, 0x5400u, 0x7c00u };
    CHECK(!fpvos_sched_spi_safe(bank1_bad, 4u));                 /* sleep value would stop the LO */
    uint32_t rxbank_bad[6] = { 0x0780u, 0x783cu, 0x7c04u, 0x4368u, 0x7800u, 0x7c00u };
    CHECK(!fpvos_sched_spi_safe(rxbank_bad, 6u));                /* RX banks may only be woken */
    /* chain 0 antenna switch select: RFFE port 2, USID 0x0b, reg 0x00 = one-hot, then the 0x1c trigger */
    {
        ar8030_s2_rfc_tx_fe_opts fo; memset(&fo, 0, sizeof fo);
        fo.rffe_en = 1u; fo.rffe_port = 2u; fo.rffe_usid = 0x0bu; fo.rffe_ant_sw = 1u; fo.rffe_tx_mode = fo.rffe_rx_mode = 2u;
        ar8030_s2_rfc_tx_prog pp;
        CHECK(ar8030_s2_build_rfc_tx_prog_ex(0u, 1u, 0x15u, 0x20u, 2000u, &fo, &pp) == 0);
        CHECK(fpvos_sched_spi_safe(pp.spi_words, pp.spi_count));
        uint32_t k = pp.spi_count - 8u;
        CHECK(pp.spi_words[k] == 0x01b00000u && pp.spi_words[k + 1u] == 2u);
        CHECK(pp.spi_words[k + 2u] == 0x01b0001cu && pp.spi_words[k + 3u] == 7u);
    }
    uint32_t bcast[3] = { 0x0780u, 0x78c3u, 0x7c00u };
    CHECK(!fpvos_sched_spi_safe(bcast, 3u));                     /* broadcast/bank writes */

    uint32_t d[AR8030_S2_TXDFE_DESC_WORDS];
    const uint32_t slots[2] = { 0x73100000u, 0x7311e000u };
    for (int k = 0; k < 2; k++) {
        CHECK(ar8030_s2_build_txdfe_desc(slots[k], 25600u, (uint8_t)(0x50 + k), d) == 0);
        CHECK(fpvos_sched_txdfe_ok(d, slots[k], 25600u));
        CHECK(!fpvos_sched_txdfe_ok(d, slots[k ^ 1], 25600u));
        CHECK(!fpvos_sched_txdfe_ok(d, slots[k], 24576u));
    }
    /* both slots, at full size, fit the TXDFE0 window */
    CHECK(slots[0] + 25600u * 4u <= AR8030_S2_TXDFE_DMA_MAX_END);
    CHECK(slots[1] + 25600u * 4u <= AR8030_S2_TXDFE_DMA_MAX_END);

    /* Hold duration covers commit->next-sf offset when lat_total is uncalibrated (< 1 sf) */
    CHECK(fpvos_sched_hold(5280u, 2u, ar8030_s2_txdfe_burst_ticks(1024u)) == 3u);
    CHECK(fpvos_sched_hold(5280u, 2u, ar8030_s2_txdfe_burst_ticks(20864u)) == 4u);
    CHECK(fpvos_sched_hold(5280u, 100000u, ar8030_s2_txdfe_burst_ticks(25600u)) == 5u);
    CHECK(fpvos_sched_hold(128120u, 100000u, ar8030_s2_txdfe_burst_ticks(25600u)) == 5u);
}

static void test_schedule_nonidle(double period_ticks, uint32_t lat_total) {
    uint32_t period_q8 = (uint32_t)llround(period_ticks * 256.0);
    uint32_t tx = 400000u, frac = 0u, fires = 0u, late = 0u;
    const uint32_t n_sf = 3u * 1024u;
    for (uint32_t i = 0; i < n_sf; i++) {
        /* 1 in 6 subframes (~17%) is non-idle (stock RFC program); 4-word wait skips cleanly over it. */
        if ((i % 6u) == 0u) continue;
        uint32_t sf = i & 1023u;
        uint32_t w = fpvos_sched_wait(tx, sf, lat_total);
        int d = fpvos_sched_decide(w);
        for (int g = 0; g < 4 && d == FPVOS_SCHED_MISSED; g++) {
            late++;
            fpvos_sched_advance(&tx, &frac, period_q8);
            w = fpvos_sched_wait(tx, sf, lat_total);
            d = fpvos_sched_decide(w);
        }
        if (d != FPVOS_SCHED_FIRE) continue;
        fires++;
        fpvos_sched_advance(&tx, &frac, period_q8);
    }
    double expect = (double)n_sf * FPVOS_SCHED_TICKS_SF / period_ticks;
    CHECK(fabs((double)fires - expect) <= 1.5);
    CHECK(late == 0u);
    printf("  schedule-nonidle (17%% busy) T=%.1f: %u fires (expect %.1f) late=%u\n",
           period_ticks, fires, expect, late);
}

static void test_strip_fem1(void) {
    uint32_t d[7] = {
        0x383c0028u, 0x294b0001u, 0x92100000u, 0x294b0028u, 0x294b0000u, 0x10000000u, 0x00000001u
    };
    uint32_t n = fpvos_sched_strip_fem1(d, 7u);
    CHECK(n == 3u);
    CHECK(d[0] == 0x383c0028u);
    CHECK(d[1] == 0x00000001u);
    CHECK(d[2] == 0x92100000u);
    CHECK(d[3] == 0x00000028u);
    CHECK(d[4] == 0x00000001u);
    CHECK(d[5] == 0x10000000u);
    CHECK(d[6] == 0x00000001u);
    CHECK(fpvos_sched_strip_fem1(d, 7u) == 0u);
}

int main(void) {
    {   /* anchor word carries the measured period; 0 keeps it, implausible values are ignored */
        const uint32_t nom = 177230321u, meas = 177229146u; /* 5634.000 us, 5633.9626 us */
        CHECK((fpvos_sched_anchor_word(0x5au, meas) & 0xffu) == 0x5au);
        CHECK(fpvos_sched_anchor_period(nom, fpvos_sched_anchor_word(0x5au, meas)) == meas);
        CHECK(fpvos_sched_anchor_period(meas, fpvos_sched_anchor_word(0u, nom)) == nom);
        CHECK(fpvos_sched_anchor_period(nom, 0x5au) == nom);
        CHECK(fpvos_sched_anchor_period(nom, fpvos_sched_anchor_word(0u, nom + 400000u)) == nom);
        CHECK(fpvos_sched_anchor_period(nom, fpvos_sched_anchor_word(0u, nom - 400000u)) == nom);
        CHECK(fpvos_sched_anchor_period(0x0b000010u, fpvos_sched_anchor_word(0u, 0x0afffff0u)) == 0x0afffff0u); /* 24-bit wrap */
    }

    test_bb28();
    test_split();
    test_schedule(692293.6, AR8030_S2_PRE_SLOT_ADVANCE, 0u);
    test_schedule(692293.6, AR8030_S2_PRE_SLOT_ADVANCE + 2000u, 1000u);
    test_schedule(1384587.2, AR8030_S2_PRE_SLOT_ADVANCE, 513u);
    test_schedule_nonidle(692293.6, AR8030_S2_PRE_SLOT_ADVANCE);
    test_strip_fem1();
    test_catch_up();
    test_gates();
    test_spi0_free();
    test_pause();
    if (g_fail) {
        fprintf(stderr, "fpvos_tx_sched_test: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("fpvos_tx_sched_test: OK\n");
    return 0;
}
