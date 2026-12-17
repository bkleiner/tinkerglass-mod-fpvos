/*
 * open8030_mac_test.c — host unit tests for the Open8030 MAC & control codec.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "open8030_mac.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_dev_uplink_vector(void) {
    /* Exact offline vector from gehee/Open8030 docs/wireless-protocol.md */
    static const uint8_t want[24] = {
        0x58, 0x00, 0xcd, 0xd6, 0x00, 0x00, 0x10, 0x00,
        0x10, 0x00, 0xa0, 0xfc, 0x21, 0x02, 0x40, 0x00,
        0x01, 0x02, 0x03, 0x04, 0x00, 0x00, 0x00, 0x00,
    };
    open8030_dev_report rep = {
        .state = 1,
        .slot = OPEN8030_SLOT_UNASSIGNED,
        .pairing = 0,
        .rx_channel = 2,
        .slot_value = 0x3f, /* must be suppressed for slot 8 */
        .status_bits = 0x40,
        .local_id = { 0x01, 0x02, 0x03, 0x04 },
    };
    uint8_t got[32];
    int n = open8030_encode_dev_packet(0, &rep, 0, NULL, 0, got, sizeof got);
    assert(n == 24);
    assert(memcmp(got, want, sizeof want) == 0);

    open8030_mac_packet pkt;
    assert(open8030_mac_parse(got, (size_t)n, &pkt) == 0);
    assert(pkt.seq == 0);
    assert(pkt.outband_len == 16);
    assert(pkt.payload_count == 0);
    assert(pkt.wire_len == 24);

    /* Corrupt header CRC -> must fail */
    got[2] ^= 0x01u;
    assert(open8030_mac_parse(got, (size_t)n, &pkt) == -5);
}

static void test_phy_ctrl_zero_vector(void) {
    /* All-zero 7-byte PHY control yields 0x1e (docs/wireless-protocol.md) */
    uint8_t zero[7] = { 0 };
    assert(open8030_phy_ctrl_check(zero) == 0x1eu);
}

static void test_ap_compact_and_full(void) {
    uint8_t compact[6] = { 0x00, 0x07, 0xab, 0x06, 0x55, 0x01 };
    compact[0] = open8030_crc8_update(0u, compact + 1, 5u);
    open8030_ap_compact_ctrl cc;
    assert(open8030_parse_ap_compact(compact, sizeof compact, &cc) == 0);
    assert(cc.seq == 0x07);
    assert(cc.token == 0xab);
    assert(cc.state == 2);
    assert(cc.slot_flag == 1);
    assert(cc.status_flags == 5);
    assert(cc.power_index == (uint8_t)(((0x55u >> 3) & 0x1fu) | 0x20u));

    uint8_t full[32];
    memset(full, 0, sizeof full);
    full[0] = 32;
    full[1] = 9;
    full[3] = 0x40; /* mode 0, acq_flag 1 */
    full[4] = 0x01; /* slot 0 */
    full[6] = 23;
    full[7] = 23;
    full[8] = 0x66; full[9] = 0x00; full[10] = 0x00; full[11] = 0x00;
    full[12] = 0x02; full[13] = 0x42; /* slot 0 record */
    uint8_t acc = 0;
    for (size_t i = 0; i < sizeof full; i++) acc = open8030_crc8_step((uint8_t)(acc ^ full[i]));
    full[2] = acc;

    open8030_ap_full_ctrl fc;
    assert(open8030_parse_ap_full(full, sizeof full, &fc) == 0);
    assert(fc.seq == 9);
    assert(fc.rx_channel == 23 && fc.tx_channel == 23);
    assert(fc.slot_records[0] == 0x4202u);
}

static void test_port0_cmd_and_payload_packet(void) {
    uint8_t ack_payload[1] = { 0x1e };
    uint8_t cmd_buf[16];
    int cn = open8030_port0_encode(4, ack_payload, 1, cmd_buf, sizeof cmd_buf);
    assert(cn == 5);

    open8030_port0_cmd parsed;
    size_t consumed = 0;
    assert(open8030_port0_parse(cmd_buf, (size_t)cn, &parsed, &consumed) == 0);
    assert(consumed == 5);
    assert(parsed.cmd == 4 && parsed.length == 1 && parsed.payload[0] == 0x1e);

    open8030_dev_report rep = {
        .state = 2,
        .slot = 0,
        .pairing = 0,
        .rx_channel = 23,
        .slot_value = 12,
        .status_bits = 0x40,
        .local_id = { 0x66, 0x00, 0x00, 0x01 },
    };
    uint8_t pkt_buf[64];
    int pn = open8030_encode_dev_packet(3, &rep, 0, cmd_buf, (size_t)cn, pkt_buf, sizeof pkt_buf);
    assert(pn == 28 + 5);

    open8030_mac_packet pkt;
    assert(open8030_mac_parse(pkt_buf, (size_t)pn, &pkt) == 0);
    assert(pkt.seq == 3);
    assert(pkt.payload_count == 1);
    assert(pkt.payloads[0].port == 0);
    assert(pkt.payloads[0].length == 5);
    assert(memcmp(pkt.payloads[0].data, cmd_buf, 5) == 0);
}

static void test_channels(void) {
    assert(open8030_channel_freq_khz(0) == 4915000u);
    assert(open8030_channel_freq_khz(23) == 5740000u);
    assert(open8030_channel_freq_khz(41) == 6395000u);
    assert(open8030_channel_freq_khz(42) == 0u);
}

int main(void) {
    test_dev_uplink_vector();
    test_phy_ctrl_zero_vector();
    test_ap_compact_and_full();
    test_port0_cmd_and_payload_packet();
    test_channels();
    printf("open8030_mac_test: all tests passed\n");
    return 0;
}
