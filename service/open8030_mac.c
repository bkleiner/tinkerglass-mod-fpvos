/*
 * open8030_mac.c — Open8030 / AR8030 over-the-air MAC & control codec.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "open8030_mac.h"

#include <string.h>

static const uint32_t k_channels_khz[OPEN8030_CHANNEL_COUNT] = {
    4915000u, 4945000u, 4975000u, 5005000u, 5035000u, 5065000u, 5120000u,
    5160000u, 5200000u, 5240000u, 5275000u, 5320000u, 5360000u, 5400000u,
    5440000u, 5839000u, 5475000u, 5510000u, 5545000u, 5580000u, 5620000u,
    5660000u, 5695000u, 5740000u, 5770000u, 5805000u, 5878000u, 5914000u,
    5955000u, 5985000u, 6015000u, 6045000u, 6075000u, 6110000u, 6145000u,
    6180000u, 6220000u, 6255000u, 6290000u, 6325000u, 6360000u, 6395000u,
};

uint32_t open8030_channel_freq_khz(uint8_t index) {
    return index < OPEN8030_CHANNEL_COUNT ? k_channels_khz[index] : 0u;
}

static uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static uint16_t crc16_step(uint16_t crc, uint8_t byte) {
    crc ^= (uint16_t)((uint16_t)byte << 8);
    for (int bit = 0; bit < 8; bit++) {
        if (crc & 0x8000u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
        else crc = (uint16_t)(crc << 1);
    }
    return crc;
}

uint16_t open8030_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0;
    for (size_t i = 0; i < len; i++) crc = crc16_step(crc, data[i]);
    return crc;
}

static uint16_t crc16_zero_2_3(const uint8_t *data, size_t len) {
    uint16_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        uint8_t b = (i == 2 || i == 3) ? 0u : data[i];
        crc = crc16_step(crc, b);
    }
    return crc;
}

uint8_t open8030_crc8_step(uint8_t x) {
    static const uint8_t k_basis[8] = { 0x04u, 0x08u, 0x10u, 0x20u, 0x23u, 0x25u, 0x29u, 0x31u };
    if (x >= 248u) return 0u;
    uint8_t out = 0u;
    for (int b = 0; b < 8; b++) {
        if (x & (1u << b)) out ^= k_basis[b];
    }
    return out;
}

uint8_t open8030_crc8_update(uint8_t acc, const uint8_t *data, size_t len) {
    for (size_t i = 0; i < len; i++) acc = open8030_crc8_step((uint8_t)(acc ^ data[i]));
    return acc;
}

int open8030_mac_parse(const uint8_t *buf, size_t len, open8030_mac_packet *out) {
    if (!buf || !out || len < 8u) return -1;
    if (buf[0] != OPEN8030_MAC_MAGIC || buf[1] != 0u) return -2;

    uint8_t outband_len = buf[6];
    uint8_t count = buf[7];
    if (count > OPEN8030_MAX_DESCRIPTORS) return -3;

    size_t hdr_len = 8u + (size_t)count * 4u;
    if (len < hdr_len) return -4;

    uint16_t want_crc = rd_le16(buf + 2);
    if (crc16_zero_2_3(buf, hdr_len) != want_crc) return -5;

    size_t outband_aligned = ((size_t)outband_len + 3u) & ~(size_t)3u;
    if (len < hdr_len + outband_aligned) return -6;

    memset(out, 0, sizeof *out);
    out->seq = buf[4];
    out->opaque = buf[5];
    out->outband_len = outband_len;
    out->outband = outband_len ? (buf + hdr_len) : NULL;
    out->payload_count = count;

    size_t pos = hdr_len + outband_aligned;
    for (uint8_t i = 0; i < count; i++) {
        uint32_t desc = rd_le32(buf + 8u + (size_t)i * 4u);
        uint8_t port = (uint8_t)(desc & 0xffu);
        uint8_t flags = (uint8_t)((desc >> 8) & 0x0fu);
        uint32_t plen = desc >> 12;
        if (plen > len - pos) return -7;
        out->payloads[i].port = port;
        out->payloads[i].flags = flags;
        out->payloads[i].length = plen;
        out->payloads[i].data = plen ? (buf + pos) : NULL;
        pos += plen;
    }

    out->wire_len = pos;
    return 0;
}

int open8030_parse_ap_full(const uint8_t *buf, size_t len, open8030_ap_full_ctrl *out) {
    if (!buf || !out || len < 32u || len > 200u) return -1;
    uint8_t declared = buf[0];
    if (declared < 32u || declared > len) return -2;

    uint8_t acc = 0u;
    for (size_t i = 0; i < declared; i++) {
        uint8_t b = (i == 2u) ? 0u : buf[i];
        acc = open8030_crc8_step((uint8_t)(acc ^ b));
    }
    if (acc != buf[2]) return -3;

    uint32_t ext_bitmap = rd_le32(buf + 28);
    if (ext_bitmap & ~0x2fu) return -4;

    memset(out, 0, sizeof *out);
    out->length = declared;
    out->seq = buf[1];
    out->mode = (uint8_t)(buf[3] & 0x03u);
    out->relay = (uint8_t)((buf[3] >> 5) & 1u);
    out->acq_flag = (uint8_t)((buf[3] >> 6) & 1u);
    out->slot_bitmap = buf[4];
    out->rx_channel = buf[6];
    out->tx_channel = buf[7];
    memcpy(out->peer_id, buf + 8, 4);
    for (int i = 0; i < 8; i++) out->slot_records[i] = rd_le16(buf + 12 + i * 2);
    out->ext_bitmap = ext_bitmap;
    return 0;
}

int open8030_parse_ap_compact(const uint8_t *buf, size_t len, open8030_ap_compact_ctrl *out) {
    if (!buf || !out || len != 6u) return -1;
    uint8_t check = open8030_crc8_update(0u, buf + 1, 5u);
    if (check != buf[0]) return -2;

    memset(out, 0, sizeof *out);
    out->seq = buf[1];
    out->token = buf[2];
    out->state = (uint8_t)(buf[3] & 0x03u);
    out->slot_flag = (uint8_t)((buf[3] >> 2) & 1u);
    out->status_flags = (uint8_t)(buf[4] & 0x07u);
    out->power_index = (uint8_t)(((buf[4] >> 3) & 0x1fu) | ((buf[5] & 0x01u) << 5));
    return 0;
}

uint8_t open8030_phy_ctrl_check(const uint8_t msg[7]) {
    uint8_t acc = open8030_crc8_update(0u, msg + 1, 5u);
    uint8_t tail = (uint8_t)(msg[6] | 0xf0u);
    return open8030_crc8_step((uint8_t)(acc ^ tail));
}

int open8030_encode_dev_packet(uint8_t seq, const open8030_dev_report *report,
                               uint8_t payload_port, const uint8_t *payload, size_t payload_len,
                               uint8_t *out, size_t out_cap) {
    if (!report || !out) return -1;
    if (payload_len > 132u || (payload_len > 0u && !payload)) return -2;

    uint8_t has_payload = payload_len > 0u ? 1u : 0u;
    size_t hdr_len = 8u + (size_t)has_payload * 4u;
    size_t total = hdr_len + 16u + payload_len;
    if (out_cap < total) return -3;

    memset(out, 0, total);
    out[0] = OPEN8030_MAC_MAGIC;
    out[1] = 0u;
    out[4] = seq;
    out[5] = 0u;
    out[6] = 16u;
    out[7] = has_payload;

    if (has_payload) {
        uint32_t desc = ((uint32_t)payload_len << 12) | (uint32_t)payload_port;
        wr_le32(out + 8, desc);
    }
    wr_le16(out + 2, crc16_zero_2_3(out, hdr_len));

    uint8_t *rep = out + hdr_len;
    uint8_t slot = (report->state == 0u) ? OPEN8030_SLOT_UNASSIGNED : (uint8_t)(report->slot & 0x0fu);
    uint8_t b4 = (uint8_t)((report->state & 0x03u) | ((slot & 0x0fu) << 2));
    if (report->pairing) b4 |= 0x40u;

    uint8_t b6 = (uint8_t)(report->status_bits & 0xc0u);
    if (slot != OPEN8030_SLOT_UNASSIGNED) b6 |= (uint8_t)(report->slot_value & 0x3fu);

    rep[0] = 16u;
    rep[1] = 0u;
    rep[4] = b4;
    rep[5] = report->rx_channel;
    rep[6] = b6;
    rep[7] = 0u;
    memcpy(rep + 8, report->local_id, 4);
    wr_le16(rep + 2, crc16_zero_2_3(rep, 16u));

    if (has_payload) memcpy(out + hdr_len + 16u, payload, payload_len);
    return (int)total;
}

int open8030_port0_encode(uint8_t cmd, const uint8_t *payload, uint8_t payload_len,
                          uint8_t *out, size_t out_cap) {
    if (!out || payload_len > 128u || (payload_len > 0u && !payload)) return -1;
    size_t total = 4u + (size_t)payload_len;
    if (out_cap < total) return -2;

    out[0] = OPEN8030_CMD_MAGIC;
    out[1] = cmd;
    out[2] = payload_len;
    if (payload_len > 0u) memcpy(out + 4, payload, payload_len);

    uint8_t x = (uint8_t)(out[0] ^ out[1] ^ out[2]);
    for (uint8_t i = 0; i < payload_len; i++) x ^= payload[i];
    out[3] = x;
    return (int)total;
}

int open8030_port0_parse(const uint8_t *buf, size_t len, open8030_port0_cmd *out, size_t *consumed) {
    if (!buf || !out || len < 4u) return -1;
    if (buf[0] != OPEN8030_CMD_MAGIC) return -2;
    uint8_t plen = buf[2];
    if (plen > 128u) return -3;
    size_t total = 4u + (size_t)plen;
    if (len < total) return -4;

    uint8_t x = 0u;
    for (size_t i = 0; i < total; i++) x ^= buf[i];
    if (x != 0u) return -5;

    out->cmd = buf[1];
    out->length = plen;
    out->payload = plen ? (buf + 4) : NULL;
    if (consumed) *consumed = total;
    return 0;
}
