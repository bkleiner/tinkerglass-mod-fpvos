/*
 * open8030_mac.h — clean-room Open8030 / AR8030 over-the-air MAC & control codec.
 *
 * Wire definitions follow gehee/Open8030 docs/wireless-protocol.md:
 *   - 0x58 MAC packet envelope with CRC-16/XMODEM over header + descriptors
 *   - AP full & compact outband control messages (lookup CRC-8)
 *   - DEV 16-byte uplink report encoder (CRC-16/XMODEM)
 *   - 7-byte PHY control message checksum
 *   - Port-0 internal command stream (0x4a magic + XOR check)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_OPEN8030_MAC_H
#define FPVOS_OPEN8030_MAC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OPEN8030_MAC_MAGIC        0x58u
#define OPEN8030_CMD_MAGIC        0x4au
#define OPEN8030_SLOT_UNASSIGNED  8u
#define OPEN8030_MAX_DESCRIPTORS  16u
#define OPEN8030_CHANNEL_COUNT    42u

typedef struct {
    uint8_t  port;
    uint8_t  flags;
    uint32_t length;
    const uint8_t *data;
} open8030_payload;

typedef struct {
    uint8_t seq;
    uint8_t opaque;
    uint8_t outband_len;
    const uint8_t *outband;
    uint8_t payload_count;
    open8030_payload payloads[OPEN8030_MAX_DESCRIPTORS];
    size_t wire_len;
} open8030_mac_packet;

typedef struct {
    uint8_t  length;
    uint8_t  seq;
    uint8_t  mode;
    uint8_t  relay;
    uint8_t  acq_flag;
    uint8_t  slot_bitmap;
    uint8_t  rx_channel;
    uint8_t  tx_channel;
    uint8_t  peer_id[4];
    uint16_t slot_records[8];
    uint32_t ext_bitmap;
} open8030_ap_full_ctrl;

typedef struct {
    uint8_t seq;
    uint8_t token;
    uint8_t state;
    uint8_t slot_flag;
    uint8_t status_flags;
    uint8_t power_index;
} open8030_ap_compact_ctrl;

typedef struct {
    uint8_t state;        /* 0..3 */
    uint8_t slot;         /* 0..7, or OPEN8030_SLOT_UNASSIGNED (8) */
    uint8_t pairing;      /* nonzero sets bit 6 of byte 4 */
    uint8_t rx_channel;   /* index into channel table */
    uint8_t slot_value;   /* 6-bit value (suppressed when slot == 8) */
    uint8_t status_bits;  /* high 2 bits of byte 6 (e.g. 0x40) */
    uint8_t local_id[4];
} open8030_dev_report;

typedef struct {
    uint8_t cmd;
    uint8_t length;
    const uint8_t *payload;
} open8030_port0_cmd;

/* Channel table from fpvOS ground config (kHz); 0 if out of range. */
uint32_t open8030_channel_freq_khz(uint8_t index);

/* CRC-16 (poly 0x1021, init 0, MSB-first, no final XOR) used on MAC headers & DEV reports. */
uint16_t open8030_crc16(const uint8_t *data, size_t len);

/* Release-specific lookup step for AP control & PHY control messages. */
uint8_t open8030_crc8_step(uint8_t x);
uint8_t open8030_crc8_update(uint8_t acc, const uint8_t *data, size_t len);

/* Parse a 0x58 MAC packet. Returns 0 on success, negative on error. */
int open8030_mac_parse(const uint8_t *buf, size_t len, open8030_mac_packet *out);

/* Parse AP full (32..200 B) or compact (6 B) outband control. Returns 0 on success. */
int open8030_parse_ap_full(const uint8_t *buf, size_t len, open8030_ap_full_ctrl *out);
int open8030_parse_ap_compact(const uint8_t *buf, size_t len, open8030_ap_compact_ctrl *out);

/* Compute the checksum byte for a 7-byte PHY control message (bytes 1..6, byte 6 |= 0xf0). */
uint8_t open8030_phy_ctrl_check(const uint8_t msg[7]);

/* Encode a DEV 16-byte report into a control-only (or 1-payload) 0x58 MAC packet.
 * Returns total bytes written, or negative on error. */
int open8030_encode_dev_packet(uint8_t seq, const open8030_dev_report *report,
                               uint8_t payload_port, const uint8_t *payload, size_t payload_len,
                               uint8_t *out, size_t out_cap);

/* Encode and parse a MAC port-0 internal command (0x4a | cmd | len | xor | payload). */
int open8030_port0_encode(uint8_t cmd, const uint8_t *payload, uint8_t payload_len,
                          uint8_t *out, size_t out_cap);
int open8030_port0_parse(const uint8_t *buf, size_t len, open8030_port0_cmd *out, size_t *consumed);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_OPEN8030_MAC_H */
