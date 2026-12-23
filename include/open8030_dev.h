/*
 * open8030_dev.h — Closed-loop Open8030 / fpvOS DEV (ground/goggles) pairing
 * and link-maintenance state machine.
 *
 * Manages:
 *   - AP full-control extension parsing (Ext Bit 2 allowed_peers, Ext Bit 3)
 *     from both 0x58 MAC outband blocks and AR8030L1 beacon tails
 *   - DEV state transitions: SCANNING -> PAIRING (2.5 MHz bind) -> ACQUIRING
 *     (5 MHz slot request) -> CONNECTED (keep-alive + FE A5 air commands)
 *   - Rate-limited keyframe requests on H.265 stream damage
 *   - Next-cycle 0x58 DEV MAC packet & 14x216 uplink OFDM symbol generation
 *   - Runtime pairing state load/save (`local_id`, `peer_id`, `channel`)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_OPEN8030_DEV_H
#define FPVOS_OPEN8030_DEV_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_osd.h"
#include "open8030_mac.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OPEN8030_DEV_MAX_PEERS   8u
#define OPEN8030_DEV_CMD_Q_LEN   8u
#define OPEN8030_DEV_CMD_MAX_LEN 48u
#define OPEN8030_PORT_AIR_CMD    0x03u

typedef enum {
    OPEN8030_DEV_SCANNING  = 0,
    OPEN8030_DEV_PAIRING   = 1,
    OPEN8030_DEV_ACQUIRING = 2,
    OPEN8030_DEV_CONNECTED = 3,
} open8030_dev_state;

typedef struct {
    uint16_t slot0;
    uint32_t ext_bitmap;
    uint8_t  allowed_count;
    uint8_t  allowed_peers[OPEN8030_DEV_MAX_PEERS][4];
    uint8_t  ext3_len;
    uint8_t  ext3[16];
} open8030_ap_ext;

typedef struct {
    uint8_t len;
    uint8_t data[OPEN8030_DEV_CMD_MAX_LEN];
} open8030_queued_cmd;

typedef struct {
    open8030_dev_state state;
    uint8_t  local_id[4];
    uint8_t  peer_id[4];
    int      have_peer;
    uint8_t  channel;
    uint8_t  assigned_slot;     /* 0..7 when connected, OPEN8030_SLOT_UNASSIGNED otherwise */
    uint8_t  tx_seq;
    uint8_t  cmd_seq;
    int      want_pairing;      /* 1 = actively request pairing in 2.5 MHz bind mode */

    uint64_t last_rx_us;
    uint64_t last_keyframe_us;
    uint64_t rx_beacons;
    uint64_t rx_mac_pkts;
    uint64_t tx_reports;
    uint64_t keyframe_reqs;

    open8030_ap_ext last_ext;

    /* Ring queue of outgoing FE A5 ground->air commands */
    open8030_queued_cmd cmd_q[OPEN8030_DEV_CMD_Q_LEN];
    uint8_t             cmd_head;
    uint8_t             cmd_tail;
} open8030_dev_fsm;

/* Initialize DEV FSM with goggles `local_id` and initial channel index. */
void open8030_dev_init(open8030_dev_fsm *fsm, const uint8_t local_id[4],
                       uint8_t channel, int want_pairing);

/* Pre-load a known paired `peer_id` (skips PAIRING and starts in ACQUIRING). */
void open8030_dev_set_peer(open8030_dev_fsm *fsm, const uint8_t peer_id[4]);

/* Parse AP full-control extension bytes starting at `ext_bitmap` (4-byte LE bitmap + TLVs).
 * Works on both full AP outband (`outband + 28`) and AR8030L1 beacon tails (`tail + 16`). */
int  open8030_parse_ap_ext(const uint8_t *buf, size_t len, uint16_t slot0, open8030_ap_ext *out);

/* Nonzero if `tail` is an AP idle beacon tail: slot map in bytes 0..15, then a non-empty 6-bit
 * extension bitmap (upper 26 bits zero) whose fields fit. These blocks carry no CRC. */
int open8030_is_beacon_tail(const uint8_t *tail, size_t len);
int  open8030_ap_ext_allows_peer(const open8030_ap_ext *ext, const uint8_t local_id[4]);

/* Feed a decoded 0x58 MAC packet (with full or compact AP outband control) into the FSM. */
void open8030_dev_on_mac(open8030_dev_fsm *fsm, const open8030_mac_packet *pkt, uint64_t now_us);

/* Feed a decoded AR8030L1 beacon tail (bytes 12..end of AP full control) into the FSM. */
void open8030_dev_on_beacon_tail(open8030_dev_fsm *fsm, const uint8_t *tail, size_t len, uint64_t now_us);

/* Periodic tick: drops CONNECTED back to ACQUIRING/SCANNING on >1500 ms link loss. */
void open8030_dev_tick(open8030_dev_fsm *fsm, uint64_t now_us);

/* Queue a ground->air FE A5 command (e.g. AR8030_CMD_WIDTH, AR8030_CMD_POWER, AR8030_CMD_START_VID).
 * Returns 0 on success, negative if queue is full or encoding failed. */
int  open8030_dev_queue_air_cmd(open8030_dev_fsm *fsm, uint8_t cmd_id,
                                const uint8_t *payload, size_t payload_len);

/* Rate-limited helper called from ar8030_stream's `on_damage` callback (min 150 ms interval). */
void open8030_dev_on_video_damage(open8030_dev_fsm *fsm, uint64_t now_us);

/* Build the next cycle's 0x58 DEV uplink MAC packet (and optional 14x216 OFDM symbols).
 * Returns MAC wire length (>0) on success, negative on error. */
int  open8030_dev_build_next_ul(open8030_dev_fsm *fsm,
                                uint8_t *mac_out, size_t mac_cap,
                                ar8030_cf *syms_out /* optional [14 * 216] */);

const char *open8030_dev_state_name(open8030_dev_state st);

/* Persist/load pairing info (`local_id`, `peer_id`, `channel`) in a writable runtime path. */
int  open8030_dev_save_pair(const open8030_dev_fsm *fsm, const char *path);
int  open8030_dev_load_pair(open8030_dev_fsm *fsm, const char *path);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_OPEN8030_DEV_H */
