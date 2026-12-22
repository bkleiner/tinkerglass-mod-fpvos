/*
 * open8030_dev_test.c — Closed-loop AP <-> DEV pairing, slot acquisition,
 * FE A5 air-command queuing, keyframe damage recovery, and persistence tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "ar8030_tx.h"
#include "open8030_dev.h"

static size_t build_ap_full_outband(uint8_t seq, uint8_t ch, uint8_t slot_bmp,
                                    const uint8_t peer_id[4],
                                    const uint8_t *allowed_id, /* NULL = 0 peers */
                                    uint8_t out[64]) {
    memset(out, 0, 64);
    out[1] = seq;
    out[2] = 0x00; /* CRC-8 placeholder */
    out[3] = 0x01; /* mode */
    out[4] = slot_bmp;
    out[6] = ch;
    out[7] = ch;
    memcpy(out + 8, peer_id, 4);
    out[12] = 0x01; /* slot0 = 0x0001 */
    size_t p = 32;
    uint32_t ext_bmp = allowed_id ? 0x0cu : 0x08u;
    out[28] = (uint8_t)(ext_bmp & 0xffu);
    out[29] = (uint8_t)((ext_bmp >> 8) & 0xffu);
    out[30] = (uint8_t)((ext_bmp >> 16) & 0xffu);
    out[31] = (uint8_t)((ext_bmp >> 24) & 0xffu);
    if (allowed_id) {
        out[p++] = 1u;
        memcpy(out + p, allowed_id, 4);
        p += 4;
    }
    out[p++] = 1u;
    out[p++] = 0x50u;
    out[0] = (uint8_t)p;
    uint8_t acc = 0u;
    for (size_t i = 0; i < p; i++) {
        uint8_t b = (i == 2u) ? 0u : out[i];
        acc = open8030_crc8_step((uint8_t)(acc ^ b));
    }
    out[2] = acc;
    return p;
}

int main(void) {
    const uint8_t g3_id[4]  = { 0x46, 0x50, 0x56, 0x03 };
    const uint8_t vtx_id[4] = { 0xaa, 0xbb, 0xcc, 0xdd };

    open8030_dev_fsm fsm;
    open8030_dev_init(&fsm, g3_id, 15, 1);
    assert(fsm.state == OPEN8030_DEV_PAIRING);

    /* 1. Verify live-captured AR8030L1 beacon tail parsing (unpaired -> stays PAIRING) */
    uint8_t tail_unpaired[28];
    memset(tail_unpaired, 0, sizeof tail_unpaired);
    tail_unpaired[0]  = 0x01; /* slot0 = 0x0001 */
    tail_unpaired[16] = 0x0c; /* ext_bitmap = 0x0000000c (ext2 + ext3) */
    tail_unpaired[20] = 1u;   /* 1 allowed peer (some other goggles) */
    tail_unpaired[21] = 0x11; tail_unpaired[22] = 0x22; tail_unpaired[23] = 0x33; tail_unpaired[24] = 0x44;
    tail_unpaired[25] = 1u; tail_unpaired[26] = 0x50;
    open8030_dev_on_beacon_tail(&fsm, tail_unpaired, sizeof tail_unpaired, 100000u);
    assert(fsm.state == OPEN8030_DEV_PAIRING);
    assert(fsm.last_ext.allowed_count == 1u);
    assert(!open8030_ap_ext_allows_peer(&fsm.last_ext, g3_id));

    /* 1b. Idle beacons (27 bytes, trailing zeros trimmed) are recognized; video-like data is not. */
    assert(open8030_is_beacon_tail(tail_unpaired, 27u));
    assert(!open8030_is_beacon_tail(tail_unpaired, 24u)); /* peer list truncated */
    uint8_t not_beacon[28];
    memset(not_beacon, 0, sizeof not_beacon);
    assert(!open8030_is_beacon_tail(not_beacon, sizeof not_beacon)); /* empty bitmap */
    memset(not_beacon, 0xa7, sizeof not_beacon);
    assert(!open8030_is_beacon_tail(not_beacon, sizeof not_beacon));

    /* 2. Build pairing UL burst and verify full LDPC + MAC round-trip */
    uint8_t mac[144];
    ar8030_cf syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
    int wlen = open8030_dev_build_next_ul(&fsm, mac, sizeof mac, syms);
    assert(wlen >= 24);
    uint8_t dec_raw[AR8030_LDPC_K / 8];
    open8030_mac_packet ul_pkt;
    assert(ar8030_ul_demod_dev_frame(syms, dec_raw, &ul_pkt, NULL) == 0);
    assert(ul_pkt.outband_len == 16);
    assert((ul_pkt.outband[4] & 0x40u) != 0u); /* pairing=1 */
    assert(memcmp(ul_pkt.outband + 8, g3_id, 4) == 0);

    /* 3. AP admits g3_id in Ext Bit 2 (without slot yet) -> transitions PAIRING -> ACQUIRING */
    uint8_t ap_ob[64];
    size_t ob_len = build_ap_full_outband(1, 15, 0x00, vtx_id, g3_id, ap_ob);
    open8030_mac_packet dl_pkt;
    memset(&dl_pkt, 0, sizeof dl_pkt);
    dl_pkt.outband     = ap_ob;
    dl_pkt.outband_len = (uint8_t)ob_len;
    open8030_dev_on_mac(&fsm, &dl_pkt, 200000u);
    assert(fsm.state == OPEN8030_DEV_ACQUIRING);
    assert(fsm.have_peer == 1 && memcmp(fsm.peer_id, vtx_id, 4) == 0);

    /* Next UL must clear pairing bit */
    assert(open8030_dev_build_next_ul(&fsm, mac, sizeof mac, NULL) > 0);
    assert(open8030_mac_parse(mac, sizeof mac, &ul_pkt) == 0);
    assert((ul_pkt.outband[4] & 0x40u) == 0u); /* pairing=0 */

    /* 4. AP assigns slot 2 (slot_bitmap = 0x04) -> CONNECTED + auto-queues AR8030_CMD_START_VID */
    ob_len = build_ap_full_outband(2, 15, 0x04, vtx_id, g3_id, ap_ob);
    dl_pkt.outband_len = (uint8_t)ob_len;
    open8030_dev_on_mac(&fsm, &dl_pkt, 300000u);
    assert(fsm.state == OPEN8030_DEV_CONNECTED);
    assert(fsm.assigned_slot == 2u);

    assert(open8030_dev_build_next_ul(&fsm, mac, sizeof mac, syms) > 0);
    assert(ar8030_ul_demod_dev_frame(syms, dec_raw, &ul_pkt, NULL) == 0);
    assert(ul_pkt.payload_count == 1 && ul_pkt.payloads[0].port == OPEN8030_PORT_AIR_CMD);
    assert(ul_pkt.payloads[0].data[0] == 0xfe && ul_pkt.payloads[0].data[1] == 0xa5);
    assert(ul_pkt.payloads[0].data[6] == AR8030_CMD_START_VID);

    /* 5. Video damage triggers rate-limited AR8030_CMD_KEYFRAME */
    open8030_dev_on_video_damage(&fsm, 400000u);
    open8030_dev_on_video_damage(&fsm, 450000u); /* within 150 ms cooldown -> ignored */
    assert(fsm.keyframe_reqs == 1u);
    assert(open8030_dev_build_next_ul(&fsm, mac, sizeof mac, NULL) > 0);
    assert(open8030_mac_parse(mac, sizeof mac, &ul_pkt) == 0);
    assert(ul_pkt.payload_count == 1 && ul_pkt.payloads[0].data[6] == AR8030_CMD_KEYFRAME);

    /* 6. Link timeout (>1.5 s) drops CONNECTED -> ACQUIRING */
    open8030_dev_tick(&fsm, 2000000u);
    assert(fsm.state == OPEN8030_DEV_ACQUIRING);
    assert(fsm.assigned_slot == OPEN8030_SLOT_UNASSIGNED);

    /* 7. Save & reload pair persistence */
    assert(open8030_dev_save_pair(&fsm, "/tmp/fpvos_pair_test.conf") == 0);
    open8030_dev_fsm fsm2;
    const uint8_t zero_id[4] = { 0 };
    open8030_dev_init(&fsm2, zero_id, 0, 1);
    assert(open8030_dev_load_pair(&fsm2, "/tmp/fpvos_pair_test.conf") == 0);
    assert(memcmp(fsm2.local_id, g3_id, 4) == 0);
    assert(fsm2.have_peer == 1 && memcmp(fsm2.peer_id, vtx_id, 4) == 0);
    assert(fsm2.channel == 15u && fsm2.state == OPEN8030_DEV_ACQUIRING);

    /* 8. Verify full DEV UL OFDM -> 15.36 MS/s waveform synthesis (5 MHz + 2.5 MHz)
     *    and hardware safety bounds (<= 2.0 ms burst, min Band-4 gain RFC prog) */
    int16_t ul_tones[AR8030_UL_TONES];
    ar8030_ul_default_tones(ul_tones);
    static ar8030_ci16 ul_15m[30720];
    assert(open8030_dev_build_next_ul(&fsm2, mac, sizeof mac, syms) >= 24);

    size_t n5m = ar8030_ul_synth_to_15m36(ul_tones, syms, AR8030_UL_MODE_5M, 12000.0f,
                                         1, ul_15m, 30720u, NULL);
    assert(n5m > 20000u && n5m <= 30720u); /* ~1.43 ms @ 15.36 MS/s, strictly <= 2.0 ms */
    ar8030_s2_rfc_tx_prog txprog;
    uint32_t n5m_bt = ar8030_s2_txdfe_burst_ticks((uint32_t)n5m);
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, AR8030_S2_TX_GAIN_SAFE_MIN, 0x20u, n5m_bt, &txprog) == 0);
    assert(txprog.spi_count == 12u);
    assert(txprog.desc_count >= 14u && txprog.desc_count <= AR8030_S2_RFC_MAX_DESC_WORDS);
    assert(txprog.desc_words[AR8030_S2_RFC_WAIT_IDX + AR8030_S2_RFC_WAIT_WORDS + 1u] == 0x38900001u); /* TXDFE2 direction gate TX */
    assert(txprog.desc_words[AR8030_S2_RFC_WAIT_IDX + AR8030_S2_RFC_WAIT_WORDS + 2u] == 0x30110a8cu); /* synchronized TXDFE2 START */
    uint32_t tx_desc[AR8030_S2_TXDFE_DESC_WORDS];
    assert(ar8030_s2_build_txdfe_desc(0x73100000u, (uint32_t)n5m, 0x42u, tx_desc) == 0);
    /* Verify out-of-range gain (>SAFE_MAX) and duration (>2.0 ms) are rejected by safety clamp */
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, AR8030_S2_TX_GAIN_SAFE_MAX + 1u, 0x20u,
                                       (uint32_t)(n5m * 8u), &txprog) != 0);
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, AR8030_S2_TX_GAIN_SAFE_MIN, 0x20u,
                                       AR8030_S2_MAX_TX_BURST_TICKS + 1u, &txprog) != 0);

    printf("open8030_dev_test: AP<->DEV pairing, slot acquire, START_VID, KEYFRAME, timeout, persistence, UL synth (%zu smp) OK\n", n5m);
    return 0;
}
