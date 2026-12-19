/*
 * open8030_dev.c — Closed-loop Open8030 / fpvOS DEV pairing & link state machine.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "open8030_dev.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_tx.h"

#define LINK_TIMEOUT_US      1500000u /* 1.5 s without AP control -> drop to ACQUIRING/SCANNING */
#define KEYFRAME_COOLDOWN_US  150000u /* 150 ms rate limit on keyframe requests */

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int parse_hex4(const char *s, uint8_t out[4]) {
    if (!s || strlen(s) < 8u) return -1;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 16);
    if (!end || end == s) return -1;
    out[0] = (uint8_t)((v >> 24) & 0xffu);
    out[1] = (uint8_t)((v >> 16) & 0xffu);
    out[2] = (uint8_t)((v >> 8) & 0xffu);
    out[3] = (uint8_t)(v & 0xffu);
    return 0;
}

void open8030_dev_init(open8030_dev_fsm *fsm, const uint8_t local_id[4],
                       uint8_t channel, int want_pairing) {
    if (!fsm) return;
    memset(fsm, 0, sizeof *fsm);
    if (local_id) memcpy(fsm->local_id, local_id, 4u);
    fsm->channel       = (channel < OPEN8030_CHANNEL_COUNT) ? channel : 15u;
    fsm->assigned_slot = OPEN8030_SLOT_UNASSIGNED;
    fsm->want_pairing  = want_pairing ? 1 : 0;
    fsm->state         = want_pairing ? OPEN8030_DEV_PAIRING : OPEN8030_DEV_SCANNING;
}

void open8030_dev_set_peer(open8030_dev_fsm *fsm, const uint8_t peer_id[4]) {
    if (!fsm || !peer_id) return;
    memcpy(fsm->peer_id, peer_id, 4u);
    fsm->have_peer    = 1;
    fsm->want_pairing = 0;
    if (fsm->state == OPEN8030_DEV_SCANNING || fsm->state == OPEN8030_DEV_PAIRING) {
        fsm->state = OPEN8030_DEV_ACQUIRING;
    }
}

int open8030_parse_ap_ext(const uint8_t *buf, size_t len, uint16_t slot0, open8030_ap_ext *out) {
    if (!buf || !out || len < 4u) return -1;
    memset(out, 0, sizeof *out);
    uint32_t bmp = rd_le32(buf);
    if ((bmp & ~0x3fu) != 0u) return -2;
    out->slot0      = slot0;
    out->ext_bitmap = bmp;

    size_t p = 4u;
    if (bmp & 0x01u) {
        if (p >= len) return -3;
        uint8_t n = buf[p++];
        if (p + n > len) return -3;
        p += n;
    }
    if (bmp & 0x02u) {
        if (p >= len) return -3;
        uint8_t n = buf[p++];
        if (p + n > len) return -3;
        p += n;
    }
    if (bmp & 0x04u) {
        if (p >= len) return -3;
        uint8_t cnt = buf[p++];
        if (p + (size_t)cnt * 4u > len) return -3;
        for (uint8_t k = 0; k < cnt; k++, p += 4u) {
            if (out->allowed_count < OPEN8030_DEV_MAX_PEERS) {
                memcpy(out->allowed_peers[out->allowed_count++], buf + p, 4u);
            }
        }
    }
    if (bmp & 0x08u) {
        if (p >= len) return -3;
        uint8_t cnt = buf[p++];
        if (p + cnt > len) return -3;
        uint8_t take = (cnt > sizeof(out->ext3)) ? (uint8_t)sizeof(out->ext3) : cnt;
        memcpy(out->ext3, buf + p, take);
        out->ext3_len = take;
        p += cnt;
    }
    return 0;
}

int open8030_is_beacon_tail(const uint8_t *tail, size_t len) {
    if (!tail || len < 21u) return 0;
    open8030_ap_ext ext;
    uint16_t slot0 = (uint16_t)((uint16_t)tail[0] | ((uint16_t)tail[1] << 8));
    return open8030_parse_ap_ext(tail + 16u, len - 16u, slot0, &ext) == 0 && ext.ext_bitmap != 0u;
}

int open8030_ap_ext_allows_peer(const open8030_ap_ext *ext, const uint8_t local_id[4]) {
    if (!ext || !local_id) return 0;
    for (uint8_t i = 0; i < ext->allowed_count; i++) {
        if (memcmp(ext->allowed_peers[i], local_id, 4u) == 0) return 1;
    }
    return 0;
}

static void enter_connected(open8030_dev_fsm *fsm, uint8_t slot) {
    int was_connected = (fsm->state == OPEN8030_DEV_CONNECTED);
    fsm->state         = OPEN8030_DEV_CONNECTED;
    fsm->assigned_slot = slot;
    fsm->want_pairing  = 0;
    if (!was_connected) {
        /* Immediately ask air unit to start H.265 video stream */
        static const uint8_t k_start_pay[1] = { 1u };
        (void)open8030_dev_queue_air_cmd(fsm, AR8030_CMD_START_VID, k_start_pay, sizeof k_start_pay);
    }
}

void open8030_dev_on_mac(open8030_dev_fsm *fsm, const open8030_mac_packet *pkt, uint64_t now_us) {
    if (!fsm || !pkt) return;
    fsm->rx_mac_pkts++;
    fsm->last_rx_us = now_us;

    if (!pkt->outband || pkt->outband_len == 0u) return;

    open8030_ap_full_ctrl full;
    if (open8030_parse_ap_full(pkt->outband, pkt->outband_len, &full) == 0) {
        fsm->rx_beacons++;
        if (full.rx_channel < OPEN8030_CHANNEL_COUNT) {
            fsm->channel = full.rx_channel;
        }
        if (full.length >= 32u) {
            open8030_ap_ext ext;
            if (open8030_parse_ap_ext(pkt->outband + 28u, (size_t)full.length - 28u,
                                      full.slot_records[0], &ext) == 0) {
                fsm->last_ext = ext;
                if (open8030_ap_ext_allows_peer(&ext, fsm->local_id)) {
                    memcpy(fsm->peer_id, full.peer_id, 4u);
                    fsm->have_peer    = 1;
                    fsm->want_pairing = 0;
                    if (fsm->state == OPEN8030_DEV_SCANNING || fsm->state == OPEN8030_DEV_PAIRING) {
                        fsm->state = OPEN8030_DEV_ACQUIRING;
                    }
                }
            }
        }
        /* Check if AP has assigned an active slot for us once paired */
        if (fsm->have_peer && memcmp(full.peer_id, fsm->peer_id, 4u) == 0) {
            if (full.slot_bitmap != 0u) {
                uint8_t slot = 0u;
                for (uint8_t s = 0u; s < 8u; s++) {
                    if (full.slot_bitmap & (1u << s)) { slot = s; break; }
                }
                enter_connected(fsm, slot);
            }
        }
        return;
    }

    open8030_ap_compact_ctrl cmp;
    if (open8030_parse_ap_compact(pkt->outband, pkt->outband_len, &cmp) == 0) {
        fsm->rx_beacons++;
        if (fsm->have_peer && cmp.state >= 2u) {
            uint8_t slot = (fsm->assigned_slot < 8u) ? fsm->assigned_slot : 0u;
            enter_connected(fsm, slot);
        }
    }
}

void open8030_dev_on_beacon_tail(open8030_dev_fsm *fsm, const uint8_t *tail, size_t len, uint64_t now_us) {
    if (!fsm || !tail || len < 20u) return;
    uint16_t slot0 = (uint16_t)tail[0] | ((uint16_t)tail[1] << 8);
    open8030_ap_ext ext;
    if (open8030_parse_ap_ext(tail + 16u, len - 16u, slot0, &ext) != 0) return;

    fsm->rx_beacons++;
    fsm->last_rx_us = now_us;
    fsm->last_ext   = ext;

    if (open8030_ap_ext_allows_peer(&ext, fsm->local_id)) {
        fsm->want_pairing = 0;
        if (fsm->state == OPEN8030_DEV_SCANNING || fsm->state == OPEN8030_DEV_PAIRING) {
            fsm->state = OPEN8030_DEV_ACQUIRING;
        }
    } else if (fsm->state == OPEN8030_DEV_SCANNING && fsm->want_pairing) {
        fsm->state = OPEN8030_DEV_PAIRING;
    }
}

void open8030_dev_tick(open8030_dev_fsm *fsm, uint64_t now_us) {
    if (!fsm || fsm->last_rx_us == 0u || now_us <= fsm->last_rx_us) return;
    if (now_us - fsm->last_rx_us > LINK_TIMEOUT_US) {
        if (fsm->state == OPEN8030_DEV_CONNECTED) {
            fsm->assigned_slot = OPEN8030_SLOT_UNASSIGNED;
            fsm->state = fsm->have_peer ? OPEN8030_DEV_ACQUIRING : OPEN8030_DEV_SCANNING;
        }
    }
}

int open8030_dev_queue_air_cmd(open8030_dev_fsm *fsm, uint8_t cmd_id,
                               const uint8_t *payload, size_t payload_len) {
    if (!fsm) return -1;
    if ((uint8_t)(fsm->cmd_head - fsm->cmd_tail) >= OPEN8030_DEV_CMD_Q_LEN) return -2;

    uint8_t idx = fsm->cmd_head % OPEN8030_DEV_CMD_Q_LEN;
    int n = ar8030_build_air_cmd(fsm->cmd_seq++, cmd_id, payload, payload_len,
                                 fsm->cmd_q[idx].data, sizeof(fsm->cmd_q[idx].data));
    if (n <= 0) return -3;
    fsm->cmd_q[idx].len = (uint8_t)n;
    fsm->cmd_head++;
    return 0;
}

void open8030_dev_on_video_damage(open8030_dev_fsm *fsm, uint64_t now_us) {
    if (!fsm || fsm->state != OPEN8030_DEV_CONNECTED) return;
    if (fsm->last_keyframe_us != 0u && now_us >= fsm->last_keyframe_us &&
        (now_us - fsm->last_keyframe_us) < KEYFRAME_COOLDOWN_US) {
        return;
    }
    if (open8030_dev_queue_air_cmd(fsm, AR8030_CMD_KEYFRAME, NULL, 0u) == 0) {
        fsm->last_keyframe_us = now_us;
        fsm->keyframe_reqs++;
    }
}

int open8030_dev_build_next_ul(open8030_dev_fsm *fsm,
                               uint8_t *mac_out, size_t mac_cap,
                               ar8030_cf *syms_out) {
    if (!fsm) return -1;

    open8030_dev_report rep;
    memset(&rep, 0, sizeof rep);
    memcpy(rep.local_id, fsm->local_id, 4u);
    rep.rx_channel = fsm->channel;

    switch (fsm->state) {
    case OPEN8030_DEV_CONNECTED:
        rep.state       = 3u;
        rep.slot        = (fsm->assigned_slot < 8u) ? fsm->assigned_slot : 0u;
        rep.pairing     = 0u;
        rep.status_bits = 0x40u;
        break;
    case OPEN8030_DEV_ACQUIRING:
        rep.state       = 1u;
        rep.slot        = OPEN8030_SLOT_UNASSIGNED;
        rep.pairing     = 0u;
        rep.status_bits = 0x40u;
        break;
    case OPEN8030_DEV_PAIRING:
    case OPEN8030_DEV_SCANNING:
    default:
        rep.state       = 1u;
        rep.slot        = OPEN8030_SLOT_UNASSIGNED;
        rep.pairing     = fsm->want_pairing ? 1u : 0u;
        rep.status_bits = 0x40u;
        break;
    }

    const uint8_t *pay = NULL;
    size_t pay_len = 0u;
    uint8_t pay_port = 0u;
    if (fsm->state == OPEN8030_DEV_CONNECTED && fsm->cmd_head != fsm->cmd_tail) {
        uint8_t idx = fsm->cmd_tail % OPEN8030_DEV_CMD_Q_LEN;
        pay      = fsm->cmd_q[idx].data;
        pay_len  = fsm->cmd_q[idx].len;
        pay_port = OPEN8030_PORT_AIR_CMD;
        fsm->cmd_tail++;
    }

    uint8_t seq = fsm->tx_seq++;
    int wire_len = 0;
    if (mac_out && mac_cap > 0u) {
        wire_len = open8030_encode_dev_packet(seq, &rep, pay_port, pay, pay_len, mac_out, mac_cap);
        if (wire_len <= 0) return -2;
    }
    if (syms_out) {
        int s_len = ar8030_ul_build_dev_frame(seq, &rep, pay_port, pay, pay_len, syms_out);
        if (s_len <= 0) return -3;
        if (wire_len == 0) wire_len = s_len;
    }
    fsm->tx_reports++;
    return wire_len;
}

const char *open8030_dev_state_name(open8030_dev_state st) {
    switch (st) {
    case OPEN8030_DEV_SCANNING:  return "SCANNING";
    case OPEN8030_DEV_PAIRING:   return "PAIRING";
    case OPEN8030_DEV_ACQUIRING: return "ACQUIRING";
    case OPEN8030_DEV_CONNECTED: return "CONNECTED";
    default:                     return "UNKNOWN";
    }
}

int open8030_dev_save_pair(const open8030_dev_fsm *fsm, const char *path) {
    if (!fsm || !path || !*path) return -1;
    FILE *f = fopen(path, "w");
    if (!f) return -2;
    fprintf(f, "local_id=%02x%02x%02x%02x\n",
            fsm->local_id[0], fsm->local_id[1], fsm->local_id[2], fsm->local_id[3]);
    fprintf(f, "have_peer=%d\n", fsm->have_peer);
    fprintf(f, "peer_id=%02x%02x%02x%02x\n",
            fsm->peer_id[0], fsm->peer_id[1], fsm->peer_id[2], fsm->peer_id[3]);
    fprintf(f, "channel=%u\n", (unsigned)fsm->channel);
    fclose(f);
    return 0;
}

int open8030_dev_load_pair(open8030_dev_fsm *fsm, const char *path) {
    if (!fsm || !path || !*path) return -1;
    FILE *f = fopen(path, "r");
    if (!f) return -2;
    char line[128];
    int have_p = 0;
    uint8_t pid[4] = { 0 };
    while (fgets(line, sizeof line, f)) {
        if (!strncmp(line, "local_id=", 9)) {
            (void)parse_hex4(line + 9, fsm->local_id);
        } else if (!strncmp(line, "peer_id=", 8)) {
            (void)parse_hex4(line + 8, pid);
        } else if (!strncmp(line, "have_peer=", 10)) {
            have_p = atoi(line + 10) != 0;
        } else if (!strncmp(line, "channel=", 8)) {
            int ch = atoi(line + 8);
            if (ch >= 0 && ch < (int)OPEN8030_CHANNEL_COUNT) fsm->channel = (uint8_t)ch;
        }
    }
    fclose(f);
    if (have_p) open8030_dev_set_peer(fsm, pid);
    return 0;
}
