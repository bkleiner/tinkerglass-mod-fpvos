/*
 * ar8030_osd.c — fpvOS FE A5 telemetry/OSD parser and CRC-32C air command builder.
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/osd.h & native/fpvos/reply_make.h
 * (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_osd.h"

#include <string.h>

static uint8_t crc8_dvb_s2(uint8_t crc, uint8_t v) {
    crc ^= v;
    for (int i = 0; i < 8; i++) {
        unsigned v2 = (unsigned)crc << 1;
        crc = (uint8_t)((crc & 0x80u) ? (v2 ^ 0xd5u) : v2);
    }
    return crc;
}

static int apply_osd_frame(ar8030_osd_parser *p, const uint8_t *payload, size_t size) {
    if (size < 3u || payload[0] != 0x35u) return 0;
    memset(p->screen.cell, 0, sizeof p->screen.cell);
    memset(p->screen.attr, 0, sizeof p->screen.attr);
    for (size_t i = 3u; i + 4u <= size;) {
        size_t total = payload[i];
        size_t row = payload[i + 1u];
        size_t col = payload[i + 2u];
        if (total < 4u || i + total > size) break;
        for (size_t k = 0u; k + 4u < total; k++) {
            if (row < (size_t)AR8030_OSD_ROWS && col + k < (size_t)AR8030_OSD_COLS) {
                p->screen.cell[row][col + k] = payload[i + 4u + k];
                p->screen.attr[row][col + k] = payload[i + 3u];
            }
        }
        i += total;
    }
    p->screen.count++;
    return 1;
}

static int msp_restart(ar8030_osd_parser *p, uint8_t v) {
    p->msp_len = 0u;
    if (v == '$') p->msp_buf[p->msp_len++] = v;
    return 0;
}

static int msp_feed_byte(ar8030_osd_parser *p, uint8_t v) {
    if (p->msp_len >= sizeof p->msp_buf) return msp_restart(p, v);
    p->msp_buf[p->msp_len++] = v;
    size_t n = p->msp_len;

    if ((n == 1u && v != '$') ||
        (n == 2u && v != 'X') ||
        (n == 3u && v != '>' && v != '<')) {
        return msp_restart(p, v);
    }
    if (n < 8u) return 0;

    size_t size = (size_t)p->msp_buf[6] | ((size_t)p->msp_buf[7] << 8);
    if (size > AR8030_MSP_MAX_SIZE) return msp_restart(p, v);
    if (n < 9u + size) return 0;

    uint8_t crc = 0u;
    for (size_t i = 3u; i + 1u < n; i++) crc = crc8_dvb_s2(crc, p->msp_buf[i]);
    uint16_t func = (uint16_t)((uint16_t)p->msp_buf[4] | ((uint16_t)p->msp_buf[5] << 8));
    int ok = (crc == p->msp_buf[n - 1u]) && (func == 182u) &&
             apply_osd_frame(p, p->msp_buf + 8u, size);
    p->msp_len = 0u;
    return ok;
}

void ar8030_osd_init(ar8030_osd_parser *p) {
    if (!p) return;
    memset(p, 0, sizeof *p);
    p->air.temp_c = AR8030_NO_TEMP;
    p->air.low_power = p->air.encoder = p->air.paused = -1;
    p->air.low_setting = -1;
}

int ar8030_osd_push(ar8030_osd_parser *p, const uint8_t *d, size_t n) {
    if (!p || !d) return 0;
    int fresh = 0;
    for (size_t i = 0u; i + 11u <= n;) {
        if (d[i] != 0xfeu || d[i + 1u] != 0xa5u) {
            i++;
            continue;
        }
        size_t len = (size_t)((uint32_t)d[i + 4u] | ((uint32_t)d[i + 5u] << 8)) >> 4;
        uint8_t type = d[i + 6u];
        if (type == 5u && len >= 34u && i + 21u <= n) {
            int t = (int)(int8_t)d[i + 7u];
            p->air.temp_c = (t == 0 || t == 127) ? AR8030_NO_TEMP : t;
            p->air.power = (uint16_t)((uint16_t)d[i + 15u] | ((uint16_t)d[i + 16u] << 8));
            if (len >= 31u && i + 37u <= n && d[i + 36u] != 0u) {
                float cur = (float)d[i + 36u] / 4.0f;
                p->air.dbm = (p->air.dbm != 0.0f) ? (p->air.dbm + (cur - p->air.dbm) / 4.0f) : cur;
            }
            p->air.low_power = (len >= 30u && i + 36u <= n) ? (int8_t)(d[i + 35u] & 1u) : (int8_t)-1;
            const int state = len >= 30u && i + 36u <= n;
            p->air.encoder = state ? (int8_t)(d[i + 35u] >> 1 & 1u) : (int8_t)-1;
            p->air.paused = state ? (int8_t)(d[i + 35u] >> 2 & 1u) : (int8_t)-1;
            if (len >= 39u && i + 45u <= n) {
                p->air.no_picture = d[i + 43u];
                p->air.not_sent = d[i + 44u] & 15u;
            }
            p->air.count++;
            i += 7u + len;
        } else if (type == 4u && len >= 16u && i + 22u <= n) {
            p->air.low_setting = (int8_t)(d[i + 21u] & 1u);
            i += 7u + len;
        } else if (type == 2u && i + 7u + len <= n) {
            for (size_t k = 0u; k < len; k++) fresh |= msp_feed_byte(p, d[i + 7u + k]);
            i += 7u + len;
        } else {
            i += 2u;
        }
    }
    return fresh;
}

uint32_t ar8030_crc32c_raw(const uint8_t *data, size_t len) {
    uint32_t c = 0u;
    for (size_t i = 0u; i < len; i++) {
        c ^= data[i];
        for (int b = 0; b < 8; b++) {
            c = (c & 1u) ? ((c >> 1) ^ 0x82f63b78u) : (c >> 1);
        }
    }
    return c;
}

int ar8030_build_air_cmd(uint8_t seq, uint8_t command,
                         const uint8_t *payload, size_t payload_len,
                         uint8_t *out, size_t out_cap) {
    if (!out || (payload_len > 0u && !payload) || payload_len > 88u) return -1;
    size_t body_len = 7u + payload_len + 1u; /* FE A5 chk seq len_lo len_hi cmd [payload] 0 */
    size_t total = body_len + 4u;            /* + CRC-32C */
    if (out_cap < total) return -2;

    uint32_t n_field = (uint32_t)(payload_len + 1u) << 4;
    out[0] = 0xfeu;
    out[1] = 0xa5u;
    out[2] = (uint8_t)((seq + (n_field & 0xffu) + ((n_field >> 8) & 0xffu)) & 0xffu);
    out[3] = seq;
    out[4] = (uint8_t)(n_field & 0xffu);
    out[5] = (uint8_t)((n_field >> 8) & 0xffu);
    out[6] = command;
    if (payload_len > 0u) memcpy(out + 7u, payload, payload_len);
    out[7u + payload_len] = 0u;

    uint32_t crc = ar8030_crc32c_raw(out, body_len);
    out[body_len + 0u] = (uint8_t)(crc & 0xffu);
    out[body_len + 1u] = (uint8_t)((crc >> 8) & 0xffu);
    out[body_len + 2u] = (uint8_t)((crc >> 16) & 0xffu);
    out[body_len + 3u] = (uint8_t)((crc >> 24) & 0xffu);
    return (int)total;
}
