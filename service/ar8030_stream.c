/*
 * ar8030_stream.c — fpvOS / AR8030 H.265 0x80 record validator and AU framer.
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/stream.h (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_stream.h"

#include <stdlib.h>
#include <string.h>

static int buf_reserve(uint8_t **buf, size_t *cap, size_t need) {
    if (need <= *cap) return 0;
    size_t nc = *cap ? *cap : 4096u;
    while (nc < need) nc *= 2u;
    uint8_t *p = realloc(*buf, nc);
    if (!p) return -1;
    *buf = p;
    *cap = nc;
    return 0;
}

static int buf_append(uint8_t **buf, size_t *len, size_t *cap,
                      const uint8_t *src, size_t n) {
    if (!n) return 0;
    if (buf_reserve(buf, cap, *len + n) < 0) return -1;
    memcpy(*buf + *len, src, n);
    *len += n;
    return 0;
}

static size_t find_start_code(const uint8_t *buf, size_t len, size_t from) {
    for (size_t i = from; i + 3u <= len; i++) {
        if (buf[i] == 0u && buf[i + 1u] == 0u && buf[i + 2u] == 1u) return i;
    }
    return (size_t)-1;
}

static int is_record_header(const uint8_t *u, size_t len) {
    if (len < AR8030_REC_HEADER_LEN || u[0] != AR8030_REC_HEADER_MAGIC) return 0;
    unsigned sum = 0u;
    for (size_t i = 2u; i < AR8030_REC_HEADER_LEN; i++) sum += u[i];
    return (uint8_t)(sum & 0xffu) == u[1];
}

int ar8030_record_validate(const uint8_t *rec, size_t len) {
    if (!is_record_header(rec, len)) return -1;
    size_t ext = rec[31];
    size_t pay_len = (size_t)rec[4]
                   | ((size_t)rec[5] << 8)
                   | ((size_t)rec[6] << 16)
                   | ((size_t)rec[7] << 24);
    size_t from = AR8030_REC_HEADER_LEN + ext;
    if (pay_len >= AR8030_STREAM_MAX_BUF) return -2;
    if (len < from + pay_len + 4u) return -3;
    if (memcmp(rec + from + pay_len, "\xee\x29\x55\x9f", 4u) != 0) return -4;

    /* TLV extension scan: kind 2 (len 6) holds 32-bit wordwise XOR of payload. */
    for (size_t at = AR8030_REC_HEADER_LEN; at + 6u <= from && rec[at] >= 2u; at += rec[at]) {
        if (rec[at] != 6u || rec[at + 1u] != 2u) continue;
        uint32_t x = 0u;
        size_t full_words = pay_len & ~(size_t)3u;
        for (size_t i = 0u; i < pay_len; i++) {
            unsigned shift = (i < full_words) ? (unsigned)(8u * (i & 3u)) : 0u;
            x ^= (uint32_t)rec[from + i] << shift;
        }
        uint32_t want = (uint32_t)rec[at + 2u]
                      | ((uint32_t)rec[at + 3u] << 8)
                      | ((uint32_t)rec[at + 4u] << 16)
                      | ((uint32_t)rec[at + 5u] << 24);
        if (x != want) return -5;
    }
    return 0;
}

static void report_damage(ar8030_video_stream *s) {
    if (s->hurt && s->stream_open && s->on_damage) s->on_damage(s->ctx);
    s->hurt = 0u;
}

static void flush_au(ar8030_video_stream *s) {
    if (!s->has_slice) return;
    if (s->is_key && s->has_vps) s->stream_open = 1u;
    if (s->stream_open && s->on_au) {
        s->on_au(s->au_buf, s->au_len, s->is_key, s->ctx);
        s->frames_out++;
    }
    s->au_len = 0u;
    s->has_slice = 0u;
    s->is_key = 0u;
    s->has_vps = 0u;
    report_damage(s);
}

static void check_pending_record(ar8030_video_stream *s) {
    if (!s->rec_len) return;
    s->records++;
    if (ar8030_record_validate(s->rec_buf, s->rec_len) != 0) {
        s->bad_records++;
        s->hurt = 1u;
    }
}

static void track_record(ar8030_video_stream *s, size_t at) {
    if (is_record_header(s->in_buf + 3u, at - 3u)) {
        check_pending_record(s);
        s->rec_len = 0u;
        (void)buf_append(&s->rec_buf, &s->rec_len, &s->rec_cap, s->in_buf + 3u, at - 3u);
    } else if (s->rec_len > 0u) {
        if (s->rec_len + at > AR8030_STREAM_MAX_BUF) {
            s->rec_len = 0u;
        } else {
            (void)buf_append(&s->rec_buf, &s->rec_len, &s->rec_cap, s->in_buf, at);
        }
    }
}

static void handle_unit(ar8030_video_stream *s, const uint8_t *u, size_t len) {
    while (len > 0u && u[len - 1u] == 0u) len--;
    if (len < 3u) return;

    if (u[0] & 0x80u) {
        if (u[0] == AR8030_REC_HEADER_MAGIC && len >= 14u) {
            int32_t counter = (int32_t)((uint32_t)u[12] | ((uint32_t)u[13] << 8));
            if (s->pic_counter >= 0) {
                uint32_t diff = (uint32_t)(counter - s->pic_counter) & 0xffffu;
                if (diff > 0x10000u - 64u) return; /* stale retransmission */
                if (counter != s->pic_counter) {
                    flush_au(s);
                    if (diff != 1u) {
                        s->hurt = 1u;
                        report_damage(s);
                    }
                }
            }
            s->pic_counter = counter;
        }
        return;
    }

    int type = (u[0] >> 1) & 0x3f;
    int is_slice = type < 32;
    int is_first = is_slice && ((u[2] & 0x80u) != 0u);
    if (is_first || (type >= 32 && type <= 35) || type == 39) flush_au(s);

    static const uint8_t k_start[4] = { 0u, 0u, 0u, 1u };
    (void)buf_append(&s->au_buf, &s->au_len, &s->au_cap, k_start, sizeof k_start);
    (void)buf_append(&s->au_buf, &s->au_len, &s->au_cap, u, len);

    if (is_slice) s->has_slice = 1u;
    if (type >= 16 && type <= 23) s->is_key = 1u;
    if (type == 32) s->has_vps = 1u;
}

int ar8030_stream_init(ar8030_video_stream *s, ar8030_au_cb on_au,
                       ar8030_damage_cb on_damage, void *ctx) {
    if (!s) return -1;
    memset(s, 0, sizeof *s);
    s->on_au = on_au;
    s->on_damage = on_damage;
    s->ctx = ctx;
    s->pic_counter = -1;
    return 0;
}

void ar8030_stream_free(ar8030_video_stream *s) {
    if (!s) return;
    free(s->in_buf);
    free(s->au_buf);
    free(s->rec_buf);
    memset(s, 0, sizeof *s);
}

void ar8030_stream_reset(ar8030_video_stream *s) {
    if (!s) return;
    s->in_len = 0u;
    s->au_len = 0u;
    s->rec_len = 0u;
    s->scan_from = 0u;
    s->pic_counter = -1;
    s->started = 0u;
    s->has_slice = 0u;
    s->is_key = 0u;
    s->has_vps = 0u;
    s->stream_open = 0u;
    s->hurt = 0u;
}

void ar8030_stream_push(ar8030_video_stream *s, const uint8_t *data, size_t len) {
    if (!s || !data || !len) return;
    if (buf_append(&s->in_buf, &s->in_len, &s->in_cap, data, len) < 0) return;

    if (!s->started) {
        size_t at = find_start_code(s->in_buf, s->in_len, 0u);
        if (at == (size_t)-1) {
            if (s->in_len > 2u) {
                memmove(s->in_buf, s->in_buf + s->in_len - 2u, 2u);
                s->in_len = 2u;
            }
            return;
        }
        memmove(s->in_buf, s->in_buf + at, s->in_len - at);
        s->in_len -= at;
        s->started = 1u;
        s->scan_from = 3u;
    }

    while (s->in_len > 3u) {
        size_t skip = 3u;
        if (s->in_buf[3] == AR8030_REC_HEADER_MAGIC) {
            if (is_record_header(s->in_buf + 3u, s->in_len - 3u)) {
                skip = 3u + AR8030_REC_HEADER_LEN + (size_t)s->in_buf[3u + 31u];
            } else {
                skip = 3u + AR8030_REC_HEADER_LEN;
            }
        }
        size_t start = s->scan_from > skip ? s->scan_from : skip;
        size_t at = find_start_code(s->in_buf, s->in_len, start);
        if (at == (size_t)-1) {
            s->scan_from = s->in_len > 2u ? s->in_len - 2u : 0u;
            break;
        }
        track_record(s, at);
        handle_unit(s, s->in_buf + 3u, at - 3u);
        memmove(s->in_buf, s->in_buf + at, s->in_len - at);
        s->in_len -= at;
        s->scan_from = 3u;
    }

    if (s->in_len > AR8030_STREAM_MAX_BUF) ar8030_stream_reset(s);
}
