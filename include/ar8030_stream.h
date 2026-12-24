/*
 * ar8030_stream.h — fpvOS / AR8030 H.265 video record validator and Access Unit
 * (AU) framer for feeding Goggles 3's VC8000D hardware decoder.
 *
 * Stream framing (confirmed in apoorv1in/fpvDROID native/ar8030/stream.h):
 *   - Start code 00 00 01 + 0x80 record header (42 B; byte 1 = sum(bytes 2..41),
 *     bytes 4..7 = LE payload length, bytes 12..13 = LE picture counter,
 *     byte 31 = extension length)
 *   - Optional TLV extension (kind 2, len 6: 32-bit wordwise XOR of payload)
 *   - H.265 NAL units (VPS/SPS/PPS/IDR/slices)
 *   - Record trailer: EE 29 55 9F
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_STREAM_H
#define FPVOS_AR8030_STREAM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AR8030_REC_HEADER_MAGIC  0x80u
#define AR8030_REC_HEADER_LEN    42u
#define AR8030_REC_FPS           9u
#define AR8030_REC_WIDTH         14u    /* u16 LE */
#define AR8030_REC_HEIGHT        16u    /* u16 LE */
#define AR8030_REC_SLICE         32u    /* which slice of the picture: */
#define AR8030_SLICE_INDEX       0x1fu
#define AR8030_SLICE_MORE        0x20u  /* others follow */
#define AR8030_SLICE_LAST        0x40u
/* kestrel-air's own additions (protocol/kestrel_air.h): zero from other air units */
#define AR8030_REC_PTS           18u    /* u64 LE: capture, us of the air unit's clock */
#define AR8030_REC_TAG           33u    /* 'K' */
#define AR8030_REC_FEATURES      11u
#define AR8030_FEATURE_TIMES     0x01u  /* the two below are there */
#define AR8030_REC_T_ENCODED     35u    /* u16 LE, 10 us: capture until out of the encoder */
#define AR8030_REC_T_QUEUED      37u    /* u16 LE, 10 us: from there until given to the radio */
#define AR8030_KEYS_WAIT         1u     /* damaged keyframes to pass over before starting on one */
#define AR8030_STREAM_MAX_BUF    (256u * 1024u)

typedef void (*ar8030_au_cb)(const uint8_t *annexb, size_t len, int is_keyframe, void *ctx);
typedef void (*ar8030_damage_cb)(void *ctx);

/* When the air unit captured a picture, and how long after that it gave its last slice to the radio */
typedef struct {
    uint64_t capture_us; /* by its own clock */
    uint32_t sent_us;
    int      known;
} ar8030_air_times;

typedef struct {
    unsigned width, height, fps;
} ar8030_picture_mode;

typedef struct {
    ar8030_au_cb     on_au;
    ar8030_damage_cb on_damage;
    void            *ctx;

    uint64_t records;
    uint64_t bad_records;
    uint64_t frames_out;
    uint64_t keys_bad;     /* keyframes not used as a start because something was missing */

    uint8_t *in_buf;
    size_t   in_len;
    size_t   in_cap;
    size_t   scan_from;

    uint8_t *au_buf;
    size_t   au_len;
    size_t   au_cap;

    int32_t  pic_counter;
    ar8030_picture_mode mode; /* as `air`; zeros: not known */
    ar8030_air_times air;  /* of the picture being put together; in on_au: of that one */
    uint8_t  started;
    uint8_t  has_slice;
    uint8_t  is_key;
    uint8_t  has_vps;
    uint8_t  stream_open;
    uint8_t  hurt;
    uint8_t  use_records;  /* video comes in records: take nothing outside of an intact one */
    uint8_t  skipping;
    uint8_t  slices_n;     /* slices in this picture, 0: not known */
    uint32_t slice_mask;   /* those received intact */
} ar8030_video_stream;

int  ar8030_stream_init(ar8030_video_stream *s, ar8030_au_cb on_au,
                        ar8030_damage_cb on_damage, void *ctx);
void ar8030_stream_free(ar8030_video_stream *s);
void ar8030_stream_reset(ar8030_video_stream *s);
void ar8030_stream_push(ar8030_video_stream *s, const uint8_t *data, size_t len);

/* Validate a single complete 0x80 record (starting at byte 0x80, without 00 00 01). */
int  ar8030_record_validate(const uint8_t *rec, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR8030_STREAM_H */
