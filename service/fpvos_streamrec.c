/*
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * the telemetry track of dvr/rec_tracks.cpp and dvr/camera_track.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2026-12-29.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
/* See fpvos_streamrec.h. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_g726.h"
#include "fpvos_mov_audio.h"
#include "fpvos_streamrec.h"

#define TIMESCALE    90000u
#define AUDIO_RATE   8000u                      /* Lite+ mic: 8 kHz mono G.726LE -> 16-bit LE PCM (sowt) */
#define AUDIO_Q_MAX  300u                       /* queued audio packets cap (~19 s) */
#define AUDIO_PRE_MAX 24000u                    /* 3 s of 8 kHz PCM buffered before alignment */
#define SCREEN_PCM_MAX (32u << 20)              /* 32 MiB (~34 min of 8 kHz mono 16-bit PCM) */
#define SCREEN_WAIT_US 12000000u                /* wait up to 12 s after stop for DJI's .MOV */
#define SCREEN_STABLE_US (TG_S2DSP_BOARD_N3 ? 600000u : 1500000u) /* give G3 rec_times room before muxing */
#define QUEUE_BYTES  (16u << 20)                /* waiting for the card at most */
#define FRAG_TICKS   TIMESCALE                  /* a fragment holds about a second */
#define FRAG_BYTES   (4u << 20)
#define ROOM_LEFT    (200ull << 20)             /* left free on the card */
#define POLL_US      100000u
#define IDLE_US      1000000u                   /* no pictures this long: what is held goes to the card */
#define SET_MAX      256u                       /* a VPS, SPS or PPS */
#define NOMINAL      (TIMESCALE / 60u)
#define NO_VALUE     "-2147483648"              /* a reading there is none of */
#define META_GAP     (TIMESCALE / 10u)          /* a telemetry sample every 100 ms at most */
#define MSP_MAX      (64u * 1024u)              /* the flight controller's messages in one sample, as text */
#define VALUES_MAX   3072u
#if __has_include("tg_fpvos_contract.h")         /* the goggles built for */
#include "tg_fpvos_contract.h"
#endif
#ifndef TG_RECORD_DCIM
#define TG_RECORD_DCIM "/storage/sdcard0/DCIM"
#endif
#if TG_S2DSP_BOARD_N3
#define BOARD        "zv300"
#else
#define BOARD        "zv902"
#endif

enum { PICTURE, MSP, READINGS, AUDIO };         /* what a queued item is */

typedef struct { fpvos_ui_hud_data d; fpvos_srec_more m; } readings;

typedef struct au {
    struct au *next;
    uint64_t time_us, mono_us;                  /* mono_us: when it came here */
    size_t len;
    int kind, key;                              /* key: a keyframe, or an MSP message's command */
    uint8_t data[];
} au;

typedef struct {
    uint8_t *p;
    size_t len, cap;
    int bad;                                    /* no memory: what is in it is not to be written */
} buf;

typedef struct { uint32_t size, dur; uint8_t key; } sample;
typedef struct { uint64_t off; uint32_t count; } chunk;
typedef struct { uint64_t at; uint32_t size; } meta_sample;

typedef struct {
    uint8_t nal[3][SET_MAX];                    /* VPS, SPS, PPS */
    size_t len[3];
} params;

typedef struct {
    int width, height, chroma, depth_luma, depth_chroma;
    uint8_t ptl[12];
} sps_info;

struct fpvos_srec {
    char request[320], dir[320], mount[128];
    uint64_t max_bytes;
    pthread_t thread;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    au *head, *tail;
    size_t queued;
    size_t audio_queued;
    uint32_t dropped;
    uint32_t audio_dropped;
    const char *failure; /* refuse()'s, until the HUD takes it */
    int quit;
    int on, waiting;                            /* atomics, for the caller's thread */
    int audio_want, audio_on, screen_want, suppressed; /* atomics: menu switch; active recording wants mic; SCREEN rec running; IQ mode */

    /* the writer thread's from here */
    int fd;
    char name[400];
    uint64_t pos, hole, created;                /* hole: the placeholder before the first index */
    params set;
    sps_info info;
    buf frag;
    sample *samples;
    size_t n_samples, cap_samples, frag_first;  /* frag_first: the first sample not yet on the card */
    chunk *chunks;
    size_t n_chunks, cap_chunks;
    uint64_t decode_time, frag_ticks, last_ticks;
    uint32_t fragments;
    /* the telemetry track */
    buf mfrag, msp;                             /* the samples not yet on the card; the messages not yet in a sample */
    meta_sample *meta;
    size_t n_meta, cap_meta, meta_first;
    chunk *mchunks;
    size_t n_mchunks, cap_mchunks;
    uint64_t pic_ticks, pic_mono;               /* the newest picture: its video time, and when it came */
    uint64_t first_change, last_emit;
    int pending;
    char values[VALUES_MAX], sent[VALUES_MAX], mode[8], sent_mode[8]; /* the readings now, and as last written */
    /* the audio track (track 3: sowt 8 kHz mono 16-bit LE PCM, decoded from fmt 3 G.726LE) */
    int audio_session;
    fpvos_g726_dec g726;
    int audio_aligned, audio_have_pts0, audio_have_vid0, audio_offset_known;
    int64_t audio_pts0_ms, audio_offset_ms, audio_stream_pts0_ms;
    uint64_t audio_vid0_us, audio_vid0_mono_us, audio_pre0_mono_us, audio_emitted_since_pts0;
    int16_t *apre;
    size_t n_apre, cap_apre;
    buf afrag;
    uint64_t n_asamples, audio_first;
    chunk *achunks;
    size_t n_achunks, cap_achunks;
    uint64_t audio_port_pkts[4], audio_fmt3, audio_fmt_other, audio_gap_ms;
    /* SCREEN mode (.MOV) audio capture & post-mux state */
    int screen_active, screen_got_audio, screen_pending;
    uint64_t screen_t0_us, screen_stop_us, screen_cand_size, screen_cand_since;
    char screen_after[64], screen_cand[64];
    buf screen_pcm;
};

static uint64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)(t.tv_nsec / 1000);
}

/* ---- bytes and boxes ---- */

static void put(buf *b, const void *p, size_t n)
{
    if (b->bad) return;
    if (b->len + n > b->cap) {
        size_t cap = b->cap ? b->cap : 4096u;
        while (cap < b->len + n) cap *= 2u;
        uint8_t *q = realloc(b->p, cap);
        if (!q) { b->bad = 1; return; }
        b->p = q;
        b->cap = cap;
    }
    if (p) memcpy(b->p + b->len, p, n);
    else memset(b->p + b->len, 0, n);
    b->len += n;
}

static void u8(buf *b, unsigned v) { const uint8_t x = (uint8_t)v; put(b, &x, 1); }
static void u16(buf *b, unsigned v) { u8(b, v >> 8); u8(b, v); }
static void u32(buf *b, uint32_t v) { u16(b, v >> 16); u16(b, v & 0xffffu); }
static void u64(buf *b, uint64_t v) { u32(b, (uint32_t)(v >> 32)); u32(b, (uint32_t)v); }
static void zero(buf *b, size_t n) { put(b, NULL, n); }

static void set32(buf *b, size_t at, uint32_t v)
{
    if (b->bad) return;
    b->p[at] = (uint8_t)(v >> 24), b->p[at + 1] = (uint8_t)(v >> 16), b->p[at + 2] = (uint8_t)(v >> 8), b->p[at + 3] = (uint8_t)v;
}

static size_t box(buf *b, const char *type)
{
    const size_t at = b->len;
    u32(b, 0);
    put(b, type, 4);
    return at;
}

static size_t full(buf *b, const char *type, unsigned version, uint32_t flags)
{
    const size_t at = box(b, type);
    u32(b, (uint32_t)version << 24 | flags);
    return at;
}

static void end(buf *b, size_t at) { set32(b, at, (uint32_t)(b->len - at)); }

/* ---- H.265 ---- */

/* The next NAL unit at or after *at: its first byte and length, 0 when there is none */
static size_t next_nal(const uint8_t *p, size_t len, size_t *at, const uint8_t **nal)
{
    size_t i = *at;
    while (i + 3u <= len && !(p[i] == 0 && p[i + 1] == 0 && p[i + 2] == 1)) i++;
    if (i + 3u > len) return 0;
    const size_t from = i + 3u;
    size_t to = from;
    while (to + 3u <= len && !(p[to] == 0 && p[to + 1] == 0 && p[to + 2] <= 1)) to++;
    if (to + 3u > len) to = len;
    *at = to;
    *nal = p + from;
    return to - from;
}

typedef struct { const uint8_t *p; size_t len, bit; } bits;

static uint32_t get(bits *b, unsigned n)
{
    uint32_t v = 0;
    while (n--) {
        const unsigned x = b->bit / 8u < b->len ? b->p[b->bit / 8u] >> (7u - b->bit % 8u) & 1u : 0u;
        v = v << 1 | x;
        b->bit++;
    }
    return v;
}

static uint32_t ue(bits *b)
{
    unsigned n = 0;
    while (n < 31u && !get(b, 1)) n++;
    return (1u << n) - 1u + get(b, n);
}

static int parse_sps(const uint8_t *nal, size_t len, sps_info *s)
{
    uint8_t r[SET_MAX];
    size_t n = 0;
    for (size_t i = 2; i < len && n < sizeof r; i++) { /* without the emulation prevention bytes */
        if (i >= 4u && nal[i] == 3 && nal[i - 1] == 0 && nal[i - 2] == 0) continue;
        r[n++] = nal[i];
    }
    if (n < 15u) return -1;
    const unsigned layers = r[0] >> 1 & 7u;
    memcpy(s->ptl, r + 1, sizeof s->ptl);
    bits b = { r, n, 13u * 8u };
    unsigned profile[8] = { 0 }, level[8] = { 0 };
    for (unsigned i = 0; i < layers; i++) profile[i] = get(&b, 1), level[i] = get(&b, 1);
    if (layers) get(&b, 2u * (8u - layers));
    for (unsigned i = 0; i < layers; i++) {
        if (profile[i]) get(&b, 32), get(&b, 32), get(&b, 24);
        if (level[i]) get(&b, 8);
    }
    (void)ue(&b); /* the SPS's number */
    s->chroma = (int)ue(&b);
    if (s->chroma == 3) get(&b, 1);
    s->width = (int)ue(&b);
    s->height = (int)ue(&b);
    if (get(&b, 1)) { /* cropped */
        const unsigned sub_w = s->chroma == 1 || s->chroma == 2 ? 2u : 1u, sub_h = s->chroma == 1 ? 2u : 1u;
        const unsigned l = ue(&b), rr = ue(&b), t = ue(&b), bt = ue(&b);
        s->width -= (int)(sub_w * (l + rr));
        s->height -= (int)(sub_h * (t + bt));
    }
    s->depth_luma = (int)ue(&b);
    s->depth_chroma = (int)ue(&b);
    return s->width > 0 && s->width <= 8192 && s->height > 0 && s->height <= 8192 && s->chroma <= 3 ? 0 : -1;
}

/* The parameter sets in a picture. Returns 1 when all three are there. */
static int take_params(const uint8_t *p, size_t len, params *set)
{
    size_t at = 0, n;
    const uint8_t *nal;
    memset(set, 0, sizeof *set);
    while ((n = next_nal(p, len, &at, &nal)) != 0) {
        const int type = nal[0] >> 1 & 0x3f;
        if (type < 32 || type > 34) continue;
        while (n && !nal[n - 1]) n--;
        if (n > SET_MAX) return 0;
        memcpy(set->nal[type - 32], nal, n);
        set->len[type - 32] = n;
    }
    return set->len[0] && set->len[1] && set->len[2];
}

/* ---- the boxes of the file ---- */

static void matrix(buf *b)
{
    static const uint32_t m[9] = { 0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000 };
    for (int i = 0; i < 9; i++) u32(b, m[i]);
}

static void stsd(buf *b, const fpvos_srec *r)
{
    const size_t d = full(b, "stsd", 0, 0);
    u32(b, 1);
    const size_t v = box(b, "hvc1");
    zero(b, 6), u16(b, 1), zero(b, 16);
    u16(b, (unsigned)r->info.width), u16(b, (unsigned)r->info.height);
    u32(b, 0x480000), u32(b, 0x480000), u32(b, 0), u16(b, 1), zero(b, 32), u16(b, 24), u16(b, 0xffff);
    const size_t c = box(b, "hvcC");
    u8(b, 1);
    put(b, r->info.ptl, sizeof r->info.ptl); /* profile, compatibility, constraints, level */
    u16(b, 0xf000), u8(b, 0xfc);
    u8(b, 0xfc | (unsigned)r->info.chroma);
    u8(b, 0xf8 | (unsigned)r->info.depth_luma);
    u8(b, 0xf8 | (unsigned)r->info.depth_chroma);
    u16(b, 0);
    u8(b, 0x0f); /* one layer, NAL lengths of four bytes */
    u8(b, 3);
    for (int i = 0; i < 3; i++) {
        u8(b, 0x80 | (32 + i));
        u16(b, 1);
        u16(b, (unsigned)r->set.len[i]);
        put(b, r->set.nal[i], r->set.len[i]);
    }
    end(b, c);
    end(b, v);
    end(b, d);
}

static void mett(buf *b)
{
    static const char mime[] = "application/vnd.fpvos.meta+json";
    const size_t d = full(b, "stsd", 0, 0);
    u32(b, 1);
    const size_t e = box(b, "mett");
    zero(b, 6), u16(b, 1), u8(b, 0); /* no content encoding */
    put(b, mime, sizeof mime);
    end(b, e);
    end(b, d);
}

/* Track 1 the video, track 2 the telemetry */
static void trak(buf *b, const fpvos_srec *r, int meta, int whole)
{
    const uint32_t when = (uint32_t)r->created;
    const size_t n = !whole ? 0u : meta ? r->n_meta : r->n_samples, nc = !whole ? 0u : meta ? r->n_mchunks : r->n_chunks;
    const chunk *const chunks = meta ? r->mchunks : r->chunks;
    const uint32_t dur = !whole ? 0u : !meta ? (uint32_t)r->decode_time : n ? (uint32_t)r->meta[n - 1u].at + 1u : 0u;

    const size_t t = box(b, "trak");
    const size_t tkhd = full(b, "tkhd", 0, 7);
    u32(b, when), u32(b, when), u32(b, meta ? 2u : 1u), u32(b, 0), u32(b, dur), zero(b, 16);
    matrix(b);
    u32(b, meta ? 0u : (uint32_t)r->info.width << 16), u32(b, meta ? 0u : (uint32_t)r->info.height << 16);
    end(b, tkhd);
    const size_t mdia = box(b, "mdia");
    const size_t mdhd = full(b, "mdhd", 0, 0);
    u32(b, when), u32(b, when), u32(b, TIMESCALE), u32(b, dur), u16(b, 0x55c4), u16(b, 0);
    end(b, mdhd);
    const size_t hdlr = full(b, "hdlr", 0, 0);
    u32(b, 0), put(b, meta ? "meta" : "vide", 4), zero(b, 12);
    if (meta) put(b, "fpvOS meta", 11);
    else put(b, "VideoHandler", 13);
    end(b, hdlr);
    const size_t minf = box(b, "minf");
    const size_t mhd = full(b, meta ? "nmhd" : "vmhd", 0, meta ? 0u : 1u);
    if (!meta) zero(b, 8);
    end(b, mhd);
    const size_t dinf = box(b, "dinf");
    const size_t dref = full(b, "dref", 0, 0);
    u32(b, 1);
    const size_t url = full(b, "url ", 0, 1);
    end(b, url);
    end(b, dref);
    end(b, dinf);
    const size_t stbl = box(b, "stbl");
    if (meta) mett(b);
    else stsd(b, r);

#define LASTS(i) (!meta ? r->samples[i].dur : (i) + 1u < n ? (uint32_t)(r->meta[(i) + 1u].at - r->meta[i].at) : 1u)
    const size_t stts = full(b, "stts", 0, 0), stts_n = b->len;
    u32(b, 0);
    uint32_t runs = 0;
    for (size_t i = 0, j; i < n; i = j, runs++) {
        for (j = i + 1; j < n && LASTS(j) == LASTS(i); j++) { }
        u32(b, (uint32_t)(j - i)), u32(b, LASTS(i));
    }
#undef LASTS
    set32(b, stts_n, runs);
    end(b, stts);
    if (whole && !meta) {
        const size_t stss = full(b, "stss", 0, 0), stss_n = b->len;
        u32(b, 0);
        uint32_t keys = 0;
        for (size_t i = 0; i < n; i++)
            if (r->samples[i].key) u32(b, (uint32_t)i + 1u), keys++;
        set32(b, stss_n, keys);
        end(b, stss);
    }
    const size_t stsc = full(b, "stsc", 0, 0), stsc_n = b->len;
    u32(b, 0);
    runs = 0;
    for (size_t i = 0; i < nc; i++) {
        if (i && chunks[i].count == chunks[i - 1].count) continue;
        u32(b, (uint32_t)i + 1u), u32(b, chunks[i].count), u32(b, 1), runs++;
    }
    set32(b, stsc_n, runs);
    end(b, stsc);
    const size_t stsz = full(b, "stsz", 0, 0);
    u32(b, 0), u32(b, (uint32_t)n);
    for (size_t i = 0; i < n; i++) u32(b, meta ? r->meta[i].size : r->samples[i].size);
    end(b, stsz);
    const size_t co64 = full(b, "co64", 0, 0);
    u32(b, (uint32_t)nc);
    for (size_t i = 0; i < nc; i++) u64(b, chunks[i].off);
    end(b, co64);
    end(b, stbl);
    end(b, minf);
    end(b, mdia);
    end(b, t);
}

static void sowt(buf *b)
{
    const size_t d = full(b, "stsd", 0, 0);
    u32(b, 1);
    const size_t e = box(b, "sowt");
    zero(b, 6), u16(b, 1);                      /* reserved, data_reference_index */
    zero(b, 8);                                 /* version, revision, vendor */
    u16(b, 1), u16(b, 16);                      /* mono, 16-bit */
    u16(b, 0), u16(b, 0);                       /* pre_defined, reserved */
    u32(b, AUDIO_RATE << 16);                   /* 8000.0 in 16.16 fixed point */
    end(b, e);
    end(b, d);
}

/* Track 3 the audio (sowt 8 kHz mono 16-bit LE PCM) */
static void trak_audio(buf *b, const fpvos_srec *r, int whole)
{
    const uint32_t when = (uint32_t)r->created;
    const uint64_t n = whole ? r->n_asamples : 0u;
    const size_t nc = whole ? r->n_achunks : 0u;
    const uint32_t dur_movie = whole ? (uint32_t)(n * TIMESCALE / AUDIO_RATE) : 0u;
    const uint32_t dur_media = (uint32_t)n;

    const size_t t = box(b, "trak");
    const size_t tkhd = full(b, "tkhd", 0, 7);
    u32(b, when), u32(b, when), u32(b, 3u), u32(b, 0), u32(b, dur_movie);
    zero(b, 12), u16(b, 0x0100), u16(b, 0);     /* reserved[2], layer, alt_group, volume=1.0, reserved */
    matrix(b);
    u32(b, 0), u32(b, 0);
    end(b, tkhd);
    const size_t mdia = box(b, "mdia");
    const size_t mdhd = full(b, "mdhd", 0, 0);
    u32(b, when), u32(b, when), u32(b, AUDIO_RATE), u32(b, dur_media), u16(b, 0x55c4), u16(b, 0);
    end(b, mdhd);
    const size_t hdlr = full(b, "hdlr", 0, 0);
    u32(b, 0), put(b, "soun", 4), zero(b, 12);
    put(b, "SoundHandler", 13);
    end(b, hdlr);
    const size_t minf = box(b, "minf");
    const size_t smhd = full(b, "smhd", 0, 0);
    zero(b, 4);
    end(b, smhd);
    const size_t dinf = box(b, "dinf");
    const size_t dref = full(b, "dref", 0, 0);
    u32(b, 1);
    const size_t url = full(b, "url ", 0, 1);
    end(b, url);
    end(b, dref);
    end(b, dinf);
    const size_t stbl = box(b, "stbl");
    sowt(b);
    const size_t stts = full(b, "stts", 0, 0);
    if (n) u32(b, 1), u32(b, (uint32_t)n), u32(b, 1);
    else u32(b, 0);
    end(b, stts);
    const size_t stsc = full(b, "stsc", 0, 0), stsc_n = b->len;
    u32(b, 0);
    uint32_t runs = 0;
    for (size_t i = 0; i < nc; i++) {
        if (i && r->achunks[i].count == r->achunks[i - 1].count) continue;
        u32(b, (uint32_t)i + 1u), u32(b, r->achunks[i].count), u32(b, 1), runs++;
    }
    set32(b, stsc_n, runs);
    end(b, stsc);
    const size_t stsz = full(b, "stsz", 0, 0);
    u32(b, 2), u32(b, (uint32_t)n);             /* fixed 2 bytes per sample: no per-sample table */
    end(b, stsz);
    const size_t co64 = full(b, "co64", 0, 0);
    u32(b, (uint32_t)nc);
    for (size_t i = 0; i < nc; i++) u64(b, r->achunks[i].off);
    end(b, co64);
    end(b, stbl);
    end(b, minf);
    end(b, mdia);
    end(b, t);
}

/* The index. whole: of all that was written; else the empty one a fragmented file begins with. */
static void moov(buf *b, const fpvos_srec *r, int whole)
{
    const uint32_t dur = whole ? (uint32_t)r->decode_time : 0u, when = (uint32_t)r->created;
    const int has_audio = whole ? (r->n_asamples > 0u && r->n_achunks > 0u) : r->audio_session;
    const size_t m = box(b, "moov");

    const size_t mvhd = full(b, "mvhd", 0, 0);
    u32(b, when), u32(b, when), u32(b, TIMESCALE), u32(b, dur), u32(b, 0x10000), u16(b, 0x100), zero(b, 10);
    matrix(b);
    zero(b, 24), u32(b, has_audio ? 4u : 3u);   /* the next track's number */
    end(b, mvhd);
    trak(b, r, 0, whole);
    trak(b, r, 1, whole);
    if (has_audio) trak_audio(b, r, whole);

    if (!whole) {
        const size_t mvex = box(b, "mvex");
        const uint32_t ntracks = has_audio ? 3u : 2u;
        for (uint32_t id = 1; id <= ntracks; id++) {
            const size_t trex = full(b, "trex", 0, 0);
            u32(b, id), u32(b, 1), u32(b, id == 3u ? 1u : 0u), u32(b, id == 3u ? 2u : 0u), u32(b, 0);
            end(b, trex);
        }
        end(b, mvex);
    }
    end(b, m);
}

/* ---- the telemetry: a second track, as kestrel-gnd writes it (dvr/camera_track.cpp, dvr/rec_tracks.cpp) ---- */

/* What may stand in a JSON string: the flight controller's word, without anything odd */
static void plain(char *out, size_t cap, const char *in, size_t len)
{
    size_t n = 0;
    for (size_t i = 0; i < len && in[i] && n + 1u < cap; i++)
        if (in[i] >= 32 && in[i] < 127 && in[i] != '"' && in[i] != '\\') out[n++] = in[i];
    out[n] = 0;
}

/* Every reading by fpvOS's name, with what it writes for one that is not known. kestrel-gnd leaves imu.* and motion.* out
 * of its recordings. One "name":number each, with a comma between and none inside. */
static void values_json(char *out, size_t cap, const fpvos_ui_hud_data *d, const fpvos_srec_more *m, const char *mode)
{
    const int cell_mv = d->pack_mv > 0 && d->cells > 0 ? d->pack_mv / d->cells : 0;
    const int fc = d->pack_mv > 0 || *mode || d->have_alt || d->speed_kmh >= 0 || d->dist_m >= 0 || d->armed >= 0;
    const int have_temp = m->linked && d->air_temp_c != AR8030_NO_TEMP;
    const int step = !m->linked ? -1 : d->width_mhz == 40 ? 5 : d->width_mhz == 20 ? 4 : d->width_mhz == 10 ? 3 : 2;
    char cpu[16] = NO_VALUE;
    if (d->goggles_temp_c != AR8030_NO_TEMP) snprintf(cpu, sizeof cpu, "%d", d->goggles_temp_c * 100);
    size_t at = 0;
#define ADD(...) do { if (at < cap) at += (size_t)snprintf(out + at, cap - at, __VA_ARGS__); } while (0)
    ADD("\"flight.alt_m\":%d,\"flight.amps\":%.2f,\"flight.arm\":%d,\"flight.batt_pct\":0,\"flight.cell_v\":%.3f,\"flight.fresh\":%d,",
        d->have_alt ? d->alt_m : 0, d->pack_mv > 0 ? d->amps_ca / 100.0 : 0.0, d->armed, cell_mv / 1000.0, fc && m->linked);
    ADD("\"flight.gps_fix\":%d,\"flight.have_alt\":%d,\"flight.have_amps\":%d,\"flight.have_batt_pct\":0,\"flight.have_cell_v\":%d,",
        m->sats >= 5, d->have_alt != 0, d->pack_mv > 0, cell_mv > 0);
    ADD("\"flight.have_dbm\":0,\"flight.have_gps\":%d,\"flight.have_home\":%d,\"flight.have_lq\":%d,\"flight.have_mode\":%d,",
        m->sats >= 0, d->dist_m >= 0, d->rc_lq >= 0, *mode != 0);
    ADD("\"flight.have_pack_v\":%d,\"flight.have_pitch\":0,\"flight.have_pos\":0,\"flight.have_roll\":0,\"flight.have_rssi\":0,",
        d->pack_mv > 0);
    ADD("\"flight.have_speed\":%d,\"flight.have_timer\":%d,\"flight.home_dir_deg\":0,\"flight.home_dist_m\":%d,\"flight.lat\":0,",
        d->speed_kmh >= 0, d->flight_s >= 0, d->dist_m >= 0 ? d->dist_m : 0);
    ADD("\"flight.lon\":0,\"flight.lq_pct\":%d,\"flight.osd_src\":0,\"flight.pack_v\":%.2f,\"flight.pitch_deg\":0,",
        d->rc_lq >= 0 ? d->rc_lq : 0, d->pack_mv > 0 ? d->pack_mv / 1000.0 : 0.0);
    ADD("\"flight.roll_deg\":0,\"flight.rssi_dbm\":0,\"flight.rssi_pct\":0,\"flight.sats\":%d,\"flight.speed_kmh\":%d,",
        m->sats >= 0 ? m->sats : 0, d->speed_kmh >= 0 ? d->speed_kmh : 0);
    ADD("\"flight.timer_s\":%d,\"link.air_live_dbm\":0,\"link.air_power_mw\":%d,",
        d->flight_s >= 0 ? d->flight_s : 0, m->linked && d->air_mw > 0 ? d->air_mw + (d->air_auto != 0) : 0);
    ADD("\"link.bandwidth_step\":%d,\"link.distance_m\":%d,\"link.link_mbps\":0,\"link.standby\":%d,\"link.video_mbps\":%.2f,", step,
        m->linked && d->dist_m >= 0 ? d->dist_m : -1, m->linked && d->low_power == 1, m->linked && d->kbps > 0 ? d->kbps / 1000.0 : 0.0);
    ADD("\"link.vtx_temperature_c\":%d,\"link.vtx_temperature_valid\":%d,\"link.warning\":%d,", have_temp ? d->air_temp_c : 0, have_temp,
        !m->linked || d->link_pct < 0 ? 0 : d->link_pct < 25 ? 2 : d->link_pct < 50 ? 1 : 0);
    ADD("\"osd.fresh\":%d,\"video.fps\":%d,", m->osd_fresh,
        m->linked && d->fps > 0 ? d->fps : 0);
    ADD("\"video.fresh\":%d,\"video.height\":%d,\"video.latency_ms\":%d,\"video.width\":%d,", m->linked, m->linked ? d->pic_h : 0,
        m->linked ? d->latency_ms : -1, m->linked ? m->video_width : 0);
    ADD("\"vrx.connected\":1,\"vrx.cpu_temperature_x100\":%s,\"vrx.distance_raw\":" NO_VALUE ",\"vrx.frequency_mhz\":%d,", cpu,
        m->linked ? d->mhz : 0);
    ADD("\"vrx.frequency_raw\":" NO_VALUE ",\"vrx.fresh\":1,\"vrx.link_valid\":%d,\"vrx.mcs\":%d,\"vrx.quality_raw\":" NO_VALUE ",",
        m->linked, m->mcs > -99 ? m->mcs + 2 : -1); /* the radio's number, two over the menu's */
    ADD("\"vrx.rf_temperature_raw\":" NO_VALUE ",\"vrx.voltage_mv\":0");
#undef ADD
}

/* The video's time of something that came at mono_us */
static uint64_t to_ticks(const fpvos_srec *r, uint64_t mono_us)
{
    if (!r->pic_mono) return 0;
    if (mono_us >= r->pic_mono) return r->pic_ticks + (mono_us - r->pic_mono) * 9u / 100u;
    const uint64_t back = (r->pic_mono - mono_us) * 9u / 100u;
    return back > r->pic_ticks ? 0u : r->pic_ticks - back;
}

static void meta_put(fpvos_srec *r, uint64_t at, const void *p, size_t n)
{
    if (r->n_meta == r->cap_meta) {
        const size_t cap = r->cap_meta ? r->cap_meta * 2u : 1024u;
        meta_sample *m = realloc(r->meta, cap * sizeof *m);
        if (!m) return;
        r->meta = m, r->cap_meta = cap;
    }
    const size_t from = r->mfrag.len;
    put(&r->mfrag, p, n);
    if (r->mfrag.bad) return;
    r->meta[r->n_meta++] = (meta_sample){ at, (uint32_t)(r->mfrag.len - from) };
    r->last_emit = at;
}

static void text(buf *b, const char *s) { put(b, s, strlen(s)); }

/* What changed since the last sample, once the video is past it (now). A sample holds the time of its first change, at
 * least META_GAP after the one before, and never more than limit. */
static void meta_take(fpvos_srec *r, uint64_t now, uint64_t limit)
{
    if (!r->pending) return;
    uint64_t at = r->first_change;
    if (at < r->last_emit + META_GAP) at = r->last_emit + META_GAP;
    if (now <= at) return;
    if (at > limit) at = limit > r->last_emit ? limit : r->last_emit + 1u;

    buf j = { 0 };
    const char *comma = "";
    text(&j, "{");
    for (const char *v = r->values, *was = r->sent; *v; ) {
        const size_t n = strcspn(v, ","), m = strcspn(was, ",");
        if (n != m || memcmp(v, was, n)) text(&j, comma), put(&j, v, n), comma = ",";
        v += n + (v[n] == ',');
        was += m + (was[m] == ',');
    }
    if (strcmp(r->mode, r->sent_mode))
        text(&j, comma), text(&j, "\"text\":{\"flight.mode\":\""), text(&j, r->mode), text(&j, "\"}"), comma = ",";
    if (r->msp.len) text(&j, comma), text(&j, "\"msp\":["), put(&j, r->msp.p, r->msp.len), text(&j, "]");
    text(&j, "}");
    if (!j.bad && j.len > 2u) meta_put(r, at, j.p, j.len);
    free(j.p);
    memcpy(r->sent, r->values, sizeof r->sent);
    memcpy(r->sent_mode, r->mode, sizeof r->sent_mode);
    r->msp.len = 0, r->msp.bad = 0;
    r->pending = 0;
}

static void changed(fpvos_srec *r, uint64_t ticks)
{
    if (r->pending) return;
    r->pending = 1;
    r->first_change = ticks;
}

/* The flight controller's message, as it came: [video time us, command, "hex"] */
static void msp_add(fpvos_srec *r, unsigned cmd, const uint8_t *p, size_t n, uint64_t mono_us)
{
    static const char hex[] = "0123456789abcdef";
    if (r->fd < 0 || r->msp.len + 2u * n + 32u > MSP_MAX) return;
    const uint64_t ticks = to_ticks(r, mono_us);
    char head[48];
    snprintf(head, sizeof head, "%s[%llu,%u,\"", r->msp.len ? "," : "", (unsigned long long)(ticks * 100u / 9u), cmd);
    text(&r->msp, head);
    for (size_t i = 0; i < n; i++) u8(&r->msp, (unsigned)hex[p[i] >> 4]), u8(&r->msp, (unsigned)hex[p[i] & 15u]);
    text(&r->msp, "\"]");
    changed(r, ticks);
}

static void readings_changed(fpvos_srec *r, const uint8_t *data, uint64_t mono_us)
{
    readings in;
    memcpy(&in, data, sizeof in);
    uint64_t ticks = to_ticks(r, mono_us);
    if (ticks >= r->decode_time) ticks = r->decode_time ? r->decode_time - 1u : 0u;
    meta_take(r, ticks, UINT64_MAX); /* what was due before these */
    plain(r->mode, sizeof r->mode, in.d.mode, sizeof in.d.mode);
    values_json(r->values, sizeof r->values, &in.d, &in.m, r->mode);
    if (strcmp(r->values, r->sent) || strcmp(r->mode, r->sent_mode)) changed(r, ticks);
}

/* The track's first sample: what the file is */
static void meta_header(fpvos_srec *r)
{
    char started[48] = "null", h[512];
    const time_t wall = time(NULL);
    struct tm t;
    const int valid = localtime_r(&wall, &t) && t.tm_year + 1900 >= 2024; /* unset before that */
    if (valid) strftime(started, sizeof started, "\"%Y-%m-%dT%H:%M:%S%z\"", &t);
    const int n = snprintf(h, sizeof h,
                           "{\"format\":\"fpvos.recording\",\"version\":1,\"source\":\"camera\",\"hud_in_picture\":false,"
                           "\"started\":%s,\"clock_valid\":%s,\"receiver\":{\"board\":\"" BOARD "\"},"
                           "\"tracks\":{\"video\":1,\"gpmf\":null,\"overlay\":null,\"meta\":2%s}}",
                           started, valid ? "true" : "false", r->audio_session ? ",\"audio\":3" : "");
    meta_put(r, 0, h, (size_t)n);
}

/* ---- audio (track 3: fmt 3 G.726LE -> 8 kHz mono 16-bit LE PCM) ---- */

static void audio_reset_session(fpvos_srec *r)
{
    fpvos_g726_reset(&r->g726);
    r->audio_aligned = r->audio_have_pts0 = r->audio_have_vid0 = r->audio_offset_known = 0;
    r->audio_pts0_ms = r->audio_offset_ms = 0;
    r->audio_stream_pts0_ms = -1;
    r->audio_emitted_since_pts0 = 0u;
    r->audio_vid0_us = r->audio_vid0_mono_us = r->audio_pre0_mono_us = 0u;
    r->n_apre = 0u;
    memset(r->audio_port_pkts, 0, sizeof r->audio_port_pkts);
    r->audio_fmt3 = r->audio_fmt_other = r->audio_gap_ms = 0u;
}

static void audio_push_pcm(fpvos_srec *r, const int16_t *pcm, size_t n)
{
    if (!n || r->afrag.bad) return;
    for (size_t i = 0u; i < n; i++) {
        const uint16_t v = (uint16_t)pcm[i];
        const uint8_t le[2] = { (uint8_t)(v & 0xffu), (uint8_t)(v >> 8) };
        put(&r->afrag, le, 2u);
    }
    if (!r->afrag.bad) r->n_asamples += n;
}

static void audio_push_silence(fpvos_srec *r, size_t samples)
{
    if (!samples || r->afrag.bad) return;
    zero(&r->afrag, samples * 2u);
    if (!r->afrag.bad) r->n_asamples += samples;
}

static void audio_pre_push(fpvos_srec *r, const int16_t *pcm, size_t n)
{
    if (!n) return;
    if (r->n_apre + n > r->cap_apre) {
        size_t cap = r->cap_apre ? r->cap_apre : 4096u;
        while (cap < r->n_apre + n) cap *= 2u;
        int16_t *q = realloc(r->apre, cap * sizeof *q);
        if (!q) return;
        r->apre = q, r->cap_apre = cap;
    }
    if (pcm) memcpy(r->apre + r->n_apre, pcm, n * sizeof *pcm);
    else memset(r->apre + r->n_apre, 0, n * sizeof *pcm);
    r->n_apre += n;
    if (r->n_apre > AUDIO_PRE_MAX) {
        const size_t drop = r->n_apre - AUDIO_PRE_MAX;
        memmove(r->apre, r->apre + drop, AUDIO_PRE_MAX * sizeof *r->apre);
        r->n_apre = AUDIO_PRE_MAX;
        r->audio_pts0_ms += (int64_t)(drop / 8u);
        if (r->audio_pre0_mono_us) r->audio_pre0_mono_us += (uint64_t)drop * 125u;
    }
}

static void audio_align(fpvos_srec *r, int64_t elapsed_ms)
{
    if (r->fd < 0 || r->audio_aligned || !r->audio_have_pts0 || !r->audio_have_vid0) return;
    r->audio_aligned = 1;
    const int64_t offset = r->audio_pts0_ms - (int64_t)(r->audio_vid0_us / 1000u);
    r->audio_offset_ms = offset;
    r->audio_offset_known = 1;
    if (offset > 2000 || offset < -2000) {
        /* Different clock domains (e.g. air audio DSP clock vs goggles/kestrel monotonic): align by arrival mono_us. */
        int64_t mono_off = elapsed_ms;
        if (r->audio_pre0_mono_us && r->audio_vid0_mono_us) {
            mono_off = ((int64_t)r->audio_pre0_mono_us - (int64_t)r->audio_vid0_mono_us) / 1000;
        }
        if (mono_off > 0) {
            const int64_t pad = mono_off > 2000 ? 2000 : mono_off;
            printf("join: record: audio pts offset %lld ms implausible - aligning by arrival (+%lld ms silence)\n",
                   (long long)offset, (long long)pad);
            audio_push_silence(r, (size_t)pad * 8u);
        } else if (mono_off < 0) {
            const int64_t trim = -mono_off > 3000 ? 3000 : -mono_off;
            printf("join: record: audio pts offset %lld ms implausible - trimming %lld ms pre-keyframe audio\n",
                   (long long)offset, (long long)trim);
            const size_t want_drop = (size_t)trim * 8u;
            const size_t drop = want_drop < r->n_apre ? want_drop : r->n_apre;
            if (drop < r->n_apre) memmove(r->apre, r->apre + drop, (r->n_apre - drop) * sizeof *r->apre);
            r->n_apre -= drop;
        } else {
            printf("join: record: audio pts offset %lld ms implausible - aligned by arrival (0 ms)\n", (long long)offset);
        }
    } else if (offset > 0) {
        printf("join: record: audio starts %lld ms after video - silence padded\n", (long long)offset);
        audio_push_silence(r, (size_t)offset * 8u);
    } else if (offset < 0) {
        printf("join: record: audio starts %lld ms before video - head trimmed\n", (long long)-offset);
        const size_t want_drop = (size_t)(-offset) * 8u;
        const size_t drop = want_drop < r->n_apre ? want_drop : r->n_apre;
        if (drop < r->n_apre) memmove(r->apre, r->apre + drop, (r->n_apre - drop) * sizeof *r->apre);
        r->n_apre -= drop;
    } else {
        printf("join: record: audio aligned with video (offset 0 ms)\n");
    }
    audio_push_pcm(r, r->apre, r->n_apre);
    r->n_apre = 0u;
}

static void screen_push_pcm(fpvos_srec *r, const int16_t *pcm, size_t n)
{
    if (!n || r->screen_pcm.bad || r->screen_pcm.len + n * 2u > SCREEN_PCM_MAX) return;
    for (size_t i = 0u; i < n; i++) {
        const uint16_t v = (uint16_t)pcm[i];
        const uint8_t le[2] = { (uint8_t)(v & 0xffu), (uint8_t)(v >> 8) };
        put(&r->screen_pcm, le, 2u);
    }
}

static void screen_push_silence(fpvos_srec *r, size_t samples)
{
    if (!samples || r->screen_pcm.bad || r->screen_pcm.len + samples * 2u > SCREEN_PCM_MAX) return;
    zero(&r->screen_pcm, samples * 2u);
}

static void audio_packet(fpvos_srec *r, const au *a)
{
    if (!r->audio_session && !r->screen_active) return;
    const int port = (a->key >> 16) & 0xff;
    const int seq = (a->key >> 8) & 0x3f;
    const int fmt = a->key & 0xff;
    const uint32_t pts_ms = (uint32_t)a->time_us;
    if (port >= 0 && port < 4) r->audio_port_pkts[port]++;
    if (fmt != 3) {
        if (++r->audio_fmt_other == 1u || r->audio_fmt_other % 100u == 0u)
            printf("join: record: audio fmt=%d not fmt3 G.726, dropped (count %llu)\n",
                   fmt, (unsigned long long)r->audio_fmt_other);
        return;
    }
    r->audio_fmt3++;
    int16_t pcm[512];
    const size_t pay_len = a->len <= 192u ? a->len : 192u;
    const size_t samples = fpvos_g726_decode(&r->g726, a->data, pay_len, pcm);

    if (r->screen_active) {
        if (!r->screen_got_audio) {
            r->screen_got_audio = 1;
            r->audio_stream_pts0_ms = (int64_t)pts_ms;
            r->audio_emitted_since_pts0 = 0u;
            const int64_t lead_ms = ((int64_t)a->mono_us - (int64_t)r->screen_t0_us) / 1000;
            const size_t pad_ms = lead_ms > 2000 ? 2000u : lead_ms > 0 ? (size_t)lead_ms : 0u;
            printf("join: record: first screen audio packet port%d fmt=3 seq=%d pts_ms=%u lead=%zu ms\n",
                   port, seq, pts_ms, pad_ms);
            screen_push_silence(r, pad_ms * 8u);
        } else if (r->audio_stream_pts0_ms >= 0) {
            const int64_t expected = ((int64_t)pts_ms - r->audio_stream_pts0_ms) * 8;
            const int64_t drift = expected - (int64_t)r->audio_emitted_since_pts0;
            if (drift > 160) {
                const size_t pad = (size_t)(drift > 8000 ? 8000 : drift);
                r->audio_gap_ms += (uint64_t)(pad / 8u);
                screen_push_silence(r, pad);
                r->audio_emitted_since_pts0 += pad;
            } else if (drift < -8000) {
                r->audio_stream_pts0_ms = (int64_t)pts_ms;
                r->audio_emitted_since_pts0 = 0u;
            }
        }
        screen_push_pcm(r, pcm, samples);
        r->audio_emitted_since_pts0 += samples;
        return;
    }

    if (!r->audio_have_pts0) {
        r->audio_have_pts0 = 1;
        r->audio_pts0_ms = (int64_t)pts_ms;
        r->audio_pre0_mono_us = a->mono_us;
        r->audio_stream_pts0_ms = (int64_t)pts_ms;
        r->audio_emitted_since_pts0 = 0u;
        printf("join: record: first audio packet port%d fmt=3 seq=%d pts_ms=%u payload=%zu\n",
               port, seq, pts_ms, a->len);
    } else if (r->audio_stream_pts0_ms >= 0) {
        const int64_t expected = ((int64_t)pts_ms - r->audio_stream_pts0_ms) * 8;
        const int64_t drift = expected - (int64_t)r->audio_emitted_since_pts0;
        if (drift > 160) {
            const size_t pad = (size_t)(drift > 8000 ? 8000 : drift);
            r->audio_gap_ms += (uint64_t)(pad / 8u);
            if (r->audio_aligned) audio_push_silence(r, pad);
            else audio_pre_push(r, NULL, pad);
            r->audio_emitted_since_pts0 += pad;
            printf("join: record: audio gap %zu ms padded with silence\n", pad / 8u);
        } else if (drift < -8000) {
            printf("join: record: audio pts jumped back %lld ms - resync\n", (long long)(-drift / 8));
            r->audio_stream_pts0_ms = (int64_t)pts_ms;
            r->audio_emitted_since_pts0 = 0u;
        }
    }
    if (r->audio_aligned) {
        audio_push_pcm(r, pcm, samples);
    } else {
        audio_pre_push(r, pcm, samples);
        audio_align(r, (int64_t)(r->decode_time / 90u));
    }
    r->audio_emitted_since_pts0 += samples;
}

/* Newest finished DJI_*.MOV under dcim ("100MEDIA/DJI_0068.MOV"), or "". */
static void screen_newest_mov(const char *dcim, char out[64])
{
    out[0] = 0;
    DIR *top = opendir(dcim);
    if (!top) return;
    for (struct dirent *d; (d = readdir(top)) != NULL;) {
        if (d->d_name[0] == '.' || strlen(d->d_name) >= 24u) continue;
        char dpath[300];
        snprintf(dpath, sizeof dpath, "%.200s/%.80s", dcim, d->d_name);
        DIR *sub = opendir(dpath);
        if (!sub) continue;
        for (struct dirent *e; (e = readdir(sub)) != NULL;) {
            const size_t l = strlen(e->d_name);
            if (l < 9u || l >= 40u || strncmp(e->d_name, "DJI_", 4u) != 0 || strcmp(e->d_name + l - 4u, ".MOV") != 0)
                continue;
            char rel[64];
            snprintf(rel, sizeof rel, "%.23s/%.39s", d->d_name, e->d_name);
            if (out[0] && strcmp(rel, out) <= 0) continue;
            char fullp[384];
            snprintf(fullp, sizeof fullp, "%s/%s", dcim, rel);
            const int fd = open(fullp, O_RDONLY | O_CLOEXEC);
            if (fd >= 0) {
                if (fpvos_mov_has_moov_at_end(fd, NULL, NULL, NULL)) memcpy(out, rel, sizeof rel);
                (void)close(fd);
            }
        }
        closedir(sub);
    }
    closedir(top);
}

static void screen_mux_poll(fpvos_srec *r, uint64_t now)
{
    if (!r->screen_pending || r->screen_active || __atomic_load_n(&r->on, __ATOMIC_ACQUIRE)) return;
    char found[64];
    screen_newest_mov(TG_RECORD_DCIM, found);
    if (found[0] && strcmp(found, r->screen_after) > 0) {
        char path[384];
        snprintf(path, sizeof path, "%s/%s", TG_RECORD_DCIM, found);
        struct stat st;
        if (stat(path, &st) == 0 && st.st_size > 0) {
            if (strcmp(found, r->screen_cand) != 0 || (uint64_t)st.st_size != r->screen_cand_size) {
                snprintf(r->screen_cand, sizeof r->screen_cand, "%s", found);
                r->screen_cand_size = (uint64_t)st.st_size;
                r->screen_cand_since = now;
                return;
            }
            if (now - r->screen_cand_since >= SCREEN_STABLE_US) {
                const int fd = open(path, O_RDWR | O_CLOEXEC);
                const uint64_t nsamp = r->screen_pcm.len / 2u;
                const int rc = fd < 0 ? -10 : fpvos_mov_add_audio(fd, r->screen_pcm.p, nsamp, AUDIO_RATE);
                if (fd >= 0) (void)close(fd);
                if (rc == 0)
                    printf("join: record: muxed %u.%u s audio into %s\n",
                           (unsigned)(nsamp / AUDIO_RATE), (unsigned)((nsamp % AUDIO_RATE) * 10u / AUDIO_RATE), path);
                else
                    printf("join: record: failed to mux audio into %s (rc=%d)\n", path, rc);
                r->screen_pending = 0;
                r->screen_pcm.len = 0;
                r->screen_cand[0] = 0;
            }
            return;
        }
    }
    if (now - r->screen_stop_us >= SCREEN_WAIT_US) {
        printf("join: record: screen audio: no finished .MOV found after %s\n",
               r->screen_after[0] ? r->screen_after : "none");
        r->screen_pending = 0;
        r->screen_pcm.len = 0;
        r->screen_cand[0] = 0;
    }
}

/* ---- the file ---- */

static int write_all(fpvos_srec *r, const uint8_t *p, size_t n)
{
    while (n) {
        const ssize_t w = write(r->fd, p, n);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return -1;
        p += w, n -= (size_t)w, r->pos += (uint64_t)w;
    }
    return 0;
}

static int card_there(const char *mount)
{
    if (!*mount) return 1;
    FILE *f = fopen("/proc/mounts", "re");
    char line[512];
    int there = 0;
    while (f && !there && fgets(line, sizeof line, f)) {
        char at[256];
        there = sscanf(line, "%*s %255s", at) == 1 && !strcmp(at, mount);
    }
    if (f) fclose(f);
    return there;
}

static int room(const fpvos_srec *r)
{
    struct statvfs v;
    return statvfs(r->dir, &v) != 0 || (uint64_t)v.f_bavail * v.f_frsize > ROOM_LEFT;
}

static void make_dirs(const char *dir)
{
    char p[320];
    snprintf(p, sizeof p, "%s", dir);
    for (char *s = p + 1; *s; s++) {
        if (*s != '/') continue;
        *s = 0;
        (void)mkdir(p, 0775);
        *s = '/';
    }
    (void)mkdir(p, 0775);
}

/* DJI_nnnn.MP4 after the highest number there, whoever took it. Never an existing file. */
static int new_file(fpvos_srec *r)
{
    make_dirs(r->dir);
    unsigned most = 0;
    DIR *d = opendir(r->dir);
    if (!d) return -1;
    for (struct dirent *e; (e = readdir(d)) != NULL; ) {
        unsigned n;
        if (sscanf(e->d_name, "DJI_%4u", &n) == 1 && n > most) most = n;
    }
    closedir(d);
    for (unsigned n = most + 1u; n < most + 100u; n++) {
        snprintf(r->name, sizeof r->name, "%s/DJI_%04u.MP4", r->dir, n % 10000u);
        r->fd = open(r->name, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0664);
        if (r->fd >= 0) return 0;
        if (errno != EEXIST) break;
    }
    return -1;
}

static int file_open(fpvos_srec *r)
{
    if (new_file(r) != 0) return -1;
    r->pos = 0, r->decode_time = 0, r->frag_ticks = 0;
    r->n_samples = 0, r->n_chunks = 0, r->frag_first = 0;
    r->frag.len = 0, r->frag.bad = 0;
    r->fragments = 0;
    r->mfrag.len = 0, r->mfrag.bad = 0, r->msp.len = 0, r->msp.bad = 0;
    r->n_meta = 0, r->n_mchunks = 0, r->meta_first = 0;
    r->afrag.len = 0, r->afrag.bad = 0;
    r->n_asamples = 0, r->audio_first = 0, r->n_achunks = 0;
    r->audio_have_vid0 = 0, r->audio_vid0_us = 0;
    r->pic_ticks = 0, r->pic_mono = 0, r->last_emit = 0;
    r->sent[0] = 0, r->sent_mode[0] = 0;
    r->pending = r->values[0] != 0, r->first_change = 0;
    r->created = (uint64_t)time(NULL) + 2082844800ull; /* from 1904 */

    buf b = { 0 };
    const size_t ftyp = box(&b, "ftyp");
    put(&b, "isom", 4), u32(&b, 0x200), put(&b, "isomiso6mp41", 12);
    end(&b, ftyp);
    r->hole = b.len;
    const size_t fr = box(&b, "free"); /* room for a data box's 64-bit header */
    zero(&b, 8);
    end(&b, fr);
    moov(&b, r, 0);
    const int bad = b.bad || write_all(r, b.p, b.len) != 0;
    free(b.p);
    if (bad) return -1;
    meta_header(r);
    printf("join: record: %s, %dx%d\n", r->name, r->info.width, r->info.height);
    return 0;
}

static int chunk_room(chunk **c, size_t n, size_t *cap)
{
    if (n < *cap) return 0;
    const size_t more = *cap ? *cap * 2u : 1024u;
    chunk *q = realloc(*c, more * sizeof *q);
    if (!q) return -1;
    *c = q, *cap = more;
    return 0;
}

/* A track's part of a fragment, up to its sample count. Returns where the data's offset goes. */
static size_t traf_start(buf *b, uint32_t id, uint64_t time, uint32_t flags, size_t n, size_t *traf, size_t *trun)
{
    *traf = box(b, "traf");
    const size_t tfhd = full(b, "tfhd", 0, 0x020000); /* offsets count from the moof */
    u32(b, id);
    end(b, tfhd);
    const size_t tfdt = full(b, "tfdt", 1, 0);
    u64(b, time);
    end(b, tfdt);
    *trun = full(b, "trun", 0, flags);
    u32(b, (uint32_t)n);
    const size_t offset = b->len;
    u32(b, 0);
    return offset;
}

/* What is held goes to the card as one fragment: the video's data, then the telemetry's, then the audio's */
static int fragment(fpvos_srec *r)
{
    const size_t n = r->n_samples - r->frag_first, nm = r->n_meta - r->meta_first;
    const size_t na = (size_t)(r->n_asamples - r->audio_first);
    if (!n && !nm && !na) return 0;
    if (chunk_room(&r->chunks, r->n_chunks, &r->cap_chunks) != 0 ||
        chunk_room(&r->mchunks, r->n_mchunks, &r->cap_mchunks) != 0 ||
        chunk_room(&r->achunks, r->n_achunks, &r->cap_achunks) != 0)
        return -1;

    buf b = { 0 };
    const size_t moof = box(&b, "moof");
    const size_t mfhd = full(&b, "mfhd", 0, 0);
    u32(&b, ++r->fragments);
    end(&b, mfhd);
    size_t traf, trun, offset = 0, moffset = 0, aoffset = 0;
    if (n) {
        uint64_t time = r->decode_time;
        for (size_t i = r->frag_first; i < r->n_samples; i++) time -= r->samples[i].dur;
        offset = traf_start(&b, 1, time, 0x000701, n, &traf, &trun); /* duration, size and flags of each */
        for (size_t i = r->frag_first; i < r->n_samples; i++)
            u32(&b, r->samples[i].dur), u32(&b, r->samples[i].size), u32(&b, r->samples[i].key ? 0x02000000u : 0x01010000u);
        end(&b, trun);
        end(&b, traf);
    }
    if (nm) { /* the next fragment states its own time, so the last one here need not know how long it lasts */
        moffset = traf_start(&b, 2, r->meta[r->meta_first].at, 0x000301, nm, &traf, &trun);
        for (size_t i = r->meta_first; i < r->n_meta; i++)
            u32(&b, i + 1u < r->n_meta ? (uint32_t)(r->meta[i + 1u].at - r->meta[i].at) : 1u), u32(&b, r->meta[i].size);
        end(&b, trun);
        end(&b, traf);
    }
    if (na) {
        traf = box(&b, "traf");
        const size_t tfhd = full(&b, "tfhd", 0, 0x020018); /* base-is-moof, default duration=1, default size=2 */
        u32(&b, 3u), u32(&b, 1u), u32(&b, 2u);
        end(&b, tfhd);
        const size_t tfdt = full(&b, "tfdt", 1, 0);
        u64(&b, r->audio_first);
        end(&b, tfdt);
        trun = full(&b, "trun", 0, 0x000001);              /* data-offset only */
        u32(&b, (uint32_t)na);
        aoffset = b.len;
        u32(&b, 0);
        end(&b, trun);
        end(&b, traf);
    }
    end(&b, moof);
    const size_t first = b.len - moof + 8u;
    if (n) set32(&b, offset, (uint32_t)first);
    if (nm) set32(&b, moffset, (uint32_t)(first + r->frag.len));
    if (na) set32(&b, aoffset, (uint32_t)(first + r->frag.len + r->mfrag.len));
    u32(&b, (uint32_t)(r->frag.len + r->mfrag.len + r->afrag.len + 8u));
    put(&b, "mdat", 4);

    const uint64_t data = r->pos + b.len;
    const int bad = b.bad || r->frag.bad || r->mfrag.bad || r->afrag.bad || write_all(r, b.p, b.len) != 0 ||
                    write_all(r, r->frag.p, r->frag.len) != 0 || write_all(r, r->mfrag.p, r->mfrag.len) != 0 ||
                    write_all(r, r->afrag.p, r->afrag.len) != 0;
    free(b.p);
    if (bad) return -1;
    (void)fdatasync(r->fd);
    if (n) r->chunks[r->n_chunks++] = (chunk){ data, (uint32_t)n };
    if (nm) r->mchunks[r->n_mchunks++] = (chunk){ data + r->frag.len, (uint32_t)nm };
    if (na) r->achunks[r->n_achunks++] = (chunk){ data + r->frag.len + r->mfrag.len, (uint32_t)na };
    r->frag_first = r->n_samples;
    r->meta_first = r->n_meta;
    r->audio_first = r->n_asamples;
    r->frag.len = 0;
    r->mfrag.len = 0;
    r->afrag.len = 0;
    r->frag_ticks = 0;
    return 0;
}

/* The fragmented file becomes an ordinary one. It stays a playable fragmented file if this cannot be done. */
static void file_close(fpvos_srec *r)
{
    if (r->fd < 0) return;
    if (r->audio_session && !r->audio_aligned && r->audio_have_pts0 && r->n_apre) {
        audio_push_pcm(r, r->apre, r->n_apre);
        r->n_apre = 0u;
        r->audio_aligned = 1;
    }
    if (r->decode_time) meta_take(r, UINT64_MAX, r->decode_time - 1u);
    if (fragment(r) == 0 && r->n_chunks) {
        buf b = { 0 };
        const uint64_t index = r->pos;
        moov(&b, r, 1);
        if (!b.bad && write_all(r, b.p, b.len) == 0 && fdatasync(r->fd) == 0) {
            const uint64_t size = index - r->hole;
            uint8_t h[16] = { 0, 0, 0, 1, 'm', 'd', 'a', 't' };
            for (int i = 0; i < 8; i++) h[8 + i] = (uint8_t)(size >> (56 - 8 * i));
            if (pwrite(r->fd, h, sizeof h, (off_t)r->hole) != (ssize_t)sizeof h) printf("join: record: left fragmented\n");
            (void)fdatasync(r->fd);
        }
        free(b.p);
    }
    (void)close(r->fd);
    r->fd = -1;
    printf("join: record: closed %s, %zu pictures, %u.%u s%s\n", r->name, r->n_samples,
           (unsigned)(r->decode_time / TIMESCALE), (unsigned)(r->decode_time % TIMESCALE / (TIMESCALE / 10u)),
           r->n_asamples ? " (with audio)" : "");
    if (!r->n_chunks) (void)unlink(r->name); /* not one picture in it */
    if (r->audio_session) {
        r->audio_aligned = r->audio_have_pts0 = r->audio_have_vid0 = 0;
        r->audio_stream_pts0_ms = -1;
        r->audio_emitted_since_pts0 = 0u;
        r->audio_vid0_mono_us = r->audio_pre0_mono_us = 0u;
        r->n_apre = 0u;
    }
}

/* The picture's NAL units with lengths, without the parameter sets, which are in the index */
static uint32_t add_nals(buf *b, const uint8_t *p, size_t len)
{
    const size_t from = b->len;
    size_t at = 0, n;
    const uint8_t *nal;
    while ((n = next_nal(p, len, &at, &nal)) != 0) {
        const int type = nal[0] >> 1 & 0x3f;
        if (type >= 32 && type <= 34) continue;
        u32(b, (uint32_t)n);
        put(b, nal, n);
    }
    return (uint32_t)(b->len - from);
}

/* The picture before this one lasted until now */
static void last_lasted(fpvos_srec *r, uint64_t ticks)
{
    if (!r->n_samples || r->frag_first == r->n_samples) return; /* on the card already */
    sample *s = &r->samples[r->n_samples - 1u];
    const uint64_t d = ticks - r->last_ticks;
    if (ticks <= r->last_ticks || d > 2u * TIMESCALE) return; /* a clock that jumped: keep the guess */
    r->decode_time += d - s->dur;
    r->frag_ticks += d - s->dur;
    s->dur = (uint32_t)d;
}

/* -1: the recording cannot go on */
static int picture(fpvos_srec *r, const au *a)
{
    const uint64_t ticks = a->time_us * 9u / 100u;
    params set;
    const int whole = a->key && take_params(a->data, a->len, &set);
    if (whole && (r->fd < 0 || memcmp(&set, &r->set, sizeof set) || r->pos >= r->max_bytes)) {
        file_close(r);
        r->set = set;
        if (parse_sps(set.nal[1], set.len[1], &r->info) != 0) return 0; /* the next keyframe may do */
        if (file_open(r) != 0) return -1;
    }
    if (r->fd < 0) return 0;
    if (r->audio_session && !r->audio_have_vid0) {
        r->audio_have_vid0 = 1;
        r->audio_vid0_us = a->time_us;
        r->audio_vid0_mono_us = a->mono_us;
        audio_align(r, 0);
    }
    last_lasted(r, ticks);
    if (r->frag_ticks >= FRAG_TICKS || r->frag.len >= FRAG_BYTES) {
        if (fragment(r) != 0 || !room(r)) return -1;
    }
    if (r->n_samples == r->cap_samples) {
        const size_t cap = r->cap_samples ? r->cap_samples * 2u : 8192u;
        sample *s = realloc(r->samples, cap * sizeof *s);
        if (!s) return -1;
        r->samples = s, r->cap_samples = cap;
    }
    const uint32_t size = add_nals(&r->frag, a->data, a->len);
    if (!size) return 0;
    const uint32_t guess = r->n_samples ? r->samples[r->n_samples - 1u].dur : NOMINAL;
    r->samples[r->n_samples++] = (sample){ size, guess, (uint8_t)(a->key != 0) };
    r->pic_ticks = r->decode_time, r->pic_mono = a->mono_us;
    r->decode_time += guess;
    r->frag_ticks += guess;
    r->last_ticks = ticks;
    meta_take(r, r->pic_ticks, UINT64_MAX);
    return r->frag.bad ? -1 : 0;
}

/* -1: the recording cannot go on */
static int item(fpvos_srec *r, const au *a)
{
    if (a->kind == MSP) msp_add(r, (unsigned)a->key, a->data, a->len, a->mono_us);
    else if (a->kind == READINGS) readings_changed(r, a->data, a->mono_us);
    else if (a->kind == AUDIO) audio_packet(r, a);
    else return picture(r, a);
    return 0;
}

/* ---- the thread ---- */

static au *take(fpvos_srec *r)
{
    au *a = r->head;
    if (a) {
        r->head = a->next;
        if (!r->head) r->tail = NULL;
        r->queued -= a->len;
        if (a->kind == AUDIO && r->audio_queued) r->audio_queued--;
    }
    return a;
}

static void refuse(fpvos_srec *r, const char *why)
{
    printf("join: record: stopped: %s\n", why);
    /* fpvOS has these two words for it (dvr/writer.cpp) */
    __atomic_store_n(&r->failure, strstr(why, "full") ? "CARD FULL" : "CARD ERROR", __ATOMIC_RELEASE);
    (void)unlink(r->request);
    __atomic_store_n(&r->on, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&r->audio_on, 0, __ATOMIC_RELEASE);
    r->audio_session = 0;
    file_close(r);
}

static void *writer(void *arg)
{
    fpvos_srec *r = arg;
    uint64_t looked = 0, got = 0;
    pthread_setname_np(pthread_self(), "fpvos_record");
    for (;;) {
        pthread_mutex_lock(&r->mu);
        if (!r->head && !r->quit) {
            struct timespec t;
            clock_gettime(CLOCK_REALTIME, &t);
            t.tv_nsec += POLL_US * 1000l;
            if (t.tv_nsec >= 1000000000l) t.tv_sec++, t.tv_nsec -= 1000000000l;
            (void)pthread_cond_timedwait(&r->cv, &r->mu, &t);
        }
        au *a = take(r);
        const int quit = r->quit;
        const uint32_t dropped = r->dropped;
        r->dropped = 0;
        pthread_mutex_unlock(&r->mu);

        const uint64_t now = now_us();
        if (dropped) printf("join: record: the card is too slow, %u pictures left out\n", dropped);
        if (!quit && now - looked >= POLL_US) {
            looked = now;
            const int want = !__atomic_load_n(&r->suppressed, __ATOMIC_ACQUIRE) && access(r->request, F_OK) == 0, on = __atomic_load_n(&r->on, __ATOMIC_ACQUIRE);
            if (want && !on) {
                if (!card_there(r->mount)) refuse(r, "no SD card");
                else if (make_dirs(r->dir), !room(r)) refuse(r, "the SD card is full");
                else {
                    got = now;
                    r->audio_session = __atomic_load_n(&r->audio_want, __ATOMIC_ACQUIRE);
                    audio_reset_session(r);
                    __atomic_store_n(&r->audio_on, r->audio_session, __ATOMIC_RELEASE);
                    __atomic_store_n(&r->on, 1, __ATOMIC_RELEASE);
                }
            } else if (!want && on) {
                __atomic_store_n(&r->on, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&r->audio_on, 0, __ATOMIC_RELEASE);
                for (;;) { /* what came before the stop */
                    if (a) { (void)item(r, a); free(a); }
                    pthread_mutex_lock(&r->mu);
                    a = take(r);
                    pthread_mutex_unlock(&r->mu);
                    if (!a) break;
                }
                file_close(r);
                if (r->audio_session) {
                    printf("join: record: audio port2=%llu port3=%llu fmt3=%llu other=%llu gap_ms=%llu\n",
                           (unsigned long long)r->audio_port_pkts[2], (unsigned long long)r->audio_port_pkts[3],
                           (unsigned long long)r->audio_fmt3, (unsigned long long)r->audio_fmt_other,
                           (unsigned long long)r->audio_gap_ms);
                    r->audio_session = 0;
                }
            }
            /* SCREEN mode (.MOV) audio capture lifecycle */
            const int swant = __atomic_load_n(&r->screen_want, __ATOMIC_ACQUIRE);
            if (swant && !r->screen_active && !__atomic_load_n(&r->on, __ATOMIC_ACQUIRE) &&
                __atomic_load_n(&r->audio_want, __ATOMIC_ACQUIRE)) {
                r->screen_pending = 0;
                screen_newest_mov(TG_RECORD_DCIM, r->screen_after);
                audio_reset_session(r);
                r->screen_pcm.len = 0; r->screen_pcm.bad = 0;
                r->screen_got_audio = 0;
                /* Compensate for UI/writer polling lag using the `recording` flag file's mtime + DJI's first-frame offset. */
                uint64_t t0 = now;
                const char *slash = strrchr(r->request, '/');
                if (slash) {
                    char rflag[360];
                    struct stat rst;
                    struct timespec rt;
                    snprintf(rflag, sizeof rflag, "%.*s/recording", (int)(slash - r->request), r->request);
                    if (stat(rflag, &rst) == 0 && clock_gettime(CLOCK_REALTIME, &rt) == 0) {
                        const int64_t age_us = ((int64_t)rt.tv_sec - (int64_t)rst.st_mtim.tv_sec) * 1000000
                                             + ((int64_t)rt.tv_nsec - (int64_t)rst.st_mtim.tv_nsec) / 1000;
                        if (age_us > 0 && age_us < 2000000) t0 = now - (uint64_t)age_us;
                    }
                }
#ifdef TG_RECORD_FIRST_MS
                t0 += (uint64_t)TG_RECORD_FIRST_MS * 1000u;
#endif
                r->screen_t0_us = t0;
                r->screen_active = 1;
                __atomic_store_n(&r->audio_on, 1, __ATOMIC_RELEASE);
                printf("join: record: screen audio capture started (after %s)\n",
                       r->screen_after[0] ? r->screen_after : "none");
            } else if (!swant && r->screen_active) {
                r->screen_active = 0;
                if (!__atomic_load_n(&r->on, __ATOMIC_ACQUIRE))
                    __atomic_store_n(&r->audio_on, 0, __ATOMIC_RELEASE);
                for (;;) {
                    if (a) { if (a->kind == AUDIO) audio_packet(r, a); free(a); }
                    pthread_mutex_lock(&r->mu);
                    a = take(r);
                    pthread_mutex_unlock(&r->mu);
                    if (!a) break;
                }
                if (r->screen_pcm.len >= 2u && !r->screen_pcm.bad) {
                    const uint64_t ns = r->screen_pcm.len / 2u;
                    r->screen_pending = 1;
                    r->screen_stop_us = now;
                    r->screen_cand[0] = 0;
                    printf("join: record: screen audio captured %u.%u s (port2=%llu port3=%llu), waiting for .MOV\n",
                           (unsigned)(ns / AUDIO_RATE), (unsigned)((ns % AUDIO_RATE) * 10u / AUDIO_RATE),
                           (unsigned long long)r->audio_port_pkts[2], (unsigned long long)r->audio_port_pkts[3]);
                } else {
                    printf("join: record: screen audio stopped (no audio packets received)\n");
                }
            }
            screen_mux_poll(r, now);
        }
        if (a) {
            if (a->kind == PICTURE) got = now;
            if (a->kind == AUDIO && r->screen_active) audio_packet(r, a);
            else if (__atomic_load_n(&r->on, __ATOMIC_ACQUIRE) && item(r, a) != 0)
                refuse(r, "cannot write to the SD card");
            free(a);
        } else if (quit) {
            break;
        } else if (r->fd >= 0 && now - got >= IDLE_US && fragment(r) != 0) {
            refuse(r, "cannot write to the SD card");
        }
        __atomic_store_n(&r->waiting, __atomic_load_n(&r->on, __ATOMIC_ACQUIRE) && (r->fd < 0 || r->pos >= r->max_bytes),
                         __ATOMIC_RELEASE);
    }
    file_close(r);
    return NULL;
}

fpvos_srec *fpvos_srec_new(const char *request, const char *dir, const char *mount, uint64_t max_bytes)
{
    fpvos_srec *r = calloc(1, sizeof *r);
    if (!r) return NULL;
    snprintf(r->request, sizeof r->request, "%s", request);
    snprintf(r->dir, sizeof r->dir, "%s", dir);
    snprintf(r->mount, sizeof r->mount, "%s", mount ? mount : "");
    r->max_bytes = max_bytes;
    r->fd = -1;
    pthread_mutex_init(&r->mu, NULL);
    pthread_cond_init(&r->cv, NULL);
    if (pthread_create(&r->thread, NULL, writer, r) != 0) {
        pthread_mutex_destroy(&r->mu);
        pthread_cond_destroy(&r->cv);
        free(r);
        return NULL;
    }
    return r;
}

static void queue(fpvos_srec *r, int kind, const void *data, size_t len, int keyframe, uint64_t time_us)
{
    if (!r) return;
    if (kind == AUDIO ? !__atomic_load_n(&r->audio_on, __ATOMIC_ACQUIRE) : !__atomic_load_n(&r->on, __ATOMIC_ACQUIRE)) return;
    au *a = malloc(sizeof *a + len);
    pthread_mutex_lock(&r->mu);
    if (!a || r->queued + len > QUEUE_BYTES || (kind == AUDIO && r->audio_queued >= AUDIO_Q_MAX)) {
        if (kind == PICTURE) r->dropped++;
        if (kind == AUDIO) r->audio_dropped++;
        free(a);
    } else {
        a->next = NULL;
        a->time_us = time_us;
        a->mono_us = now_us();
        a->len = len;
        a->kind = kind;
        a->key = keyframe;
        memcpy(a->data, data, len);
        if (r->tail) r->tail->next = a;
        else r->head = a;
        r->tail = a;
        r->queued += len;
        if (kind == AUDIO) r->audio_queued++;
        pthread_cond_signal(&r->cv);
    }
    pthread_mutex_unlock(&r->mu);
}

void fpvos_srec_au(fpvos_srec *r, const uint8_t *annexb, size_t len, int keyframe, uint64_t time_us)
{
    if (len) queue(r, PICTURE, annexb, len, keyframe, time_us);
}

void fpvos_srec_msp(fpvos_srec *r, uint16_t cmd, const uint8_t *payload, size_t len)
{
    queue(r, MSP, payload, len, cmd, 0);
}

void fpvos_srec_readings(fpvos_srec *r, const fpvos_ui_hud_data *d, const fpvos_srec_more *more)
{
    const readings now = { *d, *more };
    queue(r, READINGS, &now, sizeof now, 0, 0);
}

void fpvos_srec_set_audio(fpvos_srec *r, int on)
{
    if (!r) return;
    __atomic_store_n(&r->audio_want, on ? 1 : 0, __ATOMIC_RELEASE);
}

void fpvos_srec_set_suppressed(fpvos_srec *r, int on)
{
    if (!r) return;
    __atomic_store_n(&r->suppressed, on ? 1 : 0, __ATOMIC_RELEASE);
}

void fpvos_srec_audio(fpvos_srec *r, const uint8_t *data, size_t len, int port)
{
    if (!r || !data || len < 8u || data[1] != 0x10u) return;
    if (!__atomic_load_n(&r->audio_on, __ATOMIC_ACQUIRE)) return;
    const uint32_t pts_ms = (uint32_t)data[4] | ((uint32_t)data[5] << 8)
                          | ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
    const int tag = ((port & 0xff) << 16) | ((int)(data[3] & 0x3fu) << 8) | (int)data[2];
    queue(r, AUDIO, data + 8u, len - 8u, tag, pts_ms);
}

int fpvos_srec_wants_audio(fpvos_srec *r) { return r && __atomic_load_n(&r->audio_on, __ATOMIC_ACQUIRE); }

void fpvos_srec_screen_rec(fpvos_srec *r, int on)
{
    if (!r) return;
    __atomic_store_n(&r->screen_want, on ? 1 : 0, __ATOMIC_RELEASE);
}

int fpvos_srec_wants_key(fpvos_srec *r) { return r && __atomic_load_n(&r->waiting, __ATOMIC_ACQUIRE); }

const char *fpvos_srec_take_failure(fpvos_srec *r) { return r ? __atomic_exchange_n(&r->failure, NULL, __ATOMIC_ACQ_REL) : NULL; }

int fpvos_srec_active(fpvos_srec *r) { return r && __atomic_load_n(&r->on, __ATOMIC_ACQUIRE); }

void fpvos_srec_free(fpvos_srec *r)
{
    if (!r) return;
    pthread_mutex_lock(&r->mu);
    r->quit = 1;
    pthread_cond_signal(&r->cv);
    pthread_mutex_unlock(&r->mu);
    pthread_join(r->thread, NULL);
    for (au *a; (a = take(r)) != NULL; ) free(a);
    pthread_mutex_destroy(&r->mu);
    pthread_cond_destroy(&r->cv);
    free(r->frag.p);
    free(r->samples);
    free(r->chunks);
    free(r->mfrag.p);
    free(r->msp.p);
    free(r->meta);
    free(r->mchunks);
    free(r->apre);
    free(r->afrag.p);
    free(r->achunks);
    free(r->screen_pcm.p);
    free(r);
}
