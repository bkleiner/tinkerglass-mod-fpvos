/*
 * fpvos_video_fixes_test.c — Host unit tests for the four fpvOS video fixes:
 *   1. Burst energy onset timing (preamble + 3 header symbols) in 5 MHz and 2.5 MHz modes.
 *   2. Video (non-0x58) routing to on_au, FE A5 routing to OSD/telemetry, 0x58 MAC routing,
 *      wide/base FE A5 layout apply, and resend duplicate suppression.
 *   3. Multi-rate wide layout loading (wifi3/wifi5/wifi6) and per-burst rate selection
 *      using synthetic layouts (no private assets).
 *   4. Bind (60 s / early video exit) and rejoin (full pass + 2.5 s + 8 s / 15 s) policy.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_osd.h"
#include "ar8030_phy.h"
#include "ar8030_stream.h"
#include "fpvos_join_policy.h"
#include "fpvos_rx.h"
#include "open8030_mac.h"

#define TEST_PI 3.14159265358979323846

static void wr_u16_le(FILE *f, uint16_t v) {
    uint8_t b[2] = { (uint8_t)(v & 0xffu), (uint8_t)(v >> 8) };
    assert(fwrite(b, 1, 2, f) == 2);
}

/* Write a synthetic AR8030W2 layout file (no private assets). */
static void write_synth_wide_layout(const char *path, int mcs, int bits_per_tone,
                                    int payload_bytes, uint32_t hdr_pattern) {
    uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    uint16_t tones[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    ar8030_gen_pilots_5m(pilots, signs, tones);

    const uint16_t hdr_cnt = 32u;
    FILE *f = fopen(path, "wb");
    assert(f != NULL);
    assert(fwrite("AR8030W2", 1, 8, f) == 8);
    wr_u16_le(f, (uint16_t)mcs);
    wr_u16_le(f, (uint16_t)bits_per_tone);
    wr_u16_le(f, (uint16_t)payload_bytes);

    for (size_t i = 0; i < AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES; i++)
        wr_u16_le(f, tones[i]);
    for (size_t i = 0; i < AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS; i++)
        wr_u16_le(f, pilots[i]);
    assert(fwrite(signs, 1, sizeof signs, f) == sizeof signs);

    /* 32 distinct BPSK marks spread across header symbols 1..2 (indices 0..863). */
    wr_u16_le(f, hdr_cnt);
    for (uint16_t i = 0; i < hdr_cnt; i++) {
        uint16_t at = (uint16_t)(16u + i * 25u);
        uint8_t bit = (uint8_t)((hdr_pattern >> i) & 1u);
        wr_u16_le(f, at);
        assert(fwrite(&bit, 1, 1, f) == 1);
    }

    size_t nbits = (size_t)payload_bytes * 8u;
    size_t cap_bits = (size_t)12u * AR8030_WIDE_DATA_TONES * (size_t)bits_per_tone;
    assert(nbits <= cap_bits);
    for (size_t i = 0; i < nbits; i++)
        wr_u16_le(f, (uint16_t)i);
    for (int blk = 0; blk < 2; blk++) {
        uint32_t scr = 0x9e3779b9u ^ ((uint32_t)mcs << 16) ^ ((uint32_t)blk << 8);
        for (size_t i = 0; i < nbits; i++) {
            scr = scr * 1664525u + 1013904223u;
            uint8_t inv = (uint8_t)((scr >> 24) & 1u);
            assert(fwrite(&inv, 1, 1, f) == 1);
        }
    }
    fclose(f);
}

/* Pack a payload into block_bits matching ar8030_wide_layout_apply(). */
static void encode_wide_block_bits(const ar8030_wide_layout *l, int blk,
                                   const uint8_t *pay, size_t pay_len,
                                   uint8_t *block_bits, size_t bbytes) {
    /* Fill non-payload (parity) bit positions with pseudo-random white bits to keep OFDM PAPR normal. */
    uint32_t rng = 0x517cc1b7u ^ ((uint32_t)blk << 12) ^ (uint32_t)l->mcs;
    for (size_t i = 0; i < bbytes; i++) {
        rng = rng * 1664525u + 1013904223u;
        block_bits[i] = (uint8_t)(rng >> 24);
    }
    size_t nbits = (size_t)l->payload_bytes * 8u;
    for (size_t i = 0; i < nbits; i++) {
        size_t bi = i >> 3;
        uint8_t b = 0u;
        if (pay && bi < pay_len)
            b = (uint8_t)((pay[bi] >> (7u - (i & 7u))) & 1u);
        b ^= l->bit_inv[blk][i];
        uint16_t pos = l->bit_at[i];
        uint8_t mask = (uint8_t)(0x80u >> (pos & 7u));
        if (b) block_bits[pos >> 3] |= mask;
        else   block_bits[pos >> 3] &= (uint8_t)~mask;
    }
}

/* Synthesize one complete downlink burst (1010-sample preamble + 27 OFDM symbols)
 * at 15.36 MS/s ci16. Returns number of 15.36 MS/s samples written. */
static size_t synth_dl_burst_15m(int mode_2m5,
                                 const ar8030_wide_layout *lay,
                                 const uint8_t *pay0, size_t len0,
                                 const uint8_t *pay1, size_t len1,
                                 int flip_hdr_marks,
                                 float global_sign,
                                 ar8030_ci16 *out_15m, size_t out_cap) {
    uint16_t u_pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t   u_signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    uint16_t u_tones[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    ar8030_gen_pilots_5m(u_pilots, u_signs, u_tones);

    const uint16_t *pilots = lay ? lay->pilots : u_pilots;
    const int8_t   *signs  = lay ? lay->signs  : u_signs;
    const uint16_t *tones  = lay ? lay->tones  : u_tones;
    int bits_per_tone      = lay ? lay->bits_per_tone : 2;

    size_t bbits_len = (size_t)12u * AR8030_WIDE_DATA_TONES * (size_t)bits_per_tone;
    size_t bbytes = (bbits_len + 7u) / 8u;
    uint8_t *bb[2] = { calloc(bbytes, 1u), calloc(bbytes, 1u) };
    assert(bb[0] && bb[1]);
    if (lay) {
        encode_wide_block_bits(lay, 0, pay0, len0, bb[0], bbytes);
        encode_wide_block_bits(lay, 1, pay1, len1, bb[1], bbytes);
    } else {
        uint32_t rng = 0x12345678u;
        for (int h = 0; h < 2; h++) {
            for (size_t i = 0; i < bbytes; i++) {
                rng = rng * 1664525u + 1013904223u;
                bb[h][i] = (uint8_t)(rng >> 24);
            }
        }
    }

    const size_t n_bb = (size_t)AR8030_DL_PREAMBLE_5M +
                        (size_t)AR8030_DL_SYMBOLS * (size_t)AR8030_SYM_5M;
    ar8030_cf *bb_sig = calloc(n_bb, sizeof(ar8030_cf));
    assert(bb_sig != NULL);

    /* Non-periodic unit-power preamble of length AR8030_DL_PREAMBLE_5M (1010 samples).
     * Chirp-like phase ensures zero spurious 512-sample CP correlation peaks. */
    const float pre_amp = 0.045f;
    for (size_t n = 0; n < AR8030_DL_PREAMBLE_5M; n++) {
        double ph = TEST_PI * 0.37 * (double)n * (double)n / (double)AR8030_DL_PREAMBLE_5M;
        bb_sig[n].re = pre_amp * (float)cos(ph);
        bb_sig[n].im = pre_amp * (float)sin(ph);
    }

    /* Header symbols 1..2 BPSK array (indices 0..863), pseudo-random white for low PAPR */
    float hdr_bpsk[2 * AR8030_TONES_5M];
    uint32_t hrng = 0x243f6a88u;
    for (size_t i = 0; i < 2 * AR8030_TONES_5M; i++) {
        hrng = hrng * 1664525u + 1013904223u;
        hdr_bpsk[i] = ((hrng >> 24) & 1u) ? 1.0f : -1.0f;
    }
    if (lay) {
        for (size_t k = 0; k < lay->header_count; k++) {
            uint16_t at = lay->header[k].at;
            if (at < 2 * AR8030_TONES_5M) {
                float v = lay->header[k].bit ? 1.0f : -1.0f;
                if ((int)k < flip_hdr_marks) v = -v;
                hdr_bpsk[at] = v;
            }
        }
    }

    /* Build 27 OFDM symbols in W2 coordinates */
    const float qpsk_v = (float)(1.0 / sqrt(2.0));
    const float qam16_in = (float)(1.0 / sqrt(10.0));
    const float qam16_out = (float)(3.0 / sqrt(10.0));
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
        ar8030_cf X[AR8030_FFT_5M];
        memset(X, 0, sizeof X);
        if (s == 0) {
            uint32_t s0rng = 0x85a308d3u;
            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                int bin = (ar8030_tone_5m(i) + (int)AR8030_FFT_5M) & 511;
                s0rng = s0rng * 1664525u + 1013904223u;
                X[bin].re = global_sign * (((s0rng >> 24) & 1u) ? 1.0f : -1.0f);
                X[bin].im = 0.0f;
            }
        } else if (s == 1 || s == 2) {
            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                int bin = (ar8030_tone_5m(i) + (int)AR8030_FFT_5M) & 511;
                X[bin].re = global_sign * hdr_bpsk[(s - 1) * (int)AR8030_TONES_5M + i];
                X[bin].im = 0.0f;
            }
        } else {
            int ds = s - (int)AR8030_DL_HDR_SYMBOLS;
            int h = ds / 12;
            int ds_in_h = ds % 12;
            for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
                uint16_t ti = pilots[ds * AR8030_WIDE_PILOTS + j];
                int bin = (ar8030_tone_5m((int)ti) + (int)AR8030_FFT_5M) & 511;
                X[bin].re = global_sign * (float)signs[ds * AR8030_WIDE_PILOTS + j];
                X[bin].im = 0.0f;
            }
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                uint16_t ti = tones[ds * AR8030_WIDE_DATA_TONES + j];
                int bin = (ar8030_tone_5m((int)ti) + (int)AR8030_FFT_5M) & 511;
                size_t nb = ((size_t)ds_in_h * AR8030_WIDE_DATA_TONES + (size_t)j) * (size_t)bits_per_tone;
                float re, im;
                if (bits_per_tone == 2) {
                    int b0 = (bb[h][nb >> 3] >> (7u - (nb & 7u))) & 1; nb++;
                    int b1 = (bb[h][nb >> 3] >> (7u - (nb & 7u))) & 1;
                    re = b0 ? qpsk_v : -qpsk_v;
                    im = b1 ? qpsk_v : -qpsk_v;
                } else {
                    int b0 = (bb[h][nb >> 3] >> (7u - (nb & 7u))) & 1; nb++;
                    int b1 = (bb[h][nb >> 3] >> (7u - (nb & 7u))) & 1; nb++;
                    int b2 = (bb[h][nb >> 3] >> (7u - (nb & 7u))) & 1; nb++;
                    int b3 = (bb[h][nb >> 3] >> (7u - (nb & 7u))) & 1;
                    re = (b0 ? 1.0f : -1.0f) * (b1 ? qam16_in : qam16_out);
                    im = (b2 ? 1.0f : -1.0f) * (b3 ? qam16_in : qam16_out);
                }
                X[bin].re = global_sign * re;
                X[bin].im = global_sign * im;
            }
        }
        ar8030_ifft(X, (int)AR8030_FFT_5M);
        ar8030_cf *dst = bb_sig + AR8030_DL_PREAMBLE_5M + (size_t)s * AR8030_SYM_5M;
        memcpy(dst, X + (AR8030_FFT_5M - AR8030_CP_5M), AR8030_CP_5M * sizeof(ar8030_cf));
        memcpy(dst + AR8030_CP_5M, X, AR8030_FFT_5M * sizeof(ar8030_cf));
    }

    /* Upsample to 15.36 MS/s and shift by -RX_OFFSET so fpvos_rx's NCO brings it to baseband. */
    ar8030_resampler up;
    assert(ar8030_resampler_init(&up, mode_2m5 ? 192 : 96, 35, 16) == 0);
    size_t got = ar8030_resample_cf_to_ci16(&up, bb_sig, n_bb, out_15m, out_cap, 24000.0f);
    ar8030_resampler_free(&up);
    ar8030_nco_shift_ci16(out_15m, got, mode_2m5 ? -240000.0 : -480062.5, 15.36e6);

    free(bb_sig);
    free(bb[0]);
    free(bb[1]);
    return got;
}

/* Stream a 15.36 MS/s timeline buffer into fpvos_rx in 1 ms (15,360-sample) FIQ1 slots.
 * Remember L1C stamps bb28 at the END of each 1 ms DMA slot, so slot s covers [s, s+1) ms
 * and gets bb28 = (s + 1) * 122880 ticks. */
static void push_timeline_to_rx(fpvos_rx *rx, const ar8030_ci16 *iq, size_t n_samples,
                                uint32_t *seq_io, uint32_t *slot_idx_io) {
    uint8_t slot[S2_FIQ_SLOT_BYTES];
    size_t nslots = n_samples / 15360u;
    for (size_t s = 0; s < nslots; s++) {
        (*slot_idx_io)++;
        uint32_t bb = ar8030_ticks_to_bb28((int64_t)(*slot_idx_io) * 122880);
        fpvos_rx_pack_slot(slot, (*seq_io)++, bb, 0u, iq + s * 15360u);
        assert(fpvos_rx_push_slot(rx, slot) == 0);
    }
}

/* ===================================================================================== *
 * Test 1: Burst energy onset timing (5 MHz and 2.5 MHz modes, within 10 us)
 * ===================================================================================== */
typedef struct {
    int     count;
    double  onset_us[8];
    int     mcs[8];
} burst_capture;

static void cap_on_burst(const fpvos_rx_burst_info *info, void *ctx) {
    burst_capture *c = (burst_capture *)ctx;
    if (c->count < 8) {
        c->onset_us[c->count] = (double)info->onset_tick64 / AR8030_S2_TICKS_PER_US;
        c->mcs[c->count] = info->mcs;
        c->count++;
    }
}

static void test_burst_energy_onset_mode(int mode_2m5) {
    const double onset_true_us = mode_2m5 ? 4350.0 : 3275.0;
    const size_t onset_samp = (size_t)llround(onset_true_us * 15.36);
    const size_t burst_cap = mode_2m5 ? 100000u : 55000u;
    const size_t total_slots = mode_2m5 ? 14u : 9u;
    const size_t total_samp = total_slots * 15360u;

    ar8030_ci16 *burst = calloc(burst_cap, sizeof(ar8030_ci16));
    ar8030_ci16 *tl = calloc(total_samp, sizeof(ar8030_ci16));
    assert(burst && tl);

    size_t blen = synth_dl_burst_15m(mode_2m5, NULL, NULL, 0, NULL, 0, 0, 1.0f, burst, burst_cap);
    assert(blen > 20000u && onset_samp + blen + 15360u <= total_samp);
    memcpy(tl + onset_samp, burst, blen * sizeof(ar8030_ci16));

    burst_capture cap;
    memset(&cap, 0, sizeof cap);
    fpvos_rx_config cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.mode_2m5 = mode_2m5;
    cfg.on_burst = cap_on_burst;
    cfg.cb_ctx = &cap;

    fpvos_rx *rx = fpvos_rx_create(&cfg);
    assert(rx != NULL);
    uint32_t seq = 1u, slot_idx = 0u;
    push_timeline_to_rx(rx, tl, total_samp, &seq, &slot_idx);
    fpvos_rx_flush(rx);

    assert(cap.count == 1);
    double err_us = fabs(cap.onset_us[0] - onset_true_us);
    printf("fpvos_video_fixes_test: onset (%s) reported=%.2f us true=%.2f us err=%.2f us\n",
           mode_2m5 ? "2.5 MHz" : "5 MHz", cap.onset_us[0], onset_true_us, err_us);
    assert(err_us < 10.0);

    fpvos_rx_destroy(rx);
    free(burst);
    free(tl);
}

/* ===================================================================================== *
 * Test 2: Video (non-0x58) -> on_au, FE A5 -> OSD/telemetry, 0x58 -> MAC, dedup
 * ===================================================================================== */
static size_t build_h265_record(uint8_t *dst, uint16_t pic, const uint8_t *pay, size_t pay_len) {
    dst[0] = 0x00; dst[1] = 0x00; dst[2] = 0x01;
    uint8_t *h = dst + 3;
    memset(h, 0, 48);
    h[0] = 0x80;
    uint32_t pl = (uint32_t)pay_len;
    h[4] = (uint8_t)(pl & 0xffu);
    h[5] = (uint8_t)((pl >> 8) & 0xffu);
    h[6] = (uint8_t)((pl >> 16) & 0xffu);
    h[7] = (uint8_t)((pl >> 24) & 0xffu);
    h[12] = (uint8_t)(pic & 0xffu);
    h[13] = (uint8_t)(pic >> 8);
    h[31] = 6;
    h[42] = 6;
    h[43] = 2;
    uint32_t x = 0;
    size_t full_words = pay_len & ~(size_t)3u;
    for (size_t i = 0; i < pay_len; i++) {
        unsigned shift = (i < full_words) ? (unsigned)(8u * (i & 3u)) : 0u;
        x ^= (uint32_t)pay[i] << shift;
    }
    h[44] = (uint8_t)(x & 0xffu);
    h[45] = (uint8_t)((x >> 8) & 0xffu);
    h[46] = (uint8_t)((x >> 16) & 0xffu);
    h[47] = (uint8_t)((x >> 24) & 0xffu);
    unsigned sum = 0;
    for (int i = 2; i < 42; i++) sum += h[i];
    h[1] = (uint8_t)(sum & 0xffu);
    memcpy(h + 48, pay, pay_len);
    h[48 + pay_len + 0] = 0xee;
    h[48 + pay_len + 1] = 0x29;
    h[48 + pay_len + 2] = 0x55;
    h[48 + pay_len + 3] = 0x9f;
    return 3u + 48u + pay_len + 4u;
}

static uint8_t msp_crc8(const uint8_t *buf, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            unsigned v2 = (unsigned)crc << 1;
            crc = (uint8_t)((crc & 0x80u) ? (v2 ^ 0xd5u) : v2);
        }
    }
    return crc;
}

typedef struct {
    int    au_count;
    int    au_keys;
    size_t au_bytes;
    int    mac_count;
    int    burst_count;
    int    last_mcs;
} route_capture;

static void route_on_au(const uint8_t *annexb, size_t len, int is_keyframe, void *ctx) {
    route_capture *c = (route_capture *)ctx;
    (void)annexb;
    c->au_count++;
    if (is_keyframe) c->au_keys++;
    c->au_bytes += len;
}

static void route_on_mac(const open8030_mac_packet *pkt, void *ctx) {
    route_capture *c = (route_capture *)ctx;
    (void)pkt;
    c->mac_count++;
}

static void route_on_burst(const fpvos_rx_burst_info *info, void *ctx) {
    route_capture *c = (route_capture *)ctx;
    c->burst_count++;
    c->last_mcs = info->mcs;
}

static void feed_single_burst(fpvos_rx *rx, const ar8030_wide_layout *lay,
                              const uint8_t *p0, size_t l0,
                              const uint8_t *p1, size_t l1,
                              int flip_hdr_marks, float global_sign,
                              uint32_t *seq_io, uint32_t *slot_idx_io) {
    const size_t total_samp = 7u * 15360u;
    const size_t onset_samp = 2u * 15360u;
    ar8030_ci16 *burst = calloc(55000u, sizeof(ar8030_ci16));
    ar8030_ci16 *tl = calloc(total_samp, sizeof(ar8030_ci16));
    assert(burst && tl);
    size_t blen = synth_dl_burst_15m(0, lay, p0, l0, p1, l1, flip_hdr_marks, global_sign, burst, 55000u);
    assert(onset_samp + blen + 15360u <= total_samp);
    memcpy(tl + onset_samp, burst, blen * sizeof(ar8030_ci16));
    push_timeline_to_rx(rx, tl, total_samp, seq_io, slot_idx_io);
    free(burst);
    free(tl);
}

static void test_video_osd_mac_routing_and_dedup(void) {
    char dir[128];
    snprintf(dir, sizeof dir, "/tmp/fpvos_test_route_%ld", (long)getpid());
    (void)rmdir(dir);
    assert(mkdir(dir, 0700) == 0);

    char w3_path[256];
    snprintf(w3_path, sizeof w3_path, "%s/wifi3.layout", dir);
    write_synth_wide_layout(w3_path, 3, 2, 548, 0xA5A53333u);

    ar8030_wide_layout w3;
    assert(ar8030_wide_layout_load(&w3, w3_path) == 0);

    /* Direct check: ar8030_wide_layout_apply() MUST preserve FE A5 blocks (not return 0). */
    uint8_t fea5_air[48];
    memset(fea5_air, 0, sizeof fea5_air);
    fea5_air[0] = 0xfe; fea5_air[1] = 0xa5;
    uint16_t rlen = (uint16_t)(34u << 4);
    fea5_air[4] = (uint8_t)(rlen & 0xffu);
    fea5_air[5] = (uint8_t)(rlen >> 8);
    fea5_air[6] = 5;
    fea5_air[7] = 54;   /* 54 C */
    fea5_air[15] = 100; /* power = 100 */
    fea5_air[35] = 0;   /* normal power */
    fea5_air[36] = 80;  /* 20.0 dBm */

    size_t bbytes = (12u * AR8030_WIDE_DATA_TONES * 2u) / 8u;
    uint8_t *bb = calloc(bbytes, 1u);
    assert(bb != NULL);
    encode_wide_block_bits(&w3, 0, fea5_air, sizeof fea5_air, bb, bbytes);
    uint8_t out_pay[AR8030_WIDE_MAX_PAYLOAD];
    size_t plen = ar8030_wide_layout_apply(&w3, 0, bb, out_pay);
    assert(plen == (size_t)w3.payload_bytes);
    assert(out_pay[0] == 0xfe && out_pay[1] == 0xa5 && out_pay[7] == 54);
    free(bb);

    /* Direct check: ar8030_base_layout_apply() MUST preserve FE A5 blocks even when require_video_checks=1. */
    ar8030_base_layout b_lay;
    memset(&b_lay, 0, sizeof b_lay);
    for (size_t i = 0; i < AR8030_BASE_PAYLOAD * 8u; i++) b_lay.bit_at[i] = (uint16_t)i;
    uint8_t base_bits[AR8030_BASE_BLOCK_BITS / 8u];
    memset(base_bits, 0, sizeof base_bits);
    memcpy(base_bits, fea5_air, sizeof fea5_air);
    uint8_t base_pay[AR8030_BASE_PAYLOAD];
    size_t bplen = ar8030_base_layout_apply(&b_lay, 0, base_bits, 1, base_pay);
    assert(bplen == AR8030_BASE_PAYLOAD);
    assert(base_pay[0] == 0xfe && base_pay[1] == 0xa5 && base_pay[7] == 54);

    /* End-to-end fpvos_rx routing test */
    route_capture cap;
    memset(&cap, 0, sizeof cap);
    fpvos_rx_config cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.assets_dir = dir;
    cfg.on_au = route_on_au;
    cfg.on_mac = route_on_mac;
    cfg.on_burst = route_on_burst;
    cfg.cb_ctx = &cap;

    fpvos_rx *rx = fpvos_rx_create(&cfg);
    assert(rx != NULL);
    uint32_t seq = 1u, slot_idx = 0u;

    /* 1. Non-0x58 video payloads: keyframe record (pic=1) in block 0, P-frame record (pic=2) in block 1,
     *    plus pic=3 in next burst to flush pic=1 and pic=2 out to on_au. */
    uint8_t key_nal[40];
    size_t kp = 0;
    key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 1;
    key_nal[kp++] = (32u << 1); key_nal[kp++] = 1; key_nal[kp++] = 0x0c;
    key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 1;
    key_nal[kp++] = (19u << 1); key_nal[kp++] = 1; key_nal[kp++] = 0x80;
    memset(key_nal + kp, 0xaa, 20); kp += 20;

    uint8_t p_nal[27], p_nal2[27];
    p_nal[0] = 0; p_nal[1] = 0; p_nal[2] = 0; p_nal[3] = 1;
    p_nal[4] = (1u << 1); p_nal[5] = 1; p_nal[6] = 0x80;
    memset(p_nal + 7, 0x55, 20);
    memcpy(p_nal2, p_nal, sizeof p_nal);
    memset(p_nal2 + 7, 0x3c, 20);

    uint8_t rec1[256], rec1_noisy[256], rec2[256], rec3[256];
    size_t l1 = build_h265_record(rec1, 1, key_nal, kp);
    memcpy(rec1_noisy, rec1, l1);
    rec1_noisy[l1 - 6] ^= 0x01u; /* 1-byte noisy resend (<= l1/16 diffs) */
    size_t l2 = build_h265_record(rec2, 2, p_nal, sizeof p_nal);
    size_t l3 = build_h265_record(rec3, 3, p_nal2, sizeof p_nal2);
    assert(rec1[0] != OPEN8030_MAC_MAGIC && rec2[0] != OPEN8030_MAC_MAGIC);

    feed_single_burst(rx, &w3, rec1, l1, rec2, l2, 0, 1.0f, &seq, &slot_idx);
    assert(cap.last_mcs == 3);
    /* Resend the exact same video block and a 1-byte-perturbed resend -> both must be skipped. */
    feed_single_burst(rx, &w3, rec1_noisy, l1, rec2, l2, 0, 1.0f, &seq, &slot_idx);

    /* 2. Send FE A5 air report + FE A5 MSP DisplayPort OSD screen ("OK" at row=1, col=3). */
    uint8_t msp[32];
    size_t mp = 0;
    msp[mp++] = '$'; msp[mp++] = 'X'; msp[mp++] = '>';
    msp[mp++] = 0;
    msp[mp++] = 182; msp[mp++] = 0;
    msp[mp++] = 9; msp[mp++] = 0;
    msp[mp++] = 0x35; msp[mp++] = 0; msp[mp++] = 0;
    msp[mp++] = 6; msp[mp++] = 1; msp[mp++] = 3; msp[mp++] = 0;
    msp[mp++] = 'O'; msp[mp++] = 'K';
    msp[mp] = msp_crc8(msp + 3, mp - 3);
    mp++;

    uint8_t fea5_osd[64];
    memset(fea5_osd, 0, sizeof fea5_osd);
    fea5_osd[0] = 0xfe; fea5_osd[1] = 0xa5;
    uint16_t tlen = (uint16_t)(mp << 4);
    fea5_osd[4] = (uint8_t)(tlen & 0xffu);
    fea5_osd[5] = (uint8_t)(tlen >> 8);
    fea5_osd[6] = 2;
    memcpy(fea5_osd + 7, msp, mp);

    feed_single_burst(rx, &w3, fea5_air, sizeof fea5_air, fea5_osd, 7u + mp + 4u, 0, 1.0f, &seq, &slot_idx);
    /* Resend identical FE A5 air report -> must be exact-deduplicated (air.count stays 1). */
    feed_single_burst(rx, &w3, fea5_air, sizeof fea5_air, rec3, l3, 0, 1.0f, &seq, &slot_idx);

    /* 3. Valid 0x58 Open8030 MAC packet -> must stay on MAC path. */
    uint8_t mac_wire[64];
    uint8_t mac_body[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    open8030_dev_report rep;
    memset(&rep, 0, sizeof rep);
    rep.state = 2u;
    rep.slot = 1u;
    rep.rx_channel = 10u;
    rep.local_id[0] = 0xaa; rep.local_id[1] = 0xbb; rep.local_id[2] = 0xcc; rep.local_id[3] = 0xdd;
    int mac_len = open8030_encode_dev_packet(7u, &rep, 1u, mac_body, sizeof mac_body,
                                             mac_wire, sizeof mac_wire);
    assert(mac_len >= 10);
    feed_single_burst(rx, &w3, mac_wire, (size_t)mac_len, NULL, 0, 0, 1.0f, &seq, &slot_idx);

    fpvos_rx_flush(rx);

    fpvos_rx_stats st;
    fpvos_rx_get_stats(rx, &st);
    const ar8030_osd_parser *osd = fpvos_rx_osd(rx);

    printf("fpvos_video_fixes_test: route au=%d (keys=%d bytes=%zu) mac=%d osd_air=%llu osd_scr=%llu vid_bytes=%llu\n",
           cap.au_count, cap.au_keys, cap.au_bytes, cap.mac_count,
           (unsigned long long)osd->air.count, (unsigned long long)osd->screen.count,
           (unsigned long long)st.video_bytes);

    assert(cap.au_count == 2);
    assert(cap.au_keys == 1);
    assert(st.video_frames == 2u);
    assert(st.video_bytes > 0u);
    assert(osd->air.count == 1u);
    assert(osd->air.temp_c == 54);
    assert(osd->screen.count == 1u);
    assert(osd->screen.cell[1][3] == 'O' && osd->screen.cell[1][4] == 'K');
    assert(st.osd_screens == 1u);
    assert(cap.mac_count == 1);
    assert(st.mac_pkts == 1u);

    fpvos_rx_destroy(rx);
    ar8030_wide_layout_free(&w3);
    unlink(w3_path);
    rmdir(dir);
}

/* ===================================================================================== *
 * Test 3: Multi-rate loading (wifi3/wifi5/wifi6) & per-burst rate selection
 * ===================================================================================== */
static void test_multi_rate_layout_selection(void) {
    char dir[128];
    snprintf(dir, sizeof dir, "/tmp/fpvos_test_rates_%ld", (long)getpid());
    (void)rmdir(dir);
    assert(mkdir(dir, 0700) == 0);

    char p3[256], p5[256], p6[256];
    snprintf(p3, sizeof p3, "%s/wifi3.layout", dir);
    snprintf(p5, sizeof p5, "%s/wifi5.layout", dir);
    snprintf(p6, sizeof p6, "%s/wifi6.layout", dir);

    /* Three synthetic layouts with well-separated 32-bit header mark signatures. */
    write_synth_wide_layout(p3, 3, 2, 548,  0x0000FFFFu);
    write_synth_wide_layout(p5, 5, 2, 836,  0x00FF00FFu);
    write_synth_wide_layout(p6, 6, 4, 1116, 0x0F0F0F0Fu);

    ar8030_wide_layout w3, w5, w6;
    assert(ar8030_wide_layout_load(&w3, p3) == 0);
    assert(ar8030_wide_layout_load(&w5, p5) == 0);
    assert(ar8030_wide_layout_load(&w6, p6) == 0);

    /* Direct unit test on ar8030_select_wide_layout() including sign=-1 and 1-bit error. */
    const ar8030_wide_layout *cands[3] = { &w3, &w5, &w6 };
    ar8030_cf hdr[2 * AR8030_TONES_5M];
    memset(hdr, 0, sizeof hdr);
    for (size_t k = 0; k < w5.header_count; k++) {
        float v = w5.header[k].bit ? 1.0f : -1.0f;
        if (k == 0u) v = -v; /* 1 mark error (allowed: wrong <= 1) */
        hdr[w5.header[k].at].re = -v; /* global sign = -1 */
    }
    int sign_out = 0;
    int sel = ar8030_select_wide_layout(cands, 3u, hdr, 0, &sign_out);
    assert(sel == 1 && sign_out == -1);
    /* Flip a second mark -> wrong == 2 -> must reject (-1). */
    hdr[w5.header[1].at].re = -hdr[w5.header[1].at].re;
    assert(ar8030_select_wide_layout(cands, 3u, hdr, 0, &sign_out) == -1);

    /* End-to-end test: fpvos_rx loads wifi3, wifi5, wifi6 and picks the right rate per burst. */
    route_capture cap;
    memset(&cap, 0, sizeof cap);
    fpvos_rx_config cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.assets_dir = dir;
    cfg.on_burst = route_on_burst;
    cfg.on_mac = route_on_mac;
    cfg.cb_ctx = &cap;

    fpvos_rx *rx = fpvos_rx_create(&cfg);
    assert(rx != NULL);
    uint32_t seq = 1u, slot_idx = 0u;

    /* Distinct 0x58 MAC payloads so we verify each rate actually demodulates its bits cleanly. */
    uint8_t mac_w[3][64];
    int mac_l[3];
    for (int r = 0; r < 3; r++) {
        open8030_dev_report rep;
        memset(&rep, 0, sizeof rep);
        rep.state = 2u;
        rep.slot = (uint8_t)r;
        rep.rx_channel = 10u;
        rep.local_id[0] = (uint8_t)(0x10 + r);
        uint8_t body[8];
        for (int i = 0; i < 8; i++) body[i] = (uint8_t)(0x30 + r * 16 + i);
        mac_l[r] = open8030_encode_dev_packet((uint8_t)(100 + r), &rep, 1u, body, sizeof body,
                                              mac_w[r], sizeof mac_w[r]);
        assert(mac_l[r] >= 10);
    }

    /* MCS 3 burst */
    feed_single_burst(rx, &w3, mac_w[0], (size_t)mac_l[0], NULL, 0, 0, 1.0f, &seq, &slot_idx);
    assert(cap.last_mcs == 3);
    assert(cap.mac_count == 1);

    /* MCS 5 burst (with 1 header mark bit flipped and global sign = -1) */
    feed_single_burst(rx, &w5, mac_w[1], (size_t)mac_l[1], NULL, 0, 1, -1.0f, &seq, &slot_idx);
    assert(cap.last_mcs == 5);
    assert(cap.mac_count == 2);

    /* MCS 6 (16-QAM) burst */
    feed_single_burst(rx, &w6, mac_w[2], (size_t)mac_l[2], NULL, 0, 0, 1.0f, &seq, &slot_idx);
    assert(cap.last_mcs == 6);
    assert(cap.mac_count == 3);

    printf("fpvos_video_fixes_test: multi-rate selection MCS 3 -> MCS 5 (-sign, 1-err) -> MCS 6 (16-QAM) OK\n");

    fpvos_rx_destroy(rx);
    ar8030_wide_layout_free(&w3);
    ar8030_wide_layout_free(&w5);
    ar8030_wide_layout_free(&w6);
    unlink(p3); unlink(p5); unlink(p6);
    rmdir(dir);
}

/* ===================================================================================== *
 * Test 4: Bind (60 s / early video) and rejoin (full pass + 2.5 s + 8 s / 15 s) policy
 * ===================================================================================== */
static void test_join_bind_and_rejoin_policy(void) {
    const uint64_t S = 1000000ULL;
    fpvos_join_policy p;

    /* 4a. Bind lasts 60 s without video, then starts join. */
    fpvos_join_policy_init(&p, 0ULL, 1);
    assert(fpvos_join_policy_step(&p, 10ULL * S, 0u, 0) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 30ULL * S, 0u, 0) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 59999999ULL, 0u, 0) == FPVOS_JOIN_ACT_NONE);
    assert(p.in_bind == 1);
    assert(fpvos_join_policy_step(&p, 60ULL * S, 0u, 0) == FPVOS_JOIN_ACT_START_JOIN);
    assert(p.in_bind == 0);

    /* 4b. Bind ends early as soon as video arrives. */
    fpvos_join_policy_init(&p, 100ULL * S, 1);
    assert(fpvos_join_policy_step(&p, 110ULL * S, 0u, 0) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 112ULL * S, 1u, 0) == FPVOS_JOIN_ACT_START_JOIN);
    assert(p.in_bind == 0);

    /* 4c. Join never rejoins before the full 960-reply pass (~5.4 s) completes, even past 2.5 s. */
    fpvos_join_policy_init(&p, 0ULL, 0);
    assert(fpvos_join_policy_step(&p, 2500000ULL, 0u, 0) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 4000000ULL, 0u, 0) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 5300000ULL, 0u, 0) == FPVOS_JOIN_ACT_NONE);
    assert(p.rejoins == 0u);

    /* 4d. Full pass finishes at 5.4 s without video -> Rejoin #1; then 8 s, 8 s, 15 s, 15 s. */
    assert(fpvos_join_policy_step(&p, 5400000ULL, 0u, 1) == FPVOS_JOIN_ACT_REJOIN);
    assert(p.rejoins == 1u && p.streak == 1u);

    /* 2nd pass completes at 10.8 s, still within 8 s cooldown from 5.4 s -> NONE until 13.4 s. */
    assert(fpvos_join_policy_step(&p, 10800000ULL, 0u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 13399999ULL, 0u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 13400000ULL, 0u, 1) == FPVOS_JOIN_ACT_REJOIN);
    assert(p.rejoins == 2u && p.streak == 2u);

    /* 3rd retry after another 8 s (21.4 s). */
    assert(fpvos_join_policy_step(&p, 21399999ULL, 0u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 21400000ULL, 0u, 1) == FPVOS_JOIN_ACT_REJOIN);
    assert(p.rejoins == 3u && p.streak == 3u);

    /* Now streak == 3 -> spacing widens to 15 s (not 8 s at 29.4 s; fires at 36.4 s). */
    assert(fpvos_join_policy_step(&p, 29400000ULL, 0u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 36399999ULL, 0u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 36400000ULL, 0u, 1) == FPVOS_JOIN_ACT_REJOIN);
    assert(p.rejoins == 4u && p.streak == 4u);

    /* Subsequent retry also 15 s (51.4 s). */
    assert(fpvos_join_policy_step(&p, 51399999ULL, 0u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 51400000ULL, 0u, 1) == FPVOS_JOIN_ACT_REJOIN);
    assert(p.rejoins == 5u && p.streak == 5u);

    /* 4e. Video arriving resets streak and enforces 2.5 s quiet window after last AU. */
    assert(fpvos_join_policy_step(&p, 70000000ULL, 10u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(p.streak == 0u);
    assert(fpvos_join_policy_step(&p, 72499999ULL, 10u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 72500000ULL, 10u, 1) == FPVOS_JOIN_ACT_REJOIN);
    assert(p.rejoins == 6u && p.streak == 1u);
    /* Cooldown after streak reset is back to 8 s (80.5 s). */
    assert(fpvos_join_policy_step(&p, 80499999ULL, 10u, 1) == FPVOS_JOIN_ACT_NONE);
    assert(fpvos_join_policy_step(&p, 80500000ULL, 10u, 1) == FPVOS_JOIN_ACT_REJOIN);
    assert(p.rejoins == 7u && p.streak == 2u);

    printf("fpvos_video_fixes_test: join bind (60s/early) & rejoin (pass+2.5s, 8s/15s) policy OK\n");
}

int main(void) {
    test_burst_energy_onset_mode(0);
    test_burst_energy_onset_mode(1);
    test_video_osd_mac_routing_and_dedup();
    test_multi_rate_layout_selection();
    test_join_bind_and_rejoin_policy();
    printf("fpvos_video_fixes_test: all tests passed\n");
    return 0;
}
