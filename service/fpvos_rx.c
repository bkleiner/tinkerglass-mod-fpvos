/*
 * fpvos_rx.c — Continuous 1 kHz FIQ1 streaming receiver & AR8030 burst decoder.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_rx.h"
#include "open8030_dev.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FIQ_SAMPLES_PER_SLOT  (S2_FIQ_PAYLOAD_BYTES / 4u) /* 15,360 samples = 1.000 ms */
#define FIQ_SUBBLK_SAMPLES    1536u                       /* 100 us @ 15.36 MS/s */
#define FIQ_SUBBLKS_PER_SLOT  10u
#define FIQ_MAX_BURST_SAMPLES (122880u)                   /* 8.000 ms max window */
#define FIQ_PI                3.14159265358979323846

#define AR8030_PORT_VIDEO     0x03u
#define AR8030_PORT_OSD       0x04u

#define FPVOS_WIDE_RATE_COUNT 3u     /* wifi3.layout, wifi5.layout, wifi6.layout */
#define FPVOS_BAD_TONE_LIMIT  40     /* max doubtful/mismatched tones per 5 MHz block */
#define FPVOS_RECENT_CAP      64u    /* recent block ring for duplicate/resend skip */
#define FPVOS_LDPC_LEARN_BLKS 24u    /* blocks per half before LDPC syndrome target is trusted */
#define FPVOS_LDPC_HOPELESS   230    /* failing checks above which a codeword is pure noise */

static const int k_wide_mcs[FPVOS_WIDE_RATE_COUNT] = { 3, 5, 6 };

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static int shift_tone_idx(uint16_t idx, int shift) {
    int t = ar8030_tone_5m((int)idx) + shift;
    if (t == 0 || t < -216 || t > 216) return -1;
    return (t < 0) ? (t + 216) : (t + 215);
}

typedef struct {
    int8_t  *votes;   /* [2 * words * AR8030_LDPC_CHECKS], clamped [-48..+48] */
    uint32_t seen[2]; /* blocks observed per half */
} fpvos_ldpc_state;

struct fpvos_rx {
    fpvos_rx_config       cfg;
    fpvos_rx_stats        stats;

    /* Baseband DSP tables & resampler */
    double                nco_hz;
    double                fs_out;
    int                   nco_fallback_tried;
    ar8030_resampler      rs;
    int                   rs_ok;
    uint16_t              u_pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t                u_signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    ar8030_cf             prefix_turn[AR8030_TONES_5M];

    /* Optional external layouts (loaded if assets_dir provided) */
    ar8030_base_layout    l1;
    int                   l1_ok;
    float                 l1_ref_median;
    ar8030_wide_layout    wide[FPVOS_WIDE_RATE_COUNT];
    int                   wide_ok[FPVOS_WIDE_RATE_COUNT];
    ar8030_ldpc_map       ldpc_map[FPVOS_WIDE_RATE_COUNT];
    int                   ldpc_ok[FPVOS_WIDE_RATE_COUNT];
    fpvos_ldpc_state      ldpc_st[FPVOS_WIDE_RATE_COUNT];

    /* Recent delivered payloads (duplicate telemetry / resent video filter) */
    uint8_t              *recent_data; /* [FPVOS_RECENT_CAP * AR8030_WIDE_MAX_PAYLOAD] */
    size_t                recent_len[FPVOS_RECENT_CAP];
    size_t                recent_head;
    size_t                recent_count;

    /* Protocol & stream state */
    ar8030_rhythm_tracker rhythm;
    ar8030_video_stream   vstream;
    int                   vstream_ok;
    ar8030_osd_parser     osd;

    /* Slot timeline tracking */
    int                   have_seq;
    uint32_t              last_seq;
    uint32_t              last_bb28;
    int64_t               last_tick122;
    int64_t               last_host_ns;  /* CLOCK_MONOTONIC when the last valid slot arrived */

    /* Per-bank freshness fingerprint (detects frozen RXDFE DMA banks) */
    uint32_t              bank_addr[8];
    uint8_t               bank_sig[8][32];
    int                   bank_cnt;

    /* Scratch copy of one 1.000 ms slot after optional DC removal */
    ar8030_ci16           slot_iq[FIQ_SAMPLES_PER_SLOT];

    /* Burst accumulator (100 us sub-blocks across 1 ms FIQ1 boundaries) */
    int                   in_burst;
    int                   quiet_blks;
    int                   noise_init;
    double                noise_pwr;
    int                   have_preroll;
    int64_t               preroll_tick122;
    ar8030_ci16           preroll[FIQ_SUBBLK_SAMPLES];

    ar8030_ci16          *burst_iq;
    size_t                burst_len;
    int64_t               burst_tick122;
    uint32_t              burst_seq;

    /* Scratch buffers for burst decode (allocated once) */
    size_t                cf_cap;
    ar8030_cf            *cf_buf;
    double               *pw_buf;
    ar8030_cf            *S_tmp;
    ar8030_cf            *S_best;
    ar8030_ci16          *work_iq;
};

static void recent_remember(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->recent_data || len == 0u || len > AR8030_WIDE_MAX_PAYLOAD) return;
    size_t slot = rx->recent_head;
    memcpy(rx->recent_data + slot * AR8030_WIDE_MAX_PAYLOAD, data, len);
    rx->recent_len[slot] = len;
    rx->recent_head = (slot + 1u) % FPVOS_RECENT_CAP;
    if (rx->recent_count < FPVOS_RECENT_CAP) rx->recent_count++;
}

static int recent_seen_exact(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->recent_data) return 0;
    for (size_t i = 0u; i < rx->recent_count; i++) {
        if (rx->recent_len[i] == len &&
            memcmp(rx->recent_data + i * AR8030_WIDE_MAX_PAYLOAD, data, len) == 0) {
            return 1;
        }
    }
    recent_remember(rx, data, len);
    return 0;
}

/* Fuzzy duplicate check for video blocks: a resent block may differ in a few uncorrected
 * bits, whereas two distinct H.265 blocks differ nearly everywhere (threshold: <= 1/16 bytes). */
static int recent_seen_resent(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->recent_data) return 0;
    for (size_t i = 0u; i < rx->recent_count; i++) {
        size_t rlen = rx->recent_len[i];
        size_t larger = (rlen > len) ? rlen : len;
        size_t both   = (rlen < len) ? rlen : len;
        size_t most   = larger / 16u;
        size_t differ = larger - both;
        const uint8_t *r = rx->recent_data + i * AR8030_WIDE_MAX_PAYLOAD;
        for (size_t k = 0u; k < both && differ <= most; k++) {
            if (r[k] != data[k]) differ++;
        }
        if (differ <= most) return 1;
    }
    recent_remember(rx, data, len);
    return 0;
}

static void push_video_bytes(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->vstream_ok || !data || len == 0u) return;
    rx->stats.video_bytes += len;
    uint64_t before = rx->vstream.frames_out;
    ar8030_stream_push(&rx->vstream, data, len);
    if (rx->vstream.frames_out > before) {
        rx->stats.video_frames += (rx->vstream.frames_out - before);
    }
}

static void push_osd_bytes(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!data || len == 0u) return;
    (void)ar8030_osd_push(&rx->osd, data, len);
    rx->stats.osd_screens = rx->osd.screen.count;
}

static void route_block_payload(fpvos_rx *rx, const uint8_t *buf, size_t len, int *mac_cnt) {
    if (!buf || len == 0u) return;

    /* 1. Valid 0x58 Open8030 MAC packets stay on the MAC path. */
    if (len >= 10u && buf[0] == OPEN8030_MAC_MAGIC) {
        open8030_mac_packet pkt;
        if (open8030_mac_parse(buf, len, &pkt) == 0) {
            rx->stats.mac_pkts++;
            if (mac_cnt) (*mac_cnt)++;
            if (rx->cfg.on_mac) rx->cfg.on_mac(&pkt, rx->cfg.cb_ctx);

            for (uint8_t i = 0; i < pkt.payload_count; i++) {
                const open8030_payload *pl = &pkt.payloads[i];
                if (!pl->data || pl->length == 0u) continue;
                if (pl->port == AR8030_PORT_VIDEO) {
                    push_video_bytes(rx, pl->data, pl->length);
                } else if (pl->port == AR8030_PORT_OSD) {
                    push_osd_bytes(rx, pl->data, pl->length);
                }
            }
            return;
        }
    }

    /* 2. FE A5 blocks go to the OSD/air telemetry parser (deduplicated exactly). */
    if (len >= 2u && buf[0] == 0xfeu && buf[1] == 0xa5u) {
        if (!recent_seen_exact(rx, buf, len)) {
            push_osd_bytes(rx, buf, len);
        }
        return;
    }

    /* 3. Other valid block payloads feed the H.265 video stream parser directly
     *    (skipping fuzzy duplicates from ARQ resends). */
    if (!recent_seen_resent(rx, buf, len)) {
        push_video_bytes(rx, buf, len);
    }
}

/* Learn scrambled LDPC check targets by majority vote over the first 24 blocks per half,
 * then decode codewords that have 1..230 unsatisfied checks.
 * Returns number of codewords left broken (0 = all verified), or -1 while still learning. */
static int ldpc_correct_block(const ar8030_ldpc_map *map, fpvos_ldpc_state *st,
                              int blk, size_t bbits_len,
                              const int8_t *soft, uint8_t *bb) {
    if (!map || !map->map || map->words <= 0 || !st || !st->votes || (blk != 0 && blk != 1)) {
        return -1;
    }
    int learned = (st->seen[blk]++ >= FPVOS_LDPC_LEARN_BLKS);
    int broken = 0;

    for (int w = 0; w < map->words; w++) {
        const uint16_t *wmap = map->map + (size_t)w * AR8030_LDPC_N;
        uint8_t was[AR8030_LDPC_N];
        for (int k = 0; k < AR8030_LDPC_N; k++) {
            uint16_t bi = wmap[k];
            was[k] = (bi < bbits_len) ? (uint8_t)((bb[bi >> 3] >> (7 - (bi & 7))) & 1u) : 0u;
        }

        uint8_t sum[AR8030_LDPC_CHECKS];
        (void)ar8030_ldpc_syndrome(was, NULL, sum);

        int8_t *votes = st->votes + ((size_t)blk * (size_t)map->words + (size_t)w) * AR8030_LDPC_CHECKS;
        uint8_t target[AR8030_LDPC_CHECKS];
        int off = 0;
        for (int i = 0; i < AR8030_LDPC_CHECKS; i++) {
            target[i] = (votes[i] > 0) ? 1u : 0u;
            if (sum[i] != target[i]) off++;
            int nv = (int)votes[i] + (sum[i] ? 1 : -1);
            if (nv > 48) nv = 48;
            if (nv < -48) nv = -48;
            votes[i] = (int8_t)nv;
        }
        if (!learned || off == 0) continue;
        if (off > FPVOS_LDPC_HOPELESS) {
            broken++;
            continue;
        }

        int16_t llr[AR8030_LDPC_N];
        uint8_t dec[AR8030_LDPC_N];
        for (int k = 0; k < AR8030_LDPC_N; k++) {
            uint16_t bi = wmap[k];
            /* soft > 0 means bit 1; ar8030_ldpc_decode_word expects > 0 = bit 0 */
            llr[k] = (bi < bbits_len) ? (int16_t)(-soft[bi]) : 0;
        }
        if (ar8030_ldpc_decode_word(llr, target, 0, dec, NULL) == 0) {
            for (int k = 0; k < AR8030_LDPC_N; k++) {
                uint16_t bi = wmap[k];
                if (bi >= bbits_len) continue;
                if (dec[k]) bb[bi >> 3] |= (uint8_t)(0x80u >> (bi & 7));
                else        bb[bi >> 3] &= (uint8_t)~(0x80u >> (bi & 7));
            }
        } else {
            broken++;
        }
    }
    return learned ? broken : -1;
}

static float compute_ref_median(const ar8030_cf ref[AR8030_TONES_5M]) {
    float mag[AR8030_TONES_5M];
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        mag[i] = sqrtf(ref[i].re * ref[i].re + ref[i].im * ref[i].im);
    }
    for (int i = 1; i < (int)AR8030_TONES_5M; i++) {
        float v = mag[i];
        int k = i - 1;
        while (k >= 0 && mag[k] > v) { mag[k + 1] = mag[k]; k--; }
        mag[k + 1] = v;
    }
    return 0.5f * (mag[AR8030_TONES_5M / 2u - 1u] + mag[AR8030_TONES_5M / 2u]);
}

/* Per-symbol fourth-power common phase + linear tilt tracker for MCS 0 base-rate symbols. */
static void track_l1_5m(const ar8030_cf y_in[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                        const uint16_t use_tones[AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES],
                        ar8030_cf z_out[AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES],
                        ar8030_cf all_out[AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M]) {
    double prev = 0.0;
    for (int s = 0; s < (int)AR8030_DL_DATA_SYMBOLS; s++) {
        const ar8030_cf *y = y_in + (size_t)(s + 3) * AR8030_TONES_5M;
        const uint16_t *use = use_tones + (size_t)s * AR8030_BASE_DATA_TONES;
        ar8030_cf *z = z_out + (size_t)s * AR8030_BASE_DATA_TONES;
        ar8030_cf *all = all_out + (size_t)s * AR8030_TONES_5M;

        double f_re = 0.0, f_im = 0.0;
        for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
            ar8030_cf v = y[use[j]];
            double v2r = (double)v.re * v.re - (double)v.im * v.im;
            double v2i = 2.0 * (double)v.re * v.im;
            f_re += v2r * v2r - v2i * v2i;
            f_im += 2.0 * v2r * v2i;
        }
        double turn = atan2(-f_im, -f_re) * 0.25;
        turn += nearbyint((prev - turn) / (FIQ_PI * 0.5)) * (FIQ_PI * 0.5);
        float cb = (float)cos(-turn), sb = (float)sin(-turn);
        for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
            ar8030_cf v = y[use[j]];
            z[j].re = v.re * cb - v.im * sb;
            z[j].im = v.re * sb + v.im * cb;
        }

        double slope = 0.0;
        for (int it = 0; it < 2; it++) {
            float a[AR8030_BASE_DATA_TONES];
            double mean_a = 0.0, mean_x = 0.0;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                float rr = (z[j].re >= 0.0f) ? 1.0f : -1.0f;
                float ri = (z[j].im >= 0.0f) ? 1.0f : -1.0f;
                float dr = z[j].re * rr + z[j].im * ri;
                float di = z[j].im * rr - z[j].re * ri;
                a[j] = atan2f(di, dr);
                mean_a += (double)a[j];
                mean_x += (double)ar8030_tone_5m((int)use[j]);
            }
            mean_a /= (double)AR8030_BASE_DATA_TONES;
            mean_x /= (double)AR8030_BASE_DATA_TONES;
            double num = 0.0, den = 0.0;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                double x = (double)ar8030_tone_5m((int)use[j]) - mean_x;
                num += ((double)a[j] - mean_a) * x;
                den += x * x;
            }
            double tilt = (den > 1e-12) ? (num / den) : 0.0;
            double shift = mean_a - tilt * mean_x;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                double ang = -(shift + tilt * (double)ar8030_tone_5m((int)use[j]));
                float c = (float)cos(ang), sn = (float)sin(ang);
                float nr = z[j].re * c - z[j].im * sn;
                float ni = z[j].re * sn + z[j].im * c;
                z[j].re = nr;
                z[j].im = ni;
            }
            turn += shift;
            slope += tilt;
        }

        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            double ang = -(turn + slope * (double)ar8030_tone_5m(i));
            float c = (float)cos(ang), sn = (float)sin(ang);
            all[i].re = y[i].re * c - y[i].im * sn;
            all[i].im = y[i].re * sn + y[i].im * c;
        }
        prev = turn;
    }
}

/* Base-rate blocks that carry no video checks: a 0x58 MAC packet (header + CRC) or the AP's
 * idle beacon tail. */
enum { L1_RAW_NONE = 0, L1_RAW_MAC, L1_RAW_BEACON };

static int classify_raw_l1(const uint8_t *pay, size_t plen) {
    if (plen >= 10u && pay[0] == OPEN8030_MAC_MAGIC) {
        open8030_mac_packet pkt;
        if (open8030_mac_parse(pay, plen, &pkt) == 0) return L1_RAW_MAC;
    }
    if (open8030_is_beacon_tail(pay, plen)) return L1_RAW_BEACON;
    return L1_RAW_NONE;
}

/* Decode MCS 0 base-rate blocks from tracked 24-symbol L1 constellation. */
static void decode_l1_tracked(fpvos_rx *rx,
                              const ar8030_cf z[AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES],
                              const ar8030_cf all[AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M],
                              int differ, int sign_known,
                              int *beacon_ok_out, int *mac_cnt_out) {
    const int total_tones = (int)AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES;
    const int half_tones  = total_tones / 2;
    const int turned      = (differ > total_tones / 2) ? 1 : 0;

    for (int h = 0; h < 2; h++) {
        /* Normalize each symbol's RMS so the 0.2 amplitude doubt gate is scale-independent. */
        int bad = 0;
        for (int s = 0; s < 12; s++) {
            const ar8030_cf *zs = z + (size_t)(h * 12 + s) * AR8030_BASE_DATA_TONES;
            const uint8_t *ps = rx->l1.pattern + (size_t)(h * 12 + s) * AR8030_BASE_DATA_TONES;
            double pwr = 1e-20;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                pwr += (double)zs[j].re * zs[j].re + (double)zs[j].im * zs[j].im;
            }
            float inv = 1.0f / sqrtf((float)(pwr / (double)AR8030_BASE_DATA_TONES));
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                float re = zs[j].re * inv;
                float im = zs[j].im * inv;
                int mm = ((re > 0.0f) ^ (im > 0.0f) ^ (ps[j] != 0u)) != turned;
                if (mm || fabsf(re) < 0.2f || fabsf(im) < 0.2f) bad++;
            }
        }
        (void)half_tones;
        if (bad > FPVOS_BAD_TONE_LIMIT) continue;

        uint8_t bits[AR8030_BASE_BLOCK_BITS / 8];
        int n_flips = sign_known ? 1 : 2;
        uint8_t best_pay[AR8030_BASE_PAYLOAD];
        size_t best_plen = 0u;
        int best_verified = 0;
        int raw_beacon = 0;

        for (int flip = 0; flip < n_flips; flip++) {
            memset(bits, 0, sizeof bits);
            for (int i = 0; i < (int)AR8030_BASE_BLOCK_BITS; i++) {
                ar8030_cf v = all[h * (int)AR8030_BASE_BLOCK_BITS + i];
                int b = turned ? !(v.im > 0.0f) : (v.re > 0.0f);
                if (flip) b = !b;
                if (b) bits[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
            }
            uint8_t pay[AR8030_BASE_PAYLOAD];
            size_t plen = ar8030_base_layout_apply(&rx->l1, h, bits, 1, pay);
            if (plen > 0u) {
                memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                best_plen = plen;
                best_verified = 1;
                raw_beacon = 0;
                break;
            }
            /* Fallback: 0x58 MAC packets and idle beacons carry no video checks. */
            if (!best_verified) {
                plen = ar8030_base_layout_apply(&rx->l1, h, bits, 0, pay);
                int kind = classify_raw_l1(pay, plen);
                if (kind != L1_RAW_NONE) {
                    raw_beacon = (kind == L1_RAW_BEACON);
                    memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                    best_plen = plen;
                    best_verified = 1;
                }
            }
        }

        if (best_plen > 0u) {
            rx->stats.beacons_ok++;
            if (beacon_ok_out) *beacon_ok_out = 1;
            if (rx->cfg.on_beacon) rx->cfg.on_beacon(h, best_pay, best_plen, rx->cfg.cb_ctx);
            if (!raw_beacon) route_block_payload(rx, best_pay, best_plen, mac_cnt_out);
        }
    }
}

/* Fallback MCS 0 decoder for partial bursts (< 27 symbols, e.g., 2.5 MHz bind mode). */
static void decode_l1_partial(fpvos_rx *rx,
                              const ar8030_cf eq_ds[AR8030_DL_DATA_SYMBOLS][AR8030_TONES_5M],
                              const int have_ds[AR8030_DL_DATA_SYMBOLS],
                              int *beacon_ok_out, int *mac_cnt_out) {
    if (!rx->l1_ok) return;
    static const double k_rots[2] = { -0.7853981633974483, 2.356194490192345 };
    int best_ri = 0, best_err = 999999;
    for (int ri = 0; ri < 2; ri++) {
        float cr = (float)cos(k_rots[ri]), ci = (float)sin(k_rots[ri]);
        int err = 0;
        for (int ds = 0; ds < (int)AR8030_DL_DATA_SYMBOLS; ds++) {
            if (!have_ds[ds]) continue;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                uint16_t t = rx->l1.tones[ds * AR8030_BASE_DATA_TONES + j];
                ar8030_cf v = eq_ds[ds][t];
                float zr = v.re * cr - v.im * ci;
                float zi = v.re * ci + v.im * cr;
                err += ((zr > 0.0f) ^ (zi > 0.0f) ^ (rx->l1.pattern[ds * AR8030_BASE_DATA_TONES + j] != 0));
            }
        }
        if (err < best_err) { best_err = err; best_ri = ri; }
    }

    float cr = (float)cos(k_rots[best_ri]), ci = (float)sin(k_rots[best_ri]);
    for (int h = 0; h < 2; h++) {
        int complete = 1;
        for (int s = 0; s < 12; s++) if (!have_ds[h * 12 + s]) complete = 0;
        if (!complete) continue;

        int bad = 0;
        for (int s = 0; s < 12; s++) {
            double pwr = 1e-20;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                uint16_t t = rx->l1.tones[(h * 12 + s) * AR8030_BASE_DATA_TONES + j];
                ar8030_cf v = eq_ds[h * 12 + s][t];
                pwr += (double)v.re * v.re + (double)v.im * v.im;
            }
            float inv = 1.0f / sqrtf((float)(pwr / (double)AR8030_BASE_DATA_TONES));
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                uint16_t t = rx->l1.tones[(h * 12 + s) * AR8030_BASE_DATA_TONES + j];
                ar8030_cf v = eq_ds[h * 12 + s][t];
                float zr = (v.re * cr - v.im * ci) * inv;
                float zi = (v.re * ci + v.im * cr) * inv;
                int mm = ((zr > 0.0f) ^ (zi > 0.0f) ^
                          (rx->l1.pattern[(h * 12 + s) * AR8030_BASE_DATA_TONES + j] != 0));
                if (mm || fabsf(zr) < 0.2f || fabsf(zi) < 0.2f) bad++;
            }
        }
        if (bad > FPVOS_BAD_TONE_LIMIT) continue;

        uint8_t best_pay[AR8030_BASE_PAYLOAD];
        size_t best_plen = 0u;
        int raw_beacon = 0;
        for (int flip = 0; flip < 2; flip++) {
            uint8_t bits[AR8030_BASE_BLOCK_BITS / 8];
            memset(bits, 0, sizeof bits);
            for (int s = 0; s < 12; s++) {
                for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                    ar8030_cf v = eq_ds[h * 12 + s][i];
                    float zr = v.re * cr - v.im * ci;
                    if (flip) zr = -zr;
                    int bi = s * (int)AR8030_TONES_5M + i;
                    if (zr > 0.0f) bits[bi >> 3] |= (uint8_t)(0x80u >> (bi & 7));
                }
            }
            uint8_t pay[AR8030_BASE_PAYLOAD];
            size_t plen = ar8030_base_layout_apply(&rx->l1, h, bits, 1, pay);
            if (plen > 0u) {
                best_plen = plen;
                memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                break;
            }
            plen = ar8030_base_layout_apply(&rx->l1, h, bits, 0, pay);
            int kind = classify_raw_l1(pay, plen);
            if (kind != L1_RAW_NONE) {
                raw_beacon = (kind == L1_RAW_BEACON);
                best_plen = plen;
                memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                break;
            }
        }
        if (best_plen > 0u) {
            rx->stats.beacons_ok++;
            if (beacon_ok_out) *beacon_ok_out = 1;
            if (rx->cfg.on_beacon) rx->cfg.on_beacon(h, best_pay, best_plen, rx->cfg.cb_ctx);
            if (!raw_beacon) route_block_payload(rx, best_pay, best_plen, mac_cnt_out);
        }
    }
}

/* Demodulate and route both blocks of a selected wide-rate (MCS 3/5/6) burst. */
static void decode_wide_burst(fpvos_rx *rx, size_t rate_idx,
                              const ar8030_cf y_full[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                              const float sure[AR8030_TONES_5M],
                              int *mac_cnt_out) {
    const ar8030_wide_layout *w = &rx->wide[rate_idx];
    size_t bbits_len = (size_t)12 * AR8030_WIDE_DATA_TONES * (size_t)w->bits_per_tone;
    size_t bbytes = (bbits_len + 7u) / 8u;
    uint8_t *bb[2] = { calloc(bbytes, 1u), calloc(bbytes, 1u) };
    int8_t  *ss[2] = { calloc(bbits_len, 1u), calloc(bbits_len, 1u) };
    int bad[2] = { 0, 0 };

    if (bb[0] && bb[1] && ss[0] && ss[1]) {
        ar8030_demod_wide_5m(y_full, sure, w->tones, w->pilots, w->signs,
                             w->bits_per_tone, bb, ss, bad);
        for (int blk = 0; blk < 2; blk++) {
            int broken = -1;
            if (rx->ldpc_ok[rate_idx]) {
                broken = ldpc_correct_block(&rx->ldpc_map[rate_idx], &rx->ldpc_st[rate_idx],
                                            blk, bbits_len, ss[blk], bb[blk]);
            }
            int coded_ok = (rx->ldpc_ok[rate_idx] && broken == 0);
            if (!coded_ok && bad[blk] > FPVOS_BAD_TONE_LIMIT) {
                continue; /* too many doubtful tones and not verified by LDPC */
            }
            uint8_t pay[AR8030_WIDE_MAX_PAYLOAD];
            size_t plen = ar8030_wide_layout_apply(w, blk, bb[blk], pay);
            if (plen > 0u) {
                route_block_payload(rx, pay, plen, mac_cnt_out);
            }
        }
    }
    free(bb[0]); free(bb[1]);
    free(ss[0]); free(ss[1]);
}

static void dispatch_burst(fpvos_rx *rx) {
    size_t n_in = rx->burst_len;
    rx->burst_len = 0u;
    rx->in_burst = 0;
    rx->quiet_blks = 0;

    size_t min_in = rx->cfg.mode_2m5 ? (30u * FIQ_SUBBLK_SAMPLES) : (18u * FIQ_SUBBLK_SAMPLES);
    if (n_in < min_in || !rx->rs_ok) return;

    rx->stats.bursts_detected++;

    /* Try primary NCO; if !offset_override in 5 MHz mode and unlocked on a strong-CP burst,
     * automatically probe stock RXDFE's +180 kHz-shifted baseband (+300,062.5 Hz) once and latch it. */
    int tried_alt = 0;
retry_nco:
    memcpy(rx->work_iq, rx->burst_iq, n_in * sizeof(ar8030_ci16));
    ar8030_nco_shift_ci16(rx->work_iq, n_in, rx->nco_hz, 15.36e6);
    size_t n_out = ar8030_resample_ci16_to_cf(&rx->rs, rx->work_iq, n_in, rx->cf_buf, rx->cf_cap);
    if (n_out < 6000u) return;

    /* Locate active burst span via 256-sample sliding average power */
    const size_t win = 256u;
    double acc = 0.0, max_pw = 0.0;
    for (size_t i = 0; i < n_out; i++) {
        double p = (double)rx->cf_buf[i].re * rx->cf_buf[i].re +
                   (double)rx->cf_buf[i].im * rx->cf_buf[i].im;
        acc += p;
        if (i >= win) {
            size_t j = i - win;
            acc -= (double)rx->cf_buf[j].re * rx->cf_buf[j].re +
                   (double)rx->cf_buf[j].im * rx->cf_buf[j].im;
        }
        rx->pw_buf[i] = acc / (double)win;
        if (rx->pw_buf[i] > max_pw) max_pw = rx->pw_buf[i];
    }

    size_t best_start = 0u, best_end = 0u;
    double thr = max_pw * 0.12;
    for (size_t i = 0; i < n_out; ) {
        if (rx->pw_buf[i] > thr) {
            size_t j = i;
            while (j < n_out && rx->pw_buf[j] > thr) j++;
            if (j - i > best_end - best_start) { best_start = i; best_end = j; }
            i = j;
        } else {
            i++;
        }
    }
    size_t blen = best_end - best_start;
    if (blen < 5500u) return;

    /* Fine CP autocorrelation modulo 544 */
    int n_cp_syms = (int)(blen / AR8030_SYM_5M) - 1;
    if (n_cp_syms > 20) n_cp_syms = 20;
    if (n_cp_syms < 6) return;

    int best_o = (int)best_start;
    double best_m2 = -1.0, best_cr = 0.0, best_ci = 0.0, best_cp_coh = 0.0;
    size_t o_hi = best_start + AR8030_SYM_5M;
    if (o_hi + (size_t)n_cp_syms * AR8030_SYM_5M > best_end) {
        o_hi = best_end - (size_t)n_cp_syms * AR8030_SYM_5M;
    }
    for (size_t o = best_start; o < o_hi; o++) {
        double cr = 0.0, ci = 0.0, en = 1e-12;
        for (int s = 0; s < n_cp_syms; s++) {
            size_t b = o + (size_t)s * AR8030_SYM_5M;
            for (int i = 0; i < (int)AR8030_CP_5M; i++) {
                double hr = rx->cf_buf[b + i].re, hi = rx->cf_buf[b + i].im;
                double tr = rx->cf_buf[b + AR8030_FFT_5M + i].re;
                double ti = rx->cf_buf[b + AR8030_FFT_5M + i].im;
                cr += tr * hr + ti * hi;
                ci += tr * hi - ti * hr;
                en += 0.5 * (hr * hr + hi * hi + tr * tr + ti * ti);
            }
        }
        double m2 = cr * cr + ci * ci;
        if (m2 > best_m2) {
            best_m2 = m2;
            best_o = (int)o;
            best_cr = cr;
            best_ci = ci;
            best_cp_coh = sqrt(m2) / en;
        }
    }
    while (best_o >= (int)AR8030_SYM_5M &&
           (size_t)(best_o - (int)AR8030_SYM_5M) + 50u >= best_start) {
        best_o -= (int)AR8030_SYM_5M;
    }
    int avail = (int)((n_out - (size_t)best_o) / AR8030_SYM_5M);
    if (avail > 32) avail = 32;
    if (avail < 8) return;

    float eps = (float)(-atan2(best_ci, best_cr) / (2.0 * FIQ_PI));

    /* Sweep integer CFO k_cfo in {0, -1, +1} in L1 frame (tone_shift = -1),
     * using fast phasor recurrence and early exit on strong k_cfo=0 lock. */
    static const int k_cfo_order[3] = { 0, -1, 1 };
    float best_pcoh = 0.0f;
    int best_kcfo = 0, best_dsoff = 0;
    for (int ki = 0; ki < 3; ki++) {
        int kcfo = k_cfo_order[ki];
        double e_tot = (double)eps + (double)kcfo;
        double step = -2.0 * FIQ_PI * e_tot / 512.0;
        float sc = (float)cos(step), ss = (float)sin(step);
        for (int s = 0; s < avail; s++) {
            ar8030_cf x[AR8030_FFT_5M];
            int at = s * (int)AR8030_SYM_5M + 16;
            double phi0 = step * (double)at;
            float c = (float)cos(phi0), sn = (float)sin(phi0);
            for (int i = 0; i < (int)AR8030_FFT_5M; i++) {
                ar8030_cf v = rx->cf_buf[best_o + at + i];
                x[i].re = v.re * c - v.im * sn;
                x[i].im = v.re * sn + v.im * c;
                float nc = c * sc - sn * ss;
                float ns = c * ss + sn * sc;
                c = nc;
                sn = ns;
            }
            ar8030_fft(x, (int)AR8030_FFT_5M);
            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                int bin = (ar8030_tone_5m(i) + 512) & 511;
                ar8030_cf v = x[bin], pt = rx->prefix_turn[i];
                rx->S_tmp[s * (int)AR8030_TONES_5M + i].re = v.re * pt.re - v.im * pt.im;
                rx->S_tmp[s * (int)AR8030_TONES_5M + i].im = v.re * pt.im + v.im * pt.re;
            }
        }
        int dsoff = 0;
        float pcoh = ar8030_find_pilot_lock_5m(rx->S_tmp, avail, rx->u_pilots, rx->u_signs, -1, &dsoff);
        if (pcoh > best_pcoh) {
            best_pcoh = pcoh;
            best_kcfo = kcfo;
            best_dsoff = dsoff;
            memcpy(rx->S_best, rx->S_tmp, (size_t)avail * AR8030_TONES_5M * sizeof(ar8030_cf));
        }
        if (best_pcoh >= 0.80f) break;
    }

    if (best_pcoh < 0.70f) {
        if (!tried_alt && !rx->cfg.offset_override && !rx->cfg.mode_2m5 &&
            !rx->nco_fallback_tried && rx->stats.bursts_locked == 0u && best_cp_coh >= 0.70) {
            tried_alt = 1;
            rx->nco_fallback_tried = 1;
            rx->nco_hz = 300062.5; /* stock RXDFE 0x0404 (+180 kHz DDC) */
            goto retry_nco;
        }
        return;
    }

    rx->stats.bursts_locked++;

    /* Update 122.88 MHz TDD rhythm tracker using burst energy onset
     * (data symbol 0 minus preamble + 3 header symbols = 2642 samples). */
    double ds0_off = (double)best_o - (double)best_dsoff * (double)AR8030_SYM_5M;
    double onset_off = ds0_off - (double)AR8030_DL_DS0_FROM_ONSET_5M;
    ar8030_ul_mode ul_mode = rx->cfg.mode_2m5 ? AR8030_UL_MODE_2M5 : AR8030_UL_MODE_5M;
    int64_t onset_tick = ar8030_burst_tick_from_sym0(rx->burst_tick122, onset_off, ul_mode);
    (void)ar8030_rhythm_observe_u64(&rx->rhythm, onset_tick);
    rx->stats.rhythm_locked = rx->rhythm.locked;
    rx->stats.cycle_us      = rx->rhythm.cycle_ticks / AR8030_S2_TICKS_PER_US;
    rx->stats.rms_us        = rx->rhythm.rms_us;

    int have_wide = 0;
    for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
        if (rx->wide_ok[r]) have_wide = 1;
    }

    int sym0_off = (int)llround(ds0_off) - (int)(AR8030_DL_HDR_SYMBOLS * AR8030_SYM_5M);
    int have_full27 = (sym0_off >= 0 &&
                       (size_t)sym0_off + (size_t)AR8030_DL_SYMBOLS * AR8030_SYM_5M <= n_out);

    int beacon_ok = 0;
    int mac_cnt = 0;
    int n_ds = 0;
    int burst_mcs = -1;

    if (have_full27 && (rx->l1_ok || have_wide)) {
        n_ds = (int)AR8030_DL_DATA_SYMBOLS;
        const ar8030_cf *ant_in[AR8030_MAX_ANT] = { rx->cf_buf, NULL, NULL, NULL };
        double e_l1 = (double)eps + (double)best_kcfo;
        double e_w2 = e_l1 - 1.0;

        ar8030_cf *S_l1   = NULL;
        ar8030_cf *Y_l1   = NULL;
        ar8030_cf *Z_l1   = NULL;
        ar8030_cf *all_l1 = NULL;
        int differ = 0, astray = 0, l1_sign_known = 0;
        int try_wide = !rx->l1_ok;

        if (rx->l1_ok) {
            S_l1   = malloc((size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M * sizeof(ar8030_cf));
            Y_l1   = malloc((size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M * sizeof(ar8030_cf));
            Z_l1   = malloc((size_t)AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES * sizeof(ar8030_cf));
            all_l1 = malloc((size_t)AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M * sizeof(ar8030_cf));
            if (S_l1 && Y_l1 && Z_l1 && all_l1) {
                ar8030_cf *s_arr[AR8030_MAX_ANT] = { S_l1, NULL, NULL, NULL };
                const ar8030_cf *sc_arr[AR8030_MAX_ANT] = { S_l1, NULL, NULL, NULL };
                float noise_l1[AR8030_MAX_ANT] = { 1e-12f, 0, 0, 0 };
                float sure_l1[AR8030_TONES_5M];
                if (ar8030_extract_symbols_5m(ant_in, 1, n_out, sym0_off, (float)e_l1, s_arr, noise_l1) == 0) {
                    ar8030_mrc_equalize_5m(sc_arr, noise_l1, 1, Y_l1, sure_l1);
                    if (rx->l1_ref_median > 0.0f) {
                        double match = 0.0;
                        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                            ar8030_cf ref = rx->l1.reference[i];
                            if (sqrtf(ref.re * ref.re + ref.im * ref.im) > rx->l1_ref_median) {
                                match += (double)(ref.re * Y_l1[i].re + ref.im * Y_l1[i].im);
                            }
                        }
                        if (match < 0.0) {
                            for (size_t i = 0u; i < (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M; i++) {
                                Y_l1[i].re = -Y_l1[i].re;
                                Y_l1[i].im = -Y_l1[i].im;
                            }
                        }
                        l1_sign_known = 1;
                    }
                    track_l1_5m(Y_l1, rx->l1.tones, Z_l1, all_l1);
                    const int n_tot = (int)AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES;
                    for (int i = 0; i < n_tot; i++) {
                        differ += ((Z_l1[i].re > 0.0f) ^ (Z_l1[i].im > 0.0f) ^ (rx->l1.pattern[i] != 0u));
                    }
                    astray = (differ < n_tot - differ) ? differ : (n_tot - differ);
                    if (have_wide && astray > n_tot / 4) try_wide = 1;
                }
            }
        }

        if (try_wide && have_wide) {
            ar8030_cf *S_w2 = malloc((size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M * sizeof(ar8030_cf));
            ar8030_cf *Y_w2 = malloc((size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M * sizeof(ar8030_cf));
            if (S_w2 && Y_w2) {
                ar8030_cf *s_arr[AR8030_MAX_ANT] = { S_w2, NULL, NULL, NULL };
                const ar8030_cf *sc_arr[AR8030_MAX_ANT] = { S_w2, NULL, NULL, NULL };
                float noise_w2[AR8030_MAX_ANT] = { 1e-12f, 0, 0, 0 };
                float sure_w2[AR8030_TONES_5M];
                if (ar8030_extract_symbols_5m(ant_in, 1, n_out, sym0_off, (float)e_w2, s_arr, noise_w2) == 0) {
                    ar8030_mrc_equalize_5m(sc_arr, noise_w2, 1, Y_w2, sure_w2);
                    int w2_sign_known = 0;
                    if (rx->l1_ok && rx->l1_ref_median > 0.0f) {
                        double match_w = 0.0;
                        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                            ar8030_cf ref = rx->l1.reference[i];
                            int ti = shift_tone_idx((uint16_t)i, +1);
                            if (ti >= 0 && sqrtf(ref.re * ref.re + ref.im * ref.im) > rx->l1_ref_median) {
                                match_w += (double)(ref.re * Y_w2[ti].re + ref.im * Y_w2[ti].im);
                            }
                        }
                        if (match_w < 0.0) {
                            for (size_t i = 0u; i < (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M; i++) {
                                Y_w2[i].re = -Y_w2[i].re;
                                Y_w2[i].im = -Y_w2[i].im;
                            }
                        }
                        w2_sign_known = 1;
                    }

                    const ar8030_wide_layout *cand[FPVOS_WIDE_RATE_COUNT];
                    size_t cand_idx[FPVOS_WIDE_RATE_COUNT];
                    size_t n_cand = 0u;
                    for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
                        if (rx->wide_ok[r]) {
                            cand[n_cand] = &rx->wide[r];
                            cand_idx[n_cand] = r;
                            n_cand++;
                        }
                    }
                    int win_sign = 1;
                    int sel = ar8030_select_wide_layout(cand, n_cand, Y_w2 + AR8030_TONES_5M,
                                                        w2_sign_known, &win_sign);
                    if (sel >= 0) {
                        if (win_sign < 0) {
                            for (size_t i = 0u; i < (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M; i++) {
                                Y_w2[i].re = -Y_w2[i].re;
                                Y_w2[i].im = -Y_w2[i].im;
                            }
                        }
                        size_t r = cand_idx[sel];
                        burst_mcs = rx->wide[r].mcs;
                        decode_wide_burst(rx, r, Y_w2, sure_w2, &mac_cnt);
                    }
                }
            }
            free(S_w2);
            free(Y_w2);
        } else if (rx->l1_ok && Z_l1 && all_l1) {
            burst_mcs = 0;
            decode_l1_tracked(rx, Z_l1, all_l1, differ, l1_sign_known, &beacon_ok, &mac_cnt);
        }

        free(S_l1);
        free(Y_l1);
        free(Z_l1);
        free(all_l1);
    } else {
        /* Partial burst (< 27 symbols): equalize available data symbols via universal pilots. */
        ar8030_cf eq_ds[AR8030_DL_DATA_SYMBOLS][AR8030_TONES_5M];
        int have_ds[AR8030_DL_DATA_SYMBOLS] = { 0 };
        for (int s = 0; s < avail; s++) {
            int ds = s + best_dsoff;
            if (ds < 0 || ds >= (int)AR8030_DL_DATA_SYMBOLS) continue;
            const ar8030_cf *in_a[AR8030_MAX_ANT] = {
                rx->S_best + (size_t)s * AR8030_TONES_5M,
                NULL, NULL, NULL,
            };
            ar8030_pilot_equalize_symbol_5m(in_a, 1,
                                            rx->u_pilots + ds * AR8030_WIDE_PILOTS,
                                            rx->u_signs + ds * AR8030_WIDE_PILOTS,
                                            -1, eq_ds[ds]);
            have_ds[ds] = 1;
            n_ds++;
        }
        if (rx->l1_ok) {
            burst_mcs = 0;
            decode_l1_partial(rx, eq_ds, have_ds, &beacon_ok, &mac_cnt);
        }
    }

    if (rx->cfg.on_burst) {
        fpvos_rx_burst_info info;
        memset(&info, 0, sizeof info);
        info.seq           = rx->burst_seq;
        info.bb28          = ar8030_ticks_to_bb28(onset_tick);
        info.onset_tick64  = onset_tick;
        info.cp_coh        = (float)best_cp_coh;
        info.pcoh          = best_pcoh;
        info.eps           = eps;
        info.k_cfo         = best_kcfo;
        info.ds_off        = best_dsoff;
        info.n_syms        = n_ds;
        info.rhythm_locked = rx->rhythm.locked;
        info.cycle_us      = rx->stats.cycle_us;
        info.rms_us        = rx->stats.rms_us;
        info.beacon_ok     = beacon_ok;
        info.mac_pkts      = mac_cnt;
        info.mcs           = burst_mcs;
        rx->cfg.on_burst(&info, rx->cfg.cb_ctx);
    }
}

static void reset_burst_accum(fpvos_rx *rx) {
    rx->in_burst = 0;
    rx->quiet_blks = 0;
    rx->burst_len = 0u;
    rx->have_preroll = 0;
}

fpvos_rx *fpvos_rx_create(const fpvos_rx_config *cfg) {
    if (!cfg) return NULL;
    fpvos_rx *rx = calloc(1u, sizeof(*rx));
    if (!rx) return NULL;
    rx->cfg = *cfg;
    rx->stats.bb_dt_min_us = 1e9;
    rx->stats.bb_dt_max_us = 0.0;

    int up = 35;
    int down = cfg->mode_2m5 ? 192 : 96;
    rx->fs_out = 15.36e6 * (double)up / (double)down;
    rx->nco_hz = cfg->offset_override ? cfg->offset_hz : (cfg->mode_2m5 ? 240000.0 : 480062.5);

    if (ar8030_resampler_init(&rx->rs, up, down, 16) != 0) {
        free(rx);
        return NULL;
    }
    rx->rs_ok = 1;

    ar8030_gen_pilots_5m(rx->u_pilots, rx->u_signs, NULL);
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        double a = 2.0 * FIQ_PI * (double)ar8030_tone_5m(i) * 16.0 / 512.0;
        rx->prefix_turn[i].re = (float)cos(a);
        rx->prefix_turn[i].im = (float)sin(a);
    }

    if (cfg->mode_2m5) {
        ar8030_rhythm_init(&rx->rhythm, 11267.8, 6596.0, 0.0);
    } else {
        ar8030_rhythm_init(&rx->rhythm, 0.0, 0.0, 0.0);
    }

    if (ar8030_stream_init(&rx->vstream, cfg->on_au, cfg->on_damage, cfg->cb_ctx) == 0) {
        rx->vstream_ok = 1;
    }
    ar8030_osd_init(&rx->osd);

    /* Optional external layouts: base rate (wifi.layout) + faster rates
     * (wifi3.layout, wifi5.layout, wifi6.layout) + LDPC maps (wifi3.ldpc, wifi6.ldpc). */
    if (cfg->assets_dir && *cfg->assets_dir) {
        char path[512];
        char loaded[256];
        size_t lpos = 0u;
        loaded[0] = '\0';

        snprintf(path, sizeof path, "%s/wifi.layout", cfg->assets_dir);
        if (ar8030_base_layout_load(&rx->l1, path) == 0) {
            rx->l1_ok = 1;
            rx->l1_ref_median = compute_ref_median(rx->l1.reference);
            lpos += (size_t)snprintf(loaded + lpos, sizeof(loaded) - lpos, "wifi.layout");
        }
        for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
            int mcs = k_wide_mcs[r];
            snprintf(path, sizeof path, "%s/wifi%d.layout", cfg->assets_dir, mcs);
            if (ar8030_wide_layout_load(&rx->wide[r], path) == 0) {
                rx->wide_ok[r] = 1;
                lpos += (size_t)snprintf(loaded + lpos, sizeof(loaded) - lpos,
                                         "%swifi%d.layout", lpos ? ", " : "", mcs);
            }
            if (mcs == 3 || mcs == 6) {
                snprintf(path, sizeof path, "%s/wifi%d.ldpc", cfg->assets_dir, mcs);
                if (ar8030_ldpc_map_load(&rx->ldpc_map[r], path) == 0) {
                    size_t n_votes = 2u * (size_t)rx->ldpc_map[r].words * AR8030_LDPC_CHECKS;
                    rx->ldpc_st[r].votes = calloc(n_votes, sizeof(int8_t));
                    if (rx->ldpc_st[r].votes) {
                        rx->ldpc_ok[r] = 1;
                        lpos += (size_t)snprintf(loaded + lpos, sizeof(loaded) - lpos,
                                                 "%swifi%d.ldpc", lpos ? ", " : "", mcs);
                    } else {
                        ar8030_ldpc_map_free(&rx->ldpc_map[r]);
                    }
                }
            }
        }
        fprintf(stderr, "fpvos_rx: loaded tables from %s: %s\n",
                cfg->assets_dir, lpos ? loaded : "(none)");
    }

    rx->recent_data = calloc(FPVOS_RECENT_CAP, AR8030_WIDE_MAX_PAYLOAD);
    rx->burst_iq    = malloc(FIQ_MAX_BURST_SAMPLES * sizeof(ar8030_ci16));
    rx->work_iq     = malloc(FIQ_MAX_BURST_SAMPLES * sizeof(ar8030_ci16));
    rx->cf_cap      = (size_t)(((uint64_t)FIQ_MAX_BURST_SAMPLES * (uint64_t)up) / (uint64_t)down) + 128u;
    rx->cf_buf      = calloc(rx->cf_cap, sizeof(ar8030_cf));
    rx->pw_buf      = calloc(rx->cf_cap, sizeof(double));
    rx->S_tmp       = calloc(32u * AR8030_TONES_5M, sizeof(ar8030_cf));
    rx->S_best      = calloc(32u * AR8030_TONES_5M, sizeof(ar8030_cf));
    if (!rx->recent_data || !rx->burst_iq || !rx->work_iq || !rx->cf_buf ||
        !rx->pw_buf || !rx->S_tmp || !rx->S_best) {
        fpvos_rx_destroy(rx);
        return NULL;
    }
    return rx;
}

void fpvos_rx_destroy(fpvos_rx *rx) {
    if (!rx) return;
    if (rx->rs_ok) ar8030_resampler_free(&rx->rs);
    if (rx->l1_ok) ar8030_base_layout_free(&rx->l1);
    for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
        if (rx->wide_ok[r]) ar8030_wide_layout_free(&rx->wide[r]);
        if (rx->ldpc_ok[r]) ar8030_ldpc_map_free(&rx->ldpc_map[r]);
        free(rx->ldpc_st[r].votes);
    }
    if (rx->vstream_ok) ar8030_stream_free(&rx->vstream);
    free(rx->recent_data);
    free(rx->burst_iq);
    free(rx->work_iq);
    free(rx->cf_buf);
    free(rx->pw_buf);
    free(rx->S_tmp);
    free(rx->S_best);
    free(rx);
}

int64_t fpvos_rx_host_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000 + (int64_t)ts.tv_nsec;
}

/* Host time since the last valid slot, in 122.88 MHz ticks. */
static int64_t ticks_since_slot(const fpvos_rx *rx, int64_t now_ns) {
    return (int64_t)((double)(now_ns - rx->last_host_ns) * 0.12288);
}

int fpvos_rx_unwrap_now(const fpvos_rx *rx, uint32_t lin, int64_t *tick64) {
    if (!rx || !tick64 || !rx->have_seq) return -1;
    *tick64 = ar8030_unwrap_lin(lin, rx->last_tick122, ticks_since_slot(rx, fpvos_rx_host_ns()));
    return 0;
}

int fpvos_rx_push_slot(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES]) {
    return fpvos_rx_push_slot_at(rx, slot, fpvos_rx_host_ns());
}

int fpvos_rx_push_slot_at(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES], int64_t now_ns) {
    if (!rx || !slot) return -1;

    uint32_t seq_head = rd_le32(slot + 0u);
    uint32_t magic    = rd_le32(slot + 4u);
    uint32_t seq      = rd_le32(slot + 8u);
    uint32_t bb28     = rd_le32(slot + 12u);
    uint32_t pay_len  = rd_le32(slot + 28u);
    uint32_t seq_tail = rd_le32(slot + (S2_FIQ_SLOT_BYTES - 4u));

    if (magic != S2_FIQ_MAGIC || seq_head == 0u || seq_head != seq ||
        seq_tail != seq || pay_len != S2_FIQ_PAYLOAD_BYTES) {
        rx->stats.slots_bad++;
        reset_burst_accum(rx);
        return -1;
    }

    int64_t slot_tick122 = 0;
    if (!rx->have_seq) {
        slot_tick122 = (int64_t)ar8030_bb28_to_ticks(bb28);
        rx->have_seq = 1;
    } else {
        int32_t dseq = (int32_t)(seq - rx->last_seq);
        int32_t dticks = ar8030_bb28_diff_ticks(bb28, rx->last_bb28);
        slot_tick122 = rx->last_tick122 + (int64_t)dticks;
        if (dseq == 1) {
            double dt_us = (double)dticks / AR8030_S2_TICKS_PER_US;
            if (dt_us < rx->stats.bb_dt_min_us) rx->stats.bb_dt_min_us = dt_us;
            if (dt_us > rx->stats.bb_dt_max_us) rx->stats.bb_dt_max_us = dt_us;
            rx->stats.bb_dt_sum_us += dt_us;
            rx->stats.bb_dt_count++;
        } else {
            /* The baseband timer wraps every 1.024 s and the stream can pause for longer (between
             * stream blocks): count the missed wraps on the host clock. */
            slot_tick122 = ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), rx->last_tick122,
                                             ticks_since_slot(rx, now_ns));
            if (dseq > 1) rx->stats.slots_dropped += (uint64_t)(dseq - 1);
            reset_burst_accum(rx);
        }
    }
    rx->last_seq     = seq;
    rx->last_bb28    = bb28;
    rx->last_tick122 = slot_tick122;
    rx->last_host_ns = now_ns;
    rx->stats.slots_ok++;

    /* Track per-bank sample freshness (32-byte fingerprint at sample 1024) */
    uint32_t src_bank = rd_le32(slot + 20u);
    const uint8_t *sig = slot + 64u + 4096u;
    int bidx = -1;
    for (int i = 0; i < rx->bank_cnt; i++) {
        if (rx->bank_addr[i] == src_bank) { bidx = i; break; }
    }
    if (bidx < 0 && rx->bank_cnt < 8) {
        bidx = rx->bank_cnt++;
        rx->bank_addr[bidx] = src_bank;
        memcpy(rx->bank_sig[bidx], sig, 32u);
        rx->stats.slots_fresh++;
    } else if (bidx >= 0) {
        if (memcmp(rx->bank_sig[bidx], sig, 32u) != 0) {
            memcpy(rx->bank_sig[bidx], sig, 32u);
            rx->stats.slots_fresh++;
        }
    }

    /* Payload starts at byte 64: 15,360 complex int16 (I, Q) = 10 x 100 us sub-blocks.
     * L1C stamps bb28 upon RXDFE bank completion (end of the 1.000 ms DMA), so sample 0
     * of this slot starts at slot_tick122 - 122,880 ticks.
     * Subtract any slot DC offset (measured past the 32-sample RXDFE DCOC transient). */
    const ar8030_ci16 *raw_iq = (const ar8030_ci16 *)(const void *)(slot + 64u);
    int64_t sum_i = 0, sum_q = 0;
    for (size_t k = 128u; k < FIQ_SAMPLES_PER_SLOT; k += 8u) {
        sum_i += raw_iq[k].i;
        sum_q += raw_iq[k].q;
    }
    const int64_t dc_n = (int64_t)((FIQ_SAMPLES_PER_SLOT - 128u) / 8u);
    int32_t dc_i = (int32_t)(sum_i / dc_n);
    int32_t dc_q = (int32_t)(sum_q / dc_n);
    const ar8030_ci16 *iq = raw_iq;
    if (dc_i > 2 || dc_i < -2 || dc_q > 2 || dc_q < -2) {
        for (size_t k = 0u; k < FIQ_SAMPLES_PER_SLOT; k++) {
            int32_t ii = (int32_t)raw_iq[k].i - dc_i;
            int32_t qq = (int32_t)raw_iq[k].q - dc_q;
            rx->slot_iq[k].i = (int16_t)(ii > 32767 ? 32767 : (ii < -32768 ? -32768 : ii));
            rx->slot_iq[k].q = (int16_t)(qq > 32767 ? 32767 : (qq < -32768 ? -32768 : qq));
        }
        iq = rx->slot_iq;
    }
    const size_t max_burst = rx->cfg.mode_2m5 ? (72u * FIQ_SUBBLK_SAMPLES)
                                              : (42u * FIQ_SUBBLK_SAMPLES);

    for (size_t b = 0; b < FIQ_SUBBLKS_PER_SLOT; b++) {
        const ar8030_ci16 *blk = iq + b * FIQ_SUBBLK_SAMPLES;
        int64_t blk_tick = (slot_tick122 - 122880) + (int64_t)(b * 12288u);

        /* Fast stride-4 power & peak scan (384 complex samples per 100 us) */
        double psum = 0.0;
        for (size_t k = 0; k < FIQ_SUBBLK_SAMPLES; k += 4u) {
            int32_t ii = blk[k].i, qq = blk[k].q;
            int32_t ai = ii < 0 ? -ii : ii;
            int32_t aq = qq < 0 ? -qq : qq;
            if (ai > rx->stats.peak_iq) rx->stats.peak_iq = ai;
            if (aq > rx->stats.peak_iq) rx->stats.peak_iq = aq;
            psum += (double)ii * (double)ii + (double)qq * (double)qq;
        }
        double blk_pwr = psum / (double)(FIQ_SUBBLK_SAMPLES / 4u);

        if (!rx->noise_init) {
            rx->noise_pwr = blk_pwr;
            rx->noise_init = 1;
        } else if (blk_pwr < rx->noise_pwr) {
            /* Track downward immediately so starting mid-burst never traps noise_pwr high */
            rx->noise_pwr = 0.5 * rx->noise_pwr + 0.5 * blk_pwr;
        } else if (!rx->in_burst && blk_pwr < rx->noise_pwr * 3.0) {
            rx->noise_pwr += 0.02 * (blk_pwr - rx->noise_pwr);
        }
        rx->stats.noise_pwr = rx->noise_pwr;

        double on_thr  = rx->noise_pwr * 4.5;
        if (on_thr < 256.0) on_thr = 256.0;
        double off_thr = rx->noise_pwr * 2.2;
        if (off_thr < 128.0) off_thr = 128.0;

        if (!rx->in_burst) {
            if (blk_pwr > on_thr) {
                rx->in_burst = 1;
                rx->quiet_blks = 0;
                rx->burst_len = 0u;
                rx->burst_seq = seq;
                if (rx->have_preroll) {
                    memcpy(rx->burst_iq, rx->preroll, FIQ_SUBBLK_SAMPLES * sizeof(ar8030_ci16));
                    rx->burst_len = FIQ_SUBBLK_SAMPLES;
                    rx->burst_tick122 = rx->preroll_tick122;
                } else {
                    rx->burst_tick122 = blk_tick;
                }
                memcpy(rx->burst_iq + rx->burst_len, blk, FIQ_SUBBLK_SAMPLES * sizeof(ar8030_ci16));
                rx->burst_len += FIQ_SUBBLK_SAMPLES;
            } else {
                memcpy(rx->preroll, blk, FIQ_SUBBLK_SAMPLES * sizeof(ar8030_ci16));
                rx->preroll_tick122 = blk_tick;
                rx->have_preroll = 1;
            }
        } else {
            if (rx->burst_len + FIQ_SUBBLK_SAMPLES <= FIQ_MAX_BURST_SAMPLES) {
                memcpy(rx->burst_iq + rx->burst_len, blk, FIQ_SUBBLK_SAMPLES * sizeof(ar8030_ci16));
                rx->burst_len += FIQ_SUBBLK_SAMPLES;
            }
            if (blk_pwr < off_thr) {
                rx->quiet_blks++;
            } else {
                rx->quiet_blks = 0;
            }
            if (rx->quiet_blks >= 3 || rx->burst_len >= max_burst) {
                dispatch_burst(rx);
                memcpy(rx->preroll, blk, FIQ_SUBBLK_SAMPLES * sizeof(ar8030_ci16));
                rx->preroll_tick122 = blk_tick;
                rx->have_preroll = 1;
            }
        }
    }
    return 0;
}

void fpvos_rx_flush(fpvos_rx *rx) {
    if (!rx) return;
    if (rx->in_burst && rx->burst_len > 0u) {
        dispatch_burst(rx);
    }
    reset_burst_accum(rx);
}

void fpvos_rx_get_stats(const fpvos_rx *rx, fpvos_rx_stats *out) {
    if (!rx || !out) return;
    *out = rx->stats;
    if (out->bb_dt_count == 0u) out->bb_dt_min_us = 0.0;
}

const ar8030_rhythm_tracker *fpvos_rx_rhythm(const fpvos_rx *rx) {
    return rx ? &rx->rhythm : NULL;
}

const ar8030_osd_parser *fpvos_rx_osd(const fpvos_rx *rx) {
    return rx ? &rx->osd : NULL;
}

void fpvos_rx_pack_slot(uint8_t slot_out[S2_FIQ_SLOT_BYTES],
                        uint32_t seq, uint32_t bb28, uint32_t ant,
                        const ar8030_ci16 samples[S2_FIQ_PAYLOAD_BYTES / 4u]) {
    if (!slot_out) return;
    memset(slot_out, 0, S2_FIQ_SLOT_BYTES);
    wr_le32(slot_out + 0u, seq);
    wr_le32(slot_out + 4u, S2_FIQ_MAGIC);
    wr_le32(slot_out + 8u, seq);
    wr_le32(slot_out + 12u, bb28);
    wr_le32(slot_out + 24u, ant);
    wr_le32(slot_out + 28u, S2_FIQ_PAYLOAD_BYTES);
    if (samples) {
        memcpy(slot_out + 64u, samples, S2_FIQ_PAYLOAD_BYTES);
    }
    wr_le32(slot_out + (S2_FIQ_SLOT_BYTES - 4u), seq);
}
