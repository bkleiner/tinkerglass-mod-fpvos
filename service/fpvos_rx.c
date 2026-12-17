/*
 * fpvos_rx.c — Continuous 1 kHz FIQ1 streaming receiver & AR8030 burst decoder.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FIQ_SAMPLES_PER_SLOT  (S2_FIQ_PAYLOAD_BYTES / 4u) /* 15,360 samples = 1.000 ms */
#define FIQ_SUBBLK_SAMPLES    1536u                       /* 100 us @ 15.36 MS/s */
#define FIQ_SUBBLKS_PER_SLOT  10u
#define FIQ_MAX_BURST_SAMPLES (122880u)                   /* 8.000 ms max window */
#define FIQ_PI                3.14159265358979323846

#define AR8030_PORT_VIDEO     0x03u
#define AR8030_PORT_OSD       0x04u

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
    ar8030_wide_layout    w2;
    int                   w2_ok;
    ar8030_ldpc_map       ldpc_map;
    int                   ldpc_ok;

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

static void try_route_mac_payload(fpvos_rx *rx, const uint8_t *buf, size_t len, int *mac_cnt) {
    if (!buf || len < 10u || buf[0] != OPEN8030_MAC_MAGIC) return;
    open8030_mac_packet pkt;
    if (open8030_mac_parse(buf, len, &pkt) != 0) return;

    rx->stats.mac_pkts++;
    if (mac_cnt) (*mac_cnt)++;
    if (rx->cfg.on_mac) rx->cfg.on_mac(&pkt, rx->cfg.cb_ctx);

    for (uint8_t i = 0; i < pkt.payload_count; i++) {
        const open8030_payload *pl = &pkt.payloads[i];
        if (!pl->data || pl->length == 0u) continue;
        if (pl->port == AR8030_PORT_VIDEO && rx->vstream_ok) {
            rx->stats.video_bytes += pl->length;
            uint64_t before = rx->vstream.frames_out;
            ar8030_stream_push(&rx->vstream, pl->data, pl->length);
            if (rx->vstream.frames_out > before) {
                rx->stats.video_frames += (rx->vstream.frames_out - before);
            }
        } else if (pl->port == AR8030_PORT_OSD) {
            if (ar8030_osd_push(&rx->osd, pl->data, pl->length) > 0) {
                rx->stats.osd_screens = rx->osd.screen.count;
            }
        }
    }
}

static void decode_l1_beacons(fpvos_rx *rx,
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

        uint8_t best_pay[AR8030_BASE_PAYLOAD];
        size_t best_plen = 0u;
        int best_nz = 9999;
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
            size_t plen = ar8030_base_layout_apply(&rx->l1, h, bits, 0, pay);
            int nz = 0;
            for (size_t k = 0; k < AR8030_BASE_PAYLOAD; k++) if (pay[k] != 0u) nz++;
            if (plen > 0u && nz > 0 && nz < best_nz) {
                best_nz = nz;
                best_plen = plen;
                memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
            }
        }
        if (best_plen > 0u) {
            rx->stats.beacons_ok++;
            if (beacon_ok_out) *beacon_ok_out = 1;
            if (rx->cfg.on_beacon) rx->cfg.on_beacon(h, best_pay, best_plen, rx->cfg.cb_ctx);
            try_route_mac_payload(rx, best_pay, best_plen, mac_cnt_out);
        }
    }
}

static void decode_wide_data(fpvos_rx *rx,
                             const ar8030_cf eq_ds[AR8030_DL_DATA_SYMBOLS][AR8030_TONES_5M],
                             const int have_ds[AR8030_DL_DATA_SYMBOLS],
                             int *mac_cnt_out) {
    if (!rx->w2_ok) return;
    for (int ds = 0; ds < (int)AR8030_DL_DATA_SYMBOLS; ds++) {
        if (!have_ds[ds]) return;
    }

    ar8030_cf y_full[AR8030_DL_SYMBOLS * AR8030_TONES_5M];
    memset(y_full, 0, sizeof y_full);
    for (int ds = 0; ds < (int)AR8030_DL_DATA_SYMBOLS; ds++) {
        memcpy(&y_full[(ds + 3) * (int)AR8030_TONES_5M], eq_ds[ds],
               AR8030_TONES_5M * sizeof(ar8030_cf));
    }
    float sure[AR8030_TONES_5M];
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) sure[i] = 1.0f;

    size_t bbits_len = (size_t)12 * AR8030_WIDE_DATA_TONES * (size_t)rx->w2.bits_per_tone;
    size_t bbytes = (bbits_len + 7u) / 8u;
    uint8_t *bb[2] = { calloc(bbytes, 1u), calloc(bbytes, 1u) };
    int8_t  *ss[2] = { calloc(bbits_len, 1u), calloc(bbits_len, 1u) };
    int bad[2] = { 0, 0 };
    if (bb[0] && bb[1] && ss[0] && ss[1]) {
        ar8030_demod_wide_5m(y_full, sure, rx->w2.tones, rx->w2.pilots, rx->w2.signs,
                             rx->w2.bits_per_tone, bb, ss, bad);
        for (int blk = 0; blk < 2; blk++) {
            if (rx->ldpc_ok) {
                for (int w = 0; w < rx->ldpc_map.words; w++) {
                    const uint16_t *wmap = rx->ldpc_map.map + (size_t)w * AR8030_LDPC_N;
                    int16_t llr[AR8030_LDPC_N];
                    uint8_t dec[AR8030_LDPC_N];
                    for (int k = 0; k < AR8030_LDPC_N; k++) {
                        uint16_t bi = wmap[k];
                        /* soft_out > 0 means bit 1; ar8030_ldpc_decode_word expects > 0 = bit 0 */
                        llr[k] = (bi < bbits_len) ? (int16_t)(-ss[blk][bi]) : 0;
                    }
                    if (ar8030_ldpc_decode_word(llr, NULL, 0, dec, NULL) == 0) {
                        for (int k = 0; k < AR8030_LDPC_N; k++) {
                            uint16_t bi = wmap[k];
                            if (bi >= bbits_len) continue;
                            if (dec[k]) bb[blk][bi >> 3] |= (uint8_t)(0x80u >> (bi & 7));
                            else        bb[blk][bi >> 3] &= (uint8_t)~(0x80u >> (bi & 7));
                        }
                    }
                }
            }
            uint8_t pay[AR8030_WIDE_MAX_PAYLOAD];
            size_t plen = ar8030_wide_layout_apply(&rx->w2, blk, bb[blk], pay);
            if (plen > 0u) try_route_mac_payload(rx, pay, plen, mac_cnt_out);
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

    /* Update 122.88 MHz TDD rhythm tracker */
    double ds0_off = (double)best_o - (double)best_dsoff * (double)AR8030_SYM_5M;
    ar8030_ul_mode ul_mode = rx->cfg.mode_2m5 ? AR8030_UL_MODE_2M5 : AR8030_UL_MODE_5M;
    int64_t onset_tick = ar8030_burst_tick_from_sym0(rx->burst_tick122, ds0_off, ul_mode);
    (void)ar8030_rhythm_observe_u64(&rx->rhythm, onset_tick);
    rx->stats.rhythm_locked = rx->rhythm.locked;
    rx->stats.cycle_us      = rx->rhythm.cycle_ticks / AR8030_S2_TICKS_PER_US;
    rx->stats.rms_us        = rx->rhythm.rms_us;

    /* Equalize all available data symbols via the 24 universal pilots */
    ar8030_cf eq_ds[AR8030_DL_DATA_SYMBOLS][AR8030_TONES_5M];
    int have_ds[AR8030_DL_DATA_SYMBOLS] = { 0 };
    int n_ds = 0;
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

    int beacon_ok = 0;
    int mac_cnt = 0;
    decode_wide_data(rx, eq_ds, have_ds, &mac_cnt);
    if (mac_cnt == 0) {
        decode_l1_beacons(rx, eq_ds, have_ds, &beacon_ok, &mac_cnt);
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

    /* Optional external layouts (AR8030L1 + optional AR8030W2/LDPC) */
    if (cfg->assets_dir && *cfg->assets_dir) {
        char path[512];
        snprintf(path, sizeof path, "%s/wifi.layout", cfg->assets_dir);
        if (ar8030_base_layout_load(&rx->l1, path) == 0) rx->l1_ok = 1;
        snprintf(path, sizeof path, "%s/wide.layout", cfg->assets_dir);
        if (ar8030_wide_layout_load(&rx->w2, path) == 0) rx->w2_ok = 1;
        snprintf(path, sizeof path, "%s/wide.ldpc", cfg->assets_dir);
        if (ar8030_ldpc_map_load(&rx->ldpc_map, path) == 0) rx->ldpc_ok = 1;
    }

    rx->burst_iq = malloc(FIQ_MAX_BURST_SAMPLES * sizeof(ar8030_ci16));
    rx->work_iq  = malloc(FIQ_MAX_BURST_SAMPLES * sizeof(ar8030_ci16));
    rx->cf_cap   = (size_t)(((uint64_t)FIQ_MAX_BURST_SAMPLES * (uint64_t)up) / (uint64_t)down) + 128u;
    rx->cf_buf   = calloc(rx->cf_cap, sizeof(ar8030_cf));
    rx->pw_buf   = calloc(rx->cf_cap, sizeof(double));
    rx->S_tmp    = calloc(32u * AR8030_TONES_5M, sizeof(ar8030_cf));
    rx->S_best   = calloc(32u * AR8030_TONES_5M, sizeof(ar8030_cf));
    if (!rx->burst_iq || !rx->work_iq || !rx->cf_buf || !rx->pw_buf || !rx->S_tmp || !rx->S_best) {
        fpvos_rx_destroy(rx);
        return NULL;
    }
    return rx;
}

void fpvos_rx_destroy(fpvos_rx *rx) {
    if (!rx) return;
    if (rx->rs_ok) ar8030_resampler_free(&rx->rs);
    if (rx->l1_ok) ar8030_base_layout_free(&rx->l1);
    if (rx->w2_ok) ar8030_wide_layout_free(&rx->w2);
    if (rx->ldpc_ok) ar8030_ldpc_map_free(&rx->ldpc_map);
    if (rx->vstream_ok) ar8030_stream_free(&rx->vstream);
    free(rx->burst_iq);
    free(rx->work_iq);
    free(rx->cf_buf);
    free(rx->pw_buf);
    free(rx->S_tmp);
    free(rx->S_best);
    free(rx);
}

int fpvos_rx_push_slot(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES]) {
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
            if (dseq > 1) rx->stats.slots_dropped += (uint64_t)(dseq - 1);
            reset_burst_accum(rx);
        }
    }
    rx->last_seq     = seq;
    rx->last_bb28    = bb28;
    rx->last_tick122 = slot_tick122;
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
