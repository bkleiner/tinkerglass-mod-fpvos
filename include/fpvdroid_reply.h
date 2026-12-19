/*
 * fpvdroid_reply.h — Turn fpvDROID recorded reply bodies into Sparrow2 uplink IQ (15.4375 MS/s).
 *
 * fpvDROID (apoorv1in/fpvDROID) answers an fpvOS air unit with 802.11n frames (20 MHz,
 * MCS7, short GI, BCC) whose data-portion waveform imitates a recorded goggles reply
 * inside the band 2.3..5.5 MHz above the Wi-Fi channel centre. Its join/bind/cmd files
 * are concatenations of 15,374-byte frame bodies, one per TDD cycle.
 *
 * This module re-runs the standard IEEE 802.11n HT-mixed TX data path on each body
 * (SERVICE + MAC header + body + FCS, scrambler, K=7 BCC, 5/6 puncture, interleaver,
 * 64-QAM, pilots, 64-pt IFFT, 8-sample GI), keeps only the AR8030 reply band, and
 * resamples 20 -> 15.4375 MS/s onto the Sparrow2 LO. The bodies themselves are runtime
 * assets (never committed): they encode another goggles' identity.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_FPVDROID_REPLY_H
#define FPVOS_FPVDROID_REPLY_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_dsp_rx.h" /* ar8030_ci16 */

#ifdef __cplusplus
extern "C" {
#endif

#define FPVDROID_BODY_BYTES     15374u  /* one prepared 20 MHz frame body */
#define FPVDROID_HDR_BYTES      24u     /* fixed 802.11 data header fpvDROID prepends */
#define FPVDROID_PSDU_BYTES     (FPVDROID_HDR_BYTES + FPVDROID_BODY_BYTES + 4u)
#define FPVDROID_DATA_SYMS      474u    /* HT data symbols (472 cover the 34,000-sample burst) */
#define FPVDROID_SYM_SAMPLES    72u     /* 64 + 8 (short GI) @ 20 MS/s */
#define FPVDROID_WIFI_SAMPLES   (FPVDROID_DATA_SYMS * FPVDROID_SYM_SAMPLES)
#define FPVDROID_REPLY_LEAD     300u    /* body burst begins 15 us (300 @ 20 MS/s) before reply energy onset */
/* Reply = ~83 us synchronisation preamble + 16 OFDM symbols (2 header + 14 data, 544 @ 5.6 MS/s).
 * The first OFDM symbol sits 747 samples @ 5.6 MS/s after the carrier's analysis origin, i.e.
 * ~83 us after energy onset; the burst therefore ends ~1638 us after onset. */
#define FPVDROID_REPLY_US       1640.0

/* Output window at FPVDROID_TX_FS_HZ: starts FPVDROID_OUT_LEAD_US before the reply energy onset,
 * i.e. it must reach the air at (downlink burst start + 3298 us - FPVDROID_OUT_LEAD_US). */
#define FPVDROID_OUT_LEAD_US    5.0
#define FPVDROID_OUT_SAMPLES    25600u  /* 1.6583 ms = 25 x 1024: 5 us lead + 1640 us reply + ~13 us tail */
/* Rate at which TXDFE0 really plays SHARERAM samples on Goggles 3: the AFE TX DAC runs at 247 MHz
 * (26 MHz x 19 / 2), not 245.76 MHz, and our descriptor interpolates 16x without fractional
 * resampling. Measured on air: 15.36 MS/s data played 0.499 % fast (247 / 245.76 = 1.00505). */
#define FPVDROID_TX_FS_HZ       (247.0e6 / 16.0)

typedef struct {
    double chan_off_hz;  /* fpvOS channel minus Wi-Fi centre: 4e6 (join.bin), 5e6 (join5), 3e6 (join3) */
    double dl_hz;        /* where the downlink centre sits in S2 baseband (RX NCO = -dl_hz), e.g. -480062.5 */
    double ul_rel_hz;    /* uplink centre minus downlink centre; fpvDROID recordings: +77 kHz */
    float  target_rms;   /* output RMS in 12-bit TXDFE int16 counts (default 500, clamped +-2047) */
    int    conj;         /* nonzero: mirror spectrum (if TXDFE I/Q polarity turns out swapped) */
} fpvdroid_reply_cfg;

void fpvdroid_reply_default_cfg(fpvdroid_reply_cfg *cfg);

/* 802.11n data-portion waveform of one body at 20 MS/s (complex float interleaved I,Q;
 * FPVDROID_WIFI_SAMPLES pairs). Sample 0 is the first HT data symbol. Returns 0 on success. */
int fpvdroid_body_to_wifi(const uint8_t body[FPVDROID_BODY_BYTES], float *iq20_out);

/* One body -> FPVDROID_OUT_SAMPLES Sparrow2 TX samples (reply band only),
 * starting FPVDROID_OUT_LEAD_US before the reply onset. Returns samples written or 0. */
size_t fpvdroid_body_to_s2(const uint8_t body[FPVDROID_BODY_BYTES],
                           const fpvdroid_reply_cfg *cfg,
                           ar8030_ci16 *out, size_t out_cap);

/* Any 20 MS/s Wi-Fi-frame waveform (sample 0 = body burst start) -> S2 TX window. */
size_t fpvdroid_wifi_to_s2(const float *iq20, size_t n20,
                           const fpvdroid_reply_cfg *cfg,
                           ar8030_ci16 *out, size_t out_cap);

/* Reply file (join.bin, bind.bin, cmd-*.bin). */
typedef struct {
    uint8_t *data;
    size_t   count;  /* number of bodies */
} fpvdroid_reply_file;

int  fpvdroid_reply_file_load(const char *path, fpvdroid_reply_file *f);
void fpvdroid_reply_file_free(fpvdroid_reply_file *f);
static inline const uint8_t *fpvdroid_reply_body(const fpvdroid_reply_file *f, size_t i) {
    return f->data + i * FPVDROID_BODY_BYTES;
}

/* Precomputed S2 IQ cache (<bodies>.s2iq): 64-byte header (magic, count, samples, cfg) followed
 * by count x FPVDROID_OUT_SAMPLES ci16. Synthesis costs tens of ms per reply on the goggles' A55,
 * far above the 5.6 ms TDD cycle, so live replay always reads from the cache. */
typedef struct {
    void              *map;
    size_t             map_len;
    size_t             count;
    const ar8030_ci16 *iq;
} fpvdroid_reply_cache;

/* Synthesize all bodies of f with cfg into path using n_threads workers. Returns 0 on success. */
int  fpvdroid_reply_cache_build(const char *path, const fpvdroid_reply_file *f,
                                const fpvdroid_reply_cfg *cfg, int n_threads);
/* Map an existing cache; fails (-1) unless it matches f's reply count and cfg exactly. */
int  fpvdroid_reply_cache_open(const char *path, const fpvdroid_reply_file *f,
                               const fpvdroid_reply_cfg *cfg, fpvdroid_reply_cache *c);
void fpvdroid_reply_cache_close(fpvdroid_reply_cache *c);
static inline const ar8030_ci16 *fpvdroid_reply_cache_get(const fpvdroid_reply_cache *c, size_t i) {
    return c->iq + i * FPVDROID_OUT_SAMPLES;
}

/* Exposed for unit tests. */
uint32_t fpvdroid_crc32(const uint8_t *p, size_t n);
void     fpvdroid_pilot_polarity(int8_t out[127]);
void     fpvdroid_ht20_interleave_perm(uint16_t perm[312]);

#ifdef __cplusplus
}
#endif
#endif
