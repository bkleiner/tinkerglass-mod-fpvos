/*
 * ar8030_dsp_rx.h — AR8030/fpvOS baseband DSP RX & direct TX OFDM primitives.
 *
 * Implements the full fixed-point-ready baseband chain designed for the
 * Sparrow2 (C5) CEVA-XC DSP (15.36 MS/s native, up to 4 RX antennas):
 *   1. Rational polyphase FIR resampler (Q15 taps):
 *        - 35/96: 15.36 MS/s -> 5.6 MS/s  (5 MHz downlink)
 *        - 35/48: 15.36 MS/s -> 11.2 MS/s (10 MHz downlink)
 *        - 7/25:  20.00 MS/s -> 5.6 MS/s  (offline fpvDROID capture replay)
 *   2. Cyclic-prefix autocorrelation timing + fractional CFO estimation
 *   3. Radix-2 512-pt / 1024-pt complex FFT & IFFT
 *   4. Up to 4-antenna MRC channel estimation & equalization (header symbols 1..2)
 *   5. AR8030W2 layout + AR8030C1 LDPC map loaders & QPSK/16-QAM soft demod
 *   6. Direct 512-pt IFFT uplink burst synthesizer (14 x 216 tones, CP=32)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_DSP_RX_H
#define FPVOS_AR8030_DSP_RX_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AR8030_MAX_ANT          4
#define AR8030_WIDE_DATA_TONES  384
#define AR8030_WIDE_PILOTS      24
#define AR8030_WIDE_MAX_PAYLOAD 1116
#define AR8030_LDPC_MAX_WORDS   16

typedef struct {
    float re;
    float im;
} ar8030_cf;

typedef struct {
    int16_t i;
    int16_t q;
} ar8030_ci16;

/* Rational polyphase FIR resampler with Q15 taps (CEVA-XC DMEM layout). */
typedef struct {
    int      up;
    int      down;
    int      taps_per_phase;
    int      half_taps;
    int16_t *phase_q15; /* [up * taps_per_phase] */
} ar8030_resampler;

int    ar8030_resampler_init(ar8030_resampler *r, int up, int down, int taps_per_phase);
void   ar8030_resampler_free(ar8030_resampler *r);
/* Resample complex int16 I/Q (e.g. Sparrow2 RXDFE) into complex float at target rate.
 * Returns number of output samples written. */
size_t ar8030_resample_ci16_to_cf(const ar8030_resampler *r,
                                  const ar8030_ci16 *in, size_t in_len,
                                  ar8030_cf *out, size_t out_cap);

/* Radix-2 in-place complex FFT / IFFT (n must be power of two, <= 2048). */
void ar8030_fft(ar8030_cf *x, int n);
void ar8030_ifft(ar8030_cf *x, int n);

/* Map used-tone index i (0..431) <-> signed subcarrier (-216..+216, skipping 0). */
static inline int ar8030_tone_5m(int i) {
    return (i < 216) ? (i - 216) : (i - 215);
}

/* Cyclic-prefix autocorrelation across 1..4 antennas (symbols 1..26).
 * Searches [search_start, search_start + search_len) and outputs best offset + fractional CFO eps. */
int ar8030_cp_sync_5m(const ar8030_cf *const ant[AR8030_MAX_ANT], int n_ant, size_t ant_len,
                      int search_start, int search_len,
                      int *out_offset, float *out_eps);

/* Extract all 27 OFDM symbols x 432 used tones for each antenna, applying CFO correction
 * and half-CP phase derotation. Also estimates per-antenna noise variance from guard bins. */
int ar8030_extract_symbols_5m(const ar8030_cf *const ant[AR8030_MAX_ANT], int n_ant, size_t ant_len,
                              int sym0_offset, float eps,
                              ar8030_cf *sym_out[AR8030_MAX_ANT], /* each [27 * 432] */
                              float noise_out[AR8030_MAX_ANT]);

/* Multi-antenna (1..4) MRC equalization using BPSK header symbols 1 and 2.
 * Writes equalized symbols Y[27 * 432] and per-tone SNR weights sure[432]. */
void ar8030_mrc_equalize_5m(const ar8030_cf *const sym_in[AR8030_MAX_ANT],
                            const float noise[AR8030_MAX_ANT], int n_ant,
                            ar8030_cf y_out[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                            float sure_out[AR8030_TONES_5M]);

/* AR8030W2 layout (5 MHz MCS 3/5/6) */
typedef struct {
    uint16_t at;
    uint8_t  bit;
} ar8030_hdr_mark;

typedef struct {
    int              mcs;
    int              bits_per_tone; /* 2 = QPSK, 4 = 16-QAM */
    int              payload_bytes;
    uint16_t         tones[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    uint16_t         pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t           signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    ar8030_hdr_mark *header;
    size_t           header_count;
    uint16_t        *bit_at;        /* [payload_bytes * 8] */
    uint8_t         *bit_inv[2];    /* [2][payload_bytes * 8] */
} ar8030_wide_layout;

int  ar8030_wide_layout_load(ar8030_wide_layout *l, const char *path);
void ar8030_wide_layout_free(ar8030_wide_layout *l);
size_t ar8030_wide_layout_apply(const ar8030_wide_layout *l, int block,
                                const uint8_t *block_bits,
                                uint8_t payload[AR8030_WIDE_MAX_PAYLOAD]);

/* AR8030C1 LDPC codeword bit-map loader (used with ar8030_ldpc_decode_word). */
typedef struct {
    int       words;
    uint16_t *map; /* [words * AR8030_LDPC_N] */
} ar8030_ldpc_map;

int  ar8030_ldpc_map_load(ar8030_ldpc_map *m, const char *path);
void ar8030_ldpc_map_free(ar8030_ldpc_map *m);

/* Direct Sparrow2 uplink burst synthesis (no 802.11n spoofing):
 * Maps 14 symbols x 216 tones onto 512-pt IFFT + 32-sample CP at 5.6 MS/s.
 * `tone_bins`: 216 signed subcarrier indices in [-255..+255].
 * `symbols`: [14 * 216] complex tone values.
 * `out`: [14 * 544] time-domain complex baseband samples. */
void ar8030_synth_uplink_symbols(const int16_t tone_bins[AR8030_UL_TONES],
                                 const ar8030_cf symbols[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES],
                                 ar8030_cf out[AR8030_UL_DATA_SYMBOLS * AR8030_SYM_5M]);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR8030_DSP_RX_H */
