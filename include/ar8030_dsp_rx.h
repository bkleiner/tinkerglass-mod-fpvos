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

#include "fpvos_search.h"
#include "fpvos_track.h"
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
#define AR8030_BASE_DATA_TONES  400
#define AR8030_BASE_BLOCK_BITS  (12 * 432)
#define AR8030_BASE_PAYLOAD     260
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

/* Resample complex float baseband (e.g. 5.6 or 2.8 MS/s uplink OFDM) into saturated
 * complex int16 I/Q at target rate (e.g. Sparrow2 15.36 MS/s DAC via 96/35 or 192/35).
 * Multiplies output by `gain` before int16 saturation. Returns number of output samples written. */
size_t ar8030_resample_cf_to_ci16(const ar8030_resampler *r,
                                  const ar8030_cf *in, size_t in_len,
                                  ar8030_ci16 *out, size_t out_cap,
                                  float gain);

/* Mix complex int16 I/Q in-place by exp(+j * 2*pi * freq_hz * n / fs_hz).
 * Used to remove Sparrow2's RFIC LO half-step (+480,062.5 Hz for 5 MHz, +240,000 Hz for 2.5 MHz). */
void ar8030_nco_shift_ci16(ar8030_ci16 *iq, size_t len, double freq_hz, double fs_hz);

/* Receive down-converter: mixes ci16 I/Q by exp(+j*2*pi*nco*n/fs) and resamples by up/down in one pass
 * (Q15; long taps: the channel edge and the adjacent channel's alias are only ~0.8 MHz apart). */
typedef struct {
    int    up, down, taps, half;
    int16_t *h;    /* [up * taps] Q15, each phase in input order */
    int peak;      /* largest |I| or |Q| of the last input */
    int peak_mid;  /* the same over its middle half: our own reply, far louder, can reach into the ends */
    int16_t *work; /* mixed input, one piece at a time: I, then Q */
} ar8030_ddc;

int    ar8030_ddc_init(ar8030_ddc *d, int up, int down, int taps);
void   ar8030_ddc_free(ar8030_ddc *d);

/* The same down-converter for whole 1 ms slots, as the Sparrow2 DSP runs it (dsp/ceva/build_fpvos_dsp.py; this is its
 * bit-exact reference). 11,200 samples at 11.2 MS/s give 5,600 at 5.6, eight times the input's scale, AR8030_SLOT_DELAY_TICKS
 * of the 122.88 MHz timer late. The mixer's 480 kHz is folded into the filter: what is left is a turn by one of 35 fixed angles
 * (rot_re/rot_im, by output index mod 35), done by whoever reads the samples. Before it, DC is still DC.
 * Output order: 10 pieces of 560; in each, output p + 35 n is at [16 p + n]. */
#define AR8030_SLOT_IN        11200
#define AR8030_SLOT_OUT       5600
#define AR8030_SLOT_HIST      64    /* input samples needed ahead of the slot */
#define AR8030_SLOT_TAPS      36
#define AR8030_SLOT_PHASES    35
#define AR8030_SLOT_LANES     16
#define AR8030_SLOT_STEP      70    /* input samples from lane to lane: 35 outputs */
#define AR8030_SLOT_PIECE     (AR8030_SLOT_STEP * AR8030_SLOT_LANES)
#define AR8030_SLOT_DELAY_TICKS 192 /* 17.5 input samples */
#define AR8030_SLOT_DDC_GAIN  8
typedef struct {
    int16_t c_re[AR8030_SLOT_PHASES][AR8030_SLOT_TAPS]; /* conjugated, oldest sample first */
    int16_t c_im[AR8030_SLOT_PHASES][AR8030_SLOT_TAPS];
    int     first[AR8030_SLOT_PHASES];                  /* the oldest sample's place in the piece (can be negative) */
    float   rot_re[AR8030_SLOT_PHASES], rot_im[AR8030_SLOT_PHASES];
} ar8030_slot_ddc;
void   ar8030_slot_ddc_init(ar8030_slot_ddc *d);
/* `in` has AR8030_SLOT_HIST samples of the slot before in front of it. */
void   ar8030_slot_ddc_run(const ar8030_slot_ddc *d, const ar8030_ci16 *in, ar8030_ci16 out[AR8030_SLOT_OUT]);

/* The symbols' transforms as our DSP image makes them (op_bins): a 512-point FFT, 1/AR8030_BINS_SCALE of the sum over the
 * samples as received, less the block's mean, turned by the mixer's last turn and the carrier offset counted from the window's
 * place in the cycle of 35: tab[], for which ar8030_slot_table() does the bridge's part. */
#define AR8030_BINS_SCALE     4
void   ar8030_slot_table(int32_t step, uint32_t tab[FPVOS_TAB_WORDS]);
/* The DSP's job, for tests: `packed` is ar8030_slot_ddc_run()'s block, `time` keeps FPVOS_BINS_HIST samples ahead of it. */
void   ar8030_slot_bins(const uint32_t tab[FPVOS_TAB_WORDS], ar8030_ci16 time[FPVOS_BINS_HIST + AR8030_SLOT_OUT],
                        const ar8030_ci16 packed[AR8030_SLOT_OUT], int first, int count, int place, int words, ar8030_ci16 *bins);
/* The DSP's numbers for finding the air unit (fpvos_search.h), of the samples ar8030_slot_bins() leaves in `time` */
void   ar8030_slot_seek(const ar8030_ci16 time[FPVOS_BINS_HIST + AR8030_SLOT_OUT], uint32_t num[FPVOS_SEEK_WORDS]);
/* The same job goes on to the data bits if it is told to (`words`: the windows then begin at the symbols, not in their
 * prefixes, and the offset takes the tones to their places). ar8030_sym0_words() makes symbol 0's part of the table: `sign` is
 * +-1 or 0 for each tone. ar8030_slot_soft() is the DSP's arithmetic to the bit: soft values, kept in st, the numbers, and by
 * ar8030_slot_words() the bits. `maps`: fpvos_rx_maps(). */
typedef struct {
    ar8030_ci16 head[3][AR8030_TONES_5M], h[AR8030_TONES_5M];
    ar8030_ci16 said[3][AR8030_TONES_5M];          /* the header symbols by the channel */
    int         up, signs;                         /* which symbol 0 it was last */
    ar8030_ci16 kept[12][AR8030_TONES_5M], by[12]; /* soft values, for ar8030_slot_words() */
    int         twice[12], rate;
} ar8030_soft_state;
void   ar8030_sym0_words(const int8_t sign[AR8030_TONES_5M], uint32_t out[AR8030_TONES_5M]);
void   ar8030_slot_soft(ar8030_soft_state *st, const uint32_t tab[FPVOS_TAB_WORDS], const uint32_t maps[FPVOS_MAPS_WORDS],
                        const ar8030_ci16 *bins, int k, int count, int place, uint8_t out[FPVOS_WORDS_END]);

/* From half a burst's soft values to its code words: exactly what our DSP image does
 * (dsp/ceva/words_kernel.py).
 * Words come in pairs with the same tones, six symbols apart, and the tones' roles repeat after six symbols: one table
 * (ar8030_words_table()) serves both words of a pair and both halves of a burst. */
#ifndef AR8030_SOFT_LIMIT
#define AR8030_SOFT_LIMIT 340 /* a symbol's outer point, on this scale where the strongest one's is 170..341 */
#endif
enum { AR8030_HALF_SYMS = 12, AR8030_PAIRS_MAX = 4, AR8030_PAIR_IDX = AR8030_LDPC_N / 2 };
typedef struct {
    int      pairs, bits;   /* bits a tone: 4 (16-QAM), 2, or at the base rates 1, which is on I */
    int      rate;          /* ar8030_ldpc_rate */
    int      twice;         /* MCS -1: a single word, each bit on two tones. idx holds a table for either; the pair is that word twice */
    /* A pair's bits, as the decoder's columns are turned to begin with: 32 of them take 16 words, the later 16 in the high
     * halves. Each is a place in the four planes (I, Q, their sizes) x 12 symbols x 432 tones. */
    uint32_t idx[AR8030_PAIRS_MAX * AR8030_PAIR_IDX];
} ar8030_words_tab;
/* Returns -1 if the map does not have those properties. */
int    ar8030_words_table(ar8030_words_tab *w, const uint16_t *map, int words, int rate, int bits);
/* `half`: 0 or 1, `z`: 12 rows of soft values, `by`: what each was multiplied by, `twice`: how often that had been doubled, `h`: the channel.
 * llr: [word][bit], > 0: a 0. */
void   ar8030_soft_words(const ar8030_words_tab *w, int half, const ar8030_ci16 (*z)[AR8030_TONES_5M], const ar8030_ci16 *by,
                         const int *twice, const ar8030_ci16 h[AR8030_TONES_5M], int16_t (*llr)[AR8030_LDPC_N]);
/* After symbol k: find the rate, and if it completes half a burst put the corrected data bits at out + FPVOS_WORDS_AT. The
 * header tells the faster rates apart. The base rates differ from those in too few of its tones, but their signal is on I
 * alone, and at MCS -1 the two halves of the tones are alike. (No limit to a block's work here.) */
void   ar8030_slot_words(ar8030_soft_state *st, const uint32_t tab[FPVOS_TAB_WORDS], const uint32_t maps[FPVOS_MAPS_WORDS],
                         int k, uint8_t *out);
/* The data bits as the DSP packs them (behind FPVOS_WORDS_HEAD): 2 * pairs words one after the other, a byte a bit. */
void   ar8030_words_bits(const uint8_t *packed, int rate, int pairs, uint8_t *data);
/* A burst's delay (samples, > 0: it is late) and leftover carrier offset (tones) by its pilots. */
void   ar8030_pilot_drift_5m(const ar8030_cf *tones, int n_sym, const uint16_t *pilots, const int8_t *signs, int tone_shift,
                             int ds_off, float *delay, float *eps);
/* Output m is centred on input m * down / up. Returns the number of samples written. */
size_t ar8030_ddc_run(ar8030_ddc *d, const ar8030_ci16 *in, size_t in_len, double nco_hz, double fs_hz,
                      ar8030_cf *out, size_t out_cap);

/* Transform `n_sym` consecutive symbols starting at `sym0` (fractional CFO `eps` removed) into all
 * 512 bins each. A carrier offset of whole tones is then only a shift of the bins, so one pass
 * serves every candidate offset and both layouts' frames. */
void ar8030_symbol_bins_5m(const ar8030_cf *in, int sym0, int n_sym, float eps, ar8030_cf *bins);
/* The 432 used tones of each symbol, for a carrier `k` tones away. */
void ar8030_tones_from_bins_5m(const ar8030_cf *bins, int n_sym, int k, ar8030_cf *tones);
/* Mean power of the guard bins of symbols 1..n_sym-1. */
float ar8030_guard_noise_5m(const ar8030_cf *bins, int n_sym);

/* Generate the universal AR8030 5 MHz / 2.5 MHz pilot comb & x^11+x^10+x^3+x^2+1 PRBS signs
 * (offset 144, matching mh1412/Artosyn-Reverse-Engineering and verified 576/576 on live VTX).
 * `pilots_out`: [24 * 24] used-tone indices (0..431)
 * `signs_out`:  [24 * 24] pilot polarity (+1 or -1)
 * `data_out`:   optional [24 * 384] non-reserved data tone indices (0..431), may be NULL. */
void ar8030_gen_pilots_5m(uint16_t pilots_out[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          int8_t   signs_out[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          uint16_t data_out[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES]);

/* Pilot-interpolated multi-antenna (1..4) MRC equalization of a single extracted 432-tone symbol.
 * Works without header symbols (e.g., partial 2.5 MHz bind bursts) and tracks per-symbol CPE/slope.
 * `tone_shift`: 0 for standard W2/W3 frame, -1 for L1 (wifi.layout) frame. */
void ar8030_pilot_equalize_symbol_5m(const ar8030_cf *const sym_in[AR8030_MAX_ANT], int n_ant,
                                     const uint16_t pilots[AR8030_WIDE_PILOTS],
                                     const int8_t   signs[AR8030_WIDE_PILOTS],
                                     int tone_shift,
                                     ar8030_cf y_out[AR8030_TONES_5M]);

/* Channel-free pilot sequence lock on `avail_syms` extracted symbols (using S[s+6]*conj(S[s])).
 * Returns peak coherence [0..1] and outputs best `ds_off` (data-symbol index of symbol 0). */
float ar8030_find_pilot_lock_5m(const ar8030_cf *sym_ant0, int avail_syms,
                                const uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                                const int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                                int tone_shift,
                                int *out_ds_off);

/* The same score for one known `ds_off` (a burst whose timing is already predicted). */
float ar8030_pilot_score_5m(const ar8030_cf *sym_ant0, int avail_syms,
                            const uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                            const int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                            int tone_shift, int ds_off);

/* Track and demodulate 24 equalized data symbols (Y[3..26]) for QPSK (bits=2) or 16-QAM (bits=4).
 * Outputs packed hard bits (`block_bits[2][...]`) and soft int8 LLRs (`soft_out[2][...]`, positive = 1)
 * matching ar8030_wide_layout_apply and ar8030_ldpc_decode_word. */
void ar8030_demod_wide_5m(const ar8030_cf y_in[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                          const float sure[AR8030_TONES_5M],
                          const uint16_t data_tones[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES],
                          const uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          const int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                          int bits_per_tone,
                          uint8_t *block_bits_out[2],
                          int8_t  *soft_out[2],
                          int      bad_out[2]);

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
/* Decode a wide-rate block into payload bytes. Preserves full block length for FE A5
 * telemetry packets; trims trailing zeros (when >= 4) for shorter video packets; returns 0
 * only for all-zero filler or invalid inputs. */
size_t ar8030_wide_layout_apply(const ar8030_wide_layout *l, int block,
                                const uint8_t *block_bits,
                                uint8_t payload[AR8030_WIDE_MAX_PAYLOAD]);

/* Select the matching wide layout (MCS 3/5/6) from equalized BPSK header symbols 1..2
 * (`hdr_syms` = Y[1..2], 2 * 432 tones). When `sign_known` is 0, tests both +1 and -1 global
 * sign and writes the winning sign (+1 or -1) to `out_sign` if non-NULL.
 * Returns index in [0..count-1], or -1 if no layout matches (<= 1 wrong header mark). */
int ar8030_select_wide_layout(const ar8030_wide_layout *const *layouts,
                              size_t count,
                              const ar8030_cf hdr_syms[2 * AR8030_TONES_5M],
                              int sign_known,
                              int *out_sign);

/* AR8030L1 layout (5 MHz / 2.5 MHz MCS 0/2 base rate, 260-byte payload blocks) */
typedef struct {
    uint16_t *at;
    size_t    len;
    uint8_t   parity[2];
} ar8030_l1_check;

typedef struct {
    uint16_t         bit;
    ar8030_l1_check *checks;
    size_t           check_count;
} ar8030_l1_unsent;

typedef struct {
    ar8030_cf         reference[AR8030_TONES_5M];
    uint8_t           pattern[AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES];
    uint16_t          tones[AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES];
    uint16_t          bit_at[AR8030_BASE_PAYLOAD * 8];
    uint8_t           bit_inv[2][AR8030_BASE_PAYLOAD * 8];
    ar8030_l1_unsent *unsent;
    size_t            unsent_count;
    ar8030_l1_check  *video;
    size_t            video_count;
} ar8030_base_layout;

int  ar8030_base_layout_load(ar8030_base_layout *l, const char *path);
void ar8030_base_layout_free(ar8030_base_layout *l);
/* Decode a 5,184-bit (648-byte) MCS 0/2 block into a 260-byte payload.
 * If `require_video_checks` is 0, extracts raw MAC/beacon payload even when video checks do not match.
 * Returns payload length in bytes (0 if filtered out or all-zero). */
size_t ar8030_base_layout_apply(const ar8030_base_layout *l, int block,
                                const uint8_t block_bits[AR8030_BASE_BLOCK_BITS / 8],
                                int require_video_checks,
                                uint8_t payload[AR8030_BASE_PAYLOAD]);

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
