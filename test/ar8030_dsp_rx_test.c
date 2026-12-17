/*
 * ar8030_dsp_rx_test.c — end-to-end host verification of:
 *   1. Sparrow2 15.36 MS/s -> 5.6 MS/s (35/96) Q15 polyphase resampler
 *   2. 4-antenna OFDM burst synthesis (512-pt IFFT + 32-CP + CFO + multipath)
 *      -> CP sync/CFO -> 512-pt FFT -> 4-antenna MRC equalize -> 100% QPSK bit recovery
 *   3. Direct 512-pt IFFT uplink burst synthesis (14 x 216 tones)
 *   4. CEVA-XC DSP record-chain build & walk
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_dsp_rx.h"
#include "s2_loader.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846

static uint32_t g_rng = 0x13579bdfu;
static uint32_t xorshift32(void) {
    uint32_t x = g_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return g_rng = x;
}
static float rand_uniform(void) {
    return (float)(xorshift32() & 0xffffu) / 32768.0f - 1.0f;
}

/* Upsample a 5.6 MS/s float burst to Sparrow2's 15.36 MS/s (96/35) with Q15 taps. */
static size_t upsample_5m6_to_15m36(const ar8030_cf *in, size_t in_len,
                                    ar8030_ci16 *out, size_t out_cap, float gain) {
    ar8030_resampler up;
    assert(ar8030_resampler_init(&up, 96, 35, 16) == 0);

    size_t max_out = (size_t)(((uint64_t)in_len * 96u) / 35u);
    if (max_out > out_cap) max_out = out_cap;

    for (size_t m = 0; m < max_out; m++) {
        int64_t t = (int64_t)m * 35 + up.half_taps;
        int64_t base_k = t / 96;
        int phase = (int)(t - base_k * 96);
        const int16_t *h = up.phase_q15 + (size_t)phase * (size_t)up.taps_per_phase;
        double acc_i = 0.0, acc_q = 0.0;
        for (int k = 0; k < up.taps_per_phase; k++) {
            int64_t idx = base_k - k;
            if (idx >= 0 && (size_t)idx < in_len) {
                double tap = (double)h[k] / 32768.0;
                acc_i += (double)in[idx].re * tap;
                acc_q += (double)in[idx].im * tap;
            }
        }
        long qi = lround(acc_i * (double)gain);
        long qq = lround(acc_q * (double)gain);
        if (qi > 32767) qi = 32767;
        if (qi < -32768) qi = -32768;
        if (qq > 32767) qq = 32767;
        if (qq < -32768) qq = -32768;
        out[m].i = (int16_t)qi;
        out[m].q = (int16_t)qq;
    }
    ar8030_resampler_free(&up);
    return max_out;
}

static void test_4ant_15m36_rx_chain(void) {
    const int n_ant = 4;
    const size_t lead_5m = 300;
    const size_t tail_5m = 300;
    const size_t burst_5m = lead_5m + AR8030_DL_SYMBOLS * AR8030_SYM_5M + tail_5m;

    /* Ground-truth symbols: sym 0..2 BPSK, sym 3..26 QPSK */
    ar8030_cf tx_syms[AR8030_DL_SYMBOLS * AR8030_TONES_5M];
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            if (s < 3) {
                float b = (xorshift32() & 1u) ? 1.0f : -1.0f;
                tx_syms[s * (int)AR8030_TONES_5M + i] = (ar8030_cf){ b, 0.0f };
            } else {
                float bi = (xorshift32() & 1u) ? 1.0f : -1.0f;
                float bq = (xorshift32() & 1u) ? 1.0f : -1.0f;
                tx_syms[s * (int)AR8030_TONES_5M + i] = (ar8030_cf){ bi * 0.70710678f, bq * 0.70710678f };
            }
        }
    }

    /* Build clean 5.6 MS/s time-domain burst */
    ar8030_cf *base_5m = calloc(burst_5m, sizeof(ar8030_cf));
    assert(base_5m != NULL);
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
        ar8030_cf freq[AR8030_FFT_5M];
        memset(freq, 0, sizeof freq);
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            int bin = (ar8030_tone_5m(i) + (int)AR8030_FFT_5M) & (int)(AR8030_FFT_5M - 1u);
            freq[bin] = tx_syms[s * (int)AR8030_TONES_5M + i];
        }
        ar8030_ifft(freq, (int)AR8030_FFT_5M);
        ar8030_cf *dst = base_5m + lead_5m + (size_t)s * AR8030_SYM_5M;
        memcpy(dst, freq + (AR8030_FFT_5M - AR8030_CP_5M), AR8030_CP_5M * sizeof(ar8030_cf));
        memcpy(dst + AR8030_CP_5M, freq, AR8030_FFT_5M * sizeof(ar8030_cf));
    }

    /* Apply CFO = +0.18 subcarriers and upsample to Sparrow2 15.36 MS/s across 4 antennas
     * with different gains, carrier phases, and noise floors. */
    const double true_eps = 0.18;
    const float ant_gain[4]  = { 90000.0f, 65000.0f, 110000.0f, 45000.0f };
    const double ant_phi[4]  = { 0.4, -1.7, 2.5, -0.8 };
    const float ant_noise[4] = { 12.0f, 18.0f, 10.0f, 25.0f };

    size_t len_15m = (burst_5m * 96u) / 35u + 64u;
    ar8030_resampler down;
    assert(ar8030_resampler_init(&down, 35, 96, 16) == 0);

    ar8030_cf *rx_5m[AR8030_MAX_ANT] = { 0 };
    const ar8030_cf *rx_5m_c[AR8030_MAX_ANT] = { 0 };
    size_t rx_len = 0;

    ar8030_cf *cfo_buf = malloc(burst_5m * sizeof(ar8030_cf));
    ar8030_ci16 *iq_15m = malloc(len_15m * sizeof(ar8030_ci16));
    assert(cfo_buf && iq_15m);

    for (int a = 0; a < n_ant; a++) {
        for (size_t n = 0; n < burst_5m; n++) {
            double phi = ant_phi[a] + 2.0 * PI_D * true_eps * (double)n / (double)AR8030_FFT_5M;
            float cr = (float)cos(phi), ci = (float)sin(phi);
            cfo_buf[n].re = base_5m[n].re * cr - base_5m[n].im * ci;
            cfo_buf[n].im = base_5m[n].re * ci + base_5m[n].im * cr;
        }
        size_t got15 = upsample_5m6_to_15m36(cfo_buf, burst_5m, iq_15m, len_15m, ant_gain[a]);
        for (size_t n = 0; n < got15; n++) {
            int32_t ni = (int32_t)iq_15m[n].i + (int32_t)(rand_uniform() * ant_noise[a]);
            int32_t nq = (int32_t)iq_15m[n].q + (int32_t)(rand_uniform() * ant_noise[a]);
            if (ni > 32767) ni = 32767;
            if (ni < -32768) ni = -32768;
            if (nq > 32767) nq = 32767;
            if (nq < -32768) nq = -32768;
            iq_15m[n].i = (int16_t)ni;
            iq_15m[n].q = (int16_t)nq;
        }
        rx_5m[a] = calloc(burst_5m + 64u, sizeof(ar8030_cf));
        assert(rx_5m[a] != NULL);
        rx_len = ar8030_resample_ci16_to_cf(&down, iq_15m, got15, rx_5m[a], burst_5m + 64u);
        rx_5m_c[a] = rx_5m[a];
    }

    /* Run CP sync + CFO estimation across all 4 antennas */
    int found_off = 0;
    float found_eps = 0.0f;
    assert(ar8030_cp_sync_5m(rx_5m_c, n_ant, rx_len, (int)lead_5m - 40, 80, &found_off, &found_eps) == 0);
    assert(abs(found_off - (int)lead_5m) <= 2);
    assert(fabsf(found_eps - (float)true_eps) < 0.015f);

    /* Extract 27 x 432 symbols per antenna and run 4-antenna MRC equalization */
    ar8030_cf *syms[AR8030_MAX_ANT];
    const ar8030_cf *syms_c[AR8030_MAX_ANT];
    float noise[AR8030_MAX_ANT];
    for (int a = 0; a < n_ant; a++) {
        syms[a] = calloc(AR8030_DL_SYMBOLS * AR8030_TONES_5M, sizeof(ar8030_cf));
        assert(syms[a] != NULL);
        syms_c[a] = syms[a];
    }
    assert(ar8030_extract_symbols_5m(rx_5m_c, n_ant, rx_len, found_off, found_eps, syms, noise) == 0);

    ar8030_cf *eq = calloc(AR8030_DL_SYMBOLS * AR8030_TONES_5M, sizeof(ar8030_cf));
    float sure[AR8030_TONES_5M];
    assert(eq != NULL);
    ar8030_mrc_equalize_5m(syms_c, noise, n_ant, eq, sure);

    /* Resolve global +/-1 BPSK sign ambiguity from symbol 0 (as ar8030::Phy does) */
    double ref_dot = 0.0;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        ref_dot += (double)(tx_syms[i].re * eq[i].re + tx_syms[i].im * eq[i].im);
    }
    float global_sign = (ref_dot < 0.0) ? -1.0f : 1.0f;

    /* Verify QPSK bit recovery across all 24 data symbols x 432 tones (20,736 bits!). */
    int total_bits = 0, bit_errs = 0;
    for (int s = 3; s < (int)AR8030_DL_SYMBOLS; s++) {
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            ar8030_cf want = tx_syms[s * (int)AR8030_TONES_5M + i];
            ar8030_cf got  = eq[s * (int)AR8030_TONES_5M + i];
            got.re *= global_sign;
            got.im *= global_sign;
            if ((got.re >= 0.0f) != (want.re >= 0.0f)) bit_errs++;
            if ((got.im >= 0.0f) != (want.im >= 0.0f)) bit_errs++;
            total_bits += 2;
        }
    }
    printf("ar8030_dsp_rx_test: 4-ant 15.36->5.6 MS/s sync off=%d (true=%zu) eps=%.4f (true=%.4f) errs=%d/%d\n",
           found_off, lead_5m, found_eps, true_eps, bit_errs, total_bits);
    assert(bit_errs == 0);

    free(eq);
    for (int a = 0; a < n_ant; a++) { free(syms[a]); free(rx_5m[a]); }
    free(iq_15m);
    free(cfo_buf);
    free(base_5m);
    ar8030_resampler_free(&down);
}

static void test_uplink_ifft_synthesis(void) {
    int16_t bins[AR8030_UL_TONES];
    for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
        bins[j] = (int16_t)((j < 108) ? (j - 108) : (j - 107));
    }
    ar8030_cf syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
    for (int i = 0; i < (int)(AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES); i++) {
        syms[i] = (ar8030_cf){ (xorshift32() & 1u) ? 1.0f : -1.0f, 0.0f };
    }
    ar8030_cf *td = calloc(AR8030_UL_DATA_SYMBOLS * AR8030_SYM_5M, sizeof(ar8030_cf));
    assert(td != NULL);
    ar8030_synth_uplink_symbols(bins, syms, td);

    /* FFT back each symbol (skipping 32-sample CP) and verify exact tone recovery */
    for (int s = 0; s < (int)AR8030_UL_DATA_SYMBOLS; s++) {
        ar8030_cf x[AR8030_FFT_5M];
        memcpy(x, td + (size_t)s * AR8030_SYM_5M + AR8030_CP_5M, AR8030_FFT_5M * sizeof(ar8030_cf));
        ar8030_fft(x, (int)AR8030_FFT_5M);
        for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
            int bin = ((int)bins[j] + (int)AR8030_FFT_5M) & (int)(AR8030_FFT_5M - 1u);
            ar8030_cf want = syms[s * (int)AR8030_UL_TONES + j];
            assert(fabsf(x[bin].re - want.re) < 1e-4f);
            assert(fabsf(x[bin].im - want.im) < 1e-4f);
        }
    }
    free(td);
}

static void test_s2_dsp_record_chain(void) {
    uint8_t payload_a[12] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 };
    uint8_t payload_b[20];
    memset(payload_b, 0x5a, sizeof payload_b);

    uint8_t chain[256];
    int n1 = s2_dsp_record_build(S2_DSP_REC_PMEM, 0x0002c000u, payload_a, sizeof payload_a, chain, sizeof chain);
    assert(n1 == 32 + 12 + 32);
    int recs = 0;
    int end1 = s2_dsp_chain_find_end(chain, (size_t)n1, &recs);
    assert(end1 == 44 && recs == 1);

    /* Splice a second DMEM record right at the zero terminator */
    int n2 = s2_dsp_record_build(S2_DSP_REC_DMEM, 0x73280000u, payload_b, sizeof payload_b,
                                 chain + end1, sizeof(chain) - (size_t)end1);
    assert(n2 == 32 + 20 + 32);
    int end2 = s2_dsp_chain_find_end(chain, (size_t)(end1 + n2), &recs);
    assert(end2 == 44 + 52 && recs == 2);
}

int main(void) {
    test_4ant_15m36_rx_chain();
    test_uplink_ifft_synthesis();
    test_s2_dsp_record_chain();
    printf("ar8030_dsp_rx_test: all tests passed\n");
    return 0;
}
