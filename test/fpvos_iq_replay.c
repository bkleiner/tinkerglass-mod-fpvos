/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_iq_replay.c — Offline PC pipeline diagnostic & full reconstruction tool for IQ_NNNN.iqb files.
 *
 * Reads an IQB1 recording from the goggles' SD card and runs every captured burst through:
 *   Stage 0: Continuous rxlog timeline (gains, LNA bypass, antenna probes, CFO, LDPC passes, fails)
 *   Stage 1: RF / ADC / Front-End (per-antenna RMS, peak, DC offset, clipping %, quiet vs burst SNR)
 *   Stage 2: Burst envelope & timing check (energy edge vs recorded burst_at_q4)
 *   Stage 3: Full 4-antenna FFT + CP-MRC/4x4 MMSE-IRC + ar8030_burst_symbol_eq + LDPC reconstruction
 *
 * Build:
 *   cc -O2 -std=c11 -Wall -Wextra -Werror -Iinclude -Igen \
 *      test/fpvos_iq_replay.c service/ar8030_burst.c service/ar8030_rx_wide.c \
 *      service/ar8030_dsp_rx.c service/ar8030_ldpc.c -lm -o fpvos_iq_replay
 * Run:
 *   ./fpvos_iq_replay IQ_0001.iqb [--verbose] [--dump-cs16 prefix]
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_burst.h"
#include "fpvos_combine.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_iq_rec.h"
#include "fpvos_wide.h"

static void format_triggers(uint32_t m, char *out, size_t sz) {
    out[0] = '\0';
    static const struct { uint32_t bit; const char *name; } k[] = {
        { FPVOS_IQ_TRIG_FAIL,      "FAIL" },
        { FPVOS_IQ_TRIG_WIDTH,     "WIDTH" },
        { FPVOS_IQ_TRIG_ANT_PROBE, "PROBE" },
        { FPVOS_IQ_TRIG_HIGH_PASS, "HIPASS" },
        { FPVOS_IQ_TRIG_SYM0_DROP, "SYM0" },
        { FPVOS_IQ_TRIG_PERIODIC,  "PERIODIC" },
        { FPVOS_IQ_TRIG_MANUAL,    "MANUAL" },
    };
    size_t pos = 0u;
    for (size_t i = 0u; i < sizeof(k) / sizeof(k[0]); i++) {
        if (m & k[i].bit) {
            int n = snprintf(out + pos, sz - pos, "%s%s", pos ? "|" : "", k[i].name);
            if (n > 0 && (size_t)n < sz - pos) pos += (size_t)n;
        }
    }
    if (!pos) snprintf(out, sz, "NONE");
}

static void run_stage3_pipeline(const fpvos_iq_snap_hdr *h, uint32_t *const ci16[4],
                                uint32_t ants, uint32_t n, int clipped_ants, double best_snr) {
    const int link = h->mhz == 10u ? 2 : h->mhz >= 20u ? 4 : 1;
    if (link < 2 || ants == 0u) {
        printf("  [Stage 3: PHY] skipped (5 MHz or 0 ants)\n");
        return;
    }

    ar8030_burst_tables *tbl = (ar8030_burst_tables *)calloc(1u, sizeof(*tbl));
    ar8030_burst_state *st = (ar8030_burst_state *)calloc(1u, sizeof(*st));
    struct fpvos_cp_mrc_state *mrc = (struct fpvos_cp_mrc_state *)calloc(1u, sizeof(*mrc));
    fpvos_cp_ci16 (*y_head)[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES] =
        calloc(3u, sizeof(*y_head));
    fpvos_cp_ci16 (*w_buf)[FPVOS_CP_MRC_MAX_TONES] = calloc(FPVOS_CP_MRC_MAX_ANTS, sizeof(*w_buf));
    int16_t *pwr16 = (int16_t *)calloc(FPVOS_CP_MRC_MAX_TONES, sizeof(int16_t));
    if (!tbl || !st || !mrc || !y_head || !w_buf || !pwr16 || ar8030_burst_tables_make(tbl, link) != 0) {
        printf("  [Stage 3: PHY] table init failed\n");
        goto done;
    }

    const uint8_t air_id = (uint8_t)((h->air_addr >> 24) ^ (h->air_addr >> 16) ^ (h->air_addr >> 8) ^ h->air_addr);
    fpvos_cp_mrc_init_wide(mrc, (uint32_t)link, air_id);

    const uint32_t sym0 = h->burst_at_q4 / 16u;
    if (sym0 + (uint32_t)(FPVOS_WIDE_SYMS * tbl->symbol) > n) {
        printf("  [Stage 3: PHY] burst window (%u + %u > %u) truncated in snapshot\n",
               sym0, (uint32_t)(FPVOS_WIDE_SYMS * tbl->symbol), n);
        goto done;
    }

    /* Estimate per-antenna DC and quiet-gap 4x4 noise covariance R_nn from pre-burst quiet gap */
    ar8030_ci16 dc[4] = { {0, 0}, {0, 0}, {0, 0}, {0, 0} };
    fpvos_comb_cov quiet;
    memset(&quiet, 0, sizeof(quiet));
    const uint32_t q_len = sym0 > 1408u ? 1408u : (sym0 > 256u ? sym0 - 128u : 0u);
    if (q_len >= 128u) {
        const uint32_t q0 = sym0 - q_len - 64u;
        for (uint32_t a = 0u; a < ants; a++) {
            int64_t si = 0, sq = 0;
            for (uint32_t k = 0u; k < q_len; k++) {
                si += (int16_t)(ci16[a][q0 + k] & 0xffffu);
                sq += (int16_t)(ci16[a][q0 + k] >> 16);
            }
            dc[a].i = (int16_t)(si / (int64_t)q_len);
            dc[a].q = (int16_t)(sq / (int64_t)q_len);
        }
        for (uint32_t a = 0u; a < ants; a++) {
            double pa = 0.0;
            for (uint32_t k = 0u; k < q_len; k++) {
                double iv = (int16_t)(ci16[a][q0 + k] & 0xffffu) - dc[a].i;
                double qv = (int16_t)(ci16[a][q0 + k] >> 16) - dc[a].q;
                pa += iv * iv + qv * qv;
            }
            quiet.p[a] = (int64_t)(pa / (double)q_len * 256.0);
        }
    }

    static const int32_t k_unity[4][2] = { { 32767, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } };
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    fpvos_burst_turns_n(h->cfo_step, k_unity, ants, (uint32_t)tbl->symbol, 0, turns);

    /* Per-antenna FFT of header symbols 0..2 */
    for (int s = 0; s < 3; s++) {
        const uint32_t off = sym0 + (uint32_t)(s * tbl->symbol);
        for (uint32_t a = 0u; a < ants; a++) {
            ar8030_ci16 row[AR8030_BURST_TONES];
            ar8030_burst_row_ant(tbl, turns, dc[a], (const ar8030_ci16 *)(const void *)(ci16[a] + off), 1, row);
            for (int k = 0; k < tbl->tones; k++) {
                y_head[s][a][k].i = row[k].i;
                y_head[s][a][k].q = row[k].q;
            }
        }
    }

    /* Run CP-MRC / 4x4 MMSE-IRC header solver */
    const fpvos_cp_ci16 *y_ptrs[3][FPVOS_CP_MRC_MAX_ANTS];
    fpvos_cp_ci16 *w_ptrs[FPVOS_CP_MRC_MAX_ANTS];
    for (int s = 0; s < 3; s++)
        for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++)
            y_ptrs[s][a] = y_head[s][a];
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++)
        w_ptrs[a] = w_buf[a];
    struct fpvos_cp_header_out hout;
    memset(&hout, 0, sizeof(hout));
    const int irc = (h->cp_mrc_flags & 2u) != 0u;
    fpvos_cp_mrc_header_ex(mrc, y_ptrs, turns + FPVOS_BURST_LEAD, &quiet,
                           ants, (uint32_t)clipped_ants, irc,
                           0u, tbl->rates, 0u,
                           w_ptrs, pwr16, NULL, &hout);

    const double fit_pct = hout.all > 0 ? 100.0 * (double)hout.along / (double)hout.all : 0.0;
    static const int k_mcs[FPVOS_BURST_RATES + 1] = { -99, 6, 8, 3, 5, 0, -1, 10 };
    const int det_mcs = (hout.rate >= 0 && hout.rate <= FPVOS_BURST_RATES) ? k_mcs[hout.rate] : -99;
    printf("  [Stage 3: FFT + CP-MRC/IRC] fit=%.1f%% det_rate=%d (MCS %d) irc=%d share=[%u,%u,%u,%u]\n",
           fit_pct, hout.rate, det_mcs, hout.irc_active,
           hout.share_q8[0], hout.share_q8[1], hout.share_q8[2], hout.share_q8[3]);

    if (hout.rate < 1 || hout.rate > FPVOS_BURST_RATES || fit_pct < 25.0) {
        printf("  [Verdict] HEADER LOCK FAILED (fit=%.1f%%, clip=0x%x, best_snr=%.1f dB)\n",
               fit_pct, clipped_ants, best_snr);
        goto done;
    }

    /* Populate ar8030_burst_state from CP header outputs and combine + decode all 24 data symbols */
    st->num[FPVOS_BURST_RATE]  = hout.rate;
    st->num[FPVOS_BURST_LESS]  = hout.less;
    st->num[FPVOS_BURST_SHIFT] = hout.shift;
    st->num[FPVOS_BURST_DUE]   = hout.due;
    st->num[FPVOS_BURST_ALONG] = hout.along;
    st->num[FPVOS_BURST_ALL]   = hout.all;
    st->follow = 1;
    for (int k = 0; k < tbl->tones; k++) st->power[k] = st->told[k] = pwr16[k];
    for (int g = 0; g <= tbl->tones / 16; g++) st->rest[g] = (ar8030_ci16){ 8192, 0 };

    int fail_words[2] = { 0, 0 }, total_passes[2] = { 0, 0 };
    uint32_t head_out[FPVOS_BURST_HEAD_WORDS];
    uint8_t packed_bits[FPVOS_BURST_BYTES];

    for (int half = 0; half < 2; half++) {
        for (int s = 0; s < FPVOS_BURST_HALF; s++) {
            const int k_sym = 3 + half * FPVOS_BURST_HALF + s;
            const uint32_t off = sym0 + (uint32_t)(k_sym * tbl->symbol);
            ar8030_ci16 z[AR8030_BURST_TONES];
            memset(z, 0, sizeof(z));
            for (uint32_t a = 0u; a < ants; a++) {
                ar8030_ci16 y[AR8030_BURST_TONES];
                ar8030_burst_row_ant(tbl, turns, dc[a], (const ar8030_ci16 *)(const void *)(ci16[a] + off), 1, y);
                for (int t = 0; t < tbl->tones; t++) {
                    int32_t re = ((int32_t)y[t].i * w_buf[a][t].i + (int32_t)y[t].q * w_buf[a][t].q) >> 15;
                    int32_t im = ((int32_t)y[t].q * w_buf[a][t].i - (int32_t)y[t].i * w_buf[a][t].q) >> 15;
                    z[t].i = (int16_t)(z[t].i + re);
                    z[t].q = (int16_t)(z[t].q + im);
                }
            }
            ar8030_burst_symbol_eq(tbl, st, k_sym, z);
        }
        fail_words[half] = ar8030_burst_decode(tbl, st, half, FPVOS_BURST_MOST, head_out, packed_bits);
        const uint32_t pairs = fpvos_burst_pairs((uint32_t)hout.rate, (uint32_t)link);
        for (uint32_t p = 0u; p < pairs; p++) total_passes[half] += (int)fpvos_burst_took(head_out[FPVOS_BURST_H_FAILS + p]);
    }
    printf("  [Stage 3: LDPC] half0: failed_words=%d passes=%d | half1: failed_words=%d passes=%d\n",
           fail_words[0], total_passes[0], fail_words[1], total_passes[1]);
    printf("  [Verdict] %s\n",
           (fail_words[0] == 0 && fail_words[1] == 0)
               ? "CLEAN OFFLINE RECONSTRUCTION (0 failed words — live loss was likely timing/sway/overrun)"
               : clipped_ants ? "ADC/FRONTEND CLIPPING CAUSED LDPC FAILURE"
               : "RF/CHANNEL IMPAIRMENT CAUSED LDPC FAILURE (inspect Stage 1-3 metrics above)");

done:
    free(pwr16);
    free(w_buf);
    free(y_head);
    free(mrc);
    free(st);
    free(tbl);
}

static void analyze_snapshot(const fpvos_iq_snap_hdr *h, const uint8_t *payload, uint64_t mono_us,
                             const char *dump_prefix) {
    char trig_str[64];
    format_triggers(h->trigger_mask, trig_str, sizeof(trig_str));
    printf("\n=== SNAP #%u @ %.3f s | %u MHz ch%u | %u ants x %u samps | MCS %d | trig=%s | parts=0x%02x ===\n",
           h->snap_id, (double)mono_us * 1e-6, h->mhz, h->channel, h->ants, h->samples_per_ant,
           (int)h->mcs, trig_str, h->parts_got);

    const uint32_t n = h->samples_per_ant;
    const uint32_t ants = h->ants > 4u ? 4u : h->ants;
    if (!n || !ants) return;

    uint32_t *ci16[4] = { NULL, NULL, NULL, NULL };
    int clipped_ants = 0;
    double best_snr = -99.0;

    printf("  [Stage 1: RF/ADC]\n");
    const uint32_t sym0_samp = h->burst_at_q4 / 16u;
    for (uint32_t a = 0u; a < ants; a++) {
        ci16[a] = (uint32_t *)malloc(n * sizeof(uint32_t));
        if (!ci16[a]) continue;
        fpvos_iq_unpack_iq88(payload + (size_t)a * n * 2u, n, h->shift[a], ci16[a]);

        if (dump_prefix) {
            char outp[384];
            snprintf(outp, sizeof(outp), "%s_snap%u_ant%u.cs16", dump_prefix, h->snap_id, a);
            FILE *df = fopen(outp, "wb");
            if (df) {
                fwrite(ci16[a], sizeof(uint32_t), n, df);
                fclose(df);
            }
        }

        double sum_i = 0.0, sum_q = 0.0, pwr_all = 0.0, pwr_quiet = 0.0, pwr_burst = 0.0;
        uint32_t n_quiet = 0u, n_burst = 0u, n_clip = 0u;
        for (uint32_t k = 0u; k < n; k++) {
            int16_t iv = (int16_t)(ci16[a][k] & 0xffffu);
            int16_t qv = (int16_t)(ci16[a][k] >> 16);
            uint32_t ai = (uint32_t)(iv < 0 ? -iv : iv);
            uint32_t aq = (uint32_t)(qv < 0 ? -qv : qv);
            if (ai >= 1900u || aq >= 1900u) n_clip++;
            double p = (double)iv * iv + (double)qv * qv;
            sum_i += iv;
            sum_q += qv;
            pwr_all += p;
            if (sym0_samp > 512u && k < sym0_samp - 256u) {
                pwr_quiet += p;
                n_quiet++;
            } else if (k >= sym0_samp && k < sym0_samp + 4096u) {
                pwr_burst += p;
                n_burst++;
            }
        }
        double rms = sqrt(pwr_all / (double)n);
        double clip_pct = 100.0 * (double)n_clip / (double)n;
        double snr_db = (n_quiet > 64u && n_burst > 64u && pwr_quiet > 1.0)
                      ? 10.0 * log10((pwr_burst / n_burst) / (pwr_quiet / n_quiet))
                      : 0.0;
        if (snr_db > best_snr) best_snr = snr_db;
        if (clip_pct > 0.5 || h->peak[a] >= 2000u) clipped_ants |= (1 << a);
        printf("    ant%u (phys=%u gain=%2u lna_byp=%u sh=%u): rms=%6.1f raw_pk=%5u clip=%.2f%% dc=(%.1f,%.1f) snr=%.1f dB\n",
               a, h->ant_phys[a], h->gain_step[a], (h->lna_bypass_mask >> a) & 1u, h->shift[a],
               rms, h->peak[a], clip_pct, sum_i / n, sum_q / n, snr_db);
    }

    uint32_t edge_samp = 0u;
    double max_win = 0.0, min_win = 1e30;
    const uint32_t win = 256u;
    for (uint32_t k = 0u; k + win <= n; k += win) {
        double p = 0.0;
        for (uint32_t i = 0u; i < win; i++) {
            int16_t iv = (int16_t)(ci16[0][k + i] & 0xffffu);
            int16_t qv = (int16_t)(ci16[0][k + i] >> 16);
            p += (double)iv * iv + (double)qv * qv;
        }
        p /= win;
        if (p > max_win) max_win = p;
        if (p < min_win) min_win = p;
    }
    const double thresh = min_win + 0.25 * (max_win - min_win);
    for (uint32_t k = 0u; k + win <= n; k += win) {
        double p = 0.0;
        for (uint32_t i = 0u; i < win; i++) {
            int16_t iv = (int16_t)(ci16[0][k + i] & 0xffffu);
            int16_t qv = (int16_t)(ci16[0][k + i] >> 16);
            p += (double)iv * iv + (double)qv * qv;
        }
        if (p / win >= thresh) {
            edge_samp = k;
            break;
        }
    }
    printf("  [Stage 2: Timing] recorded_sym0=%u (%.2f us), env_edge=%u, delta=%d samps, cfo_step=%d\n",
           sym0_samp, (double)sym0_samp * 1e6 / (double)h->sample_rate_hz,
           edge_samp, (int)sym0_samp - (int)edge_samp, h->cfo_step);

    run_stage3_pipeline(h, ci16, ants, n, clipped_ants, best_snr);

    for (uint32_t a = 0u; a < ants; a++) free(ci16[a]);
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <IQ_NNNN.iqb> [--verbose] [--dump-cs16 prefix]\n", argv[0]);
        return 1;
    }
    int verbose = 0;
    const char *dump_prefix = NULL;
    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "--verbose") == 0) verbose = 1;
        else if (strcmp(argv[i], "--dump-cs16") == 0 && i + 1 < argc) dump_prefix = argv[++i];
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 1;
    }

    fpvos_iq_file_hdr fhdr;
    if (fread(&fhdr, sizeof(fhdr), 1u, f) != 1u || fhdr.magic != FPVOS_IQ_FILE_MAGIC) {
        fprintf(stderr, "Invalid IQB1 file: %s\n", argv[1]);
        fclose(f);
        return 1;
    }
    printf("IQB1 v%u | board=%s | air=0x%08x gnd=0x%08x | flags=0x%x | trig=0x%x | utc=%llu\n",
           fhdr.version, fhdr.board, fhdr.air_addr, fhdr.ground_addr, fhdr.flags,
           fhdr.trigger_mask, (unsigned long long)fhdr.start_utc_s);

    uint64_t n_rxlog = 0u, n_fail = 0u, n_snaps = 0u, n_over = 0u, n_miss = 0u;
    int min_fit = 255, min_snr = 127;
    uint64_t t0_us = 0u;

    fpvos_iq_rec_hdr rh;
    while (fread(&rh, sizeof(rh), 1u, f) == 1u) {
        if (!t0_us) t0_us = rh.mono_us;
        if (rh.type == FPVOS_IQ_REC_RXLOG && rh.len == sizeof(fpvos_iq_rxlog)) {
            fpvos_iq_rxlog l;
            if (fread(&l, sizeof(l), 1u, f) != 1u) break;
            n_rxlog++;
            if (l.failed_pairs) n_fail++;
            if (l.sym0_fit_pct && l.sym0_fit_pct < min_fit) min_fit = l.sym0_fit_pct;
            if (l.snr_db < min_snr) min_snr = l.snr_db;
            n_over = l.overruns;
            n_miss = l.missed;
            if (verbose || l.failed_pairs) {
                printf("  [rxlog +%6.3fs] seq=%u %2uMHz MCS%2d h%u fail=%u/%u pass=%3u fit=%3u%% snr=%2ddB late=%4d cfo=%7d gain=[%u,%u,%u,%u] lna=0x%x probe=%u\n",
                       (double)(rh.mono_us - t0_us) * 1e-6, l.seq, l.mhz, (int)l.mcs, l.half,
                       l.failed_pairs, l.pairs, l.passes, l.sym0_fit_pct, (int)l.snr_db,
                       l.late_q4, l.cfo_step, l.gain_step[0], l.gain_step[1], l.gain_step[2], l.gain_step[3],
                       l.lna_bypass_mask, l.ant_probe_active);
            }
        } else if (rh.type == FPVOS_IQ_REC_SNAP && rh.len >= sizeof(fpvos_iq_snap_hdr)) {
            fpvos_iq_snap_hdr sh;
            if (fread(&sh, sizeof(sh), 1u, f) != 1u) break;
            size_t plen = rh.len - sizeof(sh);
            uint8_t *buf = (uint8_t *)malloc(plen);
            if (!buf || fread(buf, 1u, plen, f) != plen) {
                free(buf);
                break;
            }
            n_snaps++;
            analyze_snapshot(&sh, buf, rh.mono_us - t0_us, dump_prefix);
            free(buf);
        } else {
            if (fseek(f, (long)rh.len, SEEK_CUR) != 0) break;
        }
    }

    printf("\n=== SUMMARY ===\n");
    printf("  rxlog records : %llu (failed halves: %llu, overruns: %llu, missed: %llu)\n",
           (unsigned long long)n_rxlog, (unsigned long long)n_fail,
           (unsigned long long)n_over, (unsigned long long)n_miss);
    printf("  min sym0 fit  : %d%% | min SNR: %d dB\n", min_fit == 255 ? 0 : min_fit, min_snr == 127 ? 0 : min_snr);
    printf("  IQ snapshots  : %llu\n", (unsigned long long)n_snaps);
    fclose(f);
    return 0;
}
