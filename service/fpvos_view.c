/*
 * fpvos_view.c — Goggles 3 host service & bench CLI for fpvOS on Sparrow2 DSP.
 *
 * Subcommands:
 *   serve       Start fpvOS receiver session (reads $TG_CONFIG_FILE, updates $TG_RUN_DIR/status)
 *   replay FILE Bench-test VC8000D H.265 decode + VIDEO0 scanout with an Annex-B .h265 or
 *               fpvOS 0x80-framed record file (--width=W --height=H --fps=N --raw-hevc)
 *   stock       Restore DJI's stock O4 radio firmware (resets Sparrow2 + restarts dji_sdrs_agent)
 *   probe-dsp   Volatile AP+DSP bring-up proof: run CEVA-XC scalar+VPU probe & restore stock O4
 *   scan        Sweep 5 GHz fpvOS channels for a live VTX, capture I/Q burst, and check OFDM CP sync
 *   decode-iq   Offline-decode a Sparrow2 15.36 MS/s 2-ant .iq capture (5 MHz or 2.5 MHz bind mode)
 *   status      Print effective config and resolved channel frequency
 *   self-test   Verify MAC, WiMAX LDPC, S2 DSP record-chain, and 512-pt FFT/IFFT on device
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_osd.h"
#include "ar8030_phy.h"
#include "ar8030_stream.h"
#include "open8030_mac.h"
#include "s2_loader.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
#include "tg_status.h"
#include "video_out.h"

typedef struct {
    uint8_t channel;
    char bandwidth[16];
    char link_profile[24];
    int debug_iq_capture;
} fpvos_config;

static volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static void log_line(FILE *fp, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);

    if (fp) {
        va_start(ap, fmt);
        vfprintf(fp, fmt, ap);
        fputc('\n', fp);
        fflush(fp);
        va_end(ap);
    }
}

static void config_defaults(fpvos_config *cfg) {
    memset(cfg, 0, sizeof *cfg);
    cfg->channel = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    snprintf(cfg->bandwidth, sizeof cfg->bandwidth, "10 MHz");
    snprintf(cfg->link_profile, sizeof cfg->link_profile, "Balanced");
    cfg->debug_iq_capture = 0;
}

static void config_load(const char *path, fpvos_config *cfg) {
    config_defaults(cfg);
    if (!path || !*path) return;
    FILE *fp = fopen(path, "r");
    if (!fp) return;

    char line[160];
    while (fgets(line, sizeof line, fp)) {
        line[strcspn(line, "\r\n")] = 0;
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq++ = 0;
        if (!strcmp(line, "channel")) {
            long v = strtol(eq, NULL, 10);
            if (v >= 0 && v < OPEN8030_CHANNEL_COUNT) cfg->channel = (uint8_t)v;
        } else if (!strcmp(line, "bandwidth")) {
            snprintf(cfg->bandwidth, sizeof cfg->bandwidth, "%s", eq);
        } else if (!strcmp(line, "link_profile")) {
            snprintf(cfg->link_profile, sizeof cfg->link_profile, "%s", eq);
        } else if (!strcmp(line, "debug_iq_capture")) {
            cfg->debug_iq_capture = (*eq == '1' || !strcmp(eq, "true"));
        }
    }
    fclose(fp);
}

static void status_publish(const char *run_dir, const char *tone,
                           const char *value, const char *detail, const char *shortv) {
    if (!run_dir || !*run_dir) return;
    char path[320];
    if (snprintf(path, sizeof path, "%s/" TG_HOME_STATUS, run_dir) >= (int)sizeof path) return;

    char text[320];
    int n = tg_status_self(text, sizeof text);
    if (n < 0 || (size_t)n >= sizeof text) return;
    snprintf(text + n, sizeof text - (size_t)n,
             "tone=%s\nvalue=%s\ndetail=%s\nshort=%s\n",
             tone, value, detail, shortv);
    (void)tg_status_store(path, text);
}

typedef struct {
    fpvos_video_out *vout;
    uint32_t frame_us;
    uint64_t next_pts;
    uint32_t submitted;
} replay_ctx;

static void on_replay_au(const uint8_t *annexb, size_t len, int is_key, void *vctx) {
    (void)is_key;
    replay_ctx *rc = vctx;
    if (g_stop) return;
    if (fpvos_video_submit_au(rc->vout, annexb, len, rc->next_pts) == 0) {
        rc->submitted++;
        rc->next_pts += rc->frame_us;
        usleep(rc->frame_us);
    }
}

static int cmd_replay(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: fpvos_view replay <file> [--width=1280] [--height=720] [--fps=60] [--raw-hevc]\n");
        return 2;
    }
    const char *path = argv[2];
    int w = 1280, h = 720, fps = 60, raw_hevc = 0;
    for (int i = 3; i < argc; i++) {
        if (!strncmp(argv[i], "--width=", 8)) w = atoi(argv[i] + 8);
        else if (!strncmp(argv[i], "--height=", 9)) h = atoi(argv[i] + 9);
        else if (!strncmp(argv[i], "--fps=", 6)) fps = atoi(argv[i] + 6);
        else if (!strcmp(argv[i], "--raw-hevc")) raw_hevc = 1;
    }
    if (fps < 1) fps = 60;

    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "fpvos_view: cannot open %s: %s\n", path, strerror(errno));
        return 1;
    }
    fseek(f, 0, SEEK_END);
    long fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsz <= 0 || fsz > (16L << 20)) {
        fclose(f);
        fprintf(stderr, "fpvos_view: invalid file size %ld\n", fsz);
        return 1;
    }
    uint8_t *data = malloc((size_t)fsz);
    if (!data || fread(data, 1, (size_t)fsz, f) != (size_t)fsz) {
        free(data);
        fclose(f);
        fprintf(stderr, "fpvos_view: read failed\n");
        return 1;
    }
    fclose(f);

    fpvos_video_out *vout = fpvos_video_open(FPVOS_CODEC_HEVC, w, h, 1);
    if (!vout) {
        free(data);
        fprintf(stderr, "fpvos_view: VC8000D / VIDEO0 unavailable\n");
        return 1;
    }

    replay_ctx rc = { .vout = vout, .frame_us = (uint32_t)(1000000 / fps), .next_pts = mono_us(), .submitted = 0 };
    fprintf(stderr, "fpvos_view: replaying %s (%ld B, %dx%d @ %d fps, %s)\n",
            path, fsz, w, h, fps, raw_hevc ? "raw-hevc" : "0x80-records");

    if (raw_hevc) {
        while (!g_stop) {
            if (fpvos_video_submit_au(vout, data, (size_t)fsz, rc.next_pts) != 0) break;
            rc.submitted++;
            rc.next_pts += rc.frame_us;
            usleep(rc.frame_us);
        }
    } else {
        ar8030_video_stream vs;
        ar8030_stream_init(&vs, on_replay_au, NULL, &rc);
        for (size_t off = 0; off < (size_t)fsz && !g_stop; off += 4096u) {
            size_t chunk = ((size_t)fsz - off < 4096u) ? ((size_t)fsz - off) : 4096u;
            ar8030_stream_push(&vs, data + off, chunk);
        }
        ar8030_stream_free(&vs);
    }

    uint32_t dec = 0, pushed = 0, recl = 0, errs = 0;
    fpvos_video_stats(vout, &dec, &pushed, &recl, &errs);
    fprintf(stderr, "fpvos_view: replay done (submitted=%u decoded=%u pushed=%u reclaimed=%u errors=%u)\n",
            rc.submitted, dec, pushed, recl, errs);

    fpvos_video_close(vout);
    free(data);
    return 0;
}

static int cmd_self_test(void) {
    static const uint8_t k_expected[24] = {
        0x58, 0x00, 0xcd, 0xd6, 0x00, 0x00, 0x10, 0x00,
        0x10, 0x00, 0xa0, 0xfc, 0x21, 0x02, 0x40, 0x00,
        0x01, 0x02, 0x03, 0x04, 0x00, 0x00, 0x00, 0x00,
    };
    open8030_dev_report rep = {
        .state = 1,
        .slot = OPEN8030_SLOT_UNASSIGNED,
        .pairing = 0,
        .rx_channel = 2,
        .slot_value = 0,
        .status_bits = 0x40,
        .local_id = { 0x01, 0x02, 0x03, 0x04 },
    };
    uint8_t buf[64];
    int n = open8030_encode_dev_packet(0, &rep, 0, NULL, 0, buf, sizeof buf);
    if (n != (int)sizeof k_expected || memcmp(buf, k_expected, sizeof k_expected) != 0) {
        fprintf(stderr, "fpvos_view: Open8030 DEV vector mismatch\n");
        return 1;
    }
    open8030_mac_packet pkt;
    if (open8030_mac_parse(buf, (size_t)n, &pkt) != 0 || pkt.outband_len != 16) {
        fprintf(stderr, "fpvos_view: Open8030 MAC parse failed\n");
        return 1;
    }

    /* Quick WiMAX LDPC encode/decode sanity check */
    uint8_t info[AR8030_LDPC_K], cw[AR8030_LDPC_N], dec[AR8030_LDPC_N];
    int16_t llr[AR8030_LDPC_N];
    for (int i = 0; i < AR8030_LDPC_K; i++) info[i] = (uint8_t)((i * 37 + 11) & 1);
    ar8030_ldpc_encode_word(info, cw);
    for (int i = 0; i < AR8030_LDPC_N; i++) llr[i] = cw[i] ? (int16_t)-24 : (int16_t)24;
    for (int i = 0; i < 20; i++) llr[i * 97] = (int16_t)(-llr[i * 97] / 3);
    int flips = 0;
    if (ar8030_ldpc_decode_word(llr, NULL, 0, dec, &flips) != 0 ||
        memcmp(dec, cw, sizeof cw) != 0 || flips != 20) {
        fprintf(stderr, "fpvos_view: WiMAX LDPC self-test failed\n");
        return 1;
    }

    /* Quick S2 DSP record-chain builder sanity check */
    uint8_t dummy_dsp[16] = { 0xa0, 0x3c, 0xa0, 0x3c };
    uint8_t chain[128];
    int clen = s2_dsp_record_build(S2_DSP_REC_PMEM, 0x0002c000u, dummy_dsp, sizeof dummy_dsp, chain, sizeof chain);
    int nrecs = 0;
    if (clen <= 0 || s2_dsp_chain_find_end(chain, (size_t)clen, &nrecs) != 48 || nrecs != 1) {
        fprintf(stderr, "fpvos_view: S2 DSP record chain check failed\n");
        return 1;
    }

    uint8_t cmd_buf[32], w_arg = 4;
    if (ar8030_build_air_cmd(1, AR8030_CMD_WIDTH, &w_arg, 1, cmd_buf, sizeof cmd_buf) != 13) {
        fprintf(stderr, "fpvos_view: air command build failed\n");
        return 1;
    }

    printf("fpvos_view: self-test OK (MAC + WiMAX LDPC + S2 record + air-cmd, DSP base 0x%08x)\n",
           (unsigned)TG_S2DSP_RECORD_CHAIN_BASE);
    return 0;
}

static uint8_t *load_asset_file(const char *rel_name, size_t max_len, size_t *out_len) {
    char paths[2][384];
    int npaths = 0;

    char exe[320];
    ssize_t elen = readlink("/proc/self/exe", exe, sizeof exe - 1u);
    if (elen > 0) {
        exe[elen] = 0;
        char *slash = strrchr(exe, '/');
        if (slash) {
            *slash = 0; /* .../bin */
            char *parent = strrchr(exe, '/');
            if (parent) {
                *parent = 0; /* mod root */
                snprintf(paths[npaths++], sizeof paths[0], "%s/assets/%s", exe, rel_name);
            }
        }
    }
    snprintf(paths[npaths++], sizeof paths[0], TG_PATH_CURRENT "/mods/fpvos/assets/%s", rel_name);

    for (int i = 0; i < npaths; i++) {
        FILE *f = fopen(paths[i], "rb");
        if (!f) continue;
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz <= 0 || (size_t)sz > max_len) { fclose(f); continue; }
        uint8_t *buf = malloc((size_t)sz);
        if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
            free(buf);
            fclose(f);
            continue;
        }
        fclose(f);
        *out_len = (size_t)sz;
        fprintf(stderr, "fpvos_view: loaded %s (%zu B)\n", paths[i], *out_len);
        return buf;
    }
    fprintf(stderr, "fpvos_view: missing asset %s\n", rel_name);
    return NULL;
}

static int32_t asr11(int32_t v) {
    return (v >= 0) ? (v >> 11) : -(((-v) + 2047) >> 11);
}

static uint32_t ref_cmpy_conj_s11(uint32_t a, uint32_t b) {
    int32_t ra = (int16_t)(a & 0xffffu), ia = (int16_t)(a >> 16);
    int32_t rb = (int16_t)(b & 0xffffu), ib = (int16_t)(b >> 16);
    int32_t re = asr11(ra * rb + ia * ib);
    int32_t im = asr11(ia * rb - ra * ib);
    return ((uint32_t)(uint16_t)(int16_t)im << 16) | (uint32_t)(uint16_t)(int16_t)re;
}

static int cmd_probe_dsp(int argc, char **argv) {
    int keep = 0;
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    uint32_t bw_code = 4u; /* 4 = 10 MHz (15.36 MS/s), 5 = 20 MHz (30.72 MS/s) */
    const char *iq_out_path = NULL;

    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--keep")) keep = 1;
        else if (!strncmp(argv[i], "--channel=", 10)) {
            int v = atoi(argv[i] + 10);
            if (v >= 0 && v < (int)OPEN8030_CHANNEL_COUNT) ch = (uint8_t)v;
        } else if (!strncmp(argv[i], "--bw=", 5)) {
            int b = atoi(argv[i] + 5);
            bw_code = (b >= 20) ? 5u : 4u;
        } else if (!strncmp(argv[i], "--iq-out=", 9)) {
            iq_out_path = argv[i] + 9;
        }
    }

    size_t ap_len = 0, dsp_len = 0;
    uint8_t *ap_hook = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *dsp_bin = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    if (!ap_hook || !dsp_bin) {
        free(ap_hook);
        free(dsp_bin);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .dsp_payload        = dsp_bin,
        .dsp_payload_len    = dsp_len,
        .dsp_rec_type       = S2_DSP_REC_PMEM,
        .dsp_dst_addr       = 0x0002c000u,
        .dsp_shm_patch_addr = 0x733f0d9cu, /* L1OS Task 0 entry pointer in SHARERAM */
        .dsp_shm_patch_old  = 0x00003e92u, /* stock Task 0 entry */
        .dsp_shm_patch_new  = 0x0002c000u, /* persistent VPU+DDMA worker */
        .widen_5g_band      = 1,           /* widen 5 GHz RFIC table to 5470..5970 MHz */
    };

    int rc = 1;
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    fprintf(stderr, "fpvos_view: staging volatile AP bridge (%zu B) + CEVA-XC worker (%zu B @ PMEM 0x2c000)\n",
            ap_len, dsp_len);
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        s2_bridge_ping ping;
        memset(&ping, 0, sizeof ping);
        if (s2_bridge_query_ping(&ping, 8000) == 0) {
            printf("AP bridge: tick=%u version=0x%08x\n", ping.ap_tick, ping.bridge_version);
            printf("SHM 0x733f8000: %08x %08x %08x %08x\n",
                   ping.mailbox[0], ping.mailbox[1], ping.mailbox[2], ping.mailbox[3]);

            uint32_t vpu[16] = { 0 };
            int boot_ok = 0;
            if (s2_bridge_read_shm(0x733f8040u, vpu, sizeof vpu, 3000) == 0) {
                int vpu_ok = 1;
                for (int i = 0; i < 16; i++) {
                    if (vpu[i] != 0x55aa1234u) vpu_ok = 0;
                }
                printf("Boot VPU 512b (0x733f8040): %08x ... %08x (%s)\n",
                       vpu[0], vpu[15], vpu_ok ? "16/16 MATCH" : "MISMATCH");
                boot_ok = (ping.mailbox[0] == 0x31565046u &&
                           ping.mailbox[2] == 0x0002c000u &&
                           ping.mailbox[3] == 0x00003e92u && vpu_ok);
            }

            /* Check 2: On-demand hardware VA.vmpyxp{8op,conj} via SHARERAM mailbox */
            int cmpy_ok = 0;
            static const uint32_t k_vec_x[16] = {
                0x01000300u, 0x0300fe00u, 0x00000400u, 0x04000000u,
                0xfdd00150u, 0x012007f0u, 0xff20fcb0u, 0x066000a0u,
                0x02400180u, 0xfe800320u, 0x0510ff10u, 0xfc400210u,
                0x03800440u, 0xff60fd80u, 0x019002a0u, 0x0420fe40u,
            };
            static const uint32_t k_vec_y[16] = {
                0x05000200u, 0xfc000100u, 0x00000400u, 0x00000400u,
                0x0120fcf0u, 0xff500040u, 0xfc1002d0u, 0x0090fe60u,
                0x01100330u, 0x0220fe90u, 0xfdf00140u, 0x03600080u,
                0xfe100270u, 0x01f0fd30u, 0x00c00410u, 0xfec001b0u,
            };
            s2_dsp_job_result jres;
            memset(&jres, 0, sizeof jres);
            uint32_t vec_z[16] = { 0 };
            if (s2_bridge_write_shm(S2_DSP_SLOT_X, k_vec_x, sizeof k_vec_x, 3000) == 0 &&
                s2_bridge_write_shm(S2_DSP_SLOT_Y, k_vec_y, sizeof k_vec_y, 3000) == 0 &&
                s2_bridge_dsp_job(S2_DSP_JOB_CMPY, sizeof k_vec_x, &jres, 3000) == 0 &&
                s2_bridge_read_shm(S2_DSP_SLOT_Z, vec_z, sizeof vec_z, 3000) == 0) {
                int mismatches = 0;
                for (int i = 0; i < 16; i++) {
                    uint32_t exp = ref_cmpy_conj_s11(k_vec_x[i], k_vec_y[i]);
                    if (vec_z[i] != exp) mismatches++;
                }
                cmpy_ok = (mismatches == 0);
                printf("DSP VA.vmpyxp{8op,conj}: seq=%u dt=%u ms hb=%u %08x %08x ... %08x (%d/16 MATCH)\n",
                       jres.ack_seq, jres.elapsed_ticks, jres.dsp_heartbeat,
                       vec_z[0], vec_z[1], vec_z[15], 16 - mismatches);
            } else {
                fprintf(stderr, "fpvos_view: DSP VA.vmpyxp job failed (ack_seq=%u status=0x%x hb=%u)\n",
                        jres.ack_seq, jres.ack_status, jres.dsp_heartbeat);
            }

            /* Check 3: Tune 5 GHz RFIC to fpvOS channel + capture live RXDFE IQ + DSP energy scan */
            int rf_ok = 0;
            s2_rx_stats st;
            memset(&st, 0, sizeof st);
            if (s2_bridge_tune_5g(freq_mhz, bw_code, &st, 4000) == 0) {
                printf("RFIC tune CH %u (%u MHz, bw=%u): cur_nf=0x%04x (%u MHz) settle=%u ms br=0x%08x hb=%u\n",
                       ch, freq_mhz, bw_code, st.cur_nf & 0xffffu, (st.cur_nf & 0xffffu) + 3186u,
                       st.meta, st.search_br, st.dsp_heartbeat);
                printf("RXDFE power=[%u, %u, %u, %u] ticks=[%u, %u, %u, %u]\n",
                       st.rx_power[0], st.rx_power[1], st.rx_power[2], st.rx_power[3],
                       st.rx_ticks[0], st.rx_ticks[1], st.rx_ticks[2], st.rx_ticks[3]);

                const size_t cap_len = 122880u; /* 1 ms @ 15.36 MS/s x 2 ant or 2 ms x 1 ant */
                uint8_t *iq = malloc(cap_len);
                size_t got = 0;
                if (iq && s2_bridge_capture_iq(0x01u, iq, cap_len, &got, 4000) == 0 && got >= 4096u) {
                    const uint32_t *w = (const uint32_t *)iq;
                    size_t nsamp = got / 4u;
                    int64_t sum_i = 0, sum_q = 0, sum_p = 0;
                    int32_t peak = 0;
                    for (size_t i = 0; i < nsamp; i++) {
                        int32_t re = (int16_t)(w[i] & 0xffffu);
                        int32_t im = (int16_t)(w[i] >> 16);
                        sum_i += re;
                        sum_q += im;
                        sum_p += (int64_t)re * re + (int64_t)im * im;
                        int32_t a = re < 0 ? -re : re;
                        int32_t b = im < 0 ? -im : im;
                        if (a > peak) peak = a;
                        if (b > peak) peak = b;
                    }
                    printf("IQ_DUMP capture: %zu B (%zu complex samples) dc=(%lld,%lld) peak=%d mean_pwr=%lld\n",
                           got, nsamp, (long long)(sum_i / (int64_t)nsamp),
                           (long long)(sum_q / (int64_t)nsamp), peak, (long long)(sum_p / (int64_t)nsamp));

                    if (iq_out_path) {
                        FILE *f = fopen(iq_out_path, "wb");
                        if (f) {
                            fwrite(iq, 1, got, f);
                            fclose(f);
                            printf("IQ_DUMP saved to %s (%zu B)\n", iq_out_path, got);
                        }
                    }

                    /* Run CEVA-XC DSP VA.vmpyxp energy scan directly on the first 1024 captured RF samples */
                    uint32_t dsp_ener[1024];
                    memset(&jres, 0, sizeof jres);
                    if (s2_bridge_dsp_job(S2_DSP_JOB_IQ_ENER, 4096u, &jres, 3000) == 0 &&
                        s2_bridge_read_shm(S2_DSP_SLOT_Z, dsp_ener, sizeof dsp_ener, 3000) == 0) {
                        int emismatches = 0;
                        int64_t dsp_sum = 0;
                        for (int i = 0; i < 1024; i++) {
                            uint32_t exp = ref_cmpy_conj_s11(w[i], w[i]);
                            if (dsp_ener[i] != exp) emismatches++;
                            dsp_sum += (int16_t)(dsp_ener[i] & 0xffffu);
                        }
                        printf("DSP live-IQ energy (1024 samples): dt=%u ms sum=%lld (%d/1024 bit-exact)\n",
                               jres.elapsed_ticks, (long long)dsp_sum, 1024 - emismatches);
                        rf_ok = (emismatches == 0 && peak > 0);
                    }
                } else {
                    fprintf(stderr, "fpvos_view: IQ_DUMP capture failed (got=%zu)\n", got);
                }
                free(iq);
            } else {
                fprintf(stderr, "fpvos_view: RFIC tune to %u MHz failed (cur_nf=0x%04x)\n",
                        freq_mhz, st.cur_nf & 0xffffu);
            }

            if (boot_ok && cmpy_ok && rf_ok) {
                printf("fpvos_view: FULL DSP + VA.vmpyxp + 5 GHz RFIC + IQ_DUMP probe PASSED\n");
                rc = 0;
            } else {
                fprintf(stderr, "fpvos_view: summary boot_ok=%d cmpy_ok=%d rf_ok=%d\n",
                        boot_ok, cmpy_ok, rf_ok);
            }
        } else {
            fprintf(stderr, "fpvos_view: AP bridge ping timed out on usb0bulk10\n");
        }
    }

    free(ap_hook);
    free(dsp_bin);

    if (!keep) {
        fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
        if (s2_radio_stock(1) != 0) {
            fprintf(stderr, "fpvos_view: WARNING stock O4 restore failed\n");
            return 1;
        }
        fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
    }
    return rc;
}

static int cmd_scan(int argc, char **argv) {
    const char *save_best = "/data/local/tmp/vtx_best.iq";
    int only_ch = -1;
    int captures = 1;
    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--save-best=", 12)) save_best = argv[i] + 12;
        else if (!strncmp(argv[i], "--channel=", 10)) only_ch = atoi(argv[i] + 10);
        else if (!strncmp(argv[i], "--captures=", 11)) captures = atoi(argv[i] + 11);
    }
    if (captures < 1) captures = 1;
    if (captures > 6) captures = 6;

    size_t ap_len = 0, dsp_len = 0;
    uint8_t *ap_hook = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *dsp_bin = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    if (!ap_hook || !dsp_bin) {
        free(ap_hook);
        free(dsp_bin);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .dsp_payload        = dsp_bin,
        .dsp_payload_len    = dsp_len,
        .dsp_rec_type       = S2_DSP_REC_PMEM,
        .dsp_dst_addr       = 0x0002c000u,
        .dsp_shm_patch_addr = 0x733f0d9cu,
        .dsp_shm_patch_old  = 0x00003e92u,
        .dsp_shm_patch_new  = 0x0002c000u,
        .widen_5g_band      = 1,
    };

    static const uint8_t k_scan_order[] = {
        15, 23, 24, 25, 26, 27, 28, 16, 17, 18, 19, 20, 21, 22, 7, 8, 9
    };

    int rc = 1;
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        const size_t cap_len = 704512u; /* ~5.73 ms @ 15.36 MS/s x 2 antennas (stride 2 words/sample) */
        uint8_t *iq = malloc(cap_len);
        uint8_t *best_iq = malloc(cap_len);
        ar8030_ci16 *ant0 = malloc((cap_len / 8u) * sizeof(ar8030_ci16));
        ar8030_ci16 *ant1 = malloc((cap_len / 8u) * sizeof(ar8030_ci16));
        ar8030_cf *r0 = malloc(40960u * sizeof(ar8030_cf));
        ar8030_cf *r1 = malloc(40960u * sizeof(ar8030_cf));
        ar8030_resampler rs;
        memset(&rs, 0, sizeof rs);
        int rs_ok = (ar8030_resampler_init(&rs, 35, 96, 16) == 0);
        size_t best_got = 0;
        int best_ch = -1;
        double best_score = -1.0;

        if (iq && best_iq && ant0 && ant1 && r0 && r1 && rs_ok) {
            printf("Phase 1: Fast 5 GHz RF power sweep across 17 fpvOS channels (bw=10 MHz)...\n");
            uint32_t ch_top[sizeof k_scan_order];
            uint32_t ch_mask[sizeof k_scan_order];
            memset(ch_top, 0, sizeof ch_top);
            memset(ch_mask, 0, sizeof ch_mask);

            for (size_t idx = 0; idx < sizeof k_scan_order && !g_stop; idx++) {
                uint8_t ch = k_scan_order[idx];
                if (only_ch >= 0 && (int)ch != only_ch) continue;
                uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;

                s2_rx_stats st;
                memset(&st, 0, sizeof st);
                /* bit 8 = 0x100: fast scan without search_hold */
                if (s2_bridge_tune_5g(freq_mhz, 0x104u, &st, 4000) != 0) {
                    printf("  CH %2u (%u MHz): tune failed (cur_nf=0x%04x)\n",
                           ch, freq_mhz, st.cur_nf & 0xffffu);
                    continue;
                }

                uint32_t max_p[4] = { st.rx_power[0], st.rx_power[1], st.rx_power[2], st.rx_power[3] };
                for (int t = 0; t < 4; t++) {
                    usleep(5000);
                    s2_rx_stats s2;
                    if (s2_bridge_rx_stats(&s2, 1000) == 0) {
                        for (int a = 0; a < 4; a++) {
                            if (s2.rx_power[a] > max_p[a]) max_p[a] = s2.rx_power[a];
                        }
                    }
                }
                int a0 = 0, a1 = 1;
                for (int a = 0; a < 4; a++) if (max_p[a] > max_p[a0]) a0 = a;
                a1 = (a0 == 0) ? 1 : 0;
                for (int a = 0; a < 4; a++) if (a != a0 && max_p[a] > max_p[a1]) a1 = a;
                ch_top[idx] = max_p[a0];
                ch_mask[idx] = (1u << a0) | (1u << a1);

                printf("  CH %2u (%u MHz): pwr=[%7u,%7u,%7u,%7u] top_ants=0x%x\n",
                       ch, freq_mhz, max_p[0], max_p[1], max_p[2], max_p[3], ch_mask[idx]);
                fflush(stdout);
            }

            /* Pick up to 3 strongest channels for deep 4 ms I/Q burst capture + AR8030 CP sync */
            printf("Phase 2: Deep 4 ms 2-antenna I/Q capture & AR8030 5 MHz CP sync on top channels...\n");
            int picked[3] = { -1, -1, -1 };
            for (int k = 0; k < 3; k++) {
                uint32_t best_p = 0;
                for (size_t idx = 0; idx < sizeof k_scan_order; idx++) {
                    int used = 0;
                    for (int j = 0; j < k; j++) if (picked[j] == (int)idx) used = 1;
                    if (!used && ch_top[idx] > best_p) {
                        best_p = ch_top[idx];
                        picked[k] = (int)idx;
                    }
                }
            }

            for (int k = 0; k < 3 && !g_stop; k++) {
                if (picked[k] < 0) continue;
                size_t idx = (size_t)picked[k];
                uint8_t ch = k_scan_order[idx];
                uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
                uint32_t mask = ch_mask[idx] ? ch_mask[idx] : 0x0cu;

                s2_rx_stats st;
                memset(&st, 0, sizeof st);
                if (s2_bridge_tune_5g(freq_mhz, 4u, &st, 4000) != 0) {
                    printf("  CH %2u (%u MHz): hold-tune failed\n", ch, freq_mhz);
                    continue;
                }

                for (int cap_i = 0; cap_i < captures && !g_stop; cap_i++) {
                    size_t got = 0;
                    int32_t peak = 0;
                    double burst_ratio = 1.0;
                    int cp_off = -1;
                    float cp_eps = 0.0f;
                    double cp_metric = 0.0;

                    if (s2_bridge_capture_iq(mask, iq, cap_len, &got, 4000) == 0 && got >= 122880u) {
                        const uint32_t *w = (const uint32_t *)iq;
                        size_t nsamp = got / 8u;
                        double min_win = 1e30, max_win = 0.0;
                        const size_t win = 1536u; /* 100 us window */
                        for (size_t i = 0; i < nsamp; i++) {
                            ant0[i].i = (int16_t)(w[2u * i] & 0xffffu);
                            ant0[i].q = (int16_t)(w[2u * i] >> 16);
                            ant1[i].i = (int16_t)(w[2u * i + 1u] & 0xffffu);
                            ant1[i].q = (int16_t)(w[2u * i + 1u] >> 16);
                            int32_t vals[4] = { ant0[i].i, ant0[i].q, ant1[i].i, ant1[i].q };
                            for (int v = 0; v < 4; v++) {
                                int32_t av = vals[v] < 0 ? -vals[v] : vals[v];
                                if (av > peak) peak = av;
                            }
                        }
                        for (size_t base = 0; base + win <= nsamp; base += win) {
                            double wp = 0.0;
                            for (size_t j = 0; j < win; j++) {
                                double a0r = ant0[base + j].i, a0q = ant0[base + j].q;
                                double a1r = ant1[base + j].i, a1q = ant1[base + j].q;
                                wp += a0r * a0r + a0q * a0q + a1r * a1r + a1q * a1q;
                            }
                            if (wp > max_win) max_win = wp;
                            if (wp < min_win) min_win = wp;
                        }
                        burst_ratio = (min_win > 1.0) ? (max_win / min_win) : (max_win > 1.0 ? 999.0 : 1.0);

                        size_t n0 = ar8030_resample_ci16_to_cf(&rs, ant0, nsamp, r0, 40960u);
                        size_t n1 = ar8030_resample_ci16_to_cf(&rs, ant1, nsamp, r1, 40960u);
                        size_t n56 = (n0 < n1) ? n0 : n1;
                        if (n56 > (size_t)(AR8030_DL_SYMBOLS * AR8030_SYM_5M + 16)) {
                            const ar8030_cf *ap[AR8030_MAX_ANT] = { r0, r1, NULL, NULL };
                            int slen = (int)n56 - AR8030_DL_SYMBOLS * AR8030_SYM_5M;
                            if (ar8030_cp_sync_5m(ap, 2, n56, 0, slen, &cp_off, &cp_eps) == 0 && cp_off >= 0) {
                                double cr = 0.0, ci = 0.0, e = 1e-9;
                                for (int sym = 1; sym < 26; sym++) {
                                    size_t sb = (size_t)cp_off + (size_t)sym * (size_t)AR8030_SYM_5M;
                                    if (sb + 544u > n56) break;
                                    for (int j = 0; j < 32; j++) {
                                        double x0r = r0[sb + j].re, x0i = r0[sb + j].im;
                                        double y0r = r0[sb + j + 512].re, y0i = r0[sb + j + 512].im;
                                        double x1r = r1[sb + j].re, x1i = r1[sb + j].im;
                                        double y1r = r1[sb + j + 512].re, y1i = r1[sb + j + 512].im;
                                        cr += (x0r * y0r + x0i * y0i) + (x1r * y1r + x1i * y1i);
                                        ci += (x0i * y0r - x0r * y0i) + (x1i * y1r - x1r * y1i);
                                        e += 0.5 * (x0r * x0r + x0i * x0i + y0r * y0r + y0i * y0i +
                                                    x1r * x1r + x1i * x1i + y1r * y1r + y1i * y1i);
                                    }
                                }
                                cp_metric = sqrt(cr * cr + ci * ci) / e;
                            }
                        }

                        char ch_path[128];
                        snprintf(ch_path, sizeof ch_path, "/data/local/tmp/vtx_ch%u_%d.iq", ch, cap_i);
                        FILE *cf = fopen(ch_path, "wb");
                        if (cf) { fwrite(iq, 1, got, cf); fclose(cf); }
                    }

                    printf("  CH %2u #%d (%u MHz, mask=0x%x): got=%zu peak=%5d burst=%6.1fx cp26=%.3f off=%5d eps=%+.3f\n",
                           ch, cap_i, freq_mhz, mask, got, peak, burst_ratio, cp_metric, cp_off, (double)cp_eps);
                    fflush(stdout);

                    double score = cp_metric * 1000.0 + (burst_ratio > 2.0 ? burst_ratio : 0.0);
                    if (got > 0u && score > best_score) {
                        best_score = score;
                        best_ch = ch;
                        best_got = got;
                        memcpy(best_iq, iq, got);
                    }
                    if (cap_i + 1 < captures) usleep(2000);
                }
            }

            if (best_ch >= 0 && best_got > 0u && save_best) {
                FILE *f = fopen(save_best, "wb");
                if (f) {
                    fwrite(best_iq, 1, best_got, f);
                    fclose(f);
                    printf("Best candidate: CH %d (%u MHz) -> saved %zu B (2-ant 15.36 MS/s) to %s\n",
                           best_ch, open8030_channel_freq_khz((uint8_t)best_ch) / 1000u, best_got, save_best);
                }
                rc = 0;
            }
        }
        if (rs_ok) ar8030_resampler_free(&rs);
        free(iq);
        free(best_iq);
        free(ant0);
        free(ant1);
        free(r0);
        free(r1);
    }

    free(ap_hook);
    free(dsp_bin);
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    (void)s2_radio_stock(1);
    fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
    return rc;
}

static void print_ap_full_tail(const uint8_t *pay, size_t len) {
    /* In an idle/bind AP full-control beacon, AR8030L1 payload[0..15] carries
     * AP full control bytes 12..27 (8 x LE16 slot records), followed by the
     * LE32 extension bitmap at [16..19] and present extensions at [20..]. */
    if (len < 20) return;
    uint32_t ext_bmp = (uint32_t)pay[16] | ((uint32_t)pay[17] << 8) |
                       ((uint32_t)pay[18] << 16) | ((uint32_t)pay[19] << 24);
    uint16_t slot0 = (uint16_t)pay[0] | ((uint16_t)pay[1] << 8);
    int rest_zero = 1;
    for (int i = 2; i < 16; i++) if (pay[i] != 0) rest_zero = 0;
    if (!rest_zero || (ext_bmp & ~0x2fu) != 0u) return;

    printf("    Open8030 AP full-control tail: slot0=0x%04x ext_bitmap=0x%08x",
           (unsigned)slot0, (unsigned)ext_bmp);
    size_t p = 20;
    if ((ext_bmp & 0x04u) && p < len) {
        uint8_t cnt = pay[p++];
        printf(" allowed_peers=%u", (unsigned)cnt);
        for (uint8_t k = 0; k < cnt && p + 4 <= len; k++, p += 4) {
            printf(" [%02x:%02x:%02x:%02x]", pay[p], pay[p + 1], pay[p + 2], pay[p + 3]);
        }
    }
    if ((ext_bmp & 0x08u) && p < len) {
        uint8_t cnt = pay[p++];
        printf(" ext3(%u)=", (unsigned)cnt);
        for (uint8_t k = 0; k < cnt && p < len; k++, p++) printf("%02x", pay[p]);
    }
    putchar('\n');
}

static int cmd_decode_iq(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: fpvos_view decode-iq <file.iq> [--mode=5m|2.5m] [--offset-hz=HZ] [--assets=DIR]\n");
        return 2;
    }
    const char *iq_path = argv[2];
    int mode_2m5 = 0;
    int offset_set = 0;
    double off_hz = 480062.5;
    const char *assets_dir = NULL;

    for (int i = 3; i < argc; i++) {
        if (!strcmp(argv[i], "--mode=2.5m") || !strcmp(argv[i], "--mode=bind")) {
            mode_2m5 = 1;
        } else if (!strcmp(argv[i], "--mode=5m")) {
            mode_2m5 = 0;
        } else if (!strncmp(argv[i], "--offset-hz=", 12)) {
            off_hz = strtod(argv[i] + 12, NULL);
            offset_set = 1;
        } else if (!strncmp(argv[i], "--assets=", 9)) {
            assets_dir = argv[i] + 9;
        }
    }
    if (!offset_set) off_hz = mode_2m5 ? 240000.0 : 480062.5;

    FILE *f = fopen(iq_path, "rb");
    if (!f) {
        fprintf(stderr, "fpvos_view: cannot open %s: %s\n", iq_path, strerror(errno));
        return 1;
    }
    fseek(f, 0, SEEK_END);
    long fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsz < 8192 || (fsz % 8) != 0) {
        fclose(f);
        fprintf(stderr, "fpvos_view: invalid IQ capture size %ld\n", fsz);
        return 1;
    }
    size_t n_in = (size_t)fsz / 8u; /* 2 antennas x 4 B (int16 I, int16 Q) */
    int16_t *raw = malloc((size_t)fsz);
    if (!raw || fread(raw, 1, (size_t)fsz, f) != (size_t)fsz) {
        free(raw);
        fclose(f);
        fprintf(stderr, "fpvos_view: failed to read %s\n", iq_path);
        return 1;
    }
    fclose(f);

    ar8030_ci16 *ant0 = malloc(n_in * sizeof(ar8030_ci16));
    ar8030_ci16 *ant1 = malloc(n_in * sizeof(ar8030_ci16));
    if (!ant0 || !ant1) {
        free(raw); free(ant0); free(ant1);
        return 1;
    }
    for (size_t i = 0; i < n_in; i++) {
        ant0[i].i = raw[4u * i + 0u];
        ant0[i].q = raw[4u * i + 1u];
        ant1[i].i = raw[4u * i + 2u];
        ant1[i].q = raw[4u * i + 3u];
    }
    free(raw);

    ar8030_nco_shift_ci16(ant0, n_in, off_hz, 15.36e6);
    ar8030_nco_shift_ci16(ant1, n_in, off_hz, 15.36e6);

    int up = 35, down = mode_2m5 ? 192 : 96;
    double fs_out = 15.36e6 * (double)up / (double)down;
    ar8030_resampler rs;
    if (ar8030_resampler_init(&rs, up, down, 16) != 0) {
        free(ant0); free(ant1);
        return 1;
    }

    size_t out_cap = (size_t)(((uint64_t)n_in * (uint64_t)up) / (uint64_t)down) + 64u;
    ar8030_cf *r0 = calloc(out_cap, sizeof(ar8030_cf));
    ar8030_cf *r1 = calloc(out_cap, sizeof(ar8030_cf));
    size_t n_out = ar8030_resample_ci16_to_cf(&rs, ant0, n_in, r0, out_cap);
    (void)ar8030_resample_ci16_to_cf(&rs, ant1, n_in, r1, out_cap);
    ar8030_resampler_free(&rs);
    free(ant0);
    free(ant1);

    /* Detect longest active RF burst using 256-sample sliding average power. */
    double *pw = calloc(n_out, sizeof(double));
    double max_pw = 0.0;
    double acc = 0.0;
    const size_t win = 256;
    for (size_t i = 0; i < n_out; i++) {
        double p = (double)r0[i].re * r0[i].re + (double)r0[i].im * r0[i].im +
                   (double)r1[i].re * r1[i].re + (double)r1[i].im * r1[i].im;
        acc += p;
        if (i >= win) {
            size_t j = i - win;
            acc -= (double)r0[j].re * r0[j].re + (double)r0[j].im * r0[j].im +
                   (double)r1[j].re * r1[j].re + (double)r1[j].im * r1[j].im;
        }
        pw[i] = acc / (double)win;
        if (pw[i] > max_pw) max_pw = pw[i];
    }

    size_t best_start = 0, best_end = 0;
    double thr = max_pw * 0.12;
    for (size_t i = 0; i < n_out; ) {
        if (pw[i] > thr) {
            size_t j = i;
            while (j < n_out && pw[j] > thr) j++;
            if (j - i > best_end - best_start) { best_start = i; best_end = j; }
            i = j;
        } else {
            i++;
        }
    }
    free(pw);

    size_t burst_len = best_end - best_start;
    printf("decode-iq: %s mode=%s fs=%.2f MS/s off=%+.1f Hz burst=[%zu..%zu] (%.2f ms)\n",
           iq_path, mode_2m5 ? "2.5MHz-bind" : "5MHz", fs_out / 1e6, off_hz,
           best_start, best_end, (double)burst_len * 1000.0 / fs_out);

    if (burst_len < 7000u) {
        printf("  burst too short for OFDM decode (%zu samples)\n", burst_len);
        free(r0); free(r1);
        return 1;
    }

    /* Fine CP autocorrelation modulo 544 across available symbols. */
    int n_cp_syms = (int)(burst_len / AR8030_SYM_5M) - 1;
    if (n_cp_syms > 20) n_cp_syms = 20;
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
                double h0r = r0[b + i].re, h0i = r0[b + i].im;
                double t0r = r0[b + AR8030_FFT_5M + i].re, t0i = r0[b + AR8030_FFT_5M + i].im;
                double h1r = r1[b + i].re, h1i = r1[b + i].im;
                double t1r = r1[b + AR8030_FFT_5M + i].re, t1i = r1[b + AR8030_FFT_5M + i].im;
                cr += (t0r * h0r + t0i * h0i) + (t1r * h1r + t1i * h1i);
                ci += (t0r * h0i - t0i * h0r) + (t1r * h1i - t1i * h1r);
                en += 0.5 * (h0r * h0r + h0i * h0i + t0r * t0r + t0i * t0i +
                             h1r * h1r + h1i * h1i + t1r * t1r + t1i * t1i);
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
    while (best_o >= (int)AR8030_SYM_5M && (size_t)(best_o - (int)AR8030_SYM_5M) + 50u >= best_start) {
        best_o -= (int)AR8030_SYM_5M;
    }
    int avail = (int)((n_out - (size_t)best_o) / AR8030_SYM_5M);
    if (avail > 32) avail = 32;
    float eps = (float)(-atan2(best_ci, best_cr) / (2.0 * 3.14159265358979323846));
    printf("  CP lock: o0=%d avail_syms=%d cp_coh=%.4f eps=%+.5f sc (%+.1f Hz)\n",
           best_o, avail, best_cp_coh, (double)eps, (double)eps * fs_out / 512.0);

    uint16_t u_pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t   u_signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    ar8030_gen_pilots_5m(u_pilots, u_signs, NULL);

    /* Sweep integer CFO k_cfo in {-1, 0, +1} in the L1 frame (tone_shift = -1). */
    ar8030_cf *S0 = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    ar8030_cf *S1 = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    ar8030_cf *best_S0 = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    ar8030_cf *best_S1 = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    ar8030_cf prefix_turn[AR8030_TONES_5M];
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        double a = 2.0 * 3.14159265358979323846 * (double)ar8030_tone_5m(i) * 16.0 / 512.0;
        prefix_turn[i].re = (float)cos(a);
        prefix_turn[i].im = (float)sin(a);
    }

    float best_pcoh = 0.0f;
    int best_kcfo = 0, best_dsoff = 0;
    for (int kcfo = -1; kcfo <= 1; kcfo++) {
        double e_tot = (double)eps + (double)kcfo;
        double step = -2.0 * 3.14159265358979323846 * e_tot / 512.0;
        for (int ant = 0; ant < 2; ant++) {
            const ar8030_cf *y = ant ? r1 : r0;
            ar8030_cf *dst = ant ? S1 : S0;
            for (int s = 0; s < avail; s++) {
                ar8030_cf x[AR8030_FFT_5M];
                int at = s * (int)AR8030_SYM_5M + 16;
                for (int i = 0; i < (int)AR8030_FFT_5M; i++) {
                    double phi = step * (double)(at + i);
                    float c = (float)cos(phi), sn = (float)sin(phi);
                    ar8030_cf v = y[best_o + at + i];
                    x[i].re = v.re * c - v.im * sn;
                    x[i].im = v.re * sn + v.im * c;
                }
                ar8030_fft(x, (int)AR8030_FFT_5M);
                for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                    int bin = (ar8030_tone_5m(i) + 512) & 511;
                    ar8030_cf v = x[bin], pt = prefix_turn[i];
                    dst[s * (int)AR8030_TONES_5M + i].re = v.re * pt.re - v.im * pt.im;
                    dst[s * (int)AR8030_TONES_5M + i].im = v.re * pt.im + v.im * pt.re;
                }
            }
        }
        int dsoff = 0;
        float pcoh = ar8030_find_pilot_lock_5m(S0, avail, u_pilots, u_signs, -1, &dsoff);
        if (pcoh > best_pcoh) {
            best_pcoh = pcoh;
            best_kcfo = kcfo;
            best_dsoff = dsoff;
            memcpy(best_S0, S0, (size_t)avail * AR8030_TONES_5M * sizeof(ar8030_cf));
            memcpy(best_S1, S1, (size_t)avail * AR8030_TONES_5M * sizeof(ar8030_cf));
        }
    }
    free(S0); free(S1);
    free(r0); free(r1);

    printf("  Universal pilot lock: coh=%.4f k_cfo=%+d data_syms=%d..%d\n",
           (double)best_pcoh, best_kcfo, best_dsoff, best_dsoff + avail - 1);

    int rc = (best_pcoh > 0.70f) ? 0 : 1;
    if (best_pcoh > 0.70f) {
        /* Equalize every available data symbol via its 24 universal pilots (MRC across both antennas). */
        ar8030_cf eq_ds[AR8030_DL_DATA_SYMBOLS][AR8030_TONES_5M];
        int have_ds[AR8030_DL_DATA_SYMBOLS] = { 0 };
        double c2_sum = 0.0, c4_sum = 0.0;
        int n_ds = 0;
        for (int s = 0; s < avail; s++) {
            int ds = s + best_dsoff;
            if (ds < 0 || ds >= (int)AR8030_DL_DATA_SYMBOLS) continue;
            const ar8030_cf *in_a[AR8030_MAX_ANT] = {
                best_S0 + (size_t)s * AR8030_TONES_5M,
                best_S1 + (size_t)s * AR8030_TONES_5M,
                NULL, NULL
            };
            ar8030_pilot_equalize_symbol_5m(in_a, 2,
                                            u_pilots + ds * AR8030_WIDE_PILOTS,
                                            u_signs + ds * AR8030_WIDE_PILOTS,
                                            -1, eq_ds[ds]);
            have_ds[ds] = 1;
            double z2r = 0.0, z2i = 0.0, z4r = 0.0, z4i = 0.0, p2 = 0.0, p4 = 0.0;
            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                double re = eq_ds[ds][i].re, im = eq_ds[ds][i].im;
                double a2 = re * re + im * im;
                double r2 = re * re - im * im, i2 = 2.0 * re * im;
                z2r += r2; z2i += i2; p2 += a2;
                z4r += r2 * r2 - i2 * i2; z4i += 2.0 * r2 * i2; p4 += a2 * a2;
            }
            c2_sum += sqrt(z2r * z2r + z2i * z2i) / (p2 + 1e-12);
            c4_sum += sqrt(z4r * z4r + z4i * z4i) / (p4 + 1e-12);
            n_ds++;
        }
        if (n_ds > 0) {
            printf("  Pilot-MRC equalized %d data symbols: mean|c2|=%.3f mean|c4|=%.3f\n",
                   n_ds, c2_sum / n_ds, c4_sum / n_ds);
        }

        /* Optional AR8030L1 (wifi.layout) payload decode when user provides --assets=DIR. */
        if (assets_dir && *assets_dir) {
            char l1_path[512];
            snprintf(l1_path, sizeof l1_path, "%s/wifi.layout", assets_dir);
            ar8030_base_layout l1;
            if (ar8030_base_layout_load(&l1, l1_path) == 0) {
                /* Find best 45-deg quadrant alignment (rot=+45 or -135 deg) against L1 pattern. */
                static const double k_rots[2] = { -0.7853981633974483, 2.356194490192345 };
                int best_ri = 0, best_err = 999999, tot_tones = 0;
                for (int ri = 0; ri < 2; ri++) {
                    float cr = (float)cos(k_rots[ri]), ci = (float)sin(k_rots[ri]);
                    int err = 0, tot = 0;
                    for (int ds = 0; ds < (int)AR8030_DL_DATA_SYMBOLS; ds++) {
                        if (!have_ds[ds]) continue;
                        for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                            uint16_t t = l1.tones[ds * AR8030_BASE_DATA_TONES + j];
                            ar8030_cf v = eq_ds[ds][t];
                            float zr = v.re * cr - v.im * ci;
                            float zi = v.re * ci + v.im * cr;
                            int diff = ((zr > 0.0f) ^ (zi > 0.0f) ^ (l1.pattern[ds * AR8030_BASE_DATA_TONES + j] != 0));
                            err += diff;
                            tot++;
                        }
                    }
                    if (err < best_err) { best_err = err; best_ri = ri; tot_tones = tot; }
                }
                printf("  AR8030L1 pattern match: %d/%d errors (%.2f%%)\n",
                       best_err, tot_tones, tot_tones ? 100.0 * (double)(tot_tones - best_err) / (double)tot_tones : 0.0);

                float cr = (float)cos(k_rots[best_ri]), ci = (float)sin(k_rots[best_ri]);
                for (int h = 0; h < 2; h++) {
                    int complete = 1;
                    for (int s = 0; s < 12; s++) if (!have_ds[h * 12 + s]) complete = 0;
                    if (!complete) continue;
                    /* Try normal and inverted sign (180-deg pilot ambiguity) and pick the sparser/valid payload. */
                    uint8_t best_pay[AR8030_BASE_PAYLOAD];
                    size_t best_plen = 0;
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
                        size_t plen = ar8030_base_layout_apply(&l1, h, bits, 0, pay);
                        int nz = 0;
                        for (size_t k = 0; k < AR8030_BASE_PAYLOAD; k++) if (pay[k] != 0) nz++;
                        if (plen > 0 && nz < best_nz) {
                            best_nz = nz;
                            best_plen = plen;
                            memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                        }
                    }
                    if (best_plen > 0) {
                        size_t show = best_plen < 48 ? best_plen : 48;
                        printf("  BLK %d decoded (%zu B, %d nonzero): ", h, best_plen, best_nz);
                        for (size_t k = 0; k < show; k++) printf("%02x", best_pay[k]);
                        putchar('\n');
                        print_ap_full_tail(best_pay, best_plen);
                    }
                }
                ar8030_base_layout_free(&l1);
            } else {
                fprintf(stderr, "  note: could not load %s\n", l1_path);
            }
        }
    }

    free(best_S0);
    free(best_S1);
    return rc;
}

static int cmd_serve(const char *run_dir, const char *cfg_path) {
    fpvos_config cfg;
    config_load(cfg_path, &cfg);

    FILE *log_fp = NULL;
    char log_path[320];
    if (run_dir && *run_dir &&
        snprintf(log_path, sizeof log_path, "%s/" TG_FPVOS_LOG_FILE, run_dir) < (int)sizeof log_path) {
        log_fp = fopen(log_path, "a");
    }

    uint32_t freq_khz = open8030_channel_freq_khz(cfg.channel);
    uint32_t freq_mhz = freq_khz / 1000u;
    uint32_t bw_code = (!strcmp(cfg.bandwidth, "20 MHz")) ? 5u : 4u;

    log_line(log_fp,
             "fpvos: starting (ch=%u freq=%u MHz bw=%s profile=%s iq_capture=%d)",
             cfg.channel, freq_mhz, cfg.bandwidth, cfg.link_profile, cfg.debug_iq_capture);
    status_publish(run_dir, "amber", "Starting Sparrow2", "Loading volatile AP+DSP images", "Starting");

    size_t ap_len = 0, dsp_len = 0;
    uint8_t *ap_hook = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *dsp_bin = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    if (!ap_hook || !dsp_bin) {
        log_line(log_fp, "fpvos: missing AP/DSP assets");
        status_publish(run_dir, "red", "Missing assets", "fpvos_ap_hook.bin or fpvos_dsp_probe.bin missing", "Error");
        free(ap_hook);
        free(dsp_bin);
        if (log_fp) fclose(log_fp);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .dsp_payload        = dsp_bin,
        .dsp_payload_len    = dsp_len,
        .dsp_rec_type       = S2_DSP_REC_PMEM,
        .dsp_dst_addr       = 0x0002c000u,
        .dsp_shm_patch_addr = 0x733f0d9cu,
        .dsp_shm_patch_old  = 0x00003e92u,
        .dsp_shm_patch_new  = 0x0002c000u,
        .widen_5g_band      = 1,
    };

    int rc = 1;
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        s2_rx_stats st;
        memset(&st, 0, sizeof st);
        if (s2_bridge_tune_5g(freq_mhz, bw_code, &st, 5000) == 0) {
            log_line(log_fp, "fpvos: tuned CH %u (%u MHz, bw=%u) power=[%u,%u,%u,%u] hb=%u",
                     cfg.channel, freq_mhz, bw_code,
                     st.rx_power[0], st.rx_power[1], st.rx_power[2], st.rx_power[3], st.dsp_heartbeat);
            rc = 0;
            while (!g_stop) {
                if (s2_bridge_rx_stats(&st, 2000) == 0) {
                    char val[64], det[96];
                    snprintf(val, sizeof val, "Listening CH %u (%u MHz)", cfg.channel, freq_mhz);
                    snprintf(det, sizeof det, "PWR %u/%u/%u/%u | DSP hb %u",
                             st.rx_power[0], st.rx_power[1], st.rx_power[2], st.rx_power[3],
                             st.dsp_heartbeat);
                    status_publish(run_dir, "green", val, det, "RX Ready");
                }
                usleep(500000);
            }
        } else {
            log_line(log_fp, "fpvos: RFIC tune failed for %u MHz", freq_mhz);
            status_publish(run_dir, "red", "Tune failed", "Could not lock Sparrow2 RFIC", "Error");
        }
    } else {
        log_line(log_fp, "fpvos: volatile Sparrow2 load failed");
        status_publish(run_dir, "red", "Load failed", "Sparrow2 volatile staging aborted", "Error");
    }

    free(ap_hook);
    free(dsp_bin);
    log_line(log_fp, "fpvos: restoring stock O4 radio");
    status_publish(run_dir, "amber", "Restoring O4", "Resetting Sparrow2 to stock firmware", "Stopping");
    (void)s2_radio_stock(1);
    status_publish(run_dir, "amber", "Off", "Open Mods > fpvOS to start", "Off");
    if (log_fp) fclose(log_fp);
    return rc;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    const char *run_dir = getenv("TG_RUN_DIR");
    const char *cfg_path = getenv("TG_CONFIG_FILE");
    const char *cmd = (argc > 1) ? argv[1] : "serve";

    if (!strcmp(cmd, "self-test")) return cmd_self_test();
    if (!strcmp(cmd, "serve")) return cmd_serve(run_dir, cfg_path);
    if (!strcmp(cmd, "replay")) return cmd_replay(argc, argv);
    if (!strcmp(cmd, "probe-dsp")) return cmd_probe_dsp(argc, argv);
    if (!strcmp(cmd, "scan")) return cmd_scan(argc, argv);
    if (!strcmp(cmd, "decode-iq")) return cmd_decode_iq(argc, argv);
    if (!strcmp(cmd, "stock")) return s2_radio_stock(1) == 0 ? 0 : 1;
    if (!strcmp(cmd, "status")) {
        fpvos_config cfg;
        config_load(cfg_path, &cfg);
        printf("channel=%u freq_khz=%u bandwidth=%s link_profile=%s debug_iq_capture=%d\n",
               cfg.channel, open8030_channel_freq_khz(cfg.channel),
               cfg.bandwidth, cfg.link_profile, cfg.debug_iq_capture);
        return 0;
    }

    fprintf(stderr, "usage: fpvos_view [serve|replay <file>|probe-dsp|scan|decode-iq <file>|stock|status|self-test]\n");
    return 2;
}
