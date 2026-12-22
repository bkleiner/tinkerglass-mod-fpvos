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
 *   lock        Stage A multi-burst TDD rhythm lock on Sparrow2 624/122.88 MHz hardware clock
 *   bind        Stage A rhythm lock + DEV pairing burst staging + DRYRUN timed trigger
 *   rx-live     Continuous 1 kHz FIQ1 async USB3 receiver -> AR8030 PHY/MAC -> optional VC8000D video
 *   decode-iq   Offline-decode a Sparrow2 15.36 MS/s 2-ant .iq capture (5 MHz or 2.5 MHz bind mode)
 *   decode-fiq  Offline-decode a continuous 1 kHz .fiq capture recorded by rx-live --save=FILE
 *   status      Print effective config and resolved channel frequency
 *   self-test   Verify MAC, WiMAX LDPC, S2 DSP record-chain, and 512-pt FFT/IFFT on device
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <math.h>
#include <pthread.h>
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
#include "ar8030_tx.h"
#include "fpvos_osd_link.h"
#include "fpvos_rx.h"
#include "open8030_dev.h"
#include "open8030_mac.h"
#include "s2_loader.h"
#include "fpvos_view_internal.h"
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

volatile sig_atomic_t g_stop = 0;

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

    /* Quick rhythm tracker + UL DEV frame sanity check */
    ar8030_rhythm_tracker rt;
    ar8030_rhythm_init(&rt, 0.0, 0.0, 0.0);
    for (int k = 0; k < 6; k++) {
        uint32_t tk = (uint32_t)(0xfffff000u + (uint32_t)llround((double)k * AR8030_TDD_CYCLE_5M_US * AR8030_S2_TICKS_PER_US));
        if (ar8030_rhythm_observe_u32(&rt, tk) != 1) {
            fprintf(stderr, "fpvos_view: rhythm tracker observe failed\n");
            return 1;
        }
    }
    ar8030_ul_slot uls;
    if (!rt.locked || ar8030_rhythm_next_ul_u32(&rt, rt.last_tick32 + 1000u, 1000u, &uls) != 0) {
        fprintf(stderr, "fpvos_view: rhythm tracker lock/predict failed\n");
        return 1;
    }

    printf("fpvos_view: self-test OK (MAC + WiMAX LDPC + S2 record + air-cmd + rhythm, DSP base 0x%08x)\n",
           (unsigned)TG_S2DSP_RECORD_CHAIN_BASE);
    return 0;
}

uint8_t *load_asset_file(const char *rel_name, size_t max_len, size_t *out_len) {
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

int fpvos_dsp_image_load(void) {
    const char *on = getenv("FPVOS_DSP");
    if (on && strcmp(on, "0") == 0) return 0;
    size_t bl = 0u, il = 0u;
    uint8_t *b = load_asset_file("fpvos_dsp_boot.bin", 4096u, &bl), *im = load_asset_file("fpvos_dsp.bin", 0x30000u, &il);
    int rc = b && im ? s2_bridge_dsp_image(b, bl, im, il) : -1;
    if (rc != 0) fprintf(stderr, "fpvos_view: our DSP image is not staged, the stock one stays\n");
    free(b);
    free(im);
    return rc;
}

static int32_t asr_i64(int64_t v, int shift) {
    int64_t mask = ((int64_t)1 << shift) - 1;
    return (int32_t)((v >= 0) ? (v >> shift) : -(((-v) + mask) >> shift));
}

static uint32_t ref_cmpy_conj_shift(uint32_t a, uint32_t b, int shift) {
    int64_t ra = (int16_t)(a & 0xffffu), ia = (int16_t)(a >> 16);
    int64_t rb = (int16_t)(b & 0xffffu), ib = (int16_t)(b >> 16);
    int32_t re = asr_i64(ra * rb + ia * ib, shift);
    int32_t im = asr_i64(ia * rb - ra * ib, shift);
    return ((uint32_t)(uint16_t)(int16_t)im << 16) | (uint32_t)(uint16_t)(int16_t)re;
}

static uint32_t ref_cmpy_conj_s11(uint32_t a, uint32_t b) {
    return ref_cmpy_conj_shift(a, b, 11);
}

static uint32_t ref_add16_wrap(uint32_t a, uint32_t b) {
    uint16_t re = (uint16_t)((uint16_t)(a & 0xffffu) + (uint16_t)(b & 0xffffu));
    uint16_t im = (uint16_t)((uint16_t)(a >> 16) + (uint16_t)(b >> 16));
    return ((uint32_t)im << 16) | (uint32_t)re;
}

static int16_t sat_i16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static uint32_t ref_add16_sat(uint32_t a, uint32_t b) {
    int32_t re = (int32_t)(int16_t)(a & 0xffffu) + (int32_t)(int16_t)(b & 0xffffu);
    int32_t im = (int32_t)(int16_t)(a >> 16) + (int32_t)(int16_t)(b >> 16);
    return ((uint32_t)(uint16_t)sat_i16(im) << 16) | (uint32_t)(uint16_t)sat_i16(re);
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

    size_t ap_len = 0, dsp_len = 0, l1c_len = 0;
    uint8_t *ap_hook = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *dsp_bin = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    uint8_t *l1c_hook = load_asset_file("fpvos_l1c_hook.bin", 4096u, &l1c_len);
    if (!ap_hook || !dsp_bin) {
        free(ap_hook);
        free(dsp_bin);
        free(l1c_hook);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .l1c_hook           = l1c_hook,
        .l1c_hook_len       = l1c_len,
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
    fprintf(stderr, "fpvos_view: staging volatile AP (%zu B) + L1C (%zu B) + CEVA-XC (%zu B @ PMEM 0x2c000)\n",
            ap_len, l1c_len, dsp_len);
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

            /* Check 2b: DSP v2.1 OP 2 — Q15 complex NCO mixer (vps0=1, >>15) over 64 samples */
            int nco_ok = 0, dot_ok = 0, add16_ok = 0;
            uint32_t vec_x64[64], vec_y64[64], vec_z64[64];
            for (int i = 0; i < 64; i++) {
                /* Representative baseband tone + pre-conjugated +480,062.5 Hz @ 15.36 MS/s NCO */
                double sig_phi = 2.0 * 3.14159265358979323846 * (double)i * 0.07;
                int16_t xr = (int16_t)lround(12000.0 * cos(sig_phi));
                int16_t xi = (int16_t)lround(12000.0 * sin(sig_phi));
                double nco_phi = -2.0 * 3.14159265358979323846 * 480062.5 * (double)i / 15.36e6;
                int16_t yr = (int16_t)lround(32767.0 * cos(nco_phi));
                int16_t yi = (int16_t)lround(32767.0 * sin(nco_phi));
                vec_x64[i] = ((uint32_t)(uint16_t)xi << 16) | (uint32_t)(uint16_t)xr;
                vec_y64[i] = ((uint32_t)(uint16_t)yi << 16) | (uint32_t)(uint16_t)yr;
            }
            memset(&jres, 0, sizeof jres);
            memset(vec_z64, 0, sizeof vec_z64);
            if (s2_bridge_write_shm(S2_DSP_SLOT_X, vec_x64, sizeof vec_x64, 3000) == 0 &&
                s2_bridge_write_shm(S2_DSP_SLOT_Y, vec_y64, sizeof vec_y64, 3000) == 0 &&
                s2_bridge_dsp_job(S2_DSP_JOB_NCO_Q15, sizeof vec_x64, &jres, 3000) == 0 &&
                s2_bridge_read_shm(S2_DSP_SLOT_Z, vec_z64, sizeof vec_z64, 3000) == 0) {
                int mismatches = 0;
                for (int i = 0; i < 64; i++) {
                    uint32_t exp = ref_cmpy_conj_shift(vec_x64[i], vec_y64[i], 15);
                    if (vec_z64[i] != exp) mismatches++;
                }
                nco_ok = (mismatches == 0);
                printf("DSP OP 2 NCO_Q15 (>>15): seq=%u dt=%u ms hb=%u %08x ... %08x (%d/64 MATCH)\n",
                       jres.ack_seq, jres.elapsed_ticks, jres.dsp_heartbeat,
                       vec_z64[0], vec_z64[63], 64 - mismatches);
            } else {
                fprintf(stderr, "fpvos_view: DSP OP 2 NCO_Q15 failed (ack_seq=%u status=0x%x hb=%u)\n",
                        jres.ack_seq, jres.ack_status, jres.dsp_heartbeat);
            }

            /* Check 2c: DSP v2.1 OP 3 — vectorized dot/CP accumulator (4x16 -> 16 reduced lanes) */
            uint32_t dot_x[64], dot_y[64], dot_z[16];
            for (int i = 0; i < 64; i++) {
                dot_x[i] = k_vec_x[i & 15];
                dot_y[i] = k_vec_y[(i + (i >> 4)) & 15];
            }
            memset(&jres, 0, sizeof jres);
            memset(dot_z, 0, sizeof dot_z);
            if (s2_bridge_write_shm(S2_DSP_SLOT_X, dot_x, sizeof dot_x, 3000) == 0 &&
                s2_bridge_write_shm(S2_DSP_SLOT_Y, dot_y, sizeof dot_y, 3000) == 0 &&
                s2_bridge_dsp_job(S2_DSP_JOB_DOT_ACC, sizeof dot_x, &jres, 3000) == 0 &&
                s2_bridge_read_shm(S2_DSP_SLOT_Z, dot_z, sizeof dot_z, 3000) == 0) {
                int mismatches = 0;
                for (int lane = 0; lane < 16; lane++) {
                    uint32_t acc = 0;
                    for (int k = 0; k < 4; k++) {
                        uint32_t p = ref_cmpy_conj_s11(dot_x[k * 16 + lane], dot_y[k * 16 + lane]);
                        acc = ref_add16_wrap(acc, p);
                    }
                    if (dot_z[lane] != acc) mismatches++;
                }
                dot_ok = (mismatches == 0);
                printf("DSP OP 3 DOT_ACC (4x16): seq=%u dt=%u ms hb=%u %08x ... %08x (%d/16 MATCH)\n",
                       jres.ack_seq, jres.elapsed_ticks, jres.dsp_heartbeat,
                       dot_z[0], dot_z[15], 16 - mismatches);
            } else {
                fprintf(stderr, "fpvos_view: DSP OP 3 DOT_ACC failed (ack_seq=%u status=0x%x hb=%u)\n",
                        jres.ack_seq, jres.ack_status, jres.dsp_heartbeat);
            }

            /* Check 2d: DSP v2.1 OP 4 — 512-bit VB.vadd16 complex lane add over 64 samples */
            uint32_t add_x[64], add_y[64], add_z[64];
            for (int i = 0; i < 64; i++) {
                int16_t xr = (int16_t)((i * 211 - 6400));
                int16_t xi = (int16_t)((-i * 173 + 5100));
                int16_t yr = (int16_t)((i * 139 + 1200));
                int16_t yi = (int16_t)((i * 97 - 2300));
                add_x[i] = ((uint32_t)(uint16_t)xi << 16) | (uint32_t)(uint16_t)xr;
                add_y[i] = ((uint32_t)(uint16_t)yi << 16) | (uint32_t)(uint16_t)yr;
            }
            memset(&jres, 0, sizeof jres);
            memset(add_z, 0, sizeof add_z);
            if (s2_bridge_write_shm(S2_DSP_SLOT_X, add_x, sizeof add_x, 3000) == 0 &&
                s2_bridge_write_shm(S2_DSP_SLOT_Y, add_y, sizeof add_y, 3000) == 0 &&
                s2_bridge_dsp_job(S2_DSP_JOB_ADD16, sizeof add_x, &jres, 3000) == 0 &&
                s2_bridge_read_shm(S2_DSP_SLOT_Z, add_z, sizeof add_z, 3000) == 0) {
                int mismatches = 0;
                for (int i = 0; i < 64; i++) {
                    if (add_z[i] != ref_add16_wrap(add_x[i], add_y[i])) mismatches++;
                }
                add16_ok = (mismatches == 0);
                printf("DSP OP 4 ADD16 (64 smp): seq=%u dt=%u ms hb=%u %08x ... %08x (%d/64 MATCH)\n",
                       jres.ack_seq, jres.elapsed_ticks, jres.dsp_heartbeat,
                       add_z[0], add_z[63], 64 - mismatches);
            } else {
                fprintf(stderr, "fpvos_view: DSP OP 4 ADD16 failed (ack_seq=%u status=0x%x hb=%u)\n",
                        jres.ack_seq, jres.ack_status, jres.dsp_heartbeat);
            }

            /* Check 2e: 4 KiB two-source (src_a != src_b) OP 2 NCO_Q15 over 1024 samples */
            int nco4k_ok = 0;
            uint32_t *x1k = malloc(1024u * sizeof(uint32_t));
            uint32_t *y1k = malloc(1024u * sizeof(uint32_t));
            uint32_t *z1k = calloc(1024u, sizeof(uint32_t));
            if (x1k && y1k && z1k) {
                for (int i = 0; i < 1024; i++) {
                    double sp = 2.0 * 3.14159265358979323846 * (double)i * 0.037;
                    int16_t xr = (int16_t)lround(11000.0 * cos(sp));
                    int16_t xi = (int16_t)lround(11000.0 * sin(sp));
                    double np = -2.0 * 3.14159265358979323846 * (-480062.5) * (double)i / 15.36e6;
                    int16_t yr = (int16_t)lround(32767.0 * cos(np));
                    int16_t yi = (int16_t)lround(32767.0 * sin(np));
                    x1k[i] = ((uint32_t)(uint16_t)xi << 16) | (uint32_t)(uint16_t)xr;
                    y1k[i] = ((uint32_t)(uint16_t)yi << 16) | (uint32_t)(uint16_t)yr;
                }
                memset(&jres, 0, sizeof jres);
                if (s2_bridge_write_shm(S2_DSP_SLOT_X, x1k, 4096u, 3000) == 0 &&
                    s2_bridge_write_shm(S2_DSP_SLOT_Y, y1k, 4096u, 3000) == 0 &&
                    s2_bridge_dsp_job(S2_DSP_JOB_NCO_Q15, 4096u, &jres, 3000) == 0 &&
                    s2_bridge_read_shm(S2_DSP_SLOT_Z, z1k, 4096u, 3000) == 0) {
                    int mis = 0, first_bad = -1, last_bad = -1;
                    for (int i = 0; i < 1024; i++) {
                        if (z1k[i] != ref_cmpy_conj_shift(x1k[i], y1k[i], 15)) {
                            if (first_bad < 0) first_bad = i;
                            last_bad = i;
                            mis++;
                        }
                    }
                    nco4k_ok = (mis == 0);
                    printf("DSP OP 2 NCO_Q15 4KiB (1024 smp): seq=%u dt=%u ms (%d/1024 MATCH",
                           jres.ack_seq, jres.elapsed_ticks, 1024 - mis);
                    if (first_bad >= 0) {
                        printf(", bad=[%d..%d] z=%08x exp=%08x",
                               first_bad, last_bad, z1k[first_bad],
                               ref_cmpy_conj_shift(x1k[first_bad], y1k[first_bad], 15));
                    }
                    printf(")\n");
                } else {
                    fprintf(stderr, "fpvos_view: DSP OP 2 4KiB NCO_Q15 failed\n");
                }
            }
            free(x1k); free(y1k); free(z1k);

            /* Check 2f: Safe TX bridge info, quiet SHARERAM staging, and DRYRUN timed arm */
            int tx_bridge_ok = 0;
            s2_tx_info txi;
            memset(&txi, 0, sizeof txi);
            if (s2_bridge_tx_info(&txi, 3000) == 0) {
                printf("TX bridge info: buf=0x%08x (%u B) dwt=%u bb=%u:%u b4_gain=[%08x,%08x,%08x,%08x]\n",
                       txi.tx_buf_base, txi.tx_buf_max_bytes, txi.dwt_now,
                       txi.bb_now >> 20, txi.bb_now & 0xfffffu,
                       txi.band4_tx_gain[0], txi.band4_tx_gain[1],
                       txi.band4_tx_gain[2], txi.band4_tx_gain[3]);

                /* Synthesize a real 5 MHz DEV pairing uplink burst and stage it to quiet TX SHARERAM. */
                open8030_dev_report drep;
                memset(&drep, 0, sizeof drep);
                drep.state = 1u;
                drep.slot = OPEN8030_SLOT_UNASSIGNED;
                drep.pairing = 1u;
                drep.rx_channel = ch;
                drep.local_id[0] = 0x46; drep.local_id[1] = 0x50;
                drep.local_id[2] = 0x56; drep.local_id[3] = 0x03;
                int16_t ul_tones[AR8030_UL_TONES];
                ar8030_ul_default_tones(ul_tones);
                ar8030_cf ul_syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
                ar8030_ci16 *ul_15m = calloc(S2_TX_MAX_SAMPLES, sizeof(ar8030_ci16));
                size_t n15 = 0u;
                if (ul_15m &&
                    ar8030_ul_build_dev_frame(1u, &drep, 0u, NULL, 0u, ul_syms) > 0 &&
                    (n15 = ar8030_ul_synth_to_15m36(ul_tones, ul_syms, AR8030_UL_MODE_5M, 12000.0f,
                                                    1, ul_15m, S2_TX_MAX_SAMPLES, NULL)) > 0u &&
                    n15 <= S2_TX_MAX_SAMPLES &&
                    s2_bridge_tx_stage(ul_15m, n15, 4000) == 0) {
                    /* Verify quiet SHARERAM integrity on first & last 64 B */
                    uint32_t rb_head[16] = { 0 }, rb_tail[16] = { 0 };
                    uint32_t tail_off = (uint32_t)((n15 - 16u) * 4u);
                    int shm_match = 0;
                    if (s2_bridge_read_shm(txi.tx_buf_base, rb_head, sizeof rb_head, 2000) == 0 &&
                        s2_bridge_read_shm(txi.tx_buf_base + tail_off, rb_tail, sizeof rb_tail, 2000) == 0 &&
                        memcmp(rb_head, ul_15m, sizeof rb_head) == 0 &&
                        memcmp(rb_tail, ul_15m + (n15 - 16u), sizeof rb_tail) == 0) {
                        shm_match = 1;
                    }
                    /* Verify live-RF gate is locked (flags=0 must fail) and DRYRUN fires accurately (+5 ms). */
                    s2_tx_arm_res live_res, dry_res;
                    memset(&live_res, 0, sizeof live_res);
                    memset(&dry_res, 0, sizeof dry_res);
                    int live_blocked = (s2_bridge_tx_arm(0u, 0u, 0x04u, (uint32_t)n15,
                                                         txi.dwt_now + 624u * 5000u, 200u, &live_res, 2000) != 0);
                    s2_tx_info txi2;
                    int dry_ok = 0;
                    double fire_err_us = 0.0;
                    if (s2_bridge_tx_info(&txi2, 2000) == 0) {
                        uint32_t tgt = txi2.dwt_now + 624u * 5000u; /* +5.0 ms ahead */
                        if (s2_bridge_tx_arm(S2_TX_FLAG_DRYRUN, 0u, 0x04u, (uint32_t)n15,
                                             tgt, 200u, &dry_res, 3000) == 0) {
                            fire_err_us = (double)(int32_t)(dry_res.fire_dwt - dry_res.target_dwt) / 624.0;
                            dry_ok = (dry_res.late == 0u && fabs(fire_err_us) < 20.0);
                        }
                    }
                    tx_bridge_ok = (shm_match && live_blocked && dry_ok);
                    printf("TX stage+DRYRUN (%zu smp = %.2f ms): shm=%s live_gate=%s late=%u err=%+.2f us gain=%08x\n",
                           n15, (double)n15 / 15360.0,
                           shm_match ? "OK" : "CLOBBERED",
                           live_blocked ? "LOCKED" : "OPEN!",
                           dry_res.late, fire_err_us, dry_res.gain_word);
                }
                free(ul_15m);
            } else {
                fprintf(stderr, "fpvos_view: CMD_TX_INFO failed\n");
            }

            uint32_t tm[10] = { 0 };
            if (s2_bridge_timers(tm, 3000) == 0) {
                printf("AP timers pre-tune (dt=%u ms): DWT=%u (+%u -> %.2f MHz) bb28=%08x->%08x bb38=%08x->%08x shr638=%08x->%08x\n",
                       tm[1], tm[2], tm[3], tm[1] ? (double)tm[3] / ((double)tm[1] * 1000.0) : 0.0,
                       tm[4], tm[5], tm[6], tm[7], tm[8], tm[9]);
            }

            /* Read-only RF NVRAM (0x73002800) & AMT (0x73005000) Band-4 TX gain table inspection */
            uint32_t nv_hdr[24] = { 0 };
            if (s2_bridge_read_shm((uint32_t)TG_S2DSP_RF_NVRAM_BASE, nv_hdr, sizeof nv_hdr, 2000) == 0) {
                printf("rf_nvram hdr (+0x00..+0x5c): +00=%08x +04=%08x +20=%08x +4c=%08x +50=%08x +54=%08x\n",
                       nv_hdr[0], nv_hdr[1], nv_hdr[8], nv_hdr[19], nv_hdr[20], nv_hdr[21]);
            }
            uint32_t b4_raw[46] = { 0 }, b4_off50[46] = { 0 };
            if (s2_bridge_read_shm((uint32_t)TG_S2DSP_RF_NVRAM_BASE + 0x354u + 4u * 46u * 4u,
                                   b4_raw, sizeof b4_raw, 2000) == 0) {
                printf("rf_nvram B4 TX (+0x354): [0..3]=%02x,%02x,%02x,%02x .. [22..23]=%02x,%02x .. [42..45]=%02x,%02x,%02x,%02x\n",
                       b4_raw[0], b4_raw[1], b4_raw[2], b4_raw[3],
                       b4_raw[22], b4_raw[23],
                       b4_raw[42], b4_raw[43], b4_raw[44], b4_raw[45]);
            }
            if (s2_bridge_read_shm((uint32_t)TG_S2DSP_RF_NVRAM_BASE + 0x50u + 0x354u + 4u * 46u * 4u,
                                   b4_off50, sizeof b4_off50, 2000) == 0) {
                printf("rf_nvram B4 TX (+0x3a4): [0..3]=%02x,%02x,%02x,%02x .. [22..23]=%02x,%02x .. [42..45]=%02x,%02x,%02x,%02x\n",
                       b4_off50[0], b4_off50[1], b4_off50[2], b4_off50[3],
                       b4_off50[22], b4_off50[23],
                       b4_off50[42], b4_off50[43], b4_off50[44], b4_off50[45]);
            }
            uint32_t amt_hdr[8] = { 0 }, amt_b4[8] = { 0 };
            if (s2_bridge_read_shm((uint32_t)TG_S2DSP_RF_NVRAM_BASE + 0x2800u, amt_hdr, sizeof amt_hdr, 2000) == 0 &&
                s2_bridge_read_shm((uint32_t)TG_S2DSP_RF_NVRAM_BASE + 0x2800u + 0x0608u, amt_b4, sizeof amt_b4, 2000) == 0) {
                printf("amt.bin hdr: +00=%08x +04=%08x +08=%08x | B4 TX LUT (+0x608): %08x %08x %08x %08x\n",
                       amt_hdr[0], amt_hdr[1], amt_hdr[2], amt_b4[0], amt_b4[1], amt_b4[2], amt_b4[3]);
            }

            /* Check 3: Tune 5 GHz RFIC to fpvOS channel + capture live RXDFE IQ + DSP energy/dot scan */
            int rf_ok = 0, iq_dot_ok = 0;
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
                s2_iq_capture_meta cap_meta;
                memset(&cap_meta, 0, sizeof cap_meta);
                if (iq && s2_bridge_capture_iq_timed(0x01u, iq, cap_len, &got, &cap_meta, 4000) == 0 && got >= 4096u) {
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
                    double arm_to_wr_us = (double)(uint32_t)(cap_meta.dwt_first_wr - cap_meta.dwt_arm) / 624.0;
                    double cap_dur_us = (double)(uint32_t)(cap_meta.dwt_done - cap_meta.dwt_first_wr) / 624.0;
                    int32_t bb_dt = ar8030_bb28_diff_ticks(cap_meta.bb_done, cap_meta.bb_first_wr);
                    double bb_dur_us = (double)bb_dt / AR8030_S2_TICKS_PER_US;
                    printf("IQ_DUMP capture: %zu B (%zu complex samples) dc=(%lld,%lld) peak=%d mean_pwr=%lld "
                           "(arm->wr=%.1f us @ %u B, dur=%.1f us, bb28=%u:%u dur=%.1f us)\n",
                           got, nsamp, (long long)(sum_i / (int64_t)nsamp),
                           (long long)(sum_q / (int64_t)nsamp), peak, (long long)(sum_p / (int64_t)nsamp),
                           arm_to_wr_us, cap_meta.first_wr_bytes, cap_dur_us,
                           cap_meta.bb_first_wr >> 20, cap_meta.bb_first_wr & 0xfffffu, bb_dur_us);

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
                        int emismatches = 0, efirst = -1, elast = -1;
                        int64_t dsp_sum = 0;
                        for (int i = 0; i < 1024; i++) {
                            uint32_t exp = ref_cmpy_conj_s11(w[i], w[i]);
                            if (dsp_ener[i] != exp) {
                                if (efirst < 0) efirst = i;
                                elast = i;
                                emismatches++;
                            }
                            dsp_sum += (int16_t)(dsp_ener[i] & 0xffffu);
                        }
                        printf("DSP live-IQ energy (1024 samples): dt=%u ms sum=%lld (%d/1024 bit-exact",
                               jres.elapsed_ticks, (long long)dsp_sum, 1024 - emismatches);
                        if (efirst >= 0) {
                            printf(", bad=[%d..%d] got=%08x exp=%08x w=%08x",
                                   efirst, elast, dsp_ener[efirst], ref_cmpy_conj_s11(w[efirst], w[efirst]),
                                   w[efirst]);
                        }
                        printf(")\n");
                        rf_ok = (emismatches == 0 && peak > 0);

                        /* Verify DSP v2.1 IQ_DOT (64 B reduced accumulator directly over live RF IQ) */
                        uint32_t iq_dot[16] = { 0 };
                        memset(&jres, 0, sizeof jres);
                        if (s2_bridge_dsp_job(S2_DSP_JOB_IQ_DOT, 4096u, &jres, 3000) == 0 &&
                            s2_bridge_read_shm(S2_DSP_SLOT_Z, iq_dot, sizeof iq_dot, 3000) == 0) {
                            int wrap_mis = 0, sat_mis = 0;
                            int64_t dot_sum = 0;
                            for (int lane = 0; lane < 16; lane++) {
                                uint32_t acc_w = 0, acc_s = 0;
                                for (int k = 0; k < 64; k++) {
                                    uint32_t p = ref_cmpy_conj_s11(w[k * 16 + lane], w[k * 16 + lane]);
                                    acc_w = ref_add16_wrap(acc_w, p);
                                    acc_s = ref_add16_sat(acc_s, p);
                                }
                                if (iq_dot[lane] != acc_w) wrap_mis++;
                                if (iq_dot[lane] != acc_s) sat_mis++;
                                dot_sum += (int16_t)(iq_dot[lane] & 0xffffu);
                            }
                            int best_mis = (wrap_mis <= sat_mis) ? wrap_mis : sat_mis;
                            iq_dot_ok = (best_mis == 0);
                            printf("DSP live-IQ IQ_DOT (1024->16 lanes): dt=%u ms sum=%lld (%d/16 bit-exact, mode=%s)\n",
                                   jres.elapsed_ticks, (long long)dot_sum, 16 - best_mis,
                                   (wrap_mis == 0 && sat_mis == 0) ? "exact" :
                                   (wrap_mis == 0) ? "wrap" : (sat_mis == 0) ? "sat" : "mismatch");
                        } else {
                            fprintf(stderr, "fpvos_view: DSP live-IQ IQ_DOT failed (ack_seq=%u status=0x%x)\n",
                                    jres.ack_seq, jres.ack_status);
                        }
                    }
                } else {
                    fprintf(stderr, "fpvos_view: IQ_DUMP capture failed (got=%zu)\n", got);
                }
                free(iq);

                /* Post-tune live 122.88 MHz baseband timer & read-only TXDFE/RXDFE ring probe */
                uint32_t tm2[10] = { 0 };
                if (s2_bridge_timers(tm2, 3000) == 0) {
                    uint32_t sf0 = tm2[4] >> 20, tk0 = tm2[4] & 0xfffffu;
                    uint32_t sf1 = tm2[5] >> 20, tk1 = tm2[5] & 0xfffffu;
                    uint32_t s2_0 = tm2[6] >> 20, t2_0 = tm2[6] & 0xfffffu;
                    uint32_t s2_1 = tm2[7] >> 20, t2_1 = tm2[7] & 0xfffffu;
                    printf("BB timers post-tune (dt=%u ms): bb28=%u:%u->%u:%u (dsf=%u) bb38=%u:%u->%u:%u (dsf=%u) shr638=%08x->%08x\n",
                           tm2[1], sf0, tk0, sf1, tk1, (sf1 - sf0) & 0xfffu,
                           s2_0, t2_0, s2_1, t2_1, (s2_1 - s2_0) & 0xfffu, tm2[8], tm2[9]);
                }
                uint32_t rfp[32] = { 0 };
                if (s2_bridge_rf_probe(rfp, 3000) == 0) {
                    printf("BB snap: 28=%08x 2c=%08x 38=%08x 3c=%08x | shr638=%08x %08x %08x %08x\n",
                           rfp[0], rfp[1], rfp[2], rfp[3], rfp[4], rfp[5], rfp[6], rfp[7]);
                    printf("TXDFE glb: id=%08x en=%08x st=%08x\n", rfp[8], rfp[9], rfp[10]);
                    printf("TXDFE ch0: id=%08x en=%08x cfg=%08x/%08x st=%08x/%08x db=%08x c78=%08x\n",
                           rfp[11], rfp[12], rfp[13], rfp[14], rfp[15], rfp[16], rfp[17], rfp[18]);
                    printf("TXDFE ch2: en=%08x cfg=%08x/%08x st=%08x/%08x c78=%08x\n",
                           rfp[19], rfp[20], rfp[21], rfp[22], rfp[23], rfp[24]);
                    printf("RXDFE ch0: en=%08x cfg=%08x/%08x rpt=%08x/%08x ptr=%08x/%08x\n",
                           rfp[25], rfp[26], rfp[27], rfp[28], rfp[29], rfp[30], rfp[31]);
                    /* If TXDFE ch0 CFG ring addr is in readable SHARERAM or L1C DTCM, dump first 144 B entry */
                    uint32_t tx_ring = rfp[13];
                    if ((tx_ring >= 0x73000000u && tx_ring <= 0x733ffe00u) ||
                        (tx_ring >= 0x71200000u && tx_ring <= 0x7128fe00u)) {
                        uint32_t desc[36] = { 0 };
                        if (s2_bridge_read_shm(tx_ring, desc, sizeof desc, 2000) == 0) {
                            printf("TXDFE ch0 ring[0] @ 0x%08x:\n", tx_ring);
                            for (int r = 0; r < 36; r += 6) {
                                printf("  +%02x: %08x %08x %08x %08x %08x %08x\n",
                                       r * 4, desc[r], desc[r+1], desc[r+2], desc[r+3], desc[r+4], desc[r+5]);
                            }
                        }
                    }
                    uint32_t rx_ring = rfp[26];
                    if ((rx_ring >= 0x73000000u && rx_ring <= 0x733ffe00u) ||
                        (rx_ring >= 0x71200000u && rx_ring <= 0x7128fe00u)) {
                        uint32_t rdesc[16] = { 0 };
                        if (s2_bridge_read_shm(rx_ring, rdesc, sizeof rdesc, 2000) == 0) {
                            printf("RXDFE ch0 ring[0] @ 0x%08x: +00=%08x %08x %08x %08x +10=%08x %08x %08x %08x\n",
                                   rx_ring, rdesc[0], rdesc[1], rdesc[2], rdesc[3],
                                   rdesc[4], rdesc[5], rdesc[6], rdesc[7]);
                        }
                    }
                }

                /* Check 4: Verify L1C 1 kHz RXDFE hook + 32-frame continuous async USB3 FIQ1 stream */
                int l1c_stream_ok = (l1c_hook == NULL);
                if (l1c_hook) {
                    s2_l1c_stat lst;
                    memset(&lst, 0, sizeof lst);
                    if (s2_bridge_l1c_stat(&lst, 2000) == 0) {
                        printf("L1C hook pre-stream: magic=%08x ipc=%u c44b=%u iq=%u bb28=%u:%u banks=[%08x,%08x,%08x,%08x]\n",
                               lst.magic, lst.ipc_calls, lst.c44b_calls, lst.iq_frames,
                               lst.last_bb28 >> 20, lst.last_bb28 & 0xfffffu,
                               lst.last_banks[0], lst.last_banks[1], lst.last_banks[2], lst.last_banks[3]);
                    }
                    const uint32_t n_frames = 32u;
                    size_t sbytes = (size_t)n_frames * S2_FIQ_SLOT_BYTES;
                    uint8_t *sbuf = malloc(sbytes);
                    uint32_t got_f = 0u;
                    double t_st0 = (double)mono_us();
                    if (sbuf && s2_bridge_stream_fiq(0xffu, n_frames, sbuf, sbytes, &got_f, 4000) == 0 &&
                        got_f == n_frames) {
                        double dt_ms = ((double)mono_us() - t_st0) / 1000.0;
                        uint32_t valid = 0u, drops = 0u, prev_seq = 0u, prev_bb = 0u;
                        double sum_dt_us = 0.0, min_dt_us = 1e9, max_dt_us = 0.0;
                        int32_t max_pk = 0;
                        for (uint32_t f = 0u; f < got_f; f++) {
                            const uint32_t *h = (const uint32_t *)(sbuf + (size_t)f * S2_FIQ_SLOT_BYTES);
                            uint32_t tail = h[(S2_FIQ_SLOT_BYTES / 4u) - 1u];
                            if (h[1] == S2_FIQ_MAGIC && h[0] != 0u && h[0] == h[2] && h[0] == tail) {
                                valid++;
                                if (prev_seq != 0u) {
                                    uint32_t ds = h[0] - prev_seq;
                                    if (ds > 1u) drops += (ds - 1u);
                                    double bdt = (double)ar8030_bb28_diff_ticks(h[3], prev_bb) / AR8030_S2_TICKS_PER_US;
                                    sum_dt_us += bdt;
                                    if (bdt < min_dt_us) min_dt_us = bdt;
                                    if (bdt > max_dt_us) max_dt_us = bdt;
                                }
                                prev_seq = h[0];
                                prev_bb  = h[3];
                                const int16_t *iqs = (const int16_t *)(sbuf + (size_t)f * S2_FIQ_SLOT_BYTES + 64u);
                                for (size_t k = 0u; k < 512u; k++) {
                                    int32_t a = iqs[k] < 0 ? -iqs[k] : iqs[k];
                                    if (a > max_pk) max_pk = a;
                                }
                            }
                        }
                        double avg_dt_us = (valid > 1u) ? (sum_dt_us / (double)(valid - 1u)) : 0.0;
                        double mbps = (dt_ms > 0.0) ? ((double)sbytes / (dt_ms * 1000.0)) : 0.0;
                        l1c_stream_ok = (valid == n_frames && drops == 0u && max_pk > 0);
                        printf("L1C->AP async USB3 FIQ1 stream (%u frames = %.2f MiB in %.1f ms, %.1f MB/s): "
                               "valid=%u/%u drops=%u bb_dt=%.1f us [%.1f..%.1f] peak=%d\n",
                               got_f, (double)sbytes / (1024.0 * 1024.0), dt_ms, mbps,
                               valid, n_frames, drops, avg_dt_us, min_dt_us, max_dt_us, max_pk);
                    } else {
                        fprintf(stderr, "fpvos_view: L1C FIQ1 async stream failed (got_frames=%u)\n", got_f);
                    }
                    free(sbuf);
                    if (s2_bridge_l1c_stat(&lst, 2000) == 0) {
                        printf("L1C hook post-stream: ipc=%u c44b=%u iq=%u bad=%u ap_tx=%u/%u\n",
                               lst.ipc_calls, lst.c44b_calls, lst.iq_frames, lst.bad_banks,
                               lst.ap_tx_ok, lst.ap_tx_err);
                    }
                }
                if (!l1c_stream_ok) rf_ok = 0;
            } else {
                fprintf(stderr, "fpvos_view: RFIC tune to %u MHz failed (cur_nf=0x%04x)\n",
                        freq_mhz, st.cur_nf & 0xffffu);
            }

            if (boot_ok && cmpy_ok && nco_ok && nco4k_ok && dot_ok && add16_ok && rf_ok && iq_dot_ok && tx_bridge_ok) {
                printf("fpvos_view: FULL DSP v2.1 (CMPY/NCO-4K/DOT/ADD16/IQ_DOT) + TX DRYRUN + 5 GHz RFIC PASSED\n");
                rc = 0;
            } else {
                fprintf(stderr, "fpvos_view: summary boot=%d cmpy=%d nco=%d nco4k=%d dot=%d add16=%d tx=%d rf=%d iq_dot=%d\n",
                        boot_ok, cmpy_ok, nco_ok, nco4k_ok, dot_ok, add16_ok, tx_bridge_ok, rf_ok, iq_dot_ok);
            }
        } else {
            fprintf(stderr, "fpvos_view: AP bridge ping timed out on usb0bulk10\n");
        }
    }

    free(ap_hook);
    free(dsp_bin);
    free(l1c_hook);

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

typedef struct {
    int    valid;
    int    mode_2m5;
    int    best_o;
    int    dsoff;
    int    k_cfo;
    double ds0_off;
    double blen_ms;
    double max_pw;
    double cp_coh;
    float  pcoh;
    float  eps;
    int    n_segs;
    double seg_ms[4][2];
} lock_burst_res;

static double iq_corr_abs(const int16_t *raw, size_t n_in, size_t word_off) {
    /* Fast strided |corr(I, Q)| on active 32-bit slot to reject Sparrow2 internal cal pulses (~0.95). */
    size_t step = (n_in > 2048u) ? (n_in / 2048u) : 1u;
    double mx = 0.0, my = 0.0;
    size_t cnt = 0;
    for (size_t i = 0; i < n_in; i += step) {
        mx += (double)raw[4u * i + word_off + 0u];
        my += (double)raw[4u * i + word_off + 1u];
        cnt++;
    }
    if (cnt < 16u) return 0.0;
    mx /= (double)cnt;
    my /= (double)cnt;
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (size_t i = 0; i < n_in; i += step) {
        double dx = (double)raw[4u * i + word_off + 0u] - mx;
        double dy = (double)raw[4u * i + word_off + 1u] - my;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    double den = sqrt(sxx * syy);
    return (den > 1e-6) ? fabs(sxy / den) : 0.0;
}

static void analyze_lock_burst(const int16_t *raw, size_t n_slots, int n_ant, int decim2, int mode_2m5,
                               const ar8030_resampler *rs,
                               ar8030_ci16 *ant0, ar8030_ci16 *ant1,
                               ar8030_cf *r0, ar8030_cf *r1, size_t out_cap,
                               const uint16_t u_pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                               const int8_t   u_signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS],
                               lock_burst_res *out) {
    memset(out, 0, sizeof *out);
    out->mode_2m5 = mode_2m5;

    /* For 1-ant IQ_DUMP, each 8-byte slot is [I,Q,0,0] or [0,0,I,Q]; detect active half. */
    size_t woff = 0u;
    if (n_ant == 1) {
        double e0 = 0.0, e1 = 0.0;
        size_t st = (n_slots > 1024u) ? (n_slots / 1024u) : 1u;
        for (size_t i = 0; i < n_slots; i += st) {
            e0 += fabs((double)raw[4u * i + 0u]) + fabs((double)raw[4u * i + 1u]);
            e1 += fabs((double)raw[4u * i + 2u]) + fabs((double)raw[4u * i + 3u]);
        }
        if (e1 > e0) woff = 2u;
    }

    if (iq_corr_abs(raw, n_slots, woff) > 0.65) return;

    const double off_hz = mode_2m5 ? 240000.0 : 480062.5;
    const double fs_out = mode_2m5 ? 2.8e6 : 5.6e6;
    const size_t stride_slots = decim2 ? 2u : 1u;
    const size_t n_in = n_slots / stride_slots;
    if (n_in < 4096u) return;

    double m0i = 0.0, m0q = 0.0, m1i = 0.0, m1q = 0.0;
    if (n_ant == 1) {
        for (size_t i = 0; i < n_in; i++) {
            size_t base = 4u * (i * stride_slots) + woff;
            m0i += raw[base + 0u];
            m0q += raw[base + 1u];
        }
        int32_t d0i = (int32_t)llround(m0i / (double)n_in);
        int32_t d0q = (int32_t)llround(m0q / (double)n_in);
        for (size_t i = 0; i < n_in; i++) {
            size_t base = 4u * (i * stride_slots) + woff;
            int32_t v0i = (int32_t)raw[base + 0u] - d0i;
            int32_t v0q = (int32_t)raw[base + 1u] - d0q;
            if (v0i > 32767) v0i = 32767; else if (v0i < -32768) v0i = -32768;
            if (v0q > 32767) v0q = 32767; else if (v0q < -32768) v0q = -32768;
            ant0[i].i = (int16_t)v0i;
            ant0[i].q = (int16_t)v0q;
        }
        ar8030_nco_shift_ci16(ant0, n_in, off_hz, 15.36e6);
    } else {
        for (size_t i = 0; i < n_in; i++) {
            size_t base = 4u * (i * stride_slots);
            m0i += raw[base + 0u];
            m0q += raw[base + 1u];
            m1i += raw[base + 2u];
            m1q += raw[base + 3u];
        }
        int32_t d0i = (int32_t)llround(m0i / (double)n_in);
        int32_t d0q = (int32_t)llround(m0q / (double)n_in);
        int32_t d1i = (int32_t)llround(m1i / (double)n_in);
        int32_t d1q = (int32_t)llround(m1q / (double)n_in);
        for (size_t i = 0; i < n_in; i++) {
            size_t base = 4u * (i * stride_slots);
            int32_t v0i = (int32_t)raw[base + 0u] - d0i;
            int32_t v0q = (int32_t)raw[base + 1u] - d0q;
            int32_t v1i = (int32_t)raw[base + 2u] - d1i;
            int32_t v1q = (int32_t)raw[base + 3u] - d1q;
            if (v0i > 32767) v0i = 32767; else if (v0i < -32768) v0i = -32768;
            if (v0q > 32767) v0q = 32767; else if (v0q < -32768) v0q = -32768;
            if (v1i > 32767) v1i = 32767; else if (v1i < -32768) v1i = -32768;
            if (v1q > 32767) v1q = 32767; else if (v1q < -32768) v1q = -32768;
            ant0[i].i = (int16_t)v0i;
            ant0[i].q = (int16_t)v0q;
            ant1[i].i = (int16_t)v1i;
            ant1[i].q = (int16_t)v1q;
        }
        ar8030_nco_shift_ci16(ant0, n_in, off_hz, 15.36e6);
        ar8030_nco_shift_ci16(ant1, n_in, off_hz, 15.36e6);
    }
    size_t n_out = ar8030_resample_ci16_to_cf(rs, ant0, n_in, r0, out_cap);
    if (n_ant == 2) {
        (void)ar8030_resample_ci16_to_cf(rs, ant1, n_in, r1, out_cap);
    } else {
        memcpy(r1, r0, n_out * sizeof(ar8030_cf));
    }
    if (n_out < 4500u) return;

    double max_pw = 0.0, acc = 0.0;
    double *pw = calloc(n_out, sizeof(double));
    if (!pw) return;
    const size_t win = 256u;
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
            if ((j - i) >= 512u && out->n_segs < 4) {
                out->seg_ms[out->n_segs][0] = (double)i * 1000.0 / fs_out;
                out->seg_ms[out->n_segs][1] = (double)j * 1000.0 / fs_out;
                out->n_segs++;
            }
            if (j - i > best_end - best_start) { best_start = i; best_end = j; }
            i = j;
        } else {
            i++;
        }
    }
    free(pw);

    size_t blen = best_end - best_start;
    out->max_pw = max_pw;
    out->blen_ms = (double)blen * 1000.0 / fs_out;
    if (blen < 4000u) return;

    int n_cp_syms = (int)(blen / AR8030_SYM_5M) - 1;
    if (n_cp_syms < 4) return;
    if (n_cp_syms > 18) n_cp_syms = 18;
    size_t o_hi = best_start + AR8030_SYM_5M;
    if (o_hi + (size_t)n_cp_syms * AR8030_SYM_5M > best_end) {
        o_hi = best_end - (size_t)n_cp_syms * AR8030_SYM_5M;
    }
    if (o_hi <= best_start) return;

    int best_o = (int)best_start;
    double best_m2 = -1.0, best_cr = 0.0, best_ci = 0.0, best_cp_coh = 0.0;
    for (size_t o = best_start; o < o_hi; o++) {
        double cr = 0.0, ci = 0.0, en = 1e-12;
        for (int s = 0; s < n_cp_syms; s++) {
            size_t sb = o + (size_t)s * AR8030_SYM_5M;
            for (int i = 0; i < (int)AR8030_CP_5M; i++) {
                double h0r = r0[sb + i].re, h0i = r0[sb + i].im;
                double t0r = r0[sb + AR8030_FFT_5M + i].re, t0i = r0[sb + AR8030_FFT_5M + i].im;
                double h1r = r1[sb + i].re, h1i = r1[sb + i].im;
                double t1r = r1[sb + AR8030_FFT_5M + i].re, t1i = r1[sb + AR8030_FFT_5M + i].im;
                cr += (t0r * h0r + t0i * h0i) + (t1r * h1r + t1i * h1i);
                ci += (t0r * h0i - t0i * h0r) + (t1r * h1i - t1i * h1r);
                en += 0.5 * (h0r * h0r + h0i * h0i + t0r * t0r + t0i * t0i +
                             h1r * h1r + h1i * h1i + t1r * t1r + t1i * t1i);
            }
        }
        double m2 = cr * cr + ci * ci;
        if (m2 > best_m2) {
            best_m2 = m2; best_o = (int)o; best_cr = cr; best_ci = ci;
            best_cp_coh = sqrt(m2) / en;
        }
    }
    while (best_o >= (int)AR8030_SYM_5M && (size_t)(best_o - (int)AR8030_SYM_5M) + 50u >= best_start) {
        best_o -= (int)AR8030_SYM_5M;
    }

    int avail = (int)((best_end - (size_t)best_o) / AR8030_SYM_5M);
    if (avail > 32) avail = 32;
    if (avail < 7) return;

    /* Pick stronger antenna inside the burst window for pilot lock */
    double p0 = 0.0, p1 = 0.0;
    for (size_t i = (size_t)best_o; i < best_end; i += 4u) {
        p0 += (double)r0[i].re * r0[i].re + (double)r0[i].im * r0[i].im;
        p1 += (double)r1[i].re * r1[i].re + (double)r1[i].im * r1[i].im;
    }
    const ar8030_cf *ra = (p1 > p0) ? r1 : r0;

    float eps = (float)(-atan2(best_ci, best_cr) / (2.0 * 3.14159265358979323846));
    ar8030_cf *S = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    if (!S) return;

    float best_pcoh = -1.0f;
    int best_dsoff = 0;
    int best_kcfo = 0;
    for (int k_cfo = -1; k_cfo <= 1; k_cfo++) {
        double step = -2.0 * 3.14159265358979323846 * ((double)eps + (double)k_cfo) / 512.0;
        for (int s = 0; s < avail; s++) {
            ar8030_cf x[AR8030_FFT_5M];
            int at = s * (int)AR8030_SYM_5M + 16;
            for (int i = 0; i < (int)AR8030_FFT_5M; i++) {
                double phi = step * (double)(at + i);
                float c = (float)cos(phi), sn = (float)sin(phi);
                ar8030_cf v = ra[best_o + at + i];
                x[i].re = v.re * c - v.im * sn;
                x[i].im = v.re * sn + v.im * c;
            }
            ar8030_fft(x, (int)AR8030_FFT_5M);
            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                int bin = (ar8030_tone_5m(i) + 512) & 511;
                S[s * (int)AR8030_TONES_5M + i] = x[bin];
            }
        }
        int dsoff = 0;
        float pcoh = ar8030_find_pilot_lock_5m(S, avail, u_pilots, u_signs, -1, &dsoff);
        if (pcoh > best_pcoh) {
            best_pcoh = pcoh;
            best_dsoff = dsoff;
            best_kcfo = k_cfo;
        }
    }
    free(S);

    out->valid = 1;
    out->best_o = best_o;
    out->dsoff = best_dsoff;
    out->k_cfo = best_kcfo;
    out->ds0_off = (double)best_o - (double)best_dsoff * (double)AR8030_SYM_5M;
    out->cp_coh = best_cp_coh;
    out->pcoh = best_pcoh;
    out->eps = eps;
}

static int lock_is_hit(const lock_burst_res *r) {
    return r && r->valid && r->cp_coh >= 0.45 && r->pcoh >= 0.70f;
}

static uint32_t probe_top_ants(const s2_rx_stats *initial, uint32_t max_p[4], int n_probes) {
    for (int a = 0; a < 4; a++) max_p[a] = initial ? initial->rx_power[a] : 0u;
    for (int t = 0; t < n_probes; t++) {
        usleep(3000);
        s2_rx_stats s2;
        if (s2_bridge_rx_stats(&s2, 1000) == 0) {
            /* Ignore all-equal saturated RFIC cal glitch (e.g. 8380418 on all 4 chains). */
            if (s2.rx_power[0] > 4000000u &&
                s2.rx_power[0] == s2.rx_power[1] &&
                s2.rx_power[1] == s2.rx_power[2] &&
                s2.rx_power[2] == s2.rx_power[3]) {
                continue;
            }
            for (int a = 0; a < 4; a++) {
                if (s2.rx_power[a] > max_p[a]) max_p[a] = s2.rx_power[a];
            }
        }
    }
    int a0 = 0, a1 = 1;
    for (int a = 0; a < 4; a++) if (max_p[a] > max_p[a0]) a0 = a;
    a1 = (a0 == 0) ? 1 : 0;
    for (int a = 0; a < 4; a++) if (a != a0 && max_p[a] > max_p[a1]) a1 = a;
    return (1u << a0) | (1u << a1);
}

static double mono_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec * 1e-3;
}

static int cmd_lock(int argc, char **argv) {
    int req_ch = -1; /* -1 = auto-discover across 5 GHz fpvOS channels */
    int req_mode = -1; /* -1 = auto, 0 = 5m, 1 = 2.5m */
    int n_bursts = 10;
    int one_ant = 1; /* 1-ant IQ_DUMP gives 5.97 ms @ 15.36 MS/s (> 5.634 ms cycle -> 100% burst hit!) */
    const char *save_best = "/data/local/tmp/lock_best.iq";
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--channel=auto")) {
            req_ch = -1;
        } else if (!strncmp(argv[i], "--channel=", 10)) {
            int v = atoi(argv[i] + 10);
            if (v >= 0 && v < (int)OPEN8030_CHANNEL_COUNT) req_ch = v;
        } else if (!strcmp(argv[i], "--mode=2.5m") || !strcmp(argv[i], "--mode=bind")) {
            req_mode = 1;
        } else if (!strcmp(argv[i], "--mode=5m")) {
            req_mode = 0;
        } else if (!strcmp(argv[i], "--mode=auto")) {
            req_mode = -1;
        } else if (!strcmp(argv[i], "--1ant")) {
            one_ant = 1;
        } else if (!strcmp(argv[i], "--2ant")) {
            one_ant = 0;
        } else if (!strncmp(argv[i], "--bursts=", 9)) {
            n_bursts = atoi(argv[i] + 9);
        } else if (!strncmp(argv[i], "--save-best=", 12)) {
            save_best = argv[i] + 12;
        }
    }
    if (n_bursts < 4) n_bursts = 4;
    if (n_bursts > 32) n_bursts = 32;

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

    static const uint8_t k_auto_chs[] = {
        15, 23, 24, 25, 26, 27, 28, 16, 17, 18, 19, 20, 21, 22
    };

    int rc = 1;
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        const int n_ant = one_ant ? 1 : 2;
        const size_t cap_len = 733184u; /* 733,184 B = 91,648 x 8-byte slots (5.97 ms 1-ant @ 15.36 MS/s) */
        const size_t max_in = cap_len / 8u;
        uint8_t *iq = malloc(cap_len);
        uint8_t *best_iq = malloc(cap_len);
        size_t best_iq_got = 0;
        double best_iq_score = -1.0;

        ar8030_ci16 *ant0 = malloc(max_in * sizeof(ar8030_ci16));
        ar8030_ci16 *ant1 = malloc(max_in * sizeof(ar8030_ci16));
        size_t out_cap = (size_t)(((uint64_t)max_in * 35u) / 96u) + 64u;
        ar8030_cf *r0 = calloc(out_cap, sizeof(ar8030_cf));
        ar8030_cf *r1 = calloc(out_cap, sizeof(ar8030_cf));

        ar8030_resampler rs5, rs2;
        memset(&rs5, 0, sizeof rs5);
        memset(&rs2, 0, sizeof rs2);
        int rs5_ok = (ar8030_resampler_init(&rs5, 35, 96, 16) == 0);
        int rs2_ok = (ar8030_resampler_init(&rs2, 35, 192, 16) == 0);

        uint16_t u_pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
        int8_t   u_signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
        ar8030_gen_pilots_5m(u_pilots, u_signs, NULL);

        int active_mode = req_mode; /* locked to 0 or 1 once detected */
        uint8_t ch = (req_ch >= 0) ? (uint8_t)req_ch : (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
        uint32_t mask = 0x04u;
        uint32_t max_p[4] = { 0, 0, 0, 0 };
        int tuned = 0;

        if (iq && best_iq && ant0 && ant1 && r0 && r1 && rs5_ok && rs2_ok) {
            if (req_ch < 0) {
                /* Auto-discover VTX channel & mode using 1-ant 5.97 ms captures + AR8030 universal pilot lock. */
                printf("lock: auto-discovering fpvOS VTX across %zu 5 GHz channels...\n", sizeof k_auto_chs);
                fflush(stdout);
                uint32_t ch_top[sizeof k_auto_chs];
                uint32_t ch_mask[sizeof k_auto_chs];
                memset(ch_top, 0, sizeof ch_top);
                memset(ch_mask, 0, sizeof ch_mask);
                int found_ch = -1;

                /* Fast power sweep first; also immediately pilot-check CH 15 if above noise. */
                for (size_t idx = 0; idx < sizeof k_auto_chs && !g_stop && found_ch < 0; idx++) {
                    uint8_t c = k_auto_chs[idx];
                    uint32_t fmhz = open8030_channel_freq_khz(c) / 1000u;
                    s2_rx_stats st;
                    memset(&st, 0, sizeof st);
                    if (s2_bridge_tune_5g(fmhz, (idx == 0) ? 4u : 0x104u, &st, 4000) != 0) continue;
                    uint32_t mp[4];
                    uint32_t m2 = probe_top_ants(NULL, mp, 3);
                    int a0 = 0;
                    for (int a = 0; a < 4; a++) if (mp[a] > mp[a0]) a0 = a;
                    uint32_t top = mp[a0];
                    uint32_t m1 = 1u << a0;
                    ch_top[idx] = top;
                    ch_mask[idx] = m2;
                    printf("  scan CH %2u (%u MHz): top_pwr=%7u ant=0x%x\n", c, fmhz, top, m1);
                    fflush(stdout);
                    if (idx == 0) {
                        for (int tries = 0; tries < 2 && found_ch < 0; tries++) {
                            size_t got = 0;
                            if (s2_bridge_capture_iq(m1, iq, cap_len, &got, 3000) == 0 && got >= 122880u) {
                                const int16_t *raw = (const int16_t *)iq;
                                size_t n_slots = got / 8u;
                                lock_burst_res r5, r2, best;
                                memset(&r5, 0, sizeof r5);
                                memset(&r2, 0, sizeof r2);
                                if (req_mode != 1) analyze_lock_burst(raw, n_slots, 1, 0, 0, &rs5, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &r5);
                                if (req_mode != 0) analyze_lock_burst(raw, n_slots, 1, 0, 1, &rs2, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &r2);
                                best = (r2.pcoh > r5.pcoh) ? r2 : r5;
                                printf("  probe CH %2u (%u MHz) #%d: %s cp=%.3f pcoh=%.3f blen=%.2f ms\n",
                                       c, fmhz, tries, best.mode_2m5 ? "2.5m" : "5m",
                                       best.cp_coh, (double)best.pcoh, best.blen_ms);
                                fflush(stdout);
                                if (lock_is_hit(&best)) {
                                    found_ch = c;
                                    active_mode = best.mode_2m5;
                                    mask = one_ant ? m1 : m2;
                                    memcpy(max_p, mp, sizeof max_p);
                                    tuned = 1;
                                    printf("  -> FOUND fpvOS on CH %u (%u MHz) %s (cp=%.3f pcoh=%.4f cfo=%+d)\n",
                                           c, fmhz, active_mode ? "2.5MHz" : "5MHz",
                                           best.cp_coh, (double)best.pcoh, best.k_cfo);
                                    fflush(stdout);
                                }
                            }
                            if (tries == 0 && found_ch < 0) usleep(2500);
                        }
                    }
                }

                /* Pilot-verify up to 6 strongest channels (sorted descending, skipping CH 15 if already tested). */
                int tried[sizeof k_auto_chs];
                memset(tried, 0, sizeof tried);
                if (ch_top[0] > 5000u) tried[0] = 1;
                for (int rank = 0; rank < 6 && found_ch < 0 && !g_stop; rank++) {
                    int bi = -1;
                    uint32_t bp = 3500u;
                    for (size_t idx = 0; idx < sizeof k_auto_chs; idx++) {
                        if (!tried[idx] && ch_top[idx] > bp) {
                            bp = ch_top[idx];
                            bi = (int)idx;
                        }
                    }
                    if (bi < 0) break;
                    tried[bi] = 1;
                    uint8_t c = k_auto_chs[bi];
                    uint32_t fmhz = open8030_channel_freq_khz(c) / 1000u;
                    s2_rx_stats st;
                    memset(&st, 0, sizeof st);
                    if (s2_bridge_tune_5g(fmhz, 4u, &st, 4000) != 0) continue;
                    uint32_t mp[4];
                    uint32_t m2 = probe_top_ants(NULL, mp, 2);
                    int a0 = 0;
                    for (int a = 0; a < 4; a++) if (mp[a] > mp[a0]) a0 = a;
                    uint32_t m1 = 1u << a0;
                    for (int tries = 0; tries < 2 && found_ch < 0; tries++) {
                        size_t got = 0;
                        if (s2_bridge_capture_iq(m1, iq, cap_len, &got, 3000) == 0 && got >= 122880u) {
                            const int16_t *raw = (const int16_t *)iq;
                            size_t n_slots = got / 8u;
                            lock_burst_res r5, r2, best;
                            memset(&r5, 0, sizeof r5);
                            memset(&r2, 0, sizeof r2);
                            if (req_mode != 1) analyze_lock_burst(raw, n_slots, 1, 0, 0, &rs5, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &r5);
                            if (req_mode != 0) analyze_lock_burst(raw, n_slots, 1, 0, 1, &rs2, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &r2);
                            best = (r2.pcoh > r5.pcoh) ? r2 : r5;
                            printf("  probe CH %2u (%u MHz) #%d: %s cp=%.3f pcoh=%.3f blen=%.2f ms\n",
                                   c, fmhz, tries, best.mode_2m5 ? "2.5m" : "5m",
                                   best.cp_coh, (double)best.pcoh, best.blen_ms);
                            fflush(stdout);
                            if (lock_is_hit(&best)) {
                                found_ch = c;
                                active_mode = best.mode_2m5;
                                mask = one_ant ? m1 : m2;
                                memcpy(max_p, mp, sizeof max_p);
                                tuned = 1;
                                printf("  -> FOUND fpvOS on CH %u (%u MHz) %s (cp=%.3f pcoh=%.4f cfo=%+d)\n",
                                       c, fmhz, active_mode ? "2.5MHz" : "5MHz",
                                       best.cp_coh, (double)best.pcoh, best.k_cfo);
                                fflush(stdout);
                            }
                        }
                        if (tries == 0 && found_ch < 0) usleep(2500);
                    }
                }

                if (found_ch >= 0) {
                    ch = (uint8_t)found_ch;
                } else {
                    printf("lock: no fpvOS AR8030 pilot signal found on any 5 GHz channel\n");
                    fflush(stdout);
                }
            } else {
                uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
                s2_rx_stats st;
                memset(&st, 0, sizeof st);
                if (s2_bridge_tune_5g(freq_mhz, 4u, &st, 5000) == 0) {
                    mask = probe_top_ants(&st, max_p, 4);
                    tuned = 1;
                } else {
                    fprintf(stderr, "fpvos_view: lock tune failed for CH %u (%u MHz)\n", ch, freq_mhz);
                }
            }

            if (tuned) {
                if (one_ant) {
                    int a0 = 0;
                    for (int a = 0; a < 4; a++) if (max_p[a] > max_p[a0]) a0 = a;
                    mask = (1u << a0);
                }
                uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
                const char *mname = (active_mode < 0) ? "auto(5m/2.5m)" : (active_mode ? "2.5MHz" : "5MHz");
                printf("lock: CH %u (%u MHz) mode=%s %dant mask=0x%x pwr=[%u,%u,%u,%u] capturing %d timed bursts...\n",
                       ch, freq_mhz, mname, n_ant, mask,
                       max_p[0], max_p[1], max_p[2], max_p[3], n_bursts);
                fflush(stdout);

                int rt_ready = 0;
                ar8030_rhythm_tracker rt;
                memset(&rt, 0, sizeof rt);
                if (active_mode >= 0) {
                    ar8030_rhythm_init(&rt, active_mode ? (2.0 * AR8030_TDD_CYCLE_5M_US) : 0.0,
                                       active_mode ? (2.0 * AR8030_UL_OFFSET_5M_US) : 0.0, 0.0);
                    rt_ready = 1;
                }

                int dwt_init = 0;
                uint32_t last_dwt32 = 0;
                int64_t last_dwt64 = 0;
                int have_prev_tick = 0;
                int64_t prev_burst_tick = 0;
                double prev_mono_us = 0.0;

                for (int b = 0; b < n_bursts && !g_stop; b++) {
                    size_t got = 0;
                    s2_iq_capture_meta meta;
                    memset(&meta, 0, sizeof meta);
                    if (s2_bridge_capture_iq_timed(mask, iq, cap_len, &got, &meta, 4000) != 0 || got < 122880u) {
                        printf("  #%02d: timed capture failed (got=%zu)\n", b, got);
                        continue;
                    }
                    double now_mono = mono_now_us();

                    int64_t cap_tick122 = 0;
                    double dur_us = (double)(uint32_t)(meta.dwt_done - meta.dwt_first_wr) / 624.0;
                    size_t n_slots = got / 8u;
                    int decim2 = (dur_us > 100.0 && dur_us < 0.75 * ((double)n_slots / 15.36)) ? 1 : 0;
                    double bytes_per_us = decim2 ? 245.76 : 122.88;
                    double first_wr_us = (double)meta.first_wr_bytes / bytes_per_us;
                    int32_t bb_dur_tk = ar8030_bb28_diff_ticks(meta.bb_done, meta.bb_first_wr);
                    if (bb_dur_tk > 10000) {
                        /* Native 122.88 MHz hardware baseband clock (0x52000028) */
                        int64_t bb64 = dwt_init
                                           ? (last_dwt64 + (int64_t)ar8030_bb28_diff_ticks(meta.bb_first_wr, last_dwt32))
                                           : (int64_t)ar8030_bb28_to_ticks(meta.bb_first_wr);
                        dwt_init = 1;
                        last_dwt32 = meta.bb_first_wr;
                        last_dwt64 = bb64;
                        cap_tick122 = bb64 - (int64_t)llround(first_wr_us * AR8030_S2_TICKS_PER_US);
                    } else {
                        /* Fallback to unwrapped 624.00 MHz DWT_CYCCNT */
                        int64_t dwt64 = dwt_init
                                            ? (last_dwt64 + (int64_t)(int32_t)(meta.dwt_first_wr - last_dwt32))
                                            : (int64_t)(uint64_t)meta.dwt_first_wr;
                        dwt_init = 1;
                        last_dwt32 = meta.dwt_first_wr;
                        last_dwt64 = dwt64;
                        double samp0_dwt = (double)dwt64 - first_wr_us * 624.0;
                        cap_tick122 = (int64_t)llround(samp0_dwt * (64.0 / 325.0));
                    }

                    const int16_t *raw = (const int16_t *)iq;
                    lock_burst_res res;
                    if (active_mode == 0) {
                        analyze_lock_burst(raw, n_slots, n_ant, decim2, 0, &rs5, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &res);
                    } else if (active_mode == 1) {
                        analyze_lock_burst(raw, n_slots, n_ant, decim2, 1, &rs2, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &res);
                    } else {
                        lock_burst_res r5, r2;
                        analyze_lock_burst(raw, n_slots, n_ant, decim2, 0, &rs5, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &r5);
                        analyze_lock_burst(raw, n_slots, n_ant, decim2, 1, &rs2, ant0, ant1, r0, r1, out_cap, u_pilots, u_signs, &r2);
                        res = (r2.pcoh > r5.pcoh) ? r2 : r5;
                        if (lock_is_hit(&res)) {
                            active_mode = res.mode_2m5;
                            ar8030_rhythm_init(&rt, active_mode ? (2.0 * AR8030_TDD_CYCLE_5M_US) : 0.0,
                                       active_mode ? (2.0 * AR8030_UL_OFFSET_5M_US) : 0.0, 0.0);
                            rt_ready = 1;
                            printf("  -> auto-detected %s mode (decim2=%d)\n", active_mode ? "2.5MHz" : "5MHz", decim2);
                        }
                    }

                    double iq_score = (lock_is_hit(&res) ? (double)res.pcoh * 1e6 : 0.0) + res.max_pw;
                    if (iq_score > best_iq_score) {
                        best_iq_score = iq_score;
                        best_iq_got = got;
                        memcpy(best_iq, iq, got);
                    }

                    if (!lock_is_hit(&res)) {
                        printf("  #%02d: %s cp_coh=%.3f pcoh=%.3f blen=%.2f ms max_pw=%.0f wrB=%u dur=%.1f us",
                               b, res.mode_2m5 ? "2.5m" : "5m",
                               res.cp_coh, (double)res.pcoh, res.blen_ms, res.max_pw,
                               meta.first_wr_bytes, dur_us);
                        for (int sg = 0; sg < res.n_segs; sg++) {
                            printf(" [%.2f..%.2f]", res.seg_ms[sg][0], res.seg_ms[sg][1]);
                        }
                        putchar('\n');
                        fflush(stdout);
                        continue;
                    }

                    ar8030_ul_mode ul_mode = res.mode_2m5 ? AR8030_UL_MODE_2M5 : AR8030_UL_MODE_5M;
                    double onset_off = res.ds0_off - (double)AR8030_DL_DS0_FROM_ONSET_5M;
                    int64_t burst_tick = ar8030_burst_tick_from_sym0(cap_tick122, onset_off, ul_mode);
                    double dt_us = have_prev_tick ? ((double)(burst_tick - prev_burst_tick) / AR8030_S2_TICKS_PER_US) : 0.0;
                    double mdt_us = have_prev_tick ? (now_mono - prev_mono_us) : 0.0;
                    prev_burst_tick = burst_tick;
                    prev_mono_us = now_mono;
                    have_prev_tick = 1;

                    int acc_ok = rt_ready ? ar8030_rhythm_observe_u64(&rt, burst_tick) : 0;
                    printf("  #%02d: %s pcoh=%.4f cfo=%+d o=%d dsoff=%+d dt=%8.1f us (mono=%8.1f wrB=%u dur=%.1f) acc=%d k=%lld err=%+.2f T=%.4f rms=%.3f %s\n",
                           b, res.mode_2m5 ? "2.5m" : "5m", (double)res.pcoh, res.k_cfo,
                           res.best_o, res.dsoff,
                           dt_us, mdt_us, meta.first_wr_bytes, dur_us,
                           acc_ok, (long long)rt.last_k, rt.last_err_us,
                           rt.cycle_ticks / AR8030_S2_TICKS_PER_US, rt.rms_us,
                           rt.locked ? "[LOCKED]" : "");
                    fflush(stdout);
                }

                if (save_best && *save_best && best_iq_got > 0u) {
                    FILE *bf = fopen(save_best, "wb");
                    if (bf) {
                        fwrite(best_iq, 1, best_iq_got, bf);
                        fclose(bf);
                        printf("lock: saved best burst (%zu B) to %s\n", best_iq_got, save_best);
                    }
                }

                if (rt_ready && rt.locked) {
                    ar8030_ul_slot slot;
                    int64_t now122 = (int64_t)llround((double)last_dwt64 * (64.0 / 325.0));
                    if (ar8030_rhythm_next_ul(&rt, now122, 12288u, &slot) == 0) {
                        printf("lock: CONVERGED (CH %u %s) T_cycle=%.4f us rms=%.3f us -> next UL slot k=%lld "
                               "dl=%u pre=%u txdfe=%u ul=%u off=%u\n",
                               ch, active_mode ? "2.5MHz-bind" : "5MHz",
                               rt.cycle_ticks / AR8030_S2_TICKS_PER_US, rt.rms_us,
                               (long long)slot.cycle_k, slot.dl_tick32, slot.pre_slot_tick32,
                               slot.txdfe_tick32, slot.ul_tick32, slot.tx_off_tick32);
                        rc = 0;
                    }
                } else {
                    printf("lock: unlocked (accepted=%u rejected=%u rms=%.3f us)\n",
                           rt.accepted, rt.rejected, rt.rms_us);
                }
            }
        }
        if (rs5_ok) ar8030_resampler_free(&rs5);
        if (rs2_ok) ar8030_resampler_free(&rs2);
        free(r1); free(r0); free(ant1); free(ant0); free(best_iq); free(iq);
    }

    free(ap_hook);
    free(dsp_bin);
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    (void)s2_radio_stock(1);
    fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
    return rc;
}

typedef struct {
    fpvos_rx         *rx;
    fpvos_video_out  *vout;
    open8030_dev_fsm *fsm;
    FILE             *save_fp;
    FILE             *log_fp;
    const char       *run_dir;
    const char       *pair_path;
    uint8_t           channel;
    uint32_t          freq_mhz;
    int               quiet;
    uint32_t          video_aus;
    uint32_t          video_keys;
    uint32_t          beacons_printed;
    uint32_t          save_cap_slots;
    uint32_t          saved_slots;
    uint64_t          last_status_us;
    int               pair_saved;
} rx_live_ctx;

static void rx_live_maybe_save_pair(rx_live_ctx *c) {
    if (!c->fsm || !c->pair_path || !*c->pair_path || !c->fsm->have_peer) return;
    if (!c->pair_saved) {
        if (open8030_dev_save_pair(c->fsm, c->pair_path) == 0) {
            c->pair_saved = 1;
            log_line(c->log_fp, "fpvos: saved pairing %02x:%02x:%02x:%02x ch=%u -> %s",
                     c->fsm->peer_id[0], c->fsm->peer_id[1],
                     c->fsm->peer_id[2], c->fsm->peer_id[3],
                     c->fsm->channel, c->pair_path);
        }
    }
}

static void rx_live_publish_status(rx_live_ctx *c, uint64_t now_us, int force) {
    if (!c->run_dir || !*c->run_dir || !c->rx) return;
    if (!force && (now_us - c->last_status_us) < 250000u) return;
    c->last_status_us = now_us;

    fpvos_rx_stats st;
    fpvos_rx_get_stats(c->rx, &st);
    const char *st_name = c->fsm ? open8030_dev_state_name(c->fsm->state) : "RX";
    const char *tone = "amber";
    const char *shortv = st_name;
    if (c->video_aus > 0u) {
        tone = "green";
        shortv = "Video";
    } else if (c->fsm && c->fsm->state == OPEN8030_DEV_CONNECTED) {
        tone = "green";
        shortv = "Linked";
    } else if (st.rhythm_locked) {
        tone = "green";
        shortv = "Locked";
    }

    char val[64], det[128];
    snprintf(val, sizeof val, "%s CH %u (%u MHz)", st_name, c->channel, c->freq_mhz);
    if (st.rhythm_locked) {
        snprintf(det, sizeof det, "T=%.1fus rms=%.2fus | b=%llu mac=%llu au=%u",
                 st.cycle_us, st.rms_us,
                 (unsigned long long)st.bursts_locked,
                 (unsigned long long)st.mac_pkts, c->video_aus);
    } else {
        snprintf(det, sizeof det, "slots=%llu fresh=%llu drops=%llu peak=%d",
                 (unsigned long long)st.slots_ok, (unsigned long long)st.slots_fresh,
                 (unsigned long long)st.slots_dropped, st.peak_iq);
    }
    status_publish(c->run_dir, tone, val, det, shortv);
}

static void rx_live_on_au(const uint8_t *annexb, size_t len, int is_keyframe, void *ctx) {
    rx_live_ctx *c = (rx_live_ctx *)ctx;
    c->video_aus++;
    if (is_keyframe) c->video_keys++;
    if (c->vout) {
        (void)fpvos_video_submit_au(c->vout, annexb, len, mono_us());
    }
}

static void rx_live_on_damage(void *ctx) {
    rx_live_ctx *c = (rx_live_ctx *)ctx;
    if (c->fsm) {
        open8030_dev_on_video_damage(c->fsm, mono_us());
    }
}

static void rx_live_on_mac(const open8030_mac_packet *pkt, void *ctx) {
    rx_live_ctx *c = (rx_live_ctx *)ctx;
    if (!c->fsm) return;
    open8030_dev_state prev = c->fsm->state;
    open8030_dev_on_mac(c->fsm, pkt, mono_us());
    if (c->fsm->state != prev) {
        log_line(c->log_fp, "fpvos: DEV FSM %s -> %s (slot=%u mac=%llu)",
                 open8030_dev_state_name(prev), open8030_dev_state_name(c->fsm->state),
                 c->fsm->assigned_slot, (unsigned long long)c->fsm->rx_mac_pkts);
    }
    rx_live_maybe_save_pair(c);
}

static void rx_live_on_burst(const fpvos_rx_burst_info *info, void *ctx) {
    rx_live_ctx *c = (rx_live_ctx *)ctx;
    uint64_t now = mono_us();
    if (c->fsm) open8030_dev_tick(c->fsm, now);
    rx_live_publish_status(c, now, 0);
    if (c->quiet) return;
    printf("  burst seq=%u bb28=%u:%06u pcoh=%.4f cp=%.3f eps=%+.4f kcfo=%+d syms=%d%s",
           info->seq, info->bb28 >> 20, info->bb28 & 0xfffffu,
           (double)info->pcoh, (double)info->cp_coh, (double)info->eps,
           info->k_cfo, info->n_syms, info->rhythm_locked ? " [LOCKED]" : "");
    if (info->rhythm_locked) {
        printf(" T=%.4f us rms=%.3f us", info->cycle_us, info->rms_us);
    }
    if (info->mac_pkts > 0) printf(" mac=%d", info->mac_pkts);
    putchar('\n');
    fflush(stdout);
}

static void rx_live_on_beacon(int half, const uint8_t *payload, size_t len, void *ctx) {
    rx_live_ctx *c = (rx_live_ctx *)ctx;
    if (c->fsm) {
        open8030_dev_state prev = c->fsm->state;
        open8030_dev_on_beacon_tail(c->fsm, payload, len, mono_us());
        if (c->fsm->state != prev) {
            log_line(c->log_fp, "fpvos: DEV FSM %s -> %s via L1 beacon (allowed=%u)",
                     open8030_dev_state_name(prev), open8030_dev_state_name(c->fsm->state),
                     c->fsm->last_ext.allowed_count);
        }
    }
    if (c->quiet || c->beacons_printed >= 4u) return;
    c->beacons_printed++;
    printf("  L1 beacon half=%d len=%zu:\n", half, len);
    print_ap_full_tail(payload, len);
    fflush(stdout);
}

static int cmd_bind(int argc, char **argv) {
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    uint32_t local_id_u32 = 0x46505603u; /* 'FPV\x03' default goggles ID */
    uint32_t lock_frames = 160u;         /* 160 ms continuous FIQ1 lock (~28 5MHz / ~14 2.5MHz bursts) */
    int n_cycles = 8;
    int mode_2m5 = 0;
    int live_tx = 0;
    uint8_t tx_gain = AR8030_S2_TX_GAIN_SAFE_MIN; /* TX gain 0x17 code 0x00: lowest bench power */
    uint32_t ant_sel = 0xffu; /* auto (strongest non-saturated antenna) */
    const char *assets_dir = NULL;
    const char *pair_path = NULL;
    const char *tx_iq_path = NULL;
    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--channel=", 10)) {
            int v = atoi(argv[i] + 10);
            if (v >= 0 && v < (int)OPEN8030_CHANNEL_COUNT) ch = (uint8_t)v;
        } else if (!strcmp(argv[i], "--mode=2.5m") || !strcmp(argv[i], "--mode=bind")) {
            mode_2m5 = 1;
        } else if (!strcmp(argv[i], "--mode=5m")) {
            mode_2m5 = 0;
        } else if (!strcmp(argv[i], "--live-tx")) {
            live_tx = 1;
        } else if (!strncmp(argv[i], "--tx-gain=", 10)) {
            unsigned long g = strtoul(argv[i] + 10, NULL, 0);
            if (!ar8030_s2_tx_gain_is_safe((uint8_t)g)) {
                fprintf(stderr, "bind: unsafe --tx-gain=0x%lx rejected (allowed 0x%02x..0x%02x)\n",
                        g, AR8030_S2_TX_GAIN_SAFE_MIN, AR8030_S2_TX_GAIN_SAFE_MAX);
                return 2;
            }
            tx_gain = (uint8_t)g;
        } else if (!strncmp(argv[i], "--tx-iq=", 8)) {
            tx_iq_path = argv[i] + 8;
        } else if (!strncmp(argv[i], "--ant=", 6)) {
            if (!strcmp(argv[i] + 6, "auto")) ant_sel = 0xffu;
            else {
                int a = atoi(argv[i] + 6);
                if (a >= 0 && a < 4) ant_sel = (uint32_t)a;
            }
        } else if (!strncmp(argv[i], "--local-id=", 11)) {
            local_id_u32 = (uint32_t)strtoul(argv[i] + 11, NULL, 16);
        } else if (!strncmp(argv[i], "--cycles=", 9)) {
            n_cycles = atoi(argv[i] + 9);
        } else if (!strncmp(argv[i], "--lock-ms=", 10)) {
            int v = atoi(argv[i] + 10);
            if (v >= 32 && v <= (int)S2_FIQ_MAX_FRAMES) lock_frames = (uint32_t)v;
        } else if (!strncmp(argv[i], "--assets=", 9)) {
            assets_dir = argv[i] + 9;
        } else if (!strncmp(argv[i], "--pair=", 7)) {
            pair_path = argv[i] + 7;
        }
    }
    if (n_cycles < 1) n_cycles = 1;
    if (n_cycles > 32) n_cycles = 32;

    uint8_t local_id[4] = {
        (uint8_t)(local_id_u32 >> 24), (uint8_t)(local_id_u32 >> 16),
        (uint8_t)(local_id_u32 >> 8),  (uint8_t)(local_id_u32 & 0xffu)
    };
    open8030_dev_fsm fsm;
    open8030_dev_init(&fsm, local_id, ch, 1);
    if (pair_path && *pair_path) (void)open8030_dev_load_pair(&fsm, pair_path);
    fsm.channel = ch;
    fsm.want_pairing = 1;

    size_t ap_len = 0, l1c_len = 0, dsp_len = 0;
    uint8_t *ap_hook  = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *l1c_hook = load_asset_file("fpvos_l1c_hook.bin", 4096u, &l1c_len);
    uint8_t *dsp_bin  = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    if (!ap_hook || !l1c_hook || !dsp_bin) {
        free(ap_hook); free(l1c_hook); free(dsp_bin);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .l1c_hook           = l1c_hook,
        .l1c_hook_len       = l1c_len,
        .dsp_payload        = NULL, /* keep stock DSP 0xC44B->0xD00D alive for continuous FIQ1 */
        .dsp_payload_len    = 0u,
        .widen_5g_band      = 1,
    };

    int rc = 1;
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        s2_rx_stats st;
        memset(&st, 0, sizeof st);
        if (s2_bridge_tune_5g(freq_mhz, 0x104u, &st, 5000) == 0) {
            printf("bind: CH %u (%u MHz) mode=%s local_id=%08x locking TDD rhythm (%u ms FIQ1 stream)...\n",
                   ch, freq_mhz, mode_2m5 ? "2.5MHz" : "5MHz", local_id_u32, lock_frames);
            fflush(stdout);

            rx_live_ctx rctx;
            memset(&rctx, 0, sizeof rctx);
            rctx.fsm       = &fsm;
            rctx.pair_path = pair_path;
            rctx.channel   = ch;
            rctx.freq_mhz  = freq_mhz;
            fpvos_rx_config rcfg;
            memset(&rcfg, 0, sizeof rcfg);
            rcfg.mode_2m5   = mode_2m5;
            rcfg.assets_dir = assets_dir;
            rcfg.on_burst   = rx_live_on_burst;
            rcfg.on_beacon  = rx_live_on_beacon;
            rcfg.on_mac     = rx_live_on_mac;
            rcfg.cb_ctx     = &rctx;
            rctx.rx = fpvos_rx_create(&rcfg);

            if (rctx.rx) {
                /* Capture full lock_frames epoch at 65.5 MB/s (0 drops) into RAM, then decode bursts */
                size_t raw_cap = (size_t)lock_frames * S2_FIQ_SLOT_BYTES;
                uint8_t *raw_fiq = malloc(raw_cap);
                uint32_t got_frames = 0u;
                if (raw_fiq &&
                    s2_bridge_stream_fiq(ant_sel, lock_frames, raw_fiq, raw_cap,
                                         &got_frames, (int)(lock_frames * 3u + 3000u)) == 0) {
                    for (uint32_t f = 0u; f < got_frames && !g_stop; f++) {
                        (void)fpvos_rx_push_slot(rctx.rx, raw_fiq + (size_t)f * S2_FIQ_SLOT_BYTES);
                    }
                    fpvos_rx_flush(rctx.rx);
                }
                free(raw_fiq);

                fpvos_rx_stats rstat;
                fpvos_rx_get_stats(rctx.rx, &rstat);
                const ar8030_rhythm_tracker *rt = fpvos_rx_rhythm(rctx.rx);
                printf("bind: FIQ1 lock scan %u/%u frames (drops=%llu) bursts=%llu locked=%llu%s\n",
                       got_frames, lock_frames, (unsigned long long)rstat.slots_dropped,
                       (unsigned long long)rstat.bursts_detected, (unsigned long long)rstat.bursts_locked,
                       (rt && rt->locked) ? " [RHYTHM LOCKED]" : " [UNLOCKED]");
                fflush(stdout);

                if (rt && rt->locked) {
                    /* Build & stage Open8030 DEV pairing uplink burst (<= 1.467 ms / 22,528 samples @ 15.36 MS/s). */
                    uint8_t ul_mac[256];
                    int16_t ul_tones[AR8030_UL_TONES];
                    ar8030_ul_default_tones(ul_tones);
                    ar8030_cf ul_syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
                    ar8030_ci16 *ul_15m = calloc(S2_TX_MAX_SAMPLES, sizeof(ar8030_ci16));
                    int ul_mac_len = open8030_dev_build_next_ul(&fsm, ul_mac, sizeof ul_mac, ul_syms);
                    size_t n15 = 0u;
                    if (ul_15m && tx_iq_path && *tx_iq_path) {
                        FILE *tf = fopen(tx_iq_path, "rb");
                        if (tf) {
                            n15 = fread(ul_15m, sizeof(ar8030_ci16), 22528u, tf);
                            fclose(tf);
                            printf("bind: loaded %zu raw 15.36 MS/s IQ samples from %s\n", n15, tx_iq_path);
                        } else {
                            fprintf(stderr, "bind: failed to open --tx-iq=%s\n", tx_iq_path);
                        }
                    } else if (ul_15m && ul_mac_len > 0) {
                        ar8030_ul_mode ul_mode = mode_2m5 ? AR8030_UL_MODE_2M5 : AR8030_UL_MODE_5M;
                        n15 = ar8030_ul_synth_to_15m36(ul_tones, ul_syms, ul_mode, 1800.0f,
                                                       1, ul_15m, 22528u, NULL);
                    }
                    size_t padded_s = (n15 + 1023u) & ~1023u;
                    if (padded_s > 22528u) padded_s = 22528u;
                    if (ul_15m && n15 > 0u && padded_s >= 1024u &&
                        s2_bridge_tx_stage(ul_15m, padded_s, 4000) == 0) {
                        /* Build clean-room Band-4 min-gain RFC TX program + 144 B TXDFE DMA descriptor */
                        uint32_t burst_ticks = ar8030_s2_txdfe_burst_ticks((uint32_t)padded_s);
                        ar8030_s2_rfc_tx_fe_opts bfe;
                        memset(&bfe, 0, sizeof bfe);
                        bfe.fem_bank1_en = 1u;
                        bfe.fem_bank1_tx = 0x57u;
                        bfe.fem_bank1_rx = 0x4bu;
                        ar8030_s2_rfc_tx_prog txprog;
                        uint32_t tx_desc[AR8030_S2_TXDFE_DESC_WORDS];
                        int prog_ok = (burst_ticks > 0u &&
                                       ar8030_s2_build_rfc_tx_prog_ex(AR8030_S2_TX_5G_SPI_PORT, 1u, tx_gain, 0x20u,
                                                                      burst_ticks, &bfe, &txprog) == 0);
                        int desc_ok = (ar8030_s2_build_txdfe_desc(S2_TX_BUF_BASE, (uint32_t)padded_s,
                                                                  0x5au, tx_desc) == 0);
                        printf("bind: fsm=%s mac=%dB staged %zu->%zu smp (%.3f ms) UL burst (rfc=%s desc=%s); running %d bb28-timed %s slots...\n",
                               open8030_dev_state_name(fsm.state), ul_mac_len,
                               n15, padded_s, (double)padded_s / 15360.0,
                               prog_ok ? "OK" : "ERR", desc_ok ? "OK" : "ERR", n_cycles,
                               live_tx ? "LIVE-TX (Band4 min-gain)" : "DRYRUN (RF OFF)");
                        fflush(stdout);

                        /* Benign 2-word SPI0 Bank-0 select no-op for safe DRYRUN mode */
                        static const uint32_t k_noop_spi[2] = { 0x0780u, 0x7c00u };
                        static const uint32_t k_noop_desc[7] = {
                            0x383c0028u, 0x00000027u, 0x90000000u,
                            0x0000000au, 0x10000000u, 0x00000001u, 0x00000001u
                        };
                        int ok_cnt = 0;
                        for (int c = 0; c < n_cycles && !g_stop; c++) {
                            s2_tx_info txi;
                            if (s2_bridge_tx_info(&txi, 2000) != 0) break;
                            ar8030_ul_slot slot;
                            /* Require >= 4.0 ms (491,520 ticks) lead time over USB before UL pre-slot */
                            if (ar8030_rhythm_next_ul_bb28(rt, txi.bb_now, 491520u, &slot) != 0) break;
                            /* Tick-exact on-air start: splice subframe + leading RFC wait (ar8030_tx.h contract) */
                            ar8030_s2_rfc_timing tm;
                            if (ar8030_s2_rfc_timing_for_ul(slot.ul_bb28, AR8030_S2_RFC_START_LATENCY_TICKS, &tm) != 0) break;
                            uint32_t want_sf = tm.splice_sf;
                            if (prog_ok) (void)ar8030_s2_rfc_set_wait(&txprog, tm.wait_ticks);

                            s2_rfc_splice_res sres;
                            memset(&sres, 0, sizeof sres);
                            int tx_rc = -1;
                            if (live_tx && prog_ok && desc_ok) {
                                (void)ar8030_s2_build_txdfe_desc(S2_TX_BUF_BASE, (uint32_t)padded_s,
                                                                 (uint8_t)(0x40u + (c & 0x1fu) * 2u), tx_desc);
                                tx_rc = s2_bridge_rfc_txdfe_splice(0x80000000u | want_sf,
                                                                   txprog.spi_words, txprog.spi_count,
                                                                   txprog.desc_words, txprog.desc_count,
                                                                   tx_desc, &sres, 2000);
                            } else if (!live_tx) {
                                tx_rc = s2_bridge_rfc_splice(0x80000000u | want_sf, k_noop_spi, 2u,
                                                             k_noop_desc, 7u, &sres, 2000);
                            }
                            if (tx_rc == 0) {
                                uint32_t got_sf = (sres.exec_bb28 >> 20) & 0x3ffu;
                                int32_t sf_err = (int32_t)((got_sf - want_sf) & 0x3ffu);
                                if (sf_err > 512) sf_err -= 1024;
                                printf("  RFC %s #%02d: k=%lld want_sf=%u got_sf=%u (err=%+d ms, bb28=%u:%06u) ul_bb28=%u:%06u ok=%u\n",
                                       live_tx ? "LIVE-TX" : "DRYRUN",
                                       c, (long long)slot.cycle_k, want_sf, got_sf, sf_err,
                                       got_sf, sres.exec_bb28 & 0xfffffu,
                                       slot.ul_bb28 >> 20, slot.ul_bb28 & 0xfffffu, sres.rfc_splices_ok);
                                fflush(stdout);
                                if (sf_err == 0 || sf_err == 1) ok_cnt++;
                            } else {
                                printf("  RFC %s #%02d FAILED: want_sf=%u rc=%d status=0x%08x\n",
                                       live_tx ? "LIVE-TX" : "DRYRUN", c, want_sf, tx_rc, sres.status);
                                fflush(stdout);
                            }
                        }
                        if (live_tx && ok_cnt > 0 && !g_stop) {
                            /* Closed-loop RX listen (80 ms FIQ1) to check VTX beacon allowed_peers admission */
                            usleep(5000);
                            uint32_t rx_frames = 80u, rx_got = 0u;
                            uint8_t *rx_buf = malloc((size_t)rx_frames * S2_FIQ_SLOT_BYTES);
                            if (rx_buf &&
                                s2_bridge_stream_fiq(ant_sel, rx_frames, rx_buf,
                                                     (size_t)rx_frames * S2_FIQ_SLOT_BYTES,
                                                     &rx_got, 3000) == 0) {
                                for (uint32_t f = 0u; f < rx_got && !g_stop; f++) {
                                    (void)fpvos_rx_push_slot(rctx.rx, rx_buf + (size_t)f * S2_FIQ_SLOT_BYTES);
                                }
                                fpvos_rx_flush(rctx.rx);
                            }
                            free(rx_buf);
                            printf("bind: post-TX RX listen complete (%u/%u FIQ1 frames): fsm=%s have_peer=%d\n",
                                   rx_got, rx_frames, open8030_dev_state_name(fsm.state), fsm.have_peer);
                            fflush(stdout);
                        }
                        if (ok_cnt > 0) {
                            printf("bind: L1C RFC bb28-timed %s complete (%d/%d exact subframe hits)\n",
                                   live_tx ? "LIVE-TX" : "DRYRUN", ok_cnt, n_cycles);
                            rc = 0;
                        }
                    }
                    free(ul_15m);
                } else {
                    printf("bind: rhythm lock did not converge (accepted=%u rms=%.3f us)\n",
                           rt ? rt->accepted : 0u, rt ? rt->rms_us : 0.0);
                }
                fpvos_rx_destroy(rctx.rx);
            }
        }
    }

    free(ap_hook);
    free(l1c_hook);
    free(dsp_bin);
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    (void)s2_radio_stock(1);
    fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
    return rc;
}

static int cmd_decode_fiq(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: fpvos_view decode-fiq <file.fiq> [--mode=5m|2.5m] [--offset-hz=HZ] [--assets=DIR] [--video] [--quiet]\n");
        return 2;
    }
    const char *fiq_path = argv[2];
    fpvos_rx_config rcfg;
    memset(&rcfg, 0, sizeof rcfg);
    int use_video = 0;
    int quiet = 0;
    uint32_t local_id_u32 = 0x46505603u;

    for (int i = 3; i < argc; i++) {
        if (!strcmp(argv[i], "--mode=2.5m") || !strcmp(argv[i], "--mode=bind")) {
            rcfg.mode_2m5 = 1;
        } else if (!strcmp(argv[i], "--mode=5m")) {
            rcfg.mode_2m5 = 0;
        } else if (!strncmp(argv[i], "--offset-hz=", 12)) {
            rcfg.offset_hz = strtod(argv[i] + 12, NULL);
            rcfg.offset_override = 1;
        } else if (!strncmp(argv[i], "--assets=", 9)) {
            rcfg.assets_dir = argv[i] + 9;
        } else if (!strncmp(argv[i], "--local-id=", 11)) {
            local_id_u32 = (uint32_t)strtoul(argv[i] + 11, NULL, 16);
        } else if (!strcmp(argv[i], "--video")) {
            use_video = 1;
        } else if (!strcmp(argv[i], "--quiet")) {
            quiet = 1;
        }
    }

    FILE *fp = fopen(fiq_path, "rb");
    if (!fp) {
        fprintf(stderr, "decode-fiq: cannot open %s: %s\n", fiq_path, strerror(errno));
        return 1;
    }

    uint8_t local_id[4] = {
        (uint8_t)(local_id_u32 >> 24), (uint8_t)(local_id_u32 >> 16),
        (uint8_t)(local_id_u32 >> 8),  (uint8_t)(local_id_u32 & 0xffu)
    };
    open8030_dev_fsm fsm;
    open8030_dev_init(&fsm, local_id, (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL, rcfg.mode_2m5);

    rx_live_ctx ctx;
    memset(&ctx, 0, sizeof ctx);
    ctx.fsm   = &fsm;
    ctx.quiet = quiet;
    if (use_video) {
        ctx.vout = fpvos_video_open(FPVOS_CODEC_HEVC, 1920, 1080, 1);
        if (!ctx.vout) fprintf(stderr, "decode-fiq: warning: VC8000D video_out unavailable, continuing without display\n");
    }

    rcfg.on_au     = rx_live_on_au;
    rcfg.on_damage = rx_live_on_damage;
    rcfg.on_burst  = rx_live_on_burst;
    rcfg.on_beacon = rx_live_on_beacon;
    rcfg.on_mac    = rx_live_on_mac;
    rcfg.cb_ctx    = &ctx;
    ctx.rx = fpvos_rx_create(&rcfg);
    if (!ctx.rx) {
        if (ctx.vout) fpvos_video_close(ctx.vout);
        fclose(fp);
        return 1;
    }

    uint8_t *slot = malloc(S2_FIQ_SLOT_BYTES);
    uint64_t t0 = mono_us();
    while (slot && !g_stop && fread(slot, 1u, S2_FIQ_SLOT_BYTES, fp) == S2_FIQ_SLOT_BYTES) {
        (void)fpvos_rx_push_slot(ctx.rx, slot);
    }
    fpvos_rx_flush(ctx.rx);
    double elapsed_ms = (double)(mono_us() - t0) / 1000.0;
    free(slot);
    fclose(fp);

    fpvos_rx_stats st;
    fpvos_rx_get_stats(ctx.rx, &st);
    double avg_dt = st.bb_dt_count ? (st.bb_dt_sum_us / (double)st.bb_dt_count) : 0.0;
    printf("decode-fiq: %s slots=%llu (fresh=%llu bad=%llu drops=%llu) bb_dt=%.1f us [%.1f..%.1f] peak=%d\n",
           fiq_path, (unsigned long long)st.slots_ok, (unsigned long long)st.slots_fresh,
           (unsigned long long)st.slots_bad,
           (unsigned long long)st.slots_dropped, avg_dt, st.bb_dt_min_us, st.bb_dt_max_us, st.peak_iq);
    printf("  bursts=%llu locked=%llu beacons=%llu mac=%llu video_au=%u (key=%u) fsm=%s elapsed=%.1f ms\n",
           (unsigned long long)st.bursts_detected, (unsigned long long)st.bursts_locked,
           (unsigned long long)st.beacons_ok, (unsigned long long)st.mac_pkts,
           ctx.video_aus, ctx.video_keys, open8030_dev_state_name(fsm.state), elapsed_ms);
    if (st.rhythm_locked) {
        printf("  rhythm: LOCKED T_cycle=%.4f us RMS=%.3f us\n", st.cycle_us, st.rms_us);
    }

    int rc = (st.slots_ok > 0u) ? 0 : 1;
    fpvos_rx_destroy(ctx.rx);
    if (ctx.vout) fpvos_video_close(ctx.vout);
    return rc;
}

typedef struct {
    rx_live_ctx    *rctx;
    uint8_t        *ring;
    uint32_t        cap_slots;
    uint32_t        head;
    uint32_t        tail;
    int             done;
    uint64_t        overruns;
    pthread_mutex_t mu;
    pthread_cond_t  cv;
} rx_async_q;

static void *rx_async_worker(void *arg) {
    rx_async_q *q = (rx_async_q *)arg;
    uint8_t *slot = malloc(S2_FIQ_SLOT_BYTES);
    if (!slot) return NULL;
    for (;;) {
        pthread_mutex_lock(&q->mu);
        while (q->head == q->tail && !q->done) {
            pthread_cond_wait(&q->cv, &q->mu);
        }
        if (q->head == q->tail && q->done) {
            pthread_mutex_unlock(&q->mu);
            break;
        }
        uint32_t idx = q->tail % q->cap_slots;
        memcpy(slot, q->ring + (size_t)idx * S2_FIQ_SLOT_BYTES, S2_FIQ_SLOT_BYTES);
        q->tail++;
        pthread_mutex_unlock(&q->mu);

        if (q->rctx->save_fp &&
            (q->rctx->save_cap_slots == 0u || q->rctx->saved_slots < q->rctx->save_cap_slots)) {
            (void)fwrite(slot, 1u, S2_FIQ_SLOT_BYTES, q->rctx->save_fp);
            q->rctx->saved_slots++;
        }
        (void)fpvos_rx_push_slot(q->rctx->rx, slot);
    }
    fpvos_rx_flush(q->rctx->rx);
    free(slot);
    return NULL;
}

static int rx_live_enqueue_slot(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx) {
    rx_async_q *q = (rx_async_q *)ctx;
    pthread_mutex_lock(&q->mu);
    if (q->head - q->tail < q->cap_slots) {
        uint32_t idx = q->head % q->cap_slots;
        memcpy(q->ring + (size_t)idx * S2_FIQ_SLOT_BYTES, slot, S2_FIQ_SLOT_BYTES);
        q->head++;
        pthread_cond_signal(&q->cv);
    } else {
        q->overruns++;
    }
    pthread_mutex_unlock(&q->mu);
    return g_stop ? 1 : 0;
}

/* What the DSP made of the last block, against the same in C */
static void check_last_ddc_block(void) {
    enum { N_IN = AR8030_SLOT_HIST + AR8030_SLOT_IN };
    ar8030_slot_ddc *d = malloc(sizeof *d);
    ar8030_ci16 *in = malloc((size_t)N_IN * 4u), *got = malloc(S2_FIQ_DDC_BYTES), *want = malloc(S2_FIQ_DDC_BYTES);
    if (d && in && got && want && s2_bridge_dsp_last_block((uint32_t *)(void *)in, (uint32_t *)(void *)got) == 0) {
        int bad = 0, first = -1, peak = 0;
        ar8030_slot_ddc_init(d);
        ar8030_slot_ddc_run(d, in + AR8030_SLOT_HIST, want);
        for (int k = 0; k < AR8030_SLOT_OUT; k++) {
            if (abs(got[k].i) > peak) peak = abs(got[k].i);
            if (got[k].i == want[k].i && got[k].q == want[k].q) continue;
            if (first < 0) first = k;
            bad++;
        }
        printf("rx-live: resampled block: %d of %d values differ from the reference (first %d, peak %d)\n",
               bad, AR8030_SLOT_OUT, first, peak);
    } else {
        printf("rx-live: resampled block: not readable\n");
    }
    free(d); free(in); free(got); free(want);
}

static int cmd_rx_live(int argc, char **argv) {
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    uint32_t ant_select = 0xffu; /* auto strongest */
    uint32_t frames_per_epoch = 1000u; /* 1.000 s per epoch */
    uint32_t epochs = 1u;              /* 0 = continuous until SIGINT/SIGTERM */
    const char *save_path = NULL;
    int use_video = 0;
    int quiet = 0;
    int no_dsp = 1;   /* default: keep stock DSP 0xC44B->0xD00D alive for continuous FIQ1 */
    uint32_t stream_f = 0u; /* S2_STREAM_F_* */
    int no_hold = 1;  /* default: use native L1C SCAN_LOCK instead of search_hold() */
    fpvos_rx_config rcfg;
    memset(&rcfg, 0, sizeof rcfg);

    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--channel=", 10)) {
            int v = atoi(argv[i] + 10);
            if (v >= 0 && v < (int)OPEN8030_CHANNEL_COUNT) ch = (uint8_t)v;
        } else if (!strcmp(argv[i], "--mode=2.5m") || !strcmp(argv[i], "--mode=bind")) {
            rcfg.mode_2m5 = 1;
        } else if (!strcmp(argv[i], "--mode=5m")) {
            rcfg.mode_2m5 = 0;
        } else if (!strncmp(argv[i], "--offset-hz=", 12)) {
            rcfg.offset_hz = strtod(argv[i] + 12, NULL);
            rcfg.offset_override = 1;
        } else if (!strncmp(argv[i], "--ant=", 6)) {
            if (!strcmp(argv[i] + 6, "auto")) ant_select = 0xffu;
            else ant_select = (uint32_t)atoi(argv[i] + 6) & 3u;
        } else if (!strncmp(argv[i], "--frames=", 9)) {
            int v = atoi(argv[i] + 9);
            if (v >= 1 && v <= (int)S2_FIQ_MAX_FRAMES) frames_per_epoch = (uint32_t)v;
        } else if (!strncmp(argv[i], "--epochs=", 9)) {
            int v = atoi(argv[i] + 9);
            if (v >= 0) epochs = (uint32_t)v;
        } else if (!strncmp(argv[i], "--seconds=", 10)) {
            int s = atoi(argv[i] + 10);
            if (s <= 0) {
                epochs = 0u;
                frames_per_epoch = 1000u;
            } else {
                epochs = (uint32_t)s;
                frames_per_epoch = 1000u;
            }
        } else if (!strncmp(argv[i], "--assets=", 9)) {
            rcfg.assets_dir = argv[i] + 9;
        } else if (!strncmp(argv[i], "--save=", 7)) {
            save_path = argv[i] + 7;
        } else if (!strcmp(argv[i], "--video")) {
            use_video = 1;
        } else if (!strcmp(argv[i], "--quiet")) {
            quiet = 1;
        } else if (!strcmp(argv[i], "--no-dsp")) {
            no_dsp = 1;
        } else if (!strcmp(argv[i], "--dsp")) {
            no_dsp = 0;
        } else if (!strcmp(argv[i], "--no-hold")) {
            no_hold = 1;
        } else if (!strcmp(argv[i], "--hold")) {
            no_hold = 0;
        } else if (!strcmp(argv[i], "--ring")) {
            stream_f |= S2_STREAM_F_RING;
        } else if (!strcmp(argv[i], "--ring-hold")) {
            stream_f |= S2_STREAM_F_RING | S2_STREAM_F_HOLD;
        } else if (!strcmp(argv[i], "--ddc")) {
            stream_f |= S2_STREAM_F_RING | S2_STREAM_F_HOLD | S2_STREAM_F_DDC;
        } else if (!strcmp(argv[i], "--ring-cal")) {
            stream_f |= S2_STREAM_F_RING | S2_STREAM_F_CAL;
        }
    }

    size_t ap_len = 0, l1c_len = 0, dsp_len = 0;
    uint8_t *ap_hook  = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *l1c_hook = load_asset_file("fpvos_l1c_hook.bin", 4096u, &l1c_len);
    uint8_t *dsp_bin  = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    if (!ap_hook || !l1c_hook || !dsp_bin) {
        free(ap_hook); free(l1c_hook); free(dsp_bin);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .l1c_hook           = l1c_hook,
        .l1c_hook_len       = l1c_len,
        .dsp_payload        = no_dsp ? NULL : dsp_bin,
        .dsp_payload_len    = no_dsp ? 0u : dsp_len,
        .dsp_rec_type       = S2_DSP_REC_PMEM,
        .dsp_dst_addr       = 0x0002c000u,
        .dsp_shm_patch_addr = no_dsp ? 0u : 0x733f0d9cu,
        .dsp_shm_patch_old  = 0x00003e92u,
        .dsp_shm_patch_new  = 0x0002c000u,
        .widen_5g_band      = 1,
    };

    int rc = 1;
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        s2_rx_stats rst;
        memset(&rst, 0, sizeof rst);
        if (s2_bridge_tune_5g(freq_mhz, no_hold ? 0x104u : 4u, &rst, 5000) == 0) {
            (void)fpvos_dsp_image_load();
            rx_live_ctx ctx;
            memset(&ctx, 0, sizeof ctx);
            ctx.quiet = quiet;
            if (save_path && *save_path) {
                ctx.save_fp = fopen(save_path, "wb");
                if (!ctx.save_fp) {
                    fprintf(stderr, "rx-live: warning: cannot open %s for writing: %s\n",
                            save_path, strerror(errno));
                }
            }
            if (use_video) {
                ctx.vout = fpvos_video_open(FPVOS_CODEC_HEVC, 1920, 1080, 1);
                if (!ctx.vout) {
                    fprintf(stderr, "rx-live: warning: VC8000D video_out unavailable\n");
                }
            }

            rcfg.on_au     = rx_live_on_au;
            rcfg.on_burst  = rx_live_on_burst;
            rcfg.on_beacon = rx_live_on_beacon;
            rcfg.cb_ctx    = &ctx;
            ctx.rx = fpvos_rx_create(&rcfg);
            if (ctx.rx) {
                printf("rx-live: CH %u (%u MHz) mode=%s ant=%s streaming %u frames/epoch (epochs=%u%s)...\n",
                       ch, freq_mhz, rcfg.mode_2m5 ? "2.5MHz" : "5MHz",
                       (ant_select == 0xffu) ? "auto" : (ant_select == 0u ? "0" : ant_select == 1u ? "1" : ant_select == 2u ? "2" : "3"),
                       frames_per_epoch, epochs, epochs == 0u ? " continuous" : "");
                fflush(stdout);

                /* Decouple USB3 URB reaping from OFDM decode via a 512-slot (32 MiB / 512 ms) async FIFO */
                rx_async_q aq;
                memset(&aq, 0, sizeof aq);
                aq.rctx      = &ctx;
                aq.cap_slots = 512u;
                aq.ring      = malloc((size_t)aq.cap_slots * S2_FIQ_SLOT_BYTES);
                pthread_mutex_init(&aq.mu, NULL);
                pthread_cond_init(&aq.cv, NULL);
                pthread_t thr;
                int thr_ok = (aq.ring != NULL && pthread_create(&thr, NULL, rx_async_worker, &aq) == 0);

                uint64_t t0 = mono_us();
                uint32_t ep = 0u;
                int stream_ok = thr_ok;
                while (thr_ok && !g_stop && (epochs == 0u || ep < epochs)) {
                    uint32_t got = 0u;
                    int timeout_ms = (int)(frames_per_epoch * 3u + 3000u);
                    if (s2_bridge_stream_fiq_cb(ant_select | stream_f, frames_per_epoch,
                                                rx_live_enqueue_slot, &aq, &g_stop,
                                                &got, timeout_ms) != 0) {
                        if (!g_stop) {
                            fprintf(stderr, "rx-live: epoch %u ended early (got=%u/%u)\n",
                                    ep, got, frames_per_epoch);
                            stream_ok = 0;
                        }
                        break;
                    }
                    ep++;
                }
                double usb_ms = (double)(mono_us() - t0) / 1000.0;
                if (thr_ok) {
                    pthread_mutex_lock(&aq.mu);
                    aq.done = 1;
                    pthread_cond_signal(&aq.cv);
                    pthread_mutex_unlock(&aq.mu);
                    pthread_join(thr, NULL);
                }
                pthread_cond_destroy(&aq.cv);
                pthread_mutex_destroy(&aq.mu);
                free(aq.ring);
                double dt_ms = (double)(mono_us() - t0) / 1000.0;

                fpvos_rx_stats st;
                fpvos_rx_get_stats(ctx.rx, &st);
                double mb = (double)st.slots_ok * (double)S2_FIQ_SLOT_BYTES / (1024.0 * 1024.0);
                double mbps = (usb_ms > 0.0) ? ((double)st.slots_ok * (double)S2_FIQ_SLOT_BYTES / (usb_ms * 1000.0)) : 0.0;
                double avg_dt = st.bb_dt_count ? (st.bb_dt_sum_us / (double)st.bb_dt_count) : 0.0;
                printf("rx-live: done %llu frames (fresh=%llu, %.2f MiB, usb=%.1f ms %.1f MB/s, decode=%.1f ms) bad=%llu drops=%llu q_ovf=%llu bb_dt=%.1f us [%.1f..%.1f] peak=%d noise=%.1f\n",
                       (unsigned long long)st.slots_ok, (unsigned long long)st.slots_fresh, mb, usb_ms, mbps, dt_ms,
                       (unsigned long long)st.slots_bad, (unsigned long long)st.slots_dropped,
                       (unsigned long long)aq.overruns,
                       avg_dt, st.bb_dt_min_us, st.bb_dt_max_us, st.peak_iq, st.noise_pwr);
                printf("rx-live: bursts=%llu locked=%llu beacons=%llu mac=%llu video_au=%u (key=%u)\n",
                       (unsigned long long)st.bursts_detected, (unsigned long long)st.bursts_locked,
                       (unsigned long long)st.beacons_ok, (unsigned long long)st.mac_pkts,
                       ctx.video_aus, ctx.video_keys);
                if (st.rhythm_locked) {
                    printf("rx-live: rhythm LOCKED T_cycle=%.4f us RMS=%.3f us\n",
                           st.cycle_us, st.rms_us);
                }
                s2_dsp_image_report();
                if (stream_f & S2_STREAM_F_DDC) check_last_ddc_block();
                s2_l1c_stat lst;
                if (s2_bridge_l1c_stat(&lst, 2000) == 0) {
                    printf("rx-live: L1C post-stream ipc=%u c44b=%u iq=%u bad=%u rxdfe=%u(cfg=%08x d1c=%08x frc=%u) ap_tx=%u/%u\n",
                           lst.ipc_calls, lst.c44b_calls, lst.iq_frames, lst.bad_banks,
                           lst.rxdfe_calls, lst.rxdfe_cfg0, lst.rxdfe_desc1c, lst.rxdfe_forced,
                           lst.ap_tx_ok, lst.ap_tx_err);
                }
                fflush(stdout);
                if (stream_ok && st.slots_ok > 0u && st.slots_bad == 0u) rc = 0;
                fpvos_rx_destroy(ctx.rx);
            }
            if (ctx.vout) fpvos_video_close(ctx.vout);
            if (ctx.save_fp) fclose(ctx.save_fp);
        }
    }

    free(ap_hook);
    free(l1c_hook);
    free(dsp_bin);
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    (void)s2_radio_stock(1);
    fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
    return rc;
}

static void dump_hex_words(const char *label, uint32_t base, const uint32_t *w, size_t n) {
    printf("%s @ 0x%08x (%zu words):\n", label, base, n);
    for (size_t i = 0; i < n; i += 4u) {
        printf("  +%03zx:", i * 4u);
        for (size_t j = 0; j < 4u && i + j < n; j++) {
            printf(" %08x", w[i + j]);
        }
        putchar('\n');
    }
    fflush(stdout);
}

static int cmd_tx_probe(int argc, char **argv) {
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--channel=", 10)) {
            int v = atoi(argv[i] + 10);
            if (v >= 0 && v < (int)OPEN8030_CHANNEL_COUNT) ch = (uint8_t)v;
        }
    }

    size_t ap_len = 0, l1c_len = 0, dsp_len = 0;
    uint8_t *ap_hook  = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *l1c_hook = load_asset_file("fpvos_l1c_hook.bin", 4096u, &l1c_len);
    uint8_t *dsp_bin  = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    if (!ap_hook || !l1c_hook || !dsp_bin) {
        free(ap_hook); free(l1c_hook); free(dsp_bin);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .l1c_hook           = l1c_hook,
        .l1c_hook_len       = l1c_len,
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
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        s2_rx_stats rst;
        memset(&rst, 0, sizeof rst);
        if (s2_bridge_tune_5g(freq_mhz, 4u, &rst, 5000) == 0) {
            uint32_t w[80];
            printf("tx-probe: tuned CH %u (%u MHz) cur_nf=0x%04x\n", ch, freq_mhz, rst.cur_nf & 0xffffu);
            fflush(stdout);

            /* 0. Stock L1C RFIC register-index tables in DTCM (0x200015c0..0x2000163f via AXI 0x712015c0):
             *    0x200015ea = 5G TX latch regs (FUN_7301b1fe: write 0x7d then 0x7c after 0x20/0x28 = 1),
             *    0x200015fa / 0x20001602 / 0x200015f2 / 0x200015d2 / 0x200015e2 / 0x20001622 / 0x2000162a */
            if (s2_bridge_read_shm(0x712015c0u, w, 128u, 1500) == 0) {
                const uint16_t *h = (const uint16_t *)(const void *)w;
                printf("RFIC_REG_TABLES @ 0x200015c0 (u16):\n");
                for (int r = 0; r < 4; r++) {
                    printf("  %08x:", 0x200015c0u + (unsigned)r * 32u);
                    for (int k = 0; k < 16; k++) printf(" %04x", h[r * 16 + k]);
                    printf("\n");
                }
                const unsigned offs[] = { 0x2au, 0x3au, 0x42u, 0x32u, 0x12u, 0x22u, 0x62u, 0x6au };
                const char *names[] = { "tx_latch(b560)", "b564", "b568", "bd60", "bd64", "bd68", "rx(af64)", "b55c" };
                for (int k = 0; k < 8; k++) {
                    const uint16_t *p = (const uint16_t *)(const void *)((const uint8_t *)w + offs[k]);
                    printf("  %-14s = %04x %04x %04x %04x\n", names[k], p[0], p[1], p[2], p[3]);
                }
                fflush(stdout);
            }

            if (s2_bridge_read_shm(0x731950d0u, w, 64u, 1500) == 0)
                dump_hex_words("G3_LANE_MAP", 0x731950d0u, w, 16u);
            if (s2_bridge_read_shm(0x73002800u + 0x354u + 4u * 0xb8u, w, 184u, 1500) == 0)
                dump_hex_words("RF_NVRAM_B4_RX", 0x73002800u + 0x354u + 4u * 0xb8u, w, 46u);
            if (s2_bridge_read_shm(0x73002800u + 0x914u + 4u * 0x13cu, w, 79u * 4u, 1500) == 0)
                dump_hex_words("RF_NVRAM_B4_TX_REAL", 0x73002800u + 0x914u + 4u * 0x13cu, w, 79u);
            if (s2_bridge_read_shm(0x71200d78u, w, 8u, 1500) == 0) {
                const uint16_t *h = (const uint16_t *)(const void *)w;
                uint32_t rc0 = h[1] & 0x1fu, rc1 = h[2] & 0x1fu;
                uint32_t r0 = rc0 + 0x26u;
                printf("RC_CAL @ 0x20000d7a: rfic0=0x%04x (%u) rfic1=0x%04x (%u) | TX LPF(0x40): m5=0x%02x m6=0x%02x m7=0x%02x m8=0x%02x m9=0x%02x\n",
                       h[1], rc0, h[2], rc1,
                       (unsigned)(((r0 * 0x1e780u) >> 15) + 3u) & 0xffu,
                       (unsigned)(((r0 * 0x0f3c0u) >> 15) + 3u) & 0xffu,
                       (unsigned)(((r0 * 0x0a488u) >> 15) + 3u) & 0xffu,
                       (unsigned)(((r0 * 0x079e0u) >> 15) + 3u) & 0xffu,
                       (unsigned)(((r0 * 0x06180u) >> 15) + 3u) & 0xffu);
                fflush(stdout);
            }
            /* 1. TXDFE global + 5.8 GHz TX lane regs + live CFG/status rings in L1C DTCM */
            const uint32_t txdfe_5g = (uint32_t)TG_S2DSP_TXDFE_5G_MMIO;
            const uint32_t widx_5g  = (uint32_t)TG_S2DSP_TXDFE_5G_WIDX_AXI;
            const uint32_t afe_5g   = (uint32_t)TG_S2DSP_AFE_TX_5G_MMIO;
            if (s2_bridge_read_shm(0x52080000u, w, 128u, 1500) != 0) goto probe_done;
            dump_hex_words("TXDFE_GLB", 0x52080000u, w, 32u);
            if (s2_bridge_read_shm(txdfe_5g, w, 144u, 1500) != 0) goto probe_done;
            uint32_t pre_sts_wptr = w[0x6c / 4];
            dump_hex_words("TXDFE_5G", txdfe_5g, w, 36u);
            /* Scan TXDFE_5G +0x090..+0x4ff for any non-zero DMA/config registers */
            for (uint32_t off = 0x90u; off < 0x500u; off += 0x80u) {
                uint32_t chunk = (0x500u - off > 0x80u) ? 0x80u : (0x500u - off);
                if (s2_bridge_read_shm(txdfe_5g + off, w, chunk, 1500) != 0) break;
                int nz = 0;
                for (uint32_t k = 0u; k < chunk / 4u; k++) if (w[k] != 0u) nz = 1;
                if (nz) {
                    char lbl[32];
                    snprintf(lbl, sizeof lbl, "TXDFE_5G+%03x", off);
                    dump_hex_words(lbl, txdfe_5g + off, w, chunk / 4u);
                }
            }
            if (s2_bridge_read_shm(txdfe_5g + 0x2900u, w, 64u, 1500) == 0)
                dump_hex_words("TXDFE_5G_FIR", txdfe_5g + 0x2900u, w, 16u);
            /* --peek=ADDR:WORDS (repeatable): read-only bridge reads, e.g. RFC GPIO banks 0x5200c810 */
            for (int pi = 2; pi < argc; pi++) {
                unsigned long pa = 0, pn = 0;
                if (strncmp(argv[pi], "--peek=", 7) || sscanf(argv[pi] + 7, "%lx:%lu", &pa, &pn) != 2) continue;
                if (pn == 0u || pn > 64u) pn = 16u;
                uint32_t pw[64];
                char lbl[32];
                snprintf(lbl, sizeof lbl, "PEEK");
                if (s2_bridge_read_shm((uint32_t)pa, pw, pn * 4u, 1500) == 0) dump_hex_words(lbl, (uint32_t)pa, pw, pn);
                else printf("PEEK 0x%08lx: read failed\n", pa);
            }

            uint32_t tx_cfg5g = 0u, tx_sts5g = 0u, rx_cfg0 = 0u;
            uint32_t rfp[32];
            if (s2_bridge_rf_probe(rfp, 1500) == 0) {
                tx_cfg5g = (TG_S2DSP_TXDFE_5G_LANE == 0) ? rfp[13] : rfp[20];
                tx_sts5g = (TG_S2DSP_TXDFE_5G_LANE == 0) ? rfp[15] : rfp[22];
                rx_cfg0  = rfp[26]; /* 0x520410a4 */
                printf("  rings: TX%u cfg=0x%08x(n=%u) sts=0x%08x(n=%u) | RX0 cfg=0x%08x(n=%u)\n",
                       (unsigned)TG_S2DSP_TXDFE_5G_LANE, tx_cfg5g,
                       (TG_S2DSP_TXDFE_5G_LANE == 0) ? rfp[14] : rfp[21],
                       tx_sts5g, (TG_S2DSP_TXDFE_5G_LANE == 0) ? rfp[16] : rfp[23],
                       rx_cfg0, rfp[27]);
                fflush(stdout);
            }
            if (tx_cfg5g >= 0x71200000u && tx_cfg5g < 0x712f0000u) {
                int any_cfg = 0;
                for (uint32_t idx = 0u; idx < 8u; idx++) {
                    if (s2_bridge_read_shm(tx_cfg5g + idx * 144u, w, 144u, 1500) != 0) goto probe_done;
                    int nz = 0;
                    for (uint32_t k = 0u; k < 36u; k++) if (w[k] != 0u) nz = 1;
                    if (nz) {
                        char lbl[32];
                        snprintf(lbl, sizeof lbl, "TXDFE_5G_CFG[%u]", idx);
                        dump_hex_words(lbl, tx_cfg5g + idx * 144u, w, 36u);
                        any_cfg = 1;
                    }
                }
                if (!any_cfg) printf("  TXDFE_5G_CFG[0..7] @ 0x%08x: all zero\n", tx_cfg5g);
                fflush(stdout);
            }
            if (tx_sts5g >= 0x71200000u && tx_sts5g < 0x712f0000u) {
                if (s2_bridge_read_shm(tx_sts5g, w, 144u, 1500) != 0) goto probe_done;
                dump_hex_words("TXDFE_5G_STS[0..2]", tx_sts5g, w, 36u);
            }
            /* Read TXDFE ring write-indices (lanes 0..3 @ 0x7120bd80..8c) and AFE_TX_5G */
            if (s2_bridge_read_shm(0x7120bd80u, w, 32u, 1500) == 0)
                dump_hex_words("TXDFE_WIDX_PRE", 0x7120bd80u, w, 8u);
            if (s2_bridge_read_shm(afe_5g, w, 64u, 1500) == 0)
                dump_hex_words("AFE_TX_5G", afe_5g, w, 16u);

            /* 2. RFC global + GPIO + live L1C 1 kHz RFC hook + benign SPI0 Bank-0 no-op splice test */
            if (s2_bridge_read_shm(0x5200c000u, w, 64u, 1500) != 0) goto probe_done;
            dump_hex_words("RFC_GLB", 0x5200c000u, w, 16u);
            if (s2_bridge_read_shm(0x5200c800u, w, 64u, 1500) != 0) goto probe_done;
            dump_hex_words("RFC_GPIO", 0x5200c800u, w, 16u);

            s2_l1c_stat l1;
            memset(&l1, 0, sizeof l1);
            if (s2_bridge_l1c_stat(&l1, 2000) == 0) {
                printf("L1C RFC pre-splice: ipc=%u c44b=%u rfc_calls=%u idle=%u ok=%u err=%u last_dcnt=%u sample=[%08x %08x %08x %08x %08x]\n",
                       l1.ipc_calls, l1.c44b_calls, l1.rfc_calls, l1.rfc_idle_slots,
                       l1.rfc_splices_ok, l1.rfc_splices_err, l1.rfc_last_dcnt,
                       l1.rfc_sample[0], l1.rfc_sample[1], l1.rfc_sample[2],
                       l1.rfc_sample[3], l1.rfc_sample[4]);
                fflush(stdout);
            }

            /* Execute 100% benign 2-word RFIC SPI0 Bank-0 select no-op (0x0780, 0x7c00; zero TX/PA!) */
            static const uint32_t k_noop_spi[2] = { 0x0780u, 0x7c00u };
            static const uint32_t k_noop_desc[7] = {
                0x383c0028u, 0x00000027u, 0x90000000u, /* SPI0, N=2 (N-2=0), off=0 */
                0x0000000au, 0x10000000u, 0x00000001u, 0x00000001u
            };
            s2_rfc_splice_res sres;
            memset(&sres, 0, sizeof sres);
            if (s2_bridge_rfc_splice(0u, k_noop_spi, 2u, k_noop_desc, 7u, &sres, 2000) == 0) {
                printf("L1C RFC no-op splice PASSED: status=%u exec_bb28=%u:%06u rfc_calls=%u idle=%u ok=%u err=%u\n",
                       sres.status, sres.exec_bb28 >> 20, sres.exec_bb28 & 0xfffffu,
                       sres.rfc_calls, sres.rfc_idle_slots, sres.rfc_splices_ok, sres.rfc_splices_err);
                /* Verify exact subframe-targeted splice (target_sf = (exec_sf + 5) & 0x3ff) */
                uint32_t want_sf = ((sres.exec_bb28 >> 20) + 5u) & 0x3ffu;
                s2_rfc_splice_res tres;
                memset(&tres, 0, sizeof tres);
                if (s2_bridge_rfc_splice(0x80000000u | want_sf, k_noop_spi, 2u, k_noop_desc, 7u, &tres, 2000) == 0) {
                    uint32_t got_sf = (tres.exec_bb28 >> 20) & 0x3ffu;
                    printf("L1C RFC timed-sf splice PASSED: want_sf=%u got_sf=%u (%u:%06u) ok=%u\n",
                           want_sf, got_sf, got_sf, tres.exec_bb28 & 0xfffffu, tres.rfc_splices_ok);

                    /* 3. Digital-only TXDFE 5G DMA playback test (1024 samples @ S2_TX_BUF_BASE=0x73100000, RFIC TX OFF!) */
                    const uint32_t tx_msh = 1u << (18u + (unsigned)TG_S2DSP_TXDFE_5G_LANE);
                    const uint32_t k_txdfe_digital_desc[10] = {
                        0x383c0028u,               /* stock RX header */
                        0x00000027u,
                        0x90000000u,               /* benign 2-word SPI0 Bank-0 no-op (0x0780, 0x7c00) */
                        0x38800001u | tx_msh,      /* TXDFE direction gate TX */
                        0x30010a8cu | tx_msh,      /* TXDFE START TRIGGER, then wait 2700 ticks */
                        0x3880ffffu | tx_msh,      /* 65535 ticks on the TX gate (533 us >> 2-sym burst) */
                        0x300001eau | tx_msh,      /* TXDFE STOP, then wait 490 ticks */
                        0x10000000u,               /* RFC END */
                        0x00000001u,
                        0x00000001u
                    };
                    ar8030_ci16 test_iq[1024];
                    for (int k = 0; k < 1024; k++) {
                        test_iq[k].i = 1000;
                        test_iq[k].q = 1500;
                    }
                    uint32_t tx_desc[AR8030_S2_TXDFE_DESC_WORDS];
                    if (s2_bridge_tx_stage(test_iq, 1024u, 2000) == 0 &&
                        ar8030_s2_build_txdfe_desc(S2_TX_BUF_BASE, 1024u, 0x5au, tx_desc) == 0) {
                        tx_desc[28] |= (1u << 28); /* one-shot self-test: enable status report for tag=0x5a check */
                        uint32_t d_sf = ((tres.exec_bb28 >> 20) + 5u) & 0x3ffu;
                        s2_rfc_splice_res dres;
                        memset(&dres, 0, sizeof dres);
                        if (s2_bridge_rfc_txdfe_splice(0x80000000u | d_sf, k_noop_spi, 2u,
                                                       k_txdfe_digital_desc, 10u, tx_desc, &dres, 2000) == 0) {
                            usleep(20000);
                            uint32_t post_w[36], afe_w[16], sts2[12];
                            memset(post_w, 0, sizeof post_w);
                            memset(afe_w, 0, sizeof afe_w);
                            memset(sts2, 0, sizeof sts2);
                            uint32_t widx_post = 0u;
                            (void)s2_bridge_read_shm(widx_5g, &widx_post, 4u, 1000);
                            (void)s2_bridge_read_shm(txdfe_5g, post_w, 144u, 1000);
                            (void)s2_bridge_read_shm(afe_5g, afe_w, 64u, 1000);
                            if (tx_sts5g >= 0x71200000u && tx_sts5g < 0x712f0000u) {
                                uint32_t idx = (post_w[0x6c/4] > 0u) ? ((post_w[0x6c/4] - 1u) & 7u) : 0u;
                                (void)s2_bridge_read_shm(tx_sts5g + idx * 48u, sts2, 48u, 1000);
                            }
                            int32_t s2 = (int32_t)(sts2[2] << 3) >> 3;
                            int32_t s3 = (int32_t)(sts2[3] << 3) >> 3;
                            if (s2 < 0) s2 = -s2;
                            if (s3 < 0) s3 = -s3;
                            int txdfe_ok = ((post_w[0x70/4] & 0xffu) == 0x5au &&
                                            post_w[0x6c/4] != pre_sts_wptr &&
                                            (post_w[0x3c/4] & 0xffu) == 0x01u &&
                                            post_w[0x44/4] == 0u &&
                                            afe_w[0] == 0u && afe_w[4] == 0u &&
                                            s2 > 0x00100000 && s3 > 0x00100000);
                            printf("TXDFE%u single-slot digital DMA (RF OFF) %s: sf=%u->%u widx=%u sts_wptr=%u->%u tag=0x%02x fsm=0x%08x afe_off=%u sts=[%08x %08x %08x %08x]\n",
                                   (unsigned)TG_S2DSP_TXDFE_5G_LANE,
                                   txdfe_ok ? "PASSED" : "INCOMPLETE",
                                   d_sf, dres.exec_bb28 >> 20, widx_post,
                                   pre_sts_wptr, post_w[0x6c/4], post_w[0x70/4] & 0xffu, post_w[0x3c/4],
                                   (afe_w[0] == 0u && afe_w[4] == 0u) ? 1u : 0u,
                                   sts2[0], sts2[1], sts2[2], sts2[3]);
                        } else {
                            printf("TXDFE%u digital DMA kick FAILED (status=0x%08x)\n",
                                   (unsigned)TG_S2DSP_TXDFE_5G_LANE, dres.status);
                        }
                    }

                    /* Confirm 1 kHz RXDFE keeps ticking cleanly right after both RFC + TXDFE kicks */
                    usleep(10000);
                    s2_l1c_stat l2;
                    if (s2_bridge_l1c_stat(&l2, 2000) == 0 && l2.c44b_calls > l1.c44b_calls) {
                        printf("L1C RFC post-splice RX continuity PASSED: c44b=%u->%u rfc=%u->%u\n",
                               l1.c44b_calls, l2.c44b_calls, l1.rfc_calls, l2.rfc_calls);
                        rc = 0;
                    }
                } else {
                    printf("L1C RFC timed-sf splice FAILED (status=0x%08x)\n", tres.status);
                }
            } else {
                printf("L1C RFC no-op splice FAILED (status=0x%08x)\n", sres.status);
            }
            fflush(stdout);
        }
    }
probe_done:
    free(ap_hook);
    free(l1c_hook);
    free(dsp_bin);
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    (void)s2_radio_stock(1);
    fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
    return rc;
}

static const char *detect_runtime_layouts_dir(const char *run_dir, char *buf, size_t cap) {
    const char *cands[4];
    size_t nc = 0u;
    const char *env_assets = getenv("TG_ASSETS_DIR");
    const char *env_mod    = getenv("TG_MOD_DIR");
    if (env_assets && *env_assets) cands[nc++] = env_assets;
    if (env_mod && *env_mod)       cands[nc++] = env_mod;
    if (run_dir && *run_dir)       cands[nc++] = run_dir;
    cands[nc++] = ".";
    for (size_t i = 0u; i < nc; i++) {
        char probe[384];
        if (snprintf(probe, sizeof probe, "%s/wifi.layout", cands[i]) < (int)sizeof probe &&
            access(probe, R_OK) == 0) {
            snprintf(buf, cap, "%s", cands[i]);
            return buf;
        }
        if (snprintf(probe, sizeof probe, "%s/assets/wifi.layout", cands[i]) < (int)sizeof probe &&
            access(probe, R_OK) == 0) {
            snprintf(buf, cap, "%s/assets", cands[i]);
            return buf;
        }
    }
    return NULL;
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

    char pair_path[320] = { 0 };
    if (run_dir && *run_dir) {
        (void)snprintf(pair_path, sizeof pair_path, "%s/" TG_FPVOS_PAIR_FILE, run_dir);
    }

    uint8_t default_local_id[4] = { 'F', 'P', 'V', 0x03u };
    open8030_dev_fsm fsm;
    open8030_dev_init(&fsm, default_local_id, cfg.channel, 0);
    if (pair_path[0] && open8030_dev_load_pair(&fsm, pair_path) == 0) {
        log_line(log_fp, "fpvos: loaded pairing peer=%02x:%02x:%02x:%02x ch=%u",
                 fsm.peer_id[0], fsm.peer_id[1], fsm.peer_id[2], fsm.peer_id[3], fsm.channel);
    }
    fsm.channel = cfg.channel;

    uint32_t freq_khz = open8030_channel_freq_khz(cfg.channel);
    uint32_t freq_mhz = freq_khz / 1000u;
    uint32_t bw_code = (!strcmp(cfg.bandwidth, "20 MHz")) ? 5u : 4u;
    int mode_2m5 = (!strcmp(cfg.bandwidth, "2.5 MHz") || !strcmp(cfg.link_profile, "Bind"));
    if (mode_2m5) fsm.want_pairing = 1;

    log_line(log_fp,
             "fpvos: starting (ch=%u freq=%u MHz bw=%s mode=%s profile=%s iq_capture=%d fsm=%s)",
             cfg.channel, freq_mhz, cfg.bandwidth, mode_2m5 ? "2.5MHz" : "5MHz",
             cfg.link_profile, cfg.debug_iq_capture, open8030_dev_state_name(fsm.state));
    status_publish(run_dir, "amber", "Starting Sparrow2", "Loading volatile 3-core AP+L1C+DSP", "Starting");

    size_t ap_len = 0, l1c_len = 0, dsp_len = 0;
    uint8_t *ap_hook  = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *l1c_hook = load_asset_file("fpvos_l1c_hook.bin", 4096u, &l1c_len);
    uint8_t *dsp_bin  = load_asset_file("fpvos_dsp_probe.bin", 65536u, &dsp_len);
    if (!ap_hook || !l1c_hook || !dsp_bin) {
        log_line(log_fp, "fpvos: missing AP/L1C/DSP assets");
        status_publish(run_dir, "red", "Missing assets", "fpvos_{ap,l1c,dsp}*.bin missing", "Error");
        free(ap_hook);
        free(l1c_hook);
        free(dsp_bin);
        if (log_fp) fclose(log_fp);
        return 1;
    }

    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .l1c_hook           = l1c_hook,
        .l1c_hook_len       = l1c_len,
        .dsp_payload        = NULL, /* keep stock DSP 0xC44B->0xD00D alive for continuous FIQ1 */
        .dsp_payload_len    = 0u,
        .widen_5g_band      = 1,
    };

    int rc = 1;
    if (s2_radio_load_volatile(&plan, &g_stop) == 0) {
        s2_rx_stats st;
        memset(&st, 0, sizeof st);
        if (s2_bridge_tune_5g(freq_mhz, 0x100u | bw_code, &st, 5000) == 0) {
            log_line(log_fp, "fpvos: tuned CH %u (%u MHz, bw=%u) power=[%u,%u,%u,%u] hb=%u",
                     cfg.channel, freq_mhz, bw_code,
                     st.rx_power[0], st.rx_power[1], st.rx_power[2], st.rx_power[3], st.dsp_heartbeat);

            char layout_dir_buf[320];
            const char *layout_dir = detect_runtime_layouts_dir(run_dir, layout_dir_buf, sizeof layout_dir_buf);
            if (layout_dir) {
                log_line(log_fp, "fpvos: runtime layouts found at %s", layout_dir);
            }

            rx_live_ctx rctx;
            memset(&rctx, 0, sizeof rctx);
            rctx.fsm       = &fsm;
            rctx.log_fp    = log_fp;
            rctx.run_dir   = run_dir;
            rctx.pair_path = pair_path[0] ? pair_path : NULL;
            rctx.channel   = cfg.channel;
            rctx.freq_mhz  = freq_mhz;
            rctx.quiet     = 1;

            if (cfg.debug_iq_capture && run_dir && *run_dir) {
                char cap_path[320];
                if (snprintf(cap_path, sizeof cap_path, "%s/capture.fiq", run_dir) < (int)sizeof cap_path) {
                    rctx.save_fp = fopen(cap_path, "wb");
                    rctx.save_cap_slots = 1000u; /* cap debug capture at 1.0 s (~64 MiB) */
                    if (rctx.save_fp) log_line(log_fp, "fpvos: recording 1s debug FIQ1 to %s", cap_path);
                }
            }

            rctx.vout = fpvos_video_open(FPVOS_CODEC_HEVC, 1920, 1080, 1);
            if (!rctx.vout) {
                log_line(log_fp, "fpvos: VC8000D video_out unavailable, running PHY/telemetry only");
            }

            fpvos_rx_config rcfg;
            memset(&rcfg, 0, sizeof rcfg);
            rcfg.mode_2m5   = mode_2m5;
            rcfg.assets_dir = layout_dir;
            rcfg.on_au      = rx_live_on_au;
            rcfg.on_damage  = rx_live_on_damage;
            rcfg.on_burst   = rx_live_on_burst;
            rcfg.on_beacon  = rx_live_on_beacon;
            rcfg.on_mac     = rx_live_on_mac;
            rcfg.cb_ctx     = &rctx;

            rctx.rx = fpvos_rx_create(&rcfg);
            if (rctx.rx) {
                rx_async_q aq;
                memset(&aq, 0, sizeof aq);
                aq.rctx      = &rctx;
                aq.cap_slots = 512u;
                aq.ring      = malloc((size_t)aq.cap_slots * S2_FIQ_SLOT_BYTES);
                pthread_mutex_init(&aq.mu, NULL);
                pthread_cond_init(&aq.cv, NULL);
                pthread_t thr;
                int thr_ok = (aq.ring != NULL && pthread_create(&thr, NULL, rx_async_worker, &aq) == 0);

                if (thr_ok) {
                    rc = 0;
                    rx_live_publish_status(&rctx, mono_us(), 1);
                    while (!g_stop) {
                        uint32_t got = 0u;
                        int s_rc = s2_bridge_stream_fiq_cb(0xffu, 1000u,
                                                           rx_live_enqueue_slot, &aq, &g_stop,
                                                           &got, 6000);
                        open8030_dev_tick(&fsm, mono_us());
                        rx_live_publish_status(&rctx, mono_us(), 1);
                        if (s_rc != 0 && !g_stop) {
                            log_line(log_fp, "fpvos: FIQ1 stream epoch interrupted (got=%u), retrying...", got);
                            usleep(200000);
                        }
                    }

                    pthread_mutex_lock(&aq.mu);
                    aq.done = 1;
                    pthread_cond_signal(&aq.cv);
                    pthread_mutex_unlock(&aq.mu);
                    pthread_join(thr, NULL);
                }

                pthread_cond_destroy(&aq.cv);
                pthread_mutex_destroy(&aq.mu);
                free(aq.ring);

                fpvos_rx_stats rstat;
                fpvos_rx_get_stats(rctx.rx, &rstat);
                log_line(log_fp,
                         "fpvos: session summary slots=%llu(fresh=%llu drop=%llu ovf=%llu) bursts=%llu/%llu mac=%llu au=%u fsm=%s",
                         (unsigned long long)rstat.slots_ok, (unsigned long long)rstat.slots_fresh,
                         (unsigned long long)rstat.slots_dropped, (unsigned long long)aq.overruns,
                         (unsigned long long)rstat.bursts_locked, (unsigned long long)rstat.bursts_detected,
                         (unsigned long long)rstat.mac_pkts, rctx.video_aus,
                         open8030_dev_state_name(fsm.state));
                rx_live_maybe_save_pair(&rctx);
                fpvos_rx_destroy(rctx.rx);
            }

            if (rctx.vout) fpvos_video_close(rctx.vout);
            if (rctx.save_fp) fclose(rctx.save_fp);
        } else {
            log_line(log_fp, "fpvos: RFIC tune failed for %u MHz", freq_mhz);
            status_publish(run_dir, "red", "Tune failed", "Could not lock Sparrow2 RFIC", "Error");
        }
    } else {
        log_line(log_fp, "fpvos: volatile Sparrow2 load failed");
        status_publish(run_dir, "red", "Load failed", "Sparrow2 volatile staging aborted", "Error");
    }

    free(ap_hook);
    free(l1c_hook);
    free(dsp_bin);
    log_line(log_fp, "fpvos: restoring stock O4 radio");
    status_publish(run_dir, "amber", "Restoring O4", "Resetting Sparrow2 to stock firmware", "Stopping");
    (void)s2_radio_stock(1);
    status_publish(run_dir, "amber", "Off", "Open Mods > fpvOS to start", "Off");
    if (log_fp) fclose(log_fp);
    return rc;
}

const char *fpvos_run_root(void) {
    const char *r = getenv("TG_RUN_ROOT");
    return r && *r ? r : TG_PATH_RUN;
}

/* Bench: a made-up OSD in DJI's overlay for a while, without radio or picture. */
static int cmd_osd_test(int argc, char **argv) {
    const int seconds = argc > 2 ? atoi(argv[2]) : 20;
    fpvos_osd_link l;
    if (fpvos_osd_link_open(&l, fpvos_run_root()) != 0) return 1;
    int taken = 0;
    for (int t = 0; t < seconds * 10 && !g_stop; t++) {
        ar8030_osd_screen s;
        char line[AR8030_OSD_COLS + 1];
        memset(&s, 0, sizeof s);
        memset(s.cell[0], '-', sizeof s.cell[0]);
        memset(s.cell[AR8030_OSD_ROWS - 1], '-', sizeof s.cell[0]);
        int n = snprintf(line, sizeof line, "FPVOS OSD TEST %d.%d", t / 10, t % 10);
        memcpy(&s.cell[4][15], line, (size_t)n);
        for (int c = 0x20; c < 0x100; c++) s.cell[7 + (c - 0x20) / 32][10 + c % 32] = (uint8_t)c; /* the font */
        fpvos_osd_link_screen(&l, &s);
        if (t % 10 == 0) taken = fpvos_osd_link_tick(&l, 1000 + 100 * (t / 10), 100 - 5 * (t / 10 % 21));
        usleep(100000);
    }
    fpvos_osd_link_close(&l);
    printf("osd-test: %s\n", taken ? "the preload took the screens" : "no preload listening");
    return taken ? 0 : 1;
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
    if (!strcmp(cmd, "lock")) return cmd_lock(argc, argv);
    if (!strcmp(cmd, "bind")) return cmd_bind(argc, argv);
    if (!strcmp(cmd, "rx-live")) return cmd_rx_live(argc, argv);
    if (!strcmp(cmd, "tx-probe")) return cmd_tx_probe(argc, argv);
    if (!strcmp(cmd, "decode-iq")) return cmd_decode_iq(argc, argv);
    if (!strcmp(cmd, "decode-fiq")) return cmd_decode_fiq(argc, argv);
    if (!strcmp(cmd, "shm-probe")) return cmd_shm_probe(argc, argv);
    if (!strcmp(cmd, "tx-cal")) return cmd_tx_cal(argc, argv);
    if (!strcmp(cmd, "join")) return cmd_join(argc, argv);
    if (!strcmp(cmd, "osd-test")) return cmd_osd_test(argc, argv);
    if (!strcmp(cmd, "reply-iq")) return cmd_reply_iq(argc, argv);
    if (!strcmp(cmd, "stock")) return s2_radio_stock(1) == 0 ? 0 : 1;
    if (!strcmp(cmd, "status")) {
        fpvos_config cfg;
        config_load(cfg_path, &cfg);
        printf("channel=%u freq_khz=%u bandwidth=%s link_profile=%s debug_iq_capture=%d\n",
               cfg.channel, open8030_channel_freq_khz(cfg.channel),
               cfg.bandwidth, cfg.link_profile, cfg.debug_iq_capture);
        return 0;
    }

    fprintf(stderr, "usage: fpvos_view [serve|replay <file>|probe-dsp|scan|lock|bind|rx-live|decode-iq <file>|decode-fiq <file>|shm-probe|tx-cal|join|osd-test|reply-iq|stock|status|self-test]\n");
    return 2;
}
