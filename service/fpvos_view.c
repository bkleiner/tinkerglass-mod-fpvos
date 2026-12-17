/*
 * fpvos_view.c — Goggles 3 host service for fpvOS on the Sparrow2 (C5) DSP.
 *
 * Responsibilities (staged bring-up; see docs/architecture.md):
 *   1. Read config/<mod>.conf and publish live status in $TG_RUN_DIR/status.
 *   2. Own the Sparrow2 radio lifecycle while active (volatile RAM load of
 *      DSP/M7 payload; restore stock O4 firmware on exit/signal).
 *   3. Run Open8030 MAC/link state machine and feed decoded video/OSD to
 *      VC8000D + core.display.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <errno.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "ar8030_osd.h"
#include "ar8030_phy.h"
#include "ar8030_stream.h"
#include "open8030_mac.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
#include "tg_status.h"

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

    uint8_t cmd_buf[32], w_arg = 4;
    if (ar8030_build_air_cmd(1, AR8030_CMD_WIDTH, &w_arg, 1, cmd_buf, sizeof cmd_buf) != 13) {
        fprintf(stderr, "fpvos_view: air command build failed\n");
        return 1;
    }

    printf("fpvos_view: self-test OK (MAC + WiMAX LDPC + air-cmd verified, DSP base 0x%08x)\n",
           (unsigned)TG_S2DSP_RECORD_CHAIN_BASE);
    return 0;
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
    log_line(log_fp,
             "fpvos: starting (ch=%u freq=%u kHz bw=%s profile=%s iq_capture=%d)",
             cfg.channel, freq_khz, cfg.bandwidth, cfg.link_profile, cfg.debug_iq_capture);
    log_line(log_fp,
             "fpvos: S2 DSP loader not yet attached (record_chain=0x%08x stub=0x%08x ring=0x%08x)",
             (unsigned)TG_S2DSP_RECORD_CHAIN_BASE,
             (unsigned)TG_S2DSP_BOOT_STUB_BASE,
             (unsigned)TG_S2DSP_SHARERAM_RING_BASE);

    char val[64], det[96];
    snprintf(val, sizeof val, "DSP bring-up (CH %u)", cfg.channel);
    snprintf(det, sizeof det, "%u MHz %s - S2 DSP image pending", freq_khz / 1000u, cfg.bandwidth);
    status_publish(run_dir, "amber", val, det, "Bring-up");

    /* Keep stock O4 radio untouched until the volatile S2 DSP loader lands. */
    if (log_fp) fclose(log_fp);
    return 0;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    const char *run_dir = getenv("TG_RUN_DIR");
    const char *cfg_path = getenv("TG_CONFIG_FILE");
    const char *cmd = (argc > 1) ? argv[1] : "serve";

    if (!strcmp(cmd, "self-test")) return cmd_self_test();
    if (!strcmp(cmd, "serve")) return cmd_serve(run_dir, cfg_path);
    if (!strcmp(cmd, "status")) {
        fpvos_config cfg;
        config_load(cfg_path, &cfg);
        printf("channel=%u freq_khz=%u bandwidth=%s link_profile=%s debug_iq_capture=%d\n",
               cfg.channel, open8030_channel_freq_khz(cfg.channel),
               cfg.bandwidth, cfg.link_profile, cfg.debug_iq_capture);
        return 0;
    }

    fprintf(stderr, "usage: fpvos_view [serve|status|self-test]\n");
    return 2;
}
