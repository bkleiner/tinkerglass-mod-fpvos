/*
 * fpvos_view.c — Goggles 3 host service & bench CLI for fpvOS on Sparrow2 DSP.
 *
 * Subcommands:
 *   serve       Start fpvOS receiver session (reads $TG_CONFIG_FILE, updates $TG_RUN_DIR/status)
 *   replay FILE Bench-test VC8000D H.265 decode + VIDEO0 scanout with an Annex-B .h265 or
 *               fpvOS 0x80-framed record file (--width=W --height=H --fps=N --raw-hevc)
 *   stock       Restore DJI's stock O4 radio firmware (resets Sparrow2 + restarts dji_sdrs_agent)
 *   join        Link to a paired air unit: uplink replies, live video, OSD (fpvos_join.c)
 *   reply-iq    Build the reply IQ files for join
 *   tx-cal      Measure the transmit timing (fpvos_cmd_txcal.c)
 *   osd-test    Made-up OSD in DJI's overlay, without the radio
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

    fprintf(stderr, "usage: fpvos_view [serve|replay <file>|tx-cal|join|osd-test|reply-iq|stock|status|self-test]\n");
    return 2;
}
