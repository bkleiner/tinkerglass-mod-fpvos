/*
 * fpvos_cmd_probe.c — fpvos_view shm-probe: map which Sparrow2 SHARERAM pages stock firmware
 * writes while our bind-mode receive setup (AP + L1C hooks, stock DSP, Band-4 widen, FIQ1
 * stream) runs. Strictly receive-only: no TXDFE, no RFC programs.
 *
 * Two methods, both at 4 KiB page granularity:
 *   - pattern: pages we may write through the bridge (TX staging window 0x732e0000..0x732f67ff
 *     via CMD_TX_STAGE, a plain memcpy; work page 0x733a4000..0x733a7fff via CMD_WRITE_SHM) are
 *     filled with an address-tagged pattern and checked after streaming / idling;
 *   - diff: every candidate page is snapshotted before streaming, after streaming and after an
 *     idle period; any change means something wrote it.
 * Positive controls: stock RX pool 0x73200000..0x7327ffff and our FIQ1 ring 0x73280000..0x732bffff.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_view_internal.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"
#include "open8030_mac.h"

#define PG 4096u

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

typedef struct {
    uint32_t    lo, hi; /* [lo, hi) */
    const char *name;
} probe_range;

static const probe_range k_ranges[] = {
    {0x731d8000u, 0x73200000u, "dump-area low (TXDFE window)"},
    {0x73200000u, 0x73280000u, "stock RX pool (control)"},
    {0x73280000u, 0x732c0000u, "our FIQ1 ring (control)"},
    {0x732c0000u, 0x732e0000u, "our AP bounce pool"},
    {0x732e0000u, 0x73300000u, "TX buf + 0x732f7300 region"},
    {0x733a4000u, 0x733c0000u, "work page + tail"},
};
#define N_RANGES (sizeof k_ranges / sizeof k_ranges[0])

#define TXS_LO   0x732e0000u
#define TXS_HI   (0x732e0000u + S2_TX_MAX_SAMPLES * 4u) /* 0x732f6800 */
#define WORK_LO  0x733a4000u
#define WORK_HI  0x733a8000u

static uint32_t pat_word(uint32_t addr, uint32_t round) {
    return (addr * 0x9e3779b1u) ^ (0xa5c30000u | round);
}

static int g_fill_tx_p = 1, g_fill_work_p = 1;
static int pattern_page(uint32_t a) {
    return (g_fill_tx_p && a >= TXS_LO && a < TXS_HI) || (g_fill_work_p && a >= WORK_LO && a < WORK_HI);
}

static size_t total_pages(void) {
    size_t n = 0;
    for (size_t r = 0; r < N_RANGES; r++) n += (k_ranges[r].hi - k_ranges[r].lo) / PG;
    return n;
}

/* Snapshot all candidate pages into buf (total_pages * PG). */
static int snapshot(uint8_t *buf) {
    size_t i = 0;
    for (size_t r = 0; r < N_RANGES; r++) {
        for (uint32_t a = k_ranges[r].lo; a < k_ranges[r].hi; a += PG, i++) {
            if (s2_bridge_read_shm(a, buf + i * PG, PG, 2000) != 0) {
                fprintf(stderr, "shm-probe: read 0x%08x failed\n", a);
                return -1;
            }
            if (g_stop) return -1;
        }
    }
    return 0;
}

static int g_fill_tx = 1, g_fill_work = 1;

static int fill_patterns(uint32_t round) {
    if (g_fill_tx) {
        uint32_t *tmp = malloc(S2_TX_MAX_SAMPLES * 4u);
        if (!tmp) return -1;
        for (uint32_t i = 0; i < S2_TX_MAX_SAMPLES; i++) tmp[i] = pat_word(TXS_LO + i * 4u, round);
        int rc = s2_bridge_tx_stage(tmp, S2_TX_MAX_SAMPLES, 4000);
        free(tmp);
        if (rc != 0) {
            fprintf(stderr, "shm-probe: TX staging pattern write failed\n");
            return -1;
        }
    }
    uint32_t pg[PG / 4u];
    for (uint32_t a = WORK_LO; g_fill_work && a < WORK_HI; a += PG) {
        for (uint32_t i = 0; i < PG / 4u; i++) pg[i] = pat_word(a + i * 4u, round);
        if (s2_bridge_write_shm(a, pg, PG, 2000) != 0) {
            fprintf(stderr, "shm-probe: work page write 0x%08x failed\n", a);
            return -1;
        }
    }
    return 0;
}

/* Per-page verdict accumulators. */
typedef struct {
    uint32_t changed_stream; /* rounds in which the page changed across streaming */
    uint32_t changed_idle;   /* rounds in which it changed across idle */
    uint32_t pat_broken;     /* rounds in which the pattern was overwritten */
    int32_t  first_off;      /* first differing byte offset seen (or -1) */
} page_stat;

static int first_diff(const uint8_t *a, const uint8_t *b) {
    for (uint32_t i = 0; i < PG; i += 4)
        if (memcmp(a + i, b + i, 4) != 0) return (int)i;
    return -1;
}

static int pattern_diff(uint32_t addr, const uint8_t *pg, uint32_t round) {
    const uint32_t *w = (const uint32_t *)pg;
    for (uint32_t i = 0; i < PG / 4u; i++)
        if (w[i] != pat_word(addr + i * 4u, round)) return (int)(i * 4u);
    return -1;
}

/* Content summary per 16 KiB block: share of zero words and of the block's most common word. */
static void content_summary(const uint8_t *snap) {
    size_t i = 0;
    printf("\n== content (before streaming) ==\n");
    for (size_t r = 0; r < N_RANGES; r++) {
        for (uint32_t a = k_ranges[r].lo; a < k_ranges[r].hi; a += 4u * PG, i += 4) {
            const uint32_t *w = (const uint32_t *)(snap + i * PG);
            size_t n = 4u * PG / 4u, zeros = 0, same = 0;
            for (size_t k = 0; k < n; k++) {
                zeros += w[k] == 0u;
                same += w[k] == w[0];
            }
            printf("  0x%08x  zero %3zu%%  ==w0(0x%08x) %3zu%%\n", a, zeros * 100u / n, w[0], same * 100u / n);
        }
    }
}

static void report(const page_stat *st, uint32_t rounds) {
    size_t i = 0;
    for (size_t r = 0; r < N_RANGES; r++) {
        printf("\n== %s 0x%08x..0x%08x ==\n", k_ranges[r].name, k_ranges[r].lo, k_ranges[r].hi - 1u);
        /* run-length summary: consecutive pages with the same verdict */
        uint32_t run_lo = k_ranges[r].lo;
        char prev[64] = "";
        for (uint32_t a = k_ranges[r].lo; a <= k_ranges[r].hi; a += PG, i++) {
            char cur[64] = "";
            if (a < k_ranges[r].hi) {
                const page_stat *p = &st[i];
                int written = p->changed_stream || p->changed_idle || p->pat_broken;
                snprintf(cur, sizeof cur, "%s%s s%u/i%u%s", written ? "WRITTEN" : "quiet",
                         pattern_page(a) ? " [pattern]" : "", p->changed_stream, p->changed_idle,
                         pattern_page(a) ? (p->pat_broken ? " pat-broken" : " pat-ok") : "");
            }
            if (a != k_ranges[r].lo && (a == k_ranges[r].hi || strcmp(cur, prev) != 0)) {
                printf("  0x%08x..0x%08x  %s (of %u rounds)\n", run_lo, a - 1u, prev, rounds);
                run_lo = a;
            }
            if (a == k_ranges[r].lo) run_lo = a;
            snprintf(prev, sizeof prev, "%s", cur);
        }
        i--; /* the loop ran one extra step for the sentinel */
    }
    /* first offsets of written pattern pages, for the boundary */
    i = 0;
    for (size_t r = 0; r < N_RANGES; r++)
        for (uint32_t a = k_ranges[r].lo; a < k_ranges[r].hi; a += PG, i++)
            if (st[i].first_off >= 0 && (st[i].pat_broken || st[i].changed_stream || st[i].changed_idle) &&
                (a & 0xffff0000u) != 0x73200000u && (a < 0x73280000u || a >= 0x732c0000u))
                printf("  first change in page 0x%08x at +0x%03x (addr 0x%08x)\n", a, (unsigned)st[i].first_off,
                       a + (uint32_t)st[i].first_off);
}

static int count_slot(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx) {
    (void)slot;
    (void)ctx;
    return 0;
}

int cmd_shm_probe(int argc, char **argv) {
    uint32_t rounds = 3u, stream_ms = 2500u, idle_ms = 2000u;
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--rounds=", 9)) rounds = (uint32_t)atoi(argv[i] + 9);
        else if (!strncmp(argv[i], "--stream-ms=", 12)) stream_ms = (uint32_t)atoi(argv[i] + 12);
        else if (!strncmp(argv[i], "--idle-ms=", 10)) idle_ms = (uint32_t)atoi(argv[i] + 10);
        else if (!strncmp(argv[i], "--channel=", 10)) ch = (uint8_t)atoi(argv[i] + 10);
        else if (!strcmp(argv[i], "--no-fill")) g_fill_tx = g_fill_work = 0;
        else if (!strcmp(argv[i], "--fill-tx")) { g_fill_tx = 1; g_fill_work = 0; }
        else if (!strcmp(argv[i], "--fill-work")) { g_fill_tx = 0; g_fill_work = 1; }
    }
    g_fill_tx_p = g_fill_tx;
    g_fill_work_p = g_fill_work;
    if (rounds < 1u) rounds = 1u;
    if (stream_ms > S2_FIQ_MAX_FRAMES) stream_ms = S2_FIQ_MAX_FRAMES;

    size_t np = total_pages();
    uint8_t *s0 = malloc(np * PG), *s1 = malloc(np * PG), *s2 = malloc(np * PG);
    page_stat *st = calloc(np, sizeof *st);
    size_t ap_len = 0, l1c_len = 0;
    uint8_t *ap_hook = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *l1c_hook = load_asset_file("fpvos_l1c_hook.bin", 4096u, &l1c_len);
    if (!s0 || !s1 || !s2 || !st || !ap_hook || !l1c_hook) {
        free(s0); free(s1); free(s2); free(st); free(ap_hook); free(l1c_hook);
        fprintf(stderr, "shm-probe: out of memory or hook assets missing\n");
        return 1;
    }
    for (size_t i = 0; i < np; i++) st[i].first_off = -1;

    s2_load_plan plan = {
        .ap_hook         = ap_hook,
        .ap_hook_len     = ap_len,
        .l1c_hook        = l1c_hook,
        .l1c_hook_len    = l1c_len,
        .dsp_payload     = NULL,
        .dsp_payload_len = 0u,
        .widen_5g_band   = 1,
    };
    int rc = 1;
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    if (s2_radio_load_volatile(&plan, (const volatile int *)&g_stop) == 0) {
        s2_rx_stats rx;
        memset(&rx, 0, sizeof rx);
        if (s2_bridge_tune_5g(freq_mhz, 0x104u, &rx, 5000) == 0) {
            printf("shm-probe: CH %u (%u MHz), %zu pages, %u rounds (stream %u ms, idle %u ms)\n",
                   ch, freq_mhz, np, rounds, stream_ms, idle_ms);
            fflush(stdout);
            rc = 0;
            for (uint32_t r = 0; r < rounds && rc == 0 && !g_stop; r++) {
                double t0 = now_s();
                if (fill_patterns(r) != 0) { rc = 1; break; }
                double t1 = now_s();
                if (snapshot(s0) != 0) { rc = 1; break; }
                fprintf(stderr, "shm-probe: round %u fill %.2f s, snapshot %.2f s\n", r, t1 - t0, now_s() - t1);
                uint32_t got = 0, left = stream_ms;
                while (left > 0u && !g_stop) {
                    uint32_t n = left > 1000u ? 1000u : left, g = 0;
                    if (s2_bridge_stream_fiq_cb(0xffu, n, count_slot, NULL, (const volatile int *)&g_stop,
                                                &g, (int)(n * 3u + 3000u)) != 0) {
                        fprintf(stderr, "shm-probe: FIQ1 stream failed (round %u, got %u/%u)\n", r, g, n);
                        got += g;
                        break;
                    }
                    got += g;
                    left -= n;
                }
                fprintf(stderr, "shm-probe: round %u streamed %u frames\n", r, got);
                if (snapshot(s1) != 0) { rc = 1; break; }
                usleep(idle_ms * 1000u);
                if (snapshot(s2) != 0) { rc = 1; break; }
                size_t i = 0, w_stream = 0, w_idle = 0;
                for (size_t k = 0; k < N_RANGES; k++) {
                    for (uint32_t a = k_ranges[k].lo; a < k_ranges[k].hi; a += PG, i++) {
                        int d1 = first_diff(s0 + i * PG, s1 + i * PG);
                        int d2 = first_diff(s1 + i * PG, s2 + i * PG);
                        int dp = -1;
                        if (pattern_page(a)) {
                            dp = pattern_diff(a, s2 + i * PG, r);
                            int dp0 = pattern_diff(a, s0 + i * PG, r);
                            if (dp0 >= 0 && (dp < 0 || dp0 < dp)) dp = dp0;
                        }
                        if (d1 >= 0) { st[i].changed_stream++; w_stream++; }
                        if (d2 >= 0) { st[i].changed_idle++; w_idle++; }
                        if (dp >= 0) st[i].pat_broken++;
                        int f = d1 >= 0 ? d1 : d2 >= 0 ? d2 : dp;
                        if (f >= 0 && (st[i].first_off < 0 || f < st[i].first_off)) st[i].first_off = f;
                    }
                }
                printf("shm-probe: round %u: FIQ1 %u/%u frames, %zu pages changed while streaming, %zu while idle\n",
                       r, got, stream_ms, w_stream, w_idle);
                fflush(stdout);
            }
            if (rc == 0) {
                report(st, rounds);
                content_summary(s0);
            }
        } else {
            fprintf(stderr, "shm-probe: tune to %u MHz failed\n", freq_mhz);
        }
    }
    free(s0); free(s1); free(s2); free(st); free(ap_hook); free(l1c_hook);
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    (void)s2_radio_stock(1);
    fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
    return rc;
}
