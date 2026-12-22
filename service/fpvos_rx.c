/*
 * fpvos_rx.c — Continuous 1 kHz FIQ1 streaming receiver & AR8030 burst decoder.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_rx.h"
#include "ar8030_fastmath.h"
#include "open8030_dev.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef __linux__
#include <sys/resource.h>
#endif
#include <string.h>
#include <time.h>

#define FIQ_SAMPLES_PER_SLOT  (S2_FIQ_PAYLOAD_BYTES / 4u) /* 15,360 samples = 1.000 ms */
#define FIQ_SUBBLK_SAMPLES    1536u                       /* 100 us @ 15.36 MS/s */
#define FIQ_SUBBLKS_PER_SLOT  10u
#define FIQ_MAX_BURST_SAMPLES (122880u)                   /* 8.000 ms max window */
#define FIQ_PI                3.14159265358979323846

#define AR8030_PORT_VIDEO     0x03u
#define AR8030_PORT_OSD       0x04u

#define FPVOS_WIDE_RATE_COUNT 3u     /* wifi3.layout, wifi5.layout, wifi6.layout */
#define FPVOS_BAD_TONE_LIMIT  40     /* max doubtful/mismatched tones per 5 MHz block */
#define FPVOS_RECENT_CAP      64u    /* recent block ring for duplicate/resend skip */
#define FPVOS_LDPC_LEARN_BLKS 24u    /* blocks per half before LDPC syndrome target is trusted */
#define FPVOS_LDPC_KEPT       12     /* votes a kept target starts with: soon outvoted if it is wrong */
#define FPVOS_LDPC_HOPELESS   230    /* failing checks above which a codeword is pure noise */

/* Once the rhythm is locked, bursts are cut out where they are due instead of by their energy: while we
 * transmit, the receiver never goes quiet between the air unit's burst and our own, louder one. */
#define FPVOS_GATE_LEAD_US    40.0   /* window start ahead of the expected onset */
#define FPVOS_GATE_WINDOW_US  2900u  /* 2803 us burst + lead + tail */
#define GRID_SLOT             122880 /* ticks in a slot */
#define GATE_TICKS            ((int64_t)FPVOS_GATE_WINDOW_US * GRID_SLOT / 1000)
#define FPVOS_GATE_SYNC       64     /* timing search, +/- samples at 5.6 MS/s (11 us) */
#define FPVOS_GATE_MISSES     12u    /* consecutive misses that hand back to the energy detector */
#define FPVOS_UNSEEN_MAX      64u
#define FPVOS_BASE_CODED      (12 * AR8030_WIDE_DATA_TONES) /* code bits in a base-rate block: 2 words */
#define FPVOS_BURST_SYMS      32
#define FPVOS_JOBS            6u     /* bursts in flight (one filling, the rest being demodulated) */
#define FPVOS_MAX_WORKERS     3
#define FPVOS_RAW_RUN         200u   /* raw slots in a row after which the DSP is taken to be gone */

static const int k_wide_mcs[FPVOS_WIDE_RATE_COUNT] = { 3, 5, 6 };
/* Error correction: the faster rates in the same order, then the base rate */
enum { FPVOS_LDPC_BASE = FPVOS_WIDE_RATE_COUNT, FPVOS_LDPC_SETS };
static const int k_ldpc_mcs[FPVOS_LDPC_SETS] = { 3, 5, 6, 0 };
static const ar8030_ldpc_rate k_ldpc_code[FPVOS_LDPC_SETS] = { AR8030_LDPC_R12, AR8030_LDPC_R34, AR8030_LDPC_R12, AR8030_LDPC_R12 };

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static int shift_tone_idx(uint16_t idx, int shift) {
    int t = ar8030_tone_5m((int)idx) + shift;
    if (t == 0 || t < -216 || t > 216) return -1;
    return (t < 0) ? (t + 216) : (t + 215);
}

typedef struct {
    int8_t  *votes;   /* [2 * ldpc_block_checks()], clamped [-48..+48]; under ldpc_mu */
    uint32_t seen[2]; /* blocks observed per half */
} fpvos_ldpc_state;

/* Code bits that are not received (not in the map) leave their checks without a fixed result. The sum of such a check and
 * one or more reference checks with the same bits has one: refs[at[k]..at[k + 1]) are those of check k (all words). The
 * reference checks' own targets are 0, which only decides what value a missing bit is given. */
typedef struct {
    uint16_t *refs;
    uint32_t *at;
} fpvos_ldpc_refs;

/* One burst on its way through the demodulator: its samples, scratch and result. The demodulation
 * (burst_demod) touches nothing else that changes, so bursts can be demodulated in parallel;
 * everything with a memory (rhythm, code targets, the video stream) follows in burst_finish, in order. */
typedef struct {
    /* in */
    ar8030_ci16 *iq;
    size_t       n_in;
    int          gated;
    int64_t      tick;      /* of the first sample */
    int          resampled; /* iq is at 5.6 MS/s already (ar8030_slot_ddc), not yet turned */
    int          rot0;      /* the first sample's turn */
    uint32_t     seq;
    double       nco_hz;
    int          kcfo;      /* integer carrier offset to try first */
    int          try_alt;   /* may probe the alternative down-converter offset */

    /* scratch */
    ar8030_ddc   ddc;
    size_t       cf_cap;
    ar8030_cf   *cf_buf;
    double      *pw_buf;
    double      *cp_sum;    /* [3 * cf_cap] prefix correlation and energy by start */
    ar8030_cf   *bins;      /* [FPVOS_BURST_SYMS * 512] */
    ar8030_cf   *S_tmp, *S_best, *S_eq, *Y_eq, *Y_l1;

    /* out */
    int          detected, locked, used_alt;
    int          avail, dsoff, best_o, full;
    float        eps, pcoh;
    double       cp_coh;
    int          kind;      /* JOB_* */
    int          turned;    /* base rate: the two copies' relation is inverted */
    size_t       rate;      /* faster rate: index into wide[] */
    int          bad[2];
    uint8_t     *bb[2];     /* hard bits */
    int8_t      *ss[2];     /* soft bits */
    uint8_t     *sums[2];   /* faster rate: checks as received, per code word */
    uint8_t     *target;    /* scratch: what they should be */
    int          broken[2]; /* code words left wrong; -1: not known */
    uint8_t      code[2][2 * AR8030_LDPC_N]; /* base rate: the corrected code words, a byte a bit */
    ar8030_cf   *Z_l1, *all_l1;

    int          done;
} burst_job;

enum { JOB_NONE = 0, JOB_BASE, JOB_WIDE, JOB_PARTIAL };

struct fpvos_rx {
    fpvos_rx_config       cfg;
    fpvos_rx_stats        stats;

    /* Baseband DSP tables & resampler */
    double                nco_hz;
    double                fs_out;
    int                   nco_fallback_tried;
    uint16_t              u_pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t                u_signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int                   last_kcfo; /* integer carrier offset of the last locked burst (tones) */

    /* Optional external layouts (loaded if assets_dir provided) */
    ar8030_base_layout    l1;
    int                   l1_ok;
    float                 l1_ref_median;
    ar8030_wide_layout    wide[FPVOS_WIDE_RATE_COUNT];
    int                   wide_ok[FPVOS_WIDE_RATE_COUNT];
    ar8030_ldpc_map       ldpc_map[FPVOS_LDPC_SETS];
    int                   ldpc_ok[FPVOS_LDPC_SETS];
    fpvos_ldpc_state      ldpc_st[FPVOS_LDPC_SETS];
    fpvos_ldpc_refs       ldpc_refs[FPVOS_LDPC_SETS];

    /* Base rate: where in its half of the burst (symbol * AR8030_TONES_5M + tone) each of the 4608 code bits is, by data
     * tone, and whether the tone's second copy of it is inverted (-1), not (1) or not known (0). The base rate is received
     * one carrier off the faster ones: two of their data tones a symbol are out of its sight. */
    uint16_t              base_at[2][FPVOS_BASE_CODED];
    int8_t                base_copy[2][FPVOS_BASE_CODED];
    int8_t                unseen_votes[2][FPVOS_UNSEEN_MAX]; /* l1.unsent: is the code word's bit inverted in the payload? */

    /* Recent delivered payloads (duplicate telemetry / resent video filter) */
    uint8_t              *recent_data; /* [FPVOS_RECENT_CAP * AR8030_WIDE_MAX_PAYLOAD] */
    size_t                recent_len[FPVOS_RECENT_CAP];
    size_t                recent_head;
    size_t                recent_count;

    /* Protocol & stream state */
    ar8030_rhythm_tracker rhythm;
    ar8030_video_stream   vstream;
    int                   vstream_ok;
    ar8030_osd_parser     osd;

    /* Slot timeline tracking */
    int                   have_seq;
    uint32_t              last_seq;
    uint32_t              last_bb28;
    int64_t               last_tick122;
    int64_t               last_host_ns;  /* CLOCK_MONOTONIC when the last valid slot arrived */

    /* Slot grid: the samples run on the timer's own clock, one slot per 122,880 ticks, but each stamp is
     * late by the interrupt's latency. Bursts are timed on the grid, not on the stamps. */
    int                   grid_ok;
    int64_t               grid_tick;  /* first sample of the last slot on the grid */
    int                   grid_off;   /* consecutive slots off the grid */

    /* Per-bank freshness fingerprint (detects frozen RXDFE DMA banks) */
    uint32_t              bank_addr[8];
    uint8_t               bank_sig[8][32];
    int                   bank_cnt;

    /* Samples come at 15.36 MS/s, or resampled to 5.6 by our DSP image (S2_FIQ_DDC_BYTES). Once they do, a raw slot
     * in between is resampled here. */
    int                   resampled;
    unsigned              raw_run;      /* raw slots in a row since */
    size_t                per_slot, per_sub; /* samples in 1 ms and in 100 us */
    ar8030_slot_ddc       sddc;
    ar8030_ci16           ordered[AR8030_SLOT_OUT], packed[AR8030_SLOT_OUT];
    ar8030_ci16           raw_hist[AR8030_SLOT_HIST + AR8030_SLOT_IN];

    /* Scratch copy of one 1.000 ms slot after optional DC removal */
    ar8030_ci16           slot_iq[FIQ_SAMPLES_PER_SLOT];

    /* Burst accumulator (100 us sub-blocks across 1 ms FIQ1 boundaries) */
    int                   in_burst;
    int                   quiet_blks;
    int                   noise_init;
    double                noise_pwr;
    int                   have_preroll;
    int64_t               preroll_tick122;
    ar8030_ci16           preroll[FIQ_SUBBLK_SAMPLES];

    size_t                burst_len;
    int64_t               burst_tick122;
    uint32_t              burst_seq;

    /* Timing gate (see FPVOS_GATE_*) */
    int                   gate_on;
    int                   gate_open;    /* a window is being filled */
    int64_t               gate_tick;    /* its first sample's tick */
    size_t                gate_filled;  /* samples received into it */
    int64_t               gate_next;    /* no window starts before this tick */
    unsigned              gate_miss;

    /* Bursts, oldest at job_tail; cur is being filled (jobs[job_head]) */
    burst_job             jobs[FPVOS_JOBS];
    burst_job            *cur;
    unsigned              job_head, job_tail;

    int                   n_workers;
    pthread_t             workers[FPVOS_MAX_WORKERS];
    pthread_mutex_t       job_mu;
    pthread_cond_t        job_cv;   /* work queued, or quitting */
    pthread_cond_t        done_cv;  /* a job finished */
    unsigned              job_next; /* next one to hand to a worker */
    int                   job_quit;
    pthread_mutex_t       ldpc_mu;  /* ldpc_st: read by the workers, updated in burst_finish */
};

static void recent_remember(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->recent_data || len == 0u || len > AR8030_WIDE_MAX_PAYLOAD) return;
    size_t slot = rx->recent_head;
    memcpy(rx->recent_data + slot * AR8030_WIDE_MAX_PAYLOAD, data, len);
    rx->recent_len[slot] = len;
    rx->recent_head = (slot + 1u) % FPVOS_RECENT_CAP;
    if (rx->recent_count < FPVOS_RECENT_CAP) rx->recent_count++;
}

static int recent_seen_exact(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->recent_data) return 0;
    for (size_t i = 0u; i < rx->recent_count; i++) {
        if (rx->recent_len[i] == len &&
            memcmp(rx->recent_data + i * AR8030_WIDE_MAX_PAYLOAD, data, len) == 0) {
            return 1;
        }
    }
    recent_remember(rx, data, len);
    return 0;
}

/* Fuzzy duplicate check for video blocks: a resent block may differ in a few uncorrected
 * bits, whereas two distinct H.265 blocks differ nearly everywhere (threshold: <= 1/16 bytes). */
static int recent_seen_resent(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->recent_data) return 0;
    for (size_t i = 0u; i < rx->recent_count; i++) {
        size_t rlen = rx->recent_len[i];
        size_t larger = (rlen > len) ? rlen : len;
        size_t both   = (rlen < len) ? rlen : len;
        size_t most   = larger / 16u;
        size_t differ = larger - both;
        const uint8_t *r = rx->recent_data + i * AR8030_WIDE_MAX_PAYLOAD;
        for (size_t k = 0u; k < both && differ <= most; k++) {
            if (r[k] != data[k]) differ++;
        }
        if (differ <= most) return 1;
    }
    recent_remember(rx, data, len);
    return 0;
}

static void push_video_bytes(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->vstream_ok || !data || len == 0u) return;
    rx->stats.video_bytes += len;
    if (rx->cfg.video_save) (void)fwrite(data, 1, len, rx->cfg.video_save);
    uint64_t before = rx->vstream.frames_out;
    ar8030_stream_push(&rx->vstream, data, len);
    if (rx->vstream.frames_out > before) {
        rx->stats.video_frames += (rx->vstream.frames_out - before);
    }
}

static void push_osd_bytes(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!data || len == 0u) return;
    (void)ar8030_osd_push(&rx->osd, data, len);
    rx->stats.osd_screens = rx->osd.screen.count;
}

static void route_block_payload(fpvos_rx *rx, const uint8_t *buf, size_t len, int *mac_cnt) {
    if (!buf || len == 0u) return;

    /* 1. Valid 0x58 Open8030 MAC packets stay on the MAC path. */
    if (len >= 10u && buf[0] == OPEN8030_MAC_MAGIC) {
        open8030_mac_packet pkt;
        if (open8030_mac_parse(buf, len, &pkt) == 0) {
            rx->stats.mac_pkts++;
            if (mac_cnt) (*mac_cnt)++;
            if (rx->cfg.on_mac) rx->cfg.on_mac(&pkt, rx->cfg.cb_ctx);

            for (uint8_t i = 0; i < pkt.payload_count; i++) {
                const open8030_payload *pl = &pkt.payloads[i];
                if (!pl->data || pl->length == 0u) continue;
                if (pl->port == AR8030_PORT_VIDEO) {
                    push_video_bytes(rx, pl->data, pl->length);
                } else if (pl->port == AR8030_PORT_OSD) {
                    push_osd_bytes(rx, pl->data, pl->length);
                }
            }
            return;
        }
    }

    /* 2. FE A5 blocks go to the OSD/air telemetry parser (deduplicated exactly). */
    if (len >= 2u && buf[0] == 0xfeu && buf[1] == 0xa5u) {
        if (!recent_seen_exact(rx, buf, len)) {
            push_osd_bytes(rx, buf, len);
        }
        return;
    }

    /* 3. Other valid block payloads feed the H.265 video stream parser directly
     *    (skipping fuzzy duplicates from ARQ resends). */
    if (!recent_seen_resent(rx, buf, len)) {
        push_video_bytes(rx, buf, len);
    }
}

/* Checks in one block at a faster rate */
static size_t ldpc_block_checks(const fpvos_rx *rx, size_t r) {
    return (size_t)rx->ldpc_map[r].words * (size_t)ar8030_ldpc_checks(k_ldpc_code[r]);
}

/* Correct one block's code words that have 1..230 unsatisfied checks, against the check targets
 * learned so far. Returns the number of code words left broken (0 = all verified), or -1 while still
 * learning. Leaves the checks as received in job->sums for ldpc_learn(). */
static int ldpc_correct_block(const fpvos_rx *rx, burst_job *job, int blk, size_t bbits_len) {
    const ar8030_ldpc_map *map = &rx->ldpc_map[job->rate];
    const fpvos_ldpc_state *st = &rx->ldpc_st[job->rate];
    const ar8030_ldpc_rate code = k_ldpc_code[job->rate];
    const size_t n_checks = ldpc_block_checks(rx, job->rate), per_word = (size_t)ar8030_ldpc_checks(code);
    const int8_t *soft = job->ss[blk];
    uint8_t *bb = job->bb[blk];
    int broken = 0;

    pthread_mutex_lock((pthread_mutex_t *)&rx->ldpc_mu);
    const int learned = st->seen[blk] >= FPVOS_LDPC_LEARN_BLKS;
    const int8_t *votes = st->votes + (size_t)blk * n_checks;
    for (size_t i = 0u; i < n_checks; i++) job->target[i] = votes[i] > 0;
    pthread_mutex_unlock((pthread_mutex_t *)&rx->ldpc_mu);

    /* One byte a bit while the code words are gathered from all over the block; the last one stands for bits outside */
    uint8_t ub[AR8030_DL_DATA_SYMBOLS / 2u * AR8030_WIDE_DATA_TONES * 4u + 1u];
    if (bbits_len > sizeof ub - 1u) return -1;
    for (size_t i = 0u; i < bbits_len / 8u; i++) {
        for (int b = 0; b < 8; b++) ub[8u * i + (size_t)b] = (uint8_t)((bb[i] >> (7 - b)) & 1u);
    }
    ub[bbits_len] = 0u;
    int changed = 0;

    for (int w = 0; w < map->words; w++) {
        const uint16_t *wmap = map->map + (size_t)w * AR8030_LDPC_N;
        const uint8_t *target = job->target + (size_t)w * per_word;
        uint8_t *sum = job->sums[blk] + (size_t)w * per_word;
        uint8_t was[AR8030_LDPC_N];
        for (int k = 0; k < AR8030_LDPC_N; k++) {
            uint16_t bi = wmap[k];
            was[k] = ub[bi < bbits_len ? bi : bbits_len];
        }
        int off = ar8030_ldpc_syndrome_at(code, was, target, sum);
        if (job->rate == FPVOS_LDPC_BASE) memcpy(job->code[blk] + (size_t)w * AR8030_LDPC_N, was, sizeof was);
        if (!learned || off == 0) continue;
        if (off > FPVOS_LDPC_HOPELESS) {
            broken++;
            continue;
        }

        int16_t llr[AR8030_LDPC_N];
        uint8_t dec[AR8030_LDPC_N];
        for (int k = 0; k < AR8030_LDPC_N; k++) {
            uint16_t bi = wmap[k];
            /* soft > 0 means bit 1; ar8030_ldpc_decode_word expects > 0 = bit 0 */
            llr[k] = (bi < bbits_len) ? (int16_t)(-soft[bi]) : 0;
        }
        if (ar8030_ldpc_decode_word_at(code, llr, target, 0, dec, NULL) == 0) {
            for (int k = 0; k < AR8030_LDPC_N; k++) {
                uint16_t bi = wmap[k];
                if (bi < bbits_len) ub[bi] = dec[k];
            }
            if (job->rate == FPVOS_LDPC_BASE) memcpy(job->code[blk] + (size_t)w * AR8030_LDPC_N, dec, sizeof dec);
            changed = 1;
        } else {
            broken++;
        }
    }
    for (size_t i = 0u; changed && i < bbits_len / 8u; i++) {
        unsigned v = 0u;
        for (int b = 0; b < 8; b++) v = v << 1 | (ub[8u * i + (size_t)b] & 1u);
        bb[i] = (uint8_t)v;
    }
    return learned ? broken : -1;
}

/* Majority vote over the received checks: the scrambled code's targets. */
static void ldpc_learn(fpvos_rx *rx, const burst_job *job, int blk) {
    fpvos_ldpc_state *st = &rx->ldpc_st[job->rate];
    const size_t n_checks = ldpc_block_checks(rx, job->rate);
    const uint8_t *sum = job->sums[blk];
    const fpvos_ldpc_refs *f = &rx->ldpc_refs[job->rate];
    pthread_mutex_lock(&rx->ldpc_mu);
    int8_t *votes = st->votes + (size_t)blk * n_checks;
    for (size_t i = 0u; i < n_checks; i++) {
        uint8_t one = sum[i];
        for (uint32_t k = f->at[i]; k < f->at[i + 1u]; k++) one ^= sum[f->refs[k]];
        int8_t v = (int8_t)(votes[i] + (one ? 1 : -1));
        v = v > 48 ? (int8_t)48 : v;
        votes[i] = v < -48 ? (int8_t)-48 : v;
    }
    if (st->seen[blk] < FPVOS_LDPC_LEARN_BLKS) st->seen[blk]++;
    pthread_mutex_unlock(&rx->ldpc_mu);
}

/* See fpvos_ldpc_refs: elimination over the bits that are missing from the map */
static int ldpc_refs_init(fpvos_rx *rx, size_t r) {
    enum { MISSING_MAX = 64, REFS_MAX = 16 };
    const ar8030_ldpc_map *map = &rx->ldpc_map[r];
    const int per_word = ar8030_ldpc_checks(k_ldpc_code[r]);
    const size_t n = ldpc_block_checks(rx, r);
    fpvos_ldpc_refs *f = &rx->ldpc_refs[r];
    f->at = calloc(n + 1u, sizeof *f->at);
    f->refs = calloc(n * REFS_MAX, sizeof *f->refs);
    if (!f->at || !f->refs) return -1;
    uint32_t used = 0u;
    for (int w = 0; w < map->words; w++) {
        const uint16_t *wmap = map->map + (size_t)w * AR8030_LDPC_N;
        int8_t slot[AR8030_LDPC_N];
        int missing = 0;
        for (int k = 0; k < AR8030_LDPC_N; k++) {
            slot[k] = -1;
            if (wmap[k] != 0xffffu) continue;
            if (missing == MISSING_MAX) return -1;
            slot[k] = (int8_t)missing++;
        }
        /* pivots: independent sums of reference checks, each led by one missing bit; `made` names the references */
        uint64_t piv[MISSING_MAX] = { 0 }, made[MISSING_MAX] = { 0 };
        uint16_t ref[MISSING_MAX];
        int n_ref = 0;
        for (int c = 0; c < per_word; c++) {
            uint16_t bits[AR8030_LDPC_MAX_DEGREE];
            int deg = ar8030_ldpc_check_bits(k_ldpc_code[r], c, bits);
            uint64_t left = 0u, by = 0u;
            for (int k = 0; k < deg; k++) if (slot[bits[k]] >= 0) left ^= 1ull << slot[bits[k]];
            const size_t self = (size_t)w * (size_t)per_word + (size_t)c;
            for (int b = 0; b < missing && left; b++) {
                if (!(left >> b & 1u)) continue;
                if (piv[b]) {
                    left ^= piv[b];
                    by ^= made[b];
                } else {
                    ref[n_ref] = (uint16_t)self;
                    piv[b] = left;
                    made[b] = by ^ 1ull << n_ref++;
                    by = 1ull << (n_ref - 1); /* the check itself: always 0 */
                    left = 0u;
                }
            }
            f->at[self] = used;
            for (int k = 0; k < n_ref; k++) {
                if (!(by >> k & 1u)) continue;
                if (used - f->at[self] == REFS_MAX) return -1;
                f->refs[used++] = ref[k];
            }
            f->at[self + 1u] = used;
        }
    }
    return 0;
}

/* Base rate: the code bits of one block, both copies of each added up, then corrected. */
static void base_correct(const fpvos_rx *rx, burst_job *job, const float sure[AR8030_TONES_5M]) {
    float mean = 1e-20f;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) mean += sure[i] / (float)AR8030_TONES_5M;
    job->rate = FPVOS_LDPC_BASE;
    for (int blk = 0; blk < 2; blk++) {
        const ar8030_cf *all = job->all_l1 + blk * (int)AR8030_BASE_BLOCK_BITS;
        memset(job->bb[blk], 0, FPVOS_BASE_CODED / 8u);
        for (int s = 0; s < 12; s++) {
            const ar8030_cf *z = all + s * (int)AR8030_TONES_5M;
            float power = 1e-20f;
            for (int t = 0; t < (int)AR8030_TONES_5M; t++) power += z[t].re * z[t].re + z[t].im * z[t].im;
            const float gain = 32.0f * sqrtf((float)AR8030_TONES_5M / (2.0f * power));
            for (int j = s * AR8030_WIDE_DATA_TONES; j < (s + 1) * AR8030_WIDE_DATA_TONES; j++) {
                const uint16_t at = rx->base_at[blk][j];
                job->ss[blk][j] = 0;
                if (at == 0xffffu) continue;
                const ar8030_cf v = all[at];
                const float one = job->turned ? -v.im : v.re, two = job->turned ? v.re : v.im;
                const float w = sure[at % AR8030_TONES_5M] / mean;
                float x = (one + (float)rx->base_copy[blk][j] * two) * gain * (w > 2.0f ? 2.0f : w);
                x = x > 127.0f ? 127.0f : x < -127.0f ? -127.0f : x;
                job->ss[blk][j] = (int8_t)x;
                if (x > 0.0f) job->bb[blk][j >> 3] |= (uint8_t)(0x80u >> (j & 7));
            }
        }
        job->broken[blk] = ldpc_correct_block(rx, job, blk, FPVOS_BASE_CODED);
    }
}

/* Where the base rate's code bits are: on the data tones of the faster rates, one carrier down. */
static void base_tones_init(fpvos_rx *rx) {
    static uint16_t data[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    ar8030_gen_pilots_5m(NULL, NULL, data);
    for (int blk = 0; blk < 2; blk++) {
        for (int j = 0; j < FPVOS_BASE_CODED; j++) {
            const int s = j / AR8030_WIDE_DATA_TONES;
            const int t = shift_tone_idx(data[blk * FPVOS_BASE_CODED + j], -1);
            rx->base_at[blk][j] = t < 0 ? 0xffffu : (uint16_t)(s * (int)AR8030_TONES_5M + t);
            const size_t row = (size_t)(blk * 12 + s) * AR8030_BASE_DATA_TONES;
            for (size_t k = row; t >= 0 && k < row + AR8030_BASE_DATA_TONES; k++) {
                if (rx->l1.tones[k] == t) rx->base_copy[blk][j] = rx->l1.pattern[k] ? -1 : 1;
            }
        }
    }
}

/* The targets were the same in every session with an air unit, but learning them takes the first 24 bursts of a
 * rate, just when the first keyframe comes. File: magic, then one byte (0/1) a check. */
static const char k_checks_magic[8] = { 'F', 'P', 'V', 'C', 'H', 'K', '0', '1' };

static void ldpc_checks_path(const fpvos_rx *rx, size_t r, const char *ext, char *path, size_t cap) {
    snprintf(path, cap, "%s/wifi%d.checks%s", rx->cfg.learned_dir, k_ldpc_mcs[r], ext);
}

static void ldpc_checks_load(fpvos_rx *rx, size_t r) {
    const size_t n = 2u * ldpc_block_checks(rx, r);
    char path[512], magic[sizeof k_checks_magic];
    ldpc_checks_path(rx, r, "", path, sizeof path);
    FILE *f = fopen(path, "rb");
    if (!f) return;
    int8_t *v = malloc(n + 1u);
    int ok = v && fread(magic, 1, sizeof magic, f) == sizeof magic &&
             memcmp(magic, k_checks_magic, sizeof magic) == 0 && fread(v, 1, n + 1u, f) == n;
    for (size_t i = 0u; ok && i < n; i++) ok = v[i] == 0 || v[i] == 1;
    if (ok) {
        for (size_t i = 0u; i < n; i++) rx->ldpc_st[r].votes[i] = v[i] ? FPVOS_LDPC_KEPT : -FPVOS_LDPC_KEPT;
        rx->ldpc_st[r].seen[0] = rx->ldpc_st[r].seen[1] = FPVOS_LDPC_LEARN_BLKS;
        fprintf(stderr, "fpvos_rx: error correction for MCS %d ready from the start\n", k_ldpc_mcs[r]);
    }
    free(v);
    fclose(f);
}

/* Keep the targets once nearly every check is settled well beyond what a kept one starts with. */
static void ldpc_checks_save(const fpvos_rx *rx, size_t r) {
    const size_t n = 2u * ldpc_block_checks(rx, r);
    const int8_t *votes = rx->ldpc_st[r].votes;
    size_t sure = 0u;
    for (size_t i = 0u; i < n; i++) sure += votes[i] >= 2 * FPVOS_LDPC_KEPT || votes[i] <= -2 * FPVOS_LDPC_KEPT;
    if (sure < n - n / 100u) return;
    char path[512], tmp[512];
    ldpc_checks_path(rx, r, "", path, sizeof path);
    ldpc_checks_path(rx, r, ".new", tmp, sizeof tmp);
    FILE *f = fopen(tmp, "wb");
    if (!f) return;
    int ok = fwrite(k_checks_magic, 1, sizeof k_checks_magic, f) == sizeof k_checks_magic;
    for (size_t i = 0u; ok && i < n; i++) ok = fputc(votes[i] > 0, f) != EOF;
    ok = fclose(f) == 0 && ok;
    if (!ok || rename(tmp, path) != 0) (void)remove(tmp);
}

static int ldpc_set_load(fpvos_rx *rx, size_t r, const char *path) {
    if (ar8030_ldpc_map_load(&rx->ldpc_map[r], path) != 0) return -1;
    rx->ldpc_st[r].votes = calloc(2u * ldpc_block_checks(rx, r), sizeof(int8_t));
    rx->ldpc_ok[r] = rx->ldpc_st[r].votes && ldpc_refs_init(rx, r) == 0; /* the rest is freed with rx */
    if (rx->ldpc_ok[r] && rx->cfg.learned_dir) ldpc_checks_load(rx, r);
    return rx->ldpc_ok[r] ? 0 : -1;
}

static float compute_ref_median(const ar8030_cf ref[AR8030_TONES_5M]) {
    float mag[AR8030_TONES_5M];
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        mag[i] = sqrtf(ref[i].re * ref[i].re + ref[i].im * ref[i].im);
    }
    for (int i = 1; i < (int)AR8030_TONES_5M; i++) {
        float v = mag[i];
        int k = i - 1;
        while (k >= 0 && mag[k] > v) { mag[k + 1] = mag[k]; k--; }
        mag[k + 1] = v;
    }
    return 0.5f * (mag[AR8030_TONES_5M / 2u - 1u] + mag[AR8030_TONES_5M / 2u]);
}

/* Per-symbol fourth-power common phase + linear tilt tracker for the first `n_sym` MCS 0 base-rate
 * data symbols. A symbol that was never received (all zeros) keeps the turn of the one before. */
static void track_l1_5m(int n_sym,
                        const ar8030_cf y_in[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                        const uint16_t use_tones[AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES],
                        ar8030_cf z_out[AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES],
                        ar8030_cf all_out[AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M]) {
    enum { N = AR8030_BASE_DATA_TONES };
    float prev = 0.0f;
    for (int s = 0; s < n_sym; s++) {
        AR8030_FP_REASSOC
        const ar8030_cf *y = y_in + (size_t)(s + 3) * AR8030_TONES_5M;
        const uint16_t *use = use_tones + (size_t)s * N;
        ar8030_cf *z = z_out + (size_t)s * N;
        ar8030_cf *all = all_out + (size_t)s * AR8030_TONES_5M;
        float zr[N], zi[N], x[N], a[N];
        float f_re = 0.0f, f_im = 0.0f, mean_x = 0.0f, den = 0.0f;

        for (int j = 0; j < N; j++) {
            zr[j] = y[use[j]].re;
            zi[j] = y[use[j]].im;
            x[j] = (float)ar8030_tone_5m((int)use[j]);
        }
        for (int j = 0; j < N; j++) {
            float v2r = zr[j] * zr[j] - zi[j] * zi[j];
            float v2i = 2.0f * zr[j] * zi[j];
            f_re += v2r * v2r - v2i * v2i;
            f_im += 2.0f * v2r * v2i;
            mean_x += x[j];
        }
        mean_x /= (float)N;
        for (int j = 0; j < N; j++) den += (x[j] - mean_x) * (x[j] - mean_x);

        float turn = (f_re == 0.0f && f_im == 0.0f) ? prev : ar8030_fast_atan2(-f_im, -f_re) * 0.25f;
        turn += nearbyintf((prev - turn) / (float)(FIQ_PI * 0.5)) * (float)(FIQ_PI * 0.5);
        float shift = turn, tilt = 0.0f, slope = 0.0f;
        for (int it = 0; it < 3; it++) { /* 0: the common turn alone, then two refinements */
            for (int j = 0; j < N; j++) {
                float sn, c;
                ar8030_fast_sincos(-(shift + tilt * x[j]), &sn, &c);
                float nr = zr[j] * c - zi[j] * sn;
                zi[j] = zr[j] * sn + zi[j] * c;
                zr[j] = nr;
            }
            if (it == 2) break;
            float mean_a = 0.0f, num = 0.0f;
            for (int j = 0; j < N; j++) {
                float rr = (zr[j] >= 0.0f) ? 1.0f : -1.0f;
                float ri = (zi[j] >= 0.0f) ? 1.0f : -1.0f;
                a[j] = ar8030_fast_atan2(zi[j] * rr - zr[j] * ri, zr[j] * rr + zi[j] * ri);
            }
            for (int j = 0; j < N; j++) mean_a += a[j];
            mean_a /= (float)N;
            for (int j = 0; j < N; j++) num += (a[j] - mean_a) * (x[j] - mean_x);
            tilt = (den > 1e-12f) ? (num / den) : 0.0f;
            shift = mean_a - tilt * mean_x;
            turn += shift;
            slope += tilt;
        }
        for (int j = 0; j < N; j++) {
            z[j].re = zr[j];
            z[j].im = zi[j];
        }
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            float sn, c;
            ar8030_fast_sincos(-(turn + slope * (float)ar8030_tone_5m(i)), &sn, &c);
            all[i].re = y[i].re * c - y[i].im * sn;
            all[i].im = y[i].re * sn + y[i].im * c;
        }
        prev = turn;
    }
}

/* How many of the first `n_sym` symbols' tones break the base rate's fixed relation between a tone's two
 * copies of its bit (all or none: base rate, a quarter turn apart; half: another rate). */
static int l1_differ(const fpvos_rx *rx, const burst_job *job, int n_sym, int *tested) {
    int differ = 0, n = 0;
    for (int s = 0; s < n_sym; s++) {
        const ar8030_cf *z = job->Z_l1 + (size_t)s * AR8030_BASE_DATA_TONES;
        const uint8_t *pat = rx->l1.pattern + (size_t)s * AR8030_BASE_DATA_TONES;
        if (z[0].re == 0.0f && z[0].im == 0.0f && z[1].re == 0.0f && z[1].im == 0.0f) continue;
        for (int j = 0; j < AR8030_BASE_DATA_TONES; j++)
            differ += ((z[j].re > 0.0f) ^ (z[j].im > 0.0f) ^ (pat[j] != 0u));
        n += AR8030_BASE_DATA_TONES;
    }
    *tested = n;
    return differ;
}

/* Base-rate blocks that carry no video checks: a 0x58 MAC packet (header + CRC) or the AP's
 * idle beacon tail. */
enum { L1_RAW_NONE = 0, L1_RAW_MAC, L1_RAW_BEACON };

static int classify_raw_l1(const uint8_t *pay, size_t plen) {
    if (plen >= 10u && pay[0] == OPEN8030_MAC_MAGIC) {
        open8030_mac_packet pkt;
        if (open8030_mac_parse(pay, plen, &pkt) == 0) return L1_RAW_MAC;
    }
    if (open8030_is_beacon_tail(pay, plen)) return L1_RAW_BEACON;
    return L1_RAW_NONE;
}

/* Decode MCS 0 base-rate blocks from tracked 24-symbol L1 constellation. */
/* Payload bit `bit` in the corrected code words: the data half of each word in turn, after 25 bytes of header */
static uint8_t base_code_bit(const burst_job *job, int blk, uint32_t bit) {
    const uint32_t at = 200u + bit;
    return job->code[blk][at / AR8030_LDPC_K * AR8030_LDPC_N + at % AR8030_LDPC_K] & 1u;
}

/* The payload of a base-rate block whose code words are verified. The layout's own checks tell video sent for the first
 * time from anything else (resent video, telemetry); here they only show when the bits it works out itself, those on
 * tones that are not received, can be trusted to learn the code words' inversion of them. */
static size_t base_payload_verified(fpvos_rx *rx, const burst_job *job, int blk, const uint8_t *bits,
                                    uint8_t pay[AR8030_BASE_PAYLOAD]) {
    const ar8030_base_layout *l = &rx->l1;
    const size_t n = l->unsent_count < FPVOS_UNSEEN_MAX ? l->unsent_count : FPVOS_UNSEEN_MAX;
    int8_t *votes = rx->unseen_votes[blk];
    if (ar8030_base_layout_apply(l, blk, bits, 1, pay) == AR8030_BASE_PAYLOAD) {
        for (size_t i = 0u; i < n; i++) {
            const uint32_t b = l->unsent[i].bit;
            const int inv = (int)(pay[b >> 3] >> (7u - (b & 7u)) & 1u) ^ base_code_bit(job, blk, b);
            if (inv && votes[i] < 48) votes[i]++;
            if (!inv && votes[i] > -48) votes[i]--;
        }
    }
    (void)ar8030_base_layout_apply(l, blk, bits, 0, pay);
    for (size_t i = 0u; i < n; i++) {
        const uint32_t b = l->unsent[i].bit;
        const uint8_t m = (uint8_t)(0x80u >> (b & 7u));
        if (abs(votes[i]) < 3) continue;
        if (base_code_bit(job, blk, b) ^ (votes[i] > 0)) pay[b >> 3] |= m;
        else pay[b >> 3] &= (uint8_t)~m;
    }
    size_t len = AR8030_BASE_PAYLOAD;
    if (pay[0] == 0xfeu && pay[1] == 0xa5u) return len;
    while (len > 0u && pay[len - 1u] == 0u) len--;
    return len == 0u || AR8030_BASE_PAYLOAD - len >= 4u ? len : AR8030_BASE_PAYLOAD;
}

static void decode_l1_tracked(fpvos_rx *rx, const burst_job *job, int sign_known,
                              int *beacon_ok_out, int *mac_cnt_out) {
    const ar8030_cf *z = job->Z_l1, *all = job->all_l1;
    const int turned = job->turned;

    for (int h = 0; h < 2; h++) {
        const int coded = rx->ldpc_ok[FPVOS_LDPC_BASE] && sign_known, coded_ok = coded && job->broken[h] == 0;
        rx->stats.coded_blocks[FPVOS_LDPC_BASE]++;
        rx->stats.coded_bad[FPVOS_LDPC_BASE] += !coded_ok;
        if (coded) ldpc_learn(rx, job, h);
        /* Normalize each symbol's RMS so the 0.2 amplitude doubt gate is scale-independent. */
        int bad = 0;
        for (int s = 0; s < 12; s++) {
            const ar8030_cf *zs = z + (size_t)(h * 12 + s) * AR8030_BASE_DATA_TONES;
            const uint8_t *ps = rx->l1.pattern + (size_t)(h * 12 + s) * AR8030_BASE_DATA_TONES;
            double pwr = 1e-20;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                pwr += (double)zs[j].re * zs[j].re + (double)zs[j].im * zs[j].im;
            }
            float inv = 1.0f / sqrtf((float)(pwr / (double)AR8030_BASE_DATA_TONES));
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                float re = zs[j].re * inv;
                float im = zs[j].im * inv;
                int mm = ((re > 0.0f) ^ (im > 0.0f) ^ (ps[j] != 0u)) != turned;
                if (mm || fabsf(re) < 0.2f || fabsf(im) < 0.2f) bad++;
            }
        }
        if (!coded_ok && bad > FPVOS_BAD_TONE_LIMIT) continue;

        uint8_t bits[AR8030_BASE_BLOCK_BITS / 8];
        int n_flips = sign_known ? 1 : 2;
        uint8_t best_pay[AR8030_BASE_PAYLOAD];
        size_t best_plen = 0u;
        int best_verified = 0;
        int raw_beacon = 0;

        for (int flip = 0; flip < n_flips; flip++) {
            memset(bits, 0, sizeof bits);
            for (int i = 0; i < (int)AR8030_BASE_BLOCK_BITS; i++) {
                ar8030_cf v = all[h * (int)AR8030_BASE_BLOCK_BITS + i];
                int b = turned ? !(v.im > 0.0f) : (v.re > 0.0f);
                if (flip) b = !b;
                if (b) bits[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
            }
            for (int j = 0; coded_ok && j < FPVOS_BASE_CODED; j++) {
                const uint16_t at = rx->base_at[h][j];
                if (at == 0xffffu) continue;
                const uint8_t m = (uint8_t)(0x80u >> (at & 7));
                if (job->bb[h][j >> 3] & (0x80u >> (j & 7))) bits[at >> 3] |= m;
                else bits[at >> 3] &= (uint8_t)~m;
            }
            uint8_t pay[AR8030_BASE_PAYLOAD];
            if (coded_ok) {
                best_plen = base_payload_verified(rx, job, h, bits, best_pay);
                raw_beacon = classify_raw_l1(best_pay, best_plen) == L1_RAW_BEACON;
                break;
            }
            size_t plen = ar8030_base_layout_apply(&rx->l1, h, bits, 1, pay);
            if (plen > 0u) {
                memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                best_plen = plen;
                best_verified = 1;
                raw_beacon = 0;
                break;
            }
            /* Fallback: 0x58 MAC packets and idle beacons carry no video checks. */
            if (!best_verified) {
                plen = ar8030_base_layout_apply(&rx->l1, h, bits, 0, pay);
                int kind = classify_raw_l1(pay, plen);
                if (kind != L1_RAW_NONE) {
                    raw_beacon = (kind == L1_RAW_BEACON);
                    memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                    best_plen = plen;
                    best_verified = 1;
                }
            }
        }

        if (best_plen > 0u) {
            rx->stats.beacons_ok++;
            if (beacon_ok_out) *beacon_ok_out = 1;
            if (rx->cfg.on_beacon) rx->cfg.on_beacon(h, best_pay, best_plen, rx->cfg.cb_ctx);
            if (!raw_beacon) route_block_payload(rx, best_pay, best_plen, mac_cnt_out);
        }
    }
}

/* Fallback MCS 0 decoder for partial bursts (< 27 symbols, e.g., 2.5 MHz bind mode). */
static void decode_l1_partial(fpvos_rx *rx,
                              const ar8030_cf eq_ds[AR8030_DL_DATA_SYMBOLS][AR8030_TONES_5M],
                              const int have_ds[AR8030_DL_DATA_SYMBOLS],
                              int *beacon_ok_out, int *mac_cnt_out) {
    if (!rx->l1_ok) return;
    static const double k_rots[2] = { -0.7853981633974483, 2.356194490192345 };
    int best_ri = 0, best_err = 999999;
    for (int ri = 0; ri < 2; ri++) {
        float cr = (float)cos(k_rots[ri]), ci = (float)sin(k_rots[ri]);
        int err = 0;
        for (int ds = 0; ds < (int)AR8030_DL_DATA_SYMBOLS; ds++) {
            if (!have_ds[ds]) continue;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                uint16_t t = rx->l1.tones[ds * AR8030_BASE_DATA_TONES + j];
                ar8030_cf v = eq_ds[ds][t];
                float zr = v.re * cr - v.im * ci;
                float zi = v.re * ci + v.im * cr;
                err += ((zr > 0.0f) ^ (zi > 0.0f) ^ (rx->l1.pattern[ds * AR8030_BASE_DATA_TONES + j] != 0));
            }
        }
        if (err < best_err) { best_err = err; best_ri = ri; }
    }

    float cr = (float)cos(k_rots[best_ri]), ci = (float)sin(k_rots[best_ri]);
    for (int h = 0; h < 2; h++) {
        int complete = 1;
        for (int s = 0; s < 12; s++) if (!have_ds[h * 12 + s]) complete = 0;
        if (!complete) continue;

        int bad = 0;
        for (int s = 0; s < 12; s++) {
            double pwr = 1e-20;
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                uint16_t t = rx->l1.tones[(h * 12 + s) * AR8030_BASE_DATA_TONES + j];
                ar8030_cf v = eq_ds[h * 12 + s][t];
                pwr += (double)v.re * v.re + (double)v.im * v.im;
            }
            float inv = 1.0f / sqrtf((float)(pwr / (double)AR8030_BASE_DATA_TONES));
            for (int j = 0; j < AR8030_BASE_DATA_TONES; j++) {
                uint16_t t = rx->l1.tones[(h * 12 + s) * AR8030_BASE_DATA_TONES + j];
                ar8030_cf v = eq_ds[h * 12 + s][t];
                float zr = (v.re * cr - v.im * ci) * inv;
                float zi = (v.re * ci + v.im * cr) * inv;
                int mm = ((zr > 0.0f) ^ (zi > 0.0f) ^
                          (rx->l1.pattern[(h * 12 + s) * AR8030_BASE_DATA_TONES + j] != 0));
                if (mm || fabsf(zr) < 0.2f || fabsf(zi) < 0.2f) bad++;
            }
        }
        if (bad > FPVOS_BAD_TONE_LIMIT) continue;

        uint8_t best_pay[AR8030_BASE_PAYLOAD];
        size_t best_plen = 0u;
        int raw_beacon = 0;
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
            size_t plen = ar8030_base_layout_apply(&rx->l1, h, bits, 1, pay);
            if (plen > 0u) {
                best_plen = plen;
                memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                break;
            }
            plen = ar8030_base_layout_apply(&rx->l1, h, bits, 0, pay);
            int kind = classify_raw_l1(pay, plen);
            if (kind != L1_RAW_NONE) {
                raw_beacon = (kind == L1_RAW_BEACON);
                best_plen = plen;
                memcpy(best_pay, pay, AR8030_BASE_PAYLOAD);
                break;
            }
        }
        if (best_plen > 0u) {
            rx->stats.beacons_ok++;
            if (beacon_ok_out) *beacon_ok_out = 1;
            if (rx->cfg.on_beacon) rx->cfg.on_beacon(h, best_pay, best_plen, rx->cfg.cb_ctx);
            if (!raw_beacon) route_block_payload(rx, best_pay, best_plen, mac_cnt_out);
        }
    }
}

/* Route both blocks of a demodulated and corrected faster-rate (MCS 3/5/6) burst. */
static void decode_wide_burst(fpvos_rx *rx, burst_job *job, int *mac_cnt_out) {
    const size_t rate_idx = job->rate;
    const ar8030_wide_layout *w = &rx->wide[rate_idx];
    for (int blk = 0; blk < 2; blk++) {
        if (rx->ldpc_ok[rate_idx]) ldpc_learn(rx, job, blk);
        int coded_ok = (job->broken[blk] == 0);
        rx->stats.coded_blocks[rate_idx]++;
        rx->stats.coded_bad[rate_idx] += !coded_ok;
        if (!coded_ok && job->bad[blk] > FPVOS_BAD_TONE_LIMIT) {
            continue; /* too many doubtful tones and not verified by LDPC */
        }
        uint8_t pay[AR8030_WIDE_MAX_PAYLOAD];
        size_t plen = ar8030_wide_layout_apply(w, blk, job->bb[blk], pay);
        if (plen > 0u) {
            route_block_payload(rx, pay, plen, mac_cnt_out);
        }
    }
}

/* Longest stretch of the resampled burst above 12 % of its peak power (256-sample sliding mean). */
static int find_burst_span(burst_job *job, size_t n_out, size_t *start, size_t *end) {
    const size_t win = 256u;
    double acc = 0.0, max_pw = 0.0;
    for (size_t i = 0; i < n_out; i++) {
        acc += (double)job->cf_buf[i].re * job->cf_buf[i].re + (double)job->cf_buf[i].im * job->cf_buf[i].im;
        if (i >= win) {
            size_t j = i - win;
            acc -= (double)job->cf_buf[j].re * job->cf_buf[j].re + (double)job->cf_buf[j].im * job->cf_buf[j].im;
        }
        job->pw_buf[i] = acc / (double)win;
        if (job->pw_buf[i] > max_pw) max_pw = job->pw_buf[i];
    }
    size_t best_start = 0u, best_end = 0u;
    double thr = max_pw * 0.12;
    for (size_t i = 0; i < n_out; ) {
        if (job->pw_buf[i] > thr) {
            size_t j = i;
            while (j < n_out && job->pw_buf[j] > thr) j++;
            if (j - i > best_end - best_start) { best_start = i; best_end = j; }
            i = j;
        } else {
            i++;
        }
    }
    *start = best_start;
    *end = best_end;
    return best_end - best_start >= 5500u;
}

/* Cyclic-prefix correlation over `n_syms` symbols for every start in [lo, hi): best start, carrier
 * offset (fraction of a tone) and coherence. */
static int cp_search(burst_job *job, int lo, int hi, int n_syms, float *eps, double *coh) {
    const int width = hi - lo;
    double *cr = job->cp_sum, *ci = cr + job->cf_cap, *en = ci + job->cf_cap;
    memset(cr, 0, (size_t)width * sizeof *cr);
    memset(ci, 0, (size_t)width * sizeof *ci);
    memset(en, 0, (size_t)width * sizeof *en);
    for (int s = 0; s < n_syms; s++) { /* a 32-sample window slides over each symbol's head */
        const ar8030_cf *h = job->cf_buf + lo + s * (int)AR8030_SYM_5M, *t = h + AR8030_FFT_5M;
        double r = 0.0, i = 0.0, e = 0.0;
        for (int k = 0; k < width + (int)AR8030_CP_5M - 1; k++) {
            r += (double)(t[k].re * h[k].re + t[k].im * h[k].im);
            i += (double)(t[k].re * h[k].im - t[k].im * h[k].re);
            e += (double)(h[k].re * h[k].re + h[k].im * h[k].im + t[k].re * t[k].re + t[k].im * t[k].im);
            int o = k - ((int)AR8030_CP_5M - 1);
            if (o < 0) continue;
            cr[o] += r;
            ci[o] += i;
            en[o] += e;
            r -= (double)(t[o].re * h[o].re + t[o].im * h[o].im);
            i -= (double)(t[o].re * h[o].im - t[o].im * h[o].re);
            e -= (double)(h[o].re * h[o].re + h[o].im * h[o].im + t[o].re * t[o].re + t[o].im * t[o].im);
        }
    }
    int best = lo;
    double best_m2 = -1.0, best_r = 0.0, best_i = 0.0, best_e = 1.0;
    for (int o = 0; o < width; o++) {
        double m2 = cr[o] * cr[o] + ci[o] * ci[o];
        if (m2 > best_m2) {
            best_m2 = m2;
            best = lo + o;
            best_r = cr[o];
            best_i = ci[o];
            best_e = 0.5 * en[o] + 1e-12;
        }
    }
    *eps = (float)(-atan2(best_i, best_r) / (2.0 * FIQ_PI));
    *coh = sqrt(best_m2) / best_e;
    return best;
}

/* Turn the equalised symbols by 180 degrees if they disagree with the known reference symbol 0. */
static void settle_sign(const fpvos_rx *rx, ar8030_cf *y, int shift) {
    double match = 0.0;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        ar8030_cf ref = rx->l1.reference[i];
        int ti = shift ? shift_tone_idx((uint16_t)i, shift) : i;
        if (ti >= 0 && ref.re * ref.re + ref.im * ref.im > rx->l1_ref_median * rx->l1_ref_median)
            match += (double)(ref.re * y[ti].re + ref.im * y[ti].im);
    }
    if (match < 0.0) {
        for (size_t i = 0u; i < (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M; i++) {
            y[i].re = -y[i].re;
            y[i].im = -y[i].im;
        }
    }
}

/* Samples the DSP has resampled: take the last turn, find the peak. */
static size_t load_resampled(const ar8030_slot_ddc *d, burst_job *job) {
    const float scale = 1.0f / (float)AR8030_SLOT_DDC_GAIN;
    const size_t n = job->n_in < job->cf_cap ? job->n_in : job->cf_cap;
    int lo = 0, hi = 0;
    for (size_t at = 0u, p = (size_t)job->rot0; at < n; p = 0u) {
        size_t run = AR8030_SLOT_PHASES - p < n - at ? AR8030_SLOT_PHASES - p : n - at;
        const ar8030_ci16 *restrict v = job->iq + at;
        const float *restrict rr = d->rot_re + p, *restrict ri = d->rot_im + p;
        ar8030_cf *restrict o = job->cf_buf + at;
        for (size_t k = 0u; k < run; k++) {
            float re = (float)v[k].i * scale, im = (float)v[k].q * scale;
            o[k].re = re * rr[k] - im * ri[k];
            o[k].im = re * ri[k] + im * rr[k];
        }
        at += run;
    }
    const int16_t *raw = &job->iq[0].i;
    for (size_t k = 2u * (n / 4u); k < 2u * (n - n / 4u); k++) {
        int v = raw[k];
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
    }
    job->ddc.peak_mid = (-lo > hi ? -lo : hi) / AR8030_SLOT_DDC_GAIN;
    return n;
}

/* Demodulate one burst. `gated`: it was cut out on the rhythm, so symbol 0 is where the window says;
 * otherwise it is found by its energy. Only reads `rx` (tables and layouts). */
static void burst_demod(const fpvos_rx *rx, burst_job *job) {
    const int gated = job->gated;
    size_t n_out;
    int best_o, avail, best_kcfo, best_dsoff;
    float eps, best_pcoh;
    double cp_coh;

    job->detected = !gated;
    job->locked = job->used_alt = job->full = 0;
    job->kind = JOB_NONE;

retry_nco:
    if (job->resampled) n_out = load_resampled(&rx->sddc, job);
    else n_out = ar8030_ddc_run(&job->ddc, job->iq, job->n_in, job->nco_hz, 15.36e6, job->cf_buf, job->cf_cap);
    best_kcfo = 0;
    best_dsoff = 0;
    best_pcoh = 0.0f;
    if (gated) {
        int due = (int)lround(FPVOS_GATE_LEAD_US * 5.6) +
                  (int)AR8030_DL_DS0_FROM_ONSET_5M - (int)(AR8030_DL_HDR_SYMBOLS * AR8030_SYM_5M);
        int lo = due - FPVOS_GATE_SYNC, hi = due + FPVOS_GATE_SYNC;
        avail = (int)AR8030_DL_SYMBOLS;
        if (lo < 0 || (size_t)hi + (size_t)avail * AR8030_SYM_5M > n_out) return;
        best_o = cp_search(job, lo, hi, avail - 1, &eps, &cp_coh);
        if (cp_coh < 0.3) return; /* nothing there */
        job->detected = 1;
        ar8030_symbol_bins_5m(job->cf_buf, best_o, avail, eps, job->bins);
        best_dsoff = -(int)AR8030_DL_HDR_SYMBOLS;
        const int order[3] = { job->kcfo, job->kcfo - 1, job->kcfo + 1 };
        for (int ki = 0; ki < 3 && best_pcoh < 0.70f; ki++) { /* (eps wraps near half a tone) */
            ar8030_tones_from_bins_5m(job->bins, avail, order[ki], job->S_best);
            best_pcoh = ar8030_pilot_score_5m(job->S_best, avail, rx->u_pilots, rx->u_signs, -1, best_dsoff);
            best_kcfo = order[ki];
        }
    } else {
        if (n_out < 6000u) return;
        size_t best_start, best_end;
        if (!find_burst_span(job, n_out, &best_start, &best_end)) return;
        int n_cp_syms = (int)((best_end - best_start) / AR8030_SYM_5M) - 1;
        if (n_cp_syms > 20) n_cp_syms = 20;
        if (n_cp_syms < 6) return;
        size_t o_hi = best_start + AR8030_SYM_5M;
        if (o_hi + (size_t)n_cp_syms * AR8030_SYM_5M > best_end) {
            o_hi = best_end - (size_t)n_cp_syms * AR8030_SYM_5M;
        }
        best_o = cp_search(job, (int)best_start, (int)o_hi, n_cp_syms, &eps, &cp_coh);
        while (best_o >= (int)AR8030_SYM_5M &&
               (size_t)(best_o - (int)AR8030_SYM_5M) + 50u >= best_start) {
            best_o -= (int)AR8030_SYM_5M;
        }
        avail = (int)((n_out - (size_t)best_o) / AR8030_SYM_5M);
        if (avail > FPVOS_BURST_SYMS) avail = FPVOS_BURST_SYMS;
        if (avail < 8) return;
        ar8030_symbol_bins_5m(job->cf_buf, best_o, avail, eps, job->bins);

        /* Sweep the integer carrier offset in the L1 frame (tone_shift = -1). */
        static const int k_cfo_order[3] = { 0, -1, 1 };
        for (int ki = 0; ki < 3 && best_pcoh < 0.80f; ki++) {
            int dsoff = 0;
            ar8030_tones_from_bins_5m(job->bins, avail, k_cfo_order[ki], job->S_tmp);
            float pcoh = ar8030_find_pilot_lock_5m(job->S_tmp, avail, rx->u_pilots, rx->u_signs, -1, &dsoff);
            if (pcoh > best_pcoh) {
                best_pcoh = pcoh;
                best_kcfo = k_cfo_order[ki];
                best_dsoff = dsoff;
                memcpy(job->S_best, job->S_tmp, (size_t)avail * AR8030_TONES_5M * sizeof(ar8030_cf));
            }
        }
    }

    if (best_pcoh < 0.70f) {
        /* Unlocked on a strong-CP burst: probe stock RXDFE's +180 kHz-shifted baseband once. */
        if (job->try_alt && !job->used_alt && cp_coh >= 0.70) {
            job->used_alt = 1;
            job->nco_hz = 300062.5; /* stock RXDFE 0x0404 (+180 kHz DDC) */
            goto retry_nco;
        }
        return;
    }
    job->locked = 1;
    job->eps = eps;
    job->pcoh = best_pcoh;
    job->cp_coh = cp_coh;
    job->kcfo = best_kcfo;
    job->dsoff = best_dsoff;
    job->best_o = best_o;
    job->avail = avail;

    int have_wide = 0;
    for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
        if (rx->wide_ok[r]) have_wide = 1;
    }
    const int sym0_off = best_o - (best_dsoff + (int)AR8030_DL_HDR_SYMBOLS) * (int)AR8030_SYM_5M;
    const int n_sym = (int)AR8030_DL_SYMBOLS;
    if (!(rx->l1_ok || have_wide) || sym0_off < 0 ||
        (size_t)sym0_off + (size_t)n_sym * AR8030_SYM_5M > n_out) {
        job->kind = JOB_PARTIAL; /* < 27 symbols: what is there goes by the universal pilots */
        return;
    }
    job->full = 1;

    const ar8030_cf *bins = job->bins;
    int s0 = (sym0_off - best_o) / (int)AR8030_SYM_5M;
    if (s0 >= 0 && s0 + n_sym <= avail) bins += (size_t)s0 * AR8030_FFT_5M;
    else ar8030_symbol_bins_5m(job->cf_buf, sym0_off, n_sym, eps, job->bins);

    const float noise[AR8030_MAX_ANT] = { ar8030_guard_noise_5m(bins, n_sym), 0, 0, 0 };
    const ar8030_cf *s_arr[AR8030_MAX_ANT] = { job->S_eq, NULL, NULL, NULL };
    float sure[AR8030_TONES_5M];
    const int sign_known = rx->l1_ok && rx->l1_ref_median > 0.0f;

    /* The two header symbols name a faster rate; everything else is the base rate. */
    int sel = -1, win_sign = 1;
    size_t cand_idx[FPVOS_WIDE_RATE_COUNT];
    if (have_wide) {
        const ar8030_wide_layout *cand[FPVOS_WIDE_RATE_COUNT];
        size_t n_cand = 0u;
        for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
            if (rx->wide_ok[r]) {
                cand[n_cand] = &rx->wide[r];
                cand_idx[n_cand] = r;
                n_cand++;
            }
        }
        ar8030_tones_from_bins_5m(bins, n_sym, best_kcfo - 1, job->S_eq);
        ar8030_mrc_equalize_5m(s_arr, noise, 1, job->Y_eq, sure);
        if (sign_known) settle_sign(rx, job->Y_eq, +1);
        sel = ar8030_select_wide_layout(cand, n_cand, job->Y_eq + AR8030_TONES_5M, sign_known, &win_sign);
    }
    if (rx->l1_ok) {
        float sure_l1[AR8030_TONES_5M];
        const ar8030_cf *l1_arr[AR8030_MAX_ANT] = { gated ? job->S_best : job->S_eq, NULL, NULL, NULL };
        if (!gated) ar8030_tones_from_bins_5m(bins, n_sym, best_kcfo, job->S_eq);
        ar8030_mrc_equalize_5m(l1_arr, noise, 1, job->Y_l1, sure_l1);
        if (sign_known) settle_sign(rx, job->Y_l1, 0);
        /* The rate is only 12 header bits: a noisy base-rate burst can look like a faster one, but
         * 1600 tones settle it. */
        int n_try = (sel >= 0) ? 4 : (int)AR8030_DL_DATA_SYMBOLS;
        for (;;) {
            int tested = 0;
            track_l1_5m(n_try, job->Y_l1, rx->l1.tones, job->Z_l1, job->all_l1);
            int differ = l1_differ(rx, job, n_try, &tested);
            int astray = (differ < tested - differ) ? differ : (tested - differ);
            if (tested == 0 || (have_wide && astray > tested / 4)) break; /* not the base rate */
            if (n_try == (int)AR8030_DL_DATA_SYMBOLS) {
                job->kind = JOB_BASE;
                job->turned = differ > tested / 2;
                if (rx->ldpc_ok[FPVOS_LDPC_BASE] && sign_known) base_correct(rx, job, sure_l1);
                return;
            }
            n_try = (int)AR8030_DL_DATA_SYMBOLS;
            sel = -1;
        }
    }
    if (sel < 0) return;
    if (win_sign < 0) {
        for (size_t i = 0u; i < (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M; i++) {
            job->Y_eq[i].re = -job->Y_eq[i].re;
            job->Y_eq[i].im = -job->Y_eq[i].im;
        }
    }
    job->kind = JOB_WIDE;
    job->rate = cand_idx[sel];
    const ar8030_wide_layout *w = &rx->wide[job->rate];
    ar8030_demod_wide_5m(job->Y_eq, sure, w->tones, w->pilots, w->signs, w->bits_per_tone,
                         job->bb, job->ss, job->bad);
    for (int blk = 0; blk < 2; blk++) {
        job->broken[blk] = !rx->ldpc_ok[job->rate] ? -1 :
            ldpc_correct_block(rx, job, blk, (size_t)12 * AR8030_WIDE_DATA_TONES * (size_t)w->bits_per_tone);
    }
}

/* Take over a demodulated burst: rhythm, statistics, payloads. Returns nonzero if it was one of the
 * air unit's. Called in the order the bursts arrived. */
static int burst_finish(fpvos_rx *rx, burst_job *job) {
    rx->stats.bursts_detected += (uint64_t)(job->detected != 0);
    if (job->used_alt) {
        rx->nco_fallback_tried = 1;
        rx->nco_hz = job->nco_hz;
    }
    if (!job->locked) return 0;

    rx->stats.bursts_locked++;
    rx->stats.peak_sum += (uint64_t)job->ddc.peak_mid;
    rx->stats.bursts_clipped += (uint64_t)(job->ddc.peak_mid >= 2047);
    rx->last_kcfo = job->kcfo;

    /* Update 122.88 MHz TDD rhythm tracker using burst energy onset
     * (data symbol 0 minus preamble + 3 header symbols = 2642 samples). */
    int ds0_off = job->best_o - job->dsoff * (int)AR8030_SYM_5M;
    double onset_off = (double)ds0_off - (double)AR8030_DL_DS0_FROM_ONSET_5M;
    ar8030_ul_mode ul_mode = rx->cfg.mode_2m5 ? AR8030_UL_MODE_2M5 : AR8030_UL_MODE_5M;
    int64_t onset_tick = ar8030_burst_tick_from_sym0(job->tick, onset_off, ul_mode);
    (void)ar8030_rhythm_observe_u64(&rx->rhythm, onset_tick);
    rx->stats.rhythm_locked = rx->rhythm.locked;
    rx->stats.cycle_us      = rx->rhythm.cycle_ticks / AR8030_S2_TICKS_PER_US;
    rx->stats.rms_us        = rx->rhythm.rms_us;

    int beacon_ok = 0;
    int mac_cnt = 0;
    int n_ds = job->full ? (int)AR8030_DL_DATA_SYMBOLS : 0;
    int burst_mcs = -1;

    if (job->kind == JOB_WIDE) {
        burst_mcs = rx->wide[job->rate].mcs;
        decode_wide_burst(rx, job, &mac_cnt);
    } else if (job->kind == JOB_BASE) {
        burst_mcs = 0;
        decode_l1_tracked(rx, job, rx->l1_ok && rx->l1_ref_median > 0.0f, &beacon_ok, &mac_cnt);
    } else if (job->kind == JOB_PARTIAL) {
        ar8030_cf eq_ds[AR8030_DL_DATA_SYMBOLS][AR8030_TONES_5M];
        int have_ds[AR8030_DL_DATA_SYMBOLS] = { 0 };
        for (int s = 0; s < job->avail; s++) {
            int ds = s + job->dsoff;
            if (ds < 0 || ds >= (int)AR8030_DL_DATA_SYMBOLS) continue;
            const ar8030_cf *in_a[AR8030_MAX_ANT] = {
                job->S_best + (size_t)s * AR8030_TONES_5M,
                NULL, NULL, NULL,
            };
            ar8030_pilot_equalize_symbol_5m(in_a, 1,
                                            rx->u_pilots + ds * AR8030_WIDE_PILOTS,
                                            rx->u_signs + ds * AR8030_WIDE_PILOTS,
                                            -1, eq_ds[ds]);
            have_ds[ds] = 1;
            n_ds++;
        }
        if (rx->l1_ok) {
            burst_mcs = 0;
            decode_l1_partial(rx, eq_ds, have_ds, &beacon_ok, &mac_cnt);
        }
    }

    if (rx->cfg.on_burst) {
        fpvos_rx_burst_info info;
        memset(&info, 0, sizeof info);
        info.seq           = job->seq;
        info.bb28          = ar8030_ticks_to_bb28(onset_tick);
        info.onset_tick64  = onset_tick;
        info.cp_coh        = (float)job->cp_coh;
        info.pcoh          = job->pcoh;
        info.eps           = job->eps;
        info.k_cfo         = job->kcfo;
        info.ds_off        = job->dsoff;
        info.n_syms        = n_ds;
        info.rhythm_locked = rx->rhythm.locked;
        info.cycle_us      = rx->stats.cycle_us;
        info.rms_us        = rx->stats.rms_us;
        info.beacon_ok     = beacon_ok;
        info.mac_pkts      = mac_cnt;
        info.mcs           = burst_mcs;
        rx->cfg.on_burst(&info, rx->cfg.cb_ctx);
    }
    return 1;
}

static void burst_prepare(fpvos_rx *rx, burst_job *job, int gated) {
    job->n_in    = rx->burst_len;
    job->gated   = gated;
    job->tick    = rx->burst_tick122;
    job->seq     = rx->burst_seq;
    job->nco_hz  = rx->nco_hz;
    job->kcfo    = rx->last_kcfo;
    job->resampled = rx->resampled;
    job->try_alt = !gated && !rx->resampled && !rx->cfg.offset_override && !rx->cfg.mode_2m5 &&
                   !rx->nco_fallback_tried && rx->stats.bursts_locked == 0u;
}

static void *burst_worker(void *arg) {
    fpvos_rx *rx = (fpvos_rx *)arg;
#ifdef __linux__ /* there a thread has its own */
    if (rx->cfg.worker_nice) (void)setpriority(PRIO_PROCESS, 0, rx->cfg.worker_nice);
#endif
    pthread_mutex_lock(&rx->job_mu);
    for (;;) {
        while (rx->job_next == rx->job_head && !rx->job_quit) pthread_cond_wait(&rx->job_cv, &rx->job_mu);
        if (rx->job_next == rx->job_head) break;
        burst_job *job = &rx->jobs[rx->job_next++ % FPVOS_JOBS];
        pthread_mutex_unlock(&rx->job_mu);
        burst_demod(rx, job);
        pthread_mutex_lock(&rx->job_mu);
        job->done = 1;
        pthread_cond_signal(&rx->done_cv);
    }
    pthread_mutex_unlock(&rx->job_mu);
    return NULL;
}

/* Finish demodulated bursts in order; wait until at most `left` are still in flight. */
static void jobs_reap(fpvos_rx *rx, unsigned left) {
    while (rx->job_tail != rx->job_head) {
        burst_job *job = &rx->jobs[rx->job_tail % FPVOS_JOBS];
        pthread_mutex_lock(&rx->job_mu);
        while (!job->done && rx->job_head - rx->job_tail > left) pthread_cond_wait(&rx->done_cv, &rx->job_mu);
        int done = job->done;
        pthread_mutex_unlock(&rx->job_mu);
        if (!done) return;
        if (burst_finish(rx, job)) rx->gate_miss = 0u;
        else rx->gate_miss++;
        rx->job_tail++;
    }
}

/* The burst in cur->iq is complete: demodulate it, here or (on the rhythm) in a worker. */
static int dispatch_burst(fpvos_rx *rx, int gated) {
    burst_job *job = rx->cur;
    burst_prepare(rx, job, gated);
    rx->burst_len = 0u;
    rx->in_burst = 0;
    rx->quiet_blks = 0;

    size_t min_in = rx->cfg.mode_2m5 ? (30u * rx->per_sub) : (18u * rx->per_sub);
    if (job->n_in < min_in) return 0;

    if (!gated || rx->n_workers == 0) {
        jobs_reap(rx, 0u);
        burst_demod(rx, job);
        int ours = burst_finish(rx, job);
        if (gated) rx->gate_miss = ours ? 0u : rx->gate_miss + 1u;
        return ours;
    }
    pthread_mutex_lock(&rx->job_mu);
    job->done = 0;
    rx->job_head++;
    pthread_cond_signal(&rx->job_cv);
    pthread_mutex_unlock(&rx->job_mu);
    jobs_reap(rx, FPVOS_JOBS - 1u); /* the next one to fill must be free */
    rx->cur = &rx->jobs[rx->job_head % FPVOS_JOBS];
    return 0;
}

static void reset_burst_accum(fpvos_rx *rx) {
    rx->in_burst = 0;
    rx->quiet_blks = 0;
    rx->burst_len = 0u;
    rx->have_preroll = 0;
}

static int64_t gate_window(const fpvos_rx *rx) { /* in samples */
    return (int64_t)FPVOS_GATE_WINDOW_US * (int64_t)rx->per_slot / 1000;
}

static int64_t sample_ticks(const fpvos_rx *rx, int64_t n) {
    return llround((double)n * (double)GRID_SLOT / (double)rx->per_slot);
}

/* First expected burst window starting at or after `from`. */
static int64_t gate_window_after(const fpvos_rx *rx, int64_t from) {
    const ar8030_rhythm_tracker *rt = &rx->rhythm;
    double base = (double)rt->t_anchor + rt->intercept - FPVOS_GATE_LEAD_US * AR8030_S2_TICKS_PER_US;
    double k = ceil(((double)from - base) / rt->cycle_ticks);
    int64_t t = (int64_t)llround(base + rt->cycle_ticks * k);
    return t;
}

/* Decode the current window, unless too little of it arrived. */
static void gate_close(fpvos_rx *rx) {
    const size_t win = (size_t)gate_window(rx);
    rx->gate_open = 0;
    rx->gate_next = rx->gate_tick + GATE_TICKS;
    if (rx->gate_filled * 4u < win * 3u) {
        rx->stats.bursts_missing++;
        return;
    }
    rx->burst_len = win;
    rx->burst_tick122 = rx->gate_tick;
    rx->burst_seq = rx->last_seq;
    (void)dispatch_burst(rx, 1);
    if (rx->gate_miss >= FPVOS_GATE_MISSES) {
        jobs_reap(rx, 0u);
        rx->gate_on = 0;
        reset_burst_accum(rx);
    }
}

static void copy_less_dc(ar8030_ci16 *restrict out, const ar8030_ci16 *restrict in, size_t n, int dc_i, int dc_q) {
    if (dc_i <= 2 && dc_i >= -2 && dc_q <= 2 && dc_q >= -2) {
        memcpy(out, in, n * sizeof *out);
        return;
    }
    for (size_t k = 0u; k < n; k++) {
        int ii = in[k].i - dc_i, qq = in[k].q - dc_q;
        out[k].i = (int16_t)(ii > 32767 ? 32767 : (ii < -32768 ? -32768 : ii));
        out[k].q = (int16_t)(qq > 32767 ? 32767 : (qq < -32768 ? -32768 : qq));
    }
}

/* Copy the parts of a slot that fall into the expected burst windows; decode each window once the
 * slots have moved past its end. Slots the radio never delivered stay zero (erased symbols). */
static void gate_slot(fpvos_rx *rx, const ar8030_ci16 *iq, int dc_i, int dc_q, int64_t start, int fresh) {
    const int64_t n_slot = (int64_t)rx->per_slot, win = gate_window(rx);
    for (;;) {
        if (!rx->gate_open) {
            int64_t from = rx->gate_next > start - GATE_TICKS ? rx->gate_next : start - GATE_TICKS + 8;
            int64_t due = gate_window_after(rx, from) - start;
            if (due >= GRID_SLOT) return;
            due = due >= 0 ? due * n_slot / GRID_SLOT : -((-due * n_slot + GRID_SLOT - 1) / GRID_SLOT);
            rx->gate_tick = start + sample_ticks(rx, due); /* on this slot's samples */
            rx->cur->rot0 = (int)(((due % AR8030_SLOT_PHASES) + AR8030_SLOT_PHASES) % AR8030_SLOT_PHASES);
            memset(rx->cur->iq, 0, (size_t)win * sizeof(ar8030_ci16));
            rx->gate_open = 1;
            rx->gate_filled = 0u;
        }
        const int64_t first = llround((double)(rx->gate_tick - start) * (double)n_slot / (double)GRID_SLOT);
        const int64_t lo = first > 0 ? first : 0, hi = first + win < n_slot ? first + win : n_slot;
        if (fresh && hi > lo) {
            copy_less_dc(rx->cur->iq + (lo - first), iq + lo, (size_t)(hi - lo), dc_i, dc_q);
            rx->gate_filled += (size_t)(hi - lo);
        }
        if (first + win > n_slot) return; /* the rest is in the next slot */

        gate_close(rx);
        if (!rx->gate_on) return;
    }
}

/* Samples resampled by the DSP, or not. What was collected at the other rate is of no use. */
static void set_rate(fpvos_rx *rx, int resampled) {
    rx->resampled = resampled;
    rx->per_slot = resampled ? AR8030_SLOT_OUT : FIQ_SAMPLES_PER_SLOT;
    rx->per_sub = rx->per_slot / FIQ_SUBBLKS_PER_SLOT;
    rx->gate_open = 0;
    rx->noise_init = 0;
    rx->bank_cnt = 0;
    reset_burst_accum(rx);
}

/* A slot from the DSP into time order (`done`), or a raw one resampled here first. */
static const ar8030_ci16 *unpack_resampled(fpvos_rx *rx, const ar8030_ci16 *in, int done) {
    enum { P = AR8030_SLOT_PHASES, N = AR8030_SLOT_LANES };
    if (!done) {
        memset(rx->raw_hist, 0, AR8030_SLOT_HIST * sizeof *rx->raw_hist);
        memcpy(rx->raw_hist + AR8030_SLOT_HIST, in, AR8030_SLOT_IN * sizeof *in);
        ar8030_slot_ddc_run(&rx->sddc, rx->raw_hist + AR8030_SLOT_HIST, rx->packed);
        in = rx->packed;
    }
    for (int t = 0; t < AR8030_SLOT_OUT; t += P * N) {
        for (int n = 0; n < N; n++) {
            for (int p = 0; p < P; p++) rx->ordered[t + n * P + p] = in[t + p * N + n];
        }
    }
    return rx->ordered;
}

static void job_free(burst_job *j) {
    ar8030_ddc_free(&j->ddc);
    void *p[] = { j->iq, j->cf_buf, j->pw_buf, j->cp_sum, j->bins, j->S_tmp, j->S_best, j->S_eq, j->Y_eq,
                  j->Y_l1, j->Z_l1, j->all_l1, j->bb[0], j->bb[1], j->ss[0], j->ss[1],
                  j->sums[0], j->sums[1], j->target };
    for (size_t i = 0u; i < sizeof p / sizeof p[0]; i++) free(p[i]);
}

static int job_init(burst_job *j, int up, int down, int narrow) {
    const size_t soft = (size_t)12 * AR8030_WIDE_DATA_TONES * 4u;
    const size_t sym = AR8030_TONES_5M * sizeof(ar8030_cf);
    if (ar8030_ddc_init(&j->ddc, up, down, narrow ? 96 : 48) != 0) return -1;
    j->cf_cap = (size_t)(((uint64_t)FIQ_MAX_BURST_SAMPLES * (uint64_t)up) / (uint64_t)down) + 128u;
    j->iq     = malloc(FIQ_MAX_BURST_SAMPLES * sizeof(ar8030_ci16));
    j->cf_buf = calloc(j->cf_cap, sizeof(ar8030_cf));
    j->pw_buf = calloc(j->cf_cap, sizeof(double));
    j->cp_sum = calloc(3u * j->cf_cap, sizeof(double));
    j->bins   = calloc((size_t)FPVOS_BURST_SYMS * AR8030_FFT_5M, sizeof(ar8030_cf));
    j->S_tmp  = calloc(FPVOS_BURST_SYMS, sym);
    j->S_best = calloc(FPVOS_BURST_SYMS, sym);
    j->S_eq   = calloc(AR8030_DL_SYMBOLS, sym);
    j->Y_eq   = calloc(AR8030_DL_SYMBOLS, sym);
    j->Y_l1   = calloc(AR8030_DL_SYMBOLS, sym);
    j->Z_l1   = calloc((size_t)AR8030_DL_DATA_SYMBOLS * AR8030_BASE_DATA_TONES, sizeof(ar8030_cf));
    j->all_l1 = calloc(AR8030_DL_DATA_SYMBOLS, sym);
    int ok = j->iq && j->cf_buf && j->pw_buf && j->cp_sum && j->bins && j->S_tmp && j->S_best &&
             j->S_eq && j->Y_eq && j->Y_l1 && j->Z_l1 && j->all_l1;
    for (int b = 0; b < 2; b++) {
        j->bb[b] = calloc(soft / 8u, 1u);
        j->ss[b] = calloc(soft, 1u);
        j->sums[b] = calloc(soft / AR8030_LDPC_N + 1u, AR8030_LDPC_CHECKS);
        ok = ok && j->bb[b] && j->ss[b] && j->sums[b];
    }
    j->target = calloc(soft / AR8030_LDPC_N + 1u, AR8030_LDPC_CHECKS);
    ok = ok && j->target;
    return ok ? 0 : -1;
}

fpvos_rx *fpvos_rx_create(const fpvos_rx_config *cfg) {
    if (!cfg) return NULL;
    fpvos_rx *rx = calloc(1u, sizeof(*rx));
    if (!rx) return NULL;
    pthread_mutex_init(&rx->job_mu, NULL);
    pthread_mutex_init(&rx->ldpc_mu, NULL);
    pthread_cond_init(&rx->job_cv, NULL);
    pthread_cond_init(&rx->done_cv, NULL);
    rx->cfg = *cfg;
    rx->stats.bb_dt_min_us = 1e9;
    rx->stats.bb_dt_max_us = 0.0;

    int up = 35;
    int down = cfg->mode_2m5 ? 192 : 96;
    rx->fs_out = 15.36e6 * (double)up / (double)down;
    ar8030_slot_ddc_init(&rx->sddc);
    set_rate(rx, 0);
    rx->nco_hz = cfg->offset_override ? cfg->offset_hz : (cfg->mode_2m5 ? 240000.0 : 480062.5);

    ar8030_gen_pilots_5m(rx->u_pilots, rx->u_signs, NULL);
    if (cfg->mode_2m5) {
        ar8030_rhythm_init(&rx->rhythm, 11267.8, 6596.0, 0.0);
    } else {
        ar8030_rhythm_init(&rx->rhythm, 0.0, 0.0, 0.0);
    }

    if (ar8030_stream_init(&rx->vstream, cfg->on_au, cfg->on_damage, cfg->cb_ctx) == 0) {
        rx->vstream_ok = 1;
    }
    ar8030_osd_init(&rx->osd);

    /* Optional external layouts: base rate (wifi.layout) + faster rates
     * (wifi3.layout, wifi5.layout, wifi6.layout) + LDPC maps (wifi3.ldpc, wifi6.ldpc, and wifi0.ldpc for the base rate). */
    if (cfg->assets_dir && *cfg->assets_dir) {
        char path[512];
        char loaded[256];
        size_t lpos = 0u;
        loaded[0] = '\0';

        snprintf(path, sizeof path, "%s/wifi.layout", cfg->assets_dir);
        if (ar8030_base_layout_load(&rx->l1, path) == 0) {
            rx->l1_ok = 1;
            rx->l1_ref_median = compute_ref_median(rx->l1.reference);
            lpos += (size_t)snprintf(loaded + lpos, sizeof(loaded) - lpos, "wifi.layout");
        }
        for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
            int mcs = k_wide_mcs[r];
            snprintf(path, sizeof path, "%s/wifi%d.layout", cfg->assets_dir, mcs);
            if (ar8030_wide_layout_load(&rx->wide[r], path) == 0) {
                rx->wide_ok[r] = 1;
                lpos += (size_t)snprintf(loaded + lpos, sizeof(loaded) - lpos,
                                         "%swifi%d.layout", lpos ? ", " : "", mcs);
            }
        }
        for (size_t r = 0u; r < FPVOS_LDPC_SETS; r++) {
            const int laid = k_ldpc_mcs[r] == 5 ? 3 : k_ldpc_mcs[r]; /* MCS 5 lays its code words out like MCS 3 */
            snprintf(path, sizeof path, "%s/wifi%d.ldpc", cfg->assets_dir, laid);
            if (ldpc_set_load(rx, r, path) != 0) continue;
            lpos += (size_t)snprintf(loaded + lpos, sizeof(loaded) - lpos, "%swifi%d.ldpc%s", lpos ? ", " : "", laid,
                                     laid != k_ldpc_mcs[r] ? " (MCS 5)" : "");
        }
        if (rx->l1_ok) base_tones_init(rx);
        else rx->ldpc_ok[FPVOS_LDPC_BASE] = 0;
        fprintf(stderr, "fpvos_rx: loaded tables from %s: %s\n",
                cfg->assets_dir, lpos ? loaded : "(none)");
    }

    rx->recent_data = calloc(FPVOS_RECENT_CAP, AR8030_WIDE_MAX_PAYLOAD);
    int ok = rx->recent_data != NULL;
    for (unsigned i = 0u; i < FPVOS_JOBS; i++) ok = job_init(&rx->jobs[i], up, down, cfg->mode_2m5) == 0 && ok;
    rx->cur = &rx->jobs[0];
    if (!ok) {
        fpvos_rx_destroy(rx);
        return NULL;
    }
    for (int i = 0; i < cfg->workers && i < FPVOS_MAX_WORKERS; i++) {
        if (pthread_create(&rx->workers[i], NULL, burst_worker, rx) != 0) break;
        rx->n_workers++;
    }
    return rx;
}

void fpvos_rx_destroy(fpvos_rx *rx) {
    if (!rx) return;
    pthread_mutex_lock(&rx->job_mu);
    rx->job_quit = 1;
    pthread_cond_broadcast(&rx->job_cv);
    pthread_mutex_unlock(&rx->job_mu);
    for (int i = 0; i < rx->n_workers; i++) pthread_join(rx->workers[i], NULL);
    pthread_cond_destroy(&rx->done_cv);
    pthread_cond_destroy(&rx->job_cv);
    pthread_mutex_destroy(&rx->job_mu);
    pthread_mutex_destroy(&rx->ldpc_mu);
    for (unsigned i = 0u; i < FPVOS_JOBS; i++) job_free(&rx->jobs[i]);
    if (rx->l1_ok) ar8030_base_layout_free(&rx->l1);
    for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
        if (rx->wide_ok[r]) ar8030_wide_layout_free(&rx->wide[r]);
    }
    for (size_t r = 0u; r < FPVOS_LDPC_SETS; r++) {
        if (rx->ldpc_ok[r] && rx->cfg.learned_dir) ldpc_checks_save(rx, r);
        ar8030_ldpc_map_free(&rx->ldpc_map[r]);
        free(rx->ldpc_refs[r].at);
        free(rx->ldpc_refs[r].refs);
        free(rx->ldpc_st[r].votes);
    }
    if (rx->vstream_ok) ar8030_stream_free(&rx->vstream);
    free(rx->recent_data);
    free(rx);
}

int64_t fpvos_rx_host_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000 + (int64_t)ts.tv_nsec;
}

/* Host time since the last valid slot, in 122.88 MHz ticks. */
static int64_t ticks_since_slot(const fpvos_rx *rx, int64_t now_ns) {
    return (int64_t)((double)(now_ns - rx->last_host_ns) * 0.12288);
}

int fpvos_rx_unwrap_now(const fpvos_rx *rx, uint32_t lin, int64_t *tick64) {
    if (!rx || !tick64 || !rx->have_seq) return -1;
    *tick64 = ar8030_unwrap_lin(lin, rx->last_tick122, ticks_since_slot(rx, fpvos_rx_host_ns()));
    return 0;
}

#define GRID_TOL   2500        /* ~20 us */

/* Place a slot stamped `stamp` (tick after its last sample) on the slot grid. Returns the slots
 * advanced since the last one (1: the samples continue), or 0 if this one is off the grid: the radio
 * restarted its capture part-way (after a stall) and the samples' time is unknown. */
static int64_t grid_place(fpvos_rx *rx, int64_t stamp, int64_t *start) {
    int64_t at = stamp - GRID_SLOT;
    if (!rx->grid_ok) {
        rx->grid_ok = 1;
        rx->grid_tick = at;
        *start = at;
        return 2;
    }
    int64_t d = at - rx->grid_tick;
    int64_t n = (d + GRID_SLOT / 2) / GRID_SLOT;
    int64_t r = d - n * GRID_SLOT;
    if (n < 1 || r > GRID_TOL || r < -GRID_TOL) {
        if (++rx->grid_off < 4) return 0;
        rx->grid_off = 0; /* a new grid (the radio was retuned, say) */
        rx->grid_tick = at;
        *start = at;
        return 2;
    }
    rx->grid_off = 0;
    rx->grid_tick += n * GRID_SLOT;
    /* Latency only ever delays a stamp: follow early ones quickly, late ones slowly, and never move
     * the grid inside a burst. */
    if (!rx->gate_open && !rx->in_burst) rx->grid_tick += (r < 0) ? r / 4 : r / 64;
    *start = rx->grid_tick;
    return n;
}

int fpvos_rx_push_slot(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES]) {
    return fpvos_rx_push_slot_at(rx, slot, fpvos_rx_host_ns());
}

int fpvos_rx_push_slot_at(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES], int64_t now_ns) {
    if (!rx || !slot) return -1;

    uint32_t seq_head = rd_le32(slot + 0u);
    uint32_t magic    = rd_le32(slot + 4u);
    uint32_t seq      = rd_le32(slot + 8u);
    uint32_t bb28     = rd_le32(slot + 12u);
    uint32_t pay_len  = rd_le32(slot + 28u);
    uint32_t seq_tail = rd_le32(slot + (S2_FIQ_SLOT_BYTES - 4u));

    if (magic != S2_FIQ_MAGIC || seq_head == 0u || seq_head != seq ||
        seq_tail != seq || (pay_len != S2_FIQ_PAYLOAD_BYTES && (pay_len != S2_FIQ_DDC_BYTES || rx->cfg.mode_2m5))) {
        rx->stats.slots_bad++;
        reset_burst_accum(rx);
        return -1;
    }

    int64_t slot_tick122 = 0;
    if (!rx->have_seq) {
        slot_tick122 = (int64_t)ar8030_bb28_to_ticks(bb28);
        rx->have_seq = 1;
    } else {
        int32_t dseq = (int32_t)(seq - rx->last_seq);
        int32_t dticks = ar8030_bb28_diff_ticks(bb28, rx->last_bb28);
        slot_tick122 = rx->last_tick122 + (int64_t)dticks;
        if (dseq == 1) {
            double dt_us = (double)dticks / AR8030_S2_TICKS_PER_US;
            if (dt_us < rx->stats.bb_dt_min_us) rx->stats.bb_dt_min_us = dt_us;
            if (dt_us > rx->stats.bb_dt_max_us) rx->stats.bb_dt_max_us = dt_us;
            rx->stats.bb_dt_sum_us += dt_us;
            rx->stats.bb_dt_count++;
        } else {
            /* The baseband timer wraps every 1.024 s and the stream can pause for longer (between
             * stream blocks): count the missed wraps on the host clock. */
            slot_tick122 = ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), rx->last_tick122,
                                             ticks_since_slot(rx, now_ns));
            if (dseq > 1) rx->stats.slots_dropped += (uint64_t)(dseq - 1);
            reset_burst_accum(rx);
        }
    }
    rx->last_seq     = seq;
    rx->last_bb28    = bb28;
    rx->last_tick122 = slot_tick122;
    rx->last_host_ns = now_ns;
    rx->stats.slots_ok++;

    /* Track per-bank sample freshness (32-byte fingerprint at sample 1024) */
    uint32_t src_bank = rd_le32(slot + 20u);
    const uint8_t *sig = slot + 64u + 4096u;
    int bidx = -1, fresh = 1;
    for (int i = 0; i < rx->bank_cnt; i++) {
        if (rx->bank_addr[i] == src_bank) { bidx = i; break; }
    }
    if (bidx < 0 && rx->bank_cnt < 8) {
        bidx = rx->bank_cnt++;
        rx->bank_addr[bidx] = src_bank;
        memcpy(rx->bank_sig[bidx], sig, 32u);
        rx->stats.slots_fresh++;
    } else if (bidx >= 0) {
        if (memcmp(rx->bank_sig[bidx], sig, 32u) != 0) {
            memcpy(rx->bank_sig[bidx], sig, 32u);
            rx->stats.slots_fresh++;
        } else {
            fresh = 0; /* the bank still holds its previous millisecond */
        }
    }

    /* Payload starts at byte 64: 15,360 complex int16 (I, Q) = 10 x 100 us sub-blocks.
     * L1C stamps bb28 upon RXDFE bank completion (end of the 1.000 ms DMA), so sample 0
     * of this slot starts at slot_tick122 - 122,880 ticks.
     * Subtract any slot DC offset (measured past the 32-sample RXDFE DCOC transient). */
    const ar8030_ci16 *raw_iq = (const ar8030_ci16 *)(const void *)(slot + 64u);
    const int resampled = pay_len == S2_FIQ_DDC_BYTES;
    rx->raw_run = resampled ? 0u : rx->raw_run + 1u;
    if (resampled != rx->resampled && (resampled || rx->raw_run >= FPVOS_RAW_RUN)) set_rate(rx, resampled);
    if (rx->resampled) raw_iq = unpack_resampled(rx, raw_iq, resampled);
    const int raw_scale = rx->resampled ? AR8030_SLOT_DDC_GAIN : 1;
    int64_t sum_i = 0, sum_q = 0;
    for (size_t k = 128u; k < rx->per_slot; k += 8u) {
        sum_i += raw_iq[k].i;
        sum_q += raw_iq[k].q;
    }
    const int64_t dc_n = (int64_t)((rx->per_slot - 128u) / 8u);
    int32_t dc_i = (int32_t)(sum_i / dc_n);
    int32_t dc_q = (int32_t)(sum_q / dc_n);
    int64_t slot_start = 0;
    int64_t step = grid_place(rx, slot_tick122, &slot_start);
    if (step == 0) {
        reset_burst_accum(rx);
        return 0;
    }
    if (rx->resampled) slot_start -= AR8030_SLOT_DDC_DELAY * 8;
    if (rx->gate_on) {
        for (size_t k = 0; k < rx->per_slot; k += 16u) {
            int32_t ai = abs(raw_iq[k].i - dc_i) / raw_scale, aq = abs(raw_iq[k].q - dc_q) / raw_scale;
            if (ai > rx->stats.peak_iq) rx->stats.peak_iq = ai;
            if (aq > rx->stats.peak_iq) rx->stats.peak_iq = aq;
        }
        jobs_reap(rx, FPVOS_JOBS);
        gate_slot(rx, raw_iq, dc_i, dc_q, slot_start, fresh); /* takes the DC off what it copies */
        return 0;
    }
    if (step != 1) reset_burst_accum(rx);
    copy_less_dc(rx->slot_iq, raw_iq, rx->per_slot, dc_i, dc_q);
    const ar8030_ci16 *iq = rx->slot_iq;
    const size_t per_sub = rx->per_sub;
    const size_t max_burst = rx->cfg.mode_2m5 ? (72u * per_sub) : (42u * per_sub);

    for (size_t b = 0; b < FIQ_SUBBLKS_PER_SLOT; b++) {
        const ar8030_ci16 *blk = iq + b * per_sub;
        int64_t blk_tick = slot_start + (int64_t)(b * 12288u);

        /* Fast stride-4 power & peak scan (384 complex samples per 100 us) */
        double psum = 0.0;
        for (size_t k = 0; k < per_sub; k += 4u) {
            int32_t ii = blk[k].i / raw_scale, qq = blk[k].q / raw_scale;
            int32_t ai = ii < 0 ? -ii : ii;
            int32_t aq = qq < 0 ? -qq : qq;
            if (ai > rx->stats.peak_iq) rx->stats.peak_iq = ai;
            if (aq > rx->stats.peak_iq) rx->stats.peak_iq = aq;
            psum += (double)ii * (double)ii + (double)qq * (double)qq;
        }
        double blk_pwr = psum / (double)(per_sub / 4u);

        if (!rx->noise_init) {
            rx->noise_pwr = blk_pwr;
            rx->noise_init = 1;
        } else if (blk_pwr < rx->noise_pwr) {
            /* Track downward immediately so starting mid-burst never traps noise_pwr high */
            rx->noise_pwr = 0.5 * rx->noise_pwr + 0.5 * blk_pwr;
        } else if (!rx->in_burst && blk_pwr < rx->noise_pwr * 3.0) {
            rx->noise_pwr += 0.02 * (blk_pwr - rx->noise_pwr);
        }
        rx->stats.noise_pwr = rx->noise_pwr;

        double on_thr  = rx->noise_pwr * 4.5;
        if (on_thr < 256.0) on_thr = 256.0;
        double off_thr = rx->noise_pwr * 2.2;
        if (off_thr < 128.0) off_thr = 128.0;

        if (!rx->in_burst) {
            if (blk_pwr > on_thr) {
                rx->in_burst = 1;
                rx->quiet_blks = 0;
                rx->burst_len = 0u;
                rx->burst_seq = seq;
                if (rx->have_preroll) {
                    memcpy(rx->cur->iq, rx->preroll, per_sub * sizeof(ar8030_ci16));
                    rx->burst_len = per_sub;
                    rx->burst_tick122 = rx->preroll_tick122;
                } else {
                    rx->burst_tick122 = blk_tick;
                }
                memcpy(rx->cur->iq + rx->burst_len, blk, per_sub * sizeof(ar8030_ci16));
                rx->burst_len += per_sub;
            } else {
                memcpy(rx->preroll, blk, per_sub * sizeof(ar8030_ci16));
                rx->preroll_tick122 = blk_tick;
                rx->have_preroll = 1;
            }
        } else {
            if (rx->burst_len + per_sub <= FIQ_MAX_BURST_SAMPLES) {
                memcpy(rx->cur->iq + rx->burst_len, blk, per_sub * sizeof(ar8030_ci16));
                rx->burst_len += per_sub;
            }
            if (blk_pwr < off_thr) {
                rx->quiet_blks++;
            } else {
                rx->quiet_blks = 0;
            }
            if (rx->quiet_blks >= 3 || rx->burst_len >= max_burst) {
                int ours = dispatch_burst(rx, 0);
                if (ours && rx->rhythm.locked && !rx->cfg.mode_2m5) {
                    rx->gate_on = 1;
                    rx->gate_open = 0;
                    rx->gate_miss = 0u;
                    rx->gate_next = blk_tick;
                    reset_burst_accum(rx);
                    return 0;
                }
                memcpy(rx->preroll, blk, per_sub * sizeof(ar8030_ci16));
                rx->preroll_tick122 = blk_tick;
                rx->have_preroll = 1;
            }
        }
    }
    return 0;
}

void fpvos_rx_flush(fpvos_rx *rx) {
    if (!rx) return;
    if (rx->in_burst && rx->burst_len > 0u) {
        (void)dispatch_burst(rx, 0);
    }
    if (rx->gate_open) gate_close(rx);
    jobs_reap(rx, 0u);
    reset_burst_accum(rx);
}

void fpvos_rx_get_stats(const fpvos_rx *rx, fpvos_rx_stats *out) {
    if (!rx || !out) return;
    *out = rx->stats;
    if (out->bb_dt_count == 0u) out->bb_dt_min_us = 0.0;
}

int fpvos_rx_takes_resampled(const fpvos_rx *rx) {
    return rx && !rx->cfg.mode_2m5 && fabs(rx->nco_hz - 480e3) < 1e3;
}

const ar8030_rhythm_tracker *fpvos_rx_rhythm(const fpvos_rx *rx) {
    return rx ? &rx->rhythm : NULL;
}

const ar8030_osd_parser *fpvos_rx_osd(const fpvos_rx *rx) {
    return rx ? &rx->osd : NULL;
}

void fpvos_rx_pack_slot(uint8_t slot_out[S2_FIQ_SLOT_BYTES],
                        uint32_t seq, uint32_t bb28, uint32_t ant,
                        const ar8030_ci16 samples[S2_FIQ_PAYLOAD_BYTES / 4u]) {
    if (!slot_out) return;
    memset(slot_out, 0, S2_FIQ_SLOT_BYTES);
    wr_le32(slot_out + 0u, seq);
    wr_le32(slot_out + 4u, S2_FIQ_MAGIC);
    wr_le32(slot_out + 8u, seq);
    wr_le32(slot_out + 12u, bb28);
    wr_le32(slot_out + 24u, ant);
    wr_le32(slot_out + 28u, S2_FIQ_PAYLOAD_BYTES);
    if (samples) {
        memcpy(slot_out + 64u, samples, S2_FIQ_PAYLOAD_BYTES);
    }
    wr_le32(slot_out + (S2_FIQ_SLOT_BYTES - 4u), seq);
}
