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

#define AR8030_PORT_VIDEO     0x04u
#define AR8030_PORT_OSD       0x03u

#define FPVOS_WIDE_RATE_COUNT 3u     /* wifi3.layout, wifi5.layout, wifi6.layout */
#define FPVOS_BAD_TONE_LIMIT  40     /* max doubtful/mismatched tones per 5 MHz block */
#define FPVOS_RECENT_CAP      64u    /* recent block ring for duplicate/resend skip */
#define FPVOS_LDPC_HOPELESS   230    /* failing checks above which a codeword is pure noise */

/* Once the rhythm is locked, bursts are cut out where they are due instead of by their energy: while we
 * transmit, the receiver never goes quiet between the air unit's burst and our own, louder one. */
#define FPVOS_GATE_LEAD_US    40.0   /* window start ahead of the expected onset */
#define FPVOS_GATE_WINDOW_US  2900u  /* 2803 us burst + lead + tail */
#define GRID_SLOT             122880 /* ticks in a slot */
#define GATE_TICKS            ((int64_t)FPVOS_GATE_WINDOW_US * GRID_SLOT / 1000)
#define FPVOS_GATE_SYNC       64     /* timing search, +/- samples at 5.6 MS/s (11 us) */
/* Symbol 0 in a window */
#define FPVOS_GATE_SYM0       ((int)AR8030_DL_DS0_FROM_ONSET_5M - (int)(AR8030_DL_HDR_SYMBOLS * AR8030_SYM_5M) + \
                               (int)(FPVOS_GATE_LEAD_US * 5.6))
#define FPVOS_BINS_CFO_BURSTS 8u     /* bursts that tell the carrier offset before the DSP takes over */
#define FPVOS_BINS_CFO_TOL    0.004  /* tones it may be off in the DSP's table */
#define FPVOS_BINS_REORDER    64u    /* slots between two orders of the position */
#define FPVOS_SOFT_LOST       8u
#define FPVOS_BINS_SILENT     16u    /* slots of samples in a row: the DSP does not do it (any more) */
#define FPVOS_GATE_MISSES     12u    /* consecutive misses that hand back to the energy detector */
#define FPVOS_BASE_CODED      (12 * AR8030_WIDE_DATA_TONES) /* code bits in a base-rate block: 2 words */
#define FPVOS_BURST_SYMS      32
#define FPVOS_SYM0_MATCH      0.5    /* coherence: ~0.99 for the right symbol, < 0.2 for another */
#define FPVOS_JOBS            6u     /* bursts in flight (one filling, the rest being demodulated) */
#define FPVOS_MAX_WORKERS     3
#define FPVOS_RAW_RUN         200u   /* raw slots in a row after which the DSP is taken to be gone */

static const int k_wide_mcs[FPVOS_WIDE_RATE_COUNT] = { 3, 5, 6 };
/* Error correction: the faster rates in the same order, then the base rate and half of it (each bit on two tones) */
enum { FPVOS_LDPC_BASE = FPVOS_WIDE_RATE_COUNT, FPVOS_LDPC_SLOW, FPVOS_LDPC_SETS };
static const int k_ldpc_mcs[FPVOS_LDPC_SETS] = { 3, 5, 6, 0, -1 };
static const ar8030_ldpc_rate k_ldpc_code[FPVOS_LDPC_SETS] = {
    AR8030_LDPC_R12, AR8030_LDPC_R34, AR8030_LDPC_R12, AR8030_LDPC_R12, AR8030_LDPC_R12 };
/* The same above for the DSP's soft values, where the DSP gives up too (words_kernel.py) */
static const int k_ldpc_hopeless[] = { [AR8030_LDPC_R12] = 440, [AR8030_LDPC_R34] = 260 };
#define FPVOS_PART_HEADER     5u     /* a block's parts (two at MCS 6, else one): this, contents, CRC-16 */
#define FPVOS_PART_CRC        2u
#define FPVOS_DATA_MAX        (8 * AR8030_LDPC_K)  /* data bits in a block, MCS 6 */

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

/* One burst on its way through the demodulator: its samples, scratch and result. The demodulation
 * (burst_demod) touches nothing else that changes, so bursts can be demodulated in parallel;
 * everything with a memory (rhythm, the video stream) follows in burst_finish, in order. */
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

    int          from_bins; /* bins[] came from the DSP: eps_in is taken out of them, symbol 0 is where it was ordered */
    float        eps_in;
    int          from_soft; /* the DSP has equalised them too: bins[] holds the tones, [27][AR8030_TONES_5M] of ar8030_ci16 */
    uint32_t     soft_got;  /* symbols, a bit each */
    ar8030_ci16  soft_h[AR8030_TONES_5M], soft_by[AR8030_DL_SYMBOLS];
    int8_t       soft_signs[AR8030_TONES_5M]; /* symbol 0's, as the DSP was told */
    float        soft_scale;                  /* its shift, undone */
    int          soft_place[AR8030_DL_SYMBOLS]; /* the windows' places in the table of turns */
    ar8030_cf    soft_c[AR8030_DL_SYMBOLS]; /* the pilots' sums, the table's turns taken out */
    int          soft_twice[AR8030_DL_SYMBOLS]; /* how often the DSP doubled what it multiplied by */
    struct {
        uint32_t rate;                      /* 1 + its index, 0: nothing came */
        uint32_t failing[AR8030_PAIRS_MAX]; /* checks, a pair's later word << 16 */
        uint8_t  bits[FPVOS_WORDS_BYTES - FPVOS_WORDS_HEAD];
    }            dsp_words[2];              /* each half's, corrected on the DSP */
    ar8030_cf    sym0[2][AR8030_TONES_5M]; /* fpvos_rx's when the burst was cut out */
    int          sym0_ok[2];

    /* out */
    float        delay, drift; /* from_bins: how late the burst was (samples), carrier offset left (tones) */
    int          settled;   /* the sign is known from symbol 0 */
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
    float        soft_x[2][FPVOS_BASE_CODED]; /* base rate: each code bit's soft value */
    int          broken[2]; /* code words left wrong; -1: not known */
    unsigned     words_dsp, words_arm; /* corrected (or found right) by either */
    uint8_t      data[2][FPVOS_DATA_MAX]; /* the code words' data bits, corrected, a byte a bit */
    ar8030_cf   *Z_l1, *all_l1;

    int          done;
} burst_job;

enum { SYM0_WIDE = 0, SYM0_BASE }; /* the base rate is received one carrier off the faster ones */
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
    uint16_t              u_data[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    int                   last_kcfo; /* integer carrier offset of the last locked burst (tones) */

    /* Optional external layouts (loaded if assets_dir provided) */
    ar8030_base_layout    l1;
    int                   l1_ok;
    ar8030_cf             sym0[2][AR8030_TONES_5M]; /* symbol 0 as learnt, by SYM0_*: it settles a burst's sign */
    int                   sym0_ok[2];
    int8_t                sym0_sign[AR8030_TONES_5M]; /* its signs by the pilots', 0: not used; for the DSP */
    int                   sym0_known;
    unsigned              sym0_ver;       /* goes up when they change */
    ar8030_wide_layout    wide[FPVOS_WIDE_RATE_COUNT];
    int                   wide_ok[FPVOS_WIDE_RATE_COUNT];
    ar8030_ldpc_map       ldpc_map[FPVOS_LDPC_SETS];
    int                   ldpc_ok[FPVOS_LDPC_SETS];
    uint8_t              *ldpc_flip[FPVOS_LDPC_SETS]; /* [2 blocks][the map's bits]: is it received inverted? */
    ar8030_words_tab     *words_tab[FPVOS_WIDE_RATE_COUNT]; /* for soft values from the DSP */
    uint32_t              maps_at;        /* where the DSP finds them, 0: it does not correct */
    uint32_t              rate_seen, turn_rate[4]; /* 1 + the last burst's, 0: none yet; as the DSP was told */
    uint8_t               scrambler[FPVOS_DATA_MAX];

    /* Base rate: where in its half of the burst (symbol * AR8030_TONES_5M + tone) each of the 4608 code bits is, by data
     * tone, and whether the tone's second copy of it is inverted (-1), not (1) or not known (0). The base rate is received
     * one carrier off the faster ones: two of their data tones a symbol are out of its sight. */
    uint16_t              base_at[2][FPVOS_BASE_CODED];
    int8_t                base_copy[2][FPVOS_BASE_CODED];
    uint8_t               signs[2][2 * FPVOS_BASE_CODED]; /* ar8030_tone_signs() of the data tones: in phase, quadrature */

    /* MAC sequence numbers: the newest taken, and which of the 32 up to it (bit 0: itself) */
    int                   have_mac_seq;
    uint8_t               mac_seq;
    uint32_t              mac_seen;

    /* Recent delivered payloads (duplicate filter without the error correction's maps) */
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

    /* The DSP transforms the symbols (fpvos_rx_use_bins): it is told where they are, from the rhythm, and the carrier
     * offset, from the bursts before. Samples come until the rhythm and the offset are known, and again when they get lost. */
    int                   bins_wanted, bins_ordered, bins_live;
    int                   turn_soft[4];  /* that table takes it to soft values */
    unsigned              turn_ver[4];   /* with these signs of symbol 0 */
    int8_t                turn_signs[4][AR8030_TONES_5M];
    unsigned              soft_lost;     /* bursts in a row whose soft values made no sense */
    unsigned              bins_since;    /* slots since the last order */
    unsigned              bins_silent;   /* slots without bins since */
    double                cfo;           /* the bursts' carrier offset, whole tones included */
    unsigned              cfo_n;
    uint32_t              turn_tag;      /* the table ordered last; those before by tag */
    float                 turn_eps[4];
    int                   turn_kcfo[4];
    int                   want_turn, want_plan;
    int32_t               plan_q8;
    uint32_t              plan_seq;
    int                   bins_open;     /* a burst is being put together in cur */
    int                   bins_soft;     /* of soft values */
    unsigned              bins_have;     /* its symbols so far */
    uint32_t              bins_burst;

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
    const int fresh = ar8030_osd_push(&rx->osd, data, len);
    rx->stats.osd_screens = rx->osd.screen.count;
    if (fresh && rx->cfg.on_osd) rx->cfg.on_osd(&rx->osd.screen, rx->cfg.cb_ctx);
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

/* One block's code words, corrected where they need it: their data bits to job->data. Returns how many are left wrong. */
static int ldpc_correct_block(const fpvos_rx *rx, burst_job *job, int blk, size_t bbits_len) {
    const ar8030_ldpc_map *map = &rx->ldpc_map[job->rate];
    const ar8030_ldpc_rate code = k_ldpc_code[job->rate];
    const size_t data = (size_t)(AR8030_LDPC_N - ar8030_ldpc_checks(code));
    const uint8_t *flip = rx->ldpc_flip[job->rate] + (size_t)(blk * map->words) * AR8030_LDPC_N;
    const int8_t *soft = job->ss[blk];
    const uint8_t *bb = job->bb[blk];
    int broken = 0;

    /* Soft value * 2 + hard bit, side by side: each is fetched only once while the code words are gathered from all
     * over the block. The last one stands for bits outside. */
    int16_t both[AR8030_DL_DATA_SYMBOLS / 2u * AR8030_WIDE_DATA_TONES * 4u + 1u];
    if (bbits_len > sizeof both / sizeof *both - 1u) return map->words;
    for (size_t i = 0u; i < bbits_len / 8u; i++) {
        for (int b = 0; b < 8; b++) both[8u * i + (size_t)b] = (int16_t)(soft[8u * i + (size_t)b] * 2 + ((bb[i] >> (7 - b)) & 1));
    }
    both[bbits_len] = 0;

    for (int w = 0; w < map->words; w++, flip += AR8030_LDPC_N) {
        const uint16_t *wmap = map->map + (size_t)w * AR8030_LDPC_N;
        uint8_t bits[AR8030_LDPC_N];
        int16_t got[AR8030_LDPC_N];
        for (int k = 0; k < AR8030_LDPC_N; k++) got[k] = both[wmap[k] < bbits_len ? wmap[k] : bbits_len];
        for (int k = 0; k < AR8030_LDPC_N; k++) bits[k] = (uint8_t)(got[k] & 1) ^ flip[k];
        const int off = ar8030_ldpc_syndrome_at(code, bits, NULL, NULL);
        if (off > FPVOS_LDPC_HOPELESS) {
            broken++;
        } else if (off > 0) {
            int16_t llr[AR8030_LDPC_N];
            uint8_t dec[AR8030_LDPC_N];
            for (int k = 0; k < AR8030_LDPC_N; k++) {
                /* soft > 0 means bit 1; the decoder expects > 0 = bit 0 */
                const int16_t v = (int16_t)(got[k] >> 1);
                llr[k] = flip[k] ? v : (int16_t)-v;
            }
            if (ar8030_ldpc_decode_word_at(code, llr, NULL, 0, dec, NULL) == 0) memcpy(bits, dec, sizeof bits);
            else broken++;
        }
        memcpy(job->data[blk] + (size_t)w * data, bits, data);
    }
    return broken;
}

static int8_t soft_clamp(float x) {
    return (int8_t)(x > 127.0f ? 127.0f : x < -127.0f ? -127.0f : x);
}

/* Base rate: a burst's code bits by their soft values, then corrected. At MCS -1 the upper half of a symbol's data tones
 * repeats the lower one, but for the signs, and is added. */
static void base_words(const fpvos_rx *rx, burst_job *job, float x[2][FPVOS_BASE_CODED]) {
    enum { HALF = AR8030_WIDE_DATA_TONES / 2 };
    int same = 0, seen = 0;
    for (int blk = 0; blk < 2; blk++) {
        const uint8_t *sign = rx->signs[0] + blk * FPVOS_BASE_CODED;
        for (int j = 0; j < FPVOS_BASE_CODED; j += j % HALF == HALF - 1 ? HALF + 1 : 1) {
            const float both = x[blk][j] * x[blk][j + HALF];
            seen += both != 0.0f;
            same += both != 0.0f && (both < 0.0f) == (sign[j] != sign[j + HALF]);
        }
    }
    job->rate = same > seen - seen / 4 && rx->ldpc_ok[FPVOS_LDPC_SLOW] ? FPVOS_LDPC_SLOW : FPVOS_LDPC_BASE;
    const int slow = job->rate == FPVOS_LDPC_SLOW, n = slow ? FPVOS_BASE_CODED / 2 : FPVOS_BASE_CODED;
    for (int blk = 0; blk < 2; blk++) {
        const uint8_t *sign = rx->signs[0] + blk * FPVOS_BASE_CODED;
        memset(job->bb[blk], 0, (size_t)n / 8u);
        for (int i = 0; i < n; i++) {
            const int j = slow ? i / HALF * AR8030_WIDE_DATA_TONES + i % HALF : i;
            float v = x[blk][j];
            if (slow) v += sign[j] != sign[j + HALF] ? -x[blk][j + HALF] : x[blk][j + HALF];
            job->ss[blk][i] = soft_clamp(v);
            if (v > 0.0f) job->bb[blk][i >> 3] |= (uint8_t)(0x80u >> (i & 7));
        }
        job->broken[blk] = ldpc_correct_block(rx, job, blk, (size_t)n);
    }
}

/* Base rate: the code bits of a burst, both copies of each added up, then corrected. */
static void base_correct(const fpvos_rx *rx, burst_job *job, const float sure[AR8030_TONES_5M]) {
    float (*x)[FPVOS_BASE_CODED] = job->soft_x;
    float mean = 1e-20f;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) mean += sure[i] / (float)AR8030_TONES_5M;
    for (int blk = 0; blk < 2; blk++) {
        for (int s = 0; s < 12; s++) {
            const ar8030_cf *z = job->all_l1 + (blk * 12 + s) * (int)AR8030_TONES_5M;
            float power = 1e-20f;
            for (int t = 0; t < (int)AR8030_TONES_5M; t++) power += z[t].re * z[t].re + z[t].im * z[t].im;
            const float gain = 32.0f * sqrtf((float)AR8030_TONES_5M / (2.0f * power));
            for (int j = s * AR8030_WIDE_DATA_TONES; j < (s + 1) * AR8030_WIDE_DATA_TONES; j++) {
                const uint16_t at = rx->base_at[blk][j];
                x[blk][j] = 0.0f;
                if (at == 0xffffu) continue;
                const ar8030_cf v = z[at - s * (int)AR8030_TONES_5M];
                const float one = job->turned ? -v.im : v.re, two = job->turned ? v.re : v.im;
                const float w = sure[at % AR8030_TONES_5M] / mean;
                x[blk][j] = (one + (float)rx->base_copy[blk][j] * two) * gain * (w > 2.0f ? 2.0f : w);
            }
        }
    }
    base_words(rx, job, x);
}

/* The data tones' signs, and where the base rate's code bits are: on the same tones, one carrier down. */
static void data_tones_init(fpvos_rx *rx) {
    uint16_t *data = rx->u_data;
    ar8030_gen_pilots_5m(NULL, NULL, data);
    ar8030_tone_signs(data, AR8030_WIDE_DATA_TONES, rx->signs[0], rx->signs[1]);
    ar8030_data_scrambler(rx->scrambler, sizeof rx->scrambler);
    if (!rx->l1_ok) return;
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

/* A rate's map, and which of its bits come inverted: by the tone's sign, and the data bits all of them. */
static int ldpc_set_load(fpvos_rx *rx, size_t r, const char *path) {
    ar8030_ldpc_map *map = &rx->ldpc_map[r];
    if (ar8030_ldpc_map_load(map, path) != 0) return -1;
    const size_t n = (size_t)map->words * AR8030_LDPC_N, data = (size_t)(AR8030_LDPC_N - ar8030_ldpc_checks(k_ldpc_code[r]));
    const size_t per_tone = r == FPVOS_LDPC_BASE || r == FPVOS_LDPC_SLOW ? 1u : k_ldpc_mcs[r] == 6 ? 4u : 2u;
    uint8_t *flip = rx->ldpc_flip[r] = malloc(2u * n);
    if (!flip || (size_t)map->words * data > FPVOS_DATA_MAX) return -1;
    for (size_t i = 0u; i < 2u * n; i++) {
        const size_t at = map->map[i % n], blk = i / n;
        size_t tone = at / per_tone, bit = at % per_tone;
        if (r == FPVOS_LDPC_SLOW) tone = at / (AR8030_WIDE_DATA_TONES / 2) * AR8030_WIDE_DATA_TONES + at % (AR8030_WIDE_DATA_TONES / 2);
        flip[i] = i % AR8030_LDPC_N < data;
        if (per_tone == 4u && bit % 2u) continue; /* 16-QAM's amplitude bits have no sign */
        if (tone < FPVOS_BASE_CODED) flip[i] ^= rx->signs[bit > 0u][blk * FPVOS_BASE_CODED + tone];
    }
    if (r < FPVOS_WIDE_RATE_COUNT) {
        ar8030_words_tab *w = rx->words_tab[r] = malloc(sizeof *w);
        if (!w || ar8030_words_table(w, map->map, map->words, k_ldpc_code[r], per_tone == 4u) != 0) return -1;
    }
    rx->ldpc_ok[r] = 1;
    return 0;
}

/* Per-symbol fourth-power common phase + linear tilt tracker for the first `n_sym` MCS 0 base-rate
 * data symbols. A symbol that was never received (all zeros) keeps the turn of the one before.
 * The fourth power cannot tell quarter turns apart, and the phase can jump in a burst's last symbols (seen with our own
 * radio transmitting soon after): the pilots, at -45 degrees when all is right, settle which quarter it is. */
static void track_l1_5m(const fpvos_rx *rx, int n_sym,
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
        float p_re = 0.0f, p_im = 0.0f, p_abs = 0.0f;
        for (int k = s * AR8030_WIDE_PILOTS; k < (s + 1) * AR8030_WIDE_PILOTS; k++) {
            const int t = shift_tone_idx(rx->u_pilots[k], -1);
            if (t < 0) continue;
            float sn, c;
            ar8030_fast_sincos(-(turn + slope * (float)ar8030_tone_5m(t)), &sn, &c);
            const float re = (y[t].re * c - y[t].im * sn) * (float)rx->u_signs[k];
            const float im = (y[t].re * sn + y[t].im * c) * (float)rx->u_signs[k];
            p_re += re;
            p_im += im;
            p_abs += sqrtf(re * re + im * im);
        }
        if (p_re * p_re + p_im * p_im > 0.25f * p_abs * p_abs) {
            const float quarter = (float)(FIQ_PI * 0.5);
            const int q = (int)nearbyintf((ar8030_fast_atan2(p_im, p_re) + 0.5f * quarter) / quarter);
            turn += (float)q * quarter;
            for (int j = 0; (q & 3) != 0 && j < N; j++) {
                const float re = zr[j], im = zi[j];
                zr[j] = (q & 3) == 1 ? im : (q & 3) == 2 ? -re : -im;
                zi[j] = (q & 3) == 1 ? -re : (q & 3) == 2 ? -im : re;
            }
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
/* Is this packet wanted? The air unit sends one again, unchanged and under the same number, when it misses our answer. */
static int mac_seq_take(fpvos_rx *rx, uint8_t seq) {
    const int ahead = (int8_t)(uint8_t)(seq - rx->mac_seq);
    if (!rx->have_mac_seq || ahead < -31) { /* first one, or the air unit has started anew */
        rx->have_mac_seq = 1;
        rx->mac_seen = 1u;
    } else if (ahead > 0) {
        rx->mac_seen = (ahead < 32 ? rx->mac_seen << ahead : 0u) | 1u;
        rx->stats.mac_missing += (uint64_t)(ahead - 1);
    } else {
        const uint32_t bit = 1u << -ahead;
        if (rx->mac_seen & bit) rx->stats.mac_resent++;
        else rx->stats.mac_late++; /* the stream has gone on without it */
        rx->mac_seen |= bit;
        return 0;
    }
    rx->mac_seq = seq;
    return 1;
}

/* A block whose code words are done: unscramble, check, and hand out the MAC packet in it. Returns 0 if it is damaged.
 * Of a damaged one the video is still used if the packet's header is whole: its slices have checksums of their own. */
static int take_block(fpvos_rx *rx, const burst_job *job, int blk, int *mac_cnt) {
    const int words = rx->ldpc_map[job->rate].words;
    const size_t n = (size_t)words * (size_t)(AR8030_LDPC_N - ar8030_ldpc_checks(k_ldpc_code[job->rate])) / 8u;
    const size_t parts = k_ldpc_mcs[job->rate] == 6 ? 2u : 1u, part = n / parts;
    int whole = job->broken[blk] == 0;

    uint8_t raw[FPVOS_DATA_MAX / 8];
    for (size_t i = 0u; i < n; i++) {
        unsigned v = 0u;
        for (size_t b = 8u * i; b < 8u * i + 8u; b++) v = v << 1 | (unsigned)(job->data[blk][b] ^ rx->scrambler[b]);
        raw[i] = (uint8_t)v;
    }
    const size_t len = (size_t)raw[0] << 8 | raw[1];
    const size_t body = part - FPVOS_PART_HEADER - FPVOS_PART_CRC;
    for (size_t k = 0u; k < parts; k++) {
        whole = whole && open8030_crc16(raw + k * part, part) == 0u;
        memmove(raw + k * body, raw + k * part + FPVOS_PART_HEADER, body);
    }
    open8030_mac_packet pkt;
    if (len > parts * body || open8030_mac_parse(raw, len, &pkt) != 0) return 0;
    if (!whole && pkt.payload_count == 0u) return 0;

    rx->stats.mac_pkts++;
    if (mac_cnt) (*mac_cnt)++;
    if (rx->cfg.on_mac) rx->cfg.on_mac(&pkt, rx->cfg.cb_ctx);
    if (pkt.payload_count == 0u) {
        /* idle: only the full control message, whose first 12 bytes the beacon callback leaves out */
        if (pkt.outband_len > 12u && rx->cfg.on_beacon) {
            rx->cfg.on_beacon(blk, pkt.outband + 12u, (size_t)pkt.outband_len - 12u, rx->cfg.cb_ctx);
        }
        return 1;
    }
    if (!mac_seq_take(rx, pkt.seq)) return whole;
    for (uint8_t i = 0u; i < pkt.payload_count; i++) {
        const open8030_payload *pl = &pkt.payloads[i];
        if (pl->port == AR8030_PORT_VIDEO) push_video_bytes(rx, pl->data, pl->length);
        else if (pl->port == AR8030_PORT_OSD && whole) push_osd_bytes(rx, pl->data, pl->length);
    }
    return whole;
}

static void decode_l1_tracked(fpvos_rx *rx, const burst_job *job,
                              int *beacon_ok_out, int *mac_cnt_out) {
    const ar8030_cf *z = job->Z_l1, *all = job->all_l1;
    const int turned = job->turned;

    for (int h = 0; h < 2; h++) {
        if (rx->ldpc_ok[FPVOS_LDPC_BASE]) {
            rx->stats.coded_blocks[job->rate]++;
            if (take_block(rx, job, h, mac_cnt_out)) {
                rx->stats.beacons_ok++;
                if (beacon_ok_out) *beacon_ok_out = 1;
            } else {
                rx->stats.coded_bad[job->rate]++;
            }
            continue;
        }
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
        if (bad > FPVOS_BAD_TONE_LIMIT) continue;

        uint8_t bits[AR8030_BASE_BLOCK_BITS / 8];
        int n_flips = job->settled ? 1 : 2;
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
            uint8_t pay[AR8030_BASE_PAYLOAD];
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
    rx->rate_seen = (uint32_t)rate_idx + 1u;
    rx->stats.words_dsp += job->words_dsp;
    rx->stats.words_arm += job->words_arm;
    const ar8030_wide_layout *w = &rx->wide[rate_idx];
    for (int blk = 0; blk < 2; blk++) {
        rx->stats.coded_blocks[rate_idx]++;
        if (rx->ldpc_ok[rate_idx]) {
            rx->stats.coded_bad[rate_idx] += !take_block(rx, job, blk, mac_cnt_out);
            continue;
        }
        rx->stats.coded_bad[rate_idx]++;
        if (job->bad[blk] > FPVOS_BAD_TONE_LIMIT) continue; /* too many doubtful tones */
        uint8_t pay[AR8030_WIDE_MAX_PAYLOAD];
        size_t plen = ar8030_wide_layout_apply(w, blk, job->bb[blk], pay);
        if (plen > 0u) route_block_payload(rx, pay, plen, mac_cnt_out);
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

static void turn_over(ar8030_cf *y, size_t n) {
    for (size_t i = 0u; i < n; i++) {
        y[i].re = -y[i].re;
        y[i].im = -y[i].im;
    }
}

/* Turn the equalised symbols by 180 degrees if symbol 0 disagrees with the one learnt. Returns 0 if it says nothing:
 * none is learnt yet, the air unit is another one (the symbol belongs to the pair), or it is missing here. */
static int settle_sign(const burst_job *job, int kind, ar8030_cf *y) {
    if (!job->sym0_ok[kind]) return 0;
    const ar8030_cf *ref = job->sym0[kind];
    double match = 0.0, e_ref = 1e-20, e_y = 1e-20;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        match += (double)(ref[i].re * y[i].re + ref[i].im * y[i].im);
        e_ref += (double)(ref[i].re * ref[i].re + ref[i].im * ref[i].im);
        e_y += (double)(y[i].re * y[i].re + y[i].im * y[i].im);
    }
    if (match * match < FPVOS_SYM0_MATCH * FPVOS_SYM0_MATCH * e_ref * e_y) return 0;
    if (match < 0.0) turn_over(y, (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M);
    return 1;
}

/* A burst whose data were right shows what symbol 0 looks like. */
static void learn_sym0(fpvos_rx *rx, const burst_job *job, int kind, const ar8030_cf *y) {
    double e = 0.0;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) e += (double)(y[i].re * y[i].re + y[i].im * y[i].im);
    if (e < 0.5 * (double)AR8030_TONES_5M) return; /* missing: half the tones at twice the power are the rule */
    const float w = job->settled ? 0.125f : 1.0f;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        rx->sym0[kind][i].re += w * (y[i].re - rx->sym0[kind][i].re);
        rx->sym0[kind][i].im += w * (y[i].im - rx->sym0[kind][i].im);
    }
    rx->sym0_ok[kind] = 1;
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

/* Symbol 0's signs, as the DSP needs them: against the pilots'. The symbols of a burst that was decoded show them. */
static void learn_signs(fpvos_rx *rx, const burst_job *job) {
    const ar8030_cf *y = job->Y_eq;
    int8_t sign[AR8030_TONES_5M];
    float along = 0.0f;
    int n = 0;
    for (int s = 0; s < 4; s++) {
        for (int j = s * AR8030_WIDE_PILOTS; j < (s + 1) * AR8030_WIDE_PILOTS; j++) {
            along += y[(s + 3) * (int)AR8030_TONES_5M + rx->u_pilots[j]].re * (float)rx->u_signs[j];
        }
    }
    if (!job->full || fabsf(along) < 0.7f * 4.0f * (float)AR8030_WIDE_PILOTS) return;
    for (int t = 0; t < (int)AR8030_TONES_5M; t++) {
        const float v = along < 0.0f ? -y[t].re : y[t].re;
        sign[t] = (int8_t)(fabsf(v) > 0.7f ? (v > 0.0f ? 1 : -1) : 0);
        n += sign[t] != 0;
    }
    if (n != (int)AR8030_TONES_5M / 2) return;
    rx->sym0_ver += memcmp(rx->sym0_sign, sign, sizeof sign) != 0;
    memcpy(rx->sym0_sign, sign, sizeof sign);
    rx->sym0_known = 1;
}

/* A base rate burst's soft values, taken from the DSP's tones: in the pilots' frame each bit is on I or on Q alone, by its
 * pattern. Weaker symbols count less.
 * `tilt`: take out what the pilots show of a slope over the carriers. */
static void base_soft(const fpvos_rx *rx, burst_job *job, int tilt) {
    enum { N = AR8030_TONES_5M, D = AR8030_WIDE_DATA_TONES, P = AR8030_WIDE_PILOTS, S = AR8030_DL_DATA_SYMBOLS };
    const ar8030_ci16 (*z)[N] = (const ar8030_ci16 (*)[N])(const void *)job->bins;
    const uint16_t *data = rx->u_data;
    float size[S], usual[S], slope = 0.0f;
    for (int s = 0; s < S; s++) {
        const ar8030_cf c = job->soft_c[s + 3];
        float v = c.re * c.re + c.im * c.im;
        int k = s;
        size[s] = v;
        for (; k > 0 && usual[k - 1] > v; k--) usual[k] = usual[k - 1];
        usual[k] = v;
    }
    for (int s = 0; s < S; s++) {
        const int blk = s / (S / 2), row = s % (S / 2);
        const ar8030_ci16 by = job->soft_by[s + 3], *x = z[s + 3];
        /* An outer point of a tone of mean strength, in the DSP's units */
        const float one = sqrtf(size[s] * (float)(by.i * by.i + by.q * by.q)) / (32768.0f * (float)P);
        const float weight = size[s] < usual[S / 2] ? size[s] / usual[S / 2] : 1.0f;
        const float unit = 32.0f * 3.16227766f, scale = one > 0.0f ? unit * weight / one : 0.0f;
        float re[D], im[D];
        if (tilt && one > 0.0f) {
            float num = 0.0f, den = 0.0f;
            for (int j = s * P; j < (s + 1) * P; j++) {
                const float at = (float)ar8030_tone_5m(rx->u_pilots[j]);
                num += at * (float)(x[rx->u_pilots[j]].q * rx->u_signs[j]);
                den += at * at;
            }
            slope += 0.4f * (num / (den * one) - slope);
        }
        for (int j = 0; j < D; j++) {
            re[j] = (float)x[data[s * D + j]].i * scale;
            im[j] = (float)x[data[s * D + j]].q * scale;
        }
        for (int j = 0; tilt && j < D; j++) {
            const float a = slope * (float)ar8030_tone_5m(data[s * D + j]), r = re[j] + im[j] * a;
            im[j] -= re[j] * a;
            re[j] = r;
        }
        float *x1 = job->soft_x[blk] + row * D;
        const int8_t *copy = rx->base_copy[blk] + row * D;
        for (int j = 0; j < D; j++) x1[j] = 0.45f * (copy[j] > 0 ? im[j] : copy[j] < 0 ? re[j] : 0.0f);
    }
}

/* A faster rate's blocks: what the DSP has corrected already, the rest here from its soft values. Returns the words left wrong. */
static int words_correct(const fpvos_rx *rx, burst_job *job) {
    const ar8030_ci16 (*z)[AR8030_TONES_5M] = (const ar8030_ci16 (*)[AR8030_TONES_5M])(const void *)job->bins;
    const ar8030_words_tab *tab = rx->words_tab[job->rate];
    const ar8030_ldpc_rate code = k_ldpc_code[job->rate];
    const int words = 2 * tab->pairs, data = AR8030_LDPC_N - ar8030_ldpc_checks(code);
    for (int blk = 0; blk < 2; blk++) {
        unsigned left = (1u << words) - 1u;
        if (job->dsp_words[blk].rate == job->rate + 1u) {
            ar8030_words_bits(job->dsp_words[blk].bits, code, tab->pairs, job->data[blk]);
            for (int p = 0; p < tab->pairs; p++) {
                const uint32_t f = job->dsp_words[blk].failing[p];
                if (!(f & 0xffffu)) left &= ~(1u << p);
                if (!(f >> 16)) left &= ~(1u << (p + tab->pairs));
            }
            job->words_dsp += (unsigned)(words - __builtin_popcount(left));
        }
        if (left) {
            int16_t llr[2 * AR8030_PAIRS_MAX][AR8030_LDPC_N];
            const int first = 3 + blk * AR8030_HALF_SYMS;
            ar8030_soft_words(tab, blk, z + first, job->soft_by + first, job->soft_twice + first, job->soft_h, llr);
            for (int w = 0; w < words; w++) {
                uint8_t bits[AR8030_LDPC_N];
                if (!(left >> w & 1u)) continue;
                for (int i = 0; i < AR8030_LDPC_N; i++) bits[i] = llr[w][i] < 0;
                const int off = ar8030_ldpc_syndrome_at(code, bits, NULL, NULL);
                if (off == 0 || (off <= k_ldpc_hopeless[code] && ar8030_ldpc_decode_word_at(code, llr[w], NULL, 0, bits, NULL) == 0)) {
                    left &= ~(1u << w);
                    job->words_arm++;
                }
                memcpy(job->data[blk] + w * data, bits, (size_t)data);
            }
        }
        job->broken[blk] = __builtin_popcount(left);
    }
    return job->broken[0] + job->broken[1];
}

/* Back to bins: the DSP's channel was wrong, as symbol 0 was not the one it had been told of (the air unit has one for
 * idling and one for a link). What it multiplied by is known, so nothing is lost. */
static void soft_undo(burst_job *job) {
    enum { N = AR8030_TONES_5M, F = AR8030_FFT_5M };
    const ar8030_ci16 (*z)[N] = (const ar8030_ci16 (*)[N])(const void *)job->bins;
    const int k = job->kcfo - 1;
    const double e = (double)job->eps_in + k;
    ar8030_cf *x = job->S_tmp;
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++, x += N) {
        /* A data symbol's own turn is in the pilots' sum; the header's is taken out on the DSP */
        const double at = s * (int)AR8030_SYM_5M, a = 2.0 * FIQ_PI * k * (at + (int)AR8030_CP_5M / 2) / F -
                                                      (s < 3 ? 0.0 : 2.0 * FIQ_PI * e * (at - job->soft_place[s]) / F);
        const ar8030_ci16 by = s < 3 ? (ar8030_ci16){ 16384, 0 } : job->soft_by[s];
        const float n2 = (float)(by.i * by.i + by.q * by.q);
        const float g = n2 > 0.0f ? 1073741824.0f * AR8030_BINS_SCALE * job->soft_scale / n2 : 0.0f;
        const float c = (float)cos(a) * g, i = (float)sin(a) * g, tr = by.i * c - by.q * i, ti = by.i * i + by.q * c;
        for (int t = 0; t < N; t++) {
            const ar8030_ci16 h = job->soft_h[t], v = z[s][t];
            const float w = 1.0f / ((float)(h.i * h.i + h.q * h.q) + 1.0f);
            const float hr = ((float)h.i * tr - (float)h.q * ti) * w, hi = ((float)h.i * ti + (float)h.q * tr) * w;
            const float sg = s ? 1.0f : job->soft_signs[t] < 0 ? -1.0f : 1.0f;
            x[t].re = ((float)v.i * hr - (float)v.q * hi) * sg;
            x[t].im = ((float)v.i * hi + (float)v.q * hr) * sg;
        }
    }
    memset(job->bins, 0, (size_t)AR8030_DL_SYMBOLS * F * sizeof *job->bins);
    for (int t = 0; t < N; t++) {
        const int tone = ar8030_tone_5m(t);
        const double a = -2.0 * FIQ_PI * tone * (int)(AR8030_CP_5M / 2u) / F; /* those windows begin in the prefix */
        const float c = (float)cos(a), i = (float)sin(a);
        for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
            const ar8030_cf v = job->S_tmp[s * N + t];
            ar8030_cf *o = &job->bins[s * F + ((tone + k) & (F - 1))];
            o->re = v.re * c - v.im * i;
            o->im = v.re * i + v.im * c;
        }
    }
}

/* A burst the DSP has equalised (op 3 with a table for soft values). Returns 0 if the ARM is to do it over, from its bins. */
static int soft_demod(const fpvos_rx *rx, burst_job *job) {
    enum { N = AR8030_TONES_5M, P = AR8030_WIDE_PILOTS, S = AR8030_DL_DATA_SYMBOLS, APART = 6 };
    const ar8030_ci16 (*z)[N] = (const ar8030_ci16 (*)[N])(const void *)job->bins;
    job->detected = 1;
    job->used_alt = 0;
    job->cp_coh = 0.0;
    job->eps = job->eps_in;
    job->best_o = FPVOS_GATE_SYM0;
    job->dsoff = -(int)AR8030_DL_HDR_SYMBOLS;
    job->avail = (int)AR8030_DL_SYMBOLS;
    job->bad[0] = job->bad[1] = 0;

    /* Is it one of the air unit's: symbol 0 along its signs, the pilots along theirs */
    double along = 0.0, all = 1.0, p_along = 0.0, p_all = 1.0, er = 0.0, ei = 0.0, hr = 0.0, hi = 0.0;
    for (int t = 0; t < N; t++) {
        along += (double)z[0][t].i;
        all += sqrt((double)(z[0][t].i * z[0][t].i + z[0][t].q * z[0][t].q));
    }
    for (int j = 0; j < S * P; j++) {
        const ar8030_ci16 v = z[j / P + 3][rx->u_pilots[j]];
        p_along += (double)(v.i * rx->u_signs[j]);
        p_all += sqrt((double)(v.i * v.i + v.q * v.q));
    }
    job->pcoh = (float)(p_along / p_all);
    if ((job->soft_got & 7u) != 7u) return 1; /* no header, no channel */
    if (along < 0.75 * all || job->pcoh < 0.70f) return 0;
    job->locked = 1;
    for (int t = 0; t + 1 < N; t++) { /* the channel's slope over the carriers */
        if (t == N / 2 - 1) continue;
        const ar8030_ci16 a = job->soft_h[t], b = job->soft_h[t + 1];
        hr += (double)b.i * a.i + (double)b.q * a.q;
        hi += (double)b.q * a.i - (double)b.i * a.q;
    }
    job->delay = (float)(-atan2(hi, hr) * AR8030_FFT_5M / (2.0 * FIQ_PI));
    for (int s = 3; s + APART < (int)AR8030_DL_SYMBOLS; s++) { /* the pilots' turn from symbol to symbol */
        const ar8030_cf a = job->soft_c[s], b = job->soft_c[s + APART];
        er += (double)(b.re * a.re + b.im * a.im);
        ei += (double)(b.im * a.re - b.re * a.im);
    }
    job->drift = (float)(atan2(ei, er) * AR8030_FFT_5M / (2.0 * FIQ_PI * APART * AR8030_SYM_5M));
    if (job->soft_got != (1u << AR8030_DL_SYMBOLS) - 1u && __builtin_popcount(job->soft_got) < (int)AR8030_DL_SYMBOLS * 3 / 4) return 1;
    job->full = 1;

    /* The rate: at the base rate the tones lie on one axis each, else the two header symbols name it */
    long on = 1, off = 1;
    for (int b = 0; b < 2; b++) {
        for (int j = 0; j < FPVOS_BASE_CODED; j++) {
            const int copy = rx->base_copy[b][j], s = b * (S / 2) + j / AR8030_WIDE_DATA_TONES;
            if (!copy) continue;
            const ar8030_ci16 v = z[s + 3][rx->u_data[b * FPVOS_BASE_CODED + j]];
            on += abs(copy > 0 ? v.q : v.i);
            off += abs(copy > 0 ? v.i : v.q);
        }
    }
    job->settled = 1;
    job->turned = 0;
    if (on > 2 * off) {
        job->kind = JOB_BASE;
    } else {
        const ar8030_wide_layout *cand[FPVOS_WIDE_RATE_COUNT];
        size_t cand_idx[FPVOS_WIDE_RATE_COUNT], n_cand = 0u;
        ar8030_cf head[2 * N];
        int sign = 1;
        for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
            if (!rx->wide_ok[r]) continue;
            cand[n_cand] = &rx->wide[r];
            cand_idx[n_cand++] = r;
        }
        for (int t = 0; t < 2 * N; t++) {
            head[t].re = (float)z[1 + t / N][t % N].i;
            head[t].im = 0.0f;
        }
        const int sel = n_cand ? ar8030_select_wide_layout(cand, n_cand, head, 1, &sign) : -1;
        if (sel < 0 || !rx->ldpc_ok[cand_idx[sel]]) return 0;
        job->kind = JOB_WIDE;
        job->rate = cand_idx[sel];
    }
    if (job->kind == JOB_WIDE) {
        (void)words_correct(rx, job);
        return 1;
    }
    for (int tilt = 0; tilt < 2; tilt++) {
        base_soft(rx, job, tilt);
        base_words(rx, job, job->soft_x);
        if (job->broken[0] + job->broken[1] == 0) break;
    }
    return 1;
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
    job->words_dsp = job->words_arm = 0u;

    job->delay = job->drift = 0.0f;
    if (job->from_soft) {
        if (soft_demod(rx, job)) return;
        soft_undo(job);
        job->from_soft = job->locked = job->full = 0;
        job->kind = JOB_NONE;
    }

retry_nco:
    if (job->from_bins) n_out = (size_t)FPVOS_GATE_SYM0 + (size_t)AR8030_DL_SYMBOLS * AR8030_SYM_5M;
    else if (job->resampled) n_out = load_resampled(&rx->sddc, job);
    else n_out = ar8030_ddc_run(&job->ddc, job->iq, job->n_in, job->nco_hz, 15.36e6, job->cf_buf, job->cf_cap);
    best_kcfo = 0;
    best_dsoff = 0;
    best_pcoh = 0.0f;
    if (gated) {
        int lo = FPVOS_GATE_SYM0 - FPVOS_GATE_SYNC, hi = FPVOS_GATE_SYM0 + FPVOS_GATE_SYNC;
        avail = (int)AR8030_DL_SYMBOLS;
        if (job->from_bins) {
            best_o = FPVOS_GATE_SYM0;
            eps = job->eps_in;
            cp_coh = 0.0; /* the prefixes stayed on the DSP */
            job->detected = 1;
        } else {
            if (lo < 0 || (size_t)hi + (size_t)avail * AR8030_SYM_5M > n_out) return;
            best_o = cp_search(job, lo, hi, avail - 1, &eps, &cp_coh);
            if (cp_coh < 0.3) return; /* nothing there */
            job->detected = 1;
            ar8030_symbol_bins_5m(job->cf_buf, best_o, avail, eps, job->bins);
        }
        best_dsoff = -(int)AR8030_DL_HDR_SYMBOLS;
        const int order[3] = { job->kcfo, job->kcfo - 1, job->kcfo + 1 };
        for (int ki = 0; ki < 3 && best_pcoh < 0.70f; ki++) { /* (eps wraps near half a tone) */
            ar8030_tones_from_bins_5m(job->bins, avail, order[ki], job->S_best);
            best_pcoh = ar8030_pilot_score_5m(job->S_best, avail, rx->u_pilots, rx->u_signs, -1, best_dsoff);
            best_kcfo = order[ki];
        }
        if (job->from_bins) job->pcoh = best_pcoh;
        if (job->from_bins && best_pcoh >= 0.70f) {
            ar8030_pilot_drift_5m(job->S_best, avail, rx->u_pilots, rx->u_signs, -1, best_dsoff, &job->delay, &job->drift);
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
        job->settled = settle_sign(job, SYM0_WIDE, job->Y_eq);
        sel = ar8030_select_wide_layout(cand, n_cand, job->Y_eq + AR8030_TONES_5M, job->settled, &win_sign);
    }
    if (rx->l1_ok) {
        float sure_l1[AR8030_TONES_5M];
        const ar8030_cf *l1_arr[AR8030_MAX_ANT] = { gated ? job->S_best : job->S_eq, NULL, NULL, NULL };
        if (!gated) ar8030_tones_from_bins_5m(bins, n_sym, best_kcfo, job->S_eq);
        ar8030_mrc_equalize_5m(l1_arr, noise, 1, job->Y_l1, sure_l1);
        const int settled = settle_sign(job, SYM0_BASE, job->Y_l1);
        /* The rate is only 12 header bits: a noisy base-rate burst can look like a faster one, but
         * 1600 tones settle it. */
        int n_try = (sel >= 0) ? 4 : (int)AR8030_DL_DATA_SYMBOLS;
        for (;;) {
            int tested = 0;
            track_l1_5m(rx, n_try, job->Y_l1, rx->l1.tones, job->Z_l1, job->all_l1);
            int differ = l1_differ(rx, job, n_try, &tested);
            int astray = (differ < tested - differ) ? differ : (tested - differ);
            if (tested == 0 || (have_wide && astray > tested / 4)) break; /* not the base rate */
            if (n_try == (int)AR8030_DL_DATA_SYMBOLS) {
                job->kind = JOB_BASE;
                job->turned = differ > tested / 2;
                job->settled = settled;
                if (rx->ldpc_ok[FPVOS_LDPC_BASE]) {
                    base_correct(rx, job, sure_l1);
                    if (!settled && job->broken[0] && job->broken[1]) { /* the other way round? */
                        turn_over(job->all_l1, (size_t)AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M);
                        turn_over(job->Y_l1, AR8030_TONES_5M);
                        base_correct(rx, job, sure_l1);
                    }
                }
                return;
            }
            n_try = (int)AR8030_DL_DATA_SYMBOLS;
            sel = -1;
        }
    }
    if (sel < 0) return;
    if (win_sign < 0) turn_over(job->Y_eq, (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M);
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
    if (job->from_soft) {
        rx->soft_lost = job->locked ? 0u : rx->soft_lost + 1u;
        if (rx->soft_lost >= FPVOS_SOFT_LOST) rx->sym0_known = 0; /* another air unit? learn it anew, from the symbols */
    }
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
    double onset_off = (double)ds0_off - (double)AR8030_DL_DS0_FROM_ONSET_5M + (double)job->delay;
    if (job->gated) {
        const double cfo = (double)job->eps + (double)job->drift + job->kcfo;
        if (rx->cfo_n && fabs(cfo - rx->cfo) > 0.1) rx->cfo_n = 0u; /* another transmitter */
        rx->cfo += (cfo - rx->cfo) / (rx->cfo_n < 8u ? (double)++rx->cfo_n : 8.0);
    }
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
        if (mac_cnt > 0 && !job->from_soft) learn_sym0(rx, job, SYM0_WIDE, job->Y_eq);
    } else if (job->kind == JOB_BASE) {
        burst_mcs = 0;
        decode_l1_tracked(rx, job, &beacon_ok, &mac_cnt);
        if ((beacon_ok || mac_cnt > 0) && !job->from_soft) learn_sym0(rx, job, SYM0_BASE, job->Y_l1);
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

    if ((beacon_ok || mac_cnt > 0) && job->gated && !job->from_soft) learn_signs(rx, job);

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
    job->from_bins = gated && rx->bins_open;
    job->from_soft = job->from_bins && rx->bins_soft;
    memcpy(job->sym0, rx->sym0, sizeof job->sym0);
    memcpy(job->sym0_ok, rx->sym0_ok, sizeof job->sym0_ok);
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

/* Bins mode: the burst is complete, or its slots are over. */
static void bins_close(fpvos_rx *rx) {
    if (rx->bins_have < AR8030_DL_SYMBOLS * 3u / 4u) {
        rx->stats.bursts_missing++;
    } else {
        rx->burst_len = (size_t)gate_window(rx);
        rx->burst_tick122 = rx->gate_tick;
        rx->burst_seq = rx->last_seq;
        (void)dispatch_burst(rx, 1); /* reads bins_open */
    }
    rx->bins_open = 0;
    if (rx->gate_miss >= FPVOS_GATE_MISSES) {
        jobs_reap(rx, 0u);
        rx->gate_on = 0;
        reset_burst_accum(rx);
    }
}

static int window_place(int pos, int s) {
    return ((pos + s * (int)AR8030_SYM_5M) % AR8030_SLOT_PHASES + AR8030_SLOT_PHASES) % AR8030_SLOT_PHASES;
}

/* Both return a symbol's mean power, summed over its bins. */
static double bins_take(const fpvos_rx *rx, burst_job *job, const ar8030_ci16 *v, unsigned t, int pos, unsigned k0, unsigned count) {
    const float eps = rx->turn_eps[t];
    double power = 0.0;
    for (unsigned n = 0u; n < count; n++) {
        const int s = (int)(k0 + n), at = s * (int)AR8030_SYM_5M + (int)(AR8030_CP_5M / 2u);
        const int place = window_place(pos, s);
        /* The table starts anew with each symbol: the phase it leaves, in the window's middle */
        const double mid = 0.5 * AR8030_FFT_5M;
        const double a = -2.0 * FIQ_PI * ((double)job->eps_in * (at + mid) - (double)eps * (place + mid)) / AR8030_FFT_5M;
        const float c = (float)(AR8030_BINS_SCALE * cos(a)), i = (float)(AR8030_BINS_SCALE * sin(a));
        ar8030_cf *o = job->bins + (size_t)s * AR8030_FFT_5M;
        float sum = 0.0f;
        for (int k = 0; k < (int)AR8030_FFT_5M; k++) {
            const float re = (float)v[k].i, im = (float)v[k].q;
            o[k].re = re * c - im * i;
            o[k].im = re * i + im * c;
            sum += re * re + im * im;
        }
        power += (double)sum;
        v += AR8030_FFT_5M;
    }
    return power / count;
}

static double soft_take(const fpvos_rx *rx, burst_job *job, const uint8_t *in, unsigned t, int pos, unsigned k0, unsigned count) {
    enum { N = AR8030_TONES_5M };
    ar8030_ci16 (*z)[N] = (ar8030_ci16 (*)[N])(void *)job->bins;
    const double e = (double)rx->turn_eps[t] + rx->turn_kcfo[t] - 1.0;
    for (unsigned n = 0u; n < count; n++) {
        const int s = (int)(k0 + n);
        job->soft_got |= 1u << s;
        job->soft_place[s] = window_place(pos, s);
        if (s < 3) continue;
        /* The table starts anew with each symbol; what it leaves turns the pilots' sum */
        const double a = -2.0 * FIQ_PI * e * (s * (int)AR8030_SYM_5M - job->soft_place[s]) / AR8030_FFT_5M;
        const int32_t c0 = (int32_t)rd_le32(in + 12u * n), c1 = (int32_t)rd_le32(in + 12u * n + 4u);
        const float re = (float)c0, im = (float)c1;
        const float c = (float)cos(a), i = (float)sin(a);
        job->soft_c[s].re = re * c - im * i;
        job->soft_c[s].im = re * i + im * c;
        memcpy(&job->soft_by[s], in + 12u * n + 8u, sizeof job->soft_by[s]);
        int twice = 0;
        while (twice < 6 && ((c0 >> 4) * (1 << twice) != job->soft_by[s].i || (c1 >> 4) * (1 << twice) != job->soft_by[s].q)) twice++;
        job->soft_twice[s] = twice;
        memcpy(z[s], in + FPVOS_SOFT_ROWS + n * FPVOS_SOFT_ROW, FPVOS_SOFT_ROW);
    }
    const uint8_t *w = in + FPVOS_WORDS_AT;
    const uint32_t half = rd_le32(w + 4u), last = 2u + AR8030_HALF_SYMS * (half + 1u);
    if (rd_le32(w) - 1u < FPVOS_WORDS_RATES && half < 2u && last >= k0 && last < k0 + count) {
        job->dsp_words[half].rate = rd_le32(w);
        for (unsigned p = 0u; p < AR8030_PAIRS_MAX; p++) job->dsp_words[half].failing[p] = rd_le32(w + 16u + 4u * p);
        memcpy(job->dsp_words[half].bits, w + FPVOS_WORDS_HEAD, sizeof job->dsp_words[half].bits);
    }
    if (k0 > 2u || k0 + count < 3u) return 0.0;
    double power = 0.0;
    memcpy(job->soft_h, in + FPVOS_SOFT_HEAD, sizeof job->soft_h);
    memcpy(z, in + FPVOS_SOFT_HEAD + FPVOS_SOFT_ROW, 3u * FPVOS_SOFT_ROW);
    for (int k = 0; k < N; k++) {
        const ar8030_ci16 h = job->soft_h[k];
        power += (double)(h.i * h.i + h.q * h.q);
    }
    memcpy(job->soft_signs, rx->turn_signs[t], sizeof job->soft_signs);
    job->soft_scale = (float)pow(0.5, (double)(int32_t)rd_le32(in + 4u * FPVOS_SOFT_UP));
    /* (the DSP's estimate: 2.7 times a tone of mean size) */
    return power * (double)(job->soft_scale * job->soft_scale) / (2.7 * 2.7);
}

/* A slot of symbols, or of soft values: put the burst together, as if its samples had been turned and transformed here.
 * `start`: the tick of the slot's first resampled sample. */
static void bins_slot(fpvos_rx *rx, const uint8_t *slot, int64_t start, int soft) {
    const uint8_t *step = slot + (soft ? S2_FIQ_SOFT_OFF : S2_FIQ_BINS_OFF);
    const int pos = (int)(int32_t)rd_le32(step);
    const uint32_t what = rd_le32(step + 4u), tag = rd_le32(step + 8u);
    const unsigned k0 = what & 0xffu, count = (what >> 8) & 0xffu, burst = what >> 16;
    rx->bins_live = 1;
    rx->bins_silent = 0u;
    rx->gate_open = 0;
    if (rx->bins_open && (burst != rx->bins_burst || soft != rx->bins_soft)) bins_close(rx);
    if (count && rx->bins_have && burst != rx->bins_burst && ((burst - rx->bins_burst) & 0xffffu) != 1u) {
        rx->stats.bursts_missing += ((burst - rx->bins_burst) & 0xffffu) - 1u;
    }
    if (!rx->gate_on || count == 0u) return;
    if (k0 + count > AR8030_DL_SYMBOLS || count > FPVOS_BINS_MAX || rx->turn_tag - tag > 3u) return;
    burst_job *job = rx->cur;
    if (!rx->bins_open) {
        memset(job->bins, 0, (size_t)AR8030_DL_SYMBOLS * AR8030_FFT_5M * sizeof *job->bins);
        memset(job->soft_c, 0, sizeof job->soft_c);
        memset(job->soft_by, 0, sizeof job->soft_by);
        job->soft_got = 0u;
        job->dsp_words[0].rate = job->dsp_words[1].rate = 0u;
        job->eps_in = rx->turn_eps[tag & 3u];
        rx->last_kcfo = rx->turn_kcfo[tag & 3u];
        job->ddc.peak_mid = 0;
        rx->gate_tick = start + sample_ticks(rx, pos - (int)(AR8030_CP_5M / 2u) - FPVOS_GATE_SYM0);
        rx->gate_next = rx->gate_tick + GATE_TICKS;
        rx->bins_open = 1;
        rx->bins_soft = soft;
        rx->bins_have = 0u;
        rx->bins_burst = burst;
    }
    const double power = soft ? soft_take(rx, job, slot + 64u, tag & 3u, pos, k0, count)
                              : bins_take(rx, job, (const ar8030_ci16 *)(const void *)(slot + 64u), tag & 3u, pos, k0, count);
    /* Without the samples: a burst's largest ones are some 3 times their mean */
    const int peak = (int)(3.0 * AR8030_BINS_SCALE * sqrt(0.5 * power) / AR8030_FFT_5M);
    if (peak > job->ddc.peak_mid) job->ddc.peak_mid = peak;
    if (peak > rx->stats.peak_iq) rx->stats.peak_iq = peak;
    rx->bins_have += count;
    if (k0 + count == AR8030_DL_SYMBOLS) bins_close(rx);
}

/* Tell the DSP where the symbols are, or to go back to samples. `start` as above, of slot `seq`. */
static void bins_manage(fpvos_rx *rx, uint32_t seq, int64_t start) {
    rx->bins_since++;
    if (!rx->bins_wanted || !rx->gate_on || !rx->rhythm.locked) {
        if (rx->bins_ordered || (rx->bins_live && rx->bins_since >= FPVOS_BINS_REORDER)) {
            rx->want_turn = 0;
            rx->want_plan = 1;
            rx->plan_seq = 0u;
            rx->plan_q8 = 0;
            rx->bins_ordered = 0;
            rx->bins_since = 0u;
        }
        return;
    }
    if (rx->cfo_n < FPVOS_BINS_CFO_BURSTS || rx->bins_open) return;
    const uint32_t t = rx->turn_tag & 3u;
    const int soft = rx->bins_wanted == FPVOS_RX_SOFT && rx->sym0_known && rx->l1_ok && rx->ldpc_ok[FPVOS_LDPC_BASE];
    const uint32_t rate = soft && rx->maps_at ? rx->rate_seen : 0u;
    if (!rx->bins_ordered || soft != rx->turn_soft[t] || rate != rx->turn_rate[t] || (soft && rx->sym0_ver != rx->turn_ver[t]) ||
        fabs(rx->cfo - (double)rx->turn_eps[t] - rx->turn_kcfo[t]) > FPVOS_BINS_CFO_TOL) {
        const uint32_t n = ++rx->turn_tag & 3u;
        rx->turn_kcfo[n] = (int)lround(rx->cfo);
        rx->turn_eps[n] = (float)(rx->cfo - rx->turn_kcfo[n]);
        rx->turn_soft[n] = soft;
        rx->turn_rate[n] = rate;
        rx->turn_ver[n] = rx->sym0_ver;
        memcpy(rx->turn_signs[n], rx->sym0_sign, sizeof rx->turn_signs[n]);
        rx->want_turn = 1;
    } else if (rx->bins_since < (rx->gate_miss >= 2u ? FPVOS_BINS_REORDER / 4u : FPVOS_BINS_REORDER)) {
        return;
    }
    const double at = (double)(gate_window_after(rx, start) - start) * AR8030_SLOT_OUT / (double)GRID_SLOT;
    rx->plan_seq = seq;
    rx->plan_q8 = (int32_t)lround(256.0 * (at + FPVOS_GATE_SYM0 + (double)(AR8030_CP_5M / 2u)));
    rx->want_plan = 1;
    rx->bins_ordered = 1;
    rx->bins_since = 0u;
}

void fpvos_rx_use_bins(fpvos_rx *rx, int how) {
    if (rx) rx->bins_wanted = fpvos_rx_takes_resampled(rx) ? how : FPVOS_RX_SAMPLES;
}

int fpvos_rx_maps(const fpvos_rx *rx, uint32_t out[FPVOS_MAPS_WORDS]) {
    size_t n = 0u;
    for (size_t r = 0u; rx && r < FPVOS_WIDE_RATE_COUNT; r++) {
        const size_t words = (size_t)rx->wide[r].bits_per_tone * AR8030_PAIR_IDX;
        if (!rx->ldpc_ok[r] || n + words > FPVOS_MAPS_WORDS) return -1;
        memcpy(out + n, rx->words_tab[r]->idx, words * 4u);
        n += words;
    }
    return n == FPVOS_MAPS_WORDS ? 0 : -1;
}

void fpvos_rx_use_maps(fpvos_rx *rx, uint32_t at) {
    if (rx) rx->maps_at = at;
}

int fpvos_rx_next_order(fpvos_rx *rx, fpvos_rx_order *o) {
    if (!rx || !o) return 0;
    memset(o, 0, offsetof(fpvos_rx_order, data));
    if (rx->want_turn) {
        rx->want_turn = 0;
        o->op = S2_DUPLEX_OP_TURN;
        o->a0 = rx->turn_tag;
        o->a1 = o->len = (uint32_t)sizeof o->data;
        const unsigned t = rx->turn_tag & 3u;
        const float eps = rx->turn_eps[t] + (float)(rx->turn_soft[t] ? rx->turn_kcfo[t] - 1 : 0);
        memset(o->data, 0, sizeof o->data);
        ar8030_slot_turn(&rx->sddc, eps, o->data);
        if (rx->turn_soft[t]) ar8030_soft_table(eps, rx->turn_signs[t], o->data);
        o->data[FPVOS_TAB_MAPS] = rx->maps_at;
        o->data[FPVOS_TAB_RATE] = rx->turn_rate[t];
        o->data[FPVOS_TAB_PERIOD] = (uint32_t)lround(256.0 * rx->rhythm.cycle_ticks * AR8030_SLOT_OUT / (double)GRID_SLOT);
        return 1;
    }
    if (rx->want_plan) {
        rx->want_plan = 0;
        o->op = S2_DUPLEX_OP_BINS;
        o->a0 = rx->plan_seq;
        o->a1 = (uint32_t)rx->plan_q8;
        return 1;
    }
    return 0;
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
                  j->Y_l1, j->Z_l1, j->all_l1, j->bb[0], j->bb[1], j->ss[0], j->ss[1] };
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
        ok = ok && j->bb[b] && j->ss[b];
    }
    return ok ? 0 : -1;
}

fpvos_rx *fpvos_rx_create(const fpvos_rx_config *cfg) {
    if (!cfg) return NULL;
    fpvos_rx *rx = calloc(1u, sizeof(*rx));
    if (!rx) return NULL;
    pthread_mutex_init(&rx->job_mu, NULL);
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
     * (wifi3.layout, wifi5.layout, wifi6.layout) + LDPC maps (wifi3.ldpc, wifi6.ldpc, and wifi0.ldpc and wifim1.ldpc for MCS 0 and -1). */
    if (cfg->assets_dir && *cfg->assets_dir) {
        char path[512];
        char loaded[256];
        size_t lpos = 0u;
        loaded[0] = '\0';

        snprintf(path, sizeof path, "%s/wifi.layout", cfg->assets_dir);
        if (ar8030_base_layout_load(&rx->l1, path) == 0) {
            rx->l1_ok = 1;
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
        data_tones_init(rx);
        for (size_t r = 0u; r < FPVOS_LDPC_SETS; r++) {
            const int laid = k_ldpc_mcs[r] == 5 ? 3 : k_ldpc_mcs[r]; /* MCS 5 lays its code words out like MCS 3 */
            if (laid < 0) snprintf(path, sizeof path, "%s/wifim1.ldpc", cfg->assets_dir);
            else snprintf(path, sizeof path, "%s/wifi%d.ldpc", cfg->assets_dir, laid);
            if (ldpc_set_load(rx, r, path) != 0) continue;
            lpos += (size_t)snprintf(loaded + lpos, sizeof(loaded) - lpos, "%s%s (MCS %d)", lpos ? ", " : "",
                                     strrchr(path, '/') + 1, k_ldpc_mcs[r]);
        }
        if (!rx->l1_ok) rx->ldpc_ok[FPVOS_LDPC_BASE] = 0;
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
    for (unsigned i = 0u; i < FPVOS_JOBS; i++) job_free(&rx->jobs[i]);
    if (rx->l1_ok) ar8030_base_layout_free(&rx->l1);
    for (size_t r = 0u; r < FPVOS_WIDE_RATE_COUNT; r++) {
        if (rx->wide_ok[r]) ar8030_wide_layout_free(&rx->wide[r]);
    }
    for (size_t r = 0u; r < FPVOS_LDPC_SETS; r++) {
        ar8030_ldpc_map_free(&rx->ldpc_map[r]);
        free(rx->ldpc_flip[r]);
        if (r < FPVOS_WIDE_RATE_COUNT) free(rx->words_tab[r]);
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
    if (!rx->gate_open && !rx->in_burst && !rx->bins_open) rx->grid_tick += (r < 0) ? r / 4 : r / 64;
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
        seq_tail != seq || (pay_len != S2_FIQ_PAYLOAD_BYTES &&
                            ((pay_len != S2_FIQ_DDC_BYTES && pay_len != S2_FIQ_BINS_BYTES && pay_len != S2_FIQ_SOFT_BYTES) || rx->cfg.mode_2m5))) {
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

    if (pay_len == S2_FIQ_BINS_BYTES || pay_len == S2_FIQ_SOFT_BYTES) {
        const int soft = pay_len == S2_FIQ_SOFT_BYTES;
        int64_t at = 0;
        rx->stats.slots_soft += (uint64_t)soft;
        rx->stats.slots_fresh++;
        rx->stats.slots_bins++;
        if (!rx->resampled) set_rate(rx, 1);
        jobs_reap(rx, FPVOS_JOBS);
        if (grid_place(rx, slot_tick122, &at) == 0) return 0;
        at -= AR8030_SLOT_DDC_DELAY * 8;
        bins_slot(rx, slot, at, soft);
        bins_manage(rx, seq, at);
        return 0;
    }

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
    if (rx->bins_live) { /* the DSP missed this one, or is back at samples */
        if (rx->gate_on && rx->bins_ordered && ++rx->bins_silent < FPVOS_BINS_SILENT) return 0;
        rx->bins_live = rx->bins_open = rx->bins_ordered = 0;
    }
    if (rx->bins_wanted && resampled) bins_manage(rx, seq, slot_start);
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
    if (rx->bins_open) bins_close(rx);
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
