/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_iq_rec.h — Zero-compromise IQ Blackbox wire protocol, binary file format (.iqb),
 *                  and freestanding 16-bit -> 8+8-bit saturating circular-ring IQ packer.
 *
 * Shared between:
 *   - Sparrow2 CP (624 MHz Cortex-M7, freestanding, ARMv7E-M SSAT)
 *   - Sparrow2 AP (gap-frozen DOOR2 snapshot orchestration)
 *   - Host service (service/fpvos_iq_rec.c SD-card writer + fpvos_join.c)
 *   - Offline PC replay & pipeline diagnostic tool (test/fpvos_iq_replay.c)
 *
 * File layout (FPVOS_IQ/IQ_NNNN.iqb + IQ_NNNN.json sidecar):
 *   [fpvos_iq_file_hdr (64 B)]
 *   repeated:
 *     [fpvos_iq_rec_hdr (16 B)]
 *     [payload (rec_hdr.len bytes)]:
 *       - FPVOS_IQ_REC_RXLOG: struct fpvos_iq_rxlog (128 B, every burst)
 *       - FPVOS_IQ_REC_SNAP:  struct fpvos_iq_snap_hdr (128 B) + packed 4-ant IQ payload
 *                             (ants * samples_per_ant * 2 bytes of [int8 I, int8 Q], oldest first)
 */
#ifndef FPVOS_IQ_REC_H
#define FPVOS_IQ_REC_H

#include <stddef.h>
#include <stdint.h>

/* ---- File format constants ---- */
#define FPVOS_IQ_FILE_MAGIC       0x31425149u /* "IQB1" */
#define FPVOS_IQ_FILE_VERSION     1u

#define FPVOS_IQ_REC_RXLOG        1u /* per-burst telemetry record (128 B) */
#define FPVOS_IQ_REC_SNAP         2u /* 4-antenna raw IQ burst snapshot (128 B hdr + payload) */

#define FPVOS_IQ_FMT_IQ88         1u /* [int8_t I, int8_t Q] per sample, per-ant shift[4] */
#define FPVOS_IQ_FMT_CI16         2u /* [int16_t I, int16_t Q] raw */

/* ---- Snapshot geometry (fits 2 x 60 KiB USB slots per antenna = 8 slots for 4 ants) ---- */
#define FPVOS_IQ_SLOT_SAMPLES     30720u /* 61,440 B payload per 64 KiB FIQ slot (IQ88) */
#define FPVOS_IQ_SLOT_BYTES       (FPVOS_IQ_SLOT_SAMPLES * 2u) /* 61,440 B */
#define FPVOS_IQ_SLOTS_PER_ANT    2u     /* 61,440 samples/ant: 1.37 ms @ 40 MHz, 2.74 ms @ 20 MHz */
#define FPVOS_IQ_SNAP_SAMPLES     (FPVOS_IQ_SLOT_SAMPLES * FPVOS_IQ_SLOTS_PER_ANT) /* 61,440 */
#define FPVOS_IQ_SNAP_PARTS_MAX   8u     /* 4 ants x 2 slots = 480 KiB */

/* ---- Trigger bitmask (AP -> host & host -> AP enable mask) ---- */
#define FPVOS_IQ_TRIG_FAIL        (1u << 0) /* failed LDPC half-burst or missed burst */
#define FPVOS_IQ_TRIG_WIDTH       (1u << 1) /* width change (5 <-> 10 <-> 20 <-> 40 MHz) */
#define FPVOS_IQ_TRIG_ANT_PROBE   (1u << 2) /* antenna diversity probe / switch */
#define FPVOS_IQ_TRIG_HIGH_PASS   (1u << 3) /* high LDPC pass count (near-failure margin) */
#define FPVOS_IQ_TRIG_SYM0_DROP   (1u << 4) /* symbol-0 coherence fit dropped (< 85%) */
#define FPVOS_IQ_TRIG_PERIODIC    (1u << 5) /* periodic healthy baseline snapshot (~every 2 s) */
#define FPVOS_IQ_TRIG_MANUAL      (1u << 6) /* explicit host request */
#define FPVOS_IQ_TRIG_DEFAULT     (FPVOS_IQ_TRIG_FAIL | FPVOS_IQ_TRIG_WIDTH | FPVOS_IQ_TRIG_ANT_PROBE | \
                                   FPVOS_IQ_TRIG_HIGH_PASS | FPVOS_IQ_TRIG_SYM0_DROP | FPVOS_IQ_TRIG_PERIODIC)

/* ---- USB slot header words for S2_FIQ_IQ_SNAP (in 64-byte slot header, words 0..15) ----
 *   w[0]  = seq
 *   w[1]  = S2_FIQ_MAGIC ('FIQ1')
 *   w[2]  = seq
 *   w[3]  = bb_end (122.88 MHz BB timer at DOOR2 pause)
 *   w[4]  = burst_at_q4 (symbol 0 position in ring, 1/16 samples)
 *   w[5]  = ring_wr_end (DOOR2 write offset at pause)
 *   w[6]  = S2_FIQ_IQ_SNAP | (part << 8) | (total_parts << 16) | (ant << 4) | (mhz_code)
 *           where mhz_code: 0=5, 1=10, 2=20, 3=40
 *   w[7]  = payload_bytes (FPVOS_IQ_SLOT_BYTES = 61440)
 *   w[8]  = cfo_step (int32)
 *   w[9]  = snap_id (low 16) | (trigger_mask << 16)
 *   w[10] = shift (bits 0..7) | (peak << 16) of this antenna chunk
 *   w[11] = gain_steps packed (ant0 | ant1<<8 | ant2<<16 | ant3<<24)
 *   w[12] = lna_bypass_mask (bits 0..3) | (cp_mrc_flags << 4) | (mcs_plus2 << 16) | (channel << 24)
 *   w[13] = ant_phys packed (p0 | p1<<8 | p2<<16 | p3<<24)
 *   w[14] = lane_off packed (l0 | l1<<8 | l2<<16 | l3<<24) (signed 8-bit sample offsets)
 *   w[15] = bend_word
 */
#define FPVOS_IQ_MHZ_TO_CODE(m)   ((m) == 40u ? 3u : (m) == 20u ? 2u : (m) == 10u ? 1u : 0u)
#define FPVOS_IQ_CODE_TO_MHZ(c)   ((c) == 3u ? 40u : (c) == 2u ? 20u : (c) == 1u ? 10u : 5u)

/* ---- On-disk binary headers (little-endian, fixed size, no padding ambiguity) ---- */
typedef struct {
    uint32_t magic;         /* FPVOS_IQ_FILE_MAGIC */
    uint32_t version;       /* FPVOS_IQ_FILE_VERSION */
    uint64_t start_utc_s;   /* Unix timestamp (seconds) */
    uint32_t air_addr;      /* paired air unit 32-bit address (for sym0 signs) */
    uint32_t ground_addr;   /* ground 32-bit address */
    uint32_t flags;         /* bit 0: quad, bit 1: cp_mrc, bit 2: irc, bit 3: n3 */
    uint32_t trigger_mask;  /* active FPVOS_IQ_TRIG_* mask */
    char     board[16];     /* "zv902" or "zv300" */
    uint32_t reserved[4];   /* 0 */
} fpvos_iq_file_hdr;

typedef struct {
    uint32_t type;          /* FPVOS_IQ_REC_RXLOG or FPVOS_IQ_REC_SNAP */
    uint32_t len;           /* payload bytes following this header */
    uint64_t mono_us;       /* host CLOCK_MONOTONIC microseconds */
} fpvos_iq_rec_hdr;

/* Per-burst telemetry record (128 bytes, written on EVERY burst). */
typedef struct {
    uint32_t seq;               /* USB slot sequence */
    uint32_t bb_end;            /* 122.88 MHz BB timer */
    uint8_t  mhz;               /* 5, 10, 20, 40 */
    uint8_t  channel;           /* Open8030 channel index */
    int8_t   mcs;               /* -1, 0, 3, 5, 6, 8, 10, or -99 unknown */
    uint8_t  half;              /* 0 or 1 */
    uint8_t  rate;              /* internal rate index 0..7 */
    uint8_t  pairs;             /* LDPC pairs in half-burst */
    uint8_t  failed_pairs;      /* failing pairs */
    uint8_t  passes;            /* total LDPC passes in half-burst (sat 255) */
    uint16_t overruns;          /* cumulative ring overruns (low 16) */
    uint16_t missed;            /* cumulative missed bursts (low 16) */
    uint8_t  gain_step[4];      /* per-antenna RX gain steps down */
    uint8_t  ant_phys[4];       /* active physical antenna IDs (0..5) */
    int8_t   ant_dbm[4];        /* per-antenna signal level in dBm */
    uint8_t  lna_bypass_mask;   /* bit a = ant a FEM LNA bypass active */
    uint8_t  comb_excl_mask;    /* bit a = ant a clipped/excluded */
    uint8_t  ant_probe_active;  /* 1 if antenna diversity probe active */
    uint8_t  sym0_fit_pct;      /* symbol-0 coherence % (0..100+) */
    uint16_t comb_w_q15[4];     /* per-antenna combining weight magnitude (Q15) */
    int32_t  late_q4;           /* timing error in 1/16 samples */
    int32_t  cfo_step;          /* carrier turn step (1/2^32 turn/sample) */
    int32_t  sfo_q32;           /* sample-clock offset Q32 */
    uint32_t bend_word;         /* PA compression word */
    uint32_t rx_power[2];       /* burst & quiet power telemetry */
    int16_t  tx_pwr_hdb;        /* TX power in 0.5 dBm */
    int8_t   snr_db;            /* estimated SNR in dB */
    uint8_t  flags;             /* bit 0: cp_mrc, bit 1: irc_active, bit 2: harq_used, bit 3: width_chg */
    uint8_t  pilot_size[12];    /* per-symbol pilot magnitude (0..15, 8 = nominal) */
    uint8_t  pilot_angle[12];   /* per-symbol pilot phase (1/16 turn) */
    uint32_t reserved[8];       /* 0 */
} fpvos_iq_rxlog;

/* 4-antenna raw IQ snapshot header (128 bytes, followed by ants * samples_per_ant * 2 bytes). */
typedef struct {
    uint32_t snap_id;           /* monotonic snapshot index */
    uint32_t trigger_mask;      /* FPVOS_IQ_TRIG_* bits that fired */
    uint32_t bb_end;            /* 122.88 MHz BB timer at DOOR2 pause */
    uint32_t sample_rate_hz;    /* 11200000, 22400000, or 44800000 */
    uint32_t samples_per_ant;   /* e.g. 61440 */
    uint32_t burst_at_q4;       /* symbol-0 offset from start of snapshot, in 1/16 samples */
    uint32_t ring_wr_end;       /* original DOOR2 write offset at pause */
    uint32_t air_addr;          /* air unit 32-bit address (for sym0 signs) */
    int32_t  cfo_step;          /* carrier turn step at capture */
    uint32_t bend_word;         /* PA compression word */
    uint16_t peak[4];           /* raw 16-bit max(|I|, |Q|) per antenna before packing */
    uint8_t  shift[4];          /* right-shift applied per antenna: s16 = ((int16_t)v << shift) */
    uint8_t  gain_step[4];      /* per-antenna RX gain step */
    uint8_t  ant_phys[4];       /* physical antenna IDs (0..5) */
    int8_t   lane_off[4];       /* per-antenna DOOR2 sample alignment offsets */
    uint8_t  mhz;               /* 5, 10, 20, 40 */
    uint8_t  channel;           /* Open8030 channel index */
    uint8_t  ants;              /* 1, 2, or 4 */
    uint8_t  fmt;               /* FPVOS_IQ_FMT_IQ88 */
    int8_t   mcs;               /* current MCS */
    uint8_t  lna_bypass_mask;   /* bit a = ant a FEM LNA bypass */
    uint8_t  cp_mrc_flags;      /* bit 0: cp_mrc, bit 1: irc */
    uint8_t  parts_got;         /* bitmask of received USB parts (0xff = all 8 complete) */
    uint32_t reserved[14];      /* 0 */
} fpvos_iq_snap_hdr;

typedef char fpvos_iq_file_hdr_sz[sizeof(fpvos_iq_file_hdr) == 64u ? 1 : -1];
typedef char fpvos_iq_rec_hdr_sz[sizeof(fpvos_iq_rec_hdr) == 16u ? 1 : -1];
typedef char fpvos_iq_rxlog_sz[sizeof(fpvos_iq_rxlog) == 128u ? 1 : -1];
typedef char fpvos_iq_snap_hdr_sz[sizeof(fpvos_iq_snap_hdr) == 128u ? 1 : -1];

/* ---- Freestanding 16-bit -> 8+8-bit saturating IQ packer (CP Cortex-M7 + host tests) ---- */
static inline uint32_t fpvos_iq_sat8(int32_t v) {
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
    int32_t r;
    __asm__("ssat %0, #8, %1" : "=r"(r) : "r"(v));
    return (uint32_t)r & 0xffu;
#else
    if (v < -128) v = -128;
    else if (v > 127) v = 127;
    return (uint32_t)v & 0xffu;
#endif
}

static inline uint32_t fpvos_iq_pick_shift(uint32_t peak) {
    uint32_t sh = 0u;
    while (sh < 8u && (peak >> sh) > 127u) sh++;
    return sh;
}

/* Scan max(|I|, |Q|) on every 8th sample of [scan_start, scan_start + scan_count), then pack
 * `count` samples starting at `start` into `dst` as [int8_t I, int8_t Q] pairs (oldest first).
 * Scanning the full 61,440-sample antenna burst ensures both 30,720-sample USB halves use
 * the exact same quantization shift with zero mid-burst gain discontinuity. */
static inline void fpvos_iq_pack_iq88_ring_ex(const uint32_t *ring, uint32_t ring_words,
                                              uint32_t scan_start, uint32_t scan_count,
                                              uint32_t start, uint32_t count,
                                              uint8_t *dst, uint32_t *out_shift, uint32_t *out_peak) {
    uint32_t peak = 0u;
    uint32_t idx = scan_start % ring_words;
    for (uint32_t n = 0u; n < scan_count; n += 8u) {
        const uint32_t w = ring[idx];
        int32_t iv = (int16_t)(w & 0xffffu);
        int32_t qv = (int16_t)(w >> 16);
        uint32_t ai = (uint32_t)(iv < 0 ? -iv : iv);
        uint32_t aq = (uint32_t)(qv < 0 ? -qv : qv);
        if (ai > peak) peak = ai;
        if (aq > peak) peak = aq;
        idx += 8u;
        if (idx >= ring_words) idx -= ring_words;
    }
    const uint32_t sh = fpvos_iq_pick_shift(peak);
    const uint32_t rnd = sh ? (1u << (sh - 1u)) : 0u;

    /* Pass 2: unwrap circular ring into two contiguous linear spans and pack 2 samples/word */
    uint32_t pos = start % ring_words;
    uint32_t rem = count;
    uint16_t *out16 = (uint16_t *)(void *)dst;
    while (rem > 0u) {
        uint32_t span = ring_words - pos;
        if (span > rem) span = rem;
        const uint32_t *src = ring + pos;
        uint32_t k = 0u;
        for (; k + 1u < span; k += 2u) {
            const uint32_t w0 = src[k];
            const uint32_t w1 = src[k + 1u];
            const int32_t i0 = ((int32_t)(int16_t)(w0 & 0xffffu) + (int32_t)rnd) >> sh;
            const int32_t q0 = ((int32_t)(int16_t)(w0 >> 16) + (int32_t)rnd) >> sh;
            const int32_t i1 = ((int32_t)(int16_t)(w1 & 0xffffu) + (int32_t)rnd) >> sh;
            const int32_t q1 = ((int32_t)(int16_t)(w1 >> 16) + (int32_t)rnd) >> sh;
            out16[k]     = (uint16_t)(fpvos_iq_sat8(i0) | (fpvos_iq_sat8(q0) << 8));
            out16[k + 1u] = (uint16_t)(fpvos_iq_sat8(i1) | (fpvos_iq_sat8(q1) << 8));
        }
        for (; k < span; k++) {
            const uint32_t w0 = src[k];
            const int32_t i0 = ((int32_t)(int16_t)(w0 & 0xffffu) + (int32_t)rnd) >> sh;
            const int32_t q0 = ((int32_t)(int16_t)(w0 >> 16) + (int32_t)rnd) >> sh;
            out16[k] = (uint16_t)(fpvos_iq_sat8(i0) | (fpvos_iq_sat8(q0) << 8));
        }
        out16 += span;
        rem -= span;
        pos = 0u;
    }
    if (out_shift) *out_shift = sh;
    if (out_peak) *out_peak = peak;
}

static inline void fpvos_iq_pack_iq88_ring(const uint32_t *ring, uint32_t ring_words,
                                           uint32_t start, uint32_t count,
                                           uint8_t *dst, uint32_t *out_shift, uint32_t *out_peak) {
    fpvos_iq_pack_iq88_ring_ex(ring, ring_words, start, count, start, count, dst, out_shift, out_peak);
}

/* Unpack IQ88 [int8 I, int8 Q] back to packed ci16 (low16=I, high16=Q) for replay. */
static inline void fpvos_iq_unpack_iq88(const uint8_t *src, uint32_t count, uint32_t shift, uint32_t *dst_ci16) {
    if (shift > 8u) shift = 8u;
    const int8_t *s = (const int8_t *)src;
    for (uint32_t k = 0u; k < count; k++) {
        const int16_t iv = (int16_t)((int32_t)s[2u * k] << shift);
        const int16_t qv = (int16_t)((int32_t)s[2u * k + 1u] << shift);
        dst_ci16[k] = ((uint32_t)(uint16_t)iv) | ((uint32_t)(uint16_t)qv << 16);
    }
}

#ifndef __arm__
/* ---- Host-side IQ Blackbox SD-card recorder API (service/fpvos_iq_rec.c) ---- */
typedef struct fpvos_iq_rec fpvos_iq_rec;

typedef struct {
    uint64_t rxlog_written;
    uint64_t snaps_written;
    uint64_t snaps_partial;
    uint64_t bytes_written;
    uint64_t dropped_bytes;
    uint32_t queued_max;
    uint32_t ram_bytes;
    int      active;
    int      file_num;
    char     path[384];
    char     failure[96];
} fpvos_iq_rec_stats;

/* Create background IQ writer. dir: NULL uses TG_FPVOS_IQ_REC_DIR; mount: NULL skips mount check (for tests). */
fpvos_iq_rec *fpvos_iq_rec_new(const char *dir, const char *mount, uint32_t ram_mb);
int  fpvos_iq_rec_start(fpvos_iq_rec *r, uint32_t air_addr, uint32_t ground_addr,
                        uint32_t flags, uint32_t trigger_mask, const char *board);
void fpvos_iq_rec_put_rxlog(fpvos_iq_rec *r, const fpvos_iq_rxlog *log, uint64_t mono_us);
/* Feed one incoming 64 KiB USB slot with mark S2_FIQ_IQ_SNAP; reassembles all parts and queues a snapshot. */
void fpvos_iq_rec_put_usb_slot(fpvos_iq_rec *r, const uint8_t *slot, uint64_t mono_us);
/* Directly queue a complete snapshot (used by tests and single-shot captures). */
void fpvos_iq_rec_put_snap(fpvos_iq_rec *r, const fpvos_iq_snap_hdr *hdr, const uint8_t *payload,
                           size_t payload_len, uint64_t mono_us);
void fpvos_iq_rec_stop(fpvos_iq_rec *r);
int  fpvos_iq_rec_active(const fpvos_iq_rec *r);
void fpvos_iq_rec_get_stats(fpvos_iq_rec *r, fpvos_iq_rec_stats *out);
const char *fpvos_iq_rec_take_failure(fpvos_iq_rec *r);
void fpvos_iq_rec_free(fpvos_iq_rec *r);
#endif /* !__arm__ */

#endif /* FPVOS_IQ_REC_H */
