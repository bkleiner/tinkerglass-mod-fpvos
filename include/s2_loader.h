/*
 * s2_loader.h — Volatile Sparrow2 (C5) bootloader/LK staging and stock O4 recovery.
 *
 * Loads optional volatile Cortex-M7 (AP/CP) hooks and CEVA-XC DSP record-chain
 * appendages into Sparrow2 RAM on DJI Goggles 3 (zv902, fw 01.00.1600) without
 * modifying /system, /vendor, or radio flash. Every error path or exit restores
 * DJI's stock O4 radio via s2_radio_stock().
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_S2_LOADER_H
#define FPVOS_S2_LOADER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CEVA-XC DSP boot-stub (0x73340000) record types in the 0x73200000 chain */
#define S2_DSP_REC_END   0u
#define S2_DSP_REC_PMEM  1u
#define S2_DSP_REC_DMEM  2u

/* 32-byte little-endian record header walked by the CEVA-XC boot stub. */
typedef struct {
    uint32_t type;   /* S2_DSP_REC_PMEM (1) or S2_DSP_REC_DMEM (2); 0 terminates */
    uint32_t length; /* payload bytes (multiple of 4) */
    uint32_t dst;    /* target PMEM/DMEM/SHARERAM address */
    uint32_t reserved[5];
} s2_dsp_record_hdr;

typedef struct {
    const uint8_t *ap_hook;           /* optional AP M7 volatile hook (NULL to skip) */
    size_t         ap_hook_len;
    const uint8_t *l1c_hook;          /* optional L1C M7 volatile hook @ 0x73069000 (NULL to skip) */
    size_t         l1c_hook_len;
    const uint8_t *dsp_payload;       /* optional CEVA-XC DSP PMEM/DMEM payload (NULL to skip) */
    size_t         dsp_payload_len;
    uint32_t       dsp_rec_type;      /* S2_DSP_REC_PMEM or S2_DSP_REC_DMEM */
    uint32_t       dsp_dst_addr;      /* destination address in DSP PMEM/DMEM */
    uint32_t       dsp_shm_patch_addr;/* optional 4-byte patch inside a stock type=2 SHARERAM record */
    uint32_t       dsp_shm_patch_old; /* expected stock word (verified before patching) */
    uint32_t       dsp_shm_patch_new; /* replacement word */
    int            widen_5g_band;     /* nonzero: widen 5 GHz RFIC table to 5470..5970 MHz */
} s2_load_plan;

typedef struct {
    uint32_t ap_tick;
    uint32_t bridge_version;
    uint32_t mailbox[4]; /* SHARERAM 0x733f8000..0x733f800c */
} s2_bridge_ping;

typedef struct {
    uint32_t cur_nf;        /* L1C_RF_CUR_NF (low 16 bits = freq_mhz - 3186) */
    uint32_t meta;          /* settle_ms (from tune) or ap_tick (from rx_stats) */
    uint32_t rx_power[4];   /* RXDFE_POWER(0..3): mean I^2+Q^2 over last 1 ms */
    uint32_t rx_ticks[4];   /* RXDFE_TICKS(0..3): active 1 ms window counters */
    uint32_t search_br;     /* L1C_SEARCH_BR (0xe11ae11b when held) */
    uint32_t dsp_heartbeat; /* CEVA-XC persistent worker poll counter */
} s2_rx_stats;

typedef struct {
    uint32_t ack_seq;
    uint32_t ack_status;
    uint32_t elapsed_ticks;
    uint32_t dsp_heartbeat;
} s2_dsp_job_result;

#define S2_DSP_SLOT_X       0x733a4000u
#define S2_DSP_SLOT_Y       0x733a5000u
#define S2_DSP_SLOT_Z       0x733a6000u

#define S2_DSP_JOB_CMPY     1u   /* Z = X * conj(Y) >> 11 (SHARERAM slots X/Y -> Z) */
#define S2_DSP_JOB_IQ_ENER  2u   /* Z = IQ * conj(IQ) >> 11 (IQ_RING 0x732f0000 -> Z) */
#define S2_DSP_JOB_NCO_Q15  3u   /* Z = X * conj(Y) >> 15 (Q15 NCO shift, X/Y -> Z) */
#define S2_DSP_JOB_DOT_ACC  4u   /* Z[0..15] = sum(X * conj(Y) >> 11) (64 B reduced) */
#define S2_DSP_JOB_ADD16    5u   /* Z = X + Y (16-bit complex lane add, X/Y -> Z) */
#define S2_DSP_JOB_IQ_DOT   6u   /* Z[0..15] = sum(IQ * conj(IQ) >> 11) (64 B reduced) */
#define S2_DSP_JOB_EXIT     0xffu

typedef struct {
    uint32_t dwt_arm;        /* AP Cortex-M7 DWT_CYCCNT (624.00 MHz) right before IQ_DUMP arm */
    uint32_t dwt_first_wr;   /* DWT_CYCCNT when IQ_DUMP write pointer first advanced */
    uint32_t dwt_done;       /* DWT_CYCCNT when capture completed */
    uint32_t first_wr_bytes; /* bytes already written at dwt_first_wr */
    uint32_t bb_first_wr;    /* 122.88 MHz BB timer (0x52000028) at first_wr: [31:20]=sf,[19:0]=tick */
    uint32_t bb_done;        /* 122.88 MHz BB timer (0x52000028) at capture completion */
} s2_iq_capture_meta;

#define S2_TX_FLAG_DRYRUN   0x0001u /* verify DWT trigger timing without PA/FEM TX */
#define S2_TX_SAFE_GAIN_MAX 3u      /* bottom 4 Band 4 entries (~1-4 mW bench clamp) */
#define S2_TX_BUF_BASE      0x732e0000u /* quiet SHARERAM inside TXDFE 0x73100000..0x732ffff8 DMA range */
#define S2_TX_MAX_SAMPLES   23040u      /* 1.500 ms @ 15.36 MS/s hard safety cap (92,160 B) */

typedef struct {
    uint32_t tx_buf_base;
    uint32_t tx_buf_max_bytes;
    uint32_t dwt_now;
    uint32_t ap_tick;
    uint32_t bb_now;           /* 122.88 MHz BB timer 0x52000028 ([31:20]=sf, [19:0]=tick) */
    uint32_t bb_cycle;         /* 122.88 MHz BB cycle 0x5200002c */
    uint32_t band4_tx_gain[4]; /* lowest-power 4 Band 4 TX gain codes (0x80..0x82) */
    uint32_t staged_samples;
    uint32_t bursts_done;
    uint32_t watchdog_trips;
} s2_tx_info;

typedef struct {
    uint32_t flags;
    uint32_t late;          /* 0 = on time, 1 = target already passed, 2 = timeout */
    uint32_t gain_idx;
    uint32_t target_dwt;
    uint32_t fire_dwt;
    uint32_t end_dwt;
    uint32_t gain_word;
    uint32_t bursts_done;
} s2_tx_arm_res;

/* Query our volatile AP bridge on 2ca3:1020 interface 10 (usb0bulk10). */
int s2_bridge_query_ping(s2_bridge_ping *out, int timeout_ms);
int s2_bridge_read_shm(uint32_t addr, void *out, size_t len, int timeout_ms);
int s2_bridge_write_shm(uint32_t addr, const void *data, size_t len, int timeout_ms);
int s2_bridge_tune_5g(uint32_t freq_mhz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms);
int s2_bridge_rx_stats(s2_rx_stats *out, int timeout_ms);
int s2_bridge_capture_iq(uint32_t ant_mask, void *out, size_t len, size_t *out_got, int timeout_ms);
int s2_bridge_capture_iq_timed(uint32_t ant_mask, void *out, size_t len, size_t *out_got,
                               s2_iq_capture_meta *out_meta, int timeout_ms);
int s2_bridge_dsp_job(uint32_t mode, uint32_t len_bytes, s2_dsp_job_result *out, int timeout_ms);
int s2_bridge_timers(uint32_t out[10], int timeout_ms);
int s2_bridge_tx_info(s2_tx_info *out, int timeout_ms);
int s2_bridge_tx_stage(const void *iq_ci16, size_t n_samples, int timeout_ms);
int s2_bridge_tx_arm(uint32_t flags, uint32_t gain_idx, uint32_t ant_mask,
                     uint32_t n_samples, uint32_t target_dwt, uint32_t watchdog_ms,
                     s2_tx_arm_res *out, int timeout_ms);
int s2_bridge_rf_probe(uint32_t out[32], int timeout_ms);

#define S2_FIQ_MAGIC         0x31514946u /* 'FIQ1' */
#define S2_L1C_STAT_MAGIC    0x43314c46u /* 'FL1C' */
#define S2_FIQ_SLOT_BYTES    65536u      /* 64 B hdr + 61,440 B IQ + pad + seq_tail @ 0xfffc */
#define S2_FIQ_PAYLOAD_BYTES 61440u      /* 15,360 complex int16 = 1.000 ms @ 15.36 MS/s */
#define S2_FIQ_MAX_FRAMES    4096u       /* max continuous frames per CMD_STREAM_FIQ call */

typedef struct {
    uint32_t magic;
    uint32_t ipc_calls;
    uint32_t c44b_calls;
    uint32_t iq_frames;
    uint32_t last_seq;
    uint32_t last_bb28;
    uint32_t last_msg_id;
    uint32_t last_src;
    uint32_t last_banks[4];
    uint32_t last_ant;
    uint32_t bad_banks;
    uint32_t rfc_calls;
    uint32_t rfc_idle_slots;
    uint32_t rfc_splices_ok;
    uint32_t rfc_splices_err;
    uint32_t rfc_last_bb28;
    uint32_t rfc_last_dcnt;
    uint32_t rfc_sample[6];
    uint32_t rxdfe_calls;
    uint32_t rxdfe_cfg0;
    uint32_t rxdfe_desc1c;
    uint32_t rxdfe_forced;
    uint32_t ap_tx_ok;
    uint32_t ap_tx_err;
} s2_l1c_stat;

typedef struct {
    uint32_t status;
    uint32_t exec_bb28;
    uint32_t rfc_calls;
    uint32_t rfc_idle_slots;
    uint32_t rfc_splices_ok;
    uint32_t rfc_splices_err;
} s2_rfc_splice_res;

typedef int (*s2_fiq_slot_cb)(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx);

int s2_bridge_l1c_stat(s2_l1c_stat *out, int timeout_ms);
/* Submit a one-shot slot-synchronous RFC timed-sequencer SPI program via L1C's RFC hook.
 * `target_sf`: 0 = fire on next idle 1 ms slot; `0x80000000 | sf` = fire on exact bb28 subframe. */
int s2_bridge_rfc_splice(uint32_t target_sf,
                         const uint16_t *spi_words, size_t spi_cnt,
                         const uint32_t *desc_words, size_t desc_cnt,
                         s2_rfc_splice_res *out, int timeout_ms);
/* Same as s2_bridge_rfc_splice, plus optional synchronized 144 B (36-word) TXDFE0 CFG submission. */
int s2_bridge_rfc_txdfe_splice(uint32_t target_sf,
                               const uint16_t *spi_words, size_t spi_cnt,
                               const uint32_t *desc_words, size_t desc_cnt,
                               const uint32_t txdfe_desc[36], /* NULL = RFC-only */
                               s2_rfc_splice_res *out, int timeout_ms);
/* Stream `n_frames` (1..S2_FIQ_MAX_FRAMES) consecutive 1.000 ms FIQ1 slots over async USB3,
 * invoking `cb(slot, ctx)` for each complete 65,536-byte slot as it arrives.
 * Returning nonzero from `cb` or setting `*stop != 0` aborts early. Returns 0 if all
 * `n_frames` were delivered cleanly. */
int s2_bridge_stream_fiq_cb(uint32_t ant_select, uint32_t n_frames,
                            s2_fiq_slot_cb cb, void *ctx,
                            const volatile int *stop,
                            uint32_t *out_frames, int timeout_ms);
/* Convenience wrapper collecting `n_frames` slots into a contiguous buffer. */
int s2_bridge_stream_fiq(uint32_t ant_select, uint32_t n_frames,
                         uint8_t *out_buf, size_t out_cap,
                         uint32_t *out_frames, int timeout_ms);

/* Build a 32-byte CEVA-XC record header + payload + 32-byte zero terminator into `out`.
 * Returns total bytes written, or negative on error. */
int s2_dsp_record_build(uint32_t type, uint32_t dst_addr,
                        const uint8_t *payload, size_t payload_len,
                        uint8_t *out, size_t out_cap);

/* Locate the byte offset of the 32-byte zero terminator in a CEVA-XC record chain image.
 * Returns offset (>= 0) on success, negative if malformed or unterminated. */
int s2_dsp_chain_find_end(const uint8_t *chain, size_t chain_len, int *out_records);

/* Stop dji_sdrs_agent, reset Sparrow2, stage stock firmware + volatile plan, and start.
 * Refuses to patch if expected fw 01.00.1600 words do not match. Returns 0 on success. */
int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop_flag);

/* Reset Sparrow2 and restart DJI's stock dji_sdrs_agent (restores stock O4).
 * wait != 0 waits for the stock 2ca3:1020 USB device to re-enumerate. */
int s2_radio_stock(int wait);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_S2_LOADER_H */
