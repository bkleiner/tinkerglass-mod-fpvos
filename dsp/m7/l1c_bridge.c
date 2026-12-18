/*
 * l1c_bridge.c — Volatile Sparrow2 L1C Cortex-M7 1 kHz RXDFE + RFC sequencer bridge
 * (DJI Goggles 3 zv902, fw 01.00.1600 / build 38460).
 *
 * Linked at 0x73069000 (empty L1C2 tail, MPU R8 RWX) with fixed Thumb-2 entry vectors:
 *   0x73069000: b.w fpvos_l1c_ipc_body    (BL @ 0x730572e4 -> 0x73069000)
 *   0x73069004: b.w fpvos_l1c_rfc_body    (BLLK veneer @ 0x0004d000 -> 0x73069005, BL @ 0x00017abc)
 *   0x73069008: b.w fpvos_l1c_rxdfe_body  (BLLK veneer @ 0x0004d010 -> 0x73069009, BL @ 0x0001523e)
 *
 * Design invariants (adapted from MIT helmi-mod/device/s2 primitives):
 *   - Zero .data/.bss (all state in SHARERAM 0x733f8100..0x733f83ff; save buffer @ 0x7306d000).
 *   - Tiny stack frame (L1C DSP-IPC and RFC tasks have minimal stack headroom).
 *   - Always invalidates Cortex-M7 D-cache (SCB->DCIMVAC) before reading RXDFE banks.
 *   - Always chains untouched to STOCK_L1C_DSP_IPC_SEND (0x00044535) and
 *     STOCK_L1C_RFC_COMMIT (0x0000d331), restoring the DTCM RFC request verbatim after
 *     any in-place idle-slot splice.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdint.h>

typedef void (*fn_dsp_ipc_send_t)(void *msg);
typedef void (*fn_rfc_commit_t)(void *req);
typedef int  (*fn_rxdfe_commit_t)(uint32_t path, void *cfg, void *desc);

#define STOCK_L1C_DSP_IPC_SEND  ((fn_dsp_ipc_send_t)0x00044535u)
#define STOCK_L1C_RFC_COMMIT    ((fn_rfc_commit_t)0x0000d331u)
#define STOCK_L1C_RXDFE_COMMIT  ((fn_rxdfe_commit_t)0x730192ffu)
#define M7_SCB_DCIMVAC          (*(volatile uint32_t *)0xe000ef5cu)
#define REG32(addr)             (*(volatile uint32_t *)(uintptr_t)(addr))

#define BB_TIMER_0              0x52000028u
#define RXDFE_POWER(i)          (0x52041038u + 0x1000u * (i))

#define L1C_IPC_MSG_C44A        0x0000c44au
#define L1C_IPC_MSG_C44B        0x0000c44bu
#define L1C_IPC_MSG_C44C        0x0000c44cu
#define L1C_DTCM_CUR_NF         0x20048f7cu
#define L1C_DTCM_RFIC0_CH_CACHE 0x200360bcu
#define RXDFE_POOL_MIN          0x73200000u
#define RXDFE_POOL_MAX          0x73270000u

/* Shared SHARERAM control/telemetry (0x733f8100) + one-shot RFC cmd mailbox (0x733f8200) */
#define L1C_CTRL_BASE           0x733f8100u
#define L1C_RFC_CMD_BASE        0x733f8200u
#define L1C_TXDFE_DESC_SHM      0x733f8400u /* 144 B (36-word) TXDFE0 CFG descriptor staged by AP */
#define L1C_RFC_SAVE_BASE       0x7306d000u /* L1C private save buffer for in-place RFC splice */
#define TXDFE0_WIDX_DTCM        0x2000bd80u /* L1C DTCM TXDFE0 ring write index */
#define TXDFE0_CFG_RING_DTCM    0x2000be00u /* L1C DTCM 8 x 144 B TXDFE0 CFG ring */
#define TXDFE0_DOORBELL_MMIO    0x52081064u /* TXDFE0 doorbell (requires isb; dsb) */
#define AFE_TX0_MMIO            0x48059400u /* On-die AFE TX0 DAC (stage1: 10,00,14; stage2: 04,08,80,84) */
#define L1C_STAT_MAGIC          0x43314c46u /* 'FL1C' */
#define FIQ_MAGIC               0x31514946u /* 'FIQ1' */
#define RFC_ARM_MAGIC           0x31434652u /* 'RFC1' */

#define RFC_MAX_SPI_WORDS       64u
#define RFC_MAX_DESC_WORDS      32u

/* 4-slot x 64 KiB continuous IQ ring (0x73280000..0x732bffff, 256 KiB = 4 ms; strictly below stock 0x732f7300) */
#define FIQ_RING_BASE           0x73280000u
#define FIQ_RING_SLOTS          4u
#define FIQ_SLOT_BYTES          0x10000u
#define FIQ_HDR_BYTES           64u
#define FIQ_PAYLOAD_BYTES       0xf000u
#define FIQ_SEQ_TAIL_OFF        0xfffcu

struct fpvos_l1c_shm {
    /* AP -> L1C control words (+0x00..+0x0f) */
    volatile uint32_t stream_en;      /* +0x00: FIQ_MAGIC enables 1 kHz ring copy */
    volatile uint32_t ant_select;     /* +0x04: 0..3 = fixed ant, 0xff = auto strongest */
    volatile uint32_t target_nf;      /* +0x08: Band-4 target nf (freq_mhz - 3186) to lock */
    volatile uint32_t scan_lock_cnt;  /* +0x0c: count of Band-4 scan-lock holds applied */

    /* L1C -> AP/Host telemetry (+0x10..+0x7f) */
    volatile uint32_t magic;          /* +0x10: 'FL1C' */
    volatile uint32_t ipc_calls;      /* +0x14: total calls to 0x730572e4 */
    volatile uint32_t c44b_calls;     /* +0x18: total 0xc44b calls */
    volatile uint32_t iq_frames;      /* +0x1c: completed 60 KiB ring publishes */
    volatile uint32_t last_seq;       /* +0x20: latest published FIQ1 seq */
    volatile uint32_t last_bb28;      /* +0x24: 122.88 MHz BB timer at latest 0xc44b */
    volatile uint32_t last_msg_id;    /* +0x28: most recent IPC msg_id */
    volatile uint32_t last_src;       /* +0x2c: last copied RXDFE bank addr */
    volatile uint32_t last_banks[4];  /* +0x30..+0x3f: m[7..10] bank pointers */
    volatile uint32_t last_ant;       /* +0x40: active antenna index (0..3) */
    volatile uint32_t bad_banks;      /* +0x44: count of 0xc44b without valid bank */
    volatile uint32_t rfc_calls;      /* +0x48: total 1 kHz calls to STOCK_L1C_RFC_COMMIT */
    volatile uint32_t rfc_idle_slots; /* +0x4c: count of idle RFC slots */
    volatile uint32_t rfc_splices_ok; /* +0x50: completed one-shot RFC splices */
    volatile uint32_t rfc_splices_err;/* +0x54: rejected RFC splice requests */
    volatile uint32_t rfc_last_bb28;  /* +0x58: 122.88 MHz bb28 at last RFC splice */
    volatile uint32_t rfc_last_dcnt;  /* +0x5c: last observed stock RFC desc_cnt */
    volatile uint32_t rfc_sample[6];  /* +0x60..+0x77: sample stock RFC descriptor words */
    volatile uint32_t rxdfe_calls;    /* +0x78: total RXDFE_COMMIT calls */
    volatile uint32_t rxdfe_cfg0;     /* +0x7c: *(u16*)cfg | (c[0x0f]<<16) | (c[0x11]<<24) */
    volatile uint32_t rxdfe_desc1c;   /* +0x80: RXDFE desc+0x1c (after optional rate=6 force) */
    volatile uint32_t rxdfe_forced;   /* +0x84: count of rate=6 overrides applied */
};

struct fpvos_rfc_cmd {
    volatile uint32_t arm_magic;                   /* +0x00: 'RFC1' arms one-shot; L1C clears to 0 */
    volatile uint32_t target_sf;                   /* +0x04: 0 = immediate idle slot, bit31|sf = wait sf */
    volatile uint32_t spi_cnt;                     /* +0x08: 2..64 SPI words */
    volatile uint32_t desc_cnt;                    /* +0x0c: 5..32 RFC descriptor words */
    volatile uint32_t status;                      /* +0x10: 1 = ok, 0xe000xxxx = error */
    volatile uint32_t exec_bb28;                   /* +0x14: live bb28 when RFC_COMMIT executed */
    volatile uint32_t txdfe_en;                    /* +0x18: 1 = also submit 144B TXDFE0 desc @ 0x733f8400 */
    volatile uint32_t txdfe_widx;                  /* +0x1c: ring slot index submitted */
    volatile uint32_t spi_words[RFC_MAX_SPI_WORDS];  /* +0x20..+0x11f */
    volatile uint32_t desc_words[RFC_MAX_DESC_WORDS];/* +0x120..+0x19f */
};

#define L1C_SHM     ((struct fpvos_l1c_shm *)(uintptr_t)L1C_CTRL_BASE)
#define L1C_RFC_CMD ((struct fpvos_rfc_cmd *)(uintptr_t)L1C_RFC_CMD_BASE)

static inline void dsb_sy(void) {
    __asm__ volatile("dsb sy" ::: "memory");
}

static void shm_ensure_init(struct fpvos_l1c_shm *st) {
    if (st->magic != L1C_STAT_MAGIC) {
        st->magic           = L1C_STAT_MAGIC;
        st->ipc_calls       = 0u;
        st->c44b_calls      = 0u;
        st->iq_frames       = 0u;
        st->last_seq        = 0u;
        st->last_src        = 0u;
        st->last_ant        = 0u;
        st->bad_banks       = 0u;
        st->rfc_calls       = 0u;
        st->rfc_idle_slots  = 0u;
        st->rfc_splices_ok  = 0u;
        st->rfc_splices_err = 0u;
        st->rfc_last_bb28   = 0u;
        st->rfc_last_dcnt   = 0u;
        st->rxdfe_calls     = 0u;
        st->rxdfe_cfg0      = 0u;
        st->rxdfe_desc1c    = 0u;
        st->rxdfe_forced    = 0u;
        st->scan_lock_cnt   = 0u;
    }
}

static void dcache_inv_range(uint32_t addr, uint32_t len) {
    uint32_t p = addr & ~31u;
    uint32_t end = addr + len;
    dsb_sy();
    while (p < end) {
        M7_SCB_DCIMVAC = p;
        p += 32u;
    }
    dsb_sy();
}

/* 8-word AXI burst copy (128 B/iter, ~0.29 ms for 61,440 B). */
__attribute__((noinline))
static void axi_burst_copy(uint32_t dst_addr, uint32_t src_addr, uint32_t nbytes) {
    uint32_t end = src_addr + nbytes;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r7, r8, r9}\n\t"
        "cmp   %0, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src_addr), "+r"(dst_addr)
        : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "cc", "memory"
    );
}

__attribute__((noinline, used))
void fpvos_l1c_ipc_body(void *msg) {
    uint32_t *m = (uint32_t *)msg;
    uint32_t msg_id  = m[3];
    uint32_t desc_ts = m[4];
    uint32_t b0 = m[7], b1 = m[8], b2 = m[9], b3 = m[10];
    uint32_t bb28 = REG32(BB_TIMER_0);

    struct fpvos_l1c_shm *st = L1C_SHM;
    shm_ensure_init(st);

    st->ipc_calls++;
    st->last_msg_id   = msg_id;
    st->last_bb28     = bb28;
    st->last_banks[0] = b0;
    st->last_banks[1] = b1;
    st->last_banks[2] = b2;
    st->last_banks[3] = b3;

    if (msg_id == L1C_IPC_MSG_C44B) {
        st->c44b_calls++;
        if (st->stream_en == FIQ_MAGIC) {
            uint32_t banks[4] = { b0, b1, b2, b3 };
            uint32_t sel = st->ant_select;
            uint32_t chosen_ant = 0u;
            uint32_t src = 0u;

            if (sel < 4u && banks[sel] >= RXDFE_POOL_MIN && banks[sel] <= RXDFE_POOL_MAX) {
                chosen_ant = sel;
                src = banks[sel];
            } else {
                uint32_t best_pwr = 0u;
                for (uint32_t a = 0u; a < 4u; a++) {
                    if (banks[a] < RXDFE_POOL_MIN || banks[a] > RXDFE_POOL_MAX) continue;
                    uint32_t p = REG32(RXDFE_POWER(a));
                    if (src == 0u || p > best_pwr) {
                        best_pwr = p;
                        chosen_ant = a;
                        src = banks[a];
                    }
                }
            }

            if (src != 0u) {
                uint32_t next_seq = st->last_seq + 1u;
                if (next_seq == 0u) next_seq = 1u;
                uint32_t slot_idx = (next_seq - 1u) & (FIQ_RING_SLOTS - 1u);
                uint32_t slot_base = FIQ_RING_BASE + slot_idx * FIQ_SLOT_BYTES;
                volatile uint32_t *hdr = (volatile uint32_t *)(uintptr_t)slot_base;

                hdr[0] = 0u;
                dsb_sy();

                dcache_inv_range(src, FIQ_PAYLOAD_BYTES);
                axi_burst_copy(slot_base + FIQ_HDR_BYTES, src, FIQ_PAYLOAD_BYTES);

                hdr[1]  = FIQ_MAGIC;
                hdr[2]  = next_seq;
                hdr[3]  = bb28;
                hdr[4]  = desc_ts;
                hdr[5]  = src;
                hdr[6]  = chosen_ant;
                hdr[7]  = FIQ_PAYLOAD_BYTES;
                hdr[8]  = b0;
                hdr[9]  = b1;
                hdr[10] = b2;
                hdr[11] = b3;
                hdr[12] = REG32(RXDFE_POWER(0u));
                hdr[13] = REG32(RXDFE_POWER(1u));
                hdr[14] = REG32(RXDFE_POWER(2u));
                hdr[15] = REG32(RXDFE_POWER(3u));
                REG32(slot_base + FIQ_SEQ_TAIL_OFF) = next_seq;
                dsb_sy();
                hdr[0] = next_seq;
                dsb_sy();

                st->last_seq = next_seq;
                st->last_src = src;
                st->last_ant = chosen_ant;
                st->iq_frames++;
            } else {
                st->bad_banks++;
            }
        }
    } else if (st->stream_en == FIQ_MAGIC &&
               (msg_id == L1C_IPC_MSG_C44A || msg_id == L1C_IPC_MSG_C44C)) {
        /* Suppress heavy O4 RACH/PDSCH VPU jobs while streaming continuous FIQ1 */
        return;
    }

    STOCK_L1C_DSP_IPC_SEND(msg);
}

__attribute__((noinline, used))
void fpvos_l1c_rfc_body(void *req) {
    struct fpvos_l1c_shm *st = L1C_SHM;
    shm_ensure_init(st);
    st->rfc_calls++;

    if (req != 0) {
        uint32_t *rw = (uint32_t *)req;
        uint32_t orig_dcnt_w = rw[0x710u / 4u];
        uint32_t desc_cnt = orig_dcnt_w & 0xffffu;
        st->rfc_last_dcnt = desc_cnt;
        if (st->rfc_calls <= 4u) {
            for (uint32_t i = 0u; i < 6u; i++) {
                st->rfc_sample[i] = rw[(0x410u / 4u) + i];
            }
        }

        int is_idle = (desc_cnt == 5u &&
                       rw[0x410u / 4u] == 0x383c0028u &&
                       rw[0x414u / 4u] == 0x0000000au &&
                       rw[0x418u / 4u] == 0x10000000u);
        if (is_idle) {
            st->rfc_idle_slots++;
            struct fpvos_rfc_cmd *cmd = L1C_RFC_CMD;
            if (cmd->arm_magic == RFC_ARM_MAGIC) {
                uint32_t bb28 = REG32(BB_TIMER_0);
                uint32_t tgt = cmd->target_sf;
                int fire_now = 1;
                if (tgt & 0x80000000u) {
                    uint32_t cur_sf = (bb28 >> 20) & 0x3ffu;
                    uint32_t want_sf = tgt & 0x3ffu;
                    uint32_t diff = (cur_sf - want_sf) & 0x3ffu;
                    fire_now = (diff <= 1u);
                }
                if (fire_now) {
                    uint32_t sc = cmd->spi_cnt;
                    uint32_t dc = cmd->desc_cnt;
                    if (sc < 2u || sc > RFC_MAX_SPI_WORDS ||
                        dc < 5u || dc > RFC_MAX_DESC_WORDS) {
                        cmd->status = 0xe0000001u;
                        cmd->arm_magic = 0u;
                        st->rfc_splices_err++;
                        dsb_sy();
                    } else {
                        /* Mandatory in-place save/splice/commit/restore of DTCM req */
                        volatile uint32_t *sv = (volatile uint32_t *)(uintptr_t)L1C_RFC_SAVE_BASE;
                        uint32_t orig_scnt_w = rw[0x08u / 4u];
                        for (uint32_t i = 0u; i < sc; i++) sv[i] = rw[(0x0cu / 4u) + i];
                        for (uint32_t i = 0u; i < dc; i++) sv[RFC_MAX_SPI_WORDS + i] = rw[(0x410u / 4u) + i];

                        rw[0x08u / 4u]  = (orig_scnt_w & 0xffff0000u) | sc;
                        rw[0x710u / 4u] = (orig_dcnt_w & 0xffff0000u) | dc;
                        for (uint32_t i = 0u; i < sc; i++) rw[(0x0cu / 4u) + i] = cmd->spi_words[i] & 0xffffu;
                        for (uint32_t i = 0u; i < dc; i++) rw[(0x410u / 4u) + i] = cmd->desc_words[i];
                        dsb_sy();

                        if (cmd->txdfe_en == 1u) {
                            /* Enable on-die AFE TX0 DAC digital clock/handshake (RFIC TX remains OFF!) */
                            REG32(AFE_TX0_MMIO + 0x10u) = 1u;
                            REG32(AFE_TX0_MMIO + 0x00u) = 1u;
                            REG32(AFE_TX0_MMIO + 0x14u) = 1u;
                            dsb_sy();
                            REG32(AFE_TX0_MMIO + 0x04u) = 1u;
                            REG32(AFE_TX0_MMIO + 0x08u) = 1u;
                            REG32(AFE_TX0_MMIO + 0x80u) = 1u;
                            REG32(AFE_TX0_MMIO + 0x84u) = 1u;
                            dsb_sy();

                            /* Stage 2-descriptor TXDFE0 pair (even slots = payload, odd slots = end-of-burst flush)
                             * BEFORE RFC strobe, then ring doorbell = 2 (matches hardware burst completion protocol). */
                            const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_SHM;
                            uint32_t tail[36];
                            for (uint32_t i = 0u; i < 36u; i++) tail[i] = src[i];
                            tail[1]  = (6u << 28) | (12u << 24) | (1u << 14);
                            tail[6]  = (1u << 12);
                            tail[7] |= (1u << 24) | (1u << 23);
                            tail[9] &= ~((1u << 31) | (1u << 15) | (1u << 5)); /* burst_en=0, dma=0 */
                            tail[16] |= (1u << 15) | (1u << 14) | (1u << 13) | (1u << 12) |
                                        (1u << 11) | (1u << 9) | (1u << 27) | (1u << 28);
                            tail[28] = (1u << 24) | (1u << 25) | (1u << 29);
                            tail[35] = (((src[35] >> 24) + 1u) << 24) | (0x2au << 18) | (src[35] & 0x3ffffu);

                            for (uint32_t s = 0u; s < 8u; s += 2u) {
                                volatile uint32_t *d0 = (volatile uint32_t *)(uintptr_t)(TXDFE0_CFG_RING_DTCM + s * 0x90u);
                                volatile uint32_t *d1 = (volatile uint32_t *)(uintptr_t)(TXDFE0_CFG_RING_DTCM + (s + 1u) * 0x90u);
                                for (uint32_t i = 0u; i < 36u; i++) {
                                    d0[i] = src[i];
                                    d1[i] = tail[i];
                                }
                            }
                            uint32_t widx = REG32(TXDFE0_WIDX_DTCM);
                            uint32_t next_w = widx + 2u;
                            if (next_w > 0x7ffffu) next_w &= 7u;
                            REG32(TXDFE0_WIDX_DTCM) = next_w;
                            __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
                            REG32(TXDFE0_DOORBELL_MMIO) = 2u;
                            dsb_sy();
                            cmd->txdfe_widx = widx & 7u;
                            cmd->txdfe_en = 3u; /* hold AFE_TX0 for 2 idle slots (2.0 ms), then auto power-down */
                        }

                        uint32_t exec_bb = REG32(BB_TIMER_0);
                        STOCK_L1C_RFC_COMMIT(req);

                        for (uint32_t i = 0u; i < sc; i++) rw[(0x0cu / 4u) + i] = sv[i];
                        for (uint32_t i = 0u; i < dc; i++) rw[(0x410u / 4u) + i] = sv[RFC_MAX_SPI_WORDS + i];
                        rw[0x08u / 4u]  = orig_scnt_w;
                        rw[0x710u / 4u] = orig_dcnt_w;
                        dsb_sy();

                        cmd->exec_bb28 = exec_bb;
                        cmd->status = 1u;
                        cmd->arm_magic = 0u;
                        st->rfc_last_bb28 = exec_bb;
                        st->rfc_splices_ok++;
                        dsb_sy();
                        return;
                    }
                }
            } else if (cmd->txdfe_en >= 2u) {
                /* Reverse-order AFE_TX0 power-down after the <= 1.5 ms burst has completed */
                if (cmd->txdfe_en == 2u) {
                    REG32(AFE_TX0_MMIO + 0x84u) = 0u;
                    REG32(AFE_TX0_MMIO + 0x80u) = 0u;
                    REG32(AFE_TX0_MMIO + 0x08u) = 0u;
                    REG32(AFE_TX0_MMIO + 0x04u) = 0u;
                    dsb_sy();
                    REG32(AFE_TX0_MMIO + 0x14u) = 0u;
                    REG32(AFE_TX0_MMIO + 0x00u) = 0u;
                    REG32(AFE_TX0_MMIO + 0x10u) = 0u;
                    dsb_sy();
                    cmd->txdfe_en = 0u;
                } else {
                    cmd->txdfe_en--;
                }
            }
        }
    }

    STOCK_L1C_RFC_COMMIT(req);
}

__attribute__((noinline, used))
int fpvos_l1c_rxdfe_body(uint32_t path, void *cfg, void *desc) {
    struct fpvos_l1c_shm *st = L1C_SHM;
    shm_ensure_init(st);
    st->rxdfe_calls++;
    if (cfg != 0 && desc != 0) {
        const uint8_t *c = (const uint8_t *)cfg;
        volatile uint32_t *d = (volatile uint32_t *)desc;
        uint16_t mode = (uint16_t)c[0] | ((uint16_t)c[1] << 8);
        st->rxdfe_cfg0 = (uint32_t)mode | ((uint32_t)c[0x0fu] << 16) | ((uint32_t)c[0x11u] << 24);
        /* Match Band 4 5.8 GHz 4-RX 15.36 MS/s raw IQ mode (desc+0x1c[31:29] = 6) */
        if (mode == 0x0404u && c[0x74u] == 0u && c[0x0fu] == 0u && c[0x11u] == 0u) {
            d[0x1cu / 4u] = (d[0x1cu / 4u] & 0x1fffffffu) | (6u << 29);
            st->rxdfe_forced++;
        }
        st->rxdfe_desc1c = d[0x1cu / 4u];
    }
    return STOCK_L1C_RXDFE_COMMIT(path, cfg, desc);
}

__attribute__((noinline, used))
uint32_t fpvos_l1c_scan_lock_c(const uint8_t *r4, uint32_t busy, uint32_t sb, uint32_t sl) {
    struct fpvos_l1c_shm *st = L1C_SHM;
    shm_ensure_init(st);

    uint32_t want_nf = st->target_nf & 0xffffu;
    if (want_nf == 0u || st->c44b_calls < 50u || busy == 1u) {
        return ((sl & 0xffu) << 16) | (sb & 0xffu);
    }

    uint32_t cur_band   = (uint32_t)r4[0x0du];
    uint32_t cur_sub    = (uint32_t)r4[0x0eu];
    uint32_t rxdfe_mode = st->rxdfe_cfg0 & 0xffffu;
    uint32_t cur_nf     = REG32(L1C_DTCM_CUR_NF) & 0xffffu;

    if (rxdfe_mode == 0x0404u) {
        if (cur_nf == want_nf) {
            /* Locked on Band 4 (0x0404, 15.36 MS/s) at target_nf: hold forever with zero retunes! */
            st->scan_lock_cnt++;
            return ((cur_sub & 0xffu) << 16) | (cur_band & 0xffu);
        }
        /* Trigger one in-band retune keeping 0x0404 so scan table lands on target_nf */
        uint32_t new_sb = (cur_band == 1u) ? 2u : 1u;
        return new_sb & 0xffu;
    }

    /* Currently on 0x0504 (30.72 MS/s): jump straight into Band 4 (0x0404) */
    ((volatile uint8_t *)r4)[0x0cu] = 0u;
    ((volatile uint8_t *)r4)[0x0eu] = 0u;
    *(volatile uint16_t *)(uintptr_t)L1C_DTCM_RFIC0_CH_CACHE = 0xffffu;
    return 0x80000000u | ((cur_sub & 0xffu) << 16) | (cur_band & 0xffu);
}

__attribute__((naked, used))
void fpvos_l1c_scan_lock_entry(void) {
    __asm__ volatile(
        "push {r0, r2, r3, lr}\n\t"
        "mov  r0, r4\n\t"
        "ldr  r1, [sp, #0x74]\n\t"
        "ldrb r1, [r1]\n\t"
        "mov  r2, r9\n\t"
        "mov  r3, r10\n\t"
        "bl   fpvos_l1c_scan_lock_c\n\t"
        "and  r9, r0, #0xff\n\t"
        "ubfx r10, r0, #16, #8\n\t"
        "lsrs r1, r0, #31\n\t"
        "pop  {r0, r2, r3, lr}\n\t"
        "cbnz r1, 1f\n\t"
        "ldrb r1, [r4, #0xd]\n\t"
        "cmp  r1, r9\n\t"
        "bx   lr\n\t"
        "1:\n\t"
        "add  lr, lr, #0x18\n\t"
        "bx   lr\n\t"
    );
}

__attribute__((section(".text.entry"), naked))
void fpvos_l1c_vectors(void) {
    __asm__ volatile(
        "b.w fpvos_l1c_ipc_body\n\t"
        "b.w fpvos_l1c_rfc_body\n\t"
        "b.w fpvos_l1c_rxdfe_body\n\t"
        "b.w fpvos_l1c_scan_lock_entry\n\t"
    );
}
