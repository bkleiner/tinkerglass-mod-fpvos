/*
 * ap_fpvos.c — Standalone bare-metal Sparrow2 AP USB 3.0 SuperSpeed firmware for fpvOS
 * (DJI Goggles 3 zv902, fw 01.00.1600).
 *
 * Replaces stock ap.img + ap_bridge.c completely while keeping stock l1c.img + l1c_bridge.c
 * (and its verified TX scheduler) and stock cp.img intact. Links directly at AP ITCM
 * 0x00000400 (up to 160 KiB, eliminating the 24 KiB AP hook ceiling), brings up Synopsys
 * DWC3 USB 3.0 SuperSpeed (1209:5332, EP1 OUT 0x01 / EP1 IN 0x81) via polled zero-copy
 * AXI DMA, and serves the full FPVS command protocol + unlimited continuous CMD_STREAM_DUPLEX
 * with atomic single-packet bulk-OUT framing (eliminating stock f_bulk.c length corruption
 * and the 65 s epoch restart).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stddef.h>
#include <stdint.h>

#include "../../gen/tg_fpvos_contract.h"
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_dwc3.h"

#include "../../include/fpvos_combine.h"
#include "../../include/fpvos_l1c_lite.h"
#include "../../include/fpvos_reply_loop.h"
#include "../../include/fpvos_rx_gain.h"
#include "../../include/fpvos_rxdfe.h"
#include "../../include/fpvos_search.h"
#include "../../include/fpvos_track.h"
#include "../../include/fpvos_tx_sched.h"
#include "../../include/fpvos_wide.h"

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define AP_CYC_PER_MS       416000u /* Standalone Sparrow2 AP Cortex-M7 clock (~416 MHz) */

#define BB_TIMER_0          0x52000028u /* Live 122.88 MHz [31:20]=sf(0..1023), [19:0]=tick(0..122879) */
#define BB_TIMER_0_CYCLE    0x5200002cu

/* SHARERAM & read-only L1C ITCM/DTCM ranges */
#define SHM_MIN             0x73000000u
#define SHM_MAX             0x73400000u
#define L1C_ITCM_RO_MIN     0x71000000u
#define L1C_ITCM_RO_MAX     0x71050000u
#define L1C_DTCM_RO_MIN     0x71200000u
#define L1C_DTCM_RO_MAX     0x71290000u

/* DSP <-> AP persistent worker mailbox in upper SHARERAM */
#define MBOX_BASE           0x733f8000u
#define MBOX_HEARTBEAT      (MBOX_BASE + 0x30u)

/* PMU DSP PLL / clock control (from s2_dsp.h) */
#define PMU_BASE            ((uint32_t)TG_S2DSP_PMU_BASE)
#define PMU_UNLOCK_REG      (PMU_BASE + 0x008u)
#define PMU_UNLOCK_MAGIC    0x00736867u
#define PMU_DSP_PLL_CTRL    (PMU_BASE + 0x020u)
#define PMU_DSP_CLK_SEL     (PMU_BASE + 0x0fcu)
#define PMU_DSP_CLK_DIV     (PMU_BASE + 0x114u)

/* Sparrow2 inter-core IPC table (ipc.bin @ 0x61000000), shared boot info (+0x400), & mailbox */
#define IPC_TABLE_BASE      ((uint32_t)TG_S2DSP_IPC_TABLE_BASE)
#define SINFO_BASE          (IPC_TABLE_BASE + 0x400u)
#define IPC_POOL_BASE       ((uint32_t)TG_S2DSP_IPC_POOL_BASE)
#define IPC_POOL_LIMIT      (IPC_POOL_BASE + 0x30000u)
#define IPC_TABLE_MAGIC     0xdeadbeefu
#define IPC_DESC_MAGIC      0xdeadu
#define IPC_CORE_AP         0x00u
#define IPC_CORE_CP         0x20u
#define IPC_CORE_L1C        0x40u
#define IPC_CORE_DSP        0x60u
#define MBOX_HW_BASE        ((uint32_t)TG_S2DSP_MBOX_BASE)

struct __attribute__((packed)) s2_ipc_desc {
    uint16_t magic;
    uint8_t  src_core;
    uint8_t  dst_core;
    uint8_t  channel_id;
    uint8_t  mode;
    uint8_t  channel_type;
    uint8_t  pad;
    uint32_t ring_size;
    uint32_t item_size;
    uint8_t  src_slot;
    uint8_t  src_notify;
    uint8_t  dst_slot;
    uint8_t  dst_notify;
    uint32_t owner_core;
    volatile uint32_t tx_open;
    volatile uint32_t rx_open;
    volatile uint32_t prod;
    volatile uint32_t cons;
    uint32_t buf_local;
};

/* L1C / RXDFE / IQ-dump registers (Goggles 3 zv902 fw 01.00.1600) */
#define L1C_DUMP_BASE_PTR   0x71202780u
#define L1C_RXDFE_DUMP_CTL  0x71203634u
#define IQ_DUMP_FALLBACK    0x50020000u

#define G3_SCAN_SLOT0_A     0x71286ab0u
#define G3_SCAN_SLOT1_A     0x71286ab8u
#define G3_SCAN_SLOT1_BW    0x71286abcu
#define G3_SCAN_SLOT0_B     0x71286ac4u
#define G3_SCAN_SLOT1_B     0x71286ac8u
#define L1C_RF_CUR_NF       0x71248f7cu

#define RXDFE_POWER(i)      (0x52041038u + 0x1000u * (i))
#define RXDFE_TICKS(i)      (0x520410b8u + 0x1000u * (i))

#define L1C_RX_COUNT        0x7302f8a8u
#define L1C_RX_COUNT_STOCK  0xfe1ff7fbu
#define L1C_RX_COUNT_ALL    0xbf004608u
#define L1C_SEARCH_BR       0x7302a690u
#define L1C_SEARCH_STOCK    0xe027e146u
#define L1C_SEARCH_HOLD     0xe11ae11bu

/* Quiet SHARERAM ring for RXDFE IQ_DUMP (outside 10/20 MHz stock RX pool 0x73200000..0x732effff) */
#define IQ_RING_BASE        0x732f0000u
#define IQ_RING_SUBFRAME    122880u
#define IQ_RING_LEN         (6u * IQ_RING_SUBFRAME) /* 737,280 B (0xb4000 -> 0x733a4000) */
#define IQ_CAPTURE_MAX      (6u * IQ_RING_SUBFRAME - 4096u) /* 733,184 B (~5.97 ms) */

/* Volatile TX waveform staging buffer & safety bounds */
#define RF_NVRAM_BASE       ((uint32_t)TG_S2DSP_RF_NVRAM_BASE)
#define RF_NVRAM_B4_TX_OFF  (0x354u + 4u * 46u * 4u)
#define RF_NVRAM_B4_MIN_IDX 44u
#define TX_BUF_BASE         ((uint32_t)TG_S2DSP_TX_BUF_BASE)
#define TX_MAX_SAMPLES      ((uint32_t)TG_S2DSP_TX_MAX_SAMPLES)
#define TX_BUF_MAX_BYTES    (TX_MAX_SAMPLES * 4u)
#define TXDFE_WIN_MIN       0x73100000u
#define TXDFE_WIN_END       0x731ffff8u
#define SCHED_MAX_BURST     245760u /* 2.000 ms @ 122.88 MHz */
#define L1C_TXDFE_DESC_SHM  0x733f8400u

#define FPVS_MAGIC          0x53565046u /* 'FPVS' */

#define CMD_READ_SHM        2u
#define CMD_TUNE_5G         4u
#define CMD_WRITE_SHM       8u
#define CMD_TX_INFO         11u
#define CMD_TX_STAGE        12u
#define CMD_L1C_STAT        15u
#define CMD_STREAM_FIQ      16u
#define CMD_RFC_SPLICE      17u
#define CMD_TX_STAGE_AT     18u
#define CMD_SCHED_CTL       19u
#define CMD_STREAM_DUPLEX   20u
#define CMD_DSP_CTL         21u

#define SCHED_OP_CONFIG     1u
#define SCHED_OP_START      2u
#define SCHED_OP_ANCHOR     3u
#define SCHED_OP_STOP       4u
#define SCHED_OP_STATUS     5u
#define SCHED_OP_READY      6u

#define DUPLEX_MAGIC        0x57505646u /* 'FVPW' */
#define DUPLEX_OP_WRITE     1u
#define DUPLEX_OP_READY     2u
#define DUPLEX_OP_HB        3u
#define DUPLEX_OP_ANCHOR    4u
#define DUPLEX_OP_END       5u
#define DUPLEX_OP_RXGAIN    6u
#define DUPLEX_OP_TURN      7u
#define DUPLEX_OP_BINS      8u
#define DUPLEX_OP_SAY       9u
#define DUPLEX_OP_WIDE      10u /* FPVOS_BURST_ORDER; bench: a0 = 1: 22.4 MS/s, 2: 44.8, in pieces of one ring; 0: back */
#define DUPLEX_MAX_CHUNK    16384u
#define DUPLEX_CONTINUOUS   0xffffffffu
#define DUPLEX_RX_ARM       17408u /* 17 x 1024 B >= 16 B hdr + 16384 B payload */

#define FIQ_TLM_OFF         61504u
#define MAX_SHM_XFER        4096u

/* L1C continuous 1 kHz FIQ1 ring + 2x 64 KiB ping-pong zero-copy USB3 IN bounce slots */
#define L1C_CTRL_BASE       ((uint32_t)TG_S2DSP_L1C_CTRL_BASE)
#define L1C_RFC_CMD_BASE    ((uint32_t)TG_S2DSP_L1C_RFC_CMD_BASE)
#define RFC_ARM_MAGIC       0x31434652u /* 'RFC1' */
#define FIQ_MAGIC           0x31514946u /* 'FIQ1' */
#define FIQ_RING_BASE       ((uint32_t)TG_S2DSP_FIQ_RING_BASE)
#define FIQ_RING_SLOTS      ((uint32_t)TG_S2DSP_FIQ_RING_SLOTS)
#define FIQ_SLOT_BYTES      ((uint32_t)TG_S2DSP_FIQ_SLOT_BYTES)
#define FIQ_CHUNK_BYTES     0x8000u
#define FIQ_SEQ_TAIL_OFF    0xfffcu
#define AP_BOUNCE_BASE      0x732c0000u /* 2 x 64 KiB contiguous ping-pong slots (0x732c0000..0x732dffff) */

struct __attribute__((packed)) fpvs_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
};

struct __attribute__((packed)) fpvs_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

static struct s2_dwc3_dev g_usb;
static uint32_t g_cyc_per_ms;
static uint32_t g_ms_last_cyc, g_ms_rem_cyc, g_ms_now;
static uint32_t g_ipc_bump, g_ipc_last_ms;
static uint8_t  g_scratch[MAX_SHM_XFER];

static uint32_t ap_now_ms(void);

static uint32_t ap_ipc_alloc(uint32_t bytes) {
    if (g_ipc_bump == 0u) g_ipc_bump = IPC_POOL_BASE;
    uint32_t aligned = (bytes + 15u) & ~15u;
    if (aligned == 0u) aligned = 16u;
    if (g_ipc_bump + aligned > IPC_POOL_LIMIT) return 0u;
    uint32_t addr = g_ipc_bump;
    g_ipc_bump += aligned;
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)addr;
    for (uint32_t i = 0u; i < (aligned >> 2); i++) p[i] = 0u;
    return addr;
}

static uint32_t ap_ipc_ptr_to_global(uint32_t peer_core, uint32_t ptr) {
    if (ptr == 0u) return 0u;
    if ((ptr & 0xff000000u) == 0x20000000u) {
        uint32_t off = ptr & 0x00ffffffu;
        if (peer_core == IPC_CORE_CP && off < 0x70000u) return 0x70200000u + off;
        if (peer_core == IPC_CORE_L1C && off < 0x90000u) return 0x71200000u + off;
        return 0u;
    }
    if ((ptr >= 0x61000000u && ptr < 0x611f0000u) ||
        (ptr >= 0x70200000u && ptr < 0x70270000u) ||
        (ptr >= 0x71200000u && ptr < 0x71290000u) ||
        (ptr >= 0x73000000u && ptr < 0x733ff000u)) {
        return ptr;
    }
    return 0u;
}

static void ap_mbox_init_slot(uint32_t tx_slot, uint32_t local_slot, uint32_t peer_slot) {
    REG32(MBOX_HW_BASE + (tx_slot << 6) + 0x00u) = (1u << local_slot);
    REG32(MBOX_HW_BASE + (tx_slot << 6) + 0x04u) = (1u << peer_slot);
    REG32(MBOX_HW_BASE + (tx_slot << 6) + 0x14u) = (1u << local_slot) | (1u << peer_slot);
    cm7_dsb();
}

/* Complete AP-side Sparrow2 ipc.bin (0x61000000) channel handshakes and drain peer->AP rings
 * so stock cp.img and l1c.img unblock cleanly at boot without stock ap.img.
 * Exact ownership rule (verified from Sparrow2 IPC table):
 *   ctype 0/2 = src-owned, ctype 1/3 = dst-owned, ctype 4 = unused.
 *   w3 encodes [7:0]=src_slot, [15:8]=src_notify, [23:16]=dst_slot, [31:24]=dst_notify. */
static void ap_ipc_stub_poll(void) {
    if (REG32(IPC_TABLE_BASE) != IPC_TABLE_MAGIC) return;
    if (g_ipc_bump == 0u) {
        g_ipc_bump = IPC_POOL_BASE;
        /* Configure AP's own mailbox slots: slot 2 (AP<->CP slot 6), slot 3 (AP<->L1C slot 9) */
        ap_mbox_init_slot(2u, 2u, 6u);
        ap_mbox_init_slot(3u, 3u, 9u);
    }

    uint32_t n_rows = (REG32(IPC_TABLE_BASE + 4u) >> 8) & 0xffu;
    if (n_rows == 0u || n_rows > 25u) n_rows = 25u;

    for (uint32_t ch = 0u; ch < n_rows; ch++) {
        uint32_t row = IPC_TABLE_BASE + 8u + ch * 20u;
        uint32_t w0 = REG32(row + 0u);
        uint32_t src = w0 & 0xffu;
        uint32_t dst = (w0 >> 8) & 0xffu;
        if (src != IPC_CORE_AP && dst != IPC_CORE_AP) continue;

        uint32_t cid   = (w0 >> 16) & 0xffu;
        uint32_t ctype = (w0 >> 24) & 0xffu;
        if (ctype >= 4u) continue;

        uint32_t owner = (ctype == 0u || ctype == 2u) ? src : dst;
        uint32_t dptr  = REG32(row + 16u);

        if (dptr == 0u) {
            if (owner != IPC_CORE_AP) continue;
            uint32_t w1 = REG32(row + 4u);
            uint32_t w2 = REG32(row + 8u);
            uint32_t w3 = REG32(row + 12u);
            uint32_t mode = (ctype <= 1u) ? 0u : 1u;
            uint32_t buf_bytes = (mode == 0u) ? (w1 * w2) : w2;
            if (buf_bytes > 8192u) buf_bytes = 8192u;
            uint32_t da = ap_ipc_alloc(64u);
            uint32_t ba = buf_bytes ? ap_ipc_alloc(buf_bytes) : 0u;
            if (da != 0u && (buf_bytes == 0u || ba != 0u)) {
                volatile struct s2_ipc_desc *d = (volatile struct s2_ipc_desc *)(uintptr_t)da;
                d->magic        = IPC_DESC_MAGIC;
                d->src_core     = (uint8_t)src;
                d->dst_core     = (uint8_t)dst;
                d->channel_id   = (uint8_t)cid;
                d->mode         = (uint8_t)mode;
                d->channel_type = (uint8_t)ctype;
                d->pad          = 0u;
                d->ring_size    = (mode == 0u) ? w1 : w2;
                d->item_size    = w2;
                d->src_slot     = (uint8_t)(w3 & 0xffu);
                d->src_notify   = (uint8_t)((w3 >> 8) & 0xffu);
                d->dst_slot     = (uint8_t)((w3 >> 16) & 0xffu);
                d->dst_notify   = (uint8_t)((w3 >> 24) & 0xffu);
                d->owner_core   = IPC_CORE_AP;
                d->tx_open      = (src == IPC_CORE_AP) ? 1u : 0u;
                d->rx_open      = (dst == IPC_CORE_AP) ? 1u : 0u;
                d->prod         = 0u;
                d->cons         = 0u;
                d->buf_local    = ba;
                cm7_dsb();
                REG32(row + 16u) = da;
                cm7_dsb();
            }
            continue;
        }

        uint32_t gaddr = ap_ipc_ptr_to_global(owner, dptr);
        if (gaddr == 0u) continue;
        volatile struct s2_ipc_desc *d = (volatile struct s2_ipc_desc *)(uintptr_t)gaddr;
        if (d->magic != IPC_DESC_MAGIC) continue;
        if (src == IPC_CORE_AP && d->tx_open == 0u) {
            d->tx_open = 1u;
            cm7_dsb();
        }
        if (dst == IPC_CORE_AP) {
            if (d->rx_open == 0u) {
                d->rx_open = 1u;
                cm7_dsb();
            }
            if (d->cons != d->prod) {
                d->cons = d->prod;
                cm7_dsb();
            }
        }
    }

    /* Ack any incoming hardware mailbox doorbells targeting AP slots 0..3 */
    for (uint32_t s = 0u; s < 4u; s++) {
        uint32_t st = REG32(MBOX_HW_BASE + 0x800u + (s << 3));
        if (st == 0u) continue;
        for (uint32_t p = 4u; p < 16u; p++) {
            if (st & (1u << p)) REG32(MBOX_HW_BASE + (p << 6) + 0x20u) = 0u;
        }
        if (st & (1u << s)) REG32(MBOX_HW_BASE + (s << 6) + 0x20u) = 2u;
        cm7_dsb();
    }
}

static int l1c_lite_on(void) {
    return REG32((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL) == (uint32_t)TG_S2DSP_L1C_LITE_MAGIC;
}

/* It takes a command when no reply of ours is on its way, so up to 2.6 ms later: who cannot wait looks for rsp_seq afterwards */
static uint32_t l1c_lite_post(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    uint32_t seq = mb->req_seq + 1u;
    if (seq == 0u) seq = 1u;
    mb->req_op      = op;
    mb->req_args[0] = a0;
    mb->req_args[1] = a1;
    mb->req_args[2] = a2;
    cm7_dsb();
    mb->req_seq = seq;
    cm7_dsb();
    return seq;
}
static uint32_t l1c_lite_wait(uint32_t seq) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const uint32_t t0 = ap_now_ms();
    while (mb->rsp_seq != seq) {
        (void)s2_dwc3_poll(&g_usb);
        if ((uint32_t)(ap_now_ms() - t0) >= 500u) return 0xe00000feu;
    }
    cm7_dmb();
    return mb->rsp_status;
}
static uint32_t l1c_lite_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2) { return l1c_lite_wait(l1c_lite_post(op, a0, a1, a2)); }

static uint32_t bb_now(void) {
    return fpvos_sched_lin(REG32(BB_TIMER_0));
}

static uint32_t bb_since(uint32_t t0) {
    return fpvos_sched_sub(bb_now(), t0);
}

static void ap_calibrate_clock(void) {
    g_cyc_per_ms = AP_CYC_PER_MS;
    uint32_t bb0 = bb_now();
    uint32_t c0  = cm7_cycles();
    while (bb_since(bb0) < 122880u && (uint32_t)(cm7_cycles() - c0) < 1000000u) {
        cm7_nop();
    }
    uint32_t dc = (uint32_t)(cm7_cycles() - c0);
    if (bb_since(bb0) >= 122880u && dc >= 100000u && dc <= 1000000u) {
        g_cyc_per_ms = dc;
    }
}

static uint32_t ap_now_ms(void) {
    uint32_t cur = cm7_cycles();
    uint32_t dc = cur - g_ms_last_cyc;
    uint32_t cpm = g_cyc_per_ms;
    g_ms_last_cyc = cur;
    if (dc >= cpm) {
        uint32_t ms = dc / cpm;
        g_ms_now += ms;
        dc -= ms * cpm;
    }
    g_ms_rem_cyc += dc;
    if (g_ms_rem_cyc >= cpm) {
        g_ms_rem_cyc -= cpm;
        g_ms_now++;
    }
    return g_ms_now;
}

static void ap_ipc_stub_poll_periodic(void) {
    if (l1c_lite_on()) return;
    uint32_t now = ap_now_ms();
    if (g_ipc_bump != 0u && now == g_ipc_last_ms) return;
    g_ipc_last_ms = now;
    ap_ipc_stub_poll();
}

static void ap_delay_ms(uint32_t ms) {
    uint32_t fallback = g_cyc_per_ms ? g_cyc_per_ms : AP_CYC_PER_MS;
    for (uint32_t i = 0u; i < ms; i++) {
        uint32_t bb0 = bb_now();
        uint32_t c0  = cm7_cycles();
        ap_ipc_stub_poll_periodic();
        while (bb_since(bb0) < 122880u && (uint32_t)(cm7_cycles() - c0) < fallback) {
            (void)s2_dwc3_poll(&g_usb);
        }
    }
    (void)ap_now_ms();
}

static int usb_tx_wait(uint32_t timeout_ms) {
    uint32_t t0 = ap_now_ms();
    while (g_usb.ep1_in_busy && g_usb.configured) {
        (void)s2_dwc3_poll(&g_usb);
        if ((uint32_t)(ap_now_ms() - t0) >= timeout_ms) {
            s2_dwc3_bulk_tx_abort(&g_usb);
            return -1;
        }
    }
    return g_usb.configured ? 0 : -1;
}

static int usb_send_axi(uint32_t axi_addr, uint32_t len, uint32_t timeout_ms) {
    if (len == 0u) return 0;
    if (usb_tx_wait(timeout_ms) != 0) return -1;
    if (s2_dwc3_bulk_tx_start(&g_usb, axi_addr, len) != 0) return -1;
    return usb_tx_wait(timeout_ms);
}

static int usb_send_buf(const void *src, uint32_t len) {
    const uint8_t *p = (const uint8_t *)src;
    uint32_t sent = 0u;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > S2_DWC3_BULK_TX_CAP) chunk = S2_DWC3_BULK_TX_CAP;
        if (usb_tx_wait(3000u) != 0) return -1;
        volatile uint8_t *dst = g_usb.dma->bulk_tx_buf;
        for (uint32_t i = 0u; i < chunk; i++) dst[i] = p[sent + i];
        cm7_dsb();
        if (s2_dwc3_bulk_tx_start(&g_usb, (uint32_t)(uintptr_t)dst, chunk) != 0) return -1;
        if (usb_tx_wait(3000u) != 0) return -1;
        sent += chunk;
    }
    return 0;
}

static void send_rsp(uint32_t cmd, uint32_t status, const void *payload, uint32_t len) {
    struct fpvs_rsp hdr = { FPVS_MAGIC, cmd, status, len };
    if (usb_send_buf(&hdr, (uint32_t)sizeof(hdr)) != 0) return;
    if (len > 0u && payload) {
        uint32_t addr = (uint32_t)(uintptr_t)payload;
        if (addr >= 0x61000000u) {
            (void)usb_send_axi(addr, len, 4000u);
        } else {
            (void)usb_send_buf(payload, len);
        }
    }
}

/* Receive exact `len` bytes over EP1 OUT into `dst` (works for DTCM or SHARERAM). */
static int usb_recv_all(uint8_t *dst, uint32_t len) {
    uint32_t got = 0u;
    while (got < len) {
        uint32_t chunk = len - got;
        if (chunk > 16384u) chunk = 16384u;
        if (!g_usb.ep1_out_done && !g_usb.ep1_out_busy) {
            if (s2_dwc3_bulk_rx_arm(&g_usb, chunk) != 0) return -1;
        }
        uint32_t t0 = ap_now_ms();
        while (!g_usb.ep1_out_done) {
            (void)s2_dwc3_poll(&g_usb);
            if (!g_usb.configured || (uint32_t)(ap_now_ms() - t0) >= 3000u) return -1;
        }
        g_usb.ep1_out_done = 0u;
        uint32_t n = g_usb.ep1_out_len;
        if (n == 0u) continue;
        if (n > len - got) n = len - got;
        if (((uintptr_t)(dst + got) & 3u) == 0u && (n & 3u) == 0u) {
            uint32_t *dw = (uint32_t *)(void *)(dst + got);
            const volatile uint32_t *sw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
            for (uint32_t i = 0u; i < (n >> 2); i++) dw[i] = sw[i];
        } else {
            const volatile uint8_t *src = g_usb.dma->bulk_rx_buf;
            for (uint32_t i = 0u; i < n; i++) dst[got + i] = src[i];
        }
        got += n;
    }
    return 0;
}

static uint32_t get_live_dump_base(void) {
    if (l1c_lite_on()) return IQ_DUMP_FALLBACK;
    uint32_t base = REG32(L1C_DUMP_BASE_PTR);
    if (base < 0x50000000u || base > 0x53000000u || (base & 0xfffu) != 0u)
        base = IQ_DUMP_FALLBACK;
    return base;
}

static int is_valid_nf(uint32_t nf) {
    if (nf >= 0x0810u && nf <= 0x0887u) return 1; /* 5130..5249 MHz */
    if (nf >= 0x08ecu && nf <= 0x0adfu) return 1; /* 5470.5..5969.5 MHz */
    return 0;
}

static void search_release(void) {
    if (l1c_lite_on()) return;
    if (REG32(L1C_SEARCH_BR) == L1C_SEARCH_HOLD) {
        REG32(L1C_SEARCH_BR) = L1C_SEARCH_STOCK;
        cm7_dsb();
    }
}

static void search_hold(void) {
    if (l1c_lite_on()) return;
    if (REG32(L1C_SEARCH_BR) == L1C_SEARCH_STOCK) {
        REG32(L1C_SEARCH_BR) = L1C_SEARCH_HOLD;
        cm7_dsb();
    }
}

/* Align all 4 Band-2 (5.8 GHz) RXDFE paths to mode 2 so multi-antenna RXDFE packing
 * produces clean, zero-skew 8 B/sample records (same delay: [c0,c1,c2,c3] -> [0,c0,c1,c2+c3]).
 * Must run BEFORE search_hold() and let 2 unheld windows close so L1C prepares new windows with mode 2. */
#define L1C_CAL_MODE(a)   ((uint32_t)TG_S2DSP_L1C_RXDFE_CAL_TABLE_AXI + 2u * 0x70u + (a) * 0x1cu)
#define L1C_CAL_RESULT(a) ((uint32_t)TG_S2DSP_L1C_IQ_CAL_SHM + 2u * 0x120u + (a) * 0x24u)
static uint32_t cal_align(void) {
    uint32_t changed = 0u;
    for (uint32_t i = 0u; i < 4u; i++) {
        const uint32_t e = REG32(L1C_CAL_MODE(i));
        if ((e & 0xffffu) || ((e >> 16) & 0xffu) != 3u) continue;
        const uint32_t w1 = REG32(L1C_CAL_MODE(i) + 4u), w2 = REG32(L1C_CAL_MODE(i) + 8u);
        const int32_t c0 = (int16_t)(w1 & 0xffffu), c1 = (int16_t)(w1 >> 16),
                      c2 = (int16_t)(w2 & 0xffffu), c3 = (int16_t)(w2 >> 16);
        const int32_t t3 = c2 + c3;
        if (t3 > 511 || t3 < -512) continue;
        const uint32_t r = L1C_CAL_RESULT(i);
        if ((REG32(r + 0x90u) & 0xffu) == 3u && REG32(r + 0xb0u)) {
            REG32(r + 0x90u) = (REG32(r + 0x90u) & ~0xffu) | 2u;
            REG32(r + 0x94u) = 0u;
            REG32(r + 0x98u) = (uint32_t)c0;
            REG32(r + 0x9cu) = (uint32_t)c1;
            REG32(r + 0xa0u) = (uint32_t)t3;
        }
        REG32(L1C_CAL_MODE(i) + 4u) = (uint32_t)c0 << 16;
        REG32(L1C_CAL_MODE(i) + 8u) = ((uint32_t)c1 & 0xffffu) | ((uint32_t)t3 << 16);
        REG32(L1C_CAL_MODE(i)) = (e & ~0xff0000u) | (2u << 16);
        changed = 1u;
    }
    if (changed) cm7_dsb();
    return changed;
}

static uint32_t tune_5g(uint32_t nf, uint32_t bw_arg, uint32_t *out_ms) {
    uint32_t bw = bw_arg & 0xffu;
    uint32_t do_hold = (bw_arg & 0x100u) ? 0u : 1u;

    if (l1c_lite_on()) {
        REG32(L1C_CTRL_BASE + 0x90u) = 0u;
        uint32_t t0 = ap_now_ms();
        uint32_t rate = (bw == 5u) ? FPVOS_L1C_RATE_22M4 : FPVOS_L1C_RATE_15M36;
        uint32_t mask = (bw_arg & 0x1000u) ? 0x0fu : 0x03u;
        uint32_t st = l1c_lite_rpc(FPVOS_L1C_CMD_TUNE, nf, mask | (rate << 8), FPVOS_L1C_GAIN_DB_MAX);
        if (st == FPVOS_L1C_OK) {
            ap_calibrate_clock();
            (void)ap_now_ms();
        }
        if (out_ms) *out_ms = (uint32_t)(ap_now_ms() - t0);
        volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
        return (st == FPVOS_L1C_OK) ? (mb->cur_nf & 0xffffu) : 0u;
    }

    search_release();
    REG32(L1C_CTRL_BASE + 8u) = 0u;
    REG32(L1C_CTRL_BASE + 0x90u) = 0u;
    cm7_dsb();
    uint32_t win_old = cal_align() ? 2u : 0u;
    if (REG32(L1C_RX_COUNT) == L1C_RX_COUNT_STOCK) {
        REG32(L1C_RX_COUNT) = L1C_RX_COUNT_ALL;
        cm7_dsb();
        win_old = 2u;
    }

    uint32_t bw_hi = (bw == 4u || bw == 5u) ? (bw << 16) : (REG32(G3_SCAN_SLOT0_A) & 0xffff0000u);
    if (bw_hi == 0u) bw_hi = (4u << 16);

    uint32_t cur = 0u, t0 = ap_now_ms(), ms = 0u;
    while ((ms = (uint32_t)(ap_now_ms() - t0)) < 3000u) {
        if (REG32(G3_SCAN_SLOT0_A) != (bw_hi | nf)) {
            if (bw == 4u || bw == 5u) REG32(G3_SCAN_SLOT1_BW) = bw;
            uint32_t flg = REG32(G3_SCAN_SLOT1_A) & 0x0000ffffu;
            if (flg == 0u) flg = 1u;
            REG32(G3_SCAN_SLOT0_A) = bw_hi | nf;
            REG32(G3_SCAN_SLOT1_A) = flg | (nf << 16);
            REG32(G3_SCAN_SLOT0_B) = bw_hi | nf;
            REG32(G3_SCAN_SLOT1_B) = bw_hi | nf;
            cm7_dsb();
        }
        cur = REG32(L1C_RF_CUR_NF) & 0xffffu;
        if (cur == nf) break;
        ap_delay_ms(1u);
    }
    if (cur == nf) {
        if (cal_align()) win_old = 2u;
        REG32(L1C_CTRL_BASE + 8u) = nf;
        cm7_dsb();
        ap_delay_ms(35u);
        if (win_old || do_hold) {
            /* Wait for 2 unheld windows to close after cal_align()/RX_COUNT change (RXDFE_TICKS(0)
             * standing still >= 3 ms) and 3 consecutive active ms before holding. */
            uint32_t last_t = REG32(RXDFE_TICKS(0u)), still = 0u, run = 0u;
            uint32_t lim = win_old ? 400u : 150u;
            for (uint32_t w = 0u; w < lim && (win_old || run < 3u); w++) {
                ap_delay_ms(1u);
                uint32_t t = REG32(RXDFE_TICKS(0u));
                if (t != last_t) { run++; still = 0u; last_t = t; }
                else { run = 0u; if (++still == 3u && win_old) win_old--; }
            }
            if (do_hold && run >= 3u) search_hold();
        }
    }
    if (out_ms) *out_ms = ms;
    return cur;
}

static void fill_rx_stats(uint32_t out[11], uint32_t second_word) {
    int lite = l1c_lite_on();
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    out[0]  = lite ? mb->cur_nf : REG32(L1C_RF_CUR_NF);
    out[1]  = second_word;
    for (uint32_t i = 0u; i < 4u; i++) {
        out[2u + i] = lite ? mb->rx_power[i] : REG32(RXDFE_POWER(i));
    }
    out[6]  = REG32(RXDFE_TICKS(0u));
    out[7]  = REG32(RXDFE_TICKS(1u));
    out[8]  = REG32(RXDFE_TICKS(2u));
    out[9]  = REG32(RXDFE_TICKS(3u));
    out[10] = lite ? L1C_SEARCH_HOLD : REG32(L1C_SEARCH_BR);
}

static uint32_t g_tx_staged_samples;
static uint32_t g_tx_last_hb_tick;
static uint32_t g_stream_tx_ok;
static uint32_t g_stream_tx_err;
static uint32_t g_duplex_writes;
static volatile uint32_t g_duplex_end;
static uint32_t g_duplex_rejects;

#define SCHED ((struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE)

static void sched_stop(void) {
    SCHED->enable = 0u;
    cm7_dsb();
}

static void sched_hb(void) {
    SCHED->heartbeat++;
}

static int sched_slot_write_chk(uint32_t addr, uint32_t len, uint32_t wait_ms) {
    struct fpvos_sched *sc = SCHED;
    if ((addr & 3u) != 0u || (len & 3u) != 0u || len == 0u) return 0;
    /* the wide links' program, whose constants the DSP reads when it goes over to it: the air unit's symbol 0 */
    if (addr >= (uint32_t)TG_S2DSP_DSP_BURST_BASE && addr < (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE &&
        len <= (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE - addr) return 1;
    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t b = sc->slot[k].addr;
        if (b < TXDFE_WIN_MIN || b + TX_BUF_MAX_BYTES > TXDFE_WIN_END) continue;
        if (addr < b || addr + len < addr || addr + len > b + TX_BUF_MAX_BYTES) continue;
        for (uint32_t w = 0u; w < wait_ms && sc->slot[k].state == FPVOS_SLOT_PLAYING; w++) ap_delay_ms(1u);
        if (sc->slot[k].state == FPVOS_SLOT_PLAYING) return 2;
        if (sc->slot[k].state == FPVOS_SLOT_READY) sc->slot[k].state = FPVOS_SLOT_FREE;
        return 1;
    }
    return 0;
}

static int sched_set_ready(uint32_t k, uint32_t seq) {
    struct fpvos_sched *sc = SCHED;
    if (k > 1u || sc->slot[k].state == FPVOS_SLOT_PLAYING) return -1;
    sc->slot[k].seq = seq;
    cm7_dsb();
    sc->slot[k].state = FPVOS_SLOT_READY;
    cm7_dsb();
    return 0;
}

static uint32_t sched_config(const uint32_t *p, uint32_t nwords) {
    struct fpvos_sched *sc = SCHED;
    if (nwords < 10u) return 0xe0000020u;
    uint32_t flags = p[0], period = p[1], lat = p[2], burst = p[3], scnt = p[4], dcnt = p[5];
    uint32_t live = flags & FPVOS_SCHED_F_LIVE;
    if (scnt < 2u || scnt > 64u || dcnt < 5u || dcnt > 32u) return 0xe0000021u;
    if (nwords != 10u + scnt + dcnt + (live ? 72u : 0u)) return 0xe0000022u;
    if (period < (4000u * 123u * 256u) || period > (8000u * 123u * 256u)) return 0xe0000023u;
    if (lat > 4u * FPVOS_SCHED_TICKS_SF || burst > SCHED_MAX_BURST) return 0xe0000024u;
    const uint32_t *spi = p + 10u, *desc = spi + scnt, *td = desc + dcnt;
    if ((flags & FPVOS_SCHED_F_WAIT) && dcnt < FPVOS_SCHED_WAIT_IDX + FPVOS_SCHED_WAIT_WORDS) return 0xe0000025u;
    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t a = p[6u + k], n = p[8u + k];
        if ((a & 7u) != 0u || a < TXDFE_WIN_MIN || a + TX_BUF_MAX_BYTES > TXDFE_WIN_END) return 0xe0000026u;
        if (n == 0u || n > TX_MAX_SAMPLES || (n & 1023u) != 0u) return 0xe0000027u;
        if (live) {
            if (!fpvos_sched_txdfe_ok(td + 36u * k, a, n)) return 0xe0000028u;
            if (n * 8u > burst) return 0xe0000029u;
        }
    }
    if (live && !fpvos_sched_spi_safe(spi, scnt)) return 0xe000002au;

    sched_stop();
    volatile uint32_t *rcmd = (volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE;
    for (uint32_t w = 0u; w < 10u && rcmd[6] >= 2u; w++) ap_delay_ms(1u);
    rcmd[0] = 0u;
    if (rcmd[6] < 2u) rcmd[6] = 0u;
    rcmd[2] = scnt;
    rcmd[3] = dcnt;
    for (uint32_t i = 0u; i < scnt; i++) rcmd[8u + i] = spi[i];
    for (uint32_t i = 0u; i < dcnt; i++) rcmd[72u + i] = desc[i];
    volatile uint32_t *z = (volatile uint32_t *)(uintptr_t)FPVOS_SCHED_BASE;
    for (uint32_t i = 0u; i < FPVOS_SCHED_SIZE / 4u; i++) z[i] = 0u;
    sc->flags = flags;
    sc->period_q8 = period;
    sc->lat_total = lat;
    sc->burst_ticks = burst;
    for (uint32_t k = 0u; k < 2u; k++) {
        sc->slot[k].addr = p[6u + k];
        sc->slot[k].nsamp = p[8u + k];
        if (live) for (uint32_t i = 0u; i < 36u; i++) sc->txdfe[k][i] = td[36u * k + i];
    }
    cm7_dsb();
    return 0u;
}

static void sched_anchor(uint32_t tx, uint32_t frac) {
    struct fpvos_sched *sc = SCHED;
    sc->anchor_tx = tx % FPVOS_SCHED_WRAP;
    sc->anchor_frac = frac & 0xffu;
    sc->period_q8 = fpvos_sched_anchor_period(sc->period_q8, frac);
    cm7_dsb();
    sc->anchor_gen++;
}

static void sched_tlm(volatile uint32_t *out) {
    const volatile uint32_t *t = (const volatile uint32_t *)(uintptr_t)(FPVOS_SCHED_BASE + FPVOS_SCHED_TLM_OFF);
    for (uint32_t i = 0u; i < FPVOS_SCHED_TLM_WORDS; i++) out[i] = t[i];
    out[14] = SCHED->enable;
    out[15] = SCHED->slot[0].state | (SCHED->slot[1].state << 4) |
              ((SCHED->slot[0].seq & 0x3fffu) << 8) | ((SCHED->slot[1].seq & 0x3ffu) << 22);
}

/* ---- Duplex, tracking, search, combine, reply loop state ---- */
static uint32_t g_dx_addr, g_dx_left, g_dx_sink;
static uint32_t g_dx_hold, g_dx_hold_addr, g_dx_hold_len, g_dx_hold_inline;
static uint32_t g_dx_next_cmd;
static uint32_t g_dx_prof[8];
static fpvos_bins_sched g_bins;
static fpvos_bins_step  g_bins_step;
static uint32_t         g_bins_words;
static int32_t          g_bins_period;
static fpvos_track      g_track;
static uint32_t         g_tab_new, g_block_lin, g_ul_known, g_rr_fast;
static int32_t          g_ul_after;
static fpvos_seek       g_seek;
static uint32_t         g_seek_on, g_seek_new, g_muted;
static fpvos_comb       g_comb;
static uint32_t         g_comb_want, g_comb_on, g_comb_took_bb, g_comb_new, g_comb_tlm, g_comb_tlm2;
static fpvos_reply_loop g_loop;
static uint32_t         g_say, g_make, g_make_seq, g_make_sym;
static uint32_t         g_order_seek;
static uint32_t         g_lite_pwr[4];
static uint32_t         g_burst_tab[FPVOS_TAB_WORDS]; /* the 5 MHz program's table meanwhile */
static uint32_t         g_burst_mhz, g_burst_go, g_burst_shift[3]; /* the DSP's other program runs, for a link of so many MHz; the order for it;
                                                                    * ticks the replies follow later: 10, 20, 40 MHz */
/* A change of width that the air unit has told us (fpvos_wide_says()), or that was seen at once by the first burst's symbol 0: the
 * reply's time that burst would have had, by the old clock */
enum { CARRY_NOT, CARRY_LAST, CARRY_SEEN, CARRY_PLACE, CARRY_REPLY }; /* 5 MHz: this burst is the last one here; the air unit has left; back: the bursts' place is to be set, the replies are to start */
static uint32_t         g_aside, g_halves; /* tries next to the place, TRACK_PLACED: no more; half symbols it was too early */
static int32_t          g_aside_by; /* how far from the place they are by now */
static uint32_t         g_carry, g_carry_tx, g_carry_frac, g_says, g_rate_seq; /* told so often; the L1C has been told the ring's rate */
#define BURST_SHIFT(mhz) g_burst_shift[(mhz) == 40u ? 2u : (mhz) == 20u ? 1u : 0u]

static void duplex_reset(void) {
    g_make = 0u;
    fpvos_loop_reset(&g_loop);
    g_dx_addr = g_dx_left = g_dx_sink = 0u;
    g_dx_hold = g_dx_hold_addr = g_dx_hold_len = g_dx_hold_inline = 0u;
    g_dx_next_cmd = 0u;
    g_bins.on = g_bins.run = g_bins.renew = g_bins_words = g_tab_new = g_ul_known = 0u;
    g_seek_on = g_seek_new = g_muted = 0u;
    g_burst_go = g_carry = g_says = g_rate_seq = 0u;
    g_seek.good = 0;
    g_lite_pwr[0] = g_lite_pwr[1] = g_lite_pwr[2] = g_lite_pwr[3] = 0u;
    for (uint32_t i = 0u; i < 8u; i++) g_dx_prof[i] = 0u;
}

/* ---- RX gain (SPI port 0 ANT0/1 + SPI port 1 ANT2/3, or standalone L1C RPC) ---- */
#define RXGAIN_STEPS        FPVOS_GAIN_TABLE_STEPS
#define RF_GPIO_BANK2       ((uint32_t)TG_S2DSP_RF_GPIO_BANK2_MMIO)
#define RXGAIN_WORD(i)      REG32((uint32_t)TG_S2DSP_L1C_RX_GAIN_WORD + 4u * (i))
#define RXGAIN_EVERY        8u
#define RXGAIN_AUTO         0xffffffffu
#define RXGAIN_OURS         79872u
static uint32_t g_bench;                /* FPVOS_RXGAIN_BLIND, _MUTE, _SHIFT */
static uint32_t g_rxg_on, g_rxg_fix, g_rxg_ctl, g_rxg_fem_set, g_rxg_base[4], g_rxg_n, g_rxg_err, g_rxg_tlm[4], g_rxg_due;
static fpvos_rx_gain g_rxg[4];

static uint32_t rfspi_write(uint32_t port, uint32_t word) {
    const uint32_t base = (uint32_t)TG_S2DSP_RFC_SPI_BASE + port * (uint32_t)TG_S2DSP_RFC_SPI_STRIDE;
    const uint32_t comp = (uint32_t)TG_S2DSP_RFC_SPI_COMPANION_BASE + port * (uint32_t)TG_S2DSP_RFC_SPI_COMPANION_STRIDE;
    REG32(base + 0x50u) = 2u;
    REG32(base + 0x14u) = word;
    REG32(base + 0x1cu) = ((comp >> 8) << 1) | 1u;
    for (uint32_t k = 0u; k < 2000u; k++) {
        if (REG32(base + 0x44u) & 2u) {
            REG32(base + 0x50u) = 2u;
            return 0u;
        }
    }
    return 1u;
}

/* The gains due, for the L1C firmware of our own; and once it has set them (`bad`: not) */
static uint32_t rxgain_lite_steps(uint32_t n_ant) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    for (uint32_t a = 0u; a < n_ant; a++) {
        if (!g_rxg_on) {
            uint32_t idx = mb->gain_idx[a];
            if (idx >= RXGAIN_STEPS) idx = RXGAIN_STEPS - 1u;
            g_rxg_base[a] = (idx > 16u) ? (idx - 16u) : 0u;
            g_rxg[a].down = idx - g_rxg_base[a];
        } else if (g_rxg_fix == RXGAIN_AUTO) {
            uint32_t k = g_rxg_base[a] + g_rxg[a].down;
            if (g_rxg[a].down >= FPVOS_GAIN_MAX_DOWN && k < RXGAIN_STEPS - 1u) {
                uint32_t shift = (RXGAIN_STEPS - 1u) - k;
                if (shift > 8u) shift = 8u;
                g_rxg_base[a] += shift;
                g_rxg[a].down -= shift;
            } else if (g_rxg[a].down == 0u && g_rxg_base[a] > 0u) {
                uint32_t shift = g_rxg_base[a];
                if (shift > 8u) shift = 8u;
                g_rxg_base[a] -= shift;
                g_rxg[a].down += shift;
            }
        }
    }
    g_rxg_on = 1u;
    uint32_t packed = 0u;
    for (uint32_t a = 0u; a < n_ant; a++) {
        uint32_t base = (g_rxg_fix == RXGAIN_AUTO) ? g_rxg_base[a] : 0u;
        uint32_t down = (g_rxg_fix == RXGAIN_AUTO) ? g_rxg[a].down : (g_rxg_fix & 63u);
        uint32_t k = fpvos_rx_gain_index(base, down, fpvos_rxgain_ctl_trim(g_rxg_ctl, a), RXGAIN_STEPS);
        packed |= (k << (a << 3));
    }
    return packed;
}
static void rxgain_lite_done(uint32_t n_ant, uint32_t bad) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    for (uint32_t a = 0u; a < n_ant; a++) {
        uint32_t k = mb->gain_idx[a], byte = mb->gain_byte[a];
        g_rxg_tlm[a] = 0x80000000u | ((k & 0x7fu) << 24) | ((g_rxg_err & 0xffu) << 16) | (k << 8) | byte;
        if (!bad && g_rxg[a].wait) g_comb_new = 4u;
        if (!bad) fpvos_rx_gain_written(&g_rxg[a]);
    }
    g_rxg_err += bad;
}

static void rxgain_fem(void) {
    const uint32_t byp = fpvos_rxgain_ctl_fem_bypass(g_rxg_ctl);
    if (byp || g_rxg_fem_set) {
        REG32(RF_GPIO_BANK2) = (REG32(RF_GPIO_BANK2) & ~FPVOS_RXGAIN_FEM_BYP_MASK) | byp;
        g_rxg_fem_set = byp;
    }
}

static void rxgain_apply(void) {
    const uint32_t n_ant = g_comb_on == 2u ? 4u : 2u;
    if (l1c_lite_on()) {
        const uint32_t steps = rxgain_lite_steps(n_ant);
        rxgain_lite_done(n_ant, l1c_lite_rpc(FPVOS_L1C_CMD_SET_GAIN_STEPS, n_ant == 4u ? 0x0fu : 0x03u, steps, 0u) != FPVOS_L1C_OK);
    } else {
        const uint32_t t = REG32((uint32_t)TG_S2DSP_L1C_RX_GAIN_TABLE_PTR);
        if (t < 0x73002b54u || t > 0x73003000u || (t & 3u)) { g_rxg_err++; return; }
        for (uint32_t a = 0u; !g_rxg_on && a < 4u; a++) {
            uint32_t byte = (RXGAIN_WORD(a) >> 17) & 0xffu, k = 0u;
            while (k < RXGAIN_STEPS && (REG32(t + 4u * k) & 0xffu) != byte) k++;
            if (k == RXGAIN_STEPS) {
                if (a >= 2u) k = g_rxg_base[a & 1u];
                else { g_rxg_err++; return; }
            }
            g_rxg_base[a] = k;
        }
        g_rxg_on = 1u;
        const uint32_t n_ports = n_ant >> 1;
        for (uint32_t p = 0u; p < n_ports; p++) {
            uint32_t bad = rfspi_write(p, 0x7c00u);
            for (uint32_t ch = 0u; ch < 2u; ch++) {
                const uint32_t a = 2u * p + ch;
                const uint32_t down = g_rxg_fix == RXGAIN_AUTO ? g_rxg[a].down : g_rxg_fix & 63u;
                const uint32_t k = fpvos_rx_gain_index(g_rxg_base[a], down, fpvos_rxgain_ctl_trim(g_rxg_ctl, a), RXGAIN_STEPS);
                const uint32_t byte = REG32(t + 4u * k) & 0xffu;
                if (!bad) bad = rfspi_write(p, (ch ? 0x2d00u : 0x2500u) | byte);
                g_rxg_tlm[a] = 0x80000000u | (down << 24) | ((g_rxg_err & 0xffu) << 16) | (k << 8) | byte;
                if (!bad && g_rxg[a].wait) g_comb_new = 4u;
                if (!bad) fpvos_rx_gain_written(&g_rxg[a]);
            }
            g_rxg_err += bad;
        }
    }
    rxgain_fem();
}

static void rxgain_keep(void) {
    const uint32_t mid = (g_block_lin + FPVOS_SCHED_TICKS_SF * 3u / 2u + 12288u) % FPVOS_SCHED_WRAP;
    const uint32_t ours = g_rr_fast && SCHED->enable == FPVOS_SCHED_MAGIC &&
                          !fpvos_sched_clear(mid, SCHED->next_tx, SCHED->period_q8, SCHED->burst_ticks, RXGAIN_OURS);
    const int lite = l1c_lite_on();
    const uint32_t n_ant = g_comb_on == 2u ? 4u : 2u;
    for (uint32_t a = 0u; g_rxg_fix == RXGAIN_AUTO && g_rxg_on && a < n_ant; a++) {
        uint32_t pwr = lite ? g_lite_pwr[a] : (ours ? 0u : REG32(RXDFE_POWER(a)));
        if (fpvos_rx_gain_ms(&g_rxg[a], pwr)) g_rxg_due = 1u;
    }
    if (!lite && g_rxg_on && ++g_rxg_n % RXGAIN_EVERY == 0u) g_rxg_due = 1u;
    if (!g_rxg_due || g_rxg_err >= 16u) return;
    const uint32_t now = bb_now();
    if (!fpvos_sched_spi0_free(now, SCHED->next_tx, SCHED->period_q8, SCHED->burst_ticks)) return;
    if (g_bins_words && g_bins.on && g_track.taken && !g_track.missed && !fpvos_track_pause(&g_bins, g_block_lin, now)) return;
    g_rxg_due = 0u;
    rxgain_apply();
}

/* ---- Streaming from the IQ dump ring ---- */
#define STREAM_F_RING       0x100u
#define STREAM_F_HOLD       0x200u
#define STREAM_F_DDC        0x800u
#define STREAM_F_BOTH       0x1000u
#define STREAM_F_QUAD       0x2000u
#define DDC_BYTES           22400u
#define RX_RATE2            REG32(L1C_CTRL_BASE + 0x90u)
#define RING_BLOCK          (g_rr_fast ? 89600u : IQ_RING_SUBFRAME)
#define RING_BLOCKS         (g_rr_fast ? 8u : 6u)
#define RING_BLOCKS_MAX     8u
#define RING_BEHIND_MAX     (RING_BLOCKS - 2u)
#define HOLD_MIN_C44B       600u
#define SEARCH_IS_HELD()    ((l1c_lite_on() || REG32(L1C_SEARCH_BR) == L1C_SEARCH_HOLD) ? 1u : 0u)
#define RING_INSIDE         12288u
#define RING_WRITTEN_TICKS  36864u
#define RING_STAMP_TICKS    5560u
/* A block over the other DMA is stamped with RING_STAMP_TICKS of the ms after it, 109 us after its last sample is written, and
 * the replies' delay was found with that. Measured live: without this the bursts seem 108..109 us early with Door 2. */
#define DOOR2_STAMP_TICKS   13394u
#define DOOR2_WR_CNT        ((uint32_t)TG_S2DSP_RXDFE_DOOR2_WR_CNT)
#define DOOR2_LANE_STRIDE   ((uint32_t)TG_S2DSP_RXDFE_DOOR2_LANE_STRIDE)
#define DOOR2_RING_WORDS    ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS)
#define DOOR2_BLOCKS        ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BLOCKS)
#define DOOR2_BLK_SAMPS     11200u
#define DOOR2_BLK_BYTES     44800u
#define DOOR2_INSIDE_SAMPS  1536u
static uint32_t g_rr_rd, g_rr_seq, g_rr_sf[RING_BLOCKS_MAX], g_rr_ptr, g_rr_bb, g_rr_behind, g_rr_unsure;
static uint32_t g_d2_on, g_d2_wr0, g_d2_rd_samps, g_d2_wr_samps, g_d2_end_lin, g_d2_have_lin;

static void search_hold_poll(const volatile uint32_t *l1c) {
    if (l1c[6] >= HOLD_MIN_C44B && (l1c[31] & 0xffffu) == 0x0404u &&
        (REG32(L1C_RF_CUR_NF) & 0xffffu) == (l1c[2] & 0xffffu)) search_hold();
}

static uint32_t ring_watch(uint32_t base) {
    if (g_d2_on) {
        uint32_t w1, w2, bb, tries = 0u;
        do {
            w1 = REG32(DOOR2_WR_CNT) - g_d2_wr0;
            bb = REG32(BB_TIMER_0);
            w2 = REG32(DOOR2_WR_CNT) - g_d2_wr0;
        } while (w2 - w1 > 16u && ++tries < 8u);
        g_d2_wr_samps = w1;
        g_rr_ptr = (w1 % DOOR2_RING_WORDS) * 4u;
        g_rr_bb = bb;
        return (w1 - g_d2_rd_samps) / DOOR2_BLK_SAMPS;
    }
    uint32_t c1, c2, bb, tries = 0u;
    do {
        c1 = REG32(base + 0x5cu);
        bb = REG32(BB_TIMER_0);
        c2 = REG32(base + 0x5cu);
    } while (c2 - c1 > 64u && ++tries < 8u);
    uint32_t off = c1 - IQ_RING_BASE;
    if (off >= RING_BLOCKS * RING_BLOCK) return RING_BLOCKS;
    g_rr_ptr = off;
    g_rr_bb = bb;
    uint32_t blk = off / RING_BLOCK, pos = off % RING_BLOCK;
    uint32_t sf1 = 1u + ((bb >> 20) & 0x3ffu), prev = (blk + RING_BLOCKS - 1u) % RING_BLOCKS;
    if (pos >= RING_INSIDE) g_rr_sf[blk] = sf1;
    else if ((bb & 0xfffffu) >= RING_WRITTEN_TICKS && g_rr_sf[prev] == 0u && blk != g_rr_rd) g_rr_sf[prev] = sf1;
    return blk;
}

static uint32_t ring_next(uint32_t base, uint32_t *end_bb28) {
    if (g_d2_on) {
        uint32_t avail = ring_watch(base);
        g_rr_unsure = 0u;
        if (avail == 0u) return 0u;
        uint32_t skip = 0u;
        if (avail > DOOR2_BLOCKS - 2u) {
            skip = avail - 1u;
            g_d2_rd_samps += skip * DOOR2_BLK_SAMPS;
            g_rr_seq += skip;
            g_rr_rd = (g_rr_rd + skip) % DOOR2_BLOCKS;
            avail = 1u;
        }
        uint32_t end_s = g_d2_rd_samps + DOOR2_BLK_SAMPS;
        uint32_t dt_samps = g_d2_wr_samps - end_s;
        uint32_t dt_ticks = (dt_samps * 384u) / 35u;
        uint32_t meas_lin = (fpvos_sched_sub(fpvos_sched_lin(g_rr_bb), dt_ticks) + DOOR2_STAMP_TICKS) % FPVOS_SCHED_WRAP;
        if (!g_d2_have_lin) {
            g_d2_end_lin = meas_lin;
            g_d2_have_lin = 1u;
        } else {
            /* RXDFE and BB_TIMER_0 share the 247 MHz AFE PLL: advance by exact 122,880 ticks/ms
             * and ignore transient BB_TIMER_0 latch stalls (e.g. 10 us AFE_TX2 pre-warm on L1C). */
            g_d2_end_lin = (g_d2_end_lin + (skip + 1u) * FPVOS_SCHED_TICKS_SF) % FPVOS_SCHED_WRAP;
            int32_t err = (int32_t)fpvos_sched_sub(meas_lin, g_d2_end_lin);
            if (err >= (int32_t)(FPVOS_SCHED_WRAP / 2u)) err -= (int32_t)FPVOS_SCHED_WRAP;
            if (err > 64 && err < 512) g_d2_end_lin = (g_d2_end_lin + 1u) % FPVOS_SCHED_WRAP;
            else if (err < -64 && err > -512) g_d2_end_lin = fpvos_sched_sub(g_d2_end_lin, 1u);
        }
        *end_bb28 = ((g_d2_end_lin / FPVOS_SCHED_TICKS_SF) << 20) | (g_d2_end_lin % FPVOS_SCHED_TICKS_SF);
        g_rr_behind = avail - 1u;
        uint32_t src = IQ_RING_BASE + g_rr_rd * DOOR2_BLK_BYTES;
        g_rr_rd = (g_rr_rd + 1u) % DOOR2_BLOCKS;
        g_d2_rd_samps = end_s;
        g_rr_seq++;
        if (g_rr_seq == 0u) g_rr_seq = 1u;
        return src;
    }
    uint32_t blk = ring_watch(base);
    g_rr_unsure = 0u;
    if (blk >= RING_BLOCKS || blk == g_rr_rd) return 0u;
    uint32_t avail = (blk + RING_BLOCKS - g_rr_rd) % RING_BLOCKS;
    if (avail > RING_BEHIND_MAX) {
        g_rr_seq += avail - 4u;
        for (; g_rr_rd != (blk + RING_BLOCKS - 4u) % RING_BLOCKS; g_rr_rd = (g_rr_rd + 1u) % RING_BLOCKS) g_rr_sf[g_rr_rd] = 0u;
        avail = 4u;
    }
    uint32_t sf = g_rr_sf[g_rr_rd];
    if (sf == 0u) {
        uint32_t back = avail, at = g_rr_sf[blk];
        if (at == 0u) {
            back--;
            at = g_rr_sf[(blk + RING_BLOCKS - 1u) % RING_BLOCKS];
        }
        if (at == 0u) {
            g_rr_unsure = 1u;
            return 0u;
        }
        sf = 1u + (at - 1u + 1024u - back) % 1024u;
    }
    *end_bb28 = ((sf % 1024u) << 20) | RING_STAMP_TICKS;
    g_rr_behind = avail - 1u;
    uint32_t src = IQ_RING_BASE + g_rr_rd * RING_BLOCK;
    g_rr_sf[g_rr_rd] = 0u;
    g_rr_rd = (g_rr_rd + 1u) % RING_BLOCKS;
    g_rr_seq++;
    if (g_rr_seq == 0u) g_rr_seq = 1u;
    return src;
}

/* ---- CEVA-XC DSP control & barrier-safe boot ---- */
#define DSP_CTL_ARM         0u
#define DSP_CTL_STATUS      1u
#define DSP_CTL(o)          REG32((uint32_t)TG_S2DSP_DSP_CTL_BASE + (o))
#define DSP_CRG(o)          REG32((uint32_t)TG_S2DSP_DSP_CRG_BASE + (o))
#define DSP_DMEM(o)         REG32((uint32_t)TG_S2DSP_DSP_DMEM_AXI + (o))
#define DSP_PLL_MULT_780    63u         /* stock 780 MHz DSP_PLL multiplier (0x8524203f) */
#define DSP_BOOT_TIMEOUT    614400u     /* 5 ms at 122.88 MHz */
#define DSP_MB              0x100u
#define DSP_MB_MAGIC        ((uint32_t)TG_S2DSP_DSP_MAGIC)
#define DSP_OP_RING_BLOCK   1u
#define DSP_OP_RESAMPLE     2u
#define DSP_OP_BINS         3u
#define DSP_OP_SEEK         4u
#define DSP_OP_GATHER       5u
#define DSP_OP_REPLY        6u
#define DSP_OP_GATHER4      7u
#define DSP_OP_GATHER4_P16  8u
#define DSP_OP_OTHER        9u          /* on to the image's other program, for 5 MHz or for wide links; the magic tells which runs */
#define DSP_STRIDE          0x130u
#define DSP_COMB            0x138u
#define DSP_MEAN_OF         0x13cu
#define DSP_MEAN_BY         0x140u
#define DSP_COV             0x3c0u
#define DSP_WEIGHTS         0x5c0u
#define RX_SETTLES          9216u
#define DSP_TAB             0x1e000u
#define BINS_BYTES          22528u
#define DSP_UNTOUCHED       0x80008000u
#define WIRE_WORDS          3072u
#define WIRE_WORDS_TLM      2752u
_Static_assert(64u + FPVOS_WORDS_END + 16u <= WIRE_WORDS_TLM && WIRE_WORDS_TLM + 132u <= WIRE_WORDS, "short slot");
#define TRACK_SURE          32u
#define TRACK_ANCHOR        128u
#define TRACK_OFF           (3 * FPVOS_BINS_ONE)  /* the prefix leaves 16 samples either way */
#define TRACK_ASIDE         (72 * FPVOS_BINS_ONE) /* 13 us */
#define TRACK_ASIDES        6u
#define TRACK_PLACED        (TRACK_ASIDES + 1u)
#define TRACK_REPLIES       0x80000000u
#define DSP_JOB_MAX_BB      135168u /* 1,100 us @ 122.88 MHz */
#define DSP_JOB_MAX_CYC     500000u /* ~1,200 us @ 416 MHz safety fallback */
enum { DSP_STOCK, DSP_ARMED, DSP_RUNS, DSP_FAILED };
static uint32_t g_dsp_state, g_dsp_boot, g_dsp_boot_ticks, g_dsp_jobs, g_dsp_late, g_dsp_bad, g_dsp_ticks, g_dsp_max,
                g_dsp_c44b, g_dsp_at_bb, g_dsp_t0_bb, g_dsp_t0_cyc, g_dsp_tries, g_dsp_other_cyc;

/* Convert 122.88 MHz BB ticks to 624 MHz equivalent for s2_dsp_image_report() compatibility (624 / 122.88 = 650 / 128). */
static inline uint32_t bb_to_624(uint32_t bb_ticks) {
    return (bb_ticks * 650u) >> 7;
}

static void dsp_wr(uint32_t addr, uint32_t val, uint32_t wait) {
    REG32(addr) = val;
    cm7_dsb();
    if (wait) {
        uint32_t t0 = bb_now(), c0 = cm7_cycles();
        while (bb_since(t0) < 500u && (uint32_t)(cm7_cycles() - c0) < 40000u) {
            (void)s2_dwc3_poll(&g_usb);
        }
    }
}

static void dsp_clk_init(void) {
    dsp_wr(PMU_UNLOCK_REG, PMU_UNLOCK_MAGIC, 0u);
    uint32_t pll = REG32(PMU_DSP_PLL_CTRL), want = pll | (1u << 24);
    if ((want & 0xfffu) < DSP_PLL_MULT_780) want = (want & ~0xfffu) | DSP_PLL_MULT_780;
    if (want != pll) dsp_wr(PMU_DSP_PLL_CTRL, want & ~0x80000000u, 1u);
    uint32_t t0 = bb_now(), c0 = cm7_cycles();
    while ((REG32(PMU_DSP_PLL_CTRL) & 0x80000000u) == 0u &&
           bb_since(t0) < 245760u && (uint32_t)(cm7_cycles() - c0) < 1200000u) {
        (void)s2_dwc3_poll(&g_usb);
    }
    dsp_wr(PMU_DSP_CLK_DIV, 0xf0001000u, 0u); /* stock full speed (/1) */
    dsp_wr(PMU_DSP_CLK_SEL, 0x00c00080u, 0u); /* select DSP_PLL */
    dsp_wr(PMU_UNLOCK_REG, 0u, 0u);           /* relock PMU */
}

static void dsp_boot(void) {
    const uint32_t ctl = (uint32_t)TG_S2DSP_DSP_CTL_BASE;
    const uint32_t crg = (uint32_t)TG_S2DSP_DSP_CRG_BASE;
    const uint32_t mb  = (uint32_t)TG_S2DSP_DSP_DMEM_AXI + DSP_MB;
    g_dsp_at_bb = bb_now();
    dsp_wr(ctl + 8u, 1u, 1u);               /* stall */
    dsp_wr(crg + 0x18u, 0x40u, 1u);         /* assert reset 0 */
    dsp_wr(crg + 0x1cu, 0x40u, 1u);         /* assert reset 1 */
    dsp_clk_init();                         /* guarantee 780 MHz DSP_PLL locked while in reset */
    dsp_wr(ctl + 4u, g_dsp_boot, 0u);       /* boot vector */
    dsp_wr(ctl + 8u, 1u, 1u);               /* hold stall */
    dsp_wr(crg + 0x90u, 3u, 1u);            /* release reset 0 */
    dsp_wr(crg + 0x94u, 3u, 1u);            /* release reset 1 */
    REG32(mb) = 0u;                         /* clear mailbox only when DMEM is out of reset and core stalled */
    REG32(mb + 4u) = 0u;
    cm7_dsb();
    dsp_wr(ctl + 8u, 0u, 1u);               /* unstall */
    uint32_t tk = bb_now(), c0 = cm7_cycles();
    dsp_wr(ctl + 0xcu, 0x20u, 0u);          /* kick */
    cm7_isb();
    while (REG32(mb) != DSP_MB_MAGIC &&
           bb_since(tk) < DSP_BOOT_TIMEOUT &&
           (uint32_t)(cm7_cycles() - c0) < 2500000u) {
        (void)s2_dwc3_poll(&g_usb);
    }
    cm7_dsb();
    g_dsp_boot_ticks = bb_since(tk);
    g_dsp_state = REG32(mb) == DSP_MB_MAGIC ? DSP_RUNS : DSP_FAILED;
}

/* The image has two programs: the 5 MHz one, with which it starts, and the one for wide links (fpvos_burst.h). Each goes on to the
 * other as a job, without a reset. The DSP has to be done with the one before. The radio's timer stands still while its rate is changed: by cycles. */
static void dsp_other(uint32_t magic) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB) == magic) return;
    DSP_DMEM(DSP_MB) = 0u;
    cm7_dsb();
    const uint32_t c0 = cm7_cycles();
    DSP_DMEM(DSP_MB + 4u) = DSP_OP_OTHER;
    cm7_dsb();
    while (DSP_DMEM(DSP_MB) != magic && (uint32_t)(cm7_cycles() - c0) < 2500000u) (void)s2_dwc3_poll(&g_usb);
    const uint32_t took = (uint32_t)(cm7_cycles() - c0);
    if (took > g_dsp_other_cyc) g_dsp_other_cyc = took;
    if (DSP_DMEM(DSP_MB) != magic) g_dsp_state = DSP_FAILED;
}

static void dsp_swap(const volatile uint32_t *l1c) {
    g_dsp_c44b = l1c[6];
    const uint32_t d0 = l1c[35];
    REG32(L1C_CTRL_BASE + 0x88u) = FIQ_MAGIC;
    cm7_dsb();
    if (!l1c_lite_on()) {
        for (uint32_t w = 0u; w < 10u && l1c[35] == d0; w++) ap_delay_ms(1u);
    }
    ap_delay_ms(2u);
    g_dsp_tries = 0u;
    do dsp_boot(); while (g_dsp_state != DSP_RUNS && ++g_dsp_tries < 3u);
}

/* ---- Replies ---- */
static uint32_t reply_begin(void) {
    struct fpvos_sched *sc = SCHED;
    if (!g_loop.on || g_dsp_state != DSP_RUNS || sc->enable != FPVOS_SCHED_MAGIC) return 0u;
    for (uint32_t n = sc->consume_seq, i = 0u; i < 2u; i++, n++) {
        const uint32_t k = n & 1u, state = sc->slot[k].state;
        if (state == FPVOS_SLOT_PLAYING) return 0u;
        if (state == FPVOS_SLOT_READY && sc->slot[k].seq == n) continue;
        sc->slot[k].state = FPVOS_SLOT_FREE;
        fpvos_loop_next(&g_loop, (volatile uint32_t *)(uintptr_t)(sc->slot[k].addr + FPVOS_SLOT_MSG_AT));
        g_make_seq = n;
        g_make_sym = 0u;
        g_make = 1u;
        return 1u;
    }
    return 0u;
}

static uint32_t reply_step(void) {
    if (!g_make && !reply_begin()) return 0u;
    if (DSP_DMEM(DSP_MB + 4u) != 0u) return 1u;
    const uint32_t k = g_make_seq & 1u, s = g_make_sym++, slot = SCHED->slot[k].addr;
    if (s == FPVOS_SLOT_SYMBOLS) {
        g_make = 0u;
        if (sched_set_ready(k, g_make_seq) != 0) g_duplex_rejects++;
        return 1u;
    }
    DSP_DMEM(DSP_MB + 0x08u) = slot + FPVOS_SLOT_MSG_AT + 4u * FPVOS_SLOT_MSG_WORDS * s;
    DSP_DMEM(DSP_MB + 0x0cu) = slot + FPVOS_SLOT_SYM_AT + FPVOS_SLOT_SYM_BYTES * s;
    DSP_DMEM(DSP_MB + 0x10u) = slot + FPVOS_SLOT_TURNS_AT;
    cm7_dsb();
    DSP_DMEM(DSP_MB + 0x04u) = DSP_OP_REPLY;
    cm7_dsb();
    return 1u;
}

static uint32_t block_has_reply(uint32_t from, uint32_t ticks) {
    return SCHED->enable == FPVOS_SCHED_MAGIC &&
           !fpvos_sched_clear((g_block_lin + from + ticks / 2u) % FPVOS_SCHED_WRAP, SCHED->next_tx, SCHED->period_q8,
                              SCHED->burst_ticks, ticks / 2u + RX_SETTLES);
}

static uint32_t comb_block(uint32_t src) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB + 4u) != 0u) return 0u;
    const uint32_t n = g_comb_on == 2u ? 4u : 2u;
    const uint32_t stride = n == 4u ? FPVOS_COMB_RAW4_WORDS : FPVOS_COMB_RAW_WORDS;
    const uint32_t t0_bb = bb_now();
    const uint32_t t0_cyc = cm7_cycles();
    if (g_d2_on) DSP_DMEM(DSP_STRIDE) = DOOR2_LANE_STRIDE;
    DSP_DMEM(DSP_MB + 0x08u) = src;
    cm7_dsb();
    DSP_DMEM(DSP_MB + 0x04u) = g_d2_on ? DSP_OP_GATHER4_P16 : (n == 4u ? DSP_OP_GATHER4 : DSP_OP_GATHER);
    cm7_dsb();
    while (DSP_DMEM(DSP_MB + 4u) != 0u) {
        (void)s2_dwc3_poll(&g_usb);
        if (bb_since(t0_bb) >= DSP_JOB_MAX_BB / 2u || (uint32_t)(cm7_cycles() - t0_cyc) >= DSP_JOB_MAX_CYC / 2u) return 0u;
    }
    fpvos_comb_cov r[FPVOS_COMB_PARTS];
    const volatile int32_t *raw = (const volatile int32_t *)(uintptr_t)((uint32_t)TG_S2DSP_DSP_DMEM_AXI + DSP_COV);
    int32_t w[FPVOS_COMB_PARTS][FPVOS_COMB_MAX][2], less[FPVOS_COMB_PARTS][2], from = 1, to = 0;
    uint32_t deaf = 0u;
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        fpvos_comb_read_n(raw + k * stride, n, &r[k]);
        if (block_has_reply(k * 30720u, 30720u)) deaf |= 1u << k;
    }
    for (uint32_t a = 0u; a < n; a++) {
        uint32_t acc = 0u, cnt = 0u;
        for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
            if (deaf & (1u << k)) continue;
            acc += fpvos_l1c_comb_cov_power(r[k].p[a]);
            cnt++;
        }
        g_lite_pwr[a] = cnt ? (acc / cnt) : 0u;
    }
    if (g_bins_words && g_bins.on && g_track.taken && !g_track.missed) {
        const int32_t period = g_bins.period / FPVOS_BINS_ONE;
        from = fpvos_track_mod(g_bins.pos / FPVOS_BINS_ONE - 16, period);
        if (from >= FPVOS_BINS_BLOCK) from -= period;
        to = from + FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL;
    }
    if (g_comb_new && --g_comb_new == 0u) fpvos_comb_forget(&g_comb);
    fpvos_comb_block(&g_comb, r, from, to, deaf, w);
    fpvos_comb_offset_n(raw, stride, n, deaf, (const int32_t (*)[FPVOS_COMB_MAX][2])w, less);
    for (uint32_t p = 0u; p < FPVOS_COMB_PARTS; p++) {
        const uint32_t off = DSP_WEIGHTS + 20u * p;
        DSP_DMEM(off) = ((uint32_t)less[p][0] & 0xffffu) | ((uint32_t)less[p][1] << 16);
        for (uint32_t i = 0u; i < n; i++) {
            DSP_DMEM(off + 4u + 4u * i) = ((uint32_t)w[p][i][0] & 0xffffu) | ((uint32_t)w[p][i][1] << 16);
        }
    }
    if (g_comb.in_burst) {
        uint32_t s[4] = { 0u, 0u, 0u, 0u };
        for (uint32_t i = 0u; i < n; i++) s[i] = (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[i], 1u);
        g_comb_tlm  = s[0] | (s[1] << 16);
        g_comb_tlm2 = s[2] | (s[3] << 16);
    }
    g_comb_took_bb = bb_since(t0_bb);
    return 1u;
}

static uint32_t dsp_start(uint32_t src, uint32_t dst0, uint32_t dst1, uint32_t ddc, uint32_t len) {
    if (g_dsp_state != DSP_RUNS || !g_rr_fast) return 0u;
    if (DSP_DMEM(DSP_MB + 4u) != 0u) { g_dsp_late++; return 0u; }
    if (len) REG32(dst0) = REG32(dst0 + len - 4u) = DSP_UNTOUCHED;
    g_dsp_t0_bb = fpvos_sched_sub(bb_now(), g_comb_took_bb);
    g_dsp_t0_cyc = cm7_cycles();
    if (g_d2_on) DSP_DMEM(DSP_STRIDE) = DOOR2_LANE_STRIDE;
    DSP_DMEM(DSP_COMB) = g_comb_took_bb != 0u ? (g_d2_on ? 3u : g_comb_on) : 0u;
    uint32_t of = 0u, n = 0u;
    for (uint32_t k = 0u; k < 10u; k++) if (!block_has_reply(k * 12288u, 12288u)) of |= 1u << k, n++;
    if (n < 4u) of = 0x3ffu, n = 10u;
    DSP_DMEM(DSP_MEAN_OF) = of;
    DSP_DMEM(DSP_MEAN_BY) = (1u << 26) / 560u / n;
    DSP_DMEM(DSP_MB + 0x08u) = src;
    DSP_DMEM(DSP_MB + 0x0cu) = dst0;
    DSP_DMEM(DSP_MB + 0x10u) = dst1;
    if (ddc == DSP_OP_BINS) {
        DSP_DMEM(DSP_MB + 0x10u) = (uint32_t)g_bins_step.first;
        DSP_DMEM(DSP_MB + 0x14u) = g_bins_step.count;
        DSP_DMEM(DSP_MB + 0x18u) = g_bins_step.place;
        DSP_DMEM(DSP_MB + 0x24u) = g_bins_words ? 64u : 0u;
        DSP_DMEM(DSP_MB + 0x28u) = g_bins_step.k;
    }
    if (ddc == DSP_OP_SEEK) DSP_DMEM(DSP_MB + 0x14u) = 0u;
    cm7_dsb();
    DSP_DMEM(DSP_MB + 0x04u) = ddc ? ddc : DSP_OP_RING_BLOCK;
    cm7_dsb();
    return 1u;
}

static uint32_t dsp_done(uint32_t src, uint32_t dst0, uint32_t ddc, uint32_t len) {
    uint32_t dt_bb;
    do {
        (void)s2_dwc3_poll(&g_usb);
        dt_bb = bb_since(g_dsp_t0_bb);
    } while (DSP_DMEM(DSP_MB + 4u) != 0u && dt_bb < DSP_JOB_MAX_BB &&
             (uint32_t)(cm7_cycles() - g_dsp_t0_cyc) < DSP_JOB_MAX_CYC);
    if (DSP_DMEM(DSP_MB + 4u) != 0u || dt_bb >= DSP_JOB_MAX_BB) { g_dsp_late++; return 0u; }
    uint32_t dt624 = bb_to_624(dt_bb);
    g_dsp_jobs++;
    g_dsp_ticks += dt624 >> 3;
    if (dt624 > g_dsp_max) g_dsp_max = dt624;
    if (ddc) {
        uint32_t words = ddc == DSP_OP_BINS && g_bins_words;
        if (!len || ((words || REG32(dst0) != DSP_UNTOUCHED) && REG32(dst0 + len - 4u) != DSP_UNTOUCHED)) return 1u;
        g_dsp_bad++;
        return 0u;
    }
    for (uint32_t o = 0u; o < FIQ_CHUNK_BYTES - 64u; o += 8172u) {
        if (REG32(dst0 + o) != REG32(src + 2u * o)) { g_dsp_bad++; return 0u; }
    }
    return 1u;
}

__attribute__((noinline))
static void ring_copy(uint32_t dst, uint32_t src, uint32_t n) {
    uint32_t end = dst + n;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "cmp   %1, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src), "+r"(dst)
        : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory"
    );
}

__attribute__((noinline))
static void fast_copy32(uint32_t dst_addr, uint32_t src_addr, uint32_t nbytes_mult128) {
    uint32_t end = src_addr + nbytes_mult128;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "cmp   %0, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src_addr), "+r"(dst_addr)
        : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory"
    );
}

static void dsp_table(void) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB + 4u) != 0u) return;
    for (uint32_t i = 0u; i < FPVOS_TAB_MAPS; i++) DSP_DMEM(DSP_TAB + 4u * i) = fpvos_tab_word(g_track.step, i);
    cm7_dsb();
    g_track.table = g_track.step;
    g_tab_new = 0u;
}

/* The reply to the burst whose symbol 0 has just come */
static uint32_t track_reply_now(uint32_t *frac) {
    return fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, (bb_now() + 2u * FPVOS_SCHED_TICKS_SF) % FPVOS_SCHED_WRAP, frac);
}

/* The first burst after a change is `by` samples / 4096 behind the place we took it at: go over it again, the ring still has it. Two
 * blocks back, as a window may begin in the one before. */
static int track_again(int32_t by) {
    if (g_d2_on || g_rr_behind + 5u > RING_BLOCKS) return 0;
    g_rr_rd = (g_rr_rd + RING_BLOCKS - 2u) % RING_BLOCKS;
    g_bins.pos += 2 * FPVOS_BINS_BLOCK * FPVOS_BINS_ONE + by;
    g_bins.k = g_bins.run = g_bins.hist = 0u;
    g_track.b.got = 0u;
    return 1;
}

/* Symbol 0 tells of a change of width in time for the reply: without one the air unit sends the burst again */
static void track_head(void) {
    const int32_t *h = g_track.b.head;
    const volatile uint32_t *said = (const volatile uint32_t *)(uintptr_t)((uint32_t)TG_S2DSP_DSP_DMEM_AXI + FPVOS_AT_SAID + FPVOS_ROW); /* header symbol 1 */
    const int fits = FPVOS_SYM0_FITS(h[FPVOS_NUM_ALONG - FPVOS_NUM_HEAD], h[FPVOS_NUM_ALL - FPVOS_NUM_HEAD]);
    if (g_carry == CARRY_REPLY && g_aside < TRACK_PLACED) {
        const int half = fits && g_halves < 5u && fpvos_wide_half(said, 1u);
        const int32_t by = fits ? fpvos_track_late(h) - (g_bins.pos & (FPVOS_BINS_ONE - 1)) + (half ? FPVOS_BINS_WINDOW / 2 * FPVOS_BINS_ONE : 0)
                                : fpvos_wide_aside(g_aside) * TRACK_ASIDE;
        const uint32_t tries = g_aside;
        g_halves += half != 0;
        g_aside = !fits ? tries + 1u : half ? TRACK_ASIDES : TRACK_PLACED;
        if (fits) g_aside_by = 0;
        if ((fits ? half || by > TRACK_OFF || by < -TRACK_OFF : tries < TRACK_ASIDES) && track_again(by)) {
            if (!fits) g_aside_by += by;
            return;
        }
        g_bins.pos -= g_aside_by; /* found nowhere: the next one is due at the place again */
        g_aside_by = 0;
        g_aside = TRACK_PLACED;
    }
    if (g_carry == CARRY_REPLY && fits) {
        uint32_t frac, tx = track_reply_now(&frac);
        sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
        cm7_dsb();
        SCHED->enable = FPVOS_SCHED_MAGIC;
        g_muted = 0u;
        g_carry = CARRY_NOT;
    } else if (g_carry == CARRY_NOT && (g_burst_go & (FPVOS_BURST_ORDER | FPVOS_BURST_ORDER_LEAVE)) == FPVOS_BURST_ORDER &&
               g_seek_on && g_seek.state == FPVOS_SEEK_HAS && g_ul_known && !g_muted && g_track.taken >= TRACK_SURE && g_track.missed == 0u) {
        g_says = fits && fpvos_wide_says(5u, said) ? g_says + 1u : 0u;
        if (fits && g_says < 2u) return;
        sched_stop(); /* the last one gets no reply either: that would be on the air when the radio has to change over */
        g_carry_tx = track_reply_now(&g_carry_frac);
        if (fits) fpvos_sched_advance(&g_carry_tx, &g_carry_frac, (uint32_t)fpvos_track_ticks(g_bins.period));
        g_carry = fits ? CARRY_LAST : CARRY_SEEN;
        g_says = 0u;
    }
}

static void track_block(uint32_t num) {
    if (g_bins_step.count == 0u) return;
    fpvos_burst_add(&g_track.b, (const volatile uint32_t *)(uintptr_t)num, g_bins_step.k, g_bins_step.count, g_bins_step.place);
    if (g_bins_step.k <= 2u && g_bins_step.k + g_bins_step.count > 2u && (g_track.b.got & 7u) == 7u) track_head();
    fpvos_loop_heard(&g_loop, (const volatile uint32_t *)(uintptr_t)(num + FPVOS_WORDS_AT), g_bins_step.k, g_bins_step.count);
    if (g_bins_step.k + g_bins_step.count != FPVOS_BINS_SYMS) return;
    if (g_carry == CARRY_LAST) g_carry = CARRY_SEEN;
    fpvos_track_burst(&g_track, &g_bins);
    if (g_seek_on) {
        const int right = fpvos_words_right((const volatile uint32_t *)(uintptr_t)(num + FPVOS_WORDS_AT));
        if (fpvos_seek_burst(&g_seek, g_rr_seq, &g_bins, &g_track, right) && SCHED->enable == FPVOS_SCHED_MAGIC) {
            if (!g_ul_known) {
                const uint32_t cg = SCHED->cur_gen;
                const uint32_t tx = cg ? SCHED->next_tx : SCHED->anchor_tx;
                const uint32_t fr = cg ? SCHED->next_frac : SCHED->anchor_frac;
                g_ul_after = fpvos_track_reply_after(&g_bins, g_block_lin, tx, fr & 0xffu);
                g_ul_known = 1u;
            }
            sched_stop();
            g_muted = 1u;
        }
        if (g_carry == CARRY_REPLY && g_seek.state != FPVOS_SEEK_HAS && (g_seek.state == FPVOS_SEEK_ING || g_seek.tried)) { /* it was not there */
            g_carry = CARRY_NOT;
            fpvos_seek_reset(&g_seek, &g_bins);
        }
        if (g_seek.state != FPVOS_SEEK_HAS) return;
        if (g_muted && g_track.missed == 0u && g_track.taken == TRACK_SURE) {
            uint32_t frac, soon = g_block_lin + 2u * (uint32_t)(fpvos_track_ticks(g_bins.period) >> 8);
            if (soon >= FPVOS_SCHED_WRAP) soon -= FPVOS_SCHED_WRAP;
            const uint32_t tx = fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, soon, &frac);
            sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
            SCHED->enable = FPVOS_SCHED_MAGIC;
            g_muted = 0u;
        }
    }
    g_bins_period = g_bins.period;
    if (g_track.missed || !g_ul_known || g_muted || (g_track.taken % TRACK_ANCHOR != 0u && g_track.taken != TRACK_SURE)) return;
    uint32_t frac, tx = fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, SCHED->next_tx, &frac);
    sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
}

static void iq_ring_stop(uint32_t base);

static uint32_t ring_fill_slot(uint32_t b0, uint32_t b1, uint32_t src, uint32_t ant, uint32_t end_bb28, uint32_t ddc) {
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0;
    uint32_t len = 0u;
    if (g_make) {
        const uint32_t t0 = bb_now();
        const uint32_t c0 = cm7_cycles();
        while (DSP_DMEM(DSP_MB + 4u) != 0u && bb_since(t0) < DSP_JOB_MAX_BB / 9u &&
               (uint32_t)(cm7_cycles() - c0) < DSP_JOB_MAX_CYC / 9u) {
            (void)s2_dwc3_poll(&g_usb);
        }
    }
    if (ddc) {
        if (g_seek_new) {
            fpvos_seek_reset(&g_seek, &g_bins);
            g_seek_new = 0u;
        }
        g_block_lin = fpvos_sched_sub(fpvos_sched_lin(end_bb28), FPVOS_SCHED_TICKS_SF + 24u * 8u);
        if (g_carry == CARRY_PLACE) {
            g_seek.at_seq = g_rr_seq;
            g_seek.at = fpvos_track_place(g_block_lin, g_ul_after, g_carry_tx, g_carry_frac, g_bins.period);
            g_seek.step = g_seek.good;
            fpvos_seek_try(&g_seek, g_rr_seq, &g_bins, &g_track);
            g_carry = CARRY_REPLY;
            g_aside = g_halves = 0u;
            g_aside_by = 0;
        }
        if (g_bins.k == 0u && (g_tab_new || fpvos_track_retune(&g_track))) dsp_table();
        ddc = g_seek_on && g_seek.state == FPVOS_SEEK_ING ? DSP_OP_SEEK :
              fpvos_bins_next(&g_bins, g_rr_seq, &g_bins_step) ? DSP_OP_BINS : DSP_OP_RESAMPLE;
        len = ddc == DSP_OP_SEEK ? 4u * FPVOS_SEEK_WORDS : ddc != DSP_OP_BINS ? DDC_BYTES : !g_bins_step.count ? 0u :
              g_bins_words ? FPVOS_NUM_BYTES : g_bins_step.count * 2048u;
    }
    g_comb_took_bb = 0u;
    uint32_t by_dsp = (!g_comb_on || comb_block(src)) && dsp_start(src, b0 + 64u, b1, ddc, len);
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = end_bb28;
    h[4] = 0u;
    h[5] = IQ_RING_BASE;
    h[6] = ant;
    h[7] = RING_BLOCK / 2u;
    const int lite = l1c_lite_on();
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (lite && !g_comb_on) {
        if (block_has_reply(0u, 122880u)) {
            g_lite_pwr[0] = g_lite_pwr[1] = 0u;
        } else {
            uint64_t s0 = 0u, s1 = 0u;
            uint32_t st = (RING_BLOCK / 32u) & ~7u;
            for (uint32_t k = 0u; k < 32u; k++) {
                const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(src + k * st);
                s0 += fpvos_l1c_iq16_pwr_sample(p[0], p[1]);
                s1 += fpvos_l1c_iq16_pwr_sample(p[2], p[3]);
            }
            g_lite_pwr[0] = fpvos_l1c_mean_power_iq16(s0 << 2);
            g_lite_pwr[1] = fpvos_l1c_mean_power_iq16(s1 << 2);
        }
    }
    for (uint32_t i = 0u; i < 4u; i++) {
        h[12u + i] = lite ? ((i < 2u || g_comb_on == 2u) ? g_lite_pwr[i] : mb->rx_power[i]) : REG32(RXDFE_POWER(i));
    }
    h[8] = g_rr_ptr;
    h[9] = g_rr_bb;
    h[10] = src - IQ_RING_BASE;
    h[11] = SEARCH_IS_HELD();
    uint32_t n0 = FIQ_CHUNK_BYTES - 64u, wire = 2u * FIQ_CHUNK_BYTES;
    if (by_dsp && dsp_done(src, b0 + 64u, ddc, len)) {
        if (ddc) {
            h[7] = DDC_BYTES;
            wire = FIQ_CHUNK_BYTES;
            if (ddc == DSP_OP_SEEK) {
                h[7] = 4u * FPVOS_SEEK_WORDS;
                wire = WIRE_WORDS;
                if (fpvos_seek_block(&g_seek, g_rr_seq, (const volatile uint32_t *)(uintptr_t)(b0 + 64u))) {
                    fpvos_seek_try(&g_seek, g_rr_seq, &g_bins, &g_track);
                }
            }
            if (ddc == DSP_OP_BINS) {
                h[7] = g_bins_words ? FPVOS_WORDS_END : BINS_BYTES;
                volatile uint32_t *w = (volatile uint32_t *)(uintptr_t)(b0 + 64u + h[7]);
                w[0] = (uint32_t)g_bins_step.pos;
                w[1] = g_bins_step.k | (g_bins_step.count << 8) | (g_bins_step.burst << 16);
                w[2] = (uint32_t)g_track.table;
                w[3] = g_track.taken | (g_ul_known ? TRACK_REPLIES : 0u);
                if (g_bins_words) {
                    wire = WIRE_WORDS;
                    track_block(b0 + 64u);
                }
            }
            b1 = b0 + wire - FIQ_CHUNK_BYTES;
        }
    } else {
        g_bins.hist = 0u;
        if (g_comb_on == 1u) src += 4u * ant;
        ring_copy(b0 + 64u, src, n0);
        ring_copy(b1, src + 2u * n0, RING_BLOCK / 2u - n0);
    }
    REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = g_rr_seq;
    cm7_dmb();
    return wire;
}

/* ---- Bench: a signal of 20 or 40 MHz (our own L1C only) ----
 * The ring holds 4 ms at 22.4 MS/s and 2 ms at 44.8: the same bytes. That is more than USB takes, so: fill it once, stop it,
 * send one antenna of it in WIDE_PARTS slots, again. */
#define WIDE_RING           716800u
#define WIDE_PARTS          6u          /* 61,440 bytes of one antenna each, the last 51,200 */
#define WIDE_MARK           0x57000000u /* in the header's word 6, with the part << 8 and the antenna */
_Static_assert(WIDE_RING <= IQ_RING_LEN && WIDE_RING / 2u == (WIDE_PARTS - 1u) * 61440u + 51200u, "wide ring");
static uint32_t g_wide, g_wide_want, g_wide_part, g_wide_bb, g_wide_lpf;

static uint32_t wide_next(uint32_t base, uint32_t *end_bb28) {
    if (g_wide_part == WIDE_PARTS) {
        const uint32_t rate = g_wide == 2u ? FPVOS_L1C_RATE_44M8 : FPVOS_L1C_RATE_22M4;
        if (l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, rate, 0x03u, 0u) != FPVOS_L1C_OK) return 0u;
        if (g_wide_lpf && l1c_lite_rpc(FPVOS_L1C_CMD_SET_LPF, g_wide_lpf, 0u, 0u) != FPVOS_L1C_OK) return 0u;
        g_wide_part++;
    }
    if (g_wide_part > WIDE_PARTS) {
        const uint32_t c0 = cm7_cycles();
        if ((REG32(base + 0x5cu) - IQ_RING_BASE) / (WIDE_RING / 4u) != 3u) return 0u;
        /* it goes on at its start, over the oldest samples: stop it at once */
        while ((REG32(base + 0x5cu) - IQ_RING_BASE) / (WIDE_RING / 4u) == 3u) {
            if ((uint32_t)(cm7_cycles() - c0) > 2u * DSP_JOB_MAX_CYC) return 0u;
        }
        g_wide_bb = REG32(BB_TIMER_0);
        iq_ring_stop(base);
        g_wide_part = 0u;
    }
    *end_bb28 = (g_wide_bb & 0x3ff00000u) | RING_STAMP_TICKS;
    g_rr_behind = 0u;
    if (++g_rr_seq == 0u) g_rr_seq = 1u;
    return IQ_RING_BASE + g_wide_part * 122880u;
}

static uint32_t wide_fill(uint32_t b0, uint32_t b1, uint32_t src, uint32_t ant, uint32_t end_bb28) {
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0;
    const uint32_t n0 = FIQ_CHUNK_BYTES - 64u, len = g_wide_part + 1u < WIDE_PARTS ? 61440u : 51200u;
    for (uint32_t i = 0u; i < 16u; i++) h[i] = 0u;
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = end_bb28;
    h[6] = WIDE_MARK | g_wide_part++ << 8 | ant;
    h[7] = len;
    h[8] = g_wide_bb;
    h[9] = SCHED->next_tx;
    h[10] = g_wide == 2u ? 44800u : 22400u;
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    h[11] = mb->lpf_check[0];
    h[12] = mb->lpf_check[1];
    h[13] = mb->gain_idx[0] | (uint32_t)mb->gain_idx[1] << 8;
    src += 4u * (ant & 1u);
    ring_copy(b0 + 64u, src, n0);
    ring_copy(b1, src + 2u * n0, len - n0);
    REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = g_rr_seq;
    cm7_dmb();
    return 2u * FIQ_CHUNK_BYTES;
}

static void stream_tlm(uint32_t at) {
    volatile uint32_t *tw = (volatile uint32_t *)(uintptr_t)at;
    sched_tlm(tw);
    g_dx_prof[7]++;
    for (uint32_t i = 0u; i < 8u; i++) tw[16u + i] = g_dx_prof[i];
    tw[24] = g_rxg_tlm[0];
    tw[25] = g_rxg_tlm[1];
    tw[26] = g_comb_tlm;
    tw[27] = FPVOS_SAY_REPORT(g_loop.last, g_loop.packet, g_loop.falls);
    tw[28] = g_rxg_tlm[2];
    tw[29] = g_rxg_tlm[3];
    tw[30] = g_comb_tlm2;
    tw[31] = g_comb.excl;
}

static void apply_turn_words(const volatile uint32_t *v, uint32_t nwords, uint32_t *off_bytes, uint32_t done) {
    for (uint32_t i = 0u; i < nwords; i++, *off_bytes += 4u) {
        const uint32_t k = *off_bytes / 4u;
        const uint32_t w = v[i];
        if (k >= FPVOS_ORDER_TAB) {
            const uint32_t t = FPVOS_TAB_MAPS + k - FPVOS_ORDER_TAB;
            if (!g_burst_mhz) DSP_DMEM(DSP_TAB + 4u * t) = w;
            else if (t < FPVOS_TAB_WORDS) g_burst_tab[t] = w; /* the other program has something else there */
        }
        else if (k == FPVOS_ORDER_WORDS_ON) g_bins_words = w & 1u, g_order_seek = w & FPVOS_ORDER_SEEK;
        else if (k == FPVOS_ORDER_PERIOD) g_bins_period = (int32_t)w;
        else if (k == FPVOS_ORDER_STEP && !g_order_seek) fpvos_track_start(&g_track, (int32_t)w);
        else if (k == FPVOS_ORDER_STEP && !g_seek_on) g_seek.good = (int32_t)w;
    }
    if (done) {
        g_tab_new = 1u;
        g_seek_new = g_order_seek && !g_seek_on;
        g_seek_on = g_order_seek;
    }
    cm7_dsb();
}

static void copy_u32_vol(volatile uint32_t *dst, const volatile uint32_t *src, uint32_t nbytes) {
    uint32_t nwords = nbytes >> 2;
    for (uint32_t i = 0u; i < nwords; i++) dst[i] = src[i];
}

/* Non-blocking DWC3 EP1 OUT duplex poll.
 * Supports atomic single-URB [16 B hdr | payload] framing (immune to short-after-long
 * length corruption) as well as legacy 2-URB [16 B hdr] + [payload] transfers. */
static uint32_t duplex_poll(uint32_t max_pkts) {
    uint32_t handled = 0u, moved = 0u;
    (void)s2_dwc3_poll(&g_usb);
    const uint32_t making = g_burst_mhz ? 0u : reply_step(); /* else burst_poll() does */
    if (g_duplex_end || g_dx_next_cmd || !g_usb.configured) return making;

    for (;;) {
        (void)s2_dwc3_poll(&g_usb);

        /* 1. Retry a WRITE held because its TX slot was still PLAYING */
        if (g_dx_hold) {
            int ok = (g_dx_hold_len <= DUPLEX_MAX_CHUNK) ? sched_slot_write_chk(g_dx_hold_addr, g_dx_hold_len, 0u) : 0;
            if (ok == 2) break;
            if (g_dx_hold_inline) {
                if (ok == 1) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_dx_hold_addr,
                                 (const volatile uint32_t *)(uintptr_t)(g_usb.dma->bulk_rx_buf + 16u),
                                 g_dx_hold_len);
                    cm7_dsb();
                    g_duplex_writes++;
                    moved = 1u;
                } else {
                    g_duplex_rejects++;
                }
                g_dx_hold = g_dx_hold_inline = 0u;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
                continue;
            } else {
                g_dx_hold = 0u;
                g_dx_addr = g_dx_hold_addr;
                g_dx_left = g_dx_hold_len;
                g_dx_sink = (ok == 1) ? 0u : 1u;
                if (g_dx_sink) g_duplex_rejects++;
                uint32_t arm = g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, arm);
            }
        }

        /* 2. Continue receiving a legacy 2-URB split payload */
        if (g_dx_left) {
            if (!g_usb.ep1_out_done) {
                if (!g_usb.ep1_out_busy) {
                    uint32_t arm = g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left;
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, arm);
                }
                break;
            }
            g_usb.ep1_out_done = 0u;
            uint32_t n = g_usb.ep1_out_len;
            if (n > g_dx_left) n = g_dx_left;
            if (n > 0u) {
                if (g_dx_sink == 0u) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_dx_addr,
                                 (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf, n);
                    cm7_dsb();
                    g_dx_addr += n;
                } else if (g_dx_sink == 3u) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_dx_addr,
                                 (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf, n);
                    g_dx_addr += n;
                    if (g_dx_left == n) (void)fpvos_loop_order(&g_loop, g_say);
                } else if (g_dx_sink == 2u) {
                    apply_turn_words((const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf,
                                     n >> 2, &g_dx_addr, g_dx_left == n);
                }
                g_dx_left -= n;
                moved = 1u;
                if (g_dx_left == 0u && g_dx_sink == 0u) g_duplex_writes++;
            }
            uint32_t next_arm = g_dx_left ? (g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left) : DUPLEX_RX_ARM;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, next_arm);
            continue;
        }

        if (handled >= max_pkts) break;

        /* 3. Process next arrived EP1 OUT packet (non-blocking) */
        if (!g_usb.ep1_out_done) {
            if (!g_usb.ep1_out_busy) (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            break;
        }

        uint32_t rxlen = g_usb.ep1_out_len;
        if (rxlen < sizeof(struct fpvs_req)) {
            g_usb.ep1_out_done = 0u;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            continue;
        }

        struct fpvs_req h;
        const volatile uint32_t *rw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
        h.magic = rw[0];
        h.cmd   = rw[1];
        h.a0    = rw[2];
        h.a1    = rw[3];

        /* Preserve an early non-stream FPVS command intact for the main command loop */
        if (h.magic == FPVS_MAGIC) {
            g_dx_next_cmd = 1u;
            break;
        }

        g_usb.ep1_out_done = 0u;
        if (h.magic != DUPLEX_MAGIC) {
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            continue;
        }

        handled++;
        sched_hb();
        uint32_t inline_len = rxlen - (uint32_t)sizeof(struct fpvs_req);
        const volatile uint32_t *inline_w = rw + 4u;

        if (h.cmd == DUPLEX_OP_WRITE) {
            if (h.a1 > 0u && h.a1 <= DUPLEX_MAX_CHUNK && inline_len >= h.a1) {
                int ok = sched_slot_write_chk(h.a0, h.a1, 0u);
                if (ok == 2) {
                    /* Hold packet in dma->bulk_rx_buf; DWC3 hardware flow-controls host cleanly */
                    g_dx_hold        = 1u;
                    g_dx_hold_inline = 1u;
                    g_dx_hold_addr   = h.a0;
                    g_dx_hold_len    = h.a1;
                    break;
                }
                if (ok == 1) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)h.a0, inline_w, h.a1);
                    cm7_dsb();
                    g_duplex_writes++;
                    moved = 1u;
                } else {
                    g_duplex_rejects++;
                }
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            } else {
                int ok = (h.a1 <= DUPLEX_MAX_CHUNK) ? sched_slot_write_chk(h.a0, h.a1, 0u) : 0;
                if (ok == 2) {
                    g_dx_hold        = 1u;
                    g_dx_hold_inline = 0u;
                    g_dx_hold_addr   = h.a0;
                    g_dx_hold_len    = h.a1;
                    break;
                }
                g_dx_addr = h.a0;
                g_dx_left = (h.a1 < (1u << 20)) ? h.a1 : (1u << 20);
                g_dx_sink = (ok == 1) ? 0u : 1u;
                if (g_dx_sink) g_duplex_rejects++;
                uint32_t arm = g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, arm);
            }
        } else if (h.cmd == DUPLEX_OP_READY) {
            if (sched_set_ready(h.a0, h.a1) != 0) g_duplex_rejects++;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_SAY) {
            g_say = h.a0;
            if (h.a1 == sizeof g_loop.in) {
                if (inline_len >= sizeof g_loop.in) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_loop.in, inline_w, (uint32_t)sizeof g_loop.in);
                    (void)fpvos_loop_order(&g_loop, g_say);
                    moved = 1u;
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
                } else {
                    g_dx_addr = (uint32_t)(uintptr_t)g_loop.in;
                    g_dx_left = h.a1;
                    g_dx_sink = 3u;
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, h.a1);
                }
            } else {
                (void)fpvos_loop_order(&g_loop, g_say);
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            }
        } else if (h.cmd == DUPLEX_OP_ANCHOR) {
            sched_anchor(h.a0, h.a1);
            if (g_bins_words && g_bins.on && g_track.taken >= TRACK_SURE) {
                g_ul_after = fpvos_track_reply_after(&g_bins, g_block_lin, h.a0, h.a1 & 0xffu);
                g_ul_known = 1u;
            }
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_RXGAIN) {
            if (h.a0 & FPVOS_RXGAIN_CTL_VALID) g_rxg_ctl = h.a0;
            g_rxg_fix = h.a1;
            g_bench = h.a0 & FPVOS_RXGAIN_CTL_VALID ? 0u : h.a0;
            g_rxg_due = 1u;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_TURN && h.a1 == 4u * FPVOS_ORDER_WORDS && g_dsp_state == DSP_RUNS) {
            if (inline_len >= h.a1) {
                uint32_t off = 0u;
                apply_turn_words(inline_w, FPVOS_ORDER_WORDS, &off, 1u);
                moved = 1u;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            } else {
                g_dx_addr = 0u;
                g_dx_left = h.a1;
                g_dx_sink = 2u;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, h.a1);
            }
        } else if (h.cmd == DUPLEX_OP_BINS && !g_seek_on) {
            fpvos_bins_order(&g_bins, h.a0, (int32_t)h.a1, g_bins_period);
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_WIDE) {
            if (h.a0 == 0u || (h.a0 & (FPVOS_BURST_ORDER | FPVOS_BURST_ORDER_LEAVE))) {
                g_burst_go = l1c_lite_on() ? h.a0 : 0u;
                if (h.a0 & FPVOS_BURST_ORDER) BURST_SHIFT(h.a0 & 0xffu) = h.a1;
            }
            g_wide_want = l1c_lite_on() && h.a0 <= 2u ? h.a0 : 0u;
            g_wide_lpf = h.a1;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_END) {
            g_duplex_end = 1u;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            break;
        } else {
            /* DUPLEX_OP_HB or unknown: heartbeat already fed, re-arm */
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        }
    }
    return handled + moved + making;
}

static int usb_tx_wait_duplex(uint32_t timeout_ms, uint32_t duplex) {
    uint32_t t0 = ap_now_ms();
    while (g_usb.ep1_in_busy && g_usb.configured) {
        (void)s2_dwc3_poll(&g_usb);
        if (duplex) (void)duplex_poll(4u);
        if ((uint32_t)(ap_now_ms() - t0) >= timeout_ms) {
            s2_dwc3_bulk_tx_abort(&g_usb);
            return -1;
        }
    }
    return g_usb.configured ? 0 : -1;
}

/* ---- RXDFE IQ dump ring control ---- */
static void iq_ring_stop(uint32_t base) {
    if (!l1c_lite_on()) REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    cm7_dsb();
    cm7_isb();
}

#define IQ_RING_GO(mask) (1u | (1u << 8) | ((mask) << 16))
static void iq_ring_prepare(uint32_t base) {
    iq_ring_stop(base);
    ap_delay_ms(2u);

    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = 0x00103100u;
    REG32(base + 0x28u) = RING_BLOCKS * RING_BLOCK;
    REG32(base + 0x2cu) = IQ_RING_BASE;
    (void)REG32(base + 0x5cu);
    REG32(base + 0x5cu) = 0u;
    REG32(base + 0x30u) = 1u;
    cm7_isb();
    cm7_dsb();
    REG32(base + 0x30u) = 0u;

    if (!l1c_lite_on()) {
        REG32(L1C_RXDFE_DUMP_CTL + 0x04u) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x08u) = 0xffffu;
        REG32(L1C_RXDFE_DUMP_CTL + 0x0cu) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x10u) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x14u) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x20u) = 0u;
    }
    cm7_dsb();
}

#define L1C_RXDFE_SNAP_SHM  (L1C_CTRL_BASE + 0xc0u)
static uint32_t g_snap_cnt;

static void rxdfe_snap(uint32_t blk_addr) {
    volatile uint32_t *out = (volatile uint32_t *)(uintptr_t)L1C_RXDFE_SNAP_SHM;
    uint32_t idx0 = REG32(TG_S2DSP_L1C_RXDFE_IDX_AXI), idx1 = REG32(TG_S2DSP_L1C_RXDFE_IDX_AXI + 4u);
    for (uint32_t p = 0u; p < 4u; p++) {
        uint32_t next = ((p < 2u ? idx0 : idx1) >> ((p & 1u) * 16u)) & 0xffffu;
        out[p] = REG32((uint32_t)TG_S2DSP_L1C_RXDFE_DESC_AXI + fpvos_rxdfe_last_off(p, next) + 39u * 4u);
    }
    for (uint32_t i = 0u; i < 4u; i++) out[4u + i] = REG32(blk_addr + 4u * i);
    cm7_dsb();
}

static void ring_begin(uint32_t base, uint32_t ant) {
    const int lite = l1c_lite_on();
    if (!lite) iq_ring_prepare(base);
    for (uint32_t i = 0u; i < RING_BLOCKS_MAX; i++) g_rr_sf[i] = 0u;
    g_rr_rd = 0u;
    g_snap_cnt = 0u;
    g_comb_on = (g_rr_fast && g_dsp_state == DSP_RUNS) ? g_comb_want : 0u;
    g_comb_tlm = g_comb_tlm2 = 0u;
    fpvos_comb_init_n(&g_comb, g_comb_on == 2u ? 4u : 2u, ant);
    if (!lite) {
        g_d2_on = 0u;
        REG32(L1C_RXDFE_DUMP_CTL) = IQ_RING_GO(g_comb_on == 2u ? 0x0fu : g_comb_on ? 3u : (1u << ant));
        cm7_dsb();
    } else {
        uint32_t want_mask = g_comb_on == 2u ? 0x0fu : 0x03u;
        uint32_t want_rate = g_rr_fast ? FPVOS_L1C_RATE_11M2 : FPVOS_L1C_RATE_15M36;
        uint32_t want_flags = (want_mask == 0x0fu && want_rate == FPVOS_L1C_RATE_11M2)
                            ? FPVOS_L1C_FLAG_DOOR2 : 0u;
        if (g_rate_seq) (void)l1c_lite_wait(g_rate_seq); /* burst_off() has told it already */
        else (void)l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, want_rate, want_mask | want_flags, 0u);
        g_rate_seq = 0u;
        volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
        g_d2_on = mb->door2_en ? 1u : 0u;
        g_d2_have_lin = 0u;
        if (g_d2_on) {
            g_d2_wr0 = mb->door2_wr0;
            uint32_t el = REG32(DOOR2_WR_CNT) - g_d2_wr0;
            g_d2_rd_samps = (el / DOOR2_BLK_SAMPS) * DOOR2_BLK_SAMPS;
            g_rr_rd = (el / DOOR2_BLK_SAMPS) % DOOR2_BLOCKS;
        }
    }
}

/* ---- Links of 10, 20 and 40 MHz: the DSP's other program (fpvos_burst.h), burst by burst (fpvos_wide.h) ---- */
#define BURST_DSP(o)        DSP_DMEM(o)
#define BURST_SLOTS         8u
#define BURST_OUT(i)        ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE + (i) % BURST_SLOTS * FPVOS_BURST_SLOT)
#define BURST_JOB_MAX_BB    491520u     /* 4 ms: the DSP is gone */
#define BURST_TELL_BB       614400u     /* 5 ms: say something at least that often */
#define BURST_LOST_BB       61440000u   /* 500 ms without a burst: back to 5 MHz. The air unit is there after 1 s without replies */
#define BURST_GAP_BB        122880000u  /* 1 s if there has been a link at this width: burst_gap() */
#define BURST_GAP_N         4u          /* so many bursts stay away: a gap */
#define BURST_GAP_SEEK_BB   2211840u    /* 18 ms, three cycles: a search in it */
#define BURST_ONLY5         3u          /* so many bursts of 5 MHz: the air unit is there */
#define BURST_TRY_BB        14745600u   /* 120 ms: the air unit has not changed over, or not back */
#define BURST_FILLS_BB      36864u      /* 300 us: the ring runs */
#define BURST_LOOKS_BB      30720u      /* 250 us, one look after the other: what is between two is how far off the place can be */
#define BURST_OFF           (16 * 12)   /* 12 samples */
#define BURST_ASIDES        6u
#define BURST_HOP           4096u       /* samples */
#define BURST_AHEAD_BB      30720u      /* 250 us ahead of symbol 0: the noise is measured there */
#define BURST_PASS_US       27          /* a pass of the error correction */
#define BURST_PAIR_US       12          /* a pair without any */
#define BURST_HALF_US       500         /* the second half's symbols */
#define BURST_FOLLOW_US     110         /* so much more if the channel follows the pilots */
enum { BURST_FIND, BURST_TOP, BURST_EDGE, BURST_QUIET, BURST_HEAD, BURST_SYMBOLS, BURST_PAIRS };
enum { BURST_NOTHING, BURST_MEASURE, BURST_WINDOWS, BURST_CORRECT };
static struct {
    fpvos_wide_track t;
    uint32_t state, job, job_bb, k, count, half, pair, made, sent;
    uint32_t place, lag;                /* of sample 0 in the ring; how many samples a sample may be late there */
    uint32_t after;                     /* reply after burst, ticks */
    uint32_t x, low, high;              /* samples: measured last; the edge is between these two */
    uint32_t quiet_p, high_p, burst_p;  /* power there, and in the last burst */
    int32_t  quiet_sum[4];
    uint32_t gain_seq;                  /* the L1C has new gains to set: the command's number */
    fpvos_comb_cov cov, quiet;
    uint32_t heard_bb, told_bb, silent; /* the last burst of the air unit's; the last slot; ms / 1024 since the first of these, counted on */
    uint32_t anchored; /* the replies: 1: by the old width's clock; 2: by the bursts */
    uint32_t says, gone;                /* so often the air unit has said that it goes; its last burst here is over */
    uint32_t carried, aside;            /* the first burst's place is the old clock's too (2: put right by its symbol 0); tries next to it */
    int32_t  aside_by;                  /* how far from the place they are by now */
    uint32_t halves;                    /* it was so many half symbols too early: fpvos_wide_half() */
    uint32_t finds, overruns, longest, seen_rate;
    fpvos_wide_track old;               /* a gap: the place it had */
    int32_t  good;                      /* the carrier while bursts came: a search begins with it */
    uint32_t tries;                     /* searches since */
    uint32_t gap, gap_bb, only5;        /* 0: none, else which part of it, since when; bursts of 5 MHz in it */
    uint32_t gap_down[2];               /* the gain before it */
    uint32_t was, was_bb;               /* the width before this one while no burst has shown that the air unit is here; since when */
} g_b;

static uint32_t burst_now(void) { return fpvos_wide_time(&g_b.t.s, bb_now()) / 16u; }
/* a - b in samples, the shorter way round */
static int32_t burst_from(uint32_t a, uint32_t b) { return fpvos_wide_from(&g_b.t.s, a * 16u, b * 16u) / 16; }
static uint32_t burst_add(uint32_t a, int32_t b) { return fpvos_wide_add(&g_b.t.s, a * 16u, b * 16) / 16u; }
static int burst_there(uint32_t last) { return burst_from(burst_now(), last) >= (int32_t)g_b.lag; }

static void burst_job(uint32_t kind, uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3) {
    BURST_DSP(DSP_MB + 0x08u) = a0;
    BURST_DSP(DSP_MB + 0x0cu) = a1;
    BURST_DSP(DSP_MB + 0x10u) = a2;
    BURST_DSP(DSP_MB + 0x14u) = a3;
    cm7_dsb();
    BURST_DSP(DSP_MB + 0x04u) = op;
    cm7_dsb();
    g_b.job = kind;
    g_b.job_bb = bb_now();
}
static uint32_t burst_ring(uint32_t x) { return IQ_RING_BASE + (x + g_b.place) % FPVOS_WIDE_RING * 8u; }
static void burst_measure(uint32_t x) {
    g_b.x = x & ~7u;
    burst_job(BURST_MEASURE, 1u, burst_ring(g_b.x), 0u, IQ_RING_BASE + 8u * FPVOS_WIDE_RING, 8u * FPVOS_WIDE_RING);
}

/* Where the ring is against the radio's clock. The DMA writes in pieces: the least late look counts. */
static int burst_clock(uint32_t base) {
    uint32_t first = 0u;
    int32_t least = 0, most = 0;
    for (const uint32_t t0 = bb_now(); bb_since(t0) < BURST_FILLS_BB;) (void)s2_dwc3_poll(&g_usb);
    const uint32_t looks = bb_now();
    for (uint32_t n = 0u; n < 64u || bb_since(looks) < BURST_LOOKS_BB; n++) {
        const uint32_t c0 = REG32(base + 0x5cu), now = burst_now(), off = (c0 - IQ_RING_BASE) / 8u;
        if (off >= FPVOS_WIDE_RING) return -1;
        const uint32_t p = (off + FPVOS_WIDE_RING - now % FPVOS_WIDE_RING) % FPVOS_WIDE_RING;
        if (n == 0u) first = p;
        int32_t d = (int32_t)((p + FPVOS_WIDE_RING - first) % FPVOS_WIDE_RING);
        if (d >= (int32_t)FPVOS_WIDE_RING / 2) d -= (int32_t)FPVOS_WIDE_RING;
        if (d > most) most = d;
        if (d < least) least = d;
        if (n % 32u == 31u) (void)s2_dwc3_poll(&g_usb);
    }
    g_b.place = (first + FPVOS_WIDE_RING + (uint32_t)(most + 1)) % FPVOS_WIDE_RING & ~7u;
    g_b.lag = (uint32_t)(most - least) + 64u;
    return g_b.lag < 4096u ? 0 : -1;
}

static void burst_find(void) {
    g_b.state = BURST_FIND;
    g_b.high_p = g_b.quiet_p = 0u;
    g_b.low = g_b.x = burst_add(burst_now(), -(int32_t)(g_b.lag + FPVOS_WIDE_TAKEN)) & ~7u;
    g_b.finds++;
    g_b.t.step = fpvos_wide_try(&g_b.t.s, g_b.good, g_b.tries++);
    g_b.anchored = g_b.carried = g_b.says = g_b.gone = 0u;
    sched_stop();
}

/* Bursts stay away that came before. That can be the signal, which comes back at the old place, or the air unit has moved, or has no link
 * any more; it drops that after 1 s without a reply. So by turns: a search, in which the replies are off, as they would be found; and
 * the old place with replies. (Until 2026-12-25: 60 bursts there, then only the search: 0.4 and 1.4 s without a picture) */
static void burst_anchor(void);
static void burst_track_copy(fpvos_wide_track *to, const fpvos_wide_track *from) { /* (there is no memcpy() here) */
    const volatile uint32_t *f = (const volatile uint32_t *)from;
    volatile uint32_t *t = (volatile uint32_t *)to;
    for (uint32_t i = 0u; i < sizeof *to / 4u; i++) t[i] = f[i];
}
static void burst_gap(void) {
    if (g_b.gap == 0u) {
        burst_track_copy(&g_b.old, &g_b.t);
        g_b.only5 = 0u;
        for (uint32_t a = 0u; a < 2u; a++) g_b.gap_down[a] = g_rxg[a].down;
    }
    g_b.gap++;
    g_b.gap_bb = bb_now();
    if (g_b.gap & 1u) {
        burst_find();
        return;
    }
    for (uint32_t n = 0u; n < 200u && fpvos_wide_from(&g_b.t.s, g_b.old.at, 16u * burst_now()) < fpvos_wide_us(&g_b.t.s, 500); n++) fpvos_wide_next(&g_b.old, 0);
    burst_track_copy(&g_b.t, &g_b.old);
    g_b.t.missed = BURST_GAP_N - 3u + 1u; /* three more; not 1: burst_sure() */
    g_b.t.step = fpvos_wide_try(&g_b.t.s, g_b.good, g_b.t.missed); /* one with each carrier: burst_next() */
    g_b.state = BURST_QUIET;
    burst_anchor();
    g_b.anchored = 1u;
}

/* As burst_find(), but the place of the next burst that can still be had follows from the replies' clock */
static void burst_carry(uint32_t from, uint32_t tx, uint32_t frac) {
    tx = fpvos_wide_carry(from, g_burst_mhz, tx, &frac, bb_now(), g_b.after + BURST_AHEAD_BB);
    fpvos_wide_start(&g_b.t, fpvos_wide_time(&g_b.t.s, fpvos_sched_sub(tx, g_b.after)), g_b.t.step);
    SCHED->period_q8 = g_b.t.s.period_q8;
    g_b.high_p = g_b.quiet_p = g_b.burst_p = 0u;
    g_b.anchored = g_b.aside = g_b.halves = g_b.says = g_b.gone = 0u;
    g_b.aside_by = 0;
    g_b.carried = 1u;
    g_b.state = BURST_QUIET;
}

/* Is it known which was the first burst after a change? The one that is due, or the one that has just been missed. */
static uint32_t burst_sure(void) { return g_b.gone || (g_b.t.missed == 1u && g_b.t.taken >= FPVOS_WIDE_SURE); }
/* Its reply's time, by the old clock */
static uint32_t burst_reply_first(uint32_t *frac) {
    fpvos_wide_track t = g_b.t;
    if (!g_b.gone) t.at = fpvos_wide_add(&t.s, t.at, -(int32_t)t.period);
    return fpvos_wide_reply(&t, g_b.after, frac);
}

/* The next slot that is made, to the host. The USB has to be free. */
static int burst_send(void) {
    const uint32_t b = BURST_OUT(g_b.sent);
    stream_tlm(b + FPVOS_BURST_SLOT_TLM);
    cm7_dsb();
    if (s2_dwc3_bulk_tx_start_zlp(&g_usb, b, FPVOS_BURST_SLOT, 1) != 0) {
        g_stream_tx_err++;
        return -1;
    }
    g_b.sent++;
    g_stream_tx_ok++;
    return 0;
}

/* Back to 5 MHz: the first program, its table, and the search, which starts the replies again */
static void burst_off(uint32_t base, uint32_t ant) {
    const uint32_t from = g_burst_mhz, sure = burst_sure() && (g_burst_go & FPVOS_BURST_ORDER_LEAVE);
    uint32_t frac = 0u, tx = sure ? burst_reply_first(&frac) : 0u;
    const int32_t narrow = sure ? fpvos_wide_narrow(&g_b.t.s, g_b.t.step) : g_track.step;
    if (g_b.gain_seq) { /* the mailbox takes one at a time */
        (void)l1c_lite_wait(g_b.gain_seq);
        g_b.gain_seq = 0u;
        g_rxg_due = 1u;
    }
    sched_stop();
    g_make = 0u;
    /* It has to be done with its job to take the next. And if it must be reset after all: with its DMA under way it takes the bus with it,
     * and us (tried: 400 resets while it is idle do no harm) */
    while (BURST_DSP(DSP_MB + 4u) != 0u && bb_since(g_b.job_bb) <= BURST_JOB_MAX_BB) (void)s2_dwc3_poll(&g_usb);
    /* What is left of the last burst goes out by the way: nobody asks for it afterwards */
    for (const uint32_t t0 = bb_now(); g_usb.configured && g_b.sent != g_b.made && bb_since(t0) < FPVOS_SCHED_TICKS_SF;) {
        if (!g_usb.ep1_in_busy && burst_send() != 0) break;
        (void)s2_dwc3_poll(&g_usb);
    }
    iq_ring_stop(base);
    if (l1c_lite_on() && g_comb_want != 2u && g_rr_fast) g_rate_seq = l1c_lite_post(FPVOS_L1C_CMD_SET_RATE, FPVOS_L1C_RATE_11M2, 0x03u, 0u); /* at the same time as: */
    g_burst_mhz = g_burst_go = g_b.gone = 0u;
    if (BURST_DSP(DSP_MB + 4u) != 0u) g_dsp_state = DSP_FAILED;
    dsp_other(DSP_MB_MAGIC);
    if (g_dsp_state != DSP_RUNS) {
        g_dsp_tries = 1u;
        do dsp_boot(); while (g_dsp_state != DSP_RUNS && ++g_dsp_tries < 4u);
    }
    if (g_dsp_state == DSP_RUNS) for (uint32_t i = 0u; i < FPVOS_TAB_WORDS; i++) DSP_DMEM(DSP_TAB + 4u * i) = g_burst_tab[i];
    cm7_dsb();
    SCHED->period_q8 = (uint32_t)fpvos_track_ticks(g_bins.period); /* sched_anchor() only takes one like it */
    g_muted = 1u;
    g_seek_new = g_tab_new = 1u;
    g_seek.good = narrow;
    g_carry = CARRY_NOT;
    ring_begin(base, ant);
    g_rr_seq += 16u;
    if (sure) {
        g_carry_tx = fpvos_wide_carry(from, 5u, tx, &frac, bb_now(), 0u);
        g_carry_frac = frac;
        g_carry = CARRY_PLACE;
    }
}

static uint32_t burst_wanted(void) {
    if (g_carry == CARRY_SEEN && !(g_burst_go & FPVOS_BURST_ORDER)) g_carry = CARRY_REPLY; /* it is not to go after all: the replies go on */
    if (g_burst_mhz || (g_burst_go & (FPVOS_BURST_ORDER | FPVOS_BURST_ORDER_LEAVE)) != FPVOS_BURST_ORDER || !g_seek_on || !g_ul_known || g_muted || g_make || g_dsp_state != DSP_RUNS ||
        DSP_DMEM(DSP_MB + 4u) != 0u) return 0u;
    return g_carry == CARRY_SEEN || ((g_burst_go & FPVOS_BURST_ORDER_NOW) && g_track.taken >= TRACK_SURE) || g_track.missed >= 2u;
}

static uint32_t burst_rate(uint32_t mhz) { return mhz == 40u ? FPVOS_L1C_RATE_44M8 : mhz == 20u ? FPVOS_L1C_RATE_22M4 : FPVOS_L1C_RATE_11M2; }
/* (its window begins 16 samples of 5.6 MS/s after the burst) */
static uint32_t burst_after(uint32_t mhz) { return (uint32_t)((g_ul_after >> 8) + 351 + (int32_t)BURST_SHIFT(mhz)); }

static void burst_on(uint32_t base, uint32_t ant) {
    const uint32_t mhz = g_burst_go & 0xffu, seen = g_carry == CARRY_SEEN;
    g_carry = CARRY_NOT;
    if (fpvos_wide_shape_of(mhz, &g_b.t.s) != 0) {
        g_burst_go = 0u;
        return;
    }
    sched_stop();
    g_b.after = burst_after(mhz);
    for (uint32_t i = 0u; i < FPVOS_TAB_WORDS; i++) g_burst_tab[i] = DSP_DMEM(DSP_TAB + 4u * i);
    iq_ring_stop(base);
    g_burst_mhz = mhz;
    const uint32_t rate = l1c_lite_post(FPVOS_L1C_CMD_SET_RATE, burst_rate(mhz), 0x03u, 0u); /* at the same time as: */
    dsp_other(DSP_MB_MAGIC ^ FPVOS_BURST_MAGIC);
    if (l1c_lite_wait(rate) != FPVOS_L1C_OK || g_dsp_state != DSP_RUNS || burst_clock(base) != 0) {
        burst_off(base, ant);
        return;
    }
    g_comb_on = 1u;
    fpvos_comb_init_n(&g_comb, 2u, ant);
    BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_SIGNS) = 0u;
    g_b.good = g_b.t.step = fpvos_wide_step(&g_b.t.s, g_track.step);
    g_b.tries = 0u;
    g_b.job = BURST_NOTHING;
    g_b.gain_seq = g_b.gap = g_b.made = g_b.sent = g_b.finds = g_b.overruns = g_b.longest = g_b.silent = g_b.seen_rate = g_b.was = 0u;
    g_b.heard_bb = g_b.told_bb = bb_now();
    if (seen) burst_carry(5u, g_carry_tx, g_carry_frac);
    else burst_find();
}

/* Where to go from here, MHz, once the air unit has gone: its bursts stay away. 0: nowhere */
static uint32_t burst_to(void) {
    const uint32_t to = g_burst_go & 0xffu;
    if (g_burst_go & FPVOS_BURST_ORDER_LEAVE) return 5u;
    return to != g_burst_mhz && (to == 20u || to == 40u) && g_burst_mhz >= 20u ? to : 0u;
}
static uint32_t burst_leaves(void) {
    if (g_b.gone) return burst_to();
    if (g_b.was) { /* it goes when it wants to, and a burst can stay away for other reasons */
        if (g_b.t.taken >= FPVOS_WIDE_SURE) g_b.was = 0u;
        else if (!(g_burst_go & FPVOS_BURST_ORDER_LEAVE)) return bb_since(g_b.was_bb) > BURST_TRY_BB ? g_b.was : 0u;
    }
    /* It has announced no change. Back to 5 MHz one burst that stays away is not enough: that is wanted when the signal is weak, and from there
     * is no way back here without a new login. */
    if (g_b.t.missed < (g_b.t.taken >= FPVOS_WIDE_SURE && !(g_burst_go & FPVOS_BURST_ORDER_LEAVE) ? 1u : 3u) && g_b.state != BURST_FIND) return 0u;
    return burst_to();
}

/* From 20 to 40 MHz or back: the same program, samples at another rate */
static void burst_change(uint32_t base, uint32_t ant) {
    const uint32_t to = burst_leaves(), from = g_burst_mhz, sure = burst_sure();
    uint32_t frac = 0u, tx = sure ? burst_reply_first(&frac) : 0u;
    const int32_t narrow = fpvos_wide_narrow(&g_b.t.s, g_b.t.step);
    if (to < 20u || fpvos_wide_shape_of(to, &g_b.t.s) != 0) {
        burst_off(base, ant);
        return;
    }
    if (g_b.gain_seq) {
        (void)l1c_lite_wait(g_b.gain_seq);
        g_b.gain_seq = 0u;
        g_rxg_due = 1u;
    }
    sched_stop();
    iq_ring_stop(base);
    g_burst_mhz = to;
    g_b.after = burst_after(to);
    if (l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, burst_rate(to), 0x03u, 0u) != FPVOS_L1C_OK || burst_clock(base) != 0) {
        g_b.t.taken = g_b.gone = 0u; /* (its place says nothing any more) */
        burst_off(base, ant);
        return;
    }
    g_b.good = g_b.t.step = fpvos_wide_step(&g_b.t.s, narrow);
    g_b.tries = 0u;
    g_b.t.taken = g_b.t.missed = g_b.gap = 0u;
    g_b.was = from;
    g_b.was_bb = bb_now();
    if (sure) burst_carry(from, tx, frac);
    else burst_find();
}

/* The replies go by the burst that is due */
static void burst_anchor(void) {
    uint32_t frac, tx = fpvos_wide_reply(&g_b.t, g_b.after, &frac);
    const uint32_t period = fpvos_wide_period_ticks(&g_b.t);
    if (!g_b.anchored) {
        SCHED->period_q8 = period;
    } else { /* the one nearest to what is due: none is left out or sent twice */
        int32_t d = (int32_t)fpvos_sched_sub(tx, SCHED->next_tx);
        if (d >= (int32_t)(FPVOS_SCHED_WRAP / 2u)) d -= (int32_t)FPVOS_SCHED_WRAP;
        for (; d > (int32_t)(period >> 9); d -= (int32_t)(period >> 8)) tx = fpvos_sched_sub(tx, period >> 8);
        for (; d < -(int32_t)(period >> 9); d += (int32_t)(period >> 8)) tx = (tx + (period >> 8)) % FPVOS_SCHED_WRAP;
    }
    sched_anchor(tx, fpvos_sched_anchor_word(frac, period));
    cm7_dsb();
    SCHED->enable = g_bench & FPVOS_RXGAIN_MUTE ? 0u : FPVOS_SCHED_MAGIC;
}

/* The burst is done or given up: when the next one comes, when its reply is due */
static void burst_next(int looked) {
    fpvos_wide_track *t = &g_b.t;
    if (g_bench & FPVOS_RXGAIN_SHIFT) {
        g_bench &= ~FPVOS_RXGAIN_SHIFT;
        t->at = fpvos_wide_add(&t->s, t->at, fpvos_wide_us(&t->s, 1000));
    }
    if (g_b.aside_by) t->at = fpvos_wide_add(&t->s, t->at, -g_b.aside_by); /* found nowhere: the next one is due at the place again */
    g_b.aside_by = 0;
    g_b.aside = 0u;
    if (looked) {
        const fpvos_wide_found f = fpvos_wide_look(t, &BURST_DSP(FPVOS_BURST_AT_NUM));
        fpvos_wide_next(t, &f);
        t->step = fpvos_wide_near(&t->s, g_b.good, t->step);
        if (f.ours) g_b.heard_bb = bb_now(), g_b.silent = 0u;
    } else {
        fpvos_wide_next(t, 0);
    }
    g_b.state = BURST_QUIET;
    if (g_b.says >= 2u) {
        g_b.says = 0u;
        g_b.gone = burst_to() != 0u;
        if (g_b.gone) return;
        g_b.anchored = 0u; /* the order was taken back: the replies go on */
    }
    if (t->missed == 0u && t->taken >= 8u) { /* (until then the old place and carrier stay known) */
        g_b.gap = g_b.tries = 0u;
        g_b.good = t->step;
    } else if (t->taken >= 8u) { /* the carrier can have jumped: the turn next to it is tried here too, not only in a search */
        t->step = looked ? g_b.good : fpvos_wide_try(&t->s, g_b.good, t->missed); /* (its symbol 0 was there: it can be read) */
    }
    if (t->taken >= 8u ? t->missed >= BURST_GAP_N + (g_b.gap != 0u) : g_b.gap && t->missed >= 2u && bb_since(g_b.gap_bb) > BURST_GAP_SEEK_BB) {
        burst_gap();
        return;
    }
    if (t->taken < 8u && t->missed >= (g_b.carried ? 4u : 2u)) {
        burst_find();
        return;
    }
    if (t->missed || t->taken < FPVOS_WIDE_SURE || (g_b.anchored == 2u && t->taken % TRACK_ANCHOR != 0u)) return;
    burst_anchor();
    g_b.anchored = 2u;
}

/* What it measured at x: power, the antennas' offsets and noise, or the weights */
static uint32_t burst_power(void) {
    const uint64_t p = (uint64_t)(uint32_t)g_b.cov.p[0] + (uint32_t)g_b.cov.p[1];
    return p > 0x3fffffffu ? 0x3fffffffu : (uint32_t)p;
}
static void burst_quiet(uint32_t p, uint32_t noise) {
    if (noise) {
        g_b.quiet_p = p + 1u;
        fpvos_comb_cov_copy(&g_b.quiet, &g_b.cov);
    }
    for (uint32_t i = 0u; i < 4u; i++) g_b.quiet_sum[i] = (int32_t)BURST_DSP(FPVOS_BURST_AT_COV + 20u + 4u * i);
}
static void burst_begin(void) {
    g_b.burst_p = burst_power();
    const uint32_t loud = (uint32_t)(g_b.cov.p[0] > g_b.cov.p[1] ? g_b.cov.p[0] : g_b.cov.p[1]) / 88u;
    fpvos_comb_forget(&g_comb);
    g_comb.least[0] = g_b.quiet_p;
    fpvos_comb_cov_copy(&g_comb.quiet[0], &g_b.quiet);
    fpvos_comb_weigh(&g_comb, &g_b.cov, 3);
    uint32_t times = fpvos_burst_times(loud);
    for (uint32_t i = 0u; i < 4u; i++) {
        const int32_t v = g_b.quiet_sum[i] < 0 ? -g_b.quiet_sum[i] : g_b.quiet_sum[i];
        while (times && (v / (int32_t)FPVOS_WIDE_TAKEN) << times > 8000) times--;
    }
    for (uint32_t a = 0u; a < 2u; a++) {
        const int32_t re = g_b.quiet_sum[2u * a] * (1 << times) / (int32_t)FPVOS_WIDE_TAKEN, im = g_b.quiet_sum[2u * a + 1u] * (1 << times) / (int32_t)FPVOS_WIDE_TAKEN;
        BURST_DSP(FPVOS_BURST_AT_DC + 4u * a) = ((uint32_t)re & 0xffffu) | (uint32_t)im << 16;
        g_lite_pwr[a] = fpvos_l1c_comb_cov_power(g_b.cov.p[a]);
    }
    fpvos_burst_turns(g_b.t.step, (const int32_t (*)[2])g_comb.w, g_b.t.s.symbol, times, &BURST_DSP(FPVOS_BURST_AT_TURNS));
    g_comb_tlm = (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[0], 1u) | (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[1], 1u) << 16;
    g_b.k = 0u;
    g_b.state = BURST_SYMBOLS;
}
static void burst_measured(void) {
    fpvos_comb_read_n((const volatile int32_t *)(uintptr_t)&BURST_DSP(FPVOS_BURST_AT_COV), 2u, &g_b.cov);
    const uint32_t p = burst_power();
    switch (g_b.state) {
    case BURST_FIND:
        if (!g_b.quiet_p || p < g_b.quiet_p) burst_quiet(p, 1u);
        if (p / 4u <= g_b.quiet_p) {
            g_b.low = g_b.x;
        } else {
            g_b.high = g_b.x;
            g_b.state = BURST_TOP;
        }
        break;
    case BURST_TOP:
        g_b.high_p = p;
        g_b.state = BURST_EDGE;
        break;
    case BURST_EDGE:
        if (p > g_b.quiet_p / 2u + g_b.high_p / 2u) g_b.high = g_b.x;
        else g_b.low = g_b.x;
        break;
    case BURST_QUIET:
        /* The offsets are always new: they move when our replies begin, and an old one is a tone louder than the burst. The noise is
         * not if it comes near the burst: then a stranger is on the air. */
        burst_quiet(p, !g_b.quiet_p || p / 2u <= g_b.quiet_p || p < g_b.burst_p / 4u);
        g_b.state = BURST_HEAD;
        break;
    default:
        burst_begin();
        break;
    }
}

/* A half burst, or that there is nothing: to the host */
static void burst_tell(uint32_t whole) {
    const uint32_t b0 = BURST_OUT(g_b.made);
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0;
    if (!whole) h[16u + FPVOS_BURST_HEAD + FPVOS_BURST_H_RATE] = 0u;
    if (++g_rr_seq == 0u) g_rr_seq = 1u;
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = REG32(BB_TIMER_0);
    h[4] = g_b.t.at;
    h[5] = g_b.t.taken;
    h[6] = FPVOS_BURST_MARK | g_burst_mhz;
    h[7] = FPVOS_BURST_BYTES;
    h[8] = (uint32_t)g_b.t.step;
    h[9] = g_b.t.missed | g_b.finds << 16;
    h[10] = (uint32_t)g_b.t.late;
    h[11] = g_b.place | g_b.lag << 20;
    h[12] = g_lite_pwr[0];
    h[13] = g_lite_pwr[1];
    h[14] = g_b.overruns | g_b.state << 24 | (g_b.gap ? 0x80000000u : 0u) | (g_b.gap ? g_b.only5 & 7u : 0u) << 28;
    h[15] = g_b.longest;
    REG32(b0 + FPVOS_BURST_SLOT - 4u) = g_rr_seq;
    cm7_dmb();
    g_b.made++;
    g_b.told_bb = bb_now();
}

/* us from now to time `at` (in 1/16 samples), about */
static int32_t burst_us_to(uint32_t at) {
    return fpvos_wide_from(&g_b.t.s, at, 16u * burst_now()) / (int32_t)(g_b.t.s.per_ms / 200u) * 5 / 16;
}

static void burst_pairs(void) {
    const fpvos_wide_track *t = &g_b.t;
    const uint32_t rate = BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE), pairs = fpvos_burst_pairs(rate, t->s.m), vecs = FPVOS_BURST_VECS(rate), p = g_b.pair;
    const uint32_t most = (rate >= 5u ? FPVOS_BURST_MOST_BASE : FPVOS_BURST_MOST) * pairs, now = pairs - p < 2u ? 1u : 2u;
    const uint32_t to = BURST_OUT(g_b.made) + 64u;
    /* Until when: the first half before the ring goes over symbol 15, with time for the second; that before the next burst */
    const int32_t next = burst_us_to(fpvos_wide_add(&t->s, t->at, (int32_t)t->period)), ring = (int32_t)(FPVOS_WIDE_RING * 25u / (t->s.per_ms / 40u));
    int32_t left = next - 150;
    if (g_b.half == 0u) {
        const int32_t over = burst_us_to(16u * fpvos_wide_window(t, 15u)) + ring - 350;
        const int32_t half = BURST_HALF_US + (fpvos_burst_follows(g_burst_go, g_burst_mhz) ? BURST_FOLLOW_US : 0);
        left = left > 400 + half ? (left - half) / 2 : left / 2;
        if (over < left) left = over;
    }
    left = (left - (int32_t)(pairs - p) * BURST_PAIR_US) / BURST_PASS_US;
    left = left < 0 ? 0 : left > (int32_t)most ? (int32_t)most : left;
    BURST_DSP(DSP_MB + 0x18u) = p + now == pairs ? to : 0u;
    burst_job(BURST_CORRECT, 3u, (rate < 3u ? (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE : (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE) + fpvos_burst_cells(rate, p), p | now << 8,
              to + FPVOS_BURST_BITS + 64u * vecs * p, (uint32_t)left);
}

/* Between two bursts, off our reply's own writes */
static void burst_gain(void) {
    for (uint32_t n = 0u; n < 4u && g_b.t.missed == 0u; n++) {
        for (uint32_t a = 0u; g_rxg_fix == RXGAIN_AUTO && g_rxg_on && a < 2u; a++) if (fpvos_rx_gain_ms(&g_rxg[a], g_lite_pwr[a])) g_rxg_due = 1u;
    }
}
/* Nothing was at the old place */
static void burst_gain_gone(void) {
    if (g_b.t.taken < 8u || g_b.t.missed == 0u) return;
    for (uint32_t a = 0u; g_rxg_fix == RXGAIN_AUTO && g_rxg_on && a < 2u; a++) {
        const uint32_t from = g_b.gap ? g_b.gap_down[a] : g_rxg[a].down;
        if (fpvos_rx_gain_gone(&g_rxg[a], g_lite_pwr[a], from < FPVOS_GAIN_GONE_UP ? 0u : from - FPVOS_GAIN_GONE_UP)) g_rxg_due = 1u;
    }
}
/* Between bursts on the air, however far the DSP is with the last one: a signal too strong for the gain takes so many passes that it is
 * never done early, and the gain would stay as it is. The L1C sets it once our reply is out, 0.2 ms before the next burst. */
static void burst_gain_set(void) {
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const fpvos_wide_track *t = &g_b.t;
    if (g_b.gain_seq) {
        if (mb->rsp_seq != g_b.gain_seq) return;
        cm7_dmb();
        rxgain_lite_done(2u, mb->rsp_status != FPVOS_L1C_OK);
        g_b.gain_seq = 0u;
        g_b.quiet_p = 0u; /* another noise */
    }
    if (!g_rxg_due || g_rxg_err >= 16u || g_b.state < BURST_QUIET) return;
    uint32_t next = t->at;
    if (g_b.state != BURST_QUIET) {
        if (burst_us_to(fpvos_wide_add(&t->s, t->at, (int32_t)(16u * FPVOS_WIDE_SYMS * t->s.symbol))) > -10) return;
        next = fpvos_wide_add(&t->s, t->at, (int32_t)t->period);
    }
    if (burst_us_to(next) < 600) return;
    g_rxg_due = 0u;
    g_b.gain_seq = l1c_lite_post(FPVOS_L1C_CMD_SET_GAIN_STEPS, 0x03u, rxgain_lite_steps(2u), 0u);
    rxgain_fem();
}

/* The next step, if there is one. Never waits. 1: the DSP is gone, or the air unit; 2: burst_change() is due */
static uint32_t burst_step(void) {
    fpvos_wide_track *t = &g_b.t;
    const uint32_t now = bb_now();
    if (g_b.silent < 0xffffu && bb_since(g_b.heard_bb) >= 122880u * 100u) { /* (the clock goes round every 1,024 ms) */
        g_b.silent++;
        g_b.heard_bb = now;
    }
    if (g_b.silent * 100u * 122880u >= (g_b.gap ? BURST_GAP_BB : BURST_LOST_BB)) return 1u;
    burst_gain_set();
    if (BURST_DSP(DSP_MB + 4u) != 0u) return g_b.job && bb_since(g_b.job_bb) > BURST_JOB_MAX_BB;
    const uint32_t was = g_b.job;
    if (was) {
        const uint32_t took = bb_since(g_b.job_bb);
        if (took > g_b.longest) g_b.longest = took;
        g_b.job = BURST_NOTHING;
        g_dsp_jobs++;
    }
    if (was == BURST_MEASURE) {
        burst_measured();
    } else if (was == BURST_WINDOWS) {
        g_b.k += g_b.count;
        if (g_b.k == 3u) {
            const int32_t along = g_bench & FPVOS_RXGAIN_BLIND ? 0 : (int32_t)BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_ALONG), all = (int32_t)BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_ALL);
            g_b.seen_rate = BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE);
            if (!FPVOS_SYM0_FITS(along, all) && g_b.carried == 1u && !g_b.anchored && g_b.aside < BURST_ASIDES) {
                int32_t by = 0; /* it is near: it says how far itself. Else half symbols after the place, before it */
                for (uint32_t which = 0u; which < 2u && !by; which++) {
                    if (fpvos_wide_aligned(&BURST_DSP(FPVOS_BURST_PLANES), &BURST_DSP(FPVOS_BURST_AT_SYM0 + 4u * which * FPVOS_BURST_TONES * t->s.m), &t->s, &by)) by *= 16;
                }
                if (by < (int32_t)t->s.fft / 2 && by > -(int32_t)t->s.fft / 2) by = fpvos_wide_aside(g_b.aside) * (int32_t)(8u * t->s.fft);
                g_b.aside++;
                t->at = fpvos_wide_add(&t->s, t->at, by);
                g_b.aside_by += by;
                g_b.k = 0u;
                return 0u;
            }
            if (FPVOS_SYM0_FITS(along, all) && burst_to() && g_b.anchored) {
                g_b.says = fpvos_wide_says(g_burst_mhz, &BURST_DSP(FPVOS_BURST_AT_SAID + 4u * FPVOS_BURST_TONES * t->s.m)) ? g_b.says + 1u : 0u;
                if (g_b.says >= 2u) sched_stop(); /* the last one here gets no reply: that would be on the air when the radio has to change over */
            }
            if (!FPVOS_SYM0_FITS(along, all)) { /* not the air unit's, or not here */
                if (g_b.gap && g_b.burst_p / 4u > g_b.quiet_p && fpvos_wide_only5(&BURST_DSP(FPVOS_BURST_PLANES), &t->s)) g_b.only5++;
                if (g_b.only5 >= BURST_ONLY5 && g_b.gap) {
                    burst_tell(0u);
                    return 1u;
                }
                burst_gain_gone();
                burst_next(0);
                burst_tell(0u);
            } else if (g_b.carried && !g_b.anchored) { /* the first one at this width: it gets its reply already */
                g_b.aside_by = 0;
                const int half = g_b.halves < 5u && fpvos_wide_half(&BURST_DSP(FPVOS_BURST_AT_SAID + 4u * FPVOS_BURST_TONES * t->s.m), t->s.m);
                const int32_t late = fpvos_wide_late(t, &BURST_DSP(FPVOS_BURST_AT_NUM)) + (half ? (int32_t)(8u * t->s.fft) : 0);
                if (half || (g_b.carried == 1u && (late > BURST_OFF || late < -BURST_OFF))) { /* once more, where it is */
                    t->at = fpvos_wide_add(&t->s, t->at, late);
                    if (half) g_b.halves++;
                    else g_b.carried = 2u;
                    g_b.aside = BURST_ASIDES;
                    g_b.k = 0u;
                    return 0u;
                }
                burst_anchor();
                g_b.anchored = 1u;
                g_b.aside = 0u;
            }
        } else if (g_b.k == 15u || g_b.k == FPVOS_WIDE_SYMS) {
            g_b.half = g_b.k == FPVOS_WIDE_SYMS;
            g_b.pair = 0u;
            g_b.state = BURST_PAIRS;
        }
    }
    if (was == BURST_CORRECT || (was == BURST_WINDOWS && g_b.state == BURST_PAIRS)) {
        const uint32_t pairs = fpvos_burst_pairs(BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE), t->s.m); /* 0: a rate the DSP has no words for */
        if (was == BURST_CORRECT) g_b.pair += 2u;
        if (g_b.pair >= pairs) {
            if (pairs) fpvos_loop_heard_wide(&g_loop, &BURST_DSP(FPVOS_BURST_AT_HEAD));
            if (g_b.made - g_b.sent < BURST_SLOTS - 2u) burst_tell(pairs != 0u);
            else g_b.overruns += 1u << 12;
            g_b.state = BURST_SYMBOLS;
            if (g_b.half) {
                burst_next(1);
                burst_gain();
            }
        }
    }
    if (g_b.state <= BURST_QUIET && g_b.made == g_b.sent && bb_since(g_b.told_bb) > BURST_TELL_BB) burst_tell(0u);
    if (g_b.state <= BURST_QUIET && burst_leaves()) return 2u;
    if (g_b.gap && g_b.state <= BURST_EDGE && bb_since(g_b.gap_bb) > BURST_GAP_SEEK_BB) burst_gap(); /* nothing on the air */
    /* Samples first, they do not wait; then the replies, then the rest */
    switch (g_b.state) {
    case BURST_FIND: {
        const uint32_t x = burst_add(g_b.x, (int32_t)BURST_HOP);
        if (burst_from(burst_now(), x) > (int32_t)FPVOS_WIDE_RING / 2) g_b.x = g_b.low = burst_add(burst_now(), -(int32_t)(g_b.lag + 2u * FPVOS_WIDE_TAKEN));
        else if (burst_there(burst_add(x, (int32_t)FPVOS_WIDE_TAKEN))) burst_measure(x);
        return 0u;
    }
    case BURST_TOP:
        if (burst_there(burst_add(g_b.high, 2 * (int32_t)FPVOS_WIDE_TAKEN))) burst_measure(burst_add(g_b.high, (int32_t)FPVOS_WIDE_TAKEN));
        return 0u;
    case BURST_EDGE: {
        const int32_t between = burst_from(g_b.high, g_b.low);
        if (between > 64) {
            burst_measure(burst_add(g_b.low, between / 2));
        } else { /* half of what it measured was in the burst */
            fpvos_wide_start(t, 16u * burst_add(g_b.high, (int32_t)(FPVOS_WIDE_TAKEN / 2u + t->s.before) - between / 2), t->step);
            g_b.state = BURST_HEAD;
        }
        return 0u;
    }
    case BURST_SYMBOLS: {
        const uint32_t first = fpvos_wide_window(t, g_b.k);
        const uint32_t most = g_b.k < 3u ? 3u - g_b.k : g_b.k < 15u ? 15u - g_b.k : FPVOS_WIDE_SYMS - g_b.k;
        if (burst_from(burst_now(), first) > (int32_t)(FPVOS_WIDE_RING - 1024u - 4u * t->s.symbol)) { /* the ring has gone over them */
            g_b.overruns++;
            burst_next(0);
            break;
        }
        uint32_t n = 0u;
        while (n < most && n < 4u && burst_there(burst_add(first, (int32_t)(n * t->s.symbol + t->s.fft)))) n++;
        if (n) {
            g_b.count = n;
            burst_job(BURST_WINDOWS, 2u, burst_ring(first), fpvos_burst_windows(g_burst_go, g_burst_mhz, g_b.k, n), IQ_RING_BASE + 8u * FPVOS_WIDE_RING, 8u * FPVOS_WIDE_RING);
            return 0u;
        }
        break;
    }
    case BURST_HEAD: {
        const uint32_t x = burst_add(t->at / 16u, 512);
        if (burst_there(burst_add(x, (int32_t)FPVOS_WIDE_TAKEN))) {
            burst_measure(x);
            return 0u;
        }
        break;
    }
    case BURST_QUIET: {
        /* 256 samples ahead of the burst still had 6 % of its power in it, 512 have none */
        const uint32_t x = burst_add(t->at / 16u, -(int32_t)(FPVOS_WIDE_TAKEN + 768u + t->s.before));
        if (burst_there(burst_add(x, (int32_t)FPVOS_WIDE_TAKEN))) {
            burst_measure(x);
            return 0u;
        }
        break;
    }
    default:
        break;
    }
    if (g_b.anchored && reply_step()) return 0u;
    if (g_b.state == BURST_PAIRS && BURST_DSP(DSP_MB + 4u) == 0u) burst_pairs();
    return 0u;
}

/* ---- Main FPVS command dispatcher ---- */
static void handle_fpvs_cmd(const struct fpvs_req *req) {
    switch (req->cmd) {
    case CMD_READ_SHM: {
        uint32_t addr = req->a0 & ~3u;
        uint32_t len  = req->a1 & ~3u;
        int lite = l1c_lite_on();
        int dmem_ok = (g_dsp_state == DSP_RUNS || g_dsp_state == DSP_FAILED ||
                       (!lite && REG32(L1C_CTRL_BASE + 0x18u) != 0u));
        int in_shm  = (addr >= SHM_MIN && addr <= SHM_MAX - len);
        int in_itcm = (addr >= L1C_ITCM_RO_MIN && addr <= L1C_ITCM_RO_MAX - len);
        int in_l1c  = (addr >= L1C_DTCM_RO_MIN && addr <= L1C_DTCM_RO_MAX - len);
        int in_cp   = (addr >= 0x70200000u && addr <= 0x70270000u - len);
        int in_rf   = (addr >= 0x52000000u && addr <= 0x52090000u - len);
        int in_d2   = (addr >= (uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE &&
                       addr <= (uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE + 0x200u - len);
        int in_afe  = (addr >= 0x48058000u && addr <= 0x4805a000u - len);
        int in_pmu  = (addr >= PMU_BASE && addr <= PMU_BASE + 0x200u - len);
        int in_asrt = (addr >= 0x61000000u && addr <= 0x61002000u - len);
        int in_pool = (addr >= IPC_POOL_BASE && addr <= IPC_POOL_LIMIT - len);
        int in_dmem = dmem_ok && (addr >= (uint32_t)TG_S2DSP_DSP_DMEM_AXI &&
                                  addr <= (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x80000u - len);
        if (len == 0u || len > MAX_SHM_XFER ||
            (!in_shm && !in_itcm && !in_l1c && !in_cp && !in_rf && !in_d2 && !in_afe && !in_pmu && !in_asrt && !in_pool && !in_dmem)) {
            send_rsp(CMD_READ_SHM, 0xe0000001u, NULL, 0u);
            break;
        }
        const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)addr;
        uint32_t *dst = (uint32_t *)(void *)g_scratch;
        for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
        send_rsp(CMD_READ_SHM, 0u, g_scratch, len);
        break;
    }

    case CMD_TUNE_5G: {
        uint32_t nf = req->a0 & 0xffffu;
        uint32_t bw = req->a1;
        if (!is_valid_nf(nf)) {
            send_rsp(CMD_TUNE_5G, 0xe0000003u, NULL, 0u);
            break;
        }
        uint32_t settle_ms = 0u;
        uint32_t cur = tune_5g(nf, bw, &settle_ms);
        uint32_t stats[11];
        fill_rx_stats(stats, settle_ms);
        send_rsp(CMD_TUNE_5G, (cur == nf) ? 0u : 0xe0000004u, stats, (uint32_t)sizeof(stats));
        break;
    }

    case CMD_WRITE_SHM: {
        uint32_t addr = req->a0 & ~3u;
        uint32_t len  = req->a1 & ~3u;
        const uint32_t boot = (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE;
        int in_img = (addr >= FIQ_RING_BASE && addr <= FIQ_RING_BASE + FIQ_RING_SLOTS * FIQ_SLOT_BYTES - len) ||
                     (addr >= boot && addr <= boot + MAX_SHM_XFER - len) ||
                     (addr >= (uint32_t)TG_S2DSP_DSP_BURST_BASE && addr <= (uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE - len) ||
                     (addr >= (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE && addr <= (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE + 4u * FPVOS_BURST_THIN_ALL - len) ||
                     (addr >= (uint32_t)TG_S2DSP_DSP_MAPS2_BASE &&
                      addr <= (uint32_t)TG_S2DSP_DSP_MAPS2_BASE + 0x10000u - len);
        if (len == 0u || len > MAX_SHM_XFER || !in_img) {
            send_rsp(CMD_WRITE_SHM, 0xe0000009u, NULL, 0u);
            break;
        }
        if (usb_recv_all(g_scratch, len) < 0) {
            send_rsp(CMD_WRITE_SHM, 0xe000000au, NULL, 0u);
            break;
        }
        volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)addr;
        const uint32_t *src = (const uint32_t *)(const void *)g_scratch;
        for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
        cm7_dsb();
        send_rsp(CMD_WRITE_SHM, 0u, NULL, 0u);
        break;
    }

    case CMD_TX_INFO: {
        g_tx_last_hb_tick = ap_now_ms();
        uint32_t out[11];
        out[0]  = TX_BUF_BASE;
        out[1]  = TX_BUF_MAX_BYTES;
        out[2]  = cm7_cycles();
        out[3]  = g_tx_last_hb_tick;
        out[4]  = REG32(BB_TIMER_0);
        out[5]  = REG32(BB_TIMER_0_CYCLE);
        out[6]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 0u) * 4u);
        out[7]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 1u) * 4u);
        out[8]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 2u) * 4u);
        out[9]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 3u) * 4u);
        out[10] = g_tx_staged_samples;
        send_rsp(CMD_TX_INFO, 0u, out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_TX_STAGE: {
        uint32_t off = req->a0;
        uint32_t len = req->a1;
        if (len == 0u || len > MAX_SHM_XFER || (off & 3u) != 0u || (len & 3u) != 0u ||
            off > TX_BUF_MAX_BYTES || len > TX_BUF_MAX_BYTES - off) {
            send_rsp(CMD_TX_STAGE, 0xe0000010u, NULL, 0u);
            break;
        }
        if (usb_recv_all(g_scratch, len) < 0) {
            send_rsp(CMD_TX_STAGE, 0xe000000au, NULL, 0u);
            break;
        }
        volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)(TX_BUF_BASE + off);
        const uint32_t *src = (const uint32_t *)(const void *)g_scratch;
        for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
        cm7_dsb();
        uint32_t end_samples = (off + len) / 4u;
        if (off == 0u || end_samples > g_tx_staged_samples) g_tx_staged_samples = end_samples;
        g_tx_last_hb_tick = ap_now_ms();
        send_rsp(CMD_TX_STAGE, 0u, &g_tx_staged_samples, 4u);
        break;
    }

    case CMD_L1C_STAT: {
        const volatile uint32_t *l1c = (const volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
        uint32_t out[32];
        for (uint32_t i = 0u; i < 30u; i++) out[i] = l1c[4u + i];
        out[30] = g_stream_tx_ok;
        out[31] = g_stream_tx_err;
        send_rsp(CMD_L1C_STAT, 0u, out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_RFC_SPLICE: {
        uint32_t sc = req->a0 & 0xffffu;
        uint32_t dc = (req->a0 >> 16) & 0x3fffu;
        uint32_t has_txdfe = (req->a0 >> 30) & 1u;
        uint32_t tgt_sf = req->a1;
        uint32_t pay_words = sc + dc + (has_txdfe ? 36u : 0u);
        uint32_t pay_len = pay_words * 4u;
        if (sc < 2u || sc > 64u || dc < 5u || dc > 32u || pay_len > sizeof(g_scratch)) {
            send_rsp(CMD_RFC_SPLICE, 0xe0000015u, NULL, 0u);
            break;
        }
        if (usb_recv_all(g_scratch, pay_len) < 0) {
            send_rsp(CMD_RFC_SPLICE, 0xe0000016u, NULL, 0u);
            break;
        }
        volatile uint32_t *rcmd = (volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE;
        const uint32_t *pw = (const uint32_t *)(const void *)g_scratch;
        rcmd[0] = 0u;
        cm7_dsb();
        rcmd[1] = tgt_sf;
        rcmd[2] = sc;
        rcmd[3] = dc;
        rcmd[4] = 0u;
        rcmd[5] = 0u;
        rcmd[6] = has_txdfe;
        rcmd[7] = 0u;
        rcmd[0x1a4u / 4u] = 0u;
        for (uint32_t i = 0u; i < sc; i++) rcmd[8u + i] = pw[i];
        for (uint32_t i = 0u; i < dc; i++) rcmd[72u + i] = pw[sc + i];
        if (has_txdfe) {
            volatile uint32_t *td = (volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_SHM;
            for (uint32_t i = 0u; i < 36u; i++) td[i] = pw[sc + dc + i];
        }
        cm7_dsb();
        rcmd[0] = RFC_ARM_MAGIC;
        cm7_dsb();
        if (tgt_sf & 0x40000000u) {
            uint32_t out[6] = { 2u, 0u, 0u, 0u, 0u, 0u };
            send_rsp(CMD_RFC_SPLICE, 0u, out, (uint32_t)sizeof(out));
            break;
        }
        uint32_t done = 0u;
        for (uint32_t w = 0u; w < 60u; w++) {
            if (rcmd[0] == 0u) { done = 1u; break; }
            ap_delay_ms(1u);
        }
        if (!done) {
            rcmd[0] = 0u;
            cm7_dsb();
        }
        const volatile uint32_t *l1c = (const volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
        uint32_t out[6];
        out[0] = done ? rcmd[4] : 0xe0000017u;
        out[1] = rcmd[5];
        out[2] = l1c[18u];
        out[3] = l1c[19u];
        out[4] = l1c[20u];
        out[5] = l1c[21u];
        send_rsp(CMD_RFC_SPLICE, (done && rcmd[4] == 1u) ? 0u : out[0], out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_TX_STAGE_AT: {
        uint32_t addr = req->a0, len = req->a1;
        if (len > DUPLEX_MAX_CHUNK || sched_slot_write_chk(addr, len, 5u) != 1) {
            send_rsp(CMD_TX_STAGE_AT, 0xe0000030u, NULL, 0u);
            break;
        }
        if (usb_recv_all((uint8_t *)(uintptr_t)addr, len) < 0) {
            send_rsp(CMD_TX_STAGE_AT, 0xe000000au, NULL, 0u);
            break;
        }
        cm7_dsb();
        sched_hb();
        send_rsp(CMD_TX_STAGE_AT, 0u, NULL, 0u);
        break;
    }

    case CMD_DSP_CTL: {
        if (req->a0 == DSP_CTL_ARM) {
            g_dsp_boot = req->a1;
            g_dsp_state = DSP_ARMED;
        }
        int lite = l1c_lite_on();
        int dmem_ok = (g_dsp_state == DSP_RUNS || g_dsp_state == DSP_FAILED ||
                       (!lite && REG32(L1C_CTRL_BASE + 0x18u) != 0u));
        uint32_t w[16] = {
            g_dsp_state | (g_dsp_tries << 8) | (g_dsp_other_cyc / (g_cyc_per_ms / 1000u)) << 16, g_dsp_boot_ticks, /* (us) */
             g_dsp_jobs, g_dsp_late, g_dsp_bad,
            g_dsp_ticks, g_dsp_max, g_dsp_c44b, g_dsp_at_bb,
            dmem_ok ? DSP_DMEM(DSP_MB) : 0u,
            dmem_ok ? DSP_DMEM(DSP_MB + 4u) : 0u,
            dmem_ok ? DSP_DMEM(DSP_MB + 0x1cu) : 0u,
            DSP_CTL(4u),
            DSP_CTL(8u),
            lite ? REG32((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL + 8u) : REG32(L1C_CTRL_BASE + 0x18u),
            REG32(BB_TIMER_0)
        };
        send_rsp(CMD_DSP_CTL, 0u, w, (uint32_t)sizeof(w));
        break;
    }

    case CMD_SCHED_CTL: {
        uint32_t op = req->a0, plen = req->a1;
        if ((plen & 3u) != 0u || plen > MAX_SHM_XFER ||
            (plen > 0u && usb_recv_all(g_scratch, plen) < 0)) {
            send_rsp(CMD_SCHED_CTL, 0xe0000031u, NULL, 0u);
            break;
        }
        const uint32_t *pw = (const uint32_t *)(const void *)g_scratch;
        uint32_t st = 0u;
        if (op == SCHED_OP_CONFIG) {
            st = sched_config(pw, plen / 4u);
        } else if (op == SCHED_OP_START || op == SCHED_OP_ANCHOR) {
            if (plen < 8u || (op == SCHED_OP_START && plen < 12u)) {
                st = 0xe0000032u;
            } else {
                if (op == SCHED_OP_START) {
                    SCHED->consume_seq = pw[2];
                    sched_hb();
                }
                sched_anchor(pw[0], pw[1]);
                if (op == SCHED_OP_START) SCHED->enable = FPVOS_SCHED_MAGIC;
            }
        } else if (op == SCHED_OP_STOP) {
            sched_stop();
        } else if (op == SCHED_OP_READY) {
            st = (plen >= 8u && sched_set_ready(pw[0], pw[1]) == 0) ? 0u : 0xe0000033u;
        } else if (op != SCHED_OP_STATUS) {
            st = 0xe0000034u;
        }
        if (op != SCHED_OP_STOP) sched_hb();
        uint32_t out[20];
        sched_tlm(out);
        out[16] = g_duplex_writes;
        out[17] = g_duplex_rejects;
        out[18] = ((volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE)[6];
        out[19] = SCHED->heartbeat;
        send_rsp(CMD_SCHED_CTL, st, out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_STREAM_FIQ:
    case CMD_STREAM_DUPLEX: {
        uint32_t duplex     = (req->cmd == CMD_STREAM_DUPLEX);
        uint32_t ant_sel    = req->a0 & 0xffu;
        uint32_t n_frames   = req->a1;
        uint32_t continuous = duplex && (n_frames == DUPLEX_CONTINUOUS);
        if (!continuous && (n_frames == 0u || n_frames > (duplex ? 65535u : 4096u))) {
            send_rsp(req->cmd, 0xe0000014u, NULL, 0u);
            break;
        }

        volatile uint32_t *l1c = (volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
        uint32_t ring = req->a0 & STREAM_F_RING, hold = req->a0 & STREAM_F_HOLD;
        uint32_t ddc  = req->a0 & STREAM_F_DDC;
        g_comb_want = !ddc ? 0u : (req->a0 & STREAM_F_QUAD) ? 2u : (ant_sel < 2u && (req->a0 & STREAM_F_BOTH)) ? 1u : 0u;
        for (uint32_t s = 0u; !ring && s < FIQ_RING_SLOTS; s++) {
            REG32(FIQ_RING_BASE + s * FIQ_SLOT_BYTES) = 0u;
        }
        uint32_t last_seq = l1c[8u];
        l1c[1u] = ant_sel;
        l1c[37u] = (req->a0 >> 14) & 3u; /* rxdfe_ctl: DCOC_OFF (bit 0 = 0x4000), IQMC_OFF (bit 1 = 0x8000) */
        cm7_dsb();
        uint32_t dump = get_live_dump_base();
        if (ring) {
            if (ant_sel > 3u) ant_sel = 1u;
            g_rr_fast = RX_RATE2 == FIQ_MAGIC;
            g_wide = g_wide_want = 0u;
            ring_begin(dump, ant_sel);
        } else {
            l1c[0u] = FIQ_MAGIC;
        }
        cm7_dsb();

        /* Commit stream header: 0xffffffff signals unlimited continuous streaming */
        struct fpvs_rsp hdr = {
            FPVS_MAGIC, req->cmd, 0u,
            continuous ? DUPLEX_CONTINUOUS : (n_frames * FIQ_SLOT_BYTES)
        };
        if (usb_send_buf(&hdr, (uint32_t)sizeof(hdr)) != 0) {
            l1c[0u] = 0u;
            cm7_dsb();
            if (ring) iq_ring_stop(dump);
            break;
        }

        uint32_t sent = 0u, idle_ms = 0u, exit_why = 0u, ping = 0u;
        uint32_t t_start = ap_now_ms(), idle_t0 = t_start;
        uint32_t max_ms = continuous ? 0u : (n_frames * 4u + 500u);
        g_duplex_end = 0u;
        duplex_reset();

        /* Pre-arm EP1 OUT immediately for zero-latency full-duplex control */
        if (duplex && !g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        }

        while ((continuous || sent < n_frames) && !g_duplex_end && !g_dx_next_cmd &&
               g_usb.configured && idle_ms < 500u &&
               (continuous || (uint32_t)(ap_now_ms() - t_start) < max_ms)) {
            (void)s2_dwc3_poll(&g_usb);
            if (duplex) (void)duplex_poll(8u);
            if (g_duplex_end || g_dx_next_cmd || !g_usb.configured) break;

            uint32_t best_seq = 0u, best_base = 0u;
            cm7_dmb();
            uint32_t end_bb28 = 0u;
            if (ring && g_rr_fast && !g_wide && burst_wanted()) {
                burst_on(dump, ant_sel);
                continue;
            }
            if (g_burst_mhz) {
                const uint32_t end = burst_step();
                if (end == 1u || g_burst_go == 0u) {
                    burst_off(dump, ant_sel);
                    continue;
                }
                if (end == 2u) {
                    burst_change(dump, ant_sel);
                    continue;
                }
                idle_ms = 0u;
                idle_t0 = ap_now_ms();
                if (g_b.sent == g_b.made || g_usb.ep1_in_busy) continue;
                if (burst_send() != 0) {
                    exit_why = 6u;
                    break;
                }
                sent++;
                continue;
            }
            if (ring && g_rr_fast && g_wide != g_wide_want) {
                iq_ring_stop(dump);
                g_wide = g_wide_want;
                g_wide_part = WIDE_PARTS;
                if (!g_wide) ring_begin(dump, ant_sel);
                g_rr_seq += 16u;
                continue;
            }
            if (ring) {
                best_base = g_wide ? wide_next(dump, &end_bb28) : ring_next(dump, &end_bb28);
                best_seq = g_rr_seq;
            }
            for (uint32_t s = 0u; !ring && s < FIQ_RING_SLOTS; s++) {
                uint32_t base = FIQ_RING_BASE + s * FIQ_SLOT_BYTES;
                const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)base;
                uint32_t sh = p[0];
                if (sh == 0u || (int32_t)(sh - last_seq) <= 0) continue;
                if (p[1] != FIQ_MAGIC || p[2] != sh || REG32(base + FIQ_SEQ_TAIL_OFF) != sh) continue;
                if (best_base == 0u || (int32_t)(sh - best_seq) < 0) {
                    best_seq = sh;
                    best_base = base;
                }
            }
            if (best_base == 0u) {
                uint32_t now = ap_now_ms();
                uint32_t dt = now - idle_t0;
                if (dt > 0u) {
                    idle_ms += dt;
                    idle_t0 = now;
                    g_dx_prof[6] += dt;
                    if (idle_ms == dt) SCHED->rsv0[1] = l1c[6u];
                    SCHED->rsv0[0] = l1c[0u];
                    SCHED->rsv0[2] = l1c[6u];
                }
                continue;
            }
            idle_ms = 0u;
            idle_t0 = ap_now_ms();

            /* Fill into next 64 KiB contiguous ping-pong SHARERAM slot while previous slot DMAs out */
            uint32_t b0 = AP_BOUNCE_BASE + ping * FIQ_SLOT_BYTES;
            uint32_t b1 = b0 + FIQ_CHUNK_BYTES;
            uint32_t wire = 2u * FIQ_CHUNK_BYTES;
            if (ring && g_wide) {
                wire = wide_fill(b0, b1, best_base, ant_sel, end_bb28);
            } else if (ring) {
                if (hold) search_hold_poll(l1c);
                if (!g_rr_fast && SEARCH_IS_HELD()) {
                    if (g_dsp_state == DSP_ARMED) {
                        iq_ring_stop(dump);
                        dsp_swap(l1c);
                        if (g_dsp_state != DSP_RUNS) {
                            ring_begin(dump, ant_sel);
                            continue;
                        }
                    }
                    if (g_dsp_state == DSP_RUNS) {
                        RX_RATE2 = FIQ_MAGIC;
                        cm7_dsb();
                        if (!l1c_lite_on()) {
                            iq_ring_stop(dump);
                            ap_delay_ms(4u);
                        }
                        g_rr_fast = 1u;
                        ring_begin(dump, ant_sel);
                        g_rr_seq += 16u;
                        continue;
                    }
                }
                if (g_rr_fast && !l1c_lite_on() && ++g_snap_cnt == 16u) rxdfe_snap(best_base);
                wire = ring_fill_slot(b0, b1, best_base, ant_sel, end_bb28, ddc);
            } else {
                fast_copy32(b0, best_base, FIQ_CHUNK_BYTES);
                fast_copy32(b1, best_base + FIQ_CHUNK_BYTES, 28800u);
                REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = REG32(best_base + FIQ_SEQ_TAIL_OFF);
                cm7_dmb();
                const volatile uint32_t *bh = (const volatile uint32_t *)(uintptr_t)b0;
                uint32_t btail = REG32(b1 + (FIQ_CHUNK_BYTES - 4u));
                if (bh[0] != best_seq || bh[1] != FIQ_MAGIC || bh[2] != best_seq ||
                    btail != best_seq || REG32(best_base) != best_seq) {
                    uint32_t cur_seq = l1c[8u];
                    last_seq = ((int32_t)(cur_seq - best_seq) > 1) ? (cur_seq - 1u) : best_seq;
                    continue;
                }
            }

            if (duplex) {
                volatile uint32_t *tw = (volatile uint32_t *)(uintptr_t)(
                    wire == WIRE_WORDS ? b0 + WIRE_WORDS_TLM : (wire == FIQ_CHUNK_BYTES ? b0 : b1) + (FIQ_TLM_OFF - FIQ_CHUNK_BYTES));
                if (!g_wide) rxgain_keep();
                stream_tlm((uint32_t)(uintptr_t)tw);
            }

            /* Wait for prior ping-pong USB3 IN transfer (usually already done in <170 us!) */
            if (usb_tx_wait_duplex(200u, duplex) != 0) {
                g_stream_tx_err++;
                exit_why = 5u;
                break;
            }
            cm7_dsb();
            /* Send whole slot zero-copy; append ZLP only on short 3072 B slots so xHCI completes immediately */
            if (s2_dwc3_bulk_tx_start_zlp(&g_usb, b0, wire, (wire < FIQ_CHUNK_BYTES) ? 1 : 0) != 0) {
                g_stream_tx_err++;
                exit_why = 6u;
                break;
            }
            ping ^= 1u;
            last_seq = best_seq;
            sent++;
            g_stream_tx_ok++;

            if (duplex && (continuous || sent < n_frames)) (void)duplex_poll(8u);
        }

        if (exit_why == 0u) {
            if (!continuous && sent >= n_frames) exit_why = 1u;
            else if (g_duplex_end || g_dx_next_cmd) exit_why = 2u;
            else if (idle_ms >= 250u) exit_why = 3u;
            else exit_why = 4u;
        }
        g_stream_tx_err = (g_stream_tx_err & 0x0fffffffu) | (exit_why << 28);

        if (g_burst_mhz) burst_off(dump, ant_sel); /* (another stream may follow) */
        l1c[0u] = 0u;
        cm7_dsb();
        if (ring) iq_ring_stop(dump);
        (void)usb_tx_wait(200u);
        sched_stop();
        break;
    }

    default:
        send_rsp(req->cmd, 0xdead0001u, NULL, 0u);
        break;
    }
}

int main(void) {
    s2_ap_mpu_init_fpvos();
    cm7_dwt_init();
    ap_calibrate_clock();
    g_ms_last_cyc = cm7_cycles();

    /* When running with stock CP + stock L1C (!l1c_lite_on()), initialize Sparrow2 shared
     * boot-sync block @ 0x61000400 and IPC channels to release stock CP's boot barrier.
     * In standalone L1C mode (no stock cp.img / l1c.img), skip CP IPC completely so USB 3.0
     * (1209:5332) comes up immediately. */
    if (!l1c_lite_on()) {
        S2_REG8(SINFO_BASE + 0x09u) = 0u;
        S2_REG8(SINFO_BASE + 0x4bu) = 2u;
        S2_REG8(SINFO_BASE + 0x51u) = 1u;
        REG32(SINFO_BASE + 0x270u)  = 0u;
        cm7_dsb();
        ap_ipc_stub_poll();
        S2_REG8(SINFO_BASE + 0x22u) = 0x55u;
        cm7_dsb();
    }

    (void)s2_dwc3_init(&g_usb, S2_DWC3_DMA_POOL_BASE);

    for (;;) {
        (void)s2_dwc3_poll(&g_usb);
        (void)ap_now_ms();
        ap_ipc_stub_poll_periodic();

        if (g_usb.configured) {
            if (!g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            }
            if (g_usb.ep1_out_done) {
                g_usb.ep1_out_done = 0u;
                uint32_t rxlen = g_usb.ep1_out_len;
                if (rxlen >= sizeof(struct fpvs_req)) {
                    struct fpvs_req req;
                    const volatile uint32_t *rw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
                    req.magic = rw[0];
                    req.cmd   = rw[1];
                    req.a0    = rw[2];
                    req.a1    = rw[3];
                    if (req.magic == FPVS_MAGIC) {
                        handle_fpvs_cmd(&req);
                    }
                }
                if (!g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
                }
            }
        }
    }
}
