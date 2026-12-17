/*
 * l1c_bridge.c — Volatile Sparrow2 L1C Cortex-M7 1 kHz RXDFE IQ ring bridge
 * (DJI Goggles 3 zv902, fw 01.00.1600 / build 38460).
 *
 * Linked at 0x73069000 (empty L1C2 tail, MPU R8 RWX), hooked via single
 * volatile Thumb-2 BL patch at 0x730572e4 (bl 0x73062822 -> bl 0x73069000).
 *
 * Design invariants (adapted from MIT helmi-mod/device/s2 primitives):
 *   - Zero .data/.bss (all state in SHARERAM 0x733f8100..0x733f81ff).
 *   - Tiny stack frame (L1C DSP-IPC task has minimal stack headroom).
 *   - Always invalidates Cortex-M7 D-cache (SCB->DCIMVAC) before reading
 *     RXDFE hardware DMA banks (0x73200000..0x7327ffff).
 *   - Always chains untouched to STOCK_L1C_DSP_IPC_SEND (0x00044535) so the
 *     1 kHz 0xC44B -> 0xD00D RXDFE credit loop runs continuously at ~1000 Hz.
 *   - When ctrl->stream_en == FPVOS_STREAM_MAGIC ('FIQ1'), copies 61,440 B
 *     (15,360 complex int16 = 1.000 ms @ 15.36 MS/s) from the selected live
 *     RXDFE bank into a 4-slot x 64 KiB seqlock ring at 0x73280000..0x732bffff
 *     stamped with Sparrow2's live 122.88 MHz baseband timer (0x52000028).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdint.h>

typedef void (*fn_dsp_ipc_send_t)(void *msg);

#define STOCK_L1C_DSP_IPC_SEND  ((fn_dsp_ipc_send_t)0x00044535u)
#define M7_SCB_DCIMVAC          (*(volatile uint32_t *)0xe000ef5cu)
#define REG32(addr)             (*(volatile uint32_t *)(uintptr_t)(addr))

#define BB_TIMER_0              0x52000028u
#define RXDFE_POWER(i)          (0x52041038u + 0x1000u * (i))

#define L1C_IPC_MSG_C44B        0x0000c44bu
#define RXDFE_POOL_MIN          0x73200000u
#define RXDFE_POOL_MAX          0x73270000u

/* Shared SHARERAM control/telemetry block (0x733f8100..0x733f81ff) */
#define L1C_CTRL_BASE           0x733f8100u
#define L1C_STAT_MAGIC          0x43314c46u /* 'FL1C' */
#define FIQ_MAGIC               0x31514946u /* 'FIQ1' */

/* 4-slot x 64 KiB continuous IQ ring (0x73280000..0x732bffff, 256 KiB = 4 ms; stays strictly below stock 0x732f7300) */
#define FIQ_RING_BASE           0x73280000u
#define FIQ_RING_SLOTS          4u
#define FIQ_SLOT_BYTES          0x10000u    /* 65,536 B (2 x 32 KiB async USB3 chunks) */
#define FIQ_HDR_BYTES           64u
#define FIQ_PAYLOAD_BYTES       0xf000u     /* 61,440 B = 15,360 complex int16 = 1.000 ms */
#define FIQ_SEQ_TAIL_OFF        0xfffcu

struct fpvos_l1c_shm {
    /* AP -> L1C control words (+0x00..+0x0f) */
    volatile uint32_t stream_en;      /* +0x00: FIQ_MAGIC enables 1 kHz ring copy */
    volatile uint32_t ant_select;     /* +0x04: 0..3 = fixed ant, 0xff = auto strongest */
    volatile uint32_t reserved_ctrl0; /* +0x08 */
    volatile uint32_t reserved_ctrl1; /* +0x0c */

    /* L1C -> AP/Host telemetry (+0x10..+0x5f) */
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
};

#define L1C_SHM ((struct fpvos_l1c_shm *)(uintptr_t)L1C_CTRL_BASE)

static inline void dsb_sy(void) {
    __asm__ volatile("dsb sy" ::: "memory");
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

__attribute__((noinline))
static void fpvos_l1c_ipc_body(void *msg) {
    uint32_t *m = (uint32_t *)msg;
    uint32_t msg_id  = m[3];
    uint32_t desc_ts = m[4];
    uint32_t b0 = m[7], b1 = m[8], b2 = m[9], b3 = m[10];
    uint32_t bb28 = REG32(BB_TIMER_0);

    struct fpvos_l1c_shm *st = L1C_SHM;
    if (st->magic != L1C_STAT_MAGIC) {
        st->magic      = L1C_STAT_MAGIC;
        st->ipc_calls  = 0u;
        st->c44b_calls = 0u;
        st->iq_frames  = 0u;
        st->last_seq   = 0u;
        st->last_src   = 0u;
        st->last_ant   = 0u;
        st->bad_banks  = 0u;
    }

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

                /* Seqlock publish: clear seq_head=0, copy 60 KiB IQ, write seq_tail, then seq_head last. */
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
    }

    STOCK_L1C_DSP_IPC_SEND(msg);
}

__attribute__((section(".text.entry")))
void fpvos_l1c_ipc_hook(void *msg) {
    fpvos_l1c_ipc_body(msg);
}
