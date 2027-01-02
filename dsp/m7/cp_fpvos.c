/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * cp_fpvos.c — Standalone Sparrow2 CP (624 MHz Cortex-M7) per-subcarrier 4-antenna
 *              MRC + regularized 4x4 MMSE-IRC coprocessor firmware.
 *
 * Runs completely in parallel with AP (USB/scheduling), L1C (RFIC/RXDFE/TXDFE),
 * and CEVA-XC (FFT/demap/LDPC):
 *   - Control mailbox at uncached CP DTCM 0x20000100 (AP global 0x70200100)
 *   - 256 KiB SHARERAM MRC/IRC window at 0x73180000 mapped WB-WA via CP MPU + L1 D-Cache
 *   - On FPVOS_CP_REQ_HEADER: invalidates Y_HEAD, computes 4x4 regularized MMSE-IRC
 *     precision Q = (R_nn + lambda*I)^-1, per-antenna channel H[a][k], per-subcarrier
 *     Q15 weights W[a][k] + effective power[k], rate/slope/coherence, cleans W_BUF & SAID
 *   - Those weights stay for the whole burst: the DSP itself follows the channel behind them
 *   - 10 MHz (m = 2) are the middle 864 tones of the DSP's rows, which are 1,728 long at every width
 */
#define S2_CUSTOM_HARDFAULT 1
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_vfp_aeabi.h"
#include "../../gen/tg_fpvos_contract.h"
#include "../../include/fpvos_cp_mrc.h"
#include "../../include/fpvos_iq_rec.h"

_Static_assert((uint32_t)TG_S2DSP_CP_MRC_MAGIC == FPVOS_CP_MRC_MAGIC, "cp_mrc_magic mismatch");
_Static_assert((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL == FPVOS_CP_CTRL_GLOBAL, "cp_ctrl_global mismatch");

#ifdef FPVOS_HOST_SIM
#define g_ctrl (*S2_PHYS_PTR(volatile struct fpvos_cp_ctrl, TG_S2DSP_CP_CTRL_GLOBAL))
#else
__attribute__((section(".cp_ctrl")))
static volatile struct fpvos_cp_ctrl g_ctrl;
#endif

static struct fpvos_cp_mrc_state g_mrc;
static int16_t g_pwr16[FPVOS_CP_MRC_MAX_TONES];

/* 32-byte burst copy between 0-wait-state DTCM and SHARERAM (zero cache-set thrashing). */
__attribute__((noinline))
static void cp_copy32(void *dst_p, const void *src_p, uint32_t nbytes)
{
#if defined(__arm__)
    uint32_t dst = (uint32_t)(uintptr_t)dst_p;
    uint32_t src = (uint32_t)(uintptr_t)src_p;
    uint32_t bulk = nbytes & ~31u;
    if (bulk) {
        uint32_t end = src + bulk;
        __asm__ volatile(
            "1:\n\t"
            "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
            "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
            "cmp   %0, %2\n\t"
            "blo   1b\n\t"
            : "+r"(src), "+r"(dst)
            : "r"(end)
            : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory"
        );
    }
    uint32_t rem = (nbytes - bulk) >> 2;
    uint32_t *d32 = (uint32_t *)(uintptr_t)dst;
    const uint32_t *s32 = (const uint32_t *)(uintptr_t)src;
#else /* simulated: sim/, test/fpvos_twin.c */
    uint32_t rem = nbytes >> 2;
    uint32_t *d32 = (uint32_t *)dst_p;
    const uint32_t *s32 = (const uint32_t *)src_p;
#endif
    while (rem--) *d32++ = *s32++;
}

static void pack_power_dup(uint32_t base, const int16_t *pwr16, uint32_t tones)
{
    uint32_t *dst = S2_PHYS_PTR(uint32_t, base + FPVOS_CP_W_POWER_OFF);
    uint32_t k = 0u;
    for (; k + 7u < tones; k += 8u) {
        uint32_t w0 = (uint32_t)(uint16_t)pwr16[k + 0u]; w0 |= w0 << 16;
        uint32_t w1 = (uint32_t)(uint16_t)pwr16[k + 1u]; w1 |= w1 << 16;
        uint32_t w2 = (uint32_t)(uint16_t)pwr16[k + 2u]; w2 |= w2 << 16;
        uint32_t w3 = (uint32_t)(uint16_t)pwr16[k + 3u]; w3 |= w3 << 16;
        uint32_t w4 = (uint32_t)(uint16_t)pwr16[k + 4u]; w4 |= w4 << 16;
        uint32_t w5 = (uint32_t)(uint16_t)pwr16[k + 5u]; w5 |= w5 << 16;
        uint32_t w6 = (uint32_t)(uint16_t)pwr16[k + 6u]; w6 |= w6 << 16;
        uint32_t w7 = (uint32_t)(uint16_t)pwr16[k + 7u]; w7 |= w7 << 16;
        uint32_t buf[8] = { w0, w1, w2, w3, w4, w5, w6, w7 };
        cp_copy32(dst + k, buf, 32u);
    }
    for (; k < tones; k++) {
        uint32_t v = (uint32_t)(uint16_t)pwr16[k];
        dst[k] = v | (v << 16);
    }
}

/* `on`: the link's first tone in a row. What is beside its own tones the DSP does not look at. */
static void publish_wbuf(uint32_t w_base, uint32_t ants, uint32_t tones, uint32_t on)
{
    const uint32_t row_bytes = tones * (uint32_t)sizeof(fpvos_cp_ci16);
    w_base += on * (uint32_t)sizeof(fpvos_cp_ci16);
    for (uint32_t a = 0u; a < ants; a++) {
        cp_copy32(S2_PHYS_PTR(void, w_base + a * FPVOS_CP_W_ANT_STRIDE), g_mrc.w_local[a], row_bytes);
    }
    for (uint32_t a = ants; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        uint32_t *dst = S2_PHYS_PTR(uint32_t, w_base + a * FPVOS_CP_W_ANT_STRIDE);
        for (uint32_t k = 0u; k < tones; k++) dst[k] = 0u;
    }
    pack_power_dup(w_base, g_pwr16, tones);
    cm7_dsb();
}

#ifdef FPVOS_HOST_SIM
void s2_cp_hardfault(void)
{
    g_ctrl.fault_cfsr = S2_REG32(CM7_SCB_CFSR);
    g_ctrl.fault_hfsr = S2_REG32(CM7_SCB_HFSR);
    g_ctrl.ready      = 0u;
    cm7_dsb();
    s2_sim_report_fault(S2_CORE_CP);
}
#else
__attribute__((noreturn))
void HardFault_Handler(void)
{
    g_ctrl.fault_cfsr = S2_REG32(CM7_SCB_CFSR);
    g_ctrl.fault_hfsr = S2_REG32(CM7_SCB_HFSR);
    g_ctrl.ready      = 0u;
    cm7_dsb();
    for (;;) {
        cm7_nop();
    }
}
#endif

static int shm_range_ok(uint32_t addr, uint32_t len)
{
    const uint32_t base = (uint32_t)TG_S2DSP_CP_MRC_SHM_BASE;
    const uint32_t end  = base + 0x40000u; /* 256 KiB WB-WA MPU window */
    return len > 0u && addr >= base && addr <= end && (end - addr) >= len;
}

static void cp_load_sym0_from_dmem(struct fpvos_cp_mrc_state *st)
{
    const volatile uint32_t *dmem_sym0 =
        S2_PHYS_PTR(const volatile uint32_t, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + FPVOS_BURST_AT_SYM0);
    const uint32_t tones = st->tones, row = FPVOS_BURST_ROW(st->m), on = FPVOS_BURST_ON(st->m);
    for (uint32_t w = 0u; w < 2u; w++) {
        for (uint32_t i = 0u; i < tones; i++) {
            int16_t re = (int16_t)(dmem_sym0[w * row + on + i] & 0xffffu);
            st->sym0[w][i] = (re > 0) ? 1 : (re < 0) ? -1 : 0;
        }
    }
}

static void handle_reset(void)
{
    uint32_t m = g_ctrl.req_m;
    uint32_t air_id = g_ctrl.req_air_id;
    if (m == 2u || m == 4u) {
        if (!g_mrc.valid_tables || g_mrc.m != m) {
            fpvos_cp_mrc_init_wide(&g_mrc, m, air_id == 0xffffffffu ? 0u : air_id);
        }
        if (air_id == 0xffffffffu) {
            cp_load_sym0_from_dmem(&g_mrc);
            g_mrc.air_id = 0xffffffffu;
        } else if (g_mrc.air_id != (air_id & 0xffu)) {
            fpvos_cp_mrc_init_wide(&g_mrc, m, air_id);
        }
    } else {
        g_mrc.valid_tables = 0u;
    }
    g_mrc.sure     = 0u;
    fpvos_cp_mrc_reset_spur(&g_mrc);
    g_ctrl.w_gen         = 0u;
    g_ctrl.out_spur      = 0u;
    g_ctrl.out_sym0_eo_q8 = 0u;
    g_ctrl.out_bad_tones = 0u;
}

/* A hop's message in full is 208 tones, 0.09 ms: at 40 MHz more than there is to spare before the data's symbols have to be taken. So there the header says
 * only that it is one, and this comes after it. The samples and the weights are still the header's: nothing else is done in between. (Until 2026-12-28 it
 * was done in the header, and every burst was late from the first announcement to the move: 75 ms without a picture) */
static struct { uint32_t due, y1, said1, lead1; } g_hop_rest;
static struct { uint32_t due, y0, y1, lead0, lead1; } g_spur_scan;
static void spur_scan_after_header(void)
{
    if (!g_spur_scan.due) return;
    g_spur_scan.due = 0u;
    const uint32_t row_bytes = g_mrc.tones * (uint32_t)sizeof(fpvos_cp_ci16);
    const fpvos_cp_ci16 *y0[4], *y1[4], *w[4];
    for (uint32_t a = 0u; a < 4u; a++) {
        y0[a] = S2_PHYS_PTR(const fpvos_cp_ci16, g_spur_scan.y0 + a * row_bytes);
        y1[a] = S2_PHYS_PTR(const fpvos_cp_ci16, g_spur_scan.y1 + a * row_bytes);
        w[a]  = g_mrc.w_local[a];
    }
    fpvos_cp_scan_spur(&g_mrc, y0, y1, g_spur_scan.lead0, g_spur_scan.lead1, w);
    cm7_dsb();
    g_ctrl.out_spur       = (uint32_t)g_mrc.spur_active[0] | ((uint32_t)g_mrc.spur_active[1] << 16);
    g_ctrl.out_sym0_eo_q8 = g_mrc.sym0_eo_q8;
    g_ctrl.out_bad_tones  = (uint32_t)g_mrc.bad_grps;
}
static void hop_rest(uint32_t seq)
{
    if (!g_hop_rest.due) return;
    g_hop_rest.due = 0u;
    g_spur_scan.due = 0u;
    const uint32_t row_bytes = FPVOS_BURST_ROW(g_mrc.m) * (uint32_t)sizeof(fpvos_cp_ci16);
    const fpvos_cp_ci16 *y1[4], *w[4];
    for (uint32_t a = 0u; a < 4u; a++) {
        y1[a] = S2_PHYS_PTR(const fpvos_cp_ci16, g_hop_rest.y1 + a * row_bytes);
        w[a]  = g_mrc.w_local[a];
    }
    fpvos_cp_said_hop(g_mrc.m, y1, w, g_hop_rest.lead1, S2_PHYS_PTR(uint32_t, g_hop_rest.said1), 0u, FPVOS_HOP_BITS);
    cm7_dsb();
    g_ctrl.said_seq = seq;
}

static void handle_header(uint32_t flags)
{
    const uint32_t m          = g_ctrl.req_m;
    const uint32_t ants       = g_ctrl.req_ants;
    const uint32_t air_id     = g_ctrl.req_air_id;
    const uint32_t y_addr     = g_ctrl.req_y_head_addr;
    const uint32_t w_addr     = g_ctrl.req_w_buf_addr;
    const uint32_t said_addr  = g_ctrl.req_said_addr;
    const uint32_t signs_hint = g_ctrl.req_signs_hint;
    const uint32_t clip_mask  = g_ctrl.req_clip_mask;
    const uint32_t rates_mask = g_ctrl.req_rates_mask ? g_ctrl.req_rates_mask : 0x7fu;

    if ((m != 2u && m != 4u) || ants < 1u || ants > FPVOS_CP_MRC_MAX_ANTS) return;
    const uint32_t tones      = m * FPVOS_BURST_TONES;
    const uint32_t row_bytes  = FPVOS_BURST_ROW(m) * (uint32_t)sizeof(fpvos_cp_ci16);
    const uint32_t on_bytes   = FPVOS_BURST_ON(m) * (uint32_t)sizeof(fpvos_cp_ci16);
    const uint32_t head_bytes = 3u * ants * row_bytes;
    const uint32_t said_bytes = 3u * row_bytes;

    if (!shm_range_ok(y_addr, head_bytes) || !shm_range_ok(w_addr, FPVOS_CP_W_BYTES)) return;

    if (!g_mrc.valid_tables || g_mrc.m != m || (air_id != 0xffffffffu && g_mrc.air_id != (air_id & 0xffu))) {
        fpvos_cp_mrc_init_wide(&g_mrc, m, air_id == 0xffffffffu ? 0u : air_id);
        if (air_id == 0xffffffffu) {
            cp_load_sym0_from_dmem(&g_mrc);
            g_mrc.air_id = 0xffffffffu;
        }
    }

    /* Snapshot AP->CP header args from uncached DTCM mailbox before computing. */
    uint32_t lead[3];
    lead[0] = g_ctrl.req_lead[0];
    lead[1] = g_ctrl.req_lead[1];
    lead[2] = g_ctrl.req_lead[2];
    fpvos_comb_cov quiet;
    for (uint32_t i = 0u; i < FPVOS_COMB_MAX; i++) {
        quiet.p[i]    = g_ctrl.req_quiet.p[i];
        quiet.clip[i] = g_ctrl.req_quiet.clip[i];
    }
    for (uint32_t k = 0u; k < FPVOS_COMB_PAIRS; k++) {
        quiet.x[k][0] = g_ctrl.req_quiet.x[k][0];
        quiet.x[k][1] = g_ctrl.req_quiet.x[k][1];
    }

    /* SHARERAM is mapped Normal Non-Cacheable so strided Y_HEAD reads incur zero cache-line
     * overfetch and sparse SAID writes + 32B-burst W_BUF writes need zero DCIMVAC/DCCMVAC loops. */
    const uint32_t t0 = cm7_cycles();
    cm7_dsb();

    const fpvos_cp_ci16 *y_head[3][FPVOS_CP_MRC_MAX_ANTS];
    for (uint32_t s = 0u; s < 3u; s++) {
        for (uint32_t a = 0u; a < ants; a++) {
            uint32_t off = (s * ants + a) * row_bytes + on_bytes;
            y_head[s][a] = S2_PHYS_PTR(const fpvos_cp_ci16, y_addr + off);
        }
        for (uint32_t a = ants; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
            y_head[s][a] = y_head[s][0];
        }
    }

    fpvos_cp_ci16 *w_local[FPVOS_CP_MRC_MAX_ANTS];
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) w_local[a] = g_mrc.w_local[a];

    int write_said = (said_addr != 0u && shm_range_ok(said_addr, said_bytes));

    uint32_t said_mask = FPVOS_CP_SAID_HOP;
    if (!(flags & FPVOS_CP_F_SKIP_SWAY)) said_mask |= FPVOS_CP_SAID_SWAY;
    if (flags & FPVOS_CP_F_NEED_HALF)    said_mask |= FPVOS_CP_SAID_HALF;
    if (flags & FPVOS_CP_F_NEED_SAYS)    said_mask |= FPVOS_CP_SAID_SAYS;
    const int later = (flags & FPVOS_CP_F_HOP_LATER) && ants == 4u && write_said;
    if (later)                           said_mask |= FPVOS_CP_SAID_HOP_LATER;

    /* Write sparse SAID tones directly to SHARERAM (skips 20.7 KiB bulk copy when ants==4). */
    fpvos_cp_ci16 *said_dst[3];
    for (uint32_t s = 0u; s < 3u; s++) {
        said_dst[s] = write_said
                    ? S2_PHYS_PTR(fpvos_cp_ci16, said_addr + s * row_bytes + on_bytes)
                    : g_mrc.scratch_said[s];
    }

    struct fpvos_cp_header_out hout;
    g_mrc.cir_enable = (flags & FPVOS_CP_F_CIR) ? 1u : 0u;
    fpvos_cp_mrc_set_sfo(&g_mrc, g_ctrl.req_sfo_q32, g_ctrl.req_sfo_lead);
    fpvos_cp_mrc_header_ex(&g_mrc, y_head, lead, &quiet, ants, clip_mask,
                           (flags & FPVOS_CP_F_IRC) ? 1 : 0,
                           signs_hint, rates_mask, said_mask, w_local, g_pwr16,
                           said_dst, &hout);

    if (later && fpvos_hop_command(5u * m, (const volatile uint32_t *)(const void *)said_dst[1]) == FPVOS_HOP_COMMAND) {
        g_hop_rest.y1    = y_addr + ants * row_bytes + on_bytes;
        g_hop_rest.said1 = said_addr + row_bytes + on_bytes;
        g_hop_rest.lead1 = lead[1];
        g_hop_rest.due   = 1u;
    } else if (m == 4u && ants == 4u && g_mrc.sure &&
               ((g_ctrl.header_cnt + 1u) <= 2u || ((g_ctrl.header_cnt + 1u) & 63u) == 0u)) {
        g_spur_scan.y0    = y_addr;
        g_spur_scan.y1    = y_addr + ants * row_bytes;
        g_spur_scan.lead0 = lead[0];
        g_spur_scan.lead1 = lead[1];
        g_spur_scan.due   = 1u;
    } else if (m != 4u) {
        g_spur_scan.due       = 0u;
        g_ctrl.out_spur       = 0u;
        g_ctrl.out_sym0_eo_q8 = 0u;
        g_ctrl.out_bad_tones  = 0u;
    }

    /* Burst-copy finished W_BUF sequentially to SHARERAM (32B STMIA bursts + DSB). */
    publish_wbuf(w_addr, ants, tones, FPVOS_BURST_ON(m));
    const uint32_t cyc = (uint32_t)(cm7_cycles() - t0);

    g_ctrl.out_signs       = hout.signs;
    g_ctrl.out_slope[0]    = hout.slope[0];
    g_ctrl.out_slope[1]    = hout.slope[1];
    g_ctrl.out_power_sum   = hout.power_sum;
    g_ctrl.out_along       = hout.along;
    g_ctrl.out_all         = hout.all;
    g_ctrl.out_rate        = hout.rate;
    g_ctrl.out_less        = hout.less;
    g_ctrl.out_shift       = hout.shift;
    g_ctrl.out_due         = hout.due;
    g_ctrl.out_irc_active  = hout.irc_active;
    g_ctrl.out_sfo_q32     = g_mrc.sfo_q32;
    for (uint32_t a = 0u; a < 4u; a++) g_ctrl.out_share_q8[a] = hout.share_q8[a];

    g_ctrl.w_gen           = g_ctrl.w_gen + 1u;
    g_ctrl.header_cnt      = g_ctrl.header_cnt + 1u;
    g_ctrl.last_header_cyc = cyc;
    if (cyc > g_ctrl.max_header_cyc) g_ctrl.max_header_cyc = cyc;
    if (hout.irc_active) g_ctrl.irc_used_cnt = g_ctrl.irc_used_cnt + 1u;
}

static void handle_iq_pack(void)
{
    const uint32_t t0 = cm7_cycles();
    const uint32_t src = g_ctrl.req_iq_src;
    const uint32_t ring_words = g_ctrl.req_iq_ring_words;
    const uint32_t scan_start = g_ctrl.req_iq_scan_start;
    const uint32_t scan_count = g_ctrl.req_iq_scan_count ? g_ctrl.req_iq_scan_count : g_ctrl.req_iq_count;
    const uint32_t start = g_ctrl.req_iq_start;
    const uint32_t count = g_ctrl.req_iq_count;
    const uint32_t dst = g_ctrl.req_iq_dst;
    uint32_t sh = 0u, pk = 0u;
    if (ring_words && count && src && dst) {
        fpvos_iq_pack_iq88_ring_ex(
            S2_PHYS_PTR(const uint32_t, src),
            ring_words, scan_start, scan_count, start, count,
            S2_PHYS_PTR(uint8_t, dst),
            &sh, &pk);
    }
    cm7_dsb();
    g_ctrl.out_iq_shift = sh;
    g_ctrl.out_iq_peak  = pk;
    g_ctrl.out_iq_cyc   = (uint32_t)(cm7_cycles() - t0);
}

static void cp_clk_init_624(void)
{
    /* Match stock cp_bllk SystemInit (0x399c -> 0xb8cc(1)): 1248 MHz / 2 = 624 MHz.
     * PMU 0x40004114 uses hi16 write-enable masks (0x00f0 selects CP divider [7:4] only),
     * leaving AP, L1C, and DSP dividers untouched. Re-lock PMU afterwards. */
    S2_REG32((uint32_t)TG_S2DSP_PMU_BASE + 0x008u) = 0x00736867u;
    S2_REG32((uint32_t)TG_S2DSP_PMU_BASE + 0x114u) = 0x00f00010u;
    S2_REG32((uint32_t)TG_S2DSP_PMU_BASE + 0x008u) = 0u;
    cm7_dsb();
    cm7_isb();
}

#ifdef FPVOS_HOST_SIM
static uint32_t g_cp_sim_seen_seq;
static uint32_t g_cp_sim_spin;

void s2_cp_sim_init(void)
{
    s2_cp_mpu_init_fpvos((uint32_t)TG_S2DSP_CP_MRC_SHM_BASE);
    cp_clk_init_624();
    cm7_dwt_init();

    volatile uint8_t *p = (volatile uint8_t *)&g_ctrl;
    for (size_t i = 0u; i < sizeof(g_ctrl); i++) p[i] = 0u;
    g_hop_rest.due = 0u;
    g_spur_scan.due = 0u;
    g_cp_sim_seen_seq = 0u;
    g_cp_sim_spin = 0u;

    /* Pre-initialize 20/40 MHz tables so first burst has zero table-build latency. */
    fpvos_cp_mrc_init_wide(&g_mrc, 4u, 0u);

    g_ctrl.version = FPVOS_CP_MRC_VERSION;
    g_ctrl.ready   = 1u;
    cm7_dsb();
    g_ctrl.magic   = FPVOS_CP_MRC_MAGIC;
    cm7_dsb();
}

void s2_cp_sim_step(void)
{
    const uint32_t req = g_ctrl.req_seq;
    if (req != g_cp_sim_seen_seq) {
        const uint32_t flags = g_ctrl.req_flags;
        if (flags & FPVOS_CP_REQ_RESET)        handle_reset();
        else if (flags & FPVOS_CP_REQ_HEADER)  handle_header(flags);
        else if (flags & FPVOS_CP_REQ_IQ_PACK) handle_iq_pack();
        g_cp_sim_seen_seq = req;
        cm7_dsb();
        g_ctrl.ack_seq = g_cp_sim_seen_seq;
        cm7_dsb();
        hop_rest(g_cp_sim_seen_seq);
        spur_scan_after_header();
    }
    if ((++g_cp_sim_spin & 0x3fffu) == 0u) {
        g_ctrl.heartbeat = g_ctrl.heartbeat + 1u;
    }
}
#else
int main(void)
{
    s2_cp_mpu_init_fpvos((uint32_t)TG_S2DSP_CP_MRC_SHM_BASE);
    cp_clk_init_624();
    cm7_dwt_init();

    volatile uint8_t *p = (volatile uint8_t *)&g_ctrl;
    for (size_t i = 0u; i < sizeof(g_ctrl); i++) p[i] = 0u;

    /* Pre-initialize 20/40 MHz tables so first burst has zero table-build latency. */
    fpvos_cp_mrc_init_wide(&g_mrc, 4u, 0u);

    g_ctrl.version = FPVOS_CP_MRC_VERSION;
    g_ctrl.ready   = 1u;
    cm7_dsb();
    g_ctrl.magic   = FPVOS_CP_MRC_MAGIC;
    cm7_dsb();

    uint32_t seen_seq = 0u;
    uint32_t spin = 0u;
    for (;;) {
        const uint32_t req = g_ctrl.req_seq;
        if (req != seen_seq) {
            const uint32_t flags = g_ctrl.req_flags;
            if (flags & FPVOS_CP_REQ_RESET)        handle_reset();
            else if (flags & FPVOS_CP_REQ_HEADER)  handle_header(flags);
            else if (flags & FPVOS_CP_REQ_IQ_PACK) handle_iq_pack();
            seen_seq = req;
            cm7_dsb();
            g_ctrl.ack_seq = seen_seq;
            cm7_dsb();
            hop_rest(seen_seq);
            spur_scan_after_header();
        }
        if ((++spin & 0x3fffu) == 0u) {
            g_ctrl.heartbeat = g_ctrl.heartbeat + 1u;
        }
    }
}
#endif
