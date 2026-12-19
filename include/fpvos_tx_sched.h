/*
 * fpvos_tx_sched.h — L1C autonomous one-reply-per-TDD-cycle uplink scheduler: shared
 * SHARERAM layout + freestanding timing math (used by dsp/m7/l1c_bridge.c, the AP bridge,
 * service/s2_loader.c and a host unit test). No libc, no 64-bit division.
 *
 * Timing model (mirrors include/ar8030_tx.h, agent-B contract):
 *   on_air = sf_base(fire subframe) + latency + wait + AR8030_S2_PRE_SLOT_ADVANCE
 * The host folds latency + PRE_SLOT_ADVANCE into `lat_total`, and gives the on-air start of
 * the TX window of one cycle (`anchor_tx`, linear ticks) plus the cycle period (Q8 ticks).
 * Linear tick = sf * 122880 + tick, modulo FPVOS_SCHED_WRAP (1024 subframes).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_TX_SCHED_H
#define FPVOS_TX_SCHED_H

#include <stdint.h>

#define FPVOS_SCHED_BASE        0x733f8500u /* after TXDFE desc @ 0x733f8400..0x733f848f */
#define FPVOS_SCHED_MAGIC       0x31535854u /* 'TXS1' */
#define FPVOS_SCHED_TICKS_SF    122880u
#define FPVOS_SCHED_WRAP        (1024u * 122880u) /* 125,829,120 */
#define FPVOS_SCHED_WAIT_MIN    2u
#define FPVOS_SCHED_WAIT_MAX    (2u * 0xffffu)
#define FPVOS_SCHED_WAIT_IDX    2u          /* RFC desc_words[2..3] = WAIT words */
#define FPVOS_SCHED_HB_MAX      200u        /* RFC calls (~ms) without host heartbeat -> disable */

#define FPVOS_SCHED_F_LIVE      0x1u        /* submit TXDFE0 + AFE_TX0 (else: program-only DRYRUN) */
#define FPVOS_SCHED_F_WAIT      0x2u        /* patch desc_words[2..3] with the computed wait */

#define FPVOS_SLOT_FREE         0u
#define FPVOS_SLOT_READY        1u
#define FPVOS_SLOT_PLAYING      2u

#define FPVOS_SCHED_FIRE        0
#define FPVOS_SCHED_NOT_YET     1
#define FPVOS_SCHED_MISSED      2

struct fpvos_sched_slot {
    volatile uint32_t state;  /* FPVOS_SLOT_* : host FREE->READY, L1C READY->PLAYING->FREE */
    volatile uint32_t seq;    /* reply sequence number this slot holds (fires when == consume_seq) */
    volatile uint32_t addr;   /* SHARERAM IQ address (informational; desc carries the DMA offset) */
    volatile uint32_t nsamp;  /* samples (multiple of 1024) */
};

struct fpvos_sched {
    /* host/AP -> L1C (+0x000) */
    volatile uint32_t enable;      /* +0x00 FPVOS_SCHED_MAGIC = run */
    volatile uint32_t flags;       /* +0x04 FPVOS_SCHED_F_* */
    volatile uint32_t anchor_gen;  /* +0x08 bump after writing anchor_tx/anchor_frac */
    volatile uint32_t anchor_tx;   /* +0x0c on-air TX window start of some cycle (linear ticks) */
    volatile uint32_t anchor_frac; /* +0x10 Q8 fraction of anchor_tx */
    volatile uint32_t period_q8;   /* +0x14 TDD cycle in Q8 ticks (5633.9 us = 177,227,162) */
    volatile uint32_t lat_total;   /* +0x18 RFC start latency + PRE_SLOT_ADVANCE (ticks) */
    volatile uint32_t burst_ticks; /* +0x1c TX burst length from TX-on (ticks), for AFE hold */
    volatile uint32_t heartbeat;   /* +0x20 incremented by AP on every host duplex/sched packet */
    volatile uint32_t rsv0[3];     /* +0x24 */
    struct fpvos_sched_slot slot[2];       /* +0x30..+0x4f */
    volatile uint32_t txdfe[2][36];        /* +0x50..+0x16f per-slot TXDFE0 CFG descriptor */
    /* L1C -> host (+0x170) */
    volatile uint32_t cur_gen;     /* +0x170 anchor_gen last adopted */
    volatile uint32_t next_tx;     /* +0x174 next cycle on-air start (linear ticks) */
    volatile uint32_t next_frac;   /* +0x178 */
    volatile uint32_t consume_seq; /* +0x17c next reply sequence to fire */
    volatile uint32_t fires;       /* +0x180 cycles a reply was spliced */
    volatile uint32_t misses;      /* +0x184 cycles skipped: slot for consume_seq not READY */
    volatile uint32_t late;        /* +0x188 cycles skipped: no idle RFC slot in reach */
    volatile uint32_t last_bb28;   /* +0x18c bb28 at last fire */
    volatile uint32_t last_wait;   /* +0x190 wait ticks at last fire */
    volatile uint32_t last_slot;   /* +0x194 slot index of last fire (PLAYING until AFE off) */
    volatile uint32_t hb_seen;     /* +0x198 heartbeat value last observed */
    volatile uint32_t hb_age;      /* +0x19c RFC calls since heartbeat changed */
    volatile uint32_t wd_trips;    /* +0x1a0 heartbeat watchdog disables */
    volatile uint32_t done;        /* +0x1a4 bursts completed (AFE powered down) */
};

#define FPVOS_SCHED_TLM_OFF     0x170u
#define FPVOS_SCHED_TLM_WORDS   14u
#define FPVOS_SCHED_SIZE        0x1a8u

/* bb28 [31:20] = sf (0..1023), [19:0] = tick (0..122879) -> linear tick. */
static inline uint32_t fpvos_sched_lin(uint32_t bb28) {
    return ((bb28 >> 20) & 0x3ffu) * FPVOS_SCHED_TICKS_SF + (bb28 & 0xfffffu);
}

static inline uint32_t fpvos_sched_bb28(uint32_t lin) {
    uint32_t sf = 0u;
    lin %= FPVOS_SCHED_WRAP;
    while (lin >= FPVOS_SCHED_TICKS_SF * 64u) { lin -= FPVOS_SCHED_TICKS_SF * 64u; sf += 64u; }
    while (lin >= FPVOS_SCHED_TICKS_SF) { lin -= FPVOS_SCHED_TICKS_SF; sf++; }
    return (sf << 20) | lin;
}

/* (a - b) modulo FPVOS_SCHED_WRAP, for a, b in [0, WRAP); any 32-bit b allowed if < 2*WRAP. */
static inline uint32_t fpvos_sched_sub(uint32_t a, uint32_t b) {
    while (b >= FPVOS_SCHED_WRAP) b -= FPVOS_SCHED_WRAP;
    return (a >= b) ? (a - b) : (a + FPVOS_SCHED_WRAP - b);
}

/* Wait (ticks) from the program start of a commit in subframe `sf` to the TX-on that puts
 * the window on air at `tx_lin`. Values above WRAP/2 mean "already passed". */
static inline uint32_t fpvos_sched_wait(uint32_t tx_lin, uint32_t sf, uint32_t lat_total) {
    uint32_t base = sf * FPVOS_SCHED_TICKS_SF + lat_total;
    return fpvos_sched_sub(tx_lin, base);
}

/* FIRE as soon as the wait fits the two WAIT words; NOT_YET while further ahead; MISSED once
 * the instant can no longer be reached. */
static inline int fpvos_sched_decide(uint32_t w) {
    if (w >= FPVOS_SCHED_WRAP / 2u || w < FPVOS_SCHED_WAIT_MIN) return FPVOS_SCHED_MISSED;
    if (w > FPVOS_SCHED_WAIT_MAX) return FPVOS_SCHED_NOT_YET;
    return FPVOS_SCHED_FIRE;
}

/* Two WAIT words, each 1..0xffff, summing to w (w in WAIT_MIN..WAIT_MAX). */
static inline void fpvos_sched_split(uint32_t w, uint32_t *w0, uint32_t *w1) {
    uint32_t a = (w > 0xffffu + 1u) ? 0xffffu : (w - 1u);
    *w0 = a;
    *w1 = w - a;
}

static inline void fpvos_sched_advance(uint32_t *tx, uint32_t *frac, uint32_t period_q8) {
    uint32_t f = *frac + (period_q8 & 0xffu);
    uint32_t t = *tx + (period_q8 >> 8) + (f >> 8);
    *frac = f & 0xffu;
    while (t >= FPVOS_SCHED_WRAP) t -= FPVOS_SCHED_WRAP;
    *tx = t;
}

/* AFE/TXDFE hold for txdfe_en (3 -> 2 -> 0 protocol generalised): the burst ends
 * lat_eff + w + burst_ticks after the commit's subframe base (where req actually starts near
 * the end of the commit subframe when lat_total is still uncalibrated < 1 sf). While
 * txdfe_en >= 3 AFE_TX stays powered and no new reply is spliced; stock RFC requests are always
 * chained untouched (a stub with the wrong number of 0x383c0028 RXDFE start strobes stops RX,
 * assert 0x250/0x69b). At txdfe_en == 2 AFE_TX powers down. */
static inline uint32_t fpvos_sched_hold(uint32_t lat_total, uint32_t w, uint32_t burst_ticks) {
    uint32_t lat_eff = (lat_total < FPVOS_SCHED_TICKS_SF)
                           ? (lat_total + FPVOS_SCHED_TICKS_SF)
                           : lat_total;
    uint32_t end = lat_eff + w + burst_ticks;
    uint32_t c = (end + FPVOS_SCHED_TICKS_SF - 1u) / FPVOS_SCHED_TICKS_SF;
    if (c < 2u) c = 2u;
    if (c > 6u) c = 6u;
    return c + 1u;
}

/* LIVE-program safety gate (AP CMD_SCHED_CTL): RFC FIFO words are either 16-bit RFIC SPI
 * words (reg<<8|val; 0x7c selects the bank) or 32-bit MIPI RFFE pairs (0x01U000RR followed by
 * an 8-bit value). Bank-5/6 SPI writes may only set 5G TX gain (0x25 / 0x2d) within the
 * min-power clamp 0x80..0x87, and the program must end with both 5G TX chains (bank 0 regs
 * 0x20/0x28) off. */
static inline int fpvos_sched_spi_safe(const uint32_t *spi, uint32_t n) {
    uint32_t bank = 0u, tx_on = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t w = spi[i];
        if (w > 0xffffu) {
            /* Only allow well-formed MIPI RFFE addr+data pairs: 0x01U000RR + 8-bit val. */
            if ((w & 0xff0fff00u) != 0x01000000u || i + 1u >= n || spi[i + 1u] > 0xffu) return 0;
            i++;
            continue;
        }
        uint32_t reg = w >> 8, val = w & 0xffu;
        if (w == 0x0780u) continue; /* SPI framing header */
        if (reg == 0x7cu) { bank = val; continue; }
        if (bank == 5u || bank == 6u) {
            if (!((bank == 5u && reg == 0x25u) || (bank == 6u && reg == 0x2du))) return 0;
            if (val < 0x80u || val > 0x87u) return 0;
        }
        if (bank == 0u && (reg == 0x25u || reg == 0x2du)) {
            if (val < 0x80u || val > 0x87u) return 0;
        }
        if (bank == 0u && (reg == 0x20u || reg == 0x28u)) {
            uint32_t bit = (reg == 0x20u) ? 1u : 2u;
            if (val) tx_on |= bit; else tx_on &= ~bit;
        }
    }
    return tx_on == 0u;
}

/* A slot's 36-word TXDFE0 descriptor must DMA exactly that slot: qword offset (words 33/34)
 * relative to 0x73100000, sample count (word 35 low 18 bits) and 1024-sample symbols
 * (word 1 bits 14..23). */
static inline int fpvos_sched_txdfe_ok(const uint32_t *d, uint32_t addr, uint32_t nsamp) {
    uint32_t q = (addr - 0x73100000u) >> 3;
    return d[33] == q && d[34] == q && (d[35] & 0x3ffffu) == nsamp &&
           ((d[1] >> 14) & 0x3ffu) == nsamp / 1024u;
}

#endif
