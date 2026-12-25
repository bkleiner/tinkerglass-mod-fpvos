/*
 * fpvos_lost.h — which of the air unit's packets came whole, which are worth asking for again, and which are lost for good.
 *
 * The modem's part of fpvos_order.h, on a wide link: it reads no more of a block than its packet's header, the host puts the packets
 * in their order. A damaged block is asked for again (fpvos_again.h) unless its number has come whole already, or the copy could no
 * longer arrive within the time the host waits for it. What it gives up is counted for the log and no more: a block whose number was
 * never read is taken for gone more often than it is.
 *
 * Pure logic with no I/O, for the bridge and the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_LOST_H
#define FPVOS_LOST_H

#include <stdint.h>

#define FPVOS_LOST_WAIT     5u      /* blocks, as FPVOS_ORDER_WAIT: for so long the host waits for a copy */
#define FPVOS_LOST_SOON     2u      /* a copy asked for now takes at least this many: it is in the next burst */
#define FPVOS_LOST_HELD     8u
#define FPVOS_LOST_RECENT   128u    /* blocks: after that a number is a new packet's */
#define FPVOS_LOST_BACK     31      /* a number further back than this: the air unit has started anew */

#define FPVOS_LOST_AGAIN    1u      /* worth asking for again */
#define FPVOS_LOST_GONE     2u      /* one was given up with this block */

typedef struct {
    uint32_t now;                   /* blocks so far */
    uint32_t whole[256];            /* by number: the block it came whole with, 0: never */
    uint32_t n, until[FPVOS_LOST_HELD]; /* those that have come damaged only, and until when a copy is of use */
    uint8_t  seq[FPVOS_LOST_HELD];
    uint32_t lost, lost_until, holes; /* blocks whose number could not be read; numbers left out since */
    uint32_t have;
    uint8_t  top;                   /* the newest number */
    uint32_t mended, gone, spared;  /* a copy that was needed came; given up; damaged, but not asked for again */
} fpvos_lost;

static inline void fpvos_lost_init(fpvos_lost *l) {
    for (uint32_t i = 0u; i < 256u; i++) l->whole[i] = 0u;
    l->now = l->n = l->lost = l->lost_until = l->holes = l->have = l->mended = l->gone = l->spared = 0u;
    l->top = 0u;
}

static inline int fpvos_lost_waits(uint32_t now, uint32_t until) { return (int32_t)(until - now) > 0; }
static inline int fpvos_lost_recent(const fpvos_lost *l, uint8_t seq) { return l->whole[seq] && l->now - l->whole[seq] < FPVOS_LOST_RECENT; }

/* A block of a burst, in the order they come. `known`: its packet's header could be read, and `seq` is its number; `whole`: all of it
 * is right. Returns FPVOS_LOST_AGAIN, FPVOS_LOST_GONE. */
static inline uint32_t fpvos_lost_block(fpvos_lost *l, int known, uint8_t seq, int whole) {
    uint32_t r = 0u;
    l->now++;
    if (!known) {
        if (!l->lost) l->holes = 0u;
        l->lost++;
        l->lost_until = l->now + FPVOS_LOST_WAIT;
        r |= FPVOS_LOST_AGAIN;
    } else if (fpvos_lost_recent(l, seq)) {
        if (!whole) l->spared++;    /* the host has it */
    } else {
        const int ahead = (int8_t)(uint8_t)(seq - l->top);
        if (!l->have || ahead < -FPVOS_LOST_BACK) {
            l->have = 1u;
            l->top = seq;
            l->n = l->lost = l->holes = 0u;
        } else if (ahead > 0) {
            if (l->lost) l->holes += (uint32_t)ahead - 1u;
            l->top = seq;
        } else if (l->holes) {      /* one of those whose number was not known */
            l->holes--;
            if (l->lost) l->lost--;
            if (whole) l->mended++;
        }
        uint32_t i = 0u;
        while (i < l->n && l->seq[i] != seq) i++;
        if (whole) {
            l->whole[seq] = l->now;
            if (i < l->n) {
                l->mended++;
                l->n--;
                l->seq[i] = l->seq[l->n];
                l->until[i] = l->until[l->n];
            }
        } else if (i < l->n) {
            if (fpvos_lost_waits(l->now + FPVOS_LOST_SOON - 1u, l->until[i])) r |= FPVOS_LOST_AGAIN;
        } else {
            if (l->n < FPVOS_LOST_HELD) {
                l->seq[l->n] = seq;
                l->until[l->n++] = l->now + FPVOS_LOST_WAIT;
            }
            r |= FPVOS_LOST_AGAIN;
        }
    }
    for (uint32_t i = 0u; i < l->n;) {
        if (fpvos_lost_waits(l->now, l->until[i])) {
            i++;
            continue;
        }
        l->gone++;
        r |= FPVOS_LOST_GONE;
        l->n--;
        l->seq[i] = l->seq[l->n];
        l->until[i] = l->until[l->n];
    }
    if (l->lost && !fpvos_lost_waits(l->now, l->lost_until)) {
        if (l->holes) { /* (the same number in the next burst: it was a copy already, nothing is missing) */
            l->gone += l->holes < l->lost ? l->holes : l->lost;
            r |= FPVOS_LOST_GONE;
        }
        l->lost = l->holes = 0u;
    }
    return r;
}

/* The header of the packet in half a burst of a wide link, from the words as the DSP's program leaves them (ar8030_words_bits()):
 * 16 vectors' signs in one, a row of them each, the two words of a pair in turn. `vecs`: FPVOS_BURST_VECS(), by the code: 5 = rate 1/2, 6 = 2/3, 7 = 3/4.
 * Returns 0: none that can be read; 1: a packet with contents, and its number; 2: one without. */
#define FPVOS_LOST_HEAD     (5u + 8u + 4u * 16u)    /* bytes: the part's, the packet's, its 16 contents at most */
static inline uint32_t fpvos_lost_number(const volatile uint16_t *packed, uint32_t vecs, uint8_t *seq) {
    const uint32_t from = vecs == 7u ? 108u : vecs == 6u ? 96u : 72u, to = vecs;
    uint8_t s[15], raw[FPVOS_LOST_HEAD];
    static const uint8_t k_start[15] = { 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 1 }; /* ar8030_data_scrambler() */
    for (uint32_t i = 0u; i < 15u; i++) s[i] = k_start[i];
    uint32_t need = 5u + 8u, row = 0u, turn = 0u, bit = 16u - (from + to - 1u) / to, at = 0u; /* (no division for every bit: the bridge has little time) */
    for (uint32_t b = 0u; b < need; b++) {
        uint32_t v = 0u;
        for (uint32_t k = 0u; k < 8u; k++) {
            const uint32_t i = (8u * b + k) & 15u, next = at == 14u ? 0u : at + 1u;
            if (!i && (b || k)) { /* the next 16 bits: the next row, and after the last one the next bit of the first */
                if (++row == to) row = 0u, turn++;
                bit = 16u - (from - row + to - 1u) / to + turn;
            }
            const uint32_t x = s[at];
            s[at] = (uint8_t)(x ^ s[next]); /* the scrambler's bit 15 further on */
            at = next;
            v = v << 1 | ((packed[row * 32u + 2u * i] >> bit & 1u) ^ x);
        }
        raw[b] = (uint8_t)v;
        if (b == 5u + 7u) {
            if (raw[5] != 0x58u || raw[6] != 0u || v > 16u) return 0u;
            need += 4u * v;
        }
    }
    const uint8_t *m = raw + 5u;
    uint32_t crc = 0u;
    for (uint32_t i = 0u; i < 8u + 4u * m[7]; i++) {
        crc ^= (uint32_t)(i == 2u || i == 3u ? 0u : m[i]) << 8;
        for (uint32_t k = 0u; k < 8u; k++) crc = crc & 0x8000u ? (crc << 1 ^ 0x1021u) & 0xffffu : crc << 1 & 0xffffu;
    }
    if (crc != ((uint32_t)m[2] | (uint32_t)m[3] << 8)) return 0u;
    *seq = m[4];
    return m[7] ? 1u : 2u;
}

#endif /* FPVOS_LOST_H */
