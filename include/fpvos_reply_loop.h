/*
 * fpvos_reply_loop.h — the replies' loop on the modem (AP bridge): which message goes out next, and its packet number.
 *
 * The host says what to send only when that changes. All of a reply's coding is linear, so another packet number turns over the
 * same bits whatever the message: the host sends these patterns once, and nothing has to be encoded here. There are two sets of 8,
 * because a packet with a command has a longer header, and that has a checksum of its own.
 *
 * Pure logic with no I/O, shared with the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_REPLY_LOOP_H
#define FPVOS_REPLY_LOOP_H

#include <stdint.h>

#include "fpvos_reply_layout.h"

#define FPVOS_LOOP_WORDS    (FPVOS_SLOT_MSG_WORDS * FPVOS_SLOT_SYMBOLS)
#define FPVOS_LOOP_QUEUE    4u
/* Kinds of orders: 0..7 what a set bit of the packet number turns over, 8..15 the same in a packet with a command */
#define FPVOS_SAY_BITS      16u
#define FPVOS_SAY_ALWAYS    16u     /* the message when there is nothing else */
#define FPVOS_SAY_ODD       17u     /* ... for odd packet numbers, until the next FPVOS_SAY_ALWAYS */
#define FPVOS_SAY_TIMES     18u     /* this one `count` times, after those that wait already */
#define FPVOS_SAY_COMMAND   19u     /* the same with a command in it */
#define FPVOS_SAY_STOP      20u     /* no more replies, forget those that wait. No message */
#define FPVOS_SAY_GO        21u     /* `count` = the first packet number. No message */
/* An order's head: a0 below, a1 = bytes of message */
#define FPVOS_SAY_HEAD(kind, count, no) ((kind) | (uint32_t)(count) << 8 | (uint32_t)(no) << 16)
/* Behind the message, fpvos_loop_check(). One that arrives damaged and is taken would stay in use. */
#define FPVOS_SAY_BYTES     (4u * (FPVOS_LOOP_WORDS + 1u))
/* What the bridge reports: the last order taken, the next packet number */
#define FPVOS_SAY_REPORT(no, packet)    ((no) | (uint32_t)(packet) << 16)

typedef struct {
    uint32_t on, packet, last;      /* last: number of the last order taken, 0 after a reset */
    uint32_t head, tail, left[FPVOS_LOOP_QUEUE], set[FPVOS_LOOP_QUEUE];
    uint32_t in[FPVOS_LOOP_WORDS + 1u]; /* the order that is arriving */
    uint32_t bad;                   /* how many were damaged */
    uint32_t bit[FPVOS_SAY_BITS][FPVOS_LOOP_WORDS], always[2][FPVOS_LOOP_WORDS], queue[FPVOS_LOOP_QUEUE][FPVOS_LOOP_WORDS];
} fpvos_reply_loop;

static inline void fpvos_loop_reset(fpvos_reply_loop *l) {
    l->on = l->packet = l->last = l->head = l->tail = l->bad = 0u;
}

static inline void fpvos_loop_copy(uint32_t *to, const uint32_t *from) {
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) to[i] = from[i];
}

static inline uint32_t fpvos_loop_check(uint32_t head, const uint32_t *msg) {
    uint32_t v = head;
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) v = (v << 5 | v >> 27) + (msg[i] ^ 0x9e3779b9u);
    return v;
}

/* An order has arrived, its message in `in`. They come one after the other; one that is not taken is not reported, and the
 * host sends it again. Returns 1 if taken. */
static inline uint32_t fpvos_loop_order(fpvos_reply_loop *l, uint32_t head) {
    const uint32_t kind = head & 0xffu, count = head >> 8 & 0xffu, no = head >> 16;
    if (no != ((l->last + 1u) & 0xffffu)) return 0u;
    if (kind < FPVOS_SAY_STOP && l->in[FPVOS_LOOP_WORDS] != fpvos_loop_check(head, l->in)) {
        l->bad++;
        return 0u;
    }
    if (kind < FPVOS_SAY_BITS) {
        fpvos_loop_copy(l->bit[kind], l->in);
    } else if (kind == FPVOS_SAY_ALWAYS || kind == FPVOS_SAY_ODD) {
        if (kind == FPVOS_SAY_ALWAYS) fpvos_loop_copy(l->always[0], l->in);
        fpvos_loop_copy(l->always[1], l->in);
    } else if (kind == FPVOS_SAY_TIMES || kind == FPVOS_SAY_COMMAND) {
        if (l->head - l->tail >= FPVOS_LOOP_QUEUE) return 0u;
        const uint32_t k = l->head % FPVOS_LOOP_QUEUE;
        fpvos_loop_copy(l->queue[k], l->in);
        l->left[k] = count;
        l->set[k] = kind == FPVOS_SAY_COMMAND ? 8u : 0u;
        if (count) l->head++;
    } else if (kind == FPVOS_SAY_STOP) {
        l->on = 0u;
        l->tail = l->head;
    } else if (kind == FPVOS_SAY_GO) {
        l->packet = count;
        l->on = 1u;
    }
    l->last = no;
    return 1u;
}

/* The next reply's message */
static inline void fpvos_loop_next(fpvos_reply_loop *l, volatile uint32_t *msg) {
    const uint32_t n = l->packet, k = l->tail % FPVOS_LOOP_QUEUE, some = l->head != l->tail;
    const uint32_t *from = some ? l->queue[k] : l->always[n & 1u];
    const uint32_t set = some ? l->set[k] : 0u;
    l->packet = (n + 1u) & 0xffu;
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) {
        uint32_t v = from[i];
        if (i % FPVOS_SLOT_MSG_WORDS >= 2u)     /* the first two are values, not bits */
            for (uint32_t b = 0u; b < 8u; b++) if (n >> b & 1u) v ^= l->bit[set + b][i];
        msg[i] = v;
    }
    if (some && --l->left[k] == 0u) l->tail++;
}

#endif /* FPVOS_REPLY_LOOP_H */
