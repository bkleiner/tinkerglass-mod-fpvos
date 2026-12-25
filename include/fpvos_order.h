/*
 * fpvos_order.h — the air unit's packets in their order, with room for those it sends again.
 *
 * It sends one again, unchanged and under the same number, when it misses our answer; fpvos_again.h has it do so for a burst that could not
 * be read. The good copy comes a burst or two later, behind newer ones. So after a damaged or lost block what follows waits for it, up to
 * FPVOS_ORDER_WAIT blocks (14 ms at 20 MHz). Nothing waits otherwise: the air unit skips numbers now and then without anything missing.
 *
 * Pure logic with no I/O, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_ORDER_H
#define FPVOS_ORDER_H

#include <stdint.h>
#include <string.h>

#define FPVOS_ORDER_WAIT    5u      /* blocks, two in a burst: its burst's other one, and the next two bursts */
#define FPVOS_ORDER_HELD    16u
#define FPVOS_ORDER_BYTES   9216u   /* the largest block, MCS 10 at 20 and 40 MHz */
#define FPVOS_ORDER_BACK    31      /* a number further back than this: the air unit has started anew */

typedef struct {
    uint8_t  seq, whole;
    uint32_t until;                 /* it is not kept for longer than this */
    uint32_t len;
    uint8_t  data[FPVOS_ORDER_BYTES];
} fpvos_order_packet;

/* What the log tells of damaged blocks and copies: did a copy come, how much later, and was it of the damaged one? */
#define FPVOS_ORDER_NOTES   32u
enum { FPVOS_ORDER_HURT = 1, FPVOS_ORDER_LOST, FPVOS_ORDER_COPY, FPVOS_ORDER_COPY_HURT };
typedef struct {
    uint32_t now;                   /* the block */
    uint8_t  what, half, seq;       /* no number if lost */
    uint8_t  was_hurt;              /* a copy: of one that had come damaged */
    uint32_t after;                 /* a copy: so many blocks after the first one */
} fpvos_order_note;

typedef struct {
    int      have;
    uint8_t  out;                   /* the last number handed out */
    uint32_t seen;                  /* bit i: number out - i was */
    uint32_t now;                   /* blocks so far */
    uint32_t lost, until;           /* blocks lost without their number, still waited for until then */
    uint32_t n;
    uint8_t  at[FPVOS_ORDER_HELD];  /* those held, by number; behind them the free places */
    fpvos_order_packet held[FPVOS_ORDER_HELD];
    uint64_t missing, late, again, mended; /* numbers skipped; came after a newer one was out; came again for nothing; a copy that was needed */
    uint8_t  half;                  /* of the burst, of the block that is put next: for the notes only */
    uint32_t first[256];            /* by number: the block it first came with, + 1 */
    uint8_t  hurt[256];             /* it has only come damaged so far */
    uint32_t notes;                 /* so many ever; the last ones are in note[] */
    fpvos_order_note note[FPVOS_ORDER_NOTES];
} fpvos_order;

static inline void fpvos_order_init(fpvos_order *o) {
    memset(o, 0, sizeof *o);
    for (uint32_t i = 0u; i < FPVOS_ORDER_HELD; i++) o->at[i] = (uint8_t)i;
}

static inline int fpvos_order_waits(uint32_t now, uint32_t until) { return (int32_t)(until - now) > 0; }

/* Before each block, right or not */
static inline void fpvos_order_block(fpvos_order *o) { o->now++; }

static inline void fpvos_order_say(fpvos_order *o, uint8_t what, uint8_t seq, uint8_t was_hurt, uint32_t after) {
    o->note[o->notes++ % FPVOS_ORDER_NOTES] = (fpvos_order_note){ o->now, what, o->half, seq, was_hurt, after };
}

/* It was so bad that not even its number is known */
static inline void fpvos_order_lost(fpvos_order *o) {
    fpvos_order_say(o, FPVOS_ORDER_LOST, 0u, 0u, 0u);
    if (!fpvos_order_waits(o->now, o->until)) o->lost = 0u;
    o->lost++;
    o->until = o->now + FPVOS_ORDER_WAIT;
}

/* A packet, `whole` or with a good header only. Take out what is ready (fpvos_order_next()) after each. */
static inline void fpvos_order_put(fpvos_order *o, uint8_t seq, int whole, const uint8_t *data, uint32_t len) {
    if (len > FPVOS_ORDER_BYTES || o->n >= FPVOS_ORDER_HELD) return;
    const uint32_t after = o->now + 1u - o->first[seq];
    if (o->first[seq] && after < 128u) { /* else the number is a new one's, the count has gone round */
        fpvos_order_say(o, whole ? FPVOS_ORDER_COPY : FPVOS_ORDER_COPY_HURT, seq, o->hurt[seq], after);
        if (whole) o->hurt[seq] = 0u;
    } else {
        o->first[seq] = o->now + 1u;
        o->hurt[seq] = !whole;
        if (!whole) fpvos_order_say(o, FPVOS_ORDER_HURT, seq, 0u, 0u);
    }
    int ahead = (int8_t)(uint8_t)(seq - o->out);
    if (!o->have || ahead < -FPVOS_ORDER_BACK) {
        o->have = 1;
        o->out = (uint8_t)(seq - 1u);
        o->seen = o->n = o->lost = 0u;
        ahead = 1;
    }
    if (ahead <= 0) {
        const uint32_t bit = 1u << -ahead;
        if (o->seen & bit) o->again++;
        else o->late++;
        o->seen |= bit;
        return;
    }
    uint32_t i = 0u;
    while (i < o->n && (int8_t)(uint8_t)(seq - o->held[o->at[i]].seq) > 0) i++;
    fpvos_order_packet *p;
    if (i < o->n && o->held[o->at[i]].seq == seq) {
        p = &o->held[o->at[i]];
        if (p->whole || !whole) {
            o->again++;
            return;
        }
        o->mended++;
    } else {
        if (i < o->n && o->lost) o->mended++, o->lost--;
        const uint8_t place = o->at[o->n];
        for (uint32_t k = o->n++; k > i; k--) o->at[k] = o->at[k - 1u];
        o->at[i] = place;
        p = &o->held[place];
        p->seq = seq;
        p->until = i + 1u < o->n ? o->held[o->at[i + 1u]].until : o->now + FPVOS_ORDER_WAIT; /* those behind it wait no longer for it */
    }
    p->whole = whole != 0;
    p->len = len;
    if (len) memcpy(p->data, data, len);
}

/* The next one in order, or NULL: none, or it is worth waiting. Good until the next fpvos_order_put(). */
static inline const fpvos_order_packet *fpvos_order_next(fpvos_order *o) {
    if (!o->n) return NULL;
    const uint8_t place = o->at[0];
    const fpvos_order_packet *p = &o->held[place];
    const uint32_t ahead = (uint8_t)(p->seq - o->out);
    if (o->n < FPVOS_ORDER_HELD && fpvos_order_waits(o->now, p->until) &&
        (!p->whole || (ahead > 1u && o->lost && fpvos_order_waits(o->now, o->until)))) return NULL;
    o->missing += ahead - 1u;
    o->seen = (ahead < 32u ? o->seen << ahead : 0u) | 1u;
    o->out = p->seq;
    o->n--;
    for (uint32_t i = 0u; i < o->n; i++) o->at[i] = o->at[i + 1u];
    o->at[o->n] = place;
    return p;
}

#endif /* FPVOS_ORDER_H */
