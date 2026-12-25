/*
 * fpvos_reply_loop.h — the replies' loop on the modem (AP bridge): which message goes out next, its packet number, and the rate it
 * asks the air unit for.
 *
 * The host says what to send only when that changes. All of a reply's coding is linear, so another packet number turns over the
 * same bits whatever the message: the host sends these patterns once, and nothing has to be encoded here. There are two sets of 8,
 * because a packet with a command has a longer header, and that has a checksum of its own.
 *
 * The rate is chosen here, by fpvos_rate.h, from what the DSP says of each half burst: the host only says who decides
 * (FPVOS_SAY_POLICY). A request is in the reply's header, so it is patterns again: one for each rate that turns a reply without a
 * request into one that asks for it, one that makes it name the rate we have (FPVOS_SAY_RATE). Every 50 ms fpvos_loop_policy()
 * looks at the blocks, and fpvos_loop_half() asks for the next lower rate as soon as the signal gets too weak for the one we have.
 *
 * So is the link's width, by fpvos_width.h: the host says how wide it may get (FPVOS_SAY_WIDTHS) and gives the four packets that ask
 * the air unit for a width (FPVOS_SAY_WIDTH). fpvos_loop_policy() says what the bridge has to change over to (`go`).
 *
 * Pure logic with no I/O, shared with the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_REPLY_LOOP_H
#define FPVOS_REPLY_LOOP_H

#include <stdint.h>

#include "fpvos_bins_sched.h"
#include "fpvos_burst.h"
#include "fpvos_lost.h"
#include "fpvos_rate.h"
#include "fpvos_reply_layout.h"
#include "fpvos_width.h"

#ifndef FPVOS_LOOP_FN
#define FPVOS_LOOP_FN       static inline /* (the bridge is short of room) */
#endif

#define FPVOS_LOOP_WORDS    (FPVOS_SLOT_MSG_WORDS * FPVOS_SLOT_SYMBOLS)
#define FPVOS_LOOP_QUEUE    4u
/* Kinds of orders: 0..7 what a set bit of the packet number turns over, 8..15 the same in a packet with a command */
#define FPVOS_SAY_BITS      16u
#define FPVOS_SAY_ALWAYS    16u     /* the message when there is nothing else */
#define FPVOS_SAY_RATE      17u     /* what turns a reply over for a rate: `count` = FPVOS_SAY_RATE_AT() */
#define FPVOS_SAY_TIMES     18u     /* this one `count` times, after those that wait already */
#define FPVOS_SAY_COMMAND   19u     /* the same with a command in it */
#define FPVOS_SAY_WIDTH     20u     /* a packet the bridge sends when it sees fit. One that asks the air unit for a width: `count` = 2
                                     * (5 MHz) .. 5 (40). FPVOS_SAY_KEY: one that asks for a keyframe. The air unit takes a command once by
                                     * its number, so that one is good for one request, and the host sends the next */
#define FPVOS_SAY_KEY       6u
#define FPVOS_SAY_STOP      21u     /* no more replies, forget those that wait. No message, as all from here on */
#define FPVOS_SAY_GO        22u     /* `count` = the first packet number */
#define FPVOS_SAY_POLICY    23u     /* `count` = FPVOS_POLICY(): who chooses the rate */
#define FPVOS_SAY_WIDTHS    24u     /* `count` = FPVOS_WIDTHS(): how wide the link may get */
/* The pattern for rate `rate`. `tell`: it names the rate, else it asks for it. `command`: for a packet with a command */
#define FPVOS_SAY_RATE_AT(rate, tell, command) ((rate) | (uint32_t)(tell) << 3 | (uint32_t)(command) << 4)
#define FPVOS_SAY_RATE_SETS 4u
/* `automatic`: up to rate `max`, else always that one. `linked`: the handshake is over. */
#define FPVOS_POLICY(on, automatic, max, linked) ((uint32_t)(on) | (uint32_t)(automatic) << 1 | (uint32_t)(max) << 2 | (uint32_t)(linked) << 5)
#define FPVOS_POLICY_WHO    0x1fu   /* on, automatic, max: another one begins anew */
/* `on`: up to `most` MHz, else 5 MHz and no other. `fixed`: that width and no other (bench) */
#define FPVOS_WIDTHS(on, most, fixed) ((uint32_t)(on) | ((most) == 40 ? 3u : (most) == 20 ? 2u : (most) == 10 ? 1u : 0u) << 1 | (uint32_t)(fixed) << 3)
#define FPVOS_WIDTH_TIMES   8u      /* replies a request for a width goes into: one can get lost */
#define FPVOS_KEY_TIMES     8u      /* and one for a keyframe, as FPVOS_LINK_REPEAT */
/* fpvos_loop_policy()'s `state` */
#define FPVOS_LOOP_SURE     1u      /* the bursts at this width are followed and answered */
#define FPVOS_LOOP_SEEKS    2u      /* the bridge finds the air unit by itself: without that there is no way back from a wide link */
/* An order's head: a0 below, a1 = bytes of message */
#define FPVOS_SAY_HEAD(kind, count, no) ((kind) | (uint32_t)(count) << 8 | (uint32_t)(no) << 16)
/* Behind the message, fpvos_loop_check(). One that arrives damaged and is taken would stay in use. */
#define FPVOS_SAY_BYTES     (4u * (FPVOS_LOOP_WORDS + 1u))
/* What the bridge reports: the last order taken, the next packet number, how often it asked for the lower rate (8 bits) */
#define FPVOS_SAY_REPORT(no, packet, falls) ((no) | (uint32_t)(packet) << 16 | (uint32_t)(falls) << 24)
/* And of the rate: the one wanted and the one that comes (each + 1, 0: not known), its requests so far (16 bits), the policy it has */
#define FPVOS_RATE_REPORT(target, received, requests, policy) \
    ((uint32_t)((target) + 1) | (uint32_t)((received) + 1) << 4 | ((uint32_t)(requests) & 0xffffu) << 8 | (uint32_t)(policy) << 24)
/* And of the width: the MHz wanted (0: nobody has said how wide), the ones before, whether it is still to come, the rate to begin
 * with there (MCS + 2, 0: none), how often another one was wanted (8 bits) */
#define FPVOS_KEYS_REPORT(keys, mended, gone, spared) \
    (((uint32_t)(keys) & 0xffu) | ((uint32_t)(mended) & 0xffu) << 8 | ((uint32_t)(gone) & 0xffu) << 16 | ((uint32_t)(spared) & 0xffu) << 24)
#define FPVOS_WIDTH_REPORT(want, from, waits, mcs, moves) \
    ((uint32_t)(want) | (uint32_t)(from) << 8 | (uint32_t)(waits) << 16 | (uint32_t)((mcs) < -1 ? 0 : (mcs) + 2) << 17 | (uint32_t)(moves) << 24)

/* Too weak: the average of about 8 half bursts. Measured with noise added to recordings: at MCS 3, 6 and 8 alike the first half
 * burst fails where a pair of code words takes a bit more than 3 passes, 0.5 to 1 dB below the limit. A failed one counts
 * as much as it takes for three in a row to be enough, but not for the two of a single burst. */
#define FPVOS_FALL_LIMIT    12u     /* quarters of a pass a pair */
#define FPVOS_FALL_LIMIT6   10u     /* at MCS 10, whose passes run out sooner: 1 dB before the first loss */
#define FPVOS_FALL_LIMIT6_20 7u     /* the same at 20 MHz. One burst lost is enough there, and half a one at 40: MCS 8 carries nearly as much */
#define FPVOS_FALL_LIMIT6_40 4u     /* and at 40, where there is time for little more */
#define FPVOS_FALL_FAILED   8u      /* a pair */
#define FPVOS_FALL_TIMES    3u      /* the request is this many replies long */
#define FPVOS_FALL_ONE      64u

typedef struct {
    uint32_t on, packet, last;      /* last: number of the last order taken, 0 after a reset */
    uint32_t head, tail, left[FPVOS_LOOP_QUEUE], set[FPVOS_LOOP_QUEUE];
    uint32_t in[FPVOS_LOOP_WORDS + 1u]; /* the order that is arriving */
    uint32_t bad;                   /* how many were damaged */
    uint32_t policy;                /* the last FPVOS_POLICY() */
    uint32_t ask_left;              /* replies that still ask for the rate */
    uint32_t watched, falls, level; /* the rate that is left when it gets too weak, as the DSP's 5 MHz program counts them, 0: none; times
                                     * it was; 8 averages, in 1/FPVOS_FALL_ONE */
    uint32_t have[FPVOS_SAY_RATE_SETS]; /* bit i: rate i's pattern has come */
    uint64_t now;                   /* us, as of fpvos_loop_policy() */
    uint32_t widths;                /* the last FPVOS_WIDTHS() */
    fpvos_width width;              /* steps = 0: nobody has said how wide */
    fpvos_width_owed owed;
    uint64_t width_asked;           /* the last request for the width that is to come */
    uint32_t width_code, width_left, have_width; /* the packet that asks, replies it still goes into; bit i: packet i + 2 has come */
    uint32_t key_left, key_owed, key_down, keys;  /* replies that still ask for a keyframe; one is to be asked for with the next packet
                                         * for it; the link is on its way to a narrower width; how many were */
    fpvos_lost lost;
    fpvos_gap gap;
    uint32_t go, go_new, moves;     /* FPVOS_BURST_ORDER for the bridge, and that it is another one; how often */
    uint64_t blocks[FPVOS_RATE_STATS], failed[FPVOS_RATE_STATS], passes; /* half bursts so far, as fpvos_rx_stats counts them */
    uint64_t blocks1, failed1, passes1; /* the first halves of 5 MHz bursts */
    fpvos_rate rate;
    uint32_t bit[FPVOS_SAY_BITS][FPVOS_LOOP_WORDS], always[FPVOS_LOOP_WORDS], queue[FPVOS_LOOP_QUEUE][FPVOS_LOOP_WORDS];
    uint32_t turn[FPVOS_SAY_RATE_SETS][FPVOS_RATES][FPVOS_LOOP_WORDS];
    uint32_t asks[5][FPVOS_LOOP_WORDS]; /* for 5, 10, 20, 40 MHz, for the next keyframe */
    uint32_t key_msg[FPVOS_LOOP_WORDS]; /* for the keyframe that is being asked for */
} fpvos_reply_loop;

/* Nobody chooses a rate until the next FPVOS_SAY_POLICY */
static inline void fpvos_loop_policy_off(fpvos_reply_loop *l) {
    l->policy = l->ask_left = l->watched = l->level = 0u;
    l->passes = l->blocks1 = l->failed1 = l->passes1 = 0u;
    for (uint32_t i = 0u; i < FPVOS_RATE_STATS; i++) l->blocks[i] = l->failed[i] = 0u;
    l->gap.n = l->gap.bad = 0u;
    l->gap.lost = 0u;
    fpvos_rate_init(&l->rate);
}

static inline void fpvos_loop_reset(fpvos_reply_loop *l) {
    l->on = l->packet = l->last = l->head = l->tail = l->bad = 0u; /* (falls goes on, and the patterns stay) */
    l->widths = l->width_left = l->go = l->go_new = 0u; /* the bridge is at 5 MHz again */
    l->width.steps = 0;
    l->owed.on = 0;
    l->key_left = l->key_owed = l->key_down = 0u;
    l->have_width &= 15u;           /* (a packet for a keyframe is the old link's) */
    fpvos_lost_init(&l->lost);
    fpvos_loop_policy_off(l);
}

static inline void fpvos_loop_copy(uint32_t *to, const uint32_t *from) {
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) to[i] = from[i];
}

static inline uint32_t fpvos_loop_check(uint32_t head, const uint32_t *msg) {
    uint32_t v = head;
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) v = (v << 5 | v >> 27) + (msg[i] ^ 0x9e3779b9u);
    return v;
}

static inline uint32_t fpvos_loop_linked(const fpvos_reply_loop *l) { return l->policy >> 5 & 1u; }
/* The width is changing: what fails now says nothing about the rate */
static inline uint32_t fpvos_loop_changes(const fpvos_reply_loop *l) { return l->width.steps && l->width.waits && fpvos_loop_linked(l); }

/* A keyframe in the next replies, or as soon as there is a packet that asks for one */
static inline void fpvos_loop_ask_key(fpvos_reply_loop *l) {
    if (!fpvos_loop_linked(l)) {
        l->key_owed = 0u;
    } else if (l->have_width >> (FPVOS_SAY_KEY - 2u) & 1u) {
        l->have_width &= ~(1u << (FPVOS_SAY_KEY - 2u));
        for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) l->key_msg[i] = l->asks[FPVOS_SAY_KEY - 2u][i];
        l->key_left = FPVOS_KEY_TIMES;
        l->key_owed = 0u;
        l->keys++;
    } else if (!l->key_left) {      /* (else it is being asked for) */
        l->key_owed = 1u;
    }
}

/* A block of a wide link's burst, as fpvos_lost_block() takes it. Returns nonzero if it is worth asking for again. No keyframe for one
 * that is given up: in the first session (2026-12-25) 45 were, and 3 pictures were damaged. The host sees which, and asks. */
static inline uint32_t fpvos_loop_block(fpvos_reply_loop *l, int known, uint8_t seq, int whole) {
    return fpvos_lost_block(&l->lost, known, seq, whole) & FPVOS_LOST_AGAIN;
}

/* An order has arrived, its message in `in`. They come one after the other; one that is not taken is not reported, and the
 * host sends it again. Returns 1 if taken. */
FPVOS_LOOP_FN uint32_t fpvos_loop_order(fpvos_reply_loop *l, uint32_t head) {
    const uint32_t kind = head & 0xffu, count = head >> 8 & 0xffu, no = head >> 16;
    if (no != ((l->last + 1u) & 0xffffu)) return 0u;
    if (kind < FPVOS_SAY_STOP && l->in[FPVOS_LOOP_WORDS] != fpvos_loop_check(head, l->in)) {
        l->bad++;
        return 0u;
    }
    if (kind < FPVOS_SAY_BITS) {
        fpvos_loop_copy(l->bit[kind], l->in);
    } else if (kind == FPVOS_SAY_ALWAYS) {
        fpvos_loop_copy(l->always, l->in);
    } else if (kind == FPVOS_SAY_RATE) {
        const uint32_t rate = count & 7u, set = count >> 3 & 3u;
        if (rate < FPVOS_RATES) {
            fpvos_loop_copy(l->turn[set][rate], l->in);
            l->have[set] |= 1u << rate;
        }
    } else if (kind == FPVOS_SAY_TIMES || kind == FPVOS_SAY_COMMAND) {
        if (l->head - l->tail >= FPVOS_LOOP_QUEUE) return 0u;
        const uint32_t k = l->head % FPVOS_LOOP_QUEUE;
        fpvos_loop_copy(l->queue[k], l->in);
        l->left[k] = count;
        l->set[k] = kind == FPVOS_SAY_COMMAND ? 8u : 0u;
        if (count) l->head++;
    } else if (kind == FPVOS_SAY_WIDTH) {
        if (count - 2u < 5u) {
            fpvos_loop_copy(l->asks[count - 2u], l->in);
            l->have_width |= 1u << (count - 2u);
            if (count == FPVOS_SAY_KEY && l->key_owed) fpvos_loop_ask_key(l);
        }
    } else if (kind == FPVOS_SAY_STOP) {
        l->on = l->ask_left = l->width_left = l->key_left = l->key_owed = 0u;
        l->tail = l->head;
        l->policy &= ~(1u << 5);        /* a login: the host says when it is over */
    } else if (kind == FPVOS_SAY_GO) {
        l->packet = count;
        l->on = 1u;
    } else if (kind == FPVOS_SAY_POLICY) {
        if ((count ^ l->policy) & FPVOS_POLICY_WHO) {
            fpvos_loop_policy_off(l);
            l->rate.on = (int)(count & 1u);
            l->rate.automatic = (int)(count >> 1 & 1u);
            l->rate.max = (int)(count >> 2 & 7u) < FPVOS_RATES ? (int)(count >> 2 & 7u) : FPVOS_RATES - 1;
        }
        l->policy = count;
    } else if (kind == FPVOS_SAY_WIDTHS) {
        if (!l->width.steps) fpvos_width_init(&l->width, 5, 0);
        l->width.fixed = (int)(count >> 3 & 1u);
        fpvos_width_most(&l->width, count & 1u ? 5 << (count >> 1 & 3u) : 5); /* (a narrower one is left at the next look) */
        l->widths = count;
    }
    l->last = no;
    return 1u;
}

/* The rate (an index) that is left for the next lower one as soon as it gets too weak; -1: none */
static inline int fpvos_loop_watch(const fpvos_reply_loop *l) {
    if (fpvos_loop_changes(l)) return -1;
    return fpvos_rate_watch(&l->rate, (int)fpvos_loop_linked(l));
}

/* A half burst at `rate`, as the DSP's 5 MHz program counts them: the passes of all its pairs, and whether one failed. The air unit changes
 * some 60 ms after a request; until then this one is made again and again. */
FPVOS_LOOP_FN void fpvos_loop_half(fpvos_reply_loop *l, uint32_t rate, uint32_t pairs, uint32_t cost, uint32_t failed) {
    l->blocks[rate - 1u]++;             /* (k_fpvos_rate[].stat is the DSP's number less one) */
    l->failed[rate - 1u] += failed != 0u;
    l->passes += cost;
    const int w = fpvos_loop_watch(l);
    const uint32_t watched = w < 0 ? 0u : (uint32_t)k_fpvos_rate[w].stat + 1u;
    if (watched != l->watched) {
        l->watched = watched;
        l->level = 0u;
    }
    if (!watched) return;
    /* A base rate, whole or not: it is down already. A faster one than we want: it is what the air unit still sends after our request,
     * and what fails of it says nothing about the one we asked for. */
    if (rate > FPVOS_WORDS_WIDE || rate > watched || (rate != watched && !failed)) {
        l->level = 0u;
        return;
    }
    if (failed) cost = FPVOS_FALL_FAILED * pairs;
    l->level += cost * FPVOS_FALL_ONE / pairs - l->level / 8u;
    const int mhz = l->width.steps ? l->width.at[l->width.step] : 5;
    const uint32_t most = k_fpvos_rate[w].mcs != 10 ? FPVOS_FALL_LIMIT : mhz == 40 ? FPVOS_FALL_LIMIT6_40 : mhz == 20 ? FPVOS_FALL_LIMIT6_20 : FPVOS_FALL_LIMIT6;
    if (l->level < 8u * most * (FPVOS_FALL_ONE / 4u)) return;
    l->level = 0u;
    l->falls++;
    if (fpvos_rate_fell(&l->rate, w, l->now)) l->ask_left = FPVOS_FALL_TIMES;
}

/* The DSP is through with symbols k .. k + count - 1. `words`: FPVOS_WORDS_HEAD's, of a half burst if its last symbol was among them */
FPVOS_LOOP_FN void fpvos_loop_heard(fpvos_reply_loop *l, const volatile uint32_t *words, uint32_t k, uint32_t count) {
    const uint32_t rate = words[0], half = words[1], pairs = words[2];
    if (rate - 1u >= FPVOS_WORDS_RATES || half > 1u || pairs - 1u >= FPVOS_WORDS_PAIRS || 14u + 12u * half - k >= count) return;
    uint32_t cost = 0u, failed = 0u;
    for (uint32_t p = 0u; p < pairs; p++) {
        failed |= words[FPVOS_WORDS_FAILS + p];
        cost += words[FPVOS_WORDS_TOOK + p];
    }
    if (!half) l->blocks1++, l->failed1 += failed != 0u, l->passes1 += cost;
    fpvos_loop_half(l, rate, pairs, cost, failed);
}

/* The same of a wide link: `head` as FPVOS_BURST_AT_HEAD has it, whose rates are in another order: MCS 6, 8, 3, 5, 0, -1, 10 */
FPVOS_LOOP_FN void fpvos_loop_heard_wide(fpvos_reply_loop *l, const volatile uint32_t *head) {
    const uint32_t rate = head[FPVOS_BURST_H_RATE], pairs = head[FPVOS_BURST_H_PAIRS];
    if (rate - 1u >= FPVOS_BURST_RATES || pairs - 1u >= FPVOS_BURST_PAIRS) return;
    uint32_t cost = 0u, failed = 0u;
    for (uint32_t p = 0u; p < pairs; p++) {
        failed |= fpvos_burst_fails(head[FPVOS_BURST_H_FAILS + p]);
        cost += fpvos_burst_took(head[FPVOS_BURST_H_FAILS + p]);
    }
    fpvos_loop_half(l, rate < 3u ? rate + 2u : rate < 5u ? rate - 2u : rate < 7u ? rate + 1u : 5u, pairs, cost, failed);
}

/* The air unit is asked for a width in the next replies: 2 = 5 MHz ... 5 = 40 MHz */
static inline void fpvos_loop_ask_width(fpvos_reply_loop *l, int mhz) {
    l->width_code = mhz == 40 ? 5u : mhz == 20 ? 4u : mhz == 10 ? 3u : 2u;
    l->width_left = FPVOS_WIDTH_TIMES;
}

/* fpvos_loop_policy()'s look at the width. `mhz`: what the bridge receives now, 5 if no other. Returns what the rate has to know of it:
 * the width in 5 MHz (4 for 40 too), 1 while it is not there yet */
static inline uint32_t fpvos_loop_wide(fpvos_reply_loop *l, uint64_t now, uint32_t mhz, uint32_t state) {
    fpvos_width *w = &l->width;
    const int linked = (int)fpvos_loop_linked(l);
    if (!w->steps) return 1u;
    fpvos_width_seen seen = { .linked = linked, .mhz = (int)mhz, .sure = (int)(state & FPVOS_LOOP_SURE),
                              .mcs = l->rate.received >= 0 ? k_fpvos_rate[l->rate.received].mcs : -99, .held = !l->rate.automatic, .passes = l->passes,
                              .halves1 = l->blocks1, .bad1 = l->failed1, .passes1 = l->passes1 };
    uint64_t right = 0u;
    for (int i = 0; i < FPVOS_RATES; i++) {
        const int s = k_fpvos_rate[i].stat;
        seen.halves += l->blocks[s];
        seen.bad += l->failed[s];
        if (k_fpvos_rate[i].mcs >= 3) right += l->blocks[s] - l->failed[s];
    }
    if (linked && !w->step && !w->waits && w->steps > 1 && seen.sure) seen.sure = (int)(state & FPVOS_LOOP_SEEKS);
    const int was = w->at[w->step];
    if (fpvos_width_step(w, now, &seen)) {
        l->key_down = w->at[w->step] < was;
        if (linked && l->rate.on) { /* the rate to begin with; what is there already when the width is a fixed one */
            const int first = fpvos_rate_index(w->mcs), most = l->rate.max;
            fpvos_rate_go(&l->rate, !l->rate.automatic || first < 0 || first > most ? most : first, now);
        }
        l->go = !w->step ? (linked ? FPVOS_BURST_ORDER_LEAVE : 0u) : FPVOS_BURST_ORDER | (uint32_t)w->at[w->step];
        l->go_new = 1u;
        l->moves++;
        if (!w->step && linked) fpvos_width_owe(&l->owed, now, right);
        l->width_asked = 0u;
    }
    if (l->key_down && !w->waits) { /* it is there: what was lost on the way down damages every picture after it */
        l->key_down = 0u;
        fpvos_loop_ask_key(l);
    }
    const int want = w->at[w->step];
    const int owes = fpvos_width_owes(&l->owed, now, linked, !w->step, mhz == 5u, right);
    if (!linked) return 1u;
    if (owes && !w->waits) fpvos_loop_ask_width(l, 5);
    if (w->waits && now - l->width_asked >= FPVOS_RATE_ASK_US) { /* and the rate to begin with there along with it */
        l->width_asked = now;
        if ((int)mhz != want || !w->step) fpvos_loop_ask_width(l, want);
        if (l->rate.on && l->rate.target >= 0 && l->ask_left < FPVOS_RATE_RUN) l->ask_left = FPVOS_RATE_RUN;
    }
    return w->step && !w->waits ? (want == 10 ? 2u : 4u) : 1u;
}

/* Every 50 ms or so, at `now` us: the width and the rate we want, by the blocks that came. They are asked for in the next replies;
 * `go_new` says that the bridge has another order. `mhz`: the link's width now; `state`: FPVOS_LOOP_SURE, _SEEKS */
FPVOS_LOOP_FN void fpvos_loop_policy(fpvos_reply_loop *l, uint64_t now, uint32_t mhz, uint32_t state) {
    l->now = now;
    uint64_t halves = 0u, bad = 0u;
    for (uint32_t i = 0u; i < FPVOS_RATE_STATS; i++) {
        halves += l->blocks[i];
        bad += l->failed[i];
    }
    if (fpvos_gap_over(&l->gap, halves, bad)) fpvos_loop_ask_key(l);
    const uint32_t wide = fpvos_loop_wide(l, now, mhz, state);
    if (!l->rate.on) return;
    fpvos_rate_width(&l->rate, now, wide, l->passes);
    int ask = -1;
    if (fpvos_loop_changes(l) && l->rate.target >= 0) fpvos_rate_hold(&l->rate, now, l->blocks, l->failed);
    else ask = fpvos_rate_step(&l->rate, now, l->blocks, l->failed, (int)fpvos_loop_linked(l));
    if (ask >= 0 && l->ask_left < FPVOS_RATE_RUN) l->ask_left = FPVOS_RATE_RUN;
}

/* What the next reply, packet `n`, says of the rate: the pattern to turn it over with, or 0. As a real receiver does: the request in
 * some replies in a row, then what it was in every other one. */
static inline const uint32_t *fpvos_loop_turn(fpvos_reply_loop *l, uint32_t n, uint32_t command) {
    const int t = l->rate.target;
    if (!l->rate.on || !fpvos_loop_linked(l) || t < 0) {
        l->ask_left = 0u;
        return 0;
    }
    const uint32_t tell = !l->ask_left, set = tell | command << 1;
    if ((tell && !(n & 1u)) || !(l->have[set] >> t & 1u)) return 0;
    if (!tell) l->ask_left--;
    return l->turn[set][t];
}

/* The next reply's message */
static inline void fpvos_loop_next(fpvos_reply_loop *l, volatile uint32_t *msg) {
    const uint32_t n = l->packet, k = l->tail % FPVOS_LOOP_QUEUE;
    const uint32_t ours = l->width_left && fpvos_loop_linked(l) && (l->have_width >> (l->width_code - 2u) & 1u); /* first, as fpvos_link.h has it */
    const uint32_t key = !ours && l->key_left && fpvos_loop_linked(l);
    const uint32_t some = !ours && !key && l->head != l->tail;
    const uint32_t *from = ours ? l->asks[l->width_code - 2u] : key ? l->key_msg : some ? l->queue[k] : l->always;
    const uint32_t set = ours || key ? 8u : some ? l->set[k] : 0u;
    const uint32_t *turn = fpvos_loop_turn(l, n, set != 0u);
    l->packet = (n + 1u) & 0xffu;
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) {
        uint32_t v = from[i];
        if (i % FPVOS_SLOT_MSG_WORDS >= 2u) {   /* the first two are values, not bits */
            for (uint32_t b = 0u; b < 8u; b++) if (n >> b & 1u) v ^= l->bit[set + b][i];
            if (turn) v ^= turn[i];
        }
        msg[i] = v;
    }
    if (ours) l->width_left--;
    if (key) l->key_left--;
    if (some && --l->left[k] == 0u) l->tail++;
}

#endif /* FPVOS_REPLY_LOOP_H */
