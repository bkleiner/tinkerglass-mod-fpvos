/*
 * fpvos_rate.h — which rate (MCS) the air unit is asked to send at.
 *
 * The receiver chooses the rate: the header of its replies carries a request, repeated until the air unit's
 * bursts arrive at that rate (fpvos_link.h puts it there).
 *
 * Pure logic with no I/O or clock, for the host test. The policy goes by failed blocks only. Whether a higher rate
 * would work is not known before it is tried, so one that failed is left alone for a while, longer each time.
 * The way down is quicker than that: the modem asks for the next lower rate by itself (fpvos_reply_loop.h), and
 * fpvos_rate_fell() takes note of it. What is here goes down too, for what the modem does not see.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_RATE_H
#define FPVOS_RATE_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define FPVOS_RATES            7
#define FPVOS_RATE_STATS       7    /* fpvos_rx_stats counts as many */
#define FPVOS_RATE_AUTO        6    /* automatic goes up to this one: MCS 10 */
#define FPVOS_RATE_RUN         3u   /* a request is this many replies long */

#define FPVOS_RATE_ASK_US      250000u  /* a request takes ~60 ms to get on air, the answer some more */
#define FPVOS_RATE_ASK_MAX     8u       /* automatic: a higher rate not given after this many requests is left alone */
#define FPVOS_RATE_SETTLE_US   1500000u /* at a rate at least this long before trying the next */
#define FPVOS_RATE_SILENT_US   300000u  /* nothing decoded for this long: a step down */
#define FPVOS_RATE_FAST_N      40u      /* blocks for a quick look: down with more than 1 in 8 failed */
#define FPVOS_RATE_WINDOW_N    256u     /* blocks for a full one: down with more than 4 failed, up with at most 1 */
#define FPVOS_RATE_BLOCK_US    5000000u /* a rate that failed is not tried for this long, then twice as long ... */
#define FPVOS_RATE_BLOCK_MAX   80000000u

/* lowest first; `stat` is the rate's place in fpvos_rx_stats.coded_blocks */
static const struct { int mcs; int stat; } k_fpvos_rate[FPVOS_RATES] = {
    { -1, 6 }, { 0, 5 }, { 3, 0 }, { 5, 1 }, { 6, 2 }, { 8, 3 }, { 10, 4 },
};

typedef struct {
    int      on, automatic;
    int      max;       /* index into k_fpvos_rate; the rate itself if not automatic */
    int      target;    /* -1: not known yet */
    int      received;  /* the rate the last blocks came at; -1: none yet */
    uint32_t asks;      /* requests for this target that went unanswered so far */
    uint32_t requests;
    uint64_t last_ask, since, last_block;
    uint64_t seen[FPVOS_RATES], failed[FPVOS_RATES]; /* the counters at the last step */
    uint32_t n, bad;    /* blocks at the target since it was reached or the window began */
    uint64_t blocked_until[FPVOS_RATES];
    uint32_t block_us[FPVOS_RATES];
} fpvos_rate;

static inline int fpvos_rate_index(int mcs) {
    for (int i = 0; i < FPVOS_RATES; i++) if (k_fpvos_rate[i].mcs == mcs) return i;
    return -1;
}

/* "3": always MCS 3. "auto": up to MCS 10, "auto:3": up to MCS 3. Returns 0, or -1 if it is none of these. */
static inline int fpvos_rate_parse(fpvos_rate *r, const char *s) {
    memset(r, 0, sizeof *r);
    r->target = r->received = -1;
    r->max = FPVOS_RATE_AUTO;
    if (!strncmp(s, "auto", 4)) {
        r->automatic = 1;
        s += 4;
        if (!*s) { r->on = 1; return 0; }
        if (*s++ != ':') return -1;
    }
    char *end = NULL;
    const long v = strtol(s, &end, 10);
    if (end == s || *end || v < -1 || v > 10 || (r->max = fpvos_rate_index((int)v)) < 0) return -1;
    r->on = 1;
    return 0;
}

static inline void fpvos_rate_go(fpvos_rate *r, int target, uint64_t now_us) {
    r->target = target;
    r->asks = 0u;
    r->last_ask = 0u;
    r->since = now_us;
    r->n = r->bad = 0u;
}

static inline void fpvos_rate_block(fpvos_rate *r, int i, uint64_t now_us) {
    r->block_us[i] = !r->block_us[i] ? FPVOS_RATE_BLOCK_US
                   : r->block_us[i] >= FPVOS_RATE_BLOCK_MAX / 2u ? FPVOS_RATE_BLOCK_MAX : r->block_us[i] * 2u;
    r->blocked_until[i] = now_us + r->block_us[i];
}

/* Which rate (an index) the modem is to watch and leave for the next lower one by itself; -1: none */
static inline int fpvos_rate_watch(const fpvos_rate *r, int linked) {
    return r->on && r->automatic && linked && r->target > 0 && k_fpvos_rate[r->target].mcs >= 3 ? r->target : -1;
}

/* It has done so, watching `from`. Returns nonzero if that is a step down for us too. Before fpvos_rate_step(). */
static inline int fpvos_rate_fell(fpvos_rate *r, int from, uint64_t now_us) {
    if (!r->automatic || from <= 0 || r->target != from) return 0;
    fpvos_rate_block(r, from, now_us);
    fpvos_rate_go(r, from - 1, now_us);
    return 1;
}

/* Call about every 50 ms with the receiver's block counters. `linked`: the handshake is over.
 * Returns the index of the rate to request now, or -1. */
static inline int fpvos_rate_step(fpvos_rate *r, uint64_t now_us, const uint64_t blocks[FPVOS_RATE_STATS],
                                  const uint64_t bad[FPVOS_RATE_STATS], int linked) {
    if (!r->on) return -1;
    uint64_t dn[FPVOS_RATES], db[FPVOS_RATES], most = 0u;
    int came = -1;
    for (int i = 0; i < FPVOS_RATES; i++) {
        const int s = k_fpvos_rate[i].stat;
        dn[i] = blocks[s] - r->seen[i];
        db[i] = bad[s] - r->failed[i];
        r->seen[i] = blocks[s];
        r->failed[i] = bad[s];
        if (dn[i] > most) { most = dn[i]; came = i; }
    }
    if (came >= 0) {
        r->received = came;
        r->last_block = now_us;
    }
    if (!linked) { /* also a new handshake: it starts over at MCS -1 */
        r->target = -1;
        return -1;
    }
    if (r->target < 0) {
        if (r->received < 0) return -1;
        fpvos_rate_go(r, r->automatic && r->received < r->max ? r->received : r->max, now_us);
        r->last_block = now_us;
    }

    if (r->automatic) {
        const int t = r->target;
        if (now_us - r->last_block > FPVOS_RATE_SILENT_US) {
            r->last_block = now_us;
            if (t > 0) { fpvos_rate_block(r, t, now_us); fpvos_rate_go(r, t - 1, now_us); }
        } else if (r->received == t) {
            r->n += (uint32_t)dn[t];
            r->bad += (uint32_t)db[t];
            const int full = r->n >= FPVOS_RATE_WINDOW_N;
            if ((r->n >= FPVOS_RATE_FAST_N && r->bad * 8u > r->n) || (full && r->bad > 4u)) {
                if (t > 0) { fpvos_rate_block(r, t, now_us); fpvos_rate_go(r, t - 1, now_us); }
                else r->n = r->bad = 0u;
            } else if (full) {
                const int good = r->bad <= 1u;
                r->n = r->bad = 0u;
                if (good && now_us - r->since >= 2u * (uint64_t)FPVOS_RATE_BLOCK_US) r->block_us[t] = 0u; /* it holds */
                if (good && t < r->max && now_us - r->since >= FPVOS_RATE_SETTLE_US && now_us >= r->blocked_until[t + 1])
                    fpvos_rate_go(r, t + 1, now_us);
            }
        } else if (r->asks >= FPVOS_RATE_ASK_MAX && r->received < t) {
            fpvos_rate_block(r, t, now_us);
            fpvos_rate_go(r, r->received, now_us);
        }
    }
    if (r->received == r->target) {
        r->asks = 0u;
        return -1;
    }
    if (r->last_ask && now_us - r->last_ask < FPVOS_RATE_ASK_US) return -1;
    r->last_ask = now_us;
    r->asks++;
    r->requests++;
    return r->target;
}

/* 0..100 for DJI's signal bars, from a second's blocks. Its UI warns from 55 down: here 5 % failed. */
static inline int fpvos_rate_quality(uint64_t blocks, uint64_t bad) {
    static const struct { double loss, q; } p[] = { { 0, 100 }, { 0.01, 80 }, { 0.05, 55 }, { 0.2, 20 }, { 1, 1 } };
    if (!blocks) return 0;
    const double x = bad >= blocks ? 1.0 : (double)bad / (double)blocks;
    int i = 1;
    while (i < 4 && x > p[i].loss) i++;
    return (int)(p[i - 1].q + (x - p[i - 1].loss) * (p[i].q - p[i - 1].q) / (p[i].loss - p[i - 1].loss) + 0.5);
}

#endif /* FPVOS_RATE_H */
