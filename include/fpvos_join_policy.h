/*
 * fpvos_join_policy.h — Bind and rejoin timing policy for fpvos_view join.
 *
 * Pure state machine with no I/O or OS clock dependency so it can be exercised
 * deterministically in host unit tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_JOIN_POLICY_H
#define FPVOS_JOIN_POLICY_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The login handshake makes an air unit that is already linked drop the link, and nothing decoded
 * does not mean nothing linked. So a handshake is played once and followed by connected replies
 * only; it is played again only while the air unit says itself that it has no link: an idle one
 * sends beacons all the time, a linked one none.
 */

/* A bind run repeats the bind handshake (not the join one) for this long. */
#define FPVOS_JOIN_BIND_US         60000000ULL  /* 60 s */
/* Beacons for this long after the handshake pass: it did not take ... */
#define FPVOS_JOIN_IDLE_US          2500000ULL  /* 2.5 s */
/* ... with no silence longer than this among them. */
#define FPVOS_JOIN_BEACON_GAP_US     500000ULL  /* 0.5 s */
/* Retry spacing: the first FPVOS_JOIN_QUICK_REJOINS retries wait 8 s, then 15 s. */
#define FPVOS_JOIN_REJOIN_SOON_US   8000000ULL  /* 8 s */
#define FPVOS_JOIN_REJOIN_LATE_US  15000000ULL  /* 15 s */
#define FPVOS_JOIN_QUICK_REJOINS    3u

typedef enum {
    FPVOS_JOIN_ACT_NONE = 0,
    FPVOS_JOIN_ACT_BIND = 1, /* play the bind handshake again */
    FPVOS_JOIN_ACT_JOIN = 2  /* play the join handshake again */
} fpvos_join_action;

typedef struct {
    int      bind;
    uint64_t start_us;
    uint64_t idle_since_us;  /* beacons without a gap since then */
    uint64_t last_beacon_us;
    uint64_t last_rejoin_us;
    int      have_rejoined;
    uint32_t last_beacons;
    uint32_t last_video_aus;
    uint32_t rejoins; /* handshakes replayed in this session */
    uint32_t streak;  /* ... since the last video access unit */
} fpvos_join_policy;

static inline void fpvos_join_policy_init(fpvos_join_policy *p, uint64_t now_us, int bind) {
    memset(p, 0, sizeof *p);
    p->bind = bind ? 1 : 0;
    p->start_us = now_us;
    p->idle_since_us = now_us;
    p->last_beacon_us = now_us;
}

/*
 * Advance the policy at monotonic timestamp `now_us`.
 *   video_aus:  video access units decoded so far.
 *   beacons:    idle beacons decoded so far.
 *   pass_done:  non-zero once the handshake pass has been sent (LOOP phase).
 */
static inline fpvos_join_action fpvos_join_policy_step(fpvos_join_policy *p, uint64_t now_us,
                                                       uint32_t video_aus, uint32_t beacons, int pass_done) {
    int beacon = (beacons != p->last_beacons);
    p->last_beacons = beacons;
    if (video_aus != p->last_video_aus) {
        p->last_video_aus = video_aus;
        p->streak = 0u;
        p->idle_since_us = now_us;
    }
    if (!pass_done || now_us - p->last_beacon_us > FPVOS_JOIN_BEACON_GAP_US) p->idle_since_us = now_us;
    if (beacon || !pass_done) p->last_beacon_us = now_us;

    if (!pass_done || now_us - p->idle_since_us < FPVOS_JOIN_IDLE_US) return FPVOS_JOIN_ACT_NONE;

    uint64_t gap_us = (p->streak < FPVOS_JOIN_QUICK_REJOINS)
                      ? FPVOS_JOIN_REJOIN_SOON_US
                      : FPVOS_JOIN_REJOIN_LATE_US;
    if (p->have_rejoined && now_us - p->last_rejoin_us < gap_us) return FPVOS_JOIN_ACT_NONE;

    p->have_rejoined = 1;
    p->last_rejoin_us = now_us;
    p->idle_since_us = now_us;
    p->rejoins++;
    p->streak++;
    return (p->bind && now_us - p->start_us < FPVOS_JOIN_BIND_US) ? FPVOS_JOIN_ACT_BIND : FPVOS_JOIN_ACT_JOIN;
}

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_JOIN_POLICY_H */
