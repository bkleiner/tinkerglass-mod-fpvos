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

/* Bind phase duration before automatically transitioning to join (ends early on video). */
#define FPVOS_JOIN_BIND_US         60000000ULL  /* 60 s */
/* Minimum time without a new video AU before rejoining (only after full join pass completes). */
#define FPVOS_JOIN_NOVIDEO_US       2500000ULL  /* 2.5 s */
/* Retry spacing after a rejoin: first FPVOS_JOIN_QUICK_REJOINS retries wait 8 s, then 15 s. */
#define FPVOS_JOIN_REJOIN_SOON_US   8000000ULL  /* 8 s */
#define FPVOS_JOIN_REJOIN_LATE_US  15000000ULL  /* 15 s */
#define FPVOS_JOIN_QUICK_REJOINS    3u

typedef enum {
    FPVOS_JOIN_ACT_NONE       = 0,
    FPVOS_JOIN_ACT_START_JOIN = 1, /* leave bind -> start join from reply 0 */
    FPVOS_JOIN_ACT_REJOIN     = 2  /* restart join from reply 0 */
} fpvos_join_action;

typedef struct {
    int      in_bind;
    uint64_t bind_start_us;
    uint64_t last_video_us;
    uint64_t last_rejoin_us;
    int      have_rejoined;
    uint32_t last_video_aus;
    uint32_t rejoins; /* total rejoins triggered across the session */
    uint32_t streak;  /* rejoins since the last video AU */
} fpvos_join_policy;

static inline void fpvos_join_policy_init(fpvos_join_policy *p, uint64_t now_us, int start_in_bind) {
    memset(p, 0, sizeof *p);
    p->in_bind = start_in_bind ? 1 : 0;
    p->bind_start_us = now_us;
    p->last_video_us = now_us;
}

/*
 * Advance the bind/rejoin timing policy at monotonic timestamp `now_us`.
 *   video_aus:      cumulative decoded video access units seen so far.
 *   join_pass_done: non-zero once the entire join reply sequence (e.g. all 960 replies)
 *                   for the current join attempt has been queued/sent (LOOP phase).
 */
static inline fpvos_join_action fpvos_join_policy_step(fpvos_join_policy *p,
                                                       uint64_t now_us,
                                                       uint32_t video_aus,
                                                       int join_pass_done) {
    int got_video = (video_aus != p->last_video_aus);
    if (got_video) {
        p->last_video_aus = video_aus;
        p->last_video_us = now_us;
        p->streak = 0u;
    }

    if (p->in_bind) {
        if (got_video || now_us - p->bind_start_us >= FPVOS_JOIN_BIND_US) {
            p->in_bind = 0;
            p->last_video_us = now_us;
            p->have_rejoined = 0;
            p->streak = 0u;
            return FPVOS_JOIN_ACT_START_JOIN;
        }
        return FPVOS_JOIN_ACT_NONE;
    }

    /* Never restart mid-join: one full 960-reply pass takes ~5.4 s. */
    if (!join_pass_done)
        return FPVOS_JOIN_ACT_NONE;

    if (now_us - p->last_video_us < FPVOS_JOIN_NOVIDEO_US)
        return FPVOS_JOIN_ACT_NONE;

    uint64_t gap_us = (p->streak < FPVOS_JOIN_QUICK_REJOINS)
                      ? FPVOS_JOIN_REJOIN_SOON_US
                      : FPVOS_JOIN_REJOIN_LATE_US;
    if (p->have_rejoined && now_us - p->last_rejoin_us < gap_us)
        return FPVOS_JOIN_ACT_NONE;

    p->have_rejoined = 1;
    p->last_rejoin_us = now_us;
    p->rejoins++;
    p->streak++;
    return FPVOS_JOIN_ACT_REJOIN;
}

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_JOIN_POLICY_H */
