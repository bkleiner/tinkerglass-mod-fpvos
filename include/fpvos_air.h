/*
 * fpvos_air.h — the air unit's power: what the settings ask of it, and what the goggles say about it.
 *
 * kestrel-air sends at 13 dBm until its flight controller reports armed, if its setting says so (on from the factory), and
 * disarmed and hot (from 95 C until under 87 C) whatever that says. Armed it sends at the power set. It keeps both settings
 * over a restart, so they are only sent when its reports name others.
 *
 * Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AIR_H
#define FPVOS_AIR_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ar8030_osd.h"

#define FPVOS_AIR_TRIES    3u         /* then it does not take it */
#define FPVOS_AIR_EVERY_US 3000000u   /* it names the low power setting every 2 s */
#define FPVOS_AIR_HOT_C    87
#define FPVOS_AIR_WARM_C   88        /* it lost its video at 94 C, and ends at 110 */
#define FPVOS_AIR_COOL_C   80
#define FPVOS_AIR_LEAST_MW 25         /* 13 dBm: low power is no less */

typedef struct {
    int power;      /* mW, 0: as it is */
    int low_power;  /* low power while disarmed: 0, 1 */
} fpvos_air_want;

enum { FPVOS_AIR_ASK_POWER = 1, FPVOS_AIR_ASK_LOW = 2 };                     /* bits */
enum { FPVOS_AIR_SAY_NONE = 0, FPVOS_AIR_SAY_LOW, FPVOS_AIR_SAY_HOT, FPVOS_AIR_SAY_FULL, FPVOS_AIR_SAY_WARM }; /* also on the wire to the preload */

typedef struct {
    fpvos_air_want want;
    int      heard;                 /* a report since the link began, */
    uint64_t heard_us;              /* the first one's time */
    uint64_t count;                 /* reports when there was no link */
    unsigned power_tries, low_tries;
    uint64_t power_us, low_us;
    int      told;                  /* the last FPVOS_AIR_SAY_*, also one that was not worth saying */
    int      warm;                  /* that it gets hot has been said */
} fpvos_air;

static inline int fpvos_air_due(unsigned *tries, uint64_t *last, uint64_t now) {
    if (*tries >= FPVOS_AIR_TRIES || (*tries && now - *last < FPVOS_AIR_EVERY_US)) return 0;
    ++*tries;
    *last = now;
    return 1;
}

static inline int fpvos_air_power(fpvos_air *a, const fpvos_air_want *want, const ar8030_air_report *r, int linked, uint64_t now,
                                 int *say, int *value) {
    *say = FPVOS_AIR_SAY_NONE;
    *value = 0;
    if (a->want.power != want->power) a->power_tries = 0u;
    if (a->want.low_power != want->low_power) a->low_tries = 0u;
    a->want = *want;
    if (!linked) {
        a->heard = 0;
        a->count = r->count;
        a->power_tries = a->low_tries = 0u;
        return 0;
    }
    if (r->count == a->count && !a->heard) return 0; /* an old one */
    if (!a->heard) a->heard = 1, a->heard_us = now;

    int ask = 0;
    if (want->power && r->power != want->power && fpvos_air_due(&a->power_tries, &a->power_us, now)) ask |= FPVOS_AIR_ASK_POWER;
    if (r->low_setting >= 0 && r->low_setting != want->low_power && fpvos_air_due(&a->low_tries, &a->low_us, now)) ask |= FPVOS_AIR_ASK_LOW;

    int is = FPVOS_AIR_SAY_FULL;
    if (r->low_power < 0) return ask;
    if (r->low_power) {
        if (r->low_setting < 0 && now - a->heard_us < FPVOS_AIR_EVERY_US) return ask; /* why is not known yet */
        is = FPVOS_AIR_SAY_LOW;
        if (r->low_setting == 0) {
            if (a->told == FPVOS_AIR_SAY_HOT || r->temp_c < FPVOS_AIR_HOT_C) return ask; /* said, or one of the two is older */
            is = FPVOS_AIR_SAY_HOT;
        }
    }
    if (is == a->told) return ask;
    const int first = a->told == FPVOS_AIR_SAY_NONE;
    a->told = is;
    if (is == FPVOS_AIR_SAY_FULL && (first || r->power <= FPVOS_AIR_LEAST_MW)) return ask; /* nothing has changed */
    *say = is;
    *value = is == FPVOS_AIR_SAY_FULL ? r->power : is == FPVOS_AIR_SAY_HOT ? r->temp_c : 0;
    return ask;
}

/* About once a second. Returns what to ask for (FPVOS_AIR_ASK_*); *say: what to show, *value: its mW, or C */
static inline int fpvos_air_step(fpvos_air *a, const fpvos_air_want *want, const ar8030_air_report *r, int linked, uint64_t now,
                                 int *say, int *value) {
    const int ask = fpvos_air_power(a, want, r, linked, now, say, value);
    if (!a->heard || r->temp_c == AR8030_NO_TEMP) return ask;
    if (r->temp_c < FPVOS_AIR_COOL_C || *say == FPVOS_AIR_SAY_HOT) a->warm = *say == FPVOS_AIR_SAY_HOT;
    if (r->temp_c < FPVOS_AIR_WARM_C || a->warm || *say != FPVOS_AIR_SAY_NONE) return ask;
    a->warm = 1;
    *say = FPVOS_AIR_SAY_WARM;
    *value = r->temp_c;
    return ask;
}

/* The message in the goggles. Returns 0 for one there is not. Plain ASCII: DJI's UI takes one byte as one character. */
static inline int fpvos_air_text(int say, int value, char *out, size_t cap) {
    if (cap) out[0] = 0;
    switch (say) {
    case FPVOS_AIR_SAY_LOW: return snprintf(out, cap, "Air unit: low power until armed") > 0;
    case FPVOS_AIR_SAY_HOT: return snprintf(out, cap, "Air unit hot (%d C): low power", value) > 0;
    case FPVOS_AIR_SAY_WARM: return snprintf(out, cap, "Air unit hot (%d C): video may stop", value) > 0;
    case FPVOS_AIR_SAY_FULL: {
        /* 101, 201 ...: up to 100, 200 mW, as the link needs (kestrel-air's power_levels.h) */
        const int most = value > 100 && (value % 10 == 1 || value == 317);
        return snprintf(out, cap, "Air unit: full power, %s%d mW", most ? "up to " : "", value - most) > 0;
    }
    default: return 0;
    }
}

#endif /* FPVOS_AIR_H */
