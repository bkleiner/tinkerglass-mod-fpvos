/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_tx_tpc.h — Closed-loop 5.8 GHz TDD dynamic transmit power control (TPC).
 *
 * Pure freestanding C (no libc, no floating-point, no 64-bit division, no clock/I/O)
 * so the exact same control logic runs on host/device and in host unit tests.
 *
 * Physics & design:
 *   - Downlink (air -> goggles) and uplink (goggles -> air) share the same 5.8 GHz
 *     channel ~3 ms apart, so path loss is reciprocal:
 *         PL ~= air_tx_dbm - (RX_REF_DBM + 2*atten_step + pwr_rel_db)
 *         req_tx_dbm = PL + AIR_RX_TARGET_DBM + stress_margin
 *   - Asymmetric dynamics: fast attack on fades, missed bursts, quality drops, or
 *     link loss (+3..+6 dB per 200 ms tick); slow, hysteresis-damped step-down
 *     (-1 dB per 500 ms after 2 s link-up hold-off and 1 s sustained margin).
 *   - Defense-in-depth: TPC outputs a requested target in 0.5 dB steps (hdb), which
 *     L1C still hard-clamps against pwr.bin, user_cap, amt.bin, live scp.img thermal
 *     throttle/cutoff, and the 100 ms duty-cycle guard before touching RF hardware.
 */
#ifndef FPVOS_TX_TPC_H
#define FPVOS_TX_TPC_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_tx_pwr.h"

/* All power levels are in half-dB (0.5 dB) signed integer steps ("hdb"). */
#define FPVOS_TPC_MIN_HDB           4         /* +2.0 dBm (~1.6 mW) default near-field floor */
#define FPVOS_TPC_START_HDB         FPVOS_TX_DEFAULT_CAP_HDB /* +12.5 dBm safe startup */
#define FPVOS_TPC_MAX_HDB           FPVOS_TX_MAX_CAP_HDB     /* +31.0 dBm hard ceiling */
#define FPVOS_TPC_DEFAULT_AIR_HDB   40        /* +20.0 dBm (100 mW) before first air report */
#define FPVOS_TPC_RX_REF_HDB        (-160)    /* -80.0 dBm @ RFIC max gain (step 0) & GAIN_TARGET */
#define FPVOS_TPC_AIR_TARGET_HDB    (-110)    /* -55.0 dBm target at air unit (>35 dB fade margin) */
#define FPVOS_TPC_MARGIN_HDB        (FPVOS_TPC_AIR_TARGET_HDB - FPVOS_TPC_RX_REF_HDB) /* +25.0 dB */

#define FPVOS_TPC_HYST_UP_HDB       4         /* +2.0 dB deadband before stepping up */
#define FPVOS_TPC_HYST_DOWN_HDB     6         /* -3.0 dB deadband before stepping down */
#define FPVOS_TPC_STEP_UP_HDB       6         /* +3.0 dB normal ramp step */
#define FPVOS_TPC_STEP_FAST_HDB     12        /* +6.0 dB fast jump on deep fade or link loss */
#define FPVOS_TPC_STEP_DOWN_HDB     2         /* -1.0 dB gentle step-down */
#define FPVOS_TPC_STRESS_STEP_HDB   4         /* +2.0 dB per mild link-stress event */
#define FPVOS_TPC_STRESS_MAX_HDB    12        /* +6.0 dB max link-stress boost */

#define FPVOS_TPC_HOLDOFF_US        2000000u  /* 2.0 s after link-up before any step-down */
#define FPVOS_TPC_DOWN_HOLD_US      1000000u  /* 1.0 s sustained margin before stepping down */
#define FPVOS_TPC_DOWN_PACE_US      500000u   /* 0.5 s min interval between -1 dB steps (-2 dB/s) */
#define FPVOS_TPC_STRESS_HOLD_US    3000000u  /* 3.0 s clean link before stress decays / step-down */
#define FPVOS_TPC_UNLINK_RAMP_US    1000000u  /* 1.0 s between +3 dB boosts while trying to login */

enum fpvos_tpc_reason {
    FPVOS_TPC_WHY_NONE     = 0,
    FPVOS_TPC_WHY_INIT     = 1,
    FPVOS_TPC_WHY_CLOSE    = 2,
    FPVOS_TPC_WHY_RANGE    = 3,
    FPVOS_TPC_WHY_FADE     = 4,
    FPVOS_TPC_WHY_UNLINKED = 5,
    FPVOS_TPC_WHY_CAP      = 6,
};

struct fpvos_tx_tpc_in {
    uint64_t now_us;           /* monotonic host timestamp (microseconds) */
    int      linked;           /* 1 = active LINK; 0 = LOGIN / searching */
    int      gain_valid;       /* 1 = atten_step came from live RFIC AGC telemetry */
    uint32_t atten_step;       /* RFIC RX attenuation step (0..43, 2.0 dB / step) */
    uint32_t rx_power;         /* peak burst mean I^2+Q^2 (0 = unknown -> treat as GAIN_TARGET) */
    int32_t  air_dbm_hdb;      /* air unit reported TX power in 0.5 dB (0 = unknown) */
    int32_t  extra_margin_hdb; /* optional antenna-mismatch margin (e.g. +8 hdb in 2-ant mode) */
    int      quality;          /* recent downlink block quality 0..100 (100 = clean) */
    uint32_t missed_bursts;    /* newly missed downlink bursts since previous tick */
    uint32_t rate_falls;       /* newly observed MCS/width fallback events since previous tick */
    int32_t  reg_cap_hdb;      /* live L1C pwr.bin ceiling in 0.5 dB (0 = unknown/use max_hdb) */
    int      thermal_throttle; /* 1 = L1C live thermal -6 dB throttle active */
};

struct fpvos_tx_tpc_out {
    int                   changed;     /* 1 = send new req_pwr_hdb to L1C */
    int32_t               req_pwr_hdb; /* commanded TX power in 0.5 dB steps */
    int32_t               want_hdb;    /* instantaneous desired TX power (unclamped) */
    int32_t               est_pl_hdb;  /* estimated 5.8 GHz path loss in 0.5 dB steps */
    enum fpvos_tpc_reason reason;
};

struct fpvos_tx_tpc {
    int      enabled;
    int32_t  min_hdb;
    int32_t  max_hdb;
    int32_t  start_hdb;
    int32_t  eff_cap_hdb;
    int32_t  cur_hdb;
    int32_t  want_hdb;
    int32_t  est_pl_hdb;
    int32_t  rx_lvl_q4;
    int32_t  stress_hdb;
    int      rx_lvl_init;
    int      was_linked;
    uint64_t link_up_us;
    uint64_t unlink_us;
    uint64_t last_stress_us;
    uint64_t down_since_us;
    uint64_t last_down_us;
    uint32_t updates;
};

static inline const char *fpvos_tpc_reason_str(enum fpvos_tpc_reason r) {
    switch (r) {
    case FPVOS_TPC_WHY_INIT:     return "init";
    case FPVOS_TPC_WHY_CLOSE:    return "close";
    case FPVOS_TPC_WHY_RANGE:    return "range";
    case FPVOS_TPC_WHY_FADE:     return "fade";
    case FPVOS_TPC_WHY_UNLINKED: return "unlinked";
    case FPVOS_TPC_WHY_CAP:      return "cap";
    default:                     return "none";
    }
}

static inline int32_t fpvos_tpc_clamp(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Compute 20*log10(rx_power / 158000) in 0.5 dB (hdb) units without floating-point or division.
 * Returns 0 when rx_power == 0 (unknown / neutral at FPVOS_GAIN_TARGET). Clamped to [-48..+24] hdb. */
static inline int32_t fpvos_tpc_pwr_rel_hdb(uint32_t rx_power) {
    if (rx_power == 0u) return 0;
    /* 4 * 20 * log10(1 + i/16) rounded to nearest integer for i = 0..15. */
    static const uint8_t k_mant_q2[16] = {
        0u, 2u, 4u, 6u, 8u, 10u, 11u, 13u, 14u, 16u, 17u, 18u, 19u, 21u, 22u, 23u
    };
    uint32_t k = 0u;
    uint32_t v = rx_power;
    while (v >= 2u) {
        v >>= 1;
        k++;
    }
    uint32_t f = (k >= 4u) ? ((rx_power >> (k - 4u)) & 15u)
                           : ((rx_power << (4u - k)) & 15u);
    /* 4 * 20 * log10(2) = 24.0824 ~= 24660 / 1024; 4 * 20 * log10(158000) = 415.88 ~= 416. */
    int32_t q2 = (int32_t)((k * 24660u) >> 10) + (int32_t)k_mant_q2[f] - 416;
    int32_t hdb = (q2 >= 0) ? ((q2 + 2) / 4) : ((q2 - 2) / 4);
    return fpvos_tpc_clamp(hdb, -48, 24);
}

static inline void fpvos_tx_tpc_init(struct fpvos_tx_tpc *t, int enabled,
                                     int32_t min_hdb, int32_t max_hdb, int32_t start_hdb) {
    if (!t) return;
    t->enabled        = enabled ? 1 : 0;
    t->max_hdb        = fpvos_tpc_clamp(max_hdb, FPVOS_TX_MIN_PWR_HDB, FPVOS_TPC_MAX_HDB);
    t->min_hdb        = fpvos_tpc_clamp(min_hdb, FPVOS_TX_MIN_PWR_HDB, t->max_hdb);
    t->start_hdb      = fpvos_tpc_clamp(start_hdb, t->min_hdb, t->max_hdb);
    t->eff_cap_hdb    = t->max_hdb;
    t->cur_hdb        = t->start_hdb;
    t->want_hdb       = t->start_hdb;
    t->est_pl_hdb     = 0;
    t->rx_lvl_q4      = 0;
    t->stress_hdb     = 0;
    t->rx_lvl_init    = 0;
    t->was_linked     = 0;
    t->link_up_us     = 0u;
    t->unlink_us      = 0u;
    t->last_stress_us = 0u;
    t->down_since_us  = 0u;
    t->last_down_us   = 0u;
    t->updates        = 0u;
}

static inline void fpvos_tx_tpc_step(struct fpvos_tx_tpc *t,
                                     const struct fpvos_tx_tpc_in *in,
                                     struct fpvos_tx_tpc_out *out) {
    if (!t || !in || !out) return;
    out->changed     = 0;
    out->req_pwr_hdb = t->cur_hdb;
    out->want_hdb    = t->want_hdb;
    out->est_pl_hdb  = t->est_pl_hdb;
    out->reason      = FPVOS_TPC_WHY_NONE;
    if (!t->enabled) return;

    /* Respect live regulatory ceiling from L1C pwr.bin if reported. */
    int32_t cap = t->max_hdb;
    if (in->reg_cap_hdb > FPVOS_TX_MIN_PWR_HDB && in->reg_cap_hdb < cap) {
        cap = in->reg_cap_hdb;
    }
    t->eff_cap_hdb = cap;
    int32_t floor_hdb = (t->min_hdb <= cap) ? t->min_hdb : cap;

    if (t->cur_hdb > cap) {
        t->cur_hdb = cap;
        t->updates++;
        out->changed     = 1;
        out->req_pwr_hdb = t->cur_hdb;
        out->reason      = FPVOS_TPC_WHY_CAP;
        return;
    }

    const uint64_t now = in->now_us;

    /* 1. Unlinked / LOGIN state: boost rapidly so re-login succeeds reliably at range. */
    if (!in->linked) {
        t->down_since_us = 0u;
        int32_t nxt = t->cur_hdb;
        if (t->was_linked) {
            /* Link just dropped: immediate fast boost (at least startup level). */
            t->was_linked     = 0;
            t->unlink_us      = now;
            t->last_stress_us = now;
            t->stress_hdb     = FPVOS_TPC_STRESS_MAX_HDB;
            int32_t jump = t->cur_hdb + FPVOS_TPC_STEP_FAST_HDB;
            int32_t min_relink = (t->start_hdb <= cap) ? t->start_hdb : cap;
            if (jump < min_relink) jump = min_relink;
            nxt = fpvos_tpc_clamp(jump, floor_hdb, cap);
        } else {
            if (t->unlink_us == 0u) t->unlink_us = now;
            if (now - t->unlink_us >= FPVOS_TPC_UNLINK_RAMP_US && t->cur_hdb < cap) {
                t->unlink_us = now;
                nxt = fpvos_tpc_clamp(t->cur_hdb + FPVOS_TPC_STEP_UP_HDB, floor_hdb, cap);
            }
        }
        t->want_hdb = nxt;
        if (nxt != t->cur_hdb) {
            t->cur_hdb = nxt;
            t->updates++;
            out->changed     = 1;
            out->req_pwr_hdb = t->cur_hdb;
            out->want_hdb    = t->want_hdb;
            out->reason      = FPVOS_TPC_WHY_UNLINKED;
        }
        return;
    }

    if (!t->was_linked) {
        t->was_linked    = 1;
        t->link_up_us    = now;
        t->unlink_us     = 0u;
        t->down_since_us = 0u;
    }

    /* 2. Update link-stress margin based on downlink integrity. */
    int severe_fade = (in->missed_bursts > 0u || in->quality < 85);
    int mild_stress = (!severe_fade && (in->quality < 98 || in->rate_falls > 0u));
    if (severe_fade) {
        t->last_stress_us = now;
        t->down_since_us  = 0u;
        t->stress_hdb     = FPVOS_TPC_STRESS_MAX_HDB;
    } else if (mild_stress) {
        t->last_stress_us = now;
        t->down_since_us  = 0u;
        t->stress_hdb    += FPVOS_TPC_STRESS_STEP_HDB;
        if (t->stress_hdb > FPVOS_TPC_STRESS_MAX_HDB) t->stress_hdb = FPVOS_TPC_STRESS_MAX_HDB;
    } else if (in->quality >= 99 && t->stress_hdb > 0 &&
               now >= t->last_stress_us &&
               now - t->last_stress_us >= FPVOS_TPC_STRESS_HOLD_US) {
        t->stress_hdb -= FPVOS_TPC_STEP_DOWN_HDB;
        if (t->stress_hdb < 0) t->stress_hdb = 0;
        /* Pace subsequent -1 dB stress decay steps every 500 ms while clean. */
        t->last_stress_us = now - FPVOS_TPC_STRESS_HOLD_US + FPVOS_TPC_DOWN_PACE_US;
    }

    /* 3. Update reciprocal 5.8 GHz path-loss estimate from AGC step + burst power + air TX dBm. */
    int32_t air_hdb = (in->air_dbm_hdb >= 10 && in->air_dbm_hdb <= 64)
                    ? in->air_dbm_hdb
                    : FPVOS_TPC_DEFAULT_AIR_HDB;
    int32_t want = t->cur_hdb;
    if (in->gain_valid) {
        uint32_t step = (in->atten_step <= 43u) ? in->atten_step : 43u;
        int32_t pwr_rel = fpvos_tpc_pwr_rel_hdb(in->rx_power);
        int32_t rx_lvl_hdb = (int32_t)(step * 4u) + pwr_rel;
        int32_t raw_q4 = rx_lvl_hdb * 16;
        if (!t->rx_lvl_init) {
            t->rx_lvl_q4   = raw_q4;
            t->rx_lvl_init = 1;
        } else {
            int32_t diff = raw_q4 - t->rx_lvl_q4;
            if (diff < 0) {
                /* Fast attack on weakening signal (alpha = 1/2). */
                int32_t d = diff / 2;
                t->rx_lvl_q4 += (d != 0) ? d : -1;
            } else if (diff > 0) {
                /* Slow release on strengthening signal (alpha = 1/8). */
                int32_t d = diff / 8;
                t->rx_lvl_q4 += (d != 0) ? d : (diff >= 4 ? 1 : 0);
            }
        }
        int32_t rx_lvl_s = (t->rx_lvl_q4 >= 0) ? ((t->rx_lvl_q4 + 8) / 16)
                                               : ((t->rx_lvl_q4 - 8) / 16);
        t->est_pl_hdb = air_hdb - (FPVOS_TPC_RX_REF_HDB + rx_lvl_s);
        want = air_hdb + FPVOS_TPC_MARGIN_HDB + in->extra_margin_hdb + t->stress_hdb - rx_lvl_s;
    } else if (severe_fade || mild_stress) {
        want = t->cur_hdb + (severe_fade ? FPVOS_TPC_STEP_FAST_HDB : FPVOS_TPC_STRESS_STEP_HDB);
    }

    t->want_hdb     = want;
    out->want_hdb   = want;
    out->est_pl_hdb = t->est_pl_hdb;

    int32_t want_c = fpvos_tpc_clamp(want, floor_hdb, cap);
    int32_t nxt    = t->cur_hdb;
    enum fpvos_tpc_reason why = FPVOS_TPC_WHY_NONE;

    /* 4. Severe fade -> immediate fast boost regardless of AGC lag. */
    if (severe_fade) {
        int32_t boost = t->cur_hdb + FPVOS_TPC_STEP_FAST_HDB;
        if (boost < want_c) boost = want_c;
        nxt = fpvos_tpc_clamp(boost, floor_hdb, cap);
        if (nxt > t->cur_hdb) why = FPVOS_TPC_WHY_FADE;
    } else if (want >= t->cur_hdb + FPVOS_TPC_HYST_UP_HDB && want_c > t->cur_hdb) {
        /* 5. Path loss / stress requires higher TX power -> fast asymmetric slew up. */
        t->down_since_us = 0u;
        int32_t delta = want_c - t->cur_hdb;
        int32_t step = (delta >= FPVOS_TPC_STEP_FAST_HDB) ? FPVOS_TPC_STEP_FAST_HDB
                     : (delta > FPVOS_TPC_STEP_UP_HDB)    ? FPVOS_TPC_STEP_UP_HDB
                                                          : delta;
        nxt = fpvos_tpc_clamp(t->cur_hdb + step, floor_hdb, cap);
        if (nxt > t->cur_hdb) why = mild_stress ? FPVOS_TPC_WHY_FADE : FPVOS_TPC_WHY_RANGE;
    } else if (in->gain_valid &&
               in->quality >= 99 && in->missed_bursts == 0u && in->rate_falls == 0u &&
               t->stress_hdb == 0 &&
               now >= t->link_up_us && (now - t->link_up_us >= FPVOS_TPC_HOLDOFF_US) &&
               (t->last_stress_us == 0u || (now >= t->last_stress_us &&
                                            now - t->last_stress_us >= FPVOS_TPC_STRESS_HOLD_US)) &&
               want <= t->cur_hdb - FPVOS_TPC_HYST_DOWN_HDB && want_c < t->cur_hdb) {
        /* 6. Sustained high link margin -> gentle hysteresis-damped step-down. */
        if (t->down_since_us == 0u) t->down_since_us = now;
        if (now - t->down_since_us >= FPVOS_TPC_DOWN_HOLD_US &&
            (t->last_down_us == 0u || now - t->last_down_us >= FPVOS_TPC_DOWN_PACE_US)) {
            int32_t drop = t->cur_hdb - want_c;
            if (drop > FPVOS_TPC_STEP_DOWN_HDB) drop = FPVOS_TPC_STEP_DOWN_HDB;
            nxt = fpvos_tpc_clamp(t->cur_hdb - drop, floor_hdb, cap);
            if (nxt < t->cur_hdb) {
                t->last_down_us = now;
                why = FPVOS_TPC_WHY_CLOSE;
            }
        }
    } else if (want > t->cur_hdb - FPVOS_TPC_HYST_DOWN_HDB) {
        t->down_since_us = 0u;
    }

    if (nxt != t->cur_hdb && why != FPVOS_TPC_WHY_NONE) {
        t->cur_hdb = nxt;
        t->updates++;
        out->changed     = 1;
        out->req_pwr_hdb = t->cur_hdb;
        out->reason      = why;
    }
}

#endif /* FPVOS_TX_TPC_H */
