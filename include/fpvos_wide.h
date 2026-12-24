/* Follows the bursts of a link that the DSP's other image receives (fpvos_burst.h): where the next one is in the sample ring, how
 * far the carrier is off, when our reply is due. Whole numbers only: it runs on the AP bridge; the host tests run the same code.
 *
 * Time is counted in 1/16 of a sample and goes round every 1,024 ms with the radio's clock, which the samples run on: the ring holds
 * whole ms, so a sample's place in it is its time and a fixed distance.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_WIDE_H
#define FPVOS_WIDE_H

#include "fpvos_burst.h"

#define FPVOS_WIDE_RING       89600u /* samples, at every rate */
#define FPVOS_WIDE_TAKEN      1408u  /* samples the DSP measures at once */
#define FPVOS_WIDE_SYMS       27u
#define FPVOS_WIDE_SURE       3u     /* bursts, before the replies go out */
#define FPVOS_WIDE_FAR        (16 * 24) /* a burst that far off its place: it was a guess */

typedef struct {
    uint32_t mhz, m, per_ms, fft, symbol, before; /* samples: what is on the air ahead of symbol 0's prefix, a pattern we make no use of */
    uint32_t div;             /* 35 of our units are so many of the radio's ticks (122.88 MHz) */
    uint32_t wrap;
    uint32_t period_q8;       /* a cycle, in ticks / 256 */
} fpvos_wide_shape;

static inline int fpvos_wide_shape_of(uint32_t mhz, fpvos_wide_shape *s) {
    if (mhz != 5u && mhz != 10u && mhz != 20u && mhz != 40u) return -1;
    s->mhz = mhz;
    s->m = mhz == 40u ? 4u : mhz / 5u;
    s->per_ms = mhz == 40u ? 44800u : mhz == 20u ? 22400u : 11200u;
    s->fft = s->m == 4u ? 2048u : 1024u;
    s->symbol = s->fft + s->fft / 16u;
    s->before = s->fft / 16u * 31u;
    s->div = 268800u / s->per_ms;
    s->wrap = 1024u * 16u * s->per_ms;
    s->period_q8 = mhz == 40u ? 133178799u : 177229057u; /* 4,233.64 and 5,633.96 us */
    return 0;
}

static inline uint32_t fpvos_wide_time(const fpvos_wide_shape *s, uint32_t ticks) { return ticks / s->div * 35u + ticks % s->div * 35u / s->div; }
static inline uint32_t fpvos_wide_ticks(const fpvos_wide_shape *s, uint32_t time, uint32_t *frac) {
    const uint32_t rest = time % 35u * s->div;
    if (frac) *frac = rest % 35u * 256u / 35u;
    return time / 35u * s->div + rest / 35u;
}
static inline uint32_t fpvos_wide_add(const fpvos_wide_shape *s, uint32_t a, int32_t b) {
    if (b < 0) return a >= (uint32_t)-b ? a - (uint32_t)-b : a + s->wrap - (uint32_t)-b;
    a += (uint32_t)b;
    return a >= s->wrap ? a - s->wrap : a;
}
/* a - b, the shorter way round */
static inline int32_t fpvos_wide_from(const fpvos_wide_shape *s, uint32_t a, uint32_t b) {
    const uint32_t d = a >= b ? a - b : a + s->wrap - b;
    return d >= s->wrap / 2u ? -(int32_t)(s->wrap - d) : (int32_t)d;
}
/* us to our units */
static inline int32_t fpvos_wide_us(const fpvos_wide_shape *s, int32_t us) { return us * (int32_t)(s->per_ms / 200u) * 16 / 5; }

typedef struct {
    fpvos_wide_shape s;
    uint32_t at, at_q8;       /* the next burst begins there (its first symbol's prefix), and 1/256 of a unit */
    uint32_t period, period_q8;
    int32_t  step;            /* the carrier's turn from sample to sample as the radio gives them, 1/2^32 of a turn */
    uint32_t taken, missed;   /* bursts since the start; the last ones in a row that were not the air unit's */
    int32_t  late;            /* the last one's error, for the report */
} fpvos_wide_track;

/* `narrow`: the carrier offset as fpvos_track.h has it, at 5.6 MS/s and with our LO's 480,062.5 Hz already taken out */
static inline int32_t fpvos_wide_step(const fpvos_wide_shape *s, int32_t narrow) {
    const int32_t lo = s->per_ms == 44800u ? 46023499 : s->per_ms == 22400u ? 92046997 : 184093994; /* 480062.5 / rate * 2^32 */
    return narrow / (int32_t)(s->per_ms / 5600u) - lo;
}

/* The other way round: from one width to another */
static inline int32_t fpvos_wide_narrow(const fpvos_wide_shape *s, int32_t step) {
    return (step - fpvos_wide_step(s, 0)) * (int32_t)(s->per_ms / 5600u);
}

static inline void fpvos_wide_start(fpvos_wide_track *t, uint32_t at, int32_t step) {
    const uint32_t whole = t->s.period_q8 >> 8, part = t->s.period_q8 & 255u;
    /* ticks / 256 to units / 256 */
    const uint32_t q = (whole % t->s.div * 256u + part) * 35u / t->s.div;
    t->period = whole / t->s.div * 35u + (q >> 8);
    t->period_q8 = q & 255u;
    t->at = at;
    t->at_q8 = 0u;
    t->step = step;
    t->taken = t->missed = 0u;
    t->late = 0;
}

/* Symbol k's window: its first sample. The DSP fetches it from a multiple of 64 bytes on. */
static inline uint32_t fpvos_wide_window(const fpvos_wide_track *t, uint32_t k) {
    const uint32_t first = (t->at / 16u + t->s.fft / 32u) & ~7u, at = first + k * t->s.symbol, all = t->s.wrap / 16u;
    return at >= all ? at - all : at;
}

/* Data symbol s has its pilots on the odd tones: ar8030_gen_pilots_5m()'s rule */
static inline int fpvos_wide_odd(uint32_t s) {
    const uint32_t j = s + 2u, p = j / 2u % 3u;
    return j & 1u ? p == 2u : p != 2u;
}

/* What the DSP measured on a burst (FPVOS_BURST_* words) */
typedef struct {
    int      ours;
    int32_t  late;            /* behind its place, in our units */
    int32_t  step;            /* carrier offset left */
    int      half;            /* the windows were half a symbol early */
} fpvos_wide_found;

static inline fpvos_wide_found fpvos_wide_look(const fpvos_wide_track *t, const volatile uint32_t *num) {
    fpvos_wide_found f = { 0, 0, 0, 0 };
    int64_t re = 0, im = 0, all = 0, alike = 0;
    const uint32_t apart = FPVOS_PILOT_APART * t->s.symbol;
    int32_t c, d;
    fpvos_turn(0u - (uint32_t)t->step * apart, &c, &d); /* the DSP begins the turn anew with each window */
    c >>= 15, d >>= 15;
    for (uint32_t s = 0u; s + FPVOS_PILOT_APART < 24u; s++) {
        const volatile uint32_t *p = num + FPVOS_BURST_SUMS + 4u * s, *q = p + 4u * FPVOS_PILOT_APART;
        const int32_t a = (int32_t)p[0] >> 2, b = (int32_t)p[1] >> 2, x = (int32_t)q[0] >> 2, y = (int32_t)q[1] >> 2; /* 96 pilots */
        const int64_t r = ((int64_t)x * a + (int64_t)y * b) >> 12, i = ((int64_t)y * a - (int64_t)x * b) >> 12;
        re += r * c - i * d;
        im += r * d + i * c;
        all += ((int64_t)a * a + (int64_t)b * b + (int64_t)x * x + (int64_t)y * y) >> 13;
    }
    /* Symbol 0 is on the even tones only, so it is the same again after half its length, and what is on the air ahead of it goes on
     * like that: it fits half a symbol early too. Then the odd tones are turned round against the even ones, and with them the pilots
     * of the symbols that have them there. */
    fpvos_turn(0u - (uint32_t)t->step * t->s.symbol, &c, &d);
    c >>= 15, d >>= 15;
    for (uint32_t s = 0u; s + 1u < 24u; s++) {
        if (fpvos_wide_odd(s) == fpvos_wide_odd(s + 1u)) continue;
        const volatile uint32_t *p = num + FPVOS_BURST_SUMS + 4u * s, *q = p + 4u;
        const int32_t a = (int32_t)p[0] >> 2, b = (int32_t)p[1] >> 2, u = (int32_t)q[0] >> 2, v = (int32_t)q[1] >> 2;
        alike += (((int64_t)u * a + (int64_t)v * b) >> 12) * c - (((int64_t)v * a - (int64_t)u * b) >> 12) * d;
    }
    int64_t x = re >> 15, y = im >> 15, size = all;
    while (size >= (1 << 28)) x >>= 1, y >>= 1, size >>= 1;
    f.ours = size > 0 && 100 * (x * x + y * y) > 49 * size * size && /* 0.7 */
             FPVOS_SYM0_FITS((int32_t)num[FPVOS_BURST_ALONG], (int32_t)num[FPVOS_BURST_ALL]);
    f.step = fpvos_angle(re, im) / (int32_t)apart;
    const int32_t slope = fpvos_angle((int32_t)num[FPVOS_BURST_SLOPE], (int32_t)num[FPVOS_BURST_SLOPE + 1]);
    const int32_t early = (int32_t)((t->at + t->s.fft / 2u) & 127u); /* by so much the windows began before their place */
    f.late = -(slope >> (t->s.fft == 2048u ? 17 : 18)) - early;
    f.half = f.ours && alike < 0;
    if (f.half) f.late += (int32_t)(8u * t->s.fft);
    return f;
}

/* On to the next one. `f`: 0 if this one could not be looked at */
static inline void fpvos_wide_next(fpvos_wide_track *t, const fpvos_wide_found *f) {
    int32_t move = 0;
    if (f && f->ours) {
        const int guess = t->taken < 2u || f->late > FPVOS_WIDE_FAR || f->late < -FPVOS_WIDE_FAR;
        t->taken = f->half ? 1u : t->taken + 1u; /* (nothing of it could be read) */
        t->missed = 0u;
        t->late = f->late;
        move = guess ? f->late * 256 : f->late * 32;
        if (!guess) {
            const int32_t p = (int32_t)t->period_q8 + f->late; /* 1/256 of it */
            t->period += (uint32_t)(p >> 8);
            t->period_q8 = (uint32_t)p & 255u;
        }
        t->step += guess ? f->step : f->step / 8;
    } else {
        t->missed++;
    }
    const int32_t q = (int32_t)t->at_q8 + (int32_t)t->period_q8 + move;
    t->at_q8 = (uint32_t)q & 255u;
    t->at = fpvos_wide_add(&t->s, t->at, (int32_t)t->period + (q >> 8));
}

/* When the reply to the burst that is due goes out: so many ticks after it. The radio's scheduler wants the period too. */
static inline uint32_t fpvos_wide_reply(const fpvos_wide_track *t, uint32_t after, uint32_t *frac) {
    const uint32_t ticks = fpvos_wide_ticks(&t->s, t->at, frac) + after;
    return ticks >= FPVOS_SCHED_WRAP ? ticks - FPVOS_SCHED_WRAP : ticks;
}
static inline uint32_t fpvos_wide_period_ticks(const fpvos_wide_track *t) { /* / 256 */
    return t->period / 35u * t->s.div * 256u + (t->period % 35u * 256u + t->period_q8) * t->s.div / 35u;
}

#endif
