/* Follows the bursts of a link that the DSP's other program receives (fpvos_burst.h): where the next one is in the sample ring, how
 * far the carrier is off, when our reply is due. Whole numbers only: it runs on the AP bridge; the host tests run the same code.
 *
 * Time is counted in 1/16 of a sample and goes round every 1,024 ms with the radio's clock, which the samples run on: the ring holds
 * whole ms, so a sample's place in it is its time and a fixed distance.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_WIDE_H
#define FPVOS_WIDE_H

#include "fpvos_burst.h"
#include "fpvos_tx_sched.h"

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

/* The air unit says in its header that it is about to change its width: the last two bursts at the old one have these tones turned
 * round, the first at the new one follows (found 2026-12-24; so it was in all of 28 changes, whatever the new width). The bits are not
 * known by name: internal PHY command 5 with its count-down is what they belong to. `said`: header symbol 1's row, and the
 * next one's behind it, as the DSP leaves them. 20 and 40 MHz have the same ones; at 10 none are known. */
static const uint16_t k_fpvos_says5[6]   = { 148, 208, 447, 488 | 0x8000, 547, 619 | 0x8000 };
static const uint16_t k_fpvos_says20[32] = { /* | 0x8000: usually negative */
    885, 929, 942 | 0x8000, 994 | 0x8000, 998, 1004, 1018, 1048 | 0x8000, 1104, 1131, 1134, 1277, 1297 | 0x8000, 1305 | 0x8000, 1323, 1342,
    1359, 1361 | 0x8000, 1405, 1409 | 0x8000, 1430 | 0x8000, 1434, 1461 | 0x8000, 1469, 1479 | 0x8000, 1486, 1495 | 0x8000, 1620 | 0x8000,
    1628 | 0x8000, 1644, 1680 | 0x8000, 1710 | 0x8000,
};
static inline int fpvos_wide_says(uint32_t mhz, const volatile uint32_t *said) {
    const uint16_t *at = mhz == 5u ? k_fpvos_says5 : k_fpvos_says20;
    const uint32_t n = mhz == 5u ? 6u : 32u;
    uint32_t turned = 0u;
    if (mhz == 10u) return 0;
    for (uint32_t i = 0u; i < n; i++) turned += (said[at[i] & 0x7fffu] >> 15 & 1u) != (uint32_t)(at[i] >> 15);
    return 8u * turned >= 7u * n - 6u; /* 5 of 6, 28 of 32 */
}

/* Symbol 0 is the same again after half its length, and what is on the air ahead of it goes on like that: it fits half a symbol early
 * too, or several. Header symbol 1 (`said`: its row, of `m` times 432 tones) does not: its tones, one bit each, then lie anywhere and not
 * along I. Measured: 2.7 to 6.8 times as much along it as across, else 1.2 to 1.5. */
static inline int fpvos_wide_half(const volatile uint32_t *said, uint32_t m) {
    uint32_t along = 0u, across = 0u;
    for (uint32_t i = 225u * m; i < 225u * m + 128u; i++) {
        const uint32_t v = said[i];
        const int32_t re = (int16_t)(v & 0xffffu), im = (int32_t)v >> 16;
        along += (uint32_t)(re < 0 ? -re : re);
        across += (uint32_t)(im < 0 ? -im : im);
    }
    return along < 2u * across;
}

/* A window next to symbol 0 still shows how far: from one even tone to the next but one the turn is the delay's. `row`: symbol 0's
 * tones as they came, `sym0`: the values sent (fpvos_burst_sym0()). Samples, up to a quarter of a symbol either way, as it is the same
 * again after half of one. Returns 0 if it is not that symbol. */
static inline int fpvos_wide_aligned(const volatile uint32_t *row, const volatile uint32_t *sym0, const fpvos_wide_shape *s, int32_t *late) {
    int64_t re = 0, im = 0, power = 0;
    for (uint32_t part = 0u; part < 2u; part++) {
        const uint32_t first = part ? 288u * s->m + 1u : 72u * s->m; /* even tones: the middle one has no place in the row */
        int32_t x = 0, y = 0;
        for (uint32_t i = 0u; i < 64u; i++) {
            const uint32_t v = row[first + 2u * i];
            const int32_t sign = (int16_t)(sym0[first + 2u * i] & 0xffffu) < 0 ? -1 : 1;
            const int32_t a = sign * (int16_t)(v & 0xffffu), b = sign * ((int32_t)v >> 16);
            power += (int64_t)a * a + (int64_t)b * b;
            if (i) re += (int64_t)a * x + (int64_t)b * y, im += (int64_t)b * x - (int64_t)a * y;
            x = a, y = b;
        }
    }
    re /= 1024, im /= 1024, power /= 1024;
    if (power == 0 || 4 * (re * re + im * im) < power * power) return 0;
    *late = -(int32_t)(((int64_t)fpvos_angle((int32_t)re, (int32_t)im) * (int32_t)(s->fft / 2u)) >> 32);
    return 1;
}

/* A burst without symbol 0 as it is at this width, but in the middle 5 MHz only (`row` as above): the air unit is there. Without a link it
 * sends so whatever its width was, and the login has to be there too. */
static inline int fpvos_wide_only5(const volatile uint32_t *row, const fpvos_wide_shape *s) {
    const uint32_t mid = 216u * s->m, half = s->mhz == 40u ? 108u : 216u;
    uint64_t in = 0u, out = 0u;
    uint32_t n_in = 0u, n_out = 0u;
    if (s->mhz == 5u) return 0;
    for (uint32_t i = 4u; i + 1u < 2u * mid; i += 8u) for (uint32_t k = i; k < i + 2u; k++) {
        const int32_t re = (int16_t)(row[k] & 0xffffu), im = (int32_t)row[k] >> 16;
        const uint32_t p = (uint32_t)(re * re) + (uint32_t)(im * im), off = k < mid ? mid - k : k - mid;
        if (off <= half) in += p, n_in++;
        else if (off > half + 16u) out += p, n_out++;
    }
    return in * n_out > 8u * (out + n_out) * n_in; /* 9 dB, tone by tone */
}

/* Where to look for the first burst when it is not at its place: 1, -1, 2, -2 .. steps from it. The way there from the try before. */
static inline int32_t fpvos_wide_aside(uint32_t tries) {
    return tries & 1u ? -(int32_t)(tries + 1u) : (int32_t)(tries + 1u);
}

/* The air unit stops its frames for a change of width and starts them again: they come that much later from then on, us, +-5,
 * seldom 14 to 20, once 92 (measured 2026-12-24) */
static inline uint32_t fpvos_wide_stops(uint32_t from, uint32_t to) {
    if (from == to) return 0u;
    if (to == 5u) return from == 40u ? 204u : 193u;
    return to == 40u ? 128u : from == 40u ? 151u : 86u;
}

/* A change of width. The replies stay where they are in the cycle, but at 40 MHz the time ahead of them is 1,400 us shorter. So the
 * clock goes on, but for the stop: `tx` was to be the reply to the first burst at the new width; from it on the first one that is `least` ticks away or
 * more. `now`: ticks, 0 .. FPVOS_SCHED_WRAP. */
#define FPVOS_WIDE_SHORTER 172032u /* 1,400 us */
static inline uint32_t fpvos_wide_carry(uint32_t from, uint32_t to, uint32_t tx, uint32_t *frac, uint32_t now, uint32_t least) {
    fpvos_wide_shape s;
    (void)fpvos_wide_shape_of(to, &s);
    if (to == 40u && from != 40u) tx = fpvos_sched_sub(tx, FPVOS_WIDE_SHORTER);
    if (to != 40u && from == 40u) tx = (tx + FPVOS_WIDE_SHORTER) % FPVOS_SCHED_WRAP;
    tx = (tx + fpvos_wide_stops(from, to) * 12288u / 100u) % FPVOS_SCHED_WRAP;
    for (uint32_t i = 0u; i < 100u; i++) {
        const uint32_t away = fpvos_sched_sub(tx, now);
        if (away >= least && away < FPVOS_SCHED_WRAP / 2u) break;
        fpvos_sched_advance(&tx, frac, s.period_q8);
    }
    return tx;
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

/* The pilots are on the same tones again after FPVOS_PILOT_APART symbols: what the carrier turns in that time is known but for whole turns.
 * One turn, as a step: 1,716 Hz at 10 and 20 MHz of 11.2 and 22.4 MS/s, 3,431 at 40. */
static inline int32_t fpvos_wide_turn(const fpvos_wide_shape *s) { return (int32_t)(0xffffffffu / (FPVOS_PILOT_APART * s->symbol)); }

/* Bursts have stayed away and are searched for: with which carrier. `good`: the one while they came. Half a turn off a burst is not known
 * as the air unit's at all, one turn off it is, and says so itself: fpvos_wide_look(). So now and then the turn next to it, either side. */
static inline int32_t fpvos_wide_try(const fpvos_wide_shape *s, int32_t good, uint32_t tries) {
    return (tries & 3u) == 2u ? good + fpvos_wide_turn(s) : (tries & 3u) == 3u ? good - fpvos_wide_turn(s) : good;
}

/* fpvos_wide_look() tells turns apart up to three either way, and six of them are nearly a tone: no carrier goes that far at once. So the one
 * that is nearest to `good` is it. */
static inline int32_t fpvos_wide_near(const fpvos_wide_shape *s, int32_t good, int32_t step) {
    const int32_t turn = fpvos_wide_turn(s);
    while (step - good > 3 * turn) step -= 6 * turn;
    while (good - step > 3 * turn) step += 6 * turn;
    return step;
}

/* The air unit's oscillator sways when its motors shake it: in flight by 1 kHz and more, some hundred times a second, so within a burst
 * too. A symbol's pilots put its turn right, but not the tones that run into each other. So the carrier is measured from symbol to
 * symbol, and each job of the DSP gets the one that is due in its middle. */
#define FPVOS_SWAY_SYMS     27u
#define FPVOS_SWAY_POINTS   4u      /* the line through so many */
typedef struct {
    int32_t  step[FPVOS_SWAY_SYMS]; /* what each symbol was turned back by */
    int32_t  f[FPVOS_SWAY_POINTS];  /* measured last, against `base`; at so many half symbols: */
    int32_t  x[FPVOS_SWAY_POINTS];
    int32_t  base;
    uint32_t points;
} fpvos_sway;

static inline void fpvos_sway_begin(fpvos_sway *w, int32_t step) {
    w->base = step;
    w->points = 0u;
}
static inline void fpvos_sway_point(fpvos_sway *w, int32_t x, int32_t f) {
    const uint32_t i = w->points++ % FPVOS_SWAY_POINTS;
    w->x[i] = x;
    w->f[i] = f;
}
/* The carrier in the middle of the `n` symbols from k on */
static inline int32_t fpvos_sway_due(const fpvos_sway *w, uint32_t k, uint32_t n) {
    const int32_t m = (int32_t)(w->points < FPVOS_SWAY_POINTS ? w->points : FPVOS_SWAY_POINTS), at = (int32_t)(2u * k + n - 1u);
    int32_t x = 0, f = 0, xx = 0, xf = 0;
    if (!m) return w->base;
    for (int32_t i = 0; i < m; i++) x += w->x[i], f += w->f[i];
    f /= m;
    for (int32_t i = 0; i < m; i++) {
        const int32_t d = m * w->x[i] - x;
        xx += d * d;
        xf += d * ((w->f[i] - f) / 16);
    }
    return w->base + f + (m > 2 && xx ? xf / xx * 16 * (m * at - x) : 0);
}
/* Symbols k .. k + n - 1 are through, the data's from 3 on: from each to the next */
static inline void fpvos_sway_heard(fpvos_sway *w, const fpvos_wide_shape *s, const volatile uint32_t *num, uint32_t k, uint32_t n) {
    for (uint32_t i = k > 3u ? k : 4u; i < k + n; i++) {
        const volatile uint32_t *q = num + FPVOS_BURST_SUMS + 4u * (i - 3u), *p = q - 4;
        const int32_t a = (int32_t)p[0] >> 2, b = (int32_t)p[1] >> 2, u = (int32_t)q[0] >> 2, v = (int32_t)q[1] >> 2;
        const int64_t re = (int64_t)u * a + (int64_t)v * b, im = (int64_t)v * a - (int64_t)u * b;
        /* the DSP begins the turn anew with each window, so half a window's change shows already */
        const uint32_t due = (uint32_t)w->step[i] * s->symbol - (uint32_t)(w->step[i] - w->step[i - 1u]) * (s->fft / 2u);
        fpvos_sway_point(w, (int32_t)(2u * i - 1u), w->step[i] - w->base + (int32_t)((uint32_t)fpvos_angle(re, im) - due) / (int32_t)s->symbol);
    }
}
/* The header's: symbols 1 and 2 have one bit a tone, on one line with symbol 0's, so twice the turn is the carrier's. Up to a quarter of a
 * turn from one to the next, 2,570 Hz either way at 20 MHz. `said`: their rows by the channel, which goes out again. Returns 0 if they do not
 * show it. */
static inline int fpvos_sway_head(fpvos_sway *w, const fpvos_wide_shape *s, const volatile uint32_t *said) {
    const uint32_t n = 432u * s->m, look = 96u;
    for (uint32_t part = 0u; part < 2u; part++) {
        int64_t re = 0, im = 0, all = 0;
        for (uint32_t j = 0u; j < look; j++) {
            uint32_t i = j * (n / look) & ~1u;  /* symbol 0 has the even tones only, and the row leaves out the middle one */
            if (i >= n / 2u) i++;
            const uint32_t p = said[part * n + i], q = said[(part + 1u) * n + i];
            const int32_t a = (int16_t)(p & 0xffffu), b = (int32_t)p >> 16, u = (int16_t)(q & 0xffffu), v = (int32_t)q >> 16;
            const int32_t x = (u * (a / 2) + v * (b / 2)) >> 10, y = (v * (a / 2) - u * (b / 2)) >> 10;
            re += (int64_t)x * x - (int64_t)y * y;
            im += 2 * (int64_t)x * y;
            all += (int64_t)x * x + (int64_t)y * y;
        }
        const int64_t size = (re < 0 ? -re : re) + (im < 0 ? -im : im);
        if (all == 0 || 2 * size < all) return 0;
        fpvos_sway_point(w, (int32_t)(2u * part + 1u), w->step[0] - w->base + fpvos_angle(re, im) / 2 / (int32_t)s->symbol);
    }
    return 1;
}

/* What the DSP measured on a burst (FPVOS_BURST_* words) */
typedef struct {
    int      ours;
    int32_t  late;            /* behind its place, in our units */
    int32_t  step;            /* carrier offset left */
    int      half;            /* the windows were half a symbol early */
    int      sure;            /* it was read with nearly the right carrier */
    int      swayed;          /* the header showed the carrier: it need not be right ahead of a burst, the mean of many does */
} fpvos_wide_found;

/* How far behind its place, in our units, by symbol 0 alone: up to a quarter of a symbol either way */
static inline int32_t fpvos_wide_late(const fpvos_wide_track *t, const volatile uint32_t *num) {
    const int32_t slope = fpvos_angle((int32_t)num[FPVOS_BURST_SLOPE], (int32_t)num[FPVOS_BURST_SLOPE + 1]);
    const int32_t early = (int32_t)((t->at + t->s.fft / 2u) & 127u); /* by so much the windows began before their place */
    return -(slope >> (t->s.fft == 2048u ? 17 : 18)) - early;
}

/* What the carrier has turned between the data's windows, by what the symbols were turned back with */
static inline void fpvos_wide_way(const fpvos_wide_track *t, const fpvos_sway *w, uint32_t way[24]) {
    way[0] = 0u;
    for (uint32_t s = 1u; s < 24u; s++) {
        const uint32_t a = (uint32_t)(w ? w->step[s + 2u] : t->step), b = (uint32_t)(w ? w->step[s + 3u] : t->step);
        way[s] = way[s - 1u] + b * t->s.symbol - (b - a) * (t->s.fft / 2u) - (uint32_t)((int32_t)(b - a) / 2) * t->s.symbol;
    }
}
static inline void fpvos_wide_back(uint32_t way, int32_t *c, int32_t *d) {
    fpvos_turn(0u - way, c, d);
    *c >>= 15, *d >>= 15;
}

/* `w`: each symbol's own carrier, 0: all had t->step. What is found is against t->step either way. */
static inline fpvos_wide_found fpvos_wide_look(const fpvos_wide_track *t, const volatile uint32_t *num, const fpvos_sway *w) {
    fpvos_wide_found f = { 0, 0, 0, 0, 0, 0 };
    int few = 0;
    int64_t re = 0, im = 0, all = 0, alike = 0, re1 = 0, im1 = 0, all1 = 0;
    const uint32_t apart = FPVOS_PILOT_APART * t->s.symbol;
    int32_t c, d;
    uint32_t way[24];
    fpvos_wide_way(t, w, way);
    for (uint32_t s = 0u; s + FPVOS_PILOT_APART < 24u; s++) {
        fpvos_wide_back(way[s + FPVOS_PILOT_APART] - way[s], &c, &d);
        const volatile uint32_t *p = num + FPVOS_BURST_SUMS + 4u * s, *q = p + 4u * FPVOS_PILOT_APART;
        const int32_t a = (int32_t)p[0] >> 2, b = (int32_t)p[1] >> 2, x = (int32_t)q[0] >> 2, y = (int32_t)q[1] >> 2; /* 96 pilots */
        const int64_t r = ((int64_t)x * a + (int64_t)y * b) >> 12, i = ((int64_t)y * a - (int64_t)x * b) >> 12;
        re += r * c - i * d;
        im += r * d + i * c;
        all += ((int64_t)a * a + (int64_t)b * b + (int64_t)x * x + (int64_t)y * y) >> 13;
    }
    f.step = fpvos_angle(re, im) / (int32_t)apart;
    /* Whole turns more: symbols next to each other with their pilots on the same half of the tones, even or odd, show them, a sixth of a turn
     * each. Not on the same tones, so only for this. (Until 2026-12-25 they were not looked for. Two turns off and half a symbol early,
     * each hid the other: every burst was the air unit's, none could be read, up to 4 s without a picture.) */
    for (uint32_t s = 0u; s + 1u < 24u; s++) {
        if (fpvos_wide_odd(s) != fpvos_wide_odd(s + 1u)) continue;
        fpvos_wide_back(way[s + 1u] - way[s], &c, &d);
        const volatile uint32_t *p = num + FPVOS_BURST_SUMS + 4u * s, *q = p + 4u;
        const int32_t a = (int32_t)p[0] >> 2, b = (int32_t)p[1] >> 2, u = (int32_t)q[0] >> 2, v = (int32_t)q[1] >> 2;
        const int64_t r = ((int64_t)u * a + (int64_t)v * b) >> 12, i = ((int64_t)v * a - (int64_t)u * b) >> 12;
        re1 += r * c - i * d;
        im1 += r * d + i * c;
        all1 += ((int64_t)a * a + (int64_t)b * b + (int64_t)u * u + (int64_t)v * v) >> 13;
    }
    int64_t x1 = re1 >> 15, y1 = im1 >> 15, size1 = all1;
    while (size1 >= (1 << 28)) x1 >>= 1, y1 >>= 1, size1 >>= 1;
    int64_t x = re >> 15, y = im >> 15, size = all;
    while (size >= (1 << 28)) x >>= 1, y >>= 1, size >>= 1;
    int turned_alike = size > 0 && 100 * (x * x + y * y) > 49 * size * size; /* 0.7 */
    if (w && !turned_alike && size1 > 0 && 100 * (x1 * x1 + y1 * y1) > 49 * size1 * size1) { /* it sways so fast that only neighbours show it */
        turned_alike = few = 1;
        f.step = fpvos_angle(re1, im1) / (int32_t)t->s.symbol;
    } else if (4 * (x1 * x1 + y1 * y1) > size1 * size1) { /* 0.5 */
        const int64_t more = (int64_t)(int32_t)((uint32_t)fpvos_angle(re1, im1) - (uint32_t)f.step * t->s.symbol) * FPVOS_PILOT_APART;
        const int64_t turns = (more + 0x80000000ll) >> 32, rest = more - turns * 0x100000000ll;
        if (rest < 0x40000000ll && rest > -0x40000000ll) f.step += (int32_t)turns * fpvos_wide_turn(&t->s); /* clearly one of them */
    }
    /* Symbol 0 is on the even tones only, so it is the same again after half its length, and what is on the air ahead of it goes on
     * like that: it fits half a symbol early too. Then the odd tones are turned round against the even ones, and with them the pilots
     * of the symbols that have them there. */
    for (uint32_t s = 0u; s + 1u < 24u; s++) {
        if (fpvos_wide_odd(s) == fpvos_wide_odd(s + 1u)) continue;
        fpvos_wide_back(way[s + 1u] - way[s] + (uint32_t)f.step * t->s.symbol, &c, &d);
        const volatile uint32_t *p = num + FPVOS_BURST_SUMS + 4u * s, *q = p + 4u;
        const int32_t a = (int32_t)p[0] >> 2, b = (int32_t)p[1] >> 2, u = (int32_t)q[0] >> 2, v = (int32_t)q[1] >> 2;
        alike += (((int64_t)u * a + (int64_t)v * b) >> 12) * c - (((int64_t)v * a - (int64_t)u * b) >> 12) * d;
    }
    f.ours = turned_alike && FPVOS_SYM0_FITS((int32_t)num[FPVOS_BURST_ALONG], (int32_t)num[FPVOS_BURST_ALL]);
    f.late = fpvos_wide_late(t, num);
    f.half = f.ours && alike < 0;
    if (f.half) f.late += (int32_t)(8u * t->s.fft);
    if (w) {
        for (uint32_t s = 3u; s < FPVOS_SWAY_SYMS; s++) f.step += (w->step[s] - t->step) / 24;
        f.swayed = 1;
    }
    const int32_t half = fpvos_wide_turn(&t->s) / 2;
    f.sure = f.ours && !few && f.step <= half && f.step >= -half;
    if (few) f.step = f.step > half ? half : f.step < -half ? -half : f.step; /* no leap on such a burst's word: it can have jumped in its middle */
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
        const int32_t half = fpvos_wide_turn(&t->s) / 2 * (f->swayed ? 3 : 1);
        t->step += guess || f->step > half || f->step < -half ? f->step : f->step / 8; /* whole turns at once */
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

/* The time for the error correction, asked for anew before each job of two pairs. Of the `left` us until the next burst the first half may
 * have all but the second half's symbols and a pass for each of its pairs, which is what most take. It was half of what was left, each time again,
 * so a half burst that could not be saved took nearly all: the second got no pass, and the next burst came before we were done (flight of 2026-12-25). */
static inline int32_t fpvos_wide_first(int32_t left, int32_t symbols, uint32_t pairs, int32_t pair_us, int32_t pass_us) {
    return left - symbols - (int32_t)pairs * (pair_us + pass_us);
}
/* And the passes that fit into it, with `pairs` still to come */
static inline uint32_t fpvos_wide_passes(int32_t left, uint32_t pairs, uint32_t most, int32_t pair_us, int32_t pass_us) {
    const int32_t n = (left - (int32_t)pairs * pair_us) / pass_us;
    return n < 0 ? 0u : (uint32_t)n > most ? most : (uint32_t)n;
}

#endif
