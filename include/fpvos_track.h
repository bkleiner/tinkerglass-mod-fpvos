/* Keeps the DSP on the air unit's bursts: from what it has measured on one (FPVOS_NUM_*), where the next is due and how far
 * the carrier is off. Whole numbers only: it runs on the bridge; the receiver and the host tests run the same code.
 * Phases are in 1/2^32 of a turn; a carrier offset is the phase it adds per sample at 5.6 MS/s, so 2^23 is one tone. */
#ifndef FPVOS_TRACK_H
#define FPVOS_TRACK_H

#include "fpvos_bins_sched.h"
#include "fpvos_tx_sched.h"

#ifndef FPVOS_TRACK_FN
#define FPVOS_TRACK_FN      static inline /* (the bridge is short of room) */
#endif
#define FPVOS_STEP_TONE     (1 << 23)
#define FPVOS_TRACK_TOL     33554     /* 0.004 tones the offset may be away from the table's */
#define FPVOS_TRACK_FAR     (4 * FPVOS_TRACK_TOL)
#define FPVOS_TRACK_JUMP    (16 * 4096) /* a burst moves the next one by an eighth of its delay, up to this one */
#define FPVOS_PILOT_SYMS    (FPVOS_BINS_SYMS - 3)
#define FPVOS_PILOT_APART   6         /* symbols, after which the pilots are on the same tones again */

/* cos and sin of a phase, 2^30 is 1 */
FPVOS_TRACK_FN void fpvos_turn(uint32_t phase, int32_t *c, int32_t *s) {
#define FPVOS_MUL30(a, b) ((int32_t)(((int64_t)(a) * (b)) >> 30))
    const uint32_t oct = phase >> 29, part = phase & 0x1fffffffu, x = (oct & 1u) ? 0x20000000u - part : part;
    const int32_t a = (int32_t)(((uint64_t)x * 0xc90fdaa2u) >> 31), z = FPVOS_MUL30(a, a); /* radians, up to pi / 4 */
    int32_t sn = 178956971 - FPVOS_MUL30(z, 8947849 - FPVOS_MUL30(z, 213044)); /* 1/3!, 1/5!, 1/7! */
    int32_t cs = 536870912 - FPVOS_MUL30(z, 44739243 - FPVOS_MUL30(z, 1491308 - FPVOS_MUL30(z, 26631))); /* 1/2!, 1/4!, 1/6!, 1/8! */
    sn = a - FPVOS_MUL30(a, FPVOS_MUL30(z, sn));
    cs = (1 << 30) - FPVOS_MUL30(z, cs);
    if (((oct + 1u) >> 1) & 1u) { const int32_t t = sn; sn = cs; cs = t; }
    *c = (oct >= 2u && oct < 6u) ? -cs : cs;
    *s = oct >= 4u ? -sn : sn;
}

/* The phase of a sum */
FPVOS_TRACK_FN int32_t fpvos_angle(int64_t re, int64_t im) {
    static const int32_t turn[20] = { 536870912, 316933406, 167458907, 85004756, 42667331, 21354465, 10679838, 5340245, 2670163, 1335087,
                                      667544, 333772, 166886, 83443, 41722, 20861, 10430, 5215, 2608, 1304 };
    uint32_t phase = 0u;
    if (re == 0 && im == 0) return 0;
    if (re < 0) {
        re = -re;
        im = -im;
        phase = 0x80000000u;
    }
    while (re >= (1 << 28) || im >= (1 << 28) || im < -(1 << 28)) re >>= 1, im >>= 1;
    int32_t x = (int32_t)re, y = (int32_t)im;
    while (x < (1 << 27) && y < (1 << 27) && y > -(1 << 27)) x *= 2, y *= 2;
    for (int i = 0; i < 20; i++) {
        const int32_t dx = y >> i, dy = x >> i;
        if (y > 0) x += dx, y -= dy, phase += (uint32_t)turn[i];
        else x -= dx, y += dy, phase -= (uint32_t)turn[i];
    }
    return (int32_t)phase;
}

FPVOS_TRACK_FN uint32_t fpvos_turn16(uint32_t phase, int32_t size) { /* as the DSP takes it: im << 16 | re */
    int32_t c, s;
    fpvos_turn(phase, &c, &s);
    c = (int32_t)(((int64_t)c * size + (1 << 29)) >> 30);
    s = (int32_t)(((int64_t)s * size + (1 << 29)) >> 30);
    return ((uint32_t)c & 0xffffu) | (uint32_t)s << 16;
}

/* Word i of the part of the DSP's table that hangs on the carrier offset. FPVOS_TAB_TURN: the resampler's last turn, one of 35,
 * and the offset, conjugated, for a sample's place in the cycle. FPVOS_TAB_LEAD: that starts anew with each window; what is
 * missing between the header symbols, conjugated, halved. */
FPVOS_TRACK_FN uint32_t fpvos_tab_word(int32_t step, uint32_t i) {
    if (i < FPVOS_BINS_TURN) return fpvos_turn16((uint32_t)step * i - ((i % 35u) * 96u / 35u << 27), 32767);
    if (i < FPVOS_TAB_LEAD || i >= FPVOS_TAB_LEAD + 105u) return 0u;
    i -= FPVOS_TAB_LEAD;
    return fpvos_turn16((uint32_t)step * (i / 35u * FPVOS_BINS_SYMBOL - i % 35u), 16384);
}

/* What the DSP measured on a burst, block by block */
typedef struct {
    uint32_t got;                 /* symbols, a bit each */
    int32_t  c[FPVOS_PILOT_SYMS][2];
    uint8_t  place[FPVOS_PILOT_SYMS];
    int32_t  head[FPVOS_NUM_HEAD_WORDS]; /* from FPVOS_NUM_HEAD on */
} fpvos_burst;

typedef struct {
    int      whole;               /* enough of its symbols came */
    int      ours;                /* symbol 0 and the pilots are the air unit's */
    int32_t  late;                /* samples / 4096 behind its window */
    int32_t  step;                /* the carrier offset the table has left in it */
} fpvos_burst_found;

/* Another block of it: symbols k .. k + count - 1, the first one's window at `place` in the cycle of 35 */
FPVOS_TRACK_FN void fpvos_burst_add(fpvos_burst *b, const volatile uint32_t *num, uint32_t k, uint32_t count, uint32_t place) {
    if (k == 0u) b->got = 0u;
    for (uint32_t n = 0u; n < count; n++, place = (place + FPVOS_BINS_SYMBOL) % 35u) {
        const uint32_t s = k + n;
        b->got |= 1u << s;
        if (s == 2u) for (uint32_t i = 0u; i < FPVOS_NUM_HEAD_WORDS; i++) b->head[i] = (int32_t)num[FPVOS_NUM_HEAD + i];
        if (s < 3u) continue;
        b->c[s - 3u][0] = (int32_t)num[3u * n];
        b->c[s - 3u][1] = (int32_t)num[3u * n + 1u];
        b->place[s - 3u] = (uint8_t)place;
    }
}

/* How far a burst is behind its window, samples / 4096, by symbol 0; `head`: as fpvos_burst's */
FPVOS_TRACK_FN int32_t fpvos_track_late(const int32_t *head) {
    return -(fpvos_angle(head[FPVOS_NUM_SLOPE - FPVOS_NUM_HEAD], head[FPVOS_NUM_SLOPE + 1 - FPVOS_NUM_HEAD]) >> 11);
}

/* `step`: the table's */
FPVOS_TRACK_FN fpvos_burst_found fpvos_burst_end(const fpvos_burst *b, int32_t step) {
    fpvos_burst_found f = { 0, 0, 0, 0 };
    int64_t re = 0, im = 0, all = 0;
    uint32_t n = 0u;
    for (uint32_t s = 0u; s < FPVOS_BINS_SYMS; s++) n += b->got >> s & 1u;
    f.whole = 4u * n >= 3u * FPVOS_BINS_SYMS;
    if ((b->got & 7u) != 7u) return f;
    for (uint32_t s = 0u; s + FPVOS_PILOT_APART < FPVOS_PILOT_SYMS; s++) {
        const int32_t *p = b->c[s], *q = b->c[s + FPVOS_PILOT_APART];
        if (~(b->got >> (s + 3u)) & (1u | 1u << FPVOS_PILOT_APART)) continue;
        int64_t r = (int64_t)q[0] * p[0] + (int64_t)q[1] * p[1], i = (int64_t)q[1] * p[0] - (int64_t)q[0] * p[1];
        /* The table started anew with each window */
        int32_t c, d;
        fpvos_turn(0u - (uint32_t)step * (uint32_t)(FPVOS_PILOT_APART * FPVOS_BINS_SYMBOL - (b->place[s + FPVOS_PILOT_APART] - b->place[s])), &c, &d);
        r >>= 12, i >>= 12, c >>= 15, d >>= 15; /* 2 x 40 bits at most */
        re += r * c - i * d;
        im += r * d + i * c;
        all += ((int64_t)p[0] * p[0] + (int64_t)p[1] * p[1] + (int64_t)q[0] * q[0] + (int64_t)q[1] * q[1]) >> 13;
    }
    const int32_t *h = b->head;
    /* All of the pilots turned alike, whichever way: the carrier may be off by up to 0.07 tones, f.step says by how much */
    int64_t x = re >> 15, y = im >> 15, size = all;
    while (size >= (1 << 28)) x >>= 1, y >>= 1, size >>= 1;
    f.ours = size > 0 && 100 * (x * x + y * y) > 49 * size * size /* 0.7 */ &&
             FPVOS_SYM0_FITS(h[FPVOS_NUM_ALONG - FPVOS_NUM_HEAD], h[FPVOS_NUM_ALL - FPVOS_NUM_HEAD]);
    f.step = fpvos_angle(re, im) / (FPVOS_PILOT_APART * FPVOS_BINS_SYMBOL);
    f.late = fpvos_track_late(h);
    return f;
}

/* The bridge's part: after each burst the next one's place, and the offset for the DSP's table */
typedef struct {
    int32_t  table, step;         /* the offset in the DSP's table, and the one it should have */
    uint32_t taken, missed;       /* bursts since the order; the last ones in a row that were not the air unit's */
    fpvos_burst b;
} fpvos_track;

/* The host has ordered anew */
FPVOS_TRACK_FN void fpvos_track_start(fpvos_track *t, int32_t step) {
    t->step = step;
    t->taken = t->missed = 0u;
}

/* `s` has gone past the burst already (its next symbol is 0) */
FPVOS_TRACK_FN void fpvos_track_burst(fpvos_track *t, fpvos_bins_sched *s) {
    const fpvos_burst_found f = fpvos_burst_end(&t->b, t->table);
    t->b.got = 0u;
    if (!f.whole || !f.ours) {
        t->missed++;
        return;
    }
    t->missed = 0u;
    t->taken++;
    int32_t e = f.late - ((s->pos - s->period) & (FPVOS_BINS_ONE - 1)); /* its window began at a whole sample */
    e = e > FPVOS_TRACK_JUMP ? FPVOS_TRACK_JUMP : e < -FPVOS_TRACK_JUMP ? -FPVOS_TRACK_JUMP : e;
    s->pos += e / 8;
    s->period += e / 256;
    if (f.step > FPVOS_TRACK_FAR || f.step < -FPVOS_TRACK_FAR) t->step = t->table + f.step; /* it was a guess */
    else t->step += (t->table + f.step - t->step) / 8;
}

/* Is the DSP to get a new table (t->step)? Only between two bursts. */
FPVOS_TRACK_FN int fpvos_track_retune(const fpvos_track *t) {
    const int32_t d = t->step - t->table;
    return d > FPVOS_TRACK_TOL || d < -FPVOS_TRACK_TOL;
}

/* The radio's ticks (122.88 MHz) / 256 in so many samples / 4096 */
FPVOS_TRACK_FN int32_t fpvos_track_ticks(int32_t samples) { return samples / 35 * 48 + samples % 35 * 48 / 35; }

/* A time in ticks / 256, up to half a FPVOS_SCHED_WRAP either way, modulo the period: 0 .. period - 1 */
FPVOS_TRACK_FN int32_t fpvos_track_mod(int64_t t, int32_t period) {
    const int64_t wrap = (int64_t)FPVOS_SCHED_WRAP << 8;
    if (t >= wrap / 2) t -= wrap;
    if (t < -(wrap / 2)) t += wrap;
    t += (int64_t)period << 7;
    int64_t p = (int64_t)period * 256; /* (the bridge has no 64-bit division) */
    for (int i = 0; i < 9; i++, p >>= 1) if (t >= p) t -= p;
    return (int32_t)t;
}

/* Is no burst on air at tick `now`, with 60 us to spare on both sides? `block` as below, of a block not long before. */
#define FPVOS_TRACK_BURST  (FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL / 35 * 768) /* ticks */
#define FPVOS_TRACK_SPARE  7373
FPVOS_TRACK_FN int fpvos_track_pause(const fpvos_bins_sched *s, uint32_t block, uint32_t now) {
    const int32_t period = fpvos_track_ticks(s->period), at = fpvos_track_mod(((int64_t)now - block) * 256 - fpvos_track_ticks(s->pos), period) >> 8;
    return at > FPVOS_TRACK_BURST + FPVOS_TRACK_SPARE && at < (period >> 8) - FPVOS_TRACK_SPARE;
}

/* The replies go out a fixed time after the bursts. `block`: the tick (0 .. FPVOS_SCHED_WRAP) of the first sample of the block
 * `s` is at. From the start of one reply, as the host has worked it out: how long after a burst's window, in ticks / 256. */
FPVOS_TRACK_FN int32_t fpvos_track_reply_after(const fpvos_bins_sched *s, uint32_t block, uint32_t tx, uint32_t frac) {
    return fpvos_track_mod(((int64_t)tx - block) * 256 + frac - fpvos_track_ticks(s->pos), fpvos_track_ticks(s->period));
}

/* And back: the reply nearest to `near` (the next one to go out: none is left out or sent twice) */
FPVOS_TRACK_FN uint32_t fpvos_track_reply(const fpvos_bins_sched *s, uint32_t block, int32_t after, uint32_t near, uint32_t *frac) {
    const int32_t period = fpvos_track_ticks(s->period), half = period / 2;
    const int64_t wrap = (int64_t)FPVOS_SCHED_WRAP << 8;
    int64_t t = (int64_t)near * 256 - half + fpvos_track_mod(((int64_t)block - near) * 256 + fpvos_track_ticks(s->pos) + after + half, period);
    if (t >= wrap) t -= wrap;
    if (t < 0) t += wrap;
    *frac = (uint32_t)t & 0xffu;
    return (uint32_t)(t >> 8);
}

/* From a reply's time back to its burst's window: samples / 4096 behind the block's first one, 0 .. period */
FPVOS_TRACK_FN int32_t fpvos_track_place(uint32_t block, int32_t after, uint32_t tx, uint32_t frac, int32_t period) {
    const int32_t t = fpvos_track_mod(((int64_t)tx - block) * 256 + frac - after, fpvos_track_ticks(period));
    return t / 48 * 35 + t % 48 * 35 / 48;
}

#endif
