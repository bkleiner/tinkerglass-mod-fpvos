/*
 * fpvos_panel.h — locks the panel to the camera: one refresh a picture, just after pictures are usually ready.
 *
 * By itself the panel runs at 100 Hz and takes the newest picture there is: at 90 pictures a second some are never seen
 * and the others wait 0..10 ms. Here the panel gets the camera's rate, and each picture the refresh that belongs to the
 * time it was captured at. It is on the panel a fixed time L after that, whether it was ready early or just in time.
 *
 * When refreshes come can only be chosen by switching the panel's output off and on (panel_out.h), which costs two or
 * three of them. So it is done at the start, and again only once the two have drifted apart.
 *
 * Capture times are the air unit's clock, all else is ours. Nothing has to know how they differ: L contains it.
 * Pure logic with no I/O or clock, for the host test. Times in us.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_PANEL_H
#define FPVOS_PANEL_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#define FPVOS_PANEL_CLOCK   237.6    /* pixels a us */
#define FPVOS_PANEL_H_MIN   2135     /* pixels in a row, blanking included: as DJI has it at 100 Hz */
#define FPVOS_PANEL_V_MIN   1112     /* rows: the same */
#define FPVOS_PANEL_V_MAX   1320     /* mods/analog went up to that. So 85 to 99 pictures a second */
#define FPVOS_PANEL_PART    0.95     /* so many of the pictures are to be in time */
#define FPVOS_PANEL_SPARE   300.0    /* and by so much */
#define FPVOS_PANEL_SPREAD  1.25     /* locked only while they come within so many periods: not so when the link has just begun */
#define FPVOS_PANEL_RING    512u     /* pictures of the last ... */
#define FPVOS_PANEL_WINDOW  5e6      /* ... 5 s */
#define FPVOS_PANEL_FIRST   5        /* good seconds before it is locked, and bad ones before it is locked anew */
#define FPVOS_PANEL_EVERY   30e6     /* not more often, */
#define FPVOS_PANEL_SOON    10e6     /* but once after so long: the link is often at its full width only then */
#define FPVOS_PANEL_LATE    700.0    /* off by so much: refreshes too early, */
#define FPVOS_PANEL_SLOW    2500.0   /* or too late */
#define FPVOS_PANEL_SKEW    15e6     /* watched for so long, the drift says how far the rate is off */

typedef struct {
    double nominal;                  /* the camera's period, by its rate */
    double period;                   /* the one wanted, corrected by what was seen */
    double lead;                     /* a picture must be ready so long before the refresh */
    double part;                     /* FPVOS_PANEL_PART */
    int    h, v;                     /* the timing for it */

    struct { double t, gap; } pic[FPVOS_PANEL_RING]; /* ready at, that less the capture time */
    uint32_t n;
    double last;                     /* capture time of the last one, 0: none */
    double second;                   /* when the current second began */
    int    in_second, odd;           /* pictures in it; not a whole number of periods after the one before */
    int    good, bad;                /* seconds in a row */

    int    want;                     /* set the timing, and have refreshes begin at `at` + k * period */
    double at, want_latency;
    int    locked, locks;            /* it is; how often it was */
    double latency;                  /* L */
    double refresh;                  /* a recent one */
    int    strange;                  /* refreshes in a row that are not where they should be */
    int    seen, early;              /* refreshes since the last fpvos_panel_astray(), and how many came too early */
    double since;                    /* locked then */
    double off;                      /* at the last look: a picture waits so much longer than it would have to */
    double phase, drift, drift_t;    /* refreshes against the pictures: now, how far they moved, and since when */
} fpvos_panel;

static inline double fpvos_panel_period(int h, int v) { return (double)h * v / FPVOS_PANEL_CLOCK; }

/* Close to the period, and rows rather short, for they light one after the other. Returns -1 if it is outside of what was tried. */
static inline int fpvos_panel_timing(double period, int *h, int *v) {
    const double all = period * FPVOS_PANEL_CLOCK;
    double best = 1e9;
    for (int i = FPVOS_PANEL_H_MIN; i < FPVOS_PANEL_H_MIN + 60; i++) {
        const int rows = (int)floor(all / i + 0.5);
        if (rows < FPVOS_PANEL_V_MIN || rows > FPVOS_PANEL_V_MAX) continue;
        const double ppm = fabs((double)rows * i / all - 1.0) * 1e6, cost = ppm + (i - FPVOS_PANEL_H_MIN) * 0.05;
        if (cost < best) { best = cost; *h = i; *v = rows; }
    }
    return best < 100.0 ? 0 : -1;
}

/* `fps`: the camera's. Returns -1 if the panel cannot run at that. */
static inline int fpvos_panel_init(fpvos_panel *p, unsigned fps, double lead) {
    memset(p, 0, sizeof *p);
    if (!fps) return -1;
    p->nominal = p->period = 1e6 / fps;
    p->lead = lead;
    p->part = FPVOS_PANEL_PART;
    return fpvos_panel_timing(p->period, &p->h, &p->v);
}

/* The gap that `part` of the pictures of the last seconds stayed below */
static inline double fpvos_panel_gap(const fpvos_panel *p, double part, double now) {
    double s[FPVOS_PANEL_RING];
    const uint32_t have = p->n < FPVOS_PANEL_RING ? p->n : FPVOS_PANEL_RING;
    int n = 0;
    for (uint32_t i = 0; i < have; i++) {
        if (now - p->pic[i].t > FPVOS_PANEL_WINDOW) continue;
        const double x = p->pic[i].gap;
        int k = n++;
        for (; k > 0 && s[k - 1] > x; k--) s[k] = s[k - 1];
        s[k] = x;
    }
    return n ? s[(int)((n - 1) * part)] : 0.0;
}

static inline void fpvos_panel_ask(fpvos_panel *p, double latency) {
    p->want = 1;
    p->want_latency = latency;
    p->at = p->last + latency;
    p->bad = 0;
}

/* Once a second */
static inline void fpvos_panel_look(fpvos_panel *p, double now) {
    const int ok = p->in_second > 0.4e6 / p->nominal && /* not every picture has its time */ p->odd * 10 <= p->in_second;
    p->in_second = p->odd = 0;
    p->good = ok ? p->good + 1 : 0;
    if (!ok || p->want) return;
    const double late = fpvos_panel_gap(p, p->part, now), needs = late + p->lead + FPVOS_PANEL_SPARE;
    if (!p->locked) {
        if (p->good >= FPVOS_PANEL_FIRST && late - fpvos_panel_gap(p, 0.05, now) < FPVOS_PANEL_SPREAD * p->nominal) fpvos_panel_ask(p, needs);
        return;
    }
    const double e = remainder(p->refresh - p->last - p->latency, p->period), phase = p->refresh - p->last - fpvos_panel_gap(p, 0.1, now);
    p->off = p->latency + e - needs;
    /* whole refreshes: that needs no new start */
    const double whole = p->off >= p->period || p->off < -p->period ? floor(p->off / p->period) * p->period : 0.0;
    p->latency -= whole;
    p->off -= whole;
    if (p->drift_t != 0.0) p->drift += remainder(phase - p->phase, p->period);
    else if (now - p->since > FPVOS_PANEL_WINDOW) p->drift_t = now;
    p->phase = phase;
    p->bad = p->off < -FPVOS_PANEL_LATE || p->off > FPVOS_PANEL_SLOW ? p->bad + 1 : 0;
    if (p->bad < FPVOS_PANEL_FIRST || now - p->since < (p->locks == 1 ? FPVOS_PANEL_SOON : FPVOS_PANEL_EVERY)) return;
    if (p->drift_t != 0.0 && now - p->drift_t > FPVOS_PANEL_SKEW) {
        const double period = fpvos_panel_period(p->h, p->v) * (1.0 - p->drift / (now - p->drift_t));
        if (fabs(period / p->nominal - 1.0) < 300e-6 && fpvos_panel_timing(period, &p->h, &p->v) == 0) p->period = period;
    }
    fpvos_panel_ask(p, needs);
}

/* A picture captured at `capture` is ready at `now` */
static inline void fpvos_panel_picture(fpvos_panel *p, double capture, double now) {
    const double d = capture - p->last;
    if (p->last != 0.0 && (d <= 0.0 || d > 1e6)) { /* the air unit started anew, or a long break */
        p->n = 0u;
        p->last = 0.0;
        p->good = p->bad = p->want = p->locked = p->locks = p->in_second = p->odd = 0;
    }
    if (p->last != 0.0 && fabs(remainder(d, p->nominal)) > 1000.0) p->odd++;
    if (p->last == 0.0) p->second = now;
    p->last = capture;
    p->pic[p->n % FPVOS_PANEL_RING].t = now;
    p->pic[p->n % FPVOS_PANEL_RING].gap = now - capture;
    if (++p->n >= 2u * FPVOS_PANEL_RING) p->n -= FPVOS_PANEL_RING;
    p->in_second++;
    if (now - p->second < 1e6) return;
    p->second = now;
    fpvos_panel_look(p, now);
}

/* What was wanted is done: a refresh begins, or began, at `refresh` */
static inline void fpvos_panel_done(fpvos_panel *p, double refresh, double now) {
    if (!p->want) return; /* the air unit started anew meanwhile */
    p->want = 0;
    p->locked = 1;
    p->locks++;
    p->latency = p->want_latency;
    p->refresh = refresh;
    p->since = now;
    p->strange = p->seen = p->early = 0;
    p->drift = p->drift_t = 0.0;
}

/* A refresh was seen at t. Wake-ups come late now and then, the rhythm does not change: only many in a row elsewhere say
 * that it is another. */
static inline void fpvos_panel_refresh(fpvos_panel *p, double t) {
    if (!p->locked) return;
    const double T = fpvos_panel_period(p->h, p->v), k = floor((t - p->refresh) / T + 0.5), e = t - p->refresh - k * T;
    p->seen++;
    if (fabs(e) < 1500.0) {
        p->refresh += k * T + e * (e < 0.0 ? 0.3 : 0.03);
        p->strange = 0;
        return;
    }
    p->early += e < 0.0;
    if (++p->strange < 20) return;
    p->refresh = t;
    p->strange = 0;
}

/* Every second or so: does the panel refresh at another rate than it was set to? Then the same is wanted again.
 * Only early ones count, some 36 % then: we are often woken late, but never early. */
static inline int fpvos_panel_astray(fpvos_panel *p) {
    const int astray = p->locked && !p->want && p->seen >= 40 && p->early * 5 > p->seen;
    p->seen = p->early = 0;
    if (astray) fpvos_panel_ask(p, p->latency);
    return astray;
}

/* The first refresh after t */
static inline double fpvos_panel_next(const fpvos_panel *p, double t) {
    const double T = fpvos_panel_period(p->h, p->v);
    return p->refresh + (floor((t - p->refresh) / T) + 1.0) * T;
}

/* Is it time for the picture captured then, at this refresh? As far from its neighbours' as can be: drift does no harm. */
static inline int fpvos_panel_due(const fpvos_panel *p, double capture, double refresh) {
    return capture + p->latency <= refresh + p->period / 2.0;
}

#endif /* FPVOS_PANEL_H */
