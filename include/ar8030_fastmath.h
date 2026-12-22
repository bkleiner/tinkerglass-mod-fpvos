/*
 * ar8030_fastmath.h — Branch-free single-precision sincos/atan2 for the receive path.
 *
 * libm's calls dominate the demodulator on the goggles' Cortex-A55; these are accurate to about
 * 1e-6 and written so that clang vectorizes loops over them. Polynomials from apoorv1in/fpvDROID
 * native/ar8030/fastmath.h (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_FASTMATH_H
#define FPVOS_AR8030_FASTMATH_H

#include <math.h>
#include <stdint.h>

/* Lets float sums be reordered (and so vectorized) in the enclosing block. */
#ifdef __clang__
#define AR8030_FP_REASSOC _Pragma("clang fp reassociate(on)")
#else
#define AR8030_FP_REASSOC
#endif

/* sin and cos of `a` radians, |a| up to a few thousand. */
static inline void ar8030_fast_sincos(float a, float *s, float *c) {
    float k = nearbyintf(a * 0.63661977236758134f);
    float r = (a - k * 1.5703125f) - k * 4.83826794897e-4f; /* |r| <= pi/4 */
    float r2 = r * r;
    float sn = r * (1.0f + r2 * (-1.0f / 6 + r2 * (1.0f / 120 + r2 * (-1.0f / 5040 + r2 * (1.0f / 362880)))));
    float cs = 1.0f + r2 * (-0.5f + r2 * (1.0f / 24 + r2 * (-1.0f / 720 + r2 * (1.0f / 40320))));
    int32_t q = (int32_t)k;
    float ss = (q & 1) ? cs : sn;
    float cc = (q & 1) ? sn : cs;
    *s = (q & 2) ? -ss : ss;
    *c = ((q + 1) & 2) ? -cc : cc;
}

/* The same for |a| up to about half a radian (error < 2e-6). */
static inline void ar8030_small_sincos(float a, float *s, float *c) {
    float a2 = a * a;
    *s = a * (1.0f + a2 * (-1.0f / 6 + a2 * (1.0f / 120)));
    *c = 1.0f + a2 * (-0.5f + a2 * (1.0f / 24 + a2 * (-1.0f / 720)));
}

/* atan2(y, x); 0 for the origin. */
static inline float ar8030_fast_atan2(float y, float x) {
    float ax = fabsf(x), ay = fabsf(y);
    float hi = ax > ay ? ax : ay, lo = ax > ay ? ay : ax;
    float t = lo / (hi > 0.0f ? hi : 1.0f);
    float u = (t * 1.73205080756888f - 1.0f) / (1.73205080756888f + t); /* tan(atan(t) - pi/6) */
    int big = t > 0.26794919243112f;
    float base = big ? 0.52359877559830f : 0.0f;
    t = big ? u : t;
    float t2 = t * t;
    float r = base + t * (1.0f + t2 * (-1.0f / 3 + t2 * (1.0f / 5 + t2 * (-1.0f / 7 + t2 * (1.0f / 9 + t2 * (-1.0f / 11))))));
    r = ay > ax ? 1.57079632679490f - r : r;
    r = x < 0.0f ? 3.14159265358979f - r : r;
    return y < 0.0f ? -r : r;
}

#endif /* FPVOS_AR8030_FASTMATH_H */
