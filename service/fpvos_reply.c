/*
 * fpvos_reply.c — makes the uplink burst from its contents. See fpvos_reply.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_reply.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ar8030_phy.h"
#include "open8030_mac.h"

/* All at the air interface's own rate: the transmitter resamples it (ar8030_s2_txdfe_rate()). */
#define N_FFT      512
#define N_CP       32
#define N_SYM      (N_FFT + N_CP)
#define N_SHORT    512                   /* 4 periods of 128 */
#define LEAD       28                    /* 5 us */
#define N_BURST    (N_SHORT + 2 * N_FFT + (int)FPVOS_REPLY_SYMBOLS * N_SYM)
_Static_assert(LEAD + N_BURST <= (int)FPVOS_REPLY_OUT_SAMPLES, "room for the burst");
#define DATA_TONES 192                   /* without the pilots */
#define SIGN_LEN   2047
#define SIGN_AT    218                   /* where the uplink's tone signs start in the downlink's sequence */
#define GOLD_AT    1627
#define HDR_Z      24
#define HDR_CRC    0x8235u
#define PI         3.14159265358979323846

/* ---- sequences ---- */

/* x[i] = sum of x[i - tap]; starts 1, 0, 0, ... */
static void lfsr11(uint8_t x[SIGN_LEN], const int *taps, int n) {
    memset(x, 0, SIGN_LEN);
    x[0] = 1u;
    for (int i = 11; i < SIGN_LEN; i++)
        for (int k = 0; k < n; k++) x[i] ^= x[i - taps[k]];
}

uint8_t fpvos_reply_identity(const uint8_t a[4]) { return (uint8_t)(a[0] ^ a[1] ^ a[2] ^ a[3]); }

/* A Gold sequence: the identity is the delay of one of its two registers. */
void fpvos_reply_gold(uint8_t identity, uint32_t at, uint8_t *bits, size_t n) {
    static const int k_own[] = { 3, 6, 9, 11 }, k_common[] = { 9, 11 };
    uint8_t own[SIGN_LEN], common[SIGN_LEN];
    lfsr11(own, k_own, 4);
    lfsr11(common, k_common, 2);
    for (size_t i = 0; i < n; i++) {
        const uint32_t p = GOLD_AT + at + (uint32_t)i;
        bits[i] = own[(p - identity) % SIGN_LEN] ^ common[p % SIGN_LEN];
    }
}

static int carrier_of(int tone) { return tone + (tone >= (int)FPVOS_REPLY_TONES / 2); } /* DC counted */
static int is_pilot(int symbol, int tone) { return carrier_of(tone) % 9 == 8 - 3 * (symbol % 3); }

/* ---- header ---- */

void fpvos_reply_ctl_none(uint8_t msg[7]) {
    memset(msg, 0, 7u);
    msg[6] = 0x08u;
}

void fpvos_reply_ctl_rate(uint8_t msg[7], int mcs, int ask) {
    const uint8_t m[7] = { 0u, ask ? 0xf3u : 0xf0u, 0x05u, 0x00u, (uint8_t)(0xc0 | (mcs + 2)), 0u, 0u };
    memcpy(msg, m, 7u);
    msg[0] = open8030_phy_ctrl_check(msg);
}

static void header_info(uint8_t seq, const uint8_t ctl[7], uint8_t info[96]) {
    memset(info, 0, 96u);
    info[10] = 1u;                       /* the connected rate */
    for (int i = 0; i < 4; i++) info[14 + i] = (seq >> i) & 1u;
    info[25] = 1u;
    for (int i = 0; i < 52; i++) info[28 + i] = (ctl[i >> 3] >> (i & 7)) & 1u;
    uint16_t crc = 0u;
    for (int i = 0; i < 80; i++) {
        const int fb = (crc >> 15) ^ info[i];
        crc = (uint16_t)((crc << 1) ^ (fb ? 0x1021 : 0));
    }
    crc ^= HDR_CRC;
    for (int i = 0; i < 16; i++) info[80 + i] = (crc >> (15 - i)) & 1u;
}

/* ---- bits ---- */

static uint8_t g_sign[SIGN_AT + FPVOS_REPLY_TONES + 1];
static uint8_t g_white[AR8030_LDPC_K];

static void signs_make(void) {
    uint8_t sign[SIGN_LEN];
    static const int k_sign[] = { 2, 11 };
    lfsr11(sign, k_sign, 2);
    /* lfsr11 starts at 1, 0, 0, ...: the downlink's (ar8030_tone_signs) starts further on */
    const uint8_t start[11] = { 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0 };
    int shift = 0;
    for (int k = 0, i; k < SIGN_LEN; k++) {
        for (i = 0; i < 11 && sign[(k + i) % SIGN_LEN] == start[i]; i++) { }
        if (i == 11) { shift = k; break; }
    }
    ar8030_data_scrambler(g_white, sizeof g_white);
    for (int i = 0; i < (int)sizeof g_sign; i++) g_sign[i] = sign[(shift + i) % SIGN_LEN];
}

int fpvos_reply_bits(const fpvos_reply_tab *tab, uint8_t seq, const uint8_t ctl[7], const uint8_t *packet, size_t len,
                     uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES]) {
    uint8_t flat[FPVOS_REPLY_SYMBOLS * DATA_TONES];

    if (!tab || !ctl || !packet || len > FPVOS_REPLY_PACKET_MAX) return -1;

    uint8_t info[96], parity[12 * HDR_Z];
    header_info(seq, ctl, info);
    ar8030_ldpc_encode_short(info, sizeof info, HDR_Z, parity);
    for (int i = 0; i < 96; i++) flat[tab->header_at[i]] = info[i];
    for (int i = 0; i < 12 * HDR_Z; i++) flat[tab->header_at[96 + i]] = parity[i] ^ tab->header_parity[i];

    uint8_t block[AR8030_LDPC_K / 8] = { 0 }, word[AR8030_LDPC_N], raw[AR8030_LDPC_K];
    block[0] = (uint8_t)(len >> 8);
    block[1] = (uint8_t)len;
    block[4] = (uint8_t)(seq << 4);
    memcpy(block + 5, packet, len);
    const uint16_t crc = open8030_crc16(block, sizeof block - 2u);
    block[sizeof block - 2u] = (uint8_t)(crc >> 8);
    block[sizeof block - 1u] = (uint8_t)crc;
    if (!g_sign[3]) signs_make();        /* the sequence starts 0, 0, 0, 1 */
    for (size_t i = 0; i < sizeof raw; i++) raw[i] = ((block[i >> 3] >> (7u - (i & 7u))) & 1u) ^ g_white[i];
    ar8030_ldpc_encode_word(raw, word);
    for (size_t i = 0; i < AR8030_LDPC_N; i++) flat[2 * DATA_TONES + tab->data_at[i]] = word[i] ^ (i >= AR8030_LDPC_K);

    const uint8_t *next = flat;
    for (int s = 0; s < (int)FPVOS_REPLY_SYMBOLS; s++) {
        for (int t = 0; t < (int)FPVOS_REPLY_TONES; t++) {
            const uint8_t b = is_pilot(s, t) ? 0u : *next++;
            *bits++ = b ^ g_sign[SIGN_AT + carrier_of(t) - s];
        }
    }
    return 0;
}

/* ---- samples ---- */

/* The inverse transform of tones put at their bit-reversed places, in place. The loops are laid out for the compiler to
 * vectorize: rails apart, each stage's turns in a row. */
typedef struct { float re[N_FFT], im[N_FFT]; } rails;

static uint16_t g_at[N_FFT];             /* bit-reversed place */
static float g_cos[N_FFT], g_sin[N_FFT]; /* the stage of half length h: from h on */

static void turns_make(void) {
    for (int i = 0, j = 0; i < N_FFT; i++) {
        g_at[i] = (uint16_t)j;
        int bit = N_FFT >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
    }
    for (int h = 1; h < N_FFT; h *= 2) {
        for (int k = 0; k < h; k++) {
            g_cos[h + k] = (float)cos(PI * k / h);
            g_sin[h + k] = (float)sin(PI * k / h);
        }
    }
}

static void ifft(rails *restrict x) {
    float *re = x->re, *im = x->im;
    for (int i = 0; i < N_FFT; i += 4) { /* the first two stages have no turns but quarters */
        const float ar = re[i] + re[i + 1], ai = im[i] + im[i + 1], br = re[i] - re[i + 1], bi = im[i] - im[i + 1];
        const float cr = re[i + 2] + re[i + 3], ci = im[i + 2] + im[i + 3], dr = re[i + 2] - re[i + 3], di = im[i + 2] - im[i + 3];
        re[i] = ar + cr;     im[i] = ai + ci;
        re[i + 1] = br - di; im[i + 1] = bi + dr;
        re[i + 2] = ar - cr; im[i + 2] = ai - ci;
        re[i + 3] = br + di; im[i + 3] = bi - dr;
    }
    for (int h = 4; h < N_FFT; h *= 2) {
        const float *restrict c = g_cos + h, *restrict s = g_sin + h;
        for (int i = 0; i < N_FFT; i += 2 * h) {
            float *restrict ar = re + i, *restrict ai = im + i, *restrict br = re + i + h, *restrict bi = im + i + h;
            for (int k = 0; k < h; k++) {
                const float tr = br[k] * c[k] - bi[k] * s[k], ti = br[k] * s[k] + bi[k] * c[k];
                br[k] = ar[k] - tr; bi[k] = ai[k] - ti;
                ar[k] += tr;        ai[k] += ti;
            }
        }
    }
}

/* Two symbols in one transform. Their tones are real, so x[-t] is the conjugate of x[t] in each, which tells them apart
 * when one of them goes in as the imaginary part. */
static void two_symbols(const uint8_t *b0, const uint8_t *b1, rails *restrict x0, rails *restrict x1) {
    rails z;
    memset(&z, 0, sizeof z);
    for (int t = 0; t < (int)FPVOS_REPLY_TONES; t++) {
        const int at = g_at[(carrier_of(t) - (int)FPVOS_REPLY_TONES / 2) & (N_FFT - 1)];
        z.re[at] = b0[t] ? -0.5f : 0.5f;
        z.im[at] = b1[t] ? -0.5f : 0.5f;
    }
    ifft(&z);
    x0->re[0] = 2.0f * z.re[0]; x0->im[0] = 0.0f;
    x1->re[0] = 2.0f * z.im[0]; x1->im[0] = 0.0f;
    for (int i = 1; i < N_FFT; i++) {
        const float ar = z.re[i], ai = z.im[i], br = z.re[N_FFT - i], bi = z.im[N_FFT - i];
        x0->re[i] = ar + br; x0->im[i] = ai - bi;
        x1->re[i] = ai + bi; x1->im[i] = br - ar;
    }
}

/* The burst on its way out: sized, turned by the carrier, eight samples at a time */
typedef struct {
    ar8030_ci16 *to;
    float wr[8], wi[8];                  /* the turn within eight samples */
    double cr, ci, tr, ti;               /* so far; of eight samples */
} carrier;

static void put(carrier *c, const rails *restrict x, int from, int n) {
    for (int i = 0; i < n; i += 8, c->to += 8) {
        const float *restrict xr = x->re + from + i, *restrict xi = x->im + from + i;
        const float fr = (float)c->cr, fi = (float)c->ci;
        int16_t *restrict to = (int16_t *)c->to;
        float r[8], q[8];
        for (int k = 0; k < 8; k++) {
            const float a = fr * c->wr[k] - fi * c->wi[k], b = fr * c->wi[k] + fi * c->wr[k];
            r[k] = xr[k] * a - xi[k] * b;
            q[k] = xr[k] * b + xi[k] * a;
        }
        for (int k = 0; k < 8; k++) {
            r[k] = r[k] > 2047.0f ? 2047.0f : r[k] < -2047.0f ? -2047.0f : r[k];
            q[k] = q[k] > 2047.0f ? 2047.0f : q[k] < -2047.0f ? -2047.0f : q[k];
        }
        for (int k = 0; k < 8; k++) {
            to[2 * k] = (int16_t)(r[k] + (r[k] < 0.0f ? -0.5f : 0.5f));
            to[2 * k + 1] = (int16_t)(q[k] + (q[k] < 0.0f ? -0.5f : 0.5f));
        }
        const double nr = c->cr * c->tr - c->ci * c->ti;
        c->ci = c->cr * c->ti + c->ci * c->tr;
        c->cr = nr;
    }
}

size_t fpvos_reply_wave(const fpvos_reply_tab *tab, uint8_t identity,
                        const uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES],
                        double carrier_hz, float rms, ar8030_ci16 *out, size_t cap) {
    if (!tab || !bits || !out || cap < FPVOS_REPLY_OUT_SAMPLES) return 0u;
    if (g_cos[1] == 0.0f) turns_make();

    /* a symbol's mean power is its tones' */
    const double turn = 2.0 * PI * carrier_hz / FPVOS_REPLY_TX_HZ;
    carrier c = { .to = out + LEAD, .cr = rms / sqrt((double)FPVOS_REPLY_TONES), .tr = cos(8.0 * turn), .ti = sin(8.0 * turn) };
    for (int k = 0; k < 8; k++) { c.wr[k] = (float)cos(k * turn); c.wi[k] = (float)sin(k * turn); }
    memset(out, 0, LEAD * sizeof *out);

    rails x, y;
    memset(&x, 0, sizeof x);
    for (int k = 0; k < FPVOS_REPLY_SHORT_TONES; k++) {
        const int at = g_at[(4 * (k - FPVOS_REPLY_SHORT_TONES / 2)) & (N_FFT - 1)];
        x.re[at] = tab->short_tones[k].re;
        x.im[at] = tab->short_tones[k].im;
    }
    ifft(&x);
    put(&c, &x, 0, N_SHORT);

    uint8_t train[FPVOS_REPLY_TONES];
    fpvos_reply_gold(identity, FPVOS_REPLY_TONES, train, sizeof train);
    two_symbols(train, train, &x, &y);   /* twice without a prefix, the others with one */
    put(&c, &x, 0, N_FFT);
    put(&c, &x, 0, N_FFT);
    for (int s = 0; s < (int)FPVOS_REPLY_SYMBOLS; s += 2) {
        two_symbols(bits + s * (int)FPVOS_REPLY_TONES, bits + (s + 1) * (int)FPVOS_REPLY_TONES, &x, &y);
        put(&c, &x, N_FFT - N_CP, N_CP);
        put(&c, &x, 0, N_FFT);
        put(&c, &y, N_FFT - N_CP, N_CP);
        put(&c, &y, 0, N_FFT);
    }
    memset(c.to, 0, (size_t)(out + FPVOS_REPLY_OUT_SAMPLES - c.to) * sizeof *out);
    return FPVOS_REPLY_OUT_SAMPLES;
}

/* ---- for the DSP ---- */

_Static_assert(FPVOS_SLOT_SAMPLES == FPVOS_REPLY_OUT_SAMPLES && FPVOS_SLOT_SYM_SAMPLES == N_SYM &&
               FPVOS_SLOT_SYM_AT == 4 * (LEAD + N_SHORT + 2 * N_FFT) && FPVOS_SLOT_SYMBOLS == FPVOS_REPLY_SYMBOLS, "one layout");

static uint32_t iq_word(double re, double im) {
    return ((uint32_t)lrint(re) & 0xffffu) | (uint32_t)lrint(im) << 16;
}

void fpvos_reply_turns(double carrier_hz, uint32_t turns[FPVOS_SLOT_SYM_SAMPLES]) {
    for (int i = 0; i < N_SYM; i++) {
        const double a = 2.0 * PI * carrier_hz / FPVOS_REPLY_TX_HZ * i;
        turns[i] = iq_word(32767.0 * cos(a), -32767.0 * sin(a));
    }
}

void fpvos_reply_message(const uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES], double carrier_hz, float rms,
                         uint32_t msg[FPVOS_SLOT_MSG_WORDS * FPVOS_SLOT_SYMBOLS]) {
    const int half = (int)FPVOS_REPLY_TONES / 2;
    memset(msg, 0, FPVOS_SLOT_MSG_BYTES);
    for (int s = 0; s < (int)FPVOS_REPLY_SYMBOLS; s++, bits += FPVOS_REPLY_TONES, msg += FPVOS_SLOT_MSG_WORDS) {
        const double a = 2.0 * PI * carrier_hz / FPVOS_REPLY_TX_HZ * (N_SHORT + 2 * N_FFT + s * N_SYM);
        const double size = 32.0 * rms / sqrt((double)FPVOS_REPLY_TONES), re = size * cos(a), im = size * sin(a);
        msg[0] = iq_word(re, im);
        msg[1] = iq_word(-re, -im) - msg[0];
        for (int i = 0; i < 2 * half; i++)
            msg[2 + i / 27] |= (uint32_t)(bits[i < half ? half - 1 - i : 3 * half - 1 - i] & 1u) << (31 - i % 27);
    }
}

/* ---- tables ---- */

static int read_file(const char *dir, const char *name, void *to, size_t n) {
    char path[512];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    const int ok = fread(to, 1u, n, f) == n && fgetc(f) == EOF;
    fclose(f);
    return ok ? 0 : -1;
}

/* Every place once? */
static int is_order(const uint16_t *at, size_t n) {
    uint8_t seen[FPVOS_REPLY_DATA_BITS] = { 0 };
    for (size_t i = 0; i < n; i++) {
        if (at[i] >= n || seen[at[i]]) return 0;
        seen[at[i]] = 1u;
    }
    return 1;
}

int fpvos_reply_load(fpvos_reply_tab *tab, const char *assets_dir, const char **bad) {
    struct { uint8_t magic[8]; uint16_t at[FPVOS_REPLY_HEADER_BITS]; uint8_t parity[36];
             float tones[FPVOS_REPLY_SHORT_TONES][2]; } u;
    struct { uint8_t head[8]; uint16_t at[FPVOS_REPLY_DATA_BITS]; } d;
    _Static_assert(sizeof u == 1268u && sizeof d == 4616u, "file layout");

    *bad = "uplink.tab";
    if (read_file(assets_dir, *bad, &u, sizeof u) != 0 || memcmp(u.magic, "FPUL\1\0\0\0", 8u) != 0 ||
        !is_order(u.at, FPVOS_REPLY_HEADER_BITS)) return -1;
    *bad = "wifim1.ldpc";
    if (read_file(assets_dir, *bad, &d, sizeof d) != 0 || !is_order(d.at, FPVOS_REPLY_DATA_BITS)) return -1;
    *bad = NULL;
    memcpy(tab->header_at, u.at, sizeof u.at);
    memcpy(tab->data_at, d.at, sizeof d.at);
    for (size_t i = 0; i < sizeof tab->header_parity; i++) tab->header_parity[i] = (u.parity[i >> 3] >> (7u - (i & 7u))) & 1u;
    for (int i = 0; i < FPVOS_REPLY_SHORT_TONES; i++) {
        tab->short_tones[i].re = u.tones[i][0];
        tab->short_tones[i].im = u.tones[i][1];
    }
    return 0;
}
