/* The fpvOS UI's own threads with made-up buttons and a made-up screen: the screen that is sent piece by piece is always the one drawn,
 * a press is taken at once though the screen is slow, and BACK stops a pairing. Args: the fonts' folder (assets), a folder to work in.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <fcntl.h>
#include <linux/input.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_session.h"
#include "fpvos_streamrec.h"
#include "fpvos_ui.h"
#include "fpvos_view_internal.h"
#include "tg_contract.h"

#ifndef MIN_DRAWINGS /* fewer under a sanitizer */
#define MIN_DRAWINGS 25
#endif

static const char *g_assets;
static int g_slow_ms, g_shows, g_wholes, g_keys_claimed; /* atomic */
static int g_menus;                                      /* atomic: pictures with something new where the air side's menu is */
static uint64_t g_sent;                                  /* atomic: pixels */
static int g_linked, g_poor;                              /* atomic */
static int g_acts[8], g_pairing = 1;                      /* atomic */
static uint64_t g_act_us;                                 /* atomic */
static uint32_t g_panel[FPVOS_INK_W * FPVOS_INK_H];

static uint64_t now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* ---- the screen ---- */
int fpvos_video_overlay_open(fpvos_video_out *v) { (void)v; return 0; }
int fpvos_video_overlay_show(fpvos_video_out *v, const uint32_t *argb) {
    (void)v;
    memcpy(g_panel, argb, sizeof g_panel);
    __atomic_add_fetch(&g_wholes, 1, __ATOMIC_RELAXED);
    return 0;
}
int fpvos_video_overlay_show_dirty(fpvos_video_out *v, const uint32_t *argb, const fpvos_ink *dirty) {
    (void)v;
    fpvos_ink_copy(g_panel, argb, dirty);
    assert(!memcmp(g_panel, argb, sizeof g_panel)); /* nothing else had changed */
    uint64_t n = 0;
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++) n += dirty->to[y][s] > dirty->from[y][s] ? (uint64_t)(dirty->to[y][s] - dirty->from[y][s]) : 0u;
    if (dirty->to[100][1] > 1300) __atomic_add_fetch(&g_menus, 1, __ATOMIC_RELAXED);
    __atomic_add_fetch(&g_sent, n, __ATOMIC_RELAXED);
    usleep((useconds_t)__atomic_load_n(&g_slow_ms, __ATOMIC_RELAXED) * 1000u);
    __atomic_add_fetch(&g_shows, 1, __ATOMIC_RELAXED);
    return 0;
}
void fpvos_video_claim_keys(fpvos_video_out *v, int keys) { (void)v; __atomic_store_n(&g_keys_claimed, keys, __ATOMIC_RELAXED); }
void fpvos_video_show_ui(fpvos_video_out *v, int ui) { (void)v, (void)ui; }
int  fpvos_video_slot(fpvos_video_out *v, int on, int x, int y) { (void)v, (void)on, (void)x, (void)y; return 0; }
void fpvos_video_picture_size(int percent) { (void)percent; }
void fpvos_video_with_box(int wanted) { (void)wanted; }
void fpvos_video_rates(fpvos_video_out *v, double *a, double *b, double *c, double *d) { (void)v; *a = *b = *c = *d = 0; }
void fpvos_video_stats(const fpvos_video_out *v, uint32_t *a, uint32_t *b, uint32_t *c, uint32_t *d) {
    (void)v;
    if (a) *a = 0;
    if (b) *b = 0;
    if (c) *c = 0;
    if (d) *d = 0;
}

/* ---- the settings, the tones and the recorder: nothing set, nothing there ---- */
int fpvos_asset_dir(const char *probe, char *out, size_t cap) { (void)probe; return snprintf(out, cap, "%s", g_assets) < 0; }
int fpvos_osd_link_tone(fpvos_osd_link *l, int tone) { (void)l, (void)tone; return 0; }
int fpvos_setting_width(void) { return 0; }
fpvos_air_want fpvos_setting_air(void) { return (fpvos_air_want){ .power = -1, .low_power = -1 }; }
int fpvos_setting_max_mcs(void) { return -1; }
int fpvos_setting_profile(void) { return 0; }
int fpvos_setting_strips(void) { return 0; }
int fpvos_setting_sync(void) { return 0; }
void fpvos_setting_air_set(int32_t want[FPVOS_SETS]) { for (int i = 0; i < FPVOS_SETS; i++) want[i] = -1; }
const char *fpvos_setting_text(const char *key, char *line, size_t cap) { (void)key; if (cap) line[0] = 0; return line; }
pid_t fpvos_setting_write(const char *const *pairs, int n) { (void)pairs, (void)n; return -1; }
int fpvos_setting_file(const char *name, const char *text) { (void)name, (void)text; return 0; }
fpvos_srec *fpvos_srec_new(const char *r, const char *d, const char *m, uint64_t n) { (void)r, (void)d, (void)m, (void)n; return NULL; }
void fpvos_srec_au(fpvos_srec *r, const uint8_t *a, size_t len, int key, uint64_t t) { (void)r, (void)a, (void)len, (void)key, (void)t; }
void fpvos_srec_audio(fpvos_srec *r, const uint8_t *data, size_t len, int port) { (void)r, (void)data, (void)len, (void)port; }
void fpvos_srec_set_audio(fpvos_srec *r, int on) { (void)r, (void)on; }
void fpvos_srec_set_suppressed(fpvos_srec *r, int on) { (void)r, (void)on; }
int fpvos_srec_wants_audio(fpvos_srec *r) { (void)r; return 0; }
void fpvos_srec_screen_rec(fpvos_srec *r, int active) { (void)r, (void)active; }
void fpvos_srec_msp(fpvos_srec *r, uint16_t cmd, const uint8_t *p, size_t len) { (void)r, (void)cmd, (void)p, (void)len; }
void fpvos_srec_readings(fpvos_srec *r, const fpvos_ui_hud_data *d, const fpvos_srec_more *m) { (void)r, (void)d, (void)m; }
int fpvos_srec_wants_key(fpvos_srec *r) { (void)r; return 0; }
const char *fpvos_srec_take_failure(fpvos_srec *r) { (void)r; return NULL; }
int fpvos_srec_active(fpvos_srec *r) { (void)r; return 0; }
void fpvos_srec_free(fpvos_srec *r) { (void)r; }

static void sample(fpvos_ui_link *l, void *ctx) {
    (void)ctx;
    memset(l, 0, sizeof *l);
    l->pairing = __atomic_load_n(&g_pairing, __ATOMIC_RELAXED), l->channel = 15, l->mhz = 5839, l->latency_ms = -1, l->mcs = -99;
    if (__atomic_load_n(&g_linked, __ATOMIC_RELAXED)) { /* live video; poor: the rate that warns, with its glow */
        const uint64_t now = now_us();
        l->linked = l->can_send = 1, l->pairing = 0, l->quality = 90, l->kbps = 20000 + (int)(now / 100000u % 50u) * 100, l->fps = 60;
        l->latency_ms = 40, l->mcs = __atomic_load_n(&g_poor, __ATOMIC_RELAXED) ? 0 : 8, l->width_mhz = 20;
        l->video_width = 1920, l->video_height = 1080, l->video_fps = 60, l->last_video_us = now;
    }
}
static void act(int what, void *ctx) {
    (void)ctx;
    __atomic_store_n(&g_act_us, now_us(), __ATOMIC_RELAXED);
    __atomic_add_fetch(&g_acts[what], 1, __ATOMIC_RELAXED);
}
static int acts(int what) { return __atomic_load_n(&g_acts[what], __ATOMIC_RELAXED); }
static void latency(void *ctx) { (void)ctx; }

static int g_dev[2];
static void press(int code) {
    struct input_event e[2];
    memset(e, 0, sizeof e);
    e[0].type = e[1].type = EV_KEY, e[0].code = e[1].code = (uint16_t)code, e[0].value = 1;
    assert(write(g_dev[code == TG_KEY_UP_CODE || code == TG_KEY_DOWN_CODE || code == TG_KEY_LEFT_CODE || code == TG_KEY_RIGHT_CODE], e, sizeof e) == (ssize_t)sizeof e);
}
/* until `*what` is `want`, or ms are over; how long that took, us */
static uint64_t until(const int *what, int want, int ms) {
    const uint64_t t0 = now_us();
    while (__atomic_load_n(what, __ATOMIC_RELAXED) != want && now_us() - t0 < (uint64_t)ms * 1000u) usleep(200);
    assert(__atomic_load_n(what, __ATOMIC_RELAXED) == want);
    return now_us() - t0;
}

int main(int argc, char **argv) {
    assert(argc == 3);
    setvbuf(stdout, NULL, _IOLBF, 0);
    g_assets = argv[1];
    assert(chdir(argv[2]) == 0);
    const char *const dev[2] = { FPVOS_INPUT_DIR TG_KEY_OK_DEV, FPVOS_INPUT_DIR TG_KEY_UP_DEV };
    for (int i = 0; i < 2; i++) assert(mkfifo(dev[i], 0600) == 0 && (g_dev[i] = open(dev[i], O_RDWR)) >= 0);
    const fpvos_ui_cfg cfg = { .video = (fpvos_video_out *)&g_panel, .data_dir = ".", .run_root = ".", .sample = sample, .act = act, .latency = latency };
    fpvos_ui *ui = fpvos_ui_start(&cfg);
    assert(ui);

    /* pairing: the figure moves, and little is sent for it */
    usleep(700000);
    const int n0 = __atomic_load_n(&g_shows, __ATOMIC_RELAXED);
    const uint64_t s0 = __atomic_load_n(&g_sent, __ATOMIC_RELAXED);
    usleep(1500000);
    const int n = __atomic_load_n(&g_shows, __ATOMIC_RELAXED) - n0;
    const uint64_t each = (__atomic_load_n(&g_sent, __ATOMIC_RELAXED) - s0) / (uint64_t)(n ? n : 1);
    printf("pairing: %d drawings in 1.5 s, %.0f %% of the screen each\n", n, 100.0 * (double)each / (FPVOS_INK_W * FPVOS_INK_H));
    assert(n >= MIN_DRAWINGS && each < FPVOS_INK_W * FPVOS_INK_H / 5);

    /* a screen as slow as the goggles' was: a press still counts at once */
    __atomic_store_n(&g_slow_ms, 200, __ATOMIC_RELAXED);
    usleep(450000);
    uint64_t worst = 0;
    for (int i = 0; i < 6; i++) {
        press(TG_KEY_OK_CODE);
        uint64_t t = until(&g_keys_claimed, FPVOS_KEYS_MENU, 1000);
        if (t > worst) worst = t;
        usleep(37000);
        press(TG_KEY_BACK_CODE);
        t = until(&g_keys_claimed, FPVOS_KEYS_OK, 1000);
        if (t > worst) worst = t;
        usleep(61000);
    }
    printf("a press took at most %.1f ms with drawings of 200 ms\n", (double)worst / 1000.0);
    assert(worst < 100000u);
    assert(!acts(FPVOS_UI_DO_UNPAIR)); /* BACK in the menu only closed it */

    /* BACK with the menu closed stops the pairing */
    const uint64_t t0 = now_us();
    press(TG_KEY_BACK_CODE);
    (void)until(&g_acts[FPVOS_UI_DO_UNPAIR], 1, 1000);
    assert(__atomic_load_n(&g_act_us, __ATOMIC_RELAXED) - t0 < 100000u);
    usleep(500000); /* "CANCELLING" is drawn */
    __atomic_store_n(&g_pairing, 0, __ATOMIC_RELAXED);
    usleep(900000);
    press(TG_KEY_BACK_CODE); /* nothing to stop any more */
    usleep(300000);
    assert(acts(FPVOS_UI_DO_UNPAIR) == 1 && !acts(FPVOS_UI_DO_PAIR) && !acts(FPVOS_UI_DO_STOP));

    /* through the menu while all is drawn as fast as it goes */
    __atomic_store_n(&g_slow_ms, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_pairing, 1, __ATOMIC_RELAXED);
    static const int walk[] = { TG_KEY_OK_CODE, TG_KEY_RIGHT_CODE, TG_KEY_OK_CODE, TG_KEY_DOWN_CODE, TG_KEY_DOWN_CODE, TG_KEY_LEFT_CODE, TG_KEY_RIGHT_CODE,
                                TG_KEY_UP_CODE, TG_KEY_BACK_CODE, TG_KEY_LEFT_CODE, TG_KEY_OK_CODE, TG_KEY_DOWN_CODE, TG_KEY_OK_CODE, TG_KEY_DOWN_CODE,
                                TG_KEY_BACK_CODE, TG_KEY_RIGHT_CODE, TG_KEY_DOWN_CODE, TG_KEY_BACK_CODE, TG_KEY_BACK_CODE };
    for (int r = 0; r < 3; r++)
        for (size_t i = 0; i < sizeof walk / sizeof *walk; i++) press(walk[i]), usleep(r == 0 ? 90000 : r == 1 ? 21000 : 3000);
    usleep(300000);

    /* an open menu counts the pairing's seconds down */
    press(TG_KEY_OK_CODE), usleep(50000), press(TG_KEY_RIGHT_CODE), usleep(50000), press(TG_KEY_OK_CODE);
    usleep(400000);
    const int m0 = __atomic_load_n(&g_menus, __ATOMIC_RELAXED);
    usleep(2300000);
    const int m = __atomic_load_n(&g_menus, __ATOMIC_RELAXED) - m0;
    printf("menu: drawn %d times in 2.3 s\n", m);
    assert(m >= 2 && m <= 15); /* not with each move of the figure */

    press(TG_KEY_BACK_CODE), usleep(50000), press(TG_KEY_BACK_CODE), usleep(300000);

    /* over live video: the menu and the panels move, then the link warns */
    __atomic_store_n(&g_linked, 1, __ATOMIC_RELAXED);
    usleep(1500000);
    for (size_t i = 0; i < sizeof walk / sizeof *walk; i++) press(walk[i]), usleep(60000);
    __atomic_store_n(&g_poor, 1, __ATOMIC_RELAXED);
    usleep(3000000);
    __atomic_store_n(&g_linked, 0, __ATOMIC_RELAXED);
    usleep(400000);

    const uint64_t t1 = now_us();
    fpvos_ui_stop(ui);
    assert(now_us() - t1 < 1500000u);
    puts("fpvos_ui_loop_test: ok");
    return 0;
}
