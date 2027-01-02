/* service/fpvos_kestrel.c with the real library, made-up buttons and a made-up screen: what is sent piece by piece is what was drawn, a press
 * is taken at once though the screen is slow, BACK stops a pairing once, every value the menus write is one the settings page has, and a
 * flight's MSP, pictures and link losses pass. Args: the library's artwork, a folder to work in, mod.json.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <fcntl.h>
#include <linux/input.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_session.h"
#include "fpvos_streamrec.h"
#include "fpvos_ui.h"
#include "fpvos_view_internal.h"
#include "goggles.h"
#include "tg_contract.h"

static const char *g_assets;
static char g_page[65536];                       /* mod.json */
static int g_slow_ms, g_shows, g_wholes, g_claimed, g_ui, g_tones; /* atomic */
static uint64_t g_sent;                          /* atomic: pixels */
static int g_linked, g_pairing, g_gone_picture;  /* atomic */
static int g_acts[8], g_written, g_bad;          /* atomic */
static uint32_t g_panel[FPVOS_INK_W * FPVOS_INK_H];
static struct { char key[32], value[32]; } g_set[32];
static int g_sets;
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;

#define GET(x)    __atomic_load_n(&(x), __ATOMIC_RELAXED)
#define SET(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELAXED)
#define ADD(x, v) (void)__atomic_add_fetch(&(x), (v), __ATOMIC_RELAXED)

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
    ADD(g_wholes, 1);
    return 0;
}
int fpvos_video_overlay_buffer(fpvos_video_out *v, uint32_t **argb) { (void)v; (void)argb; return -1; } /* (AR is off here; the library's own test has it on) */
int fpvos_video_overlay_flip(fpvos_video_out *v, int buffer) { (void)v; (void)buffer; return -1; }
int fpvos_video_overlay_flip_rows(fpvos_video_out *v, int buffer, int y0, int y1) { (void)v; (void)buffer; (void)y0; (void)y1; return -1; }
int fpvos_video_overlay_blit_rows(fpvos_video_out *v, int buffer, const uint32_t *src, int x, int y, int w, int h, int clear_border) {
    (void)v; (void)buffer; (void)src; (void)x; (void)y; (void)w; (void)h; (void)clear_border; return -1;
}
void fpvos_video_set_luma_tap(fpvos_video_out *v, fpvos_video_luma_cb cb, void *ctx, uint32_t min_interval_us) { (void)v; (void)cb; (void)ctx; (void)min_interval_us; }
int fpvos_video_overlay_show_dirty(fpvos_video_out *v, const uint32_t *argb, const fpvos_ink *dirty) {
    (void)v;
    fpvos_ink_copy(g_panel, argb, dirty);
    assert(!memcmp(g_panel, argb, sizeof g_panel)); /* nothing else had changed */
    uint64_t n = 0;
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++) n += dirty->to[y][s] > dirty->from[y][s] ? (uint64_t)(dirty->to[y][s] - dirty->from[y][s]) : 0u;
    ADD(g_sent, n);
    usleep((useconds_t)GET(g_slow_ms) * 1000u);
    ADD(g_shows, 1);
    return 0;
}
void fpvos_video_claim_keys(fpvos_video_out *v, int keys) { (void)v; SET(g_claimed, keys); }
void fpvos_video_show_ui(fpvos_video_out *v, int ui) { (void)v; SET(g_ui, ui); }
void fpvos_video_picture_size(int percent) { (void)percent; }
void fpvos_video_with_box(int percent) { assert(percent == 100); }
static int g_slot, g_slot_x, g_slot_y, g_stills; /* atomic */
int fpvos_video_slot(fpvos_video_out *v, int on, int x, int y) { (void)v; SET(g_slot_x, x), SET(g_slot_y, y), SET(g_slot, on); return 1; }
int fpvos_video_still(fpvos_video_out *v, void (*take)(void *user, const uint8_t *nv12, int w, int h, int stride), void *user) {
    static uint8_t grey[640 * FPVOS_SLOT_H * 3 / 2];
    (void)v;
    memset(grey, 128, sizeof grey);
    take(user, grey, FPVOS_SLOT_W, FPVOS_SLOT_H, 640);
    ADD(g_stills, 1);
    return 1;
}
void fpvos_video_rates(fpvos_video_out *v, double *a, double *b, double *c, double *d) { (void)v; *a = 50, *c = 100, *b = *d = 5; }
void fpvos_video_stats(const fpvos_video_out *v, uint32_t *a, uint32_t *b, uint32_t *c, uint32_t *d) {
    (void)v;
    if (a) *a = 0;
    if (b) *b = 0;
    if (c) *c = 0;
    if (d) *d = 0;
}

/* ---- the settings page: keeps what is written, if mod.json has it ---- */
static int known(const char *key, const char *value) {
    char find[80];
    snprintf(find, sizeof find, "\"%s\": {", key);
    const char *at = strstr(g_page, find), *end = at ? strstr(at, "\n    }") : NULL;
    if (!end) return 0;
    snprintf(find, sizeof find, "\"%s\"", value);
    const char *has = strstr(at, find), *whole = strstr(at, "\"type\": \"int\""), *yes = strstr(at, "\"type\": \"bool\"");
    if (whole && whole < end) return atoi(value) >= 4000 && atoi(value) <= 7000;
    if (yes && yes < end) return !strcmp(value, "0") || !strcmp(value, "1");
    return has && has < end;
}
const char *fpvos_setting_text(const char *key, char *line, size_t cap) {
    line[0] = 0;
    pthread_mutex_lock(&g_mu);
    for (int i = 0; i < g_sets; i++)
        if (!strcmp(g_set[i].key, key)) snprintf(line, cap, "%s\n", g_set[i].value);
    pthread_mutex_unlock(&g_mu);
    return line;
}
pid_t fpvos_setting_write(const char *const *pairs, int n) {
    pthread_mutex_lock(&g_mu);
    for (int i = 0; i < n; i++) {
        char key[32], value[32];
        assert(sscanf(pairs[i], "%31[^=]=%31[^\n]", key, value) == 2);
        ADD(g_written, 1);
        if (!known(key, value)) printf("not on the page: %s\n", pairs[i]), ADD(g_bad, 1);
        int k = 0;
        while (k < g_sets && strcmp(g_set[k].key, key)) k++;
        assert(k < 32);
        if (k == g_sets) g_sets++;
        strcpy(g_set[k].key, key), strcpy(g_set[k].value, value);
    }
    pthread_mutex_unlock(&g_mu);
    const pid_t pid = fork();
    if (!pid) usleep(60000), _exit(0);
    return pid;
}
static int number(const char *key, const char *none, int other) { /* "20 MHz", "MCS 8" */
    char line[64];
    const char *s = fpvos_setting_text(key, line, sizeof line);
    if (!*s || !strncmp(s, none, strlen(none))) return other;
    while (*s && (*s < '0' || *s > '9')) s++;
    return atoi(s);
}
int fpvos_asset_dir(const char *probe, char *out, size_t cap) { (void)probe; return snprintf(out, cap, "%s", g_assets) < 0; }
int fpvos_osd_link_tone(fpvos_osd_link *l, int tone) { (void)l, (void)tone; ADD(g_tones, 1); return 0; }
int fpvos_setting_width(void) { return number(TG_FPVOS_WIDTH_KEY, "?", 20); }
fpvos_air_want fpvos_setting_air(void) { return (fpvos_air_want){ .power = 100, .low_power = number(TG_FPVOS_LOW_POWER_KEY, "?", 1) }; }
int fpvos_setting_max_mcs(void) { return number(TG_FPVOS_MAX_MCS_KEY, "No", -1); }
int fpvos_setting_profile(void) { return 0; }
int fpvos_setting_strips(void) { return number(TG_FPVOS_STRIPS_KEY, "Off", 1); }
int fpvos_setting_sync(void) { return number(TG_FPVOS_SYNC_KEY, "?", 1); }
void fpvos_setting_air_set(int32_t want[FPVOS_SETS]) {
    char line[64];
    for (int i = 0; i < FPVOS_SETS; i++) want[i] = fpvos_choice_parse(k_fpvos_set[i].choices, fpvos_setting_text(k_fpvos_set[i].key, line, sizeof line), k_fpvos_set[i].usual);
}
int fpvos_setting_file(const char *name, const char *text) { printf("%s: %s", name, text); return 0; }

/* ---- the recorder: nothing there ---- */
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

/* ---- the receiver ---- */
static int g_restarting, g_fast, g_air_mode; /* atomic */
/* what kestrel-gnd is told of the air unit's mode (linked with --wrap=kg_goggles_set_air) */
void __real_kg_goggles_set_air(kg_goggles *g, const kg_goggles_air *a);
void __wrap_kg_goggles_set_air(kg_goggles *g, const kg_goggles_air *a);
void __wrap_kg_goggles_set_air(kg_goggles *g, const kg_goggles_air *a) {
    SET(g_air_mode, a->height * 1000 + a->fps);
    __real_kg_goggles_set_air(g, a);
}
static void sample(fpvos_ui_link *l, void *ctx) {
    (void)ctx;
    memset(l, 0, sizeof *l);
    l->restarting = GET(g_restarting);
    l->pairing = GET(g_pairing), l->channel = 15, l->mhz = 5839, l->latency_ms = -1, l->mcs = -99;
    if (GET(g_linked)) {
        const uint64_t now = now_us();
        l->linked = l->can_send = 1, l->pairing = 0, l->quality = 90, l->kbps = 20000 + (int)(now / 100000u % 50u) * 100, l->fps = 60;
        l->latency_ms = 40, l->mcs = 8, l->width_mhz = 20;
        l->video_width = 1920, l->video_height = 1080, l->video_fps = 50, l->last_video_us = GET(g_gone_picture) ? 1u : now;
        if (GET(g_fast)) l->video_width = 1280, l->video_height = 720, l->video_fps = 100;
    }
}
static void act(int what, void *ctx) { (void)ctx; ADD(g_acts[what], 1); }
static void latency(void *ctx) { (void)ctx; }

static int g_dev[2];
static void press(int code) {
    struct input_event e[2];
    memset(e, 0, sizeof e);
    e[0].type = e[1].type = EV_KEY, e[0].code = e[1].code = (uint16_t)code, e[0].value = 1;
    assert(write(g_dev[code == TG_KEY_UP_CODE || code == TG_KEY_DOWN_CODE || code == TG_KEY_LEFT_CODE || code == TG_KEY_RIGHT_CODE], e, sizeof e) == (ssize_t)sizeof e);
}
static uint64_t until(const int *what, int want, int ms) {
    const uint64_t t0 = now_us();
    while (GET(*what) != want && now_us() - t0 < (uint64_t)ms * 1000u) usleep(200);
    assert(GET(*what) == want);
    return now_us() - t0;
}

/* what an air unit says of itself, and a flight controller's answers (as test/fpvos_ui_air_test.c has them) */
static void air_info(fpvos_ui *ui) {
    static const char text[] = "model=Ascent Lite\nver=test\ncam_ctrl=rotate,scene,ev,wb,sat,contrast,sharp,3dnr,focus\nstrips=1/4\nmaxexp=1\nantiflicker=1\ncamlock=60\n"
                               "modes=1920x1080@60,1920x1080@50,1280x720@100\n";
    uint8_t m[7 + sizeof text - 1] = { 0xfe, 0xa5, 0, 0, (uint8_t)((sizeof text - 1) << 4), (uint8_t)((sizeof text - 1) >> 4), 0x50 };
    memcpy(m + 7, text, sizeof text - 1);
    fpvos_ui_air_bytes(ui, m, sizeof m);
}
static void fc_say(fpvos_ui *ui, uint8_t func, const uint8_t *d, uint8_t n) {
    uint8_t m[7 + 6 + 64 + 5] = { 0xfe, 0xa5, 0, 0, 0, 0, 2, '$', 'M', '>' };
    const size_t len = 7u + n;
    m[4] = (uint8_t)(len << 4), m[5] = (uint8_t)(len >> 4);
    m[10] = n, m[11] = func;
    memcpy(m + 12, d, n);
    uint8_t sum = n ^ func;
    for (int i = 0; i < n; i++) sum ^= d[i];
    m[12 + n] = sum;
    fpvos_ui_air_bytes(ui, m, 18u + n);
}
static void arm(fpvos_ui *ui, int on) {
    static const uint8_t boxes[3] = { 0, 1, 2 };
    uint8_t status[11] = { 0 };
    status[6] = (uint8_t)on;
    fc_say(ui, 119, boxes, sizeof boxes);
    fc_say(ui, 101, status, sizeof status);
}

static int g_flying, g_armed; /* atomic */
static void *flight(void *arg) { /* the receiver's threads, while the UI draws */
    fpvos_ui *ui = arg;
    static const uint8_t batt[11] = { 4, 0, 0, 154, 0, 0, 0xfe, 0x01, 0, 0x04, 0x06 };
    static ar8030_osd_screen osd;
    static uint8_t picture[4096] = { 0, 0, 0, 1, 0x40 };
    fpvos_lat_one one = { .us = { 9000, 6000, 4000, 8000, 27000 }, .capture = 1 };
    while (GET(g_flying)) {
        fc_say(ui, 130, batt, sizeof batt);
        arm(ui, GET(g_armed));
        fpvos_ui_osd(ui, &osd);
        (void)fpvos_ui_au(ui, picture, sizeof picture, 0, now_us());
        one.capture += 20000u;
        fpvos_ui_picture(ui, &one, now_us(), 0u);
        usleep(5000);
    }
    return NULL;
}

/* ---- the Companion's page (test/fpvos_companion_test.c has all it may send): a request on the mod's stream, its answer's text ---- */
static const char *page_asks(uint32_t command, const char *text, int *status) {
    static uint8_t b[36 + 4096];
    struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "./fpvos/stream.sock" };
    const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    assert(fd >= 0 && connect(fd, (struct sockaddr *)&a, sizeof a) == 0);
    const uint32_t n = (uint32_t)strlen(text);
    memset(b, 0, 36);
    memcpy(b, "OTRA", 4), b[6] = 1, memcpy(b + 12, &command, 4), memcpy(b + 20, &n, 4), memcpy(b + 36, text, n);
    uint32_t c = ~0u;
    for (uint32_t i = 0; i < 36u + n; i++) {
        c ^= b[i];
        for (int k = 0; k < 8; k++) c = c & 1u ? c >> 1 ^ 0xedb88320u : c >> 1;
    }
    c = ~c, memcpy(b + 32, &c, 4);
    assert(send(fd, b, 36u + n, MSG_NOSIGNAL) == (ssize_t)(36u + n) && recv(fd, b, 36, MSG_WAITALL) == 36);
    uint32_t got;
    memcpy(&got, b + 20, 4);
    assert(got >= 4 && got <= 4004 && recv(fd, b + 36, got, MSG_WAITALL) == (ssize_t)got);
    close(fd);
    b[36 + got] = 0;
    memcpy(status, b + 36, 4);
    return (const char *)b + 40;
}

int main(int argc, char **argv) {
    assert(argc == 4);
    setvbuf(stdout, NULL, _IOLBF, 0);
    g_assets = argv[1];
    FILE *f = fopen(argv[3], "r");
    assert(f && fread(g_page, 1, sizeof g_page - 1, f) > 1000);
    fclose(f);
    assert(chdir(argv[2]) == 0);
    const char *const dev[2] = { FPVOS_INPUT_DIR TG_KEY_OK_DEV, FPVOS_INPUT_DIR TG_KEY_UP_DEV };
    for (int i = 0; i < 2; i++) assert(mkfifo(dev[i], 0600) == 0 && (g_dev[i] = open(dev[i], O_RDWR)) >= 0);
    fpvos_ui_video_prepare(".");
    assert(setenv("TG_RUN_ROOT", ".", 1) == 0);
    const fpvos_ui_cfg cfg = { .video = (fpvos_video_out *)&g_panel, .data_dir = ".", .run_root = ".", .sample = sample, .act = act, .latency = latency };
    SET(g_pairing, 1);
    fpvos_ui *ui = fpvos_ui_start(&cfg);
    assert(ui);
    until(&g_wholes, 1, 5000);
    until(&g_claimed, FPVOS_KEYS_OK, 1000);
    assert(GET(g_ui) == FPVOS_UI_UNSEEN && !fpvos_ui_gone(ui));

    /* pairing: its seconds count down, and little is sent for them */
    usleep(500000);
    const int n0 = GET(g_shows);
    const uint64_t s0 = GET(g_sent);
    usleep(2200000);
    const int n = GET(g_shows) - n0;
    const double each = 100.0 * (double)(GET(g_sent) - s0) / (n ? n : 1) / (FPVOS_INK_W * FPVOS_INK_H);
    printf("pairing: %d drawings in 2.2 s, %.1f %% of the screen each\n", n, each);
    assert(n >= 2 && each < 30.0);

    /* a slow screen: a press still counts soon */
    SET(g_slow_ms, 50);
    uint64_t worst = 0;
    for (int i = 0; i < 6; i++) {
        press(TG_KEY_OK_CODE);
        uint64_t t = until(&g_claimed, FPVOS_KEYS_MENU, 1000);
        if (t > worst) worst = t;
        usleep(137000);
        press(TG_KEY_BACK_CODE);
        t = until(&g_claimed, FPVOS_KEYS_OK, 1000);
        if (t > worst) worst = t;
        usleep(161000);
    }
    SET(g_slow_ms, 0);
    printf("a press took at most %.1f ms with sendings of 50 ms\n", (double)worst / 1000.0);
    assert(worst < 200000u);

    /* the first BACK stopped the pairing, with the menu open, and the others did not ask again */
    (void)until(&g_acts[FPVOS_UI_DO_UNPAIR], 1, 1000);
    press(TG_KEY_BACK_CODE);
    usleep(300000);
    SET(g_pairing, 0);
    usleep(500000);
    press(TG_KEY_BACK_CODE);
    usleep(300000);
    assert(GET(g_acts[FPVOS_UI_DO_UNPAIR]) == 1 && !GET(g_acts[FPVOS_UI_DO_PAIR]) && !GET(g_acts[FPVOS_UI_DO_STOP]));
    assert(GET(g_claimed) == FPVOS_KEYS_MENU && !GET(g_stills)); /* with no pairing it opens the gallery; there is no video for its tile */
    press(TG_KEY_BACK_CODE);
    until(&g_claimed, FPVOS_KEYS_OK, 1000);

    /* the radio starts anew: every button is ours, and down opens nothing of DJI's; then as before */
    SET(g_restarting, 1);
    until(&g_claimed, FPVOS_KEYS_MENU, 1000);
    press(TG_KEY_DOWN_CODE);
    usleep(300000);
    assert(GET(g_ui) == FPVOS_UI_UNSEEN && GET(g_claimed) == FPVOS_KEYS_MENU);
    SET(g_restarting, 0);
    until(&g_claimed, FPVOS_KEYS_OK, 1000);

    /* down is DJI's quick bar, and gives the buttons back */
    press(TG_KEY_DOWN_CODE);
    until(&g_ui, FPVOS_UI_SHOWN, 1000);
    until(&g_claimed, FPVOS_KEYS_NONE, 1000);
    press(TG_KEY_BACK_CODE);
    until(&g_ui, FPVOS_UI_UNSEEN, 1000);
    until(&g_claimed, FPVOS_KEYS_OK, 1000);

    /* a link: every row of every tab, its values stepped through and taken, with the receiver's threads at work */
    SET(g_linked, 1), SET(g_flying, 1);
    air_info(ui);
    pthread_t thr;
    assert(pthread_create(&thr, NULL, flight, ui) == 0);
    usleep(700000);
    /* the gallery on the live picture: its still once, STATS with the video in its hole, a new still after it, and arming closes it all */
    press(TG_KEY_BACK_CODE);
    until(&g_claimed, FPVOS_KEYS_MENU, 1000);
    until(&g_stills, 1, 2000);
    usleep(300000);
    assert(GET(g_stills) == 1 && !GET(g_slot));
    press(TG_KEY_RIGHT_CODE), usleep(100000), press(TG_KEY_OK_CODE);
    until(&g_slot, 1, 1000);
    assert(GET(g_slot_x) == 1310 && abs(GET(g_slot_y) - 28) <= 2);
    usleep(1200000);
    assert(GET(g_stills) == 1);
    press(TG_KEY_BACK_CODE);
    until(&g_slot, 0, 1000);
    until(&g_stills, 2, 2000);
    press(TG_KEY_OK_CODE);
    until(&g_slot, 1, 1000);
    SET(g_armed, 1);
    until(&g_slot, 0, 2000);
    until(&g_claimed, FPVOS_KEYS_OK, 2000);
    SET(g_armed, 0);
    usleep(500000);
    srand(7);
    const uint64_t t0 = now_us();
    for (int i = 0; now_us() - t0 < 15000000u; i++) {
        static const int code[] = { TG_KEY_OK_CODE, TG_KEY_OK_CODE, TG_KEY_OK_CODE, TG_KEY_DOWN_CODE, TG_KEY_DOWN_CODE, TG_KEY_DOWN_CODE, TG_KEY_DOWN_CODE,
                                    TG_KEY_RIGHT_CODE, TG_KEY_RIGHT_CODE, TG_KEY_LEFT_CODE, TG_KEY_UP_CODE, TG_KEY_UP_CODE, TG_KEY_BACK_CODE };
        if (GET(g_claimed) != FPVOS_KEYS_MENU) press(TG_KEY_OK_CODE), usleep(30000);
        press(code[(unsigned)rand() % (sizeof code / sizeof code[0])]);
        usleep(12000);
    }
    printf("the walk: %d settings written, %d the page does not have; asked: stop %d, restart %d, radio %d, pair %d, search %d\n", GET(g_written), GET(g_bad),
           GET(g_acts[FPVOS_UI_DO_STOP]), GET(g_acts[FPVOS_UI_DO_RESTART]), GET(g_acts[FPVOS_UI_DO_RADIO]), GET(g_acts[FPVOS_UI_DO_PAIR]), GET(g_acts[FPVOS_UI_DO_SEARCH]));
    assert(GET(g_written) >= 5 && !GET(g_bad));

    /* the Companion's page, with the receiver's threads at work: the HUD's layout read, changed and read back; nothing else is taken */
    int status = -1;
    assert(strstr(page_asks(203, "", &status), "\ncanopy_right_big: ") && status == 0);
    assert(!strcmp(page_asks(204, "format: 1\ncanopy_right_big: altitude\nhud_inset: 6\n", &status), "OK") && status == 0);
    const char *now_has = page_asks(203, "", &status);
    assert(strstr(now_has, "\ncanopy_right_big: altitude\n") && strstr(now_has, "\nhud_inset: 6\n") && status == 0);
    printf("the page was refused a setting of the radio: %s\n", page_asks(204, "tx_power: 30\n", &status));
    assert(status == -1);

    /* arming closes the menu; the link goes and comes back in flight */
    press(TG_KEY_OK_CODE);
    usleep(100000);
    SET(g_armed, 1);
    usleep(1500000);
    assert(fpvos_ui_armed(ui) == 1 && GET(g_claimed) == FPVOS_KEYS_OK);
    SET(g_gone_picture, 1);
    usleep(600000);
    SET(g_linked, 0);
    usleep(700000);
    assert(fpvos_ui_armed(ui) == -1);
    /* another air unit, at 720p100: its mode is the pictures', by the rate the list has it with */
    assert(GET(g_air_mode) == 1080050 || !GET(g_air_mode));
    SET(g_fast, 1);
    SET(g_gone_picture, 0), SET(g_linked, 1);
    until(&g_air_mode, 720120, 1000);
    usleep(500000);
    SET(g_flying, 0);
    pthread_join(thr, NULL);

    const uint64_t t1 = now_us();
    fpvos_ui_stop(ui);
    printf("stopped in %u ms\n", (unsigned)((now_us() - t1) / 1000u));
    assert(now_us() - t1 < 1000000u);
    assert(GET(g_claimed) == FPVOS_KEYS_NONE);

    /* what was chosen is there again, and it starts a second time */
    assert(access("kestrel.conf", F_OK) == 0);
    SET(g_wholes, 0);
    ui = fpvos_ui_start(&cfg);
    assert(ui);
    until(&g_wholes, 1, 5000);
    usleep(300000);
    assert(strstr(page_asks(203, "", &status), "\ncanopy_right_big: altitude\n")); /* the page's change as well */

    SET(g_linked, 0), SET(g_acts[FPVOS_UI_DO_RESTART], 0);
    usleep(400000);
    /* RADIO > Bind: asked for once, the menu closes; one BACK calls it off, before the radio is up for it or after */
    for (int late = 0; late < 2; late++) {
        static const int way[] = { TG_KEY_OK_CODE, TG_KEY_RIGHT_CODE, TG_KEY_OK_CODE, TG_KEY_LEFT_CODE, TG_KEY_LEFT_CODE, TG_KEY_LEFT_CODE, TG_KEY_LEFT_CODE,
                                   TG_KEY_LEFT_CODE, TG_KEY_LEFT_CODE, TG_KEY_OK_CODE };
        SET(g_acts[FPVOS_UI_DO_PAIR], 0), SET(g_acts[FPVOS_UI_DO_UNPAIR], 0);
        for (size_t i = 0; i < sizeof way / sizeof way[0]; i++) press(way[i]), usleep(40000);
        until(&g_acts[FPVOS_UI_DO_PAIR], 1, 1000);
        until(&g_claimed, FPVOS_KEYS_OK, 1000);
        SET(g_restarting, 1), SET(g_pairing, late);
        usleep(400000);
        if (late) SET(g_restarting, 0), usleep(400000);
        press(TG_KEY_BACK_CODE);
        until(&g_acts[FPVOS_UI_DO_UNPAIR], 1, 1000);
        SET(g_restarting, 0), SET(g_pairing, 0);
        usleep(600000);
        assert(GET(g_acts[FPVOS_UI_DO_PAIR]) == 1 && GET(g_acts[FPVOS_UI_DO_UNPAIR]) == 1 && !GET(g_acts[FPVOS_UI_DO_RESTART]));
    }
    fpvos_ui_stop(ui);
    puts("fpvos_kestrel_test: ok");
    return 0;
}
