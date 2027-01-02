/*
 * fpvos_kestrel.c: the UI of a session (fpvos_ui.h) as fpvOS's other receivers have it. The screens are kestrel-gnd's own
 * (libkestrel_goggles.a, its app/goggles.h): HUD, menus, idle screen, Stats. This file joins them to the goggles: one
 * thread reads the buttons, tells the library what the receiver and the settings page say, does what it asks for, and
 * gives its drawings to the screen layer. Settings the page has stay the page's; the rest is in the library's own file.
 *
 * DJI's UI is invisible but for while it is in use: its quick bar (down: record, defog, brightness), menu or a popup. Then
 * the HUD makes way for it, the OSD stays, and the buttons are DJI's.
 *
 * kestrel-gnd (https://github.com/gehee/kestrel-gnd) is Copyright (C) 2026 gehee and the kestrel-gnd contributors, free
 * software under the GNU General Public License, version 3, and comes WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt.
 *
 * Parts of this file are derived from Open8030 (https://github.com/gehee/Open8030): link_rate_kbps() of
 * src/rf_device.c.
 * Copyright (c) 2026 mh1412 and contributors. MIT License; see LICENSES/MIT-Open8030.txt.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only AND MIT
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_beep.h"
#include "fpvos_bind.h"
#include "fpvos_channels.h"
#include "fpvos_companion.h"
#include "fpvos_layers.h"
#include "fpvos_picture.h"
#include "fpvos_session.h"
#include "fpvos_streamrec.h"
#include "fpvos_ui.h"
#include "fpvos_ui_air.h"
#include "fpvos_ui_hud.h"
#include "fpvos_ui_settings.h"
#include "fpvos_video.h"
#include "fpvos_view_internal.h"
#include "goggles.h" /* kestrel-gnd's */
#include "tg_contract.h"
#include "tg_fpvos_contract.h"

#ifndef FPVOS_INPUT_DIR /* a test has its own */
#define FPVOS_INPUT_DIR "/dev/input/"
#endif
#define UI_SETTINGS  "kestrel.conf"
#define UI_ASSET     "canopy-font.kuf" /* one of the library's: they are all in one directory */
#define VALUES_US     250000u  /* what the receiver knows is told this often */
#define PICTURES_US   50000u   /* and the pictures shown, for the Stats screen */
#define SECOND_US    1000000u
#define SLOW_US      5000000u  /* the goggles' own readings */
#define BAR_US       4000000u  /* DJI's quick bar, if it never says it is in use */
#define BACK_EXIT_US 4000000u  /* hold Back this long to exit fpvOS and return to DJI */
#define HOLD_US     30000000u  /* all buttons are kept at most this long while the radio starts */
#define SLOW_DRAW_US   40000u  /* a drawing that takes longer is worth a line in the log, */
#define TELL_US      5000000u  /* at most this often */
#define REC_SIGN_US   600000u  /* the preload hides the rest of DJI's screen by then */
#define SHOWN_MOST   256       /* pictures waiting for the UI's thread */

/* kestrel-air's feature bits past the version message's eight, as the library has them (radio/ar8030_link.hpp) */
enum { KG_FEAT_864P144 = 0x100, KG_FEAT_PWR400 = 0x800, KG_FEAT_MAXEXP = 0x1000, KG_FEAT_STRIPS = 0x2000, KG_FEAT_720P90 = 0x4000,
       KG_FEAT_ANTIFLICKER = 0x8000, KG_FEAT_1080P120 = 0x20000, KG_FEAT_50FPS = 0x40000 };
enum { BIND_SHUT, BIND_OPEN, BIND_BOUND, BIND_NONE_FOUND }; /* kg_goggles_link.bind */

typedef struct { fpvos_lat_one one; uint64_t shown_us; uint32_t skipped; } ui_shown;

struct fpvos_ui {
    fpvos_ui_cfg cfg;
    pthread_t thread;
    char assets[384];
    int done, gone;   /* atomic: stop asked for; it cannot go on */
    int alerts_off;   /* atomic: bit FPVOS_TONE_* */
    int fc_armed;     /* atomic. -1: nothing says */
    int ar_ask;       /* atomic: fpvos_ui_ar() */
    uint64_t osd_us;  /* atomic: when the air unit's last OSD screen came */
    kg_goggles *kg;   /* atomic: open, for the receiver's threads */
    int kg_users;     /* atomic: in-flight fpvos_ui_au / fpvos_ui_strip readers drained before kg_goggles_close */
    fpvos_srec *srec; /* the camera stream recorder */

    pthread_mutex_t mu; /* guards screen, parser, and what waits below */
    ar8030_osd_screen screen;
    fpvos_ui_parser parser;
    ui_shown shown[SHOWN_MOST];
    unsigned shown_n;
    uint32_t skipped_seen;

    /* the thread's own */
    int key_fd[2], keys_ok;
    fpvos_ui_page page;
    fpvos_ui_pairs changes; /* of the page, not written yet */
    pid_t writer;           /* the settings page's writer, 0: none */
    fpvos_ui_air air;
    fpvos_ui_fc fc;
    fpvos_ui_link link;
    int stop_asked, restart_asked;
    int linked_was, binding, cancelling, bind_over;
    int bind_asked, bind_ready; /* Bind was pressed and has not begun; the radio has been up for it */
    int shut;             /* close what is open: Bind was pressed */
    int boxed;            /* the video is in the Stats page's hole */
    uint64_t restart_us;  /* since when the radio starts anew, 0: it does not */
    struct { uint32_t n; uint64_t since, sum, most, sent_sum, sent_most, cpu_sum; } draws; /* with the menu open, for the log */
    uint64_t sent_us, told_us; /* the last drawing: how long the screen took it, 0: there was none; the last line on a slow one */
    uint64_t pairing_since, bound_at, bind_failed_at, armed_at, flying_since, heard_us[5];
    uint64_t rec_us;     /* since when something records, 0: nothing */
    uint64_t bar_until;  /* the buttons are DJI's until then: its quick bar was asked for */
    uint64_t back_down_us, back_buzz_us; /* since when Back is held down, 0: not held; last continuous exit buzz */
    int bar_busy, dji, back_exit_ready;
    int picture_pct, picture_want, fcc; /* as the video and the radio were started with; as chosen */
    int audio_rec, iq_rec, iq_rec_source, luma_on, ar_demo, demo_armed;
    uint64_t demo_t0_us, demo_last_us, demo_hold_until;
    int pct, temp;
    int left, top, w, h, given; /* the drawings' place and size on the screen; one was taken */
    uint32_t *px;
    uint32_t *ar_px[3];       /* when picture_pct < 100: single w x h backing buffer in ar_px[0] (saves ~13 MB RAM on N3) */
    int ar_ion_buf;           /* GFX1 ION ring buffer index acquired in on_layer() for on_layer_show() blit */
    unsigned ar_border_dirty; /* atomic 3-bit mask: which GFX1 ring buffers need border clear */
    fpvos_ink dirty;
};

#if defined(__GNUC__) && !defined(__APPLE__)
/* Optional VIO luma hook: if libkestrel_goggles.a exports kg_goggles_luma(), feed 30 Hz c2d 480x270 NV12 luma while AR is active. */
void kg_goggles_luma(kg_goggles *g, const uint8_t *y, int w, int h, int stride, uint64_t cap_us) __attribute__((weak));
#endif

/* What a link carries at `mcs` and `mhz`, kbps; 0: not known. Open8030's link_rate_kbps() (MIT), which gives stock's figure: eight blocks
 * a cycle of 288 symbols x the modulation's bits, doubled per width step from 5 MHz (40 MHz are coded as 20 and take a shorter cycle), seven
 * bytes off per group of code words. MCS -1 is MCS 0 with each bit twice. */
static int fpvos_rate_kbps(int mcs, int mhz) {
    static const uint8_t bits[5] = { 1, 2, 4, 6, 8 }, cr[16] = { 0,0,0,1,2,0,1,2,0,1,2,0,1,2,0,1 };
    static const uint8_t mod[16] = { 0,0,0,0,0,1,1,1,2,2,2,3,3,3,4,4 }, grp[3] = { 4, 4, 8 };
    if (mcs < -1 || mcs > 13 || (mhz != 5 && mhz != 10 && mhz != 20 && mhz != 40)) return 0;
    const int index = mcs + 2, shift = (mhz == 5 ? 2 : mhz == 10 ? 3 : 4) - (index == 0 ? 2 : index == 1 ? 1 : 0);
    const uint32_t coded = (bits[mod[index]] * 288u) << shift, c = cr[index];
    const uint32_t groups = (coded / 2304u + grp[c] - 1u) / grp[c];
    const int bytes = (int)(coded * (c + 1u) / (c + 2u) / 8u) - 7 * (int)groups;
    return bytes > 0 ? (int)((uint64_t)bytes * 64000u / (mhz == 40 ? 4234u : 5634u)) : 0;
}

static uint64_t ui_now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* ---- the goggles' own readings, and the files the preload looks for ---- */

/* percent charged, from the last report dji_sys wrote to the system log. -1: not known */
static int ui_goggles_battery(void) {
    enum { TAIL_SZ = 32 * 1024 };
    char *buf = malloc(TAIL_SZ + 1u);
    if (!buf) return -1;
    FILE *f = fopen(TG_PATH_BLACKBOX_LOG, "re");
    if (!f) { free(buf); return -1; }
    size_t got = 0;
    if (fseek(f, 0, SEEK_END) == 0) {
        const long n = ftell(f), take = n > TAIL_SZ ? TAIL_SZ : n;
        if (take > 0 && fseek(f, n - take, SEEK_SET) == 0) got = fread(buf, 1, (size_t)take, f);
    }
    fclose(f);
    for (size_t i = 0; i < got; i++)
        if (!buf[i]) buf[i] = ' ';
    while (got && buf[got - 1] != '\n') got--; /* not a line that is still being written */
    buf[got] = 0;
    const char *last = NULL;
    for (const char *q = strstr(buf, "real_soc:"); q; q = strstr(q + 1, "real_soc:")) last = q;
    int v = 0;
    const int ok = last && sscanf(last, "real_soc:%d", &v) == 1 && v >= 0 && v <= 100;
    free(buf);
    return ok ? v : -1;
}

/* degrees C: the hottest of their processor chip's sensors (thousandths there) */
static int ui_goggles_temp(void) {
    int hottest = AR8030_NO_TEMP;
    for (int i = 0; i < 5; i++) {
        char path[128];
        snprintf(path, sizeof path, TG_FPVOS_SOC_TEMP_PATH, i);
        FILE *f = fopen(path, "re");
        if (!f) continue;
        int v = 0;
        if (fscanf(f, "%d", &v) == 1 && v > -40000 && v < 150000 && (hottest == AR8030_NO_TEMP || v / 1000 > hottest)) hottest = v / 1000;
        fclose(f);
    }
    return hottest;
}

/* room left on the recordings' card, MB; -1: no card */
static int ui_card_room(void) {
    struct statvfs v;
    if (access(TG_FPVOS_CARD_MOUNT, F_OK) != 0 || statvfs(TG_FPVOS_CARD_MOUNT, &v) != 0) return -1;
    return (int)((uint64_t)v.f_bavail * v.f_frsize / (1024u * 1024u));
}

/* Armed by what the flight controller draws, for a link that carries no MSP_STATUS: its OSD says DISARMED until it
 * arms. -1: that word has not been seen, so its absence says nothing. */
static int ui_osd_armed(const ar8030_osd_screen *o) {
    static int seen;
    int words = 0;
    for (int r = 0; r < AR8030_OSD_ROWS; r++) {
        char line[AR8030_OSD_COLS + 1];
        for (int i = 0; i < AR8030_OSD_COLS; i++) line[i] = o->cell[r][i] ? (char)o->cell[r][i] : ' ';
        line[AR8030_OSD_COLS] = 0;
        if (strstr(line, "DISARMED") || strstr(line, "STATS") || strstr(line, "MENU")) return seen = 1, 0;
        words |= (int)(strspn(line, " ") < AR8030_OSD_COLS);
    }
    return seen && words ? 1 : -1;
}

static void ui_channel(fpvos_ui *ui, int chosen) {
    char path[320], text[32];
    snprintf(path, sizeof path, "%s/" TG_FPVOS_CONF_FILE, ui->cfg.data_dir);
    fpvos_ch_text(chosen, text, sizeof text);
    FILE *f = fopen(path, "we"); /* as channels.c writes it */
    if (!f) return;
    const int ok = fputs(text, f) >= 0;
    if (fclose(f) != 0 || !ok) printf("join: ui: the channel was not saved\n");
}

/* A file in the run folder that the preload looks for (preload/record.c) */
static void ui_flag(const fpvos_ui *ui, const char *name, int on) {
    char path[320];
    snprintf(path, sizeof path, "%s/fpvos/%s", ui->cfg.run_root, name); /* the mod's own folder: the preload's */
    if (!on) {
        (void)unlink(path);
        return;
    }
    const int fd = open(path, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
    if (fd >= 0) close(fd);
}

static const char *ui_key_name(int code) {
    return code == TG_KEY_UP_CODE ? "up" : code == TG_KEY_DOWN_CODE ? "down" : code == TG_KEY_LEFT_CODE ? "left"
         : code == TG_KEY_RIGHT_CODE ? "right" : code == TG_KEY_OK_CODE ? "ok" : code == TG_KEY_BACK_CODE ? "back" : NULL;
}

static int ui_busy(const fpvos_ui *ui) {
    char path[320];
    snprintf(path, sizeof path, "%s/%s", ui->cfg.run_root, TG_FILE_UI_BUSY);
    return access(path, F_OK) == 0;
}

static void ui_ask(fpvos_ui *ui, int what) { ui->cfg.act(what, ui->cfg.ctx); }

/* ---- from the receiver's threads ---- */

static int ui_demo_on(const fpvos_ui *ui) {
    /* Auto-yield to real flight telemetry the instant a real flight controller is armed. */
    return __atomic_load_n(&ui->ar_demo, __ATOMIC_RELAXED) && __atomic_load_n(&ui->fc_armed, __ATOMIC_RELAXED) != 1;
}

/* Every MSP message of the flight controller's, its OSD's among them; under ui->mu */
static void ui_msp(uint16_t cmd, const uint8_t *payload, size_t len, void *ctx) {
    fpvos_ui *ui = ctx;
    fpvos_srec_msp(ui->srec, cmd, payload, len);
    if (ui_demo_on(ui) && (cmd == 101u || (cmd >= 106u && cmd <= 109u))) return; /* demo owns synthetic pose/GPS while disarmed */
    kg_goggles *kg = __atomic_load_n(&ui->kg, __ATOMIC_ACQUIRE);
    if (kg) kg_goggles_msp(kg, cmd, payload, len);
}

static void ui_parser_reset(fpvos_ui *ui) {
    fpvos_ui_air_init(&ui->parser);
    ui->parser.on_msp = ui_msp;
    ui->parser.msp_ctx = ui;
}

void fpvos_ui_osd(fpvos_ui *ui, const ar8030_osd_screen *screen) {
    if (!ui) return;
    pthread_mutex_lock(&ui->mu);
    memcpy(&ui->screen, screen, sizeof ui->screen);
    __atomic_store_n(&ui->osd_us, ui_now_us(), __ATOMIC_RELAXED);
    pthread_mutex_unlock(&ui->mu);
}

void fpvos_ui_air_bytes(fpvos_ui *ui, const uint8_t *data, size_t len) {
    if (!ui) return;
    pthread_mutex_lock(&ui->mu);
    fpvos_ui_air_push(&ui->parser, data, len);
    pthread_mutex_unlock(&ui->mu);
}

int fpvos_ui_au(fpvos_ui *ui, const uint8_t *annexb, size_t len, int keyframe, uint64_t time_us) {
    if (!ui) return 0;
    __atomic_add_fetch(&ui->kg_users, 1, __ATOMIC_ACQ_REL);
    kg_goggles *kg = __atomic_load_n(&ui->kg, __ATOMIC_ACQUIRE);
    if (kg && !ui_demo_on(ui)) kg_goggles_picture(kg, annexb, len);
    __atomic_sub_fetch(&ui->kg_users, 1, __ATOMIC_RELEASE);
    if (!ui->srec) return 0;
    fpvos_srec_au(ui->srec, annexb, len, keyframe, time_us);
    return fpvos_srec_wants_key(ui->srec);
}

void fpvos_ui_strip(fpvos_ui *ui, const uint8_t *annexb, size_t len) {
    if (!ui) return;
    __atomic_add_fetch(&ui->kg_users, 1, __ATOMIC_ACQ_REL);
    kg_goggles *kg = __atomic_load_n(&ui->kg, __ATOMIC_ACQUIRE);
    if (kg && !ui_demo_on(ui)) kg_goggles_picture(kg, annexb, len);
    __atomic_sub_fetch(&ui->kg_users, 1, __ATOMIC_RELEASE);
}

void fpvos_ui_audio(fpvos_ui *ui, const uint8_t *data, size_t len, int port) {
    if (ui && ui->srec) fpvos_srec_audio(ui->srec, data, len, port);
}

int fpvos_ui_audio_wanted(const fpvos_ui *ui) {
    return ui && ui->srec && fpvos_srec_wants_audio(ui->srec);
}

/* From the control thread, and from cfg.latency() in ours: kept until ours tells the library */
void fpvos_ui_picture(fpvos_ui *ui, const fpvos_lat_one *one, uint64_t shown_us, uint32_t lost) {
    (void)lost; /* the link's sample has it */
    if (!ui) return;
    uint32_t skipped = 0u;
    fpvos_video_stats(ui->cfg.video, NULL, NULL, &skipped, NULL);
    pthread_mutex_lock(&ui->mu);
    if (ui->shown_n < SHOWN_MOST) {
        ui->shown[ui->shown_n++] = (ui_shown){ *one, shown_us, skipped > ui->skipped_seen ? skipped - ui->skipped_seen : 0u };
        ui->skipped_seen = skipped;
    }
    pthread_mutex_unlock(&ui->mu);
}

static void ui_pictures(fpvos_ui *ui) {
    static ui_shown got[SHOWN_MOST];
    ui->cfg.latency(ui->cfg.ctx);
    pthread_mutex_lock(&ui->mu);
    const unsigned n = ui->shown_n;
    memcpy(got, ui->shown, n * sizeof got[0]);
    ui->shown_n = 0u;
    pthread_mutex_unlock(&ui->mu);
    for (unsigned i = 0; i < n; i++) {
        const fpvos_lat_one *o = &got[i].one;
        const kg_goggles_shown s = {
            .shown_us = got[i].shown_us, .capture_us = o->capture, .keyframe = o->keyframe != 0, .skipped = (int)got[i].skipped,
            .air_ms = (float)o->us[FPVOS_LAT_AIR] / 1000.0f, .radio_ms = (float)o->us[FPVOS_LAT_RADIO] / 1000.0f,
            .decode_ms = (float)o->us[FPVOS_LAT_DECODER] / 1000.0f, .screen_ms = (float)o->us[FPVOS_LAT_PANEL] / 1000.0f,
            .exposure_ms = (float)ui->air.exposure_us / 1000.0f, .readout_ms = (float)ui->air.readout_us / 1000.0f,
            .radio_estimated = 1, /* fpvos_latency.h: against the fastest one, whose own time is taken to be a burst's */
        };
        kg_goggles_shown_picture(ui->kg, &s);
    }
}

int fpvos_ui_quiet(const fpvos_ui *ui, int tone) {
    return ui && tone > FPVOS_TONE_NONE && tone < FPVOS_TONES && (__atomic_load_n(&ui->alerts_off, __ATOMIC_RELAXED) >> tone & 1);
}
int fpvos_ui_armed(const fpvos_ui *ui) { return ui ? __atomic_load_n(&ui->fc_armed, __ATOMIC_RELAXED) : -1; }
int fpvos_ui_lead_tight(const fpvos_ui *ui) { (void)ui; return 0; }
int fpvos_ui_ar(const fpvos_ui *ui) { return ui ? __atomic_load_n(&ui->ar_ask, __ATOMIC_RELAXED) : -1; }
int fpvos_ui_gone(const fpvos_ui *ui) { return !ui || __atomic_load_n(&ui->gone, __ATOMIC_ACQUIRE); }

int fpvos_ui_picture_size(const char *data_dir) {
    char path[384];
    snprintf(path, sizeof path, "%s/" UI_SETTINGS, data_dir);
    const int pct = kg_goggles_picture_size(path);
    return pct >= FPVOS_PICTURE_LEAST && pct < 100 ? pct : 100;
}

void fpvos_ui_video_prepare(const char *data_dir) {
    char line[128];
    if (!fpvos_ui_wanted(fpvos_setting_text(TG_FPVOS_UI_KEY, line, sizeof line))) return;
    const int pct = fpvos_ui_picture_size(data_dir);
    fpvos_video_picture_size(pct);
    fpvos_video_with_box(pct); /* the Stats page's hole, which is as large as the UI is */
}

/* ---- the settings page ---- */

static void ui_read_page(fpvos_ui *ui) {
    fpvos_ui_page *p = &ui->page;
    const fpvos_air_want air = fpvos_setting_air();
    char line[128];
    p->width = fpvos_setting_width();
    p->max_mcs = fpvos_setting_max_mcs();
    p->profile = fpvos_setting_profile();
    p->sync = fpvos_setting_sync();
    p->strips = fpvos_setting_strips();
    p->power = air.power;
    p->low_power = air.low_power;
    p->fcc = *fpvos_setting_text(TG_FPVOS_FCC_POWER_KEY, line, sizeof line) == '1';
    fpvos_setting_air_set(p->air);
    const char *ar = fpvos_setting_text("audio_record", line, sizeof line);
    const int audio_on = (*ar != '0');
    if (audio_on != ui->audio_rec) {
        ui->audio_rec = audio_on;
        fpvos_srec_set_audio(ui->srec, audio_on);
    }
    const int iq_on = *fpvos_setting_text(TG_FPVOS_IQ_REC_KEY, line, sizeof line) == '1';
    if (iq_on != __atomic_load_n(&ui->iq_rec, __ATOMIC_RELAXED)) {
        __atomic_store_n(&ui->iq_rec, iq_on, __ATOMIC_RELAXED);
        printf("join: ui: IQ blackbox recording %s\n", iq_on ? "ON" : "OFF");
    }
    const int demo_on = *fpvos_setting_text("ar_demo", line, sizeof line) == '1';
    if (demo_on != __atomic_load_n(&ui->ar_demo, __ATOMIC_RELAXED)) {
        __atomic_store_n(&ui->ar_demo, demo_on, __ATOMIC_RELAXED);
        ui->demo_t0_us = demo_on ? ui_now_us() : 0u;
        ui->demo_last_us = 0u;
        printf("join: ui: AR Demo mode (no GPS) %s\n", demo_on ? "ON" : "OFF");
    }
}

/* The changes wait for the writer before them: a later one of the same setting takes its place */
static void ui_change(fpvos_ui *ui, const char *key, const char *value) {
    fpvos_ui_pairs *p = &ui->changes;
    const size_t n = strlen(key);
    for (int i = 0; i < p->n; i++)
        if (!strncmp(p->s[i], key, n) && p->s[i][n] == '=') {
            snprintf(p->s[i], sizeof p->s[i], "%s=%s", key, value);
            return;
        }
    if (p->n == FPVOS_UI_PAIRS) printf("join: ui: too many changes at once: one was left out\n");
    fpvos_ui_pair(p, key, value);
}

static void ui_write_page(fpvos_ui *ui) {
    if (ui->writer) {
        int status = 0;
        const pid_t got = waitpid(ui->writer, &status, WNOHANG);
        if (!got) return;
        if (got == ui->writer && (!WIFEXITED(status) || WEXITSTATUS(status))) printf("join: ui: the settings page refused a change\n");
        ui->writer = 0;
        ui_read_page(ui);
    }
    if (!ui->changes.n) return;
    const char *args[FPVOS_UI_PAIRS];
    int n = 0;
    for (int i = 0; i < ui->changes.n; i++) { /* those that say something else than the page does */
        char key[48], line[128];
        const char *eq = strchr(ui->changes.s[i], '=');
        if (!eq) continue;
        snprintf(key, sizeof key, "%.*s", (int)(eq - ui->changes.s[i]), ui->changes.s[i]);
        const char *is = fpvos_setting_text(key, line, sizeof line);
        const size_t len = strcspn(is, "\r\n");
        if (len != strlen(eq + 1) || memcmp(is, eq + 1, len)) args[n++] = ui->changes.s[i];
    }
    if (n) {
        const pid_t pid = fpvos_setting_write(args, n);
        if (pid > 0) ui->writer = pid;
        else printf("join: ui: the settings page was not written\n");
    }
    ui->changes.n = 0;
}

/* ---- what the library asks for ---- */

static void ui_send(fpvos_ui *ui, const fpvos_ui_menu_act *a) {
    fpvos_ui_write w;
    switch (fpvos_ui_send(a, &w)) {
    case FPVOS_UI_TO_PAGE:
        for (int i = 0; i < w.page.n; i++) {
            char *eq = strchr(w.page.s[i], '=');
            if (!eq) continue;
            *eq = 0;
            ui_change(ui, w.page.s[i], eq + 1);
        }
        break;
    case FPVOS_UI_TO_VIDEO: (void)fpvos_setting_file(TG_FPVOS_VIDEO_FILE, w.file); break;
    case FPVOS_UI_TO_POWER: (void)fpvos_setting_file(TG_FPVOS_POWER_FILE, w.file); break;
    default: printf("join: ui: command 0x%02x has no such value here\n", a->cmd); break;
    }
}

static void on_air(void *ctx, uint8_t command, int32_t value) {
    if (command == AR8030_CMD_AR) { /* not a setting: the receiver's own thread has it asked for */
        __atomic_store_n(&((fpvos_ui *)ctx)->ar_ask, value != 0, __ATOMIC_RELAXED);
        return;
    }
    fpvos_ui_menu_act a = { .type = FPVOS_ACT_SEND, .cmd = command, .len = 4 };
    for (int i = 0; i < 4; i++) a.data[i] = (uint8_t)((uint32_t)value >> 8 * i);
    if (command == k_fpvos_set[FPVOS_SET_FOCUS].cmd) a.data[0] = 0, a.data[1] = (uint8_t)value;
    ui_send(ctx, &a);
}

static void on_video_mode(void *ctx, int width, int height, int fps) {
    const fpvos_ui_menu_act a = { .type = FPVOS_ACT_SEND, .cmd = FPVOS_UI_CMD_MODE, .len = 6,
        .data = { 0, (uint8_t)width, (uint8_t)(width >> 8), (uint8_t)height, (uint8_t)(height >> 8), (uint8_t)fps } };
    ui_send(ctx, &a);
}

static void on_ask(void *ctx, int what, int value) {
    fpvos_ui *ui = ctx;
    char t[16];
    switch (what) {
    case KG_ASK_EXIT:
        printf("join: ui: Exit to DJI\n");
        if (!ui->stop_asked) ui->stop_asked = 1, ui_ask(ui, FPVOS_UI_DO_STOP);
        break;
    case KG_ASK_BIND:
        if ((ui->binding || ui->bind_asked) && !ui->cancelling) break;
        printf("join: ui: pairing\n");
        ui->bind_asked = ui->shut = 1;
        ui->cancelling = 0;
        ui_ask(ui, FPVOS_UI_DO_PAIR);
        break;
    case KG_ASK_BIND_CANCEL:
        if ((!ui->binding && !ui->bind_asked) || ui->cancelling) break;
        printf("join: ui: pairing is cancelled\n");
        ui->cancelling = 1;
        ui->bind_asked = 0;
        ui_ask(ui, FPVOS_UI_DO_UNPAIR);
        break;
    case KG_ASK_RECORD: ui_flag(ui, TG_FPVOS_REC_REQUEST_FILE, 1); break; /* the preload has the recorder */
    case KG_ASK_CHANNEL:
        if (value <= 0) ui_channel(ui, value ? FPVOS_CH_HOP : FPVOS_CH_AUTO);
        for (int i = 0; value > 0 && i < FPVOS_NCH; i++)
            if (FPVOS_CH[i].mhz == value) ui_channel(ui, FPVOS_CH[i].index);
        break;
    case KG_ASK_SEARCH:
        if (!ui->link.linked && !ui->link.pairing) ui_ask(ui, FPVOS_UI_DO_SEARCH);
        break;
    case KG_ASK_BANDWIDTH:
        snprintf(t, sizeof t, "%d MHz", value > 0 ? value : 40);
        ui_change(ui, TG_FPVOS_WIDTH_KEY, t);
        break;
    case KG_ASK_MAX_MCS:
        if (value < 0) snprintf(t, sizeof t, "No limit");
        else snprintf(t, sizeof t, "MCS %d", value);
        ui_change(ui, TG_FPVOS_MAX_MCS_KEY, t);
        break;
    case KG_ASK_LINK_PROFILE:
        ui_change(ui, TG_FPVOS_PROFILE_KEY, value == KG_PROFILE_STEADY ? "Low latency" : value == KG_PROFILE_BITRATE ? "Quality" : "Balanced");
        break;
    case KG_ASK_REFRESH_SYNC: ui_change(ui, TG_FPVOS_SYNC_KEY, value ? "1" : "0"); break;
    case KG_ASK_FCC_POWER: ui_change(ui, TG_FPVOS_FCC_POWER_KEY, value ? "1" : "0"); break;
    case KG_ASK_PICTURE_SIZE: ui->picture_want = value >= FPVOS_PICTURE_LEAST && value < 100 ? value : 100; break;
    default: break;
    }
}

static void on_tone(void *ctx, int tone) {
    static const int k[] = { [KG_TONE_CLICK] = FPVOS_TONE_CLICK, [KG_TONE_STARTUP] = FPVOS_TONE_STARTUP, [KG_TONE_PAIRING] = FPVOS_TONE_PAIRING,
        [KG_TONE_LOW_BATTERY] = FPVOS_TONE_LOW_BATT, [KG_TONE_CRITICAL_BATTERY] = FPVOS_TONE_CRIT_BATT, [KG_TONE_FAILURE] = FPVOS_TONE_REC_FAIL };
    if (tone >= 0 && tone < (int)(sizeof k / sizeof k[0])) (void)fpvos_osd_link_tone(((fpvos_ui *)ctx)->cfg.osd, k[tone]);
}

/* What changed of the drawing: the layer is the whole screen, the drawing smaller with Picture Size, in its middle */
static void on_present(void *ctx, const uint32_t *argb, const kg_rect *changed, int n) {
    fpvos_ui *ui = ctx;
    const uint64_t t0 = ui_now_us();
    int w, h;
    fpvos_picture_dims(FPVOS_INK_W, FPVOS_INK_H, ui->picture_pct, &w, &h);
    const int whole = w == FPVOS_INK_W && h == FPVOS_INK_H; /* the library keeps the whole picture: it goes from there, not by ours */
    if (!whole && !ui->px) {
        ui->px = calloc((size_t)FPVOS_INK_W * FPVOS_INK_H, 4u);
        if (!ui->px) return;
    } else if (whole && ui->px) {
        free(ui->px);
        ui->px = NULL;
    }
    fpvos_ink_reset(&ui->dirty);
    for (int i = 0; i < n; i++) {
        const int x0 = changed[i].x < 0 ? 0 : changed[i].x, y0 = changed[i].y < 0 ? 0 : changed[i].y;
        const int x1 = changed[i].x + changed[i].width > w ? w : changed[i].x + changed[i].width;
        const int y1 = changed[i].y + changed[i].height > h ? h : changed[i].y + changed[i].height;
        if (x0 >= x1) continue;
        for (int y = y0; y < y1; y++) {
            if (!whole) memcpy(ui->px + (size_t)(ui->top + y) * FPVOS_INK_W + ui->left + x0, argb + (size_t)y * (size_t)w + x0, (size_t)(x1 - x0) * 4u);
            fpvos_ink_add(&ui->dirty, ui->top + y, ui->left + x0, ui->left + x1);
        }
    }
    const uint32_t *px = whole ? argb : ui->px;
    __atomic_store_n(&ui->ar_border_dirty, 7u, __ATOMIC_RELEASE); /* next AR entry at picture_pct < 100 clears outer border */
    const int gave = ui->given ? fpvos_video_overlay_show_dirty(ui->cfg.video, px, &ui->dirty) : fpvos_video_overlay_show(ui->cfg.video, px);
    if (gave == 0) ui->given = 1;
    else if (!ui->given) {
        printf("join: ui: the screen layer takes no picture\n");
        __atomic_store_n(&ui->gone, 1, __ATOMIC_RELEASE);
    }
    ui->sent_us = ui_now_us() - t0 + 1u;
}

/* AR draws the layer itself, from the library's thread for it. It asks for none while on_present() runs.
 * At Picture Size 100%, SoftMesh renders zero-copy directly into the GFX1 ION buffer.
 * At Picture Size < 100%, SoftMesh renders w x h without gaps into ui->ar_px, and on_layer_show copies only the centered rows
 * into the GFX1 ION buffer and flushes only rows [top, top + h). */
static int on_layer(void *ctx, uint32_t **argb) {
    fpvos_ui *ui = ctx;
    if (ui->picture_pct == 100) return fpvos_video_overlay_buffer(ui->cfg.video, argb);
    uint32_t *unused = NULL;
    const int buf = fpvos_video_overlay_buffer(ui->cfg.video, &unused);
    if (buf < 0 || buf >= 3) return -1;
    if (!ui->ar_px[0]) {
        ui->ar_px[0] = calloc((size_t)ui->w * (size_t)ui->h, 4u);
        if (!ui->ar_px[0]) return -1;
    }
    ui->ar_ion_buf = buf;
    *argb = ui->ar_px[0];
    return 0; /* SoftMesh tracks single backing buffer 0; on_layer_show blits to ui->ar_ion_buf */
}

static int g_ar_dirty_y0, g_ar_dirty_y1 = FPVOS_INK_H;

void fpvos_ar_dirty_rows(int y0, int y1);
void fpvos_ar_dirty_rows(int y0, int y1) {
    __atomic_store_n(&g_ar_dirty_y0, y0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_ar_dirty_y1, y1, __ATOMIC_RELEASE);
}

static void on_layer_show(void *ctx, int buffer) {
    fpvos_ui *ui = ctx;
    if (ui->picture_pct == 100) {
        const int y1 = __atomic_load_n(&g_ar_dirty_y1, __ATOMIC_ACQUIRE);
        const int y0 = __atomic_load_n(&g_ar_dirty_y0, __ATOMIC_RELAXED);
        if (y0 < y1 && y0 >= 0 && y1 <= FPVOS_INK_H) (void)fpvos_video_overlay_flip_rows(ui->cfg.video, buffer, y0, y1);
        else (void)fpvos_video_overlay_flip_rows(ui->cfg.video, buffer, 0, 0); /* 0 dirty rows: skip full 8.3 MB dc cvac */
        return;
    }
    (void)buffer;
    const int ion_buf = ui->ar_ion_buf;
    if (ion_buf < 0 || ion_buf >= 3 || !ui->ar_px[0]) return;
    const unsigned bit = 1u << (unsigned)ion_buf;
    const int clear_border = (__atomic_fetch_and(&ui->ar_border_dirty, ~bit, __ATOMIC_ACQ_REL) & bit) != 0u;
    if (fpvos_video_overlay_blit_rows(ui->cfg.video, ion_buf, ui->ar_px[0], ui->left, ui->top, ui->w, ui->h, clear_border) != 0 && clear_border)
        __atomic_fetch_or(&ui->ar_border_dirty, bit, __ATOMIC_RELEASE); /* flip was rejected; retry border clear next time */
}

#if defined(__GNUC__) && !defined(__APPLE__)
static void on_luma(const uint8_t *y, int w, int h, int stride, uint64_t cap_us, void *ctx) {
    fpvos_ui *ui = ctx;
    kg_goggles *kg = __atomic_load_n(&ui->kg, __ATOMIC_ACQUIRE);
    if (kg && kg_goggles_luma) kg_goggles_luma(kg, y, w, h, stride, cap_us);
}
#endif

/* This thread's time on a CPU: a drawing that took much longer waited for one */
static uint64_t ui_cpu_us(void) {
    struct timespec t = { 0 };
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* How long the drawings take, for the log: a slow one, and all of them once the menu is closed */
static void ui_drew(fpvos_ui *ui, uint64_t began, uint64_t cpu, int menu) {
    const uint64_t now = ui_now_us(), all = now - began, sent = ui->sent_us;
    if (sent && all >= SLOW_DRAW_US && (!ui->told_us || now - ui->told_us >= TELL_US)) {
        printf("join: ui: a slow drawing: %u ms, %u of them sending it%s\n", (unsigned)(all / 1000u), (unsigned)(sent / 1000u), menu ? ", menu" : "");
        ui->told_us = now;
    }
    if (menu && sent) {
        if (!ui->draws.n++) ui->draws.since = began;
        ui->draws.sum += all, ui->draws.sent_sum += sent, ui->draws.cpu_sum += cpu;
        if (all > ui->draws.most) ui->draws.most = all;
        if (sent > ui->draws.sent_most) ui->draws.sent_most = sent;
    } else if (!menu && ui->draws.n) {
        const double n = 1000.0 * ui->draws.n;
        printf("join: ui: with the menu %u drawings in %.1f s, %.1f ms each, %.1f at most, %.1f of them on the CPU; sending %.1f, %.1f at most\n", ui->draws.n,
               (double)(now - ui->draws.since) / 1e6, (double)ui->draws.sum / n, (double)ui->draws.most / 1000.0, (double)ui->draws.cpu_sum / n, (double)ui->draws.sent_sum / n, (double)ui->draws.sent_most / 1000.0);
        memset(&ui->draws, 0, sizeof ui->draws);
    }
}

/* ---- what the library is told ---- */

/* a line of AIR UNIT > INFO */
static void info_line(char *out, size_t cap, const char *key, const char *value) {
    const size_t n = strlen(out);
    if (value[0] && n < cap) snprintf(out + n, cap - n, "%s=%s\n", key, value);
}

static void tell_air(fpvos_ui *ui) {
    static const struct { uint8_t flag; uint32_t feature; } k[] = {
        { FPVOS_UI_AIR_864P144, KG_FEAT_864P144 }, { FPVOS_UI_AIR_1080P120, KG_FEAT_1080P120 }, { FPVOS_UI_AIR_720P90, KG_FEAT_720P90 },
        { FPVOS_UI_AIR_50FPS, KG_FEAT_50FPS }, { FPVOS_UI_AIR_PWR400, KG_FEAT_PWR400 }, { FPVOS_UI_AIR_MAXEXP, KG_FEAT_MAXEXP },
        { FPVOS_UI_AIR_ANTIFLICKER, KG_FEAT_ANTIFLICKER } };
    const fpvos_ui_air *a = &ui->air;
    char info[512] = "";
    info_line(info, sizeof info, "model", a->model);
    info_line(info, sizeof info, "os", a->os);
    info_line(info, sizeof info, "ver", a->version);
    info_line(info, sizeof info, "radio", a->radio);
    info_line(info, sizeof info, "radiofw", a->radio_fw);
    info_line(info, sizeof info, "kernel", a->kernel);
    info_line(info, sizeof info, "sensor", a->sensor);
    kg_goggles_air t = {
        .version = a->have_version || a->have_info, .kestrel = a->have_info, .stock = { a->sw[0], a->sw[1], a->sw[2] },
        .hardware = a->hw, .rf_hardware = a->have_rf_hw ? a->rf_hw : -1, .project = fpvos_ui_air_prj(a), .chip = a->chipid,
        .features = a->features, .camera = a->camera, .camera_listed = a->have_info, .info = info, .modes = a->modes, .fov = a->fov,
        .settings = a->have_settings, .width = a->width, .height = a->height, .fps = a->fps, .ev_x10 = a->ev_x10, .scene = a->scene,
        .saturation = a->saturation, .sharpness = a->sharpness, .contrast = a->contrast, .white_balance = a->awb, .rotated = a->angle != 0,
        .focus = a->focus, .dnr = a->dnr, .power_mw = a->power, .power_dbm = fpvos_ui_air_rough(a) ? fpvos_ui_air_dbm(a) : a->dbm, .low_power = a->low_power == 1,
        .camera_hot = a->camera_off == 1, .temperature_c = a->temp_c == AR8030_NO_TEMP ? -100 : a->temp_c,
        .standby_known = a->low_setting >= 0, .standby = a->low_setting == 1, .camera_lead = atof(a->camlock) > 0.0,
        .takes_ar = (a->flags & FPVOS_UI_AIR_AR) != 0 || ui_demo_on(ui),
    };
    for (size_t i = 0; i < sizeof k / sizeof k[0]; i++)
        if (a->flags & k[i].flag) t.features |= k[i].feature;
    if (a->strips > 1u) t.features |= KG_FEAT_STRIPS;
    kg_goggles_set_air(ui->kg, &t);
}

static void tell_held(fpvos_ui *ui) {
    const fpvos_ui_page *p = &ui->page;
    const kg_goggles_held h = {
        .bandwidth_mhz = p->width, .max_mcs = p->max_mcs, .refresh_sync = p->sync != 0, .fcc_power = p->fcc,
        .link_profile = p->profile == FPVOS_PROFILE_LOW ? KG_PROFILE_STEADY : p->profile == FPVOS_PROFILE_QUALITY ? KG_PROFILE_BITRATE : KG_PROFILE_BALANCED,
        .power_mw = p->power, .max_kbps = p->air[FPVOS_SET_KBPS], .max_exposure_us = p->air[FPVOS_SET_EXPOSURE],
        .antiflicker_hz = p->air[FPVOS_SET_FLICKER], .strips = p->strips, .standby = p->low_power,
    };
    kg_goggles_set_held(ui->kg, &h);
}

/* The camera stream recorder writes the HUD's readings beside its file */
static void ui_readings(fpvos_ui *ui, const ar8030_osd_screen *screen, unsigned fresh, uint64_t now) {
    const fpvos_ui_link *l = &ui->link;
    const fpvos_ui_air *a = &ui->air;
    const fpvos_ui_fc *f = &ui->fc;
    const fpvos_ui_figures seen = fpvos_ui_osd_read(screen);
    fpvos_ui_hud_data d = fpvos_ui_hud_none();
    d.mhz = l->mhz, d.width_mhz = l->width_mhz ? l->width_mhz : 5;
    d.goggles_temp_c = ui->temp, d.goggles_pct = ui->pct;
    if (fresh & FPVOS_UI_FC_BATT) d.pack_mv = f->pack_mv, d.cells = f->cells, d.amps_ca = f->amps_ca;
    if (fresh & FPVOS_UI_FC_ALT) d.have_alt = 1, d.alt_m = f->alt_dm / 10;
    if (fresh & FPVOS_UI_FC_GPS) d.speed_kmh = f->speed_kmh;
    if (fresh & FPVOS_UI_FC_HOME) d.dist_m = f->dist_m;
    d.armed = ui->fc_armed;
    if (d.armed == 1 && ui->flying_since) d.flight_s = (int)((now - ui->flying_since) / 1000000u);
    if (l->linked) {
        /* what the OSD shows wins: the same figure at the same moment on both */
        if (seen.volt_mv > 0) d.pack_mv = seen.volt_mv >= 5000 || d.cells <= 1 ? seen.volt_mv : seen.volt_mv * d.cells;
        if (seen.amps_ca >= 0) d.amps_ca = seen.amps_ca;
        d.rc_lq = seen.rc_lq;
        d.link_pct = l->quality, d.kbps = l->kbps, d.latency_ms = l->latency_ms, d.mcs = l->mcs;
        d.fps = l->fps > 0 && l->video_fps ? l->video_fps : l->fps; /* not a->fps: that is as asked for */
        d.pic_h = l->video_height ? l->video_height : a->height;
        if (d.pic_h == 1044 || d.pic_h == 1088) d.pic_h = 1080;
        d.air_temp_c = a->temp_c;
        d.low_power = a->low_power == 1;
        d.air_auto = a->power == 26 || (a->power > 26 && (a->power & 1)); /* AUTO is the level plus one: 26, 101 ... 317 ... 4001 */
        const int level = a->power ? a->power - d.air_auto : 0;
        d.air_mw = fpvos_ui_hud_air_mw(level, fpvos_ui_hud_live_dbm(level, fpvos_ui_air_dbm(a)), d.low_power);
    }
    const uint64_t osd = __atomic_load_n(&ui->osd_us, __ATOMIC_RELAXED);
    const fpvos_srec_more more = { .linked = l->linked, .osd_fresh = osd && now - osd < 5000000u, .video_width = l->video_width,
                                   .sats = fresh & FPVOS_UI_FC_GPS ? f->sats : -1, .mcs = l->linked ? d.mcs : -99 };
    fpvos_srec_readings(ui->srec, &d, &more);
}

/* Four times a second: the receiver, the air unit, the recorder */
static void ui_values(fpvos_ui *ui, uint64_t now) {
    static ar8030_osd_screen screen;
    fpvos_ui_link *l = &ui->link;
    ui_pictures(ui); /* first: the receiver's status line clears the figures each time, and the sample would find none */
    ui->cfg.sample(l, ui->cfg.ctx);
    pthread_mutex_lock(&ui->mu);
    if (!l->linked && ui->linked_was) ui_parser_reset(ui); /* a new link's air unit may be another */
    ui->air = ui->parser.air;
    ui->fc = ui->parser.fc;
    ui->parser.fc.heard = 0u;
    memcpy(&screen, &ui->screen, sizeof screen);
    pthread_mutex_unlock(&ui->mu);
    ui->linked_was = l->linked;
    fpvos_ui_page_air(&ui->page, &ui->air);
    /* the mode is that of the pictures coming in, whatever a settings report said before; by the rate it is asked for with, as the list has it */
    if (l->linked && l->video_width) {
        const ar8030_picture_mode m = fpvos_video_ask((ar8030_picture_mode){ (unsigned)l->video_width, (unsigned)l->video_height, (unsigned)l->video_fps });
        ui->air.width = (uint16_t)m.width, ui->air.height = (uint16_t)m.height, ui->air.fps = (uint8_t)m.fps;
    }

    unsigned fresh = 0u; /* heard on this link */
    for (int i = 0; i < 5; i++) {
        if (ui->fc.heard >> i & 1u) ui->heard_us[i] = now;
        if (!l->linked) ui->heard_us[i] = 0u;
        if (ui->heard_us[i]) fresh |= 1u << i;
    }
    const int armed = !l->linked ? -1 : fresh & FPVOS_UI_FC_MODE ? ui->fc.armed : ui_osd_armed(&screen);
    __atomic_store_n(&ui->fc_armed, armed, __ATOMIC_RELAXED);
    if (armed == 1) ui->armed_at = now;
    if (armed != 1 && l->linked) ui->flying_since = 0u;
    else if (armed == 1 && !ui->flying_since) ui->flying_since = now;

    if (!l->restarting) ui->restart_us = 0u;
    else if (!ui->restart_us) ui->restart_us = now;

    /* a pairing: its window from when the radio is up for it, its result for a moment */
    const int binding = l->pairing && !l->linked;
    if (binding && !ui->binding) ui->bound_at = ui->bind_failed_at = 0u, ui->bind_over = ui->bind_ready = ui->bind_asked = 0;
    if (!ui->bind_ready) ui->pairing_since = now, ui->bind_ready = binding && !l->restarting;
    const uint64_t window = now - ui->pairing_since;
    if (binding && !ui->bind_over && window >= FPVOS_BIND_WINDOW_US) ui->bind_over = 1, ui_ask(ui, FPVOS_UI_DO_PAIR_OVER);
    if (!binding && ui->binding && l->linked) ui->bound_at = now;
    else if (!binding && ui->binding && ui->bind_over) ui->bind_failed_at = now;
    if (!binding) ui->cancelling = 0;
    ui->binding = binding;

    double cam, cam_s, scr, scr_s;
    fpvos_video_rates(ui->cfg.video, &cam, &cam_s, &scr, &scr_s);
    const double turns = cam > 0.0 ? scr / cam : 0.0;
    const int chosen = fpvos_ch_load(ui->cfg.data_dir);
    kg_goggles_link t = {
        .up = l->linked, .searching = l->searching, .channel_mhz = l->mhz, .channel_auto = chosen <= 0, .channel_hop = chosen == FPVOS_CH_HOP,
        .width_mhz = l->width_mhz, .mcs = l->linked ? l->mcs : -99, .snr_db = -1.0f, .video_kbps = l->linked ? l->kbps : 0,
        .link_kbps = l->linked && l->mcs > -99 ? fpvos_rate_kbps(l->mcs, l->width_mhz ? l->width_mhz : 5) : 0,
        .lost = l->lost, .latency_ms = l->latency_ms, .video_width = l->video_width, .video_height = l->video_height, .video_fps = l->video_fps,
        .video_us = l->last_video_us, .camera_fps = (float)cam, .screen_hz = (float)scr,
        .sync_holds = l->linked && ui->page.sync && atof(ui->air.camlock) > 0.0 && turns > 0.5 && fabs(turns - floor(turns + 0.5)) < 0.0005,
        .restarting = l->restarting,
        .bind = binding ? (ui->bind_ready && !l->restarting && !ui->cancelling ? BIND_OPEN : BIND_SHUT) : ui->bound_at && now - ui->bound_at < FPVOS_BIND_RESULT_US ? BIND_BOUND
              : ui->bind_failed_at && now - ui->bind_failed_at < FPVOS_BIND_RESULT_US ? BIND_NONE_FOUND : BIND_SHUT,
        .bind_seconds = binding && window < FPVOS_BIND_WINDOW_US ? (int)((FPVOS_BIND_WINDOW_US - window) / 1000000u) : 0,
        .peer = l->peer, .foreign = l->foreign,
    };
    /* In AR Demo mode, synthesize a 16:9 link and pre-calibrated demo peer ID so AR renders immediately on the bench. */
    if (ui_demo_on(ui)) {
        if (!t.up || !t.video_width) {
            t.up = 1;
            t.video_width = 1920, t.video_height = 1080, t.video_fps = 60;
            t.video_us = now;
            if (t.mcs <= -99) t.mcs = 8, t.width_mhz = 20, t.video_kbps = 25000, t.link_kbps = 50000;
        }
        t.peer = 0xDE000001u;
    }
    kg_goggles_set_link(ui->kg, &t);
    tell_air(ui);
    tell_held(ui);

    char rec[320];
    snprintf(rec, sizeof rec, "%s/fpvos/" TG_FPVOS_RECORDING_FILE, ui->cfg.run_root);
    if (access(rec, F_OK) != 0) ui->rec_us = 0u;
    else if (!ui->rec_us) ui->rec_us = now;
    const int iq_on = __atomic_load_n(&ui->iq_rec_source, __ATOMIC_RELAXED) != 0 || __atomic_load_n(&ui->iq_rec, __ATOMIC_RELAXED) != 0;
    const int stream = ui->srec && fpvos_srec_active(ui->srec);
    if (ui->srec) fpvos_srec_screen_rec(ui->srec, ui->rec_us != 0u && !stream && !iq_on);
    const kg_goggles_recording r = { .recording = ui->rec_us != 0u, .source_screen = !stream && !iq_on, .failure = ui->srec ? fpvos_srec_take_failure(ui->srec) : NULL };
    kg_goggles_set_recording(ui->kg, &r);
    if (stream) ui_readings(ui, &screen, fresh, now);
}

static void ui_self(fpvos_ui *ui) {
    ui->pct = ui_goggles_battery(), ui->temp = ui_goggles_temp();
    const int room = ui_card_room();
    const kg_goggles_self s = { .charge_pct = ui->pct, .temperature_c = ui->temp == AR8030_NO_TEMP ? -100 : ui->temp,
                                .card_free = room < 0 ? -1 : (int64_t)room * 1024 * 1024 };
    kg_goggles_set_self(ui->kg, &s);
}

/* ---- the buttons ---- */

/* 1: the radio starts anew: no button is for DJI's UI, unless that never ends */
static int ui_holds(const fpvos_ui *ui, uint64_t now) { return ui->restart_us && now - ui->restart_us < HOLD_US; }

/* One press, or a repeat of one. Returns who had it, for the log. */
static const char *ui_press(fpvos_ui *ui, const struct input_event *e, uint64_t now) {
    const int busy = ui_busy(ui);
    if (ui->bar_until && !busy && (ui->bar_busy || now >= ui->bar_until || e->code == TG_KEY_OK_CODE)) {
        /* Quick bar already closed, timed out, or never opened (e.g. accidental Down nudge before OK): take keys back. */
        ui->bar_until = 0u;
        ui->bar_busy = 0;
        if (ui->dji) {
            ui->dji = 0;
            kg_goggles_share(ui->kg, 0);
        }
    }
    if (busy || ui->bar_until) { /* the buttons are DJI's */
        if (ui->bar_until) ui->bar_until = e->code == TG_KEY_BACK_CODE && !busy ? 0u : now + BAR_US;
        return "for DJI's screen";
    }
    const kg_goggles_state s = kg_goggles_get_state(ui->kg);
    if (e->code == TG_KEY_BACK_CODE && e->value == 1 && (ui->binding || ui->bind_asked || ui->cancelling)) {
        on_ask(ui, KG_ASK_BIND_CANCEL, 0); /* one is enough, whatever is open, which it closes too */
        if (!s.takes_keys) return "the pairing's";
    }
    if (e->code == TG_KEY_DOWN_CODE && e->value == 1 && !s.takes_keys && !ui_holds(ui, now)) {
        ui->bar_until = now + BAR_US; /* it has gone to DJI's UI too: show its quick bar */
        ui->bar_busy = 0;
        return "DJI's quick bar";
    }
    if (e->code == TG_KEY_UP_CODE && e->value == 1 && !s.takes_keys && ui_demo_on(ui)) {
        /* In AR Demo mode, pressing UP disarms the synthetic flight for 5 s so the AR strip & launcher always open. */
        ui->demo_t0_us = now;
        ui->demo_hold_until = now + 5000000u;
        if (ui->demo_armed) {
            ui->demo_armed = 0;
            uint8_t st[11] = { 0 };
            st[4] = 0x0fu;
            kg_goggles_msp(ui->kg, 101u, st, sizeof st);
            kg_goggles_key(ui->kg, KG_KEY_UP, 0); /* sets ar_soon so kg_goggles_step refreshes a.armed = false */
            (void)kg_goggles_step(ui->kg);
        }
    }
    const int k = e->code == TG_KEY_UP_CODE ? KG_KEY_UP : e->code == TG_KEY_DOWN_CODE ? KG_KEY_DOWN
                : e->code == TG_KEY_LEFT_CODE ? KG_KEY_LEFT : e->code == TG_KEY_RIGHT_CODE ? KG_KEY_RIGHT
                : e->code == TG_KEY_OK_CODE && e->value == 1 ? KG_KEY_ENTER : e->code == TG_KEY_BACK_CODE && e->value == 1 ? KG_KEY_BACK : -1;
    if (k < 0) return "not used";
    kg_goggles_key(ui->kg, k, e->value == 2);
    return kg_goggles_get_state(ui->kg).takes_keys ? "the menu's" : "nothing is open";
}

static void on_still(void *user, const uint8_t *nv12, int w, int h, int stride) { kg_goggles_still(((fpvos_ui *)user)->kg, nv12, w, h, stride); }

/* The video where the Stats page has its hole, and the gallery's still of it */
static void ui_place_picture(fpvos_ui *ui, const kg_goggles_state *s) {
    const int on = s->picture.width > 0;
    if (on != ui->boxed) (void)fpvos_video_slot(ui->cfg.video, ui->boxed = on, (ui->left + s->picture.x) & ~1, (ui->top + s->picture.y) & ~1);
    if (s->wants_still) (void)fpvos_video_still(ui->cfg.video, on_still, ui);
}

/* Which buttons are ours: kept from DJI's UI */
static void ui_claim(fpvos_ui *ui, const kg_goggles_state *s) {
    fpvos_video_claim_keys(ui->cfg.video, ui->dji || !ui->keys_ok ? FPVOS_KEYS_NONE
                           : s->takes_keys || ui_holds(ui, ui_now_us()) ? FPVOS_KEYS_MENU : FPVOS_KEYS_OK);
}

static void ui_read_keys(fpvos_ui *ui, struct pollfd fd[2]) {
    for (int i = 0; i < 2; i++) {
        struct input_event e;
        if (fd[i].revents & (POLLERR | POLLHUP | POLLNVAL)) fd[i].fd = -1; /* that device is gone */
        while (fd[i].fd >= 0 && read(fd[i].fd, &e, sizeof e) == (ssize_t)sizeof e) {
            if (e.type != EV_KEY) continue;
            if (e.code == TG_KEY_BACK_CODE) {
                if (e.value == 1) ui->back_down_us = ui_now_us(), ui->back_exit_ready = 0, ui->back_buzz_us = 0u;
                else if (e.value == 0) {
                    ui->back_down_us = 0u;
                    if (ui->back_exit_ready) {
                        ui->back_exit_ready = 0;
                        if (__atomic_load_n(&ui->fc_armed, __ATOMIC_RELAXED) != 1) {
                            printf("join: ui: Back held 4 s and released: Exit to DJI\n");
                            on_ask(ui, KG_ASK_EXIT, 0);
                        }
                    }
                }
            }
            if (e.value != 1 && e.value != 2) continue;
            const char *did = ui_press(ui, &e, ui_now_us()), *name = ui_key_name(e.code);
            const kg_goggles_state s = kg_goggles_get_state(ui->kg);
            ui_claim(ui, &s); /* at once: the next press may come before the next drawing */
            if (!name || e.value != 1) continue;
            struct timespec at; /* so that a log says whether a press came */
            struct tm tm;
            memset(&tm, 0, sizeof tm);
            clock_gettime(CLOCK_REALTIME, &at);
            (void)gmtime_r(&at.tv_sec, &tm); /* as the goggles' own log has it */
            printf("join: ui: %02d:%02d:%02d.%03d button %s: %s\n", tm.tm_hour, tm.tm_min, tm.tm_sec, (int)(at.tv_nsec / 1000000), name, did);
        }
    }
}

/* ---- the thread ---- */

/* What the library's state asks of DJI's screen, the recorder and the receiver */
static void ui_follow(fpvos_ui *ui, const kg_goggles_state *s, uint64_t now) {
    static uint64_t sign_at; /* since when DJI's REC sign is wanted on the screen, 0: it is not */
    static int flags_was;
    if (!ui->given) sign_at = 0u, flags_was = -1; /* a new UI */
    __atomic_store_n(&ui->alerts_off, (s->quiet_craft_battery ? 1 << FPVOS_TONE_LOW_BATT | 1 << FPVOS_TONE_CRIT_BATT : 0) |
                     (s->quiet_pairing ? 1 << FPVOS_TONE_PAIRED : 0) |
                     (s->quiet_recording ? 1 << FPVOS_TONE_REC_START | 1 << FPVOS_TONE_REC_STOP : 0), __ATOMIC_RELAXED);
    /* With the HUD off DJI's REC sign and its time show a recording: the preload hides all else of DJI's OSD first,
     * so its screen comes a moment after that is asked */
    const int sign = ui->rec_us && !s->hud_shown && !ui->dji && !s->takes_keys;
    if (!sign) sign_at = 0u;
    else if (!sign_at) sign_at = now;
    fpvos_video_show_ui(ui->cfg.video, ui->dji || (sign && now - sign_at >= REC_SIGN_US) ? FPVOS_UI_SHOWN : FPVOS_UI_UNSEEN);
    __atomic_store_n(&ui->iq_rec_source, s->rec_source_screen == 2, __ATOMIC_RELAXED);
    const int iq_on = (s->rec_source_screen == 2) || (__atomic_load_n(&ui->iq_rec, __ATOMIC_RELAXED) != 0);
    const int iq_active = iq_on && ui->rec_us != 0u;
    if (ui->srec) fpvos_srec_set_suppressed(ui->srec, iq_on);
    /* TG_FPVOS_REC_SOURCE_FILE = 1 for both FPV (0) and IQ (2) so DJI's .MOV screen recorder only runs for SCREEN (1). */
    const int flags = ((s->rec_source_screen != 1 || iq_on) && ui->srec) | (s->rec_on_arm != 0) << 1 |
                      (s->hud_shown && !ui->dji && !iq_active) << 2 | sign << 3 | (iq_active ? 1 << 4 : 0);
    if (flags != flags_was) {
        flags_was = flags;
        ui_flag(ui, TG_FPVOS_REC_SOURCE_FILE, flags & 1);
        ui_flag(ui, TG_FPVOS_REC_ON_ARM_FILE, flags & 2);
        ui_flag(ui, TG_FPVOS_HUD_REC_FILE, flags & 4);
        ui_flag(ui, TG_FPVOS_REC_ONLY_FILE, flags & 8);
        ui_flag(ui, TG_FPVOS_IQ_REC_FILE, flags & 16);
    }
    /* Picture Size: the video starts anew with it; FCC Power: so does the radio, which reads it as it is loaded. Once the
     * menu is closed, the page is written, and not in flight, nor just after a link was lost in one. */
#if defined(__GNUC__) && !defined(__APPLE__)
    const int want_luma = kg_goggles_luma && __atomic_load_n(&ui->ar_ask, __ATOMIC_RELAXED) == 1;
    if (want_luma != ui->luma_on) {
        ui->luma_on = want_luma;
        fpvos_video_set_luma_tap(ui->cfg.video, want_luma ? on_luma : NULL, want_luma ? ui : NULL, 33333u);
    }
#endif
    const int may = !ui->restart_asked && !s->takes_keys && !ui->binding && !ui->bind_asked && !ui->writer && !ui->changes.n;
    const int flying = (!ui_demo_on(ui) && s->armed == 1) || ui->fc_armed == 1 || (!ui->link.linked && ui->armed_at && now - ui->armed_at < 30000000u);
    if (ui->picture_want != ui->picture_pct && may && !flying) {
        ui->restart_asked = 1;
        ui_ask(ui, FPVOS_UI_DO_RESTART);
    } else if (ui->page.fcc != ui->fcc && may && !flying) {
        ui->fcc = ui->page.fcc;
        ui_ask(ui, FPVOS_UI_DO_RADIO);
    }
}

static kg_goggles *ui_open(fpvos_ui *ui) {
    static const int mcs[] = { -1, 8, 6, 5, 3, 0 }; /* the page's options */
    int mhz[FPVOS_NCH], w, h;
    char settings[384], companion[256], why[160] = "";
    const int meets = fpvos_companion_dir(ui->cfg.run_root, companion, sizeof companion) == 0;
    for (int i = 0; i < FPVOS_NCH; i++) mhz[i] = FPVOS_CH[i].mhz;
    snprintf(settings, sizeof settings, "%s/" UI_SETTINGS, ui->cfg.data_dir);
    fpvos_picture_dims(FPVOS_INK_W, FPVOS_INK_H, ui->picture_pct, &w, &h);
    ui->left = (FPVOS_INK_W - w) / 2 & ~1, ui->top = (FPVOS_INK_H - h) / 2 & ~1;
    ui->w = w, ui->h = h, ui->ar_border_dirty = 7u;
    const kg_goggles_config c = {
        .assets = ui->assets, .settings = settings, .width = w, .height = h, .picture_size = ui->picture_pct, .recordings = TG_FPVOS_CARD_MEDIA_DIR,
        .channels = mhz, .channel_count = FPVOS_NCH, .mcs = mcs, .mcs_count = (int)(sizeof mcs / sizeof mcs[0]), .screen_hz = TG_S2DSP_BOARD_N3 ? 60 : 100,
        .restarted = getenv("FPVOS_RESTARTED") != NULL, .ctx = ui,
        .configurator = meets ? companion : NULL,
        .present = on_present, .air = on_air, .video_mode = on_video_mode, .ask = on_ask, .tone = on_tone,
        .layer_begin = on_layer, .layer_show = on_layer_show,
    };
    const uint64_t t0 = ui_now_us();
    /* On-device (root): threads spawned inside kg_goggles_open (GogglesAr + SoftMesh workers) inherit nice +5
     * so AR never preempts radio/video, while ui_thread restores prev_prio cleanly. Skipped unprivileged (host tests). */
    const int can_nice = geteuid() == 0;
    const id_t tid = can_nice ? (id_t)syscall(SYS_gettid) : 0;
    errno = 0;
    const int prev_prio = can_nice ? getpriority(PRIO_PROCESS, tid) : 0;
    const int have_prio = can_nice && (prev_prio != -1 || errno == 0);
    if (have_prio) (void)setpriority(PRIO_PROCESS, tid, prev_prio + 5);
    kg_goggles *kg = kg_goggles_open(&c, why, sizeof why);
    if (have_prio) (void)setpriority(PRIO_PROCESS, tid, prev_prio);
    if (kg) printf("join: ui: kestrel-gnd %s, open after %u ms\n", kg_goggles_version(), (unsigned)((ui_now_us() - t0) / 1000u));
    else printf("join: ui: no fpvOS UI: %s\n", why);
    return kg;
}

static void ui_demo_ensure_quad(const fpvos_ui *ui) {
    char p[448];
    snprintf(p, sizeof p, "%s/ar", ui->cfg.data_dir);
    (void)mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/ar/quads", ui->cfg.data_dir);
    (void)mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/ar/quads/DE000001.txt", ui->cfg.data_dir);
    if (access(p, F_OK) == 0) return;
    FILE *f = fopen(p, "we");
    if (!f) return;
    (void)fputs("quad 1 acc 512 mount 1 15.00 0.00 0.00 lens 1 134.00 gps 1 0.1000\n", f);
    (void)fclose(f);
}

static void ui_demo_step(fpvos_ui *ui, uint64_t now) {
    if (!ui_demo_on(ui) || !ui->kg) return;
    if (ui->demo_last_us && now - ui->demo_last_us < 20000u) return; /* 50 Hz synthetic MSP + video frames */
    if (!ui->demo_last_us) ui_demo_ensure_quad(ui);
    ui->demo_last_us = now;
    if (!ui->link.linked) {
        /* GogglesAr::run() requires >= 8 recent kg_goggles_shown_picture() timestamps (4..60 ms cadence) to render AR. */
        const kg_goggles_shown sh = {
            .shown_us = now, .capture_us = now > 20000u ? now - 20000u : 1u, .keyframe = 1,
            .air_ms = 5.0f, .radio_ms = 5.0f, .decode_ms = 5.0f, .screen_ms = 5.0f,
        };
        kg_goggles_shown_picture(ui->kg, &sh);
    }
    const kg_goggles_state st_now = kg_goggles_get_state(ui->kg);
    if (!ui->demo_t0_us || st_now.menu_open) ui->demo_t0_us = now, ui->demo_hold_until = 0u;
    const double t = (double)(now - ui->demo_t0_us) * 1e-6;
    const int armed = !st_now.menu_open && now >= ui->demo_hold_until && t >= 2.0; /* 2 s disarmed on ground so GogglesAr latches home & altitude */
    ui->demo_armed = armed;
    const double ft = armed ? (t - 2.0) : 0.0;
    /* Smooth 20 s oval (80 m x 45 m, ~16 m/s) around origin 37.4220 N, -122.0841 W */
    const double w = 2.0 * 3.14159265358979323846 / 20.0;
    const double th = w * ft;
    const double north_m = 40.0 * sin(th);
    const double east_m  = 22.5 * (1.0 - cos(th));
    const double vn = armed ? 40.0 * w * cos(th) : 0.0;
    const double ve = armed ? 22.5 * w * sin(th) : 0.0;
    const double spd = sqrt(vn * vn + ve * ve);
    const double hdg_rad = armed ? atan2(ve, vn) : 0.0;
    double hdg_deg = hdg_rad * (180.0 / 3.14159265358979323846);
    if (hdg_deg < 0.0) hdg_deg += 360.0;
    const double alt_m = armed ? (12.0 + 4.0 * sin(2.0 * th)) : 0.0;
    const double vario = armed ? (8.0 * w * cos(2.0 * th)) : 0.0;
    const double roll_deg = armed ? 24.0 * sin(th) : 0.0;
    const double pitch_deg = armed ? (12.0 - 6.0 * cos(2.0 * th)) : 0.0; /* BF MSP_ATTITUDE: + is nose down */

    /* MSP_STATUS (101): sensors=0x0f (acc+baro+mag+gps), flags bit 0 = BOXARM */
    uint8_t st[11] = { 0 };
    st[4] = 0x0fu;
    st[6] = armed ? 1u : 0u;
    kg_goggles_msp(ui->kg, 101u, st, sizeof st);

    /* MSP_RAW_GPS (106): fix=2, sats=12, lat/lon 1e-7 deg, alt m, speed cm/s, course 0.1 deg */
    const int32_t lat = (int32_t)llround((37.4220 + north_m / 111320.0) * 1e7);
    const int32_t lon = (int32_t)llround((-122.0841 + east_m / (111320.0 * 0.7942)) * 1e7);
    const uint16_t gps_alt = (uint16_t)(alt_m > 0.0 ? llround(alt_m) : 0);
    const uint16_t gps_spd = (uint16_t)llround(spd * 100.0);
    const uint16_t course10 = (uint16_t)(((int)llround(hdg_deg * 10.0) % 3600 + 3600) % 3600);
    uint8_t gps[16];
    gps[0] = 2u; gps[1] = 12u;
    gps[2] = (uint8_t)lat; gps[3] = (uint8_t)(lat >> 8); gps[4] = (uint8_t)(lat >> 16); gps[5] = (uint8_t)(lat >> 24);
    gps[6] = (uint8_t)lon; gps[7] = (uint8_t)(lon >> 8); gps[8] = (uint8_t)(lon >> 16); gps[9] = (uint8_t)(lon >> 24);
    gps[10] = (uint8_t)gps_alt; gps[11] = (uint8_t)(gps_alt >> 8);
    gps[12] = (uint8_t)gps_spd; gps[13] = (uint8_t)(gps_spd >> 8);
    gps[14] = (uint8_t)course10; gps[15] = (uint8_t)(course10 >> 8);
    kg_goggles_msp(ui->kg, 106u, gps, sizeof gps);

    /* MSP_COMP_GPS (107): distance to home m, direction to home deg */
    const uint16_t hdist = (uint16_t)llround(sqrt(north_m * north_m + east_m * east_m));
    double hdir_d = atan2(-east_m, -north_m) * (180.0 / 3.14159265358979323846);
    if (hdir_d < 0.0) hdir_d += 360.0;
    const int16_t hdir = (int16_t)llround(hdir_d);
    uint8_t cgps[4] = { (uint8_t)hdist, (uint8_t)(hdist >> 8), (uint8_t)hdir, (uint8_t)(hdir >> 8) };
    kg_goggles_msp(ui->kg, 107u, cgps, sizeof cgps);

    /* MSP_ATTITUDE (108): roll 0.1 deg, pitch 0.1 deg (+ nose down), heading deg */
    const int16_t r10 = (int16_t)llround(roll_deg * 10.0);
    const int16_t p10 = (int16_t)llround(pitch_deg * 10.0);
    const int16_t yaw = (int16_t)(((int)llround(hdg_deg) % 360 + 360) % 360);
    uint8_t att[6] = { (uint8_t)r10, (uint8_t)(r10 >> 8), (uint8_t)p10, (uint8_t)(p10 >> 8), (uint8_t)yaw, (uint8_t)(yaw >> 8) };
    kg_goggles_msp(ui->kg, 108u, att, sizeof att);

    /* MSP_ALTITUDE (109): estimated altitude cm (i32), vario cm/s (i16) */
    const int32_t alt_cm = (int32_t)llround(alt_m * 100.0);
    const int16_t var_cms = (int16_t)llround(vario * 100.0);
    uint8_t alt[6] = {
        (uint8_t)alt_cm, (uint8_t)(alt_cm >> 8), (uint8_t)(alt_cm >> 16), (uint8_t)(alt_cm >> 24),
        (uint8_t)var_cms, (uint8_t)(var_cms >> 8)
    };
    kg_goggles_msp(ui->kg, 109u, alt, sizeof alt);
}

static void *ui_thread(void *arg) {
    fpvos_ui *ui = arg;
    struct pollfd fd[2];
    for (int i = 0; i < 2; i++) fd[i] = (struct pollfd){ .fd = ui->key_fd[i], .events = POLLIN };
    uint64_t values_at = 0u, second_at = 0u, slow_at = 0u, pictures_at = 0u;
    int wait_ms = 0, dji_was = 0;
    kg_goggles *kg = ui_open(ui);
    ui->picture_want = ui->picture_pct;
    __atomic_store_n(&ui->kg, kg, __ATOMIC_RELEASE);
    fpvos_companion *companion = kg ? fpvos_companion_start(ui->cfg.run_root, kg_goggles_version()) : NULL;
    if (!kg) __atomic_store_n(&ui->gone, 1, __ATOMIC_RELEASE);
    else {
        const kg_goggles_state s0 = kg_goggles_get_state(kg);
        ui_claim(ui, &s0);
    }

    while (kg && !__atomic_load_n(&ui->done, __ATOMIC_ACQUIRE) && !__atomic_load_n(&ui->gone, __ATOMIC_RELAXED)) {
        fd[0].revents = fd[1].revents = 0;
        if (poll(fd, 2, wait_ms) < 0) usleep(10000);
        const uint64_t now = ui_now_us();
        const int busy0 = ui_busy(ui);
        if (busy0 && ui->bar_until) ui->bar_busy = 1;
        if (!busy0 && (ui->bar_busy || now >= ui->bar_until)) ui->bar_until = 0u, ui->bar_busy = 0;
        ui->dji = busy0 || ui->bar_until;
        if (ui->dji != dji_was) kg_goggles_share(kg, dji_was = ui->dji);

        ui_read_keys(ui, fd);
        const int busy = ui_busy(ui);
        if (ui->shut && !ui->dji) kg_goggles_share(kg, 1), kg_goggles_share(kg, 0); /* closes all: the pairing's words are on the screen behind */
        ui->shut = 0;
        if (busy && ui->bar_until) ui->bar_busy = 1;
        if (!busy && (ui->bar_busy || now >= ui->bar_until)) ui->bar_until = 0u, ui->bar_busy = 0; /* closed, or never opened */
        ui->dji = busy || ui->bar_until;
        if (ui->dji != dji_was) kg_goggles_share(kg, dji_was = ui->dji);
        if (__atomic_load_n(&ui->fc_armed, __ATOMIC_RELAXED) == 1) ui->back_down_us = 0u, ui->back_exit_ready = 0; /* never exit mid-flight */
        if (ui->back_down_us && !ui->stop_asked) {
            const uint64_t t_now = ui_now_us();
            if (t_now - ui->back_down_us >= BACK_EXIT_US) {
                ui->back_exit_ready = 1;
                if (!ui->back_buzz_us || t_now - ui->back_buzz_us >= 180000u) {
                    ui->back_buzz_us = t_now;
                    (void)fpvos_osd_link_tone(ui->cfg.osd, FPVOS_TONE_LOW_BATT); /* continuous 200 ms buzz until released */
                }
            }
        }

        ui_write_page(ui);
        if ((!second_at || now - second_at >= SECOND_US) && !ui->writer) ui_read_page(ui), second_at = now;
        if (!slow_at || now - slow_at >= SLOW_US) ui_self(ui), slow_at = now;
        if (!values_at || now - values_at >= VALUES_US) ui_values(ui, now), values_at = pictures_at = now;
        else if (now - pictures_at >= PICTURES_US) ui_pictures(ui), pictures_at = now;
        ui_demo_step(ui, now);

        const uint64_t began = ui_now_us(), cpu = ui_cpu_us();
        ui->sent_us = 0u;
        const int next = kg_goggles_step(kg);
        if (next < 0) {
            printf("join: ui: it cannot go on\n");
            __atomic_store_n(&ui->gone, 1, __ATOMIC_RELEASE);
            break;
        }
        wait_ms = next >= 100000 ? 100 : (next + 999) / 1000;
        if (ui_demo_on(ui) && wait_ms > 20) wait_ms = 20;
        const kg_goggles_state s = kg_goggles_get_state(kg);
        ui_drew(ui, began, ui_cpu_us() - cpu, s.menu_open);
        ui_place_picture(ui, &s);
        ui_claim(ui, &s);
        ui_follow(ui, &s, now);
    }
    fpvos_companion_stop(companion);
    if (ui->luma_on) {
        ui->luma_on = 0;
        fpvos_video_set_luma_tap(ui->cfg.video, NULL, NULL, 0u);
    }
    /* DJI's UI is shown if ours gave up */
    if (__atomic_load_n(&ui->gone, __ATOMIC_ACQUIRE)) fpvos_video_show_ui(ui->cfg.video, FPVOS_UI_SHOWN);
    fpvos_video_claim_keys(ui->cfg.video, FPVOS_KEYS_NONE);
    ui_flag(ui, TG_FPVOS_REC_SOURCE_FILE, 0);
    ui_flag(ui, TG_FPVOS_IQ_REC_FILE, 0);
    ui_flag(ui, TG_FPVOS_REC_ON_ARM_FILE, 0);
    ui_flag(ui, TG_FPVOS_HUD_REC_FILE, 0);
    ui_flag(ui, TG_FPVOS_REC_ONLY_FILE, 0);
    return NULL;
}

static void ui_free(fpvos_ui *ui) {
    for (int i = 0; i < 2; i++)
        if (ui->key_fd[i] >= 0) close(ui->key_fd[i]);
    fpvos_srec_free(ui->srec); /* finishes the file */
    pthread_mutex_destroy(&ui->mu);
    for (int i = 0; i < 3; i++) free(ui->ar_px[i]);
    free(ui->px);
    free(ui);
}

fpvos_ui *fpvos_ui_start(const fpvos_ui_cfg *cfg) {
    char line[128];
    if (!cfg->video || !fpvos_ui_wanted(fpvos_setting_text(TG_FPVOS_UI_KEY, line, sizeof line))) return NULL;
    fpvos_ui *ui = calloc(1, sizeof *ui);
    if (!ui) return NULL;
    ui->cfg = *cfg;
    ui->key_fd[0] = ui->key_fd[1] = -1;
    pthread_mutex_init(&ui->mu, NULL);
    ui_parser_reset(ui);
    ui->air = ui->parser.air;
    ui->fc_armed = ui->pct = ui->ar_ask = -1;
    ui->temp = AR8030_NO_TEMP;
    if (fpvos_asset_dir(UI_ASSET, ui->assets, sizeof ui->assets) != 0) {
        printf("join: ui: no fonts: no fpvOS UI\n");
        ui_free(ui);
        return NULL;
    }
    int layer = fpvos_video_overlay_open(cfg->video);
    for (int i = 0; layer != 0 && i < 10; i++) { /* a service that was just stopped may still hold it */
        usleep(100000);
        layer = fpvos_video_overlay_open(cfg->video);
    }
    char request[320];
    snprintf(request, sizeof request, "%s/fpvos/" TG_FPVOS_STREAM_REC_FILE, cfg->run_root);
    ui->srec = fpvos_srec_new(request, TG_FPVOS_CARD_MEDIA_DIR, TG_FPVOS_CARD_MOUNT, TG_FPVOS_RECORD_MAX_BYTES);
    ui->audio_rec = -1; /* ui_read_page() applies audio_record (default 1) */
    ui->picture_pct = ui->picture_want = fpvos_ui_picture_size(cfg->data_dir);
    ui_read_page(ui);
    ui->fcc = ui->page.fcc;
    if (getenv("FPVOS_BIND_OVER")) ui->bind_failed_at = ui_now_us(); /* the receiver before this one paired in vain */
    static const char *const dev[2] = { FPVOS_INPUT_DIR TG_KEY_OK_DEV, FPVOS_INPUT_DIR TG_KEY_UP_DEV };
    for (int i = 0; i < 2; i++) ui->key_fd[i] = open(dev[i], O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    ui->keys_ok = ui->key_fd[0] >= 0 && ui->key_fd[1] >= 0;
    if (!ui->keys_ok) printf("join: ui: the buttons cannot be read: no menu\n");
    if (layer != 0 || pthread_create(&ui->thread, NULL, ui_thread, ui) != 0) {
        printf("join: ui: no screen layer: no fpvOS UI\n");
        ui_free(ui);
        return NULL;
    }
    fpvos_video_show_ui(cfg->video, FPVOS_UI_UNSEEN);
    return ui;
}

/* The receiver's threads are done with it */
void fpvos_ui_stop(fpvos_ui *ui) {
    if (!ui) return;
    __atomic_store_n(&ui->done, 1, __ATOMIC_RELEASE);
    pthread_join(ui->thread, NULL);
    ui_write_page(ui); /* what was chosen last */
    kg_goggles *kg = ui->kg;
    pthread_mutex_lock(&ui->mu);
    __atomic_store_n(&ui->kg, NULL, __ATOMIC_SEQ_CST);
    pthread_mutex_unlock(&ui->mu);
    while (__atomic_load_n(&ui->kg_users, __ATOMIC_ACQUIRE) > 0) usleep(100);
    kg_goggles_close(kg);
    if (ui->writer) (void)waitpid(ui->writer, NULL, 0);
    ui_free(ui);
}
