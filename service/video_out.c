/*
 * video_out.c — Goggles 3 VC8000D hardware HEVC/H.264 decode + zero-copy
 * VIDEO0 plane scan-out + core.display gui_hide lease.
 *
 * Hardware HAL offsets and FIFO drop reclamation follow tinkerglass
 * mods/pcdisplay/bridge/{hwdec.c,dispout.c} (AGPL-3.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "video_out.h"

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#if defined(__linux__)
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#endif
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_enlarge.h"
#include "fpvos_panel.h"
#include "panel_out.h"
#include "tg_contract.h"

/* VC8000D / DUSS HAL descriptor layout (zv902 fw 01.00.1600) */
#define STRM_DESC_SZ  0x1c8u
#define STRM_MEM      0x20u
#define STRM_W        0x30u
#define STRM_H        0x34u
#define STRM_LEN      0x40u
#define STRM_PTS      0x1c0u

#define FRM_DESC_SZ   0x330u
#define FRM_MEM       0x20u
#define FRM_FMT       0x28u
#define FRM_PTS       0x30u
#define FRM_W         0x38u
#define FRM_H         0x3cu
#define FRM_STRIDE    0x40u
#define FRM_LUMA_H    0x4cu
#define FRM_VALID_A   0x50u
#define FRM_UV_STRIDE 0x5cu
#define FRM_UV_OFF    0x60u
#define FRM_UV_H      0x68u
#define FRM_VALID_B   0x6cu
#define FRM_PLANES    0xb0u

#define PIXFMT_NV12   2u
#define PANEL_W       1920
#define PANEL_H       1080
#define PLANE_VIDEO0  4
#define ACQUIRE_MODE  6
#define N_STRM_BUFS   8
#define N_FRAME_BUFS  12
#define N_WAITING     3  /* pictures that wait for their refresh */
#define N_BIG_BUFS    7  /* enlarged pictures: those, on the panel, the next, one being made, and one to spare */
#define STRM_BUF_SZ   (1u << 20)
#define N_TIMINGS     128 /* two seconds of pictures */

#define U32(p, o) (*(uint32_t *)((uint8_t *)(p) + (o)))
#define U64(p, o) (*(uint64_t *)((uint8_t *)(p) + (o)))
#define PTR(p, o) (*(void **)((uint8_t *)(p) + (o)))

typedef struct { const char *name; void *attach, *detach, *rsv; } hal_dev_t;
typedef int (*disp_pop_cb)(void *inst, int8_t plane, void *fb, void *user);

typedef struct __attribute__((packed)) {
    uint32_t codec, one;
    void *strm_empty_cb, *frame_start_cb, *frame_full_cb, *error_cb;
    void *user[4];
    uint8_t pad[0x50 - 72];
} vdec_open_cfg_t;

typedef struct { void **frames, **strms; uint32_t nframes, nstrm; } vdec_pool_t;

typedef struct __attribute__((packed)) {
    uint64_t z0, z1;
    vdec_pool_t *pool;
    uint32_t scale_w, scale_h;
    uint32_t stride_align;
    uint32_t flag24;
    uint8_t  no_reorder;
    uint8_t  pad29[3];
    uint32_t val2c;
} vdec_start_cfg_t;

typedef struct __attribute__((packed)) {
    uint8_t  enable;
    uint8_t  glb_alpha_en;
    uint8_t  pre_blend;
    uint8_t  _pad0;
    uint32_t glb_alpha_val;
    uint8_t  alg;
    uint8_t  order;
    uint8_t  _pad1[2];
    uint32_t pos;
    int32_t  hoffset;
    int32_t  voffset;
} disp_blend_t;

static struct {
    int loaded;
    int (*initialize)(hal_dev_t *tbl);
    int (*device_open)(const char *name, void *cfg, void **h);
    int (*device_start)(void *h, void *cfg);
    int (*device_stop)(void *h, void *cfg);
    int (*device_close)(void *h);
    int (*mem_alloc)(void *ion, void **mem, uint32_t size, uint32_t align, uint32_t a5, uint32_t a6);
    int (*mem_map)(void *mem, void **va);
    int (*mem_free)(void *mem);
    int (*decstrm)(void *vdec, void *req);
    int (*display_open)(void *dev, void **disp, uint8_t vop);
    int (*display_close)(void *dev, void **disp);
    int (*aquire_plane)(void *disp, uint8_t mode, int8_t *plane);
    int (*release_plane)(void *disp, int8_t plane);
    int (*reg_pop_cb)(void *disp, int8_t plane, disp_pop_cb cb, void *user);
    int (*push_frame)(void *disp, int8_t plane, void *fb);
    int (*blending_set)(void *disp, int8_t plane, void *cfg);
    int (*wait_sync)(void *disp); /* may be missing */
} H;

static hal_dev_t g_hal_devs[4];
static void *g_hal_lib;

struct fpvos_video_out {
    int hide_fd;
    int back;           /* the lease claims the BACK button */
    int ui_shown;       /* the lease lets the UI show over the picture */
    void *disp_dev, *disp, *ion, *vdec;
    int8_t plane;
    int w, h, stride;
    vdec_pool_t pool;
    void *strm[N_STRM_BUFS], *strm_va[N_STRM_BUFS];
    int strm_busy[N_STRM_BUFS];
    void *frame[N_FRAME_BUFS], *frame_va[N_FRAME_BUFS];

    pthread_mutex_t mu;
    pthread_cond_t strm_cv, ret_cv;
    void *ret_q[N_FRAME_BUFS * 2];
    int ret_n;
    pthread_t ret_thread;
    int ret_started;

    struct { void *fb; uint32_t seq; } held[32];
    struct { uint64_t pts; uint32_t decoder_us, panel_us; } timing[N_TIMINGS]; /* under mu */
    uint32_t timing_head, timing_tail;
    uint32_t ready_n;     /* pictures since the last refresh, and the newest of them. Under mu */
    uint64_t ready_pts, ready_us;

    /* 1280x720: a thread enlarges the newest picture (fpvos_enlarge.h), the display gets that. Under mu but for `enlarge`. */
    int big;
    fpvos_enlarge enlarge;
    uint32_t big_limit;   /* bench: the engine "fails" after so many */
    pthread_cond_t big_cv;
    int helpers;          /* threads that run: this one, and the one that waits for refreshes */
    void *todo;           /* decoded, waiting */
    void *big_frame[N_BIG_BUFS], *big_va[N_BIG_BUFS];
    int big_busy[N_BIG_BUFS];

    /* the panel locked to the camera; under mu but for `panel`, which is the refresh thread's */
    panel_out panel;
    int panel_known, follow;
    double lead;
    fpvos_panel pace;
    double capture;       /* of the picture before, by the air unit's clock */
    struct { uint64_t pts, us; } captured[N_TIMINGS];
    uint32_t captured_n;
    struct { void *fb; uint64_t pts, ready; double capture; } waiting[N_WAITING]; /* oldest first */
    int waiting_n;
    atomic_int stop;
    atomic_uint decoded, pushed, skipped, errors;
    atomic_uint early;    /* skipped before the display got them */
    atomic_int have_dropped; /* the kernel counts too; its count when we began: */
    atomic_uint dropped;
};

static uint64_t mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static int align_up(int v, int a) { return (v + a - 1) & ~(a - 1); }

static int hal_load_once(void) {
    if (H.loaded) return H.loaded > 0 ? 0 : -1;
    H.loaded = -1;

    void *hh = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL);
    void *vc = dlopen("libduml_vcodec.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hh || !vc) {
        fprintf(stderr, "video_out: dlopen failed: %s\n", dlerror());
        return -1;
    }

#define SYM(lib, f, name) do { \
    void *p_ = dlsym((lib), (name)); \
    if (!p_) { fprintf(stderr, "video_out: missing %s\n", (name)); return -1; } \
    memcpy(&H.f, &p_, sizeof p_); \
} while (0)

    SYM(hh, initialize,    "duss_hal_initialize");
    SYM(hh, device_open,   "duss_hal_device_open");
    SYM(hh, device_start,  "duss_hal_device_start");
    SYM(hh, device_stop,   "duss_hal_device_stop");
    SYM(hh, device_close,  "duss_hal_device_close");
    SYM(hh, mem_alloc,     "duss_hal_mem_alloc");
    SYM(hh, mem_map,       "duss_hal_mem_map");
    SYM(hh, mem_free,      "duss_hal_mem_free");
    SYM(vc, decstrm,       "duss_hal_vdec_decstrm");
    SYM(hh, display_open,  "duss_hal_display_open");
    SYM(hh, display_close, "duss_hal_display_close");
    SYM(hh, aquire_plane,  "duss_hal_display_aquire_plane");
    SYM(hh, release_plane, "duss_hal_display_release_plane");
    SYM(hh, reg_pop_cb,    "duss_hal_display_register_frame_cycle_callback");
    SYM(hh, push_frame,    "duss_hal_display_push_frame");
    SYM(hh, blending_set,  "duss_hal_display_plane_blending_set");
#undef SYM
    void *tg_ = dlsym(hh, "duss_hal_display_wait_sync_signal");
    memcpy(&H.wait_sync, &tg_, sizeof tg_);

    void *av = dlsym(vc, "duss_hal_attach_vdec");
    void *dv = dlsym(vc, "duss_hal_detach_vdec");
    void *ai = dlsym(hh, "duss_hal_attach_ion_mem");
    void *di = dlsym(hh, "duss_hal_detach_ion_mem");
    void *ad = dlsym(hh, "duss_hal_attach_disp");
    void *dd = dlsym(hh, "duss_hal_detach_disp");
    if (!ai) ai = dlsym(RTLD_DEFAULT, "duss_hal_attach_ion_mem");
    if (!di) di = dlsym(RTLD_DEFAULT, "duss_hal_detach_ion_mem");
    if (!av || !dv || !ai || !di || !ad || !dd) {
        fprintf(stderr, "video_out: attach/detach HAL symbols missing\n");
        return -1;
    }

    g_hal_devs[0] = (hal_dev_t){ "/dev/vdec0",       av, dv, NULL };
    g_hal_devs[1] = (hal_dev_t){ "/dev/ion0",        ai, di, NULL };
    g_hal_devs[2] = (hal_dev_t){ "/dev/dji_display", ad, dd, NULL };
    g_hal_devs[3] = (hal_dev_t){ NULL, NULL, NULL, NULL };

    if (H.initialize(g_hal_devs) != 0) {
        fprintf(stderr, "video_out: duss_hal_initialize failed\n");
        return -1;
    }
    g_hal_lib = hh;
    H.loaded = 1;
    return 0;
}

static void lease_line(char *out, size_t cap, int alpha, int back) {
    /* always the same length: core.display may read it at any time */
    int n = snprintf(out, cap, "%d alpha=%03d", (int)getpid(), alpha);
    if (back && n > 0 && (size_t)n < cap) n += snprintf(out + n, cap - (size_t)n, " keys=%d", TG_KEY_BACK_CODE);
    if (n > 0 && (size_t)n < cap - 1u) memcpy(out + n, "\n", 2);
}

static int gui_hide_begin(int back) {
    const char *run_root = getenv("TG_RUN_ROOT");
    if (!run_root || !*run_root) run_root = TG_PATH_RUN;
    char hide_path[256], ack_path[256];
    snprintf(hide_path, sizeof hide_path, "%s/" TG_FILE_GUI_HIDE, run_root);
    snprintf(ack_path, sizeof ack_path, "%s/" TG_FILE_GUI_HIDDEN, run_root);

    int fd = open(hide_path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        close(fd);
        return -1;
    }
    char msg[64];
    lease_line(msg, sizeof msg, 0, back);
    if (ftruncate(fd, 0) == 0) (void)write(fd, msg, strlen(msg));

    for (int i = 0; i < 50; i++) {
        if (access(ack_path, F_OK) == 0) return fd;
        usleep(20000);
    }
    unlink(hide_path);
    close(fd);
    return -1;
}

void fpvos_video_show_ui(fpvos_video_out *v, int show) {
    if (!v || v->hide_fd < 0 || v->ui_shown == !!show) return;
    char msg[64];
    lease_line(msg, sizeof msg, show ? 255 : 0, v->back);
    const ssize_t n = (ssize_t)strlen(msg);
    if (pwrite(v->hide_fd, msg, (size_t)n, 0) == n) v->ui_shown = !!show;
}

static void gui_hide_end(int fd) {
    if (fd < 0) return;
    const char *run_root = getenv("TG_RUN_ROOT");
    if (!run_root || !*run_root) run_root = TG_PATH_RUN;
    char hide_path[256], ack_path[256];
    snprintf(hide_path, sizeof hide_path, "%s/" TG_FILE_GUI_HIDE, run_root);
    snprintf(ack_path, sizeof ack_path, "%s/" TG_FILE_GUI_HIDDEN, run_root);
    unlink(hide_path);
    close(fd);
    for (int i = 0; i < 25 && access(ack_path, F_OK) == 0; i++) usleep(20000);
}

static void queue_frame_return(fpvos_video_out *v, void *fb) {
    pthread_mutex_lock(&v->mu);
    if (v->ret_n < (int)(sizeof v->ret_q / sizeof v->ret_q[0])) v->ret_q[v->ret_n++] = fb;
    pthread_cond_signal(&v->ret_cv);
    pthread_mutex_unlock(&v->mu);
}

/* The display does not need it any more */
static void release_shown(fpvos_video_out *v, void *fb) {
    for (int i = 0; v->big && i < N_BIG_BUFS; i++) {
        if (v->big_frame[i] != fb) continue;
        pthread_mutex_lock(&v->mu);
        v->big_busy[i] = 0;
        pthread_cond_broadcast(&v->big_cv);
        pthread_mutex_unlock(&v->mu);
        return;
    }
    queue_frame_return(v, fb);
}

static int give_frame_to_vdec(fpvos_video_out *v, void *fb) {
    U32(fb, FRM_VALID_A) = 0;
    U32(fb, FRM_VALID_B) = 0;
    U64(fb, FRM_PTS) = 0;
    void *req[2] = { fb, NULL };
    return H.decstrm(v->vdec, req);
}

static void *return_worker(void *arg) {
    fpvos_video_out *v = arg;
    for (;;) {
        pthread_mutex_lock(&v->mu);
        while (v->ret_n == 0 && !atomic_load(&v->stop)) pthread_cond_wait(&v->ret_cv, &v->mu);
        if (atomic_load(&v->stop) && v->ret_n == 0) {
            pthread_mutex_unlock(&v->mu);
            break;
        }
        void *fb = v->ret_q[--v->ret_n];
        pthread_mutex_unlock(&v->mu);
        if (give_frame_to_vdec(v, fb) != 0) atomic_fetch_add(&v->errors, 1);
    }
    return NULL;
}

/* Under mu: the panel begins a refresh at `now`, with the newest picture that is ready. The older ones are never seen.
 * (When the display gives a picture back says nothing: skipped ones come back as well, and in no fixed order.) */
static void note_refresh(fpvos_video_out *v, uint64_t now) {
    const uint32_t n = v->ready_n;
    v->ready_n = 0u;
    if (n == 0u) return;
    atomic_fetch_add(&v->skipped, n - 1u);
    if (v->timing_head - v->timing_tail >= N_TIMINGS) return;
    const uint32_t k = v->timing_head++ % N_TIMINGS;
    v->timing[k].pts = v->ready_pts;
    v->timing[k].decoder_us = (uint32_t)(v->ready_us - v->ready_pts);
    v->timing[k].panel_us = now > v->ready_us ? (uint32_t)(now - v->ready_us) : 0u;
}

/* The kernel's own count of pictures it dropped on the plane, since it started. 0: cannot tell, as before the first picture */
static int kernel_dropped(uint32_t *dropped) {
    FILE *f = fopen("/proc/display/plane", "r"); /* VOP 0, then plane 4, come first */
    if (!f) return 0;
    char line[160];
    int have = 0;
    while (!have && fgets(line, sizeof line, f) && !strstr(line, "plane 5")) {
        const char *p = strstr(line, "frame total drop: ");
        if (p) have = sscanf(p, "frame total drop: %u", dropped) == 1;
    }
    fclose(f);
    return have;
}

static int on_disp_pop(void *inst, int8_t plane, void *fb, void *user) {
    (void)inst; (void)plane;
    fpvos_video_out *v = user;
    if (!fb) return 0;

    void *rel[32];
    int nrel = 0;
    pthread_mutex_lock(&v->mu);
    int me = -1;
    for (int i = 0; i < 32; i++) {
        if (v->held[i].fb == fb) { me = i; break; }
    }
    if (me >= 0) {
        uint32_t seq = v->held[me].seq;
        /* Per-VOP FIFO: reclaim older frames, should the display drop one without a callback. */
        for (int i = 0; i < 32; i++) {
            if (!v->held[i].fb) continue;
            if (i != me && (int32_t)(v->held[i].seq - seq) >= 0) continue;
            rel[nrel++] = v->held[i].fb;
            v->held[i].fb = NULL;
        }
    }
    pthread_mutex_unlock(&v->mu);

    for (int i = 0; i < nrel; i++) release_shown(v, rel[i]);
    return 0;
}

static int cb_strm_empty(void *user, void *desc) {
    fpvos_video_out *v = user;
    pthread_mutex_lock(&v->mu);
    for (int i = 0; i < N_STRM_BUFS; i++) {
        if (v->strm[i] == desc) { v->strm_busy[i] = 0; break; }
    }
    pthread_cond_signal(&v->strm_cv);
    pthread_mutex_unlock(&v->mu);
    return 0;
}

static int cb_frame_start(void *user, void *desc) {
    (void)user; (void)desc;
    return 0;
}

/* Hands a picture that is ready since `now` to the display */
static void show_picture(fpvos_video_out *v, void *desc, uint64_t pts, uint64_t now) {
    pthread_mutex_lock(&v->mu);
    int slot = -1;
    for (int i = 0; i < 32; i++) {
        if (!v->held[i].fb) { slot = i; break; }
    }
    uint32_t seq = atomic_fetch_add(&v->pushed, 1);
    if (slot >= 0) {
        v->held[slot].fb = desc;
        v->held[slot].seq = seq;
        v->ready_n++;
        v->ready_pts = pts;
        v->ready_us = now;
    }
    pthread_mutex_unlock(&v->mu);

    if (slot < 0 || H.push_frame(v->disp, v->plane, desc) != 0) {
        if (slot >= 0) {
            pthread_mutex_lock(&v->mu);
            v->held[slot].fb = NULL;
            pthread_mutex_unlock(&v->mu);
        }
        atomic_fetch_add(&v->errors, 1);
        release_shown(v, desc);
    }
}

/* It came too late, or too early after the one before */
static void never_shown(fpvos_video_out *v, void *fb) {
    atomic_fetch_add(&v->pushed, 1);
    atomic_fetch_add(&v->early, 1);
    release_shown(v, fb);
}

/* ---- the panel locked to the camera (fpvos_panel.h) ---- */
#define PUSH_LEAD_US 500.0 /* a picture is handed over this long before its refresh */

static void sleep_until(double t) {
    const struct timespec ts = { .tv_sec = (time_t)(t / 1e6), .tv_nsec = (long)(fmod(t, 1e6) * 1e3) };
    while (t > 0.0 && clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) { }
}

/* The newest of the pictures whose time has come goes out, for the refresh at `refresh`; without a lock the newest of all */
static void show_due(fpvos_video_out *v, double refresh) {
    void *old[N_WAITING], *fb = NULL;
    uint64_t pts = 0u, ready = 0u;
    int n = 0, k = 0;
    pthread_mutex_lock(&v->mu);
    while (k < v->waiting_n && (!v->pace.locked || fpvos_panel_due(&v->pace, v->waiting[k].capture, refresh))) {
        if (fb) old[n++] = fb;
        fb = v->waiting[k].fb;
        pts = v->waiting[k].pts;
        ready = v->waiting[k++].ready;
    }
    v->waiting_n -= k;
    memmove(v->waiting, v->waiting + k, (size_t)v->waiting_n * sizeof v->waiting[0]);
    pthread_mutex_unlock(&v->mu);
    for (int i = 0; i < n; i++) never_shown(v, old[i]);
    if (fb) show_picture(v, fb, pts, ready);
}

/* A picture is ready: to the display, or if the panel is locked, to those that wait for their refresh */
static void picture_ready(fpvos_video_out *v, void *fb, uint64_t pts, uint64_t now) {
    void *old = NULL;
    int waits = 0;
    pthread_mutex_lock(&v->mu);
    if (v->follow) {
        double capture = v->capture + v->pace.nominal; /* unless the air unit says */
        for (int i = 0; i < N_TIMINGS; i++) {
            if (!v->captured[i].us || v->captured[i].pts != pts) continue;
            capture = (double)v->captured[i].us;
            v->captured[i].us = 0u;
            fpvos_panel_picture(&v->pace, capture, (double)now);
            break;
        }
        v->capture = capture;
        waits = v->pace.locked;
        if (waits) {
            if (v->waiting_n == N_WAITING) {
                old = v->waiting[0].fb;
                memmove(v->waiting, v->waiting + 1, (N_WAITING - 1) * sizeof v->waiting[0]);
                v->waiting_n--;
            }
            v->waiting[v->waiting_n].fb = fb;
            v->waiting[v->waiting_n].pts = pts;
            v->waiting[v->waiting_n].ready = now;
            v->waiting[v->waiting_n++].capture = capture;
        }
    }
    pthread_mutex_unlock(&v->mu);
    if (old) never_shown(v, old);
    if (!waits) show_picture(v, fb, pts, now);
}

/* Returns 0 if the panel is not to be locked any more */
static int lock_panel(fpvos_video_out *v) {
    pthread_mutex_lock(&v->mu);
    const fpvos_panel p = v->pace;
    pthread_mutex_unlock(&v->mu);
    if (!p.want) return 1;
    double refresh = 0.0;
    const double t0 = (double)mono_us();
    const int ok = panel_out_align(&v->panel, p.h, p.v, p.at, &refresh) == 0;
    pthread_mutex_lock(&v->mu);
    if (ok) fpvos_panel_done(&v->pace, refresh, (double)mono_us());
    pthread_mutex_unlock(&v->mu);
    if (ok) printf("panel: locked to the camera: %.3f Hz, %d x %d, it was dark for %.0f ms%s", 1e6 / fpvos_panel_period(p.h, p.v), p.h, p.v,
                   ((double)mono_us() - t0) / 1e3, p.locked ? "" : "\n");
    if (ok && p.locked) printf("; pictures had waited %.1f ms too long\n", p.off / 1e3);
    fflush(stdout);
    return ok;
}

static void unlock_panel(fpvos_video_out *v, const char *why) {
    pthread_mutex_lock(&v->mu);
    v->follow = 0;
    v->pace.locked = v->pace.want = 0;
    pthread_mutex_unlock(&v->mu);
    show_due(v, 0.0);
    if (why) printf("panel: %s, not locked any more\n", why);
    fflush(stdout);
    (void)panel_out_restore(&v->panel);
}

/* Waits for each refresh: notes which picture it shows, and hands over the next one in time if the panel is locked */
static void *refresh_worker(void *arg) {
    fpvos_video_out *v = arg;
    int bad = 0, astray = 0;
    uint64_t looked = 0u;
#if defined(__linux__)
    (void)prctl(PR_SET_TIMERSLACK, 1000ul); /* ns; this thread only */
    (void)setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -15);
#endif
    while (!atomic_load(&v->stop) && bad < 100) {
        pthread_mutex_lock(&v->mu);
        const int follow = v->follow;
        pthread_mutex_unlock(&v->mu);
        if (follow && !lock_panel(v)) unlock_panel(v, "it cannot be set");
        if (H.wait_sync(v->disp) != 0) {
            if (++bad == 20 && follow) unlock_panel(v, "it does not say when it refreshes");
            usleep(10000);
            continue;
        }
        bad = 0;
        const uint64_t now = mono_us();
        pthread_mutex_lock(&v->mu);
        note_refresh(v, now);
        if (v->follow) fpvos_panel_refresh(&v->pace, (double)now);
        const int locked = v->pace.locked;
        const double next = locked ? fpvos_panel_next(&v->pace, (double)now + v->lead + 100.0) : 0.0;
        pthread_mutex_unlock(&v->mu);
        uint32_t dropped;
        if (!atomic_load(&v->have_dropped) && atomic_load(&v->pushed) && kernel_dropped(&dropped)) {
            atomic_store(&v->dropped, dropped);
            atomic_store(&v->have_dropped, 1);
        }
        if (now - looked > 1000000u) {
            looked = now;
            pthread_mutex_lock(&v->mu);
            const int again = fpvos_panel_astray(&v->pace);
            pthread_mutex_unlock(&v->mu);
            astray = again ? astray + 1 : 0;
            if (again) {
                printf("panel: it does not refresh at the rate it was set to\n");
                panel_out_again(&v->panel);
            }
            if (follow && !panel_out_is_ours(&v->panel)) unlock_panel(v, "another program has set it");
            else if (astray > 3) unlock_panel(v, "it cannot be set");
        }
        if (locked) sleep_until(next - v->lead);
        show_due(v, next);
    }
    unlock_panel(v, NULL);
    pthread_mutex_lock(&v->mu);
    v->helpers--;
    pthread_cond_broadcast(&v->big_cv);
    pthread_mutex_unlock(&v->mu);
    return NULL;
}

int fpvos_video_follow(fpvos_video_out *v, unsigned fps) {
    if (!v || !v->panel_known) return -1;
    const char *lead = getenv("FPVOS_PANEL_LEAD"), *part = getenv("FPVOS_PANEL_PART"); /* bench: us; 0..1 */
    pthread_mutex_lock(&v->mu);
    v->lead = lead ? strtod(lead, NULL) : PUSH_LEAD_US;
    const int r = fpvos_panel_init(&v->pace, fps, v->lead);
    if (part) v->pace.part = strtod(part, NULL);
    v->follow = r == 0;
    pthread_mutex_unlock(&v->mu);
    return r;
}

void fpvos_video_captured(fpvos_video_out *v, uint64_t pts_us, uint64_t capture_us) {
    if (!v) return;
    pthread_mutex_lock(&v->mu);
    const uint32_t i = v->captured_n++ % N_TIMINGS;
    v->captured[i].pts = pts_us;
    v->captured[i].us = capture_us;
    pthread_mutex_unlock(&v->mu);
}

int fpvos_video_panel_reset(void) {
    void *dev = NULL, *disp = NULL;
    uint32_t zero = 0;
    if (hal_load_once() < 0 || H.device_open("/dev/dji_display", &zero, &dev) != 0 || H.display_open(dev, &disp, 0) != 0) return 1;
    const int r = panel_out_reset(g_hal_lib, disp);
    (void)H.display_close(dev, &disp);
    (void)H.device_close(dev);
    return r ? 1 : 0;
}

/* Where on the panel a picture of this size goes: the middle */
static int place(fpvos_video_out *v, int w, int h) {
    disp_blend_t b = {
        .enable = 1,
        .glb_alpha_en = 1,
        .glb_alpha_val = 255,
        .alg = 0,
        .order = 0,
        .pos = 0,
        .hoffset = (w < PANEL_W) ? (((PANEL_W - w) / 2) & ~1) : 0,
        .voffset = (h < PANEL_H) ? (((PANEL_H - h) / 2) & ~1) : 0,
    };
    return H.blending_set(v->disp, v->plane, &b);
}

static void *enlarge_worker(void *arg) {
    fpvos_video_out *v = arg;
    int failed = 0;
    pthread_mutex_lock(&v->mu);
    while (!atomic_load(&v->stop)) {
        int b = -1;
        for (int i = 0; v->todo && i < N_BIG_BUFS && b < 0; i++) if (!v->big_busy[i]) b = i;
        if (b < 0) {
            pthread_cond_wait(&v->big_cv, &v->mu);
            continue;
        }
        void *from = v->todo;
        v->todo = NULL;
        v->big_busy[b] = 1;
        pthread_mutex_unlock(&v->mu);
        const uint64_t pts = U64(from, FRM_PTS);
        const int was = failed;
        if (!failed) failed = v->enlarge.n == v->big_limit ? -1 : fpvos_enlarge_picture(&v->enlarge, v->big_frame[b], from);
        if (atomic_load(&v->stop)) { /* the display may be closed */
            pthread_mutex_lock(&v->mu);
            break;
        }
        if (!failed) {
            queue_frame_return(v, from);
            picture_ready(v, v->big_frame[b], pts, mono_us());
        } else { /* as it is, in the middle */
            if (!was) {
                fprintf(stderr, "video_out: the 2D engine fails (%d), the picture stays small\n", failed);
                (void)place(v, v->w, v->h);
            }
            release_shown(v, v->big_frame[b]);
            picture_ready(v, from, pts, mono_us());
        }
        pthread_mutex_lock(&v->mu);
    }
    v->helpers--;
    pthread_cond_broadcast(&v->big_cv);
    pthread_mutex_unlock(&v->mu);
    return NULL;
}

static int cb_frame_full(void *user, void *desc) {
    fpvos_video_out *v = user;
    const uint64_t now = mono_us();
    const int whole = U32(desc, FRM_VALID_A) != 0 && U32(desc, FRM_VALID_B) != 0;
    if ((!whole && U64(desc, FRM_PTS) == 0) || atomic_load(&v->stop)) { /* an empty buffer coming back */
        queue_frame_return(v, desc);
        return 0;
    }
    if (whole) {
        atomic_fetch_add(&v->decoded, 1);
    } else {
        /* A picture with damage: the decoder leaves the plane sizes out. Show it all the same, the
         * stream repairs itself by intra refresh and has no regular keyframes to wait for. */
        U32(desc, FRM_VALID_A) = (uint32_t)(v->stride * v->h);
        U32(desc, FRM_VALID_B) = (uint32_t)(v->stride * v->h / 2);
    }

    if (!v->big) {
        picture_ready(v, desc, U64(desc, FRM_PTS), now);
        return 0;
    }
    pthread_mutex_lock(&v->mu);
    void *old = v->todo; /* the display would skip it as well */
    v->todo = desc;
    pthread_cond_broadcast(&v->big_cv);
    pthread_mutex_unlock(&v->mu);
    if (old) {
        never_shown(v, old);
    }
    return 0;
}

static int cb_error(void *user, int code) {
    fpvos_video_out *v = user;
    (void)code;
    atomic_fetch_add(&v->errors, 1);
    return 0;
}

/* An NV12 picture's description for the HAL, with memory of `size` bytes */
static void *make_frame(fpvos_video_out *v, int w, int h, int stride, uint32_t size, void **va) {
    void *f = calloc(1, FRM_DESC_SZ);
    if (!f || H.mem_alloc(v->ion, (void **)((uint8_t *)f + FRM_MEM), size, 0x80, 0, 0) != 0 ||
        H.mem_map(PTR(f, FRM_MEM), va) != 0 || !*va) {
        free(f);
        return NULL;
    }
    U32(f, FRM_FMT) = PIXFMT_NV12;
    U32(f, FRM_W) = (uint32_t)w;
    U32(f, FRM_H) = (uint32_t)h;
    U32(f, FRM_STRIDE) = (uint32_t)stride;
    U32(f, FRM_LUMA_H) = (uint32_t)h;
    U32(f, FRM_UV_STRIDE) = (uint32_t)stride;
    U32(f, FRM_UV_OFF) = (uint32_t)(h * stride);
    U32(f, FRM_UV_H) = (uint32_t)(h / 2);
    U32(f, FRM_PLANES) = 2u;
    return f;
}

static int start_helper(fpvos_video_out *v, void *(*run)(void *)) {
    pthread_t t;
    pthread_mutex_lock(&v->mu);
    const int r = pthread_create(&t, NULL, run, v);
    if (r == 0) {
        v->helpers++;
        (void)pthread_detach(t);
    }
    pthread_mutex_unlock(&v->mu);
    return r;
}

fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui) {
    if (width <= 0 || height <= 0 || hal_load_once() < 0) return NULL;
    fpvos_video_out *v = calloc(1, sizeof *v);
    if (!v) return NULL;

    v->hide_fd = -1;
    v->panel.guard = -1;
    v->plane = PLANE_VIDEO0;
    v->w = width;
    v->h = height;
    pthread_mutex_init(&v->mu, NULL);
    pthread_cond_init(&v->strm_cv, NULL);
    pthread_cond_init(&v->ret_cv, NULL);
    pthread_cond_init(&v->big_cv, NULL);
    atomic_init(&v->stop, 0);
    const char *limit = getenv("FPVOS_ENLARGE"); /* bench: so many pictures, then as if the engine failed; 0: none */
    v->big_limit = limit ? (uint32_t)strtoul(limit, NULL, 0) : UINT32_MAX;
    v->big = width == FPVOS_ENLARGE_FROM_W && height == FPVOS_ENLARGE_FROM_H && v->big_limit && fpvos_enlarge_open(&v->enlarge, g_hal_lib) == 0;
    const int show_w = v->big ? FPVOS_ENLARGE_TO_W : width, show_h = v->big ? FPVOS_ENLARGE_TO_H : height;

    if (hide_gui) {
        v->back = hide_gui == FPVOS_GUI_HIDE_BACK;
        v->hide_fd = gui_hide_begin(v->back);
        if (v->hide_fd < 0) {
            fprintf(stderr, "video_out: core.display gui_hide lease unavailable\n");
            goto fail;
        }
    }

    uint32_t zero = 0;
    if (H.device_open("/dev/dji_display", &zero, &v->disp_dev) != 0 ||
        H.display_open(v->disp_dev, &v->disp, 0) != 0 ||
        H.aquire_plane(v->disp, ACQUIRE_MODE, &v->plane) != 0) {
        fprintf(stderr, "video_out: cannot acquire VIDEO0 plane\n");
        goto fail;
    }

    if (place(v, show_w, show_h) != 0 ||
        H.reg_pop_cb(v->disp, v->plane, on_disp_pop, v) != 0) {
        fprintf(stderr, "video_out: VIDEO0 blending/callback setup failed\n");
        goto fail;
    }

    v->panel_known = panel_out_open(&v->panel, g_hal_lib, v->disp) == 0;

    if (H.device_open("/dev/ion0", &zero, &v->ion) != 0 ||
        H.device_start(v->ion, &zero) != 0) {
        fprintf(stderr, "video_out: /dev/ion0 open/start failed\n");
        goto fail;
    }

    vdec_open_cfg_t oc;
    memset(&oc, 0, sizeof oc);
    oc.codec = (codec == FPVOS_CODEC_HEVC) ? 1u : 0u;
    oc.one = 1u;
    oc.strm_empty_cb = (void *)(uintptr_t)cb_strm_empty;
    oc.frame_start_cb = (void *)(uintptr_t)cb_frame_start;
    oc.frame_full_cb = (void *)(uintptr_t)cb_frame_full;
    oc.error_cb = (void *)(uintptr_t)cb_error;
    for (int i = 0; i < 4; i++) oc.user[i] = v;
    if (H.device_open("/dev/vdec0", &oc, &v->vdec) != 0) {
        fprintf(stderr, "video_out: /dev/vdec0 open failed\n");
        goto fail;
    }

    /* LCDC VIDEO0 requires 256-byte NV12 stride alignment. */
    const int align = 256;
    int w16 = align_up(width, 16), h16 = align_up(height, 16);
    v->stride = align_up(w16, align);
    long pg = sysconf(_SC_PAGESIZE);
    uint32_t fsize = (uint32_t)align_up((v->stride * h16 * 3) / 2 + (int)pg, (int)pg);

    for (int i = 0; i < N_STRM_BUFS; i++) {
        void *s = calloc(1, STRM_DESC_SZ);
        if (!s || H.mem_alloc(v->ion, (void **)((uint8_t *)s + STRM_MEM), STRM_BUF_SZ, 0x80, 0, 0) != 0 ||
            H.mem_map(PTR(s, STRM_MEM), &v->strm_va[i]) != 0 || !v->strm_va[i]) {
            free(s);
            goto fail;
        }
        U32(s, STRM_W) = (uint32_t)width;
        U32(s, STRM_H) = (uint32_t)height;
        v->strm[i] = s;
    }

    for (int i = 0; i < N_FRAME_BUFS; i++) {
        if (!(v->frame[i] = make_frame(v, width, height, v->stride, fsize, &v->frame_va[i]))) goto fail;
    }
    if (v->big) {
        const int stride = align_up(show_w, align), size = stride * show_h * 3 / 2;
        for (int i = 0; i < N_BIG_BUFS; i++) {
            void *f = v->big_frame[i] = make_frame(v, show_w, show_h, stride, (uint32_t)align_up(size, (int)pg), &v->big_va[i]);
            if (!f) goto fail;
            U32(f, FRM_VALID_A) = (uint32_t)(stride * show_h);
            U32(f, FRM_VALID_B) = (uint32_t)(stride * show_h / 2);
        }
    }

    v->pool = (vdec_pool_t){ v->frame, v->strm, N_FRAME_BUFS, N_STRM_BUFS };
    vdec_start_cfg_t sc;
    memset(&sc, 0, sizeof sc);
    sc.pool = &v->pool;
    sc.stride_align = (uint32_t)align;
    sc.no_reorder = 1u;
    if (H.device_start(v->vdec, &sc) != 0) {
        fprintf(stderr, "video_out: /dev/vdec0 start failed\n");
        goto fail;
    }
    for (int i = 0; i < N_FRAME_BUFS; i++) {
        if (give_frame_to_vdec(v, v->frame[i]) != 0) goto fail;
    }
    if (pthread_create(&v->ret_thread, NULL, return_worker, v) != 0) goto fail;
    v->ret_started = 1;
    if (v->big && start_helper(v, enlarge_worker) != 0) goto fail;
    if (H.wait_sync) (void)start_helper(v, refresh_worker);
    return v;

fail:
    fpvos_video_close(v);
    return NULL;
}

int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us) {
    if (!v || !au || len == 0u || len > STRM_BUF_SZ) return -1;

    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_nsec += 200 * 1000000L;
    if (dl.tv_nsec >= 1000000000L) { dl.tv_sec++; dl.tv_nsec -= 1000000000L; }

    pthread_mutex_lock(&v->mu);
    int idx = -1;
    for (;;) {
        for (int i = 0; i < N_STRM_BUFS; i++) {
            if (!v->strm_busy[i]) { idx = i; break; }
        }
        if (idx >= 0) break;
        if (pthread_cond_timedwait(&v->strm_cv, &v->mu, &dl) != 0) break;
    }
    if (idx >= 0) v->strm_busy[idx] = 1;
    pthread_mutex_unlock(&v->mu);
    if (idx < 0) return -2;

    void *s = v->strm[idx];
    memcpy(v->strm_va[idx], au, len);
    U32(s, STRM_LEN) = (uint32_t)len;
    U64(s, STRM_PTS) = pts_us;
    void *req[2] = { NULL, s };
    if (H.decstrm(v->vdec, req) != 0) {
        pthread_mutex_lock(&v->mu);
        v->strm_busy[idx] = 0;
        pthread_mutex_unlock(&v->mu);
        atomic_fetch_add(&v->errors, 1);
        return -3;
    }
    return 0;
}

void fpvos_video_close(fpvos_video_out *v) {
    if (!v) return;
    atomic_store(&v->stop, 1);
    pthread_mutex_lock(&v->mu);
    pthread_cond_broadcast(&v->ret_cv);
    pthread_cond_broadcast(&v->strm_cv);
    pthread_cond_broadcast(&v->big_cv);
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_sec += 3; /* should the 2D engine or the panel hang: the radio must be given back all the same */
    while (v->helpers && pthread_cond_timedwait(&v->big_cv, &v->mu, &dl) == 0) { }
    const int hangs = v->helpers;
    pthread_mutex_unlock(&v->mu);
    if (hangs) fprintf(stderr, "video_out: the 2D engine or the panel does not answer\n");
    else if (v->enlarge.n)
        printf("video_out: %u pictures enlarged: %.2f ms on average, %.2f at worst\n", v->enlarge.n, (double)v->enlarge.us_sum / v->enlarge.n / 1e3, v->enlarge.us_worst / 1e3);

    if (v->ret_started) pthread_join(v->ret_thread, NULL);
    if (v->disp) {
        (void)H.release_plane(v->disp, v->plane);
        (void)H.display_close(v->disp_dev, &v->disp);
    }
    if (v->disp_dev) (void)H.device_close(v->disp_dev);
    gui_hide_end(v->hide_fd);
    /* Note: VC8000D close/stop is avoided in-process if active (same as pcdisplay);
     * process exit reclaims ION/vdec handles cleanly. Its threads therefore still call back into
     * `v` until then: once a decoder was opened, `v` and its locks must stay. */
    if (v->vdec) return;
    pthread_cond_destroy(&v->ret_cv);
    pthread_cond_destroy(&v->strm_cv);
    pthread_cond_destroy(&v->big_cv);
    pthread_mutex_destroy(&v->mu);
    free(v);
}

void fpvos_video_stats(const fpvos_video_out *v, uint32_t *decoded,
                       uint32_t *pushed, uint32_t *skipped, uint32_t *errors) {
    if (!v) return;
    if (decoded) *decoded = atomic_load(&v->decoded);
    if (pushed) *pushed = atomic_load(&v->pushed);
    uint32_t dropped;
    if (skipped) *skipped = atomic_load(&v->skipped) + atomic_load(&v->early); /* too few: a picture ready just before a refresh misses it as well */
    if (skipped && v->have_dropped && kernel_dropped(&dropped)) *skipped = dropped - atomic_load(&v->dropped) + atomic_load(&v->early);
    if (errors) *errors = atomic_load(&v->errors);
}

int fpvos_video_timing(fpvos_video_out *v, uint64_t *pts_us, uint32_t *decoder_us, uint32_t *panel_us) {
    if (!v) return 0;
    pthread_mutex_lock(&v->mu);
    const int have = v->timing_tail != v->timing_head;
    if (have) {
        const uint32_t k = v->timing_tail++ % N_TIMINGS;
        *pts_us = v->timing[k].pts;
        *decoder_us = v->timing[k].decoder_us;
        *panel_us = v->timing[k].panel_us;
    }
    pthread_mutex_unlock(&v->mu);
    return have;
}
