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
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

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
    int (*timing_get)(void *disp, void *timing); /* may be missing */
} H;

static hal_dev_t g_hal_devs[4];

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

    struct { void *fb; uint32_t seq; uint64_t pts, full_us; } held[32];
    struct { uint64_t pts; uint32_t decoder_us, panel_us; } timing[N_TIMINGS]; /* under mu */
    uint32_t timing_head, timing_tail;
    atomic_int stop;
    atomic_uint decoded, pushed, reclaimed, errors;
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
    void *tg_ = dlsym(hh, "duss_hal_display_timing_detail_get");
    memcpy(&H.timing_get, &tg_, sizeof tg_);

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

/* Under mu, at `now`: the display gives picture `seq` back because it has taken the next one. (If it skipped that one for
 * a still newer one, this counts the skipped one. At 60 pictures a second on a panel of 100 Hz it hardly happens.) */
static void note_shown(fpvos_video_out *v, uint32_t seq, uint64_t now) {
    for (int i = 0; i < 32; i++) {
        if (!v->held[i].fb || v->held[i].seq != seq + 1u) continue;
        if (v->timing_head - v->timing_tail >= N_TIMINGS) return;
        const uint32_t k = v->timing_head++ % N_TIMINGS;
        v->timing[k].pts = v->held[i].pts;
        v->timing[k].decoder_us = (uint32_t)(v->held[i].full_us - v->held[i].pts);
        v->timing[k].panel_us = (uint32_t)(now - v->held[i].full_us);
        return;
    }
}

static int on_disp_pop(void *inst, int8_t plane, void *fb, void *user) {
    (void)inst; (void)plane;
    fpvos_video_out *v = user;
    if (!fb) return 0;
    const uint64_t now = mono_us();

    void *rel[32];
    int nrel = 0;
    pthread_mutex_lock(&v->mu);
    int me = -1;
    for (int i = 0; i < 32; i++) {
        if (v->held[i].fb == fb) { me = i; break; }
    }
    if (me >= 0) {
        uint32_t seq = v->held[me].seq;
        note_shown(v, seq, now);
        /* Per-VOP FIFO: reclaim older frames dropped by display without a callback. */
        for (int i = 0; i < 32; i++) {
            if (!v->held[i].fb) continue;
            if (i != me && (int32_t)(v->held[i].seq - seq) >= 0) continue;
            if (i != me) atomic_fetch_add(&v->reclaimed, 1);
            rel[nrel++] = v->held[i].fb;
            v->held[i].fb = NULL;
        }
    }
    pthread_mutex_unlock(&v->mu);

    for (int i = 0; i < nrel; i++) queue_frame_return(v, rel[i]);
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

    pthread_mutex_lock(&v->mu);
    int slot = -1;
    for (int i = 0; i < 32; i++) {
        if (!v->held[i].fb) { slot = i; break; }
    }
    uint32_t seq = atomic_fetch_add(&v->pushed, 1);
    if (slot >= 0) {
        v->held[slot].fb = desc;
        v->held[slot].seq = seq;
        v->held[slot].pts = U64(desc, FRM_PTS);
        v->held[slot].full_us = now;
    }
    pthread_mutex_unlock(&v->mu);

    if (slot < 0 || H.push_frame(v->disp, v->plane, desc) != 0) {
        if (slot >= 0) {
            pthread_mutex_lock(&v->mu);
            v->held[slot].fb = NULL;
            pthread_mutex_unlock(&v->mu);
        }
        atomic_fetch_add(&v->errors, 1);
        queue_frame_return(v, desc);
    }
    return 0;
}

static int cb_error(void *user, int code) {
    fpvos_video_out *v = user;
    (void)code;
    atomic_fetch_add(&v->errors, 1);
    return 0;
}

/* Pixels in a row and rows, both with blanking, at a clock in kHz (tinkerglass mods/analog/view/screen.c) */
static void print_panel(fpvos_video_out *v) {
    uint32_t w[64] = { 0 };
    if (!H.timing_get || H.timing_get(v->disp, w) != 0 || !w[4] || !w[9]) return;
    printf("video_out: panel at %.2f Hz: %u kHz, %u x %u, a picture takes %.2f ms from the first row to the last\n",
           w[0] * 1e3 / ((double)w[4] * w[9]), w[0], w[4], w[9], (double)w[6] * w[4] / w[0]);
}

fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui) {
    if (width <= 0 || height <= 0 || hal_load_once() < 0) return NULL;
    fpvos_video_out *v = calloc(1, sizeof *v);
    if (!v) return NULL;

    v->hide_fd = -1;
    v->plane = PLANE_VIDEO0;
    v->w = width;
    v->h = height;
    pthread_mutex_init(&v->mu, NULL);
    pthread_cond_init(&v->strm_cv, NULL);
    pthread_cond_init(&v->ret_cv, NULL);
    atomic_init(&v->stop, 0);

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

    disp_blend_t b = {
        .enable = 1,
        .glb_alpha_en = 1,
        .glb_alpha_val = 255,
        .alg = 0,
        .order = 0,
        .pos = 0,
        .hoffset = (width < PANEL_W) ? (((PANEL_W - width) / 2) & ~1) : 0,
        .voffset = (height < PANEL_H) ? (((PANEL_H - height) / 2) & ~1) : 0,
    };
    if (H.blending_set(v->disp, v->plane, &b) != 0 ||
        H.reg_pop_cb(v->disp, v->plane, on_disp_pop, v) != 0) {
        fprintf(stderr, "video_out: VIDEO0 blending/callback setup failed\n");
        goto fail;
    }

    print_panel(v);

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
        void *f = calloc(1, FRM_DESC_SZ);
        if (!f || H.mem_alloc(v->ion, (void **)((uint8_t *)f + FRM_MEM), fsize, 0x80, 0, 0) != 0 ||
            H.mem_map(PTR(f, FRM_MEM), &v->frame_va[i]) != 0 || !v->frame_va[i]) {
            free(f);
            goto fail;
        }
        U32(f, FRM_FMT) = PIXFMT_NV12;
        U32(f, FRM_W) = (uint32_t)width;
        U32(f, FRM_H) = (uint32_t)height;
        U32(f, FRM_STRIDE) = (uint32_t)v->stride;
        U32(f, FRM_LUMA_H) = (uint32_t)height;
        U32(f, FRM_UV_STRIDE) = (uint32_t)v->stride;
        U32(f, FRM_UV_OFF) = (uint32_t)(height * v->stride);
        U32(f, FRM_UV_H) = (uint32_t)(height / 2);
        U32(f, FRM_PLANES) = 2u;
        v->frame[i] = f;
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
    pthread_mutex_unlock(&v->mu);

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
    pthread_mutex_destroy(&v->mu);
    free(v);
}

void fpvos_video_stats(const fpvos_video_out *v, uint32_t *decoded,
                       uint32_t *pushed, uint32_t *reclaimed, uint32_t *errors) {
    if (!v) return;
    if (decoded) *decoded = atomic_load(&v->decoded);
    if (pushed) *pushed = atomic_load(&v->pushed);
    if (reclaimed) *reclaimed = atomic_load(&v->reclaimed);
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
