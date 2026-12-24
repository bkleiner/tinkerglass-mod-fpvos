/*
 * panel_out.c — see panel_out.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#include "panel_out.h"

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

extern char **environ;

/* kHz; pixels: shown, sync from, to, all; skew; rows: the same; flags */
enum { T_KHZ, T_W, T_HSYNC, T_HSYNC_END, T_H, T_SKEW, T_ROWS, T_VSYNC, T_VSYNC_END, T_V, T_WORDS = 13 };
static const uint32_t k_timing[T_WORDS] = { 237600, 1920, 2040, 2084, 0, 0, 1080, 0, 0, 0, 0, 0, 0 };

/* With the timing unchanged, refreshes begin this long after the output is switched on, and whole periods later
 * (10 starts: 0.07 to 0.13 ms). With a new timing it is that or 7.1 to 7.8 ms, so these are two steps.
 *
 * A new timing must be set right after a refresh. Else the panel stays at the old one now and then, though the driver and
 * the kernel both report the new: 9 of 16 were right, and 32 of 32 after waiting for a refresh. */
#define START_US 100.0

static double mono_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec * 1e6 + (double)t.tv_nsec / 1e3;
}

static double rate(const panel_out *p) { /* 0: it stands still, or cannot tell */
    uint32_t w[64] = { 0 };
    if (!p->timing_get || p->timing_get(p->disp, w) != 0 || !w[T_H] || !w[T_V]) return 0.0;
    return w[T_KHZ] * 1e3 / ((double)w[T_H] * w[T_V]);
}

static void load(panel_out *p, void *hal, void *disp) {
    memset(p, 0, sizeof *p);
    p->guard = -1;
    p->disp = disp;
#define SYM(f, name) do { void *s_ = dlsym(hal, name); memcpy(&p->f, &s_, sizeof s_); } while (0)
    SYM(timing_get, "duss_hal_display_timing_detail_get");
    SYM(timing_set, "duss_hal_display_timing_detail_set");
    SYM(mode_set, "duss_hal_display_timing_set");
    SYM(output, "duss_hal_display_output_ctrl");
    SYM(wait_sync, "duss_hal_display_wait_sync_signal");
#undef SYM
}

int panel_out_open(panel_out *p, void *hal, void *disp) {
    load(p, hal, disp);
    uint32_t w[64] = { 0 };
    if (!p->timing_get || p->timing_get(disp, w) != 0) return -1;
    printf("panel: %.2f Hz: %u kHz, %u x %u\n", rate(p), w[T_KHZ], w[T_H], w[T_V]);
    if (!p->timing_set || !p->mode_set || !p->output || !p->wait_sync) return -1;
    return w[T_KHZ] == k_timing[T_KHZ] && w[T_W] == k_timing[T_W] && w[T_ROWS] == k_timing[T_ROWS] && fabs(rate(p) - 100.0) < 1.0 ? 0 : -1;
}

/* The child does nothing but system calls before it runs our program anew: other threads may hold any lock. */
static int guard_start(panel_out *p) {
    if (p->guard >= 0) return 0;
    int fd[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, fd) != 0) return -1;
    (void)fcntl(fd[1], F_SETFD, FD_CLOEXEC);
    char *const argv[] = { (char *)"fpvos_view", (char *)"panel-guard", NULL };
    char *envp[128]; /* as ours, for the libraries' path, but never the preload */
    int n = 0;
    for (char **e = environ; e && *e && n < 127; e++) if (strncmp(*e, "LD_PRELOAD=", 11) != 0) envp[n++] = *e;
    envp[n] = NULL;
    const pid_t pid = fork();
    if (pid == 0) {
        (void)setsid(); /* a ^C is not for it */
        if (fork() != 0) _exit(0); /* nobody has to wait for it */
        (void)dup2(fd[0], 0);
        for (int i = 3; i < 1024; i++) (void)close(i); /* the radio and the display must not stay open in it */
        execve("/proc/self/exe", argv, envp);
        _exit(1);
    }
    (void)close(fd[0]);
    char c = 0;
    struct pollfd f = { .fd = fd[1], .events = POLLIN };
    int st = 0;
    const int there = pid > 0 && waitpid(pid, &st, 0) == pid && poll(&f, 1, 1000) == 1 && read(fd[1], &c, 1) == 1 && c == 'r'; /* it says so itself */
    if (!there) {
        (void)close(fd[1]);
        return -1;
    }
    p->guard = fd[1];
    return 0;
}

int panel_out_guard_main(int (*reset)(void)) {
    signal(SIGINT, SIG_IGN);
    signal(SIGTERM, SIG_IGN);
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
    char c = 'r';
    if (write(0, &c, 1) != 1) return 1;
    ssize_t n;
    do n = read(0, &c, 1); while (n < 0 && errno == EINTR);
    return n == 1 && c == 'q' ? 0 : reset();
}

static int output_on(panel_out *p) {
    int r = -1;
    for (int i = 0; i < 5 && (r = p->output(p->disp, 1)) != 0; i++) usleep(2000);
    return r ? -1 : 0;
}

int panel_out_align(panel_out *p, int h, int v, double at, double *refresh) {
    if (guard_start(p) != 0) {
        fprintf(stderr, "panel: no guard process, left alone\n");
        return -1;
    }
    if (h != p->h || v != p->v || p->again) {
        uint32_t w[64] = { 0 };
        memcpy(w, k_timing, sizeof k_timing);
        w[T_H] = (uint32_t)h;
        w[T_V] = (uint32_t)v;
        w[T_VSYNC] = (uint32_t)v - 16u; /* the pause lies before the sync: from there to the first row it stays 16 */
        w[T_VSYNC_END] = (uint32_t)v - 14u;
        p->h = h;
        p->v = v;
        p->again = 0;
        (void)p->wait_sync(p->disp);
        const int r = p->output(p->disp, 0) != 0 || p->timing_set(p->disp, w) != 0;
        if (output_on(p) != 0 || r) return -1;
        usleep(35000);
    }
    const double T = (double)h * v * 1e3 / k_timing[T_KHZ];
    (void)p->wait_sync(p->disp);
    if (p->output(p->disp, 0) != 0) return -1; /* takes until the end of the refresh */
    const double when = at + ceil((mono_us() + 200.0 - at) / T) * T;
    for (double left; (left = when - START_US - mono_us()) > 0.0;) usleep(left > 300.0 ? (useconds_t)(left - 200.0) : 10u);
    *refresh = mono_us() + START_US; /* `when`, unless we were woken late */
    return output_on(p);
}

int panel_out_is_ours(const panel_out *p) { return !p->h || fabs(rate(p) * p->h * p->v / (k_timing[T_KHZ] * 1e3) - 1.0) < 1e-4; }

void panel_out_again(panel_out *p) { p->again = 1; }

/* What it really does, in some 90 ms: by the median of the times between refreshes */
static double seen_rate(panel_out *p) {
    double gap[7], before = 0.0;
    int n = 0;
    for (int i = 0; i < 9; i++) {
        if (p->wait_sync(p->disp) != 0) return 0.0;
        const double t = mono_us(), g = t - before;
        before = t;
        if (i < 2) continue;
        int k = n++;
        for (; k > 0 && gap[k - 1] > g; k--) gap[k] = gap[k - 1];
        gap[k] = g;
    }
    return 1e6 / gap[n / 2];
}

static int own_again(panel_out *p) {
    if (!p->mode_set || !p->output || !p->wait_sync) return -1;
    for (int i = 0; i < 10; i++) {
        (void)p->wait_sync(p->disp);
        uint32_t w[64] = { 0 }; /* mode 0: the panel's default, 100 Hz */
        const int r = p->mode_set(p->disp, w);
        const int o = output_on(p);
        usleep(20000);
        if (r == 0 && o == 0 && fabs(rate(p) - 100.0) < 1.0 && fabs(seen_rate(p) - 100.0) < 3.0) return 0;
    }
    return -1;
}

int panel_out_restore(panel_out *p) {
    int r = 0;
    if (p->h) {
        r = own_again(p);
        if (r) fprintf(stderr, "panel: KEEPS OUR TIMING: restart the goggles before playing a video\n");
        else p->h = p->v = 0;
    }
    if (p->guard >= 0) {
        if (!r) (void)!send(p->guard, "q", 1, MSG_NOSIGNAL);
        (void)close(p->guard); /* if it failed, the guard tries again */
        p->guard = -1;
    }
    return r;
}

int panel_out_reset(void *hal, void *disp) {
    panel_out p;
    load(&p, hal, disp);
    return own_again(&p);
}
