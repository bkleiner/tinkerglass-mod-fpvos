/*
 * fpvos_session_test.c — when a session starts its receiver again, and who gets the radio.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>

#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "tg_fpvos_contract.h"

volatile sig_atomic_t g_stop;
static char g_root[] = "/tmp/fpvos_session_XXXXXX";
const char *fpvos_run_root(void) { return g_root; }

static void path_of(char *out, size_t cap, const char *name) { snprintf(out, cap, "%s/%s", g_root, name); }

/* fpvos_radio_claim() in a process of its own: the lock lives as long as that. NULL: claimed */
static const char *claim(void) {
    static char why[80];
    int p[2];
    assert(pipe(p) == 0);
    const pid_t pid = fork();
    if (pid == 0) {
        const char *w = "";
        const int r = fpvos_radio_claim(&w);
        if (r != 0) (void)!write(p[1], w, strlen(w));
        _exit(r != 0);
    }
    close(p[1]);
    const ssize_t n = read(p[0], why, sizeof why - 1);
    close(p[0]);
    why[n > 0 ? n : 0] = 0;
    int st;
    assert(waitpid(pid, &st, 0) == pid && WIFEXITED(st));
    return WEXITSTATUS(st) ? why : NULL;
}

static void policy(void) {
    fpvos_session_policy p = { 0 };
    assert(!fpvos_session_again(&p, FPVOS_END_STOPPED, 1000));
    assert(!fpvos_session_again(&p, FPVOS_END_SCREEN, 1000));
    for (int i = 0; i < 100; i++) { /* an air unit that is away is waited for */
        assert(fpvos_session_again(&p, FPVOS_END_NO_AIR_UNIT, 30000));
        assert(fpvos_session_again(&p, FPVOS_END_LOST, 9000));
        assert(fpvos_session_again(&p, FPVOS_END_PAIRING, 9000));
        assert(fpvos_session_again(&p, FPVOS_END_SETTING, 9000));
    }
    for (int i = 1; i < FPVOS_SESSION_FAILS; i++) assert(fpvos_session_again(&p, i & 1 ? FPVOS_END_RADIO : -SIGSEGV, 5000));
    assert(!fpvos_session_again(&p, FPVOS_END_STREAM, 5000));
    for (int i = 0; i < 100; i++) assert(fpvos_session_again(&p, -SIGSEGV, FPVOS_SESSION_STEADY_MS));
}

static void setting(void) {
    static const struct { const char *text; int mhz; } t[] = { { "", 20 }, { "max_bandwidth=40 MHz\n", 40 }, { "at_start=1\nmax_bandwidth=5 MHz\n", 5 },
                                                               { "max_bandwidth=7 MHz\n", 20 }, { "max_bandwidth_x=40 MHz\n", 20 } };
    char f[] = "/tmp/fpvos_setting_XXXXXX";
    const int fd = mkstemp(f);
    assert(fd >= 0 && setenv("FPVOS_SETTINGS", f, 1) == 0);
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) {
        assert(ftruncate(fd, 0) == 0 && pwrite(fd, t[i].text, strlen(t[i].text), 0) == (ssize_t)strlen(t[i].text));
        assert(fpvos_setting_width() == t[i].mhz);
    }
    static const struct { const char *text; int mw, low; } u[] = { { "", 0, 1 }, { "air_power=Keep\nlow_power=1\n", 0, 1 }, { "low_power=0\nair_power=200 mW\n", 200, 0 },
                                                                    { "air_power=25 mW\n", 25, 1 }, { "air_power=500 mW\n", 0, 1 } };
    for (size_t i = 0; i < sizeof u / sizeof u[0]; i++) {
        assert(ftruncate(fd, 0) == 0 && pwrite(fd, u[i].text, strlen(u[i].text), 0) == (ssize_t)strlen(u[i].text));
        const fpvos_air_want w = fpvos_setting_air();
        assert(w.power == u[i].mw && w.low_power == u[i].low);
    }
    close(fd);
    unlink(f);
    assert(fpvos_setting_width() == 20 && fpvos_setting_air().power == 0 && fpvos_setting_air().low_power == 1); /* no file */
}

static void radio(void) {
    char f[200];
    assert(mkdtemp(g_root));
    assert(!claim());
    assert(!claim()); /* free again when its process is gone */

    path_of(f, sizeof f, "fpvos/" TG_FPVOS_LOCK_FILE);
    const int a = open(f, O_RDWR);
    assert(a >= 0 && !fpvos_lock_held(f) && flock(a, LOCK_EX | LOCK_NB) == 0 && fpvos_lock_held(f));
    assert(!strcmp(claim(), "fpvOS already runs"));
    close(a);

    path_of(f, sizeof f, "open_ofdm");
    assert(mkdir(f, 0755) == 0);
    path_of(f, sizeof f, TG_FPVOS_OPEN_OFDM_LOCK);
    const int b = open(f, O_RDWR | O_CREAT, 0644);
    assert(b >= 0 && !claim());
    assert(flock(b, LOCK_EX | LOCK_NB) == 0);
    assert(!strcmp(claim(), "OpenOFDM has the radio"));
    close(b);

    path_of(f, sizeof f, "twotoz_analog");
    assert(mkdir(f, 0755) == 0);
    path_of(f, sizeof f, TG_FPVOS_RAVEN_LOCK);
    const int r = open(f, O_RDWR | O_CREAT, 0644);
    assert(r >= 0 && !claim());
    assert(flock(r, LOCK_EX | LOCK_NB) == 0);
    assert(!strcmp(claim(), "Raven has the radio"));
    close(r);

    path_of(f, sizeof f, "fpvos/" TG_FPVOS_FLYING_FILE);
    const int c = open(f, O_RDWR | O_CREAT, 0644);
    assert(c >= 0);
    close(c);
    assert(!strcmp(claim(), "An O4 aircraft is armed"));
    unlink(f);
    assert(!claim());

    /* the lock outlives the process that took it as long as a child of it runs */
    int up[2], down[2];
    assert(pipe(up) == 0 && pipe(down) == 0);
    const pid_t pid = fork();
    if (pid == 0) {
        const char *w;
        if (fpvos_radio_claim(&w) != 0) _exit(1);
        if (fork() == 0) {
            char x;
            close(down[1]);
            (void)!write(up[1], "x", 1);
            (void)!read(down[0], &x, 1);
            _exit(0);
        }
        _exit(0);
    }
    char x;
    int st;
    close(down[0]);
    assert(read(up[0], &x, 1) == 1 && waitpid(pid, &st, 0) == pid && WEXITSTATUS(st) == 0);
    assert(!strcmp(claim(), "fpvOS already runs"));
    assert(fpvos_radio_claimed()); /* what `join --session` asks before it goes on without a claim of its own */
    close(down[1]);
    for (int i = 0; i < 100 && claim(); i++) usleep(10000);
    assert(!claim());    assert(!fpvos_radio_claimed());
}

int main(void) {
    policy();
    setting();
    radio();
    char cmd[80];
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", g_root);
    assert(system(cmd) == 0);
    printf("fpvos_session_test: OK\n");
    return 0;
}
