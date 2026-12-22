/*
 * fpvos_supervisor_test.c — cmd_session() with a stand-in for the receiver and the radio (Linux only: /proc/self/exe).
 *
 * This program is also the receiver: started as `join --session ...` it takes the next step of $TEST_STEPS, one letter
 * per start: L the air unit is lost, C crash, R the radio does not start, S run until SIGTERM.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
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
static void on_signal(int s) { (void)s; g_stop = 1; }
const char *fpvos_run_root(void) { return getenv("TG_RUN_ROOT"); }

static void note(char c) {
    char p[200];
    snprintf(p, sizeof p, "%s/events", fpvos_run_root());
    const int fd = open(p, O_WRONLY | O_CREAT | O_APPEND, 0644);
    assert(fd >= 0 && write(fd, &c, 1) == 1);
    close(fd);
}

static const char *events(void) {
    static char b[200];
    char p[200];
    snprintf(p, sizeof p, "%s/events", fpvos_run_root());
    const int fd = open(p, O_RDONLY);
    const ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : 0;
    if (fd >= 0) close(fd);
    b[n > 0 ? n : 0] = 0;
    return b;
}

/* the radio: l loaded, s stock again */
int s2_radio_load_volatile(const s2_load_plan *p, const volatile int *stop) { (void)p; (void)stop; note('l'); return 0; }
int s2_radio_stock(int wait) { (void)wait; note('s'); return 0; }

static int receiver(void) {
    const char *steps = getenv("TEST_STEPS"), *e = events();
    size_t n = 0;
    for (; *e; e++) n += *e == 'l';
    const char step = n < strlen(steps) ? steps[n] : 'S';
    note(getenv("TEST_BIND") ? 'b' : 'j');
    if (step == 'R') return FPVOS_END_RADIO;
    assert(fpvos_radio_load(NULL, &g_stop) == 0);
    if (step == 'C') { signal(SIGSEGV, SIG_DFL); raise(SIGSEGV); }
    while (step == 'S' && !g_stop) usleep(1000);
    assert(fpvos_radio_stock() == 0);
    return step == 'L' ? FPVOS_END_LOST : FPVOS_END_STOPPED;
}

static int has(const char *name) {
    char p[200];
    return fpvos_run_file(p, sizeof p, name) == 0 && access(p, F_OK) == 0;
}

static int locked(void) {
    char p[200];
    return fpvos_run_file(p, sizeof p, TG_FPVOS_LOCK_FILE) == 0 && fpvos_lock_held(p);
}

static int g_pair;
static pid_t start(const char *steps) {
    char p[200];
    snprintf(p, sizeof p, "%s/events", fpvos_run_root());
    unlink(p);
    setenv("TEST_STEPS", steps, 1);
    const pid_t pid = fork();
    if (pid == 0) {
        char *av[] = { (char *)"x", (char *)"session", (char *)"--pair", NULL };
        _exit(cmd_session(g_pair ? 3 : 2, av));
    }
    return pid;
}

static void until(const char *want) {
    for (int i = 0; i < 500 && strcmp(events(), want); i++) usleep(10000);
    if (strcmp(events(), want)) { fprintf(stderr, "events %s, not %s\n", events(), want); abort(); }
}

static int end(pid_t pid) {
    int st;
    assert(waitpid(pid, &st, 0) == pid && WIFEXITED(st));
    return WEXITSTATUS(st);
}

int main(int argc, char **argv) {
    signal(SIGTERM, on_signal);
    if (argc > 1 && !strcmp(argv[1], "join")) {
        assert(!strcmp(argv[2], "--session") && !strcmp(argv[4], getenv("TEST_CHANNEL")));
        if (!strcmp(argv[argc - 1], "--bind")) setenv("TEST_BIND", "1", 1);
        return receiver();
    }
    char root[] = "/tmp/fpvos_super_XXXXXX", p[200];
    assert(mkdtemp(root));
    setenv("TG_RUN_ROOT", root, 1);
    setenv("TG_DATA_DIR", root, 1);

    setenv("TEST_CHANNEL", "--channel=15", 1);
    assert(end(start("S")) == 1 && !strcmp(events(), "") && has("status")); /* no files: the radio is not touched */
    static const char *const files[] = { "wifi.layout", "join.bin", "join.bin.s2iq", "bind.bin", "bind.bin.s2iq" };
    for (int i = 0; i < 5; i++) {
        snprintf(p, sizeof p, "%s/%s", root, files[i]);
        close(open(p, O_WRONLY | O_CREAT, 0644));
    }

    pid_t pid = start("LLS"); /* the air unit goes away twice, then the user ends it */
    until("jlsjlsjl");
    assert(locked() && has(TG_FPVOS_RADIO_FILE));
    kill(pid, SIGTERM);
    assert(end(pid) == 0 && !strcmp(events(), "jlsjlsjls"));
    assert(!locked() && !has(TG_FPVOS_RADIO_FILE) && !has("status"));

    pid = start("CCCC"); /* it crashes every time: gives up, and the radio is DJI's again */
    assert(end(pid) == 1 && !strcmp(events(), "jljljljls"));
    assert(!has(TG_FPVOS_RADIO_FILE) && has("status"));

    pid = start("RRRR"); /* never took the radio: nothing to put back */
    assert(end(pid) == 1 && !strcmp(events(), "jjjj"));

    /* pairing until the air unit was heard and lost, then as always; another aircraft chosen ends it */
    char leave[200];
    assert(fpvos_run_file(leave, sizeof leave, TG_FPVOS_LEAVE_FILE) == 0);
    close(open(leave, O_WRONLY | O_CREAT, 0644)); /* an old one does not count */
    snprintf(p, sizeof p, "%s/" TG_FPVOS_CONF_FILE, root);
    FILE *f = fopen(p, "w");
    assert(f && fputs("channel=24\n", f) >= 0 && fclose(f) == 0);
    setenv("TEST_CHANNEL", "--channel=24", 1);
    g_pair = 1;
    pid = start("LS");
    until("blsjl");
    close(open(leave, O_WRONLY | O_CREAT, 0644));
    assert(end(pid) == 0 && !strcmp(events(), "blsjls") && !has(TG_FPVOS_LEAVE_FILE));
    g_pair = 0;
    f = fopen(p, "w"); /* a channel the list does not have: the default */
    assert(f && fputs("channel=3\n", f) >= 0 && fclose(f) == 0);
    setenv("TEST_CHANNEL", "--channel=15", 1);

    pid = start("S"); /* the supervisor is killed: the receiver ends by itself, and the lock is held until then */
    until("jl");
    kill(pid, SIGKILL);
    int st;
    assert(waitpid(pid, &st, 0) == pid);
    until("jls");
    for (int i = 0; i < 500 && locked(); i++) usleep(10000);
    assert(!locked() && !has(TG_FPVOS_RADIO_FILE));

    snprintf(p, sizeof p, "rm -rf '%s'", root);
    assert(system(p) == 0);
    printf("fpvos_supervisor_test: OK\n");
    return 0;
}
