/*
 * fpvos_session.h — who has the radio, and the session the menu starts.
 *
 * `fpvos_view session` is a supervisor: it holds run/fpvos/view.lock and runs
 * `fpvos_view join --session` as a child, again and again while the air unit is away. It is a process of its own because
 * the hardware decoder cannot be closed within one. The child has the lock too (inherited), so it is free only
 * when nothing of ours can be transmitting any more.
 *
 * run/fpvos/radio holds the boot id from before the radio is loaded until DJI's firmware is back on it. The file
 * without the lock means that a session was killed: the preload then runs `fpvos_view stock` (preload/guard.c).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_SESSION_H
#define FPVOS_SESSION_H

#include <fcntl.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/file.h>
#include <unistd.h>

#include "fpvos_air.h"
#include "s2_loader.h"

/* Exit codes of `join --session`: why it ended. */
enum {
    FPVOS_END_STOPPED = 0,
    FPVOS_END_RADIO = 20,   /* the radio could not be loaded or tuned */
    FPVOS_END_STREAM,       /* the radio stopped working */
    FPVOS_END_NO_AIR_UNIT,
    FPVOS_END_PAIRING,      /* the air unit is in pairing mode */
    FPVOS_END_LOST,
    FPVOS_END_SCREEN,       /* no picture possible, so nothing to transmit for */
    FPVOS_END_SETTING       /* a setting has changed that it cannot change to */
};

#define FPVOS_SESSION_FAILS     4       /* failures in a row before it gives up */
#define FPVOS_SESSION_STEADY_MS 60000   /* a child that ran this long does not count as one */

typedef struct { int fails; } fpvos_session_policy;

/* The child ended with `code`, or was killed by a signal (code < 0). 1: start it again, 0: the end. */
static inline int fpvos_session_again(fpvos_session_policy *p, int code, int64_t ran_ms) {
    switch (code) {
    case FPVOS_END_STOPPED:
    case FPVOS_END_SCREEN:
        return 0;
    case FPVOS_END_NO_AIR_UNIT:
    case FPVOS_END_PAIRING:
    case FPVOS_END_LOST:
    case FPVOS_END_SETTING:
        p->fails = 0;   /* the radio works */
        return 1;
    default:
        if (ran_ms >= FPVOS_SESSION_STEADY_MS) p->fails = 0;
        return ++p->fails < FPVOS_SESSION_FAILS;
    }
}

/* Whether a process holds a lock on the file. */
static inline int fpvos_lock_held(const char *path) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    const int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

/* A file in run/fpvos. 0, or -1 when it does not fit. */
int fpvos_run_file(char *out, size_t cap, const char *name);

/* Take the radio for this process and its children, until they have all ended. -1: *why says who has it. */
int fpvos_radio_claim(const char **why);
/* Whether a process has taken the radio with fpvos_radio_claim(): this one, by the lock it got from the session, or another. */
int fpvos_radio_claimed(void);
/* s2_radio_load_volatile() and s2_radio_stock(), with the note for the preload. */
int fpvos_radio_load(const s2_load_plan *plan, const volatile int *stop);
int fpvos_radio_stock(void);

/* Home's status row. Does nothing before fpvos_session_status_on(). level: signal bars 0..4, -1 none. */
void fpvos_session_status_on(void);
void fpvos_session_status(const char *tone, const char *value, const char *detail, const char *shortv, int level);
/* Start the log anew when it is full: run/ is on flash. */
void fpvos_session_log_cap(void);

/* The setting "Max bandwidth", MHz */
int fpvos_setting_width(void);
/* "Air unit power" and "Low power while disarmed" */
fpvos_air_want fpvos_setting_air(void);

int cmd_session(int argc, char **argv);

#endif /* FPVOS_SESSION_H */
