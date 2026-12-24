/*
 * panel_out.h — the panel's timing through DJI's display HAL, as tinkerglass mods/analog/view/screen.c.
 *
 * A timing of one's own must not stay behind: DJI's player would bring the panel to a standstill after a video, and the
 * kernel with it in the end. So before the first change a guard process is started, which gives the panel its own mode
 * back when this process ends without having done so, however it ends.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_PANEL_OUT_H
#define FPVOS_PANEL_OUT_H

typedef struct {
    void *disp;
    int (*timing_get)(void *, void *);
    int (*timing_set)(void *, void *);
    int (*mode_set)(void *, void *);
    int (*output)(void *, unsigned char);
    int (*wait_sync)(void *);
    int h, v;           /* the timing set, 0: its own */
    int again;
    int guard;          /* socket to the guard process, -1: none */
} panel_out;

/* `hal`: libduml_hal.so, `disp`: the open display. Prints the refresh rate. Returns -1 if this is not the panel we know at
 * its own 100 Hz, or its timing cannot be changed. */
int panel_out_open(panel_out *p, void *hal, void *disp);
/* Sets the timing if it is another, and has a refresh begin at at + k * its period, or little later. `refresh`: when one did. Times in us of
 * CLOCK_MONOTONIC. Takes some 30 ms, or 90 with a new timing; the panel is dark meanwhile. After -1: restore. */
int panel_out_align(panel_out *p, int h, int v, double at, double *refresh);
/* Is it still what we set? Another program may have changed it. This is only what the driver says: see panel_out_again(). */
int panel_out_is_ours(const panel_out *p);
/* The next panel_out_align() sets the timing even if it is the same: the panel does not do what the driver says */
void panel_out_again(panel_out *p);
/* Its own mode again, if it was changed, and the output on */
int panel_out_restore(panel_out *p);
/* The same without having opened it: for the guard */
int panel_out_reset(void *hal, void *disp);

/* `fpvos_view panel-guard`: waits on stdin; without a 'q' before its end, resets the panel */
int panel_out_guard_main(int (*reset)(void));

#endif /* FPVOS_PANEL_OUT_H */
