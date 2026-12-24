/*
 * fpvos_enlarge.h — a 1280x720 picture to 1920x1080, by the goggles' 2D engine (/dev/dji_c2d): 2.4 ms a picture.
 *
 * The engine is reached through DJI's libduml_hal.so. Its parameter block is as c2d_ut, DJI's own test tool, fills it for
 * the same job (firmware 01.00.1600; the layout was first described in dji-goggles-3-dangy-ofdm view/c2d.h).
 * The CPU is no substitute: decoded pictures are in memory it does not cache, a NEON scaler needed 36 ms.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_ENLARGE_H
#define FPVOS_ENLARGE_H

#include <stdint.h>

#define FPVOS_ENLARGE_FROM_W 1280
#define FPVOS_ENLARGE_FROM_H 720
#define FPVOS_ENLARGE_TO_W   1920
#define FPVOS_ENLARGE_TO_H   1080

typedef struct {
    int    (*draw)(void *, void *);
    void    *inst;
    uint32_t n;           /* pictures */
    uint64_t us_sum;
    uint32_t us_worst;
} fpvos_enlarge;

/* `hal`: libduml_hal.so, initialized. Returns -1 if there is no engine. One thread only from here on. */
int fpvos_enlarge_open(fpvos_enlarge *e, void *hal);
/* `to`, `from`: DJI's duss_frame_buffer. Waits until it is done; not 0: an error of the engine. */
int fpvos_enlarge_picture(fpvos_enlarge *e, void *to, void *from);

#endif /* FPVOS_ENLARGE_H */
