/*
 * displayport_feed.h — an OSD screen as the events that DJI's DisplayPortProcess (libapp_util.so) gets from an
 * O4 air unit, so that DJI's own overlay draws it, with the fonts of tinkerglass's osd_fonts.
 *
 * One event is a DisplayPort message: 0 heartbeat (opens the overlay; without one for 5 s it closes),
 * 1 release, 2 clear, 3 write (row, column, attribute, up to 32 characters), 4 draw.
 *
 * Header-only so a host test can drive it. SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_DISPLAYPORT_FEED_H
#define FPVOS_DISPLAYPORT_FEED_H

#include <stdint.h>
#include <string.h>

#include "ar8030_osd.h"
#include "tg_fpvos_contract.h"

typedef int (*dp_process_fn)(void *client, void *event);

enum { DP_HEARTBEAT = 0, DP_RELEASE = 1, DP_CLEAR = 2, DP_WRITE = 3, DP_DRAW = 4 };
#define DP_TEXT_MAX 32 /* DisplayPortProcess ignores the rest */

static inline void dp_send(dp_process_fn process, const uint8_t *msg, uint32_t len) {
    _Alignas(8) uint8_t ev[TG_OSD_UI_EVENT_DATA + 4 + DP_TEXT_MAX + 8] = { 0 };
    /* Always the same number: a gap makes it drop what follows up to the next clear, and so would the wrap at 65535. */
    const uint16_t seq = 1;
    memcpy(ev + TG_OSD_UI_EVENT_SEQ, &seq, sizeof seq);
    memcpy(ev + TG_OSD_UI_EVENT_LEN, &len, sizeof len);
    memcpy(ev + TG_OSD_UI_EVENT_DATA, msg, len);
    (void)process(NULL, ev);
}

static inline void dp_command(dp_process_fn process, uint8_t cmd) { dp_send(process, &cmd, 1); }

static inline int dp_blank(uint8_t c) { return c == 0 || c == ' '; }

static inline void dp_screen(dp_process_fn process, const uint8_t cell[AR8030_OSD_ROWS][AR8030_OSD_COLS],
                             const uint8_t page[AR8030_OSD_ROWS][AR8030_OSD_COLS]) {
    dp_command(process, DP_HEARTBEAT);
    dp_command(process, DP_CLEAR);
    for (int r = 0; r < AR8030_OSD_ROWS; r++) {
        for (int c = 0; c < AR8030_OSD_COLS;) {
            if (dp_blank(cell[r][c])) { c++; continue; }
            uint8_t msg[4 + DP_TEXT_MAX] = { DP_WRITE, (uint8_t)r, (uint8_t)c, page[r][c] };
            uint32_t n = 0;
            while (c < AR8030_OSD_COLS && n < DP_TEXT_MAX && !dp_blank(cell[r][c]) && page[r][c] == msg[3])
                msg[4 + n++] = cell[r][c++];
            dp_send(process, msg, 4 + n);
        }
    }
    dp_command(process, DP_DRAW);
}

#endif /* FPVOS_DISPLAYPORT_FEED_H */
