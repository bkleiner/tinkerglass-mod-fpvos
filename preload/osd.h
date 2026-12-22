/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_PRELOAD_OSD_H
#define FPVOS_PRELOAD_OSD_H

#include "tg.h"

/* osd_feed.c: takes the screens of fpvos_view and hands them to DJI's overlay, on a thread of its own */
void osd_feed_start(const tg_host *host);

/* stock_osd.c: DJI's UI while it shows over our picture. Call set() about four times a second, also for a while
 * after the end; layout() is the overlay's canvas setting (TG_OSD_UI_LAYOUT_HD: 53x20), 0 until it is known. */
int  stock_osd_start(const tg_host *host);
void stock_osd_set(int on);
int  stock_osd_settled(void);
int  stock_osd_layout(void);
/* The link in DJI's own bitrate and signal elements, from any thread; they are shown from the first call on. */
void stock_osd_link(int kbps, int quality);

#endif
