/*
 * fpvos_preload.c — dji_glasses preload for the fpvOS Sparrow2 DSP mod.
 *
 * Publishes idle/ready status to run/fpvos/status, tracks live config
 * changes and shows the air unit's OSD in DJI's overlay (osd_feed.c). Radio control, DSP loading, and video scanout live in the
 * out-of-process fpvos_view binary so UI threads are never blocked.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "osd.h"
#include "tg.h"
#include "tg_fpvos_contract.h"
#include "tg_status.h"

TG_MOD("fpvos");

static const tg_host *H;
static char g_status_path[256];

static void publish_idle_status(void) {
    if (!H || !*g_status_path) return;

    char ch_buf[16] = "15";
    char bw_buf[16] = "10 MHz";
    char prof_buf[24] = "Balanced";
    H->cfg_get(NULL, "channel", ch_buf, sizeof ch_buf);
    H->cfg_get(NULL, "bandwidth", bw_buf, sizeof bw_buf);
    H->cfg_get(NULL, "link_profile", prof_buf, sizeof prof_buf);

    char text[256];
    int n = tg_status_self(text, sizeof text);
    if (n < 0 || (size_t)n >= sizeof text) return;
    snprintf(text + n, sizeof text - (size_t)n,
             "tone=grey\n"
             "value=Idle (CH %s)\n"
             "detail=%s, %s\n"
             "short=Idle\n",
             ch_buf, bw_buf, prof_buf);
    if (tg_status_store(g_status_path, text) < 0)
        TG_LOG(H, TG_WARN, "cannot write %s", g_status_path);
}

__attribute__((visibility("default"))) void tg_mod_changed(int what) {
    if (what & TG_CHANGED_CONFIG) {
        TG_LOG(H, TG_INFO, "config updated");
        publish_idle_status();
    }
}

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    H = host;
    char run[200];
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0) {
        snprintf(g_status_path, sizeof g_status_path, "%s/" TG_HOME_STATUS, run);
    }
    publish_idle_status();
    osd_feed_start(H);
    TG_LOG(H, TG_INFO, "preload ready (S2 DSP fpvOS scaffold)");
    return 0;
}
