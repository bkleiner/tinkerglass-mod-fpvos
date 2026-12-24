/*
 * channels.c — the channel list: what the menu and the FPVOS row in Select Aircraft open.
 *
 * A channel starts a session on it (fpvos_view session), in place of the one that runs. `channels --last` starts the
 * last channel without the list. There is no scan: it would take the radio, and an air unit is heard only on its own channel.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "fpvos_channels.h"
#include "fpvos_session.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
#include "tg_ui.h"
#include "tgc.h"

#define STOP_WAIT_S 60

enum { DO_NOTHING = 0, DO_WATCH, DO_PAIR, DO_STOP };

static char g_data[256], g_lock[320], g_leave[320];

static int runs(void) { return fpvos_lock_held(g_lock); }

/* Pick something: DO_*, and the channel in *ch. */
static int list(tg_ui *ui, int *ch) {
    int sel = 1 + fpvos_ch_row(*ch);
    for (;;) {
        const int on = runs();
        char label[FPVOS_NCH][32], pair_on[80];
        tg_ui_item it[FPVOS_NCH + 5];
        int n = 0;
        memset(it, 0, sizeof it);
        it[n++] = (tg_ui_item){ .label = "Channel of the air unit", .kind = TG_ITEM_HEADER };
        for (int i = 0; i < FPVOS_NCH; i++) {
            snprintf(label[i], sizeof label[i], "CH %d   %d MHz", FPVOS_CH[i].index, FPVOS_CH[i].mhz);
            const int last = FPVOS_CH[i].index == *ch;
            it[n++] = (tg_ui_item){ .label = label[i], .kind = TG_ITEM_ACTION,
                                    .tag = !last ? NULL : on ? "on" : "last" };
        }
        it[n++] = (tg_ui_item){ .label = "Air unit", .kind = TG_ITEM_HEADER };
        const int pair = n;
        snprintf(pair_on, sizeof pair_on, "On CH %d. Choose this, then press the air unit's pairing button", TG_FPVOS_PAIRING_CHANNEL);
        it[n++] = (tg_ui_item){ .label = "Pair", .detail = pair_on, .kind = TG_ITEM_ACTION };
        const int stop = on ? n : -1;
        if (on) it[n++] = (tg_ui_item){ .label = "Stop fpvOS", .detail = "Back to O4", .kind = TG_ITEM_ACTION };
        if (sel >= n) sel = pair;

        const tg_ui_tab tab = { .label = "Channels", .dot = on ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY };
        const tg_ui_screen s = { .tabs = &tab, .ntabs = 1, .focus = 1, .head = { .title = "fpvOS" }, .items = it, .n = n,
                                 .sel = sel, .hint = "BACK  close" };
        (void)tg_ui_load_palette(ui);
        tg_ui_pane(ui, &s);
        tg_ui_present(ui);
        const int k = tg_ui_key(ui, 1000);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) return DO_NOTHING;
        if (k == TG_UI_UP) sel = tg_ui_move(it, n, sel, -1);
        if (k == TG_UI_DOWN) sel = tg_ui_move(it, n, sel, 1);
        if (k != TG_UI_OK) continue;
        if (sel == stop) return DO_STOP;
        if (sel == pair) {
            *ch = TG_FPVOS_PAIRING_CHANNEL; /* air units pair on this one only */
            return DO_PAIR;
        }
        if (sel >= 1 && sel <= FPVOS_NCH) {
            *ch = FPVOS_CH[sel - 1].index;
            return DO_WATCH;
        }
    }
}

/* End the running session: 0 once it has given the radio back. */
static int stop_session(tg_ui *ui) {
    if (!runs()) return 0;
    if (tgc_write_str(g_leave, "1\n") != 0) return -1;
    if (ui) {
        tg_ui_message(ui, "Stopping fpvOS", "The radio goes back to O4");
        tg_ui_present(ui);
    }
    for (int i = 0; i < STOP_WAIT_S * 10; i++) {
        if (!runs()) return 0;
        if (ui) { if (tg_ui_key(ui, 100) == TG_UI_EXIT) return -1; }
        else usleep(100000);
    }
    return -1;
}

int main(int argc, char **argv) {
    const char *data = getenv("TG_DATA_DIR"), *run = getenv("TG_RUN_DIR");
    snprintf(g_data, sizeof g_data, "%s", data && *data ? data : TG_PATH_DATA "/fpvos");
    if (!run || !*run) run = TG_PATH_RUN "/fpvos";
    snprintf(g_lock, sizeof g_lock, "%s/" TG_FPVOS_LOCK_FILE, run);
    snprintf(g_leave, sizeof g_leave, "%s/" TG_FPVOS_LEAVE_FILE, run);

    int ch = fpvos_ch_load(g_data), what = DO_WATCH;
    if (argc > 1 && !strcmp(argv[1], "--last")) {
        if (runs()) return 0;
    } else {
        tg_ui *ui = tg_ui_open_popup("fpvos_channels");
        if (!ui) return 1;
        tg_ui_key_sounds(ui);
        what = list(ui, &ch);
        if (what != DO_NOTHING && stop_session(ui) != 0) what = DO_NOTHING;
        tg_ui_close(ui);
        if (what == DO_NOTHING || what == DO_STOP) return 0;
        char path[320], text[32];
        snprintf(path, sizeof path, "%s/" TG_FPVOS_CONF_FILE, g_data);
        snprintf(text, sizeof text, "channel=%d\n", ch);
        if (tgc_write_str(path, text) != 0) return 1;
    }
    execl(TG_PATH_CURRENT "/mods/fpvos/bin/fpvos_view", "fpvos_view", "session", what == DO_PAIR ? "--pair" : (char *)NULL, (char *)NULL);
    return 127;
}
