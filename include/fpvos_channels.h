/*
 * fpvos_channels.h — the channels the list offers, and the file that keeps the last one.
 *
 * We transmit, so only fpvOS channels that lie wholly within 5725..5875 MHz: the transmit path was set up and measured in
 * that range. The bench command takes all 42.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_CHANNELS_H
#define FPVOS_CHANNELS_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tg_fpvos_contract.h"

static const struct { int index, mhz; } FPVOS_CH[] = { { 23, 5740 }, { 24, 5770 }, { 25, 5805 }, { 15, 5839 } };
#define FPVOS_NCH ((int)(sizeof FPVOS_CH / sizeof *FPVOS_CH))

static inline int fpvos_ch_row(int index) {
    for (int i = 0; i < FPVOS_NCH; i++) if (FPVOS_CH[i].index == index) return i;
    return -1;
}

/* The last channel; the default when there is none, or one the list does not have. */
static inline int fpvos_ch_load(const char *data_dir) {
    char path[320], line[64];
    int ch = TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    snprintf(path, sizeof path, "%s/" TG_FPVOS_CONF_FILE, data_dir);
    FILE *f = fopen(path, "r");
    while (f && fgets(line, sizeof line, f))
        if (!strncmp(line, "channel=", 8) && fpvos_ch_row(atoi(line + 8)) >= 0) ch = atoi(line + 8);
    if (f) fclose(f);
    return ch;
}

#endif /* FPVOS_CHANNELS_H */
