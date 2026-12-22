/*
 * fpvos_view_internal.h — helpers shared between fpvos_view.c and its sub-command files.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_VIEW_INTERNAL_H
#define FPVOS_VIEW_INTERNAL_H

#include <signal.h>
#include <stddef.h>
#include <stdint.h>

extern volatile sig_atomic_t g_stop;

/* Load an asset (TG mod assets dir) into a malloc'd buffer; NULL on failure. */
uint8_t *load_asset_file(const char *rel_name, size_t max_len, size_t *out_len);
/* Stage our own DSP image after the tune; the ring stream starts it once the search is held. FPVOS_DSP=0 keeps the
 * stock one. 0 = staged or not wanted */
int fpvos_dsp_image_load(void);

int cmd_shm_probe(int argc, char **argv); /* service/fpvos_cmd_probe.c */
int cmd_tx_cal(int argc, char **argv);    /* service/fpvos_cmd_txcal.c */
int cmd_join(int argc, char **argv);      /* service/fpvos_join.c */
const char *fpvos_run_root(void);         /* tinkerglass's run directory */
int cmd_reply_iq(int argc, char **argv);  /* service/fpvos_join.c */

#endif
