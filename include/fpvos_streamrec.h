/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * The camera stream recorder: the air unit's H.265 pictures, as received, into DJI_nnnn.MP4 on the SD card. Nothing is
 * decoded or encoded for it, and no HUD or OSD is drawn into the picture.
 *
 * A thread of its own writes, so a slow card never holds up the video. It records while the request file exists, and
 * removes that file when it cannot (no card, card full, a write error).
 *
 * The file is written a second at a time in fragments, which play even if the power goes. A stop makes it an ordinary
 * MP4: one index at the end, and everything before it turned into one data box.
 *
 * A second track holds the telemetry, as kestrel-gnd's recordings do: handler "meta", sample entry "mett" of
 * application/vnd.fpvos.meta+json, one JSON object a sample. The first says what the file is; each later one holds what
 * changed, ten a second at most: the readings by fpvOS's names, "text", and "msp", the flight controller's messages
 * (DisplayPort 182, the OSD, among them) as [video time us, command, "hex"].
 */
#ifndef FPVOS_STREAMREC_H
#define FPVOS_STREAMREC_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_osd.h"
#include "fpvos_ui_hud.h"

typedef struct fpvos_srec fpvos_srec;

/* request: the file whose presence asks for a recording. dir: where the recordings go. mount: the card's mount point,
 * which has to be mounted (NULL: not looked at). max_bytes: a longer recording goes on in the next file.
 * NULL if there is no memory or thread for it. */
fpvos_srec *fpvos_srec_new(const char *request, const char *dir, const char *mount, uint64_t max_bytes);

/* One picture, Annex B, taken at time_us by any steady clock. Copied; does not wait for the card. */
void fpvos_srec_au(fpvos_srec *r, const uint8_t *annexb, size_t len, int keyframe, uint64_t time_us);

/* One of the flight controller's MSP messages, as it arrives. Copied. */
void fpvos_srec_msp(fpvos_srec *r, uint16_t cmd, const uint8_t *payload, size_t len);

/* What the recorded readings need beyond the HUD's */
typedef struct {
    int linked;
    int osd_fresh;     /* a screen came in the last few seconds */
    int mcs;           /* the video's, as the menu numbers it; -99: not known */
    int video_width;   /* 0: not known */
    int sats;          /* -1: the flight controller says nothing of its GPS */
} fpvos_srec_more;

/* The HUD's readings now, a few times a second */
void fpvos_srec_readings(fpvos_srec *r, const fpvos_ui_hud_data *d, const fpvos_srec_more *more);

/* Enable or disable recording the air unit's microphone (takes effect at the next recording). */
void fpvos_srec_set_audio(fpvos_srec *r, int on);

/* Suppress MP4 stream recording (e.g. when DVR Source is IQ blackbox mode). */
void fpvos_srec_set_suppressed(fpvos_srec *r, int on);

/* One stock air-unit audio packet (8-byte header + G.726LE payload, from port 2 or port 3). Copied; never blocks. */
void fpvos_srec_audio(fpvos_srec *r, const uint8_t *data, size_t len, int port);

/* A recording is active and wants the air unit's microphone stream (send cmd 0x2b en=1). */
int fpvos_srec_wants_audio(fpvos_srec *r);

/* Notify when DJI's SCREEN recorder is running (1) or stopped (0); captures mic audio and muxes it into the .MOV on stop. */
void fpvos_srec_screen_rec(fpvos_srec *r, int on);

/* A recording is asked for, and it cannot start (or go on in a new file) before a keyframe */
int fpvos_srec_wants_key(fpvos_srec *r);

/* Why a recording was refused or stopped, in the HUD's words, once: NULL if it was not */
const char *fpvos_srec_take_failure(fpvos_srec *r);

/* A recording is asked for and not refused */
int fpvos_srec_active(fpvos_srec *r);

/* Finishes the file and frees r. NULL is allowed. */
void fpvos_srec_free(fpvos_srec *r);

#endif
