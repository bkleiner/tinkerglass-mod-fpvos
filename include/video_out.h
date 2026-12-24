/*
 * video_out.h — DJI Goggles 3 VC8000D hardware H.265 decode + zero-copy VIDEO0
 * scan-out + core.display GUI-hide lease.
 *
 * Uses dlopen() on libduml_hal.so and libduml_vcodec.so (same path as
 * tinkerglass mods/pcdisplay/bridge/{hwdec,dispout}.c) so zero vendor headers
 * or binaries are needed at build time.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_VIDEO_OUT_H
#define FPVOS_VIDEO_OUT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_CODEC_H264 0
#define FPVOS_CODEC_HEVC 1

enum { FPVOS_GUI_HIDE = 1, FPVOS_GUI_HIDE_BACK = 2 };

typedef struct fpvos_video_out fpvos_video_out;

/* Open VC8000D hardware decoder + VIDEO0 display plane (VOP0) and acquire the
 * core.display gui_hide lease so the picture is visible beneath the UI. 1280x720 is enlarged to the whole panel.
 * hide_gui: 0 no lease, or one of these. With _BACK the UI does not get the BACK button either, also while it shows.
 * Returns NULL on failure (e.g. non-goggles host or display unavailable). */
fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui);

/* Show DJI's UI over the picture (it draws the OSD), or hide it again as after opening. One thread only. */
void fpvos_video_show_ui(fpvos_video_out *v, int show);

/* Submit one Annex-B Access Unit (H.265/H.264 NAL units with 00 00 00 01). */
int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us);

/* Release GUI lease, display plane, and decoder resources. */
void fpvos_video_close(fpvos_video_out *v);

/* Query counters for status/telemetry reporting. `pushed`: ready to be shown, `skipped`: of those, never on the panel
 * because a newer one was ready before the next refresh. */
void fpvos_video_stats(const fpvos_video_out *v, uint32_t *decoded,
                       uint32_t *pushed, uint32_t *skipped, uint32_t *errors);

/* Locks the panel to a camera with `fps` pictures a second (fpvos_panel.h). It needs fpvos_video_captured() for the pictures.
 * The panel gets its own timing back in fpvos_video_close(), or from the guard process (panel_out.h). -1: not at that rate. */
int fpvos_video_follow(fpvos_video_out *v, unsigned fps);
/* Before it is submitted: the picture with this pts_us was captured then, by the air unit's clock */
void fpvos_video_captured(fpvos_video_out *v, uint64_t pts_us, uint64_t capture_us);
/* `fpvos_view panel-guard`: the panel's own timing again */
int fpvos_video_panel_reset(void);

/* One picture that reached the panel since the last call, oldest first: its pts_us, which must be CLOCK_MONOTONIC then,
 * the time from that until it was decoded (and enlarged), and from there until the display took it. Returns 0 if there is none. */
int fpvos_video_timing(fpvos_video_out *v, uint64_t *pts_us, uint32_t *decoder_us, uint32_t *panel_us);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_VIDEO_OUT_H */
