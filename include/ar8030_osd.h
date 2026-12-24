/*
 * ar8030_osd.h — fpvOS FE A5 telemetry/OSD parser and CRC-32C air command builder.
 *
 * Telemetry (air -> ground, FE A5 envelope):
 *   - Type 2: Betaflight MSP v2 stream (cmd 182, 0x35 full-screen 53x20 DisplayPort)
 *   - Type 4: Air unit version, and its standby setting
 *   - Type 5: Air unit periodic report (SoC temp, TX power setting, TSSI dBm, standby)
 *
 * Commands (ground -> air, FE A5 + CRC-32C envelope):
 *   - 0x08 video mode, 0x20 keyframe, 0x22 TX power, 0x23 standby, 0x24 width (4=10MHz, 5=20MHz),
 *     0x25 rate strategy, 0x28 start video
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/osd.h & native/fpvos/reply_make.h
 * (GPL-2.0-or-later) and gehee/kestrel-gnd.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_OSD_H
#define FPVOS_AR8030_OSD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AR8030_OSD_COLS      53
#define AR8030_OSD_ROWS      20
#define AR8030_NO_TEMP       (-1000)
#define AR8030_MSP_MAX_SIZE  8192u

/* Ground -> air FE A5 command IDs */
#define AR8030_CMD_VIDEO_MODE 0x08u /* payload: channel (0: live view), u16 LE width, height, u8 pictures a second. It is kept there */
#define AR8030_CMD_KEYFRAME  0x20u
#define AR8030_CMD_POWER     0x22u /* payload: u16 LE mW, one of its levels. It is kept there */
#define AR8030_CMD_STANDBY   0x23u /* payload: 1 = low power while disarmed, 0 = not. It is kept there */
#define AR8030_CMD_WIDTH     0x24u /* payload: 4 = 10 MHz, 5 = 20 MHz */
#define AR8030_CMD_STRATEGY  0x25u
#define AR8030_CMD_START_VID 0x28u

typedef struct {
    uint8_t  cell[AR8030_OSD_ROWS][AR8030_OSD_COLS];
    uint8_t  attr[AR8030_OSD_ROWS][AR8030_OSD_COLS]; /* DisplayPort attribute; the low 2 bits are the font page */
    uint64_t count;
} ar8030_osd_screen;

typedef struct {
    int      temp_c;    /* AR8030_NO_TEMP if invalid */
    uint16_t power;     /* configured power setting */
    float    dbm;       /* smoothed TSSI dBm, 0 if unreported */
    int8_t   low_power; /* 1 = standby/low-power, 0 = normal, -1 = unknown */
    int8_t   low_setting; /* 1: its setting is low power while disarmed, 0: not, -1 = unknown (type 4, every 2 s) */
    int8_t   encoder;   /* 1: its video encoder runs, -1 = unknown */
    int8_t   paused;    /* 1: it holds the video back until told to start, -1 = unknown */
    uint8_t  no_picture; /* counts reads of the encoder that brought nothing */
    uint8_t  not_sent;   /* counts packets its radio did not take, 0..15 */
    uint64_t count;
} ar8030_air_report;

typedef struct {
    ar8030_osd_screen screen;
    ar8030_air_report air;
    uint8_t           msp_buf[9 + AR8030_MSP_MAX_SIZE];
    size_t            msp_len;
} ar8030_osd_parser;

void     ar8030_osd_init(ar8030_osd_parser *p);
/* Returns 1 if one or more complete 53x20 OSD screens were decoded. */
int      ar8030_osd_push(ar8030_osd_parser *p, const uint8_t *data, size_t len);

/* Castagnoli CRC-32C (poly 0x82F63B78, init 0, no final XOR — matches air_message). */
uint32_t ar8030_crc32c_raw(const uint8_t *data, size_t len);

/* Build FE A5 ground->air command frame into `out`. Returns length or negative on error. */
int      ar8030_build_air_cmd(uint8_t seq, uint8_t command,
                              const uint8_t *payload, size_t payload_len,
                              uint8_t *out, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR8030_OSD_H */
