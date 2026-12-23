/*
 * fpvos_reply.h — makes the uplink burst (5 MHz mode, connected rate) from its contents.
 *
 * Nothing of a recorded reply is used. The preamble is the same for every air unit; the training symbol follows from the
 * air unit's address, header and data from the packet. Air format: docs/architecture.md.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_REPLY_H
#define FPVOS_REPLY_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_dsp_rx.h"
#include "fpvos_reply_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_REPLY_SYMBOLS      14u    /* 2 header, 12 data */
#define FPVOS_REPLY_TONES        216u   /* 24 of them pilots */
#define FPVOS_REPLY_HEADER_BITS  384u
#define FPVOS_REPLY_DATA_BITS    2304u
#define FPVOS_REPLY_PACKET_MAX   137u   /* 144 bytes less 5 in front and the CRC */
#define FPVOS_REPLY_SHORT_TONES  57     /* the preamble's: every fourth, -112..112 */
#define FPVOS_REPLY_OUT_SAMPLES  9216u  /* at FPVOS_REPLY_TX_HZ; the burst starts 5 us in */
#define FPVOS_REPLY_LEAD_US      5.0
#define FPVOS_REPLY_TX_HZ        5.6e6  /* the air interface's rate; the transmitter resamples it */

typedef struct {
    uint16_t  header_at[FPVOS_REPLY_HEADER_BITS];    /* code bit -> place among the non-pilot tones of the header symbols */
    uint8_t   header_parity[FPVOS_REPLY_HEADER_BITS - 96u]; /* turned over on top of the code */
    uint16_t  data_at[FPVOS_REPLY_DATA_BITS];        /* the same for the data: the order of downlink MCS -1 */
    ar8030_cf short_tones[FPVOS_REPLY_SHORT_TONES];
} fpvos_reply_tab;

/* Reads uplink.tab. Returns 0, or -1 with the file's name in *bad. */
int fpvos_reply_load(fpvos_reply_tab *tab, const char *assets_dir, const char **bad);

/* The identity in the training symbol (and in the downlink's symbol 0 once linked; 0 there while idle). */
uint8_t fpvos_reply_identity(const uint8_t air_address[4]);
/* Bit `at` of the sequence both are made of. Downlink symbol 0: its tones, inverted; uplink: from 216 on. */
void fpvos_reply_gold(uint8_t identity, uint32_t at, uint8_t *bits, size_t n);

/* The header's 52-bit control message, checksum included. */
void fpvos_reply_ctl_none(uint8_t msg[7]);
/* `ask`: request MCS `mcs` from the air unit; else what stays there after it is given. */
void fpvos_reply_ctl_rate(uint8_t msg[7], int mcs, int ask);

/* Code bits as sent, 1 = turned over. `seq` is the packet's number, also in `packet` (open8030_encode_dev_packet).
 * Returns 0, or -1 if the packet is too long. */
int fpvos_reply_bits(const fpvos_reply_tab *tab, uint8_t seq, const uint8_t ctl[7], const uint8_t *packet, size_t len,
                     uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES]);

/* The burst with its centre `carrier_hz` from the radio's. Returns the samples written (0: no room). Keeps no state but a
 * filter table made on first use, so the first call must not race with another. */
size_t fpvos_reply_wave(const fpvos_reply_tab *tab, uint8_t identity,
                        const uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES],
                        double carrier_hz, float rms, ar8030_ci16 *out, size_t cap);

/* The same for the DSP: the carrier's turns (once), and a reply's message. It makes the 14 symbols of them, the rest of the
 * burst is what fpvos_reply_wave() has put in the slot. */
void fpvos_reply_turns(double carrier_hz, uint32_t turns[FPVOS_SLOT_SYM_SAMPLES]);
void fpvos_reply_message(const uint8_t bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES], double carrier_hz, float rms,
                         uint32_t msg[FPVOS_SLOT_MSG_WORDS * FPVOS_SLOT_SYMBOLS]);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_REPLY_H */
