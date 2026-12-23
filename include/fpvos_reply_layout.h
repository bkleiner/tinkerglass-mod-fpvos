/*
 * fpvos_reply_layout.h — a reply's transmit slot, for the host, the AP bridge and the DSP (dsp/ceva/build_fpvos_dsp.py).
 *
 * The preamble and the training symbol are the same in every reply. The host writes them once for each slot, with the
 * carrier's turns behind the samples. After that it sends a message for each reply, and the DSP makes the symbols of it.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_REPLY_LAYOUT_H
#define FPVOS_REPLY_LAYOUT_H

#define FPVOS_SLOT_SYMBOLS      14u
#define FPVOS_SLOT_SAMPLES      9216u                   /* complex int16 at 5.6 MS/s */
#define FPVOS_SLOT_SYM_SAMPLES  544u
#define FPVOS_SLOT_SYM_AT       (4u * (28u + 512u + 1024u)) /* bytes: the first symbol, behind lead-in, preamble and training */
#define FPVOS_SLOT_SYM_BYTES    (4u * FPVOS_SLOT_SYM_SAMPLES)
#define FPVOS_SLOT_TURNS_AT     (4u * FPVOS_SLOT_SAMPLES) /* the carrier over one symbol: conjugate, Q15 */
#define FPVOS_SLOT_MSG_AT       (FPVOS_SLOT_TURNS_AT + FPVOS_SLOT_SYM_BYTES)
/* For each symbol: a tone's value (32 times its size in the samples, with the carrier's turn at the symbol's start), what makes
 * it the opposite when added to the word, and 8 words of 27 tones, the first at bit 31, 1 = opposite. The order is that of the
 * transform's input: carriers -1..-108, then 108..1. */
#define FPVOS_SLOT_MSG_WORDS    12u
#define FPVOS_SLOT_MSG_BYTES    (4u * FPVOS_SLOT_MSG_WORDS * FPVOS_SLOT_SYMBOLS)

#endif /* FPVOS_REPLY_LAYOUT_H */
