# Sparrow2 (C5) DSP & M7 Staging (`dsp/`)

Clean-room source and build artifacts for code that executes volatilely on the
DJI Goggles 3 (`zv902`, fw `01.00.1600`) Sparrow2 (C5) modem SoC:

1. **Our own DSP image (`dsp/ceva/build_fpvos_dsp.py` -> `assets/fpvos_dsp_boot.bin`, `assets/fpvos_dsp.bin`):**
   - Replaces the stock DSP firmware at run time; built with the MIT toolchain in
     `dsp/ceva/sdk/`. The build simulates every job with the timing checks on; `--check` compares with `assets/`.
   - Mailbox in DMEM `0x100`: magic, op, a0..a4, jobs done. Job 1 brings one block of the IQ dump ring to the USB buffers.
     Job 2 also resamples it to 5.6 MS/s (41,982 packets without the DMA; the radio delivers 11.2 MS/s once this image runs, so it is a plain 2:1 filter); `ar8030_slot_ddc_run()` is the same in C.
     Job 5 is for two antennas (`include/fpvos_combine.h`, the same in C, bit for bit; 27,180 packets without the DMA): it
     fetches both and measures for each quarter of the block how loud they are and how they go together. The bridge makes the
     weights, and jobs 2..4 then take the weighted sum in place of the one antenna, in about the same time.
     Job 4 looks for the air unit while there is no link (114,216 packets): loudness per 40 us and
     the symbols' cyclic prefix, 64 words a block. The bridge decides from them (`include/fpvos_search.h`) and has the burst
     tracker try it; only a burst whose data comes out right counts. `ar8030_slot_seek()` is the same in C.
     Job 3 goes on to the 512-point FFTs of the symbols whose windows end in the block (63,000..91,600 packets, up to 250 us;
     `ar8030_slot_bins()` in C). Its error is -58 dB. The SDK's own 512-point scaling wraps on noise at full scale, so one
     halving is moved to the front.
     With an order that says so it goes on to soft values (`ar8030_slot_soft()` in C, bit for bit; up to 126,500 packets with
     the second of two symbols 0, 143,300 when it has to go back to the first): channel from the header symbols, equalising,
     the pilots' phase. They stay in its memory; out go 256 bytes of numbers for the bridge and the corrected bits. The build's
     check sends a weak and a clipping burst through it, one with neither symbol 0, and each rate.
   - Job 6 makes one symbol of a reply (`include/fpvos_reply_layout.h`): 7,526 packets.
   - With the tables' address it finds the rate (from the header's marks, the base rates from the tones themselves) and goes on
     to corrected bits when a half burst is complete (`dsp/ceva/words_kernel.py`, decoder in
     `ldpc_kernel.py`; run either to check it against the C code). Two code words at once, 10,400 packets a pass at
     rate 1/2, 14,400 at rate 2/3 and 15,600 at rate 3/4, on the goggles 21.6 us at rate 1/2 and 23.2 at 3/4; checking two words takes 1 us. A clean MCS 6 half burst
     (8 words) takes ~44,000 packets, ~70 us. At most 20 passes a job (24 at MCS 10), so that a bad signal cannot hold up the ring;
     a pair gets 6 of them, at the base rates 12. Four pairs at rate 3/4 (MCS 8) with all 20 come to ~320,000 packets, ~50 us more
     than at MCS 6; six at rate 2/3 (MCS 10) with all 24 to ~435,000. The longest whole job seen live is 874 us, the bridge gives up at 1,100.
   - Memory is tight at MCS 10: its last two planes of soft values lie where the other rates' tables go, and it fetches one pair's
     table at a time. So they are made only after the look for a base rate, which needs that place for tables too.
   - The tables are written by the host at start, to SHARERAM: 12 pairs' at `dsp_maps_base` behind the image, the others at `dsp_maps2_base`. They are never in the image.
   - **Its other part, the program for links of 10, 20 and 40 MHz** (`dsp/ceva/build_fpvos_burst.py` -> `assets/fpvos_burst_boot.bin`, `fpvos_burst1.bin` (5 MHz,
     for the bench), `fpvos_burst2.bin` (10 MHz), `fpvos_burst4.bin` (20 and 40)). It is built against the first part: run
     `build_fpvos_dsp.py` first. Job 9 goes from one program to the other. Jobs: 1 measures 1,408 samples of two antennas,
     2 takes up to four symbols out of the ring, 3 corrects two pairs of code words, 6 is the reply's symbol as above. At 20 and 40 MHz a data
     symbol takes ~22,150 packets, ~5,100 of them for the channel that follows the pilots (27,200 before its rows went through the
     units one vector behind the other; times on the goggles are not measured yet), at 10 MHz ~9,100. The header's last symbol
     takes 42,600 (62,700), 95,300 when it needs three tries (145,800). A pass over a pair is ~10,400 packets at rate 1/2; beside
     its passes a pair costs about 1,000 packets less than before. The build runs six cases against `ar8030_burst.c` in the simulator, bit for bit after the transform.
2. **Cortex-M7 AP firmware, "the bridge" (`dsp/m7/ap_fpvos.c`):**
   - Built via tinkerglass's `build.images` target (`fpvos_ap.bin`, at most 160 KiB, AP ITCM `0x00000400`). Runs in place of
     DJI's ap.img; there is no cp.img.
   - USB 3.0 of its own (`s2/s2_dwc3.h`, 1209:5332, EP 0x01 / 0x81), which serves the `FPVS` protocol:
     - `CMD_READ_SHM`, `CMD_WRITE_SHM`, `CMD_DSP_CTL`: stages our DSP image and LDPC tables in SHARERAM and starts the DSP
     - `CMD_TUNE_5G`: has the L1C tune
     - `CMD_TX_INFO`, `CMD_TX_STAGE`, `CMD_TX_STAGE_AT`, `CMD_SCHED_CTL`: replies in SHARERAM (at most 25,600 samples, gains
       within the safe bounds) and the schedule, one a cycle
     - `CMD_STREAM_DUPLEX`: what the DSP makes of the IQ dump ring, and orders the other way. `CMD_L1C_STAT`, `CMD_STREAM_FIQ`
       and `CMD_RFC_SPLICE` are for `tx-cal`
   - Follows the bursts from the DSP's numbers, renews its table of turns and times the replies (`include/fpvos_track.h`).
   - Runs the replies and chooses the rate and the width they ask for (`include/fpvos_reply_loop.h`, `fpvos_rate.h`, `fpvos_width.h`), reads each packet's number on a
     wide link to know what to ask for again and when to ask for a keyframe (`fpvos_lost.h`), sets the gains (`fpvos_rx_gain.h`),
     follows wide links (`fpvos_wide.h`).
3. **Cortex-M7 L1C firmware (`dsp/m7/l1c_fpvos.c`, `dsp/m7/l1c/`):**
   - `fpvos_l1c_standalone.bin`, at most 64 KiB, L1C ITCM `0x71000000`. Runs in place of DJI's l1c.img.
   - Tuning, gains and rates of the RFIC (`rfic.c`), the receiver and the IQ dump ring (`rxdfe.c`), the replies at their time
     (`txdfe.c`). It takes orders from the AP through a mailbox (`include/fpvos_l1c_lite.h`).

## Rules

- No DJI firmware files, decrypted stock binaries, or decompiled vendor code may
  be placed in this directory.
- The loader reads back what it put into volatile RAM before it starts it, and
  bails out cleanly to DJI's firmware if that or the L1C's sign of life is not right.
