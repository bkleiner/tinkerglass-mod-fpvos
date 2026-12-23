# Sparrow2 (C5) DSP & M7 Staging (`dsp/`)

Clean-room source and build artifacts for code that executes volatilely on the
DJI Goggles 3 (`zv902`, fw `01.00.1600`) Sparrow2 (C5) modem SoC:

1. **CEVA-XC DSP payload (`dsp/ceva/`):**
   - Loaded volatilely into free DSP PMEM (`0x0002c000`) by walking and
     patching the plaintext `0x73200000` record chain immediately after
     `modem-sparrow-dsp` and before `modem-sparrow-l1c` boots the DSP.
   - **Verified on live Goggles 3 silicon (`fpvos_dsp_phy.s` -> `assets/fpvos_dsp_probe.bin`, 8,944 B, v2.1):**
     - Assembled with the AGPL-3.0
       [E420Z CEVA-X DSP SDK](https://github.com/E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm)
       (`cevasm.py --layout line --base 0x2c000`).
     - Patches L1OS Task 0 entry (`0x733f0d9c`: stock `0x00003e92` -> `0x0002c000`),
       stamps `'FPV1'` v2.1 mailbox at `0x733f8000`, passes the 512-bit VPU+DDMA
       boot self-test (`16 x 0x55aa1234` at `0x733f8040`), and runs a persistent
       SHARERAM job loop (`heartbeat` ticking at `0x733f8030`) with local DMEM
       scratch buffers in the quiet `0x64000..0x6703f` window.
     - Wraps each `~18 µs` job in an `SQ.dint` / `SQ.eint` critical section
       (restoring VPU/CPM control regs on entry) so stock L1C RFIC-tune IRQs
       continue uninterrupted while idle in `poll_loop` and cannot clobber
       in-flight DDMA/VPU state, with deterministic `SQ.bkrep` + `cpm 0x24`
       bit-29 DDMA waits.
     - Executes on-demand batched **`VA.vmpyxp{8op,conj}`** (`OP 1` `>>11`, `OP 2`
       Q15 NCO mixer `>>15`, `OP 3` vectorized dot/CP accumulator, `OP 4`
       `VB.vadd16` complex lane add, `OP 0xFF` clean exit back to stock Task 0)
       with single-DMA optimization when `src_b == src_a` and quiet work slots at
       `0x733a4000..0x733a6fff`: **all 8/8 checks verified bit-exact (3/3 runs)
       on live Goggles 3 silicon** (`16/16` CMPY, `64/64` NCO_Q15, `16/16`
       DOT_ACC, `64/64` ADD16, **`1024/1024` 4 KiB two-source NCO_Q15**,
       `1024/1024` live RF IQ_ENER, `16/16` live RF IQ_DOT) and cycle-accurately
       simulated with 0 hazards via `test/ceva_sim_test.py`.
2. **Our own DSP image (`dsp/ceva/build_fpvos_dsp.py` -> `assets/fpvos_dsp_boot.bin`, `assets/fpvos_dsp.bin`):**
   - Replaces the stock DSP firmware at run time while the stock L1C runs on; built with the MIT toolchain in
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
     `ldpc_kernel.py`; run either to check it against the C code). Two code words at once, 14,000 packets a pass at
     rate 1/2, 14,400 at rate 2/3 and 15,600 at rate 3/4, on the goggles 21.6 us at rate 1/2 and 23.2 at 3/4; checking two words takes 1 us. A clean MCS 6 half burst
     (8 words) takes ~44,000 packets, ~70 us. At most 20 passes a job (24 at MCS 10), so that a bad signal cannot hold up the ring;
     a pair gets 6 of them, at the base rates 12. Four pairs at rate 3/4 (MCS 8) with all 20 come to ~320,000 packets, ~50 us more
     than at MCS 6; six at rate 2/3 (MCS 10) with all 24 to ~435,000. The longest whole job seen live is 874 us, the bridge gives up at 1,100.
   - Memory is tight at MCS 10: its last two planes of soft values lie where the other rates' tables go, and it fetches one pair's
     table at a time. So they are made only after the look for a base rate, which needs that place for tables too.
   - The tables are written by the host at start, to SHARERAM: 12 pairs' at `dsp_maps_base` behind the image, the others at `dsp_maps2_base`. They are never in the image.
3. **Cortex-M7 AP bridge (`dsp/m7/ap_bridge.c`):**
   - Built via tinkerglass's `build.images` target (`fpvos_ap_hook.bin`, ~22 KB of
     24 KB in free AP ITCM `0x00051000`, `.bss` in former LK SRAM `0x61180000`).
   - Follows the bursts from the DSP's numbers, renews its table of turns and times the replies (`include/fpvos_track.h`).
   - Runs the replies (`include/fpvos_reply_loop.h`).
   - Maps SHARERAM `0x73000000..0x733fffff` RW Non-Cacheable via MPU Region 12,
     calls stock `omc_init`, and serves the `FPVS` v2.1 protocol over unused USB
     bulk interface 10 (`usb0bulk10`):
     - `CMD_PING`, `CMD_READ_SHM`, `CMD_WRITE_SHM`, `CMD_WRITE_MBOX`, `CMD_TIMERS`, `CMD_RF_PROBE`
     - `CMD_TUNE_5G` & `CMD_RX_STATS`: verified live tuning to fpvOS CH 15
       (`5839 MHz`, `cur_nf=0x0a5d`, `bw=4` = 10 MHz / 15.36 MS/s, search held,
       all 4 antennas active)
     - `CMD_CAPTURE_IQ` & `CMD_CAPTURE_TIMED`: verified live `IQ_DUMP` (`0x50020000`)
       capture with lock-free bracketed `624.00 MHz` `DWT_CYCCNT` + native `122.88 MHz`
       `bb28` (`0x52000028`) timestamps (live CH 15 VTX rhythm lock: `T_cycle = 5,633.957 µs`,
       `RMS = 0.045 µs` on `DWT_CYCCNT` / `0.057 µs` on native `bb28`)
     - `CMD_DSP_JOB`: submits synchronous `VA.vmpyxp{8op,conj}` / NCO / dot /
       live-IQ jobs to the persistent CEVA-XC worker
     - `CMD_TX_INFO`, `CMD_TX_STAGE`, `CMD_TX_ARM`: volatile TX staging into
       quiet SHARERAM `0x733a8000` (`<= 30,720` samples = `2.000 ms` hard cap),
       Band 4 minimum-power TX gain clamp (`0x80..0x82`), AP watchdog (`<= 500 ms`),
       and `DRYRUN` timed trigger (8/8 live on-time, `RMS = 0.044 µs`; live RF gate
       locked until TXDFE/RFC slot bring-up)
     - `CMD_L1C_STAT`, `CMD_STREAM_FIQ`, & `CMD_RFC_SPLICE`: drains the 4-slot `FIQ1`
       continuous IQ ring via 8-word AXI burst copy + 4-descriptor 32 KiB async USB3 DMA
       (`IOCTL_USB_BULK_IN_Z = 0x1061000d`, bounce pool `0x732c0000..0x732dffff`,
       descriptors `0x73072400`) and queues subframe-targeted RFC descriptor splices.
4. **Cortex-M7 L1C 3-vector 1 kHz bridge (`dsp/m7/l1c_bridge.c`):**
   - Built via tinkerglass's `build.images` target (`fpvos_l1c_hook.bin`, 2,330 B
     linked at `0x73069000` inside L1C MPU Region 8 RWX, zero `.data`/`.bss`,
     control/telemetry at `0x733f8100`, RFC splice mailbox at `0x733f8200`).
   - Three volatile Thumb-2 entry vectors (`0x73069000` IPC `0xC44B`, `0x73069004`
     RFC timed-sequencer via BLLK ITCM veneer `0x7104d000`, `0x73069008` RXDFE
     config commit via BLLK ITCM veneer `0x7104d010`), each verifying exact stock
     bytes before patching and chaining untouched to stock L1C routines.
   - When armed (`FIQ1`), invalidates Cortex-M7 D-cache (`SCB->DCIMVAC`) and copies
     `61,440 B` (`15,360` complex `int16` = `1.000 ms @ 15.36 MS/s`) into the
     4-slot × 64 KiB seqlock ring (`0x73280000..0x732bffff`, strictly below stock
     `0x732f7300`) stamped with live `122.88 MHz` `0x52000028` ticks.
   - **Verified live on Goggles 3 silicon:**
     - `2,000/2,000` consecutive `1.000 ms` `FIQ1` frames (`125.00 MiB` in `2,002.5 ms`
       = **`65.5 MB/s`** sustained async USB3 DMA, **`0` drops**, `bad=0`, `ap_tx = 2000/0`).
     - Live CH 15 VTX `300 ms` capture locked **8/8 bursts** (`pcoh = 0.920..0.984`,
       `T_cycle = 5,633.708 µs`, `RMS = 0.241 µs` on native `bb28`).
     - 1 kHz RFC timed-sequencer splice verified live on exact target subframe
       (`want_sf=83 -> got_sf=83`, `want_sf=92 -> got_sf=92`, zero RX continuity loss).

## Rules

- No DJI firmware files, decrypted stock binaries, or decompiled vendor code may
  be placed in this directory.
- Every hook must verify expected stock words/signatures at load time before
  patching in volatile RAM, and bail out cleanly if firmware does not match
  `zv902` `01.00.1600`.
