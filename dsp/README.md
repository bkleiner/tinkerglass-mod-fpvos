# Sparrow2 (C5) DSP & M7 Staging (`dsp/`)

Clean-room source and build artifacts for code that executes volatilely on the
DJI Goggles 3 (`zv902`, fw `01.00.1600`) Sparrow2 (C5) modem SoC:

1. **CEVA-XC DSP payload (`dsp/ceva/`):**
   - Loaded volatilely into free DSP PMEM (`0x0002c000`) by walking and
     patching the plaintext `0x73200000` record chain immediately after
     `modem-sparrow-dsp` and before `modem-sparrow-l1c` boots the DSP.
   - **Verified on live Goggles 3 silicon (`fpvos_dsp_probe.s` -> `assets/fpvos_dsp_probe.bin`):**
     - Patches L1OS Task 0 entry (`0x733f0d9c`: stock `0x00003e92` -> `0x0002c000`)
       and appends a 512 B `type=1` PMEM record at `0x0002c000`.
     - Executes scalar CEVA-XC code (`modg = 0x1b`, `vux = 1`), stamps `'FPV1'`
       mailbox at free upper SHARERAM `0x733f8000..0x733f800c`, broadcasts
       `0x55aa1234` across both 256-bit vector units (`VB.vmova` + `VB.vfill` ->
       `vi4` -> `LS0.vstdw{8dw}` to local DMEM `0x7c000`), flushes 64 B to
       SHARERAM `0x733f8040` via CPM Data DMA (`CPM 0x20/0x1c/0x24`, `0x5c000040`),
       and tail-branches cleanly back to stock Task 0 (`0x00003e92`).
     - Verified encoding & disassembly against the community
       [E420Z CEVA-X DSP SDK](https://github.com/E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm)
       (`cevasm.py` / `cevadis.py`, AGPL-3.0).
   - **Next DSP milestones:**
     - RXDFE 15.36 MS/s I/Q capture & polyphase `35/96` / `35/48` resampling on
       the CEVA-XC dual vector units (`VA.vmpyxp{8op,conj}` = 16 complex MACs/cycle).
     - Full AR8030 OFDM sync, 512/1024-pt FFT, 4-antenna MRC equalization, and
       WiMAX QC-LDPC pipeline emitting `0x58` MAC packets into SHARERAM.
2. **Cortex-M7 AP bridge (`dsp/m7/`):**
   - Built via tinkerglass's `build.images` target (`fpvos_ap_hook.bin`, 1,236 B
     in free AP ITCM `0x00051000`, `.bss` in former LK SRAM `0x61180000`).
   - Maps SHARERAM `0x73000000..0x733fffff` RW Non-Cacheable via MPU Region 12,
     calls stock `omc_init`, and serves the `FPVS` command protocol over unused
     USB bulk interface 10 (`usb0bulk10`).

## Rules

- No DJI firmware files, decrypted stock binaries, or decompiled vendor code may
  be placed in this directory.
- Every hook must verify expected stock words/signatures at load time before
  patching in volatile RAM, and bail out cleanly if firmware does not match
  `zv902` `01.00.1600`.
