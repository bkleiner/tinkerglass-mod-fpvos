# Sparrow2 (C5) DSP & M7 Staging (`dsp/`)

This directory will hold the clean-room source and build tooling for code that
executes on the DJI Goggles 3 Sparrow2 (C5) modem SoC:

1. **CEVA-XC DSP payload (`dsp/ceva/`):**
   - Loaded volatilely into DSP PMEM/DMEM via the `0x73200000` record chain
     (booted by the `0x73340000` stub).
   - Milestone 1: minimal RXDFE ping-pong passthrough / ring-buffer capture stub
     to verify live CEVA-XC code execution and collect raw AR8030 I/Q bursts.
   - Milestone 2+: OFDM sync, FFT, pilot channel estimation, multi-antenna MRC
     equalization, FCH decode, and LDPC/deinterleaver pipeline emitting `0x58`
     MAC packets into SHARERAM (`0x73280000`).
2. **Cortex-M7 bridge hooks (`dsp/m7/`):**
   - Built via tinkerglass's `build.images` target (ARM Thumb-2 raw binaries)
     for AP/CP USB bulk streaming and L1C RFIC channel/bandwidth/gain control.

## Rules

- No DJI firmware files, decrypted stock binaries, or decompiled vendor code may
  be placed in this directory.
- Every hook must verify expected stock words/signatures at load time before
  patching in volatile RAM, and bail out cleanly if firmware does not match
  `zv902` `01.00.1600`.
