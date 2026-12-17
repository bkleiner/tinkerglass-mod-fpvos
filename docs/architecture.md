# Architecture & Bring-Up Roadmap

## Goal

Receive **fpvOS / Open8030** digital FPV air units (Caddx Ascent Lite/Lite+,
BETAFPV P1 Air, Artosyn AR8030-based VTXs) directly on the **DJI Goggles 3
(`zv902`)** by running the physical-layer baseband processing on the goggles'
**Sparrow2 (C5) CEVA-XC DSP** and decoding the resulting video/telemetry stream
on the goggles' Linux SoC (VC8000D hardware decoder + `core.display`).

No external VRX, no HDMI adapter, and no persistent modification to `/system`,
`/vendor`, or the Sparrow2 flash.

## System split

```text
┌───────────────────────────────────────────────────────────────────────────┐
│ Sparrow2 (C5) Modem SoC (volatile RAM load per session)                  │
│                                                                           │
│  4x 5 GHz RFIC + RXDFE ──► CEVA-XC DSP (PMEM/DMEM @ 0x73200000)          │
│                               │  sync / CFO / FFT / EQ / FCH / LDPC      │
│                               ▼                                           │
│                      SHARERAM ring (0x73280000)                           │
│                               │                                           │
│  L1C (M7: RF tuner / AGC) ◄──► AP / CP (M7: USB bulk transport)          │
└───────────────────────────────┬───────────────────────────────────────────┘
                                │ Internal USB bulk (2ca3:1020)
┌───────────────────────────────▼───────────────────────────────────────────┐
│ Goggles 3 Linux SoC (E3T, ARM64 bionic)                                   │
│                                                                           │
│  fpvos_view (service/)                                                    │
│   ├── S2 volatile loader (stop dji_sdrs_agent → LK stage → restore stock)│
│   ├── Open8030 MAC & link FSM (open8030_mac.c: 0x58 frames, AP/DEV ctrl) │
│   ├── Video pipeline (H.264/HEVC slices → VC8000D → VIDEO0 plane)        │
│   └── HUD / Betaflight MSP-DisplayPort overlay (core.display lease)      │
│                                                                           │
│  fpvos_preload.so (preload/ in dji_glasses)                               │
│   └── Home status row, config watcher, UI integration                     │
└───────────────────────────────────────────────────────────────────────────┘
```

## Two protocol halves

### 1. Sparrow2 (C5) execution substrate (`zv902` fw `01.00.1600`)

- **Volatile load path:** Stop `dji_sdrs_agent`, reset Sparrow2, stage stock
  firmware segments through the Sparrow2 bootloader (`LK`) with volatile RAM
  patches/appendages before releasing the cores, and restore unmodified stock O4
  firmware on every exit path (same safety invariant as tinkerglass `mods/analog`).
- **CEVA-XC DSP:** 128-bit VLIW fetch lines (reversed `u16` halfwords), 6
  execution units (LS0/LS1, Scalar ALU-A/B, PTR-ALU, PCU, VPU SIMD), booted by
  the `0x73340000` boot stub walking the record chain at `0x73200000` (`type=1`
  PMEM via PDMA, `type=2` DMEM/SHARERAM).
- **RXDFE & SHARERAM:** L1C controls the 5 GHz RFIC PLL/LPF/LNA/gain and feeds
  ping-pong complex `int16` I/Q buffers (`0x732a0000` / `0x732c0000`) to the
  DSP; the DSP publishes processed frames into a SHARERAM ring (`0x73280000..`)
  streamed out by the AP M7 over USB bulk.
- **RF tuning range:** The Sparrow2 5 GHz RFIC covers 5470–5969 MHz with
  calibrated tables, overlapping fpvOS channels 15–28 (5475–5955 MHz, including
  5740, 5770, 5805, 5839, 5878, 5914, 5955 MHz).

### 2. fpvOS / Open8030 wireless stack

From `gehee/Open8030` (`docs/wireless-protocol.md`) and `gehee/fpvOS`:

- **MAC envelope (`0x58`):** Header + 32-bit payload descriptors `(len<<12 | flags<<8 | port)`
  protected by CRC-16/XMODEM (`0x1021`, init `0`), followed by 4-byte-aligned
  outband control and concatenated payloads (MAC port 0 = internal `0x4a`
  commands, ports 1–4 = host sockets 0–3 carrying video and MSP/telemetry).
- **Control & login:** AP broadcasts full (32–200 B) or compact (6 B) outband
  control with lookup CRC-8; DEV responds with 16-byte uplink reports
  (CRC-16/XMODEM), transitions Idle → State 1 (slot 8) → State 2 (slot 0), and
  acknowledges sync via port-0 command 4.
- **PHY boundary (key engineering unknown to close in Milestone 1–2):**
  Open8030 documents the MAC, FCH fields, MCS indices, and 7-byte PHY control
  messages, but the AR8030 silicon implements the raw OFDM PHY in hardware
  (preamble sequences, subcarrier/pilot map, cyclic prefix, FCH coding, time
  interleaver `tintlv_num`/`tintlv_len`, and LDPC parity-check matrices).
  Milestone 1 uses S2 raw I/Q capture (`debug_iq_capture`) against a live fpvOS
  air unit on the bench to recover and verify the exact PHY parameters offline
  before writing the CEVA-XC DSP demodulator kernels.

## Milestones

### Milestone 0 — Mod scaffold & MAC codec *(done)*
- Schema 3 tinkerglass mod repo (`bkleiner/tinkerglass-mod-fpvos`) with CI.
- Clean-room `open8030_mac.{h,c}` codec + host unit tests passing against
  Open8030's published test vectors.
- `fpvos_preload.c` and `fpvos_view.c` building and packing via `./tg dev pack`.

### Milestone 1 — S2 DSP volatile hook & AR8030 I/Q capture
- Bring up a minimal volatile S2 DSP + M7 loader in `service/` (restoring stock
  O4 on exit/crash).
- Stream 10/20 MHz raw complex I/Q from an fpvOS air unit (5740 MHz, 5/10/20 MHz
  broadcast/slot modes) into a capture file on the host/SD card.
- Characterize AR8030 PHY framing offline (sample rate, FFT size, CP, sync
  preamble, pilots, FCH bits, LDPC codes, TDD slot timing).

### Milestone 2 — On-DSP RX PHY (receive-only / spectator mode)
- Build CEVA-XC DSP assembly/kernel pipeline in `dsp/`:
  packet detect + CFO estimation → FFT (reusing or matching S2 VPU radix
  butterflies) → pilot channel estimation & 2x/4x MRC equalization → FCH decode
  → LDPC decode → `0x58` MAC frames into SHARERAM ring.
- Receive live broadcast/spectator video from an fpvOS air unit with zero TX.

### Milestone 3 — Bidirectional DEV link (uplink TX + login + MCS)
- Implement 2.5 MHz UL burst synthesis (slot-0 DEV report + port-0 command-4
  sync ACK + PHY control command 3 MCS requests) on S2 TXDFE/DSP.
- Complete full DEV acquisition, login, button-binding, and link-loss recovery.

### Milestone 4 — Full Goggles 3 experience
- Feed H.264/HEVC slices into Goggles 3 VC8000D hardware decoder → `VIDEO0`.
- Render Betaflight MSP-DisplayPort OSD and fpvOS link HUD via `core.display`.
- Add Select Aircraft row, quick bar, recording support, and optional web panel.
