# Architecture & Bring-Up Roadmap

## Goal

Receive **fpvOS / Open8030** digital FPV air units (Caddx Ascent Lite/Lite+,
BETAFPV P1 Air, Artosyn AR8030-based VTXs) directly on the **DJI Goggles 3
(`zv902`)** by running the physical-layer baseband processing on the goggles'
**Sparrow2 (C5) CEVA-XC DSP** and decoding the resulting video/OSD stream on
the goggles' Linux SoC (VC8000D hardware decoder + `core.display`).

No external VRX, no USB Wi-Fi dongle, no HDMI adapter, and no persistent
modification to `/system`, `/vendor`, or Sparrow2 flash.

## System split

```text
┌─────────────────────────────────────────────────────────────────────────────┐
│ Sparrow2 (C5) Modem SoC (volatile RAM load per session)                     │
│                                                                             │
│  4x 5 GHz RFIC + RXDFE (15.36 MS/s)                                         │
│     │                                                                       │
│     ▼                                                                       │
│  CEVA-XC DSP (PMEM/DMEM @ 0x73200000, 512-bit VPU)                          │
│   ├── Burst power detector (5.6339 ms TDD rhythm)                           │
│   ├── Polyphase resampler: 15.36 → 5.6 MS/s (35/96) or 11.2 MS/s (35/48)    │
│   ├── CP autocorrelation (symbol timing + fractional CFO)                   │
│   ├── 512-pt / 1024-pt FFT × 27 symbols × 2..4 antennas                     │
│   ├── Header channel est. + multi-antenna MRC eq + pilot phase/tilt track   │
│   ├── IEEE 802.16e QC-LDPC (n=2304, z=96, rate 1/2) on 512-bit VPU          │
│   └── Uplink TX: 512-pt IFFT (14 × 216 tones) + CP + 96/35 upsample         │
│       triggered directly via TXDFE at T_rx + 3298 µs (no 802.11n spoofing)  │
│     │                                                                       │
│     ▼                                                                       │
│  SHARERAM ring (0x73280000) ──► AP/CP M7 USB bulk (< 1 MB/s decoded blocks) │
└─────────────────────────────────┬───────────────────────────────────────────┘
                                  │ Internal USB bulk (2ca3:1020)
┌─────────────────────────────────▼───────────────────────────────────────────┐
│ Goggles 3 Linux SoC (E3T, ARM64 bionic)                                     │
│                                                                             │
│  fpvos_view (service/)                                                      │
│   ├── S2 volatile loader (stop dji_sdrs_agent → LK stage → restore stock)   │
│   ├── Open8030 MAC & link FSM (open8030_mac.c)                              │
│   ├── H.265 0x80 record validator & AU framer (ar8030_stream.c) → VC8000D   │
│   ├── FE A5 MSP-DisplayPort 53×20 OSD & AirReport (ar8030_osd.c) → overlay  │
│   └── FE A5 CRC-32C air command builder (power/standby/width/keyframe)      │
│                                                                             │
│  fpvos_preload.so (preload/ in dji_glasses)                                 │
│   └── Home status row, config watcher, UI integration                       │
└─────────────────────────────────────────────────────────────────────────────┘
```

## Verified AR8030 / fpvOS Physical & Link Layer

Confirmed from [apoorv1in/fpvDROID](https://github.com/apoorv1in/fpvDROID),
[gehee/Open8030](https://github.com/gehee/Open8030), and
[gehee/fpvOS](https://github.com/gehee/fpvOS):

### Downlink OFDM geometry

| Parameter | 5 MHz link | 10 MHz link |
|---|---:|---:|
| Base sample rate | `5.6 MS/s` | `11.2 MS/s` |
| Resample ratio from S2 `15.36 MS/s` | `35 / 96` | `35 / 48` |
| Subcarrier spacing | `10,937.5 Hz` (`5.6 MHz / 512`) | `10,937.5 Hz` (`11.2 MHz / 1024`) |
| FFT / Cyclic Prefix / Symbol | `512 / 32 / 544` | `1024 / 64 / 1088` |
| Used tones | `432` (`-216..+216`, no DC) | `866` (`-433..+432`) |
| Symbols per burst | `27` (`0` ref, `1..2` BPSK hdr, `3..26` = 2×12 data) | `27` |
| TDD burst cycle | `5,633.9 µs` (`~177.5 bursts/s`) | `5,633.9 µs` |
| Modulation / payload per block | MCS 0: 260 B; MCS 3 (QPSK): 548 B; MCS 5 (QPSK): 836 B; MCS 6 (16-QAM): 1,116 B | MCS 6 (16-QAM): 2,252 B |

### Error correction (FEC)

- **IEEE 802.16e (WiMAX) QC-LDPC**, rate 1/2: `n = 2304`, `z = 96`, `12 × 24`
  base matrix (`kDegree <= 7`, `1152` parity checks).
- Codewords per 12-symbol block: `4` (5 MHz MCS 3), `8` (5 MHz MCS 6), `16`
  (10 MHz MCS 6).
- **CEVA-XC VPU fit:** `z = 96` maps directly onto three 512-bit SIMD vectors
  of `int16_t` (`3 × 32 = 96` lanes), making layered normalized min-sum
  (`service/ar8030_ldpc.c` as golden reference) an exact vector fit.

### Uplink (ground → air) geometry & Sparrow2 advantage

- **Timing:** Sent **`3,298 µs`** after the air burst start within the
  `5,633.9 µs` TDD cycle.
- **OFDM shape:** `5.6 MS/s`, `NFFT = 512`, `CP = 32` (`L = 544`), 2 preamble/
  header symbols + 14 data symbols × 216 tones = `3,024` bits (`800` message
  bits + linear GF(2) parity/control bits).
- **Sparrow2 vs Wi-Fi SDR:** `fpvDROID` has to run conjugate-gradient least
  squares + Viterbi encoding to hide this burst inside an 802.11n packet for an
  RTL8812BU card. On Sparrow2, the CEVA-XC DSP + TXDFE already synthesize
  arbitrary OFDM baseband bursts directly (as stock `0xC453` does for DroneID),
  so uplink generation is just `512`-pt IFFT + CP + `96/35` upsample locked to
  the RX burst timestamp.

### Higher layers

- **Open8030 MAC (`service/open8030_mac.c`):** `0x58` envelope + CRC-16/XMODEM,
  AP full/compact outband control (`ar_mac_crc8_step`), 16-byte DEV uplink
  report, port-0 `0x4a` internal commands, 7-byte PHY control messages.
- **Video (`service/ar8030_stream.c`):** H.265 Annex-B slices wrapped in `0x80`
  42-byte records (header byte-sum, `06 02` XOR32 payload check, `ee 29 55 9f`
  trailer) → fed into Goggles 3 VC8000D hardware H.265 decoder → `VIDEO0`.
- **OSD & Telemetry (`service/ar8030_osd.c`):** `FE A5` framed packets carrying
  type 2 (Betaflight MSP v2 `cmd=182` 53×20 DisplayPort screen) and type 5 (air
  unit temperature, TX power setting, TSSI dBm, low-power standby flag).
- **Air Commands (`service/ar8030_osd.c`):** `FE A5` + CRC-32C frames for
  keyframe (`0x20`), TX power (`0x22`), standby (`0x23`), link width (`0x24`:
  4=10 MHz, 5=20 MHz), rate strategy (`0x25`), start video (`0x28`).

## Milestones

### Milestone 0 — Mod scaffold & reference codecs *(done)*
- Schema 3 tinkerglass mod repo (`bkleiner/tinkerglass-mod-fpvos`) with CI.
- Clean-room C11 implementations + host unit tests for:
  - Open8030 MAC/control codec (`open8030_mac.c`)
  - IEEE 802.16e `n=2304 z=96` LDPC golden decoder (`ar8030_ldpc.c`)
  - H.265 `0x80` record checker & AU framer (`ar8030_stream.c`)
  - `FE A5` MSP OSD, AirReport parser & CRC-32C air command encoder (`ar8030_osd.c`)

### Milestone 1 — S2 volatile loader & raw I/Q verification
- Port the volatile Sparrow2 LK loader (from `mods/analog` / OpenDJI) into
  `service/` with guaranteed stock O4 restoration on exit/crash.
- Verify `35/96` (`5.6 MS/s`) and `35/48` (`11.2 MS/s`) resampling and burst
  lock on live Goggles 3 S2 I/Q captured from an fpvOS air unit (5839 MHz).

### Milestone 2 — CEVA-XC DSP RX PHY (listen / spectator video on VC8000D)
- Implement `dsp/ceva/` kernels: power gate → `35/96` polyphase FIR → CP sync
  & CFO → 512-pt VPU FFT → 4-antenna MRC equalize → pilot track → VPU QC-LDPC.
- Stream decoded video blocks over S2 USB bulk → `ar8030_stream.c` → VC8000D
  hardware H.265 decode → `VIDEO0`, with `ar8030_osd.c` overlay via `core.display`.

### Milestone 3 — Bidirectional S2 TXDFE uplink (standalone, no goggles/VRX)
- Synthesize 2.5 MHz uplink replies directly on S2 DSP (`512`-pt IFFT + CP +
  `96/35` upsample) timed to `T_rx + 3298 µs`.
- Drive join, login, keyframe, TX power, standby, width, and rate adaptation
  purely from the Goggles 3.

### Milestone 4 — Full Goggles 3 integration
- Select Aircraft row (`FPVOS`), quick bar, channel scan, recording, and
  optional web panel.
