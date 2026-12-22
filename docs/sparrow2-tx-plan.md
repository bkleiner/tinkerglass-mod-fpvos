# Sparrow2 Timed Uplink TX & Standalone Binding Plan

> **Correction (2026-12-22):** the lane 0 / RFIC SPI port 0 path, the `0x25` "TX gain" and the over-the-air levels below are
> wrong: they were measured on leakage. 5.8 GHz TX on zv902 is lane 2 + SPI port 1, gain `0x17`. See
> [uplink-handoff.md](uplink-handoff.md). The RFC, descriptor and scheduler findings still hold.

This document specifies the hardware architecture, TDD timing budget, and safe bench bring-up plan for adding low-power timed uplink TX on the DJI Goggles 3 (`zv902`, fw `01.00.1600`) Sparrow2 (C5) radio, enabling standalone fpvOS / Open8030 binding and link maintenance without an external USB Wi-Fi adapter or AR8030 ground module.

## 1. Why Direct Baseband TX on Sparrow2

On commodity USB Wi-Fi adapters (as in `fpvDROID`'s `solo.h`), transmitting an AR8030 uplink burst requires approximating the AR8030 OFDM waveform inside an 802.11n MCS7 frame body using conjugate-gradient least-squares and Viterbi coding, and accepting ~100 µs of receiver wedging after each reply.

Sparrow2 already contains a full software-defined baseband transceiver running on a shared `122.88 MHz` tick clock (`1 µs = 122.88` ticks; `1 ms = 122,880` ticks):

- **Direct OFDM synthesis:** `ar8030_synth_uplink_symbols()` generates the exact 14-symbol × 216-tone 512-pt IFFT + 32-sample CP uplink waveform at `5.6 MS/s` (or `2.8 MS/s` in 2.5 MHz bind mode), upsampled `96/35` (or `192/35`) to Sparrow2's native `15.36 MS/s` DAC rate and shifted by `-480,062.5 Hz` (`-240,000 Hz` for 2.5 MHz) using our verified CEVA-XC DSP `OP 2` Q15 NCO mixer.
- **Deterministic sub-microsecond TDD scheduling:** Sparrow2's RFC timed sequencer schedules RFIC, AFE, and MIPI RFFE FEM RX↔TX switches on the `122.88 MHz` hardware clock (`8.14 ns` granularity) rather than host USB timers.
- **Volatile safety guarantee:** All TX hooks live strictly in volatile Sparrow2 RAM and are cleared on exit via `s2_radio_stock(1)`.

## 2. Verified Over-the-Air AR8030 Parameters (Live Goggles 3 Captures)

Verified on real Goggles 3 Sparrow2 `IQ_DUMP` (`15.36 MS/s`, 2 antennas, non-inverted I/Q) captures of a live fpvOS VTX on CH 15 (`5839 MHz`):

| Parameter | 5 MHz Normal / Idle (`vtx_ch15_0.iq`) | 2.5 MHz Bind Mode (`vtx_bind_0..3.iq`) |
|---|---:|---:|
| Sparrow2 RFIC `nf` (`freq - 3186`) | `0x0a5d` (`5839.500 MHz` LO) | `0x0a5d` (`5839.500 MHz` LO) |
| Baseband NCO shift (RX → DC) | `+480,062.5 Hz` | `+240,000.0 Hz` |
| Resample ratio from `15.36 MS/s` | `35 / 96` → `5.600 MS/s` | `35 / 192` → `2.800 MS/s` |
| OFDM geometry (`NFFT / CP / active`) | `512 / 32 / 432` (`4.725 MHz` BW) | `512 / 32 / 432` (`2.3625 MHz` BW) |
| Frame structure | STS + LTS + 27 syms (`2.84 ms` burst) | Exact half-clock (`~5.24 ms` burst) |
| Universal pilot PRBS | `x^11+x^10+x^3+x^2+1`, offset `144` (`0.907` coh) | Identical PRBS & comb (`0.998` coh) |
| Idle / Bind modulation | MCS 0/2 (`AR8030L1`, `99.41%` match) | MCS 0/2 (`AR8030L1`, `99.87%` match) |
| Decoded MAC beacon tail | `slot0=0x0001`, `ext=0x0000000c`, `allowed_peers=1` | Identical beacon tail |

### TDD Timing Budget (5 MHz Active Link)

- **TDD cycle period:** `5,633.9 µs` (`692,293.6` Sparrow2 `122.88 MHz` ticks).
- **Downlink burst (VTX → Goggles):** `2.84 ms` (`~348,979` ticks).
- **Uplink reply start (Goggles → VTX):** `+3,298 µs` (`+405,258` ticks) after downlink burst onset, leaving `~458 µs` of DL→UL guard interval.
- **Uplink burst duration:** `~1.675 ms` (`14` data symbols + preamble at `5.6 MS/s`), leaving `~660 µs` of UL→DL guard interval before the next downlink burst.
- **Hardware turnaround margins on Sparrow2 (`za530_pro`):**
  - RFC pre-slot RF switch (`type=9`): `5,280` ticks (`42.97 µs`) ahead of UL start, duration `2,208` ticks (`17.97 µs`).
  - TXDFE digital pipeline advance: `-3,348` ticks (`-27.25 µs`).
  - Minimum RX→TX turnaround guard: `2,458` ticks (`20.00 µs`).
  - Total RX→TX switch overhead is `62.97 µs`, comfortably inside AR8030's `~458 µs` DL→UL guard gap (~7× margin).

## 3. Sparrow2 TX Hardware Blocks

| Hardware Block | MMIO Base | Role for Timed Uplink TX |
|---|---|---|
| **On-Die AFE TX DAC** | `0x48058000 + 0x1400 + ch*0x100` | Per-chain TX DAC enable/cal; controlled via timed `cmd_type=0x108` slots |
| **RFIC SPI Masters (4×)** | `0x52008800 / 9000 / 9800 / a000` | Bank `4` `reg 0x77` (TX LPF bandwidth, broadcast `0x783c`); 5 GHz TX gain banks `5/6` `regs 0x25/0x2d` |
| **MIPI RFFE Masters (4×)** | `0x5200a800 / b000 / b800 / c000` | External 5 GHz FEM TX/RX switch via `reg 0x01` (mode) & `reg 0x1C` (`PM_TRIG=7`) |
| **RFC Timed Sequencer** | `0x52000800..8400`, `0x5200d000..1c800` | Schedules `reg` / `spi` / `rffe` TX-enable and RX-restore bursts at exact `122.88 MHz` tick offsets |
| **RFC GPIO** | `0x5200c810 + (pin>>3)*4` | Antenna switch routing (`pins 16, 17, 19, 20, 22, 23`) |
| **RF Calibration NVRAM** | `rf_nvram.bin` (`0x73002800`) | LK strips the `0x50`-byte `"SDRH"` header on load; Band 4 (5.8 GHz) `46 × u32` TX gain table sits at `+0x354 + 4*0xb8`, descending from max power (`idx 0 = 0x16`) to minimum bench power (`idx 41..44 = 0x82..0x80`), plus temp comp (`+0x12fc`) and `amt.bin` (`0x73005000`, Band 4 TX LUT `+0x0608`) |
| **Baseband System Timer** | `0x52000028` (`122.88 MHz`) | Verified live post-tune from AP: `[31:20]` = `1.000 ms` subframe (`0..1023`), `[19:0]` = `0..122,879` ticks (`100` subframes + `39` ticks measured across `100.000 ms`) |
| **TXDFE Engines (2×)** | `0x52081000` / `0x52084000` | Verified live pre-enabled (`en=1`, `c78=0x80080080`) with `8 × 144 B` CFG rings in L1C DTCM at `0x7120be00` / `0x7120c280`, `8 × 48 B` status rings at `0x7120d000` / `0x7120d180` (boot-cal `STS[0..2]` verified live), and pre-loaded TX FIR RAM at `0x52083900` (`0x52083f00` window RAM is write-only from AP) |
| **L1C 1 kHz RFC & RXDFE Bridge** | `0x73069000` (`fpvos_l1c_hook.bin`) | Verified live dual-vector hook: `IPC @ 0x730572e4` streams `2,000/2,000` consecutive `1.000 ms` `FIQ1` frames (`125 MiB` @ `65.5 MB/s`, `0` drops); `RFC @ 0x71017abc` (via BLLK ITCM veneer `0x7104d000`) verified live idle-slot signature and exact `bb28` subframe-targeted SPI0 splices (`want_sf == got_sf`) with zero RX dropouts |

## 4. Two-Stage Bring-Up & Safety Gates

### Mandatory Bench Safety Rules

1. **Never enable PA/FEM TX without antennas attached** (Goggles 3 internal 5 GHz patch antennas are always connected, so never test with RF coax disconnected).
2. **Minimum TX power first:** Clamp initial TX gain index to the bottom of Band 4's `rf_nvram.bin` TX gain table (~`0..+6 dBm`, `1–4 mW`) — more than enough for 0.5–2 m bench binding without saturating the VTX receiver.
3. **Hardware-bounded burst duration:** Every TX trigger must pair a timed TX-on slot with an unconditional timed TX-off / FEM-RX-restore slot `<= 2.0 ms` later, backed by an AP watchdog that returns the FEM to RX if Linux stops heartbeating.
4. **No persistent writes:** All TX code runs from volatile AP ITCM (`0x00051000`), L1C RAM, and DSP PMEM (`0x0002c000`); exit always invokes `s2_radio_stock(1)`.

### Stage A — Rhythm Lock + Timed Low-Power Uplink Proof

1. **RX rhythm lock on Sparrow2 (DONE — Verified Live on CH 15 VTX):**
   - Verified `8/8` bursts locked on live CH 15 VTX (`T_cycle = 5,633.957 µs`, `RMS = 0.045 µs` on `DWT_CYCCNT` / `0.057 µs` on native `122.88 MHz` `bb28`) and upgraded `fpvos_view bind` to lock in `~160 ms` via the `65.5 MB/s` zero-drop `FIQ1` stream (`fpvos_rx.c`).
2. **Slot-synchronous L1C RFC timed-sequencer proof (DONE — Verified Live on Goggles 3):**
   - Verified `fpvos_view tx-probe` live 1 kHz `STOCK_L1C_RFC_COMMIT` hook (`0x71017abc` -> `0x7104d000` -> `0x73069004`), immediate & exact `bb28` subframe-targeted SPI0 splices (`want_sf == got_sf`), and `ar8030_s2_build_rfc_tx_prog` safety-clamped Band-4 min-gain (`0x80`) TX-on / RX-restore builder.
3. **Single-shot TXDFE waveform playback & gated `--live-tx` bind (DONE — Hardware Verified on Goggles 3):**
   - Verified single-slot synchronized L1C `TXDFE0` 2-descriptor (`payload` + end-of-burst flush, `0x52081064 = 2`) SHARERAM DMA playback (first proven at `0x732e0000`, since moved to `0x73100000`: the DMA really only reaches `0x73100000..0x731ffff8`, Q29 resampler ratio `0x20000000`) -> `AFE_TX0` DAC -> `TXDFE0_STS[0]` completion -> clean return to `5501` idle -> automatic reverse-order `AFE_TX0` power-down -> continuous 1 kHz RX -> stock O4 restore.
   - Wired gated `fpvos_view bind --live-tx [--tx-gain=0x80] [--tx-iq=FILE]` using synchronized `TXDFE0` + Band-4 min-gain (`0x80..0x87`, `~1–4 mW`) RFC TX-on / unconditional RX-restore microcode + post-TX `FIQ1` beacon admission check. Remaining over-the-air pairing item: exact Artosyn AR8030 chip-level uplink PHY framing (preamble/scrambler/interleaver inside the 3,024-bit UL burst; testable immediately via `--tx-iq=<file.iq>` or once clean-room mapped).

### Stage A2 — Replayed fpvDROID replies, one per TDD cycle (2026-12-18)

The air unit sends video only after a ground station joins it (fpvDROID lists listen-only as skipped). The
clean-room uplink framing in `ar8030_ul_build_dev_frame` is not what the air unit accepts: the real
reply is 800 message bits plus a *learned* GF(2) code (3,024 bits). Like fpvDROID, we therefore replay
recorded goggles replies: `bind.bin` (105) pairs any air unit to the recorded identity, `join.bin`
(960, then loop 830..959) brings up the link. The bodies are runtime assets only (never committed).

- **Reply synthesis (`service/fpvdroid_reply.c`):** each 15,374-byte body is an 802.11n HT data field
  (20 MHz, MCS 7, short GI, BCC). We regenerate the data-field waveform (SERVICE + 24-byte header + body
  + FCS, scrambler `1111000…`, K=7 BCC punctured to 5/6, HT20 interleaver, 64-QAM, pilots, 64-pt IFFT,
  GI 8), keep the reply band (centre = Wi-Fi centre + channel offset + 77 kHz, ±1.5 MHz Kaiser), and
  resample 96/125 to 15.36 MS/s onto the S2 LO (downlink at −480,062.5 Hz, uplink +77 kHz above it).
  **Bit-exact check:** a body made by fpvDROID's own `reply_make.h` from its recorded reply reproduces
  that reply in-band at −12.41 dB (fpvDROID's own least-squares fit: −12.39 dB).
- **Reply geometry:** energy onset at body sample 300 (15 µs), ~83 µs sync preamble, then 16 OFDM
  symbols (512/32 @ 5.6 MS/s, tones ±108); the burst ends ~1,640 µs after onset. TX window:
  25,600 samples (1.667 ms) starting 5 µs before onset, i.e. on air at DL burst start + 3,293 µs.
- **Cost:** ~40 ms per reply on the A55 (vs a 5.63 ms cycle), so `join` precomputes `<file>.s2iq`
  (4 threads: `join.bin` 23 s, 98 MB; `bind.bin` 1.8 s) and mmaps it. `/data` is only 488 MB.
- **TX buffers:** TXDFE DMA only reaches the 1 MiB bank `0x73100000..0x731ffff8`; data staged at
  `0x732e0000` played stale bus data (`docs/live-tx-problem.md` Round 4). The slots live in stock's
  quiet 2-slot TX DMA region: slot 0 = `0x73100000`, slot 1 = `0x7311e000` (100 KiB each,
  `contract.json` `tx_slot0_base` / `tx_slot1_base`). Do not touch `0x7319xxxx` (calibration tables)
  or `0x731d7c00` (DSP task 1 scratch).
- **Tick-exact start:** spliced RFC programs carry two leading WAIT words at `desc_words[2..3]`
  (`AR8030_S2_RFC_WAIT_IDX`); `ar8030_s2_rfc_timing_for_ul()` picks the splice subframe and wait.
  RFC start latency `rfc_start_latency_ticks = 125,740` (±0.6 µs), calibrated with `fpvos_view tx-cal`
  (`docs/live-tx-problem.md` Round 4).
- **Per-cycle scheduler:** L1C fires slot `seq & 1` once per cycle from a Q8 period/anchor
  (`include/fpvos_tx_sched.h`, `0x733f8500`), only if READY with the expected sequence; 200 ms host
  heartbeat watchdog. The host refills over `CMD_STREAM_DUPLEX` (FIQ1 up, slot writes down, up to 8
  queued OUT packets, heartbeat filler so the AP never blocks on an empty OUT read, `DUPLEX_OP_END`
  for a clean early stop).
- **Bench status (DRYRUN, `join --free-run`, no air unit):** ~177 cycles/s scheduled; misses 0.05–0.3 %,
  L1C "late" skips ~1.2–1.7 % (no idle RFC slot within the ≤ 1.07 ms wait reach); readies == fires;
  clean stop; stock restored.
- **Live-TX fixes from stock L1C/AP analysis (ready for bench re-test):**
  - `dsp/m7/l1c_bridge.c`: fixed TXDFE0 `widx & 7` / `(widx + 1) & 7` ring slot indexing (odd `widx`
    previously queued `tail` before `src`) with DTCM-to-DTCM tail copy (zero stack buffer, 36 SHARERAM
    reads); moved `txdfe_submit()` after `STOCK_L1C_RFC_COMMIT()` so TXDFE/AFE work never eats stock's
    `< 300`-tick (`2.44 µs`) trigger-time deadline assert; replaced in-place DTCM `rw` splice/restore
    with D-cache-cleaned ping-pong shadow requests (`0x7306d000`/`0x7306d800`) so stock's asynchronous
    AXI DMA ch2 never races a restore.
  - `service/ar8030_tx.c` & `include/fpvos_tx_sched.h`: added RFC GPIO TX-enable/unconditional TX-disable
    (`pins 0x3c`/`0x3d`), 32-bit RFC FIFO pass-through with clean-room MIPI RFFE FEM switching
    (`--rffe=PORT:USID:TX:RX`) and optional RFIC bank-0 TX strobe (`--tx-strobe=R0[,R1]`) in `tx-cal`
    and `join`, with `fpvos_sched_spi_safe()` validating both SPI and RFFE FIFO entries.
  - `dsp/m7/ap_bridge.c`: added non-blocking `IOCTL_DEV_READ_TIMEOUT` (`0x10090000`, `timeout_us=0`)
    bulk-OUT polling in `dx_read()` (falling back cleanly to `DEV_READ` if unsupported) and read-only
    L1C ITCM (`0x71000000..0x71050000`) inspection via `CMD_READ_SHM`.

### Stage B — Full On-DSP Baseband Loop (Zero Host IQ Copy)

1. Move the `35/96` polyphase FIR resampler + `512`-pt radix-2 FFT onto the CEVA-XC DSP (`0x0002c000`), reading directly from RXDFE SHARERAM via CPM DDMA (`2.3–3.3 GB/s`) and streaming only demodulated soft LLRs / decoded `0x58` MAC payloads (`~1–4 KiB/burst`) across `usb0bulk10` to `fpvos_view`.
2. Feed extracted H.265 `0x80` video records directly from `ar8030_stream` into our hardware-verified `video_out.c` VC8000D + `VIDEO0` scanout pipeline, and push OSD MSP/DisplayPort tiles onto `VIDEO0`/overlay.
3. Run the closed-loop Open8030 DEV state machine (`open8030_mac.c`) + `FE A5` air commands (`AR8030_CMD_WIDTH`, `AR8030_CMD_POWER`, `AR8030_CMD_STANDBY`, `AR8030_CMD_SHARE`) natively on the goggles.
