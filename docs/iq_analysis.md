# IQ Blackbox Analysis & Video Reconstruction Guide

This guide is a self-contained runbook (for both developers and AI sessions) to pull, analyze, correlate, and reconstruct video from **IQ Blackbox** recordings (`IQ_NNNN.iqb` + `IQ_NNNN.json`) captured on DJI Goggles 3 (`zv902`) and Goggles N3 (`zv300`).

---

## 1. Recording & Pulling Files from the Goggles

### How to record
- **In the goggles UI:** Set **DVR → Source → `IQ`** (or enable `iq_record` in TinkerGlass fpvOS settings), then press **Record** (or use **Record on Arm**).
  - Live video stays on screen in your normal video mode (e.g. 1080p60).
  - HUD rendering, `.MP4` stream DVR, and DJI `.MOV` screen DVR are all suppressed so the Linux SoC and SD card are 100% dedicated to IQ capture.
- **On the bench (CLI):**
  ```sh
  FPVOS_IQ_REC=1 fpvos_view join --assets=/data/tinkerglass/data/fpvos --live-tx --quad --width=auto:40 --seconds=30
  ```
  *(Override output directory with `FPVOS_IQ_REC_DIR=/tmp/iq` for bench runs without an SD card.)*

### Files to pull together
Always pull **both** the IQ capture and the session logs so you can cross-check RF samples against link/MAC/decoder events:

| File on Goggles | Purpose |
| :--- | :--- |
| `/mnt/media_rw/sdcard0/FPVOS_IQ/IQ_NNNN.iqb` | Binary stream: per-burst `rxlog` (every burst) + 4-ant raw IQ snapshots |
| `/mnt/media_rw/sdcard0/FPVOS_IQ/IQ_NNNN.json` | Sidecar metadata: board, UTC start time, `air_addr`, trigger counts, dropped bytes |
| `/data/tinkerglass/run/fpvos/fpvos.log` | Receiver log: `join: width:`, `join: rate:`, `join: fall:`, `div=rx`, `latency`, decoder errors |
| `/data/tinkerglass/run/tinkerglass.log` (optional) | Preload log: `recording:`, `RecManager`, buzzer tones, DJI OSD events |

Pull via `adb` (or `tg` USB link):
```sh
adb pull /mnt/media_rw/sdcard0/FPVOS_IQ/IQ_0001.iqb .
adb pull /mnt/media_rw/sdcard0/FPVOS_IQ/IQ_0001.json .
adb pull /data/tinkerglass/run/fpvos/fpvos.log .
```

---

## 2. Binary Format Reference (`include/fpvos_iq_rec.h`)

An `.iqb` file is a little-endian sequential stream with fixed-size headers:

```text
[fpvos_iq_file_hdr (64 B)]   magic="IQB1" (0x31425149), version=1, start_utc_s, air_addr, ground_addr, flags, board
repeated until EOF:
  [fpvos_iq_rec_hdr (16 B)]  type (1=RXLOG, 2=SNAP), len, mono_us (CLOCK_MONOTONIC)
  [payload (len B)]
```

### Record Type 1: `FPVOS_IQ_REC_RXLOG` (`128 B`, every burst)
Logged on **every** wide burst (10/20/40 MHz) and 5 MHz slot (~200 KB/s):
- Timing & link: `seq`, `bb_end` (122.88 MHz BB timer), `mhz`, `channel`, `mcs`, `half`, `rate`, `pairs`, `failed_pairs`, `passes`, `overruns`, `missed`
- RF & front-end: `gain_step[4]`, `lna_bypass_mask` (bit `a` = ant `a` FEM LNA bypass), `ant_phys[4]` (0..5: R0/R1/A2/A3/H0/H1), `ant_dbm[4]`, `ant_probe_active`, `comb_excl_mask`, `comb_w_q15[4]`
- Sync & channel: `sym0_fit_pct`, `late_q4` (1/16 samples), `cfo_step` (`1/2^32` turn/sample), `sfo_q32`, `bend_word`, `snr_db`, `pilot_size[12]`, `pilot_angle[12]`

### Record Type 2: `FPVOS_IQ_REC_SNAP` (`128 B` header + `ants * 61,440 * 2 B` payload)
Triggered on `FAIL`, `WIDTH`, `ANT_PROBE`, `HIGH_PASS` (≥ 4 passes/pair), `SYM0_DROP` (< 85% fit), or `PERIODIC` (~every 2 s):
- **Geometry:** 4 antennas × 61,440 samples/antenna (1.37 ms @ 40 MHz, 2.74 ms @ 20/10 MHz) — unwrapped oldest-first, covering the pre-burst quiet gap + all 27 OFDM symbols.
- **Sample format (`FPVOS_IQ_FMT_IQ88`):** `[int8_t I, int8_t Q]` per sample.
  - Both 30,720-sample USB chunks of an antenna are packed by CP using a **single uniform full-burst shift** `shift[a]` (zero mid-burst gain step).
  - Unpack to 16-bit complex (`ci16`): `I16 = ((int16_t)I8 << shift[a])`, `Q16 = ((int16_t)Q8 << shift[a])` (~45 dB SQNR).
  - Raw 16-bit pre-shift peak is preserved in `peak[a]` so ADC saturation (`>= 1900–2047`) is never hidden.
- **Exact burst position:** Symbol 0 starts at sample `burst_at_q4 / 16` (fractional offset `burst_at_q4 & 15` in 1/16 samples) from sample 0 of the snapshot.
- **Completeness:** `parts_got == 0xff` means all 8 USB chunks (all 4 antennas) arrived. If `< 0xff` (e.g. USB 2.0 HS early abort to protect the next burst), only antennas whose bits `(3 << (2*a))` are set in `parts_got` are complete.

---

## 3. Running the Stage-by-Stage Pipeline Diagnostic (`test/fpvos_iq_replay.c`)

### Build on PC (Linux / macOS / Windows MSYS2 UCRT64)
```sh
cc -O2 -std=c11 -Wall -Wextra -Werror -Iinclude -Igen \
  test/fpvos_iq_replay.c service/ar8030_burst.c service/ar8030_rx_wide.c \
  service/ar8030_dsp_rx.c service/ar8030_ldpc.c -lm -o fpvos_iq_replay
```

### Run full 4-stage analysis
```sh
./fpvos_iq_replay IQ_0001.iqb --verbose
```
To also export unpacked 16-bit complex `.cs16` files (`[int16 I, int16 Q]` interleaved) for Python/MATLAB/GNU Radio:
```sh
./fpvos_iq_replay IQ_0001.iqb --dump-cs16 out_iq
# Produces out_iq_snap1_ant0.cs16 .. out_iq_snap1_ant3.cs16
```

### What each stage tells you (Root-Cause Decision Table)

| Stage | Metric to Check | What an Anomaly Means | Where to Fix |
| :--- | :--- | :--- | :--- |
| **0: `rxlog` timeline** | `overruns` increments | Sparrow2 DSP/ring fell behind on-air symbol rate | `dsp/m7/ap_fpvos.c`, `dsp/ceva/build_fpvos_burst.py` |
| **0: `rxlog` timeline** | `probe=1` + `gain_step` jump right before `fail` | Antenna diversity probe transient / stale gain | `include/fpvos_ant_sel.h`, `include/fpvos_rx_gain.h` |
| **1: RF / ADC** | `raw_pk >= 2000` or `clip > 0.5%` | Front-end / ADC saturation (AGC too slow or LNA bypass threshold too high) | `dsp/m7/l1c_fpvos.c`, `include/fpvos_rx_gain.h` |
| **1: RF / ADC** | `snr` drops suddenly on 1 ant only, or high DC | Bad antenna path / RF switch / DCOC glitch | `dsp/m7/l1c/rxdfe.c`, `include/fpvos_ant_sel.h` |
| **2: Timing** | `delta = recorded_sym0 - env_edge` is large or no burst energy | Timing slip (e.g. width switch, half-symbol error, or air unit TX jitter) | `include/fpvos_wide.h`, `dsp/m7/ap_fpvos.c` (`burst_place`) |
| **3: FFT + CP-MRC/IRC** | `fit < 75%` despite high SNR & no clipping | CFO sway / phase noise / wrong `air_addr` sym0 signs / severe multipath | `include/fpvos_cp_mrc.h`, `include/fpvos_bend.h` (`still`/`spur`), `fpvos_sway` |
| **3: FFT + CP-MRC/IRC** | `irc=0` under co-channel interference, or bad `share` | Spatial covariance `R_nn` missed interferer or regularization too strong | `include/fpvos_cp_mrc.h` (`fpvos_cp_build_precision`) |
| **3: LDPC** | Half 0 `failed=0`, Half 1 `failed>0` | Channel changed within burst faster than `ar8030_burst_rest()` / SFO drift | `service/ar8030_burst.c` (`ar8030_burst_rest`), `fpvos_cp_mrc.h` (SFO) |
| **3: Verdict** | **Offline `failed=0`, but live `rxlog` failed!** | **RF & PHY were fine** — the live failure was a real-time deadline, HARQ/early-pass cap, or USB/ring overrun | `dsp/m7/ap_fpvos.c` (`burst_early`, `burst_step`) |

---

## 4. Correlating `.iqb` with `fpvos.log` and Other Logs

1. **Time alignment:**
   - `IQ_NNNN.json` gives `start_utc_s` (Unix epoch).
   - Every record in `.iqb` has `mono_us` (`CLOCK_MONOTONIC`). In `fpvos_iq_replay`, timestamps print as `+T.TTTs` relative to the first record (`t0_us`), matching the elapsed seconds since `join: iq_rec: started ...` in `fpvos.log`.
2. **Exact burst matching:**
   - Match `rxlog.seq` / `snap.bb_end` against `fpvos.log` lines:
     - `join: fall:` reports exact half-burst failure windows (`~` antenna probe, `^` switch back, `o` overrun, `-` missed, `xN` failed pairs).
     - `join: width:` / `join: rate:` / `div=rx` lines show bandwidth steps, MCS changes, and physical antenna switches at that exact second.
     - `join: latency` / `video_out:` lines tell you whether an RF burst loss actually caused a visible video frame drop or was hidden by retransmission (`fpvos_again.h`) / HARQ (`fpvos_harq.h`).
3. **Hardware / kernel logs (if investigating radio stalls or decoder crashes):**
   - Cross-check `dmesg` / `tinkerglass.log` timestamps if `rxlog` shows `missed` jumping to infinity (`join: the radio has stopped sending`).

---

## 5. Reconstructing Video / Bitstream from IQ

### A. Extracting H.265 slices from a triggered `.iqb` snapshot
In `test/fpvos_iq_replay.c`, Stage 3 already produces the LDPC-decoded `packed_bits` for Half 0 and Half 1 (`ar8030_burst_decode()`). To inspect the exact video payload recovered from a burst:
1. Unpack the LDPC codewords (`ar8030_words_bits()`) into the Open8030 MAC frame.
2. Parse with `open8030_mac_parse()` (`service/open8030_mac.c`) to extract video port packets (`port 0/1`) and OSD/MSP packets.
3. Feed video payloads into `ar8030_video_stream` (`service/ar8030_stream.c`) to validate `0x80` slice records (`ar8030_record_validate()`).

> **Note:** Triggered Blackbox snapshots capture *individual* bursts around anomalies (not every consecutive burst of a 60 fps GOP), so a single snapshot yields the exact MAC frame / H.265 slice record inside that burst rather than a multi-second movie.

### B. Creating a playable `.mp4` video from continuous IQ captures
When you capture a **continuous** multi-second raw IQ file (e.g. via `FPVOS_JOIN_RING=ring.bin` on the bench, or `test/fpvos_twin` synthetic flight captures):
1. Feed consecutive bursts through the full offline receiver chain:
   - **5 MHz:** `ar8030_dsp_rx` (`service/ar8030_dsp_rx.c`) → `fpvos_rx` (`service/fpvos_rx.c`)
   - **10/20/40 MHz:** `ar8030_burst` + `fpvos_cp_mrc` → `open8030_mac` → `ar8030_stream`
2. Write every completed Annex-B Access Unit (`00 00 00 01` VPS/SPS/PPS + IDR/slice NALUs) from `ar8030_stream` sequentially to `reconstructed.h265`.
3. Mux to playable MP4 (and/or inspect decoded frames) with `ffmpeg`:
   ```sh
   # Wrap Annex-B H.265 into a playable MP4 (match air unit fps: 60, 90, or 100)
   ffmpeg -f hevc -r 60 -i reconstructed.h265 -c copy reconstructed.mp4

   # Verify frame count, resolution, and decode errors
   ffprobe -v error -count_frames -select_streams v:0 \
     -show_entries stream=width,height,nb_read_frames -of default=nw=1 reconstructed.mp4

   # Render specific frames to PNG for visual inspection (e.g. around a glitch at t=4.2s)
   ffmpeg -i reconstructed.mp4 -ss 00:00:04.0 -t 1.0 frame_%03d.png
   ```

---

## 6. Quick Python Snippet for Inspecting `--dump-cs16` Files

```python
import numpy as np, matplotlib.pyplot as plt

# Load unpacked 16-bit complex IQ for all 4 antennas
fs = 44.8e6  # 44.8e6 for 40 MHz, 22.4e6 for 10/20 MHz, 11.2e6 for 5 MHz
ants = []
for a in range(4):
    raw = np.fromfile(f"out_iq_snap1_ant{a}.cs16", dtype=np.int16)
    ants.append(raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32))

# Plot time-domain envelope (dBFS) to check clipping, AGC steps, and burst edges
t_us = np.arange(len(ants[0])) / fs * 1e6
for a, x in enumerate(ants):
    env = np.sqrt(np.convolve(np.abs(x)**2, np.ones(128)/128, mode="same"))
    plt.plot(t_us, 20 * np.log10(env / 2048.0 + 1e-6), label=f"ant{a}")
plt.xlabel("Time (us)"); plt.ylabel("Envelope (dBFS)"); plt.legend(); plt.grid(True)
plt.show()
```

---

## 7. Fast AI-Session Debugging Loop

When a user drops an `IQ_NNNN.iqb`, `IQ_NNNN.json`, and `fpvos.log`:
1. Read `IQ_NNNN.json` first for `board`, `air_addr`, trigger counts, and `dropped_bytes`.
2. Build and run `./fpvos_iq_replay IQ_NNNN.iqb --verbose` to pinpoint the failing stage (Stage 0–3).
3. Cross-reference the exact `+T.TTTs` failure timestamp in `fpvos.log` (`join: fall:`, `div=rx`, `width:`, `rate:`).
4. Prototype any DSP/CP/MRC/tracker fix in `include/fpvos_cp_mrc.h` or `service/ar8030_burst.c`, then re-run `./fpvos_iq_replay IQ_NNNN.iqb` on the **exact same flight capture** to prove `failed_words` drops to `0` and LDPC `passes` improves.
5. Verify with host unit tests (`fpvos_cp_mrc_test`, `fpvos_iq_rec_test`, `open8030_mac_test`) and `sh test/fpvos_twin.sh` before building for hardware.
