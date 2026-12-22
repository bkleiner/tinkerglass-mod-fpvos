# Live TX on Sparrow2: root cause & resolution

> **Correction (2026-12-22):** the lane 0 / RFIC SPI port 0 path, the `0x25` "TX gain" and the over-the-air levels below are
> wrong: they were measured on leakage. 5.8 GHz TX on zv902 is lane 2 + SPI port 1, gain `0x17`. See
> [uplink-handoff.md](uplink-handoff.md). The RFC, descriptor and scheduler findings still hold.

## Goal

Get fpvOS (AR8030 / Open8030) video on DJI Goggles 3. The air unit only sends video after a ground
station *joins* it, which needs one uplink reply per TDD cycle (5,633.9 µs). Each reply is a
~1.64 ms burst that must start ~3,298 µs after the downlink burst.

## Original Symptom & Bisection (2026-12-18, CH 15, gain 0x80, `fpvos_view tx-cal`)

With `--live-tx`, stock L1C halted in the subframe that ran our spliced RFC program (1 kHz IPC,
RFC commits, and FIQ1 RX all stopped while the AP M7 stayed alive and `stock` restored the radio):

| Program contents | Stock L1C |
|---|---|
| Dry run (header + waits + SPI no-op + tail) | alive, 5/5 shots |
| Full live program (`--live-tx`) | died on shot 0 |
| Live, `--burst=1024` (67 µs) + `--wait=2` | died on shot 0 |
| Live, `--no-gpio` | died on shot 0 |
| `--no-txdfe --prog=spi` (RFIC TX-on + RX-restore SPI only) | alive, 3/3 |
| `--no-txdfe --prog=rx` (RX-restore SPI only) | alive, 3/3 |
| `--no-txdfe --prog=gate-off` (`0x300401ea` STOP only) | alive, 3/3 |
| **`--no-txdfe --prog=gate-on` (`0x30050a8c` START, lane 0)** | **died on shot 0** |
| **`--no-txdfe --prog=gate-on` (`0x30090a8c` START, lane 1)** | **died on shot 0** |

## Root Cause Analysis

### 1. RFC Opcode `0x3` (`0x3xxxxxxx`) Hardware Encoding

Stock L1C **does** start and stop `TXDFE0` (`0x52081000`) via RFC opcode `0x3` words in normal TDD
slot TX as well as direct SHARERAM DMA playback (`0x520b0000` is the upstream OFDM symbol streamer
for non-DMA slots and is unused when `dma_en = 1`):

- **Bits `[31:28] = 0x3`**: RFC $\to$ DFE timed hardware strobe.
- **Bits `[15:0]` = `wait_ticks` (`1..65535`)**: 16-bit `122.88 MHz` pre-trigger wait counter
  (`0` is illegal). `0x0a8c` (`2,700` ticks = `21.97 µs`) and `0x01ea` (`490` ticks = `3.99 µs`)
  are simply the wait ticks preceding each strobe.
- **`0x38800000 | (lane_mask << 18) | wait`**: DFE direction gate $\to$ TX on `lane_mask`.
- **`0x38000000 | (lane_mask << 18) | wait`**: DFE direction gate $\to$ RX on `lane_mask`
  (`0x383c0028` = all 4 lanes RX after `40` ticks).
- **`0x30010000 | (lane_mask << 18) | wait`**: **`TXDFE` START** (`lane 0` $\to$ `0x30050000 | wait`).
- **`0x30000000 | (lane_mask << 18) | wait`**: **`TXDFE` STOP** (`lane 0` $\to$ `0x30040000 | wait`).

### 2. Why `0x30050a8c` Halted Stock L1C on Shot 0

At boot, stock L1C unmasks all `TXDFE` error interrupts (`*(0x52080010) = 0`). Any error bit in
`TXDFE` IRQ status `0x5208001c` (4 bits per lane) fires L1C's `TXDFE` ISR, which posts an error
event that immediately invokes stock L1C's fatal `Assert(file = 0x400, line)`:

- **`0x5208001c` bit 1 (`line = 0x46b`)**: `TXDFE0` lane 0 received a **START** strobe
  (`0x3005xxxx`) while its descriptor FIFO was empty / underrun.
- **`0x5208001c` bit 3 (`line = 0x46a`)**: `TXDFE0` lane 0 received a **STOP** strobe
  (`0x3004xxxx`) while still actively clocking descriptors / filter tail.

The fatal assert handler stores `file` at `0x610004e8`, `line` at `0x610004ec`, sets
`*(uint8_t *)0x610004a8 = 1` in cross-core SHM, masks interrupts, and halts the L1C RTOS — leaving
the AP M7 alive.

Two distinct bugs triggered those two assert lines:

1. **`--no-txdfe` + `0x30050a8c` $\to$ empty-FIFO assert (`0x400, 0x46b`):**
   Skipping `txdfe_submit` left zero descriptors in `TXDFE0` while `0x52080010` remained unmasked.
   Executing `0x30050a8c` immediately raised `0x5208001c` bit 1 (`0x46b`), whereas `0x300401ea`
   (`STOP` while already idle) raised no error bit.
2. **`--live-tx` *with* `txdfe_submit` $\to$ early-STOP assert (`0x400, 0x46a`) + commit/hold races:**
   - **Early `0x300401ea` STOP:** `ar8030_s2_build_txdfe_desc()` pads `d0` to
     `n_syms = ceil(n_wave / 1024)` 1024-sample chunks (`n_syms * 8,192` ticks), and
     `txdfe_submit()` appends the 1-symbol zero-flush descriptor `d1` (`report_en = 0`, which is
     why `sts_wptr` advances by `1`, not `2`). `tx-cal` and `join` set `burst_ticks = n_wave * 8`
     (`166,912` ticks vs `172,032+` ticks for 20,864 samples; `8,192 + 490 = 8,682` ticks vs
     `8,804..17,408` ticks for `--burst=1024`), firing `0x300401ea` mid-burst (`0x46a`).
     (`tx-probe` in `1fdb0c6` had passed because it used `65,535` ticks for a 1024-sample burst.)
   - **Post-commit doorbell race:** `splice_commit()` called `txdfe_submit()` *after*
     `STOCK_L1C_RFC_COMMIT(sh)`, allowing an L1C preemption right after commit to delay
     `TXDFE0_DOORBELL_MMIO = 2` past `0x30050a8c` when `--wait=2`.
   - **Multi-subframe hold & `0x383c0028` clobber:** one-shot `txdfe_en = 3` powered down `AFE_TX0`
     after ~2 ms even when `1 ms + wait + burst` spanned 3–4 ms, and holding subframes committed
     stock `req` untouched (emitting `0x383c0028` RX gate / scan SPI0 mid-burst).

## Fixes Applied

1. **Safe `TXDFE0` burst wait (`ar8030_s2_txdfe_burst_ticks()`):** computes
   `((ceil(n_samples / 1024) + 1) * 1024) * 8 + 1024` ticks (`17,408` ticks for 1,024 samples;
   `214,016` ticks = `1.742 ms <= 2.0 ms` for 25,600 samples, inside Open8030's `661 µs` UL$\to$DL
   guard) across `tx-cal` and `join`.
2. **Pre-commit `TXDFE0` arm + deadline margin & quiet hold in `dsp/m7/l1c_bridge.c`:**
   - Verifies `>= 1,500` ticks (`12.2 µs` >> stock's `300`-tick assert threshold) remain before
     `req + 0x714`, invalidates D-cache on `src`, matches stock `d1[28]` / `d1[35]`, and rings
     `TXDFE0_DOORBELL_MMIO = 2` **before** `STOCK_L1C_RFC_COMMIT(sh)`.
   - Uses `fpvos_sched_hold()` for both one-shot and scheduled TX, and commits a 5-word pure-wait
     shadow (`0x00000028, 0x0000000a, 0x10000000, 1, 1`) while `txdfe_en >= 4` so multi-subframe TX
     bursts are never clobbered by `0x383c0028` or stock scan SPI0.
3. **`--no-txdfe` strobe conversion & SHM assert readout in `service/fpvos_cmd_txcal.c`:**
   - Converts `0x30xxxxxx` strobes into tick-identical pure waits when `--no-txdfe` is used without
     `--prog=gate` / `--prog=gate-on`.
   - Reads and prints `0x610004a8`, `0x610004e8..0x610004ec`, and `0x5208001c` immediately on any
     L1C stall.

## Bench Verification Sequence

```sh
# 1. Dry-run timing check
fpvos_view tx-cal --no-lock --shots=5

# 2. RFIC/GPIO live RFC program without TXDFE0 (0x30xxxxxx auto-converted to waits)
fpvos_view tx-cal --live-tx --no-txdfe --no-lock --wait=2 --shots=3

# 3. Single short live TXDFE0 burst + minimum leading wait
fpvos_view tx-cal --live-tx --no-lock --wait=2 --burst=1024 --shots=3

# 4. Full-length live TXDFE0 burst across computed waits -> calibrate rfc_start_latency_ticks
fpvos_view tx-cal --live-tx --no-lock --shots=5
```

Safety constraints remain unchanged: Band-4 minimum gain (`0x80..0x87`), `<= 2.0 ms` bursts with
unconditional RX restore, volatile RAM load only, and stock O4 restore after every run.

## Bench results after the fixes (2026-12-18, CH 15, gain 0x80, `--no-lock`)

| Run | Stock L1C | Notes |
|---|---|---|
| Dry run, 5 shots | alive 5/5 | `req_has_margin` passes: req deadline offsets look right |
| `--live-tx --no-txdfe --wait=2` (with GPIO) | assert `0x250/0x696`, ~15 sf after the shot | stock RF-driver module (code in SHARERAM `0x731bxxxx`); no TXDFE IRQ bits |
| same + `--no-gpio` | alive 3/3 | full 1.74 ms program across subframes is fine |
| `--live-tx --no-gpio --wait=2 --burst=1024` | alive | shot 0: first leakage seen, +788 µs, 19.3 dB SNR; shot 1 stayed armed (missed window); shot 2 fired, no leakage |
| `--live-tx --no-gpio`, 25,600 samples, 8 shots | 2 shots OK (no leakage), dies during shot 2 | assert `0x400/0x44a` (TXDFE module, not 0x46a/0x46b); `txdfe_en` stuck at 4; IRQ status reads 0 |

Open: (1) RFC GPIO pins `0x3c/0x3d` trip the RF driver: drop or find the stock FEM/PA enable path;
(2) full-length TXDFE bursts still hit TXDFE assert line `0x44a`; (3) leakage on antenna 2 is
weak or absent, so the +788 µs single detection is not yet a calibration.

## Round-2 Root Causes & Fixes (Open Items 1–3)

### 1. Open (1): Goggles 3 (`0x8cc10000`) Front-End Topology & `assert(0x250, 0x696)`

Stock Goggles 3 board init (`0x8cc10000`) configures **zero MIPI RFFE FEMs** and **zero external
Band-4 switch GPIOs**:

- RFC GPIO indices `0x3c..0x3f` (`0x3c + lane`) are internal SoC AFE lane `0..3` T/R strobes that
  gate `RXDFE[lane]` during full-slot TDD TX.
- Stock L1C's `RXDFE` completion checker verifies all four `RXDFE 0..3` channels against a 22-slot
  expected `seq_id` ring; asserting `0x3c..0x3f` during a spliced TX burst drops an `RXDFE` report
  and trips `assert(0x250, 0x696)` ~15 subframes later, whereas digital `0x38800000 | (lane_mask << 18)`
  + MMIO `afe_tx_power(1)` leaves `RXDFE` reporting intact (`--no-gpio` survived 3/3).
- **Fix:** `ar8030_s2_build_rfc_tx_prog()` now **omits AFE GPIO strobes by default** (`--afe-gpio`
  opts back in on `0x3c + lane`, i.e. `0x3e/0x3f` for lanes `2..3`, never `0x3c/0x3d`).

### 2. Open (3): Band-4 (5.8 GHz) `TXDFE 2` / `AFE_TX 2` Routing & Unmuted `RFIC 1` RX

Stock Goggles 3 channel routing maps Band-4 (5.8 GHz) differently from 2.4 GHz:

- **TX:** `TXDFE 0..1` + `AFE_TX 0..1` feed `RFIC 0` 2.4 GHz TX; **`TXDFE 2` (`0x52087000`, DTCM
  ring `0x2000c700`, `widx 0x2000bd88`) + `AFE_TX 2` (`0x48059600`)** (and `TXDFE 3` + `AFE_TX 3`)
  feed **`RFIC 0` (`SPI 0`) 5.8 GHz TX ch0/ch1**. Driving `TXDFE 0` while enabling `RFIC 0` 5.8 GHz
  TX only leaked a brief LO/SPI transient on `RFIC 0`.
- **RX:** `FIQ1` `ant 2..3` (`RXDFE 2..3`) sit on `RFIC 0` (whose RX path is muted by our `SPI 0`
  TX-on burst), whereas **`ant 0..1` (`RXDFE 0..1`) sit on `RFIC 1` (`SPI 1`)**, which stays in
  5.8 GHz RX throughout the `RFIC 0` TX burst.
- **Fix:** Switched 5.8 GHz TX to `TXDFE 2` + `AFE_TX 2` (`0x38900001` / `0x30110a8c` /
  `0x3890xxxx` / `0x301001ea` for ch0), updated `tx-probe` and `CMD_RF_PROBE` to inspect `TXDFE 2`,
  and defaulted `tx-cal` leakage capture to `--ant-rx=0` (`0..3` selectable).

### 3. Open (2): `assert(0x400, 0x44a)` (`TXDFE` Descriptor Framing, Drain Tail & Missed Window)

Stock L1C's `TXDFE` ISR clears `0x5208001c` via `0x52080014 = 0x0fffffff` before posting the fatal
event (`0x449/0x44a` = `TXDFE 0`, `0x45f/0x460` = `TXDFE 2`), which is why `0x5208001c` read `0`
post-mortem:

- **Descriptor pair framing:** `d0` previously set `burst_end = 1`, `tail = 0x16` (`2,829` filter
  tail ticks on *both* `d0` and `d1`), and `report_en = 1` (which also overflows the 8-slot DTCM
  status ring after 8 bursts), while `d1[35]` copied `d0`'s sample count instead of `0`. Matching
  stock multi-descriptor bursts: `d0` now sets `burst_start = 1, burst_end = 0, tail = 0,
  report_en = 0`, and `d1` carries `burst_end = 1, tail = 0x16, sample_cnt = 0` (`0x2a << 18`).
- **Drain tail & tick-accurate hold:** Increased `AR8030_S2_TXDFE_TAIL_TICKS` from `1,024` to
  `8,192` ticks (`66.7 µs` = 1 OFDM symbol; `25,600` samples $\to$ `221,184` ticks = `1.800 ms <=
  2.000 ms`), and extended `l1c_bridge.c` `k_hold_desc` + `AFE_TX 2` power hold until both the
  subframe counter and `burst_end_lin` (`req_bb28 + total_rfc_ticks + 4,096`) have elapsed.
- **Missed 2-sf idle window (`shot 1`):** `l1c_bridge.c` now expires an armed one-shot cleanly with
  `status = 0xe0000018` (`arm_magic = 0`) on any callback once `cur_sf` passes `target_sf + 1`, and
  records `req_bb28` (`req=` in `tx-cal`) for direct deadline verification.

## Round-3 Bench Results & Fixes (2026-12-19, CH 15, gain 0x80, `--no-lock`)

Round-2 build on hardware: `tx-probe` passed on `TXDFE 2`; `--burst=1024 --wait=2` 5/5 alive; but full
25,600-sample bursts still asserted `0x400/0x460` (= `TXDFE 2` error) on the 2nd–4th shot, with
`TXDFE2 +0x44` (`pend`) stuck at `0x000c000d` / `0x00060007` and `+0x68` stepping `2 → 4 → 6`.

Root cause (stock `FUN_000056b4`, file `0x400`): `desc[1][31:28]` is the **symbol-size code**, and
`6` means 2048-sample symbols (20 MHz / 30.72 MS/s). At 15.36 MS/s it must be **`5` (1024 samples)**.
With `6` every burst consumed only half its samples, so TXDFE stalled mid-burst (`pend` = half the
symbols) and the leftover descriptors overflowed the FIFO a few bursts later. Fixes:

- `desc[1]` and the L1C `d1` flush descriptor use code `5`; `d1[35]` carries a 1-symbol count and the
  `d0` seq tag.
- Post-START waits in the RFC program are pure waits (`0x0000ffff` + remainder), then `STOP` and a
  `0x383c0028` all-lanes-RX restore (no mid-burst `0x3880` re-strobe).
- `ar8030_s2_build_txdfe_desc()` keeps `burst_start = burst_end = 1` and `tail = 0x16` on `d0`.

Result: **12/12 full-length 1.667 ms bursts, `splices ok=12 err=0`, no L1C assert** (also 5/5 on
`--ant-rx=0` and `--ant-rx=2`). `tx-cal` now prints the capture-wide peak (`cap_pk`) when no onset is
found.

Still open:

1. **No sustained leakage yet.** Without an RFIC strobe the captures show nothing at the burst. With
   `--tx-strobe=26,2e` (guess for the bank-0 `0x7d → 0x7c` latch that stock `FUN_7301b1fe` writes
   after `0x20 = 1` / `0x28 = 1`; the real register numbers are in DTCM `0x200015ea`, not in the
   static image), 4 of 5 shots show a repeatable 17–18 dB peak at +7…+9 µs on `ant 0`. It is a
   short transient, not a 1.67 ms tone, so the onset detector (3 blocks above threshold) does not
   trigger. Next step: read `0x200015ea..0x20001602` live (`CMD_RF_PROBE` / `read_shm` via AXI alias
   `0x712015ea`) to get the exact 5G TX latch registers.
2. `--tx-strobe=26,2e` with `--burst=1024` killed stock on shot 1 with `assert 0x250/0x69b` (RXDFE
   module). Keep the strobe opt-in until (1) is resolved.
3. `tx-probe` now reports `INCOMPLETE` (`tag=0x00`, `afe_off=0`) after the symbol-size fix, while the
   DMA itself completes (`sts_wptr` advances, FSM back to `0x5501`, RX continuity passes). The probe's
   tag/AFE checks need re-deriving for the 2-descriptor flow.
4. Stock's own self-TX program (`FUN_7301bdde`) asserts AFE GPIO `0x3c..0x3f` (`0x2389/8b/8d/8f0001`)
   before TX and gates RX lanes with `0x3800000a | rx_mask << 18` during the burst; worth mirroring
   once leakage is confirmed.

## Round-4 Resolution: Live Over-the-Air 5.8 GHz TX & Calibration (2026-12-19)

Five hardware root causes blocked sustained over-the-air RF modulation in Round 3; all five were
isolated and verified live on Goggles 3 (`zv902`, CH 15 `5839 MHz`, Band-4 min gain `0x87`):

1. **TXDFE DMA SHARERAM Bank (`0x732e0000` → `0x73100000`):** Digital polarity-flip tests proved
   TXDFE hardware DMA only addresses the `0x73100000..0x731fffff` 1 MiB bank (`0x732e0000` read
   stale bus data). Moved the two 100 KiB TX slots into stock's quiet 2-slot TX DMA region
   `0x73100000` / `0x7311e000` (`contract.json` `tx_buf_base` / `tx_slot0_base` / `tx_slot1_base`).
2. **Goggles 3 2T4R Lane Routing (`TXDFE 0 + AFE_TX 0 + SPI 0` + Bank-1 FEM `0x57`):** Live DTCM
   tables (`0x200015e0`, `0x200000c0`) and `G3_LANE_MAP` confirmed `RFIC 0` (`SPI 0`) pairs with
   `TXDFE 0` (`0x52081000`), `AFE_TX 0` (`0x48059400`), and Bank-1 5.8 GHz external FEM (`0x5200c814`:
   Ch0 TX = `0x57`, RX restore = `0x4b`, `+19.7 dB` verified OTA PA gain), while `RFIC 1` (`ant 2..3`)
   stays in unmuted 5.8 GHz RX during `RFIC 0` TX.
3. **RFIC 0 5.8 GHz TX SPI Sequence:** Live register table dump confirmed Bank-0 TX latches
   `0x21`/`0x29`, gain `0x25`/`0x2d`, PA route `0x24`/`0x2c = 0x0b`, and front-end enable
   `0x11 = 0x4b, 0x10 = 0x06` (followed by `0x21 = 0x60 → 0x7d → 0x7c`); writing `0x10 = 0x00`
   before TX muted the 5 GHz front-end completely.
4. **TXDFE 15.36 MS/s Interpolation & 12-Bit Full-Scale Scaling:** `w[1][27:24]` must equal
   `popcount(~hb_byp_mask)` (`4` for `hb = 0x0f`, 4× half-band = `16×` interpolation from `15.36 MS/s`
   to the `245.76 MHz` DAC) with `w[1][31:28] = 6` (`1024`-sample chunks) and `w[16][8:0] = 0x80`
   (`0 dB` unity). TXDFE SHARERAM DMA samples are 12-bit signed (`[-2048..+2047]`); updated
   `fpvdroid_reply.c` default `target_rms` from `3000` to `500` (clamped `±2047`) so OFDM peaks
   never wrap modulo 4096.
5. **Calibrated `rfc_start_latency_ticks = 125740`:** 16/16 consecutive full-length `1.667 ms`
   (`25,600`-sample) over-the-air bursts on `ant 3` (`splices ok=16 err=0`, `pend=0`, `fsm=2a655501`,
   `41 dB` single-sideband image rejection) measured `125,740` ticks (`±0.6 µs` across waits
   `4..118,597` ticks, slope `-0.000066 µs/tick`). Verified both `+250 kHz` tone and real
   `fpvDROID bind.bin[0]` OFDM bursts over the air on `ant 3`, plus `tx-probe` (`PASSED`) and
   `join --free-run` (`1,412` fires, `0` watchdog trips, `0` RX overruns).

## Bench Verification Sequence

```sh
# 1. Verify TXDFE 0 + AFE_TX 0 DMA self-test (RF OFF, sts_wptr advances, tag == 0x5a, I/Q non-zero)
fpvos_view tx-probe

# 2. Full 25,600-sample (1.667 ms) live 5.8 GHz OTA bursts on RFIC 0 + FEM 0x57 -> received on RFIC 1 ant 3
fpvos_view tx-cal --live-tx --no-lock --shots=8

# 3. Verify real fpvDROID bind.bin[0] OFDM burst over the air
fpvos_view tx-cal --live-tx --no-lock --assets=/data/local/tmp/fpvos/fpvdroid --shots=5 --env

# 4. DRYRUN per-cycle scheduler stress test
fpvos_view join --assets=/data/local/tmp/fpvos/fpvdroid --free-run --seconds=8
```

## Round 5: `assert(0x250, 0x69b)` under sustained live TX (2026-12-19)

**Symptom:** live scheduled TX killed stock L1C after 8..1,171 replies, with `0x250/0x69b` or a silent
stall. Dry runs never did.

**Cause:** the mid-burst "quiet hold" from Round 1 replaced non-idle stock RFC programs with a stub that
starts with `0x383c0028`. That word is the strobe that starts a 1 ms RXDFE slot on all four lanes, and
non-idle stock programs do not carry exactly one:

| Stock program | RXDFE start strobes | Effect of the stub |
|---|---|---|
| 6 words: `27 92100000 0a 10000000 1 1` (RFIC 1 gain SPI only) | 0 | extra start mid-slot |
| 13 words: `383c0028 ffff 383ce001 ...` | 2 (this slot and the next) | next slot never starts |

Post-mortem ring dumps showed either one RXDFE report tag missing on all four lanes, or no reports
after a given tag. `0x69b` is raised when a report's tag differs from the expected sequence id.

**Isolation** (CH 15, gain `0x80`, `--free-run --seconds=3`, about 500 replies per run): unmodified
6 of 8 runs died; gate + SPI + FEM without TXDFE or hold 0 of 4; full live TX without the stub 0 of 4
(one of those lost the USB bridge at the final stop command, after all replies had been sent).

**Fix:** `l1c_bridge.c` always chains stock requests untouched. Each request gets its own TP (16, round
robin), so the in-flight TX program is not overwritten. `stock_mid` counts stock programs that ran
during a burst. A 13-word stock program also writes the Bank-1 FEM, so it can cut the PA for the rest
of that one reply.
