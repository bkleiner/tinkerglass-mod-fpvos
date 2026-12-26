# Transmit Power Control, Calibration, and RF Safety

This document describes how `fpvos` reproduces the stock DJI Goggles 3 Sparrow2 5.8 GHz transmit power limits, factory calibration reuse, live thermal protection, cold-switching RF safety, and zero-emission internal-loopback TX IQ/LO calibration entirely in volatile RAM.

## Design principles

1. **Volatile RAM only, zero proprietary blobs in git:** No DJI firmware images, `pwr.bin`, `rf_nvram.bin`, or `amt.bin` dumps are ever committed. All calibration tables are read read-only from the goggles' own partitions at boot and staged into volatile Sparrow2 SHARERAM. Nothing is ever written to `/system`, `/vendor`, or `/cali`.
2. **Stock parity as the safety boundary:** Rather than relying on an uncalibrated static RFIC register clamp (`0x15`), L1C runs the same regulatory table lookup, unit-specific factory calibration interpolation, temperature compensation curve, resonator/LPF tuning, and cold-switching sequence as DJI's stock O4 L1C firmware. Operating inside the stock calibration envelope keeps the external PA, SPDT switches, and spectral mask inside the certified operating area without requiring invasive RF hardware modifications.
3. **Fail-closed calibration and thermal gates:** Live TX is strictly refused if any of the three on-device calibration blobs fails structural validation, if the factory calibration bit (`amt[8] & 0x80`) is unset, if the channel is marked forbidden (`0x9c`) in `pwr.bin`, or if any live `scp.img` thermistor reading is invalid or over limit.
4. **L1C-authoritative gain control:** The host never programs RFIC TX gain codes above the legacy `0x15` cap in host-built RFC SPI buffers. Both AP (`ap_fpvos.c`) and L1C (`l1c_fpvos.c`) enforce `gain <= 0x15` on host-supplied SPI programs; only L1C overwrites Bank-0 `0x17`/`0x3f` (in its local stack copy) and TXDFE `d[16]` with the stock-solved `(rfic_tx_gain, txdfe_dig_gain)` right before firing.

---

## 1. Volatile calibration staging & region auto-detection

During volatile radio boot (`service/s2_loader.c`), the host stages three read-only stock blobs into their stock Sparrow2 SHARERAM addresses (declared in `contract.json` → `gen/tg_fpvos_contract.h`):

| Blob | Device source | Volatile SHARERAM | Size staged | Role |
|---|---|---|---|---|
| `pwr.bin` (active region slice) | Firmware partition (`+0x160 + region * 8192`) | `0x73000000` | 8 KiB | Per-region, per-mode, per-channel regulatory caps & `0x9c` forbidden-channel lockouts |
| `rf_nvram.bin` | Calibration partition | `0x73002800` | 10 KiB | Antenna path offsets (`+0x000c`), 79-entry monotonic RFIC+TXDFE gain LUTs (`+0x0914`), 23-point PA temperature compensation curves (`+0x12fc`) |
| `amt.bin` | Calibration partition | `0x73005000` | 24 KiB | Per-unit factory calibration flag (`+0x0008`), frequency calibration grid (`+0x0d28`/`+0x1138`/`+0x1390`), calibration reference temperatures (`+0x009c`) |

### Regulatory region detection

With `--region=auto` (the default for `join`, `tx-cal`, and `tx-safe`), `s2_detect_region_block()` determines the active `pwr.bin` region block on-device:

1. Reads the two-letter ISO country code from on-device `cp_nvram.bin` (`+0x52`, after the `0x50`-byte `SDRH` header and 2-byte prefix), if readable and valid ASCII.
2. Falls back to Android system properties (`persist.dji.country_code`, `dji.country_code`, `ro.boot.country_code`, `persist.sys.country`).
3. Maps explicit FCC jurisdictions (`US`, `CA`, `PR`) to region block `0` (FCC); **all other or unknown values safely default to region block `1` (CE, `+12.5 dBm` cap)**.

Users can explicitly select a region block on the CLI (`--region=auto|ce|fcc|0..14`), which stages the corresponding 8 KiB slice into volatile SHARERAM (`0x73000000`) via `CMD_WRITE_SHM` before calling `CMD_TX_PWR INIT`.

---

## 2. Stock-faithful TX power solver (`include/fpvos_tx_pwr.h`)

`fpvos_tx_pwr_solve()` is pure freestanding C (zero libc, zero floating-point, zero 64-bit division) shared between L1C (`dsp/m7/l1c/txdfe.c`), host tools, and host unit tests (`test/fpvos_tx_pwr_test.c`). For each target `(freq_khz, ant_idx, pwr_mode, mimo_2tx, papr_backoff_hdb, req_pwr_hdb)`:

1. **Topology & band validation:** Restricts 5.8 GHz TX strictly to `ant_idx ∈ {0, 1, 2, 3}` (rejecting RX-only antennas) and frequencies inside Band 3 (`5470–5724 MHz`), Band 4 (`5725–5874 MHz`), or Band 5 (`5875–5924 MHz`). Maps `ANT0/2 → RFIC1 Ch0 / TXDFE Lane 2 / FEM#0 (0x14)` and `ANT1/3 → RFIC1 Ch1 / TXDFE Lane 3 / FEM#1 (0xa0)`, with SPDT Bank 2 `0x02` (ANT0/1 fold-up) or `0x01` (ANT2/3 forehead).
2. **Regulatory ceiling & forbidden-channel lockout:** Looks up `pwr.bin[band_off + mode * band_nch + ch_idx]` in 0.5 dB steps. Any `0x9c` (`-100` = `-50 dBm`) sentinel or `< -20` entry hard-rejects with `FPVOS_TX_REJ_FORBIDDEN_CH`.
3. **Dynamic safety backoffs & caps:** Applies stock MIMO `-3.0 dB` (`-6` hdb), live thermal throttle `-6.0 dB` (`-12` hdb), and `min(req_pwr_hdb, user_cap_hdb, pwr_bin_cap_hdb)`.
4. **Unit calibration & temperature compensation:**
   - Subtracts `rf_nvram.bin` antenna path offset (signed Q2 quarter-dB `/ 2`) and waveform PAPR backoff.
   - Computes base gain index `idx = 70 - r7`.
   - Linearly interpolates the unit's `amt.bin` per-antenna frequency calibration curve (`idx += amt_trim`).
   - Looks up the 23-point `rf_nvram.bin` PA temperature compensation curve for `ΔT = live_pa_temp - amt_cal_temp` (`idx -= tcomp`).
   - Clamps `idx` strictly to `[0..78]` and reads `(rfic_tx_gain = entry & 0xff, dig_shift = entry >> 28)` from the 79-entry `rf_nvram.bin` LUT (`txdfe_dig_gain = 0x80 >> dig_shift`).

### Closed-loop dynamic TX power control (`include/fpvos_tx_tpc.h`)

`fpvos_view join --live-tx` defaults to **`--tx-power=auto`**, which runs a freestanding 5 Hz closed-loop TDD transmit power controller (`fpvos_tx_tpc_step()`) bounded strictly by the stock L1C safety envelope:

- **Reciprocal 5.8 GHz TDD path-loss estimation:** Downlink (air → goggles) and uplink (goggles → air) share the same 5.8 GHz channel ~3 ms apart. Combining the air unit's reported TSSI TX power (`ar8030_air_report.dbm`), the active antenna's RFIC RX AGC attenuation (`gain_tlm` in 2 dB steps), and burst RX power relative to `FPVOS_GAIN_TARGET` estimates live path loss without requiring any air-unit firmware changes.
- **Target margin & asymmetric dynamics:** Targets ~−55 dBm received at the air unit (>35 dB fade margin above AR8030 5 MHz uplink sensitivity). Uses asymmetric EWMA smoothing and slew rates so moving out, head turns, fades, or link loss boost rapidly (`+3..+6 dB` per 200 ms tick), while close-range step-down requires a 2.0 s link-up hold-off, 1.0 s sustained ≥3.0 dB excess margin, 99%+ block quality, and steps down gently at `−1.0 dB` per 500 ms (`−2 dB/s`) down to `--tx-min=2.0` dBm. A 5.0 dB deadband (`+2.0 dB` up, `−3.0 dB` down) prevents power hunting on normal multipath ripple.
- **Zero-disruption live updates (`S2_DUPLEX_OP_TXPWR`):** Power updates travel over the duplex bulk-OUT channel to AP (`ap_fpvos.c`), which posts `FPVOS_L1C_CMD_TX_PWR_SET` asynchronously between bursts. When frequency, TX antenna, and TX LPF are unchanged, L1C skips RFIC SPI0 resonator/LPF writes and re-solves `(rfic_tx_gain, txdfe_dig_gain)` in ~3 µs against `pwr.bin`, `rf_nvram.bin`, `amt.bin`, and live `scp.img` temperatures; the very next burst fires with the new calibrated gain.
- **Live slot telemetry:** AP mirrors L1C's solved TX power, gain index, RFIC byte, PA0/PA1/Die temperatures, thermal flags, and duty-cycle reject counter into every duplex slot (`S2_FIQ_TXPWR0_OFF..S2_FIQ_TXFLAG_OFF`), printed every second in `join` (`tx=+...dBm(i.../0x...) PA=...`).
- **Fixed override & bounds:** Pass `--tx-power=DBM` (e.g. `--tx-power=10`) to disable dynamic TPC and hold a fixed calibrated level, `--tx-min=DBM` (default `+2.0 dBm`) to adjust the TPC floor, or `--tx-cap=DBM` to set a ceiling below `pwr.bin`. L1C independently hard-clamps every request against `pwr.bin`, `--tx-cap`, live thermal throttle/cutoff, and the 35% duty-cycle guard.

---

## 3. Live `scp.img` thermal protection & duty-cycle guard

Stock `scp.img` runs continuously on the Sparrow2 SCP core and updates live thermistors in shared SRAM:

- `0x61000540` (`int16_t`, °C): RFIC1/FEM ch0 PA thermistor
- `0x61000544` (`int16_t`, °C): RFIC1/FEM ch1 PA thermistor
- `0x61000714` (`int16_t`, 0.1 °C): Sparrow2 SoC die TSEN

L1C polls these sensors at 10 Hz (`dsp/m7/l1c_fpvos.c`) and re-checks them before every live TX fire:

| Condition | Action in L1C |
|---|---|
| Any sensor reads `0` or out of physical range (`PA ∉ (-40, 140) °C`, `Die ∉ (-40, 140) °C`) | Marked invalid → immediate hard thermal cutoff (`FPVOS_TX_REJ_THERMAL_TRIP`) |
| `PA0 ≥ 80 °C` or `PA1 ≥ 80 °C` or `Die ≥ 90.0 °C` | Automatic `-6.0 dB` thermal throttle + live gain re-solve |
| `PA0 ≥ 85 °C` or `PA1 ≥ 85 °C` or `Die ≥ 95.0 °C` | Hard TX lockout: disables TX scheduler, writes `RF_GPIO_BANK1 = 0x00` (all FEM PAs off), powers down TXDFE |

Additionally, L1C maintains a **100 ms sliding-window TX duty-cycle guard** (`fpvos_tx_duty_*`, `TG_S2DSP_TX_DUTY_MAX_TICKS = 6,144,000` ticks = 50% of 100 ms at 122.88 MHz). Normal fpvOS uplink replies (~1.90 ms every 5.63 ms ≈ 33.6% at 5–20 MHz, and every 4.23 ms ≈ 44.7% at 40 MHz) stay under the ceiling; any scheduling bug or burst flood attempting >50% duty is blocked in L1C before RFC arming. On `HardFault_Handler`, L1C unconditionally zeros `RF_GPIO_BANK1` and powers down TXDFE before halting.

---

## 4. Cold-switching RFC sequence, TX resonator, and TX LPF

### Cold-switching order & RF GPIO IOMUX (`dsp/m7/l1c/rfic.c`, `service/ar8030_tx.c`, `include/fpvos_tx_sched.h`)

During cold boot (`rfic_hw_power_reset()`), L1C zeroes all three RF GPIO banks (`0x5200c810/c814/c818 = 0`) before enabling output drivers (`0x5200c868/c86c/c870 = 0`) and programming the full stock RF GPIO & RFIC pad IOMUX table (`0x400050d0..0x400051dc`) so external FEM PA, RX LNA, and SPDT control signals actually reach the physical Sparrow2 pins after hardware reset without power-on glitches.

To protect the external 5.8 GHz SPDT antenna switch (RF GPIO Bank 2, `0x5200c818`) and FEM PA/LNA (RF GPIO Bank 1, `0x5200c814`) from hot-switching transients or simultaneous TX+RX contention, `ar8030_s2_build_rfc_tx_prog_ex()` enforces the stock cold-switching order:

1. **Before burst:** RFIC TX-on SPI → drop FEM#0 LNA/PA (`fem1_off = fem1_rx & ~0x1c`) → wait `2.0 µs` (`250` ticks) → switch SPDT Bank 2 to TX antenna → wait `4.1 µs` (`504` ticks) → assert FEM#0 PA ON (`0x57`) → TXDFE start strobe.
2. **After burst:** TXDFE stop strobe → **RFIC TX-off SPI first** → wait `4.5 µs` (`553` ticks) → drop FEM#0 PA (`fem1_off`) → wait `2.0 µs` (`250` ticks) → switch SPDT Bank 2 back to RX → restore FEM#0 RX LNA (`0x4b`) → unmute RFIC0 RX (`rx_mute`).

`fpvos_sched_desc_safe()` is enforced in both AP (`sched_config()`) and L1C (`fpvos_l1c_tx_safety_check_ex()`) to reject any RFC descriptor sequence that:
- moves Bank 2 SPDT while Bank 1 PA is ON;
- asserts simultaneous TX+RX control bits on FEM#0 or FEM#1;
- leaves FEM PA or TXDFE ON at descriptor end; or
- exceeds the 2.000 ms hardware burst-length cap.

### TX resonator & RC-calibrated TX analog LPF (`dsp/m7/l1c/rfic.c`)

On every `CMD_TUNE` and `CMD_TX_PWR SET`, L1C programs:
- **Band 3/4/5 48-point TX resonator** (`fpvos_tx_resonator_lookup()`): RFIC1 Bank 9/2 reg `0x45`, Bank 3/8 reg `0x45`, and Bank 3/8 reg `0x41` (with stock index-45 table typo cleanly clamped).
- **RC-calibrated TX analog LPF** (`fpvos_tx_lpf_cap()`): Bank 2/3/8/9 reg `0x40` scaled from RFIC1's measured RC calibration code (`rc_port[1]`), avoiding spectral regrowth or passband droop across units.

---

## 5. Zero-emission internal-loopback TX IQMC & LO-leakage calibration

`service/fpvos_tx_cal.c` (`fpvos_tx_cal_run()`) performs per-session TX LO-leakage and 1-tap TX IQMC calibration using RFIC1's internal TX→RX loopback path with **zero RF radiation**:

- **Hard PA-OFF invariant:** `rfic_tx_loopback_enter()` forces `RF_GPIO_BANK1 = 0x00` (all external FEM PAs off), selects RFIC1's internal loopback route (`reg 0x11 = 0x4b`), and L1C reports the live `RF_GPIO_BANK1` readback in `tx_tlm.tx_lpf_cap >> 16`. `lb_burst_measure()` aborts immediately if readback is ever nonzero.
- **Phase 1 — TX LO leakage (DC offset):** Measures coherent RX DC at high (`0x46`) and low (`0x04`) internal TX gain so their difference isolates pure TX LO leakage (cancelling RX analog DC), then runs a 2×2 damped Newton solver over TXDFE `d[27]` (`dc_i`, `dc_q`).
- **Phase 2 — 1-tap TX IQMC + LO-flip separation:** Injects a +2 MHz CW tone at 27 MS/s, measures the image ratio at −2 MHz, solves `(c_phase, g_q)` via 2×2 Newton iteration, then exploits RFIC1's `/2` quadrature LO phase flip across loopback re-arms to separate TX IQ error from RX IQ floor and refine `(c_phase, g_q)`.
- **Volatile commit:** Stores `(flags, c_phase, g_q, dc_i, dc_q)` in L1C RAM (`CMD_TX_PWR CAL_SET`) and patches every live TXDFE descriptor via `fpvos_tx_desc_apply_cal()`, preserving stock TXDFE invariants (`d[19] & 0xffff0000 == 0x1fba0000`, `d[25] == 0x0007fc00`, `d[26]` mode `4` when enabled).

### Note on TXDFE `seg_div` & `tx_rms` gain staging

`fpvos` transmits 5.6 MS/s replies through 4 half-band interpolation stages (`hb_byp_mask = 0x0f`, `seg_div = 4`) with `c->tx_rms = 500.0f` (`500 / 4 = 125` effective pre-mixer RMS), which matches the linear TXDFE headroom before DAC saturation. `--tx-rms=LSB` is exposed on `join` for bench sweeps if needed.

---

## 6. Non-invasive hardware verification checklist

Because every step below keeps the goggles unmodified (no dummy loads or external RF probes required), verify in this order on the goggles:

1. **Zero-emission full safety audit (PA strictly OFF):**
   ```sh
   fpvos_view tx-safe audit
   ```
   Confirms all 5 checks pass:
   - `[audit 1/5]` `pwr.bin` + `rf_nvram.bin` + `amt.bin` staged and validated (`blobs=0x7`), live SCP thermistors valid (room temp ~25–45 °C).
   - `[audit 2/5]` Forbidden channels (`5725 MHz`, `5845 MHz`) rejected with `FORBIDDEN_CH`.
   - `[audit 3/5]` RX-only `ANT4` and out-of-band `5400 MHz` rejected (`BAD_ANT`, `BAD_FREQ`).
   - `[audit 4/5]` All 4 TX antennas × 3 channels solve cleanly with monotonic gain indices and sensible `amt_trim` / `tcomp`.
   - `[audit 5/5]` PA-OFF internal loopback TX cal converges (`IRR > 35 dB`, typically 50–65+ dB) with `RF_GPIO_BANK1 == 0x00`.

2. **Region & per-channel dry-run inspection (PA strictly OFF):**
   ```sh
   fpvos_view tx-safe solve --region=auto --freq=5839000 --ant=2 --pwr-dbm=24
   fpvos_view tx-safe solve --region=ce   --freq=5839000 --ant=2 --pwr-dbm=24
   fpvos_view tx-safe solve --region=fcc  --freq=5839000 --ant=2 --pwr-dbm=24
   ```
   Verify `ce` clamps `eff=+12.5 dBm` even when requesting `+24 dBm`, while `fcc` respects `pwr.bin`'s FCC channel cap.

3. **Staged live bring-up (monitoring live SCP PA thermistors):**
   ```sh
   # Step 1: low-power bench link (+4 dBm), confirm clean join + exit thermal telemetry
   fpvos_view join --assets=DIR --live-tx --tx-power=4 --seconds=15

   # Step 2: default calibrated link (+12.5 dBm, CE-compliant everywhere)
   fpvos_view join --assets=DIR --live-tx --seconds=30
   ```
   Confirm `join: TX power solved ...` logs at startup, `tx-cal: PA-OFF loopback ...` converges, and `join: tx-safety final PA=... Die=...` shows stable PA temperatures well below the 80 °C throttle threshold with `duty_rej=0`.

### Verified on Goggles 3 (`zv902`, fw `01.00.1600`)

- `tx-safe audit`: **5/5 PASS (`errors=0`)** — auto-detected `region=0 (cc=US)` from `cp_nvram.bin +0x52`, validated real `pwr.bin` + `rf_nvram.bin` + `amt.bin` (`blobs=0x7`), live `scp.img` sensors `PA0=54°C / PA1=52°C / Die=53.6°C`, forbidden-channel lockouts (`5725`/`5845 MHz`), RX-only/OOB rejections, 4-antenna × 3-channel solver matrix, and PA-OFF internal loopback TX cal (**IRR 28.9 → 76.6 dB, LO −40.9 → −63.0 dBc**).
- `tx-safe solve`: verified `--region=ce` hard-clamps a `+24.0 dBm` request down to `eff=+12.5 dBm` (`idx=45, rfic=0x41`), while `--region=fcc` solves `eff=+24.0 dBm` (`idx=22, rfic=0xc2`, capped by `pwr.bin` `+29.0 dBm`).
- `join --live-tx --width=auto:20 --quad --seconds=15` (paired air unit on CH 15, `+12.5 dBm` fixed, full stock RF GPIO IOMUX active): PA-OFF TX cal converged (**IRR 30.4 → 66.5 dB, LO −39.5 → −53.9 dBc**), **2,656/2,656** cold-switching uplink replies fired (`misses=0, late=0, wd=0, duty_rej=0`), 20 MHz MCS 10 (17.9 Mbps) decoded **3,794/3,794** halves and **865/865** 1080p60 pictures with 0 drops/errors, `PA=54/52°C Die=53.6°C`, and stock O4 restored cleanly on exit.
- `join --live-tx --width=auto:20 --quad --seconds=20` (default `--tx-power=auto`, FCC `region=0`): started at `+12.5 dBm` (`idx=45, rfic=0x41`), smoothly stepped down `−1 dB / 500 ms` at close range to `+6.5 dBm` (`idx=57, rfic=0x01`) with zero hunting, **3,546/3,546** cold-switching replies (`misses=0, late=0, wd=0, duty_rej=0`), **5,589/5,589** 20 MHz MCS 10 halves decoded, `PA=54/53°C Die=53.7°C`.
- `FPVOS_FADE=800:10` on `join --live-tx --width=auto:20 --quad --seconds=22` (FCC `region=0`): stepped down from `+12.5 dBm` to `+2.5 dBm` on the bench, jumped immediately `+2.5 → +8.5 → +14.5 dBm` (and up to `+17.5 dBm`, `idx=35, rfic=0x54`) during simulated deep fades, then gently stepped back down once clean (**3,901/3,901** replies, `misses=0, late=0, wd=0, duty_rej=0`, `PA=55/53°C`).
- `FPVOS_FADE=800:10` with `--region=ce` (`seconds=16`): stepped down to `+2.5 dBm` on bench, boosted rapidly on fade, and remained strictly hard-clamped at CE `+12.5 dBm` (`idx=45, rfic=0x41`, **2,838/2,838** replies, `misses=0, wd=0, duty_rej=0`).
- `join --live-tx --tx-power=10 --width=auto:20 --quad --seconds=10`: held fixed `+10.0 dBm` (`idx=50, rfic=0x11`) with zero TPC transitions (**1,772/1,772** replies, `misses=0, late=0, wd=0`, **572/572** pictures with 0 drops/errors).
