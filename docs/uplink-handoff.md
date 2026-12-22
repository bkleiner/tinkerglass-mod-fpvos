# Uplink status and handoff (2026-12-22)

**The uplink works.** The goggles (zv902, fw 01.00.1600) paired with a BETAFPV P1 AIO running fpvOS kestrel-air and
linked to it. The air unit started its 1080p60 encoder and stepped its budget from 408 to 3192 kbps. **Open: the
goggles decode no beacon and no video while linked** (`au=0 bcn=0`), so there is no picture yet.

## What was wrong

1. **Wrong TX path (about -60 dB).** This unit is L1C board profile B. 5.8 GHz TX is TXDFE lane 2 + AFE_TX 2 + the RFIC
   on RFC SPI port 1. Lane 0 / port 0 radiated leakage only: -91 dBm versus -29 dBm for the same tone. Changing only the
   lane or only the port also gives nothing. Every earlier "no effect" result was measured on leakage and is void.
2. **Wrong gain registers.** 5G TX gain is bank 0 `0x17`/`0x3f`, enable `0x16`/`0x10` (`0x3e`/`0x38`). `0x25` is RX gain.
3. **Drifting schedule.** The scheduler kept the nominal 5634.000 us cycle; the anchor word now carries the measured
   period (5633.963 us here).
4. **Wrong reply content.** See below.

## Uplink frame (5 MHz mode, slot 0)

- 5.6 MS/s, N = 512, CP = 32: 80 us preamble, 2 training symbols, 14 BPSK symbols (2 header, 12 data) x 216 tones
  (-108..-1, 1..108), 1644 us, starting 3303 us after the air unit's burst onset.
- **Preamble and training symbols differ per air unit.** Open8030 derives the PHY identity from the XOR of the air unit's
  4 address bytes. Data coding and scrambling matched between two different units.
- Data bits depend only on the message and an 8-bit sequence. The header also carries about 27 bits that change on every
  reply (probably ranging); replaying them was accepted.
- **Two phases:** a login handshake (report state 1), then connected replies (state 2). An idle air unit ignores
  connected replies. A state-1 reply on a live link makes the air unit drop it.
- fpvDROID assets: handshake = `bind.bin` 0..21 and `join.bin` 0..36; the rest are connected replies.

Consequences: fpvDROID's bodies carry another air unit's training, so they cannot reach ours as they are. A recording of
a linked receiver has the right training but no handshake.

## Working recipe

Combine the preamble/training of a real receiver recorded with **this** air unit and the data symbols of fpvDROID's
bodies, at the recorded carrier offset. This is done offline into `bind.bin.s2iq` / `join.bin.s2iq` (runtime assets,
never committed). Another air unit needs its own recording, or a generator for the identity sequence (not known yet).

```sh
fpvos_view join --assets=DIR --bind --live-tx --tx-gain=0x15 --fem2=01:02 --ant=2 --ul-us=3285 --seconds=20
fpvos_view join --assets=DIR        --live-tx --tx-gain=0x15 --fem2=01:02 --ant=2 --ul-us=3285 --seconds=16
```

`--ul-us=3285` puts most replies on air at about +3307 us: the real start is ~20 us later than the option says, because
the latency constant (125740 ticks) was calibrated on leakage. Some replies land at 3285..3297 us.
Start the bind at least 8 s after the air unit's `pairing: start`.

## Open items, in order

1. **RX decode while linked.** `rxq_ovf` grows by about 800/s of about 1000 slots/s: the RX worker in
   `service/fpvos_join.c` (`join_enqueue`, `JOIN_RXQ_LIVE`) cannot keep up, so most bursts never reach the decoder.
   The same happens receive-only (`bcn=0` on antennas 0, 1 and 3). Not yet shown to be the only cause.
2. **Rejoin drops a good link.** After 2.5 s without video and a full join pass, `fpvos_join_policy.h` restarts at reply 0,
   whose handshake makes the air unit disconnect. `--bind` loops all of `bind.bin` with the same effect (~0.6 s links).
3. Recalibrate the TX latency on lane 2, then drop the `--ul-us` workaround. Make `--fem2=01:02` the default if confirmed.
4. About 5 % of replies are late; some stock RFC programs still overlap a reply (`stock_mid`).
5. Generate the training symbols from an identity instead of a recording.

## Bench rules

Bursts at most 2 ms with unconditional TX off, gain codes `0x00..0x15`, stock O4 restored after every run, nothing
persistent on the goggles, `/system` and `/vendor` never written.
