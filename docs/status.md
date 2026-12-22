# Status (2026-12-22)

The goggles pair with a BETAFPV P1 AIO running fpvOS kestrel-air and link to it, and the link holds. The air unit steps
its rate up to MCS 6 (3192 kbps), and its video shows live on the panel at 40..50 pictures/s from 3..4 s after the start.
**Open: damaged pictures in the first seconds.** Tested with one air unit, on CH 15 (5839 MHz), on the bench.

How it works: [architecture.md](architecture.md).

## Running it

```sh
fpvos_view join --assets=DIR --bind --live-tx --tx-gain=0x15 --fem2=01:02 --ant=1 --ul-us=3285 --seconds=20  # pair
fpvos_view join --assets=DIR        --live-tx --tx-gain=0x15 --fem2=01:02 --ant=1 --ul-us=3285 --seconds=16  # link
```

- Start the pairing run at least 8 s after the air unit's `pairing: start`.
- `--ant=1`: on the bench antennas 0 and 2 clip the converter.
- `--ul-us=3285` puts most replies on air at about +3307 us. The real start is ~20 us later than the option says,
  because the latency constant (125740 ticks) was calibrated on leakage.
- The handshake is played once, then connected replies only. It is repeated only while the air unit sends idle beacons.

The assets directory is made at run time and **never committed**:

| File | Content |
|---|---|
| `bind.bin`, `join.bin` | fpvDROID's reply bodies |
| `bind.bin.s2iq`, `join.bin.s2iq` | the replies as IQ, made for **this** air unit (below) |
| `wifi.layout`, `wifi3/5/6.layout`, `wifi3/6.ldpc` | receive tables; `join` refuses to start without `wifi.layout` |
| `keyframe.s2iq` | optional: 32 connected replies that ask for a keyframe, with different message numbers |
| `wifi*.checks` | written by `join`: what the error correction learned |

The replies combine the preamble and training symbols of a real receiver recorded with this air unit and the data symbols
of fpvDROID's bodies, at the recorded carrier offset. This is done offline. Without the `.s2iq` files `join` builds them
from the bodies alone, and an air unit with another identity ignores those. Another air unit needs its own recording.

Switches for comparison: `FPVOS_RING=0` (RXDFE banks instead of the IQ dump ring), `FPVOS_DSP=0` (stock DSP firmware),
`FPVOS_DDC=0` (resample on the ARM).

## Things to know before changing the receiver

- **Speed.** MCS 6 needs about 2.2 ms of CPU per 1 ms slot on the A55, hence the worker threads.
- **Keyframes.** The handshake's keyframe requests are answered at MCS -1, which we cannot decode, and with intra refresh
  no other keyframe follows. `join` asks again every 0.5 s until a picture comes. The air unit ignores a message number
  it has seen.
- **Receive gain.** Next to the air unit the stock gain compresses its bursts. `join` sets the gain itself (antennas 0
  and 1; it settled at -12 dB) and rewrites it every 8 ms, because the stock firmware writes its own back. The level is
  taken from the middle of a burst: our own reply saturates the antenna at any gain.
- **DSP image.** The L1C must stop sending to the stock DSP before the swap, or it stops the radio within 2 ms
  (`0x232:0x24df`). The M7 compares a few words of every block and copies it itself if they differ or the DSP is late.
  A block the DSP misses arrives raw and is resampled on the ARM.
- **Damaged pictures** keep the hardware decoder busy for ~50 ms each, and it leaves their plane sizes at zero.

## Measurements

| Run | Result |
|---|---|
| ring against RXDFE banks, one 14 s run each, before resampling on the DSP | bursts missed 0.1 % / 5.0 %, replies sent 98.6 % / 93.7 %, slice records intact 91 % / 86 %, pictures complete 85 % / 74 % |
| resampling on the DSP, one 34 s run | no receive overflow, 1 of 6,197 bursts missed; about half of the first 250 pictures damaged, 7 of the ~1,800 after them |

## Open items, in order

1. **The first ~4 s.** By its own log the air unit climbs through MCS -1, 0, 3, 5 to 6 in that time. MCS 5 now has error
   correction (073e201), but no live run with it is recorded here. MCS 0 still has no bit map. Which rate the damaged
   pictures came at is not checked; `join` now prints the unverified blocks per rate (`bad=` for MCS 3, 5, 6).
2. One start of our DSP image in eight gave no sign of life; the bridge tries up to three times. Cause unknown.
3. The pairing run's new policy (handshake once) is not tried live yet.
4. Recalibrate the TX latency on lane 2, then drop the `--ul-us` workaround. Make `--fem2=01:02` the default if confirmed.
5. About 5 % of replies are late; some stock RFC programs still overlap a reply (`stock_mid`).
6. Generate the training symbols from an identity instead of a recording.
7. Move more of the demodulator into our DSP image, the FFT next.
8. Bring `join` into the menu entry, draw the OSD, and send the other commands to the air unit.

## Bench rules

- Antennas or loads on every port. Gain codes `0x00..0x15`. Bursts at most 2 ms with an unconditional TX off.
- Stock O4 restored after every run, nothing persistent on the goggles, `/system` and `/vendor` never written.
- The air unit's SoC reached 104 C without airflow and throttles until it is below 87 C: use a fan, keep runs short.
