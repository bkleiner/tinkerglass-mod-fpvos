# Uplink status and handoff (2026-12-22)

**The uplink works.** The goggles (zv902, fw 01.00.1600) paired with a BETAFPV P1 AIO running fpvOS kestrel-air and
linked to it, and the link holds. The air unit steps its rate up to MCS 6 (3192 kbps) and its video decodes on the
goggles and shows on the panel, live, since 2026-12-22: ~40..50 pictures/s from ~4 s after the start, with damage.
**Open: clean video.**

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
fpvos_view join --assets=DIR --bind --live-tx --tx-gain=0x15 --fem2=01:02 --ant=1 --ul-us=3285 --seconds=20
fpvos_view join --assets=DIR        --live-tx --tx-gain=0x15 --fem2=01:02 --ant=1 --ul-us=3285 --seconds=16
```

`--ul-us=3285` puts most replies on air at about +3307 us: the real start is ~20 us later than the option says, because
the latency constant (125740 ticks) was calibrated on leakage. Some replies land at 3285..3297 us.
Start the bind at least 8 s after the air unit's `pairing: start`.

## Receiving while linked: what kept the picture away

- **No tables.** Without `wifi*.layout` / `wifi*.ldpc` in the assets directory nothing can be decoded. `join` now refuses.
- **Overload.** On the bench antennas 0 and 2 clip the converter; antenna 1 is clean. `join` warns when bursts clip.
- **Our own uplink** is stronger than the downlink and merges with it for an energy detector. Once the rhythm is locked,
  bursts are cut out where they are due instead.
- **Jittery slot stamps** tore bursts at slot seams; slots are now placed on an exact 122,880-tick grid.
- **Speed.** MCS 6 needs about 2.2 ms of CPU per 1 ms slot on the A55, so bursts are demodulated in worker threads.
- **The keyframe.** The handshake's keyframe requests are answered at MCS -1, which we cannot decode (same tones and
  pattern as MCS 0, other bit code), and with intra refresh no other keyframe follows. `join` sends its own request
  (ground command `0x20`) once video arrives without a picture, from the optional asset `keyframe.s2iq`: 32 connected
  replies with different message numbers (the air unit ignores a number it has seen).
- **USB read late.** The chip holds ~4 ms. The reader now runs in real time with 16 ms of buffers: no slot lost in a
  500-slot recording (92 of 692 before).
- **Damaged keyframes.** Only intact slice records are used, and the picture starts on a complete keyframe, or on the
  next one with parameter sets after a damaged one.
- **Hidden pictures.** The decoder leaves the plane sizes of a damaged picture at zero; they were taken for empty
  buffers and never shown.
- **Receive gain.** Next to the air unit the stock gain compresses its bursts. `join` now sets the RFIC gain itself
  (antennas 0 and 1; `fpvos_rx_gain.h`, `DUPLEX_OP_RXGAIN`): it settled at -12 dB within the first second. The stock
  firmware writes its own gain back now and then, so ours is rewritten every 8 ms. The level is taken from the middle
  of a burst only: our own reply saturates the antenna at any gain, and earlier "overdriven" counts included it.
- **Late first picture.** The first keyframe came but was refused for one or two wrong bits: error correction first
  had to learn its check targets (24 bursts a rate). They are the same in every run, so `join` keeps them in the assets
  directory (`wifi3.checks`, `wifi6.checks`). MCS 0 and 5 have no correction at all (no bit map). Keyframes are only
  ~2 KB, so they are now asked for every 0.5 s. First picture after 3..4 s (4.5..14 s before); a 40 s run held.
- **The receiver's 8 ms pauses.** The stock search closes the receiver for 8 ms at irregular times, ~7 % of the time.
  Holding the search ends that but freezes the RXDFE banks. `join` now holds it and reads the radio's IQ dump ring
  instead (`S2_STREAM_F_RING | S2_STREAM_F_HOLD`, default with a fixed `--ant`; `FPVOS_RING=0` goes back). Blocks are
  stamped like the L1C's copy of the same samples (median difference 0.0 us), so the reply timing did not change.
- **Replies not sent.** A reply takes ~2.5 ms into the chip, and the host waited to be told that its slot was off air
  before it began. It now sends at once and the AP bridge holds the write back until the burst is over. The thread
  that prepares the replies ran at normal priority and was starved; it now goes first.
- **Damaged pictures** keep the hardware decoder busy for ~50 ms each; they are queued on a thread of their own.

- **Our own DSP image.** While the search is held the stock L1C needs nothing from its DSP, so `join` and `rx-live` now
  replace the DSP firmware with ours (`dsp/ceva/build_fpvos_dsp.py`, `assets/fpvos_dsp*.bin`; `FPVOS_DSP=0` keeps the
  stock one). It fetches each block from the ring, picks out the antenna and writes both USB buffers: 80 us instead of
  the M7's 380. The L1C hook drops the messages to the stock DSP from then on; otherwise the L1C stops the radio within
  2 ms (`0x232:0x24df`). The M7 compares a few words of every block and copies it itself if they differ or the DSP is
  late: 2 of 1,620 blocks in the very first run, not explained, none in ~40,000 since. The swap takes 0.73 ms plus 2 ms
  of waiting; the stock DSP comes back with the stock radio.
- **Resampling on the DSP.** Once linked, the image also mixes (480 kHz) and resamples to 5.6 MS/s: 130..136 us per ms, bit
  for bit what `ar8030_slot_ddc_run()` computes in C (`rx-live --ddc` compares the last block; 0 of 5,600 values differed
  in six runs). A block is then one 32 KB USB chunk instead of two. A block the DSP misses still comes raw and is
  resampled on the ARM. The lock phase stays raw, because it also looks for bind mode. `FPVOS_DDC=0` switches it off.

The handshake is played once, then connected replies only. It is repeated only while the air unit sends idle beacons:
it sent none while linked (600 slots) and about 0.3 a slot when idle.

## Open items, in order

1. Clean video. In two 14 s runs of the same build, ring against RXDFE banks: bursts missed 0.1 % / 5.0 %, replies sent
   98.6 % / 93.7 %, slice records intact 91 % / 86 %, pictures complete 85 % / 74 %. One run each, and runs differ.
   Lost records are never sent again.
2. The first ~4 s. With the DSP resampling, one 34 s run had no receive overflow (134..598 blocks lost per 14 s before) and
   missed 1 of 6,197 bursts. Of the first 250 pictures about half were damaged, of the ~1,800 after them 7.
   By its own log the air unit climbs through MCS -1, 0, 3, 5 to 6 in that time, and only 3 and 6 have an error correction
   map here. So maps for 5 and 0 are the likely cure; which rate the damaged pictures came at is not checked yet.
   One start of our DSP image in eight gave no sign of life; the bridge now tries up to three times. Cause unknown.
3. The bind run's new policy (handshake once) is not tried live yet.
4. Recalibrate the TX latency on lane 2, then drop the `--ul-us` workaround. Make `--fem2=01:02` the default if confirmed.
5. About 5 % of replies are late; some stock RFC programs still overlap a reply (`stock_mid`).
6. Generate the training symbols from an identity instead of a recording.
7. Move more of the demodulator into our DSP image: the FFT next. The toolchain and tinkerglass-mod-open-
   ofdm's kernels are in `dsp/ceva/sdk/`; `build_fpvos_dsp.py` simulates every job before it writes the image.

The air unit's SoC reached 104 C on the bench without airflow and throttles until it is below 87 C.

## Bench rules

Bursts at most 2 ms with unconditional TX off, gain codes `0x00..0x15`, stock O4 restored after every run, nothing
persistent on the goggles, `/system` and `/vendor` never written.
