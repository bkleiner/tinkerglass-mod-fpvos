# Architecture

fpvos receives **fpvOS / Open8030** air units (Artosyn AR8030: Caddx Ascent, BETAFPV P1) directly on the DJI Goggles 3
(`zv902`, fw `01.00.1600`). The goggles' own Sparrow2 radio receives and transmits, and the goggles' Linux SoC decodes
and shows the video. There is no external receiver, and nothing is written to `/system`, `/vendor` or the radio's flash.

What works today, how to run it and what is open: [status.md](status.md).

## What runs where

```text
Sparrow2 radio (volatile RAM, stock O4 restored on exit)
  stock L1C (M7)      keeps running the RF; l1c_bridge.c hooks it for timed TX and RX blocks
                      (ant 0/1 are off while our reply is on air)
  our DSP image       fetches each 1 ms block of the IQ dump ring, picks the antenna
                      (or adds up antennas 0 and 1, `--both`),
                      mixes and resamples 11.2 -> 5.6 MS/s; once linked, also cuts out
                      the burst's symbols, transforms (FFT) and equalises them, and corrects
                      the errors (LDPC) at every rate
  AP (M7)             ap_bridge.c: USB bulk both ways, DSP jobs, TX slot writes
        |  internal USB bulk
Goggles Linux SoC, fpvos_view
  fpvos_rx.c          burst timing, packets from the corrected bits (3 worker threads); all of
                      the demodulation and correction until the DSP does it
  fpvos_join.c        handshake, one uplink reply per cycle, keyframe requests
  ar8030_stream.c     H.265 records -> access units
  video_out.c         VC8000D hardware decoder -> video plane
```

- `channels.c` is the channel list, opened from the menu. It runs `fpvos_view session`, which runs `fpvos_view join`, the
  part that links to an air unit (below).
- `fpvos.so` in `dji_glasses` adds the FPVOS row to Select Aircraft, fits DJI's UI to a session, shows the OSD and looks
  after the radio when a session cannot (below). Telemetry is parsed
  (`ar8030_osd.c`) but not shown yet.
- `ap_bridge.c`, `l1c_bridge.c` and the DSP image are described in [dsp/README.md](../dsp/README.md).

### Session

`fpvos_session.c` is a supervisor with `join --session` as its child. Two processes, because the hardware decoder cannot
be closed within one, and a crash of the receiver must not leave our firmware on the radio.

- **Lock.** `run/fpvos/view.lock` is held by the supervisor and, inherited, by the child. So it is free only when neither
  runs. The bench commands that use the radio take it too. None of them starts while Analog or OpenOFDM holds its own
  lock, or while `run/fpvos/flying` says that an O4 aircraft is armed. Analog and OpenOFDM do not look at our lock.
- **Air unit away.** `join` ends after 5 s without a burst, or 30 s without a first one, and is started again, which
  loads the radio anew. After 4 failures of the radio in a row, or crashes, the session gives up.
- **Start and stop.** The FPVOS row (`aircraft.c`) starts the last channel, or opens the channel list while a session runs;
  it has the tick meanwhile.
  Choosing another aircraft writes `run/fpvos/leave`, on which the supervisor ends the session; so does the list before
  it starts another channel. Another mod's row is held back then, because that mod would take the radio before it is
  back: it has to be chosen again. The channel is kept in `fpvos.conf` in the data directory.
- **Pairing.** `session --pair` answers with the bind replies until the air unit was linked and lost, then with the usual
  ones.
- **Screen.** DJI's UI stays, without what it shows of an O4 link, and the goggles stay awake (`stock_osd.c`). The lease
  claims BACK: it ends the session unless a menu is open. While the radio loads there is no lease yet, and BACK is DJI's.
- **Recording.** The Record button leads to the goggles' own recorder (`record.c`), which ends with the session.
- **Recovery.** `run/fpvos/radio` holds the boot id from before the radio is loaded until DJI's firmware is back. The
  supervisor restores the radio after a child that crashed. If the supervisor is killed, the child gets SIGTERM; if both
  are, `guard.c` in the preload finds the file without the lock and runs `fpvos_view stock`, up to three times.
- **Status and log.** Home's row is `run/fpvos/status`. The log is `run/fpvos/fpvos.log`, emptied at 256 KB.

### Receive path

`join` holds the stock channel search, because the search closes the receiver for 8 ms at irregular times, ~7 % of the
time. The hold freezes the RXDFE banks, so samples come from the radio's IQ dump ring instead. Once the rhythm is locked,
bursts are cut out where they are due: our own uplink is stronger than the downlink and would mislead an energy detector.

**Symbols from the DSP.** The DSP cannot look for a burst, and need not: symbol 0 lies within ~1 sample of where the rhythm
puts it, and the carrier offset moves by ~0.002 tones between bursts. After 8 bursts on the rhythm the receiver sends the
position, the period and a table that takes out the offset (`fpvos_rx_next_order()`). The bridge works out which symbols
end in each 1 ms block (`fpvos_bins_sched.h`) and has the DSP transform just those. The slot then carries up to 11 x 512
bins instead of 5,600 samples. Without samples there are no cyclic prefixes to compare, so the pilots tell how late a
burst was and what is left of the carrier offset (`ar8030_pilot_drift_5m()`), and the next order follows them. When bursts
stop coming the receiver orders samples again. All this is only the way in: it lasts until symbol 0's signs are known, a
fraction of a second.

**Soft values on the DSP.** Once symbol 0's signs are known too, the DSP goes on (`ar8030_slot_soft()` is its arithmetic
in C). Symbol 0 gives a first channel, that tells the signs of the two header symbols, and all three, smoothed over 11
tones, give the channel used for the burst. A data symbol is multiplied by its conjugate, then by that of the pilots' sum.
There is no division: the products are already the right soft values up to one factor a burst, and a symbol that fades
counts less by itself. At the faster rates I and Q are a bit each (16-QAM: another by their size), at the base rates a tone
has a single bit, on I.

The air unit has two symbols 0, one while it idles and one for a link: the same tones, unrelated signs. The receiver
learns them from bursts it has decoded and gives the DSP the last two it knew. The DSP tries the ones that were right last.
If the header does not come out clearly on I, it tries the others too and keeps the better (`soft_header()`). After 8 bursts
without a single right code word the receiver goes back to symbols and learns anew.

**Corrected bits from the DSP.** The DSP also corrects a block as soon as its 12 symbols are there
(`words_kernel.py`; `ar8030_slot_words()` is the step in C). It needs to know which soft value belongs
where in a code word. Word `w` and word `w + words/2` use the same tones and bits, six symbols apart, so one table serves
such a pair and the decoder works on both at once. MCS -1 has one word a block, each bit on two tones: the DSP adds the two
and decodes the word as both halves of a pair. The tables come from the interleavers in the assets, so the host writes
them to the radio's RAM at start (`fpvos_rx_maps()`).
A soft value is limited to the size of an outer point of its symbol: a strong tone must not outvote many weak ones.

The DSP reads the rate from each burst's header: 12 of its bits differ between the three faster rates. It adds up their
soft values with each rate's signs and takes the largest sum (`rate_marks()`, sent with the order). With noise
added it never chose wrongly while any data still got through. So a change of rate costs no block.

The base rates differ from MCS 6 in only 2 of those bits, and from each other in 2 more, too few for the weak signals they
are for. So the DSP looks at all tones of the block instead (`soft_rate()`), each time and whatever the header says:

- What is on I, less the pilots' share, against what is on Q. At the faster rates it is at most 1.03 times as much, in noise
  as in recordings; at MCS 0 at least 1.08 times down to an SNR of -3 dB. Over 17/16 is MCS 0.
- If there is more on I at all, the sum of the tones' two halves against their difference: 1.9 times at MCS -1 at -5 dB,
  else at most 1.1 times. Over 5/4 is MCS -1.

A slot then has 2 KB on USB: the bits with the failing checks of each code word, and 256 bytes of numbers. The ARM does not
try again: a word the DSP did not get right is lost.

**Following the bursts.** The numbers are sums the DSP makes in passing: the pilots of each symbol, the channel's turn from
tone to tone, its level, and how well the header fits. The AP bridge works out from them how late the burst was and what is
left of the carrier offset (`fpvos_track.h`, integers only), and moves the window, the period and the DSP's table of turns
for the next burst. The host starts it once with a position, a period and an offset. The receiver gets the same numbers and
runs the same code, for its own rhythm and the signal display.

The replies go with the bursts. The host works out the first one's time; the bridge notes how long after a burst that is and
from then on sets the replies' clock itself, every 128 bursts. The host still compares with its own rhythm once a second and
would correct a difference over 0.5 us.

**Blocks finished unseen.** `ring_next()` dates a block by the subframe in which the write pointer is seen inside it. A poll
for a reply's data takes up to 2.7 ms, so it has to count back over blocks it did not see. When it cannot tell the time it
must look again at once. It must not sleep: a tick is as long as a block and locked to it, so the pointer is at the same
place each time.

### OSD

DJI's own DisplayPort overlay draws it, so tinkerglass's `osd_fonts` and the goggles' FC type setting apply. Seen on
the goggles over live video, with a Betaflight font.

- `fpvos_view join` sends every screen as a datagram to `run/fpvos/osd.sock` (`fpvos_osd_link.c`), at most once a second
  while nothing changes.
- A thread of the preload (`osd_feed.c`) calls `DisplayPortProcess` (`libapp_util.so`) with the events an O4 air unit
  would cause: heartbeat, clear, writes of up to 32 characters, draw. It queues the picture for the UI thread itself.
- The overlay is a view in DJI's OSD, so with the first screen the GUI lease goes from alpha 0 to 255. `stock_osd.c`
  gives the O4 parts of the OSD opacity 0, drops the two "connecting" notifications and puts off sleep. The buttons
  work DJI's UI meanwhile.
- After 3 s without a message, or at the end of `join`, all of that is undone.
- The canvas layout must be HD (53x20). The UI only asks for that setting when the overlay opens, so a heartbeat goes
  first and the screen waits until the layout is known. With the other one nothing is drawn and the log says so.
- `fpvos_view osd-test [seconds]` shows a made-up screen without radio or picture.

### Transmit path

Replies are played from precomputed IQ (`*.s2iq`), because synthesis takes ~40 ms and a cycle lasts 5.6 ms. The host
writes them into two slots in radio RAM. The L1C hook fires one slot per cycle from the measured period and anchor
(`fpvos_tx_sched.h`) and stops 200 ms after the host's last heartbeat. Every RFC program that switches TX on also
switches it off.

5.8 GHz TX on this board is TXDFE lane 2 + AFE_TX 2 + the RFIC on RFC SPI port 1. Radio registers, RFC words, assert
codes and the TX bring-up history are in the separate Sparrow2 manual (`s2-docs`, chapters 6, 7, 13 and 19).

## Air interface

Sources: [fpvDROID](https://github.com/apoorv1in/fpvDROID), [Open8030](https://github.com/gehee/Open8030),
[fpvOS](https://github.com/gehee/fpvOS) and our own captures. The 5 MHz and 2.5 MHz modes were received here; the 10 MHz
mode is not implemented.

### Downlink

| | 5 MHz link | 2.5 MHz pairing mode | 10 MHz link |
|---|---:|---:|---:|
| Sample rate | 5.6 MS/s | 2.8 MS/s | 11.2 MS/s |
| Resampling from 15.36 MS/s | 35/96 | 35/192 | 35/48 |
| Offset from the radio's LO (5839.5 MHz on CH 15) | -480,062.5 Hz | -240,000 Hz | |
| FFT / cyclic prefix | 512 / 32 | 512 / 32 | 1024 / 64 |
| Used tones | 432 | 432 | 866 |
| Cycle | 5,633.9 us | 11,267.8 us | 5,633.9 us |
| Burst | 2.84 ms | ~5.24 ms | |

A burst has a preamble and 27 symbols: 1 reference, 2 BPSK header, 2 blocks of 12 data symbols.

| MCS (5 MHz) | Modulation | Bytes per block | Error correction here |
|---|---|---:|---|
| -1 | as MCS 0, the upper 192 data tones repeat the lower 192 | 116 | rate 1/2 |
| 0 | QPSK carrying each bit twice | 260 | rate 1/2 |
| 3 | QPSK | 548 | rate 1/2 |
| 5 | QPSK | 836 | rate 3/4, matrix B, interleaver of MCS 3 |
| 6 | 16-QAM | 1,116 | rate 1/2 |

The code is the QC-LDPC of IEEE 802.16e (`n = 2304`, `z = 96`; `ar8030_ldpc.c`). A block has 1 (MCS -1), 2 (MCS 0),
4 (MCS 3, 5) or 8 (MCS 6) code words. Two sequences lie on top of them, the same at every rate and in every burst:

- **Symbol 0** is a fixed +/-1 pattern on every other tone (216). It belongs to the pair: beacons of an unlinked air unit
  have another one. The receiver learns it from the first burst whose data are right and settles every later burst's sign
  with it (coherence ~0.99; another pattern gives < 0.2).
- **Tone signs**, `x^11 + x^9 + 1` along the carriers (DC counted), one carrier later with each data symbol. They turn the
  sign of both bits of a tone; the in-phase one is inverted on even symbols. 16-QAM's amplitude bits have none.
- **Data scrambler**, `x^15 + x + 1` over the block's data bits in order. Relative to the parity bits, the data bits are
  sent inverted.

All checks of a received block come out at zero with this, nothing is learned.

**Bit order** (bench maps `wifi*.ldpc`): one permutation of 768 positions serves all rates. It gives the tone, turned by
a multiple of 48 that depends on the rate and on `p mod 4` or `p mod 2`; the three thirds of a word follow each other
through the symbols.

**Block contents**, big-endian unless noted. MCS 6 has two parts of 576 bytes, every other rate one:

| Bytes | Content |
|---|---|
| 0..1 | length of the MAC packet |
| 2..3 | 0 |
| 4 | low four bits of the sequence number, in the upper half |
| 5.. | MAC packet (`open8030_mac_parse`): 8 bytes of header, 4 per payload, control message, payload; then zeros |
| last 2 | CRC-16/XMODEM over the part |

The second part repeats bytes 0..4 and goes on where the first ended. Payload port 3 is telemetry (`FE A5`), port 4
video. An idle packet has no payload, only the full control message. A packet sent again keeps its sequence number and
is the same byte for byte. The air unit also skips numbers now and then without any video missing; why is not known.

### Uplink (5 MHz mode, slot 0)

- 5.6 MS/s, N = 512, CP = 32: 80 us preamble, 2 training symbols, 14 BPSK symbols (2 header, 12 data) x 216 tones
  (-108..-1, 1..108). 1,644 us long, starting 3,303 us after the air unit's burst onset.
- **Preamble and training symbols differ per air unit.** Open8030 derives the PHY identity from the XOR of the air unit's
  4 address bytes; the generator is not known yet. Data coding and scrambling matched between two units.
- Data bits depend only on the message and an 8-bit sequence. The header also carries about 27 bits that change on every
  reply (probably ranging); replaying them was accepted.
- **Layout (5 MHz).** 14 BPSK symbols of 216 tones: 2 header, 12 data. Counting tones with the DC gap, the pilots are at
  `tone % 9 == 8 - 3 * (symbol % 3)`. The data is one rate-1/2 word (`n = 2304`) with the interleaver of downlink MCS -1.
  The header is a rate-1/2 word of `n = 576` shortened to 96 information bits: 28 PHY bits (5 of them a frame counter),
  a 52-bit control message and CRC-16/XMODEM. The CRC is right on all 159 distinct headers recorded.
- **Rate request.** The receiver chooses the downlink rate. The control message is 7 bytes (low nibble of the last only):
  checksum, `command | ttl << 4`, `length << 1`, payload. Command 3 with TTL 31 and payload `00, 0xc0 | (MCS + 2)` asks
  for a rate, `f3 05 00 c8` for MCS 6. It is repeated until the rate arrives; then the command goes to 0 and the rest
  stays. `join.bin` asks for MCS -1, 0, 3, 5 and 6 in replies 28, 312, 578, 702 and 845, three replies each, the last
  one also in every pass of the loop. In a logged run the received rate changed at 312, 578 and 702.
  About half of the connected headers carry something else there that is not understood.
- **Choosing the rate** (`fpvos_rate.h`): these replies are played again when another rate is wanted, and
  left out otherwise. They are ordinary status replies apart from the request. It goes by failed blocks; `join --mcs=` can hold one rate or set a maximum.
- **Two phases:** a login handshake (report state 1), then connected replies (state 2). An idle air unit ignores
  connected replies, and a state-1 reply on a live link makes it drop the link.

### fpvDROID's reply bodies

`bind.bin` (105 replies) and `join.bin` (960, then 830..959 in a loop) are bodies of 802.11n frames whose waveform
contains the uplink burst. `fpvdroid_reply.c` rebuilds the 802.11n data field (20 MHz, MCS 7, short GI), keeps the
reply's band and resamples it to the TX rate of 15.4375 MS/s. The handshake is `bind.bin` 0..21 and `join.bin` 0..36;
the rest are connected replies. They carry another air unit's training symbols, so they do not work as they are: see the
recipe in [status.md](status.md).

### Higher layers

- **MAC** (`open8030_mac.c`): `0x58` envelope with CRC-16/XMODEM, 16-byte uplink report, `0x4a` internal commands.
- **Video** (`ar8030_stream.c`): H.265 Annex B in `0x80` records with a 42-byte header, checksums and an
  `ee 29 55 9f` trailer.
- **OSD and telemetry** (`ar8030_osd.c`): `FE A5` packets; type 2 is a 53x20 MSP DisplayPort screen, type 5 the air
  unit's temperature, power and standby state.
- **Commands to the air unit** (`ar8030_osd.c`): `FE A5` + CRC-32C; keyframe `0x20`, power `0x22`, standby `0x23`,
  width `0x24`, rate strategy `0x25`, start video `0x28`. Only the keyframe request is sent today, from a prepared
  recording (`keyframe.s2iq`).
