# Architecture

fpvos receives **fpvOS / Open8030** air units (Artosyn AR8030: Caddx Ascent, BETAFPV P1) directly on the DJI Goggles 3
(`zv902`, fw `01.00.1600`). The goggles' own Sparrow2 radio receives and transmits, and the goggles' Linux SoC decodes
and shows the video. There is no external receiver, and nothing is written to `/system`, `/vendor` or the radio's flash.

What works today, how to run it and what is open: [status.md](status.md).

## What runs where

```text
Sparrow2 radio (volatile RAM, stock O4 restored on exit)
  L1C (M7)            l1c_fpvos.c: runs the RF, timed TX, fills the IQ dump ring
                      (ant 0/1 are off while our reply is on air)
  our DSP image       fetches each 1 ms block of the IQ dump ring, finds the air unit in it, adds up
                      antennas 0 and 1 (`--no-both`: takes the one of `--ant=`),
                      mixes and resamples 11.2 -> 5.6 MS/s; once linked, also cuts out
                      the burst's symbols, transforms (FFT) and equalises them, and corrects
                      the errors (LDPC) at every rate
                      and makes the symbols of our replies
  AP (M7)             ap_fpvos.c: USB bulk both ways, DSP jobs, follows the bursts, runs the replies,
                      chooses the rate and the width, asks for what was lost again and for a
                      keyframe when it stays lost
        |  internal USB bulk
Goggles Linux SoC, fpvos_view
  fpvos_rx.c          burst timing, packets from the corrected bits (3 worker threads); all of
                      the demodulation and correction until the DSP does it
  fpvos_join.c        links, says what the replies are to say, keyframe requests for the decoder
  fpvos_reply.c       a reply's coding; fpvos_link.h: what it says
  ar8030_stream.c     H.265 records -> access units
  video_out.c         VC8000D hardware decoder -> video plane
```

- `channels.c` is the channel list, opened from the menu. It runs `fpvos_view session`, which runs `fpvos_view join`, the
  part that links to an air unit (below).
- `fpvos.so` in `dji_glasses` adds the FPVOS row to Select Aircraft, fits DJI's UI to a session, shows the OSD and looks
  after the radio when a session cannot (below). Telemetry is parsed
  (`ar8030_osd.c`) but not shown yet.
- `ap_fpvos.c`, `l1c_fpvos.c` and the DSP image are described in [dsp/README.md](../dsp/README.md).

### Session

`fpvos_session.c` is a supervisor with `join --session` as its child. Two processes, because the hardware decoder cannot
be closed within one, and a crash of the receiver must not leave our firmware on the radio.

- **Lock.** `run/fpvos/view.lock` is held by the supervisor and, inherited, by the child. So it is free only when neither
  runs. The bench commands that use the radio take it too. None of them starts while Analog, OpenOFDM or
  Raven (the mod, or the standalone one) holds its own lock, or while `run/fpvos/flying` says that an O4 aircraft is armed.
  None of the three looks at our lock.
- **Air unit away.** `join` ends after 5 s without a burst, or 30 s without a first one, and is started again, which
  loads the radio anew. After 4 failures of the radio in a row, or crashes, the session gives up.
- **Start and stop.** The FPVOS row (`aircraft.c`) starts the last channel, or opens the channel list while a session runs;
  it has the tick meanwhile.
  Choosing another aircraft writes `run/fpvos/leave`, on which the supervisor ends the session; so does the list before
  it starts another channel. Another mod's row is held back then, because that mod would take the radio before it is
  back: it has to be chosen again. The channel is kept in `fpvos.conf` in the data directory.
- **Pairing.** `session --pair` answers any air unit in pairing mode, with the pairing flag set, until that one took us and left
  pairing mode; from then on as with any paired one. Air units pair on CH 15 only. Its row on the mod's page has
  to stay behind Channels (`priority`): the Select Aircraft row opens the first one. We pair with an address made from the
  goggles' chip serial (`fpvos_ground.h`), so it is the same after our files are gone; a `pair` file from before keeps its own.
- **Screen.** DJI's UI stays, without what it shows of an O4 link, and the goggles stay awake (`stock_osd.c`). All
  buttons are DJI's, BACK too, as with Analog: a session ends from Select Aircraft only.
- **Recording.** The Record button leads to the goggles' own recorder (`record.c`), which ends with the session.
- **Recovery.** `run/fpvos/radio` holds the boot id from before the radio is loaded until DJI's firmware is back. The
  supervisor restores the radio after a child that crashed. If the supervisor is killed, the child gets SIGTERM; if both
  are, `guard.c` in the preload finds the file without the lock and runs `fpvos_view stock`, up to three times.
- **Status and log.** Home's row, and the line at the top of the channel list, are `run/fpvos/status`. The log is `run/fpvos/fpvos.log`, emptied at 256 KB.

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
stop coming the receiver orders samples again. All this is only the way in: it lasts until symbol 0's signs are known. They follow from
the air unit's address (`fpvos_rx_use_air()`), so that is the first packet that tells it, or our `pair` file.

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
and decodes the word as both halves of a pair. The host makes the tables from the bit order below and writes
them to the radio's RAM at start (`fpvos_rx_maps()`), in two pieces: `dsp_maps_base`, and `dsp_maps2_base` for MCS 10 and the base rates.
A soft value is limited to the size of an outer point of its symbol: a strong tone must not outvote many weak ones.

The DSP reads the rate from each burst's header: 12 of its bits differ between the five faster rates. It adds up their
soft values with each rate's signs and takes the largest sum (`ar8030_rate_marks`, sent with the order). With noise
added it never chose wrongly while any data still got through. So a change of rate costs no block.

The base rates differ from MCS 6 in only 2 of those bits, and from each other in 2 more, too few for the weak signals they
are for. So the DSP looks at all tones of the block instead (`soft_rate()`), each time and whatever the header says:

- What is on I, less the pilots' share, against what is on Q. At the faster rates it is at most 1.03 times as much, in noise
  as in recordings; at MCS 0 at least 1.08 times down to an SNR of -3 dB. Over 17/16 is MCS 0.
- If there is more on I at all, the sum of the tones' two halves against their difference: 1.9 times at MCS -1 at -5 dB,
  else at most 1.1 times. Over 5/4 is MCS -1.

A slot then has 3 KB on USB: the bits with the failing checks of each code word, and 256 bytes of numbers. The ARM does not
try again: a word the DSP did not get right is lost.

**Following the bursts.** The numbers are sums the DSP makes in passing: the pilots of each symbol, the channel's turn from
tone to tone, its level, and how well the header fits. The AP bridge works out from them how late the burst was and what is
left of the carrier offset (`fpvos_track.h`, integers only), and moves the window, the period and the DSP's table of turns
for the next burst. The host starts it once with a position, a period and an offset. The receiver gets the same numbers and
runs the same code, for its own rhythm and the signal display.

The replies go with the bursts. The host works out the first one's time; the bridge notes how long after a burst that is and
from then on sets the replies' clock itself, every 128 bursts. Until then the host compares with its own rhythm once a second and
corrects a difference over 0.5 us; after that it leaves the clock to the bridge.

**Wide links** (the setting "Max bandwidth"; `join --width=auto:MAX`, or `10`, `20`, `40` for just that one; our own L1C only). A second program in the DSP's image (`build_fpvos_burst.py`, one file per width) takes a burst
symbol by symbol straight out of the ring as the samples arrive, not in blocks of 1 ms: at 44.8 MS/s the ring holds 2 ms, and a burst is 1.35.
It works at the radio's rate, with a transform of 1,024 or 2,048 points, corrects two pairs of code words a job, and `ar8030_burst.c` is the same in C.

- *Two programs, one image.* Both lie in program memory from the start on: the 5 MHz one from 0x2c0, the wide one from 0x20000 (its loader runs first and
  goes on to the other's). Data memory is not enough for both. So job 9 of either fetches the other's constants from the image, which stays in SHARERAM, and starts
  it: no reset, no loading of code. If the DSP does not answer, the bridge starts it anew, which ends in the 5 MHz program.
- *Memory.* The wide program's part of the image, the tables of the code words' cells and the slots for USB lie at `dsp_burst_base` to 0x73278000, which the radio does not
  use: `join` compares the image and the tables with what it wrote at the end of every run. The ring and the 5 MHz program's part and tables stay where they were.
  Symbol 0 in the image is one air unit's (`FPVOS_BURST_ID_BUILT`): `join` writes the real one's over it ahead of its first order for a width.
- *The change-over.* The bridge asks the air unit for the width and gives itself the order (`FPVOS_BURST_ORDER`, `fpvos_loop_policy()`). When two bursts in a row are
  missing, the air unit has changed: the bridge stops the replies, has the DSP go over to the other program, sets the radio's rate, and measures where the
  ring's pointer is against the radio's clock. Data flows again 0.1 s after the request.
- *Bursts* (`fpvos_wide.h`). The bridge looks for the edge in power, every 4,096 samples and then closer. Symbol 0 comes 31/16 of a transform later: before it
  there is a pattern of period 512 samples (at 11.2 MS/s) that we make no use of. From then on position, period and carrier follow the DSP's numbers,
  as at 5 MHz. The antennas' offsets and noise are measured ahead of each burst, their weights in its header.
- *The channel within a burst.* The header gives it once; at 20 MHz that is 2.4 ms before the last symbol. From there on it follows the pilots (`follow()` in
  `ar8030_burst.c`, `emit_follow()` on the DSP): each data symbol's pilots, over the sum of all, say how far the channel is off; that is smoothed over 7
  pilots and a 16th, a quarter or half of it taken over before the symbol is used, by how much the smoothing leaves (noise leaves little). A symbol with too
  little signal changes nothing. The program for 20 and 40 MHz always does it (`fpvos_burst_follows()`), that for 10 MHz cannot. By the simulator it is about 5,100 of a data
  symbol's 22,150 packets, some 120,000 a burst, which is what 7 or 8 correction passes take at 40 MHz. A symbol should take the DSP 33 to 42 us with fetching it at
  40 MHz (from the packets; not measured on the goggles), and one comes every 48.6. If it falls behind, the ring holds 2 ms.
- *What the air unit's transmitter does to the signal* (`fpvos_bend.h`, 20 and 40 MHz). Two things, neither for one unit in particular:
  - At full power its amplifier squashes the peaks. The DSP undoes it sample by sample on the antennas' sum, before the transform. It also sums up |x|^2
    and |x|^4 of two data symbols, and out of these the AP makes the curve for the next burst; below a threshold nothing is touched.
  - Its phase moves within a symbol, by whatever gets into its oscillator (a camera's lines, motor controllers). That puts a part of each tone on the
    tones beside it, the same part everywhere. At MCS 6, 8 and 10 the DSP decides a symbol's points, finds the parts in what is off (12 tones to each side at
    20 MHz, 8 at 40, so up to 131 and 175 kHz) and takes them off, before the soft values are made (`emit_still()`, in C `ar8030_burst_still()`). No frequency
    is looked for and nothing is carried from symbol to symbol. Without such a movement, or with little signal, it changes next to nothing.
- *The carrier within a burst* (`fpvos_sway`). Shaken in flight, it can move by 1 kHz and more within a burst. A symbol's pilots put its turn right, but
  not the tones that then run into each other. So the bridge measures it from symbol to symbol and gives the DSP a new table of turns for each job; the DSP's
  program is the same. The header's two BPSK symbols, squared, show it up to 2.5 kHz either way; if it is more than 400 Hz off there, the header is read once more.
  A burst judged by its neighbouring symbols alone moves the carrier a little at most, and one that leaps counts as good only when the next one agrees.
- *The header's angle.* At 10, 20 and 40 MHz all three header symbols are turned by 33.6 degrees against the pilots (191 recorded bursts), at 5 MHz none is (385). Until
  2026-12-25 only symbol 0 was turned back. The three then fitted each other only just, and not at all with the carrier 300 to 600 Hz higher than thought.
- *Half a symbol early.* Symbol 0 is on the even tones only, so it repeats after half a transform, and the pattern before it goes on like it: it fits
  half a symbol early as well, and so do position and carrier. The odd tones are turned round there. Pilots are on odd tones in every other
  symbol or so: if neighbours disagree in sign, the tracker moves on by half a transform (`fpvos_wide_look()`).
- *Gain.* The bridge posts it to the L1C once the burst is over and looks for the answer later. The L1C takes no command while a reply is on
  its way, up to 2.6 ms; waiting for it cost a half burst, and waiting for the DSP to be done left a gain that was too high as it was.
- *Order of work* (`burst_step()`): samples first, they do not wait; then the replies' symbols; then the code words, with as many passes as there is time
  for until the ring goes over the second half, or the next burst comes.
- *Replies.* The period is the width's, 4,233.64 us at 40 MHz. They follow symbol 0 as at 5 MHz, 40 us later at 20 MHz and 1,271 us sooner at 40.
- *From one width to another.* 20 and 40 MHz have one program. With an order for the other one, three missing bursts mean that the air unit has gone there: the
  bridge sets the radio's rate and looks for the edge. If it finds nothing for 120 ms it looks at the width before, and so on in turn.
- *Without a gap.* The air unit never repeats the first burst at the new width, so a missed one is lost. It announces the change: in the last two bursts
  at the old width fixed tones of the header are turned round (`fpvos_wide_says()`; 6 at 5 MHz, 32 at 20 and 40; seen in 28 of 28 changes). After the second
  the bridge stops the replies and changes over in the pause. The frames come later by a fixed time from then on (`fpvos_wide_stops()`), so it knows the
  place (`fpvos_wide_carry()`, `fpvos_track_place()`) and need not search. The place is right to 5 us mostly, but up to 92 us off were seen: a
  window next to symbol 0 tells how far it is off (`fpvos_wide_aligned()`), and the ring still has the burst. Not from 10 MHz, whose announcement is not known.
- *Back.* With the order to leave (`FPVOS_BURST_ORDER_LEAVE`) after three missing bursts, else after 0.5 s without one, or at once when the login is gone, the
  bridge goes back to the 5 MHz program, puts its table and the 5 MHz period back, and searches. It lets the DSP finish its job first: else it would not take the next, and a reset
  with the DSP's DMA under way stops the bus, and the bridge with it. The air unit is back at 5 MHz by itself after about 1 s without replies.
- *Which rates.* MCS -1, 0, 3, 5, 6 and 8 at every width. MCS 10 at 10, 20 and 40 MHz too, by a rule of its own (`fpvos_rate.h`):
  40 MHz come first, then MCS 10 after 3 s at MCS 8 that took next to no passes. That does not prove that it holds, so a step up is a trial: one lost burst ends it, and the
  next is 30 s later, then 2 and 8 minutes. Its half burst is the largest: 24 pairs, 9,216 bytes. A slot on USB has 10,240 bytes for it (`FPVOS_BURST_SLOT`), at every rate.
- *Soft values and tables.* The tables have 16 bits an entry. MCS 6 and 8 have more cells than that can count, but whether a bit is an odd one of its tone follows from
  its place in the word, so the entry only has to say the rest (`FPVOS_BURST_ODD`, `emit_high()`). At MCS 10 the six planes would be too large with every value there twice,
  as at the other rates. They are there once, the entry's highest bit says that the two words' values have to change places, and the DSP does that after the fetch.
- *Which width* (`fpvos_width.h`, run by the bridge every 50 ms; the host says how wide it may get, `FPVOS_SAY_WIDTHS`, and gives it the four packets that
  ask for a width, `FPVOS_SAY_WIDTH`, and when the replies are due at each, `FPVOS_BURST_ORDER_SHIFT`. It allows more than 5 MHz once this air unit's symbol 0 is in
  the image; the bridge reports what it wants, for the log). Up step by step, as far as the setting goes: 5 MHz, 20, 40; 10 MHz only if that is the most allowed, because it needs
  another build of the program. The rate has its own policy, the same at every width, so a weaker signal costs rate first. The measure for both is how many passes the
  error correction takes, which tells the reserve long before a block fails. To 20 MHz, beginning at MCS 3, after 1 s with enough reserve at MCS 6 or more; to 40
  after 1 s with enough at MCS 8, which is at most 0.5 passes a pair (8 a half burst; with 0.9 it went up on a middling signal and came back four times in 30 s). Down one step at a time: from 40 to 20 after 0.2 s with less than 2.5 dB left at MCS 8 and none failed.
  When half bursts fail there, the rate goes first and the width waits: 1.2 s for MCS 8 to be back (`FPVOS_WIDTH_DIP_US`), less if MCS 6 does not hold either, and not at the third
  such dip with less than 5 s from one to the next, because each breaks a picture. A dip that is over leaves no block behind. From 20 to 5
  when not even MCS 0 has held for 0.5 s, or when most of 1 s failed and the rate stayed the same all the same (the air unit does not hear our requests). A step that did not
  hold is left alone for 2 s, and twice as long, up to 32 s, if it fails again within a minute of being tried again. After every step down, once the narrower link is there, the bridge asks for a keyframe.
  While the width changes, the rates' policy (`fpvos_rate.h`) and the modem's quick step down rest, and nothing lost then counts against a rate.
  Pairing takes 5 MHz and the host's search; once the air unit has taken us the modem searches by itself and the width goes up as in any session.
- *Whether it is back.* The base rates come at 5 MHz whatever width the air unit is set to, so they do not tell. After a return the bridge goes on asking for
  5 MHz until 8 half bursts at MCS 3 or up have come right (`fpvos_width_owes()`). Else the first faster burst is a wide one again and nothing but the base rates works.
- *The setting* is read once a second. A change to or from 10 MHz ends the receiver, and the session starts it again; any other is made while linked.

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

The replies are made on the modem, one per cycle, and no samples go there over USB.

- **The host** decides what they say (`fpvos_link.h`) and codes it (`fpvos_reply.c`): 672 bytes, the tones' signs. It sends that
  only when it changes, or as "this one 8 times" for a command. `join_say()` sends one order at a time.
- **The AP bridge** runs the loop (`fpvos_reply_loop.h`): picks the message, puts the packet number in, has the DSP make the
  symbols, marks the slot ready, up to two replies ahead. All of the coding is linear, so a bit of the number turns over the same
  signs in every message. The host sends these 8 patterns once, and another 8 for packets with a command, whose header is longer and
  has a checksum of its own. So the bridge encodes nothing. A rate request is in the header and works the same way: for each rate one
  pattern that makes a reply ask for it and one that makes it name it, each for packets with and without a command (28, sent once).
  The four packets that ask for a width are sent once as well, and the bridge puts one in when it wants another width.
- **The DSP** makes a symbol a job (op 6, 7,526 packets, about 12 us): 216 tones, a 512-point transform, the carrier's turn, the
  prefix. Jobs that short fit between those of the receive blocks. Preamble and training symbol stay the same; the host puts them
  into both slots when the air unit is known (`fpvos_reply_layout.h`).
- **The transmitter** plays the samples at the air interface's own 5.6 MS/s. Its resampler (TXDFE word 12) does the rest.

Orders are numbered, and the bridge reports the last one it took; the host sends an order again after 10 ms. They carry a checksum:
a damaged one stays in use, and spoilt every other reply for a whole run. The host sends one USB transfer at a time, because
the stock driver on the AP mixes up lengths when a short packet comes right behind a long one.

The L1C fires one slot per cycle from the measured period and anchor (`fpvos_tx_sched.h`) and stops 200 ms after the
host's last heartbeat. Every RFC program enforces cold-switching order (SPDT moves only while the FEM PA is off; RFIC TX
turns off before the FEM leaves TX) and ends with TX off (`fpvos_sched_desc_safe()`). Before live TX is permitted, L1C
validates the goggles' own staged stock calibration tables (`pwr.bin`, `rf_nvram.bin`, `amt.bin`) and live `scp.img` PA/die
thermistors in volatile RAM, runs the stock Band 3/4/5 power solver (`fpvos_tx_pwr.h`), applies a 100 ms ≤35% duty-cycle
guard and automatic thermal throttle/cutoff, and optionally runs zero-emission PA-OFF internal-loopback TX LO/IQMC
calibration (`fpvos_tx_cal.c`). Full details and verification steps: [tx_power_and_cal.md](tx_power_and_cal.md). Nothing of
this is on the CP, which does not run.

5.8 GHz TX on this board is TXDFE lane 2 + AFE_TX 2 + the RFIC on RFC SPI port 1. Radio registers, RFC words, assert
codes and the TX bring-up history are in the separate Sparrow2 manual (`s2-docs`, chapters 6, 7, 13 and 19).

## Air interface

Sources: [fpvDROID](https://github.com/apoorv1in/fpvDROID), [Open8030](https://github.com/gehee/Open8030),
[fpvOS](https://github.com/gehee/fpvOS) and our own captures. The 5 MHz and 2.5 MHz modes were received here; the 10, 20 and
40 MHz ones with `join --width=` ("Wide links" above).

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
| 8 | 16-QAM | ~1,700 | rate 3/4, matrix B, interleaver of MCS 6 |
| 10 | 64-QAM | ~2,280 | rate 2/3, matrix A |

The code is the QC-LDPC of IEEE 802.16e (`n = 2304`, `z = 96`; `ar8030_ldpc.c`). A block has 1 (MCS -1), 2 (MCS 0),
4 (MCS 3, 5) 8 (MCS 6, 8) or 12 (MCS 10) code words. Two sequences lie on top of them, the same at every rate and in every burst:

- **Symbol 0** is a fixed +/-1 pattern on every other tone (216). It is the air unit's: the distance of two shift registers is
  `(1361 - 1024 * id) % 2047`, `id` being the XOR of its 4 address bytes, and 0 as long as it has no link (`fpvos_burst_sym0()`, all widths; exact for two
  units). So it changes at the login. From samples the receiver learns it from the first burst whose data are right and settles every later burst's sign
  with it (coherence ~0.99; another pattern gives < 0.2).
- **Tone signs**, `x^11 + x^9 + 1` along the carriers (DC counted), one carrier later with each data symbol. They turn the
  sign of both bits of a tone; the in-phase one is inverted on even symbols. The amplitude bits of 16-QAM and 64-QAM have none.
- **Data scrambler**, `x^15 + x + 1` over the block's data bits in order. Relative to the parity bits, the data bits are
  sent inverted.

All checks of a received block come out at zero with this, nothing is learned.

**Bit order** (`ar8030_interleaver`). Exact for all 34,560 places of MCS -1, 0, 3 and 6. Take the places on air in steps of
one bit (MCS -1, 0) or of a tone's 2 or 4 bits (MCS 3 and 5, 6 and 8), in rows of 48 steps (24 at MCS -1). Step `k` of row `r` is at

`T = (start(r) + 27 * k) % 96`, with `u = 34 + 8 * (r / 8) - r % 8` and `start = u + 48 * (u % 3 != 1)`,

`T` in 96ths of the block. Which third of which code word a bit belongs to is `T / 16`, `T / 8` or `T / 4` for MCS 0, 3, 6. The
bit within the third comes from one list of 768, the same for all rates, entered at `place % 768`, shifted by a multiple of
48 for each bit of a tone. At MCS 10 (6 bits a tone) it is `(6 T + 15 - v) / 16`, `v` being the sixteenth of a third that the
list's entry belongs to. 64-QAM's bits are the sign, `size < 4` and `|size - 4| < 2`, with sizes 1, 3, 5, 7. At MCS -1 `start = u + 24 * (u % 3 + 1)` and `T` counts half steps. The list was taken from recordings;
no rule for it was found (not a quadratic, not linear over GF(2), not a shift register), except that the last 4 of its 16
rows by `T % 16` hold all bits with `(bit / 4) % 4 == 3`.

**Tones.** Each of the 24 data symbols has 384 data tones, 24 pilots and 24 empty tones, the same at every rate
(`ar8030_gen_pilots_5m()`). The base rates put one bit on each data tone, on the pilots' axis. The ARM receives them one
carrier lower and turned by 45 degrees, so that I is the bit and Q its inverse, which also tells them from the other rates.
The ARM decodes a base-rate burst whose beginning is missing if one of its halves is whole; a faster one needs its header.

**10 MHz** (`ar8030_rx_wide.c`). The same symbols with twice the tones: 768 data tones, 48 pilots, 48 empty ones. The pilots' signs start 96
places on in their sequence, not 144. The data tones' signs are the same sequence at `(tone - symbol) % 2047`, the tone counted from
DC. The scrambler and codes are the same. Half a burst has 16 code words at MCS 6 and 8 (2,304 and 3,456 bytes) and 24 at MCS 10 (4,608 bytes, six parts).
In the bit order `u = 34 + 8 * (r / 16) - (r % 16) / 2`, `start = u + 48 * (r % 2)`, and the list is entered five rows further on with every
step. 27 tones of header symbol 1 tell the rates apart (`ar8030_marks_10m`).
- *Asking for it:* internal command 9 on payload port 0 with one byte, 2 for 5 MHz, 3 for 10, 4 for 20, 5 for 40. The rate is kept. kestrel-air's own
  command `0x24` does nothing there: the radio refuses it from its host.
- *The change* comes about 40 ms later. The bursts then begin 150 us later in the cycle, and the replies, unchanged themselves, have to follow. Without
  them the air unit drops the link after about 1 s and is back at 5 MHz.
- *Samples:* the radio's filter follows its rate. At 11.2 MS/s it ends at +-3.5 MHz, at 15.36 at +-4.7, just wide enough.
- The radio's own DC falls on tone 45 or so and spoils its neighbours; the three nearest are better left out.

**20 MHz** (`ar8030_rx_wide.c` too; from recordings at MCS 6 and 8). Twice the tones again: 2,048 + 128 samples a symbol at 22.4 MS/s, 1,536 data tones,
96 pilots, 96 empty. The pilots' signs start at 0 (5 MHz: 144, 10 MHz: 96), the data tones' at `(tone - symbol - 432) % 2047`. Half a burst has 32 code
words, 4,608 bytes in eight parts of 576. In the bit order `u = 34 + 8 * (r / 32) - (r % 32) / 4`, `start = u + 48 * (r % 2)`, `T` is the third
itself, and the list is entered three rows further on with every step (times the four bits of a tone; 7, 11 or 15 would do the same). The burst is as
long as at 5 MHz and begins ~110 us later in the cycle. At MCS 8 the order is the same, the code is rate 3/4 matrix B, and half a burst is 6,912 bytes
in four parts of 1,728. 56 tones of header symbol 1 tell the rates apart (`ar8030_marks_20m`).

**The other rates at 10, 20 and 40 MHz** (`ar8030_interleaver_wide()`; recordings of 2026-12-25, 781 of 781 bursts right with every checksum: all rates at
20 MHz, MCS 3, 8 and 10 at 40, all but 6 at 10). With `held` bits a tone (1 at MCS 0, 2 at 3 and 5, 4 at 6 and 8, 6 at 10) half a burst has `4 * held` code words at
10 MHz and `8 * held` at 20 and 40. `u`, `start` and the list are as above; the list is entered 5 rows on with every step at 10 MHz, 15 at the others, times `held`. Which
third a bit belongs to is its rank by `T` among all that have the same place in a third; at MCS 10 two may be alike, and the later one is first.
MCS -1 is MCS 0 at half the width, each bit on two tones: the upper half of a symbol's data tones repeats the lower. The base rates come as wide as the others
and have their bit on I only. A part is 576 bytes at rate 1/2, 1,728 at 3/4, 768 at 2/3. MCS 4 and 7 come if asked for and fit the same rule; Open8030 does not use them, nor do we.

**40 MHz** (`ar8030_rx_wide.c`; from recordings at MCS 6 and 8). The 20 MHz signal played twice as fast, in every respect: 2,048 + 128 samples a
symbol at 44.8 MS/s, a burst of 1.35 ms, the same tones, signs, bit order, parts and header marks. The cycle is shorter, 4,233.64 us instead of
5,633.96, because the downlink's window shrinks from 3,000 to 1,600 us.

**Block contents**, big-endian unless noted. MCS 6 has two parts of 576 bytes, MCS 10 three of 768, every other rate one (MCS 8: 1,728):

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
After a damaged or lost block the packets behind it wait for the good copy, at most 5 blocks (14 ms at 20 MHz), and it goes in its place (`fpvos_order.h`); a
damaged one is used only if none comes. A gap in the numbers alone holds nothing up. `mended=` in join's status line counts the copies used.
The data stays with the host: the DSP leaves the bits 16 to a word in rows, and taking a block of up to 55,000 of them apart is more than the
bridge's loop has time for between two replies. The bridge reads the packet's header only, some 200 bits, and keeps count by the numbers
(`fpvos_lost.h`, wide links only): which have come whole and which are worth asking for again. It also counts what it takes for given up when the host stops waiting, for the log only: the count
is too high (45 in the first session, with 3 damaged pictures).

### Uplink (5 MHz mode, slot 0)

- 5.6 MS/s, N = 512: 4 periods of a 128-sample pattern, the training symbol twice without a prefix, 14 BPSK symbols with a prefix
  of 32 (2 header, 12 data) x 216 tones (-108..-1, 1..108). 1,634 us long, starting 3,303 us after the air unit's burst onset.
- **Training symbol.** Bit `c` of a Gold sequence is `X1[(1627 - id + c) % 2047] ^ X2[(1627 + c) % 2047]`: `x^11` registers
  that start with 1, 0, 0, ..., X1 with the terms 3, 6, 9, 11 back, X2 with 9, 11. The uplink uses bits 216..431. **`id` is
  the XOR of the air unit's 4 address bytes.** Exact for two units. The downlink's symbol 0 is bits 0..215, inverted, with
  `id` 0 while the air unit has no link. The first pattern is the same for both units.
- **Signs.** Each tone is multiplied by the downlink's sequence at `(tone - symbol + 218) % 2047`; pilots then carry 0.
- **Data block.** 144 bytes: length, 2 zero bytes, sequence number << 4, the packet, zeros, CRC-16/XMODEM. It has the downlink's
  scrambler, and the parity bits are sent inverted.
- **Layout (5 MHz).** 14 BPSK symbols of 216 tones: 2 header, 12 data. Counting tones with the DC gap, the pilots are at
  `tone % 9 == 8 - 3 * (symbol % 3)`. The data is one rate-1/2 word (`n = 2304`) with the interleaver of downlink MCS -1.
  The header is a rate-1/2 word of `n = 576` with 96 information bits: 28 PHY bits (4 of them the low bits of the packet number),
  a 52-bit control message and CRC-16/XMODEM. The other 192 data bits are not sent; for the parity they count as 0, 1, 0, 1, ...
  The parity is sent inverted, as the data's. All 159 distinct headers recorded fit. Of the PHY bits, 9 and 10 are set in
  connected replies.
- **Header order** (`k_header_at`). Taken from recordings, no rule found but `code bit % 4 == 3 - place % 4`, which the data's list
  of 768 follows too. 256 of the 384 places are certain; the others hold bits that were alike in every header recorded. So
  **a PHY bit that never changed in a recording cannot be sent the other way yet**.
- **First pattern** (`k_short`). 57 complex tones from recordings of two receivers; no sequence behind them was found.
- **Rate request.** The receiver chooses the downlink rate. The control message is 7 bytes (low nibble of the last only):
  checksum, `command | ttl << 4`, `length << 1`, payload. Command 3 with TTL 31 and payload `00, 0xc0 | (MCS + 2)` asks
  for a rate, `f3 05 00 c8` for MCS 6. It is repeated until the rate arrives; then the command goes to 0 and the rest
  stays. About half of a real receiver's connected headers carry two 24-bit numbers there instead, and flags in the last
  nibble (`8` none, `e` the second, `f` both). The second stays within some 200 counts from reply to reply: probably ranging. We send none.
- **Choosing the rate** (`fpvos_rate.h`), the same at every width; `join --mcs=` can hold one rate or set a maximum. The AP does it
  (`fpvos_reply_loop.h`), from the DSP's report of each half burst, and puts the request into its replies itself. The host only says who decides
  (`FPVOS_SAY_POLICY`: automatic or one rate, the highest, linked or not); the AP reports the rate it wants and the one that comes. **Up** as soon as the correction's passes show 1 dB
  more than the next rate needs, after 0.3 s at the least. **Down** one step when 1 in 8 of 24 half bursts failed; when 3 in 4 fail for 0.15 s, to MCS 3 at once. Both
  every 50 ms (`fpvos_loop_policy()`). From MCS 3 to 10 it is quicker than that, half burst by half burst (`fpvos_loop_half()`):
  the AP averages the correction passes of about 8 of them. At 3 a pair (2.5 at MCS 10), or
  after two or three failed half bursts in a row, it asks for the next lower rate in the next three replies and counts it in its telemetry. What still fails
  at the rate it has just left does not count against the lower one. It
  then leaves the higher one alone for 1 s, twice as long each time it fails again, up to 32; not so when the passes show plenty in reserve, because then it was a gap in the signal and not the rate. Unless it failed within 0.8 s of the step up: then it waits 1, 2, 4, at most 8 s whatever the passes say, because short disturbances break blocks at the higher rate and hardly show in the passes of the lower one. **On a wide link** it is more careful, because every lost half burst there is a broken picture: MCS 5 is left out both ways; three single failures, each within 1.5 s of the one before, count as well; two among 64 half bursts are still no reason, as single bursts get lost whole whatever the rate (not at MCS 10); the first wait is 4 s; a rate has to hold for 12 s before that is forgotten; and "plenty" is a quarter of the passes, not half. A half burst at a base rate never counts for the quick step, failed or not: the air unit is down already.
- **Two phases:** a login (report state 1, slot 8), then connected replies (state 2, slot 0). An idle air unit ignores
  connected replies, and a state-1 reply on a live link makes it drop the link. So we log in only while it broadcasts that it
  has no link and serves our address, and go on as connected once it gives slot 0 to our address.
- **The login's rate.** A real receiver sends its login with a code of half the rate (the upper 96 data tones repeat the
  lower 96); its interleaver is not known. We send it like a connected reply, and the P1 takes that.
- **Packet numbers in the headers.** The uplink header has the low 4 bits of the reply's own packet number (all of ~95 different
  replies). The downlink's has the low 4 bits of the burst's first packet number: over 497 clean bursts each of them is a linear
  combination of the header's bits. The second packet was number + 1 in 487 of them, + 2 in 4; how the header says so is not
  known, nor is its code (symbol 1 is half pilots, about 300 coded bits).
- **How a receiver says that a packet is missing is not known.** The other 24 PHY bits of the uplink header have two values in all
  ~1,100 recorded replies, one in the login and one afterwards. So it is a flag that says "fine" in every recording, or a
  reply that arrives counts as an answer. A run in which every other reply was spoilt fits both: the air unit then sent about
  one packet per cycle twice. The bridge makes use of that on a wide link (`fpvos_again.h`): the reply to a burst that could not be read has been ordered already,
  so its header is blanked while it is on the air, at most 8 times in a row. Not for a damaged block whose number has come whole already, nor when the copy
  could no longer come within the 5 blocks the host waits. The P1's radio is set to repeat a packet up to 100 times.
  **What it repeats** (in flight, 2026-12-25): the second half of the burst before the one whose reply is missing, and that one's first half, in the next burst. So for a lost first half
  the reply to its own burst is spoilt, for a second half the reply to the next burst. The reply is spoilt 2,600 to 3,500 us after the burst's begin, just before its
  header goes out; at 40 MHz, where the reply follows the burst 1,311 us sooner, so much sooner too. Until 2026-12-25 it was not, and at 40 MHz nothing ever came again.

### Higher layers

- **MAC** (`open8030_mac.c`): `0x58` envelope with CRC-16/XMODEM, 16-byte uplink report, `0x4a` internal commands.
- **Video** (`ar8030_stream.c`): H.265 Annex B in `0x80` records with a 42-byte header, checksums and an
  `ee 29 55 9f` trailer.
- **OSD and telemetry** (`ar8030_osd.c`): `FE A5` packets; type 2 is a 53x20 MSP DisplayPort screen, type 5 the air
  unit's temperature, power, standby state, and whether its encoder runs or holds the video back. The log has them once a second (`air=`).
- **Commands to the air unit** (`ar8030_osd.c`): `FE A5` + CRC-32C; keyframe `0x20`, power `0x22`, standby `0x23`,
  width `0x24`, rate strategy `0x25`, start video `0x28`. They go to payload port 3. After a login we send start video, then a
  keyframe request, each in 8 replies in a row with one message number; later only keyframe requests. If no video comes for
  1 s on a link, both are sent again: when all 8 replies are lost the air unit sends idle packets and nothing else.
- **Who asks for a keyframe.** The host for what the decoder sees: a damaged or missing picture, a queue it had to empty, no picture at all.
  The bridge for what the link shows (`fpvos_reply_loop.h`): a gap in the signal
  that is over, a narrower link that has come. It says so in 8 replies in a row and reports the count; the host then gives it the packet for the next one
  (`FPVOS_SAY_WIDTH` with `FPVOS_SAY_KEY`), because the air unit takes a command once by its message number, and holds its own request for the same damage back.
- **The air unit's power** (`fpvos_air.h`): kestrel-air sends at 13 dBm until its flight controller reports armed, unless its
  setting (`0x23`) is off, and disarmed and hot (from 95 C until under 87 C) also then. Type 5 says about 4 times a second whether it does,
  type 4 every 2 s what is set. In a session we ask for the mod's settings when the reports name others, 3 times at most. Going to low
  power or leaving it is shown in DJI's own message box (`stock_osd_say()`), below any message of DJI's.
