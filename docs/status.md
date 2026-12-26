# Status (2026-12-23)

The goggles pair with a BETAFPV P1 AIO running fpvOS kestrel-air and link to it, and the link holds. The air unit steps
its rate up to MCS 10 (6,463 kbps), and its video shows live on the panel: the first picture within the first second, about
60 pictures/s from 3 s on. The last run of 25 s: 1,399 of 1,401 pictures complete. Runs differ: with a weak signal
(1,172 of 1,366) blocks fail at MCS 6. One start in 12 heard no air unit at all, although it was sending. Tested with one
air unit, on CH 15 (5839 MHz), on the bench.

The replies are made on the modem since 2026-12-23 ("Replies" below). The measurements in this file from before were made with
recorded ones.

How it works: [architecture.md](architecture.md).

## Running it

From the goggles: FPVOS in Select Aircraft starts the last channel; Mods > fpvOS has the channel list and, next to it, Pair. Another
aircraft in Select Aircraft ends it; BACK does not. It needs the assets below in `/data/tinkerglass/data/fpvos`
and a paired air unit.

AP and L1C run our own firmware only, since 2026-12-25. The way back to DJI's with our hooks (`ap_bridge.c`, `l1c_bridge.c`,
`FPVOS_AP_STOCK`, `FPVOS_L1C_STOCK`, `join --rxdfe-report`) is in git before that. On the bench our AP firmware linked in 14 of 14
starts with our L1C, and in 31 of 34 with DJI's. From the menu: 2 of 2, 858 and 375 pictures, none lost.

Tried on the goggles with the P1 on 2026-12-23, CH 15, next to Analog 0.7.0:

- Start from the row: video 6 to 7 s after the press. 1,202 of 1,202 pictures in one session, 1,874 of 1,874 in another.
- The row of the aircraft DJI's UI has: DJI's firmware is back about 3 s later. BACK in the channel list closes
  only the list. ANALOG chosen during a session ends it and does not start Analog.
- `kill -9` of the child: video again after about 6 s. Of the supervisor, or of both: DJI's firmware is back after about 3 s.
- DJI's menus open over the picture, without the O4 parts, and the row has the tick.

Not tried yet:

1. Air unit off and on again while the picture shows: how long until the next one (the radio is loaded anew).
2. While it waits for the air unit, ending it by the row of the aircraft DJI's UI has. (By the ANALOG row it works, and BACK does not end it.)
3. With an armed O4 aircraft, and with Analog on: it is refused, and Home says why.
4. Another aircraft than the one DJI's UI has: DJI asks and switches after the session ended.
5. Pair from its row on the mod's page. The same pairing from the bench works and goes on into the video (2026-12-24, "Pairing" below).
6. Record: the REC sign, a file on the card, and that it is closed when the session ends.
7. The row next to OPENOFDM.
8. Air unit power and Low power while disarmed: that the air unit takes them, the message, and arming, when its signal gets up to
   9 dB stronger at once. The P1 cannot pretend to be armed: it takes its flight controller, props off.

On the bench:

```sh
fpvos_view tx-safe audit                                              # zero-emission TX cal/safety audit (PA OFF)
fpvos_view join --assets=DIR --live-tx --seconds=20 --bind            # pair
fpvos_view join --assets=DIR --live-tx --seconds=16                   # link, 5 MHz (stock-calibrated +12.5 dBm default)
fpvos_view join --assets=DIR --live-tx --seconds=16 --width=auto:20   # as the menu starts it
```

- Live TX uses stock-calibrated power limits, live `scp.img` thermal protection, cold-switching RFC order, and PA-OFF
  internal-loopback TX IQMC/LO calibration ([tx_power_and_cal.md](tx_power_and_cal.md)); `--region=auto|ce|fcc|0..14`,
  `--tx-power=DBM`, `--tx-cap=DBM`, and `--no-tx-cal` override the defaults.

- Start the pairing run, then press the air unit's button. The other way round, wait 8 s after its `pairing: start`: before
  that it cannot be locked to. It pairs on CH 15 only.
- Without `--live-tx` nothing is transmitted. The other defaults are what the menu uses, but for the width.
- `--ant=1` is the default: on the bench antennas 0 and 2 clip the converter. It is what the search for the rhythm from samples listens to; once
  the DSP runs, antennas 0 and 1 are added up. `--no-both` keeps to the one.
- At 20 and 40 MHz the channel follows the pilots within a burst ("Open items"; flown at 20 and 40 MHz). There is no switch for it.
- The modem looks for the air unit itself, and again after a loss, once `pair` names it and unless pairing. An air unit switched
  on later is first found from samples, then the modem takes over. `--no-seek` leaves that to the ARM.
- `--ul-us=3285`, the default, puts most replies on air at about +3307 us. The real start is ~20 us later than the option says,
  because the latency constant (125740 ticks) was calibrated on leakage.
- It logs in only while the air unit broadcasts that it has no link.

The assets directory is made at run time and **never committed**. `join` needs no file in it; all tables are in the source:

| File | Content |
|---|---|
| `pair` | written by `join`: our address and the air unit's, as `ground e1e2e3e4` and `air ...`. Without it, and for pairing, `join` takes the address of these goggles, made from their chip's serial (`fpvos_ground.h`) |

## Replies

On air with the P1, CH 15, runs of 4 to 15 s. How they are made: architecture.md, "Transmit path".

| Replies | `fpvos_view`, % of a core | Skipped replies | USB per reply |
|---|---|---|---|
| made on the ARM at 11.2 MS/s | 57 | 7..28 of ~2,600 | 74 KB |
| made on the ARM at 5.6 MS/s | not measured | 0 and 0 | 37 KB |
| symbols on the DSP, the host starts each | not measured | 10 and 10 | 672 bytes |
| loop on the AP | 23 to 25 | 0 in 24 starts of 3 s and 3 runs of 8 to 12 s | none; ~28 orders at the start |

- The login, "took us", start video, keyframes and rate requests up to MCS 6 all work. With `--both` and through four times of
  1.5 s at the lowest gain (which loses nothing here) no reply was skipped. A restart of the stream (every 65 s) costs about 5.
- Offline: all 923 connected replies of fpvDROID's `join.bin` come out with the same signs on all 3,024 tones, and three
  waveforms correlate 0.993 to 0.994 with those the P1 accepted. The DSP's symbols are 43 dB above their error.
- Not tried: `--mcs=3`, pairing from the menu, runs of minutes.

## Pairing

With the replies made on the modem and the goggles' own address, P1, 2026-12-24: the goggles listened, the P1 went into pairing
mode (first heard with the stream running, so `SAY_BURST` works), took us at once and stayed linked for the 15 s until we
stopped, past the end of its pairing mode: 954 of 954 pictures. Then linked again with the `pair` file (583 of 583) and from an
empty directory (582 of 582). A link lost after pairing, in the same run, is only tried in the host test.

`join` chooses the air unit's rate by the failed blocks, and the modem steps down by itself (item 17). For the bench, `--mcs=auto:3` sets a maximum and `--mcs=3` (or
-1, 0, 5, 6, 8, 10) keeps one rate. Tried on the goggles: `--mcs=0` and `--mcs=-1`, 8 s
each; the air unit went there and stayed. Still to check there, with the video rate and signal strength in DJI's own OSD
elements:

1. `--mcs=3`. The air unit goes down on request: seen on 2026-12-23, from MCS 8 and from MCS 10 to 6.
2. Without `--mcs=`, from close to far and back: `join: rate:` lines, no hunting.

`osd-test` shows both elements without the radio: 1 Mbps, one more every ten seconds, and signal bars that fall by 5 % a second.
As the signal gets low, DJI's warning glows at the bottom edge, orange and then red. Stock again after it ends.

**Latency.** Once a second, and for the whole run at the end, `join` prints a `join: latency` line: `air` (capture until
the last slice is given to the air unit's radio, by its own account), `radio` (until the picture is complete here),
`decoder` and `panel` (until the display takes it; its rows follow from top to bottom). `radio` counts from the fastest
picture of the last 5..10 s, which is taken to have needed just its burst, so it and the sum are lower bounds
(`fpvos_latency.h`). At the start `video_out` prints the panel's refresh rate. `shown` at the end counts the pictures that were
really on the panel, `skipped` those for which a newer one was ready before the next refresh, by the kernel's count.

Measured on 2026-12-24 (P1, CH 15, 20 MHz, MCS 8), median of the run in ms, runs of 22 s:

| | air | radio | decoder | panel | sum | skipped |
|---|---|---|---|---|---|---|
| 1080p60, panel at 100 Hz | 23.6 | 8.9 | 2.9 | 6.1 | 41.9 | 1 to 2 % |
| 720p90 enlarged, 100 Hz | 14.9 | 6.6 | 3.6 | 4.1 | 30.6 | 12 % |
| 720p90 enlarged, DJI's 90 Hz mode (89.63 Hz) | 14.9 | 6.4 | 3.6 | 4.9 | 31.1 | 14 % |
| 720p90 enlarged, 89.997 Hz, two runs | 14.9 | 6.8 | 3.6 | 4.5 | 30.2 | 11 % and 16 % |
| 720p90 enlarged, locked to the camera, two starts, once settled | 15.5 | 6.4 | 3.7 | 5.4 | 31.8 and 32.1 | 3 % |

**Panel locked to the camera** (`fpvos_panel.h`, `panel_out.c`), on with `--video=1280x720@90`; `--free-panel` leaves it at 100 Hz,
as does any rate outside of 85 to 99. The panel gets the camera's rate, and each picture the refresh that belongs to the time
it was captured at, so every picture is on the panel the same time after its capture: the slowest of
nine in ten is within 0.2 ms of the median, against 4 to 5 ms without the lock. The refresh is chosen such that 95 % of the pictures are in time. At 90 % it is 30.1 ms
and 15 % skipped, at 80 % 28.9 ms and 19 % (`FPVOS_PANEL_PART`, `FPVOS_PANEL_LEAD` for tests).

- It locks some 5 s after the first picture (100 ms dark) and, as pictures come sooner once the link is at its full width,
  again 10 s later (20 ms dark): some 37 ms until then. After that only when the clocks have drifted apart, and never
  more often than every 30 s. The panel keeps to its timing within 3 ppm. Not tried for longer than 26 s.
- A timing must be set right after a refresh. Else the panel stays at 100 Hz now and then (7 of 16 times, 0 of 32 with the
  wait), while DJI's library and `/proc/display/timing` both report the new one. So the lock goes by the refreshes it sees.
- A timing of ours must not stay behind: DJI's player then stops the panel, and in the end the goggles restart. A guard process
  gives the panel its own back if `fpvos_view` is killed (tried with `kill -9`); by hand: `fpvos_view panel-guard < /dev/null`.
- DJI's own 90 Hz mode, 1903, is 89.63 Hz and drifts through all phases every 2.7 s.

**Video mode.** `join --video=1280x720@90` asks the air unit for that mode, up to three times, and shows nothing until it comes.
The air unit keeps the mode: `--video=1920x1080@60` brings the other one back. 1280x720 is enlarged to the whole panel by the
goggles' 2D engine (`fpvos_enlarge.h`), 2.4 ms a picture. Should that fail, the picture goes on in its own size in the middle
(for tests: `FPVOS_ENLARGE=900` fails after 900 pictures, `0` does not enlarge). There is no setting for the mode.

Recording samples: `FPVOS_JOIN_RING=FILE` keeps the last `FPVOS_JOIN_RING_N` slots (64 KB each) and writes them at the end.
With `FPVOS_JOIN_RING_BAD=10` it waits for a second in which 10 % of the blocks fail, has the DSP send samples again and
keeps the first slots from there; the DSP then goes on as before. It needs `--no-seek`: while the modem searches by itself, the
DSP is not told to go back to samples and nothing is recorded.

`FPVOS_JOIN_PROBE=MCS` (7 to 11, with `FPVOS_JOIN_RING`, `FPVOS_JOIN_RING_N=1000` and `--mcs=6`) records a rate we cannot read: after 2 s at
MCS 6 it has the DSP send samples, asks for that rate for 0.7 s and then for MCS 6 again. It turns the modem's search off. 1000 slots
are 64 MB, more than `/data` has free: let `FPVOS_JOIN_RING` be a pipe that the computer reads.
With `FPVOS_JOIN_PROBE_WIDTH=10` (then any MCS from -1 on) it asks for 10 MHz as well, for 2 s, and moves the replies 150 us for as
long. All samples of the run then come as they are, at 15.36 MS/s; the host cannot keep up with that, so pictures have errors.
`FPVOS_JOIN_PROBE_WIDTH=20` or `=40` asks for 20 or 40 MHz: the radio then runs at 22.4 or 44.8 MS/s, and the modem sends pieces of 4 or 2 ms
of one antenna in 6 slots (`S2_FIQ_WIDE`; word 11 on: filter settings and gain steps). It needs `--ant=0` or `1`.
`FPVOS_JOIN_LPF=MULT` puts another analog filter setting in for the recording (`FPVOS_L1C_LPF_*`), and `FPVOS_JOIN_OSD=1` prints the air
unit's last OSD screen at the end, which has its temperature.

`FPVOS_GAIN_RAMP=MS` turns the receive gain down by 2 dB every MS from 9 s on, to the lowest there is, for 1 s, and prints the
correction passes a half burst at each step. `passes=` in the status line is the last second's average a half burst.

## Things to know before changing the receiver

- **Speed.** MCS 6 needs about 2.2 ms of CPU per 1 ms slot on the A55, hence the worker threads.
- **Keyframes.** The login's keyframe requests are answered at MCS -1, and with intra refresh no other keyframe
  follows. If that one is lost, `join` asks again every 0.5 s until a picture comes. The air unit ignores a message number
  it has seen.
- **Receive gain.** Next to the air unit the stock gain compresses its bursts. The bridge sets the gain of antennas 0 and 1,
  each by itself, from the radio's own power reading of each ms (`include/fpvos_rx_gain.h`), only between two bursts and
  away from our reply. It rewrites it every 8 ms, because the stock firmware writes its own back. It must do so from the
  start: in one run the radio stood ~20 dB lower until the first write, for 12 s. Our reply must not be in the reading: with
  `--no-rx-mute` the gain stays at the stock value. Even with the mute, switching the receivers on again reads 62 dB at any
  gain, and when that fell between two looks the gain dropped by 10 dB every 2 s; a ms that touches our reply no longer
  counts. Since then, live: no change after the first 0.4 s (before: 16..24 in 13..22 s), MCS 6 at 0.75..0.77 correction passes.
- **DSP image.** The L1C must stop sending to the stock DSP before the swap, or it stops the radio within 2 ms
  (`0x232:0x24df`). The M7 compares a few words of every block and copies it itself if they differ or the DSP is late.
  A block the DSP misses arrives raw and is resampled on the ARM.
- **Phase jumps at the end of a burst.** The last 1..2 symbols of a base-rate burst can be turned by about 90 degrees
  (seen with our own transmitter coming on soon after; the cause is not proven). The fourth-power phase tracker cannot
  see quarter turns, so the pilots settle it. This was the cause of nearly all failed blocks at MCS 0 and -1.
- **Damaged pictures** keep the hardware decoder busy for ~50 ms each, and it leaves their plane sizes at zero. A
  picture dropped because of that damages the next ones: one run showed only every third picture for 13 s. So when the
  decoder falls behind, `join` empties its queue, asks for a keyframe and goes on with that (1.5 s at most).

## Measurements

| Run | Result |
|---|---|
| ring against RXDFE banks, one 14 s run each, before resampling on the DSP | bursts missed 0.1 % / 5.0 %, replies sent 98.6 % / 93.7 %, slice records intact 91 % / 86 %, pictures complete 85 % / 74 % |
| resampling on the DSP, one 34 s run | no receive overflow, 1 of 6,197 bursts missed; about half of the first 250 pictures damaged, 7 of the ~1,800 after them |
| all rates corrected, packets checked by CRC and number, three 20 s runs | pictures complete 1,103 of 1,114, 1,026 of 1,103, 1,086 of 1,141; slice records lost in the first 150 pictures 9, 79, 92 (before: 273 with error correction from MCS 3 up only, 55 with MCS 0 added and the gain held, one run each) |
| the same with the quarter turn of each base-rate symbol taken from the pilots, two 20 s runs | pictures complete 1,143 of 1,154 and 1,111 of 1,114; slice records lost in the first 150 pictures 0 and 0; failed base-rate blocks 2 of 1,236 and 0 of 1,228 |
| ARM load while linked at MCS 6, 10 s each | before the faster error correction and demapping 278 % of a core (400 % = all four), whole system 88 % busy; after 235 % and 83 %. The first run had the weaker signal, which costs more; on one recording the receiver went from 1.29 to 1.10 cores |
| FFT on the DSP, three runs of 14..20 s and one without for comparison | every burst received (2,383, 3,451, 2,374), DSP jobs avg 158 us, max 250 us, none late. Program 133 % of a core against 173 %, whole system 70 % against 74 %. Two of the three lost 7 and 8 slice records in the first 250 pictures, the third and the comparison none; every block received was right, so the cause is open |
| soft values from the DSP, two runs of 20 s and one without (an earlier build) | program 94 and 98 % of a core against 158 %, whole system 57 and 58 % against 72 %. In the last run every burst received (3,424), MCS 6 blocks failed 0 of 5,078, pictures decoded 1,087 of 1,087. DSP jobs avg 171 us, max 246 us, none late |
| the same on recordings | same video as with the equaliser on the ARM on 7 of 7, also with every burst undone and done over on the ARM (4 of 5; the fifth is weak). With noise added the two are equal but at MCS 6's limit, where the DSP's loses slightly more (36 against 42 packets) |
| error correction on the DSP, 15 s each with and without (an earlier build) | program 57.6 % of a core against 77.5 %; 28,320 code words right on the DSP, 56 on the ARM; no decoder error in either. DSP jobs avg 198 us, none late; the longest, in a run with a bad signal, 619 us |
| its demapping on the ARM, recordings with noise added | failed MCS 6 blocks 181 -> 58 of 212, 48 -> 30 of 66, 19 -> 3 of 156, 6 -> 0 of 194; without noise the same video |
| where the time goes (`simpleperf`, live, before) | error correction 23 %, demapping 17 %, USB receive thread 21 % (nearly all in the kernel), FFT 6 % |
| the DSP reads the rate, no second try on the ARM, one 15 s run and ten short ones | every block of MCS 3, 5 and 6 right (0 of 3,826 failed in the long one, 821 of 821 pictures), also in the seconds in which the rate changes. On 13 recordings the same video as with the ARM's second try |
| the base rates on the DSP too, no error correction on the ARM while linked | live 0 failed blocks after the first second in six runs: 3 held at MCS -1, 1 at MCS 0, 2 on automatic rate up to MCS 6. 794 of 794 pictures in 15 s at 54 % of a core with OSD (before: 56 %). DSP jobs at the base rates avg 187..192 us, longest 293. On 53 recordings the same as the ARM but for three weak ones: 93 failed MCS 0 blocks of 1,974 against 90; MCS -1 the same 13 of 754. Simulated, MCS -1 comes through at -3.8 dB |
| only bytes over USB, the bridge follows the bursts and times the replies; 15 s runs in turn with the build before, two each | program 40.5 and 40.4 % of a core against 54.6 and 54.2 %, without OSD. Pictures 831 of 831 in both against 820 and 825; failed MCS 6 blocks 0 of 6,586 against 0 of 6,504. The replies stay within 0.1 us of 3,285 us after the burst, before they wandered by 1.6 us. The air unit repeated 33 and 74 packets against 804 and 808, skipped more numbers (430 and 393 against 267 and 224) and sent 14 % more video in the same time. At MCS 0 0 of 1,986 blocks failed, at MCS -1 0 of 2,400. DSP jobs avg 203 us, longest 394, none late. On 53 recordings 5,501 packets against 5,495 |
| receiving at 11.2 MS/s, six 14 s runs, one of them with `--seek` | pictures 4,557 of 4,558; DSP jobs avg 168..172 us, longest 376, none late (before: 201). One run missed 299 replies ("slot not ready") in the first pass over `join.bin.s2iq`; an earlier one at 15.36 MS/s missed 155. Open; the ARM at times stalls for up to 146 ms |
| receivers of antennas 0 and 1 off during our reply, three 14 s runs each way, strong signal | correction passes per half burst 0.73 and 0.69 (first and second half) against 0.84..0.89 and 1.06..1.43 |
| `--seek`: the modem finds the air unit itself | 12 of 12 starts, after 8..16 blocks. After 12 simulated losses of 0.1..1 s found again in 4..9 ms. After 1 s the air unit has dropped the link |
| one simulated loss a run (the DSP gets other samples, replies as usual) | 1 s with `--seek`: the air unit drops the link, its login is seen 0.08 s after the signal is back and it takes us at 0.28 s; 852 of 852 pictures. 3 s with `--both --seek`: linked again after 0.26 s, one decoder error. 1 s without `--seek`: the replies go on blind and the link holds, but the rate then stayed at MCS -1 for about 5 s |
| both the default, 8 s runs | every picture complete with a known air unit (463 and 464), with an unknown one (461) and with both off (457). Air unit found from samples first (made up), then 1 s lost: linked again 0.22 s after the signal was back, twice, one decoder error each |
| `--both` on a weak signal, MCS 6 kept, both antennas' gain turned down until they are about equally weak; combined, antenna 0 and antenna 1 in turn every four bursts, 24 s | failed half bursts 0 of 1,644, 0 of 1,638 and 52 of 1,638; correction passes at the steps from strong to weak antenna 1: 0.96, 1.51, 0.96 at first, 1.22, 1.38, 1.69 in the middle, 1.43, 1.43, 4.01 at the end. With antenna 1 much worse 0 of 1,689 against 0 of 1,686. Before the two fixes below 15 % failed combined and none on antenna 0 |
| the antennas' DC offsets (found 2026-12-23) | at low gain up to ten times the noise. Weights that change within a block made them jump: they are now taken off each antenna. And our reply's end, where the receivers come back with a click, was in the mean the DSP takes off each block, one antenna or two: a step at the block's end, which spoilt a burst when it fell into its header. Those parts are left out now. What that alone wins with one antenna was not measured |
| the ring reader slept past finished blocks (found 2026-12-23, there since the ring is used) | about one start in five lost 5 to 60 % of its bursts, in steps of 6 ms and without a gap in the block numbers. It hung on how far the radio had written when the reader woke. Since the fix none of 52 |

**One image with both programs** (2026-12-25): a change between 5 MHz and a wide link no longer resets the DSP.
In the simulator, without the DMA, 496 packets there (676 with the 40 MHz program) and 20,594 back.
Live, before channel tracking was in the image: 5 to 20 to 40 MHz with 1,663 of 1,663 pictures and no failed block in one 28 s run; four changes there and back in another,
each with every constant in its place. In that one the signal was gone after a step from 20 to 40 MHz, which changes no program, and did not come back; the air unit was at 74 C. Cause open.
The code in the wide part must begin at a multiple of 32 bytes in SHARERAM: at one of 16 the chip loaded it wrongly and no wide burst was decoded. The build checks it.
Not yet live: the image with channel tracking, the time a change takes (`dsp: ... longest change of program`; it was measured by a timer that stands still meanwhile, now by cycles),
the 10 MHz build, and repeated starts.

**Error correction** (2026-12-25, not yet run on the goggles): a pair of code words may take 12 passes instead of 6 if there is time (at MCS 10 still 6), and at rate 1/2 (MCS -1, 0, 3, 6)
the rows' messages count 7/8 instead of 3/4 (`k_code[].less`, `LESS`). It costs no time and no room. By the simulator, 1 % of the half bursts are lost at so much less signal:

| | MCS -1 | 0 | 3 | 5 | 6 | 8 |
|---|---|---|---|---|---|---|
| 5 MHz, 20 passes a half burst | | | 0.4 dB | 0.4 | 0.5 | 0.1 |
| 20 MHz, 57 | 0.3 | 0.4 | 0.7 | 0.4 | 0.3 | 0 |

At MCS 6 and 8 a wide half burst has 16 pairs, and the time is up before the limit, so there the length of a pass counts (next paragraph). At the same signal the passes change by 0.14 a pair at most, so the policies' limits stay. On recordings with noise added never more words wrong
than before, at 8 to 10 dB 12 to 34 % fewer in those at MCS 6; the 58 at 5 MHz give the same packets.

**A shorter pass** (2026-12-25, not yet run on the goggles): `Round` in `ldpc_kernel.py` lets the next edge begin before the last one is through, a vector operation in every packet. With signs in
ones' complement (a negative message is 1 lower; `ar8030_ldpc.c` does the same) an edge takes 118 packets instead of 171, two of them empty at the end of each loop:

| packets a pass, in the simulator | before | now |
|---|---|---|
| rate 1/2 | 14,003 | 10,395 |
| 3/4 | 15,557 | 11,103 |
| 2/3 | 14,355 | 10,395 |

The images are 32 bytes smaller (10 MHz and 40 MHz, 5 MHz) or as before. With as many passes as before the result is the same: simulated within 0.02 dB, 58 recordings at 5 MHz with the same output.
**`BURST_PASS_US` in `ap_fpvos.c` is 23 now** (27 before), so a wide half burst may take about a sixth more passes. It is an estimate, not a measurement: the old pass took 21.6 us at rate 1/2 and 23.2 at 3/4 on the goggles
and its check 1; by the packets it has left the new one should take 18 to 19, so 23 keeps the old reserve of about 3. A pass has nearly as many memory accesses as before, which make packets longer on the chip: if `over=` in the `join: wide:` line counts up on a weak signal, it is too low.
**Measured 2026-12-25** (20 s at 40 MHz, MCS 6 and 8; the `join: wide:` line now has the correction jobs of the last second, their time and passes): a job of two pairs takes 23.9 us and 17.6 for
each pass, as the bridge sees it. `BURST_PASS_US` is 20 since, `BURST_PAIR_US` stays 12. If so, 75 passes fit at 20 MHz and 55 at 40, and 5 % of the half bursts are lost at 0.6 dB less at MCS 6 and 0.4 at MCS 8 (20 MHz), 1.3 and 0.8 (40 MHz).

**Faster symbols** (2026-12-25, numbers from the simulator; flown twice at 20 MHz without an overrun, not timed there): the decoder already has a vector operation in every packet, but 36 % of the symbol jobs' packets
were empty, most in loops that took one vector a pass. The wide program's rows now go through the units one vector behind the other (`piped()` in `build_fpvos_burst.py`),
the header smooths the channel in two passes instead of six, and a pair's tables and columns are fetched in longer passes. All 18 cases bit for bit as before; the 5 MHz image is unchanged.

| packets, 20 and 40 MHz | before | now |
|---|---|---|
| a data symbol | 27,161 | 22,149 |
| the header's last symbol | 62,737 | 42,643 |
| the same with three tries | 145,775 | 95,323 |
| a half burst of 16 pairs, 31 passes | 448,863 | 432,703 |

That is about 170,000 of a 40 MHz burst's 1.6 million, which some ten more passes would fit into: `BURST_HALF_US` and `BURST_FOLLOW_US` in `ap_fpvos.c` are as before (`BURST_PASS_US`: above), so the symbols' part is not handed out yet: measure first.
`--no-follow` is gone with it: the 20/40 MHz program always follows the pilots. Left to do, by size: the header's sums, the pilots' sum, the nodes and the division in `emit_follow()`, `emit_pack`.

**No waiting for the DMA** (2026-12-25, numbers from the simulator, never run on the goggles): every fetch was waited for, about 600 us a burst with four antennas at 40 MHz. The packets alone
did not tell: with 2.25 GB/s in, 3.3 out and 832 M packets/s they give what the logs have (four symbols: 152 us with two antennas, 186 with four). Now the next antenna's window comes while one is added
up, the next symbol's first two while a symbol is at work (if the job has another one), and the next pair's table while a pair is corrected. No job ends with a DMA at work.
The products' packets also take the load, the store or the shift that the SDK's transforms have beside theirs (`Sched.beside`), and `still_seek` was written anew for that. Bit for bit as before.
The simulator's DMA takes its time now, and what is not there yet reads as something else; the check runs one to four symbols a job, as the bridge does.

| with the DMA | before | now |
|---|---|---|
| a burst's 27 symbols, four antennas, four a job, `FPVOS_BEND_NEAR` as at 20 MHz (`--case 18`) | 1,678 us | 1,433 |
| the same as at 40 MHz, one to four a job, the second half kept first (`--case 19`) | 1,646 | 1,473 |
| two antennas, as at 40 MHz (`--case 17`) | 1,258 | 1,132 |
| a half burst's pairs, MCS 8, 16 passes | 388 | 360 |
| MCS 10, 45 passes | 876 | 833 |

The bridge's constants (`BURST_HALF_US` and so on) are as before: measure first. New on the chip, so look at them first if a wide link does not come up: the core at work on data memory while the DMA writes to
another part of it, and a load, store or shift beside a product that is not conjugated (the transforms only have conjugated ones).

**A pass at half its packets** (2026-12-25; the pass on its own was run on the goggles, not yet on a link): a search through the vector units' opcodes on the goggles found two things the decoder did without.
- A signed minimum and maximum of 16-bit lanes (`vmin16`, `vmax16`, `enc_vb_minmax()` in `ceva_asm.py`). Both operands have to be in vi0..vi7: the bit that looks like a fourth one of the first operand's register means "without sign".
- The multiplier unit adds and subtracts 16-bit lanes (`enc_va_add16()`), beside a VB operation, a store and a load in the same packet. Its result can be stored in the next packet, and read by an operation five packets on.

So a size is the larger of a value and its complement, and what a row says is the larger of `hi + least - size` and `lo` (`round_out()` says why; checked for every least and next up to 4,000). An edge takes 5 and 4 packets a vector
instead of 13 and 6, and the scalar load one more each. `Round` in `ldpc_kernel.py` plans both units; both images have it. Bit for bit as before: all 25 wide cases and the 5 MHz check in the simulator, and on the goggles
four passes at each rate from the same noisy words as in the simulator: none of 4,608 words differs.

| a pass | packets before | now | on the goggles before | now |
|---|---|---|---|---|
| rate 1/2 | 10,395 | 5,930 | 15.6 us | 10.1 |
| 3/4 | 11,103 | 5,984 | 16.8 | 10.4 |
| 2/3 | 10,395 | 5,726 | 15.7 | 9.9 |

Times by the M7's cycles, 100 passes without the check. A pass waits about 3 us for something that is not in its packets, before as now, likely two accesses to one block of memory: the next thing to look at.
A half burst's pairs in the simulator with the DMA: MCS 6 with 30 passes 367 us (528), MCS 8 with 16 passes 262 (360), MCS 10 with 45 passes 580 (833).

**A first version of this was wrong on the chip:** it had the minimum and maximum with the first operand in vi8..vi11 too, so it took other registers. The simulator had the same mistake. On the bench 172 of 712 half bursts at MCS 8 and 126 of 714
at MCS 6 were lost at 5 MHz, none at MCS 3. The wide images had it as well, but lost nothing at 20 and 40 MHz: with a signal that strong hardly a pass is needed. So a new pass is to be tried with a signal that fades (`FPVOS_GAIN_RAMP=150`), too.
A new instruction in a kernel is right only once the kernel itself ran on the goggles.

**On the bench** (2026-12-25 18:46, the bench unit, four antennas, 25 mW, 70 C): 5 MHz 0 of 1,424 half bursts failed at MCS 8 and 6 after the link's first second (in it 5 of 306, with the decoder of before 2 of 304), 40 MHz MCS 8 0 of 950. With the signal fading to nothing, against the decoder of before: 40 MHz MCS 8 265 of 5,230
(337 of 5,178), 5 MHz 1 of 3,562 (9), 20 MHz 5 of 3,932. A pass with its check takes 11.6 us at MCS 8 (some 18 to 20), and about as much at MCS 10. `BURST_PASS_US` is still 20: until it is lowered the time saved is not used for more passes.

## Open items, in order

1. One start of our DSP image in eight gave no sign of life; the bridge tries up to three times. Cause unknown.
   It counts for more now that a session starts from the menu.
2. Once in some 190 starts the bridge on the radio stopped answering after 3 blocks, about where our DSP image is started.
   The stock radio came back and the next start was fine. The ring reader could then retry without limit, which would look
   like this; it is limited now and the 31 starts since were fine, too few to tell. Cause open.
3. Losing the signal: found again by the modem, simulated losses of up to 3 s (above). Untried: the air unit really off and on
   again, and the session's other open cases above.
4. **Honest answers.** The air unit repeats packets we already have (3 a second) and never learns which one is missing.
   How a receiver says so is not known (architecture.md). To find out: record a real receiver while it loses bursts, or turn over
   one constant bit of our header at a time and count repeats. The second needs the places of those bits, which no recording shows.
   Then **soft combining**: keep a failed block's soft values by its number and add the repeat's, 3 dB for two equal copies.
5. **Combining antennas 0 and 1** (the default since 2026-12-23, `--no-both` for one). On four recordings of both antennas with noise added: 2.9 dB
   over one antenna when both are equally good (3.0 is the most there is), 1.5..2.1 dB with the bench's 2..4 dB between them.
   Live on a weak signal never worse than the better antenna, and fewer correction passes when both are alike (above). DSP jobs
   avg 268 us and at most 460 on a strong signal, 740 on a weak one (one antenna: 185 and 362), none late. `sum=` in
   the status line is each antenna's share.
   **All four antennas** (`--quad`, own L1C, 16 bit over the 0x52110000 DMA) work live since 2026-12-24, 5 MHz only: 14 s up to
   MCS 10, 0 of 1,664 blocks failed there, 820 of 820 pictures, DSP jobs avg 506 us and at most 799. Not measured: what the
   two more antennas gain on a weak signal. Still an option of the bench, the menu's sessions use two. Wide links use two.
   **Four antennas on wide links** (2026-12-25, in work; simulator only so far). `test/ar8030_burst_fade.c` takes 1, 2 or 4 antennas
   (`4-6`: antennas 2 and 3 6 dB weaker). 20 MHz, MCS 8, 400 bursts, half bursts lost, first / second, by SNR an antenna:

   | | 1 | 2 | 4 | 4, two of them 6 dB weaker |
   |---|---|---|---|---|
   | no reflections, still, 8 dB | 100 / 100 % | 18.2 / 25.5 | 0 / 0 | |
   | no reflections, still, 11 dB | 28.8 / 39.5 | 0 / 0 | 0 / 0 | |
   | reflections 5 dB below the direct path, 100 ns, 20 m/s, 10 dB | 99.2 / 99.2 | 62.8 / 63.5 | 0.5 / 1.2 | 17.8 / 18.0 |
   | the same, 12 dB | 89.8 / 90.5 | 11.0 / 12.5 | 0.2 / 0.0 | 1.8 / 2.5 |
   | the same, 16 dB | 19.0 / 24.2 | 0.8 / 1.5 | 0 / 0 | |
   | reflections 10 dB above the direct path, 30 dB | 46.5 / 52.8 | 43.0 / 49.5 | 35.2 / 41.2 | |

   So 3 dB each doubling against noise alone, about 6 dB from two to four with reflections (3 with the weaker pair), and next to nothing where
   MCS 8 fails for another reason than noise. The model gives every antenna its own phase on every path, mutes none during our reply and has
   16-bit samples. The C model takes four antennas, each in a ring of its own (`ar8030_burst_row_n()`, `fpvos_burst_turns_n()`: antennas 2 and
   3's part of the turn lies behind the table, `FPVOS_BURST_COARSE2`).
   **The wide DSP program, the bridge and the host take four antennas** (2026-12-25; first bench runs below, not flown). `--quad` with `--width=` is allowed now. The bridge asks the L1C for the `0x52110000` capture at the link's rate and tells
   the DSP at `FPVOS_BURST_AT_QUAD`; jobs 1 and 2 then get antenna 0's address and fetch the other three a stride further on each. The
   measurement is the 5 MHz program's for four (`FPVOS_BURST_AT_COV4`, 29 words); a symbol's samples are fetched ring by ring, turned by
   each antenna's own factor and added. An antenna whose samples lie further on can have its offset at `FPVOS_BURST_AT_LANES`; on a
   link none does (see below), the bridge writes zeros. In the simulator the three new cases (four antennas at MCS 6, 6 dB and MCS 8,
   9 dB, two antennas at 6 dB for comparison) give the C model's bits; the symbol costs 23,958 packets against 22,203 with two. The
   image for m = 4 was 127,776 B of 131,072 then: the measurement's repeated parts became subroutines to make room.
   **A ring shorter than a burst** (four antennas at 40 MHz: 1 ms against 1.3 ms). The first half's code words had to be done before the
   ring went over symbol 15, which left them about a third of the passes: words wrong at MCS 8 and 10 in 1 of 100 (shown with two
   antennas given that little time: 34 of 5,289 against 1 of 8,014). Now the DSP first only keeps the second half's samples as they
   come, turned and added up (job 2 with `FPVOS_BURST_KEEP`, 5,014 packets a symbol, 8 KB each in SHARERAM at `dsp_burst_stash_base`),
   the first half is corrected without that limit, and the second goes on from what was kept (`FPVOS_BURST_KEPT`); `burst_keeps()` in
   the bridge. The first half reaches the host about 0.5 ms later for it. The simulator's case 19 does it that way, with the ring wiped
   in between.
   **Bench** (2026-12-25, P1 at 25 mW next to the goggles, fixed width, 20 s each, after both fixes): 40 MHz with four antennas twice:
   3,815 and 3,803 bursts, none missed, 0 of 8,026 and 0 of 8,019 words wrong at MCS 8, 1 broken picture in the two runs; two
   antennas in between: 1 of 8,021. 20 MHz with four: 2,865 bursts, 0 of 6,124, no broken picture. The first runs had antenna 0 one
   sample on at 20 MHz, taken from the recorder: its weight was 0. Stepping through offsets on a link (antennas 0 and 2, 0 to 2
   samples, both widths) showed that any offset takes an antenna's weight away, so there is none; what the recorder saw was its own.
   **The menu's session uses all four** (`--quad`, 2026-12-25). First session, 119 s of it read (another air unit, 200 mW, moved
   about): login, 8 width changes between 20 and 40 MHz, no burst missed, 2 broken pictures, all four antennas with weight and their
   gains following. 10 MHz with four has never run. **Open: at 20 MHz the ring was overrun 14 times**, all while the signal was weak
   and the first half took many passes (longest job 453 us); none at 40 MHz, where the second half is kept first. The ring holds 2 ms
   at 20 MHz and a burst lasts 2.6 ms, so the second half is kept first there too now (`burst_keeps()`: whenever the ring is shorter
   than a burst; the first half comes about 1 ms later at 20 MHz for it). Installed without a bench run.
   Open: the signal on the bench is strong, so nothing here says what four antennas gain at a distance; the change to 40 MHz costs
   more with four (the burst is searched once or twice and the ring is overrun 4 times at the start, against 0 searches and 1 or 2
   with two antennas); the gain control with four on a wide link was not looked at; not flown.
   **The capture at 22.4 and 44.8 MS/s** (2026-12-25, P1 on the bench, `~/fpvos-bench/quad`). The bench's recorder takes all four antennas
   with `--quad`: `FPVOS_JOIN_PROBE=6 FPVOS_JOIN_PROBE_WIDTH=20` or `=40`, 16 bit through the `0x52110000` capture (`S2_WIDE_QUAD`), or with
   `FPVOS_JOIN_PROBE_PACKED=1` 8 bit through the ring as it is (`S2_WIDE_PACKED`); 83 captures a run, the link held in all of them.
   How alike two antennas' samples are where both hold a burst (1: the same signal at the same place; median of the captures):

   | | 0-1 | 0-2 | 0-3 | 1-2 | 1-3 | 2-3 |
   |---|---|---|---|---|---|---|
   | 8 bit, 22.4 MS/s | 0.80 | 0.79 | 0.77 | 0.88 | 0.81 | 0.92 |
   | 8 bit, 44.8 MS/s | 0.85 | 0.62 | 0.37 | 0.63 | 0.46 | 0.93 |
   | 16 bit, 22.4 MS/s | 0.65 | 0.63 | 0.54 | 0.89 | 0.67 | 0.90 |
   | 16 bit, 44.8 MS/s | 0.68 | 0.86 | 0.89 | 0.81 | 0.89 | 0.53 |

   So **both work at both rates.** At 16 bit each antenna alone holds a clean burst: the symbols' prefix against their end gives 22 to 27 dB
   at 20 MHz and 23 to 25 dB at 40 MHz on every one of the four. In these recordings one antenna lies a sample off the others (antenna 0 by +1 at
   22.4 MS/s); the 16-bit rows are taken at the best shift. On a link no antenna is off (above), so that is the recorder's doing.
   The first 16-bit recordings looked broken (antennas that did not match, long stretches of nothing) because the recorder did not stop
   the capture: `+0xd0 = 0` alone leaves it running, so each of the twelve parts was copied at another moment. It takes the L1C's whole
   stop (`+0xd0 = 0, +0x24 = 0, +0xd8 = 1, +0xdc = 1`); with it all four rings end at the same sample (checked with marked memory).
   One 20 MHz run of five ended after three captures ("duplex stream ended early"), not seen again in the two repeats.
   Not done: a burst out of a recording through the C model. A 16-bit ring holds 2 ms at 22.4 MS/s and 1 ms at 44.8, less than a burst of
   2.6 ms, so the DSP has to take its samples while the ring runs, as it does with two antennas.
   On the way: the probe with a width never began since the rate is the modem's (c28af87), because the modem reads no bursts then; it asks for
   MCS 6 by itself now. And an antenna that was off took the most gain there is when it came on, and clipped; it takes the others' now.
6. The start in the modem too: in work. Finding the rhythm and learning symbol 0's signs are still the ARM's, from samples
   and symbols.
7. Pairing from the menu, and longer runs. Comes first.
8. Recalibrate the TX latency on lane 2, then drop the `--ul-us` workaround.
9. Some stock RFC programs may still overlap a reply (`stock_mid`).
10. More of the modem: more correction passes for weak words while the block has time left (the limits are 20 a job, 12 a pair; about
    80 % of the DSP's time is free), and the receive correction per antenna (worth 0.05 dB at 15 dB SNR, 1.5 dB at 30 dB).
11. Try the rest of the session on the goggles (above). Channels other than CH 15. Take up a lost link without loading the
    radio anew. Send the other commands to the air unit. The OSD shows over live video.
    Five short runs with it and five without: about 61 pictures/s from 5 s to 9 s in both. Three of the five with it had a
    decoder error, none without; blocks were lost in those three runs, but whether the OSD plays a part is open. In
    another run with it the air unit dropped the link after 6 s and came back 4 s later. The INAV font is untried.
12. Find out why MCS 6 blocks failed in the weak run (peak 200..500 of 2047). Not receiver noise: that is ~1.3 counts at
    the stock gain, 40 dB below such a signal, and more gain would win 2 dB at most. No recording of such a run exists yet
    (`FPVOS_JOIN_RING_BAD` will make one); in all recordings the channel is flat over the signal's width. One likely part
    is fixed: a burst's sign hung on leakage, and noise could flip it.
13. Find out why one start heard no air unit. `join` now prints what it received.
14. **The stock USB driver on the AP gave out long packets from the host with the length of a short one right behind them**, about one
    start in eight: the first 16 bytes, then the following packets taken for the rest. Seen in a copy of a damaged order. It
    probably also swallowed the READYs of the builds before. The host now sends one transfer at a time. Orders have a checksum
    besides; the bursts for the slots, the receiver's orders and the gain have none.
15. Look at DJI's bitrate and signal bars in a session with an air unit. The bitrate went back and forth between 0.0 Mbps and
    our value, because DJI's modem service goes on reporting its own link (`HdvtManager::codecRatePush`), with zeros;
    `stock_osd.c` now drops those. The bitrate is the one next to the signal, no longer the debug display further up, and the
    signal bars show at all. With `osd-test` all of this is right, but it was not checked that DJI's zeros came during it.
    `fpvos.so` and `fpvos_view` must be of the same build, or the OSD stays away without a message.
16. A setting for the rate in the menu (`--mcs=` exists).
17. More video bitrate. The air unit's encoder takes 57 % of the link's rate (kestrel-air, `radio_tgt_bitrate()`): about 1.8 Mbps
    at MCS 6 at 5 MHz, 2.8 at MCS 8, 3.7 at MCS 10, our maximum. The wider links carry more: below.
    **MCS 8** is 16-QAM with MCS 6's interleaver and signs, rate 3/4 matrix B, 8 words, one part of 1,728 bytes. **MCS 10** is 64-QAM,
    rate 2/3 matrix A, 12 words, three parts. The DSP does both. Live on 2026-12-23 with a strong signal, 15 s at one rate, 0 of 4,956
    blocks failed each time and every picture was right:

    | | video | passes a half burst | DSP job avg / longest |
    |---|---|---|---|
    | `--mcs=8` | 2.7 to 2.9 Mbps | 2 | 268 / 476 us |
    | `--mcs=10` | 3.8 to 4.0 Mbps | 5.6 | 306 / 583 us |

    With `auto` MCS 10 is reached after 9 s. On recordings with noise added, with the DSP's arithmetic in C: MCS 8 loses 1 of 238 half
    bursts at 11.9 dB (by the pilots) and 34 at 11.4; MCS 10 none of 234 at 17.0 dB and 2 at 16.5. MCS 10 may take 24 passes a
    job for that, the others 20. The older rates give the same as before on all recordings.
    **The modem's step down** (architecture.md, "Choosing the rate"). In C, with noise from one slot on, it asks after 30 to 93 ms
    when the signal is a little too weak, before a block is lost, and after 10 to 14 ms when it is gone at once (1 to 4 lost). Live with `FPVOS_GAIN_RAMP=300` (2 dB every 300 ms), `auto`:
    with both antennas from MCS 10 to 8 and to 6, 10 of 1,598 blocks lost at MCS 10, none at the others, no picture damaged, longest
    DSP job 874 us (the bridge gives up at 1,100). With `--no-both` it went down as far as MCS 0 in one run and MCS 3 in another, each
    step taken by the air unit within 100 ms; 1 and 3 pictures had errors.
    **10 MHz** was recorded and solved first (2026-12-23; signal in architecture.md, "10 MHz"). `ar8030_receive_wide()`,
    C for tests only, corrects all 1,026 half bursts of recordings at MCS 6, 8 and 10, every checksum right. With noise added
    (one antenna, SNR by the pilots) 0.5 to 3 % of half bursts are lost at 9.2, 12.0 and 16.3 dB, with up to 44, 30 and 52 passes a
    half burst; a clean one takes 8, 8 and 12. 8-bit soft values do as well as 16-bit ones. The link stays up at 10 MHz while our
    replies follow the bursts, tried for 2 s at MCS 6 and 10; the air unit then reports 12.9 Mbps at MCS 10 and aims at 7.4 Mbps of video.
    Open: after going back to 5 MHz the bursts come at yet another time, and the bench option loses the link then for 1 to 2 s.
    MCS 3 and below have not been recorded at 10 MHz.
    With the RXDFE's channel filter bypassed, 11.2 MS/s is enough for 10 MHz: all 342 half bursts of an 8 s run at MCS 6 right, 8 passes
    each, as at 15.36 MS/s. So the DSP need not resample. In one of the two runs with the bypass the gain control took until after 2 s
    to turn the gain down, and the link was lost meanwhile; in the other it took less than 1 s. Cause unknown.
    **20 MHz** is recorded and solved at MCS 6 (2026-12-23, one run of 2 s, link held, 29 whole bursts; same function): 57 of 58 half bursts
    right, every checksum. In the other the signal fell by 5 dB within the burst, which the receiver takes to have one channel. Pilots' SNR
    21 dB (median; 17 at the lowest tones, 25 in the middle). The gain stood still meanwhile. Going back to 5 MHz needed a new login.
    MCS 8 came on 2026-12-24 (30 of 30 half bursts, 120 checksums); MCS 10 has not been recorded at 20 MHz.
    **40 MHz** is recorded and solved at MCS 6 and 8 (2026-12-24, own AP and L1C firmware, 44.8 MS/s, one run of 2 s each; same function,
    C for tests only): 20 of 20 and 18 of 18 half bursts right, all 160 and 72 checksums, pilots' SNR 21 to 25 dB.
    In those two runs the signal fell off by 17 dB towards the band's edges, because the ADC's own filter was on. The L1C now bypasses it at 22.4
    and 44.8 MS/s as stock does, and the signal is flat to about 3 dB over +-18 MHz (a tone at the very edge loses up to 6). In two
    pairs of runs, one with the filter and one without, noise added to the samples left the pilots' SNR 4 to 9 dB better without it.
    **Wide links live** (2026-12-24, `join --width=10`, `20` or `40`; architecture.md, "Wide links"; P1 on the bench, CH 15, strong signal):

    | | time | half bursts failed | link's data | pictures with errors |
    |---|---|---|---|---|
    | 10 MHz MCS 8 | 8 s | 0 of 1,744 | 5.9 Mbps | 0 of 460 |
    | 20 MHz MCS 8 | 22 s | 0 of 6,744 | 10.3 Mbps | 0 of 1,299 |
    | 40 MHz MCS 8 | 25 s | 0 of 10,882 | 15.1 Mbps | 0 of 1,479 |

    - *Gain.* `FPVOS_GAIN_RAMP=300` at 20 and 40 MHz, MCS 8, down to the lowest gain, 20 to 32 dB: 0 of 7,816 and 0 of 10,414 half bursts failed, 5
      to 6 passes each at the end. The first step put both antennas on one gain, too much for one of them; it was right again a step later. This makes the signal small in the
      samples only: the noise of a distant air unit is not in it.
    - *Changing over.* 38 changes from 5 to 40 MHz and 19 to 20 with the final receiver, 19 and 19 more after the last change to the gain: all held.
      In about one of eight the start is half a symbol early, and the first burst is lost to finding that out. Before that was seen, such a
      link stayed up with every block wrong, until the host went back to 5 MHz.
    - Some changes still cost a picture.
    **The width by itself** (2026-12-24, setting "Max bandwidth", 5 to 40 MHz, 20 if not set). Sessions as the menu starts them, P1 on the bench, strong signal, the setting
    changed on the way in a file of the test's own (`FPVOS_SETTINGS`):
    - A session is at 20 MHz, MCS 8 about 8 s into the link and at 40 MHz a second later. Each change takes 0.1 to 0.15 s, back to 5 MHz 0.3 s. Since the
      bridge goes by the air unit's announcement most changes lose no packet: of the last 96, in every direction, with the packets counted, 6 lost some; before
      that every one lost a burst. Without the count, the build as it is: 14 changes, 1 picture with errors, 58 to 61 pictures a second.
    - Open: at the others the first burst is not found, once 5 in a row. Recordings at 40 MHz show the end of a burst at the place, so it began about 1.2 ms
      sooner, or the ring's place against the clock was wrong. Next: compare that place with the ring's pointer at such a miss. From 40 to 5 MHz also not explained.
    - Down on a fading signal: seen from 40 to 20 MHz and up again, but only with the limits lowered for the test, because at the lowest gain here there is still more
      in reserve than the real limits ask for. Those come from the simulator (`fpvos_width.h`) and the host test.
    - The modem hung once at the end of a run at 40 MHz: the DSP was reset in the middle of a job. Done 400 times on purpose it hung it again; 400 resets with the DSP
      idle did not. It waits for the job now.
    - A session that begins with pairing stayed at 5 MHz to its end (3 Mbit/s). It goes up now once the air unit has taken us. Tried without pairing: `join --no-seek
      --width=auto:40` begins the same way and was at 40 MHz, MCS 8 in a run of 25 s.
    Bench: `FPVOS_WIDTH_SHIFT=US` moves the replies at the width asked for.
    Not tried: weak signals over the air, the setting on tinkerglass's own page, the way up after a real pairing. MCS 10 is not received at 20 and 40 MHz.
    **All rates but MCS 10, and a new choice of rate and width** (2026-12-25, installed the same day, first flight below; P1 on the bench, 73 C, strong signal, installed pair file copied):

    | | half bursts failed | pictures with errors |
    |---|---|---|
    | 20 MHz held at MCS -1 / at MCS 0, 7 s each | 0 of 2,079 / 0 of 2,164 | 0 / 0 of 343 |
    | 40 MHz held at MCS 3 / at MCS 0, 7 s each | 0 of 2,634 / 0 of 2,734 | 0 / 1 of 343 (at the change-over) |
    | by itself up to 40 MHz, 14 s | 0 of 5,142 | 0 of 765 |
    | by itself up to 20 MHz, 0.25 s without a signal every 3 s, 5 times (the final version) | 425 of 8,228 | 19 of 1,317 |
    | by itself up to 40 MHz, gain down to the lowest, 2 dB every 0.7 s, 40 s | 13 of 16,040 | 2 of 2,335 |

    - It was never below 20 MHz in the last two, and there was one login each. After each gap it was at MCS 8 again before the next one, 2.75 s later, and the decoder reported 1 to 11 damaged pictures,
      against 24 to 35 before the host asked for a keyframe as soon as a gap is over (`fpvos_gap_over()`). The first wide burst comes 3.5 s into the link (before: 7).
    - The tables at `dsp_burst_thin_base` were unchanged at the end of all runs.
    - The limits come from the simulator. A signal weak through distance, and a flight, are still to come.
    - **MCS 10 at 10, 20 and 40 MHz** (2026-12-25; live so far only at 40 MHz on the bench, further below): the DSP program decodes it, bit for bit as `ar8030_burst.c`
      (`build_fpvos_burst.py`, 25 cases, 4 of them MCS 10). That C code on recordings of P1 (`~/fpvos-bench/mcsall`), one antenna: 20 MHz 1,968 of 1,968 checksums, 10.4 passes a half
      burst; 40 MHz 648 of 648, 8.0 passes. With noise added and no more passes than there is time for (70 and 50): 20 MHz all right at 18.6 dB, 40 MHz all right at
      19.6 dB, 526 of 648 at 18.0. It costs 7,500 packets a pair besides the passes, MCS 8 5,800. For the room the tables of MCS 6 and 8 went from 32 to 16 bits (800 packets a pair
      more, half as much to fetch: `BURST_PAIR_US` is to be measured again), and the image may have 151,552 bytes; `fpvos_burst4.bin` had 144,256, 145,248 with the correction below.
      A slot on USB has 10,240 bytes now (8,192 before; still 8 of them), so bridge and host take MCS 10. The recordings as such slots through the host's receiver, with the
      compiler's memory checks: 164 and 54 of 164 and 54 half bursts right, their video comes out. A slot's size is the same at every rate, so 40 MHz takes about 3.9 MB/s
      on USB, not 3.1 (calculated). In the rate policy since the same day (`FPVOS_RATE_TEN_*`): at 40 MHz
      there is time for 1 to 1.5 passes a pair, enough from about 23.5 dB on, at 20 MHz from about 19. In the model a trial that fails costs some 50 half bursts (about 0.1 s), three times in 5 minutes
      if it never holds. By the last flights' samples it would not have held at full power: 16 to 17 dB left at both widths, 20 to 22 with the phase taken out.
      So it is tried only where MCS 8 takes at most 0.05 passes a pair (0.1 to 0.25 in those flights).
      **The phase's movement within a symbol is taken out at MCS 10 too** (`ar8030_burst_still()`, `emit_still()`; before only at MCS 6 and 8), with the 64 points decided by themselves.
      In the simulator bit for bit as in C (25 cases), on the bench below. The C model on the recordings above, with four lines at 41 to 118 kHz put on, 0.117 rad rms together,
      and noise at -25 dB; passes a half burst, at most 60 at 20 MHz and 30 at 40:

      | recording | without | with |
      |---|---|---|
      | 20 MHz, as it is | 10.4 | 9.2 |
      | 20 MHz, lines | 52.7 | 32.3 |
      | 20 MHz, lines and noise | 59.7, 1,739 of 1,968 checksums | 47.0, all |
      | 40 MHz, as it is | 8.0 | 5.7 |
      | 40 MHz, lines | 30, 323 of 648 | 29.9, 536 |
      | 40 MHz, lines and noise | 30, 243 of 648 | 30, 345 |

      So it makes up the difference at 20 MHz, at 40 MHz not within 30 passes: lines of 0.1 rad with noise at -24 dB take 42 there, up to 49. A second round on each symbol would save 10 to 14 passes at 20 MHz, but takes as long as 25.
    - A second air unit (2026-12-24) lost the link at every step to 20 MHz until its symbol 0 came from its address; since then up to 40 MHz and back with one login.
      In flight the signal then fell by 30 to 40 dB and the link stayed at 20 MHz for 40 s with every block wrong: the step down looked only at bursts of the rate asked for.
      Changed (`fpvos_width.h`); in the next session it was back at 5 MHz within 1 s. But the air unit had not always gone there too: 1 to 2 s without a picture and a new login, or
      minutes at MCS 0. It is now asked until it has, and the modem waits for three missing bursts before it leaves a wide link; these two in the host test only or not at all so far. Open: on the bench the air unit once sent no more video from a step from 40 to 20 MHz on, the link staying up.
    **Its first flight: three frozen pictures** (2026-12-25; still, a session of 8 min had none):

    | | what the log says | now |
    |---|---|---|
    | 0.4 s | bursts stayed away for 0.38 s, found 0.1 s after the search had begun; the modem had waited for 60 bursts at the old place first | it searches after 4, by turns with the old place, where it goes on replying (`burst_gap()`) |
    | 1.4 s | as loud as before, but no burst of 20 MHz any more; then the air unit said that it had no link. Why is not known | three bursts that fill only the middle 5 MHz (`fpvos_wide_only5()`): back to 5 MHz at once, not after 0.5 s |
    | for good | the air unit reported its encoder as stopped, at 94 C, the link at 100 %. Starting the video only ends a pause | after 3 s it is asked for the size of picture it has, which starts camera and encoder anew; from 88 C the goggles say that it is hot |

    - The gain goes up while bursts stay away, by 16 dB at most. Each gap is in the log (`join: gap:`): how long, how far the bursts have moved, how loud it was where they should have been.
    - Tried on the goggles: `FPVOS_GAP=shift:400:9` (bench; the place is 1 ms off, 4 times): back after 72 to 83 ms, one login. Not tried: `blind` and `mute` of the same switch, the encoder's
      new start, a flight. `FPVOS_FADE` does nothing to an air unit close by: it is still received at the lowest gain.
    **Its second flight: short freezes, then the picture comes back from the top down** (2026-12-25; found and changed on the Mac, not on the goggles yet):
    - *Why bursts were lost: our mistake.* The header check turned only one of three symbols back by 33.6 degrees (architecture.md, "The header's angle"). Of the recorded 20 MHz bursts it took
      97 to 100 % with the carrier 200 Hz off or less, none with it 300 to 600 Hz higher. After all 19 gaps in the flight's log the carrier was 297 to 586 Hz higher, never lower. Now all of them
      are taken from 1,200 Hz below to 1,200 above.
    - *Why the carrier moves* is likely vibration, not proven: on the ground it drifts with the temperature, in flight it jumps by 1 to 3 kHz from second to second and a half burst takes 17 passes
      instead of 0.2. It is now followed within a burst. Recordings with a sway of 1,000 Hz, 250 times a second, put on them, 20 MHz: 428 of 7,488 code words wrong before, none now.
      In the simulator (20 dB, four motors) 1,105 of 2,646 blocks were lost before, none now; with 1,600 Hz 1,777 and 78. Fading alone costs the same as before.
    - *Why 21 ms became 0.6 to 1 s.* Only a check every 0.5 s asked for a whole picture. Now it is asked for as soon as one is damaged or missing, and again after 0.15 s (`fpvos_key`).
    - A burst that cannot be read is to come again (`fpvos_again.h`). A safety net, it covers what is known 3.5 ms after the burst's begin, about half in the simulator.
    - On the goggles first: a still link, no worse than before; `FPVOS_GAP=blind3:20` with and without `FPVOS_NO_AGAIN=1` (does the air unit send again?); `FPVOS_NO_SWAY=1` for one carrier a burst;
      `longest=` and `over=` for the bridge's own time. Then a flight: `join: gap:` and `join: pictures whole again` lines.
    **Its third flight: broken blocks, mostly after landing** (2026-12-25, 92e9c24 on the goggles; the change below is not on the goggles yet):
    - No burst was lost and no gap came; a damaged picture was whole again after 67 to 186 ms. The 100 of them in 104 s were single blocks that failed.
    - *In the air* 23 of 12,132 blocks failed (0.19 %, 0.12 % in the flight before). *On the ground* 332 of 22,358: the signal was some 25 dB weaker than in earlier sessions, and the link went up a rate and
      back down again and again, 51 of 78 steps up taken back within 3 s, most with a broken picture. The passes at the lower rate said "plenty", which skipped the wait after a failure.
      Now a rate that fails within 0.8 s of the step up has to wait 1, 2, 4, then 8 s. With that session's losses in a closed loop: 212 broken pictures in 100 s before, 116 now.
    - *Resent blocks were thrown away: our mistake.* The air unit does send again when the reply is spoilt: 161 spoilt replies, some 240 packets that came twice, next to none in seconds
      without a failed block. But a damaged packet counted as received, so its good copy was dropped, and one with an unreadable header came after the stream had gone on (`late=`, 22).
      Now what follows waits for it (`fpvos_order.h`). On the goggles look at `mended=` against `bad=`: how many it saves is not known. Replies are spoilt only for what is known 3.5 ms after
      the burst's begin, so mostly for first halves; whether a later reply can ask for an earlier block (Open8030 speaks of request ids) is open.
    - Not the carrier tracking: recordings with noise added fail alike with the build before it (1,286 and 1,324 of 7,488 code words at 14 dB, 0 and 2 at 18).
    **Its fourth flight: clean on the ground, still broken blocks in the air** (2026-12-25, fc2b17d; the changes below are not on the goggles yet):
    - *On the ground* 2 of 16,306 blocks failed and no picture was broken (135 in 100 s before). *In the air* 87 of 25,312 failed (0.34 %), 32 pictures in 71 s, 25 of them in 26 s far away.
    - *The rate was tried again and again:* 45 changes in 71 s, and next to every step up to MCS 8 or 5 cost a picture. The passes cannot tell whether the next rate holds: at MCS 6 they are 16 to 21
      a half burst either way, and the limit is 27. That is not the end of the time either (there is room for some 57): the failures are short disturbances, so more passes would help little.
      So the memory of failures decides now (architecture.md, "On a wide link"). In a closed loop with that flight's losses, broken pictures in 100 s: where MCS 8 nearly holds 77 before, 38 now;
      far away 91 and 33; after landing as in the third flight 116 and 48; strong signal 8 and 8. It costs 0.1 to 1.4 Mbit/s with a weak signal, nothing with a strong one. The loop has losses that do not depend on
      each other, real ones come in groups.
    - *Resending mended 7 of 87.* 49 replies were spoilt and 120 packets came twice, so the copies do come, but too late or of the wrong burst; which of the two is not known.
      `join: blocks (number/half):` tells now: `#45 hurt`, then `#45 copy of hurt +6` (too late, the wait is 5 blocks) or only copies of good ones (the reply spoilt is another burst's).
    **Its fifth flight: better, and why resending did so little** (2026-12-25, the calmer rates and the faster DSP programs):
    - 24,884 half bursts in the air in 70 s, 102 failed, and 31 (by the notes) to 58 (by the count of replies) whole bursts were not found; no overrun. 32 broken pictures. More than half of them came in 13 s with the weakest signal of all flights
      (gain -12, down to MCS -1). In the rest of the air time about 9 in 57 s, 16 in 100 s; the flight before had 45.
    - *The air unit does not repeat the burst whose reply is missing*, but the second half of the one before and that one's first half: all 40 bursts that were copies only.
      Single first halves came back 6 times of 7, single second halves 2 times of 8. Now the reply to the next burst is spoilt for a second half (`fpvos_again.h`), both for a whole burst.
      In the host test, with an air unit that does as recorded, every damaged half comes back. In the log look for `lost` without a gap in the numbers after it.
    **Its sixth flight: 2 broken pictures in 50 s in the air** (2026-12-25, with that change), 4 in 100 s against 46, though the signal was weaker (gain down to -8) and more half bursts failed
    (128 of 17,801, 0.7 %). Of 95 lost blocks that could be followed 88 came again, of 10 single second halves 7; 10 of 12 damaged ones got a good copy, most after 3 blocks.
    **At 40 MHz nothing came again: fixed** (2026-12-25, bench, not flown). `FPVOS_HURT=0|1|2` (bench) has the bridge count the first, the second or both halves of every 61st burst as
    unreadable, though they were read, and count whether their packet comes again within 10 blocks (`join: bench: made unreadable and come again`). At 20 MHz: 38 of 38 first halves and
    31 of 31 second halves, 3 blocks later, no broken picture. At 40 MHz: 0 of 34 and 0 of 47, 13 and 17 decoder errors in 25 s. The reply was spoilt at 20 MHz's time, 1.3 ms after its
    header had gone. With the window moved by the reply's time: 36 of 36 and 43 of 43, no decoder error.
    **Changes of width after that:** 48 changes between 20 and 40 MHz in two runs (the setting switched every 2 to 3 s; `FPVOS_AIR=1` has a bench run follow the settings' width and
    power), no block lost at any, no decoder error. Before, about 6 of 96 lost a burst. The step up to 40 MHz now wants 0.5 passes a pair at most (`FPVOS_WIDTH_UP40`), not 0.9.
    **Full power squashes the signal's peaks** (2026-12-25, bench, air unit disarmed, no motors; this corrects an earlier entry here that ruled full power out). Air unit the bench unit, MCS 8, live:
    20 MHz 0.0 passes a half burst at 13 dBm, 9.5 at 23.3 dBm; 40 MHz 1.6 at full power (two runs at noon: 1.6 and 1.8). In the recordings the power climbs for 1.5 s at one receiver gain: the
    peaks fall from 8.7 to 5.6 dB above the mean, the points' error rises from -25.8 to -19.4 dB, -23.4 at 2 dB below the end. Taking out common phase, amplitude and delay
    gains 0.1 to 0.3 dB; taking out one fixed curve of gain against amplitude gains 3 to 5. Settled part, DSP model: 2.7 (20 MHz) and 2.8 passes (40 MHz) before, 0.0 after.
    Open: whether the air unit's amplifier or our receiver's input does it on that bench (the channel is too flat to tell). In flight it is not our receiver: 18.3 to 18.9 passes at 20 MHz MCS 6
    over 50 dB of receiver gain (n = 141). Flights are another air unit, the flight unit: at full power on the bench it had 15.4 to 15.7 (10:40, not known whether armed). Recorded at 13 dBm only.
    **The flight unit also wobbles its phase at 67.50 kHz** (3.4 deg rms, bench unit 0.2; the camera's line rate at 1080p60): error -20.3 to -21.0 dB already at 13 dBm. DSP model, its MCS 8
    recordings, one antenna, passes a half burst at 20 / 40 MHz: as recorded 3.8 / 5.6; with the bench unit's full-power curve put on them 16.0 / 15.1, no word wrong, as in flight and in the
    10:40 runs; then with the line taken out 15.0 / 12.6, the curve undone 5.4 / 5.9, both 1.8 / 1.6. A simulation: this unit has not been recorded at full power.
    **Both are taken back on the DSP** (2026-12-25, `include/fpvos_bend.h`, 20 and 40 MHz, two or four antennas; squashing taken back live on the bench, the wobble and four antennas not yet; not flown). Before the transform every sample is
    multiplied by 1 + a u + b u^2 - j wobble, u its power; the AP chooses a and b by how squashed the last bursts were and predicts the wobble with a loop over the bursts. The DSP's C model with
    the AP's code on the recordings, passes a half burst, no word wrong anywhere (first the loops learn: 12 bursts for the wobble; the last column is after that):

    | recording | without | with, all of it | settled |
    |---|---|---|---|
    | flight unit, full power put on, 20 MHz / 40 MHz | 16.0 / 15.1 | 2.8 / 4.9 | 1.9 / 2.3 |
    | flight unit, 13 dBm, 20 / 20 (another) / 40 MHz | 3.8 / 4.6 / 5.6 | 1.8 / 1.6 / 4.3 | 1.3 / 1.2 / 2.0 |
    | bench unit, power climbing to full, 20 / 40 MHz | 0.9 / 3.1 | 0.0 / 1.7 | 0.0 / 0.1 |
    | bench unit, 13 dBm, 20 / 40 MHz (nothing to take back) | 0.2 / 0.4 | 0.2 / 0.4 | 0.3 / 0.0 |

    The DSP program is the same bit for bit (`build_fpvos_burst.py`, 21 cases). It costs up to 2,900 packets a symbol where it corrects (22,600 to 25,500 for a data symbol), about 7 passes' time a
    burst, against some 28 passes saved; nothing where there is nothing to correct. `FPVOS_NO_BEND=1` turns it off on the bench; `join: wide:
    peaks squashed by ..., phase wobbles by ...` in the log says what it sees.
    **Live** (2026-12-25, goggles, bench unit disarmed, one antenna, MCS 8, 20 MHz, 200 mW, 23.4 dBm, 10 s each): 1.9 passes a half burst without, 0.0 with, from 2 s on; squashed by 0.32,
    `(corrected)`; no half burst failed of some 3,180 in either, no overrun, longest job 150 us without and 126 with. At 25 mW it stays off by itself (squashed by 0.06 at most, wobble 0.3 deg at most): 20 MHz
    0 failed; 40 MHz 1 failed and 1 overrun, both in the first 2 s.
    **First menu session with it** (2026-12-25 16:05, the flight unit, four antennas, installed 67bda014; 78 s at full power): **far from enough.** Both `(corrected)` nearly throughout, but the median is 13.1 passes a half
    burst against 16.5 to 19.5 in five of the six sessions before (7.5 in the other); 94 of 28,260 half bursts failed (0.33 %, before 0.12 to 0.41 %), 35 rate changes, 3 overruns, mostly MCS 6 at 20 MHz. So the
    simulated full-power case (1.9) is not what this unit sends. It begins with the power: receiver gain unchanged, 40 MHz MCS 8, 0.7 passes at 15 dBm, 2.8 at 20.7, 7.2 at 22.3, corrected. The wobble's
    size, second by second, spreads 1.3 deg at full power with a strong signal, 0.6 at low power with a weak one: something else moves the phase there. Open: this unit's own amplifier curve (never
    recorded at full power; the curve is the bench unit's), the motors' supply, or the correction with four antennas. Needs samples of this unit at full power.
    **Samples out of a flight** (`include/fpvos_peek.h`, 2026-12-25): a second half at MCS 6 leaves 2 KB of its USB slot free (4 KB since the slots have 10,240 bytes; the file's pieces still have 8,192); with four antennas at 20 and 40 MHz the bridge puts 448 samples of every 8th burst
    there, uncorrected, and a session keeps them in its run folder's `samples.bin` (at most 150 at low and 1,100 at full power, 10 MB). What was sent follows from the slot's bits. Live on the bench with
    the flight unit at 13.4 dBm, 20 MHz MCS 6, 19 s: 0 of 6,746 half bursts failed, no overrun, 0.0 passes; 150 of 150 pieces read, error -20.1 dB as it came, -21.3 with the correction;
    again at 87 C: -20.8 and -22.5. Full power: to come.
    **Our receiver squashes too, close by** (2026-12-25, 40 MHz MCS 8, menu session, the flight unit at 13.4 dBm, gain -50/-68/-54/-54 for 73 s): squashed by 0.30, where this unit has 0.02 to 0.08 at that
    power in other places. Corrected it took 0.6 passes, none of 35,202 half bursts failed. It does not explain the 13 passes at full power: those were 8.7 at a weak signal (-18) and 14 at a strong one (-62).
    **What is left at full power is a second line, at about 95 kHz** (flight of 2026-12-25 16:30, the flight unit, 1,095 pieces at full power, 20 MHz MCS 6, 55 s; build cfaf5a98): phase only (size 0.017 rms, all
    lines together), 8 deg peak on average, 2.7 to 12.6 from piece to piece, there from arming to landing, not at low power, which also means motors off. Error over signal: as it came -14.8 dB,
    amplitude curve off -17.1, 67.5 kHz off too -17.6, the 95 kHz line fitted and taken off -21.8. This unit's own curve would be only 0.3 dB better than the one in use. 12.2 passes in that flight, 0.04 % of
    26,500 half bursts at MCS 6 and 8 failed, 3 overruns. From piece to piece (45 ms) the line's phase is not steady (no better than chance), so the 67.5 kHz loop cannot do it. A motor controller's PWM
    fits (some run at 96 kHz; four of them beat, so the size swings), not proven: full power and running motors came together. Taking it out means following it from symbol to symbol within a burst;
    how steady it is there has not been measured (one piece a burst so far). At its source: a filter in the air unit's supply.
    **Any movement of the phase within a symbol is taken out now** (2026-12-25, `ar8030_burst_still()`, `emit_still()`; it replaces the 67.5 kHz loop described above, which was made for one unit). The
    symbol's own points tell what leaked from tone to tone; `docs/architecture.md` has how. The DSP's C model on recordings of the flight unit with full power's squashing put on, and with four lines near
    95 kHz (4 deg each) as motors might make them, passes a half burst, no word wrong anywhere (squashing corrected in all columns):

    | recording | without | with |
    |---|---|---|
    | 20 MHz / 40 MHz | 5.7 / 6.2 | 2.0 / 2.0 |
    | and the lines at 95 kHz | 15.1 / 14.7 | 4.8 / 5.7 |

    Synthetic symbols (`test/fpvos_bend_test.c`): a line of 8 deg at 30, 68, 95 or 125 kHz and three at once go from -20 dB to -26 or better; no movement, or noise at -6 to -12 dB, is left as it is.
    The DSP program is the same bit for bit (21 cases). It costs 12,100 packets a data symbol at 40 MHz and 16,000 at 20 (19 and 25 us, only at MCS 6 and 8), some 230 and 310 us a half burst: about 12 to
    15 passes' time, so it is worth it only if the passes do fall that far. With four antennas a data symbol at 40 MHz then takes longer than it lasts (48.6 us); the ring and the kept second half have to
    cover that. `FPVOS_NO_BEND=1` turns both corrections off.
    **Live** (2026-12-25, bench unit at 13 dBm, disarmed, four antennas, 9 s each): 40 MHz MCS 8, 40 MHz MCS 6 and 20 MHz MCS 8, no half burst failed of about 8,800, 0.0 to 0.1 passes. At 40 MHz
    4 overruns, all in the first second, and as many with the correction off. The first image failed at once on the goggles though it was right in the simulator: a loop of two vector stores did not go round
    (s2-docs 08); `build_fpvos_burst.py` now refuses loops that short. Open: the 5 MHz program (`build_fpvos_dsp.py`) has three loops that short
    (`comb4_wfill`, `sub_copy_hist_end`, `sub_decim4_p16_q_vec`; the image with them is in use and works). Lengthen them and move the check to `CevaAsm.finalize()`, which
    sees every loop, with the next change to that program; it then needs a live run. That unit has next to nothing to take out, so this shows only that it does no harm.
    **Flown** (2026-12-25 17:15, the flight unit, build 3ce16aa1, 66 s at full power, four antennas), against the flight of 16:30 without it (cfaf5a98); medians over seconds at one rate:

    | at full power | 16:30 | now |
    |---|---|---|
    | passes a half burst, 20 MHz MCS 8 | 12.2 (20 s) | 2.4 (30 s) |
    | the same at 40 MHz MCS 8 | 6.9 (3 s) | 5.2 (8 s) |
    | half bursts at MCS 8, of all | 30 % | 69 % |
    | video, median | 7.0 Mbit/s | 9.4 Mbit/s |
    | seconds at 40 MHz | 5 of 121 | 14 of 66 |
    | half bursts failed / picture errors | 0.20 % / 5 | 0.21 % / 1 |

    The disturbance was as strong as before (samples at 20 MHz, full power, as they came: -15.3 dB, before -14.8), so the gain is the correction's. Not the same path flown, so rate, width and bitrate compare
    only roughly. 40 MHz still does not last: in spells of 2 to 4 s the passes climb to 6 to 10 and a few half bursts fail, then it goes back to 20 MHz. 6 overruns, all in seconds next to a width change.

    **40 MHz through a short dip** (2026-12-25, flown, see below). All five times it left 40 MHz in that flight, 4 to 7 passes a half burst were followed by 2 to 7 failed ones within a
    second; there is time for some 42 passes, so time was not short. The rate fell to MCS 6, the width policy took that for too much and went to 20 MHz within 0.2 s, and stayed away 2, 4, 8
    and 16 s. Only the fifth time the signal was weak. Now the width waits (architecture.md, "Which width"). The policies' simulation, 30 times 60 s each, before / now:

    | | s of 60 at 40 MHz | half bursts failed | width changes |
    |---|---|---|---|
    | a dip of 0.05 to 0.3 s every 3 to 10 s | 21 / 43 | 1.14 / 1.32 % | 8.8 / 5.8 |
    | every 1 to 3 s | 7 / 19 | 2.07 / 2.69 % | 9.0 / 8.9 |
    | slow fading by 6 dB | 16 / 16 | 0.06 / 0.04 % | 8.8 / 8.8 |
    | no dips; or too weak for 40 MHz | 60; 0.3, both | 0, both | 0; 1, both |

    So it holds 40 MHz about twice as long at the price of a few more failed half bursts. What the dips are is open. For that the log now has the half bursts around such failures (`include/fpvos_fall.h`, "half bursts failed
    at"): 32 before and 24 after, with rate, passes, failed pairs, our overruns, bursts that were not there, power and gain. At most one a second and 200 a session.

    **Flown** (2026-12-25 17:50, flight unit, four antennas, with MCS 10's larger USB slot, 61 s at full power): 40 MHz in 54 of 61 s (14 of 66 the flight before), 88 % of the half bursts at MCS 8, 0.18 % failed
    (0.21), no decoder error, video 11.8 Mbit/s in the median (9.4). Not the same path. Passes at 40 MHz MCS 8: 3.9.

    **One bad half burst cost four or five** (2026-12-25, fixed, flown). In 7 of that flight's 9 reports a half burst takes 82 to 118 passes and fails, the next gets none and fails whole, then
    comes an overrun and in 6 of them a missed burst. `burst_pairs()` gave the first half half of the time that was left, but reckoned that anew for each of its 8 jobs, so it could take nearly all. A model with
    the bridge's times gives 125 passes, 0 for the second half and 0.6 ms too late. Now the second half's symbols and a pass for each of its pairs are set aside (`fpvos_wide_first()`): 61 and 16 passes, done
    0.2 ms before the next burst. Where both halves can be corrected in time, nothing changes. On the bench with
    the gain turned down until half bursts failed, the two halves took some 50 and 27 passes, 77 and 9 before; no overrun, but there was none before either. What makes the first one bad is open.
    Flown at 18:05 (60 s at full power): overruns 7 -> 0, a second half without a pass 7 times -> once, blocks lost for good 19 -> 10. But as many half bursts failed (48, before 50), and 40 MHz in 34 of 60 s only (54 of 61):
    6.1 passes there (4.1), so more was on the air or in the way.

    **A lost burst no longer lowers the rate** (2026-12-25, bench, not flown). What was left of that flight's losses are mostly single bursts lost whole, both halves, with readable ones next to them. Two failed in a window of 64
    sent the link to MCS 6, and from there it had too little in reserve to be back within the 1.2 s that 40 MHz wait. Now it takes three in a window (`FPVOS_RATE_WIDE_BURST`; not at MCS 10), or as before three looks with failures,
    each within 1.5 s. In the model, with a burst lost every 2.5 s on average: 60 of 60 s at 40 MHz, 35 before. The price: 20 half bursts lost instead of 14 while a signal falls by 2 dB a second, 61 instead of 46 at 6 dB.

    **Were they misread, or was something on the air?** The log's report ("half bursts failed at") now ends with "close:", up to 16 half bursts around those that failed, each `#place[h]:fit,late,step;weights;sizes,angles`: h for a
    second half, how well symbol 0 fits (%), 1/16 samples behind its place, the carrier its symbols were turned back by, the four antennas' weights (%), and for each of its 12 data symbols the size of the pilots' sum
    (8: as the channel says) and its angle (1/16 turn). Sizes that fall in a few symbols only: something was on the air. Angles that run away, a fit or a place that differs from the neighbours': misread.

    **On the bench** (2026-12-25 18:30, the bench unit, four antennas, 25 mW): MCS 10 at 40 MHz live for the first time, 0 of 1,916 half bursts failed, 0.7 passes a half burst, up to 20 Mbit/s of video.
    The correction of the phase at MCS 10 (18:55, fixed rate, the same with and without it): passes a half burst with a clean signal 0.2 (0.4 to 0.5) at 20 MHz, 0.3 to 0.4 (0.8 to 1.2) at 40 MHz. With the signal fading both begin to fail within
    the same gain step or the next, at 20 MHz as at 40. At full power with the motors running, which it is for, it has not been tried.
    `--width=5` (bench only) crashed the video output: the table for MCS 10 went 5 KB past its buffer.

    **The probe** (`FPVOS_JOIN_PROBE`) did not begin on 4e137c9 (the link stayed at MCS 0), likely since the AP makes the requests (c28af87). 293b44b has the host ask by itself again; not tried since.
    On the ground none of 6,045 failed. No overrun. The rate still changed 44 times in 50 s.
    **The channel follows the pilots within a burst** (2026-12-25, 20 and 40 MHz; simulator, recordings and the DSP's simulator, not on the goggles yet). Half bursts
    lost at 20 MHz, MCS 8 with reflections 5 dB below the direct path, 35 dB, first / second half: at 20 m/s 73 / 83 % without, none with it; at 40 m/s 84 / 84 and 0 / 7 %. At 40 MHz, 20 m/s: 49 / 87 and 0 / 1 %.
    At the noise limit (8.5 dB) both lose about 3 %. Of the recording at 20 MHz whose signal changed within bursts 138 of 1,856 code words were wrong, now 6; the other
    recordings stay the same within the noise. `test/ar8030_burst_fade.c` is the tool.
    To do: `join --width=20 --mcs=8`, then `--width=40` on the goggles, failed half bursts, passes and overruns (against the build before it, as the switch is gone); then in flight.
    Open: a signal that is weak because of distance, not of our gain. To look at there: hunting between two rates, and the longest DSP job.

## Bench rules

- Antennas or loads on every port. Gain codes `0x00..0x15`. Bursts at most 2 ms with an unconditional TX off.
- Stock O4 restored after every run, nothing persistent on the goggles, `/system` and `/vendor` never written.
- The air unit's SoC reached 104 C without airflow and throttles until it is below 87 C: use a fan, keep runs short.
