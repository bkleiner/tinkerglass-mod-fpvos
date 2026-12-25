# fpvOS (`fpvos`)

A standalone [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) mod for
the **DJI Goggles 3 (`zv902`, firmware `01.00.1600`)** to receive
[fpvOS](https://github.com/gehee/fpvOS) / [Open8030](https://github.com/gehee/Open8030)
digital FPV links directly on the goggles' **Sparrow2 (C5) CEVA-XC DSP**.

> [!WARNING]
> **Early alpha.** The goggles pair and link with one air unit (BETAFPV P1 AIO running
> fpvOS kestrel-air) and show its live video, on the bench and on a few short flights.
> Other air units, long runs and range are untested.
> The mod needs no files besides itself: every table is in the source, and pairing
> writes the one file it keeps. See [docs/status.md](docs/status.md).

## Architecture at a glance

```text
fpvOS / AR8030 air unit (5 GHz OFDM, 5 to 40 MHz)
   ))) Sparrow2 RF front-end (4x RX, TX for the replies)
     ──► L1C (M7): runs the RF, timed TX, fills the IQ ring
     ──► our CEVA-XC DSP image: finds the air unit, combines antennas, FFT, equalizer, LDPC,
         and makes the symbols of our replies
     ──► AP (M7): follows the bursts, runs the replies, chooses rate and width
           ──USB bulk──► fpvos_view (Goggles 3 Linux)
                           ├── packets from the corrected bits, Open8030 MAC
                           ├── session supervisor, pairing
                           └── VC8000D HEVC → video plane, OSD in DJI's UI
```

## Developing locally

Requires an upstream [tinkerglass](https://github.com/tinkerglass-org/tinkerglass)
checkout (`main`, Node ≥ 24, `pnpm`, Android NDK r25+).

```sh
# 1. Host unit tests: this one is the Open8030 MAC/control codec, the others are in test/
cc -std=c11 -Wall -Wextra -Werror -Iinclude \
  service/open8030_mac.c test/open8030_mac_test.c -o /tmp/open8030_mac_test
/tmp/open8030_mac_test

# 2. Pack a standalone schema-3 release archive from a tinkerglass checkout
cd /path/to/tinkerglass
./tg dev pack --dir=/path/to/tinkerglass-mod-fpvos

# 3. Or develop via mods-external/
ln -s /path/to/tinkerglass-mod-fpvos mods-external/fpvos
./tg dev build
./tg dev push fpvos            # RAM-only install; power-cycle undoes it
./tg logs -f --mod fpvos
```

## Safety

- **Zero writes to `/system` or `/vendor`.** Our AP, L1C and DSP firmware is loaded
  into volatile radio RAM only; exiting fpvOS or power-cycling
  restores DJI's stock O4 radio firmware.
- **No proprietary blobs.** No DJI firmware dumps, keys, decompiled code, or
  Artosyn vendor binaries are committed to this repository.

## Documentation

- [Architecture and air interface](docs/architecture.md)
- [Status, how to run it, open items](docs/status.md)
- [Sparrow2 DSP & M7 staging notes](dsp/README.md)
- [Agent & contributor rules](AGENTS.md)

## License

AGPL-3.0-or-later; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
Not affiliated with, authorized, or endorsed by DJI, Artosyn, Caddx, BETAFPV, or Skyzone.
