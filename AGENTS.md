# AGENTS.md — working in tinkerglass-mod-fpvos

## Hard rules

1. **Never write `/system` or `/vendor`** on the goggles. All radio/DSP images
   must be loaded into volatile Sparrow2 RAM and torn down cleanly back to stock
   O4 firmware on exit or error.
2. **Never commit proprietary material:** no DJI firmware dumps, decrypted
   `IM*H` images, keys, device serials, decompiled vendor code, or Artosyn/Caddx
   vendor blobs.
3. **Keep `dji_glasses` preload lightweight:** no constructors (`tg_mod_init`
   only), no blocking I/O on UI threads, and never let spawned children inherit
   `LD_PRELOAD`. All radio, DSP, MAC, and video work runs out-of-process in
   `fpvos_view`.
4. **Constants belong in `contract.json`:** never scatter raw device paths or
   magic addresses across C files; declare them in `contract.json` and commit
   the regenerated `gen/tg_fpvos_contract.h`.

## Layout

| Path | Role |
|---|---|
| `mod.json` | Schema 3 tinkerglass manifest (`zv902` fw `1.0.1600`, `zv300` fw `1.0.900` and `1.0.1500`, `sdk: ^1.0.0`) |
| `contract.json` | Mod-local constants → `gen/tg_fpvos_contract.h` |
| `include/` | Shared C headers (`open8030_mac.h`, DSP/USB wire structs) |
| `channels.c` | The channel list (`tg_ui`) |
| `preload/` | `dji_glasses` preload library: Select Aircraft row, DJI UI, OSD, recorder, radio guard (`fpvos_preload.c`) |
| `service/` | Out-of-process `fpvos_view` binary (session supervisor, radio loader, Open8030 MAC, video/HUD, Kestrel UI & Companion) |
| `dsp/` | Sparrow2 CEVA-XC DSP & Cortex-M7 bridge sources / assembler tooling |
| `test/` | Host C unit tests (`cc -std=c11 -Wall -Wextra -Werror`), and the simulated link: the modem's own firmware on the PC (`fpvos_twin.sh`, Linux) |
| `docs/` | `architecture.md` (how it works, air interface), `status.md` (state, how to run it, open items), `n3.md` (Goggles N3), `tx_power_and_cal.md` (transmit power), and `iq_analysis.md` (IQ Blackbox analysis, log correlation, and video reconstruction) |

## Verification before committing

```sh
# 1. Host unit tests
cc -std=c11 -Wall -Wextra -Werror -Iinclude \
  service/open8030_mac.c test/open8030_mac_test.c -o /tmp/open8030_mac_test
/tmp/open8030_mac_test

# 1b. The whole link, simulated, after changes to the bridge or the DSP's receiver (Linux; on a Mac in docker)
sh test/fpvos_twin.sh

# 2. Build the release ZIPs with kestrel-gnd's library, and run every test (CONTRIBUTING.md)
cd /path/to/fpvOS
TINKERGLASS_MOD_SITE=/path/to/this/checkout TINKERGLASS_MOD_PIN=my-branch ./build.sh dji-goggles-3
# Or, with kestrel/libkestrel_goggles.a and kestrel/goggles.h staged in place:
# cd /path/to/tinkerglass && ./tg dev pack --dir=/path/to/tinkerglass-mod-fpvos

# 3. On-device hardware + live video-frame evaluation (after DSP/radio changes)
python3 test/bench_eval.py --serial <SERIAL> --tg-dir /path/to/tinkerglass
# Visually inspect the captured 1080p PNG frames before signing off.
```

## Commit style

- Concise one-line subject: `scope: imperative summary` (e.g., `mac:`, `dsp:`,
  `service:`, `preload:`, `docs:`), lowercase scope, no trailing period.
- Never add AI co-author trailers.
