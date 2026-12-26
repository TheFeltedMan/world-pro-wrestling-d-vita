# Fire Pro Wrestling D for PS Vita

A native PlayStation Vita port of **Fire Pro Wrestling D** (Spike, Dreamcast, 2001), played with
KactusKen's [English translation](https://github.com/kactusken/Fire-Pro-Wrestling-D-English).

The game's SH-4 program is statically recompiled to C and runs natively on the Vita's ARM CPU. The
Dreamcast's graphics chip is redrawn with vitaGL, and its sound chip is emulated. **No game data is
included.** You need your own copy of the game, and a tool in this repository turns it into the files
the port needs.

> **Status: v1.0 (build 227).** All game modes are playable. Most matches run at 60 fps on a stock
> 444 MHz Vita; see [Known issues](#known-issues) for the screens that don't.

## What you need

- A PS Vita or PS TV running HENkaku/Ensō (homebrew enabled, with "unsafe homebrew" allowed in
  HENkaku settings).
- **libshacccg.suprx** extracted on the Vita (`ur0:data/libshacccg.suprx`). The port compiles its
  shaders on the Vita, like other vitaGL homebrew. If you don't have it yet, extract it with
  [ShaRKBR33D](https://github.com/Rinnegatamante/ShaRKBR33D).
- About **1.2 GB** free on `ux0:`.
- Your own disc image of **Fire Pro Wrestling D (Japan)** (T-18805M), as the 50-track BIN/CUE dump
  (Redump), patched with **KactusKen's English translation v1.1 (Real Names)**. The other versions of
  the translation won't work, because the port was compiled from this one.
- A PC with **Python 3.8 or newer** to run the extractor (Windows, macOS or Linux).

## Installing

1. **Patch your disc with the translation.** Download the v1.1 patch from
   [KactusKen's releases](https://github.com/kactusken/Fire-Pro-Wrestling-D-English/releases/tag/v1.1)
   and follow his [How to patch guide](https://github.com/kactusken/Fire-Pro-Wrestling-D-English/blob/main/docs/HOW_TO_PATCH.md),
   using the **Real Names** patch on both files (the main one and the "(Track 03)" one). Work on a copy
   of your disc folder.
2. **Run the extractor** on the patched disc:

   ```
   python extractor/wpd_extract.py "path/to/your patched disc/Fire Pro Wrestling D (Japan).cue"
   ```

   It checks every track against the known checksums, so it tells you if the disc is the unpatched
   Japanese one, a different version of the translation, or not a clean dump. It then writes a folder
   called `wpd` (49 files, about 1.1 GB): the game's program with the port's small fix, and the disc's
   tracks 3 to 50. Your disc image itself is never changed.
3. **Copy the `wpd` folder to your Vita** as `ux0:data/wpd/`, for example with VitaShell over USB or FTP.
4. **Install `FirePro_D_Vita.vpk`** with VitaShell and start *Fire Pro Wrestling D* from the LiveArea.

The memory card is emulated: your saves go to `ux0:data/wpd/vmu_A1.bin`, which is created the first
time you play.

### Optional: the downloadable moves

Spike released 57 extra moves for this game as memory card downloads (FIREPROD.W00 to W56). If you have
your own copies, as `.VMS` save files or inside 128 KB emulator memory card images (Flycast's
`vmu_save_*.bin`, for example), the extractor can build them into the port so they are there from the
start, with no memory card needed:

```
python extractor/wpd_extract.py --dlc "path/to/your move files"
```

This writes `wpd/dlc_moves.bin`; copy it to `ux0:data/wpd/`. (`--dlc` can also be added to the full
extraction command.) Files are read in name order and the first one found for each move slot is used.
The moves appear at the end of the move lists in Edit mode. Delete `dlc_moves.bin` to go back. These
files are not included with the port.

## Controls and options

| Vita | Dreamcast |
|---|---|
| Cross / Circle / Square / Triangle | A / B / X / Y |
| L / R | L / R triggers |
| D-pad or left stick | D-pad |
| START | START |

Shortcuts: **L + R + SELECT** switches between 4:3 and 16:9, and **R + SELECT** switches between the
original and the simple shadows. Both are also in the options menu.

Hold **L + R** and press **START** at any time to open the port's options menu. The game pauses while it
is open, and your choices are kept for the next start:

| Option | Choices |
|---|---|
| Screen | 4:3 with black bars (default) or 16:9 widescreen |
| Menu sides | In 16:9: the extra screen area on menus is black, or shows custom art |
| Shadows | The original shadows, or simple oval ones (faster in big matches) |

## Known issues

- **A rare freeze on the wrestler select screen.** The sound keeps playing but the picture stops. It
  hasn't happened since build 214, but its cause hasn't been found. If it happens, please send
  `ux0:data/wpd/bench.txt` (see [Reporting problems](#reporting-problems)).
- **Frame rate** (stock 444 MHz):
  - The Spike Dome drops to 30 fps in its busiest scenes (the game's own work is just over the 60 fps
    budget there).
  - Entrances run at 20-30 fps. The Dreamcast also runs them at 30.
  - The Elimination team select and Edit Team screens run at 30-45 fps.
  - Battle Royales at high match speed (400% and up) run at about 35-40 fps.
- The spotlight on the Spike Dome ramp sometimes flickers during entrances.
- **Loading** a save from the memory card takes a few seconds.
- The network mode (DreamPassport) can't connect to anything. Sega's servers are gone.

## Reporting problems

Please open an issue with what you were doing when it happened, and attach
`ux0:data/wpd/bench.txt` (the current session's log) and `bench_prev.txt` (the session before). For a
detailed performance log, create an empty file `ux0:data/wpd/debug_log.txt` before starting the game.

## How it works

- **CPU:** a static recompiler (`recompiler/lift.py`) turns the game's SH-4 code into C, one C function
  per game function. Interrupts, the game's task switching and its use of the CPU's caches and store
  queues are handled by a small runtime (`src/sh4rt.c`). The hottest routines (lighting, sprite and
  strip senders, the copy loops) also have hand-written or generated native versions. Each one is
  checked against the translated code for identical memory traffic and register results.
- **Graphics:** the game's display lists for the Dreamcast's PowerVR chip are decoded on a second core
  and drawn with vitaGL on a third (`src/ta_render.c`, `src/gpu_vita.inc`).
- **Sound:** the Dreamcast's sound chip (an ARM7 CPU running the game's sound driver, and a 64-voice
  mixer) is emulated. The driver is translated to native code, and the mixer uses NEON
  (`src/arm7*.c`, `src/aica.c`).
- **Disc:** CD audio and the game's file reads come straight from the disc's tracks in `ux0:data/wpd/`.

## Building from source

The repository holds the port's own code. The C code generated from the game's program is not included:
it is produced from your own `1ST_READ.BIN` by the recompiler. See [docs/BUILDING.md](docs/BUILDING.md).

## Credits

- **KactusKen** and contributors: the
  [English translation](https://github.com/kactusken/Fire-Pro-Wrestling-D-English), and its technical
  notes on the game.
- **Rinnegatamante** and contributors: [vitaGL](https://github.com/Rinnegatamante/vitaGL) and
  [vitaShaRK](https://github.com/Rinnegatamante/vitaShaRK).
- The [VitaSDK](https://vitasdk.org) team and the Vita homebrew community.
- **Flycast**, used as the reference for checking the port's output.
- Fonts: DejaVu Sans Mono (options menu).

## AI disclosure

The port was developed with the help of Claude (Anthropic): the recompiler, runtime, renderer, sound
emulation and tools, under my direction and with testing on real Vita hardware.

## Legal

A non-commercial fan project, not affiliated with or endorsed by Spike, Spike Chunsoft or any other owner
of Fire Pro Wrestling D. The game and its contents belong to their respective owners. This repository
and its releases contain no disc image and no game files. You need your own copy of the game.

The port's own code is released under the GNU Lesser General Public License v3.0 (see `LICENSE` and
`COPYING`). The VPK links vitaGL and vitaShaRK, which are LGPL-3.0. See
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for the libraries, their licences, and how to relink
the port with a modified version of them.
