# Building the Vita port from source

The repository holds the port's own code. The parts translated from the game's program are
not in the repository. You recreate them from your own copy of the game with `recompiler/regen.py`,
and it checks that the result matches the release byte for byte.

## What you need

- Linux or WSL (Windows Subsystem for Linux), with Python 3.8+, CMake 3.10+ and `make`.
- [VitaSDK](https://vitasdk.org), with `$VITASDK` set.
- vitaGL and vitaShaRK installed into VitaSDK (the versions are listed in `THIRD_PARTY_NOTICES.md`).
- Your own game files, made with the extractor (see the README).

## Steps

```sh
# 1. game files from your patched disc (see README, "Installing")
python3 extractor/wpd_extract.py "path/to/Fire Pro Wrestling D (Japan).cue" --out wpd

# 2. the generated source files, from those game files (a few minutes)
python3 recompiler/regen.py wpd

# 3. build the VPK (the first build takes about 20 minutes: the translated game is ~25 MB of C)
mkdir -p vita/build && cd vita/build
cmake ..
make -j6
```

The result is `vita/build/wpd_bench.vpk`. With the library versions named in `THIRD_PARTY_NOTICES.md`,
its `eboot.bin` is identical to the release's.

## What regen.py makes

| File | Made by | From |
|---|---|---|
| `src/gen/` | `lift.py`, then `loophook.py` and `ctxhook.py` | `1ST_READ.BIN` |
| `src/natstrip.c` | `mknat.py` | the translation of 8C189E88 / 8C189B34 |
| `src/natstrip_uv.c` | `mknat_uv.py` | the translation of 8C18DF24 / 8C18E2E0 |
| `src/native_helpers.inc` | `mkhelpers.py` | the translation of seven graphics-library helpers |
| `src/native_gen_spark.inc` | `spark_inline.py` | the translation of 8C032792 and its helpers |
| `src/native_gen_crowd.inc` | `gen_inline.py`, `make_fast.py`, `crowd_post.py` | the translation of 8C046A74 and its helpers |
| `src/arm7_nat.c` | `arm2c.py` | the sound driver (SBL.BIN entry 0) |
| `src/arm7_hand_tab.h` | `gen_hand_tab.py` | the sound driver |

`overrides.txt` lists the game functions that the port replaces with its own native code, and
`known_targets.txt` the function starts found by running the game. `arm_cov.dat` and `arm_hot.dat`
mark which parts of the sound driver run and how often. None of these files contain game code.

These generated files are listed in `.gitignore`. Never commit them.

## Relinking only

If you only want to relink the port with a modified vitaGL, vitaShaRK or pthread-embedded (LGPL),
you don't need any of the above: use `relink-kit.zip` from the release (see `THIRD_PARTY_NOTICES.md`).
