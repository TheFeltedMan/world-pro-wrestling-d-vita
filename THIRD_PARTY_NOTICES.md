# Third-party software

The VPK is statically linked with the libraries below.

| Library | Used for | Licence | Version used |
|---|---|---|---|
| [vitaGL](https://github.com/Rinnegatamante/vitaGL) | OpenGL on the Vita's GPU | LGPL-3.0 | commit `86a0c90141a6b8d68fa458470e41aa297b0abcab` |
| [vitaShaRK](https://github.com/Rinnegatamante/vitaShaRK) | compiling shaders on the Vita | LGPL-3.0 | commit `df24065e65098b2d1ac533760109ad4367573f28` |
| [pthread-embedded](https://github.com/vitasdk/pthread-embedded) (VitaSDK) | threads | LGPL-2.1 or later | commit `11d2e5722d98c86f33c908fc47b2cf6e55205db5` |
| libmathneon (math-neon, Lachlan Tychsen-Smith) | NEON maths used by vitaGL | MIT | VitaSDK package |
| newlib, libstdc++, libgcc (VitaSDK) | C/C++ runtime | their own permissive licences / GCC Runtime Library Exception | VitaSDK built 2026-08-25 |
| vita-headers stubs, taiHEN stubs | system calls | MIT | VitaSDK |

vitaShaRK normally links SceShaccCgExt (GPL-3.0), which adds language extensions to the Vita's shader
compiler. The port's shaders don't need them, so the port doesn't link SceShaccCgExt. Instead it
provides two empty functions with the same names (`vita/main_vita.c`), and the shader compiler runs
unextended.

The shader compiler itself (`libshacccg.suprx`) is Sony's. It isn't included: each user extracts it on
their own Vita.

The options menu's font is rendered from **DejaVu Sans Mono Bold** (Bitstream Vera / DejaVu fonts
licence).

## Relinking with a modified library (LGPL)

Each release includes:

- **`relink-kit.zip`**: the port's object files, exactly as linked into the VPK, its LiveArea images, and
  `link.sh`, which runs the release build's link and packaging steps. Install your modified vitaGL,
  vitaShaRK or pthread-embedded into VitaSDK and run `./link.sh`. With the unmodified versions above,
  it rebuilds the release's `eboot.bin` exactly.
- **`vitaGL-src-86a0c90.zip`**, **`vitaShaRK-src-df24065.zip`** and **`pthread-embedded-src-11d2e57.zip`**:
  the complete source of the library versions used.

Some of the object files are compiled from code translated from the game's own program. Like the VPK
itself, they are only useful with your own copy of the game, and they are provided only so that the
libraries above can be relinked.
