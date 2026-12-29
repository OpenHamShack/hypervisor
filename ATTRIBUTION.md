# Attribution

This project is licensed under the MIT License (see `LICENSE`),
Copyright (c) 2026 Brian (GM4BRI) and the OpenHamShack project contributors.

## Derived work

This project grew from **jeskko's `ic7300-homebrew`**
(https://github.com/jeskko/ic7300-homebrew), an MIT-licensed IC-7300 emulator;
parts here — notably the firmware-customisation engine in `desktop/fwmod` —
derive from it. That work's copyright notice is preserved
verbatim in `LICENSES/icom-emu-MIT.txt` (© Jarkko Vääräniemi), as the MIT License
requires. The derived files were reworked for this project; any firmware data the
original referenced is **not** included here.

## Reading Icom's update files

The PC emulator takes Icom's official firmware update as downloaded and
decodes it on the user's machine (`crates/icomfw`). Its two decoding stages,
the autokey byte transform and Okumura LZSS, are ported to Rust from
**Dawid SQ6EMM's `icom_rza1_decode.py`**, MIT-licensed; that notice is kept
verbatim in `crates/icomfw/src/sq6emm.rs` and `LICENSES/SQ6EMM-MIT.txt`. The
update containers' header layout and the flash layouts the decoded domains are
placed in follow the MIT-licensed notes and tools of **icom-emu** (the
`ic7300-homebrew` lineage above; same `LICENSES/icom-emu-MIT.txt` notice). The
coding of the IC-7610's first releases (1.03 to 1.06), which differs from
SQ6EMM's, was worked out in this project from the files themselves. No Icom
firmware, and no data taken from it, is included.

## Third-party components

Third-party license texts are collected under `LICENSES/`. Each covers a component
used by this project; their notices are reproduced there verbatim, as their
licenses require. Before release, this list is reconciled against the crates the
shipping build actually links, so that every bundled or linked component with a
notice requirement is represented and nothing unused is implied.

The two bundled desktop fonts, **Manrope** and **Unbounded**, are licensed under
the SIL Open Font License 1.1; their complete OFL texts and provenance ship beside
the font files in `desktop/assets/fonts/` (`Manrope-OFL.txt`, `Unbounded-OFL.txt`,
`ATTRIBUTION.txt`).

## The Linux AppImage's runtime

The Linux download, `ohs-emulator-<version>-x86_64.AppImage`, begins with the
AppImage project's **type-2 runtime**, release `20251108` (commit `dd6cebed`)
from https://github.com/AppImage/type2-runtime, put there by **appimagetool**
`1.9.1` (https://github.com/AppImage/appimagetool, MIT, a build tool only).
The runtime is the small program that mounts or unpacks the image and starts
the emulator; our binary is a separate file inside the image. The runtime
itself is MIT-licensed (© probonopd), and, per its own `LICENSE`, contains
statically linked code from musl libc (MIT), libfuse (LGPL-2.1), squashfuse
(BSD-2-Clause), libzstd (BSD-3-Clause, dual-licensed with GPL-2.0) and zlib
(zlib licence); its complete source, including those libraries' build, is
published at the URL above.
Superseding AppImageKit, whose runtime needed libfuse2 on the user's machine,
it is the runtime the AppImage project now ships.

## Trademarks

"Icom" and the radio model names (IC-7300, IC-705, IC-9700, IC-7610, and others)
are trademarks of their respective owner. They are used here only to identify the
hardware this project emulates. This is an independent, unaffiliated project; see
`DISCLAIMER.md`.
