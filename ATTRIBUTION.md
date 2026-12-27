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

## Trademarks

"Icom" and the radio model names (IC-7300, IC-705, IC-9700, IC-7610, and others)
are trademarks of their respective owner. They are used here only to identify the
hardware this project emulates. This is an independent, unaffiliated project; see
`DISCLAIMER.md`.
