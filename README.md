# OpenHamShack hypervisor

Clean-room emulators for several Icom amateur-radio transceivers. The emulator
boots the radio's own control firmware on an emulated model of its hardware, so
you can run, inspect, and experiment with the radio's software without the
physical radio in front of you.

Supported models: **IC-7300**, **IC-705**, **IC-9700**, **IC-7610**.

## What this is, and what it is not

- It is a **clean-room** hardware model. Every device model here was written from
  datasheets and from observing how the hardware behaves — not by copying anyone's
  source, and not by extracting data out of the radio's firmware.
- It is **bring-your-own-firmware (BYOF)**. No Icom firmware ships with this
  project, and none is required to build it. To actually boot a radio you supply a
  firmware image you are entitled to use (for example, an official update file you
  downloaded). The emulator reads it at run time; nothing is redistributed.
- It is **receive / bench only**. Nothing here keys a real transmitter. This is a
  software emulator; it does not touch radio hardware.

## Layout

| Path | What it is |
| --- | --- |
| `hv/` | The hypervisor: the EL2 supervisor that runs a radio's firmware as a guest, under QEMU or on a bare-metal host. |
| `radios/` | One crate per radio (`ic7300`, `ic705`, `ic9700`, `ic7610`): the board, the peripherals, the front panel. |
| `crates/` | Shared models: the RZ/A1 SoC, the ARM/DSP cores, the SD-card and FAT code, the disassembler, and support crates. |
| `host/` | An optional bare-metal host target (Raspberry Pi 4). Not needed to run under QEMU. |
| `desktop/` | A desktop front-end, and `fwmod`, a data-driven firmware-customisation wizard (see below). |

The optional 3D radio view is **bring-your-own-model**: enable the `model3d`
feature and supply your own model asset. No radio model ships with this project
(the default build has the 3D view off).
| `examples/` | Worked examples, including a small firmware modification. |

## Build

The workspace pins its toolchain in `rust-toolchain.toml`. A normal checkout
builds with a stable Rust and `cargo`. The repository is self-contained: it
fetches no fonts, scripts, or assets at build or run time.

```
cargo build
cargo test
```

A `Containerfile` is provided for a reproducible build image, and `qemu/setup.sh`
helps stand up a QEMU that can host a guest.

## Prebuilt binaries

The desktop front-end is published for Linux, Windows and macOS on the
[Releases](https://github.com/OpenHamShack/hypervisor/releases) page. The macOS
build is Apple Silicon (arm64).

The binaries are **unsigned**, so each platform warns on first launch. This is
expected; the step to run them anyway:

- **Windows** — SmartScreen may block it: choose **More info → Run anyway**.
- **macOS** — Gatekeeper blocks unsigned binaries. After extracting, clear the
  quarantine flag and run it from Terminal:
  ```
  xattr -dr com.apple.quarantine icom-hv-desktop && ./icom-hv-desktop
  ```
- **Linux** — mark it executable: `chmod +x icom-hv-desktop`.

## Running a radio

You provide the firmware. Point the emulator at an update file you are entitled to
use; it boots that image on the emulated board. See each radio crate's README for
the exact invocation and what state it reproduces.

## The firmware-customisation wizard (`desktop/fwmod`)

`fwmod` applies **recipes** — small, declared edits — to a firmware image you own,
checked against a **table** that describes that build. Both recipes and tables are
**bring-your-own**: this project ships none for real radios. It does ship a
synthetic `DEMO-RX` radio and a worked recipe so the tool is usable and testable
with no firmware at all. See `desktop/fwmod/docs/` for the recipe and table formats.

## Licence

MIT — see [LICENSE](LICENSE). This project grew from jeskko's
[`ic7300-homebrew`](https://github.com/jeskko/ic7300-homebrew), an MIT-licensed
IC-7300 emulator; that work's copyright notice is preserved in
`LICENSES/icom-emu-MIT.txt` as the MIT License requires. See
[ATTRIBUTION.md](ATTRIBUTION.md).

Please read the [DISCLAIMER](DISCLAIMER.md): "Icom" and the radio model names are
trademarks of their owner; this is an independent project, not affiliated with or
endorsed by Icom, and you are responsible for using firmware only as you are
licensed to.
