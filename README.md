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

## Status

Every radio below boots its own unmodified firmware to the normal main screen.
"Pi" is the bare-metal hypervisor on a Raspberry Pi 4, where the radio's ARM code
runs natively on the Pi's cores. "PC" is the standalone emulator app on an
ordinary Windows, macOS or Linux computer (see below).

| | IC-705 | IC-7300 | IC-9700 | IC-7610 |
| --- | --- | --- | --- | --- |
| Boots to the main screen | Pi, QEMU, PC | Pi, QEMU, PC | Pi, QEMU, PC | Pi, QEMU, PC* (both CPUs) |
| LCD, keys, dial, touch | yes | yes | yes | partial (front panel still being finished) |
| Receive audio | yes | yes | yes | partial |
| Scope / waterfall | partial | yes | yes | partial |
| CI-V over USB / serial | yes | yes | yes | yes |
| Network remote (LAN) | n/a | n/a | receive, tested with a third-party client | n/a |
| Bluetooth, Wi-Fi, GPS | yes (GPS is a stand-in) | n/a | GPS over USB | not yet |
| SD card, update from SD | yes | update from SD | yes | partial |
| D-STAR | partial | n/a | partial | not yet |
| Maturity | most complete | most complete | most receive features | earliest |

\* The IC-7610 on a PC also needs a small front-panel description file that no
public tool produces yet; see `apps/emulator/README.md`.

Transmit is never keyed on any real radio; transmit paths exist only inside the
emulator.

## Layout

| Path | What it is |
| --- | --- |
| `hv/` | The hypervisor: the EL2 supervisor that runs a radio's firmware as a guest, under QEMU or on a bare-metal host. |
| `radios/` | One crate per radio (`ic7300`, `ic705`, `ic9700`, `ic7610`): the board, the peripherals, the front panel. |
| `crates/` | Shared models: the RZ/A1 SoC, the ARM/DSP cores, the SD-card and FAT code, the disassembler, and support crates. |
| `host/` | An optional bare-metal host target (Raspberry Pi 4). Not needed to run under QEMU. |
| `apps/emulator/` | `ohs-emulator`, the standalone PC emulator: one window, the radio's screen, keys, dial and touch, no Pi. |
| `crates/armv7a/`, `crates/armhost/` | This project's own ARMv7-A (Cortex-A9) interpreter and the run loop that drives it against a radio model. |
| `desktop/` | A desktop front-end for a radio running on a Pi, and `fwmod`, a data-driven firmware-customisation wizard (see below). |
| `examples/` | Worked examples, including a small firmware modification. |

The optional 3D radio view is **bring-your-own-model**: enable the `model3d`
feature and supply your own model asset. No radio model ships with this project
(the default build has the 3D view off).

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

Two apps are published for Linux (x86_64), Windows (x86_64) and macOS (Apple
Silicon) on the [Releases](https://github.com/OpenHamShack/hypervisor/releases)
page:

- **`ohs-emulator`**, the PC emulator: runs a radio's firmware on your computer.
- **`icom-hv-desktop`**, the front-end for a radio running on a Raspberry Pi.

The binaries are **unsigned**, so each platform warns on first launch. This is
expected; the step to run them anyway:

- **Windows**: SmartScreen may block it: choose **More info, Run anyway**.
- **macOS**: Gatekeeper blocks unsigned apps. After extracting, clear the
  quarantine flag, then open it:
  ```
  xattr -dr com.apple.quarantine "OHS Emulator.app" && open "OHS Emulator.app"
  ```
  (for the desktop front-end: `xattr -dr com.apple.quarantine icom-hv-desktop && ./icom-hv-desktop`)
- **Linux**: mark it executable: `chmod +x ohs-emulator`. It needs glibc 2.39 or
  later and ALSA (`libasound2`).

## Running a radio

You provide the firmware: an image you are entitled to use, for example an
official update file you downloaded. There are three hosts:

- **Your PC** (`ohs-emulator`, `apps/emulator/`): the easy one. Download it, pick
  the radio and your flash image, press Start. It runs the IC-705, IC-7300,
  IC-9700 and IC-7610 (see the note above) on this project's own CPU engine, entirely in-process, and
  faster than real time on a current machine. There are two clocks: **Fastest**,
  for getting about the radio quickly, and a **radio-faithful** clock, whose
  timers and blink rates are proportioned like the real radio's, either held to
  real time (1x) or run flat out. Measured from a cold start to the IC-705's
  main screen:

  | Host | Fastest | Faithful, flat out |
  | --- | ---: | ---: |
  | Apple M4 Mac mini | 7.0x real time | 2.3x |
  | Xeon workstation, Linux | 3.5x | 1.2x |
  | Small Windows 11 VM, no GPU | 1.1x | |

  Speaker audio plays on the IC-705 (Real time clock only); the other radios'
  speaker paths are wired but have no receive signal to play yet. See
  `apps/emulator/README.md` for the files each radio needs beside its flash
  image, the keyboard map, and the command line.
- **Raspberry Pi 4** (`hv/`, `host/`): the radio's ARM code runs natively on the
  Pi; the desktop front-end connects to the Pi over the network.
- **QEMU** (`qemu/setup.sh`): the same hypervisor under emulation, no hardware
  needed, for developers.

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
