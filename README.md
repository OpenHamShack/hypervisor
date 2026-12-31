# OpenHamShack hypervisor

Clean-room emulators for several Icom amateur-radio transceivers. The emulator
boots the radio's own control firmware on an emulated model of its hardware, so
you can run, inspect, and experiment with the radio's software without the
physical radio in front of you.

Supported models: **IC-7300**, **IC-705**, **IC-9700**, **IC-7610**.

## New in v0.3.2

- **The IC-7610's LAN.** Its own RS-BA1 network server is reachable: a
  client logs in, drives the radio over CI-V and receives its audio. Checked
  with wfview 2.03 on releases 1.03, 1.30 and 1.45. LAN audio was silent
  before (the radio's internal audio links ran ahead of the receiver from
  power-on, which also silenced its recorder); both now carry sound.
- **English from the first start.** A new IC-7610, and a new IC-9700 on an
  E update, came up with Japanese menus (and the 9700 with Japan's band
  plan) because the emulator gave the radio no region diodes. A new 7610 is
  now a European radio; a new 9700 follows its update. Radios already in use
  keep their settings.
- **Scope hints.** A new IC-9700 or IC-7610 says, the first time it starts,
  how to show its scope. A new 7610's scope is off as Icom's factory reset
  leaves it, and the 9700's mini scope is unavailable in Dualwatch, as on the
  radio (hold SUB AF to leave Dualwatch).
- **KiwiSDR waterfall** levels now agree with the S-meter (they read about
  11 dB high).
- **Changing the IC-9700's speed while it runs** no longer closes the app.
- **A Linux AppImage for aarch64** (64-bit Arm, such as a Raspberry Pi 4 or 5
  running a 64-bit desktop) beside the x86_64 one.
- `--tap X,Y@SECONDS` touches the screen from the command line.

## New in v0.3.1

- **The IC-7610 at real time.** Its Front CPU and its display now run on
  cores of their own beside the main processors, meeting them at fixed points
  of emulated time, so a run is the same on any number of cores. Measured at
  the Fastest clock: about 1.0x real time on 2 cores, 1.4x on 4 and 1.6x on 8,
  up from about 0.6x. At Real time its speaker keeps up once booted.
  `OHS_EMU_THREADS` sets the number of threads (1 restores the single-thread
  run).
- **Faster for every radio.** The screen is copied about 30 times a second
  instead of after every slice of emulated time (the IC-9700 went from about
  5.2x to 6.1x), and device reads that change nothing, and interrupt
  acknowledgements, take a short path, proven to give a byte-identical boot
  (3-7% less work at boot on the IC-705, IC-7300 and IC-9700).

## New in v0.3.0

The PC emulator (`ohs-emulator`) grows from a screen in a window into a radio
you can use:

- **A clickable radio body.** Each radio is drawn in 3D, face on, with every
  key, knob and the dial working under the mouse. The bodies that ship are
  unbranded (no maker's wordmark or badges) and MIT like the rest; a model
  file of your own loads instead if you have one.
- **Icom's own update, as downloaded.** Drop the official update `.zip` on
  the window; the app decodes it on your machine (`crates/icomfw`). All 86
  official releases held for the four radios reach their operate screen.
- **Auto power-on.** A new radio found in standby is switched on at Start by
  holding its POWER key, as you would.
- **CI-V over TCP, a virtual serial port, and the LAN.** wfview, WSJT-X,
  hamlib, flrig and loggers drive the emulated radio as they would the real
  one; the IC-9700's own RS-BA1 network server is reachable over UDP.
- **Receive from a real receiver.** The radio hears a public KiwiSDR, an
  rtl_tcp dongle on your network, or an I/Q recording through its own receive
  path: speaker audio, S-meter, scope and waterfall (`crates/sdrsrc`).
- **The IC-7610 without extra files.** Its Front CPU runs its own program on
  a model of the RX210 (`crates/rx`), so no front-panel description is needed.
- **A Linux AppImage** that runs on Debian 11, Ubuntu 22.04 and newer.

## Known limits in v0.3.2

- The IC-7610 boots slower than real time (its first ten or so seconds) and,
  on a PC with one core, runs below real time throughout, where its live
  speaker audio breaks up (the window says so).
- At the Fastest clock, LAN audio arrives faster than real time; clients
  buffer or drop the excess.
- The IC-9700's full LAN session has been checked only with SDR-Control on
  iOS, and the IC-705's LAN not at all.
- The rtl_tcp source is tested in code only, not yet against a real rtl_tcp
  server and dongle.
- The aarch64 AppImage is built and its libraries checked, but has not yet
  been run on Arm hardware by the project.
- The Windows build is unsigned, so SmartScreen warns on first launch.
- The macOS build is not yet notarised, so Gatekeeper needs the quarantine
  flag cleared (below).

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
| Boots to the main screen | Pi, QEMU, PC | Pi, QEMU, PC | Pi, QEMU, PC | Pi, QEMU, PC (both CPUs) |
| LCD, keys, dial, touch | yes | yes | yes | partial (front panel still being finished) |
| Receive audio | yes | yes | yes | yes (PC: breaks up, see Known limits) |
| Scope / waterfall | partial | yes | yes | partial |
| CI-V over USB / serial | yes | yes | yes | yes |
| Network remote (LAN) | PC, over its WLAN | n/a | Pi and PC, the firmware's own server | not yet |
| Bluetooth, Wi-Fi, GPS | yes (GPS is a stand-in) | n/a | GPS over USB | not yet |
| SD card, update from SD | yes | update from SD | yes | partial |
| D-STAR | partial | n/a | partial | not yet |
| Maturity | most complete | most complete | most receive features | earliest |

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
| `crates/icomfw/` | Decodes Icom's official update files into the images each radio boots, on the user's machine. |
| `crates/sdrsrc/` | Receive sources for the PC emulator: KiwiSDR, rtl_tcp and I/Q recordings. |
| `crates/rx/` | A clean-room Renesas RX interpreter (the IC-7610's RX210 Front CPU). |
| `apps/emulator/assets/` | The four unbranded 3D radio bodies the PC emulator ships. |
| `tools/appimage/` | Builds the Linux AppImage in a pinned Debian 11 container. |
| `desktop/` | A desktop front-end for a radio running on a Pi, and `fwmod`, a data-driven firmware-customisation wizard (see below). |
| `examples/` | Worked examples, including a small firmware modification. |

The PC emulator ships four unbranded 3D bodies (`apps/emulator/assets/`), built
in. The Pi's 3D radio view stays **bring-your-own-model**: enable the `model3d`
feature and supply your own model asset (the default build has it off).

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

Two apps are published for Linux (x86_64 and aarch64), Windows (x86_64) and
macOS (Apple Silicon) on the
[Releases](https://github.com/OpenHamShack/hypervisor/releases) page:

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
- **Linux**: see the next section. A plain `ohs-emulator` binary is published
  too; it needs glibc 2.39 or later (Ubuntu 24.04, Debian 13) and ALSA.

### The PC emulator on Linux

The emulator comes as one file, `ohs-emulator-<version>-x86_64.AppImage` or
`ohs-emulator-<version>-aarch64.AppImage` for a 64-bit Arm machine (a
Raspberry Pi running a desktop Linux rather than Raspberry Pi OS Lite, an Arm
laptop), which runs as it is, with nothing to install or unpack. Make it
executable once, then double-click it or start it from a terminal:

```
chmod +x ohs-emulator-*.AppImage
./ohs-emulator-*.AppImage
```

It has been run (an IC-705 imported from Icom's update and brought to its main
screen, in the screen view and with the radio's body drawn) on **Debian 11,
Ubuntu 22.04, Debian 12, Debian 13 and Fedora 45**, x86_64. It needs glibc 2.31
or later (Debian 11's), so distributions based on Ubuntu 22.04, Linux Mint 21
among them, should run it for the same reason, though only those named have
been tried. A desktop's own OpenGL, X11
or Wayland, and ALSA (`libasound2`) are used; every desktop install has them.

The aarch64 build is the same source, the same Debian 11 glibc floor, cross-
compiled in the identical container (`tools/appimage/build.sh ... aarch64`);
it has been confirmed to start and load every shared library it needs under
qemu-user emulation (there is no aarch64 machine in this project's own CI
yet - `ubuntu-24.04-arm` is pinned in `tools/release-docs/appimage-ci-job.yml`
for whenever this moves to the public repo), and is otherwise untested on
real Arm hardware - say if it does not run on yours.

An AppImage mounts itself with FUSE. This one carries its own FUSE library, so
unlike many AppImages it does **not** need `libfuse2` (which Ubuntu stopped
installing by default at 22.04); it needs only the `fusermount` program, from
the `fuse3` package, which desktop installs normally have (if it says no
suitable fusermount was found: `sudo apt install fuse3`, or `sudo dnf install
fuse3`). Where there is no FUSE at all (a container, some locked-down
machines), run it without mounting, at the cost of a slower start:

```
./ohs-emulator-*.AppImage --appimage-extract-and-run
```

Settings, the imported firmware and the radio's EEPROM go in
`~/.config/ohs-emulator/` (or `$XDG_CONFIG_HOME/ohs-emulator/`), never inside
the AppImage, so replacing the file with a newer one keeps them.

## Running a radio

You provide the firmware: Icom's official update for your radio, downloaded
from Icom's website. Nothing of Icom's ships with this project. There are
three hosts:

- **Your PC** (`ohs-emulator`, `apps/emulator/`): the easy one. Download it,
  pick the radio, drop Icom's update `.zip` (or the `.dat` inside it) on the
  window and press Start. The app checks the file is for that radio, builds
  the radio's flash images from it on your machine, and keeps them for next
  time. A new radio starts with an erased settings EEPROM, as a new radio does:
  the IC-7300, IC-9700 and IC-7610 come up switched off, and the app holds
  their POWER for you (untick **Switch the radio on at start** to do it
  yourself). Every official release we hold, 86 across
  the four radios, has been run this way to its operate screen; the app
  shows whether the one you picked is among them. It runs the IC-705,
  IC-7300, IC-9700 and IC-7610 on this project's own CPU engine, entirely
  in-process, and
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

  Speaker audio plays on all four radios (Real time clock only) once the
  radio has something to hear (below). On a PC that cannot hold 1x the
  window says "Too slow for live audio on this PC" and the sound breaks up;
  everything else carries on. See
  `apps/emulator/README.md` for where it keeps the images and the EEPROM, the
  flat-image route for firmware you have built yourself, the keyboard map, and
  the command line.

  **Connecting software.** The emulated radio has the real one's control
  interfaces, so wfview, SDR-Control, WSJT-X and anything through hamlib,
  flrig and loggers can drive it. Under **Interfaces** in the window, for
  each radio:

  - *CI-V over TCP* (IC-705, IC-9700, IC-7610): the raw CI-V stream on
    `127.0.0.1:7300`, as the Pi build serves it, e.g.
    `rigctl -m 3081 -r 127.0.0.1:7300` for the IC-9700.
  - *A serial port* (all four), what the radio's USB cable is to a PC. On
    Linux and macOS the app makes it itself and keeps a fixed link to it,
    `~/.config/ohs-emulator/<radio>-civ` (macOS: under
    `~/Library/Application Support/`); on Windows install com0com, make a
    pair, give the app one end and the program the other.
  - *LAN* (IC-705, IC-9700): the radio's own RS-BA1 server on UDP
    50001-50003. Turn on Network Control and add a network user in the
    radio's menu first, as on the real radio.

  Everything listens on this computer only unless you tick "Listen on the
  network". Every byte a program reads comes from the radio's firmware.

  **Hearing signals.** A PC has no antenna, so until you give the radio a
  receiver its screen says "No receiver". Under **Receiver** in the window
  choose one and press Connect; the radio then hears it through its own
  receive path: speaker audio in AM, FM, SSB and CW, and its own S-meter,
  scope and waterfall. A new IC-7610 starts with its scope switched off, as
  Icom's factory reset leaves it: push M.SCOPE once (it stays on from then).
  A new IC-9700 shows both bands (Dualwatch), when it has no mini scope:
  hold M.SCOPE for the spectrum scope, or end Dualwatch (hold the lower AF
  knob) and push M.SCOPE for the mini scope.

  - *Public KiwiSDR*: a shared receiver on the internet, picked from a list
    of the world's (nearest first if you give your locator). 0-30 MHz, so
    HF on the IC-705, IC-7300 and IC-7610; please keep sessions short.
  - *Network SDR (rtl_tcp)*: a USB SDR dongle on your network. This is the
    one for the IC-9700's 2 m and 70 cm.
  - *Recording*: an I/Q `.wav` or SigMF recording, typed or dropped on the
    window. Tune the radio to where it was recorded.

  Tune the radio as usual and the receiver follows it. If the radio is
  outside what the receiver can reach, its screen says so. The choice is
  remembered and reconnected next time.

  The S-meter reads the same on all four radios, on the IARU scale (S9 =
  -73 dBm, 6 dB an S-unit). How true the dBm is depends on the source, and
  the Receiver panel says which: a KiwiSDR's level is its own calibrated
  S-meter; a recording is calibrated if its metadata gives a
  `full_scale_dbm`; rtl_tcp at a fixed gain uses a typical dongle figure;
  anything else is estimated from the band's noise, so a quiet band reads
  about S2-S4 but the absolute level is a guess.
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
`LICENSES/icom-emu-MIT.txt` as the MIT License requires. The update-file
decoder is ported from Dawid SQ6EMM's MIT-licensed `icom_rza1_decode.py`
(`LICENSES/SQ6EMM-MIT.txt`). See [ATTRIBUTION.md](ATTRIBUTION.md).

Please read the [DISCLAIMER](DISCLAIMER.md): "Icom" and the radio model names are
trademarks of their owner; this is an independent project, not affiliated with or
endorsed by Icom, and you are responsible for using firmware only as you are
licensed to.
