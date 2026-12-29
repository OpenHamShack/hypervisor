# OHS Emulator

A single-window, bring-your-own-firmware emulator for the IC-705, IC-7300,
IC-9700 and IC-7610. It runs each radio's production Board in-process; it
needs neither a Pi nor a network connection.

Build on a PC with `cargo build --offline -p emulator --release --target
x86_64-unknown-linux-gnu` (use the native Windows/macOS target on those systems).
Linux builds need ALSA development libraries for CPAL. Firmware is never
distributed with this app. Pick the radio in the window (it is not guessed from
the file: the 705 and 9700 flashes are the same size, and telling them apart
would mean looking for something of Icom's inside the image), then supply:

| Radio | Firmware path | Beside it |
| --- | --- | --- |
| IC-705 | 16 MiB flat main flash | `fpga-flash.bin` (up to 2 MiB) |
| IC-7300 | 8 MiB flat main flash (a raw 64 MiB chip dump needs normalising to the flat 8 MiB image first) | `eeprom.img`, 16 KiB |
| IC-9700 | 16 MiB flat main flash | `eeprom.img` (256 KiB, four raw halves), else `eebackup/seed/seed{0..3}.bin` |
| IC-7610 | 16 MiB flat Main flash | `sub-program.bin`, `sub-flash.bin`, `eeprom.img` (16 KiB), `front-panel.bin`; `addresses.cfg` optional, see below |

The 9700's settings get the same "was on" power-on bit pc_run sets, in memory
only, so it boots operating rather than into standby; files are never written.
The 705, 7300 and 9700 play their speaker output on the paced Real time clock;
the 7300 and 9700 have no receive signal to play yet, so they are silent in
practice. The 7610 has no speaker output in this app yet.

## The IC-7610: two CPUs, one extra config file

The 7610 is the one radio in this app with two Cortex-A9s - Main (the flash
you pick) and SUB/display, which composites the panel - sharing a CS2
mailbox. The worker steps them cooperatively (`src/ic7610.rs`, ported from
`radios/ic7610/examples/paired/mod.rs`); `radio::Model::is_dual()` is how it
tells this radio apart from the other three's single-engine path, and
`radio::Loaded` never builds one.

Beside the flash you pick, the window needs:

- `sub-program.bin` - SUB's application image. It has no SPI flash of its own
  in this harness, so its program is loaded straight into RAM.
- `sub-flash.bin` - SUB's flash-bus resources (graphics assets and the like),
  up to 16 MiB.
- `eeprom.img` - Main's physical EEPROM, 16 KiB.
- `front-panel.bin` - a 150-byte description of the Front CPU's panel
  (identities, keys, encoders, pots, touch) in this project's IHVFP01 format.
  It is not a dump of anything: it is built from a reviewed description by a
  tool that is not public yet, so for now the IC-7610 runs in this app only
  for developers who have one. It is never distributed with this app.
- `addresses.cfg` (optional) - a small text file, `key=0xHEX` lines, blank
  lines and `#` comments ignored:
  - `sub-entry` (optional) - SUB's entry point. SUB's *load address* and
    *vector base* are not firmware-specific (both are `ic7610::MAIN_ENTRY`,
    0x2000_5000 - every RAM-resident image in this family starts there,
    `hv/src/v1check.rs`'s v1 proofs), so neither needs a file. Its entry
    point used to be the one address this file had to carry, since it is
    some offset into this particular SUB image's own startup code past its
    vector table. `sub_entry_from_vector_table`
    (`src/ic7610.rs`) now reads it straight from `sub-program.bin`'s own
    reset vector instead - plain ARMv7-A decoding (a `B`/`BL` or
    `LDR PC, [PC, #imm]` at vector-table slot 0, the two forms every
    Cortex-A startup file uses), not a firmware-specific constant. Give
    `sub-entry` here only to override that decode, or if it ever fails for
    some SUB image (the error names what was tried).
  - `main-idle`, `sub-idle` (optional) - the guest program counter each CPU
    idles at. Purely a wall-clock optimisation: knowing it lets a parked CPU
    skip idle time at Fastest instead of spinning through it one instruction
    at a time. Leaving either out costs speed, never correctness.

A missing or wrong-sized companion file is refused by name before any Board
is built, the same as the other radios' `fpga-flash.bin`/`eeprom.img`.

The CPU engine is `armv7a` (crates/armv7a), our own MIT interpreter, compiled
in. The execution loop drives it through `armhost::Engine`, so another engine
could be dropped in at that seam without special-casing it.

Three clocks, picked from the window: **Fastest** (32 ns/instruction, unpaced,
no fidelity claim - the default; 3 ns on the IC-9700 for now, whose LCD stays
black at 32 ns until a separate device-timing fix lands - see `pace.rs`); **Real time (1x)** (2 ns/instruction, paced
to wall time, so timers and blink rates match a real IC-705's); **Faithful,
flat out** (the same 2 ns/instruction model, unpaced - every timer still
proportioned like the real radio's, but run as fast as the host can, for
testing against the faithful clock without waiting on it).

Audio starts **muted** on a fresh settings file. Unmute and choose Real time
(1x) to hear Board speaker PCM through the default output device - it is the
only paced clock, so it is the only one audio plays on; Fastest and Faithful
drop audio. The real-time buffer starts at 60 ms, caps at 160 ms, resamples to
the device rate and skips old samples after stalls. This plays the model's
speaker; it does not add RF reception. A stopped session closes its device.

Stop joins the worker and releases the engine, Board and memory. Start boots
from disk; Reset does Stop then Start. Both discard any old LCD/input/audio.

Shortcuts resolve through the running radio's own panel table, so a key does
the same job on every radio (R is RIT_DTX on the 705, RIT on the others) and is
left out where a radio has no such control (C and N on the 7300).

Arrow Up/Right advances the main dial; Down/Left reverses it. Key repeat turns
continuously. The wheel over the LCD or dial turns it too (up = advance), and
the dial supports horizontal dragging. Panel shortcuts use press/release, so
holding them supplies long presses. Keyboard focus in the firmware field and
window focus loss release held shortcuts. Mouse and keyboard holds combine.

| Key | Panel control |
| --- | --- |
| M | MENU |
| F | FUNCTION |
| S | M_SCOPE |
| Q | QUICK |
| Esc | EXIT |
| Enter | MULTI_PUSH |
| R | RIT_DTX |
| C | CALL_DR |
| L | SPEECH_LOCK |
| T | AUTO_TUNE |
| N | SCAN |
| B | MPAD |
| X | XFC |

Other panel controls are available as on-screen buttons. Shortcuts are also
listed in the window's Keyboard map.

Radio, window size, clock speed, mute, volume and firmware path are saved on control
changes and exit. Settings live under `APPDATA/ohs-emulator` on Windows,
`~/Library/Application Support/ohs-emulator` on macOS, and
`$XDG_CONFIG_HOME/ohs-emulator` (or `~/.config/ohs-emulator`) on Linux.
Missing/old/corrupt settings start muted and use a normal window size; a file
from before the radio selector loads as the IC-705.

Device-independent policy tests are in the library target. `cargo test --offline
-p emulator --lib --target x86_64-unknown-linux-gnu` never opens an output device.
For the real-engine lifetime check, set `ICOM705_FLASH`, then run the library
test `twenty_stop_start_reset_cycles_release_sessions` with `--ignored
--nocapture --test-threads=1`. It performs 20 Stop/Start/Reset cycles and
allows at most 32 MiB of RSS growth after allocator warmup.

## Command line

The window needs no arguments. Two exist for machines nobody is sitting at:

- `--start` starts the saved radio and firmware at once.
- `--lcd-snapshot FILE.png [--after GUEST_SECONDS]` starts the radio, writes
  its LCD as a PNG after that much guest time (45 s by default), then closes.
  The exit status is 1 if the radio stopped before then. It needs no
  screen-capture permission, so it works over ssh on a Mac, and the PNG is
  what to attach to a bug report.

## Release packages

The Windows exe is a single file importing only system DLLs; it was checked
under Wine 10, booting the IC-705 to its main screen at about 2x real time. The Linux binary needs ALSA (`libasound.so.2`) and glibc
2.39 or newer, because it is built on Debian 13; building on an older base
would widen that. macOS needs building on a Mac.

Tested on 28 December 2026: the Linux tarball on a Debian 13 PC (Xvfb); the Windows
zip on a Windows 11 VM's interactive desktop with no GPU driver, where the
window fell back to Direct3D 12 (WARP) as intended; and a macOS build on an
Apple M4, built on the Mac from the same source (no macOS package is made
yet: there is no cross-build route and nothing is signed).
