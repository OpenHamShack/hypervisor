# OHS Emulator

A single-window, bring-your-own-firmware emulator for the IC-705, IC-7300,
IC-9700 and IC-7610. It runs each radio's production Board in-process; it
needs neither a Pi nor a network connection.

Build on a PC with `cargo build --offline -p emulator --release --target
x86_64-unknown-linux-gnu` (use the native Windows/macOS target on those systems).
Linux builds need ALSA development libraries for CPAL. Firmware is never
distributed with this app.

## Running a radio from Icom's update

1. Download the radio's firmware update from Icom's website: the `.zip` as
   it comes (or the `.dat` inside it).
2. Pick the radio in the window, then drop the file on the window or type
   its path, and press Start.

The app reads the update's header, so it knows the radio and the version
before it does anything else. A file for another radio is refused in one
line ("this is IC-7300 firmware, but the IC-9700 is selected"); so is
anything that is not an Icom update for one of these four. The first start
of a release decodes it (crates/icomfw: SQ6EMM's autokey decoder and LZSS,
ported) into the flash images the emulator needs, and keeps them, one folder
per radio and release:

```
<settings folder>/firmware/<radio>/<version>[-<region>]-<md5 prefix>/
    flash.bin  [fpga-flash.bin]  [sub-program.bin  sub-flash.bin]  release.json
```

Later starts of the same file reuse that folder. Deleting it is safe; the
next start rebuilds it. The status line shows the release and whether this
build has been seen to boot it (`src/tested.rs`, generated from the
maintainer's sweep of every official release): "tested: boots", a short note, or
"untested release".

**The EEPROM.** Each radio keeps one settings EEPROM,
`<settings folder>/eeprom/<radio>.img`, shared by every release of that
radio, as the radio's own part survives a firmware update. The first start
creates it erased (all 0xFF, as a new part is); nothing of Icom's is put in
it. Each radio's firmware then fills it in itself, and the app saves it every
few seconds and on Stop. To start a radio again from new, delete that file.

What a new radio does, per model (verified on every release held):

| Radio | From a new (erased) EEPROM |
| --- | --- |
| IC-705 | Comes up by itself and writes its defaults. |
| IC-7300 | Comes up switched off; POWER held switches it on, it writes its defaults and shows the operate screen. |
| IC-9700 | The same; its splash is followed by the operate screen about 30 seconds after POWER. |
| IC-7610 | The same, straight to the operate screen. |

You do not have to press anything: **Switch the radio on at start**, on by
default, holds POWER once for a radio that is in standby after Start, as you
would, and leaves a radio that came up on alone (holding POWER would switch
it off). It reads standby from the radio's hardware (the main CPU's software
standby request), not from a dark screen, and stands aside if you or a
`--press` script touch POWER first. Turn it off to test a radio's own
power-on, or its POWER key: the radio then waits, dark, and the window says
to hold POWER, which is one of the on-screen buttons.

**Language and version.** A radio's menus start in the language of the
version it is (Japan, USA, Europe, ...), which a real radio learns from
diodes fitted at the factory, not from its update. A new radio here
matches the update it runs: an IC-705 or IC-9700 "J" update makes a
Japanese radio, an "E" (export) update an English one (a European radio,
on the 9700); the IC-7300's and IC-7610's updates are one file for
everyone, and a new one is English (a European radio, on the 7610). So
new radios start in English, except from a J update. A radio started before
30 December 2026 on a 7610, or on a 9700 E update, came up as a Japanese
radio and stays one, settings and all: switch its menus with the language item under SET > Display (on the
7610, Display Language), or delete its EEPROM file to start it again as
new.

An EEPROM of your own (for example one a previous build kept) can be used by
copying it over `eeprom/<radio>.img` while the app is stopped. A file of the
wrong size is refused, never cut or padded.

## Flat images (developers)

A flat flash image still works exactly as before, for firmware you have built
or modified yourself: pick it instead of an update file. It is used where it
is, and the files beside it are read, never written:

| Radio | Firmware path | Beside it |
| --- | --- | --- |
| IC-705 | 16 MiB flat main flash | `fpga-flash.bin` (up to 2 MiB) |
| IC-7300 | 8 MiB flat main flash (a raw 64 MiB chip dump needs normalising to the flat 8 MiB image first) | `eeprom.img`, 16 KiB |
| IC-9700 | 16 MiB flat main flash | `eeprom.img` (256 KiB, four raw halves), else `eebackup/seed/seed{0..3}.bin` |
| IC-7610 | 16 MiB flat Main flash | `sub-program.bin`, `sub-flash.bin`, `eeprom.img` (16 KiB); `addresses.cfg` optional, see below |

The radio is picked in the window, not guessed from a flat file (the 705 and
9700 flashes are the same size, and telling them apart would mean looking
for something of Icom's inside the image). On this route the 9700's settings
get the same "was on" power-on bit pc_run sets, in memory only, so it boots
operating rather than into standby.

All four radios play their speaker output on the paced Real time clock, and
hear a KiwiSDR, an rtl_tcp server or a recording (see "Hearing signals"
below).

## The IC-7610: two CPUs, one extra config file

The 7610 is the one radio in this app with two Cortex-A9s - Main (the flash
you pick) and SUB/display, which composites the panel - sharing a CS2
mailbox. The worker steps them cooperatively (`src/ic7610.rs`, ported from
`radios/ic7610/examples/paired/mod.rs`); `radio::Model::is_dual()` is how it
tells this radio apart from the other three's single-engine path, and
`radio::Loaded` never builds one.

From Icom's update the app builds all of these itself. For a flat Main
flash, beside it the window needs:

- `sub-program.bin` - SUB's application image. It has no SPI flash of its own
  in this harness, so its program is loaded straight into RAM.
- `sub-flash.bin` - SUB's flash-bus resources (graphics assets and the like),
  up to 16 MiB.
- `eeprom.img` - Main's physical EEPROM, 16 KiB.

The front panel needs no file of its own. The radio's Front CPU (an RX210
on the DISPLAY unit) runs its own program, which Main keeps in its flash, on
the emulator's model of that chip (`radios/ic7610/src/rx210.rs`,
`frontcpu.rs`). Keys, knobs and the dial reach it
as pin levels and ADC voltages per the service-manual schematic, and touch
through a model of its touch controller (`uc6528.rs`), so the program does
its own calibration and reports to Main as on the radio. A flash with no
Front CPU program in it is refused.
- `addresses.cfg` (optional) - a small text file, `key=0xHEX` lines, blank
  lines and `#` comments ignored:
  - `rf-version` (optional) - what the RF FPGA answers when Main asks its
    version at power-on, as three digits: `0x338` is 3.38. On the radio it
    is the record at the front of the FPGA's serial flash, written by the
    same update as Main, so each release expects its own; an imported
    update supplies it from its header. Without it the FPGA answers with
    erased digits and Main shows its wrong-FPGA-version dialog.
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

The 7610 uses more than one core when the PC has them (`src/lanes.rs`;
notes/pc-rtf.md, "Several cores"): with two or more, the display is
composited on a thread of its own, and with four or more the Front CPU
runs beside Main and SUB, on the same 100 us windows of guest time either
way, so the radio behaves identically on any number of cores. The number
comes from the cores the OS gives the app; `OHS_EMU_THREADS=N` overrides
it (1 puts everything on one thread). `OHS_EMU_PROFILE=1` prints where the
wall time went, by part, every ten guest seconds on stderr.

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

On the IC-9700, **hold** M.SCOPE (S, or the button) to open the full
SPECTRUM SCOPE, or send CI-V `27 10 01`. A short push shows the mini scope,
but only with Dualwatch off: Icom's manual says the mini scope "cannot be
used when the Dualwatch function is ON", and a new radio starts in Dualwatch
(both bands shown), so there a short push does nothing, as on the radio.
Hold the lower AF knob (SUB band, "OFF") to end Dualwatch, then push
M.SCOPE. How long a hold has to be depends on the clock, since the firmware
times it by its own work: under 0.8 s on Faithful, about 2 s on the default
Fastest (where a 1.0 s hold is still a push). Checked 30 Dec 2026 on E1.50,
each run from the same saved EEPROM (the app keeps the EEPROM between runs,
so a toggled Dualwatch carries over to the next run: an earlier check that
missed this saw the mini scope come and go). With an I/Q recording the mini
scope draws its signals; with no receiver it is empty, like the full scope.

On the IC-7610 a new radio's scope is switched off, and that is the
firmware's factory default, not the emulator's doing: its own All Reset
(SET > Others > Reset), which "returns all settings to their factory
defaults", leaves the same scope setting in the EEPROM as a blank radio's
first start, whether the scope was on before or not (1.45, 30 Dec 2026).
Push M.SCOPE (S, or the button) once, or send CI-V `27 10 01`, and it draws;
the radio keeps it on in its EEPROM, so it is on at the next start too.
Checked 29 Dec 2026 on 1.45 (`27 10` read 00, a 0.3 s push turned it on,
and it read 01 after a restart). The firmware only asks the RF FPGA for
sweeps while its scope is on, as the radio does, on every release (1.03,
1.30 and 1.45 checked).

The first time a new IC-9700 or IC-7610 comes up, the window says this
above the radio until M.SCOPE is pressed from the window.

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

## Connecting software (CI-V, LAN, serial port)

The emulated radio has the control interfaces the real one has, so wfview,
SDR-Control, RS-BA1, WSJT-X and anything else through hamlib, flrig and
loggers drive it as they would the radio. The app is only the cable: every
byte a program reads was sent by the radio's firmware. They are under
**Interfaces** in the window, per radio, and are kept in the settings file.

| Radio | CI-V over TCP | LAN (RS-BA1) | Serial port |
| --- | --- | --- | --- |
| IC-705 | 127.0.0.1:7300, the USB CI-V port | the firmware's own server | the USB CI-V port |
| IC-9700 | 127.0.0.1:7300, the USB CI-V port | the firmware's own server, UDP 50001-50003 | the USB CI-V port |
| IC-7610 | 127.0.0.1:7300, the [REMOTE] jack | the firmware's own server, UDP 50001-50003 | the USB CI-V port |
| IC-7300 | - | - | the USB CI-V port (the real radio has no network) |

Everything listens on 127.0.0.1, this computer only. "Listen on the network"
opens it to other machines; a CI-V port takes any command from whoever can
connect, so only tick it on a network you trust. TCP and the serial port can
be used at the same time: like two programs sharing a real radio's port,
each hears everything the radio sends, and each one's commands reach it
whole. The [REMOTE] jack is one wire, so a program there hears its own
command come back before the answer, as on a CT-17.

**CI-V over TCP** is the raw byte stream with no framing of its own, the same
as the Pi build's TCP 7300. hamlib: `rigctl -m 3085 -r 127.0.0.1:7300` (IC-705;
3081 IC-9700, 3078 IC-7610). In WSJT-X or flrig, pick the radio and give
`127.0.0.1:7300` as the serial port, or the network address; in wfview use
the serial port below instead.

**The serial port** is what the radio's USB cable is to a PC.

- Linux and macOS: the app makes a pseudo-terminal itself, with no driver or
  socat, and keeps a link to it in the settings folder that stays the same
  from run to run: `~/.config/ohs-emulator/ic7300-civ` (macOS:
  `~/Library/Application Support/ohs-emulator/ic7300-civ`), one per radio.
  Point the program at that path: `rigctl -m 3073 -r ~/.config/ohs-emulator/ic7300-civ`.
  The window shows the `/dev/pts/N` it leads to. Baud rate does not matter.
- Windows has no pseudo-terminals, so install [com0com](https://sourceforge.net/projects/com0com/)
  (a signed null-modem driver; not bundled), make a pair, say COM10 and
  COM11, type COM10 in the window and point the program at COM11.

The radio's own settings apply as on the real one: its CI-V address, baud
rate (which a virtual port ignores), "CI-V USB Port" Link/Unlink, "USB Echo
Back" and Transceive.

**LAN**: the IC-705's, IC-9700's and IC-7610's firmware run Icom's network server
themselves; the app opens the ports the firmware binds (50001 control, 50002
CI-V, 50003 audio unless changed in its menu) on this computer and passes
datagrams through. As on the real radio, nothing answers until you turn on
**Network Control** (SET > Network on the 9700, the Network menu on the
7610; it takes effect after switching off and on) and add a **Network User** with a password in the
radio's menu. The IC-705 also needs WLAN on, as Station, in its menu. Then
connect wfview, SDR-Control or RS-BA1 to this computer's address with that
user. If another program already has UDP 50001 (wfview's own server, a
second emulator), the window says so.

On the IC-7610 at the Fastest speed the app gives Main's 250 us service
tick the CPU work of a faster clock between ticks, as it does the 9700's.
Without that, Network Control's work at the slow clock left no time for the
firmware's idle-priority Ethernet link check, so the link never came up and
nothing answered. Other timers, the OS clock and audio keep their own time.
It starts only when the firmware switches its Ethernet receiver on, about
two seconds before the operate screen: boot counts its own delays in that
tick, and stretching them from power-on made the radio 6-10 s slower to
come up.

Checked end to end on Linux with hamlib 4.6 (a maintainer's script driving
the app with rigctl): on every radio, rigctl reads frequency and mode, sets a
frequency and reads it back over each CI-V interface the radio has, and the
LCD moves; the IC-9700's and IC-7610's servers answer an RS-BA1 "are you
there" once Network Control is on. The ignored `interfaces::firmware::*` tests do the
CI-V read in `cargo test`. The Windows COM path was run under Wine against
a pty, not yet with com0com on Windows.

A whole IC-7610 LAN session has been checked: with Network User1 added and
Network Control turned on through the radio's own menus, a client logs in, takes a receive-only grant, reads and sets frequency
and mode over CI-V on 50002 (the LCD follows), and takes receive audio on
50003 from an I/Q recording connected as the receiver; then wfview 2.03
connects the same way. Releases 1.03, 1.30 and 1.45 pass, with
`OHS_EMU_THREADS=1` and with the default. LAN audio comes at the guest's
pace, so at Fastest a client receives more than 48,000 samples a second
(about 62,000-80,000 with threads, 31,000 on one) and buffers or drops the
excess, as it would from a real radio whose clock ran fast. On 1.03 wfview
logs many FA replies: that release does not have command 29 (per-receiver
reads), which wfview uses and later releases answer. SDR-Control on the
7610, and the whole session on the IC-9700, have not been run here.

## Hearing signals

A PC has no antenna, so on its own the emulated radio hears nothing: the
window says **No receiver** over the lower part of its screen. Give it a
real receiver under **Receiver** in the window, press Connect, and what
that receiver hears goes into the radio's own receive path: you hear it on
the speaker in AM, FM, SSB and CW, and the S-meter, scope and waterfall
move, all drawn by the radio's firmware.

| Source | What it is | Reaches |
| --- | --- | --- |
| Public KiwiSDR | One of several hundred receivers around the world, shared over the internet. Pick one from the list | 0-30 MHz: the IC-705, IC-7300 and IC-7610 on HF |
| Network SDR (rtl_tcp) | A USB SDR dongle on your network, served by `rtl_tcp` (or anything that speaks it). Give its address and a gain, or automatic | the dongle's range, about 24-1766 MHz: 2 m and 70 cm for the IC-9700 |
| Recording | An I/Q recording: a stereo `.wav` (I left, Q right) or a SigMF pair. Type its path or drop it on the window; tick Loop to play it again and again | the frequency it was recorded at |

- **Tune the radio as usual.** The receiver follows the radio's dial, read
  over its own CI-V as a second program on the line would, so your CI-V
  programs see exactly what they would without it. It is retuned only when
  the dial leaves the band it covers, so tuning about costs nothing.
- **Out of reach is said plainly.** A KiwiSDR stops at 30 MHz, so on an
  IC-9700 the screen says "Out of this receiver's reach" and suggests
  rtl_tcp or a recording; a recording says which frequency to tune to.
- **The KiwiSDR list** shows the whole world, busiest last and full ones
  greyed. Give your Maidenhead locator (`IO85`) to have the nearest first,
  with distances; narrow it by continent, hide the full ones, Refresh, or
  choose "Enter address..." for one that is not listed. Please keep
  sessions short: each one takes one of that receiver's few channels.
- **Speed.** You hear the speaker only at the **Real time** clock, as
  always. A recording plays at whatever speed the radio runs, so at
  Fastest a minute of FT8 goes by in seconds. A live receiver cannot run
  ahead of the air: at Fastest the radio hears it in pieces, and when the
  radio falls behind it skips to now rather than lagging.
- **A PC too slow for Real time.** Live sound needs the radio to keep up
  with 1x. When the speaker has run dry more than twice in five seconds, or
  the clock has read under 0.95x, the window says "Too slow for live audio
  on this PC: the sound breaks up" under Mute; the radio carries on and
  the S-meter, scope and CI-V are unaffected. Checked on a Xeon PC (29 Dec
  2026) into a silent test sound card, 20 s of a 1 kHz carrier each: the
  7300 (1.00x) and 9700 (1.00x) played it with no gaps and no warning; the
  7610 ran at 0.52x, its sound was missing for 9.5 s of the 20 in 105 gaps,
  and the warning showed. The 705 (E1.40) held 1.00x and played it with no
  gap in one run and one 27 ms gap in another; it runs at 0.2-0.45x for its
  first few seconds of start-up (the DSP and FPGA load), so the warning can
  show then and clears once it is up.
- The choice is remembered, and a receiver connected when you closed the
  app is connected again when you open it.

With a KiwiSDR the scope and waterfall are drawn from the Kiwi's own
waterfall, 100 kHz wide, because the sound it sends is only 12 kHz wide.
A strong station near the Kiwi can reach the top of the scope at REF 0 dB,
as it would on the radio; lower the reference level (the scope menu, or
CI-V `27 19`) to see it whole. The Edinburgh Kiwi's 810 kHz (BBC Radio
Scotland) wants about -10 dB on the IC-7610.

Checked with each radio's own firmware (705 E1.41, 7300 1.43, 9700 E1.50,
7610 1.45, and the FT8 recording's scope on 7610 1.03 and 1.30): an FT8 recording from 20 m and the Edinburgh KiwiSDR on the
705, 7300 and 7610, a made-up 2 m FM recording on the 9700, with the
S-meter read over CI-V and the window photographed. The ignored `receiver::firmware::*` tests
check, per radio, that a carrier raises the S-meter and comes out of the
speaker as a tone. Not yet run against a real rtl_tcp server.

Those tests run at Fastest. With `HEARS_SPEED=faithful` they run on the
2 ns clock that Real time uses, and all four play the tone there too. The
705 used not to: its IF DSP model raised an S-meter report on its own
10 ms clock, and on the 2 ns clock that always landed just as the
firmware sent the start-up unmute, which the firmware then drops. The
model now offers a report only in answer to the firmware's idle poll
(radios/ic705/src/ifdsp.rs).

### What the S-meter means

Every radio reads the same S for the same signal, on the IARU scale: S9 is
-73 dBm and each S-unit 6 dB, so a carrier at -103 dBm reads S4, at -73
S9 and at -33 S9+40 on all four. That is only as good as the source's own
idea of how strong its samples are, so the Receiver panel says which of
these it is ("S-meter calibrated" or "S-meter approximate"):

| Source | Where the level comes from | Trust |
| --- | --- | --- |
| KiwiSDR | the Kiwi's own S-meter, sent with every frame | calibrated, as well as that Kiwi's owner set it |
| rtl_tcp, fixed gain | a typical figure for an R820T-class dongle: full scale -30 dBm at 0 dB, less the tuner gain | approximate, perhaps 10 dB either way |
| rtl_tcp, automatic gain or direct sampling | estimated from the band noise, as below | approximate |
| Recording with a level in its metadata | `full_scale_dbm` in a `meta.json` beside it, or `ohs:full_scale_dbm` in a SigMF file's `global`: the dBm of a full-scale complex sinusoid | calibrated by whoever recorded it |
| Any other recording | estimated: the noise floor of its first quarter second is put at the noise a fair rural antenna hears on that band (ITU-R P.372, less 6 dB, never below a 5 dB receiver's own noise) | approximate: a quiet HF band reads S2-S4, and signals sit at the right height above the noise, but the absolute level is a guess |

The scope and waterfall move with the meter, so a signal of a given dBm
draws at the same height whatever the source. A quiet band can still read
high from a KiwiSDR in a noisy town: that is the Kiwi's own reading (the
Edinburgh Kiwi gave S5 on an empty 17 m band and S9+42 on BBC Radio
Scotland's 810 kHz, 29 December 2026).

Each radio's firmware turns the level into S-units its own way, so the
emulator feeds each one through that firmware's own scale: the IC-705's
and IC-7300's adjustment points where the firmware keeps them, and on the
IC-9700 and IC-7610 points read off the firmware itself (E1.50 and 1.45).
The ignored `receiver::firmware::meter_*` tests prove it on the real
images: each radio reads 53-54, 120 and 201 over CI-V 15 02 for carriers at
-103, -73 and -33 dBm (`METER_LEVELS=-127,-121,...` reads any other ladder).

## Not a fault

The red outlined "TX" box on every radio's receive screen is Icom's own
TX-receiver badge, not a transmission or a bug.

## Command line

The window needs no arguments. A few exist for machines nobody is sitting at:

- `--start` starts the saved radio and firmware at once.
- `--lcd-snapshot FILE.png [--after GUEST_SECONDS]` starts the radio, writes
  its LCD as a PNG after that much guest time (45 s by default), then closes.
  The exit status is 1 if the radio stopped before then, or if its screen
  was never switched on in twice that time. It needs no screen-capture
  permission, so it works over ssh on a Mac, and the PNG is what to attach
  to a bug report.
- `--press KEY@SECONDS[+HOLD]` (repeatable) presses a panel key at that guest
  time and holds it for HOLD seconds (1 by default), timed on the guest
  clock by the worker. A new radio needs no press (see the EEPROM section);
  a script that presses POWER itself turns the app's own switching on off
  for that run, so the two never add up to the radio switched off again.
  Keys that transmit are refused by name, so a script can never key the
  radio.
- `--tap X,Y@SECONDS[+HOLD]` (repeatable) touches the LCD at that pixel (as
  the snapshots number them) at that guest time, for HOLD seconds (0.15 by
  default, the window's own click). It is how a script reaches a menu that
  only touch opens, such as the IC-7610's SET > Others > Reset.

The maintainer's release sweep uses these to boot every official release
and fill in the tested list.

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
