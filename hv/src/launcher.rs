//! What board 1's card boots into: the radio picker, or, RAM-booted with
//! records appended, the installer that writes the card (`launcher`).
//!
//! **Which.** zboot leaves `HANDOFF_COOKIE | slot` at 0x70000 for a kernel
//! it started from the card and 0 for one it took from serial or the
//! mailbox. Started from the card it is always the picker, whatever RAM
//! holds past its code; only a RAM boot looks for installer records,
//! because after a reset RAM still holds whatever was sent last, and a
//! picker that acted on a stale installer image would write the card on
//! every power-on.
//!
//! **The picker.** A page on HDMI, drawn into the framebuffer zboot left
//! (no renderer: it must be up within a second of zboot), listing the
//! radios in the store and the host OS, whose kernel it can chain from the
//! other slot. A choice comes from the network (fpctl lines on tcp 7302,
//! a pointer on tcp 7303: core 3 runs the same network as a radio), from
//! a USB pointer the day board 1 has a hub (its driver publishes the same
//! pointer word), or from the countdown (crates/cardstore picker.rs).
//! Starting a radio: its image from the card into RAM, its saved EEPROM
//! and where to save it appended as records, zboot's mailbox written,
//! and a watchdog reset; zboot then boots it as it boots any network
//! send, so a radio from the card starts exactly as a RAM-booted test.
//!
//! **Trial.** Installed, the picker is zboot's trial slot (cardstore
//! ops.rs): it confirms once its page is up and its loop is running, and
//! always before it starts anything, since an unconfirmed trial is rolled
//! back to the host OS by the next reset.
//!
//! **The installer** (tools/card.sh): `OPER` says what to do, `LNCH`
//! carries the picker to install, `RDIO` a radio. It prints `card: done`
//! or `card: FAILED <why>` and resets, so the next thing to run is
//! whatever the card now says.

use crate::card::Sd;
use crate::terminus;
use bcm2710::{fb, sdhost, uart, watchdog};
use bcm2710_net::links::{ADDRESS, FP};
use cardstore::bootstate::{self, HANDOFF, HANDOFF_COOKIE};
use cardstore::command;
use cardstore::handoff::{self, MAILBOX, Mailbox, PICK_NOTE, Pick, STAGING, put_record};
use cardstore::ops::{self, Card};
use cardstore::picker::{self, Line, Outcome, Picker, Target};
use cardstore::store::{self, Directory, LABEL, NAME, Text};
use core::sync::atomic::Ordering;
use hv_core::{arch, crc32};

use cardstore::image::{self, LOAD, BSS as PAYLOAD_END};
/// The picker confirms its trial this long after its page is up.
const CONFIRM_MS: u64 = 3000;
/// The most RAM a staged radio may take: its image, plus the records the
/// picker adds. Above STAGING, so nothing of the picker's is near it.
const STAGE_MAX: usize = 48 << 20;
/// Scratch for a saved EEPROM while it is checked.
const SCRATCH: usize = STAGING + STAGE_MAX;
/// The page is drawn here, then the rows that differ are copied into the
/// framebuffer: drawing in the framebuffer itself cleared it to the
/// background on every redraw, and the TV showed the page flash once a
/// second with the countdown. 16 MB holds a 4096-pixel-stride frame of
/// up to 1024 lines; anything larger is not drawn.
const BACK: usize = SCRATCH + (1 << 20);
const BACK_MAX: usize = 16 << 20;

pub fn main(freq: u64) -> ! {
    let handoff = unsafe { (HANDOFF as *const u64).read_volatile() };
    let from_card = (handoff & !0xff == HANDOFF_COOKIE).then_some((handoff & 1) as u8);
    let note = take_note();
    // The run-tag line every image prints (tools/board_guard.py), so the
    // last one in serial.log names what is up even between radios.
    println!("icom-hv: image {}", if from_card.is_some() { "card-picker" } else { "card-installer" });
    println!("launcher: started {}; note {note:?}",
             from_card.map_or("from RAM (serial or mailbox)", |s| if s == 0 { "from the card, slot A" } else { "from the card, slot B" }));
    if from_card.is_none() {
        if let Some(job) = Job::find() {
            install(&job);
        }
    }
    run_picker(freq, from_card, note)
}

/// The note a radio left (card.rs `leave`), read once and cleared, so a
/// reset that follows for any other reason is a plain power-on again.
fn take_note() -> Option<Pick> {
    let p = PICK_NOTE as *mut [u8; 16];
    let b = unsafe { p.read_volatile() };
    unsafe { p.write_volatile([0; 16]) };
    arch::dc_civac_range(PICK_NOTE as u64, 16);
    Pick::decode(&b)
}

// ---- the installer ----

struct Radio {
    name: &'static str,
    label: &'static str,
    eeprom_len: u32,
    forget_eeprom: bool,
    image: &'static [u8],
}

struct Job {
    oper: &'static str,
    launcher: Option<&'static [u8]>,
    radios: [Option<Radio>; store::RADIOS],
}

impl Job {
    /// The installer records after the code, if there are any: a chain of
    /// pack_image.py records with an `OPER`. A record that fails its CRC
    /// stops everything; the card is not touched.
    fn find() -> Option<Job> {
        let mut job = Job { oper: "", launcher: None, radios: [const { None }; store::RADIOS] };
        // A bare card picker has no packed job. Only an explicit v2
        // installer descriptor can authorize reading installer records.
        let header = unsafe { (LOAD as *const [u8; 32]).read_volatile() };
        let layout = image::Layout::decode(&header).ok()?;
        if layout.kind != image::INSTALL { return None; }
        let bytes = unsafe { core::slice::from_raw_parts(LOAD as *const u8, layout.len) };
        if let Err(why) = image::validate(bytes, image::INSTALL) {
            println!("card: FAILED {why}");
            return None;
        }
        let mut at = LOAD + layout.payload;
        let end = LOAD + layout.len;
        let mut n = 0;
        while at + 16 <= end {
            let h = unsafe { core::slice::from_raw_parts(at as *const u32, 4) };
            let (len, crc, tag) = (h[1] as usize, h[2], h[3].to_le_bytes());
            if h[0] != u32::from_le_bytes(*b"IHVX") || at + 16 + len > end {
                break;
            }
            let bytes = unsafe { core::slice::from_raw_parts((at + 16) as *const u8, len) };
            if crc32::update(0, bytes) != crc {
                println!("card: FAILED an installer record is corrupt (tag {:?})", core::str::from_utf8(&tag));
                return None;
            }
            match &tag {
                b"OPER" => job.oper = core::str::from_utf8(bytes).unwrap_or(""),
                b"LNCH" => job.launcher = Some(bytes),
                b"RDIO" if len > 64 && n < job.radios.len() => {
                    let text = |b: &'static [u8]| {
                        let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
                        core::str::from_utf8(&b[..end]).unwrap_or("")
                    };
                    let word = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
                    job.radios[n] = Some(Radio {
                        name: text(&bytes[..NAME]),
                        label: text(&bytes[NAME..NAME + LABEL]),
                        eeprom_len: word(48),
                        forget_eeprom: word(52) & 1 != 0,
                        image: &bytes[64..],
                    });
                    n += 1;
                }
                b"STOP" => break,
                _ => {}
            }
            at += 16 + len.next_multiple_of(16);
        }
        (!job.oper.is_empty()).then_some(job)
    }
}

fn install(job: &Job) -> ! {
    println!("card: installer: {}", job.oper);
    let r = run_job(job);
    // So that RAM holding this image cannot be taken for a job again.
    let at = LOAD + crate::image_layout().payload;
    unsafe { (at as *mut [u8; 16]).write_volatile([0; 16]) };
    arch::dc_civac_range(at as u64, 16);
    match r {
        Ok(()) => println!("card: done"),
        Err(e) => println!("card: FAILED {e}"),
    }
    uart::flush();
    let freq = arch::cntfrq_el0();
    let until = arch::cntpct_el0() + freq;
    while arch::cntpct_el0() < until {
        core::hint::spin_loop();
    }
    watchdog::reset()
}

fn run_job(job: &Job) -> Result<(), &'static str> {
    let mut sd = Sd(sdhost::open()?);
    println!("card: {} sectors at {} MHz", sd.0.sectors, if sd.0.fast { 50 } else { 25 });
    let mut c = ops::locate(&mut sd)?;
    status(&mut sd, &c, "before");
    let mut words = job.oper.split_ascii_whitespace();
    match words.next().unwrap_or("") {
        "install" => {
            let code = job.launcher.ok_or("no picker in the installer image")?;
            let slot = ops::install_launcher(&mut sd, &mut c, code)?;
            println!("card: picker ({} bytes, CRC {:08x}) in slot {}, queued as zboot's trial",
                     code.len(), crc32::update(0, code), slot_name(slot));
            add_radios(&mut sd, &mut c, job)?;
        }
        "add" => add_radios(&mut sd, &mut c, job)?,
        "remove" => {
            for name in words {
                let i = ops::remove_radio(&mut sd, &mut c, name)?;
                println!("card: removed {name} (index {i})");
            }
        }
        "revert" => {
            let slot = ops::revert(&mut sd, &mut c)?;
            println!("card: reverted: zboot starts slot {} (the host OS) from now on", slot_name(slot));
        }
        "status" => {}
        _ => return Err("unknown operation (install, add, remove, revert, status)"),
    }
    status(&mut sd, &c, "after");
    Ok(())
}

fn add_radios(sd: &mut Sd, c: &mut Card, job: &Job) -> Result<(), &'static str> {
    for r in job.radios.iter().flatten() {
        let i = ops::add_radio(sd, c, r.name, r.label, r.eeprom_len, r.image, r.forget_eeprom)?;
        println!("card: radio {} ({}) at index {i}: {} bytes, CRC {:08x}{}", r.name, r.label, r.image.len(),
                 crc32::update(0, r.image), if r.forget_eeprom { "; its saved EEPROM forgotten" } else { "" });
    }
    Ok(())
}

fn slot_name(s: u8) -> char {
    if s == 0 { 'A' } else { 'B' }
}

/// What is on the card, for the log (and tools/card.sh status).
fn status(sd: &mut Sd, c: &Card, when: &str) {
    let s = c.state;
    println!("card: {when}: zboot active {} trial {:?} attempts {} sequence {} floor {}{}; store in slot {}",
             slot_name(s.active), s.trying.map(slot_name), s.attempts, s.sequence, s.floor,
             if s.rolled_back { " (rolled back)" } else { "" }, slot_name(c.ours));
    match ops::other_system(sd, c) {
        Some(h) => println!("card: {when}: slot {}: system version {} kernel {} bytes CRC {:08x}",
                            slot_name(c.other()), h.version, h.kernel_len, h.kernel_crc),
        None => println!("card: {when}: slot {}: no system", slot_name(c.other())),
    }
    let mut ours = [0u8; 512];
    if sd.0.read(c.slot(c.ours), &mut ours).is_ok() {
        match bootstate::Header::decode(&ours) {
            Some(h) => println!("card: {when}: slot {} (ours): kernel {} bytes CRC {:08x}, version {}", slot_name(c.ours), h.kernel_len, h.kernel_crc, h.version),
            None => println!("card: {when}: slot {}: no valid header", slot_name(c.ours)),
        }
    }
    let Some((_, dir)) = c.directory else {
        println!("card: {when}: no store");
        return;
    };
    let mut buf = [0u8; store::SAVE_MAX];
    for (i, e) in dir.entries.iter().enumerate().filter(|(_, e)| e.present()) {
        let save = match ops::saved_eeprom(sd, c, i, &mut buf) {
            Ok((to, Some(_))) => to.sequence,
            _ => 0,
        };
        println!("card: {when}: radio {i} {} ({}) {} bytes CRC {:08x}, EEPROM {} bytes, saves {save}{}",
                 e.name.as_str(), e.label.as_str(), e.image_len, e.image_crc, e.eeprom_len,
                 if dir.default == i as u8 { ", default" } else { "" });
    }
}

// ---- the picker ----

struct Ui {
    /// The framebuffer zboot left, if the back buffer can hold it.
    frame: Option<fb::Frame>,
    lines: [Line; 3],
}

const BG: u32 = 0x10_14_18;
const ROW: u32 = 0x1d_24_2c;
const ROW_SELECTED: u32 = 0x24_4a_70;
const EDGE: u32 = 0x5a_a0_e0;
const TEXT: u32 = 0xee_ee_ee;
const DIM: u32 = 0x8a_93_9e;
const WARN: u32 = 0xe0_a0_40;

impl Ui {
    /// A rectangle in display pixels (1920 x 1080), scaled to the frame.
    fn fill(&self, x: u32, y: u32, w: u32, h: u32, rgb: u32) {
        let Some(f) = self.frame else { return };
        let (sx, sy) = (|v: u32| (v as usize * f.width) / 1920, |v: u32| (v as usize * f.height) / 1080);
        let px = colour(rgb, f.red_low);
        for py in sy(y)..sy(y + h).min(f.height) {
            let row = unsafe { core::slice::from_raw_parts_mut((BACK as *mut u32).add(py * f.stride), f.width) };
            for p in &mut row[sx(x)..sx(x + w).min(f.width)] {
                *p = px;
            }
        }
    }

    /// Text in Terminus 16x32 at `k` times its size, in display pixels.
    fn text(&self, x: u32, y: u32, k: u32, s: &str, rgb: u32) {
        let Some(f) = self.frame else { return };
        let px = colour(rgb, f.red_low);
        let (w, h) = (terminus::WIDTH as u32 * k, terminus::HEIGHT as u32 * k);
        for (i, c) in s.bytes().enumerate() {
            let gx = x + i as u32 * w;
            if gx + w > 1920 {
                break;
            }
            let (x0, x1) = ((gx as usize * f.width) / 1920, ((gx + w) as usize * f.width) / 1920);
            let (y0, y1) = ((y as usize * f.height) / 1080, (((y + h) as usize * f.height) / 1080).min(f.height));
            for py in y0..y1 {
                let gy = ((py - y0) * terminus::HEIGHT) / (y1 - y0).max(1);
                let bits = terminus::row(c, gy);
                let row = unsafe { core::slice::from_raw_parts_mut((BACK as *mut u32).add(py * f.stride), f.width) };
                for (qx, p) in row[x0..x1.min(f.width)].iter_mut().enumerate() {
                    let col = (qx * terminus::WIDTH) / (x1 - x0).max(1);
                    if bits & (0x8000 >> col) != 0 {
                        *p = px;
                    }
                }
            }
        }
    }

    /// The back buffer's changed rows into the framebuffer, each cleaned
    /// from the cache (the GPU scans it out from RAM).
    fn flush(&self) {
        let Some(f) = self.frame else { return };
        for y in 0..f.height {
            let back = unsafe { core::slice::from_raw_parts((BACK as *const u32).add(y * f.stride), f.width) };
            let front = unsafe { core::slice::from_raw_parts_mut((f.base as *mut u32).add(y * f.stride), f.width) };
            if back != &*front {
                front.copy_from_slice(back);
                arch::dc_civac_range(front.as_ptr() as u64, (f.width * 4) as u64);
            }
        }
    }
}

fn colour(rgb: u32, red_low: bool) -> u32 {
    let (r, g, b) = (rgb >> 16 & 255, rgb >> 8 & 255, rgb & 255);
    0xff00_0000 | if red_low { r | g << 8 | b << 16 } else { b | g << 8 | r << 16 }
}

fn draw(ui: &Ui, p: &Picker, now: u64, starting: Option<&str>) {
    ui.fill(0, 0, 1920, 1080, BG);
    ui.text(410, 90, 3, "icom-hv", TEXT);
    ui.text(410 + 7 * 48 + 32, 90 + 48, 1, "board 1", DIM);
    ui.text(410, 196, 1, if p.n == 0 { "No radios on the card yet" } else { "Choose a radio" }, DIM);
    for i in 0..p.n {
        let Some(it) = p.items[i] else { continue };
        let (x, y, w, h) = picker::row(i);
        if i == p.selected {
            ui.fill(x - 4, y - 4, w + 8, h + 8, EDGE);
        }
        ui.fill(x, y, w, h, if i == p.selected { ROW_SELECTED } else { ROW });
        ui.text(x + 40, y + (h - 64) / 2, 2, it.label.as_str(), TEXT);
        let name = it.name.as_str();
        ui.text(x + w - 40 - 16 * name.len() as u32, y + (h - 32) / 2, 1, name, DIM);
    }
    let footer = 960;
    match (starting, p.seconds_left(now)) {
        (Some(s), _) => ui.text(410, footer, 1, s, WARN),
        (None, Some(left)) => {
            let label = p.items[p.selected].map(|it| it.label).unwrap_or_default();
            let label = label.as_str();
            let mut l = Line::new();
            let _ = core::fmt::write(&mut l, format_args!("Starting {label} in {left} s"));
            ui.text(410, footer, 1, l.as_str(), TEXT);
        }
        (None, None) => ui.text(410, footer, 1, "Waiting for a choice", TEXT),
    }
    for (i, l) in ui.lines.iter().enumerate() {
        ui.text(410, footer + 40 + i as u32 * 34, 1, l.as_str(), DIM);
    }
    ui.flush();
}

fn ms(freq: u64) -> u64 {
    (arch::cntpct_el0() as u128 * 1000 / freq as u128) as u64
}

fn run_picker(freq: u64, from_card: Option<u8>, note: Option<Pick>) -> ! {
    let frame = fb::inherited().filter(|f| f.stride * f.height * 4 <= BACK_MAX);
    let mut ui = Ui { frame, lines: [Line::new(), Line::new(), Line::new()] };
    match ui.frame {
        Some(f) => println!("picker: HDMI {}x{} at {:#x}", f.width, f.height, f.base),
        None => println!("picker: no framebuffer from zboot; serial and network only"),
    }
    let mut sd = sdhost::open().map(Sd);
    let mut card = match sd.as_mut() {
        Ok(sd) => ops::locate(sd),
        Err(e) => Err(*e),
    };
    let (dir, host_os) = match (sd.as_mut(), card.as_ref()) {
        (Ok(sd), Ok(c)) => (c.directory.map_or(Directory::EMPTY, |(_, d)| d), ops::other_system(sd, c).is_some()),
        _ => (Directory::EMPTY, false),
    };
    let problem = card.as_ref().err().copied();
    if let Some(e) = problem {
        println!("picker: the card: {e}");
    }
    match bcm2710_net::start() {
        Ok(()) => println!("picker: network started on core 3 (fpctl tcp {}, pointer tcp {})",
                           bcm2710_net::links::FP_PORT, bcm2710_net::links::POINTER_PORT),
        Err(e) => println!("picker: network not started: {e:?}"),
    }
    let start = ms(freq);
    let (mut p, mut outcome) = Picker::new(&dir, host_os, note, start);
    let trial = match (from_card, card.as_ref()) {
        (Some(s), Ok(c)) if c.state.trying == Some(s) => Some(s),
        _ => None,
    };
    println!("picker: {} radios{}; default {:?}; {}", dir.entries.iter().filter(|e| e.present()).count(),
             if host_os { " and the host OS" } else { "" }, dir.start_by_default(),
             if trial.is_some() { "on trial, confirming once up" } else { "not on trial" });
    let mut confirmed = trial.is_none();

    let mut seen = 0u32;
    let mut pending = [0u8; 512];
    let mut plen = 0usize;
    let mut pointer = input::share::POINTER.get();
    let mut zrst = 0u32;
    let mut shown = (u64::MAX, usize::MAX, 0u32, false);
    loop {
        watchdog::arm(15);
        let now = ms(freq);
        while let Some(c) = uart::try_getc() {
            zrst = (zrst << 8) | c as u32;
            if zrst == u32::from_be_bytes(*b"ZRST") {
                println!("picker: ZRST");
                uart::flush();
                watchdog::reset();
            }
        }
        if !confirmed && now - start >= CONFIRM_MS {
            confirmed = confirm(&mut sd, &mut card, trial);
        }

        // fpctl lines: ours answered, the front panel's refused.
        let c = FP.change(&mut seen);
        if c.came || c.gone {
            plen = 0;
        }
        plen += FP.to_radio.pop(&mut pending[plen..]);
        while let Some(nl) = pending[..plen].iter().position(|&b| b == b'\n') {
            let text = core::str::from_utf8(&pending[..nl]).unwrap_or("").trim();
            let mut reply = Line::new();
            if command::ours(text) {
                match command::parse(text) {
                    Ok(cmd) => outcome = merge(outcome, p.command(cmd, &dir, host_os, &mut reply)),
                    Err(e) => {
                        let _ = core::fmt::write(&mut reply, format_args!("err {e}"));
                    }
                }
            } else if !text.is_empty() {
                let _ = core::fmt::write(&mut reply, format_args!("err the picker has no front panel: radio list, radio pick NAME"));
            }
            if reply.len > 0 && FP.from_radio.free() > reply.len {
                FP.from_radio.push(reply.as_str().as_bytes());
                FP.from_radio.push(b"\n");
            }
            pending.copy_within(nl + 1..plen, 0);
            plen -= nl + 1;
        }
        if plen == pending.len() {
            plen = 0;
        }

        // The pointer: a press picks the row under it, the wheel moves.
        let w = input::share::POINTER.get();
        if w.presses != pointer.presses && w.present {
            outcome = merge(outcome, p.click(w.x as u32, w.y as u32));
        }
        if w.wheel != pointer.wheel {
            p.wheel(w.wheel.wrapping_sub(pointer.wheel) as i8);
        }
        pointer = w;
        outcome = merge(outcome, p.tick(now));

        match outcome {
            Outcome::Nothing => {}
            Outcome::Launch(t) => {
                if !confirmed {
                    confirmed = confirm(&mut sd, &mut card, trial);
                }
                let label = match t {
                    Target::Radio(i) => dir.entries[i].label,
                    Target::HostOs => picker::host_os_item().label,
                };
                let mut l = Line::new();
                let _ = core::fmt::write(&mut l, format_args!("Starting {}...", label.as_str()));
                draw(&ui, &p, now, Some(l.as_str()));
                let why = match (sd.as_mut(), card.as_mut()) {
                    (Ok(sd), Ok(c)) => launch(sd, c, &dir, host_os, t),
                    _ => "the card is not readable",
                };
                println!("picker: not started: {why}");
                set_line(&mut ui.lines[2], format_args!("Not started: {why}"));
                outcome = Outcome::Nothing;
                shown.0 = u64::MAX;
            }
            Outcome::Revert => {
                if let (Ok(sd), Ok(c)) = (sd.as_mut(), card.as_mut()) {
                    match ops::revert(sd, c) {
                        Ok(s) => {
                            println!("picker: reverted: zboot starts slot {} (the host OS) from now on; resetting", slot_name(s));
                            uart::flush();
                            let until = arch::cntpct_el0() + freq / 2;
                            while arch::cntpct_el0() < until {
                                core::hint::spin_loop();
                            }
                            watchdog::reset();
                        }
                        Err(e) => println!("picker: revert failed: {e}"),
                    }
                }
                outcome = Outcome::Nothing;
            }
        }

        // Redraw when anything shown has changed.
        let address = ADDRESS.load(Ordering::Relaxed);
        let state = (p.seconds_left(now).unwrap_or(u64::MAX - 1), p.selected, address, confirmed);
        if state != shown {
            shown = state;
            let a = address.to_be_bytes();
            if address != 0 {
                set_line(&mut ui.lines[0], format_args!("Network {}.{}.{}.{}: tcp 7302 \"radio pick NAME\", or click a radio", a[0], a[1], a[2], a[3]));
            } else {
                set_line(&mut ui.lines[0], format_args!("Waiting for the network (USB Ethernet)"));
            }
            match (problem, trial) {
                (Some(e), _) => set_line(&mut ui.lines[1], format_args!("The card: {e}")),
                (None, Some(s)) => set_line(&mut ui.lines[1], format_args!("zboot slot {}: {}", slot_name(s),
                                                                          if confirmed { "trial confirmed" } else { "on trial" })),
                (None, None) => set_line(&mut ui.lines[1], format_args!("{}", match from_card {
                    Some(s) => if s == 0 { "zboot slot A" } else { "zboot slot B" },
                    None => "RAM boot: not the card's picker",
                })),
            }
            draw(&ui, &p, now, None);
        }
    }
}

fn set_line(l: &mut Line, args: core::fmt::Arguments) {
    l.clear();
    let _ = core::fmt::write(l, args);
}

/// The first thing asked for wins.
fn merge(a: Outcome, b: Outcome) -> Outcome {
    if a == Outcome::Nothing { b } else { a }
}

/// Confirm the trial; whether there is now nothing left to confirm.
fn confirm(sd: &mut Result<Sd, &'static str>, card: &mut Result<Card, &'static str>, trial: Option<u8>) -> bool {
    let (Ok(sd), Ok(c), Some(slot)) = (sd.as_mut(), card.as_mut(), trial) else { return true };
    match ops::confirm(sd, c, slot) {
        Ok(true) => {
            println!("picker: trial confirmed: zboot starts slot {} from now on", slot_name(slot));
            true
        }
        Ok(false) => true,
        Err(e) => {
            println!("picker: trial NOT confirmed: {e}");
            false
        }
    }
}

/// Start `t`: stage it, fill zboot's mailbox, reset. Returns only why not.
fn launch(sd: &mut Sd, c: &mut Card, dir: &Directory, host_os: bool, t: Target) -> &'static str {
    let stage = unsafe { core::slice::from_raw_parts_mut(STAGING as *mut u8, STAGE_MAX) };
    let (len, what) = match t {
        Target::HostOs => match ops::read_other_kernel(sd, c, stage) {
            Ok(n) => (n, Text::<NAME>::new("hostos").unwrap()),
            Err(e) => return e,
        },
        Target::Radio(i) => {
            // Not the default yet: the radio makes itself that once it has
            // run a while (hv/src/card.rs, "Becoming the default"), so one
            // that dies at start is not started again by the countdown.
            let mut n = match ops::read_image(sd, c, i, stage) {
                Ok(n) => n,
                Err(e) => return e,
            };
            // An image that ends its records with STOP has it taken off:
            // the picker's records go after the image's own.
            if n >= 32 && stage[n - 16..n - 12] == *b"IHVX" && stage[n - 4..n] == *b"STOP" {
                n -= 16;
            }
            while n % 16 != 0 {
                stage[n] = 0;
                n += 1;
            }
            let scratch = unsafe { core::slice::from_raw_parts_mut(SCRATCH as *mut u8, store::SAVE_MAX) };
            let (to, saved) = match ops::saved_eeprom(sd, c, i, scratch) {
                Ok(v) => v,
                Err(e) => return e,
            };
            let room = stage.len() - n;
            if room < 2 * store::SAVE_MAX {
                return "the image leaves no room for its records";
            }
            if let Some(k) = saved {
                n += put_record(&mut stage[n..], b"EEPR", &scratch[..k]);
            }
            n += put_record(&mut stage[n..], b"SAVE", &to.encode());
            let mut d = [0u8; 513];
            d[..512].copy_from_slice(&dir.encode());
            d[512] = host_os as u8;
            n += put_record(&mut stage[n..], b"DIRY", &d);
            n += put_record(&mut stage[n..], b"STOP", &[]);
            // zboot copies it to 0x80000, and the radio clears .bss from
            // 48 MiB on entry: it must end before that.
            if 0x8_0000 + n > PAYLOAD_END {
                return "the image with its records runs into the radio's .bss";
            }
            image::set_len(&mut stage[..n]);
            println!("picker: {}: image {} bytes, EEPROM {}", dir.entries[i].name.as_str(), dir.entries[i].image_len,
                     if saved.is_some() { "from its last save" } else { "from the image (no save yet)" });
            (n, dir.entries[i].name)
        }
    };
    let crc = crc32::update(0, &stage[..len]);
    let m = Mailbox { image: STAGING as u64, len: len as u32, crc };
    if let Err(e) = m.check() {
        return e;
    }
    // Image and record in RAM, not only in the cache, for the reset.
    arch::dc_civac_range(STAGING as u64, len as u64);
    unsafe { core::ptr::copy_nonoverlapping(m.encode().as_ptr(), MAILBOX as *mut u8, handoff::MAILBOX_LEN) };
    arch::dc_civac_range(MAILBOX as u64, handoff::MAILBOX_LEN as u64);
    arch::dsb_sy();
    println!("picker: starting {}: {len} bytes, CRC {crc:08x}, through zboot's mailbox", what.as_str());
    uart::flush();
    watchdog::reset()
}
