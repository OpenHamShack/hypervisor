//! The picker's firmware page (the `picker` feature, input::fwpage has the
//! layout and gestures): per radio, the raw flash images on the USB stick
//! that fit it, each loaded with two taps, and Undo, which puts back the
//! flash the radio had before (a convention agreed 24 Nov 2026).
//!
//! The work is core 3's, as the card and the stick are: this core posts a
//! job (bcm2710_net::radios FLASH_JOB), shows "Working" until core 3 says
//! how it went, and redraws from what core 3 publishes - the stick's
//! catalogue (stick.rs) and each radio's saved flashes (radios.rs). A
//! radio's update files (.dat) need nothing here: the radio's SD card is
//! made from the stick when the radio starts.

use crate::host::fb::Frame;
use crate::host::uart;
use crate::panel2d::{EDGE, INK, KEY, KEY_DOWN, fill, text, text_in};
use bcm2710_net::{radios, stick, stickinstall as si};
use core::fmt::Write;
use core::sync::atomic::Ordering;
use input::flat::Rect;
use input::fwpage::{Choice, Confirm, Layout, ROWS, Tap, Taps, Target, scroll};
use input::share::PointerWord;
use input::tiles::RADIOS;

const BG: u32 = 0x0000_0000;
const DIM: u32 = 0x0080_8890;
const GREY_KEY: u32 = 0x0018_1a1c;
const GREY_EDGE: u32 = 0x0030_3438;
const GREY_INK: u32 = 0x0058_5c60;
const WARN: u32 = 0x00e0_a040;
const GOOD: u32 = 0x0070_d080;

pub struct Page {
    l: Layout,
    radio: usize,
    first: usize,
    taps: Taps,
    confirm: Confirm,
    /// Jobs core 3 had finished when the last was posted; while it has
    /// not finished another, the page says "Working".
    jobs: u32,
    busy: bool,
    install: bool,
    revision: u32,
    message: Option<([u8; 96], usize, bool)>,
    shown: Option<u64>,
    /// Back was tapped: the radios page again.
    pub done: bool,
}

/// What is drawn depends on these; a change redraws the page.
fn signature(p: &Page, cat: &stick::Catalogue, fl: &radios::FlashSlots, now_ms: u64) -> u64 {
    let mut h = hv_core::crc32::update(0, &[p.radio as u8, p.first as u8, p.busy as u8, p.message.map_or(0, |m| m.1 as u8)]) as u64;
    let held = match p.taps.held() {
        None => 0,
        Some(Target::Tab(i)) => 1 + i as u64,
        Some(Target::Back) => 10,
        Some(Target::Row(i)) => 20 + i as u64,
        Some(Target::Up) => 30,
        Some(Target::Down) => 31,
        Some(Target::Undo) => 32,
        Some(Target::Install) => 33,
    };
    let armed = match p.confirm.armed(now_ms) {
        None => 0,
        Some(Choice::Undo) => 1,
        Some(Choice::Load(i)) => 2 + i as u64,
    };
    h ^= held << 32 ^ armed << 40 ^ (stick::STATE.load(Ordering::Acquire) as u64) << 56 ^ (cat.n as u64) << 48;
    let i = p.radio;
    h ^= fl.cur[i].map_or(0, |f| f.crc as u64) ^ fl.prev[i].map_or(0, |f| (f.crc as u64) << 7) ^ fl.listed as u64;
    h ^ (p.install as u64) << 55 ^ (si::PHASE.load(Ordering::Acquire) as u64) << 24 ^ (si::PERCENT.load(Ordering::Acquire) as u64) << 16 ^ p.revision as u64
}

impl Page {
    pub fn new(display: (u32, u32), s: &PointerWord) -> Page {
        radios::FLASH_INFO_WANTED.store(true, Ordering::Release);
        let mut out = [0u8; 96];
        let (jobs, _) = radios::job_result(&mut out);
        si::RESCAN.store(true, Ordering::Release);
        Page { l: Layout::new(display), radio: 0, first: 0, taps: Taps::new(s), confirm: Confirm::default(), jobs, busy: false, install: false, revision: 0, message: None, shown: None, done: false }
    }

    /// One frame: taps in, the page drawn if anything changed.
    pub fn step(&mut self, f: &Frame, s: &PointerWord, now_ms: u64, live: bool) {
        let cat = stick::catalogue();
        let (revision, offers) = si::offers();
        if revision != self.revision {
            self.revision = revision;
            self.confirm.disarm();
            self.shown = None;
        }
        let fl = radios::flash_slots();
        let model = stick::model(RADIOS[self.radio].name);
        // The images that fit this radio, by their catalogue index.
        let mut images = [0usize; stick::ITEMS];
        let mut n = 0;
        if let Some(m) = model {
            for (k, it) in cat.items().iter().enumerate() {
                if cat.images(m).any(|x| x == it) {
                    images[n] = k;
                    n += 1;
                }
            }
        }
        let images = &images[..n];
        if self.busy {
            let mut out = [0u8; 96];
            let (jobs, len) = radios::job_result(&mut out);
            if jobs != self.jobs {
                self.jobs = jobs;
                self.busy = false;
                let ok = !out.starts_with(b"Not");
                self.message = Some((out, len, ok));
            }
        }
        if si::PHASE.load(Ordering::Acquire) == si::RESTARTING { self.busy = true; }
        let has_cur = fl.cur[self.radio].is_some();
        let first = self.first;
        let busy = self.busy;
        let install = self.install;
        let scanning = si::PHASE.load(Ordering::Acquire) == si::SCANNING;
        let tap = if live {
            self.taps.step(&self.l, s, |t| match t {
                Target::Tab(i) => RADIOS[i].ported && !busy,
                Target::Back => !busy,
                Target::Row(r) => !busy && if install { !scanning && offers[r].decision.allowed() } else { first + r < images.len() },
                Target::Up => !install && !busy && first > 0,
                Target::Down => !install && !busy && first + ROWS < images.len(),
                Target::Undo => !install && !busy && has_cur,
                Target::Install => !busy,
            })
        } else {
            self.taps.step(&self.l, &PointerWord { down: false, ..*s }, |_| false)
        };
        if let Tap::Tapped(t) = tap {
            if !matches!(t, Target::Row(_) | Target::Undo) {
                self.confirm.disarm();
                self.message = None;
            }
            match t {
                Target::Tab(i) => {
                    self.install = false;
                    self.radio = i;
                    self.first = 0;
                }
                Target::Back => self.done = true,
                Target::Up | Target::Down => self.first = scroll(self.first, images.len(), t == Target::Down),
                Target::Row(r) => {
                    if self.install {
                        self.message = None;
                        if self.confirm.tap(Choice::Load(r), now_ms) {
                            let mut out = [0u8; 96];
                            self.jobs = radios::job_result(&mut out).0;
                            self.busy = true;
                            si::JOB.store((self.revision as u64) << 8 | (r as u64 + 1), Ordering::Release);
                        }
                        self.shown = None;
                    } else {
                        let k = images[self.first + r];
                        self.message = None;
                        if self.confirm.tap(Choice::Load(k), now_ms) {
                            println!("picker: loading {} into the {}", cat.items[k].path(), RADIOS[self.radio].label);
                            self.post(radios::load_job(self.radio, k));
                        }
                    }
                }
                Target::Undo => {
                    self.message = None;
                    if self.confirm.tap(Choice::Undo, now_ms) {
                        println!("picker: undo for the {}", RADIOS[self.radio].label);
                        self.post(radios::undo_job(self.radio));
                    }
                }
                Target::Install => {
                    self.install = !self.install;
                    self.first = 0;
                    self.shown = None;
                    if self.install { si::RESCAN.store(true, Ordering::Release); }
                }
            }
        }
        let sig = signature(self, &cat, &fl, now_ms);
        if self.shown != Some(sig) {
            self.shown = Some(sig);
            self.draw(f, &cat, &fl, images, now_ms);
        }
    }

    fn post(&mut self, job: u32) {
        let mut out = [0u8; 96];
        self.jobs = radios::job_result(&mut out).0;
        self.busy = true;
        radios::FLASH_JOB.store(job, Ordering::Release);
    }

    fn draw_install(&self, f: &Frame, now_ms: u64, k: u32) {
        let px = |c| crate::panel2d::pixel(f, c);
        left(f, self.l.status[0], b"Install from USB (ICOMHV folder)", k, px(INK));
        left(f, self.l.status[1], b"Tap an image twice. Settings are kept.", k, px(DIM));
        let (_, offers) = si::offers();
        let held = self.taps.held();
        let armed = self.confirm.armed(now_ms);
        let phase = si::PHASE.load(Ordering::Acquire);
        for (i, o) in offers.iter().enumerate() {
            let mut line = Line::new();
            let confirming = armed == Some(Choice::Load(i));
            if confirming {
                line.put(format_args!("Install {}? Tap again", si::TARGETS[i].name()));
            } else if o.present {
                line.put(format_args!("{} {} B: {}", si::TARGETS[i].name(), o.size, o.decision.text()));
            } else {
                line.put(format_args!("{}: not on stick", si::TARGETS[i].name()));
            }
            button(f, self.l.rows[i], line.as_bytes(), !self.busy && phase != si::SCANNING && o.decision.allowed(), held == Some(Target::Row(i)), confirming.then_some(WARN), k);
        }
        button(f, self.l.note, b"Firmware", !self.busy, held == Some(Target::Install), None, k);
        let mut line = Line::new();
        let colour = if self.busy || phase == si::SCANNING {
            match phase {
                si::SCANNING => line.put(format_args!("Checking USB images and card...")),
                si::READING => line.put(format_args!("Reading USB: {}%", si::PERCENT.load(Ordering::Acquire))),
                si::WRITING => line.put(format_args!("Writing and checking the card...")),
                si::RESTARTING => line.put(format_args!("Picker installed. Restarting on trial...")),
                _ => line.put(format_args!("Starting install...")),
            }
            INK
        } else if let Some((b, n, ok)) = self.message {
            line.b[..n].copy_from_slice(&b[..n]); line.n = n;
            if ok { GOOD } else { WARN }
        } else if let Some(Choice::Load(i)) = armed {
            line.put(format_args!("Tap again within 4 s{}", if i == 0 { "; picker restarts" } else { " to install" }));
            WARN
        } else {
            line.put(format_args!("{}", match stick::STATE.load(Ordering::Acquire) {
                stick::NONE => "Plug in a USB stick",
                stick::FAILED => "USB stick could not be read",
                stick::READING => "Reading USB stick...",
                _ => "New or different images can be installed",
            }));
            DIM
        };
        text_in(f, line.as_bytes(), self.l.footer, k, px(colour));
    }

    fn draw(&self, f: &Frame, cat: &stick::Catalogue, fl: &radios::FlashSlots, images: &[usize], now_ms: u64) {
        let px = |c: u32| crate::panel2d::pixel(f, c);
        let k = (f.height as u32 / 480).max(1);
        fill(f, 0, 0, f.width as u32, f.height as u32, px(BG));
        let held = self.taps.held();
        let armed = self.confirm.armed(now_ms);
        for (i, r) in self.l.tabs.iter().enumerate() {
            let on = !self.install && i == self.radio;
            button(f, *r, RADIOS[i].label.as_bytes(), RADIOS[i].ported, on || held == Some(Target::Tab(i)), None, k);
        }
        button(f, self.l.back, b"Back", !self.busy, held == Some(Target::Back), None, k);

        if self.install {
            self.draw_install(f, now_ms, k);
            return;
        }

        let radio = RADIOS[self.radio];
        let mut line = Line::new();
        match (fl.listed, fl.cur[self.radio]) {
            (false, _) => line.put(format_args!("Reading the card...")),
            (true, Some(c)) => line.put(format_args!("Starts on: {}", c.source())),
            (true, None) => line.put(format_args!("Starts on: its image's own flash")),
        }
        left(f, self.l.status[0], line.as_bytes(), k, px(INK));
        let mut line = Line::new();
        match (fl.cur[self.radio], fl.prev[self.radio]) {
            (_, Some(p)) => line.put(format_args!("Undo puts back: {}", p.source())),
            (Some(_), None) => line.put(format_args!("Undo puts back: its image's own flash")),
            (None, None) => line.put(format_args!("Nothing to undo")),
        }
        left(f, self.l.status[1], line.as_bytes(), k, px(DIM));

        let state = stick::STATE.load(Ordering::Acquire);
        if images.is_empty() {
            let r = Rect { y: self.l.rows[0].y + 8 * k, h: self.l.rows[ROWS - 1].y + self.l.rows[ROWS - 1].h - self.l.rows[0].y, ..self.l.rows[0] };
            let mut line = Line::new();
            match state {
                stick::NONE => line.put(format_args!("No USB stick. Plug one in to load firmware from it.")),
                stick::READING => line.put(format_args!("Reading the USB stick...")),
                stick::FAILED => line.put(format_args!("The USB stick could not be read.")),
                _ => line.put(format_args!(
                    "No flash images (.bin of {} MB) for the {} on the USB stick.",
                    stick::model(radio.name).map_or(0, |m| m.flash >> 20),
                    radio.label
                )),
            }
            text_in(f, line.as_bytes(), r, k, px(DIM));
        }
        for (r, rect) in self.l.rows.iter().enumerate() {
            let Some(&idx) = images.get(self.first + r) else { continue };
            let it = &cat.items[idx];
            let is_armed = armed == Some(Choice::Load(idx));
            let mut label = Line::new();
            if is_armed {
                label.put(format_args!("Tap again to load {}", it.name()));
            } else {
                label.put(format_args!("{}  ({} MB)", it.name(), it.size >> 20));
            }
            button(f, *rect, label.as_bytes(), !self.busy, held == Some(Target::Row(r)), is_armed.then_some(WARN), k);
        }
        if images.len() > ROWS {
            button(f, self.l.up, b"^", self.first > 0, held == Some(Target::Up), None, k);
            button(f, self.l.down, b"v", self.first + ROWS < images.len(), held == Some(Target::Down), None, k);
        }
        let undo_armed = armed == Some(Choice::Undo);
        button(
            f,
            self.l.undo,
            if undo_armed { b"Tap again" } else { b"Undo firmware" },
            fl.cur[self.radio].is_some() && !self.busy,
            held == Some(Target::Undo),
            undo_armed.then_some(WARN),
            k,
        );
        button(f, self.l.note, b"Install images", !self.busy, held == Some(Target::Install), None, k);

        let mut foot = Line::new();
        let mut colour = DIM;
        if self.busy {
            foot.put(format_args!("Working... (up to half a minute)"));
            colour = INK;
        } else if let Some((m, n, ok)) = &self.message {
            foot.b[..*n].copy_from_slice(&m[..*n]);
            foot.n = *n;
            colour = if *ok { GOOD } else { WARN };
        } else if armed.is_some() {
            foot.put(format_args!("Tap it again within 4 seconds to go ahead"));
            colour = WARN;
        } else if state == stick::READY {
            let updates = stick::model(radio.name).map_or(0, |m| cat.updates(m).count());
            foot.put(format_args!("{updates} .dat updates: radio's SD Card menu"));
        }
        let r = self.l.footer;
        let w = (foot.n as u32 * 16 * k).min(r.w);
        text_in(f, foot.as_bytes(), Rect { x: (r.w - w) / 2, w, ..r }, k, px(colour));
    }
}

/// A key: edge, face, label centred; greyed when it cannot be pressed.
fn button(f: &Frame, r: Rect, label: &[u8], enabled: bool, down: bool, edge: Option<u32>, k: u32) {
    let px = |c: u32| crate::panel2d::pixel(f, c);
    let e = 3 * k;
    let (ed, face, ink) = match (enabled, down) {
        (false, _) => (GREY_EDGE, GREY_KEY, GREY_INK),
        (true, true) => (INK, KEY_DOWN, INK),
        (true, false) => (EDGE, KEY, INK),
    };
    fill(f, r.x, r.y, r.w, r.h, px(edge.unwrap_or(ed)));
    fill(f, r.x + e, r.y + e, r.w - 2 * e, r.h - 2 * e, px(face));
    let gh = 32 * k;
    let max = ((r.w - 4 * e) / (16 * k)) as usize;
    let s = &label[..label.len().min(max)];
    text(f, s, r.x + r.w / 2, r.y + r.h.saturating_sub(gh) / 2, k, px(ink));
}

/// One line from the left of `r`, cut to fit.
fn left(f: &Frame, r: Rect, s: &[u8], k: u32, c: u32) {
    let max = (r.w / (16 * k)) as usize;
    let s = &s[..s.len().min(max)];
    text(f, s, r.x + s.len() as u32 * 8 * k, r.y, k, c);
}

struct Line {
    b: [u8; 96],
    n: usize,
}

impl Line {
    fn new() -> Line {
        Line { b: [0; 96], n: 0 }
    }
    fn put(&mut self, args: core::fmt::Arguments) {
        let _ = self.write_fmt(args);
    }
    fn as_bytes(&self) -> &[u8] {
        &self.b[..self.n]
    }
}

impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let k = s.len().min(self.b.len() - self.n);
        self.b[self.n..self.n + k].copy_from_slice(&s.as_bytes()[..k]);
        self.n += k;
        Ok(())
    }
}
