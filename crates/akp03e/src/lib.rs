//! The Ajazz AKP03E stream controller's output side: the commands that
//! wake it and set its brightness, the reports that put a picture on a
//! key, the key faces themselves (a label in Terminus, JPEG-encoded), and
//! the state that sends them one report at a time from a polled loop.
//! The input side (its reports decoded, and what each control does on a
//! radio) is `input::deck`.
//!
//! The protocol is a measured one (the companion stream-deck app's
//! controller.js, from its AKP03E) and the sibling kernel's driver, which
//! follows the same measured protocol:
//!
//! - Every command is a report of the device's output length that starts
//!   `CRT\0\0` and a three-letter verb, zero padded.
//! - Wake: DIS, LIG 0, CLE all keys, LIG level, STP.
//! - A picture: BAT with the JPEG's length (big-endian, two bytes) and
//!   the key 1-6, then the JPEG in report-sized pieces, then STP.
//!
//! **The report length** is the device's: the companion stream-deck app found
//! the AKP03E family takes 512 or 1024 by trying both, and the sibling kernel
//! sent 1024. Here it is
//! read from the HID report descriptor ([`output_report_bytes`]), and only
//! guessed (1024) when the descriptor does not say.
//!
//! No allocator: the faces are fixed buffers, and one report is built at a
//! time into the caller's.

#![cfg_attr(not(test), no_std)]

pub mod jpeg;

pub use jpeg::Turn;

pub const VENDOR: u16 = 0x0300;
pub const PRODUCT: u16 = 0x3002;
/// The longest output report this driver builds.
pub const MAX_REPORT: usize = 1024;
/// Used when the report descriptor names no output report.
pub const DEFAULT_REPORT: usize = 1024;
/// A face's JPEG: a labelled 64x64 key is about 1.5 KB at this quality
/// (the sibling kernel measured 1,572 bytes for one); four times that is room.
pub const MAX_JPEG: usize = 6144;
pub const KEYS: usize = 6;
pub const SIDE: usize = 64;

/// One command into `out` (the whole report, zero padded).
pub fn command(verb: &[u8; 3], args: &[u8], out: &mut [u8]) {
    out.fill(0);
    out[..5].copy_from_slice(b"CRT\0\0");
    out[5..8].copy_from_slice(verb);
    out[8..8 + args.len()].copy_from_slice(args);
}

/// The wake sequence's report `at` (0-4), as Flex and the sibling kernel send it.
pub fn wake(at: usize, level: u8, out: &mut [u8]) -> bool {
    match at {
        0 => command(b"DIS", &[], out),
        1 => command(b"LIG", &[0, 0, 0], out),
        2 => command(b"CLE", &[0, 0, 0, 0xff], out),
        3 => command(b"LIG", &[0, 0, level.min(100)], out),
        4 => command(b"STP", &[], out),
        _ => return false,
    }
    true
}

/// The reports that put `jpeg` on `key` (1-6): BAT, the pieces, STP.
pub fn image_reports(jpeg_len: usize, report: usize) -> usize {
    jpeg_len.div_ceil(report) + 2
}

/// Report `at` of a picture's sequence into `out` (the report's length).
pub fn image_report(key: u8, jpeg: &[u8], at: usize, out: &mut [u8]) -> bool {
    let report = out.len();
    if !(1..=6).contains(&key) || jpeg.is_empty() || jpeg.len() > u16::MAX as usize {
        return false;
    }
    let n = image_reports(jpeg.len(), report);
    if at == 0 {
        command(b"BAT", &[0, 0, (jpeg.len() >> 8) as u8, jpeg.len() as u8, key], out);
    } else if at == n - 1 {
        command(b"STP", &[], out);
    } else if at < n {
        let piece = &jpeg[(at - 1) * report..(at * report).min(jpeg.len())];
        out.fill(0);
        out[..piece.len()].copy_from_slice(piece);
    } else {
        return false;
    }
    true
}

/// The output report's length in bytes from a HID report descriptor (HID
/// 1.11, 6.2.2): Report Size times Report Count at the first Output main
/// item, the global state followed through Push and Pop. None if there is
/// no Output item, or the descriptor is malformed.
pub fn output_report_bytes(desc: &[u8]) -> Option<usize> {
    let (mut size, mut count) = (0u32, 0u32);
    let mut stack = [(0u32, 0u32); 4];
    let mut depth = 0;
    let mut i = 0;
    while i < desc.len() {
        let prefix = desc[i];
        if prefix == 0xfe {
            // A long item: skip it.
            let n = *desc.get(i + 1)? as usize;
            i += 3 + n;
            continue;
        }
        let n = [0, 1, 2, 4][(prefix & 3) as usize];
        let data = desc.get(i + 1..i + 1 + n)?;
        let mut v = 0u32;
        for (k, &b) in data.iter().enumerate() {
            v |= (b as u32) << (8 * k);
        }
        match prefix & 0xfc {
            0x74 => size = v,
            0x94 => count = v,
            0xa4 => {
                *stack.get_mut(depth)? = (size, count);
                depth += 1;
            }
            0xb4 => {
                depth = depth.checked_sub(1)?;
                (size, count) = stack[depth];
            }
            0x90 => return Some((size * count).div_ceil(8) as usize).filter(|&b| b > 0),
            _ => {}
        }
        i += 1 + n;
    }
    None
}

/// A key's face: `label`'s lines (split at '\n', at most two) centred in
/// `ink` on `paper`, each line squeezed across to fit when it is wider
/// than the key, with a one-pixel `edge` frame. `glyph(c, row)` is a
/// bitmap font's row as bits, the leftmost pixel the most significant of
/// `gw` (Terminus 16x32: hv's terminus.rs, passed in so this crate holds
/// no font).
pub struct Style {
    pub paper: u32,
    pub edge: u32,
    pub ink: u32,
    /// The page number's colour.
    pub tag: u32,
}

impl Style {
    /// The keys' look on a background of `paper` (0xRRGGBB): input::deck
    /// picks it by the key's state (Lit::paper).
    pub const fn on(paper: u32) -> Style {
        Style { paper, edge: 0x60_6870, ink: 0xf0_f0f0, tag: 0xe0_a040 }
    }
}

/// The page number's cell: Terminus at a quarter of its area, in the top
/// left corner, with the labels kept below it.
const TAG_W: usize = 8;
const TAG_H: usize = 14;
const TAG_AT: (usize, usize) = (3, 2);

/// `tag` is the page number (1-9) drawn small in the top left corner, so
/// the page shown is visible on every key (23 Nov: B1-B3 choose
/// pages of keys); the labels then sit below it.
pub fn draw_face(label: &str, tag: Option<u8>, style: &Style, gw: usize, gh: usize, glyph: &dyn Fn(u8, usize) -> u16, px: &mut [u32; SIDE * SIDE]) {
    px.fill(style.paper);
    for i in 0..SIDE {
        for (x, y) in [(i, 0), (i, SIDE - 1), (0, i), (SIDE - 1, i)] {
            px[y * SIDE + x] = style.edge;
        }
    }
    let mut blit = |c: u8, x0: usize, y0: usize, cw: usize, ch: usize, ink: u32| {
        for y in 0..ch {
            let bits = glyph(c, y * gh / ch);
            for x in 0..cw {
                if bits & (1 << (gw - 1 - x * gw / cw)) != 0 {
                    px[(y0 + y) * SIDE + x0 + x] = ink;
                }
            }
        }
    };
    if let Some(t) = tag {
        blit(b'0' + t.min(9), TAG_AT.0, TAG_AT.1, TAG_W, TAG_H, style.tag);
    }
    let lines = label.split('\n').take(2);
    let n = label.split('\n').take(2).count();
    // Two lines of the font's full height would fill the key edge to
    // edge; they are squeezed down to leave a margin, and below the page
    // number when there is one.
    let margin = 4;
    let above = if tag.is_some() { TAG_AT.1 + TAG_H } else { margin };
    let room = SIDE - above - margin;
    let lh = if n > 1 { (room / n).min(gh) } else { gh.min(room) };
    let top = above + (room - lh * n) / 2;
    for (li, line) in lines.enumerate() {
        let len = line.len().max(1);
        let cw = ((SIDE - 2 * margin) / len).min(gw);
        let left = (SIDE - cw * len) / 2;
        for (k, &c) in line.as_bytes().iter().enumerate() {
            blit(c, left + k * cw, top + li * lh, cw, lh, style.ink);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Job {
    Wake(usize),
    Light(usize),
    Face(u8, usize),
}

/// What goes to the device, one report at a time: the wake when it
/// arrives, then any brightness change, then each key whose face is not
/// yet the one shown. A sequence (BAT, pieces, STP) is never interleaved
/// with another, and only a report the device took moves it on, so a
/// failed write is simply tried again.
pub struct Out {
    report: usize,
    level: u8,
    lit: Option<u8>,
    job: Option<Job>,
    faces: [[u8; MAX_JPEG]; KEYS],
    lens: [usize; KEYS],
    shown: [bool; KEYS],
}

impl Out {
    pub const fn new() -> Out {
        Out { report: DEFAULT_REPORT, level: 70, lit: None, job: None, faces: [[0; MAX_JPEG]; KEYS], lens: [0; KEYS], shown: [false; KEYS] }
    }

    /// A device arrived, its output reports `report` bytes long: wake it
    /// and show every face again.
    pub fn attach(&mut self, report: usize) {
        self.report = report.clamp(64, MAX_REPORT);
        self.lit = None;
        self.shown = [false; KEYS];
        self.job = Some(Job::Wake(0));
    }

    pub fn report_len(&self) -> usize {
        self.report
    }

    pub fn brightness(&mut self, level: u8) {
        self.level = level.min(100);
    }

    /// Key `key` (1-6) is to show `jpeg`. False if it does not fit.
    pub fn set_face(&mut self, key: u8, jpeg: &[u8]) -> bool {
        let k = key as usize - 1;
        if !(1..=6).contains(&key) || jpeg.len() > MAX_JPEG || jpeg.is_empty() {
            return false;
        }
        if self.lens[k] != jpeg.len() || self.faces[k][..jpeg.len()] != *jpeg {
            self.faces[k][..jpeg.len()].copy_from_slice(jpeg);
            self.lens[k] = jpeg.len();
            self.shown[k] = false;
        }
        true
    }

    /// Whether every face set is on the device.
    pub fn idle(&self) -> bool {
        self.job.is_none() && self.lit == Some(self.level) && (0..KEYS).all(|k| self.shown[k] || self.lens[k] == 0)
    }

    /// The next report into `out` (at least the report's length); its
    /// length, or None when there is nothing to send.
    pub fn next(&mut self, out: &mut [u8]) -> Option<usize> {
        if self.job.is_none() {
            self.job = if self.lit != Some(self.level) {
                Some(Job::Light(0))
            } else {
                (0..KEYS).find(|&k| !self.shown[k] && self.lens[k] > 0).map(|k| Job::Face(k as u8 + 1, 0))
            };
        }
        let r = self.report;
        let out = &mut out[..r];
        match self.job? {
            Job::Wake(at) => wake(at, self.level, out),
            Job::Light(0) => {
                command(b"LIG", &[0, 0, self.level], out);
                true
            }
            Job::Light(_) => {
                command(b"STP", &[], out);
                true
            }
            Job::Face(key, at) => {
                let k = key as usize - 1;
                image_report(key, &self.faces[k][..self.lens[k]], at, out)
            }
        };
        Some(r)
    }

    /// The report [`next`](Self::next) gave was taken by the device.
    pub fn sent(&mut self) {
        self.job = match self.job {
            Some(Job::Wake(4)) => {
                self.lit = Some(self.level);
                None
            }
            Some(Job::Wake(at)) => Some(Job::Wake(at + 1)),
            Some(Job::Light(0)) => Some(Job::Light(1)),
            Some(Job::Light(_)) => {
                self.lit = Some(self.level);
                None
            }
            Some(Job::Face(key, at)) => {
                let k = key as usize - 1;
                if at + 1 == image_reports(self.lens[k], self.report) {
                    self.shown[k] = true;
                    None
                } else {
                    Some(Job::Face(key, at + 1))
                }
            }
            None => None,
        };
    }
}

impl Default for Out {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
