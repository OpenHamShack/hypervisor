//! Seqlocked live views: state hv publishes and any number of readers
//! sample, with nothing to wait on for hv.
//!
//! The writer (hv, one only) makes the count odd, writes the words, and
//! makes it even again; a reader that sees it odd, or changed by the time
//! it has copied, copies again. The words are atomics written and read
//! relaxed, with fences ordering them against the count, as
//! `gfx3d::share::LCD` does between cores 0 and 1 standalone. A reader
//! never spins for ever: [`Seq::read`] gives up after a number of tries
//! and says the view is torn, because a radio core that stopped in the
//! middle of a publish (a wedged core, R3) must not hang a Desk app.
//!
//! Every view is a fixed number of little-endian u64 words after an
//! 8-byte count (u32 sequence, u32 reserved). Its typed form ([`Live`],
//! [`Stats`], [`Lcd`], [`Panel`]) packs into and out of the words by
//! arithmetic, so the layout is explicit and independent of the compiler.

use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::{Acquire, Relaxed, Release}, fence};

#[repr(C, align(64))]
pub struct Seq<const W: usize> {
    seq: AtomicU32,
    _r: u32,
    words: [AtomicU64; W],
}

/// A reader tried and the writer was always mid-publish.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Torn;

/// Tries a reader makes before [`Torn`]: a publish is at most a few
/// hundred stores, so a live writer is never caught this often.
pub const TRIES: u32 = 10_000;

impl<const W: usize> Seq<W> {
    /// Writer (hv, one only).
    pub fn write(&self, w: &[u64; W]) {
        let s = self.seq.load(Relaxed);
        self.seq.store(s.wrapping_add(1) | 1, Relaxed);
        fence(Release);
        for (d, &v) in self.words.iter().zip(w) {
            d.store(v, Relaxed);
        }
        self.seq.store((s | 1).wrapping_add(1), Release);
    }

    /// One attempt: None if the writer was mid-publish.
    pub fn try_read(&self) -> Option<[u64; W]> {
        let s = self.seq.load(Acquire);
        if s & 1 != 0 {
            return None;
        }
        let mut out = [0u64; W];
        for (o, w) in out.iter_mut().zip(&self.words) {
            *o = w.load(Relaxed);
        }
        fence(Acquire);
        (self.seq.load(Relaxed) == s).then_some(out)
    }

    pub fn read(&self, tries: u32) -> Result<[u64; W], Torn> {
        for _ in 0..tries.max(1) {
            if let Some(w) = self.try_read() {
                return Ok(w);
            }
            core::hint::spin_loop();
        }
        Err(Torn)
    }

    /// Publishes so far: a reader that only wants to know whether
    /// anything changed compares this.
    pub fn version(&self) -> u32 {
        self.seq.load(Acquire) / 2
    }
}

fn name_words(name: &[u8], out: &mut [u64]) {
    for (i, w) in out.iter_mut().enumerate() {
        let mut b = [0u8; 8];
        for (k, x) in b.iter_mut().enumerate() {
            *x = name.get(i * 8 + k).copied().unwrap_or(0);
        }
        *w = u64::from_le_bytes(b);
    }
}

fn words_name<const N: usize>(w: &[u64]) -> [u8; N] {
    let mut out = [0u8; N];
    for (i, b) in out.iter_mut().enumerate() {
        *b = (w[i / 8] >> (8 * (i % 8))) as u8;
    }
    out
}

/// A NUL-padded name as text: up to the first NUL, or empty if it is not
/// UTF-8.
pub fn name_str(b: &[u8]) -> &str {
    let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    core::str::from_utf8(&b[..n]).unwrap_or("")
}

// ---------------------------------------------------------------- live

pub const LIVE_W: usize = 12;
pub const LIVE_SIZE: usize = core::mem::size_of::<Seq<LIVE_W>>();

/// The guest CPU at hv's last housekeeping tick: a register view without
/// a pause. Exact registers come from GET_REGS while paused.
///
/// ```text
/// w0 tick        hv's housekeeping tick count when published
/// w1 guest_ns    guest time
/// w2 debt_ns     stolen-time debt (time owed to the guest)
/// w3 cpsr | flags << 32   flags bit 0: valid (the guest has run)
/// w4-w11 r0-r15  two per word, r(2k) low, r(2k+1) high; r15 is the PC
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Live {
    pub tick: u64,
    pub guest_ns: u64,
    pub debt_ns: u64,
    pub cpsr: u32,
    pub valid: bool,
    pub r: [u32; 16],
}

impl Live {
    pub fn pc(&self) -> u32 {
        self.r[15]
    }

    /// CPSR.M: 0x10 usr, 0x11 fiq, 0x12 irq, 0x13 svc, 0x17 abt, 0x1b
    /// und, 0x1f sys. Derived rather than published, so it can never
    /// disagree with the CPSR beside it.
    pub fn mode(&self) -> u32 {
        self.cpsr & 0x1f
    }

    pub fn thumb(&self) -> bool {
        self.cpsr & 1 << 5 != 0
    }

    pub fn to_words(&self) -> [u64; LIVE_W] {
        let mut w = [0u64; LIVE_W];
        w[0] = self.tick;
        w[1] = self.guest_ns;
        w[2] = self.debt_ns;
        w[3] = self.cpsr as u64 | (self.valid as u64) << 32;
        for k in 0..8 {
            w[4 + k] = self.r[2 * k] as u64 | (self.r[2 * k + 1] as u64) << 32;
        }
        w
    }

    pub fn from_words(w: &[u64; LIVE_W]) -> Live {
        let mut r = [0u32; 16];
        for k in 0..8 {
            r[2 * k] = w[4 + k] as u32;
            r[2 * k + 1] = (w[4 + k] >> 32) as u32;
        }
        Live { tick: w[0], guest_ns: w[1], debt_ns: w[2], cpsr: w[3] as u32, valid: w[3] >> 32 & 1 != 0, r }
    }
}

// ---------------------------------------------------------------- stats

pub const STATS_MAX: usize = 64;
pub const STAT_NAME: usize = 24;
pub const STATS_W: usize = 2 + STATS_MAX * 4;
pub const STATS_SIZE: usize = core::mem::size_of::<Seq<STATS_W>>();

/// hv's per-second table, self-describing: each entry is a name and a
/// value, so a new counter needs no ABI change and a Desk app shows what
/// it does not know by name.
///
/// ```text
/// w0 period      the second this covers, counted from START
/// w1 count       entries used, at most 64
/// then 64 entries of 4 words: name (24 bytes, NUL padded) and value
/// ```
///
/// Names hv uses (a convention, not an ABI: a reader must cope with any
/// of them missing): `ui_ticks`, `ostm_ticks`, `traps`, `irqs`,
/// `el2_us`, `el2_us.<device>`, `openvg_ops`, `debt_ns`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stats {
    pub period: u64,
    pub count: usize,
    pub entries: [([u8; STAT_NAME], u64); STATS_MAX],
}

impl Default for Stats {
    fn default() -> Self {
        Stats { period: 0, count: 0, entries: [([0; STAT_NAME], 0); STATS_MAX] }
    }
}

impl Stats {
    /// Add or overwrite an entry; false when the table is full. Names
    /// are cut at 24 bytes.
    pub fn set(&mut self, name: &str, v: u64) -> bool {
        let mut key = [0u8; STAT_NAME];
        let n = name.len().min(STAT_NAME);
        key[..n].copy_from_slice(&name.as_bytes()[..n]);
        if let Some(e) = self.entries[..self.count].iter_mut().find(|e| e.0 == key) {
            e.1 = v;
            return true;
        }
        if self.count == STATS_MAX {
            return false;
        }
        self.entries[self.count] = (key, v);
        self.count += 1;
        true
    }

    pub fn get(&self, name: &str) -> Option<u64> {
        self.iter().find(|(n, _)| *n == name).map(|(_, v)| v)
    }

    pub fn iter(&self) -> impl Iterator<Item = (&str, u64)> {
        self.entries[..self.count].iter().map(|(n, v)| (name_str(n), *v))
    }

    pub fn to_words(&self) -> [u64; STATS_W] {
        let mut w = [0u64; STATS_W];
        w[0] = self.period;
        w[1] = self.count as u64;
        for (i, (n, v)) in self.entries.iter().enumerate() {
            name_words(n, &mut w[2 + 4 * i..5 + 4 * i]);
            w[5 + 4 * i] = *v;
        }
        w
    }

    pub fn from_words(w: &[u64; STATS_W]) -> Stats {
        let mut s = Stats { period: w[0], count: (w[1] as usize).min(STATS_MAX), ..Stats::default() };
        for (i, e) in s.entries.iter_mut().enumerate() {
            *e = (words_name(&w[2 + 4 * i..5 + 4 * i]), w[5 + 4 * i]);
        }
        s
    }
}

// ---------------------------------------------------------------- lcd

pub const PLANES: usize = 4;
pub const LCD_W: usize = 2 + 3 * PLANES;
pub const LCD_SIZE: usize = core::mem::size_of::<Seq<LCD_W>>();

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Format {
    #[default]
    None = 0,
    Rgb565 = 1,
    Argb8888 = 2,
    Xrgb8888 = 3,
}

impl Format {
    pub fn from_u8(v: u8) -> Format {
        match v {
            1 => Format::Rgb565,
            2 => Format::Argb8888,
            3 => Format::Xrgb8888,
            _ => Format::None,
        }
    }

    pub fn bytes_per_pixel(self) -> u32 {
        match self {
            Format::None => 0,
            Format::Rgb565 => 2,
            Format::Argb8888 | Format::Xrgb8888 => 4,
        }
    }
}

/// One plane the guest is showing: where its pixels are in guest
/// physical memory (an app reads them through its read-only mapping of
/// guest RAM), how to read them, and where it sits on the panel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Plane {
    pub pa: u32,
    pub stride: u32,
    pub w: u16,
    pub h: u16,
    pub x: i16,
    pub y: i16,
    pub format: Format,
    /// Alpha-blended over the planes below (otherwise opaque).
    pub blend: bool,
}

/// The LCD, as `share::LCD` publishes it for core 1 standalone.
///
/// ```text
/// w0 changes     bumped whenever hv republishes (a VDC5 write, or its
///                housekeeping tick saw the planes change)
/// w1 width | height << 16 | planes << 32   the panel, and planes used
/// then 4 planes of 3 words, bottom first:
///   pa | stride << 32
///   w | h << 16 | x << 32 | y << 48         (x, y two's complement)
///   format | flags << 8                     flags bit 0: blend
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Lcd {
    pub changes: u64,
    pub width: u16,
    pub height: u16,
    pub count: usize,
    pub planes: [Plane; PLANES],
}

impl Lcd {
    pub fn to_words(&self) -> [u64; LCD_W] {
        let mut w = [0u64; LCD_W];
        w[0] = self.changes;
        w[1] = self.width as u64 | (self.height as u64) << 16 | (self.count.min(PLANES) as u64) << 32;
        for (i, p) in self.planes.iter().enumerate() {
            w[2 + 3 * i] = p.pa as u64 | (p.stride as u64) << 32;
            w[3 + 3 * i] =
                p.w as u64 | (p.h as u64) << 16 | (p.x as u16 as u64) << 32 | (p.y as u16 as u64) << 48;
            w[4 + 3 * i] = p.format as u64 | (p.blend as u64) << 8;
        }
        w
    }

    pub fn from_words(w: &[u64; LCD_W]) -> Lcd {
        let mut planes = [Plane::default(); PLANES];
        for (i, p) in planes.iter_mut().enumerate() {
            let (a, b, c) = (w[2 + 3 * i], w[3 + 3 * i], w[4 + 3 * i]);
            *p = Plane {
                pa: a as u32,
                stride: (a >> 32) as u32,
                w: b as u16,
                h: (b >> 16) as u16,
                x: (b >> 32) as u16 as i16,
                y: (b >> 48) as u16 as i16,
                format: Format::from_u8(c as u8),
                blend: c >> 8 & 1 != 0,
            };
        }
        Lcd {
            changes: w[0],
            width: w[1] as u16,
            height: (w[1] >> 16) as u16,
            count: ((w[1] >> 32) as usize).min(PLANES),
            planes,
        }
    }
}

// ---------------------------------------------------------------- panel

pub const PANEL_W: usize = 5;
pub const PANEL_SIZE: usize = core::mem::size_of::<Seq<PANEL_W>>();
pub const KEYS: usize = 128;
pub const POTS: usize = 16;

/// The front panel as the radio's model has it (`input::share::PANEL`):
/// which keys are down, by fpctl key id, and the pots' values, by pot id.
/// Wider than the standalone word (128 keys, 16 pots) so the IC-7610's
/// panel fits without an ABI change.
///
/// ```text
/// w0-w1  keys down, bit k of the 128 = key id k
/// w2-w3  pots, byte k = pot id k
/// w4     pots published: bit k = pot k has a value
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Panel {
    pub keys: [u64; 2],
    pub pots: [u8; POTS],
    pub pots_valid: u16,
}

impl Panel {
    pub fn key_down(&self, id: usize) -> bool {
        id < KEYS && self.keys[id / 64] >> (id % 64) & 1 != 0
    }

    pub fn set_key(&mut self, id: usize, down: bool) {
        if id < KEYS {
            let m = 1u64 << (id % 64);
            if down {
                self.keys[id / 64] |= m
            } else {
                self.keys[id / 64] &= !m
            }
        }
    }

    pub fn pot(&self, id: usize) -> Option<u8> {
        (id < POTS && self.pots_valid >> id & 1 != 0).then(|| self.pots[id])
    }

    pub fn set_pot(&mut self, id: usize, v: u8) {
        if id < POTS {
            self.pots[id] = v;
            self.pots_valid |= 1 << id;
        }
    }

    pub fn to_words(&self) -> [u64; PANEL_W] {
        let mut w = [0u64; PANEL_W];
        w[..2].copy_from_slice(&self.keys);
        name_words(&self.pots, &mut w[2..4]);
        w[4] = self.pots_valid as u64;
        w
    }

    pub fn from_words(w: &[u64; PANEL_W]) -> Panel {
        Panel { keys: [w[0], w[1]], pots: words_name(&w[2..4]), pots_valid: w[4] as u16 }
    }
}

/// The typed views over their seqlocks: `publish` for hv, `read` for
/// everyone else.
macro_rules! view {
    ($t:ty, $w:expr) => {
        impl $t {
            pub fn publish(&self, s: &Seq<$w>) {
                s.write(&self.to_words())
            }
            pub fn read(s: &Seq<$w>, tries: u32) -> Result<$t, Torn> {
                s.read(tries).map(|w| <$t>::from_words(&w))
            }
        }
    };
}
view!(Live, LIVE_W);
view!(Stats, STATS_W);
view!(Lcd, LCD_W);
view!(Panel, PANEL_W);

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::boxed::Box;

    fn zeroed<T>() -> Box<T> {
        // Seq is all atomics: zero is a valid, unpublished view.
        unsafe { Box::new_zeroed().assume_init() }
    }

    #[test]
    fn every_view_survives_its_words() {
        let mut l = Live { tick: 7, guest_ns: 1 << 40, debt_ns: 3, cpsr: 0x6000_01d3, valid: true, r: [0; 16] };
        for (k, r) in l.r.iter_mut().enumerate() {
            *r = 0x1000_0000 + k as u32;
        }
        assert_eq!(Live::from_words(&l.to_words()), l);
        assert_eq!((l.pc(), l.mode(), l.thumb()), (0x1000_000f, 0x13, false));

        let mut s = Stats { period: 12, ..Stats::default() };
        assert!(s.set("ui_ticks", 3998));
        assert!(s.set("el2_us.openvg_long_name_cut_here", 5));
        assert!(s.set("ui_ticks", 4000));
        let t = Stats::from_words(&s.to_words());
        assert_eq!(t, s);
        assert_eq!(t.get("ui_ticks"), Some(4000));
        assert_eq!(t.get("el2_us.openvg_long_name_cu"), None);
        assert_eq!(t.iter().nth(1).unwrap().0, "el2_us.openvg_long_name_");

        let mut lcd = Lcd { changes: 9, width: 480, height: 272, count: 2, ..Lcd::default() };
        lcd.planes[0] =
            Plane { pa: 0x2010_0000, stride: 960, w: 480, h: 272, x: 0, y: 0, format: Format::Rgb565, blend: false };
        lcd.planes[1] =
            Plane { pa: 0x2020_0000, stride: 1920, w: 480, h: 40, x: -3, y: 232, format: Format::Argb8888, blend: true };
        assert_eq!(Lcd::from_words(&lcd.to_words()), lcd);

        let mut p = Panel::default();
        p.set_key(3, true);
        p.set_key(127, true);
        p.set_pot(15, 0x80);
        let q = Panel::from_words(&p.to_words());
        assert_eq!(q, p);
        assert!(q.key_down(3) && q.key_down(127) && !q.key_down(4) && !q.key_down(500));
        assert_eq!((q.pot(15), q.pot(0)), (Some(0x80), None));
    }

    #[test]
    fn a_writer_stopped_mid_publish_reads_as_torn_not_a_hang() {
        let s: Box<Seq<LIVE_W>> = zeroed();
        Live { tick: 1, ..Live::default() }.publish(&s);
        assert_eq!(Live::read(&s, 3).unwrap().tick, 1);
        // The writer's first store and nothing more: the count is odd.
        s.seq.store(s.seq.load(Relaxed) + 1, Relaxed);
        assert_eq!(Live::read(&s, 100), Err(Torn));
        assert_eq!(s.try_read(), None);
    }

    #[test]
    fn readers_under_contention_never_see_a_torn_view() {
        // Every word of publish k is k: a torn copy mixes two publishes.
        let s: Box<Seq<STATS_W>> = zeroed();
        let s = &*s;
        let stop = AtomicU32::new(0);
        std::thread::scope(|sc| {
            sc.spawn(|| {
                for k in 1..=200_000u64 {
                    s.write(&[k; STATS_W]);
                }
                stop.store(1, Release);
            });
            for _ in 0..2 {
                sc.spawn(|| {
                    let (mut ok, mut last) = (0u32, 0u64);
                    while stop.load(Acquire) == 0 {
                        if let Ok(w) = s.read(TRIES) {
                            assert!(w.iter().all(|&x| x == w[0]), "torn view");
                            assert!(w[0] >= last, "went backwards");
                            last = w[0];
                            ok += 1;
                        }
                    }
                    assert!(ok > 0);
                });
            }
        });
        assert_eq!(s.version(), 200_000);
    }
}
