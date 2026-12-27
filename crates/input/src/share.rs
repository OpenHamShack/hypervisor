//! State one core publishes and another samples, as single atomic words:
//! nothing to tear, nothing to wait on.
//!
//! - [`POINTER`]: the pointer, from whichever core runs the pointer
//!   device's driver (USB HID on core 3, when it lands) to the renderer
//!   on core 1, which samples it once a frame.
//! - [`PANEL`]: what the front panel is doing, from core 0 (which owns
//!   fpctl and the radio's models) to the renderer, so that a key pushed
//!   by any fpctl client - a network one too - is drawn down, and a pot
//!   shows the value the radio has.

pub use radio3d::leds::{self, Leds};

use core::sync::atomic::{AtomicU64, Ordering::{Acquire, Release}};

/// The pointer, packed in one word so that a sample is never half old:
/// x and y in display pixels, then running counts of wheel notches and of
/// button presses (each wrapping at 256: the reader takes differences,
/// so a press and release that both fall between two frames still reach
/// it as a click), then the button, whether a device is there at all, and
/// whether it is a touch screen (no cursor drawn) rather than a mouse.
pub struct Pointer(AtomicU64);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PointerWord {
    pub x: u16,
    pub y: u16,
    pub wheel: u8,
    pub presses: u8,
    pub down: bool,
    pub present: bool,
    pub touch: bool,
}

impl PointerWord {
    pub fn pack(&self) -> u64 {
        self.x as u64
            | (self.y as u64) << 16
            | (self.wheel as u64) << 32
            | (self.presses as u64) << 40
            | (self.down as u64) << 48
            | (self.present as u64) << 49
            | (self.touch as u64) << 50
    }

    pub fn unpack(w: u64) -> PointerWord {
        PointerWord {
            x: w as u16,
            y: (w >> 16) as u16,
            wheel: (w >> 32) as u8,
            presses: (w >> 40) as u8,
            down: w >> 48 & 1 != 0,
            present: w >> 49 & 1 != 0,
            touch: w >> 50 & 1 != 0,
        }
    }
}

impl Pointer {
    pub const fn new() -> Pointer {
        Pointer(AtomicU64::new(0))
    }

    /// The driver's side.
    pub fn publish(&self, p: &PointerWord) {
        self.0.store(p.pack(), Release);
    }

    pub fn get(&self) -> PointerWord {
        PointerWord::unpack(self.0.load(Acquire))
    }
}

impl Default for Pointer {
    fn default() -> Self {
        Self::new()
    }
}

pub static POINTER: Pointer = Pointer::new();

/// The output a pointer moves over: 1920x1080, whatever the renderer
/// draws at (the HVS scales its frame to the whole display).
pub const DISPLAY: (u16, u16) = (1920, 1080);

/// A remote pointer's line, applied to the word it moves:
///
/// ```text
/// pointer X Y            moved (display pixels, 0..1919 x 0..1079)
/// pointer X Y down       moved, then the button pressed
/// pointer X Y up         moved, then released
/// pointer X Y wheel N    moved, then N notches (+ away from the user)
/// pointer X Y touch ...  any of the above as a finger (no cursor)
/// ```
///
/// What a network client (tools/panel_web.py) sends on tcp 7303 to work
/// the 3D radio as a mouse would. The word keeps running counts, so a
/// click whose down and up arrive between two frames still reaches the
/// gestures. Coordinates are clamped to the display.
pub fn pointer_line(w: &PointerWord, line: &str) -> Result<PointerWord, &'static str> {
    let mut it = line.split_ascii_whitespace();
    if it.next() != Some("pointer") {
        return Err("not a pointer line");
    }
    let num = |s: Option<&str>| s.and_then(|s| s.parse::<i32>().ok()).ok_or("usage: pointer X Y [down|up|wheel N]");
    let x = num(it.next())?.clamp(0, DISPLAY.0 as i32 - 1) as u16;
    let y = num(it.next())?.clamp(0, DISPLAY.1 as i32 - 1) as u16;
    let mut out = PointerWord { x, y, present: true, ..*w };
    let mut touch = false;
    while let Some(a) = it.next() {
        match a {
            "down" => {
                if !out.down {
                    out.presses = out.presses.wrapping_add(1);
                }
                out.down = true;
            }
            "up" => out.down = false,
            "wheel" => out.wheel = out.wheel.wrapping_add(num(it.next())?.clamp(-127, 127) as u8),
            "touch" => touch = true,
            "move" => {}
            _ => return Err("usage: pointer X Y [down|up|wheel N]"),
        }
    }
    out.touch = touch;
    Ok(out)
}

/// TCP 7303 line framing. Oversized lines are discarded through the next
/// newline, so a valid prefix of an invalid command cannot move the pointer.
pub struct PointerLines {
    bytes: [u8; 128],
    len: usize,
    overflow: bool,
}
impl Default for PointerLines {
    fn default() -> Self { Self::new() }
}
impl PointerLines {
    pub const fn new() -> Self {
        Self { bytes: [0; 128], len: 0, overflow: false }
    }
    pub fn byte(&mut self, word: &PointerWord, b: u8) -> Option<PointerWord> {
        if b == b'\n' {
            let result = if self.overflow { None } else {
                core::str::from_utf8(&self.bytes[..self.len]).ok()
                    .and_then(|line| pointer_line(word, line.trim_end_matches('\r')).ok())
            };
            self.len = 0;
            self.overflow = false;
            result
        } else {
            if self.len < self.bytes.len() {
                self.bytes[self.len] = b;
                self.len += 1;
            } else {
                self.overflow = true;
            }
            None
        }
    }
}

/// A touchscreen's state applied to the word: `finger` is the first
/// finger's place in display pixels, or None once every finger is up.
/// One finger is the pointer, as a mouse's one button is: a second finger
/// changes nothing (the panel's gestures are all one-finger). A finger
/// landing counts a press, so a tap whose down and up fall between two
/// frames still reaches the gestures, as with pointer_line.
pub fn touch_word(w: &PointerWord, finger: Option<(u16, u16)>) -> PointerWord {
    let mut out = PointerWord { present: true, touch: true, ..*w };
    match finger {
        Some((x, y)) => {
            out.x = x;
            out.y = y;
            if !out.down {
                out.presses = out.presses.wrapping_add(1);
            }
            out.down = true;
        }
        None => out.down = false,
    }
    out
}

/// The front panel as fpctl sees it: which keys are down (by fpctl key
/// id, up to 64) and the pots' values (by pot id, up to 7), with a bit
/// saying the pots have been published at all.
pub struct Panel {
    keys: AtomicU64,
    pots: AtomicU64,
    leds: AtomicU64,
}

impl Panel {
    pub const fn new() -> Panel {
        Panel { keys: AtomicU64::new(0), pots: AtomicU64::new(0), leds: AtomicU64::new(0) }
    }

    /// Core 0.
    pub fn publish(&self, keys: u64, pots: &[u8]) {
        let mut p = 1u64 << 63;
        for (i, &v) in pots.iter().take(7).enumerate() {
            p |= (v as u64) << (8 * i);
        }
        self.keys.store(keys, Release);
        self.pots.store(p, Release);
    }

    pub fn key_down(&self, id: u8) -> bool {
        id < 64 && self.keys.load(Acquire) >> id & 1 != 0
    }

    /// One atomic snapshot: no allocation, waiting or guest RAM reads.
    pub fn publish_leds(&self, leds: radio3d::leds::Leds) {
        self.leds.store(leds.word() as u64, Release);
    }

    pub fn leds(&self) -> radio3d::leds::Leds {
        radio3d::leds::Leds::from_word(self.leds.load(Acquire) as u16)
    }

    /// None until core 0 has published.
    pub fn pot(&self, id: u8) -> Option<u8> {
        let p = self.pots.load(Acquire);
        (p >> 63 != 0 && id < 7).then(|| (p >> (8 * id)) as u8)
    }
}

impl Default for Panel {
    fn default() -> Self {
        Self::new()
    }
}

pub static PANEL: Panel = Panel::new();

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pointer_word_survives_packing() {
        let p = PointerWord { x: 1919, y: 1079, wheel: 255, presses: 3, down: true, present: true, touch: false };
        assert_eq!(PointerWord::unpack(p.pack()), p);
        let t = PointerWord { x: 0, y: 7, wheel: 0, presses: 0, down: false, present: true, touch: true };
        let s = Pointer::new();
        s.publish(&t);
        assert_eq!(s.get(), t);
    }

    #[test]
    fn pointer_lines_move_press_and_wheel() {
        let w = PointerWord::default();
        let a = pointer_line(&w, "pointer 100 200").unwrap();
        assert_eq!((a.x, a.y, a.present, a.down, a.presses), (100, 200, true, false, 0));
        let b = pointer_line(&a, "pointer 101 201 down").unwrap();
        assert_eq!((b.down, b.presses), (true, 1));
        // A second down while down is not another press.
        assert_eq!(pointer_line(&b, "pointer 101 201 down").unwrap().presses, 1);
        let c = pointer_line(&b, "pointer 5000 -3 up").unwrap();
        assert_eq!((c.x, c.y, c.down, c.presses), (1919, 0, false, 1));
        let d = pointer_line(&c, "pointer 10 10 wheel -3").unwrap();
        assert_eq!(d.wheel, 253);
        assert!(pointer_line(&d, "pointer 10 10 touch down").unwrap().touch);
        assert!(pointer_line(&d, "pointer 10").is_err());
        assert!(pointer_line(&d, "pointer 10 10 jump").is_err());
        assert!(pointer_line(&d, "key MENU 1").is_err());
    }

    #[test]
    fn led_snapshot_keeps_unknown_distinct_from_off() {
        let p = Panel::new();
        assert_eq!(p.leds(), radio3d::leds::Leds::UNKNOWN);
        for value in [0, 3, 5, 0] {
            p.publish_leds(radio3d::leds::Leds::ic7300(value));
            assert_eq!(p.leds().on, value);
            assert_eq!(p.leds().known, 7);
        }
        p.publish_leds(radio3d::leds::Leds::UNKNOWN);
        assert_eq!(p.leds().known, 0);
    }

    #[test]
    fn the_panel_reports_keys_and_pots_once_published() {
        let p = Panel::new();
        assert_eq!(p.pot(0), None);
        p.publish(1 << 3 | 1 << 32, &[0x80, 0x60]);
        assert!(p.key_down(3) && p.key_down(32) && !p.key_down(4) && !p.key_down(64));
        assert_eq!((p.pot(0), p.pot(1)), (Some(0x80), Some(0x60)));
    }
}

#[cfg(test)]
mod touch_tests {
    use super::*;

    #[test]
    fn a_tap_between_two_frames_still_counts_one_press() {
        let w = PointerWord::default();
        let down = touch_word(&w, Some((400, 240)));
        let up = touch_word(&down, None);
        assert_eq!((up.x, up.y, up.down, up.presses), (400, 240, false, 1));
        assert!(up.present && up.touch);
    }

    #[test]
    fn a_finger_held_and_moved_is_one_press_that_follows_it() {
        let w = touch_word(&PointerWord::default(), Some((10, 20)));
        let w = touch_word(&w, Some((30, 40)));
        assert_eq!((w.x, w.y, w.down, w.presses), (30, 40, true, 1));
    }

    #[test]
    fn touch_and_a_remote_pointer_share_one_press_count() {
        let w = pointer_line(&PointerWord::default(), "pointer 5 5 down").unwrap();
        let w = pointer_line(&w, "pointer 5 5 up").unwrap();
        let w = touch_word(&w, Some((7, 7)));
        assert_eq!(w.presses, 2);
    }
}
