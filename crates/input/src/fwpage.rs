//! The picker's firmware page on the Pi 4's touchscreen (hv's picker.rs):
//! per radio, the raw flash images on the USB stick that fit it, and Undo
//! (agreed 24 Nov 2026).
//!
//! ```text
//!  [ IC-7300 ][ IC-9700 ][ IC-705 ]                    [ Back ]
//!  Runs: 7300 update, saved 24 Nov            (what the radio starts on)
//!  Undo puts back: the image's own flash
//!  [ ic7300-patched.bin             8 MB ]                [ ^ ]
//!  [ another.bin                    8 MB ]
//!  [                                     ]                [ v ]
//!  [                                     ]
//!  [ Undo firmware ]   10 update files: the radio's SET > SD Card menu
//!  footer: what happened, or "tap again to ..."
//! ```
//!
//! An update file (.dat) needs nothing here: the radio's SD card is made
//! from the stick when the radio starts, and the radio's own
//! updater runs from there. Loading an image and Undo both replace what the radio starts
//! on, so each takes two taps on the same button within
//! [`CONFIRM_MS`], as the radio's back key does; anything else tapped in
//! between disarms it.
//!
//! Layout and gestures only, as tiles.rs: no drawing, no hardware.

use crate::flat::Rect;
use crate::share::PointerWord;

/// Rows of images shown at once; more scroll.
pub const ROWS: usize = 4;
/// The two taps of a destructive button, at most this far apart.
pub const CONFIRM_MS: u64 = 4000;

/// Where everything goes on a display `w` x `h`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub tabs: [Rect; 3],
    pub back: Rect,
    /// Two lines: what the radio runs, and what Undo would put back.
    pub status: [Rect; 2],
    pub rows: [Rect; ROWS],
    pub up: Rect,
    pub down: Rect,
    pub undo: Rect,
    /// Beside Undo: the update files' line.
    pub note: Rect,
    pub footer: Rect,
}

impl Layout {
    /// Proportions chosen on the 800x480 panel and scaled: a 72-pixel
    /// band of tabs, two 32-pixel status lines, four 52-pixel rows, the
    /// Undo button and a footer, everything a finger's width or more.
    pub fn new(display: (u32, u32)) -> Layout {
        let (w, h) = display;
        let s = |v: u32| v * h / 480;
        let gap = s(8);
        let band = s(72);
        let bh = band - 2 * gap;
        let tw = (w - 5 * gap) * 2 / 9;
        let tab = |i: u32| Rect { x: gap + i * (tw + gap), y: gap, w: tw, h: bh };
        let back = Rect { x: w - gap - tw * 3 / 4, y: gap, w: tw * 3 / 4, h: bh };
        let line = s(32);
        let status = [Rect { x: gap, y: band, w: w - 2 * gap, h: line }, Rect { x: gap, y: band + line, w: w - 2 * gap, h: line }];
        let top = band + 2 * line + gap / 2;
        let rh = s(52);
        let arrows = s(88);
        let rw = w - 3 * gap - arrows;
        let rows = core::array::from_fn(|i| Rect { x: gap, y: top + i as u32 * rh, w: rw, h: rh - gap / 2 });
        let list_h = ROWS as u32 * rh - gap / 2;
        let up = Rect { x: w - gap - arrows, y: top, w: arrows, h: list_h / 2 - gap / 2 };
        let down = Rect { x: w - gap - arrows, y: top + list_h / 2 + gap / 2, w: arrows, h: list_h / 2 - gap / 2 };
        let footer = Rect { x: 0, y: h - h / 10, w, h: h / 10 };
        let uy = top + list_h + gap;
        let undo = Rect { x: gap, y: uy, w: w * 3 / 10, h: footer.y - uy - gap / 2 };
        let note = Rect { x: undo.x + undo.w + gap, y: uy, w: w - undo.w - 3 * gap, h: undo.h };
        Layout { tabs: [tab(0), tab(1), tab(2)], back, status, rows, up, down, undo, note, footer }
    }

    pub fn target_at(&self, x: u32, y: u32) -> Option<Target> {
        if let Some(i) = self.tabs.iter().position(|r| r.contains(x, y)) {
            return Some(Target::Tab(i));
        }
        if let Some(i) = self.rows.iter().position(|r| r.contains(x, y)) {
            return Some(Target::Row(i));
        }
        [(self.back, Target::Back), (self.up, Target::Up), (self.down, Target::Down), (self.undo, Target::Undo), (self.note, Target::Install)]
            .into_iter()
            .find(|(r, _)| r.contains(x, y))
            .map(|(_, t)| t)
    }
}

/// What a finger can press on the page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Tab(usize),
    Back,
    /// A row on screen (0 to ROWS - 1), not an image's index.
    Row(usize),
    Up,
    Down,
    Undo,
    Install,
}

/// A button pressed and lifted on itself, as tiles.rs's Chooser does for
/// the tiles: a press that slides off is nothing.
#[derive(Clone, Copy, Debug, Default)]
pub struct Taps {
    presses: u8,
    held: Option<Target>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tap {
    Nothing,
    /// The button drawn pressed changed.
    Pressed(Option<Target>),
    Tapped(Target),
}

impl Taps {
    pub fn new(s: &PointerWord) -> Taps {
        Taps { presses: s.presses, held: None }
    }

    pub fn held(&self) -> Option<Target> {
        self.held
    }

    /// `live(t)`: whether `t` can be pressed now (a greyed button cannot).
    pub fn step(&mut self, l: &Layout, s: &PointerWord, live: impl Fn(Target) -> bool) -> Tap {
        let new_presses = s.presses.wrapping_sub(self.presses);
        self.presses = s.presses;
        if !s.present {
            return Tap::Nothing;
        }
        let at = l.target_at(s.x as u32, s.y as u32).filter(|&t| live(t));
        match (self.held, s.down, new_presses > 0) {
            (None, false, true) => at.map_or(Tap::Nothing, Tap::Tapped),
            (None, true, true) => {
                self.held = at;
                if at.is_some() { Tap::Pressed(at) } else { Tap::Nothing }
            }
            (Some(t), false, _) => {
                self.held = None;
                if at == Some(t) && new_presses == 0 { Tap::Tapped(t) } else { Tap::Pressed(None) }
            }
            (Some(t), true, false) if at != Some(t) => {
                self.held = None;
                Tap::Pressed(None)
            }
            _ => Tap::Nothing,
        }
    }
}

/// Two taps on one destructive button: the first arms it, the second
/// within [`CONFIRM_MS`] on the same thing does it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Confirm {
    armed: Option<(Choice, u64)>,
}

/// What is armed: Undo, or loading image `n` of the radio's list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Choice {
    Undo,
    Load(usize),
}

impl Confirm {
    /// A tap on `c` at `now_ms`: true when it is the confirming one.
    pub fn tap(&mut self, c: Choice, now_ms: u64) -> bool {
        match self.armed {
            Some((a, at)) if a == c && now_ms.saturating_sub(at) <= CONFIRM_MS => {
                self.armed = None;
                true
            }
            _ => {
                self.armed = Some((c, now_ms));
                false
            }
        }
    }

    /// What is armed now, if its time has not run out.
    pub fn armed(&self, now_ms: u64) -> Option<Choice> {
        self.armed.filter(|&(_, at)| now_ms.saturating_sub(at) <= CONFIRM_MS).map(|(c, _)| c)
    }

    /// Anything else was tapped.
    pub fn disarm(&mut self) {
        self.armed = None;
    }
}

/// The first image shown when `first` is the top row and `n` images
/// exist, after Up or Down: a page at a time, never past either end.
pub fn scroll(first: usize, n: usize, down: bool) -> usize {
    if down {
        if first + ROWS < n { first + ROWS } else { first }
    } else {
        first.saturating_sub(ROWS)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::share::touch_word;

    fn centre(r: Rect) -> Option<(u16, u16)> {
        Some(((r.x + r.w / 2) as u16, (r.y + r.h / 2) as u16))
    }

    #[test]
    fn everything_fits_the_panel_without_overlap_and_big_enough_for_a_finger() {
        for d in [(800, 480), (1920, 1080)] {
            let l = Layout::new(d);
            let mut all = vec![l.back, l.up, l.down, l.undo, l.footer, l.status[0], l.status[1], l.note];
            all.extend(l.tabs);
            all.extend(l.rows);
            for (i, a) in all.iter().enumerate() {
                assert!(a.x + a.w <= d.0 && a.y + a.h <= d.1, "{d:?} {i} {a:?}");
                for b in &all[i + 1..] {
                    let apart = a.x + a.w <= b.x || b.x + b.w <= a.x || a.y + a.h <= b.y || b.y + b.h <= a.y;
                    assert!(apart, "{d:?} {a:?} {b:?}");
                }
            }
        }
        // About 7 mm or more on the 7-inch panel (6.6 px a mm).
        let l = Layout::new((800, 480));
        for r in [l.back, l.up, l.down, l.undo, l.tabs[0], l.rows[0]] {
            assert!(r.h >= 44 && r.w >= 80, "{r:?}");
        }
    }

    #[test]
    fn a_button_is_tapped_when_lifted_on_itself_and_greyed_ones_never() {
        let l = Layout::new((800, 480));
        let mut t = Taps::default();
        let w = touch_word(&PointerWord::default(), centre(l.rows[2]));
        assert_eq!(t.step(&l, &w, |_| true), Tap::Pressed(Some(Target::Row(2))));
        let w = touch_word(&w, None);
        assert_eq!(t.step(&l, &w, |_| true), Tap::Tapped(Target::Row(2)));
        // Undo greyed (nothing to undo): its tap is nothing.
        let w = touch_word(&touch_word(&w, centre(l.undo)), None);
        assert_eq!(t.step(&l, &w, |x| x != Target::Undo), Tap::Nothing);
        let w = touch_word(&w, centre(l.note));
        assert_eq!(t.step(&l, &w, |_| true), Tap::Pressed(Some(Target::Install)));
        let w = touch_word(&w, None);
        assert_eq!(t.step(&l, &w, |_| true), Tap::Tapped(Target::Install));
        // Slid from a tab to Back: nothing chosen.
        let w = touch_word(&w, centre(l.tabs[1]));
        assert_eq!(t.step(&l, &w, |_| true), Tap::Pressed(Some(Target::Tab(1))));
        let w = touch_word(&w, centre(l.back));
        assert_eq!(t.step(&l, &w, |_| true), Tap::Pressed(None));
        let w = touch_word(&w, None);
        assert_eq!(t.step(&l, &w, |_| true), Tap::Nothing);
    }

    #[test]
    fn a_destructive_choice_needs_a_second_tap_on_the_same_thing_in_time() {
        let mut c = Confirm::default();
        assert!(!c.tap(Choice::Load(3), 1000));
        assert_eq!(c.armed(2000), Some(Choice::Load(3)));
        assert!(c.tap(Choice::Load(3), 4999), "within four seconds");
        assert_eq!(c.armed(5000), None);
        // Too late: the second tap arms it again instead.
        assert!(!c.tap(Choice::Undo, 0));
        assert!(!c.tap(Choice::Undo, CONFIRM_MS + 1));
        assert!(c.tap(Choice::Undo, CONFIRM_MS + 2));
        // A different row in between: that one is armed, not done.
        assert!(!c.tap(Choice::Load(0), 10_000));
        assert!(!c.tap(Choice::Load(1), 10_500));
        assert!(c.tap(Choice::Load(1), 11_000));
        // Disarmed by anything else.
        assert!(!c.tap(Choice::Undo, 20_000));
        c.disarm();
        assert!(!c.tap(Choice::Undo, 20_100));
    }

    #[test]
    fn scrolling_goes_a_page_at_a_time_and_stops_at_the_ends() {
        assert_eq!(scroll(0, 3, true), 0, "one page: nowhere to go");
        assert_eq!(scroll(0, 9, true), 4);
        assert_eq!(scroll(4, 9, true), 8);
        assert_eq!(scroll(8, 9, true), 8);
        assert_eq!(scroll(8, 9, false), 4);
        assert_eq!(scroll(0, 9, false), 0);
    }
}
