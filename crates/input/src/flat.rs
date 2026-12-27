//! The flat panel: the radio's LCD large, with a strip of big keys under
//! it, for a display too small to read the 3D radio on.
//!
//! This was chosen on 23 Nov for the Pi 4 with the official 7-inch
//! touchscreen: at 800x480 the whole 3D face is a strip a few hundred
//! pixels high and its lettering is unreadable. The LCD is the radio's
//! own 480x272 at 1.5x (720x408), and touching it is touching the radio's
//! touchscreen; the strip carries the keys the panel's menus need, and the
//! main dial as two arrows. Everything leaves as fpctl lines, the same
//! ones a network client or the 3D gestures send, so core 0 cannot tell
//! a finger here from anything else.
//!
//! This module is the layout and the gestures only, with no drawing and
//! no hardware: hv's panel2d.rs draws what [`Layout`] says and feeds
//! [`Flat::step`] the pointer word once a frame.

use crate::share::PointerWord;

/// A cell of the strip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cell {
    /// An fpctl key: its name, and the label drawn.
    Key(&'static str, &'static str),
    /// The main dial, this many detents a press.
    Dial(i8),
}

/// The IC-7300's strip, left to right.
pub const IC7300_STRIP: [Cell; 7] = [
    Cell::Dial(-1),
    Cell::Key("MENU", "MENU"),
    Cell::Key("FUNCTION", "FUNC"),
    Cell::Key("M_SCOPE", "SCOPE"),
    Cell::Key("QUICK", "QUICK"),
    Cell::Key("EXIT", "EXIT"),
    Cell::Dial(1),
];

/// The IC-9700's strip: the same five keys, which its front panel has
/// under the same names (radios/ic9700 fpctl.rs), and MAIN_DIAL. Its
/// menus are the 7300's family's, so a finger that knows one strip knows
/// the other; the SUB dial and the band keys stay on the LCD's own
/// touch screen, as on the radio.
pub const IC9700_STRIP: [Cell; 7] = IC7300_STRIP;

/// The IC-705's strip: again MENU, FUNCTION, M.SCOPE, QUICK and EXIT
/// (radios/ic705 fpctl.rs has all five) and its MAIN_DIAL. The 705's
/// own front has fewer keys than the 7300's, and these five are the ones
/// its touch menus lean on.
pub const IC705_STRIP: [Cell; 7] = IC7300_STRIP;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rect {
    pub x: u32,
    pub y: u32,
    pub w: u32,
    pub h: u32,
}

impl Rect {
    pub fn contains(&self, x: u32, y: u32) -> bool {
        x >= self.x && y >= self.y && x < self.x + self.w && y < self.y + self.h
    }
}

/// Where everything goes on a display `w` x `h`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub display: (u32, u32),
    /// The radio's LCD in its own pixels.
    pub lcd_px: (u32, u32),
    /// Where the LCD is drawn, scaled.
    pub lcd: Rect,
    /// The strip, divided evenly between the cells.
    pub strip: Rect,
    pub cells: usize,
}

impl Layout {
    /// The strip is 3/20 of the height (72 at 480); the LCD takes the
    /// largest size that keeps its shape *on the glass* in what is left,
    /// centred across. `pixel` is the display's pixel width : height in
    /// any units: the official 7-inch panel's are not square (800x480 over
    /// 154.1 x 85.9 mm, 1930 : 1790), and scaling the LCD alike in both
    /// directions drew the radio's square-pixelled screen 8% too wide
    /// (23 Nov: "is the radio display stretched?").
    pub fn new(display: (u32, u32), lcd_px: (u32, u32), cells: usize, pixel: (u32, u32)) -> Layout {
        let (w, h) = display;
        let strip_h = h * 3 / 20;
        let room = h - strip_h;
        // Display pixels across for each one down that keep the LCD's shape.
        let across = |lh: u32| (lh as u64 * lcd_px.0 as u64 * pixel.1 as u64 / (lcd_px.1 as u64 * pixel.0 as u64)) as u32;
        let mut lh = room;
        let mut lw = across(lh);
        if lw > w {
            lw = w;
            lh = (w as u64 * lcd_px.1 as u64 * pixel.0 as u64 / (lcd_px.0 as u64 * pixel.1 as u64)) as u32;
        }
        Layout {
            display,
            lcd_px,
            lcd: Rect { x: (w - lw) / 2, y: 0, w: lw, h: lh },
            strip: Rect { x: 0, y: h - strip_h, w, h: strip_h },
            cells: cells.max(1),
        }
    }

    /// The same, but the LCD drawn at `size` display pixels (centred in the
    /// room above the strip, never larger than it): the request was for the
    /// radio's screen at its own size on the 7-inch panel (23 Nov).
    pub fn sized(display: (u32, u32), lcd_px: (u32, u32), cells: usize, size: (u32, u32)) -> Layout {
        let mut l = Layout::new(display, lcd_px, cells, (1, 1));
        let room = l.strip.y;
        let (w, h) = (size.0.min(display.0), size.1.min(room));
        l.lcd = Rect { x: (display.0 - w) / 2, y: (room - h) / 2, w, h };
        l
    }

    /// The same with no strip: what the panel shows while a stream
    /// controller is plugged in and its keys are the strip's (input::deck).
    /// The LCD keeps its size and is centred in the whole height; nothing
    /// is a cell, so every touch below it goes nowhere.
    pub fn without_strip(&self) -> Layout {
        let h = self.display.1;
        let mut l = *self;
        l.strip = Rect { x: 0, y: h, w: self.display.0, h: 0 };
        l.lcd.y = (h - l.lcd.h.min(h)) / 2;
        l
    }

    /// The IC-7300's own LCD (4.3 inches, 95.04 x 53.86 mm) on the 7-inch
    /// panel's pixels (0.19262 x 0.17896 mm): its real size, to the pixel.
    /// The IC-9700 and IC-705 have the same 4.3-inch 480x272 panel, so
    /// this is their real size too.
    pub const IC7300_ON_SEVEN_INCH: (u32, u32) = (493, 301);

    /// Whether the LCD fills the whole panel, so keys must sit over it.
    pub fn full_screen(&self) -> bool {
        self.lcd.x == 0 && self.lcd.y == 0 && self.lcd.w == self.display.0 && self.lcd.h == self.display.1
    }

    /// The "back to the radios" key: a square at the top left, in the
    /// black margin beside the LCD (23 Nov: top left), a sixth of
    /// the display's height and never into the LCD. None when there is
    /// no margin wide enough for a finger (40 pixels). Over an LCD that
    /// fills the panel, bottom left on the picture (`full_screen`).
    pub fn back(&self) -> Option<Rect> {
        let gap = 8;
        if self.full_screen() {
            // No margin beside an LCD that fills the panel (the IC-7610):
            // the key sits over the radio's picture, bottom left, where its
            // operate screen has nothing (below the soft-key column).
            let side = 48;
            return Some(Rect { x: gap, y: self.display.1 - gap - side, w: side, h: side });
        }
        let side = (self.display.1 / 6).min(self.lcd.x.saturating_sub(2 * gap));
        (side >= 40).then_some(Rect { x: gap, y: gap, w: side, h: side })
    }

    /// Where the back key's "tap again" prompt goes: above the LCD, right
    /// of the key, when there is a band above it tall enough for a line
    /// of text (the 7-inch panel's real-size layout has 53 pixels); else
    /// under the key, in the margin. Over a full-screen LCD there is
    /// neither, so it is a band of one line just above the key, across
    /// the panel, there only while the key waits for its second tap: right
    /// of the key there is not room for the prompt's line in the panel's
    /// 16-pixel lettering beside the I/Q key.
    pub fn back_prompt(&self) -> Option<Rect> {
        let b = self.back()?;
        if self.full_screen() {
            let (gap, h) = (8, 40);
            return Some(Rect { x: b.x, y: b.y.saturating_sub(gap + h), w: self.display.0 - 2 * b.x, h });
        }
        Some(if self.lcd.y >= 40 {
            let x = b.x + b.w + 8;
            Rect { x, y: 0, w: self.display.0.saturating_sub(x), h: self.lcd.y }
        } else {
            Rect { x: 0, y: b.y + b.h + 8, w: self.lcd.x, h: self.strip.y.saturating_sub(b.y + b.h + 8) }
        })
    }

    /// The USB I/Q key (hv's `deck` builds): top right, or bottom right
    /// over an LCD that fills the panel, where it is hidden until asked
    /// for ([`Corners`]).
    pub fn iq_key(&self) -> Rect {
        let (w, h) = (112, 48);
        let y = if self.full_screen() { self.display.1 - h } else { 0 };
        Rect { x: self.display.0 - w, y, w, h }
    }

    /// The official 7-inch DSI panel's pixel shape, width : height.
    pub const SEVEN_INCH_PIXEL: (u32, u32) = (1930, 1790);

    pub fn cell_rect(&self, i: usize) -> Rect {
        let x0 = self.strip.w * i as u32 / self.cells as u32;
        let x1 = self.strip.w * (i as u32 + 1) / self.cells as u32;
        Rect { x: self.strip.x + x0, y: self.strip.y, w: x1 - x0, h: self.strip.h }
    }

    /// A display point on the LCD, as the LCD's own pixel.
    pub fn to_lcd(&self, x: u32, y: u32) -> Option<(u32, u32)> {
        self.lcd.contains(x, y).then(|| {
            ((x - self.lcd.x) * self.lcd_px.0 / self.lcd.w, (y - self.lcd.y) * self.lcd_px.1 / self.lcd.h)
        })
    }

    pub fn cell_at(&self, x: u32, y: u32) -> Option<usize> {
        self.strip.contains(x, y).then(|| (0..self.cells).find(|&i| self.cell_rect(i).contains(x, y))).flatten()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Held {
    Nothing,
    Lcd((u32, u32)),
    Cell(usize),
}

/// Holding a dial arrow repeats after this long, then every REPEAT_MS.
const REPEAT_AFTER_MS: u64 = 400;
const REPEAT_MS: u64 = 100;

/// The gestures: pointer samples in, fpctl lines out.
pub struct Flat {
    pub layout: Layout,
    strip: &'static [Cell],
    held: Held,
    presses: u8,
    next_repeat: u64,
}

impl Flat {
    pub fn new(layout: Layout, strip: &'static [Cell]) -> Flat {
        Flat { layout, strip, held: Held::Nothing, presses: 0, next_repeat: 0 }
    }

    /// A sample the gestures must not act on (the back key's): taken only
    /// to keep the count of presses, so the next sample is not read as a
    /// tap that happened between the two.
    pub fn skip(&mut self, s: &PointerWord) {
        self.presses = s.presses;
    }

    /// A press held back by [`Corners`] and found not to be its long
    /// press (the finger moved): the radio gets it now, where it began,
    /// and the following samples carry on from there as usual.
    pub fn press_at(&mut self, x: u32, y: u32, now_ms: u64, emit: &mut impl FnMut(&[u8]) -> bool) {
        if self.held == Held::Nothing {
            self.down(x, y, now_ms, emit);
        }
    }

    /// A press held back by [`Corners`] that lifted before it was a long
    /// press: the radio gets it as the tap it was.
    pub fn tap_at(&mut self, x: u32, y: u32, emit: &mut impl FnMut(&[u8]) -> bool) {
        if self.held == Held::Nothing {
            self.tap(x, y, emit);
        }
    }

    /// The cell drawn pressed, if any.
    pub fn pressed(&self) -> Option<usize> {
        match self.held {
            Held::Cell(i) => Some(i),
            _ => None,
        }
    }

    /// One frame's sample. `emit` takes each line (without its newline)
    /// and says whether it was taken.
    pub fn step(&mut self, s: &PointerWord, now_ms: u64, emit: &mut impl FnMut(&[u8]) -> bool) {
        let new_presses = s.presses.wrapping_sub(self.presses);
        self.presses = s.presses;
        let (x, y) = (s.x as u32, s.y as u32);
        if !s.present {
            return;
        }
        // A whole tap (down and up) between two samples: the word counted
        // it, but this sample sees the finger already up.
        if !s.down && new_presses > 0 && self.held == Held::Nothing {
            self.tap(x, y, emit);
            return;
        }
        match (self.held, s.down) {
            (Held::Nothing, true) => self.down(x, y, now_ms, emit),
            (Held::Lcd(at), true) => {
                if let Some(p) = self.layout.to_lcd(x, y).filter(|&p| p != at) {
                    self.held = Held::Lcd(p);
                    line(emit, format_args!("touch {} {}", p.0, p.1));
                }
            }
            (Held::Cell(i), true) => {
                if let Cell::Dial(n) = self.strip[i]
                    && now_ms >= self.next_repeat {
                    self.next_repeat = now_ms + REPEAT_MS;
                    line(emit, format_args!("enc MAIN_DIAL {n}"));
                }
            }
            (Held::Lcd(_), false) => {
                self.held = Held::Nothing;
                line(emit, format_args!("release"));
            }
            (Held::Cell(i), false) => {
                self.held = Held::Nothing;
                if let Cell::Key(name, _) = self.strip[i] {
                    line(emit, format_args!("key {name} 0"));
                }
            }
            (Held::Nothing, false) => {}
        }
    }

    fn down(&mut self, x: u32, y: u32, now_ms: u64, emit: &mut impl FnMut(&[u8]) -> bool) {
        if let Some(p) = self.layout.to_lcd(x, y) {
            self.held = Held::Lcd(p);
            line(emit, format_args!("touch {} {}", p.0, p.1));
        } else if let Some(i) = self.layout.cell_at(x, y) {
            self.held = Held::Cell(i);
            match self.strip[i] {
                Cell::Key(name, _) => line(emit, format_args!("key {name} 1")),
                Cell::Dial(n) => {
                    self.next_repeat = now_ms + REPEAT_AFTER_MS;
                    line(emit, format_args!("enc MAIN_DIAL {n}"));
                }
            }
        }
    }

    fn tap(&mut self, x: u32, y: u32, emit: &mut impl FnMut(&[u8]) -> bool) {
        if let Some(p) = self.layout.to_lcd(x, y) {
            line(emit, format_args!("tap {} {}", p.0, p.1));
        } else if let Some(i) = self.layout.cell_at(x, y) {
            match self.strip[i] {
                Cell::Key(name, _) => line(emit, format_args!("press {name}")),
                Cell::Dial(n) => line(emit, format_args!("enc MAIN_DIAL {n}")),
            }
        }
    }
}

fn line(emit: &mut impl FnMut(&[u8]) -> bool, args: core::fmt::Arguments) {
    struct B([u8; 48], usize);
    impl core::fmt::Write for B {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let e = self.1 + s.len();
            if e > self.0.len() {
                return Err(core::fmt::Error);
            }
            self.0[self.1..e].copy_from_slice(s.as_bytes());
            self.1 = e;
            Ok(())
        }
    }
    let mut b = B([0; 48], 0);
    if core::fmt::Write::write_fmt(&mut b, args).is_ok() {
        emit(&b.0[..b.1]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::share::touch_word;

    fn run(f: &mut Flat, w: &PointerWord, t: u64) -> Vec<String> {
        let mut out = Vec::new();
        f.step(w, t, &mut |l| {
            out.push(String::from_utf8(l.to_vec()).unwrap());
            true
        });
        out
    }

    fn flat() -> Flat {
        Flat::new(Layout::new((800, 480), (480, 272), IC7300_STRIP.len(), (1, 1)), &IC7300_STRIP)
    }

    #[test]
    fn without_the_strip_the_lcd_keeps_its_size_centred_and_no_touch_is_a_key() {
        let with = Layout::sized((800, 480), (480, 272), 7, Layout::IC7300_ON_SEVEN_INCH);
        let bare = with.without_strip();
        assert_eq!((bare.lcd.w, bare.lcd.h, bare.lcd.x), (with.lcd.w, with.lcd.h, with.lcd.x));
        assert_eq!(bare.lcd.y, (480 - with.lcd.h) / 2);
        for y in (0..480).step_by(7) {
            for x in (0..800).step_by(9) {
                assert_eq!(bare.cell_at(x, y), None, "{x},{y}");
            }
        }
        // A touch on the LCD lands on the same LCD pixel in both, relative
        // to where the LCD now is.
        let p = (with.lcd.x + 100, with.lcd.y + 50);
        assert_eq!(bare.to_lcd(p.0, p.1 - with.lcd.y + bare.lcd.y), with.to_lcd(p.0, p.1));
        // Where a strip key was is now nothing.
        let mut f = Flat::new(bare, &IC7300_STRIP);
        let mut lines = Vec::new();
        let cell = with.cell_rect(1);
        f.step(&touch_word(&PointerWord::default(), Some(((cell.x + 5) as u16, (cell.y + 5) as u16))), 0, &mut |l| {
            lines.push(l.to_vec());
            true
        });
        assert!(lines.is_empty(), "{lines:?}");
    }

    #[test]
    fn the_seven_inch_panel_shows_the_lcd_at_one_and_a_half() {
        let l = Layout::new((800, 480), (480, 272), 7, (1, 1));
        assert_eq!(l.lcd, Rect { x: 40, y: 0, w: 720, h: 408 });
        assert_eq!(l.strip, Rect { x: 0, y: 408, w: 800, h: 72 });
        // The cells tile the strip with no gap.
        assert_eq!(l.cell_rect(0).x, 0);
        assert_eq!(l.cell_rect(6).x + l.cell_rect(6).w, 800);
        assert_eq!(l.to_lcd(40, 0), Some((0, 0)));
        assert_eq!(l.to_lcd(759, 407), Some((479, 271)));
        assert_eq!(l.to_lcd(39, 10), None);
    }

    #[test]
    fn on_the_seven_inch_glass_the_lcd_keeps_its_shape() {
        let l = Layout::new((800, 480), (480, 272), 7, Layout::SEVEN_INCH_PIXEL);
        assert_eq!((l.lcd.w, l.lcd.h), (667, 408));
        assert_eq!(l.lcd.x, (800 - 667) / 2);
        // The drawn size in millimetres has the radio LCD's 480:272.
        let (mm_w, mm_h) = (l.lcd.w as f64 * 0.19262, l.lcd.h as f64 * 0.17896);
        assert!((mm_w / mm_h - 480.0 / 272.0).abs() < 0.01, "{mm_w} x {mm_h}");
        // Corners still map to the LCD's corner pixels.
        assert_eq!(l.to_lcd(l.lcd.x, 0), Some((0, 0)));
        assert_eq!(l.to_lcd(l.lcd.x + l.lcd.w - 1, l.lcd.h - 1), Some((479, 271)));
    }

    #[test]
    fn the_7300s_lcd_at_its_real_size_on_the_seven_inch_panel() {
        let l = Layout::sized((800, 480), (480, 272), 7, Layout::IC7300_ON_SEVEN_INCH);
        assert_eq!(l.lcd, Rect { x: 153, y: 53, w: 493, h: 301 });
        let (mm_w, mm_h) = (l.lcd.w as f64 * 0.19262, l.lcd.h as f64 * 0.17896);
        assert!((mm_w - 95.04).abs() < 0.2 && (mm_h - 53.86).abs() < 0.2, "{mm_w} x {mm_h}");
        assert_eq!(l.to_lcd(153, 53), Some((0, 0)));
        assert_eq!(l.to_lcd(153 + 492, 53 + 300), Some((479, 271)));
        assert_eq!(l.to_lcd(152, 100), None);
    }

    #[test]
    fn a_finger_on_the_lcd_is_the_radios_touch_and_follows_then_releases() {
        let mut f = flat();
        let w = touch_word(&PointerWord::default(), Some((40 + 150, 30)));
        assert_eq!(run(&mut f, &w, 0), ["touch 100 20"]);
        let w = touch_word(&w, Some((40 + 300, 30)));
        assert_eq!(run(&mut f, &w, 16), ["touch 200 20"]);
        assert!(run(&mut f, &w, 32).is_empty(), "no line while it stays put");
        let w = touch_word(&w, None);
        assert_eq!(run(&mut f, &w, 48), ["release"]);
    }

    #[test]
    fn a_key_goes_down_and_up_with_the_finger() {
        let mut f = flat();
        let menu = f.layout.cell_rect(1);
        let w = touch_word(&PointerWord::default(), Some(((menu.x + 10) as u16, (menu.y + 10) as u16)));
        assert_eq!(run(&mut f, &w, 0), ["key MENU 1"]);
        assert_eq!(f.pressed(), Some(1));
        let w = touch_word(&w, None);
        assert_eq!(run(&mut f, &w, 50), ["key MENU 0"]);
        assert_eq!(f.pressed(), None);
    }

    #[test]
    fn a_tap_missed_between_frames_still_arrives() {
        let mut f = flat();
        let exit = f.layout.cell_rect(5);
        let at = Some(((exit.x + 5) as u16, (exit.y + 5) as u16));
        let w = touch_word(&touch_word(&PointerWord::default(), at), None);
        assert_eq!(run(&mut f, &w, 0), ["press EXIT"]);
        let w = touch_word(&touch_word(&w, Some((440, 200))), None);
        assert_eq!(run(&mut f, &w, 16), ["tap 266 133"]);
    }

    #[test]
    fn holding_a_dial_arrow_repeats() {
        let mut f = flat();
        let right = f.layout.cell_rect(6);
        let w = touch_word(&PointerWord::default(), Some(((right.x + 5) as u16, (right.y + 5) as u16)));
        assert_eq!(run(&mut f, &w, 0), ["enc MAIN_DIAL 1"]);
        assert!(run(&mut f, &w, 200).is_empty());
        assert_eq!(run(&mut f, &w, 400), ["enc MAIN_DIAL 1"]);
        assert!(run(&mut f, &w, 450).is_empty());
        assert_eq!(run(&mut f, &w, 500), ["enc MAIN_DIAL 1"]);
        let w = touch_word(&w, None);
        assert!(run(&mut f, &w, 520).is_empty(), "the dial has no up");
    }
}

/// The keys over a full-screen LCD: the back key bottom left and the USB
/// I/Q key bottom right, hidden until a long press in their corner.
///
/// 25 Nov: the IC-7610 draws its own content in those corners in
/// some views (another row of its menus), so keys that stayed there
/// would cover the radio. Hidden, the LCD is drawn and touched everywhere
/// as if they did not exist. A press in a corner held still for
/// [`Corners::HOLD_MS`] shows that corner's key; it goes again after
/// [`Corners::SHOW_MS`] with no touch on it, and the LCD repaints there.
///
/// A press in a hidden key's corner is held back from the radio until it
/// is decided, so the long press that shows a key never reaches the
/// radio: lifted sooner it goes to the radio as a tap ([`Flat::tap_at`]),
/// moved further than [`Corners::SLOP_PX`] it goes as a press where it
/// began and follows the finger from there ([`Flat::press_at`]). The
/// cost: a touch in a corner reaches the radio when it lifts, not when it
/// lands, and the radio's own press-and-hold cannot be had there. Sending
/// the press at once and cancelling it later was the other way, but the
/// radio would act on the press, and fpctl has no way to take one back.
///
/// Outside a full-screen layout this does nothing: the keys are always
/// shown (where they exist) and every sample passes.
pub struct Corners {
    full: bool,
    keys: [Option<Rect>; 2],
    zones: [Option<Rect>; 2],
    /// When each shown key goes; None while it is hidden.
    until: [Option<u64>; 2],
    presses: u8,
    hold: Hold,
}

/// One of the [`Corners`] keys.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Corner {
    Back = 0,
    Iq = 1,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Hold {
    Nothing,
    /// A press in a hidden key's corner, not yet a tap, a drag or the
    /// long press: where and when it landed.
    Deciding(usize, (u32, u32), u64),
    /// The long press that showed this key, the corners' until it lifts;
    /// the key stays while it is held.
    Shown(usize),
}

/// What the caller does with a sample after [`Corners::step`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// As if there were no corners: the shown keys and the radio's
    /// gestures see it as usual.
    Pass,
    /// The corners' own: nothing else sees it ([`Flat::skip`]).
    Held,
    /// The held press was a tap: give the radio a tap there
    /// ([`Flat::tap_at`]), and nothing else this sample.
    Tap(u32, u32),
    /// The held press moved: give the radio a press there
    /// ([`Flat::press_at`]), then this sample as usual.
    Press(u32, u32),
}

impl Corners {
    /// Long enough that no tap is one, short enough not to feel stuck.
    pub const HOLD_MS: u64 = 800;
    /// A finger held still on glass wanders a few pixels.
    pub const SLOP_PX: u32 = 10;
    /// As long as the back key waits for its second tap
    /// ([`Back::CONFIRM_MS`]), so the two go together.
    pub const SHOW_MS: u64 = 4000;

    /// The keys `l` has: the back key when `back`, the I/Q key when `iq`
    /// (each only in the builds that have it).
    pub fn new(l: &Layout, back: bool, iq: bool) -> Corners {
        let full = l.full_screen();
        let keys = [l.back().filter(|_| back), iq.then(|| l.iq_key())];
        // Each key's corner runs from the key out to the panel's edges, so
        // a finger that finds the corner by feel finds the zone.
        let zone = |k: Rect| {
            let left = k.x + k.w / 2 < l.display.0 / 2;
            let (x0, x1) = if left { (0, k.x + k.w) } else { (k.x, l.display.0) };
            Rect { x: x0, y: k.y, w: x1 - x0, h: l.display.1 - k.y }
        };
        let zones = if full { keys.map(|k| k.map(zone)) } else { [None, None] };
        Corners { full, keys, zones, until: [None, None], presses: 0, hold: Hold::Nothing }
    }

    /// Whether `c`'s key is there to draw and to touch.
    pub fn shown(&self, c: Corner) -> bool {
        self.showing(c).is_some()
    }

    /// `c`'s key while it is shown.
    pub fn showing(&self, c: Corner) -> Option<Rect> {
        let i = c as usize;
        if self.full && self.until[i].is_none() {
            return None;
        }
        self.keys[i]
    }

    /// A sample the corners must not act on (taken while a page covers
    /// the panel, or the screen is waking): kept only for the count of
    /// presses, as [`Flat::skip`].
    pub fn skip(&mut self, s: &PointerWord) {
        self.presses = s.presses;
        self.hold = Hold::Nothing;
    }

    /// One frame's sample.
    pub fn step(&mut self, s: &PointerWord, now_ms: u64) -> Verdict {
        let new_presses = s.presses.wrapping_sub(self.presses);
        self.presses = s.presses;
        if !self.full || !s.present {
            return Verdict::Pass;
        }
        let (x, y) = (s.x as u32, s.y as u32);
        let on = |r: Option<Rect>| r.is_some_and(|r| r.contains(x, y));
        // A touch on a shown key keeps it; none for SHOW_MS hides it.
        for i in 0..2 {
            if let Some(t) = self.until[i] {
                if (s.down || new_presses > 0) && on(self.keys[i]) {
                    self.until[i] = Some(now_ms + Self::SHOW_MS);
                } else if now_ms >= t {
                    self.until[i] = None;
                }
            }
        }
        match self.hold {
            Hold::Shown(i) if new_presses == 0 => {
                if s.down {
                    self.until[i] = Some(now_ms + Self::SHOW_MS);
                } else {
                    self.hold = Hold::Nothing;
                }
                return Verdict::Held;
            }
            Hold::Deciding(i, at, since) if new_presses == 0 => {
                if !s.down {
                    self.hold = Hold::Nothing;
                    return Verdict::Tap(at.0, at.1);
                }
                if x.abs_diff(at.0).max(y.abs_diff(at.1)) > Self::SLOP_PX {
                    self.hold = Hold::Nothing;
                    return Verdict::Press(at.0, at.1);
                }
                if now_ms.saturating_sub(since) >= Self::HOLD_MS {
                    self.hold = Hold::Shown(i);
                    self.until[i] = Some(now_ms + Self::SHOW_MS);
                }
                return Verdict::Held;
            }
            // Lifted and pressed again between two samples: the held press
            // is dropped and the new one judged afresh. Two touches inside
            // one frame (33 ms) are not a finger's.
            _ => self.hold = Hold::Nothing,
        }
        if new_presses > 0 && s.down
            && let Some(i) = (0..2).find(|&i| self.until[i].is_none() && on(self.zones[i])) {
            self.hold = Hold::Deciding(i, (x, y), now_ms);
            return Verdict::Held;
        }
        // A whole tap between two samples cannot be a long press: it passes.
        Verdict::Pass
    }
}

#[cfg(test)]
mod corner_tests {
    use super::*;
    use crate::share::touch_word;

    /// The IC-7610's: its 800x480 LCD filling the 800x480 panel, no strip
    /// (as hv's panel2d builds it).
    fn full() -> Layout {
        let mut l = Layout::new((800, 480), (800, 480), 0, (1, 1)).without_strip();
        l.lcd = Rect { x: 0, y: 0, w: 800, h: 480 };
        l
    }

    /// The corners, the back key and the radio's gestures wired as
    /// panel2d wires them; `lines` is what reached the radio.
    struct Rig {
        c: Corners,
        back: Back,
        flat: Flat,
        lines: Vec<String>,
        w: PointerWord,
    }

    impl Rig {
        fn new(l: Layout, back: bool, iq: bool) -> Rig {
            let b = Back::new(l.back().unwrap_or(Rect { x: 0, y: 0, w: 0, h: 0 }));
            Rig { c: Corners::new(&l, back, iq), back: b, flat: Flat::new(l, &[]), lines: Vec::new(), w: PointerWord::default() }
        }

        fn at(&mut self, finger: Option<(u16, u16)>, t: u64) -> (Verdict, BackStep) {
            self.w = touch_word(&self.w, finger);
            self.feed(t)
        }

        /// A whole tap between two samples.
        fn tap(&mut self, p: (u16, u16), t: u64) -> (Verdict, BackStep) {
            self.w = touch_word(&touch_word(&self.w, Some(p)), None);
            self.feed(t)
        }

        fn feed(&mut self, t: u64) -> (Verdict, BackStep) {
            let w = self.w;
            let v = self.c.step(&w, t);
            let lines = &mut self.lines;
            let mut emit = |l: &[u8]| {
                lines.push(String::from_utf8(l.to_vec()).unwrap());
                true
            };
            let pass = matches!(v, Verdict::Pass | Verdict::Press(..));
            let (mut step, mut mine) = (BackStep::Idle, false);
            if pass && self.c.shown(Corner::Back) {
                (step, mine) = self.back.step(&w, t);
            } else {
                self.back.skip(&w);
            }
            match v {
                Verdict::Tap(x, y) => self.flat.tap_at(x, y, &mut emit),
                Verdict::Press(x, y) => self.flat.press_at(x, y, t, &mut emit),
                _ => {}
            }
            if pass && !mine {
                self.flat.step(&w, t, &mut emit);
            } else {
                self.flat.skip(&w);
            }
            (v, step)
        }
    }

    const BL: (u16, u16) = (20, 460);
    const BR: (u16, u16) = (780, 460);

    #[test]
    fn the_keys_sit_in_the_bottom_corners_hidden() {
        let l = full();
        assert!(l.full_screen());
        assert_eq!(l.back(), Some(Rect { x: 8, y: 424, w: 48, h: 48 }));
        assert_eq!(l.iq_key(), Rect { x: 688, y: 432, w: 112, h: 48 });
        let c = Corners::new(&l, true, true);
        assert_eq!((c.showing(Corner::Back), c.showing(Corner::Iq)), (None, None));
        // The prompt is one line above the back key, clear of the I/Q key.
        let p = l.back_prompt().unwrap();
        assert!(p.y + p.h <= 424 && p.h >= 32 && p.w >= 39 * 16, "{p:?}");
        assert!(p.y + p.h <= l.iq_key().y);
    }

    #[test]
    fn a_long_press_in_a_corner_shows_its_key_and_none_of_it_reaches_the_radio() {
        let mut r = Rig::new(full(), true, true);
        assert_eq!(r.at(Some(BL), 0).0, Verdict::Held);
        assert_eq!(r.at(Some(BL), 400).0, Verdict::Held);
        assert!(!r.c.shown(Corner::Back));
        r.at(Some(BL), Corners::HOLD_MS - 1);
        assert!(!r.c.shown(Corner::Back), "not before HOLD_MS");
        r.at(Some(BL), Corners::HOLD_MS);
        assert_eq!(r.c.showing(Corner::Back), full().back());
        assert!(!r.c.shown(Corner::Iq), "only that corner's key");
        assert_eq!(r.at(None, 900), (Verdict::Held, BackStep::Idle), "the lift is the corners' too");
        assert!(!r.back.armed(), "the revealing press is not a tap of the key");
        // The other corner gives the I/Q key.
        r.at(Some(BR), 1000);
        r.at(Some(BR), 1000 + Corners::HOLD_MS);
        assert!(r.c.shown(Corner::Iq));
        r.at(None, 1900);
        assert!(r.lines.is_empty(), "{:?}", r.lines);
    }

    #[test]
    fn a_finger_may_wander_a_little_but_a_drag_is_the_radios() {
        let mut r = Rig::new(full(), true, true);
        r.at(Some(BL), 0);
        let s = Corners::SLOP_PX as u16;
        assert_eq!(r.at(Some((BL.0 + s, BL.1 - s)), 300).0, Verdict::Held);
        r.at(Some((BL.0 + s, BL.1 - s)), Corners::HOLD_MS);
        assert!(r.c.shown(Corner::Back));
        r.at(None, 900);
        assert!(r.lines.is_empty());
        // Further than that: the radio gets the press where it began, and
        // the finger from there on.
        let mut r = Rig::new(full(), true, true);
        r.at(Some(BL), 0);
        assert_eq!(r.at(Some((BL.0 + s + 1, BL.1)), 300).0, Verdict::Press(20, 460));
        r.at(Some((BL.0 + s + 1, BL.1)), Corners::HOLD_MS + 100);
        assert!(!r.c.shown(Corner::Back), "a drag shows nothing");
        r.at(None, 1000);
        assert_eq!(r.lines, ["touch 20 460", "touch 31 460", "release"]);
    }

    #[test]
    fn a_shown_key_hides_after_its_time_unless_touched() {
        let mut r = Rig::new(full(), true, true);
        r.at(Some(BR), 0);
        r.at(Some(BR), Corners::HOLD_MS);
        r.at(None, 900);
        let gone = Corners::HOLD_MS + Corners::SHOW_MS;
        r.at(None, gone - 1);
        assert!(r.c.shown(Corner::Iq));
        r.at(None, gone);
        assert!(!r.c.shown(Corner::Iq), "SHOW_MS after the revealing press was last held");
        // A touch on the key starts its time again.
        r.at(Some(BL), 10_000);
        r.at(Some(BL), 10_000 + Corners::HOLD_MS);
        r.at(None, 10_900);
        r.tap((30, 440), 13_000);
        r.at(None, 13_000 + Corners::SHOW_MS - 1);
        assert!(r.c.shown(Corner::Back));
        r.at(None, 13_000 + Corners::SHOW_MS);
        assert!(!r.c.shown(Corner::Back));
        // Hidden again, a tap in its corner is the radio's once more.
        assert_eq!(r.at(Some(BL), 20_000).0, Verdict::Held);
        assert_eq!(r.at(None, 20_100).0, Verdict::Tap(20, 460));
        assert_eq!(r.lines, ["tap 20 460"]);
    }

    #[test]
    fn hidden_keys_let_every_tap_through() {
        let mut r = Rig::new(full(), true, true);
        // A short press in a corner reaches the radio as a tap on lifting.
        r.at(Some(BR), 0);
        assert_eq!(r.at(None, 200).0, Verdict::Tap(780, 460));
        // A whole tap between two samples, in a corner, at once.
        assert_eq!(r.tap(BL, 300).0, Verdict::Pass);
        // Anywhere else, exactly as without the corners.
        assert_eq!(r.at(Some((400, 240)), 400).0, Verdict::Pass);
        r.at(Some((410, 240)), 1400);
        r.at(None, 1500);
        // Just outside the back key's corner.
        r.at(Some((60, 460)), 1600);
        r.at(None, 2600);
        assert_eq!(r.lines, ["tap 780 460", "tap 20 460", "touch 400 240", "touch 410 240", "release", "touch 60 460", "release"]);
        assert!(!r.c.shown(Corner::Back) && !r.c.shown(Corner::Iq));
    }

    #[test]
    fn a_shown_back_key_takes_its_two_taps() {
        let mut r = Rig::new(full(), true, true);
        r.at(Some(BL), 0);
        r.at(Some(BL), Corners::HOLD_MS);
        r.at(None, 900);
        assert_eq!(r.tap((30, 440), 1000).1, BackStep::Armed);
        assert_eq!(r.tap((30, 440), 1500).1, BackStep::Go);
        assert!(r.lines.is_empty(), "{:?}", r.lines);
    }

    #[test]
    fn a_build_without_a_key_has_no_corner_for_it() {
        let mut r = Rig::new(full(), true, false);
        r.at(Some(BR), 0);
        assert_eq!(r.at(Some(BR), Corners::HOLD_MS).0, Verdict::Pass);
        assert!(!r.c.shown(Corner::Iq));
        r.at(None, 900);
        assert_eq!(r.lines, ["touch 780 460", "release"]);
    }

    #[test]
    fn outside_full_screen_nothing_is_held_and_the_keys_stay() {
        let l = Layout::sized((800, 480), (480, 272), 7, Layout::IC7300_ON_SEVEN_INCH);
        assert!(!l.full_screen());
        let mut c = Corners::new(&l, true, true);
        assert_eq!(c.showing(Corner::Back), l.back());
        assert_eq!(c.showing(Corner::Iq), Some(Rect { x: 688, y: 0, w: 112, h: 48 }));
        let mut w = PointerWord::default();
        for (p, t) in [(Some((20, 20)), 0), (Some((20, 20)), 900), (None, 1000), (Some((780, 460)), 1100), (Some((780, 460)), 2000), (None, 2100)] {
            w = touch_word(&w, p);
            assert_eq!(c.step(&w, t), Verdict::Pass);
        }
        assert!(c.shown(Corner::Back) && c.shown(Corner::Iq), "never hidden: {}", 10 * Corners::SHOW_MS);
        assert_eq!(c.step(&w, 10 * Corners::SHOW_MS), Verdict::Pass);
        assert!(c.shown(Corner::Back) && c.shown(Corner::Iq));
        // The key the layout lacks stays lacking.
        let c = Corners::new(&Layout::new((800, 480), (480, 272), 7, (1, 1)), true, true);
        assert!(!c.shown(Corner::Back));
    }
}

/// The screen's sleep: dark after `after_ms` with no touch, woken by the
/// next one, which only wakes it. This was asked for on 23 Nov, worried
/// about a static picture on the unattended 7-inch panel. A touch that
/// lands on a dark screen must not reach the radio (it would press
/// whatever key is under a finger the user cannot see), so the gestures
/// are fed only once the screen is lit and that finger has lifted.
pub struct Sleep {
    pub after_ms: u64,
    last: u64,
    presses: u8,
    dark: bool,
    /// The waking finger is still down: hold the gestures until it lifts.
    waking: bool,
}

/// What the caller does with the display after [`Sleep::step`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Light {
    Stay,
    TurnOff,
    TurnOn,
}

impl Sleep {
    pub fn new(after_ms: u64) -> Sleep {
        Sleep { after_ms, last: 0, presses: 0, dark: false, waking: false }
    }

    pub fn dark(&self) -> bool {
        self.dark
    }

    /// One frame's sample: what to do with the light, and whether this
    /// sample may go on to the gestures.
    pub fn step(&mut self, s: &PointerWord, now_ms: u64) -> (Light, bool) {
        let touched = s.down || s.presses != self.presses;
        self.presses = s.presses;
        if touched {
            self.last = now_ms;
        }
        if self.dark {
            if touched {
                self.dark = false;
                self.waking = s.down;
                return (Light::TurnOn, false);
            }
            return (Light::Stay, false);
        }
        if self.waking {
            self.waking = s.down;
            return (Light::Stay, false);
        }
        if self.after_ms > 0 && now_ms.saturating_sub(self.last) >= self.after_ms {
            self.dark = true;
            return (Light::TurnOff, false);
        }
        (Light::Stay, true)
    }
}

#[cfg(test)]
mod sleep_tests {
    use super::*;
    use crate::share::touch_word;

    #[test]
    fn dark_after_the_timeout_and_a_touch_only_wakes() {
        let mut z = Sleep::new(1000);
        let idle = PointerWord::default();
        assert_eq!(z.step(&idle, 0), (Light::Stay, true));
        assert_eq!(z.step(&idle, 999), (Light::Stay, true));
        assert_eq!(z.step(&idle, 1000), (Light::TurnOff, false));
        assert_eq!(z.step(&idle, 5000), (Light::Stay, false));
        // A finger lands: the light comes on, the touch goes nowhere.
        let down = touch_word(&idle, Some((100, 100)));
        assert_eq!(z.step(&down, 6000), (Light::TurnOn, false));
        assert_eq!(z.step(&down, 6100), (Light::Stay, false), "held while the waking finger is down");
        let up = touch_word(&down, None);
        assert_eq!(z.step(&up, 6200), (Light::Stay, false));
        // The next touch is an ordinary one.
        let again = touch_word(&up, Some((100, 100)));
        assert_eq!(z.step(&again, 6300), (Light::Stay, true));
    }

    #[test]
    fn a_whole_tap_on_a_dark_screen_wakes_and_is_swallowed() {
        let mut z = Sleep::new(10);
        let idle = PointerWord::default();
        z.step(&idle, 0);
        assert_eq!(z.step(&idle, 10).0, Light::TurnOff);
        let tap = touch_word(&touch_word(&idle, Some((5, 5))), None);
        assert_eq!(z.step(&tap, 20), (Light::TurnOn, false));
        assert_eq!(z.step(&tap, 25), (Light::Stay, true), "lit again, and the next sample is ordinary");
        assert_eq!(z.step(&tap, 30).0, Light::TurnOff, "the timeout runs from the waking touch");
    }

    #[test]
    fn a_held_finger_keeps_it_lit_and_zero_never_sleeps() {
        let mut z = Sleep::new(100);
        let held = touch_word(&PointerWord::default(), Some((1, 1)));
        for t in (0..1000).step_by(50) {
            assert_eq!(z.step(&held, t), (Light::Stay, true));
        }
        let mut never = Sleep::new(0);
        assert_eq!(never.step(&PointerWord::default(), 1 << 40), (Light::Stay, true));
    }
}

/// The "back to the radios" key on a radio's screen (23 Nov): a
/// tap arms it and asks for a second tap; a second tap within
/// [`Back::CONFIRM_MS`] goes back, anything else lets it lapse. Two taps
/// because the key sits beside the LCD where a hand rests, and going back
/// ends the radio's run: a stray touch must cost nothing.
///
/// A touch that starts on the key is the key's until the finger lifts,
/// and the caller gives none of those samples to the radio's gestures
/// ([`Flat::skip`]), so no part of it reaches the radio. A finger that
/// lands elsewhere and slides onto the key is not a tap of the key.
pub struct Back {
    pub rect: Rect,
    presses: u8,
    /// The finger now down came down on the key.
    held: bool,
    armed_until: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BackStep {
    /// Nothing changed.
    Idle,
    /// First tap: show the prompt.
    Armed,
    /// The prompt timed out, or a touch elsewhere cancelled it.
    Lapsed,
    /// Second tap in time: go back.
    Go,
}

impl Back {
    pub const CONFIRM_MS: u64 = 4000;

    pub fn new(rect: Rect) -> Back {
        Back { rect, presses: 0, held: false, armed_until: None }
    }

    pub fn armed(&self) -> bool {
        self.armed_until.is_some()
    }

    /// A sample the key must not act on (it is hidden, [`Corners`], or the
    /// sample is the corners' own): kept only for the count of presses, so
    /// the next sample is not read as a press that happened between them.
    pub fn skip(&mut self, s: &PointerWord) {
        self.presses = s.presses;
        self.held = false;
    }

    /// One frame's sample: what changed, and whether the sample is the
    /// key's (true: the radio's gestures must not see it).
    pub fn step(&mut self, s: &PointerWord, now_ms: u64) -> (BackStep, bool) {
        let new_presses = s.presses.wrapping_sub(self.presses);
        self.presses = s.presses;
        let on = s.present && self.rect.contains(s.x as u32, s.y as u32);
        // A new press (down now, or a whole tap between two samples).
        let tapped_on = new_presses > 0 && on;
        let tapped_off = new_presses > 0 && !on;
        if new_presses > 0 {
            self.held = s.down && on;
        } else if !s.down {
            let was = self.held;
            self.held = false;
            if was {
                return (BackStep::Idle, true);
            }
        }
        if tapped_on {
            return match self.armed_until {
                Some(t) if now_ms < t => {
                    self.armed_until = None;
                    (BackStep::Go, true)
                }
                _ => {
                    self.armed_until = Some(now_ms + Self::CONFIRM_MS);
                    (BackStep::Armed, true)
                }
            };
        }
        if self.armed_until.is_some_and(|t| now_ms >= t) || (tapped_off && self.armed_until.is_some()) {
            self.armed_until = None;
            return (BackStep::Lapsed, self.held);
        }
        (BackStep::Idle, self.held)
    }
}

#[cfg(test)]
mod back_tests {
    use super::*;
    use crate::share::touch_word;

    fn seven_inch() -> Layout {
        Layout::sized((800, 480), (480, 272), 7, Layout::IC7300_ON_SEVEN_INCH)
    }

    #[test]
    fn the_key_sits_in_the_margin_beside_the_lcd_and_its_prompt_above() {
        let l = seven_inch();
        let b = l.back().unwrap();
        assert_eq!(b, Rect { x: 8, y: 8, w: 80, h: 80 });
        assert!(b.x + b.w <= l.lcd.x, "never over the LCD");
        assert!(l.to_lcd(b.x + b.w - 1, b.y + b.h - 1).is_none());
        assert!(l.cell_at(b.x, b.y).is_none());
        let p = l.back_prompt().unwrap();
        assert!(p.y + p.h <= l.lcd.y && p.h >= 32, "a line of text above the LCD: {p:?}");
        // HDMI at 1080p: the LCD fills the height, the prompt goes under the key.
        let l = Layout::new((1920, 1080), (480, 272), 7, (1, 1));
        let b = l.back().unwrap();
        assert!(b.x + b.w <= l.lcd.x);
        let p = l.back_prompt().unwrap();
        assert!(p.y >= b.y + b.h && p.w == l.lcd.x);
        // The 1.5x layout's 40-pixel margin is too narrow for a finger.
        assert_eq!(Layout::new((800, 480), (480, 272), 7, (1, 1)).back(), None);
    }

    #[test]
    fn two_taps_go_back_and_none_of_it_reaches_the_radio() {
        let l = seven_inch();
        let mut back = Back::new(l.back().unwrap());
        let mut flat = Flat::new(l, &IC7300_STRIP);
        let mut lines = Vec::new();
        let mut feed = |back: &mut Back, flat: &mut Flat, w: &PointerWord, t: u64| {
            let (step, mine) = back.step(w, t);
            if mine {
                flat.skip(w);
            } else {
                flat.step(w, t, &mut |l| {
                    lines.push(String::from_utf8(l.to_vec()).unwrap());
                    true
                });
            }
            step
        };
        let on = Some((20u16, 20u16));
        let w = touch_word(&PointerWord::default(), on);
        assert_eq!(feed(&mut back, &mut flat, &w, 0), BackStep::Armed);
        assert!(back.armed());
        let w = touch_word(&w, on);
        assert_eq!(feed(&mut back, &mut flat, &w, 30), BackStep::Idle, "held: still the key's");
        let w = touch_word(&w, None);
        assert_eq!(feed(&mut back, &mut flat, &w, 60), BackStep::Idle);
        // The second tap whole between two samples.
        let w = touch_word(&touch_word(&w, on), None);
        assert_eq!(feed(&mut back, &mut flat, &w, 1000), BackStep::Go);
        // An ordinary touch on the LCD afterwards is the radio's, and is
        // not taken for a tap left over from the key's.
        let w = touch_word(&w, Some((300, 200)));
        assert_eq!(feed(&mut back, &mut flat, &w, 1100), BackStep::Idle);
        let w = touch_word(&w, None);
        feed(&mut back, &mut flat, &w, 1150);
        assert_eq!(lines, ["touch 143 132", "release"], "only the LCD touch reached the radio");
    }

    #[test]
    fn the_prompt_lapses_by_time_or_by_a_touch_elsewhere() {
        let mut back = Back::new(Rect { x: 8, y: 8, w: 80, h: 80 });
        let tap = |w: &PointerWord, at: (u16, u16)| touch_word(&touch_word(w, Some(at)), None);
        let w = tap(&PointerWord::default(), (10, 10));
        assert_eq!(back.step(&w, 0).0, BackStep::Armed);
        assert_eq!(back.step(&w, Back::CONFIRM_MS - 1).0, BackStep::Idle);
        assert_eq!(back.step(&w, Back::CONFIRM_MS).0, BackStep::Lapsed);
        // A tap after the lapse arms again rather than going back.
        let w = tap(&w, (10, 10));
        assert_eq!(back.step(&w, 5000).0, BackStep::Armed);
        // A touch elsewhere cancels, and is not the key's.
        let w = touch_word(&w, Some((400, 200)));
        assert_eq!(back.step(&w, 5100), (BackStep::Lapsed, false));
        let w = touch_word(&w, None);
        let w = tap(&w, (10, 10));
        assert_eq!(back.step(&w, 5200).0, BackStep::Armed, "a fresh first tap");
    }

    #[test]
    fn a_finger_sliding_onto_the_key_is_not_a_tap() {
        let mut back = Back::new(Rect { x: 8, y: 8, w: 80, h: 80 });
        let w = touch_word(&PointerWord::default(), Some((300, 200)));
        assert_eq!(back.step(&w, 0), (BackStep::Idle, false));
        let w = touch_word(&w, Some((20, 20)));
        assert_eq!(back.step(&w, 16), (BackStep::Idle, false));
        let w = touch_word(&w, None);
        assert_eq!(back.step(&w, 32), (BackStep::Idle, false));
        assert!(!back.armed());
    }
}
