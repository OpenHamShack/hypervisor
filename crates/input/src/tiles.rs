//! The radio picker's page on the Pi 4's touchscreen (hv's picker.rs): a
//! big tile for each radio, and which one a finger chose.
//!
//! The design (23 Nov): after the logo, a page of tiles for the
//! IC-7300, IC-9700, IC-705 and the experimental IC-7610 port; it waits
//! for a choice for as long as it takes, with no
//! countdown. A radio whose image is not on the card yet is drawn greyed
//! too, and cannot be chosen.
//!
//! Layout and gestures only, as flat.rs: no drawing, no hardware, so all
//! of it is tested here. A tile is chosen when a finger lifts on the tile
//! it came down on - the touch screen's ordinary button - so a hand that
//! lands on one tile and slides off has chosen nothing.

use crate::flat::Rect;
use crate::share::PointerWord;

/// A radio the picker offers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Radio {
    /// The card's name for it: its image is `radios/NAME.img`.
    pub name: &'static str,
    pub label: &'static str,
    /// A line under the label.
    pub note: &'static str,
    /// Whether there is a port at all.
    pub ported: bool,
}

pub const RADIOS: [Radio; 4] = [
    Radio { name: "ic7300", label: "IC-7300", note: "HF / 50 MHz", ported: true },
    Radio { name: "ic9700", label: "IC-9700", note: "144 / 430 / 1200 MHz", ported: true },
    Radio { name: "ic705", label: "IC-705", note: "HF to 430 MHz portable", ported: true },
    Radio { name: "ic7610", label: "IC-7610", note: "Experimental", ported: true },
];

/// The index of the radio the card calls `name`.
pub fn find(name: &str) -> Option<usize> {
    RADIOS.iter().position(|r| r.name == name)
}

/// Where everything goes on a display `w` x `h`: a title band, the tiles
/// two by two, and a status line at the foot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Page {
    pub display: (u32, u32),
    pub title: Rect,
    pub tiles: [Rect; 4],
    pub footer: Rect,
    /// The firmware page's button, at the right of the title band (24
    /// Nov: loading from the USB stick, and Undo; fwpage.rs).
    pub firmware: Rect,
    pub settings: Rect,
}

impl Page {
    /// Proportions chosen on the 800x480 panel: a 72-pixel title, two
    /// rows of 160-pixel tiles with 16-pixel gaps, a 48-pixel footer.
    /// Every figure scales with the display, so HDMI at 1080p (the Pi 400
    /// on the bench) draws the same page larger.
    pub fn new(display: (u32, u32)) -> Page {
        let (w, h) = display;
        let gap = h / 34;
        let title = Rect { x: 0, y: 0, w, h: h * 3 / 20 };
        let footer = Rect { x: 0, y: h - h * 2 / 15, w, h: h * 2 / 15 };
        let top = title.h + gap;
        let rows = footer.y - gap - top;
        let tw = (w - 3 * gap) / 2;
        let th = (rows - gap) / 2;
        let tile = |i: u32| Rect { x: gap + (i % 2) * (tw + gap), y: top + (i / 2) * (th + gap), w: tw, h: th };
        let fw_w = tw / 2;
        let firmware = Rect { x: w - gap - fw_w, y: gap/2, w: fw_w, h: title.h - gap };
        let settings = Rect { x: firmware.x - fw_w - gap, ..firmware };
        Page { display, title, tiles: [tile(0), tile(1), tile(2), tile(3)], footer, firmware, settings }
    }

    pub fn tile_at(&self, x: u32, y: u32) -> Option<usize> {
        self.tiles.iter().position(|t| t.contains(x, y))
    }
}

/// The page's gestures: pointer samples in, a choice out.
pub struct Chooser {
    pub page: Page,
    /// Tiles that may be chosen: ported, and on the card.
    pub enabled: [bool; 4],
    presses: u8,
    held: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Choice {
    Nothing,
    /// The tile drawn pressed changed (None: none is).
    Pressed(Option<usize>),
    /// A finger lifted on the tile it pressed.
    Chosen(usize),
}

impl Chooser {
    pub fn new(page: Page, enabled: [bool; 4]) -> Chooser {
        Chooser { page, enabled, presses: 0, held: None }
    }

    /// The tile drawn pressed, if any.
    pub fn held(&self) -> Option<usize> {
        self.held
    }

    pub fn step(&mut self, s: &PointerWord) -> Choice {
        let new_presses = s.presses.wrapping_sub(self.presses);
        self.presses = s.presses;
        if !s.present {
            return Choice::Nothing;
        }
        let at = self.page.tile_at(s.x as u32, s.y as u32).filter(|&i| self.enabled[i]);
        match (self.held, s.down, new_presses > 0) {
            // A whole tap between two samples.
            (None, false, true) => at.map_or(Choice::Nothing, Choice::Chosen),
            (None, true, true) => {
                self.held = at;
                if at.is_some() { Choice::Pressed(at) } else { Choice::Nothing }
            }
            // Lifted: chosen if still on the tile it pressed.
            (Some(i), false, _) => {
                self.held = None;
                if at == Some(i) && new_presses == 0 { Choice::Chosen(i) } else { Choice::Pressed(None) }
            }
            // Slid off the tile: it is no longer pressed, and lifting
            // there chooses nothing.
            (Some(i), true, false) if at != Some(i) => {
                self.held = None;
                Choice::Pressed(None)
            }
            _ => Choice::Nothing,
        }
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
    fn four_tiles_two_by_two_inside_the_panel_with_no_overlap() {
        for d in [(800, 480), (1920, 1080)] {
            let p = Page::new(d);
            for (i, a) in p.tiles.iter().enumerate() {
                assert!(a.x + a.w <= d.0 && a.y + a.h <= p.footer.y, "{d:?} tile {i} {a:?}");
                assert!(a.y >= p.title.h);
                for b in &p.tiles[i + 1..] {
                    let apart = a.x + a.w <= b.x || b.x + b.w <= a.x || a.y + a.h <= b.y || b.y + b.h <= a.y;
                    assert!(apart, "{a:?} {b:?}");
                }
            }
            assert_eq!(p.tile_at(p.tiles[3].x, p.tiles[3].y), Some(3));
            let f = p.firmware;
            assert!(f.y + f.h <= p.title.h && f.x + f.w <= d.0, "the firmware button is in the title band");
            assert_eq!(p.tile_at(f.x + f.w / 2, f.y + f.h / 2), None);
        }
        // Big enough for a finger on the 7-inch panel: over 2.5 cm a side.
        let p = Page::new((800, 480));
        assert!(p.tiles[0].w >= 360 && p.tiles[0].h >= 150, "{:?}", p.tiles[0]);
    }

    #[test]
    fn a_tile_is_chosen_when_the_finger_lifts_on_it() {
        let p = Page::new((800, 480));
        let mut c = Chooser::new(p, [true, true, true, false]);
        let w = touch_word(&PointerWord::default(), centre(p.tiles[1]));
        assert_eq!(c.step(&w), Choice::Pressed(Some(1)));
        assert_eq!(c.step(&w), Choice::Nothing);
        let w = touch_word(&w, None);
        assert_eq!(c.step(&w), Choice::Chosen(1));
        assert_eq!(c.held(), None);
    }

    #[test]
    fn a_tap_between_two_samples_still_chooses() {
        let p = Page::new((800, 480));
        let mut c = Chooser::new(p, [true; 4]);
        let w = touch_word(&touch_word(&PointerWord::default(), centre(p.tiles[2])), None);
        assert_eq!(c.step(&w), Choice::Chosen(2));
    }

    #[test]
    fn a_greyed_tile_and_the_gaps_choose_nothing() {
        let p = Page::new((800, 480));
        let mut c = Chooser::new(p, [true, false, true, false]);
        for at in [centre(p.tiles[1]), centre(p.tiles[3]), Some((2, 2)), Some((400, 470))] {
            let w = touch_word(&PointerWord::default(), at);
            assert_eq!(c.step(&w), Choice::Nothing, "{at:?}");
            let w = touch_word(&w, None);
            assert_eq!(c.step(&w), Choice::Nothing, "{at:?}");
        }
    }

    #[test]
    fn sliding_off_a_tile_cancels_it() {
        let p = Page::new((800, 480));
        let mut c = Chooser::new(p, [true; 4]);
        let w = touch_word(&PointerWord::default(), centre(p.tiles[0]));
        assert_eq!(c.step(&w), Choice::Pressed(Some(0)));
        let w = touch_word(&w, centre(p.tiles[1]));
        assert_eq!(c.step(&w), Choice::Pressed(None));
        let w = touch_word(&w, None);
        assert_eq!(c.step(&w), Choice::Nothing, "lifted on another tile: nothing");
        // And sliding back on does not re-arm the first: a new press does.
        let w = touch_word(&w, centre(p.tiles[0]));
        assert_eq!(c.step(&w), Choice::Pressed(Some(0)));
    }

    #[test]
    fn experimental_7610_is_selectable_when_its_image_is_on_the_card() {
        let page = Page::new((800, 480));
        let available = core::array::from_fn(|i| RADIOS[i].ported);
        let mut chooser = Chooser::new(page, available);
        let down = touch_word(&PointerWord::default(), centre(page.tiles[3]));
        assert_eq!(chooser.step(&down), Choice::Pressed(Some(3)));
        assert_eq!(chooser.step(&touch_word(&down, None)), Choice::Chosen(3));

        let mut absent = available;
        absent[3] = false;
        let mut chooser = Chooser::new(page, absent);
        assert_eq!(chooser.step(&down), Choice::Nothing);
        assert_eq!(chooser.step(&touch_word(&down, None)), Choice::Nothing);
    }

    #[test]
    fn names_are_the_cards() {
        assert_eq!(find("ic705"), Some(2));
        assert_eq!(find("ic7610"), Some(3));
        assert_eq!(find("nope"), None);
        assert!(RADIOS[3].ported);
        assert_eq!(RADIOS[3].note, "Experimental");
    }
}
