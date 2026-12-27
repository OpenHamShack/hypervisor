//! Picker Settings layout and touch semantics; the production renderer and
//! host framebuffer tests use this same paint function.
use crate::{flat::Rect, share::PointerWord};
pub const SECTIONS: [&str; 11] = [
    "Network",
    "Audio",
    "Radio login",
    "Display",
    "System",
    "Control access",
    "Start-up radio",
    "Clock",
    "RF source",
    "Diagnostics",
    "Transmit lockout",
];
pub const ROWS: usize = 5;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Back,
    Section(usize),
    Row(usize),
    Previous,
    Next,
    Key(usize),
}
#[derive(Clone, Copy)]
pub struct Layout {
    pub display: (u32, u32),
    pub back: Rect,
    pub sections: [Rect; 11],
    pub rows: [Rect; ROWS],
    pub previous: Rect,
    pub next: Rect,
    pub footer: Rect,
}
impl Layout {
    pub fn new(display: (u32, u32)) -> Self {
        let (w, h) = display;
        let s = |n| n * h / 480;
        let g = s(8);
        let top = s(80);
        let cw = (w - 4 * g) / 3;
        let rh = s(76);
        Self {
            display,
            back: Rect {
                x: w - s(152) - g,
                y: g,
                w: s(152),
                h: s(56),
            },
            sections: core::array::from_fn(|i| Rect {
                x: g + (i % 3) as u32 * (cw + g),
                y: top + (i / 3) as u32 * (rh + g),
                w: cw,
                h: rh,
            }),
            rows: core::array::from_fn(|i| Rect {
                x: g,
                y: top + i as u32 * s(60),
                w: w - 2 * g,
                h: s(54),
            }),
            previous: Rect {
                x: g,
                y: s(386),
                w: s(164),
                h: s(48),
            },
            next: Rect {
                x: w - g - s(164),
                y: s(386),
                w: s(164),
                h: s(48),
            },
            footer: Rect {
                x: 0,
                y: h - s(36),
                w,
                h: s(36),
            },
        }
    }
    pub fn at(&self, x: u32, y: u32, home: bool, keyboard: bool) -> Option<Target> {
        if self.back.contains(x, y) {
            return Some(Target::Back);
        }
        if keyboard {
            return crate::keyboard::at(self.display, x, y).map(Target::Key);
        }
        if home {
            return self
                .sections
                .iter()
                .position(|r| r.contains(x, y))
                .map(Target::Section);
        }
        if let Some(i) = self.rows.iter().position(|r| r.contains(x, y)) {
            return Some(Target::Row(i));
        }
        if self.previous.contains(x, y) {
            Some(Target::Previous)
        } else if self.next.contains(x, y) {
            Some(Target::Next)
        } else {
            None
        }
    }
}
pub trait Canvas {
    fn fill(&mut self, r: Rect, colour: u32);
    fn text(&mut self, r: Rect, text: &[u8]);
}
pub fn button(c: &mut impl Canvas, r: Rect, label: &[u8], held: bool) {
    c.fill(r, if held { 0x00364d68 } else { 0x00232f40 });
    c.text(r, label);
}
pub fn paint(
    c: &mut impl Canvas,
    l: &Layout,
    section: Option<usize>,
    rows: &[&[u8]],
    held: Option<Target>,
) {
    c.fill(
        Rect {
            x: 0,
            y: 0,
            w: l.display.0,
            h: l.display.1,
        },
        0x000a1018,
    );
    c.text(
        Rect {
            x: 8,
            y: 8,
            w: l.back.x.saturating_sub(16),
            h: 56 * l.display.1 / 480,
        },
        section.map_or(b"Settings".as_slice(), |i| SECTIONS[i].as_bytes()),
    );
    button(c, l.back, b"Back", held == Some(Target::Back));
    if section.is_none() {
        for (i, r) in l.sections.iter().enumerate() {
            button(
                c,
                *r,
                SECTIONS[i].as_bytes(),
                held == Some(Target::Section(i)),
            );
        }
    } else {
        for (i, row) in rows.iter().take(ROWS).enumerate() {
            button(c, l.rows[i], row, held == Some(Target::Row(i)));
        }
        button(c, l.previous, b"Previous", held == Some(Target::Previous));
        button(c, l.next, b"Next", held == Some(Target::Next));
    }
    c.text(l.footer, b"Transmit disabled");
}
#[derive(Default)]
pub struct Taps {
    presses: u8,
    held: Option<Target>,
}
impl Taps {
    pub fn new(p: &PointerWord) -> Self {
        Self {
            presses: p.presses,
            held: None,
        }
    }
    pub fn held(&self) -> Option<Target> {
        self.held
    }
    pub fn step(&mut self, p: &PointerWord, at: Option<Target>, live: bool) -> Option<Target> {
        let new = p.presses.wrapping_sub(self.presses);
        self.presses = p.presses;
        if !live || !p.present {
            self.held = None;
            return None;
        }
        match (self.held, p.down, new > 0) {
            (None, false, true) => at,
            (None, true, true) => {
                self.held = at;
                None
            }
            (Some(t), false, _) => {
                self.held = None;
                if at == Some(t) && new == 0 {
                    Some(t)
                } else {
                    None
                }
            }
            (Some(t), true, false) if at != Some(t) => {
                self.held = None;
                None
            }
            _ => None,
        }
    }
}
/// Countdown starts only once the card catalogue and saved settings are ready.
/// Any tap cancels it for this boot, including a tap during the logo.
pub struct Countdown {
    started: Option<u64>,
    cancelled: bool,
    presses: u8,
    done: bool,
}
impl Countdown {
    pub const fn new() -> Self {
        Self {
            started: None,
            cancelled: false,
            presses: 0,
            done: false,
        }
    }
    pub fn step(
        &mut self,
        now: u64,
        p: &PointerWord,
        ready: bool,
        radio: Option<usize>,
        enabled: [bool; 4],
    ) -> Option<usize> {
        if p.down || p.presses != self.presses {
            self.cancelled = true;
        }
        self.presses = p.presses;
        if self.done || self.cancelled || !ready {
            return None;
        }
        let Some(i) = radio.filter(|i| *i < 4 && enabled[*i]) else {
            self.done = true;
            return None;
        };
        let t = *self.started.get_or_insert(now);
        if now.saturating_sub(t) >= 5000 {
            self.done = true;
            Some(i)
        } else {
            None
        }
    }
    pub fn remaining(&self, now: u64) -> Option<u64> {
        self.started
            .filter(|_| !self.cancelled && !self.done)
            .map(|t| (5000 - now.saturating_sub(t).min(5000)).div_ceil(1000))
    }
    pub fn cancel(&mut self) {
        self.cancelled = true;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    struct Fb {
        pixels: Vec<u32>,
        marks: Vec<(Rect, Vec<u8>)>,
    }
    impl Canvas for Fb {
        fn fill(&mut self, r: Rect, c: u32) {
            assert!(r.x + r.w <= 800 && r.y + r.h <= 480);
            for y in r.y..r.y + r.h {
                for x in r.x..r.x + r.w {
                    self.pixels[(y * 800 + x) as usize] = c;
                }
            }
        }
        fn text(&mut self, r: Rect, t: &[u8]) {
            self.marks.push((r, t.to_vec()));
        }
    }
    #[test]
    fn framebuffer_buttons_and_hit_areas_agree() {
        let l = Layout::new((800, 480));
        for home in [true, false] {
            let mut fb = Fb {
                pixels: vec![0; 800 * 480],
                marks: vec![],
            };
            paint(
                &mut fb,
                &l,
                if home { None } else { Some(0) },
                &[b"Built-in", b"Wi-Fi", b"USB", b"Layout", b"Hostname"],
                None,
            );
            let rects: Vec<_> = if home {
                l.sections
                    .iter()
                    .enumerate()
                    .map(|(i, r)| (*r, Target::Section(i)))
                    .collect()
            } else {
                l.rows
                    .iter()
                    .enumerate()
                    .map(|(i, r)| (*r, Target::Row(i)))
                    .chain([(l.previous, Target::Previous), (l.next, Target::Next)])
                    .collect()
            };
            for (r, t) in rects
                .iter()
                .chain(core::iter::once(&(l.back, Target::Back)))
            {
                assert!(r.w >= 80 && r.h >= 48);
                for y in r.y..r.y + r.h {
                    for x in r.x..r.x + r.w {
                        assert_eq!(l.at(x, y, home, false), Some(*t));
                        assert_eq!(fb.pixels[(y * 800 + x) as usize], 0x00232f40);
                    }
                }
            }
            assert!(fb.marks.iter().any(|(_, t)| t == b"Transmit disabled"));
        }
    }
    #[test]
    fn countdown_cancels_and_never_launches_missing_radio() {
        let p = PointerWord::default();
        let mut c = Countdown::new();
        assert_eq!(c.step(0, &p, true, Some(1), [true; 4]), None);
        assert_eq!(c.remaining(1), Some(5));
        assert_eq!(c.step(4999, &p, true, Some(1), [true; 4]), None);
        assert_eq!(c.step(5000, &p, true, Some(1), [true; 4]), Some(1));
        assert_eq!(c.step(6000, &p, true, Some(1), [true; 4]), None);
        let mut c = Countdown::new();
        c.step(0, &p, false, Some(1), [true; 4]);
        let tap = crate::share::touch_word(&p, Some((1, 1)));
        c.step(1, &tap, false, Some(1), [true; 4]);
        assert_eq!(c.step(9000, &p, true, Some(1), [true; 4]), None);
        let mut c = Countdown::new();
        assert_eq!(c.step(9000, &p, true, Some(1), [false; 4]), None);
    }
}

/// Settings labels stay on one measured line. Use half-size Terminus when
/// necessary (including the 480x272 rows), then ellipsize long user values.
#[derive(Clone, Copy, Debug)]
pub struct TextFit {
    pub x: u32,
    pub y: u32,
    pub glyph_w: u32,
    pub glyph_h: u32,
    pub len: usize,
    pub dots: usize,
}
impl TextFit {
    pub fn new(display: (u32, u32), r: Rect, text: &[u8]) -> Self {
        let scale = (display.1 / 480).max(1);
        let inset = (8 * scale).min(r.w / 2);
        let width = r.w.saturating_sub(2 * inset);
        let (gw, gh) = if r.h >= 32 * scale && text.len() as u32 * 16 * scale <= width {
            (16 * scale, 32 * scale)
        } else {
            (8 * scale, 16 * scale)
        };
        let len = if gh <= r.h {
            text.len().min((width / gw) as usize)
        } else {
            0
        };
        Self {
            x: r.x + inset,
            y: r.y + r.h.saturating_sub(gh) / 2,
            glyph_w: gw,
            glyph_h: gh,
            len,
            dots: if len < text.len() { len.min(3) } else { 0 },
        }
    }
    pub fn byte(&self, text: &[u8], i: usize) -> u8 {
        if i >= self.len - self.dots {
            b'.'
        } else {
            text[i]
        }
    }
}
