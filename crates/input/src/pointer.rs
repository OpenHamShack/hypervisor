//! Where the pointer comes from. A source is sampled once a frame by the
//! renderer, which hands the sample to the gestures; anything that can
//! say where the pointer is and whether it is pressed can be one.
//!
//! - [`Shared`]: the word a pointer driver publishes (share::POINTER),
//!   for USB HID mice and touch screens, whose driver runs on another
//!   core.
//! - [`Script`]: a pointer that plays a table of steps, aiming at
//!   controls by name through the frame's camera, so that the whole path
//!   from a screen point to the firmware can be run on the board with no
//!   device plugged in (hv's `demo-input` feature).

use crate::gesture::Sample;
use crate::math::{Mat4, PI, Vec3};
use crate::pick;
use crate::share::{POINTER, PointerWord};
use radio3d::panel::{Control, Kind, Screen};

/// What the renderer needs of a pointer source.
pub trait Source {
    /// The pointer now. `clip` is the frame's camera (GL clip from model
    /// space) and `size` the display's, for a source that aims at the
    /// model rather than at pixels.
    fn sample(&mut self, now_ms: u64, clip: &Mat4, size: (u32, u32)) -> Sample;
}

/// share::POINTER, as published by a driver.
#[derive(Default)]
pub struct Shared {
    last: Option<PointerWord>,
}

impl Shared {
    pub fn sample_word(&mut self, w: PointerWord) -> Sample {
        let last = self.last.unwrap_or(PointerWord { wheel: w.wheel, presses: w.presses, ..w });
        self.last = Some(w);
        Sample {
            x: w.x as f32,
            y: w.y as f32,
            down: w.down,
            wheel: w.wheel.wrapping_sub(last.wheel) as i8 as i32,
            presses: w.presses.wrapping_sub(last.presses) as u32,
            present: w.present,
            touch: w.touch,
        }
    }
}

impl Source for Shared {
    fn sample(&mut self, _now_ms: u64, _clip: &Mat4, _size: (u32, u32)) -> Sample {
        self.sample_word(POINTER.get())
    }
}

/// Where a scripted pointer goes.
#[derive(Clone, Copy, Debug)]
pub enum Aim {
    /// A control's middle: a key's face, a knob's top halfway out (the
    /// ring itself for an outer knob).
    Control(&'static str),
    /// A point on a knob's top, `deg` anticlockwise from three o'clock,
    /// at `frac` of the way from its inner to its outer radius.
    Rim(&'static str, f32, f32),
    /// An LCD pixel.
    Lcd(u16, u16),
}

#[derive(Clone, Copy, Debug)]
pub enum Step {
    Wait(u32),
    /// Glide there over `ms`.
    Move(Aim, u32),
    Down,
    Up,
    Wheel(i32),
    /// With the button down, go round knob `name` from `from_deg`
    /// (anticlockwise from three o'clock) through `cw_deg` clockwise, at
    /// `frac` across its ring, over `ms`.
    Circle(&'static str, f32, f32, f32, u32),
    /// Glide across the LCD from where the pointer is to a pixel, over
    /// `ms` (a finger dragged on the screen).
    Swipe(u16, u16, u32),
    /// Leave a marker in the run's log (the renderer prints it), to line
    /// HDMI captures up with the script.
    Mark(&'static str),
}

/// A pointer playing `steps`.
pub struct Script {
    steps: &'static [Step],
    controls: &'static [Control],
    screen: &'static Screen,
    i: usize,
    /// When the current step began, and where the pointer was then.
    since: Option<u64>,
    from: (f32, f32),
    at: (f32, f32),
    down: bool,
    /// A marker for the caller to print, once.
    pub mark: Option<&'static str>,
}

impl Script {
    pub fn new(steps: &'static [Step], controls: &'static [Control], screen: &'static Screen) -> Script {
        Script { steps, controls, screen, i: 0, since: None, from: (0.0, 0.0), at: (960.0, 540.0), down: false, mark: None }
    }

    pub fn done(&self) -> bool {
        self.i >= self.steps.len()
    }

    fn control(&self, name: &str) -> Option<&Control> {
        self.controls.iter().find(|c| c.name == name)
    }

    /// A point on knob `c`'s top, or a key's face.
    fn point(&self, a: Aim) -> Option<Vec3> {
        match a {
            Aim::Control(n) => {
                let c = self.control(n)?;
                match c.kind {
                    Kind::Touch => Some(self.lcd_point(self.screen.pixels.0 / 2, self.screen.pixels.1 / 2)),
                    Kind::Key => Some([(c.min[0] + c.max[0]) / 2.0, (c.min[1] + c.max[1]) / 2.0, c.max[2]]),
                    _ => self.rim(c, 45.0, 0.5),
                }
            }
            Aim::Rim(n, deg, frac) => self.rim(self.control(n)?, deg, frac),
            Aim::Lcd(x, y) => Some(self.lcd_point(x, y)),
        }
    }

    fn rim(&self, c: &Control, deg: f32, frac: f32) -> Option<Vec3> {
        // The knob's top is the face of its box furthest out along the
        // axis; the table's knobs all face +Z.
        let r = c.r_in + (c.r_out - c.r_in) * frac;
        let a = deg * PI / 180.0;
        Some([c.pivot[0] + r * cos(a), c.pivot[1] + r * sin(a), c.max[2]])
    }

    fn lcd_point(&self, x: u16, y: u16) -> Vec3 {
        let [tl, tr, _, bl] = self.screen.corners;
        let u = (x as f32 + 0.5) / self.screen.pixels.0 as f32;
        let v = (y as f32 + 0.5) / self.screen.pixels.1 as f32;
        let mut p = tl;
        for k in 0..3 {
            p[k] += (tr[k] - tl[k]) * u + (bl[k] - tl[k]) * v;
        }
        p
    }

    fn on_screen(&self, p: Option<Vec3>, clip: &Mat4, size: (u32, u32)) -> (f32, f32) {
        p.and_then(|p| pick::project(clip, p, size)).unwrap_or(self.at)
    }
}

fn sin(x: f32) -> f32 {
    // The series in the renderer's math, reduced to a quarter turn.
    let tau = 2.0 * PI;
    let mut x = x - tau * floor(x / tau + 0.5);
    if x > PI / 2.0 {
        x = PI - x;
    } else if x < -PI / 2.0 {
        x = -PI - x;
    }
    let x2 = x * x;
    x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0 * (1.0 - x2 / 110.0)))))
}

fn cos(x: f32) -> f32 {
    sin(x + PI / 2.0)
}

fn floor(x: f32) -> f32 {
    let t = x as i64 as f32;
    if t > x { t - 1.0 } else { t }
}

impl Source for Script {
    fn sample(&mut self, now: u64, clip: &Mat4, size: (u32, u32)) -> Sample {
        let mut s = Sample { x: self.at.0, y: self.at.1, down: self.down, present: true, ..Sample::default() };
        // At most one step that changes the button or the wheel a frame,
        // so a Down and an Up are never the same sample.
        while let Some(&step) = self.steps.get(self.i) {
            let since = *self.since.get_or_insert_with(|| {
                self.from = self.at;
                now
            });
            let t = now - since;
            let (done, instant) = match step {
                Step::Wait(ms) => (t >= ms as u64, false),
                Step::Mark(m) => {
                    self.mark = Some(m);
                    (true, false)
                }
                Step::Down => {
                    self.down = true;
                    (true, true)
                }
                Step::Up => {
                    self.down = false;
                    (true, true)
                }
                Step::Wheel(n) => {
                    s.wheel = n;
                    (true, true)
                }
                Step::Move(aim, ms) => {
                    let to = self.on_screen(self.point(aim), clip, size);
                    let f = if ms == 0 { 1.0 } else { (t as f32 / ms as f32).min(1.0) };
                    self.at = (self.from.0 + (to.0 - self.from.0) * f, self.from.1 + (to.1 - self.from.1) * f);
                    (f >= 1.0, false)
                }
                Step::Swipe(x, y, ms) => {
                    let to = self.on_screen(Some(self.lcd_point(x, y)), clip, size);
                    let f = (t as f32 / ms.max(1) as f32).min(1.0);
                    self.at = (self.from.0 + (to.0 - self.from.0) * f, self.from.1 + (to.1 - self.from.1) * f);
                    (f >= 1.0, false)
                }
                Step::Circle(name, from, cw, frac, ms) => {
                    let f = (t as f32 / ms.max(1) as f32).min(1.0);
                    let p = self.control(name).and_then(|c| self.rim(c, from - cw * f, frac));
                    self.at = self.on_screen(p, clip, size);
                    (f >= 1.0, false)
                }
            };
            if !done {
                break;
            }
            self.i += 1;
            self.since = None;
            if instant {
                break;
            }
        }
        s.x = self.at.0;
        s.y = self.at.1;
        s.down = self.down;
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gesture::Gestures;
    use crate::pick::tests::{FULL_HD, face_on, panel};

    #[test]
    fn the_shared_word_gives_differences_and_catches_quick_clicks() {
        let mut s = Shared::default();
        let w = PointerWord { x: 10, y: 20, wheel: 250, presses: 7, down: false, present: true, touch: false };
        let a = s.sample_word(w);
        assert_eq!((a.wheel, a.presses, a.x, a.y), (0, 0, 10.0, 20.0));
        // Three notches on (wrapping) and a click that came and went.
        let b = s.sample_word(PointerWord { wheel: 253, presses: 8, ..w });
        assert_eq!((b.wheel, b.presses, b.down), (3, 1, false));
        let c = s.sample_word(PointerWord { wheel: 1, ..w });
        assert_eq!(c.wheel, 4);
        let d = s.sample_word(PointerWord { wheel: 255, ..w });
        assert_eq!(d.wheel, -2);
    }

    /// A script over the test panel, played through the gestures, gives
    /// the lines a person doing the same would.
    #[test]
    fn a_script_clicks_turns_and_touches_through_the_gestures() {
        static STEPS: [Step; 13] = [
            Step::Wait(100),
            Step::Mark("menu"),
            Step::Move(Aim::Control("MENU"), 200),
            Step::Down,
            Step::Wait(200),
            Step::Up,
            Step::Move(Aim::Rim("PBT_IN", 90.0, 0.6), 100),
            Step::Down,
            Step::Circle("PBT_IN", 90.0, 90.0, 0.6, 500),
            Step::Up,
            Step::Wheel(2),
            Step::Move(Aim::Lcd(240, 136), 100),
            Step::Down,
        ];
        let (c, s) = panel();
        let c: &'static [Control] = Box::leak(Box::new(c));
        let s: &'static Screen = Box::leak(Box::new(s));
        let mut script = Script::new(&STEPS, c, s);
        let mut g = Gestures::new(c, s);
        let mut out = Vec::new();
        let mut marks = Vec::new();
        let m = face_on();
        for f in 0..200u64 {
            let now = f * 16;
            let smp = script.sample(now, &m, FULL_HD);
            if let Some(mk) = script.mark.take() {
                marks.push(mk);
            }
            let r = pick::ray(&m, (smp.x, smp.y), FULL_HD);
            g.frame(now, &smp, r.as_ref());
            g.flush(|l| {
                out.push(String::from_utf8(l.to_vec()).unwrap());
                true
            });
        }
        assert!(script.done());
        assert_eq!(marks, ["menu"]);
        let enc: i32 = out.iter().filter_map(|l| l.strip_prefix("enc PBT_IN ")).map(|n| n.parse::<i32>().unwrap()).sum();
        assert_eq!(out[..2], ["key MENU 1", "key MENU 0"]);
        // A quarter turn clockwise is 6 of 24 detents; then two notches.
        assert_eq!(enc, 6 + 2, "{out:?}");
        assert_eq!(out.last().unwrap(), "touch 240 136");
    }
}
