//! Pointer gestures on the radio's controls, as fpctl command lines.
//!
//! | Gesture | Lines |
//! |---|---|
//! | press and release a key | `key K 1`, then `key K 0`; a click shorter than `MIN_PRESS_MS` ends with `press K <rest>` instead, so the firmware's scan always sees it |
//! | hold a key | `key K 1` for as long as it is held: the firmware times its own long press |
//! | drag round a knob | `enc E n` (one count a detent) or `pot P v` |
//! | wheel over a knob | `enc E n`, one count a notch, or `pot P v` in steps of `WHEEL_POT_STEP` |
//! | press MULTI or the inner PBT without turning | `press MULTI_PUSH` (or PBT_CLR) on release; held still for `PUSH_HOLD_MS`, `key .. 1` until release |
//! | touch the LCD | `touch x y`, `touch x y` as it moves, `release`; a touch shorter than `MIN_PRESS_MS` ends with `tap x y` |
//!
//! Levels, not timed verbs, for keys and touches: the pointer's own
//! press is the length of the radio's, so a long press is simply a long
//! press. The only timing added is a floor, because core 0 takes the
//! lines at its 10 Hz housekeeping tick: a click's down and up can land
//! in one tick, and a release at the same guest instant as the press
//! would be a press the firmware never scans. fpctl's `press K MS` (down,
//! then up MS guest milliseconds later) and `tap` provide that floor.
//!
//! A drag turns a knob by the angle the pointer sweeps about the knob's
//! axis, measured on the plane of its top (pick::knob_angle), so circling
//! the dial turns it as a finger would, and the speed is the hand's. An
//! encoder sends a count each `360 / detents_per_rev` degrees; the
//! remainder is kept, so a slow drag loses nothing. Counts are gathered
//! for `SEND_MS` before going out, which keeps a fast spin to a few lines
//! a tick. A pot's value follows its angle over `range_deg`.
//!
//! The renderer draws what was commanded: a knob turned to the counts
//! sent (the firmware has no knob position to read back), keys down from
//! here or from core 0's published panel, pots at core 0's value.

use crate::math::{self, PI};
use crate::pick::{self, Ray};
use core::fmt::Write;
use radio3d::panel::{Control, Kind, Screen};

/// Most controls a table may have (the IC-7300 has 34).
pub const MAX_CONTROLS: usize = 64;
/// The shortest key press or touch the radio is given.
pub const MIN_PRESS_MS: u64 = 150;
/// A still press on a knob with a push becomes the push held down.
pub const PUSH_HOLD_MS: u64 = 500;
/// Turns, pot moves and touch moves are sent at most this often.
pub const SEND_MS: u64 = 40;
/// A pot's step for one wheel notch (of 0..255).
pub const WHEEL_POT_STEP: i32 = 8;
/// A knob with a push does not turn until the drag has swept this
/// fraction of a detent, so a press that wobbles is still a push.
const TURN_START: f32 = 0.5;
/// Pots have no detents; this is their equivalent for TURN_START.
const POT_START_RAD: f32 = 3.0 * PI / 180.0;
/// Closer than this fraction of the knob's radius to its axis, the angle
/// means nothing: ignore the motion until the pointer comes out again.
const DEAD_CENTRE: f32 = 0.15;
/// Lines held while the queue to core 0 is full.
const OUTBOX: usize = 16;

/// The pointer at one frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    /// Display pixels.
    pub x: f32,
    pub y: f32,
    pub down: bool,
    /// Wheel notches since the last sample, + away from the user, which
    /// turns a knob clockwise (up the band, up the volume).
    pub wheel: i32,
    /// Button presses since the last sample. A press and release both
    /// between two samples is a click the levels alone would miss.
    pub presses: u32,
    /// A pointer device is there.
    pub present: bool,
    /// A touch screen: no cursor.
    pub touch: bool,
}

/// One fpctl line being written.
pub struct Line {
    buf: [u8; crate::spsc::LINE],
    len: usize,
}

impl Line {
    pub fn new() -> Line {
        Line { buf: [0; crate::spsc::LINE], len: 0 }
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(self.as_bytes()).unwrap_or("")
    }
}

impl Default for Line {
    fn default() -> Self {
        Line::new()
    }
}

impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        if self.len + b.len() > self.buf.len() {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Active {
    Idle,
    Key { i: usize, since: u64 },
    Knob(Drag),
    Touch { at: (u16, u16), since: u64, sent_at: (u16, u16), sent: u64 },
    /// Pressed on nothing: nothing happens until it is released.
    Nothing,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Drag {
    i: usize,
    since: u64,
    /// The pointer's last angle about the axis, or None while it is too
    /// near the centre to have one.
    last: Option<f32>,
    /// Total sweep either way, radians: has it started turning?
    swept: f32,
    turning: bool,
    /// The push, held down.
    pushing: bool,
    /// Clockwise radians not yet sent as counts (encoders), or the pot's
    /// value as a float.
    pending: f32,
    sent: u64,
}

pub struct Gestures<'a> {
    controls: &'a [Control],
    screen: &'a Screen,
    active: Active,
    was_down: bool,
    /// Encoders: counts sent, + clockwise.
    counts: [i32; MAX_CONTROLS],
    /// Pots: the value, once known (sent from here or seeded from core 0).
    pots: [Option<u8>; MAX_CONTROLS],
    /// Keys held down by a gesture, by table index.
    held: u64,
    outbox: [Option<Line>; OUTBOX],
    /// Lines dropped because the outbox too was full (core 0 not draining).
    pub dropped: u32,
    pub sent: u32,
}

impl<'a> Gestures<'a> {
    pub fn new(controls: &'a [Control], screen: &'a Screen) -> Self {
        assert!(controls.len() <= MAX_CONTROLS);
        Gestures {
            controls,
            screen,
            active: Active::Idle,
            was_down: false,
            counts: [0; MAX_CONTROLS],
            pots: [None; MAX_CONTROLS],
            held: 0,
            outbox: [const { None }; OUTBOX],
            dropped: 0,
            sent: 0,
        }
    }

    // ---- what the renderer shows ----------------------------------

    /// Whether control `i`'s key is held by a gesture.
    pub fn held(&self, i: usize) -> bool {
        self.held >> i & 1 != 0
    }

    /// Control `i`'s angle about its axis, radians, anticlockwise-positive
    /// (clockwise as seen from the front is negative): an encoder's
    /// commanded counts, a pot's value (`mid` until it is known).
    pub fn angle(&self, i: usize) -> f32 {
        let c = &self.controls[i];
        match c.kind {
            Kind::Encoder if c.detents_per_rev > 0 => {
                let step = 2.0 * PI / c.detents_per_rev as f32;
                -((self.counts[i] % c.detents_per_rev as i32) as f32) * step
            }
            Kind::Pot => {
                let v = self.pots[i].unwrap_or(128) as f32;
                -(v / 255.0 - 0.5) * c.range_deg * PI / 180.0
            }
            _ => 0.0,
        }
    }

    pub fn counts(&self, i: usize) -> i32 {
        self.counts[i]
    }

    pub fn pot(&self, i: usize) -> Option<u8> {
        self.pots[i]
    }

    /// The radio's own value for pot `i` (core 0's panel), taken unless
    /// a drag on it is under way, so a pot set by another client is drawn
    /// where it is and the next drag starts from there.
    pub fn seed_pot(&mut self, i: usize, v: u8) {
        if !matches!(self.active, Active::Knob(d) if d.i == i) {
            self.pots[i] = Some(v);
        }
    }

    /// What is under the pointer, for a cursor or a highlight.
    pub fn hover(&self, ray: Option<&Ray>) -> Option<pick::Hit> {
        pick::pick(self.controls, self.screen, ray?)
    }

    // ---- input ----------------------------------------------------

    /// One frame's pointer, with the ray through it from the frame's
    /// camera (None off screen). Lines go to the outbox; `flush` them.
    pub fn frame(&mut self, now_ms: u64, s: &Sample, ray: Option<&Ray>) {
        let down = s.down && s.present;
        if !down && !self.was_down && s.presses > 0 && s.present {
            // A whole click between two frames.
            self.press(now_ms, ray);
            self.release(now_ms, ray);
        } else if down && !self.was_down {
            self.press(now_ms, ray);
        } else if down {
            self.drag(now_ms, ray);
        } else if self.was_down {
            self.release(now_ms, ray);
        }
        self.was_down = down;
        if s.wheel != 0 {
            self.wheel(s.wheel, ray);
        }
    }

    /// Hand the outbox to `push` (the queue to core 0) in order, until it
    /// refuses one.
    pub fn flush(&mut self, mut push: impl FnMut(&[u8]) -> bool) {
        let n = self.outbox.iter().take_while(|l| l.is_some()).count();
        let mut done = 0;
        while done < n && push(self.outbox[done].as_ref().unwrap().as_bytes()) {
            done += 1;
        }
        self.sent += done as u32;
        self.outbox.rotate_left(done);
        for slot in &mut self.outbox[n - done..] {
            *slot = None;
        }
    }

    fn emit(&mut self, args: core::fmt::Arguments) {
        let mut l = Line::new();
        if l.write_fmt(args).is_err() {
            self.dropped += 1;
            return;
        }
        match self.outbox.iter_mut().find(|s| s.is_none()) {
            Some(slot) => *slot = Some(l),
            None => self.dropped += 1,
        }
    }

    fn press(&mut self, now: u64, ray: Option<&Ray>) {
        let Some(hit) = ray.and_then(|r| pick::pick(self.controls, self.screen, r)) else {
            self.active = Active::Nothing;
            return;
        };
        let i = hit.control;
        let c = self.controls[i];
        self.active = match c.kind {
            Kind::Key => {
                self.emit(format_args!("key {} 1", c.name));
                self.held |= 1 << i;
                Active::Key { i, since: now }
            }
            Kind::Touch => {
                let at = hit.lcd.unwrap_or((0, 0));
                self.emit(format_args!("touch {} {}", at.0, at.1));
                Active::Touch { at, since: now, sent_at: at, sent: now }
            }
            Kind::Encoder | Kind::Pot => {
                let has_push = pick::push_of(self.controls, &c).is_some();
                let pending = if c.kind == Kind::Pot { self.pots[i].unwrap_or(128) as f32 } else { 0.0 };
                Active::Knob(Drag {
                    i,
                    since: now,
                    last: ray.and_then(|r| self.angle_at(&c, r)),
                    swept: 0.0,
                    turning: !has_push,
                    pushing: false,
                    pending,
                    sent: 0,
                })
            }
        };
    }

    fn angle_at(&self, c: &Control, ray: &Ray) -> Option<f32> {
        pick::knob_angle(c, ray).and_then(|(a, r)| (r >= DEAD_CENTRE * c.r_out).then_some(a))
    }

    fn drag(&mut self, now: u64, ray: Option<&Ray>) {
        match self.active {
            Active::Knob(mut d) => {
                let c = self.controls[d.i];
                if let Some(a) = ray.and_then(|r| self.angle_at(&c, r)) {
                    if let Some(last) = d.last {
                        let delta = math::wrap(a - last);
                        d.swept += math::abs(delta);
                        if !d.pushing {
                            self.sweep(&c, &mut d, -delta);
                        }
                    }
                    d.last = Some(a);
                }
                if !d.turning && !d.pushing && now - d.since >= PUSH_HOLD_MS
                    && let Some(p) = pick::push_of(self.controls, &c) {
                    self.emit(format_args!("key {} 1", self.controls[p].name));
                    self.held |= 1 << p;
                    d.pushing = true;
                }
                if d.turning && now - d.sent >= SEND_MS {
                    self.send_turn(&c, &mut d, now);
                }
                self.active = Active::Knob(d);
            }
            Active::Touch { since, sent_at, sent, .. } => {
                if let Some((_, at)) = ray.and_then(|r| pick::lcd_hit(self.screen, r, true)) {
                    let (mut sent_at, mut sent) = (sent_at, sent);
                    if at != sent_at && now - sent >= SEND_MS {
                        self.emit(format_args!("touch {} {}", at.0, at.1));
                        (sent_at, sent) = (at, now);
                    }
                    self.active = Active::Touch { at, since, sent_at, sent };
                }
            }
            _ => {}
        }
    }

    /// Add `cw` radians clockwise to a knob drag.
    fn sweep(&mut self, c: &Control, d: &mut Drag, cw: f32) {
        match c.kind {
            Kind::Encoder => d.pending += cw,
            Kind::Pot if c.range_deg > 0.0 => {
                d.pending = (d.pending + cw * 180.0 / PI / c.range_deg * 255.0).clamp(0.0, 255.0)
            }
            _ => {}
        }
        if !d.turning {
            let start = match c.kind {
                Kind::Encoder if c.detents_per_rev > 0 => TURN_START * 2.0 * PI / c.detents_per_rev as f32,
                _ => POT_START_RAD,
            };
            d.turning = d.swept >= start;
        }
    }

    fn send_turn(&mut self, c: &Control, d: &mut Drag, now: u64) {
        let i = d.i;
        match c.kind {
            Kind::Encoder if c.detents_per_rev > 0 => {
                let step = 2.0 * PI / c.detents_per_rev as f32;
                // Toward zero, so the rest stays pending; the hundredth of
                // a detent is for float error, which would otherwise turn
                // an exact half turn into one count short.
                let q = d.pending / step;
                let n = (q + if q < 0.0 { -0.01 } else { 0.01 }) as i32;
                if n != 0 {
                    self.emit(format_args!("enc {} {}", c.name, n));
                    self.counts[i] += n;
                    d.pending -= n as f32 * step;
                    d.sent = now;
                }
            }
            Kind::Pot => {
                let v = (d.pending + 0.5) as u8;
                if self.pots[i] != Some(v) {
                    self.emit(format_args!("pot {} {}", c.name, v));
                    self.pots[i] = Some(v);
                    d.sent = now;
                }
            }
            _ => {}
        }
    }

    fn release(&mut self, now: u64, ray: Option<&Ray>) {
        match self.active {
            Active::Key { i, since } => {
                let name = self.controls[i].name;
                let held = now.saturating_sub(since);
                if held >= MIN_PRESS_MS {
                    self.emit(format_args!("key {name} 0"));
                } else {
                    self.emit(format_args!("press {name} {}", MIN_PRESS_MS - held));
                }
                self.held &= !(1 << i);
            }
            Active::Knob(mut d) => {
                let c = self.controls[d.i];
                self.drag(now, ray);
                if let Active::Knob(latest) = self.active {
                    d = latest;
                }
                let push = pick::push_of(self.controls, &c);
                if d.pushing {
                    let p = push.unwrap();
                    self.emit(format_args!("key {} 0", self.controls[p].name));
                    self.held &= !(1 << p);
                } else if d.turning {
                    self.send_turn(&c, &mut d, now);
                } else if let Some(p) = push {
                    self.emit(format_args!("press {}", self.controls[p].name));
                }
            }
            Active::Touch { at, since, sent_at, .. } => {
                if now.saturating_sub(since) < MIN_PRESS_MS {
                    self.emit(format_args!("tap {} {}", at.0, at.1));
                } else {
                    if at != sent_at {
                        self.emit(format_args!("touch {} {}", at.0, at.1));
                    }
                    self.emit(format_args!("release"));
                }
            }
            Active::Idle | Active::Nothing => {}
        }
        self.active = Active::Idle;
    }

    fn wheel(&mut self, notches: i32, ray: Option<&Ray>) {
        let Some(hit) = ray.and_then(|r| pick::pick(self.controls, self.screen, r)) else { return };
        let i = hit.control;
        let c = self.controls[i];
        if matches!(self.active, Active::Knob(d) if d.i == i) {
            return; // being dragged: the drag owns it
        }
        match c.kind {
            Kind::Encoder => {
                self.emit(format_args!("enc {} {}", c.name, notches));
                self.counts[i] += notches;
            }
            Kind::Pot => {
                let v = (self.pots[i].unwrap_or(128) as i32 + notches * WHEEL_POT_STEP).clamp(0, 255) as u8;
                if self.pots[i] != Some(v) {
                    self.emit(format_args!("pot {} {}", c.name, v));
                    self.pots[i] = Some(v);
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pick::tests::{FULL_HD, face_on, panel};
    use crate::pick::{project, ray};
    use radio3d::panel::{Control, Screen};

    /// A pointer driven over the test panel through the face-on camera,
    /// collecting what the gestures send.
    struct Rig {
        c: [Control; 6],
        s: Screen,
    }

    impl Rig {
        fn new() -> Rig {
            let (c5, s) = panel();
            let mut af = c5[2];
            af.name = "AF";
            af.kind = Kind::Pot;
            af.node = 30;
            af.pivot = [-0.0779, 0.0286, 0.0];
            af.min = [-0.0879, 0.0186, 0.0];
            af.max = [-0.0679, 0.0386, 0.0148];
            af.detents_per_rev = 0;
            af.range_deg = 270.0;
            Rig { c: [c5[0], c5[1], c5[2], c5[3], c5[4], af], s }
        }

        /// Run `f` with gestures over this rig's table.
        fn with<R>(&mut self, g: &mut Option<Gestures<'static>>, f: impl FnOnce(&mut Gestures<'static>) -> R) -> R {
            if g.is_none() {
                // The table outlives every gesture in a test.
                let c: &'static [Control] = Box::leak(Box::new(self.c));
                let s: &'static Screen = Box::leak(Box::new(self.s));
                *g = Some(Gestures::new(c, s));
            }
            f(g.as_mut().unwrap())
        }
    }

    /// Where model point `p` is on the display.
    fn px(p: [f32; 3]) -> (f32, f32) {
        project(&face_on(), p, FULL_HD).unwrap()
    }

    fn step(g: &mut Gestures, now: &mut u64, at: (f32, f32), down: bool, wheel: i32, out: &mut Vec<String>) {
        let r = ray(&face_on(), at, FULL_HD);
        g.frame(*now, &Sample { x: at.0, y: at.1, down, wheel, presses: 0, present: true, touch: false }, r.as_ref());
        g.flush(|l| {
            out.push(String::from_utf8(l.to_vec()).unwrap());
            true
        });
        *now += 16;
    }

    const MENU: [f32; 3] = [-0.045, 0.0134, 0.003];
    const PBT: [f32; 2] = [-0.0767, 0.0736];

    fn rim(r: f32, deg: f32, z: f32) -> [f32; 3] {
        let a = deg.to_radians();
        [PBT[0] + r * a.cos(), PBT[1] + r * a.sin(), z]
    }

    #[test]
    fn a_click_on_a_key_is_down_then_up_held_long_enough() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (1000, Vec::new());
        rig.with(&mut g, |g| {
            step(g, &mut now, px(MENU), true, 0, &mut out);
            assert!(g.held(0));
            step(g, &mut now, px(MENU), false, 0, &mut out);
            assert!(!g.held(0));
        });
        // Released after 16 ms: the rest of the floor is fpctl's timer.
        assert_eq!(out, ["key MENU 1", "press MENU 134"]);
    }

    #[test]
    fn a_long_press_holds_the_key_until_release() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            for _ in 0..80 {
                step(g, &mut now, px(MENU), true, 0, &mut out);
            }
            assert!(g.held(0));
            step(g, &mut now, px(MENU), false, 0, &mut out);
        });
        assert_eq!(out, ["key MENU 1", "key MENU 0"]);
    }

    #[test]
    fn a_click_between_two_frames_is_still_a_click() {
        let mut rig = Rig::new();
        let mut g = None;
        rig.with(&mut g, |g| {
            let at = px(MENU);
            let r = ray(&face_on(), at, FULL_HD);
            g.frame(0, &Sample { x: at.0, y: at.1, down: false, wheel: 0, presses: 1, present: true, touch: false }, r.as_ref());
            let mut out = Vec::new();
            g.flush(|l| {
                out.push(String::from_utf8(l.to_vec()).unwrap());
                true
            });
            assert_eq!(out, ["key MENU 1", "press MENU 150"]);
        });
    }

    /// Circle the inner PBT knob by `deg` degrees (+ anticlockwise) in
    /// steps of 5 degrees, from 12 o'clock.
    fn circle(g: &mut Gestures, now: &mut u64, deg: f32, release: bool, out: &mut Vec<String>) {
        let n = (deg.abs() / 5.0) as i32;
        for k in 0..=n {
            let a = 90.0 + deg.signum() * 5.0 * k as f32;
            step(g, now, px(rim(0.006, a, 0.0148)), true, 0, out);
        }
        if release {
            step(g, now, px(rim(0.006, 90.0 + deg, 0.0148)), false, 0, out);
        }
    }

    #[test]
    fn a_drag_round_a_knob_turns_it_a_count_a_detent() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        let counts = rig.with(&mut g, |g| {
            // 24 detents a turn: 15 degrees each. A clockwise half turn
            // is 12 counts, + being clockwise.
            circle(g, &mut now, -180.0, true, &mut out);
            g.counts(2)
        });
        let sum: i32 = out.iter().map(|l| l.strip_prefix("enc PBT_IN ").unwrap().parse::<i32>().unwrap()).sum();
        assert_eq!((sum, counts), (12, 12), "{out:?}");
        // Gathered: at most one line every SEND_MS, though the pointer
        // moves every frame.
        assert!(out.len() as u64 <= 37 * 16 / SEND_MS + 1, "{out:?}");
        // And the knob is drawn half a turn clockwise.
        let a = rig.with(&mut g, |g| g.angle(2));
        assert!((a + PI).abs() < 1e-4 || (a - PI).abs() < 1e-4, "{a}");
    }

    #[test]
    fn anticlockwise_is_negative_and_partial_detents_are_kept() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            // 40 degrees anticlockwise: two whole detents; the 10 left over
            // wait for more.
            circle(g, &mut now, 40.0, false, &mut out);
            circle(g, &mut now, 0.0, false, &mut out);
            for _ in 0..4 {
                step(g, &mut now, px(rim(0.006, 130.0, 0.0148)), true, 0, &mut out);
            }
            assert_eq!(g.counts(2), -2);
            // Five more degrees makes the third.
            for _ in 0..4 {
                step(g, &mut now, px(rim(0.006, 135.0, 0.0148)), true, 0, &mut out);
            }
            step(g, &mut now, px(rim(0.006, 135.0, 0.0148)), false, 0, &mut out);
            assert_eq!(g.counts(2), -3);
        });
    }

    #[test]
    fn a_still_press_on_a_knob_with_a_push_is_the_push() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            let at = px(rim(0.004, 30.0, 0.0148));
            for _ in 0..6 {
                step(g, &mut now, at, true, 0, &mut out);
            }
            step(g, &mut now, at, false, 0, &mut out);
        });
        assert_eq!(out, ["press PBT_CLR"]);
    }

    #[test]
    fn held_still_the_push_stays_down_until_release() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            let at = px(rim(0.004, 30.0, 0.0148));
            for _ in 0..40 {
                step(g, &mut now, at, true, 0, &mut out);
            }
            assert!(g.held(1), "PBT_CLR drawn down");
            // Moving now does not turn it: it is being pushed.
            circle(g, &mut now, -90.0, false, &mut out);
            step(g, &mut now, at, false, 0, &mut out);
        });
        assert_eq!(out, ["key PBT_CLR 1", "key PBT_CLR 0"]);
    }

    #[test]
    fn the_outer_ring_turns_at_once_having_no_push() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            for k in 0..=6 {
                let a = (90.0 - 5.0 * k as f32).to_radians();
                let p = [PBT[0] + 0.0116 * a.cos(), PBT[1] + 0.0116 * a.sin(), 0.0065];
                step(g, &mut now, px(p), true, 0, &mut out);
            }
            step(g, &mut now, px(rim(0.0116, 60.0, 0.0065)), false, 0, &mut out);
        });
        let n: Vec<i32> = out.iter().map(|l| l.strip_prefix("enc PBT_OUT ").unwrap().parse().unwrap()).collect();
        assert_eq!(n.iter().sum::<i32>(), 2, "{out:?}");
    }

    #[test]
    fn the_wheel_turns_the_knob_under_the_pointer() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            step(g, &mut now, px(rim(0.003, 0.0, 0.0148)), false, 3, &mut out);
            step(g, &mut now, px(rim(0.0116, 0.0, 0.0065)), false, -1, &mut out);
            step(g, &mut now, px(MENU), false, 2, &mut out);
            g.seed_pot(5, 100);
            step(g, &mut now, px([-0.0779, 0.0286, 0.0148]), false, 2, &mut out);
            step(g, &mut now, px([-0.0779, 0.0286, 0.0148]), false, -40, &mut out);
        });
        assert_eq!(out, ["enc PBT_IN 3", "enc PBT_OUT -1", "pot AF 116", "pot AF 0"]);
    }

    #[test]
    fn a_drag_on_a_pot_sets_its_value_by_angle() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        let (v, a) = rig.with(&mut g, |g| {
            g.seed_pot(5, 128);
            // 270 degrees is the whole travel: a clockwise 54 degrees is a
            // fifth of it, 51 steps of 255.
            for k in 0..=18 {
                let d = (90.0 - 3.0 * k as f32).to_radians();
                step(g, &mut now, px([-0.0779 + 0.006 * d.cos(), 0.0286 + 0.006 * d.sin(), 0.0148]), true, 0, &mut out);
            }
            step(g, &mut now, px([-0.0779 + 0.006 * 36f32.to_radians().cos(), 0.0286 + 0.006 * 36f32.to_radians().sin(), 0.0148]), false, 0, &mut out);
            (g.pot(5), g.angle(5))
        });
        assert_eq!(out.last().map(String::as_str), Some("pot AF 179"), "{out:?}");
        assert_eq!(v, Some(179));
        // Drawn clockwise of the rest pose: negative.
        assert!((a - -((179.0 / 255.0 - 0.5) * 270f32.to_radians())).abs() < 1e-5);
    }

    #[test]
    fn a_seed_does_not_fight_a_drag() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            g.seed_pot(5, 10);
            let at = px([-0.0779 + 0.006, 0.0286, 0.0148]);
            step(g, &mut now, at, true, 0, &mut out);
            g.seed_pot(5, 200);
            assert_eq!(g.pot(5), Some(10));
            step(g, &mut now, at, false, 0, &mut out);
            g.seed_pot(5, 200);
            assert_eq!(g.pot(5), Some(200));
        });
    }

    #[test]
    fn a_touch_on_the_lcd_follows_the_finger_then_lifts() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        let lcd = |x: f32, y: f32| px([-0.053 + (x + 0.5) / 480.0 * 0.096, 0.08 - (y + 0.5) / 272.0 * 0.0544, -0.0009]);
        rig.with(&mut g, |g| {
            step(g, &mut now, lcd(100.0, 50.0), true, 0, &mut out);
            for k in 1..=10 {
                step(g, &mut now, lcd(100.0 + 10.0 * k as f32, 50.0), true, 0, &mut out);
            }
            // Off the glass: it stays at the edge.
            step(g, &mut now, px([0.06, 0.05, -0.0009]), true, 0, &mut out);
            for _ in 0..3 {
                step(g, &mut now, px([0.06, 0.05, -0.0009]), true, 0, &mut out);
            }
            step(g, &mut now, px([0.06, 0.05, -0.0009]), false, 0, &mut out);
        });
        assert_eq!(out.first().map(String::as_str), Some("touch 100 50"));
        assert!(out.iter().any(|l| l.starts_with("touch 479 ")), "{out:?}");
        assert_eq!(out.last().map(String::as_str), Some("release"));
        // At most one move every SEND_MS.
        assert!(out.len() <= 2 + (16 * 15) / SEND_MS as usize + 1, "{out:?}");
    }

    #[test]
    fn a_quick_touch_is_a_tap() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            let at = px([-0.005, 0.05, -0.0009]);
            step(g, &mut now, at, true, 0, &mut out);
            step(g, &mut now, at, false, 0, &mut out);
        });
        assert_eq!(out.len(), 2);
        assert!(out[0].starts_with("touch ") && out[1].starts_with("tap "), "{out:?}");
        assert_eq!(out[0][6..], out[1][4..]);
    }

    #[test]
    fn a_press_on_nothing_does_nothing() {
        let mut rig = Rig::new();
        let mut g = None;
        let (mut now, mut out) = (0, Vec::new());
        rig.with(&mut g, |g| {
            let off = px([0.11, 0.09, 0.0]);
            step(g, &mut now, off, true, 0, &mut out);
            // Dragged onto a key, it still does nothing.
            step(g, &mut now, px(MENU), true, 0, &mut out);
            step(g, &mut now, px(MENU), false, 0, &mut out);
        });
        assert!(out.is_empty(), "{out:?}");
    }

    #[test]
    fn a_full_queue_keeps_lines_in_order_for_the_next_frame() {
        let mut rig = Rig::new();
        let mut g = None;
        rig.with(&mut g, |g| {
            let mut now = 0;
            let mut refuse = |_: &[u8]| false;
            for _ in 0..3 {
                let at = px(MENU);
                let r = ray(&face_on(), at, FULL_HD);
                g.frame(now, &Sample { x: at.0, y: at.1, down: true, present: true, ..Sample::default() }, r.as_ref());
                g.flush(&mut refuse);
                now += 200;
                g.frame(now, &Sample { x: at.0, y: at.1, down: false, present: true, ..Sample::default() }, r.as_ref());
                g.flush(&mut refuse);
                now += 200;
            }
            let mut out = Vec::new();
            g.flush(|l| {
                out.push(String::from_utf8(l.to_vec()).unwrap());
                true
            });
            assert_eq!(out, ["key MENU 1", "key MENU 0", "key MENU 1", "key MENU 0", "key MENU 1", "key MENU 0"]);
            assert_eq!(g.dropped, 0);
        });
    }
}
