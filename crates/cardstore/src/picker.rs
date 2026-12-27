//! The picker's behaviour, apart from its I/O: which radios it offers,
//! the countdown to the default, and what a click, a wheel notch or a
//! `radio` line does. hv's launcher draws it and moves the bytes.
//!
//! - **Power-on:** the default (the last radio chosen) starts by itself
//!   after `AUTO_START_MS`, so a board nobody is at comes up as a radio.
//! - **`radio pick` with no name** (someone asked for the page): no
//!   countdown, until `RESUME_MS` of nobody choosing, after which the
//!   default starts after all; a board left on the page by a remote user
//!   who went away still ends up a radio.
//! - **`radio pick NAME`** from a running radio: that radio, at once.
//! - Any choice by a person (a click, the wheel, `radio stay`) stops the
//!   countdown: someone is there.

use crate::command::Command;
use crate::handoff::Pick;
use crate::store::{Directory, LABEL, NAME, RADIOS, Text};
use core::fmt::Write;

pub const AUTO_START_MS: u64 = 10_000;
pub const RESUME_MS: u64 = 300_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Radio(usize),
    HostOs,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Item {
    pub target: Target,
    pub name: Text<NAME>,
    pub label: Text<LABEL>,
}

/// What a line or a click asks the launcher to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Nothing,
    Launch(Target),
    Revert,
}

pub const ITEMS: usize = RADIOS + 1;

pub struct Picker {
    pub items: [Option<Item>; ITEMS],
    pub n: usize,
    pub selected: usize,
    /// When the selected item starts by itself (launcher milliseconds).
    pub deadline: Option<u64>,
}

/// A row on the page, in display pixels (input::share::DISPLAY, 1920 x
/// 1080, the space pointer events come in): x, y, width, height.
pub type Rect = (u32, u32, u32, u32);
pub const DISPLAY: (u32, u32) = (1920, 1080);
const ROW_X: u32 = 410;
const ROW_W: u32 = 1100;
const ROW_Y: u32 = 280;
const ROW_H: u32 = 116;
const ROW_STEP: u32 = 136;

pub fn row(i: usize) -> Rect {
    (ROW_X, ROW_Y + i as u32 * ROW_STEP, ROW_W, ROW_H)
}

pub fn host_os_item() -> Item {
    Item {
        target: Target::HostOs,
        name: Text::new("hostos").unwrap(),
        label: Text::new("HostOS").unwrap(),
    }
}

impl Picker {
    pub fn new(dir: &Directory, host_os: bool, note: Option<Pick>, now: u64) -> (Self, Outcome) {
        let mut items = [None; ITEMS];
        let mut n = 0;
        for (i, e) in dir.entries.iter().enumerate() {
            if e.present() {
                items[n] = Some(Item { target: Target::Radio(i), name: e.name, label: e.label });
                n += 1;
            }
        }
        if host_os {
            items[n] = Some(host_os_item());
            n += 1;
        }
        let default = dir.start_by_default();
        let selected = items[..n].iter().position(|it| default.is_some_and(|d| it.is_some_and(|it| it.target == Target::Radio(d)))).unwrap_or(0);
        let mut p = Picker { items, n, selected, deadline: None };
        let has_radio = default.is_some();
        let outcome = match note {
            None => {
                p.deadline = has_radio.then_some(now + AUTO_START_MS);
                Outcome::Nothing
            }
            Some(Pick::Wait) => {
                p.deadline = has_radio.then_some(now + RESUME_MS);
                Outcome::Nothing
            }
            Some(Pick::Start(i)) if p.index_of(Target::Radio(i as usize)).is_some() => Outcome::Launch(Target::Radio(i as usize)),
            Some(Pick::HostOs) if host_os => Outcome::Launch(Target::HostOs),
            // Asked for something no longer there: the page, waiting.
            Some(_) => {
                p.deadline = has_radio.then_some(now + RESUME_MS);
                Outcome::Nothing
            }
        };
        (p, outcome)
    }

    fn index_of(&self, t: Target) -> Option<usize> {
        self.items[..self.n].iter().position(|it| it.is_some_and(|it| it.target == t))
    }

    fn by_name(&self, name: &str) -> Option<Target> {
        self.items[..self.n].iter().flatten().find(|it| it.name.as_str() == name).map(|it| it.target)
    }

    /// The countdown ran out: the selected item, which is the default
    /// unless someone moved the selection (and then there is no countdown).
    pub fn tick(&mut self, now: u64) -> Outcome {
        match self.deadline {
            Some(d) if now >= d && self.n > 0 => {
                self.deadline = None;
                match self.items[self.selected] {
                    Some(Item { target: t @ Target::Radio(_), .. }) => Outcome::Launch(t),
                    _ => Outcome::Nothing,
                }
            }
            _ => Outcome::Nothing,
        }
    }

    pub fn seconds_left(&self, now: u64) -> Option<u64> {
        self.deadline.map(|d| d.saturating_sub(now).div_ceil(1000))
    }

    pub fn click(&mut self, x: u32, y: u32) -> Outcome {
        for i in 0..self.n {
            let (rx, ry, rw, rh) = row(i);
            if (rx..rx + rw).contains(&x) && (ry..ry + rh).contains(&y) {
                self.selected = i;
                self.deadline = None;
                return self.items[i].map_or(Outcome::Nothing, |it| Outcome::Launch(it.target));
            }
        }
        Outcome::Nothing
    }

    /// Notches away from the user move the selection up.
    pub fn wheel(&mut self, notches: i8) {
        if self.n == 0 || notches == 0 {
            return;
        }
        self.deadline = None;
        let n = self.n as i32;
        self.selected = ((self.selected as i32 - notches as i32).rem_euclid(n)) as usize;
    }

    pub fn command(&mut self, c: Command, dir: &Directory, host_os: bool, reply: &mut impl Write) -> Outcome {
        match c {
            Command::List => {
                let _ = list_reply(reply, "picker", dir, host_os);
                Outcome::Nothing
            }
            Command::Stay | Command::Pick(None) => {
                self.deadline = None;
                let _ = write!(reply, "ok picker waiting");
                Outcome::Nothing
            }
            Command::Pick(Some(name)) => match self.by_name(name) {
                Some(t) => {
                    self.deadline = None;
                    if let Some(i) = self.index_of(t) {
                        self.selected = i;
                    }
                    let _ = write!(reply, "ok starting {name}");
                    Outcome::Launch(t)
                }
                None => {
                    let _ = write!(reply, "err no such radio");
                    Outcome::Nothing
                }
            },
            Command::Revert => {
                let _ = write!(reply, "ok reverting: zboot starts the host OS from now on");
                Outcome::Revert
            }
        }
    }
}

/// `radio list`'s reply, from the picker or a running radio:
/// `ok current=NAME default=NAME radios=NAME:LABEL,...`.
pub fn list_reply(out: &mut impl Write, current: &str, dir: &Directory, host_os: bool) -> core::fmt::Result {
    let default = dir.start_by_default().map(|i| dir.entries[i].name);
    write!(out, "ok current={current} default={}", default.as_ref().map_or("none", |n| n.as_str()))?;
    write!(out, " radios=")?;
    let mut first = true;
    let mut item = |out: &mut dyn Write, name: &str, label: &str| -> core::fmt::Result {
        if !first {
            out.write_char(',')?;
        }
        first = false;
        write!(out, "{name}:")?;
        // A label is shown as it is, but the list is split on ',' and ':'
        // and on spaces, so those become '_'.
        for ch in label.chars() {
            out.write_char(if matches!(ch, ',' | ':' | ' ') { '_' } else { ch })?;
        }
        Ok(())
    };
    for e in dir.entries.iter().filter(|e| e.present()) {
        item(out, e.name.as_str(), e.label.as_str())?;
    }
    if host_os {
        item(out, "hostos", "HostOS")?;
    }
    Ok(())
}

/// A reply line built without allocation.
pub struct Line {
    pub buf: [u8; 512],
    pub len: usize,
}

impl Line {
    pub const fn new() -> Self {
        Line { buf: [0; 512], len: 0 }
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl Default for Line {
    fn default() -> Self {
        Self::new()
    }
}

impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::command::parse;
    use crate::store::Entry;

    fn dir() -> Directory {
        let mut d = Directory::EMPTY;
        for (i, (n, l)) in [("ic7300", "IC-7300"), ("ic9700", "IC-9700")].iter().enumerate() {
            d.entries[i] = Entry {
                name: Text::new(n).unwrap(),
                label: Text::new(l).unwrap(),
                image_len: 100,
                image_crc: 0,
                eeprom_len: 16,
            };
        }
        d
    }

    #[test]
    fn power_on_starts_the_default_after_the_countdown() {
        let mut d = dir();
        d.default = 1;
        let (mut p, now) = Picker::new(&d, true, None, 1000);
        assert_eq!(now, Outcome::Nothing);
        assert_eq!((p.n, p.selected), (3, 1));
        assert_eq!(p.seconds_left(1000), Some(10));
        assert_eq!(p.tick(10_999), Outcome::Nothing);
        assert_eq!(p.tick(11_000), Outcome::Launch(Target::Radio(1)));
        assert_eq!(p.tick(20_000), Outcome::Nothing, "once");
    }

    #[test]
    fn with_no_default_chosen_the_first_radio_starts() {
        let (mut p, _) = Picker::new(&dir(), true, None, 0);
        assert_eq!(p.tick(AUTO_START_MS), Outcome::Launch(Target::Radio(0)));
    }

    #[test]
    fn an_empty_store_never_counts_down() {
        let (mut p, _) = Picker::new(&Directory::EMPTY, true, None, 0);
        assert_eq!(p.deadline, None);
        assert_eq!(p.tick(1 << 40), Outcome::Nothing);
        assert_eq!(p.items[0], Some(host_os_item()));
    }

    #[test]
    fn going_back_to_the_picker_waits_for_a_choice_then_resumes() {
        let (mut p, _) = Picker::new(&dir(), false, Some(Pick::Wait), 0);
        assert_eq!(p.tick(AUTO_START_MS * 2), Outcome::Nothing);
        assert_eq!(p.tick(RESUME_MS), Outcome::Launch(Target::Radio(0)));
    }

    #[test]
    fn a_radio_asked_for_by_name_starts_at_once() {
        let (_, o) = Picker::new(&dir(), true, Some(Pick::Start(1)), 0);
        assert_eq!(o, Outcome::Launch(Target::Radio(1)));
        let (_, o) = Picker::new(&dir(), true, Some(Pick::HostOs), 0);
        assert_eq!(o, Outcome::Launch(Target::HostOs));
        let (p, o) = Picker::new(&dir(), false, Some(Pick::HostOs), 0);
        assert_eq!(o, Outcome::Nothing, "the host OS is not there to start");
        assert!(p.deadline.is_some());
        let (_, o) = Picker::new(&dir(), true, Some(Pick::Start(3)), 0);
        assert_eq!(o, Outcome::Nothing, "radio 3 is not installed");
    }

    #[test]
    fn clicks_pick_the_row_under_them() {
        let (mut p, _) = Picker::new(&dir(), true, None, 0);
        let (x, y, w, h) = row(1);
        assert_eq!(p.click(x + w / 2, y + h / 2), Outcome::Launch(Target::Radio(1)));
        let (x, y, _, h) = row(2);
        assert_eq!(p.click(x + 1, y + h - 1), Outcome::Launch(Target::HostOs));
        assert_eq!(p.click(5, 5), Outcome::Nothing);
        let (x, y, _, _) = row(3);
        assert_eq!(p.click(x + 1, y + 1), Outcome::Nothing, "no fourth row");
        // Every row is on the display.
        let (_, y, _, h) = row(ITEMS - 1);
        assert!(y + h <= 1000);
    }

    #[test]
    fn the_wheel_moves_the_selection_and_stops_the_countdown() {
        let (mut p, _) = Picker::new(&dir(), true, None, 0);
        p.wheel(-1);
        assert_eq!((p.selected, p.deadline), (1, None));
        p.wheel(-2);
        assert_eq!(p.selected, 0, "wraps");
        p.wheel(1);
        assert_eq!(p.selected, 2);
        assert_eq!(p.tick(1 << 40), Outcome::Nothing);
    }

    #[test]
    fn the_lines() {
        let d = dir();
        let (mut p, _) = Picker::new(&d, true, None, 0);
        let mut l = Line::new();
        assert_eq!(p.command(parse("radio list").unwrap(), &d, true, &mut l), Outcome::Nothing);
        assert_eq!(l.as_str(), "ok current=picker default=ic7300 radios=ic7300:IC-7300,ic9700:IC-9700,hostos:HostOS");
        l.clear();
        assert_eq!(p.command(parse("radio pick ic9700").unwrap(), &d, true, &mut l), Outcome::Launch(Target::Radio(1)));
        assert_eq!(l.as_str(), "ok starting ic9700");
        l.clear();
        assert_eq!(p.command(parse("radio pick ic705").unwrap(), &d, true, &mut l), Outcome::Nothing);
        assert_eq!(l.as_str(), "err no such radio");
        l.clear();
        p.deadline = Some(5);
        assert_eq!(p.command(parse("radio stay").unwrap(), &d, true, &mut l), Outcome::Nothing);
        assert_eq!(p.deadline, None);
        l.clear();
        assert_eq!(p.command(parse("card revert").unwrap(), &d, true, &mut l), Outcome::Revert);
    }

    #[test]
    fn labels_cannot_break_the_list() {
        let mut d = dir();
        d.entries[0].label = Text::new("IC 7300, mine: x").unwrap();
        let mut l = Line::new();
        list_reply(&mut l, "ic7300", &d, false).unwrap();
        assert_eq!(l.as_str(), "ok current=ic7300 default=ic7300 radios=ic7300:IC_7300__mine__x,ic9700:IC-9700");
    }
}
