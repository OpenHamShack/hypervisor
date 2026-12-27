//! A stream controller as the radio's front panel: what each key, button
//! and knob of an Ajazz AKP03E does on each radio, and the fpctl lines
//! that come of it.
//!
//! The maintainer asked on 23 Nov for an AKP03E (six keys with little screens,
//! three knobs that also press, three plain buttons) to work the radio on
//! the Pi 4, so that the flat panel's on-screen key strip can go and the
//! radio's LCD has the whole touchscreen. The driver lives on the network
//! core (host/net usb3.rs); this module is the part with no hardware in
//! it - the device's input reports decoded, the per-radio table, and the
//! state that turns events into lines - so all of it is tested here.
//!
//! **Lines, not a private path.** As for the 3D gestures and the flat
//! panel, everything leaves as fpctl text (`key MENU 1`, `enc MAIN_DIAL
//! 3`, `pot AF 140`) and core 0 runs it through the same Fpctl as a
//! network client's, so the radio cannot tell the deck from anything
//! else, and a key held on the deck is held on the radio (the radio's own
//! long-press meanings work: hold SPEECH/LOCK to lock).
//!
//! **One table per radio** ([`MAPPINGS`], by the radio's `NAME`), the same
//! shape the flat panel's strips have, so the IC-9700 and IC-705 get
//! theirs by adding a row.

/// Whether a stream controller is connected and working, from its driver
/// on core 3: the flat panel leaves its on-screen strip out while it is
/// (hv panel2d.rs), and puts it back when the controller goes.
pub static CONNECTED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// The controls, numbered as the sibling kernel's driver numbers them (kernel
/// platform stream.rs): the six screen keys left to right, top row first,
/// the three buttons under them, the three knobs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Control {
    K1 = 1,
    K2,
    K3,
    K4,
    K5,
    K6,
    B1,
    B2,
    B3,
    D1,
    D2,
    D3,
}

impl Control {
    pub const ALL: [Control; 12] = [
        Control::K1,
        Control::K2,
        Control::K3,
        Control::K4,
        Control::K5,
        Control::K6,
        Control::B1,
        Control::B2,
        Control::B3,
        Control::D1,
        Control::D2,
        Control::D3,
    ];

    pub fn from_id(id: u8) -> Option<Control> {
        Control::ALL.get((id as usize).wrapping_sub(1)).copied()
    }

    pub fn name(self) -> &'static str {
        ["K1", "K2", "K3", "K4", "K5", "K6", "B1", "B2", "B3", "D1", "D2", "D3"][self as usize - 1]
    }

    fn index(self) -> usize {
        self as usize - 1
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Press,
    Release,
    /// A knob's detents, + clockwise.
    Turn(i8),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    pub control: Control,
    pub action: Action,
}

/// One input report, as the device sends it on its interrupt IN endpoint
/// (no report id byte on the wire): `ACK\0\0OK`, then the control's code
/// in byte 9 and, for a key or a knob's push, 1 pressed / 0 released in
/// byte 10. A turn is its own code per direction and carries no state.
/// The codes are measured (the companion stream-deck app's
/// app/controller.py KNOWN_PADS, learned by pressing each control) and
/// the sibling kernel's decoder agrees with them. Anything else - the device's
/// answers to our own commands among them - is None.
pub fn decode(report: &[u8]) -> Option<Event> {
    if report.len() < 11 || &report[..7] != b"ACK\0\0OK" {
        return None;
    }
    let (id, turn) = match report[9] {
        n @ 1..=6 => (n, 0),
        0x25 => (7, 0),
        0x30 => (8, 0),
        0x31 => (9, 0),
        0x35 => (10, 0),
        0x33 => (11, 0),
        0x34 => (12, 0),
        0x51 => (10, 1),
        0x50 => (10, -1),
        0x91 => (11, 1),
        0x90 => (11, -1),
        0x61 => (12, 1),
        0x60 => (12, -1),
        _ => return None,
    };
    let action = if turn != 0 {
        Action::Turn(turn)
    } else if report[10] != 0 {
        Action::Press
    } else {
        Action::Release
    };
    Some(Event { control: Control::from_id(id)?, action })
}

/// What turning a knob does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turn {
    /// An fpctl encoder, this many counts a detent.
    Enc(&'static str, i8),
    /// An fpctl pot (0..255): its name, its index in the radio's pot list
    /// (for the value core 0 publishes, share::PANEL), and the step a
    /// detent moves it.
    Pot(&'static str, u8, u8),
}

/// What pressing something does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Push {
    /// An fpctl key, held for as long as the control is: the radio's own
    /// long-press meanings work as on its panel.
    Key(&'static str),
    /// The knob's pot to 0 and back to where it was (a mute): for a pot
    /// knob, which on the radio has no push of its own.
    Mute,
    /// Show page n (0-2) on the screen keys: B1-B3.
    Page(u8),
    Nothing,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dial {
    pub turn: Turn,
    pub push: Push,
}

/// A CI-V read that says whether a function is on (the radios' CI-V
/// references): the command, its sub-command if it has one. The reply's
/// first data byte is the state, 0 off and anything else on (the 7300's
/// preamp answers 1 or 2, its attenuator 0x20).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Query {
    pub cmd: u8,
    pub sub: Option<u8>,
}

/// A key on a page: the fpctl key, its face's label (up to two lines,
/// split at '\n', each short enough to read on a 64-pixel key), and, for
/// an on/off function, the CI-V reads that say whether it is on (on if any
/// is). A key with an empty name has nothing on it: a blank face, no line
/// sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Key {
    pub name: &'static str,
    pub label: &'static str,
    pub state: &'static [Query],
    pub kind: Kind,
}

/// How a key's reads make its state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// On if any read is non-zero, off if all are zero.
    Toggle,
    /// Reads [preamp, attenuator] (23 Nov: a colour each for off,
    /// P.AMP 1, P.AMP 2 and ATT; ATT wins whatever the preamp says).
    PreampAtt,
}

/// What a key shows, as read from the radio.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lit {
    Off,
    On,
    Preamp1,
    Preamp2,
    Att,
}

impl Lit {
    /// Its key's background: the plain key when off; green for an on/off
    /// function that is on; blue for P.AMP 1, purple for P.AMP 2 and
    /// orange for ATT, picked to be told apart at a glance on a 64-pixel
    /// key.
    pub const fn paper(self) -> u32 {
        match self {
            Lit::Off => PLAIN,
            Lit::On => 0x1e_7a34,
            Lit::Preamp1 => 0x1f_5fc8,
            Lit::Preamp2 => 0x8a_2fb0,
            Lit::Att => 0xc8_6414,
        }
    }

    fn code(self) -> u8 {
        self as u8 + 1
    }
}

/// The plain key's background (and an unknown state's).
pub const PLAIN: u32 = 0x30_3438;

/// A key's label for its state: the P.AMP/ATT key says which.
pub fn label_for(k: &Key, lit: Option<Lit>) -> &'static str {
    match (k.kind, lit) {
        (Kind::PreampAtt, Some(Lit::Preamp1)) => "P.AMP\n1",
        (Kind::PreampAtt, Some(Lit::Preamp2)) => "P.AMP\n2",
        (Kind::PreampAtt, Some(Lit::Att)) => "ATT",
        _ => k.label,
    }
}

/// A key's state from its reads' raw values (None: not read yet, or
/// refused).
pub fn combine(k: &Key, seen: &[Option<u8>; 2]) -> Option<Lit> {
    let s = &seen[..k.state.len().min(2)];
    match k.kind {
        _ if s.is_empty() => None,
        Kind::Toggle => {
            if s.iter().any(|v| v.is_some_and(|v| v != 0)) {
                Some(Lit::On)
            } else if s.iter().all(|v| *v == Some(0)) {
                Some(Lit::Off)
            } else {
                None
            }
        }
        Kind::PreampAtt => match (s.first().copied().flatten(), s.get(1).copied().flatten()) {
            (_, Some(a)) if a != 0 => Some(Lit::Att),
            (Some(p), Some(0)) | (Some(p), None) if s.len() == 1 => Some(preamp(p)),
            (Some(p), Some(0)) => Some(preamp(p)),
            _ => None,
        },
    }
}

fn preamp(p: u8) -> Lit {
    match p {
        0 => Lit::Off,
        1 => Lit::Preamp1,
        _ => Lit::Preamp2,
    }
}

const fn key(name: &'static str, label: &'static str) -> Key {
    Key { name, label, state: &[], kind: Kind::Toggle }
}

const fn lit(name: &'static str, label: &'static str, state: &'static [Query]) -> Key {
    Key { name, label, state, kind: Kind::Toggle }
}

const fn pamp(name: &'static str, label: &'static str, state: &'static [Query]) -> Key {
    Key { name, label, state, kind: Kind::PreampAtt }
}

const fn q(cmd: u8, sub: u8) -> Query {
    Query { cmd, sub: Some(sub) }
}

const BLANK: Key = key("", "");

// The reads, from Icom's CI-V references (IC-7300, IC-9700, IC-705: the
// same numbers on all three where the function exists).
const NB: [Query; 1] = [q(0x16, 0x22)];
const NR: [Query; 1] = [q(0x16, 0x40)];
/// Auto notch or manual notch.
const NOTCH: [Query; 2] = [q(0x16, 0x41), q(0x16, 0x48)];
/// The preamp (1 or 2) or the attenuator.
const PAMP_ATT: [Query; 2] = [q(0x16, 0x02), Query { cmd: 0x11, sub: None }];
const SPLIT: [Query; 1] = [Query { cmd: 0x0f, sub: None }];
const RIT: [Query; 1] = [q(0x21, 0x01)];
const DTX: [Query; 1] = [q(0x21, 0x02)];
const RIT_DTX: [Query; 2] = [q(0x21, 0x01), q(0x21, 0x02)];
const LOCK: [Query; 1] = [q(0x16, 0x50)];
/// The IC-9700's repeater tone (16 42).
const TONE: [Query; 1] = [q(0x16, 0x42)];

/// Pages of the six screen keys, chosen by B1-B3 (23 Nov).
pub const PAGES: usize = 3;

/// A radio's table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// The radio's default CI-V address, for the state reads.
    pub civ: u8,
    /// K1..K6 on each page; B1..B3 choose page 1..3.
    pub pages: [[Key; 6]; PAGES],
    /// D1..D3, the same on every page.
    pub dials: [Dial; 3],
}

/// The receive keys a radio has that are not on its touch screen, in
/// three pages of six (a suggestion from 23 Nov, with what the IC-7300's
/// fpctl has: AGC and FILTER are touch-screen keys on the 7300, not panel
/// keys, so PBT_CLR and CLEAR take their places). Nothing that transmits
/// (TRANSMIT, VOX, AUTO_TUNE, TUNER) is on any page. XFC has no CI-V read,
/// so its face does not light.
///
/// - D1 the main dial; its push is SPEECH/LOCK, because the radio's main
///   dial has no push of its own and LOCK (hold) is the dial's own lock.
/// - D2 MULTI, its push MULTI's push.
/// - D3 AF; its push mutes and unmutes (the AF knob has no push).
/// - Page 1: the old strip's five keys and P.AMP/ATT.
/// - Page 2: NOTCH, NB, NR (the panel's receive row), PBT CLR, XFC, CLEAR.
/// - Page 3: V/M, A/B, SPLIT, RIT, dTX, M.PAD.
pub const IC7300: Mapping = Mapping {
    civ: 0x94,
    pages: [
        [key("MENU", "MENU"), key("FUNCTION", "FUNC"), key("M_SCOPE", "M.\nSCOPE"), key("QUICK", "QUICK"), key("EXIT", "EXIT"), pamp("P_AMP_ATT", "P.AMP\nATT", &PAMP_ATT)],
        [lit("NOTCH", "NOTCH", &NOTCH), lit("NB", "NB", &NB), lit("NR", "NR", &NR), key("PBT_CLR", "PBT\nCLR"), key("XFC", "XFC"), key("CLEAR", "CLEAR")],
        [key("V_M", "V/M"), key("A_B", "A/B"), lit("SPLIT", "SPLIT", &SPLIT), lit("RIT", "RIT", &RIT), lit("DELTA_TX", "dTX", &DTX), key("MPAD", "M.PAD")],
    ],
    dials: [
        Dial { turn: Turn::Enc("MAIN_DIAL", 1), push: Push::Key("SPEECH_LOCK") },
        Dial { turn: Turn::Enc("MULTI", 1), push: Push::Key("MULTI_PUSH") },
        Dial { turn: Turn::Pot("AF", 0, 5), push: Push::Mute },
    ],
};

/// The IC-9700 (radios/ic9700 fpctl.rs): the main dial has a push
/// (MAIN_PUSH), AF is the main band's (AF_MAIN, pot 0). Page 1 as the
/// 7300's; page 2 NOTCH, NB, NR, PBT (its clear), XFC, TONE; page 3
/// VFO/MEMORY, A/B, SPLIT, RIT, MEMO PAD, SCAN. AFC_AUTO_TUNE is left off.
pub const IC9700: Mapping = Mapping {
    civ: 0xa2,
    pages: [
        IC7300.pages[0],
        [lit("NOTCH", "NOTCH", &NOTCH), lit("NB", "NB", &NB), lit("NR", "NR", &NR), key("PBT", "PBT"), key("XFC", "XFC"), lit("TONE", "TONE", &TONE)],
        [key("VFO_MEMORY", "V/M"), key("A_B", "A/B"), lit("SPLIT", "SPLIT", &SPLIT), lit("RIT", "RIT", &RIT), key("MEMO_PAD", "M.PAD"), key("SCAN", "SCAN")],
    ],
    dials: [
        Dial { turn: Turn::Enc("MAIN_DIAL", 1), push: Push::Key("MAIN_PUSH") },
        Dial { turn: Turn::Enc("MULTI", 1), push: Push::Key("MULTI_PUSH") },
        Dial { turn: Turn::Pot("AF_MAIN", 0, 5), push: Push::Mute },
    ],
};

/// The IC-705 (radios/ic705 fpctl.rs): its AF/RF-SQL knob is an encoder
/// with a push of its own, so D3 is that. Its panel has few keys (NOTCH,
/// NB, NR and P.AMP/ATT are on its touch screen), and without the ones that
/// transmit (AUTO_TUNE, VOX/BK-IN, PTT) twelve are left: page 1 the
/// strip's five and RIT/dTX, page 2 CALL/DR, SCAN, M.PAD, XFC, PBT's push
/// (its clear) and SPEECH/LOCK, page 3 blank.
pub const IC705: Mapping = Mapping {
    civ: 0xa4,
    pages: [
        [key("MENU", "MENU"), key("FUNCTION", "FUNC"), key("M_SCOPE", "M.\nSCOPE"), key("QUICK", "QUICK"), key("EXIT", "EXIT"), lit("RIT_DTX", "RIT\ndTX", &RIT_DTX)],
        [key("CALL_DR", "CALL\nDR"), key("SCAN", "SCAN"), key("MPAD", "M.PAD"), key("XFC", "XFC"), key("PBT_PUSH", "PBT\nCLR"), lit("SPEECH_LOCK", "LOCK", &LOCK)],
        [BLANK; 6],
    ],
    dials: [
        Dial { turn: Turn::Enc("MAIN_DIAL", 1), push: Push::Key("SPEECH_LOCK") },
        Dial { turn: Turn::Enc("MULTI", 1), push: Push::Key("MULTI_PUSH") },
        Dial { turn: Turn::Enc("AF_RF_SQL", 1), push: Push::Key("AF_RF_SQL_PUSH") },
    ],
};

/// The page core 3 shows (0-2), for core 0's state reads (civ.rs), and
/// the states core 0 has read for it: per key of that page, 0 not known
/// or not an on/off key, else a [`Lit`] (bits 0-2), with the page they
/// were read for in bits 4-5 so a reply for the previous page is never shown on this one.
pub static PAGE: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);
pub static STATE: [core::sync::atomic::AtomicU8; 6] = [const { core::sync::atomic::AtomicU8::new(0) }; 6];

/// A key's state as published in [`STATE`], for `page`: None if unknown.
pub fn state_of(word: u8, page: u8) -> Option<Lit> {
    if word >> 4 != page {
        return None;
    }
    [Lit::Off, Lit::On, Lit::Preamp1, Lit::Preamp2, Lit::Att].into_iter().find(|l| l.code() == word & 7)
}

pub fn state_word(page: u8, lit: Option<Lit>) -> u8 {
    page << 4 | lit.map_or(0, Lit::code)
}

/// Every radio with a table, by its `NAME` (radios/*/src/lib.rs).
pub const MAPPINGS: [(&str, &Mapping); 3] = [("IC-7300", &IC7300), ("IC-9700", &IC9700), ("IC-705", &IC705)];

pub fn for_radio(name: &str) -> Option<&'static Mapping> {
    MAPPINGS.iter().find(|(n, _)| *n == name).map(|(_, m)| *m)
}

/// A pot's value is taken from what core 0 publishes again once the deck
/// has left it alone this long; meanwhile the deck's own last value is
/// the truth (core 0 publishes ten times a second, so a quick spin would
/// otherwise step from a stale value).
const POT_RESYNC_MS: u64 = 2000;
/// Lines waiting for room in the queue to core 0.
const BACKLOG: usize = 16;

/// The state between events and lines: keys held, turns not yet sent,
/// pots' values. Lines go to `emit`, which says whether it took one; what
/// it refuses waits here and goes first next time ([`Deck::flush`]), so a
/// full queue delays a release rather than losing it, and turns made
/// meanwhile are summed into one line.
pub struct Deck {
    pub mapping: &'static Mapping,
    held: [bool; 12],
    /// The page the screen keys are on, 0-2.
    page: u8,
    /// What each control's press sent, so its release lets go of that
    /// key even if the page changed while it was held.
    sent: [Option<&'static str>; 12],
    backlog: [Option<Line>; BACKLOG],
    /// Encoder counts not yet sent, per knob.
    counts: [i32; 3],
    /// Per knob with a pot: the value the deck last chose, when, and the
    /// value to unmute to while muted.
    pot: [Option<(u8, u64)>; 3],
    pot_dirty: [bool; 3],
    muted: [Option<u8>; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Line {
    Key(&'static str, bool),
}

impl Deck {
    pub fn new(mapping: &'static Mapping) -> Deck {
        Deck { mapping, held: [false; 12], page: 0, sent: [None; 12], backlog: [None; BACKLOG], counts: [0; 3], pot: [None; 3], pot_dirty: [false; 3], muted: [None; 3] }
    }

    /// One event. `pot_now(id)` is the radio's published value of pot
    /// `id`, if known.
    pub fn event(&mut self, e: Event, now_ms: u64, pot_now: &impl Fn(u8) -> Option<u8>, emit: &mut impl FnMut(&[u8]) -> bool) {
        let i = e.control.index();
        match e.action {
            Action::Press | Action::Release => {
                let down = e.action == Action::Press;
                // The device repeats nothing, but a report lost or doubled
                // must not leave a key held on the radio.
                if self.held[i] == down {
                    return;
                }
                self.held[i] = down;
                if !down {
                    if let Some(name) = self.sent[i].take() {
                        self.queue(Line::Key(name, false));
                    }
                } else {
                    match self.push_of(e.control) {
                        Push::Key(name) => {
                            self.sent[i] = Some(name);
                            self.queue(Line::Key(name, true));
                        }
                        Push::Mute => self.mute(i - 9, now_ms, pot_now),
                        Push::Page(p) => self.page = p,
                        Push::Nothing => {}
                    }
                }
            }
            Action::Turn(n) if i >= 9 => {
                let d = i - 9;
                match self.mapping.dials[d].turn {
                    Turn::Enc(_, per) => self.counts[d] += n as i32 * per as i32,
                    Turn::Pot(_, id, step) => {
                        let from = match (self.muted[d].take(), self.pot[d]) {
                            // Turning a muted knob brings the sound back
                            // from where it was, as a mute button would.
                            (Some(was), _) => was as i32,
                            (None, Some((v, at))) if now_ms.saturating_sub(at) < POT_RESYNC_MS => v as i32,
                            _ => pot_now(id).unwrap_or(128) as i32,
                        };
                        let v = (from + n as i32 * step as i32).clamp(0, 255) as u8;
                        self.pot[d] = Some((v, now_ms));
                        self.pot_dirty[d] = true;
                    }
                }
            }
            Action::Turn(_) => {}
        }
        self.flush(emit);
    }

    fn push_of(&self, c: Control) -> Push {
        let i = c.index();
        match i {
            0..=5 => match self.mapping.pages[self.page as usize][i].name {
                "" => Push::Nothing,
                name => Push::Key(name),
            },
            6..=8 => Push::Page(i as u8 - 6),
            _ => self.mapping.dials[i - 9].push,
        }
    }

    fn mute(&mut self, d: usize, now_ms: u64, pot_now: &impl Fn(u8) -> Option<u8>) {
        let Turn::Pot(_, id, _) = self.mapping.dials[d].turn else { return };
        let v = match self.muted[d].take() {
            Some(was) => was,
            None => {
                let now = match self.pot[d] {
                    Some((v, at)) if now_ms.saturating_sub(at) < POT_RESYNC_MS => v,
                    _ => pot_now(id).unwrap_or(128),
                };
                self.muted[d] = Some(now);
                0
            }
        };
        self.pot[d] = Some((v, now_ms));
        self.pot_dirty[d] = true;
    }

    fn queue(&mut self, l: Line) {
        match self.backlog.iter_mut().find(|s| s.is_none()) {
            Some(s) => *s = Some(l),
            // Sixteen lines behind: core 0 has stopped taking them. The
            // newest is dropped; a press without its release would be
            // worse than a lost press, so a release takes the oldest
            // line's place instead.
            None if !matches!(l, Line::Key(_, true)) => {
                self.backlog.rotate_left(1);
                self.backlog[BACKLOG - 1] = Some(l);
            }
            None => {}
        }
    }

    /// Send what is waiting, in order: key lines first (in the order they
    /// happened), then each knob's summed turn or its pot's value.
    pub fn flush(&mut self, emit: &mut impl FnMut(&[u8]) -> bool) {
        while let Some(l) = self.backlog[0] {
            let ok = match l {
                Line::Key(name, down) => line(emit, format_args!("key {name} {}", down as u8)),
            };
            if !ok {
                return;
            }
            self.backlog.rotate_left(1);
            self.backlog[BACKLOG - 1] = None;
        }
        for d in 0..3 {
            match self.mapping.dials[d].turn {
                Turn::Enc(name, _) if self.counts[d] != 0 => {
                    if !line(emit, format_args!("enc {name} {}", self.counts[d])) {
                        return;
                    }
                    self.counts[d] = 0;
                }
                Turn::Pot(name, _, _) if self.pot_dirty[d] => {
                    let v = self.pot[d].map_or(0, |p| p.0);
                    if !line(emit, format_args!("pot {name} {v}")) {
                        return;
                    }
                    self.pot_dirty[d] = false;
                }
                _ => {}
            }
        }
    }

    /// The device went away: every key it held is let go on the radio.
    pub fn release_all(&mut self, emit: &mut impl FnMut(&[u8]) -> bool) {
        for i in 0..12 {
            self.held[i] = false;
            if let Some(name) = self.sent[i].take() {
                self.queue(Line::Key(name, false));
            }
        }
        self.counts = [0; 3];
        self.flush(emit);
    }

    /// The page the screen keys are on (0-2), for their faces.
    pub fn page(&self) -> u8 {
        self.page
    }

    /// Start on `page` (a replugged controller keeps the run's page).
    pub fn set_page(&mut self, page: u8) {
        self.page = page.min(PAGES as u8 - 1);
    }

    /// The screen keys' labels on the page shown.
    pub fn labels(&self) -> [&'static str; 6] {
        self.mapping.pages[self.page as usize].map(|k| k.label)
    }

    /// Whether anything is still waiting for room.
    pub fn pending(&self) -> bool {
        self.backlog[0].is_some() || self.counts.iter().any(|&c| c != 0) || self.pot_dirty.iter().any(|&d| d)
    }
}

fn line(emit: &mut impl FnMut(&[u8]) -> bool, args: core::fmt::Arguments) -> bool {
    struct B([u8; crate::spsc::LINE], usize);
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
    let mut b = B([0; crate::spsc::LINE], 0);
    // A line too long for the queue is a table mistake: dropped rather
    // than sent cut short (the radio's own test drives every line).
    core::fmt::Write::write_fmt(&mut b, args).is_ok() && emit(&b.0[..b.1])
}

/// Every line a table can send, for a radio's tests to run through its
/// own fpctl: each key of each page down and up, each knob turned both
/// ways, each pot to both ends.
pub fn every_line(m: &'static Mapping, out: &mut impl FnMut(&[u8])) {
    let mut d = Deck::new(m);
    let mut take = |l: &[u8]| {
        out(l);
        true
    };
    for page in 0..PAGES as u8 {
        d.set_page(page);
        for c in &Control::ALL[..6] {
            for a in [Action::Press, Action::Release] {
                d.event(Event { control: *c, action: a }, 0, &|_| Some(0), &mut take);
            }
        }
    }
    for c in Control::ALL {
        for a in [Action::Press, Action::Release, Action::Turn(1), Action::Turn(-1)] {
            d.event(Event { control: c, action: a }, 0, &|_| Some(0), &mut take);
            d.event(Event { control: c, action: a }, POT_RESYNC_MS * 2, &|_| Some(255), &mut take);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::String;
    use std::vec::Vec;

    fn report(code: u8, state: u8) -> [u8; 512] {
        let mut r = [0u8; 512];
        r[..7].copy_from_slice(b"ACK\0\0OK");
        r[9] = code;
        r[10] = state;
        r
    }

    #[test]
    fn decodes_every_measured_control() {
        // The learned table (the companion stream-deck app's KNOWN_PADS): code in
        // byte ten counting from one, i.e. index 9.
        let keys = [(1, Control::K1), (2, Control::K2), (3, Control::K3), (4, Control::K4), (5, Control::K5), (6, Control::K6),
            (0x25, Control::B1), (0x30, Control::B2), (0x31, Control::B3), (0x35, Control::D1), (0x33, Control::D2), (0x34, Control::D3)];
        for (code, c) in keys {
            assert_eq!(decode(&report(code, 1)), Some(Event { control: c, action: Action::Press }));
            assert_eq!(decode(&report(code, 0)), Some(Event { control: c, action: Action::Release }));
        }
        let turns = [(0x51, Control::D1, 1), (0x50, Control::D1, -1), (0x91, Control::D2, 1), (0x90, Control::D2, -1), (0x61, Control::D3, 1), (0x60, Control::D3, -1)];
        for (code, c, n) in turns {
            // A turn carries no state byte; whatever is there is ignored.
            assert_eq!(decode(&report(code, 0)), Some(Event { control: c, action: Action::Turn(n) }));
            assert_eq!(decode(&report(code, 1)), Some(Event { control: c, action: Action::Turn(n) }));
        }
    }

    #[test]
    fn ignores_what_is_not_an_event() {
        assert_eq!(decode(&report(0x7f, 1)), None);
        assert_eq!(decode(b"ACK\0\0OK\0\0\x01"), None, "too short");
        let mut r = report(1, 1);
        r[0] = b'X';
        assert_eq!(decode(&r), None);
        assert_eq!(decode(&[0u8; 512]), None);
    }

    struct Q {
        lines: Vec<String>,
        room: usize,
    }
    impl Q {
        fn new() -> Q {
            Q { lines: Vec::new(), room: usize::MAX }
        }
        fn emit(&mut self) -> impl FnMut(&[u8]) -> bool + '_ {
            |l| {
                if self.room == 0 {
                    return false;
                }
                self.room -= 1;
                self.lines.push(String::from_utf8(l.to_vec()).unwrap());
                true
            }
        }
    }

    fn ev(c: Control, a: Action) -> Event {
        Event { control: c, action: a }
    }

    fn run(d: &mut Deck, q: &mut Q, reports: &[(u8, u8)], pot: Option<u8>) {
        for &(code, state) in reports {
            let e = decode(&report(code, state)).unwrap();
            d.event(e, 0, &|_| pot, &mut q.emit());
        }
    }

    #[test]
    fn the_ic7300_table_from_recorded_reports() {
        let mut d = Deck::new(for_radio("IC-7300").unwrap());
        let mut q = Q::new();
        // K1..K6 pressed and released on each page (B1, B2, B3 choose it),
        // then the knobs' pushes.
        let keys = [1u8, 2, 3, 4, 5, 6];
        let mut all: Vec<(u8, u8)> = Vec::new();
        for b in [0x25u8, 0x30, 0x31] {
            all.extend([(b, 1), (b, 0)]);
            all.extend(keys.iter().flat_map(|&c| [(c, 1), (c, 0)]));
        }
        all.extend([(0x35, 1), (0x35, 0), (0x33, 1), (0x33, 0)]);
        run(&mut d, &mut q, &all, None);
        let want: Vec<String> = ["MENU", "FUNCTION", "M_SCOPE", "QUICK", "EXIT", "P_AMP_ATT", "NOTCH", "NB", "NR", "PBT_CLR", "XFC", "CLEAR",
            "V_M", "A_B", "SPLIT", "RIT", "DELTA_TX", "MPAD", "SPEECH_LOCK", "MULTI_PUSH"]
            .iter()
            .flat_map(|k| [format!("key {k} 1"), format!("key {k} 0")])
            .collect();
        assert_eq!(q.lines, want);
    }

    #[test]
    fn knobs_turn_encoders_and_the_af_pot() {
        let mut d = Deck::new(&IC7300);
        let mut q = Q::new();
        run(&mut d, &mut q, &[(0x51, 0), (0x51, 0), (0x50, 0), (0x91, 0), (0x90, 0), (0x90, 0)], None);
        assert_eq!(q.lines, ["enc MAIN_DIAL 1", "enc MAIN_DIAL 1", "enc MAIN_DIAL -1", "enc MULTI 1", "enc MULTI -1", "enc MULTI -1"]);
        q.lines.clear();
        // AF from the radio's published value, 5 a detent, then from the
        // deck's own value while it is fresh (the published one lags).
        run(&mut d, &mut q, &[(0x61, 0), (0x61, 0), (0x60, 0)], Some(100));
        assert_eq!(q.lines, ["pot AF 105", "pot AF 110", "pot AF 105"]);
        q.lines.clear();
        let mut d = Deck::new(&IC7300);
        run(&mut d, &mut q, &[(0x60, 0)], Some(2));
        run(&mut d, &mut q, &[(0x61, 0)], Some(250));
        assert_eq!(q.lines, ["pot AF 0", "pot AF 5"], "clamped, and the deck's own value wins while fresh");
        // Stale: back to the published value.
        let mut d = Deck::new(&IC7300);
        q.lines.clear();
        d.event(ev(Control::D3, Action::Turn(1)), 0, &|_| Some(10), &mut q.emit());
        d.event(ev(Control::D3, Action::Turn(1)), POT_RESYNC_MS + 1, &|_| Some(200), &mut q.emit());
        assert_eq!(q.lines, ["pot AF 15", "pot AF 205"]);
    }

    #[test]
    fn the_af_push_mutes_and_a_turn_unmutes() {
        let mut d = Deck::new(&IC7300);
        let mut q = Q::new();
        run(&mut d, &mut q, &[(0x34, 1), (0x34, 0), (0x34, 1), (0x34, 0)], Some(140));
        assert_eq!(q.lines, ["pot AF 0", "pot AF 140"]);
        q.lines.clear();
        run(&mut d, &mut q, &[(0x34, 1), (0x34, 0), (0x61, 0)], Some(0));
        assert_eq!(q.lines, ["pot AF 0", "pot AF 145"]);
    }

    #[test]
    fn a_full_queue_delays_lines_and_sums_turns() {
        let mut d = Deck::new(&IC7300);
        let mut q = Q::new();
        q.room = 0;
        run(&mut d, &mut q, &[(1, 1), (1, 0), (0x51, 0), (0x51, 0), (0x51, 0)], None);
        assert!(q.lines.is_empty() && d.pending());
        q.room = usize::MAX;
        d.flush(&mut q.emit());
        assert_eq!(q.lines, ["key MENU 1", "key MENU 0", "enc MAIN_DIAL 3"]);
        assert!(!d.pending());
    }

    #[test]
    fn doubled_reports_and_unplugging_never_leave_a_key_held() {
        let mut d = Deck::new(&IC7300);
        let mut q = Q::new();
        run(&mut d, &mut q, &[(2, 1), (2, 1), (0x35, 1), (3, 0)], None);
        assert_eq!(q.lines, ["key FUNCTION 1", "key SPEECH_LOCK 1"], "a doubled press and a stray release send nothing");
        q.lines.clear();
        d.release_all(&mut q.emit());
        assert_eq!(q.lines, ["key FUNCTION 0", "key SPEECH_LOCK 0"]);
    }

    #[test]
    fn b1_to_b3_choose_the_page_and_send_nothing() {
        let mut d = Deck::new(&IC7300);
        let mut q = Q::new();
        assert_eq!((d.page(), d.labels()[0]), (0, "MENU"), "page 1 at the start");
        run(&mut d, &mut q, &[(0x30, 1), (0x30, 0)], None);
        assert_eq!((d.page(), d.labels()), (1, ["NOTCH", "NB", "NR", "PBT\nCLR", "XFC", "CLEAR"]));
        run(&mut d, &mut q, &[(0x31, 1), (0x31, 0)], None);
        assert_eq!((d.page(), d.labels()[0]), (2, "V/M"));
        run(&mut d, &mut q, &[(0x25, 1), (0x25, 0)], None);
        assert_eq!(d.page(), 0);
        assert!(q.lines.is_empty(), "{:?}", q.lines);
        // A replugged deck starts on the run's page.
        let mut d = Deck::new(&IC7300);
        d.set_page(2);
        run(&mut d, &mut q, &[(1, 1), (1, 0)], None);
        assert_eq!(q.lines, ["key V_M 1", "key V_M 0"]);
        d.set_page(9);
        assert_eq!(d.page(), 2, "clamped");
    }

    #[test]
    fn a_key_held_across_a_page_change_lets_go_of_what_it_pressed() {
        let mut d = Deck::new(&IC7300);
        let mut q = Q::new();
        run(&mut d, &mut q, &[(2, 1), (0x30, 1), (0x30, 0), (2, 0), (2, 1), (2, 0)], None);
        assert_eq!(q.lines, ["key FUNCTION 1", "key FUNCTION 0", "key NB 1", "key NB 0"]);
    }

    #[test]
    fn a_blank_key_sends_nothing() {
        let mut d = Deck::new(&IC705);
        let mut q = Q::new();
        run(&mut d, &mut q, &[(0x31, 1), (0x31, 0), (1, 1), (1, 0)], None);
        assert_eq!((d.labels()[0], q.lines.len()), ("", 0));
    }

    #[test]
    fn nothing_that_transmits_is_on_any_page() {
        for (n, m) in MAPPINGS {
            let mut lines = Vec::new();
            every_line(m, &mut |l| lines.push(String::from_utf8(l.to_vec()).unwrap()));
            for l in &lines {
                for bad in ["TRANSMIT", "VOX", "AUTO_TUNE", "TUNER", "PTT"] {
                    assert!(!l.contains(bad), "{n}: {l}");
                }
            }
        }
    }

    #[test]
    fn every_label_fits_a_key() {
        for (_, m) in MAPPINGS {
            for label in m.pages.iter().flatten().filter(|k| !k.name.is_empty()).map(|k| k.label) {
                assert!(label.split('\n').count() <= 2 && label.split('\n').all(|l| !l.is_empty() && l.len() <= 5), "{label}");
            }
        }
    }
}
