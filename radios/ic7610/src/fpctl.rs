//! Shared front-panel names; private profile supplies the Front CPU layout.
//! POWER remains the documented direct P1_6 / IRQ5 input.

use parts::fpctl::{Alias, Kind, Tables};

/// Where a key is on the board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum At {
    /// Kept out of source: electrical locations come from the private profile.
    Unmapped,
}

use At::Unmapped as U;

/// The panel's keys in controls.md's order, then the four pushes on knobs.
const KEYS: [(&str, At); 41] = [
    ("POWER", U),
    ("TRANSMIT", U),
    ("TIMER", U),
    ("TUNER", U),
    ("NB", U),
    ("NR", U),
    ("MENU", U),
    ("M_SCOPE", U),
    ("MP_W", U),
    ("MP_R", U),
    ("AUTO_TUNE", U),
    ("QUICK", U),
    ("EXIT", U),
    ("REC", U),
    ("PLAY", U),
    ("SPEECH_LOCK", U),
    ("BAND_1_8", U),
    ("BAND_3_5", U),
    ("BAND_7", U),
    ("BAND_10", U),
    ("BAND_14", U),
    ("BAND_18", U),
    ("BAND_21", U),
    ("BAND_24", U),
    ("BAND_28", U),
    ("BAND_50", U),
    ("GENE", U),
    ("SPLIT", U),
    ("DUAL_W", U),
    ("MAIN_SUB", U),
    ("XFC", U),
    ("CHANGE", U),
    ("FILTER", U),
    ("APF_TPF", U),
    ("RIT", U),
    ("DELTA_TX", U),
    ("CLEAR", U),
    ("MUTE_MAIN", U),
    ("MUTE_SUB", U),
    ("PBT_CLR", U),
    ("MULTI_PUSH", U),
];

const fn names<const N: usize>(t: &[(&'static str, At); N]) -> [&'static str; N] {
    let mut out = [""; N];
    let mut i = 0;
    while i < N {
        out[i] = t[i].0;
        i += 1;
    }
    out
}

static KEY_NAMES: [&str; KEYS.len()] = names(&KEYS);

static ENCODER_NAMES: [&str; 5] = ["MAIN_DIAL", "MULTI", "PBT_IN", "PBT_OUT", "RIT_DELTA_TX"];

static POT_NAMES: [&str; 6] = [
    "AF_MAIN",
    "RF_SQL_MAIN",
    "AF_SUB",
    "RF_SQL_SUB",
    "KEY_SPEED",
    "PITCH",
];

const fn key(name: &str) -> u8 {
    let mut i = 0;
    while i < KEYS.len() {
        if eq(KEYS[i].0, name) {
            return i as u8;
        }
        i += 1;
    }
    panic!("no such key")
}

const fn eq(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

const fn alias(name: &'static str, kind: Kind, id: u8) -> Alias {
    Alias { name, kind, id }
}

/// The IC-7300's and IC-9700's spellings where the 7610 has the same control,
/// so one client's habits carry over.
static ALIASES: [Alias; 7] = [
    alias("SCOPE", Kind::Key, key("M_SCOPE")),
    alias("LOCK", Kind::Key, key("SPEECH_LOCK")),
    alias("SPEECH", Kind::Key, key("SPEECH_LOCK")),
    alias("AFC_AUTO_TUNE", Kind::Key, key("AUTO_TUNE")),
    alias("DIAL", Kind::Encoder, 0),
    alias("AF", Kind::Pot, 0),
    alias("RF_SQL", Kind::Pot, 1),
];

pub static TABLES: Tables = Tables {
    radio: "ic7610",
    keys: &KEY_NAMES,
    encoders: &ENCODER_NAMES,
    pots: &POT_NAMES,
    aliases: &ALIASES,
    power: Some(key("POWER")),
    transmit: Some(key("TRANSMIT")),
};

/// Main owns the Front CPU's SCI; D2 receives UI state through CS2.
pub struct Panel<'a> {
    pub front: &'a mut crate::frontpanel::FrontPanel,
    pub power: &'a mut bool,
    pub(crate) main: bool,
}
impl parts::fpctl::Radio for Panel<'_> {
    fn tables(&self) -> &'static Tables {
        &TABLES
    }
    fn supports(&self, kind: Kind, id: usize) -> bool {
        self.main
            && (kind == Kind::Key
                && (id == key("POWER") as usize || id == key("TRANSMIT") as usize)
                || self.front.profile().is_some_and(|p| match kind {
                    Kind::Key => p.supports_key(id),
                    Kind::Encoder => p.supports_encoder(id),
                    Kind::Pot => p.supports_pot(id),
                }))
    }
    fn supports_touch(&self) -> bool {
        self.main && self.front.supports_touch()
    }
    fn key(&mut self, now: u64, id: usize, down: bool) {
        if !self.main {
            return;
        }
        if id == key("POWER") as usize {
            *self.power = down;
        } else {
            // TX gate removed (21 Dec 2026): TRANSMIT reaches the
            // front CPU like any other key now - there is no RF output to
            // key. It was the only key this dispatcher ever refused itself.
            self.front.key(now, id, down);
        }
    }
    fn key_down(&self, id: usize) -> bool {
        self.main
            && if id == key("POWER") as usize {
                *self.power
            } else {
                self.front.key_down(id)
            }
    }
    fn turn(&mut self, now: u64, id: usize, steps: i32) {
        if self.main {
            self.front.turn(now, id, steps);
        }
    }
    fn pot(&mut self, now: u64, id: usize, value: u8) {
        if self.main {
            self.front.pot(now, id, value);
        }
    }
    fn pot_value(&self, id: usize) -> Option<u8> {
        if self.main {
            self.front.pot_value(id)
        } else {
            None
        }
    }
    fn touch(&mut self, now: u64, at: Option<(i32, i32)>) {
        if self.main {
            self.front.touch(now, at);
        }
    }
    fn touching(&self) -> Option<(u16, u16)> {
        if self.main {
            self.front.touching()
        } else {
            None
        }
    }
    fn power_led(&self) -> bool {
        false
    }
    fn ptt(&self) -> bool {
        false
    }
    fn transmitting(&self) -> bool {
        false
    }
}
