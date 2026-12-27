//! The IC-705's side of the shared front-panel control protocol
//! (`parts::fpctl`): its keys and encoders, with the names and order the
//! icom-emu IC-705 machine's control socket lists (asked of the running
//! machine with `list`: no source read), and what each does on the board.
//!
//! - **Keys 0-15** are the sixteen bits of the sub CPU's report, bytes 51
//!   and 52 (icom-docs ic705/front-panel.md, "Keys"): `SubCpu::key`.
//! - **POWER** is PWRK on P8_7, active low; **PTT** the microphone's PTT,
//!   P5_5 MICPTT, active high. Both are `Lines`, applied by the board.
//! - **MAIN_DIAL** is MTU2 channel 1 in phase-counting mode: a count is a
//!   step of the counter.
//! - **PBT, AF_RF_SQL, MULTI** are quadrature encoders on port 8 (PBT
//!   P8_0/P8_1, AF/RF-SQL P8_8/P8_9, MULTI P8_10/P8_11), idle high, read
//!   from PPR8 every other RTOS tick (2 ms). `Encoders` walks the Gray code
//!   one edge every 5 ms of guest time, A leading for up: 11, 01, 00, 10,
//!   11. PBT and AF count one per two edges, MULTI one per full cycle
//!   (front-panel.md, "Encoders").
//! - The radio has no pots: AF and RF/SQL are the AF_RF_SQL encoder.

use parts::fpctl::{Alias, Kind, Radio, Tables};

use crate::subcpu::SubCpu;
use crate::touch::Touch;

/// Where a key is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum At {
    /// Key `n` of the sub CPU's report (byte 51 bit n, byte 52 bit n - 8).
    Report(u8),
    Power,
    Ptt,
}

use At::Report as R;

/// The keys in `list` order, which is their ids (tools/asset/pack_radio.py
/// reads this table for the 3D model's control ids).
const KEYS: [(&str, At); 18] = [
    ("PBT_PUSH", R(0)),
    ("MULTI_PUSH", R(1)),
    ("RIT_DTX", R(2)),
    ("MENU", R(3)),
    ("AF_RF_SQL_PUSH", R(4)),
    ("CALL_DR", R(5)),
    ("VOX_BK_IN", R(6)),
    ("FUNCTION", R(7)),
    ("M_SCOPE", R(8)),
    ("QUICK", R(9)),
    ("EXIT", R(10)),
    ("SPEECH_LOCK", R(11)),
    ("AUTO_TUNE", R(12)),
    ("SCAN", R(13)),
    ("MPAD", R(14)),
    ("XFC", R(15)),
    ("POWER", At::Power),
    ("PTT", At::Ptt),
];
pub const POWER: u8 = 16;
pub const PTT: u8 = 17;

const fn names<const N: usize>(t: &[(&'static str, At); N]) -> [&'static str; N] {
    let mut out = [""; N];
    let mut i = 0;
    while i < N {
        out[i] = t[i].0;
        i += 1;
    }
    out
}

pub static KEY_NAMES: [&str; KEYS.len()] = names(&KEYS);
pub static ENCODER_NAMES: [&str; 4] = ["MAIN_DIAL", "PBT", "AF_RF_SQL", "MULTI"];
pub static POT_NAMES: [&str; 0] = [];
pub const MAIN_DIAL: usize = 0;

const fn alias(name: &'static str, kind: Kind, id: u8) -> Alias {
    Alias { name, kind, id }
}

/// The QEMU machine's own aliases (its fpctl check uses TWIN_PBT and
/// RIT_DELTA_TX), and the shared set's words.
static ALIASES: [Alias; 8] = [
    alias("TWIN_PBT", Kind::Encoder, 1),
    alias("RIT_DELTA_TX", Kind::Key, 2),
    alias("SCOPE", Kind::Key, 8),
    alias("DIAL", Kind::Encoder, 0),
    alias("AF", Kind::Encoder, 2),
    alias("VOX", Kind::Key, 6),
    alias("SPEECH", Kind::Key, 11),
    alias("LOCK", Kind::Key, 11),
];

pub static TABLES: Tables = Tables {
    radio: "ic705",
    keys: &KEY_NAMES,
    encoders: &ENCODER_NAMES,
    pots: &POT_NAMES,
    aliases: &ALIASES,
    power: Some(POWER),
    transmit: Some(PTT),
};

/// The lines into the main CPU rather than report bits. True = held.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Lines {
    pub power: bool,
    pub ptt: bool,
}

/// Edges a count takes, and the pins (port 8 bits A, B), per knob 1-3.
const KNOBS: [(u32, u32, u32); 3] = [(0, 1, 2), (8, 9, 2), (10, 11, 4)];
/// One Gray-code edge each this often.
pub const EDGE_NS: u64 = 5_000_000;
/// AB levels in order for up (A leads).
const GRAY: [(bool, bool); 4] = [(true, true), (false, true), (false, false), (true, false)];

/// The three port-8 encoders, turned edge by edge in guest time.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Encoders {
    /// Edges still to make (+ up), the phase (index into GRAY) and when
    /// the next edge is due.
    pending: [i64; 3],
    phase: [usize; 3],
    next_ns: [u64; 3],
    pub dial: i64,
}

impl Default for Encoders {
    fn default() -> Self {
        Self::new()
    }
}

impl Encoders {
    pub const fn new() -> Encoders {
        Encoders { pending: [0; 3], phase: [0; 3], next_ns: [0; 3], dial: 0 }
    }

    /// Turn knob `k` (0 PBT, 1 AF, 2 MULTI) by `counts`.
    pub fn turn(&mut self, now_ns: u64, k: usize, counts: i32) {
        if self.pending[k] == 0 {
            self.next_ns[k] = now_ns;
        }
        self.pending[k] += counts as i64 * KNOBS[k].2 as i64;
    }

    /// Edges due at `now_ns`: each as (port-8 bit, level) pairs to apply.
    pub fn step(&mut self, now_ns: u64, out: &mut dyn FnMut(u32, bool)) {
        for k in 0..3 {
            while self.pending[k] != 0 && self.next_ns[k] <= now_ns {
                let up = self.pending[k] > 0;
                self.phase[k] = if up { (self.phase[k] + 1) % 4 } else { (self.phase[k] + 3) % 4 };
                self.pending[k] -= if up { 1 } else { -1 };
                self.next_ns[k] += EDGE_NS;
                let (a, b) = GRAY[self.phase[k]];
                out(KNOBS[k].0, a);
                out(KNOBS[k].1, b);
            }
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        (0..3).filter(|&k| self.pending[k] != 0).map(|k| self.next_ns[k]).min()
    }
}

/// The radio as the protocol sees it, borrowed for one call.
pub struct Panel<'a> {
    pub sub: &'a mut SubCpu,
    pub lines: &'a mut Lines,
    pub enc: &'a mut Encoders,
    pub touch: &'a mut Touch,
    /// Main-dial counts waiting for the board to give MTU2.
    pub dial: &'a mut i32,
    pub ptt_state: bool,
    pub usb: &'a mut rza1::usb::Usb,
}

impl Radio for Panel<'_> {
    fn tables(&self) -> &'static Tables {
        &TABLES
    }

    fn key(&mut self, now_ns: u64, id: usize, down: bool) {
        match KEYS.get(id).map(|k| k.1) {
            Some(At::Power) => self.lines.power = down,
            Some(At::Ptt) => self.lines.ptt = down,
            Some(At::Report(n)) => self.sub.key(now_ns, n as usize, down),
            None => {}
        }
    }

    fn key_down(&self, id: usize) -> bool {
        match KEYS.get(id).map(|k| k.1) {
            Some(At::Power) => self.lines.power,
            Some(At::Ptt) => self.lines.ptt,
            Some(At::Report(n)) => self.sub.key_down(n as usize),
            None => false,
        }
    }

    fn turn(&mut self, now_ns: u64, id: usize, n: i32) {
        if id == MAIN_DIAL {
            *self.dial += n;
        } else if id < 4 {
            self.enc.turn(now_ns, id - 1, n);
        }
    }

    fn pot(&mut self, _now_ns: u64, _id: usize, _value: u8) {}

    fn touch(&mut self, now_ns: u64, at: Option<(i32, i32)>) {
        self.touch.set(now_ns, at);
    }

    fn touching(&self) -> Option<(u16, u16)> {
        self.touch.at()
    }

    /// The 705 has no power LED; the screen being lit is the sign.
    fn power_led(&self) -> bool {
        true
    }

    fn ptt(&self) -> bool {
        self.lines.ptt
    }

    fn transmitting(&self) -> bool {
        self.ptt_state
    }

    fn radio_verb(&mut self, _now_ns: u64, verb: &str, args: &[&str], _reply: &mut parts::fpctl::Reply) -> Option<Result<(), parts::fpctl::Error>> {
        if !verb.eq_ignore_ascii_case("usb") { return None; }
        let on = match args {
            ["0"] => false,
            ["1"] => true,
            _ => return Some(Err(parts::fpctl::Error::Usage)),
        };
        self.usb.set_vbus(on);
        Some(Ok(()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_and_ptt_are_where_the_tables_say() {
        assert_eq!(KEY_NAMES[POWER as usize], "POWER");
        assert_eq!(KEY_NAMES[PTT as usize], "PTT");
    }

    #[test]
    fn names_resolve_as_the_qemu_machine_lists_them() {
        assert_eq!(TABLES.lookup(Kind::Key, "m.scope"), Some(8));
        assert_eq!(TABLES.lookup(Kind::Key, "RIT_DELTA_TX"), Some(2));
        assert_eq!(TABLES.lookup(Kind::Encoder, "TWIN_PBT"), Some(1));
        assert_eq!(TABLES.lookup(Kind::Encoder, "main_dial"), Some(0));
        assert_eq!(TABLES.lookup(Kind::Pot, "AF"), None, "no pots on the 705");
    }

    #[test]
    fn a_count_walks_the_gray_code_a_first_for_up() {
        let mut e = Encoders::new();
        let mut pins = [true; 12];
        e.turn(0, 0, 1);
        let mut seen = Vec::new();
        let mut t = 0;
        while let Some(n) = e.next_event_ns() {
            t = n;
            e.step(t, &mut |b, h| pins[b as usize] = h);
            seen.push((pins[0], pins[1]));
        }
        assert_eq!(seen, [(false, true), (false, false)], "PBT: two edges a count, A first");
        assert_eq!(t, EDGE_NS);
        // MULTI down one: four edges, B first, back to rest.
        e.turn(t, 2, -1);
        let mut seen = Vec::new();
        while let Some(n) = e.next_event_ns() {
            e.step(n, &mut |b, h| pins[b as usize] = h);
            seen.push((pins[10], pins[11]));
        }
        assert_eq!(seen, [(true, false), (false, false), (false, true), (true, true)]);
    }

    /// The AKP03E's table for this radio (input::deck): every line it can
    /// send names a key or encoder this radio's fpctl resolves (the 705's
    /// fpctl needs its board to run a line, so the names are what is
    /// checked: it has no pots, and none is sent).
    #[test]
    fn the_stream_controllers_lines_all_name_this_radios_controls() {
        let m = input::deck::for_radio(crate::NAME).expect("the IC-705 has a deck table");
        let mut n = 0;
        input::deck::every_line(m, &mut |l| {
            let l = core::str::from_utf8(l).unwrap();
            let w: Vec<&str> = l.split(' ').collect();
            let kind = match w[0] {
                "key" => Kind::Key,
                "enc" => Kind::Encoder,
                v => panic!("{l}: {v} is not a key or encoder line"),
            };
            assert!(TABLES.lookup(kind, w[1]).is_some(), "{l}");
            n += 1;
        });
        assert!(n > 30);
    }
}
