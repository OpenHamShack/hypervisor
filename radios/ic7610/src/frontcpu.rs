//! The IC-7610's DISPLAY unit around its Front CPU (IC101, an RX210): the
//! radio's own front-panel program runs on rx210.rs, and this file is the
//! circuit board it sees - which pin each key and knob reaches, and what
//! voltage the resistor ladders and analogue multiplexers put on its ADC.
//! Everything here comes from the service manual's DISPLAY UNIT schematic
//! (section 10, page 10-1); notes/ic7610-front-cpu.md lists each connection
//! with how sure it is.
//!
//! Main hears the panel only as the program's SCI1 frames, exactly as on the
//! radio. The keys feeding it:
//!
//! - Most keys share ten ladder lines KI0..KI9. Each line idles at 3.3 V; the
//!   first key on a line shorts it to 0 V and the others land at 0.8, 1.7
//!   and 2.5 V. Two CD4051s (IC451, IC452) select one of eight lines each
//!   onto AN000 and AN001, selected by the program's PC4..PC6 outputs
//!   (ASL0..ASL2, to each CD4051's A, B, C).
//!   IC451's first six inputs are the panel's six pots.
//! - M.SCOPE, QUICK, XFC and CHANGE and the MULTI push have port pins of
//!   their own, low when pressed.
//! - The encoders are two-contact quadrature switches to ground: MAIN DIAL
//!   and RIT/dTX on MTU1/MTU2's clock pins (counted in hardware), MULTI and
//!   the two PBT rings on plain port pins (the program polls them).
//!
//! TRANSMIT (PB0, TRSK) is never driven: no panel call reaches that pin, so
//! the program can never see the key pressed. POWER is wired to Main, not
//! here (board.rs handles it).
//!
//! Touch goes through this chip too: the program bit-bangs IC251, a UC6528
//! resistive-touch ADC, on PE0..PE5 (uc6528.rs), and reports screen
//! coordinates to Main itself. The panel here is one whose plate readings
//! match the program's built-in calibration (`CAL` below).
extern crate std;
use crate::fpctl;
use crate::rx210::{self, Mcu, PORT_A, PORT_B, PORT_C, PORT_E, PORTS};
use std::{collections::VecDeque, vec::Vec};

const P1: usize = 1;
const P4: usize = 4;
const P5: usize = 5;

/// Full-scale ADC input: AVCC0/VREFH0 on the 3.3 V rail (F3R3V).
const VREF_MV: u32 = 3300;
/// Key ladder voltages in order of position on the line (schematic tables).
const LADDER_MV: [u32; 4] = [0, 800, 1700, 2500];

/// Where a fpctl key is: a ladder line and position, or a port pin.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Wire {
    Ladder(u8, u8),
    Pin(usize, u8),
    /// Not on this board (POWER goes to Main) or deliberately never driven
    /// (TRANSMIT).
    None,
}

fn wire(name: &str) -> Wire {
    use Wire::*;
    match name {
        "TIMER" => Ladder(0, 0),
        "TUNER" => Ladder(0, 1),
        "MUTE_MAIN" => Ladder(0, 2),
        "NB" => Ladder(1, 0),
        "NR" => Ladder(1, 1),
        "MUTE_SUB" => Ladder(1, 2),
        // S601 hangs off the end of KI1's chain through R557 (15k), past
        // SUB AF's push (R556): 3.3 V x 21.9k / 28.7k = 2.5 V. Its net is
        // drawn crossing the LED drivers' column, next to FSQS, which it
        // was first misread as joining.
        "MENU" => Ladder(1, 3),
        "MP_W" => Ladder(2, 0),
        "MP_R" => Ladder(2, 1),
        "AUTO_TUNE" => Ladder(2, 2),
        "BAND_1_8" => Ladder(3, 0),
        "BAND_10" => Ladder(3, 1),
        "BAND_21" => Ladder(3, 2),
        "GENE" => Ladder(3, 3),
        "BAND_3_5" => Ladder(4, 0),
        "BAND_14" => Ladder(4, 1),
        "BAND_24" => Ladder(4, 2),
        "BAND_50" => Ladder(4, 3),
        "BAND_7" => Ladder(5, 0),
        "BAND_18" => Ladder(5, 1),
        "BAND_28" => Ladder(5, 2),
        "MAIN_SUB" => Ladder(5, 3),
        "SPLIT" => Ladder(6, 0),
        "DUAL_W" => Ladder(6, 1),
        "EXIT" => Ladder(7, 0),
        "REC" => Ladder(7, 1),
        "PLAY" => Ladder(7, 2),
        "SPEECH_LOCK" => Ladder(7, 3),
        "PBT_CLR" => Ladder(8, 0),
        "FILTER" => Ladder(8, 1),
        "APF_TPF" => Ladder(8, 2),
        "RIT" => Ladder(9, 0),
        "DELTA_TX" => Ladder(9, 1),
        "CLEAR" => Ladder(9, 2),
        "M_SCOPE" => Pin(PORT_B, 1),
        "QUICK" => Pin(PORT_B, 3),
        "XFC" => Pin(PORT_B, 5),
        "CHANGE" => Pin(PORT_B, 6),
        "MULTI_PUSH" => Pin(P1, 6),
        _ => None,
    }
}

/// Each encoder's two contacts (port, A bit, B bit). MAIN DIAL and RIT are
/// on MTCLKA/B and MTCLKC/D; the program counts them in MTU1/MTU2.
///
/// Every encoder lists its A contact first, so a clockwise detent plays the
/// same contact order on each. MAIN DIAL's A contact is on MTCLKB (PA6), not
/// MTCLKA: listed in pin order, as it first was, the dial ran backwards
/// (clockwise lowered the frequency) while the PBT rings, listed A first,
/// raised their CI-V values as Icom's 0 = counter-clockwise end says they
/// should. apps/emulator's interfaces::firmware::ic7610_twin_pbt_* test
/// checks both against the firmware.
const ENCODERS: [(usize, u8, u8); 5] = [
    (PORT_A, 6, 4), // MAIN_DIAL: MAINDAK PA6 (MTCLKB), MAINDBK PA4 (MTCLKA)
    (P1, 4, 5),     // MULTI: MFDAK P14, MFDBK P15
    (P4, 4, 6),     // PBT_IN: PBAAK P44, PBABK P46
    (P5, 4, 5),     // PBT_OUT: PBBAK P54, PBBBK P55
    (PORT_A, 1, 3), // RIT_DELTA_TX: RITAK PA1 (MTCLKC), RITBK PA3 (MTCLKD)
];
/// Contact states through one detent from rest (both open, read high).
const QUADRATURE: [(bool, bool); 4] = [(false, true), (false, false), (true, false), (true, true)];
/// Time between contact changes while turning: slow enough that the polled
/// encoders, sampled on the program's 250 us timer, see every state.
pub const EDGE_NS: u64 = 1_000_000;

pub struct Board {
    keys: u64,
    pots: [u8; 6],
    /// Position within the quadrature cycle per encoder (0 = rest).
    phase: [u8; 5],
    /// Queued quarter-steps: (due ns, encoder, +1/-1).
    edges: VecDeque<(u64, usize, i8)>,
    pub touch: crate::uc6528::Uc6528,
}

impl Board {
    fn new() -> Self {
        Self {
            keys: 0,
            // Pots mid-travel: audible AF, RF gain up and squelch open on
            // the RF/SQL controls' shared track.
            pots: [128; 6],
            phase: [0; 5],
            edges: VecDeque::new(),
            touch: Default::default(),
        }
    }
    fn contacts(&self, e: usize) -> (bool, bool) {
        match self.phase[e] {
            0 => (true, true),
            p => QUADRATURE[p as usize - 1],
        }
    }
    fn ladder_mv(&self, line: u8) -> u32 {
        (0..fpctl::TABLES.keys.len())
            .filter(|&id| self.keys & 1 << id != 0)
            .filter_map(|id| match wire(fpctl::TABLES.keys[id]) {
                Wire::Ladder(l, pos) if l == line => Some(LADDER_MV[pos as usize]),
                _ => None,
            })
            .min()
            .unwrap_or(VREF_MV)
    }
    fn pot_mv(&self, id: usize) -> u32 {
        self.pots[id] as u32 * VREF_MV / 255
    }
}

impl rx210::Pins for Board {
    fn level(&mut self, port: usize, _: &[u8; PORTS]) -> u8 {
        let mut v = 0xffu8;
        for id in 0..fpctl::TABLES.keys.len() {
            if self.keys & 1 << id != 0
                && let Wire::Pin(p, bit) = wire(fpctl::TABLES.keys[id])
                && p == port
            {
                v &= !(1 << bit);
            }
        }
        for (e, &(p, a, b)) in ENCODERS.iter().enumerate() {
            if p == port {
                let (la, lb) = self.contacts(e);
                v &= !((u8::from(!la)) << a | (u8::from(!lb)) << b);
            }
        }
        if port == PORT_E {
            v &= self.touch.levels();
        }
        v
    }
    fn output(&mut self, port: usize, levels: u8, _: u8, _: u64) {
        if port == PORT_E {
            self.touch.drive(levels);
        }
    }
    fn analog(&mut self, channel: usize, out: &[u8; PORTS]) -> u16 {
        // CD4051 select: A = ASL0 (PC4), B = ASL1 (PC5), C = ASL2 (PC6),
        // per SM 10-1 and confirmed by behaviour. The reverse (an earlier
        // misreading) moves every asymmetric input: SPLIT (IC452 input 4)
        // read as BAND 1.8 (input 1) and BAND 7 (input 3) as PBT CLR.
        let pc = out[PORT_C];
        let sel = (pc >> 4 & 7) as usize;
        let mv = match (channel, sel) {
            (0, 0..=5) => self.pot_mv(sel),
            (0, 6) => self.ladder_mv(0),
            (0, 7) => self.ladder_mv(1),
            (1, line) => self.ladder_mv(2 + line as u8),
            // FUDL: the microphone's UP/DN line, 3.2 V with no button held.
            (2, _) => 3200,
            _ => VREF_MV,
        };
        (mv * 4095 / VREF_MV) as u16
    }
}

pub struct FrontCpu {
    pub mcu: Mcu<Board>,
    /// Main's two lines to this board (SM 10-1, 11-8): FPWS switches the
    /// DISPLAY unit's 3.3 V supply (F3R3V, IC1141's enable, pulled down)
    /// and FRES is RES# (R375 in series, R102 pull-up). The chip runs only
    /// while both are high.
    powered: bool,
    released: bool,
    /// Guest ns the chip last came out of reset, while it runs.
    pub running_since: Option<u64>,
    /// Times it has come out of reset.
    pub starts: u32,
}

impl FrontCpu {
    /// `program` is the Front CPU's 64 KiB ROM (lzss::front_program). The
    /// chip starts unpowered and in reset: Main brings it up (`lines`).
    pub fn new(program: &[u8]) -> Self {
        Self {
            mcu: Mcu::new(Board::new(), program),
            powered: false,
            released: false,
            running_since: None,
            starts: 0,
        }
    }
    /// Main set its FPWS (power) and FRES (RES#) lines at `ns`. The chip
    /// starts from its reset vector when both are high and stops, losing
    /// its register state, when either drops.
    pub fn lines(&mut self, ns: u64, powered: bool, released: bool) {
        self.run_until(ns);
        let (was, now) = (self.powered && self.released, powered && released);
        (self.powered, self.released) = (powered, released);
        if was == now {
            return;
        }
        // Either way the chip's registers go back to their reset state;
        // only when it runs does the CPU then step from there.
        self.mcu.restart(ns);
        self.running_since = now.then_some(ns);
        self.starts += u32::from(now);
    }
    pub fn board(&self) -> &Board {
        &self.mcu.hw.pins
    }
    /// Run to guest `ns`, applying encoder contact changes on their way.
    /// Unpowered or held in reset, the chip does nothing, but the panel
    /// still moves under the user's hand.
    pub fn run_until(&mut self, ns: u64) {
        let running = self.running_since.is_some();
        while let Some(&(due, e, dir)) = self.mcu.hw.pins.edges.front() {
            if due > ns {
                break;
            }
            if running {
                self.mcu.run_until(due);
            }
            self.mcu.hw.pins.edges.pop_front();
            let p = &mut self.mcu.hw.pins.phase[e];
            *p = (*p as i8 + dir).rem_euclid(4) as u8;
            self.mcu.hw.input_changed();
        }
        if running {
            self.mcu.run_until(ns);
        }
    }
    /// A byte from Main whose stop bit ends at `ns`; lost if the chip is
    /// not running to take it.
    pub fn receive(&mut self, ns: u64, byte: u8) {
        if self.running_since.is_some() {
            self.mcu.hw.sci_receive(ns, byte);
        }
    }
    /// The next byte the program finished sending by `ns`.
    pub fn take_tx(&mut self, ns: u64) -> Option<(u64, u8)> {
        self.mcu.hw.tx.front().filter(|(t, _)| *t <= ns)?;
        self.mcu.hw.tx.pop_front()
    }
    pub fn byte_ns(&self) -> u64 {
        self.mcu.hw.sci_byte_ns()
    }
    /// When run_until next has something to do the board asked for.
    pub fn next_event_ns(&self) -> Option<u64> {
        self.mcu.hw.pins.edges.front().map(|e| e.0)
    }

    pub fn supports_key(&self, id: usize) -> bool {
        fpctl::TABLES.keys.get(id).is_some_and(|n| wire(n) != Wire::None)
    }
    pub fn key(&mut self, now: u64, id: usize, down: bool) {
        if !self.supports_key(id) {
            return;
        }
        self.run_until(now);
        let bit = 1u64 << id;
        let b = &mut self.mcu.hw.pins;
        if down {
            b.keys |= bit;
        } else {
            b.keys &= !bit;
        }
        self.mcu.hw.input_changed();
    }
    pub fn key_down(&self, id: usize) -> bool {
        self.board().keys & 1 << id != 0
    }
    /// `steps` detents; each is one full quadrature cycle, one contact
    /// change every EDGE_NS after any already queued.
    pub fn turn(&mut self, now: u64, id: usize, steps: i32) {
        if id >= ENCODERS.len() || steps == 0 {
            return;
        }
        self.run_until(now);
        let b = &mut self.mcu.hw.pins;
        let mut at = b.edges.back().map_or(now, |e| e.0.max(now)) + EDGE_NS;
        // Bound a runaway client: 1000 detents is far more than a spin.
        for _ in 0..steps.unsigned_abs().min(1000) * 4 {
            b.edges.push_back((at, id, steps.signum() as i8));
            at += EDGE_NS;
        }
    }
    pub fn pot(&mut self, now: u64, id: usize, value: u8) {
        if id < 6 {
            self.run_until(now);
            self.mcu.hw.pins.pots[id] = value;
        }
    }
    pub fn pot_value(&self, id: usize) -> Option<u8> {
        self.board().pots.get(id).copied()
    }
    /// Pen down at screen pixel `at` (800 x 480, origin top left), or up.
    pub fn touch(&mut self, now: u64, at: Option<(i32, i32)>) {
        self.run_until(now);
        self.mcu.hw.pins.touch.pen = at.map(|(x, y)| plate(x.clamp(0, 799) as u16, y.clamp(0, 479) as u16));
        self.mcu.hw.input_changed();
    }
    /// Where the pen is, in screen pixels.
    pub fn touching(&self) -> Option<(u16, u16)> {
        self.board().touch.pen.map(|(x, y)| pixel(x, y))
    }
    /// Nothing held, turning or queued: safe to treat the panel as idle.
    pub fn idle(&self) -> bool {
        let b = self.board();
        b.keys == 0 && b.edges.is_empty() && b.touch.pen.is_none()
    }
}

/// How the program turns plate readings into screen pixels with erased
/// data flash, fitted to what it reports for 50 known readings
/// (notes/ic7610-front-cpu.md, "Touch calibration"): pixel = a * X + b * Y
/// + c per axis, within 0.85 pixel everywhere. Both axes run backwards and
/// the cross terms are tiny, as for a panel square to the screen. The model
/// is a panel that matches that calibration exactly.
const CAL: [[f64; 3]; 2] = [
    [-2.087_720e-1, -3.093_756e-4, 825.562],
    [-4.385_755e-4, -1.407_847e-1, 523.431],
];

/// Screen pixel to the plate readings IC251 gives there: the calibration
/// solved backwards.
fn plate(x: u16, y: u16) -> (u16, u16) {
    let [[a, b, c], [d, e, f]] = CAL;
    let (u, v) = (x as f64 - c, y as f64 - f);
    let det = a * e - b * d;
    let r = |n: f64| (n / det).round().clamp(0.0, 4095.0) as u16;
    (r(u * e - b * v), r(a * v - d * u))
}
/// Plate readings to the screen pixel the program will report.
fn pixel(x: u16, y: u16) -> (u16, u16) {
    let [[a, b, c], [d, e, f]] = CAL;
    let (x, y) = (x as f64, y as f64);
    (
        (a * x + b * y + c).round().clamp(0.0, 799.0) as u16,
        (d * x + e * y + f).round().clamp(0.0, 479.0) as u16,
    )
}

/// Keys the schematic places on this board, for tests and the README.
pub fn wired_keys() -> Vec<&'static str> {
    fpctl::TABLES
        .keys
        .iter()
        .copied()
        .filter(|n| wire(n) != Wire::None)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rx210::Pins;

    fn key_id(name: &str) -> usize {
        fpctl::TABLES.keys.iter().position(|k| *k == name).unwrap()
    }

    /// The panel model and the calibration it is built to match agree to
    /// the pixel, and plate readings run backwards as the program expects
    /// (the left edge is the high X reading).
    #[test]
    fn a_screen_pixel_survives_the_plate_and_back() {
        for x in (0..800).step_by(7) {
            for y in (0..480).step_by(5) {
                let (px, py) = plate(x, y);
                assert_eq!(pixel(px, py), (x, y));
            }
        }
        assert!(plate(0, 0).0 > plate(799, 0).0);
        assert!(plate(0, 0).1 > plate(0, 479).1);
    }

    /// Main powers the board (FPWS) and releases RES# (FRES); the chip
    /// runs only while both hold and starts over each time they do.
    #[test]
    fn the_chip_runs_only_while_main_powers_and_releases_it() {
        use rx::Bus;
        // mov.l #1,r1; mov.l #10h,r2; mov.b r1,[r2]; bra .
        let mut rom = vec![0xff; rx210::ROM_BYTES];
        let code = [0xfb, 0x12, 1, 0, 0, 0, 0xfb, 0x22, 0x10, 0, 0, 0, 0xc3, 0x21, 0x2e, 0x00];
        rom[..code.len()].copy_from_slice(&code);
        rom[rx210::ROM_BYTES - 4..].copy_from_slice(&rx210::ROM_BASE.to_le_bytes());
        let ms = 1_000_000;
        let mut f = FrontCpu::new(&rom);
        let ran = |f: &FrontCpu| f.mcu.hw.peek8(0x10) == Some(1);
        f.run_until(10 * ms);
        assert!(!ran(&f), "ran before Main powered it");
        f.lines(10 * ms, true, false);
        f.run_until(11 * ms);
        assert!(!ran(&f), "ran while held in reset");
        f.lines(11 * ms, true, true);
        assert_eq!(f.running_since, Some(11 * ms));
        f.run_until(12 * ms);
        assert!(ran(&f));
        f.lines(13 * ms, true, false);
        let retired = f.mcu.cpu.retired;
        f.run_until(20 * ms);
        assert_eq!(f.mcu.cpu.retired, retired, "ran while held in reset");
        f.lines(20 * ms, false, true);
        f.lines(21 * ms, true, true);
        assert_eq!((f.starts, f.running_since), (2, Some(21 * ms)));
    }

    #[test]
    fn transmit_and_power_are_not_on_this_board() {
        let names = wired_keys();
        assert!(!names.contains(&"TRANSMIT"));
        assert!(!names.contains(&"POWER"));
        // PB0 (TRSK) reads released whatever the panel does.
        let mut b = Board::new();
        b.keys = u64::MAX;
        assert_eq!(b.level(PORT_B, &[0; PORTS]) & 1, 1);
    }

    #[test]
    fn ladders_reach_the_adc_through_the_selected_multiplexer_input() {
        let mut b = Board::new();
        let mut out = [0u8; PORTS];
        let select = |out: &mut [u8; PORTS], sel: u8| {
            out[PORT_C] = sel << 4;
        };
        // KI3 is IC452 input 1: idle 3.3 V, GENE (fourth) 2.5 V, and 1.8
        // (first) wins over GENE when both are held.
        select(&mut out, 1);
        assert_eq!(b.analog(1, &out), 4095);
        b.keys |= 1 << key_id("GENE");
        assert_eq!(b.analog(1, &out), (2500 * 4095 / 3300) as u16);
        b.keys |= 1 << key_id("BAND_1_8");
        assert_eq!(b.analog(1, &out), 0);
        // Another line is untouched, including input 4, which a reversed
        // select would confuse with input 1.
        select(&mut out, 2);
        assert_eq!(b.analog(1, &out), 4095);
        select(&mut out, 4);
        assert_eq!(b.analog(1, &out), 4095);
        // IC451 input 1 is the MAIN RF/SQL pot.
        b.pots[1] = 255;
        select(&mut out, 1);
        assert_eq!(b.analog(0, &out), 4095);
        b.pots[1] = 0;
        assert_eq!(b.analog(0, &out), 0);
    }

    #[test]
    fn a_detent_is_one_quadrature_cycle_back_to_rest() {
        let mut b = Board::new();
        let mut seen = Vec::new();
        for _ in 0..4 {
            b.phase[0] = (b.phase[0] + 1) % 4;
            seen.push(b.level(PORT_A, &[0; PORTS]) >> 4 & 0b101);
        }
        // PA4 and PA6 (bits 0 and 2 here) step through Gray code to rest,
        // the A contact (PA6) closing first and opening first, as on every
        // other encoder.
        assert_eq!(seen, [0b001, 0b000, 0b100, 0b101]);
    }
}

/// Main's end of the link to a Front CPU running its real program: bytes
/// each way with the times they finish on the wire.
///
/// The Front CPU is usually stepped lazily, caught up to Main's time
/// whenever Main touches the link. A host with cores to spare can instead
/// *lend* it out (`lend`) and run it on another thread for a window of
/// guest time while Main runs the same window, then hand it back
/// (`take_back`) at the window's end. While it is out, this end only
/// queues what Main does to it and serves Main from what it had already
/// sent; the exchange happens at the hand-back, always at the same guest
/// instants whichever thread ran it, so a run is the same run on one core
/// or four. What that costs in fidelity is bounded by the wire itself:
/// a byte from Main lands a whole byte time (260 us at 38,400 bit/s)
/// after Main writes it, so as long as a window is shorter than that it
/// still arrives at its exact instant; a byte from the Front CPU reaches
/// Main at most one window late; and FPWS/FRES (power and reset, changed
/// a few times a session) take effect at the window's end.
pub struct Link {
    /// `None` while lent out.
    cpu: Option<Box<FrontCpu>>,
    to_main: VecDeque<(u64, u8)>,
    ran_to: u64,
    /// When the last byte from Main finishes on the wire.
    main_tx_end: u64,
    /// What Main did to the Front CPU while it was lent out, in order.
    pending: Vec<ToFront>,
    /// The Front CPU's byte time as at its last hand-back, for Main's
    /// bytes while it is out (its program sets the baud rate once, at
    /// start-up, long before anything is lent).
    byte_ns: u64,
    /// The last FPWS/FRES levels Main asked for, so an unchanged pair (the
    /// lines are re-read on every port write) queues nothing.
    lines: Option<(bool, bool)>,
}

enum ToFront {
    Byte(u64, u8),
    Lines(u64, bool, bool),
}

/// The longest Main runs without the Front CPU catching up: under one
/// byte time at the link's 38400 bit/s, so a byte the program sends is
/// late to Main by less than a byte.
pub const QUANTUM_NS: u64 = 200_000;

impl Link {
    pub fn new(program: &[u8]) -> Self {
        let cpu = Box::new(FrontCpu::new(program));
        Self {
            byte_ns: cpu.byte_ns(),
            cpu: Some(cpu),
            to_main: VecDeque::new(),
            ran_to: 0,
            main_tx_end: 0,
            pending: Vec::new(),
            lines: None,
        }
    }
    /// The Front CPU, which must not be lent out: panel calls and
    /// read-backs belong between windows, when the host has it back.
    pub fn cpu(&self) -> &FrontCpu {
        self.cpu.as_deref().expect("the Front CPU is lent out")
    }
    pub fn cpu_mut(&mut self) -> &mut FrontCpu {
        self.cpu.as_deref_mut().expect("the Front CPU is lent out")
    }
    pub fn lent(&self) -> bool {
        self.cpu.is_none()
    }
    /// Hand the Front CPU, caught up to `now`, to a host that will run it
    /// to the end of a window itself and then `take_back` it.
    pub fn lend(&mut self, now: u64) -> Box<FrontCpu> {
        self.run(now);
        let cpu = self.cpu.take().expect("the Front CPU is already lent out");
        self.byte_ns = cpu.byte_ns();
        cpu
    }
    /// The Front CPU back, run to `at`: give it what Main sent meanwhile
    /// and collect what it sent Main.
    pub fn take_back(&mut self, mut cpu: Box<FrontCpu>, at: u64) {
        assert!(self.cpu.is_none(), "the Front CPU was not lent out");
        for m in self.pending.drain(..) {
            // Never in the Front CPU's past: a byte lands at its own time
            // (later than `at` unless a window outran the byte time), the
            // lines at the window's end.
            match m {
                ToFront::Byte(t, b) => cpu.receive(t.max(at), b),
                ToFront::Lines(t, powered, released) => cpu.lines(t.max(at), powered, released),
            }
        }
        self.byte_ns = cpu.byte_ns();
        self.cpu = Some(cpu);
        self.ran_to = self.ran_to.max(at);
        self.collect(at);
    }
    /// Catch the Front CPU up to Main's `now` and collect what it sent.
    /// Nothing to do while it is lent: it is being run elsewhere.
    pub fn run(&mut self, now: u64) {
        if now < self.ran_to {
            return;
        }
        let Some(cpu) = self.cpu.as_mut() else { return };
        cpu.run_until(now);
        self.ran_to = now;
        self.collect(now);
    }
    fn collect(&mut self, now: u64) {
        let cpu = self.cpu.as_mut().expect("collect needs the Front CPU");
        while let Some((t, b)) = cpu.take_tx(now) {
            self.to_main.push_back((t, b));
        }
    }
    /// Main's FPWS and FRES levels at `now` (FrontCpu::lines).
    pub fn lines(&mut self, now: u64, powered: bool, released: bool) {
        if self.cpu.is_none() {
            if self.lines != Some((powered, released)) {
                self.pending.push(ToFront::Lines(now, powered, released));
            }
        } else {
            self.run(now);
            self.cpu_mut().lines(now, powered, released);
        }
        self.lines = Some((powered, released));
    }
    /// A byte Main finished writing to its transmit register at `now`.
    pub fn from_main(&mut self, now: u64, byte: u8) {
        self.run(now);
        // Main's SCI model frees its transmit register at once, so Main
        // writes a frame's bytes microseconds apart; on the wire each
        // still takes a whole byte time after the one before. Delivering
        // them as written overran the RX210's receiver and lost all but
        // the first byte of every frame: the touch calibration screen's
        // mode command never arrived and Main gave up on it.
        let byte_ns = self.cpu.as_ref().map_or(self.byte_ns, |c| c.byte_ns());
        let t = now.max(self.main_tx_end) + byte_ns;
        self.main_tx_end = t;
        match self.cpu.as_mut() {
            Some(cpu) => cpu.receive(t, byte),
            None => self.pending.push(ToFront::Byte(t, byte)),
        }
    }
    /// The next byte for Main's receiver if it has arrived by `now`.
    pub fn to_main(&mut self, now: u64) -> Option<u8> {
        self.to_main.front().filter(|e| e.0 <= now)?;
        self.to_main.pop_front().map(|e| e.1)
    }
    /// When Main next needs to look: a byte arriving (if it can take one),
    /// a scheduled panel change, or the catch-up quantum. While the Front
    /// CPU is lent, only a byte already here: the rest happens at the
    /// hand-back, which the host does at a window's end anyway.
    pub fn next_event_ns(&self, can_receive: bool) -> u64 {
        let byte = self.to_main.front().filter(|_| can_receive).map_or(u64::MAX, |e| e.0);
        let Some(cpu) = self.cpu.as_ref() else { return byte };
        let mut t = byte.min(self.ran_to + QUANTUM_NS);
        if let Some(e) = cpu.next_event_ns() {
            t = t.min(e);
        }
        t
    }
}

#[cfg(test)]
mod link_tests {
    use super::*;
    use rx::Bus;

    /// Main hands its SCI bytes over faster than the wire carries them;
    /// the RX210 must still see one byte per frame time, none overrun.
    #[test]
    fn bytes_main_writes_together_arrive_a_frame_apart() {
        let mut rom = vec![0xff; rx210::ROM_BYTES];
        rom[..2].copy_from_slice(&[0x2e, 0x00]); // bra .
        rom[rx210::ROM_BYTES - 4..].copy_from_slice(&rx210::ROM_BASE.to_le_bytes());
        let mut link = Link::new(&rom);
        link.lines(0, true, true);
        let hw = &mut link.cpu_mut().mcu.hw;
        // 8N1, BRR 0 at LOCO with ABCS: a 1.28 ms frame; receiver on.
        hw.write8(rx210::SCI1 + 7, 0x10);
        hw.write8(rx210::SCI1 + 1, 0);
        hw.write8(rx210::SCI1 + 2, 0x30);
        let frame = link.cpu().byte_ns();
        assert_eq!(frame, 1_280_000);
        // Three bytes written 2 us apart, as Main's SCI model allows.
        for (i, b) in [0xfe, 0x00, 0xfd].into_iter().enumerate() {
            link.from_main(1_000_000 + 2_000 * i as u64, b);
        }
        for (i, b) in [0xfe, 0x00, 0xfd].into_iter().enumerate() {
            let due = 1_000_000 + frame * (i as u64 + 1);
            link.run(due - 10_000);
            assert_ne!(link.cpu_mut().mcu.hw.read8(rx210::SCI1 + 5), b, "byte {i} early");
            link.run(due);
            let hw = &mut link.cpu_mut().mcu.hw;
            let ssr = hw.read8(rx210::SCI1 + 4);
            assert_eq!(ssr & 0x20, 0, "byte {i} overran");
            assert_eq!(hw.read8(rx210::SCI1 + 5), b);
        }
    }

    /// A link whose Front CPU idles in `bra .` with SCI1 at 1.28 ms a
    /// frame, transmitter and receiver on, powered and released at 0.
    fn idle_link() -> Link {
        let mut rom = vec![0xff; rx210::ROM_BYTES];
        rom[..2].copy_from_slice(&[0x2e, 0x00]); // bra .
        rom[rx210::ROM_BYTES - 4..].copy_from_slice(&rx210::ROM_BASE.to_le_bytes());
        let mut link = Link::new(&rom);
        link.lines(0, true, true);
        let hw = &mut link.cpu_mut().mcu.hw;
        hw.write8(rx210::SCI1 + 7, 0x10);
        hw.write8(rx210::SCI1 + 1, 0);
        hw.write8(rx210::SCI1 + 2, 0x30);
        link
    }

    /// One window with the Front CPU lent out, as a host thread runs it.
    fn lent_window(link: &mut Link, start: u64, end: u64) {
        let mut cpu = link.lend(start);
        cpu.run_until(end);
        link.take_back(cpu, end);
    }

    /// Bytes Main writes while the Front CPU is out still land in RDR at
    /// their own stop bits, exactly as when it is stepped in place: they
    /// are a byte time ahead of Main, more than a window.
    #[test]
    fn bytes_main_writes_while_it_is_lent_arrive_on_time() {
        const WINDOW: u64 = 100_000;
        let mut link = idle_link();
        let frame = link.cpu().byte_ns();
        let mut now = 0;
        // When RDR changed, by window. Distinct bytes, none RDR's reset 0.
        let sent = [0xfe, 0x01, 0xfd];
        let mut changes = Vec::new();
        let mut rdr = 0;
        while now < 1_000_000 + 4 * frame {
            let end = now + WINDOW;
            let mut cpu = link.lend(now);
            if now == 1_000_000 {
                // Main's side of the same window, while the CPU is away.
                assert!(link.lent());
                for (i, b) in sent.into_iter().enumerate() {
                    link.from_main(now + 2_000 * i as u64, b);
                }
            }
            cpu.run_until(end);
            link.take_back(cpu, end);
            now = end;
            let hw = &mut link.cpu_mut().mcu.hw;
            assert_eq!(hw.read8(rx210::SCI1 + 4) & 0x20, 0, "overrun by {now}");
            let b = hw.read8(rx210::SCI1 + 5);
            if b != rdr {
                rdr = b;
                changes.push((b, now));
            }
        }
        // Each byte is in RDR by the end of the window holding its stop
        // bit, a frame apart from 1 ms: 2.28, 3.56 and 4.84 ms.
        let due: Vec<_> = (1..=3).map(|i| (1_000_000 + frame * i).next_multiple_of(WINDOW)).collect();
        assert_eq!(changes, sent.into_iter().zip(due).collect::<Vec<_>>());
    }

    /// What the Front CPU sends while it is out reaches Main at the hand-
    /// back, stamped with the time it finished on the wire.
    #[test]
    fn a_byte_the_front_cpu_sends_while_lent_reaches_main_at_the_hand_back() {
        let mut link = idle_link();
        link.cpu_mut().mcu.hw.write8(rx210::SCI1 + 3, 0x5a);
        let mut now = 0;
        while now < 1_200_000 {
            lent_window(&mut link, now, now + 100_000);
            now += 100_000;
        }
        let mut cpu = link.lend(now);
        cpu.run_until(1_300_000);
        assert_eq!(link.to_main(1_300_000), None, "nothing until it is back");
        link.take_back(cpu, 1_300_000);
        assert_eq!(link.to_main(1_279_999), None);
        assert_eq!(link.to_main(1_300_000), Some(0x5a));
    }

    /// Power and reset changed while the Front CPU is out take effect at
    /// the window's end, in the order Main changed them; a level Main
    /// rewrites unchanged queues nothing.
    #[test]
    fn lines_changed_while_lent_apply_at_the_hand_back() {
        let mut link = idle_link();
        assert_eq!(link.cpu().starts, 1);
        let cpu = link.lend(0);
        link.lines(10_000, true, false);
        link.lines(11_000, true, false);
        link.lines(12_000, true, true);
        link.take_back(cpu, 100_000);
        assert_eq!(link.cpu().starts, 2, "held in reset, then released");
        assert_eq!(link.cpu().running_since, Some(100_000));
    }
}
