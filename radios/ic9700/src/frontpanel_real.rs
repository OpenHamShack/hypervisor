//! Optional stock front firmware. The behavioural object below only parses
//! host gestures/holds; its UART replies are never connected to SCIF4.
#[path = "frontpanel.rs"]
pub mod model;
use crate::rl78g14::Machine;
use core::fmt::Write;
pub use model::{
    Config, FRAME_GAP_NS, MIN_REPORT_NS, NO_TOUCH, OFF_AF_MAIN, OFF_AF_SUB, OFF_DIAL, OFF_KEYS,
    OFF_MULTI, OFF_RF_SQL_MAIN, OFF_RF_SQL_SUB, OFF_TOUCH, OFF_VERSION, TURN_GAP_NS,
};
use parts::fpctl::{Error, Reply};

pub static ROM: &[u8; 32768] = include_bytes!(env!("ICOM_FRONTCPU_IMAGE"));
static DATA: &[u8; 4096] = include_bytes!(env!("ICOM_FRONTCPU_DATA_FLASH"));

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct FrontPanel {
    pub machine: Machine,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    host_clock: fn() -> u64,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub host_cost: u64,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub host_total: u64,
    host: model::FrontPanel,
    previous: [u8; 32],
    inputs_dirty: bool,
    controls: [u8; 32],
    reset_asserted: bool,
    raw_touch: Option<(u16, u16)>,
    raw_mode: bool,
    dial_left: i32,
    multi_left: i32,
    edge_due: u64,
    multi_phase: u8,
    /// Parsed normal-link frame, held until complete so updates can be refused.
    ingress: [u8; 34],
    ingress_len: usize,
    ingress_escape: bool,
    ingress_active: bool,
    pub dropped_frames: u32,
}
impl FrontPanel {
    pub fn new(cfg: Config) -> Self {
        let host = model::FrontPanel::new(cfg);
        let previous = host.report();
        Self {
            machine: Machine::new(ROM, *DATA),
            host_clock: || 0,
            host_cost: 0,
            host_total: 0,
            host,
            previous,
            inputs_dirty: true,
            controls: [0; 32],
            reset_asserted: false,
            raw_touch: None,
            raw_mode: false,
            dial_left: 0,
            multi_left: 0,
            edge_due: 0,
            multi_phase: 0,
            ingress: [0; 34],
            ingress_len: 0,
            ingress_escape: false,
            ingress_active: false,
            dropped_frames: 0,
        }
    }
    pub fn reset(&mut self) {
        let now = self.machine.hw.now;
        self.restart(now);
        self.host.reset();
    }
    fn restart(&mut self, now: u64) {
        let flash = self.machine.hw.flash;
        self.machine = Machine::new(ROM, flash);
        self.machine.hw.now = now;
        self.controls = [0; 32];
        self.ingress_active = false;
        self.ingress_len = 0;
        self.dial_left = 0;
        self.multi_left = 0;
        self.edge_due = now;
        self.multi_phase = 0;
        self.raw_touch = None;
        self.raw_mode = false;
        self.inputs_dirty = true;
    }
    pub fn set_reset(&mut self, now: u64, asserted: bool) {
        if self.reset_asserted == asserted {
            return;
        }
        self.step(now);
        self.restart(now);
        self.host.set_reset(now, asserted);
        self.previous = self.host.report();
        self.reset_asserted = asserted;
    }
    pub fn cpu_write(&mut self, now: u64, byte: u8) {
        self.step(now);
        if self.reset_asserted {
            return;
        }
        match byte {
            0xfe => {
                self.ingress_len = 0;
                self.ingress_active = true;
                self.ingress_escape = false;
            }
            _ if !self.ingress_active => {}
            0xfd => {
                self.ingress_active = false;
                if self.ingress_escape || self.ingress_len == 0 {
                    return;
                }
                let t = self.ingress[0] as usize;
                if t == 0 && self.ingress_len > 1 && self.ingress[1] == 2 {
                    self.machine.refused_updates += 1;
                    return;
                }
                // Preserve the wire grammar, including raw FB/FC.
                self.machine.hw.receive(0xfe);
                for i in 0..self.ingress_len {
                    let b = self.ingress[i];
                    if b >= 0xfd {
                        self.machine.hw.receive(0xff);
                        self.machine.hw.receive(b & 15);
                    } else {
                        self.machine.hw.receive(b);
                    }
                }
                self.machine.hw.receive(0xfd);
            }
            _ => {
                if self.ingress_escape {
                    self.ingress_escape = false;
                    if !(13..=15).contains(&byte) {
                        self.ingress_active = false;
                        return;
                    }
                    self.ingress_push(0xf0 | byte);
                } else if byte == 0xff {
                    self.ingress_escape = true;
                } else {
                    self.ingress_push(byte);
                }
            }
        }
    }
    fn ingress_push(&mut self, b: u8) {
        if self.ingress_len == self.ingress.len() {
            self.ingress_active = false;
            return;
        }
        self.ingress[self.ingress_len] = b;
        self.ingress_len += 1;
    }
    pub fn step(&mut self, now: u64) {
        if self.reset_asserted {
            return;
        }
        let began = (self.host_clock)();
        self.host.step(now);
        self.sync_inputs();
        // Edges occur on the virtual device clock, spaced across timer scans.
        while self.machine.hw.now < now {
            if self.machine.hw.now >= self.edge_due {
                if self.dial_left != 0 {
                    let positive = self.dial_left > 0;
                    self.machine.hw.dial_edge(positive);
                    self.dial_left -= if positive { 1 } else { -1 };
                }
                if self.multi_left != 0 {
                    let positive = self.multi_left > 0;
                    self.multi_phase =
                        self.multi_phase.wrapping_add(if positive { 1 } else { 3 }) & 3;
                    self.machine.hw.pins[14] =
                        (self.machine.hw.pins[14] & !3) | [0, 1, 3, 2][self.multi_phase as usize];
                    self.multi_left -= if positive { 1 } else { -1 };
                }
                self.edge_due = self.machine.hw.now + 2_000_000;
            }
            self.machine.run_until(now.min(self.edge_due));
            if self.failed() {
                break;
            }
        }
        self.controls = self.machine.controls();
        let cost = (self.host_clock)().saturating_sub(began);
        self.host_cost = self.host_cost.saturating_add(cost);
        self.host_total = self.host_total.saturating_add(cost);
    }
    pub fn bind_host_clock(&mut self, clock: fn() -> u64) {
        self.host_clock = clock;
    }
    fn sync_inputs(&mut self) {
        let wanted = self.host.report();
        if wanted == self.previous && !self.inputs_dirty {
            return;
        }
        self.inputs_dirty = false;
        let pixel_touch = if !self.raw_mode {
            let x = u16::from_be_bytes([wanted[20], wanted[21]]);
            let y = u16::from_be_bytes([wanted[22], wanted[23]]);
            if x == NO_TOUCH || y == NO_TOUCH {
                None
            } else {
                self.machine.pixel_to_raw(x, y)
            }
        } else {
            None
        };
        let current = self.machine.report();
        let h = &mut self.machine.hw;
        h.pins[7] = !wanted[0x0d];
        for (port, bit, off, mask, inverted) in [
            (14, 6, 0x10, 4, true),
            (4, 2, 0x10, 8, true),
            (4, 3, 0x10, 16, true),
            (5, 4, 0x11, 2, false),
            (5, 5, 0x11, 1, false),
            (13, 7, 0x10, 2, false),
            (3, 1, 0x10, 1, false),
        ] {
            let high = (wanted[off] & mask != 0) ^ inverted;
            h.pins[port] = (h.pins[port] & !(1 << bit)) | if high { 1 << bit } else { 0 };
        }
        // Four ladder tables contain report pointer, preserve mask, five states.
        for slot in 0..4 {
            let p = 0x299c + 8 * slot;
            let addr = u16::from_le_bytes([ROM[p], ROM[p + 1]]) as usize;
            let off = addr - 0xf2de;
            let mask = !ROM[p + 2];
            let state = (0..5)
                .find(|&n| ROM[p + 3 + n] & mask == wanted[off] & mask)
                .unwrap_or(0);
            h.adc[slot] = [1023, 16 * 4, 64 * 4, 128 * 4, 192 * 4][state];
        }
        for n in 0..4 {
            // The firmware leaves its remembered ADC value two counts
            // behind movement (34b5..34d3). Choose the side of the target
            // quantization bin that settles to the requested host level.
            let raw = wanted[0x1c + n] as u16 * 4;
            h.adc[4 + n] = if wanted[0x1c + n] < current[0x1c + n] {
                raw.saturating_sub(2)
            } else {
                raw + 2
            }
            .min(1023);
        }
        h.adc[19] = if wanted[0x11] & 0x80 != 0 {
            0
        } else if wanted[0x11] & 0x40 != 0 {
            40 * 4
        } else {
            1023
        };
        if self.raw_mode {
            h.touch = self.raw_touch;
        } else {
            h.touch = pixel_touch;
        }
        let old = u16::from_be_bytes([self.previous[24], self.previous[25]]);
        let new = u16::from_be_bytes([wanted[24], wanted[25]]);
        self.dial_left = self
            .dial_left
            .saturating_add(new.wrapping_sub(old) as i16 as i32);
        self.multi_left = self
            .multi_left
            .saturating_add(wanted[27].wrapping_sub(self.previous[27]) as i8 as i32 * 4);
        self.previous = wanted;
    }
    pub fn failed(&self) -> bool {
        self.machine.cpu.fault.is_some()
            || self.machine.hw.bad_access.is_some()
            || self.machine.hw.overflow
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        if self.reset_asserted || self.failed() {
            None
        } else {
            Some(self.machine.hw.now + 250_000)
        }
    }
    pub fn has_byte(&self, _now: u64) -> bool {
        !self.reset_asserted && self.machine.hw.has_byte()
    }
    pub fn take_byte(&mut self, _now: u64) -> Option<u8> {
        if self.reset_asserted {
            None
        } else {
            self.machine.hw.take()
        }
    }
    pub fn report(&self) -> [u8; 32] {
        self.machine.report()
    }
    pub fn ctl(&self) -> &[u8; 32] {
        &self.controls
    }
    pub fn booted(&self) -> bool {
        self.machine.cpu.instructions > 0
            && self.machine.hw.ram[0x43e] & 0x40 == 0
            && self.machine.hw.now > 40_000_000
    }
    pub fn key(&mut self, now: u64, off: usize, bit: u8, down: bool) {
        self.step(now);
        self.host.key(now, off, bit, down);
        self.sync_inputs();
    }
    pub fn pot(&mut self, now: u64, off: usize, v: u8) {
        self.step(now);
        self.host.pot(now, off, v);
        self.sync_inputs();
    }
    pub fn knob(&mut self, now: u64, off: usize, n: i32) {
        self.step(now);
        self.host.knob(now, off, n);
        self.sync_inputs();
    }
    pub fn turn(&mut self, now: u64, off: usize, n: i32) {
        self.step(now);
        self.host.turn(now, off, n);
        self.sync_inputs();
    }
    pub fn touch(&mut self, now: u64, at: Option<(i32, i32)>) {
        self.step(now);
        self.raw_mode = false;
        self.inputs_dirty = true;
        self.host.touch(now, at);
        self.sync_inputs();
    }
    pub fn touch_raw(&mut self, now: u64, at: Option<(u16, u16)>) {
        self.step(now);
        self.raw_mode = true;
        self.raw_touch = at;
        self.inputs_dirty = true;
        self.sync_inputs();
    }
    pub fn hold_bit(&mut self, now: u64, off: usize, bit: u8, ms: u32) -> bool {
        self.step(now);
        let ok = self.host.hold_bit(now, off, bit, ms);
        self.sync_inputs();
        ok
    }
    pub fn calibration_record(&self) -> Option<[u8; 16]> {
        if self.machine.hw.flash[16..32] == ROM[0x2ac8..0x2ad8] {
            Some(self.machine.hw.flash[..16].try_into().unwrap())
        } else {
            None
        }
    }
    pub fn restore_calibration_record(&mut self, record: Option<[u8; 16]>) -> bool {
        if !self.host.restore_calibration_record(record) {
            return false;
        }
        self.machine.hw.flash[..32].fill(255);
        if let Some(r) = record {
            self.machine.hw.flash[..16].copy_from_slice(&r);
            self.machine.hw.flash[16..32].copy_from_slice(&ROM[0x2ac8..0x2ad8]);
        }
        true
    }
    pub fn byte_verb(
        &mut self,
        now: u64,
        verb: &str,
        args: &[&str],
        reply: &mut Reply,
    ) -> Option<Result<(), Error>> {
        if verb.eq_ignore_ascii_case("get") {
            if !args.is_empty() {
                return Some(Err(Error::Usage));
            }
            self.step(now);
            let _ = write!(reply, " ");
            for b in self.report() {
                let _ = write!(reply, "{b:02x}");
            }
            return Some(Ok(()));
        }
        self.step(now);
        let result = self.host.byte_verb(now, verb, args, reply);
        self.sync_inputs();
        result
    }
}
