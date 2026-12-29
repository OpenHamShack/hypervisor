//! IC251, the DISPLAY unit's resistive touch controller: a UC6528, which is
//! a TSC2046-class part (the same four-wire interface, control byte and
//! pin-out as TI's TSC2046, SBAS265, from which this is written). The Front
//! CPU bit-bangs it on PE0-PE5 (see frontcpu.rs for the wiring).
//!
//! What the model covers is what a host can observe on the pins:
//!
//! - While CS is low, a 1 on DIN at a DCLK rising edge is a start bit; the
//!   next seven rising edges clock in the rest of the control byte, MSB
//!   first: S, A2-A0 (channel), MODE (1 = 8-bit), SER/DFR, PD1, PD0.
//! - The falling edge after the eighth bit raises BUSY for one clock; the
//!   next falling edge drops it and puts the result's MSB on DOUT, and each
//!   falling edge after that the next bit, then zeros. So a host reading on
//!   rising edges sees the result on the 10th to 21st (12-bit) clocks.
//! - A new start bit may arrive while a result is still shifting out (the
//!   datasheet's 16-clocks-per-conversion mode); the output carries on.
//! - PENIRQ is low while the pen is down and the last control byte left it
//!   enabled (PD0 = 0), which includes the power-up state.
//! - CS high abandons everything; BUSY and DOUT go high-impedance, and the
//!   board's pull-downs (R255, R256) read them low.
//!
//! The analogue side is reduced to what the program reads: the X and Y
//! plate positions (channels 101 and 001) as 12-bit fractions, and the
//! touch-pressure pair Z1 (011) and Z2 (100). Timing within a conversion
//! (acquisition time) is not modelled: a bit-banging host is far slower.

/// Pin roles, as bit positions on port E (service manual 10-1: TWCS,
/// TWBUSY, TWDTX, TWDRX, TWDCLC, TWPIRQ).
pub const CS: u8 = 0;
pub const BUSY: u8 = 1;
pub const DIN: u8 = 2;
pub const DOUT: u8 = 3;
pub const DCLK: u8 = 4;
pub const PENIRQ: u8 = 5;

#[derive(Clone, Debug, Default)]
pub struct Uc6528 {
    /// Pen position as raw 12-bit plate readings (X, Y), or None.
    pub pen: Option<(u16, u16)>,
    cs_low: bool,
    dclk: bool,
    din: bool,
    /// Control bits received so far (0 = waiting for a start bit).
    got: u8,
    control: u8,
    /// Set from the eighth bit's rising edge until the falling edge after.
    converting: bool,
    busy: bool,
    /// The result being shifted out and how many bits remain.
    result: u16,
    left: u8,
    dout: bool,
    /// PD0 of the last control byte: 0 keeps PENIRQ enabled.
    pd0: bool,
    /// Control bytes taken, by channel (A2-A0): for tests and probes.
    pub commands: [u32; 8],
}

impl Uc6528 {
    pub fn new() -> Self {
        Self::default()
    }

    /// The three outputs as port E bits (BUSY, DOUT, PENIRQ). The rest of
    /// the byte is 1 so it can be ANDed into other inputs.
    pub fn levels(&self) -> u8 {
        let mut v = 0xff & !(1 << BUSY | 1 << DOUT | 1 << PENIRQ);
        if self.cs_low && self.busy {
            v |= 1 << BUSY;
        }
        if self.cs_low && self.dout {
            v |= 1 << DOUT;
        }
        if !(self.pen.is_some() && !self.pd0) {
            v |= 1 << PENIRQ;
        }
        v
    }

    /// The Front CPU's levels on CS, DIN and DCLK (port E bits as above).
    pub fn drive(&mut self, port_e: u8) {
        let cs_low = port_e & 1 << CS == 0;
        let din = port_e & 1 << DIN != 0;
        let dclk = port_e & 1 << DCLK != 0;
        if !cs_low {
            *self = Self { pen: self.pen, pd0: self.pd0, commands: self.commands, ..Self::default() };
            self.dclk = dclk;
            self.din = din;
            return;
        }
        self.cs_low = true;
        self.din = din;
        if dclk == self.dclk {
            return;
        }
        self.dclk = dclk;
        if dclk {
            self.rising();
        } else {
            self.falling();
        }
    }

    fn rising(&mut self) {
        if self.got == 0 {
            if self.din {
                self.got = 1;
                self.control = 1;
            }
            return;
        }
        self.control = self.control << 1 | self.din as u8;
        self.got += 1;
        if self.got == 8 {
            self.got = 0;
            self.converting = true;
            self.pd0 = self.control & 1 != 0;
        }
    }

    fn falling(&mut self) {
        if self.converting {
            self.converting = false;
            self.busy = true;
            let channel = self.control >> 4 & 7;
            self.commands[channel as usize] += 1;
            let eight = self.control & 8 != 0;
            let full = self.sample(channel);
            (self.result, self.left) = if eight { (full >> 4, 8) } else { (full, 12) };
            self.dout = false;
        } else if self.busy {
            self.busy = false;
            self.shift();
        } else if self.left > 0 {
            self.shift();
        } else {
            self.dout = false;
        }
    }

    fn shift(&mut self) {
        if self.left == 0 {
            self.dout = false;
            return;
        }
        self.left -= 1;
        self.dout = self.result >> self.left & 1 != 0;
    }

    /// A 12-bit conversion of `channel` with the pen where it is now.
    fn sample(&self, channel: u8) -> u16 {
        match (channel, self.pen) {
            (0b101, Some((x, _))) => x,
            (0b001, Some((_, y))) => y,
            // Z1 and Z2 for a firm press: the datasheet's pressure formula
            // R = Rx * X/4096 * (Z2/Z1 - 1) then gives a small resistance.
            (0b011, Some(_)) => 0x600,
            (0b100, Some(_)) => 0xa00,
            // No pen: the plates are open, the driven plate's opposite side
            // reads nothing and Z1 is zero.
            (0b011, None) => 0,
            (0b100, None) => 0xfff,
            (0b101 | 0b001, None) => 0,
            // Temperature, battery and auxiliary inputs: mid-scale.
            _ => 0x800,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    /// A host clocking one control byte and reading `n` bits on rising
    /// edges, the way the datasheet's 24-clock timing diagram shows.
    fn convert(c: &mut Uc6528, control: u8, n: usize) -> (u16, Vec<bool>) {
        let mut busy = Vec::new();
        let clock = |c: &mut Uc6528, din: bool| {
            let d = (din as u8) << DIN;
            c.drive(d);
            c.drive(d | 1 << DCLK);
        };
        for i in (0..8).rev() {
            clock(c, control >> i & 1 != 0);
            c.drive(0);
        }
        busy.push(c.levels() & 1 << BUSY != 0);
        clock(c, false);
        c.drive(0);
        busy.push(c.levels() & 1 << BUSY != 0);
        let mut v = 0u16;
        for _ in 0..n {
            clock(c, false);
            v = v << 1 | (c.levels() >> DOUT & 1) as u16;
            c.drive(0);
        }
        (v, busy)
    }

    #[test]
    fn a_control_byte_gives_busy_then_the_result_msb_first() {
        let mut c = Uc6528::new();
        c.pen = Some((0xabc, 0x123));
        // X, 12-bit, differential, PENIRQ enabled.
        let (x, busy) = convert(&mut c, 0b1101_0000, 12);
        assert_eq!(x, 0xabc);
        assert_eq!(busy, [true, false]);
        let (y, _) = convert(&mut c, 0b1001_0000, 12);
        assert_eq!(y, 0x123);
        // 8-bit mode returns the top eight bits.
        let (y8, _) = convert(&mut c, 0b1001_1000, 8);
        assert_eq!(y8, 0x12);
        assert_eq!(c.commands[0b101], 1);
        assert_eq!(c.commands[0b001], 2);
    }

    #[test]
    fn penirq_follows_the_pen_unless_pd0_disables_it() {
        let mut c = Uc6528::new();
        c.drive(0);
        assert_ne!(c.levels() & 1 << PENIRQ, 0, "no pen");
        c.pen = Some((1, 1));
        assert_eq!(c.levels() & 1 << PENIRQ, 0, "pen down, power-up state");
        convert(&mut c, 0b1101_0001, 12);
        assert_ne!(c.levels() & 1 << PENIRQ, 0, "PD0 = 1 disables it");
        convert(&mut c, 0b1101_0000, 12);
        assert_eq!(c.levels() & 1 << PENIRQ, 0);
    }

    #[test]
    fn cs_high_abandons_a_conversion_and_floats_the_outputs() {
        let mut c = Uc6528::new();
        c.pen = Some((0xfff, 0xfff));
        for i in (0..8).rev() {
            let d = ((0b1101_0000u8 >> i & 1) as u8) << DIN;
            c.drive(d);
            c.drive(d | 1 << DCLK);
            c.drive(0);
        }
        assert_ne!(c.levels() & 1 << BUSY, 0);
        c.drive(1 << CS);
        assert_eq!(c.levels() & (1 << BUSY | 1 << DOUT), 0);
        c.drive(0);
        // Zeros clocked with CS low are not a start bit.
        c.drive(1 << DCLK);
        c.drive(0);
        assert_eq!(c.levels() & 1 << BUSY, 0);
    }
}
