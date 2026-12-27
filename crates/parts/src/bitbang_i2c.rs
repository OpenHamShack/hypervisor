//! An I2C bus worked by toggling GPIO pins: the target side of a
//! bit-banged master, turned back into the `I2cTarget` calls a bus
//! controller model makes, so the same EEPROM or clock part serves both.
//!
//! Why: the IC-9700 (and IC-705) firmware reads its settings EEPROMs at
//! boot by bit-banging RIIC0's own pins, SCL P1_0 and SDA P1_1, and uses the
//! RIIC block only for writes (icom-emu machines/ic9700/notes/bring-up.md,
//! gate 20). A board that wires the EEPROMs to RIIC0 alone reads them as
//! blank and boots its factory defaults.
//!
//! The board tells `drive` the master's levels whenever a pin changes (SCL
//! as a push-pull output, SDA as an open drain the master releases to read)
//! and puts `sda()`, the wired-AND of master and target, on the SDA pin the
//! CPU reads. The bus rules followed:
//!
//! - START: SDA falls while SCL is high (a repeated START too); STOP: SDA
//!   rises while SCL is high.
//! - The master's bits are sampled on SCL's rising edge. The target changes
//!   SDA only while SCL is low: it drives its ACK from the falling edge
//!   after a byte's eighth bit, and each bit it sends from the falling edge
//!   before that bit's clock.
//! - A read byte is fetched from the target only when its first bit is
//!   due, after the address ACK or the master's ACK, so a NACKed read never
//!   advances an EEPROM's address pointer.
//!
//! No timing is checked: the firmware's delays are its own business, and a
//! glitch-free GPIO model never makes a runt pulse.

use hv_core::i2c::I2cTarget;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum State {
    /// Waiting for a START.
    Idle,
    /// Clocking in the address byte.
    Addr,
    /// Clocking in a byte written to the target.
    Write,
    /// Clocking out a byte read from the target.
    Read,
    /// The ninth clock of an address or written byte: the target's ACK.
    AckOut { ack: bool, read: bool },
    /// The ninth clock of a read byte: the master's ACK.
    AckIn,
    /// The target NACKed, or the master ended a read: ignored to a STOP or
    /// START.
    Done,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct BitBangI2c {
    scl: bool,
    /// The master's SDA (true = released) and the target's.
    sda_m: bool,
    sda_t: bool,
    state: State,
    /// Bits of the current byte so far, and the byte.
    bits: u8,
    byte: u8,
    /// Whether the master's ACK of a read byte was seen (sampled on SCL high).
    master_ack: bool,
    /// Transfers seen, for a board's report.
    pub starts: u32,
    pub bytes: u32,
}

impl Default for BitBangI2c {
    fn default() -> Self {
        Self::new()
    }
}

impl BitBangI2c {
    pub const fn new() -> BitBangI2c {
        BitBangI2c { scl: true, sda_m: true, sda_t: true, state: State::Idle, bits: 0, byte: 0, master_ack: false, starts: 0, bytes: 0 }
    }

    /// The wire: low if either side pulls it low.
    pub fn sda(&self) -> bool {
        self.sda_m && self.sda_t
    }

    /// The master's levels now (true = high or released). Returns the SDA
    /// wire's level, which the board puts on the pin the CPU reads.
    #[inline]
    pub fn drive(&mut self, now_ns: u64, scl: bool, sda: bool, t: &mut dyn I2cTarget) -> bool {
        let (old_scl, old_wire) = (self.scl, self.sda());
        self.sda_m = sda;
        if scl && old_scl {
            // SDA moving under a high clock is a condition, not data.
            let wire = self.sda();
            if old_wire && !wire {
                self.start();
            } else if !old_wire && wire && self.state != State::Idle {
                t.stop(now_ns);
                self.state = State::Idle;
                self.sda_t = true;
            }
        } else if scl && !old_scl {
            self.scl = true;
            self.rising(now_ns, t);
        } else if !scl && old_scl {
            self.scl = false;
            self.falling(now_ns, t);
        }
        self.scl = scl;
        self.sda()
    }

    fn start(&mut self) {
        self.starts += 1;
        self.state = State::Addr;
        self.bits = 0;
        self.byte = 0;
        self.sda_t = true;
    }

    fn rising(&mut self, now_ns: u64, t: &mut dyn I2cTarget) {
        let bit = self.sda();
        match self.state {
            State::Addr | State::Write => {
                self.byte = self.byte << 1 | bit as u8;
                self.bits += 1;
                if self.bits == 8 {
                    self.bytes += 1;
                    let ack = if self.state == State::Addr {
                        t.start(now_ns, self.byte >> 1, self.byte & 1 != 0)
                    } else {
                        t.write_at(now_ns, self.byte)
                    };
                    self.state = State::AckOut { ack, read: self.state == State::Addr && self.byte & 1 != 0 };
                }
            }
            State::Read => {
                self.bits += 1;
            }
            State::AckIn => self.master_ack = !bit,
            _ => {}
        }
    }

    fn falling(&mut self, now_ns: u64, t: &mut dyn I2cTarget) {
        match self.state {
            // The eighth clock has ended: the ACK goes on the wire for the
            // ninth. (Entered on the eighth rising edge, so the first
            // falling edge in this state is the eighth's.)
            State::AckOut { ack, .. } if self.bits == 8 => {
                self.sda_t = !ack;
                self.bits = 9;
            }
            // The ninth clock has ended.
            State::AckOut { ack, read } => {
                self.sda_t = true;
                self.bits = 0;
                self.byte = 0;
                self.state = match (ack, read) {
                    (false, _) => State::Done,
                    (true, true) => {
                        self.load(now_ns, t);
                        State::Read
                    }
                    (true, false) => State::Write,
                };
            }
            State::Read if self.bits == 8 => {
                // The master's ACK clock comes next: let go of the wire.
                self.sda_t = true;
                self.master_ack = false;
                self.state = State::AckIn;
            }
            State::Read => {
                self.sda_t = self.byte & (0x80 >> self.bits) != 0;
            }
            State::AckIn => {
                if self.master_ack {
                    self.load(now_ns, t);
                    self.state = State::Read;
                } else {
                    self.state = State::Done;
                }
            }
            _ => {}
        }
    }

    /// Fetch the next byte and put its first bit on the wire.
    fn load(&mut self, now_ns: u64, t: &mut dyn I2cTarget) {
        self.byte = t.read_at(now_ns, true);
        self.bytes += 1;
        self.bits = 0;
        self.sda_t = self.byte & 0x80 != 0;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::eeprom24::Eeprom24;
    use std::vec::Vec;

    /// A master as the firmware's loop runs it: SCL and SDA as separate
    /// writes, SDA changed only while SCL is low.
    struct Master<'a> {
        bus: BitBangI2c,
        t: &'a mut dyn I2cTarget,
        now: u64,
    }

    impl Master<'_> {
        fn set(&mut self, scl: bool, sda: bool) -> bool {
            self.now += 5_000;
            self.bus.drive(self.now, scl, sda, self.t)
        }
        fn start(&mut self) {
            self.set(true, true);
            self.set(true, false);
            self.set(false, false);
        }
        fn stop(&mut self) {
            self.set(false, false);
            self.set(true, false);
            self.set(true, true);
        }
        /// Clock one bit out (or `true` to release and read); the level
        /// seen with SCL high.
        fn bit(&mut self, b: bool) -> bool {
            self.set(false, b);
            let got = self.set(true, b);
            self.set(false, b);
            got
        }
        fn write(&mut self, byte: u8) -> bool {
            for i in (0..8).rev() {
                self.bit(byte >> i & 1 != 0);
            }
            !self.bit(true)
        }
        fn read(&mut self, ack: bool) -> u8 {
            let mut v = 0;
            for _ in 0..8 {
                v = v << 1 | self.bit(true) as u8;
            }
            self.bit(!ack);
            v
        }
    }

    #[test]
    fn rtc_seconds_write_uses_the_eighth_clock_time() {
        let epoch = 946_684_800; // 2000-01-01, within the chip's calendar range.
        let mut rtc = crate::rx8803::Rx8803::new(0, epoch);
        let byte_time;
        {
            let mut m = Master { bus: BitBangI2c::new(), t: &mut rtc, now: 0 };
            m.start();
            assert!(m.write(0x64));
            assert!(m.write(0x00));
            assert!(m.write(0x20));
            // Four 5-us pin writes remain after the eighth rising edge:
            // its falling edge, then the three ACK clock writes.
            byte_time = m.now - 20_000;
            m.now += 400_000_000;
            m.stop();
        }
        assert_eq!(rtc.unix_time(byte_time + 1_000_000_000 - 1), epoch + 20);
        assert_eq!(rtc.unix_time(byte_time + 1_000_000_000), epoch + 21);
    }

    #[test]
    fn random_read_from_a_24c512_half() {
        let mut e: Eeprom24<65536> = Eeprom24::new(0x53, 256, 0);
        let image: Vec<u8> = (0..65536u32).map(|i| (i * 13 + 5) as u8).collect();
        e.load(&image);
        let mut m = Master { bus: BitBangI2c::new(), t: &mut e, now: 0 };
        m.start();
        assert!(m.write(0x53 << 1), "address ACKed");
        assert!(m.write(0xfd) && m.write(0x80));
        m.start();
        assert!(m.write(0x53 << 1 | 1));
        let got: Vec<u8> = (0..4).map(|i| m.read(i < 3)).collect();
        m.stop();
        assert_eq!(got, image[0xfd80..0xfd84]);
        // A current-address read resumes after the last byte taken: the
        // NACKed one did not advance the pointer past it.
        m.start();
        assert!(m.write(0x53 << 1 | 1));
        assert_eq!(m.read(false), image[0xfd84]);
        m.stop();
        assert_eq!((m.bus.starts, m.bus.state), (3, State::Idle));
    }

    #[test]
    fn an_absent_device_nacks_and_the_bus_is_released() {
        let mut e: Eeprom24<65536> = Eeprom24::new(0x50, 256, 0);
        let mut m = Master { bus: BitBangI2c::new(), t: &mut e, now: 0 };
        m.start();
        assert!(!m.write(0x57 << 1 | 1), "NACK");
        assert!(m.bus.sda(), "nothing holds SDA");
        m.stop();
        m.start();
        assert!(m.write(0x50 << 1), "the next transfer is heard");
        m.stop();
    }

    #[test]
    fn written_bytes_reach_the_part() {
        let mut e: Eeprom24<65536> = Eeprom24::new(0x50, 256, 0xff);
        {
            let mut m = Master { bus: BitBangI2c::new(), t: &mut e, now: 0 };
            m.start();
            for b in [0x50 << 1, 0x12, 0x34, 0xa5, 0x5a] {
                assert!(m.write(b));
            }
            m.stop();
        }
        assert_eq!(&e.contents()[0x1234..0x1236], &[0xa5, 0x5a]);
    }
}
