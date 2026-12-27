//! What sits on an I2C bus, as a bus controller model sees it.
//!
//! The controller (a SoC's I2C interface) owns the timing, the registers
//! and the interrupts; a target (an EEPROM, an RTC, a charger) only
//! answers bytes, and a part's own behaviour - an EEPROM's addressing and
//! pages, a clock latching its time - stays in the part. That keeps one
//! controller model right for every radio whatever its drivers do, and
//! lets one board put several parts on one bus.
//!
//! Here, and not in a SoC or parts crate, because both sides need it: a
//! SoC crate's controller calls it and the parts crate implements it, and
//! neither may depend on the other.

/// One device (or a whole bus of them) as the controller drives it. Calls
/// come in bus order: `start`, then `write`s or `read`s, then either
/// another `start` (a repeated start, with no `stop` between) or `stop`.
///
/// `start` and `stop` carry the guest time of the bus condition: a clock
/// chip latches its time on a start and an EEPROM's write cycle runs from
/// the stop. Controllers also provide byte times through `write_at` and
/// `read_at`: e.g. an RTC seconds write restarts its divider at that byte,
/// and its hundredths counter keeps running during a calendar read.
pub trait I2cTarget {
    /// A start or repeated start addressed to the 7-bit `addr`, reading if
    /// `read`. Returns whether a device ACKed its address; a target that
    /// is not `addr` returns false and ignores everything up to the next
    /// start.
    fn start(&mut self, now_ns: u64, addr: u8, read: bool) -> bool;
    /// A byte from the controller; returns the target's ACK.
    fn write(&mut self, byte: u8) -> bool;
    /// A byte at its guest bus time. Ordinary register targets need only
    /// `write`; parts with timing within a transfer override this method.
    fn write_at(&mut self, _now_ns: u64, byte: u8) -> bool {
        self.write(byte)
    }
    /// A byte to the controller. `ack` is what the controller answers it
    /// with: false on the last byte of a read.
    fn read(&mut self, ack: bool) -> u8;
    /// Read at its guest bus time; defaults to the untimed register read.
    fn read_at(&mut self, _now_ns: u64, ack: bool) -> u8 {
        self.read(ack)
    }
    /// A stop condition.
    fn stop(&mut self, now_ns: u64);
}

/// Nothing fitted: every address NACKs, as on an unpopulated bus.
pub struct NoTarget;

impl I2cTarget for NoTarget {
    fn start(&mut self, _: u64, _: u8, _: bool) -> bool {
        false
    }
    fn write(&mut self, _: u8) -> bool {
        false
    }
    fn read(&mut self, _: bool) -> u8 {
        0xff
    }
    fn stop(&mut self, _: u64) {}
}

/// Two targets on one bus: whichever ACKs an address gets the transfer.
/// Nest it for more (the IC-705's charger and USB switch share a bus).
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct I2cPair<A, B> {
    pub a: A,
    pub b: B,
    /// 0 none, 1 `a`, 2 `b`: who ACKed the last start.
    sel: u8,
}

impl<A, B> I2cPair<A, B> {
    pub const fn new(a: A, b: B) -> Self {
        I2cPair { a, b, sel: 0 }
    }
}

impl<A: I2cTarget, B: I2cTarget> I2cTarget for I2cPair<A, B> {
    fn start(&mut self, now_ns: u64, addr: u8, read: bool) -> bool {
        // A repeated start may move to the other device: close the one
        // that had the bus so it does not see the next bytes as its own.
        let was = self.sel;
        self.sel = if self.a.start(now_ns, addr, read) {
            1
        } else if self.b.start(now_ns, addr, read) {
            2
        } else {
            0
        };
        match (was, self.sel) {
            (1, s) if s != 1 => self.a.stop(now_ns),
            (2, s) if s != 2 => self.b.stop(now_ns),
            _ => {}
        }
        self.sel != 0
    }
    fn write(&mut self, byte: u8) -> bool {
        match self.sel {
            1 => self.a.write(byte),
            2 => self.b.write(byte),
            _ => false,
        }
    }
    fn read(&mut self, ack: bool) -> u8 {
        match self.sel {
            1 => self.a.read(ack),
            2 => self.b.read(ack),
            _ => 0xff,
        }
    }
    fn write_at(&mut self, now_ns: u64, byte: u8) -> bool {
        match self.sel {
            1 => self.a.write_at(now_ns, byte),
            2 => self.b.write_at(now_ns, byte),
            _ => false,
        }
    }
    fn read_at(&mut self, now_ns: u64, ack: bool) -> u8 {
        match self.sel {
            1 => self.a.read_at(now_ns, ack),
            2 => self.b.read_at(now_ns, ack),
            _ => 0xff,
        }
    }
    fn stop(&mut self, now_ns: u64) {
        match self.sel {
            1 => self.a.stop(now_ns),
            2 => self.b.stop(now_ns),
            _ => {}
        }
        self.sel = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Reg {
        addr: u8,
        val: u8,
        stops: u32,
    }
    impl I2cTarget for Reg {
        fn start(&mut self, _: u64, addr: u8, _: bool) -> bool {
            addr == self.addr
        }
        fn write(&mut self, b: u8) -> bool {
            self.val = b;
            true
        }
        fn read(&mut self, _: bool) -> u8 {
            self.val
        }
        fn stop(&mut self, _: u64) {
            self.stops += 1;
        }
    }

    #[test]
    fn pair_routes_by_address() {
        let mut bus = I2cPair::new(Reg { addr: 0x50, val: 0, stops: 0 }, Reg { addr: 0x32, val: 0, stops: 0 });
        assert!(bus.start(0, 0x32, false));
        assert!(bus.write(7));
        bus.stop(0);
        assert!(!bus.start(0, 0x40, false), "nobody at 0x40");
        assert!(!bus.write(1));
        assert!(bus.start(0, 0x50, true));
        assert_eq!(bus.read(false), 0);
        assert!(bus.start(0, 0x32, true), "repeated start to the other device");
        assert_eq!(bus.a.stops, 1, "the first device was released");
        assert_eq!(bus.read(false), 7);
        bus.stop(0);
        assert_eq!((bus.a.stops, bus.b.stops), (1, 2));
        assert!(!NoTarget.start(0, 0x50, false));
    }
}
