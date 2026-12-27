//! The PHY side of an MDIO bus (IEEE 802.3 clause 22, "SMI" in the PHY
//! makers' data sheets): management frames turned back from wire levels
//! into register reads and writes, so a PHY model only answers registers.
//! The counterpart of `bitbang_i2c` for Ethernet PHYs.
//!
//! A frame, MSB first, each bit sampled by the PHY on MDC's rising edge:
//!
//! ```text
//!   PRE   ST  OP  PHYAD  REGAD  TA  DATA
//!   32x1  01  10  aaaaa  rrrrr  Z0  d[15:0] (read: the PHY drives TA's 0 and the data)
//!   32x1  01  01  aaaaa  rrrrr  10  d[15:0] (write: the station drives it all)
//! ```
//!
//! Timing rules followed (802.3 22.3.4, and the LAN8710A data sheet's SMI
//! timing: MDIO from the PHY valid at most 300 ns after MDC rises):
//!
//! - The PHY changes its output in response to a rising edge, so the bit it
//!   drives after edge n is sampled by the station at edge n + 1, and a
//!   station that reads straight after raising MDC already sees it. On a
//!   read, edge 47 (the first TA bit, released by both) starts the PHY
//!   driving TA's 0; edges 48-63 put out d15-d0; edge 64 releases the line.
//!   The IC-9700's driver (Renesas' sample PHY code: one released clock,
//!   then sixteen clocks each read while MDC is high) reads d15-d0 that way.
//! - A frame needs at least 32 ones of preamble: the LAN8710A does not
//!   claim preamble suppression (BMSR bit 6 is reserved).
//! - A frame for another address, or with a clause 45 start (00) or an
//!   unknown op, is ignored to the next preamble. The line is then whatever
//!   the station leaves it: the bus's pull-up when released.
//!
//! Nothing is timed: MDC has no maximum period, and a bit-banging station
//! is always far slower than the PHY's minimum.

use hv_core::mdio::MdioTarget;

/// A PHY's management registers, as frames reach them.
pub trait Clause22 {
    /// The address the PHY answers now (it may change with a register write).
    fn address(&self) -> u8;
    fn read(&mut self, now_ns: u64, reg: u8) -> u16;
    fn write(&mut self, now_ns: u64, reg: u8, value: u16);
    /// False while the PHY cannot answer at all (held in hardware reset).
    fn responds(&self) -> bool {
        true
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum State {
    /// Counting preamble ones.
    Preamble,
    /// After the start's 0: its 1.
    Start,
    /// OP, PHYAD and REGAD: 12 bits.
    Header,
    /// A read addressed here: the first TA bit (released by everyone).
    ReadTa,
    /// Driving the data, `bits` sent so far.
    Read,
    /// A write addressed here: its TA, from the station.
    WriteTa,
    /// The data, `bits` received so far.
    Write,
}

/// The frame decoder: what one PHY (or each PHY on a bus) keeps.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Smi {
    mdc: bool,
    state: State,
    ones: u8,
    bits: u8,
    shift: u32,
    reg: u8,
    data: u16,
    /// What the PHY drives onto MDIO; None while it has the line released.
    out: Option<bool>,
    /// Frames answered, for a board's report.
    pub reads: u32,
    pub writes: u32,
}

impl Default for Smi {
    fn default() -> Self {
        Self::new()
    }
}

impl Smi {
    pub const fn new() -> Smi {
        Smi { mdc: false, state: State::Preamble, ones: 0, bits: 0, shift: 0, reg: 0, data: 0, out: None, reads: 0, writes: 0 }
    }

    /// `MdioTarget::drive` for the PHY whose registers are `phy`.
    pub fn drive(&mut self, now_ns: u64, mdc: bool, mdio: Option<bool>, phy: &mut dyn Clause22) -> bool {
        if !phy.responds() {
            self.abandon();
        } else if mdc && !self.mdc {
            let level = self.out.or(mdio).unwrap_or(true);
            self.rising(now_ns, level, phy);
        }
        self.mdc = mdc;
        self.out.or(mdio).unwrap_or(true)
    }

    /// Back to waiting for a preamble, the line released.
    fn abandon(&mut self) {
        self.state = State::Preamble;
        self.ones = 0;
        self.out = None;
    }

    fn rising(&mut self, now_ns: u64, bit: bool, phy: &mut dyn Clause22) {
        match self.state {
            State::Preamble => {
                if bit {
                    self.ones = self.ones.saturating_add(1);
                } else if self.ones >= 32 {
                    self.state = State::Start;
                } else {
                    self.ones = 0;
                }
            }
            State::Start => {
                if bit {
                    self.state = State::Header;
                    self.bits = 0;
                    self.shift = 0;
                } else {
                    // 00: a clause 45 frame, not ours.
                    self.abandon();
                }
            }
            State::Header => {
                self.shift = self.shift << 1 | bit as u32;
                self.bits += 1;
                if self.bits == 12 {
                    let op = self.shift >> 10;
                    let addr = (self.shift >> 5 & 31) as u8;
                    self.reg = (self.shift & 31) as u8;
                    self.bits = 0;
                    self.state = match op {
                        0b10 if addr == phy.address() => State::ReadTa,
                        0b01 if addr == phy.address() => State::WriteTa,
                        _ => {
                            self.ones = 0;
                            State::Preamble
                        }
                    };
                }
            }
            State::ReadTa => {
                // The register is read as the PHY takes the line: its value
                // is the one the whole data phase shifts out.
                self.data = phy.read(now_ns, self.reg);
                self.reads += 1;
                self.out = Some(false);
                self.state = State::Read;
            }
            State::Read => {
                if self.bits < 16 {
                    self.out = Some(self.data >> (15 - self.bits) & 1 != 0);
                    self.bits += 1;
                } else {
                    self.abandon();
                }
            }
            State::WriteTa => {
                self.bits += 1;
                if self.bits == 2 {
                    self.state = State::Write;
                    self.bits = 0;
                    self.shift = 0;
                }
            }
            State::Write => {
                self.shift = self.shift << 1 | bit as u32;
                self.bits += 1;
                if self.bits == 16 {
                    phy.write(now_ns, self.reg, self.shift as u16);
                    self.writes += 1;
                    self.abandon();
                }
            }
        }
    }
}

/// A PHY: its frame decoder and its registers, ready to lend to a MAC.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Phy<R: Clause22> {
    pub smi: Smi,
    pub regs: R,
}

impl<R: Clause22> Phy<R> {
    pub const fn new(regs: R) -> Self {
        Phy { smi: Smi::new(), regs }
    }
}

impl<R: Clause22> MdioTarget for Phy<R> {
    fn drive(&mut self, now_ns: u64, mdc: bool, mdio: Option<bool>) -> bool {
        self.smi.drive(now_ns, mdc, mdio, &mut self.regs)
    }
}

/// A station that bit-bangs frames, for tests of PHYs and of MACs' pins:
/// each bit set up with MDC low, then MDC raised; a read bit read while
/// MDC is high, as the IC-9700's driver does.
#[cfg(test)]
pub mod station {
    use hv_core::mdio::MdioTarget;

    fn bit(t: &mut dyn MdioTarget, b: Option<bool>) -> bool {
        t.drive(0, false, b);
        let level = t.drive(0, true, b);
        t.drive(0, false, b);
        level
    }

    fn header(t: &mut dyn MdioTarget, op: u32, addr: u8, reg: u8) {
        for _ in 0..32 {
            bit(t, Some(true));
        }
        let h = 0b01 << 12 | op << 10 | (addr as u32 & 31) << 5 | reg as u32 & 31;
        for i in (0..14).rev() {
            bit(t, Some(h >> i & 1 != 0));
        }
    }

    pub fn read(t: &mut dyn MdioTarget, addr: u8, reg: u8) -> u16 {
        header(t, 0b10, addr, reg);
        bit(t, None);
        let mut v = 0u16;
        for _ in 0..16 {
            v = v << 1 | bit(t, None) as u16;
        }
        bit(t, None);
        v
    }

    pub fn write(t: &mut dyn MdioTarget, addr: u8, reg: u8, value: u16) {
        header(t, 0b01, addr, reg);
        bit(t, Some(true));
        bit(t, Some(false));
        for i in (0..16).rev() {
            bit(t, Some(value >> i & 1 != 0));
        }
        bit(t, None);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    /// Registers that record what reached them; reg n reads 0x1000 + n.
    #[derive(Default)]
    struct Log {
        addr: u8,
        writes: Vec<(u8, u16)>,
        reads: Vec<u8>,
        held: bool,
    }
    impl Clause22 for Log {
        fn address(&self) -> u8 {
            self.addr
        }
        fn read(&mut self, _: u64, reg: u8) -> u16 {
            self.reads.push(reg);
            0x1000 + reg as u16
        }
        fn write(&mut self, _: u64, reg: u8, value: u16) {
            self.writes.push((reg, value));
        }
        fn responds(&self) -> bool {
            !self.held
        }
    }

    #[test]
    fn reads_and_writes_reach_the_addressed_registers() {
        let mut p = Phy::new(Log { addr: 3, ..Log::default() });
        assert_eq!(station::read(&mut p, 3, 1), 0x1001);
        assert_eq!(station::read(&mut p, 3, 31), 0x101f);
        station::write(&mut p, 3, 18, 0x00e0);
        station::write(&mut p, 3, 0, 0x8000);
        assert_eq!(p.regs.reads, [1, 31]);
        assert_eq!(p.regs.writes, [(18, 0x00e0), (0, 0x8000)]);
        assert_eq!((p.smi.reads, p.smi.writes), (2, 2));
    }

    #[test]
    fn another_address_leaves_the_line_to_the_pull_up() {
        let mut p = Phy::new(Log { addr: 0, ..Log::default() });
        assert_eq!(station::read(&mut p, 1, 1), 0xffff);
        station::write(&mut p, 1, 0, 0x1234);
        assert!(p.regs.reads.is_empty() && p.regs.writes.is_empty());
        // And the next frame for it is still understood.
        assert_eq!(station::read(&mut p, 0, 2), 0x1002);
    }

    #[test]
    fn a_short_preamble_is_not_a_frame() {
        let mut p = Phy::new(Log::default());
        let bit = |p: &mut Phy<Log>, b: Option<bool>| {
            p.drive(0, false, b);
            p.drive(0, true, b)
        };
        for _ in 0..31 {
            bit(&mut p, Some(true));
        }
        // ST, OP = read, address 0, register 1: too early by one.
        for b in [0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1] {
            bit(&mut p, Some(b != 0));
        }
        for _ in 0..18 {
            assert!(bit(&mut p, None), "nobody drives the line");
        }
        assert!(p.regs.reads.is_empty());
    }

    #[test]
    fn the_data_appears_as_mdc_rises() {
        // The level read with MDC high after edge 48 is d15, not TA's 0:
        // the PHY answers the edge, and the station reads after it.
        let mut p = Phy::new(Log::default());
        for _ in 0..32 {
            p.drive(0, false, Some(true));
            p.drive(0, true, Some(true));
        }
        for b in [0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] {
            p.drive(0, false, Some(b != 0));
            p.drive(0, true, Some(b != 0));
        }
        // Edge 47: released by both, so the pull-up; the PHY then drives 0.
        p.drive(0, false, None);
        assert!(!p.drive(0, true, None), "TA's second bit, driven low");
        // Register 0 reads 0x1000: d15..d13 = 0, 0, 0, d12 = 1.
        let levels: Vec<bool> = (0..4).map(|_| {
            p.drive(0, false, None);
            p.drive(0, true, None)
        }).collect();
        assert_eq!(levels, [false, false, false, true]);
    }

    #[test]
    fn a_phy_held_in_reset_answers_nothing() {
        let mut p = Phy::new(Log { held: true, ..Log::default() });
        assert_eq!(station::read(&mut p, 0, 1), 0xffff);
        p.regs.held = false;
        assert_eq!(station::read(&mut p, 0, 1), 0x1001);
    }
}
