//! The IC-705's touch controller (IC181, a UC6528, TSC2046-compatible),
//! bit-banged by the main CPU on port 3: DCLK P3_4, DIN P3_5, DOUT P3_6,
//! CS P3_10, BUSY P3_11, PENIRQ P3_12.
//!
//! From icom-docs ic705/front-panel.md ("Touch") and common/hardware/
//! display.md, the TSC2046 datasheet's serial interface, and icom-emu
//! machines/ic705/notes/bring-up.md ("Touch"). None of icom-emu's
//! tsc2046.c was read.
//!
//! - The firmware polls PENIRQ (open drain, idle high, low while touched)
//!   and then reads X with control byte D0h (channel 5) and Y with 90h
//!   (channel 1), 12 bits each.
//! - The serial transfer (datasheet, "Digital interface"): with CS low the
//!   controller takes the control byte from DIN on DCLK's rising edges;
//!   BUSY goes high on the falling edge after the eighth and low on the
//!   next, which puts the result's MSB on DOUT; the other eleven bits
//!   follow on the falling edges after that.
//! - 705E140 waits for BUSY high at that clock (0x2008e8cc: write PSR3,
//!   poll PPR3 bit 11 until set). BUSY low throughout, as it reads in the
//!   QEMU reference's boot (no touch there), hung the radio at its first
//!   touch (board run 20261122-225048).
//! - Positions: with no calibration stored the firmware maps raw X from
//!   about 0xE77 at x = 25 to 0x1A0 at x = 454, raw Y from 0xD10 at y = 25
//!   to 0x28D at y = 246 (bring-up.md, from its fallback at 0x2008d084);
//!   this inverts that map, so a touch lands on the pixel asked for.

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Touch {
    at: Option<(u16, u16)>,
    cs: bool,
    clk: bool,
    /// Bits of the control byte taken, and the byte.
    nbits: u8,
    ctl: u8,
    /// The result being shifted out, and bits left.
    out: u16,
    out_left: u8,
    dout: bool,
    /// Between the control byte's end and its first data bit.
    busy: bool,
    /// The falling edge after the control byte has come (BUSY high).
    busy_edge: bool,
    pub conversions: u64,
}

impl Default for Touch {
    fn default() -> Self {
        Self::new()
    }
}

/// Raw reading for pixel coordinate `p` on the line through (p0, r0),
/// (p1, r1), clamped to 12 bits.
fn raw(p: i32, p0: i32, r0: i32, p1: i32, r1: i32) -> u16 {
    (r0 + (p - p0) * (r1 - r0) / (p1 - p0)).clamp(0, 0xfff) as u16
}

impl Touch {
    pub const fn new() -> Touch {
        Touch { at: None, cs: true, clk: false, nbits: 0, ctl: 0, out: 0, out_left: 0, dout: false, busy: false, busy_edge: false, conversions: 0 }
    }

    /// The finger at LCD pixel (x, y), or lifted.
    pub fn set(&mut self, _now_ns: u64, at: Option<(i32, i32)>) {
        self.at = at.map(|(x, y)| (x.clamp(0, 479) as u16, y.clamp(0, 271) as u16));
    }

    pub fn at(&self) -> Option<(u16, u16)> {
        self.at
    }

    /// PENIRQ (P3_12): low while touched.
    pub fn penirq(&self) -> bool {
        self.at.is_none()
    }

    /// DOUT (P3_6).
    pub fn dout(&self) -> bool {
        self.dout
    }

    /// BUSY (P3_11).
    pub fn busy(&self) -> bool {
        self.busy
    }

    fn convert(&self) -> u16 {
        let Some((x, y)) = self.at else { return 0 };
        match (self.ctl >> 4) & 7 {
            5 => raw(x as i32, 25, 0xe77, 454, 0x1a0),
            1 => raw(y as i32, 25, 0xd10, 246, 0x28d),
            _ => 0,
        }
    }

    /// The CPU's levels on CS (P3_10), DCLK (P3_4) and DIN (P3_5).
    pub fn pins(&mut self, cs: bool, clk: bool, din: bool) {
        if cs {
            self.cs = true;
            self.nbits = 0;
            self.out_left = 0;
            self.dout = false;
            self.busy = false;
            self.busy_edge = false;
            self.clk = clk;
            return;
        }
        if self.cs {
            self.cs = false;
            self.nbits = 0;
            self.ctl = 0;
        }
        let (rise, fall) = (clk && !self.clk, !clk && self.clk);
        self.clk = clk;
        if rise && self.nbits < 8 {
            // A control byte starts with its S bit (bit 7) high.
            if self.nbits > 0 || din {
                self.ctl = self.ctl << 1 | din as u8;
                self.nbits += 1;
                if self.nbits == 8 {
                    self.out = self.convert();
                    self.out_left = 12;
                    self.busy_edge = false;
                    self.conversions += 1;
                }
            }
        } else if fall && self.nbits == 8 && !self.busy_edge {
            // The conversion's clock: BUSY high until the next falling edge.
            self.busy_edge = true;
            self.busy = true;
        } else if fall && self.nbits == 8 && self.out_left > 0 {
            self.busy = false;
            self.out_left -= 1;
            self.dout = self.out >> self.out_left & 1 != 0;
            if self.out_left == 0 {
                // Ready for the next control byte (the datasheet's 16-clock
                // cycle overlaps it; 705E140 reads one value per CS).
                self.nbits = 0;
                self.ctl = 0;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A read as the datasheet draws it: control byte on rising edges,
    /// then 12 bits sampled after falling edges.
    fn read(t: &mut Touch, ctl: u8) -> u16 {
        t.pins(false, false, false);
        for k in (0..8).rev() {
            let b = ctl >> k & 1 != 0;
            t.pins(false, false, b);
            t.pins(false, true, b);
        }
        // The conversion's clock, BUSY high for it.
        t.pins(false, false, false);
        assert!(t.busy());
        t.pins(false, true, false);
        let mut v = 0;
        for _ in 0..12 {
            t.pins(false, false, false);
            v = v << 1 | t.dout() as u16;
            t.pins(false, true, false);
        }
        assert!(!t.busy());
        for _ in 0..3 {
            t.pins(false, false, false);
            t.pins(false, true, false);
        }
        t.pins(true, false, false);
        v
    }

    #[test]
    fn a_touch_reads_back_through_the_firmwares_fallback_map() {
        let mut t = Touch::new();
        assert!(t.penirq(), "idle high");
        t.set(0, Some((25, 25)));
        assert!(!t.penirq());
        assert_eq!(read(&mut t, 0xd0), 0xe77);
        assert_eq!(read(&mut t, 0x90), 0xd10);
        t.set(0, Some((454, 246)));
        assert_eq!(read(&mut t, 0xd0), 0x1a0);
        assert_eq!(read(&mut t, 0x90), 0x28d);
        t.set(0, None);
        assert!(t.penirq());
    }
}
