//! The port-2 shift-register bus: the 74AHC595 latches behind the
//! IC-7300's band switching.
//!
//! Ported from icom-emu machines/ic7300/hw/sr595.c (from a reading
//! of the schematic). MDAT (P2_0) is the serial data, MCK (P2_1) the
//! shift clock, and four strobes latch what has been shifted in: MSTB1
//! (P2_2) into IC1301-IC1303, three SN74AHC595 in series (the RF unit's
//! band-pass filters and the like, 24 bits); PSTB (P2_5) into IC751 (the
//! PA unit's low-pass relays, 8 bits); MSTB2 (P2_3) and DSTB (P2_4) into
//! latches not yet identified (32 bits recorded). DRESH (P2_7), the
//! outputs' enable, is not modelled.
//!
//! The firmware streams this bus by DMA into PSR2, one word per half
//! clock, MSB first, so the bus is the GPIO port's output levels: the
//! glue calls `port2(levels)` with port 2's pin levels whenever they
//! change. Pins are taken in order P2_0 to P2_5, so a write that changes
//! data and clock together has its data set up first, as the part needs.
//!
//! Nothing downstream is modelled. What icom-emu logged, each latch
//! decoded into schematic signal names, is `latched` and `names`, for a
//! log line or for whatever wants to know the band (a 3D radio's relays
//! clicking, one day).

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum Strobe {
    Mstb1,
    Mstb2,
    Dstb,
    Pstb,
}

impl Strobe {
    /// Bits the latch holds.
    pub const fn bits(self) -> u32 {
        match self {
            Strobe::Mstb1 => 24,
            Strobe::Pstb => 8,
            Strobe::Mstb2 | Strobe::Dstb => 32,
        }
    }

    /// The schematic's name for each output bit, where known.
    pub const fn names(self) -> &'static [Option<&'static str>] {
        match self {
            Strobe::Mstb1 => &MSTB1_NAMES,
            Strobe::Pstb => &PSTB_NAMES,
            Strobe::Mstb2 | Strobe::Dstb => &[],
        }
    }
}

pub const MSTB1_NAMES: [Option<&str>; 24] = [
    Some("B0S"), Some("B1S"), Some("B2S"), Some("B3S"), Some("B4S"), Some("B5S"), Some("B6S"), Some("B7S"),
    Some("B8S"), Some("B9S"), Some("B10S"), Some("B11S"), Some("B11TXS"), Some("B12S"), Some("B12TXS"), None,
    Some("NSBS"), Some("AMS"), Some("HPR2S"), Some("HPR1S"), Some("HPOFS"), Some("HATTS"), Some("HATOFS"), None,
];

pub const PSTB_NAMES: [Option<&str>; 8] = [
    Some("LPF0.03-2"), Some("LPF2-4"), Some("LPF4-7.3"), Some("LPF7.3-14.35"),
    Some("LPF14.35-21.45"), Some("LPF21.45-33"), Some("LPF33-76"), None,
];

/// The input pins, as bit numbers of port 2.
pub const MDAT: u32 = 0;
pub const MCK: u32 = 1;
pub const MSTB1: u32 = 2;
pub const MSTB2: u32 = 3;
pub const DSTB: u32 = 4;
pub const PSTB: u32 = 5;
const INPUTS: u32 = 6;

#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Sr595 {
    shift: u32,
    level: u8,
    latch: [u32; 4],
    /// Strobes seen, per latch.
    pub strobes: [u32; 4],
    changed: Option<Strobe>,
}

impl Sr595 {
    pub fn new() -> Sr595 {
        Sr595::default()
    }

    /// One input pin (`MDAT`..`PSTB`) at `high`.
    pub fn set(&mut self, pin: u32, high: bool) {
        if pin >= INPUTS {
            return;
        }
        let bit = 1u8 << pin;
        let rise = high && self.level & bit == 0;
        if high {
            self.level |= bit;
        } else {
            self.level &= !bit;
        }
        if !rise {
            return;
        }
        let strobe = match pin {
            MCK => {
                self.shift = self.shift << 1 | (self.level & 1) as u32;
                return;
            }
            MSTB1 => Strobe::Mstb1,
            MSTB2 => Strobe::Mstb2,
            DSTB => Strobe::Dstb,
            PSTB => Strobe::Pstb,
            _ => return,
        };
        let i = strobe as usize;
        let mask = if strobe.bits() == 32 { u32::MAX } else { (1 << strobe.bits()) - 1 };
        self.latch[i] = self.shift & mask;
        self.strobes[i] += 1;
        self.changed = Some(strobe);
    }

    /// Port 2's output levels (bit n = P2_n).
    pub fn port2(&mut self, levels: u32) {
        for pin in 0..INPUTS {
            self.set(pin, levels >> pin & 1 != 0);
        }
    }

    pub fn latched(&self, s: Strobe) -> u32 {
        self.latch[s as usize]
    }

    /// The latch strobed most recently since the last call.
    pub fn take_strobed(&mut self) -> Option<Strobe> {
        self.changed.take()
    }

    /// The names of `s`'s outputs that are on.
    pub fn names(&self, s: Strobe) -> impl Iterator<Item = &'static str> {
        let v = self.latched(s);
        s.names().iter().enumerate().filter_map(move |(i, n)| if v >> i & 1 != 0 { *n } else { None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The firmware's way: one PSR2 word per half clock, MSB first, then
    /// the strobe.
    fn send(sr: &mut Sr595, value: u32, bits: u32, strobe: u32) {
        for i in (0..bits).rev() {
            let d = value >> i & 1;
            sr.port2(d);
            sr.port2(d | 1 << MCK);
        }
        sr.port2(0);
        sr.port2(1 << strobe);
        sr.port2(0);
    }

    #[test]
    fn mstb1_latches_the_band_pass_selection() {
        let mut sr = Sr595::new();
        // 14 MHz: B7S, with the preamp-off and attenuator-off lines.
        let v = 1 << 7 | 1 << 20 | 1 << 22;
        send(&mut sr, v, 24, MSTB1);
        assert_eq!(sr.take_strobed(), Some(Strobe::Mstb1));
        assert_eq!(sr.take_strobed(), None);
        assert_eq!(sr.latched(Strobe::Mstb1), v);
        assert_eq!(sr.names(Strobe::Mstb1).collect::<Vec<_>>(), ["B7S", "HPOFS", "HATOFS"]);
        assert_eq!(sr.latched(Strobe::Pstb), 0, "the other latches hold");
    }

    #[test]
    fn pstb_takes_the_last_eight_bits_and_data_settles_before_clock() {
        let mut sr = Sr595::new();
        send(&mut sr, 0xff_ff08, 24, PSTB);
        assert_eq!(sr.latched(Strobe::Pstb), 0x08);
        assert_eq!(sr.names(Strobe::Pstb).collect::<Vec<_>>(), ["LPF7.3-14.35"]);
        // Data and clock rising in one write: the data bit is the one shifted.
        sr.port2(0);
        sr.port2(1 << MDAT | 1 << MCK);
        sr.port2(0);
        sr.port2(1 << DSTB);
        assert_eq!(sr.latched(Strobe::Dstb) & 1, 1);
        assert_eq!(sr.strobes, [0, 0, 1, 1]);
    }
}
