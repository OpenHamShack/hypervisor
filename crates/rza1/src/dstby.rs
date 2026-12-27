//! Deep standby's registers (manual chapter 55.2.25-55.2.30, H'FCFF1800):
//! RRAMKP, DSCTR, DSSSR, DSESR, DSFR and XTALCTR.
//!
//! Written from the manual. What matters to a radio is DSFR, the deep
//! standby cancel source flags: they survive the reset that ends deep
//! standby, so after one, software reads which pin woke the chip, and a
//! power-on reset leaves them 0. The IC-705's loader and board code read
//! DSFR bit by bit (P8_7F, its power key) as the reason they are running;
//! with 0, "nothing woke us", it powers straight back down. The SoC cannot
//! know what woke it, so the board says (`set_wake`), as the board knows
//! its key was pressed to switch the radio on.
//!
//! Deep standby itself (DSCTR, the WFI that enters it) is not modelled:
//! the registers are storage.

use hv_core::mmio::{Ctx, Device};

pub const SIZE: u32 = 0x14;

const DSFR: u32 = 0x08;
/// Bit 7 of DSFR is reserved, read as 0.
const DSFR_WRITABLE: u16 = 0xff7f;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Dstby {
    regs: [u8; SIZE as usize],
    dsfr: u16,
}

impl Dstby {
    pub const fn new() -> Dstby {
        Dstby { regs: [0; SIZE as usize], dsfr: 0 }
    }

    /// The cancel source flags as the reset that started the guest left
    /// them (0 after a power-on reset).
    pub fn set_wake(&mut self, flags: u16) {
        self.dsfr = flags & DSFR_WRITABLE;
    }

    pub fn dsfr(&self) -> u16 {
        self.dsfr
    }
}

impl Default for Dstby {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Dstby {
    fn name(&self) -> &'static str {
        "dstby"
    }

    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        let mut v = 0u32;
        for k in 0..size as u32 {
            let o = offset + k;
            let b = match o {
                DSFR => self.dsfr as u8,
                0x09 => (self.dsfr >> 8) as u8,
                _ => *self.regs.get(o as usize).unwrap_or(&0),
            };
            v |= (b as u32) << (8 * k);
        }
        v
    }

    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        for k in 0..size as u32 {
            let (o, b) = (offset + k, (value >> (8 * k)) as u8);
            match o {
                // "Only 0 can be written after reading 1": a write clears
                // the flags it has 0 in and can set none.
                DSFR => self.dsfr &= 0xff00 | b as u16,
                0x09 => self.dsfr &= 0x00ff | (b as u16) << 8,
                _ => {
                    if let Some(r) = self.regs.get_mut(o as usize) {
                        *r = b;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const T: Ctx = Ctx { now_ns: 0 };

    #[test]
    fn the_wake_flags_read_back_and_only_clear() {
        let mut d = Dstby::new();
        assert_eq!(d.read(&T, DSFR, 2), 0, "a power-on reset: nothing woke it");
        // The IC-705's power key (P8_7F) and IOKEEP.
        d.set_wake(0x8400);
        assert_eq!(d.read(&T, DSFR, 2), 0x8400);
        // The board code clears each flag it has read: writing 1s sets nothing.
        d.write(&T, DSFR, 2, 0xffff & !0x0400);
        assert_eq!(d.read(&T, DSFR, 2), 0x8000);
        d.write(&T, DSFR, 2, 0x0000);
        assert_eq!(d.read(&T, DSFR, 2), 0);
        d.write(&T, DSFR, 2, 0xffff);
        assert_eq!(d.read(&T, DSFR, 2), 0, "flags are never set by software");
        // The rest is storage.
        d.write(&T, 0x04, 2, 0x2408);
        assert_eq!(d.read(&T, 0x04, 2), 0x2408);
        assert_eq!(d.read(&T, 0x02, 1), 0);
    }
}
