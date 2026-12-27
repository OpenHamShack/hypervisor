//! ADC, the 10-bit A/D converter: per-channel readings the board sets,
//! and conversions that finish the moment they start.
//!
//! Ported from icom-emu hw/rza1/adc.c. A `-d unimp` survey of a long
//! IC-7300 boot found this the only region still read continuously in
//! steady state (about 430 reads a second): the driver (FUN_200b0678)
//! writes ADCSR = 0x20bf once - continuous scan, never checking
//! completion - and a periodic tick (FUN_200b5124) rereads DRA/B/C/E/G/H
//! and shifts each right by 6, the part's left-justified 10-bit result.
//! Read as zero, every control those feed sat at one end for ever.
//!
//! The IC-705 instead starts single conversions and spins until ADF = 1
//! and ADST = 0; before conversions completed at once, it hung there. So
//! ADST sets ADF immediately and, except in the continuous-scan modes
//! (MDS = 11x, the 7300's), clears itself. ADF is clear-only.
//!
//! Each channel reads mid-scale (0x200) until the board says otherwise
//! with `set_channel`: which control is on which channel is a radio fact.
//! The comparator registers are storage.

use hv_core::mmio::{Ctx, Device};

pub const SIZE: u32 = 0x100;

const DRH: usize = 0x0e;
const ADCSR: usize = 0x60;
const ADCSR_ADF: u16 = 0x8000;
const ADCSR_ADST: u16 = 0x2000;
/// MDS bits 2:1 = 11: the continuous scan modes.
const ADCSR_MDS_CONT: u16 = 0x0030;

pub const MID_SCALE: u16 = 0x200;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Adc {
    regs: [u8; SIZE as usize],
    chan: [u16; 8],
}

impl Adc {
    pub const fn new() -> Adc {
        Adc { regs: [0; SIZE as usize], chan: [MID_SCALE; 8] }
    }

    /// Entering module standby initialises every register (manual Table
    /// 58.3, "A/D converter ... Module Standby: Initialized"); the analog
    /// inputs are the board's, not registers, and stay.
    pub fn standby_reset(&mut self) {
        self.regs = [0; SIZE as usize];
    }

    /// Channel `n`'s (AN0-7, DRA-DRH) input as a 10-bit reading.
    pub fn set_channel(&mut self, n: usize, reading: u16) {
        if let Some(c) = self.chan.get_mut(n) {
            *c = reading.min(0x3ff);
        }
    }

    fn csr(&self) -> u16 {
        u16::from_le_bytes([self.regs[ADCSR], self.regs[ADCSR + 1]])
    }
}

impl Default for Adc {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Adc {
    fn name(&self) -> &'static str {
        "adc"
    }

    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        let off = offset as usize;
        if off <= DRH && off.is_multiple_of(2) {
            return (self.chan[off / 2] << 6) as u32;
        }
        (0..size as usize).filter(|i| off + i < SIZE as usize).fold(0, |v, i| v | (self.regs[off + i] as u32) << (8 * i))
    }

    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        let off = offset as usize;
        let before = self.csr();
        for i in 0..size as usize {
            if off + i < SIZE as usize {
                self.regs[off + i] = (value >> (8 * i)) as u8;
            }
        }
        if off <= ADCSR + 1 && off + size as usize > ADCSR {
            let mut csr = self.csr();
            // ADF: cleared by writing 0 after reading 1, never set by software.
            csr = (csr & !ADCSR_ADF) | (before & csr & ADCSR_ADF);
            if csr & ADCSR_ADST != 0 {
                csr |= ADCSR_ADF;
                if csr & ADCSR_MDS_CONT != ADCSR_MDS_CONT {
                    csr &= !ADCSR_ADST;
                }
            }
            self.regs[ADCSR..ADCSR + 2].copy_from_slice(&csr.to_le_bytes());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const T: Ctx = Ctx { now_ns: 0 };

    #[test]
    fn continuous_scan_as_the_7300_reads_it() {
        let mut a = Adc::new();
        a.write(&T, ADCSR as u32, 2, 0x20bf);
        a.set_channel(4, 0x3ff);
        a.set_channel(7, 0x1234);
        // The tick: DRA..DRH >> 6.
        assert_eq!(a.read(&T, 0x00, 2) >> 6, 0x200, "mid-scale by default");
        assert_eq!(a.read(&T, 0x08, 2) >> 6, 0x3ff);
        assert_eq!(a.read(&T, 0x0e, 2) >> 6, 0x3ff, "clamped to 10 bits");
        assert_eq!(a.read(&T, ADCSR as u32, 2) as u16 & ADCSR_ADST, ADCSR_ADST, "continuous: ADST stays");
    }

    #[test]
    fn single_conversion_completes_at_once() {
        // The IC-705's: ADST in single mode, spin for ADF = 1 and ADST = 0,
        // clear ADF.
        let mut a = Adc::new();
        a.write(&T, ADCSR as u32, 2, 0x2000);
        assert_eq!(a.read(&T, ADCSR as u32, 2) as u16 & (ADCSR_ADF | ADCSR_ADST), ADCSR_ADF);
        a.write(&T, ADCSR as u32, 2, 0x0000);
        assert_eq!(a.read(&T, ADCSR as u32, 2), 0);
        a.write(&T, ADCSR as u32, 2, 0x8000);
        assert_eq!(a.read(&T, ADCSR as u32, 2), 0, "ADF cannot be set by software");
    }
}
