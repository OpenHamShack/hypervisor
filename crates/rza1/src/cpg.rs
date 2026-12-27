//! The clock pulse generator and its neighbours (FRQCR, FRQCR2, the STBCR
//! standby bits), as a register file.
//!
//! icom-emu keeps the same range as plain RAM (rza1_soc.c, "cpg-main",
//! 0xFCFE0000-0xFCFE04FF), which is why its QEMU trace of base.dat shows no
//! CPG traffic at all, though base.dat writes FRQCR, FRQCR2 and 0x408 and
//! reads each back. The watchdog (0xFCFE0000) and the standby handshake
//! (STBREQ/STBACK, 0xFCFE0030) overlay this range in QEMU as real devices;
//! they move here when the main image needs them.

use hv_core::mmio::{Ctx, Device, RegFile};

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Cpg {
    regs: RegFile<0x500>,
}

/// STBCR1 (0xFCFE0020) and its STBY bit: with it set, the CPU's next WFI
/// enters software standby (manual chapter 55), until an interrupt.
pub const STBCR1: u32 = 0x20;
pub const STBCR1_STBY: u8 = 0x80;

impl Cpg {
    /// The manual's non-zero initial values in the range (table 55.2):
    /// SYSCR1/SYSCR2 H'FF (on-chip RAM pages enabled for access and write)
    /// and SWRSTCR3 H'80. They read 0 here until the IC-9700's census at
    /// the SD hook's hand-over (15 Dec 2026) read the manual's values,
    /// which stock never writes.
    pub fn new() -> Cpg {
        let mut regs = RegFile::new();
        regs.set(0x400, 1, 0xff);
        regs.set(0x404, 1, 0xff);
        regs.set(0x468, 1, 0x80);
        Cpg { regs }
    }

    /// The firmware has asked for software standby: a WFI now is the
    /// radio switched off (an IC-9700's POWER off, 0x20068c0c), not idle.
    pub fn software_standby(&self) -> bool {
        self.regs.get(STBCR1, 1) as u8 & STBCR1_STBY != 0
    }
}

impl Default for Cpg {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Cpg {
    fn name(&self) -> &'static str {
        "cpg"
    }

    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        self.regs.get(offset, size)
    }

    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        self.regs.set(offset, size, value)
    }
}
