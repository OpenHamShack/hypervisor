//! Detached DWC2 peripheral register skeleton for Pi 4's USB-C connector.
//!
//! Original code, using public register descriptions (ST RM0090 OTG_HS)
//! and this repository's existing DWC2 global registers. No driver source.
//! No method clears soft-disconnect; packet/FIFO/DMA service is future work.

use crate::device::{Controller, Speed};

pub const PI4_BASE: usize = 0xfe98_0000;
const GUSBCFG: usize = 0x00c;
const GINTSTS: usize = 0x014;
const DCFG: usize = 0x800;
const DCTL: usize = 0x804;
const DAINTMSK: usize = 0x81c;
const FORCE_HOST: u32 = 1 << 29;
const FORCE_DEVICE: u32 = 1 << 30;
const CURRENT_HOST: u32 = 1;
const SOFT_DISCONNECT: u32 = 1 << 1;
const ADDRESS: u32 = 0x7f << 4;

/// Offsets from the DWC2 base, not physical addresses. The board owns
/// clocks/reset/PHY setup, MMIO mapping and exclusive controller ownership.
pub trait Registers {
    fn read(&mut self, offset: usize) -> u32;
    fn write(&mut self, offset: usize, value: u32);
    fn delay_us(&mut self, us: u32);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    NotDwc2,
    DeviceModeTimeout,
}

pub struct Dwc2Device<R> {
    registers: R,
    prepared: bool,
}

impl<R: Registers> Dwc2Device<R> {
    pub const fn new(registers: R) -> Self {
        Self {
            registers,
            prepared: false,
        }
    }

    /// A bounded role-selection skeleton, after a BOARD-OWNED core reset.
    /// Caller must exclude the host driver, arrange GPIO/PoE power and
    /// prevent host attachment during the role switch (VBUS absent or PHY
    /// held disconnected). This is not a live host-to-device handover.
    /// Success means detached device mode, not readiness to enumerate.
    pub fn prepare_detached(&mut self) -> Result<(), Error> {
        self.prepared = false;
        if self.registers.read(0x040) >> 16 != 0x4f54 {
            return Err(Error::NotDwc2);
        }
        let cfg = self.registers.read(GUSBCFG);
        self.registers
            .write(GUSBCFG, (cfg & !FORCE_HOST) | FORCE_DEVICE);
        // Device registers are banked: wait for role change before access.
        self.registers.delay_us(50_000);
        for _ in 0..10 {
            if self.registers.read(GINTSTS) & CURRENT_HOST == 0 {
                self.detach();
                self.prepared = true;
                self.set_address(0);
                return Ok(());
            }
            self.registers.delay_us(1_000);
        }
        Err(Error::DeviceModeTimeout)
    }

    fn detach(&mut self) {
        // Do not echo DCTL's write-one command bits (7..10).
        let ctl = self.registers.read(DCTL) & !(0xf << 7);
        self.registers.write(DCTL, ctl | SOFT_DISCONNECT);
        self.registers.write(DAINTMSK, 0);
    }

    pub fn prepared(&self) -> bool {
        self.prepared
    }

    pub fn into_registers(self) -> R {
        self.registers
    }
}

impl<R: Registers> Controller for Dwc2Device<R> {
    fn set_address(&mut self, address: u8) {
        assert!(self.prepared, "prepare DWC2 before using EP0");
        let cfg = self.registers.read(DCFG);
        self.registers
            .write(DCFG, (cfg & !ADDRESS) | (u32::from(address & 0x7f) << 4));
    }

    fn configuration_supported(&self, _speed: Speed) -> bool {
        // Endpoint allocation/transfer service has not been implemented.
        false
    }

    fn set_configured(&mut self, configured: bool, _speed: Speed) {
        assert!(self.prepared, "prepare DWC2 before using EP0");
        assert!(!configured, "DWC2 packet engine is not implemented");
        self.detach();
    }
}
