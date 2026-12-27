//! A model of the register blocks for the host tests: a hub and a core at
//! the offsets `regs.rs` assumes, with a CLE that completes a render
//! thread the moment its end address is written (or never, when told
//! not to), and a read of any other page answering with a fault, as an
//! unpowered or empty page would. Not a model of what a list draws: that
//! is for the day the lists are more than a clear.

use crate::driver::{Clock, Mmio};
use crate::regs::{core, hub, PAGE};
use ::core::cell::{Cell, RefCell};

pub struct Fake {
    hub_base: usize,
    core_base: usize,
    regs: RefCell<alloc::collections::BTreeMap<usize, u32>>,
    writes: RefCell<alloc::vec::Vec<(usize, u32)>>,
    /// Whether writing CT1EA completes the thread and counts the frame.
    pub cle_works: bool,
}

impl Fake {
    /// A Pi 4-shaped part as the Pi 400 showed it: the hub at `base` with
    /// two words before its "VHUB" identity, the core one block of four
    /// pages above it, 2 slices x 4 QPUs, VPM 16 KB, hub revision 3.
    pub fn pi4(base: usize) -> Fake {
        let f = Fake { hub_base: base, core_base: base + 4 * PAGE, regs: RefCell::new(Default::default()), writes: RefCell::new(alloc::vec::Vec::new()), cle_works: true };
        {
            let mut r = f.regs.borrow_mut();
            r.insert(f.hub_base, 0x0000_000F);
            r.insert(f.hub_base + 4, 0x0000_0045);
            r.insert(f.hub_base + hub::IDENT0, crate::ident::HUB_MAGIC);
            r.insert(f.hub_base + hub::IDENT1, 0x000E_1124);
            r.insert(f.hub_base + hub::IDENT2, 0x0000_0002);
            r.insert(f.hub_base + hub::IDENT3, 0x0001_0300);
            r.insert(f.core_base + core::IDENT0, 0x0444_3356);
            r.insert(f.core_base + core::IDENT1, 2 | (2 << 4) | (4 << 8) | (2 << 28));
            r.insert(f.core_base + core::IDENT2, 0x0000_0101);
            r.insert(f.core_base + core::RFC, 0x0000_0007);
            r.insert(f.core_base + core::BFC, 0x0000_0007);
        }
        f
    }

    /// Nothing answers anywhere.
    #[allow(dead_code)]
    pub fn unpowered() -> Fake {
        Fake { hub_base: usize::MAX, core_base: usize::MAX, regs: RefCell::new(Default::default()), writes: RefCell::new(alloc::vec::Vec::new()), cle_works: true }
    }

    pub fn writes(&self) -> alloc::vec::Vec<(usize, u32)> {
        self.writes.borrow().clone()
    }

    fn in_block(&self, addr: usize) -> bool {
        (self.hub_base..self.hub_base + 4 * PAGE).contains(&addr) || (self.core_base..self.core_base + 4 * PAGE).contains(&addr)
    }
}

impl Mmio for Fake {
    fn read(&self, addr: usize) -> u32 {
        self.probe(addr).expect("read of an address that faults")
    }
    fn write(&self, addr: usize, value: u32) {
        assert!(self.in_block(addr), "write outside the blocks: {addr:#x}");
        self.writes.borrow_mut().push((addr, value));
        let mut r = self.regs.borrow_mut();
        let off = addr.wrapping_sub(self.core_base);
        match off {
            core::CT1CS if value & core::CS_RESET != 0 => {
                r.insert(addr, 0);
            }
            core::CT1EA | core::CT1QEA => {
                r.insert(addr, value);
                if self.cle_works {
                    r.insert(self.core_base + core::CT1CA, value);
                    let rfc = r.get(&(self.core_base + core::RFC)).copied().unwrap_or(0);
                    r.insert(self.core_base + core::RFC, (rfc + 1) & 0xFF);
                    let st = r.get(&(self.core_base + core::INT_STS)).copied().unwrap_or(0);
                    r.insert(self.core_base + core::INT_STS, st | core::INT_FRDONE);
                } else {
                    r.insert(self.core_base + core::CT1CS, core::CS_RUNNING);
                }
            }
            core::CT0QEA => {
                r.insert(addr, value);
                if self.cle_works {
                    r.insert(self.core_base + core::CT0CA, value);
                    let bfc = r.get(&(self.core_base + core::BFC)).copied().unwrap_or(0);
                    r.insert(self.core_base + core::BFC, (bfc + 1) & 0xFF);
                    let st = r.get(&(self.core_base + core::INT_STS)).copied().unwrap_or(0);
                    r.insert(self.core_base + core::INT_STS, st | core::INT_FLDONE);
                } else {
                    r.insert(self.core_base + core::CT0CS, core::CS_RUNNING);
                }
            }
            _ if addr == self.hub_base + hub::MMU_CTL => {
                // A TLB clear finishes at once: the bit reads back clear.
                r.insert(addr, value & !hub::MMU_CTL_TLB_CLEAR);
            }
            _ if addr == self.hub_base + hub::MMUC_CONTROL => {
                r.insert(addr, value & !hub::MMUC_FLUSH);
            }
            _ => {
                r.insert(addr, value);
            }
        }
    }
    fn probe(&self, addr: usize) -> Option<u32> {
        if !self.in_block(addr) {
            return None;
        }
        Some(self.regs.borrow().get(&addr).copied().unwrap_or(0))
    }
}

/// A clock that advances a microsecond per reading.
#[derive(Default)]
pub struct Ticks(Cell<u64>);

impl Clock for Ticks {
    fn micros(&self) -> u64 {
        let t = self.0.get();
        self.0.set(t + 1);
        t
    }
}
