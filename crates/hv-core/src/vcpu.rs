//! The guest's registers as the EL2 trap entry leaves them.
//!
//! An AArch32 EL1 guest's whole register file - every mode's banked R8-R14
//! included - lives in X0-X30 while it runs (Arm ARM D1.20.1, "Mapping of
//! the general-purpose registers between the Execution states"), and the
//! syndrome's register fields already give that AArch64 view. So saving
//! X0-X30, ELR_EL2 and SPSR_EL2 is the guest's complete integer state, and
//! a trapped access's Rt indexes `x` directly with no mode lookup.
//!
//! The layout is shared with the assembly in the binary's vector code:
//! change one, change both.

use crate::cond;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Frame {
    pub x: [u64; 31],
    // The vector reserves this word but never writes it. It is not guest
    // state and may contain an old EL2 stack value.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    _pad: u64,
    pub elr: u64,
    pub spsr: u64,
}

pub const FRAME_SIZE: usize = core::mem::size_of::<Frame>();
const _: () = assert!(FRAME_SIZE == 34 * 8);

/// AArch32 modes, SPSR.M[4:0].
pub mod mode {
    pub const USR: u64 = 0x10;
    pub const FIQ: u64 = 0x11;
    pub const IRQ: u64 = 0x12;
    pub const SVC: u64 = 0x13;
    pub const ABT: u64 = 0x17;
    pub const UND: u64 = 0x1b;
    pub const SYS: u64 = 0x1f;
}

/// SPSR.T: the guest was in Thumb state.
pub const SPSR_T: u64 = 1 << 5;

impl Frame {
    /// A guest about to start at `pc` in AArch32 `mode`, interrupts masked,
    /// ARM state, every register zero - what a Cortex-A9 leaves after reset.
    pub fn reset(pc: u32, mode: u64) -> Frame {
        Frame { elr: pc as u64, spsr: mode | (1 << 8) | (1 << 7) | (1 << 6), ..Default::default() }
    }

    pub fn pc(&self) -> u32 {
        self.elr as u32
    }

    /// Register `rt` of a trap syndrome (the AArch64 view); 31 reads as 0.
    pub fn reg(&self, rt: u8) -> u32 {
        if rt < 31 { self.x[rt as usize] as u32 } else { 0 }
    }

    /// Writes register `rt`. An AArch32 register is 32 bits: the top half of
    /// X is zeroed, as the hardware does when it writes one.
    pub fn set_reg(&mut self, rt: u8, value: u32) {
        if rt < 31 {
            self.x[rt as usize] = value as u64;
        }
    }

    /// Step past the trapped instruction: 4 bytes, or 2 for a 16-bit Thumb
    /// one, and the IT state moves on.
    #[inline]
    pub fn skip(&mut self, il32: bool) {
        let step = if il32 { 4 } else { 2 };
        self.elr = (self.elr as u32).wrapping_add(step) as u64;
        if self.spsr & SPSR_T != 0 {
            self.spsr = cond::it_advance(self.spsr);
        }
    }
}

/// Where AArch32 register `r` (0-14) of `mode` lives among X0-X30 (Arm
/// ARM D1.20.1). R0-R7 are shared; FIQ banks R8-R14; the other privileged
/// modes bank SP and LR; System mode uses User's.
pub fn x_index(mode: u64, r: u8) -> usize {
    let r = r as usize;
    match (mode & 0x1f, r) {
        (_, 0..=7) => r,
        (mode::FIQ, 8..=12) => r + 16,
        (_, 8..=12) => r,
        (mode::FIQ, 13) => 29,
        (mode::FIQ, _) => 30,
        (mode::IRQ, 13) => 17,
        (mode::IRQ, _) => 16,
        (mode::SVC, 13) => 19,
        (mode::SVC, _) => 18,
        (mode::ABT, 13) => 21,
        (mode::ABT, _) => 20,
        (mode::UND, 13) => 23,
        (mode::UND, _) => 22,
        (_, 13) => 13,
        _ => 14,
    }
}

/// The trapped instruction's view of the registers, for `insn::execute`:
/// the mode is the one the guest was in (SPSR_EL2.M), and its PC is ELR.
impl crate::insn::Regs for Frame {
    fn get(&self, r: u8) -> u32 {
        if r == 15 {
            self.pc().wrapping_add(if self.spsr & SPSR_T != 0 { 4 } else { 8 })
        } else {
            self.x[x_index(self.spsr, r)] as u32
        }
    }
    fn set(&mut self, r: u8, v: u32) {
        if r < 15 {
            self.x[x_index(self.spsr, r)] = v as u64;
        }
    }
    fn carry(&self) -> bool {
        self.spsr & (1 << 29) != 0
    }
    fn thumb(&self) -> bool {
        self.spsr & SPSR_T != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::insn::Regs;

    #[cfg(feature = "snapshot")]
    #[test]
    fn snapshots_exclude_the_reserved_el2_stack_word() {
        use crate::snapshot::State;
        let mut f = Frame::reset(0x2000_0000, mode::SVC);
        let mut a = [0u8; 512];
        let mut w = &mut a[..];
        f.save(&mut w).unwrap();
        let len = 512 - w.len();
        f._pad = 0xdead_beef_feed_cafe;
        let mut b = [0u8; 512];
        f.save(&mut &mut b[..]).unwrap();
        assert_eq!(a, b);
        let mut restored = Frame::default();
        restored.load(&mut &a[..len]).unwrap();
        assert_eq!(restored._pad, 0);
        assert_eq!((restored.elr, restored.spsr), (f.elr, f.spsr));
    }

    #[test]
    fn banked_registers_follow_the_mode() {
        let mut f = Frame { spsr: mode::SVC, elr: 0x2000_0000, ..Default::default() };
        for (i, x) in f.x.iter_mut().enumerate() {
            *x = i as u64;
        }
        assert_eq!((f.get(13), f.get(14)), (19, 18), "SP_svc, LR_svc");
        assert_eq!(f.get(15), 0x2000_0008);
        f.spsr = mode::FIQ | SPSR_T;
        assert_eq!((f.get(8), f.get(12), f.get(13), f.get(14)), (24, 28, 29, 30));
        assert_eq!(f.get(15), 0x2000_0004);
        f.spsr = mode::SYS;
        assert_eq!((f.get(8), f.get(13), f.get(14)), (8, 13, 14));
        f.spsr = mode::IRQ;
        f.set(13, 0xabc);
        assert_eq!(f.x[17], 0xabc);
        f.spsr = mode::UND;
        assert_eq!((f.get(13), f.get(14)), (23, 22));
        f.spsr = mode::ABT | (1 << 29);
        assert_eq!((f.get(13), f.get(14), f.carry()), (21, 20, true));
    }

    #[test]
    fn reset_state_is_svc_masked_arm() {
        let f = Frame::reset(0x1800_0000, mode::SVC);
        assert_eq!(f.spsr, 0x1d3);
        assert_eq!(f.pc(), 0x1800_0000);
    }

    #[test]
    fn registers_are_32_bit() {
        let mut f = Frame::default();
        f.x[5] = 0xffff_ffff_0000_0000;
        f.set_reg(5, 0x1234);
        assert_eq!(f.x[5], 0x1234);
        f.set_reg(31, 7);
        assert_eq!(f.reg(31), 0);
    }

    #[test]
    fn skip_wraps_and_advances_it() {
        // IT = 0x0d (IT[1:0] at bits 26:25, IT[7:2] at 15:10), Thumb.
        let mut f = Frame { elr: 0xffff_fffe, spsr: SPSR_T | (1 << 25) | (0x3 << 10), ..Default::default() };
        assert_eq!(cond::itstate(f.spsr), 0x0d);
        f.skip(false);
        assert_eq!(f.elr, 0);
        assert_eq!(cond::itstate(f.spsr), 0x1a);
        // ARM state: the IT bits are not touched.
        let mut a = Frame { elr: 0x100, spsr: 0x1d3, ..Default::default() };
        a.skip(true);
        assert_eq!((a.elr, a.spsr), (0x104, 0x1d3));
    }
}
