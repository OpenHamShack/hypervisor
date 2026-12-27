//! Entering an AArch32 EL1 guest's own abort handler from EL2, as a
//! Cortex-A9 does when the bus answers an access with DECERR or SLVERR.
//!
//! EL2 only sees the access because stage 2 has nothing mapped there; on
//! silicon the same access reaches the RZ/A1H's interconnect, which finds
//! no slave (manual R01UH0403 Table 5.5, notes 3 and 7) and returns an
//! error the A9 reports as a synchronous external abort. Without this, hv
//! read such an access as 0 and dropped the write, so a wild pointer that
//! crashes the radio was one log line on hv (fidelity review 2.4: OHS
//! image j1dsnap's turn-1 store to 0xE8BE3724, DFSR 0x808 on silicon).
//!
//! This is the architectural exception entry (Arm ARM v7-A B1.8.3, B1.9
//! "Data Abort exception" and "Prefetch Abort exception"), computed as
//! plain values so it can be tested without an EL2 to run on; the caller
//! writes them to the AArch64 views of the banked state (LR_abt = X20,
//! SPSR_abt, DFSR = ESR_EL1, DFAR = FAR_EL1[31:0], IFSR = IFSR32_EL2,
//! IFAR = FAR_EL1[63:32]).

use crate::vcpu::{mode, Frame};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A load or store. `write` is DFSR.WnR.
    Data { write: bool },
    /// An instruction fetch.
    Prefetch,
}

/// What the exception entry leaves behind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// The new PC: the vector.
    pub pc: u32,
    /// The new CPSR, as SPSR_EL2 for the ERET.
    pub cpsr: u64,
    /// LR_abt.
    pub lr: u32,
    /// SPSR_abt: the CPSR the abort interrupted.
    pub spsr_abt: u64,
    /// DFSR or IFSR.
    pub fsr: u32,
}

const SCTLR_V: u32 = 1 << 13;
const SCTLR_EE: u32 = 1 << 25;
const SCTLR_TE: u32 = 1 << 30;

const CPSR_T: u64 = 1 << 5;
const CPSR_F: u64 = 1 << 6;
const CPSR_I: u64 = 1 << 7;
const CPSR_A: u64 = 1 << 8;
const CPSR_E: u64 = 1 << 9;
/// IT[7:2] at 15:10, IT[1:0] at 26:25, J at 24.
const CPSR_IT_J: u64 = (0x3f << 10) | (0x3 << 25) | (1 << 24);
/// The condition flags, Q and GE[3:0]: kept, as exception entry does.
const CPSR_KEPT: u64 = 0xf800_0000 | (0xf << 16);

/// The fault status for an external abort that is not on a translation
/// table walk: short-descriptor FS = 0b01000 (0x008), or with TTBCR.EAE
/// the long-descriptor STATUS 0b010000 and the LPAE bit (0x210). WnR is
/// bit 11 in both. ExT (bit 12) stays 0: the A9 sets it for SLVERR, and a
/// reserved area answers DECERR - j1dsnap's silicon DFSR was 0x808.
pub fn fsr(kind: Kind, lpae: bool) -> u32 {
    let status = if lpae { 0x210 } else { 0x008 };
    match kind {
        Kind::Data { write: true } => status | 1 << 11,
        _ => status,
    }
}

/// The exception entry for a precise external abort raised by the
/// instruction at `f.pc()`, with the guest's SCTLR and VBAR.
pub fn enter(f: &Frame, kind: Kind, sctlr: u32, vbar: u32, lpae: bool) -> Entry {
    let base = if sctlr & SCTLR_V != 0 { 0xffff_0000 } else { vbar & !0x1f };
    let (offset, lr) = match kind {
        // Preferred return is the aborting instruction itself; the LR
        // offsets are fixed and the same in ARM and Thumb state.
        Kind::Data { .. } => (0x10, f.pc().wrapping_add(8)),
        Kind::Prefetch => (0x0c, f.pc().wrapping_add(4)),
    };
    let mut cpsr = (f.spsr & (CPSR_KEPT | CPSR_F)) | mode::ABT | CPSR_I | CPSR_A;
    if sctlr & SCTLR_TE != 0 {
        cpsr |= CPSR_T;
    }
    if sctlr & SCTLR_EE != 0 {
        cpsr |= CPSR_E;
    }
    debug_assert_eq!(cpsr & CPSR_IT_J, 0);
    Entry { pc: base.wrapping_add(offset), cpsr, lr, spsr_abt: f.spsr & 0xffff_ffff, fsr: fsr(kind, lpae) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_store_to_a_reserved_address_enters_the_data_abort_vector() {
        // j1dsnap: SVC, ARM, MMU off, VBAR at the main image.
        let mut f = Frame::default();
        (f.elr, f.spsr) = (0x4, 0x6000_01d3);
        let e = enter(&f, Kind::Data { write: true }, 0x00c5_0078, 0x2000_5000, false);
        assert_eq!(e.fsr, 0x808);
        assert_eq!(e.pc, 0x2000_5010);
        assert_eq!(e.lr, 0xc);
        assert_eq!(e.spsr_abt, 0x6000_01d3);
        assert_eq!(e.cpsr, 0x6000_01d7, "flags kept, ABT, A and I set, F as it was");
        assert_eq!(fsr(Kind::Data { write: false }, false), 0x008);
    }

    #[test]
    fn thumb_it_state_and_high_vectors() {
        // Thumb, in an IT block, FIQ unmasked; SCTLR.V, TE and EE set.
        let spsr = 0x2000_0010 | CPSR_T | (1 << 25) | (0x3 << 10);
        let mut f = Frame::default();
        (f.elr, f.spsr) = (0x2010_0002, spsr);
        let sctlr = SCTLR_V | SCTLR_TE | SCTLR_EE;
        let e = enter(&f, Kind::Prefetch, sctlr, 0x2000_5000, false);
        assert_eq!(e.pc, 0xffff_000c);
        assert_eq!(e.lr, 0x2010_0006);
        assert_eq!(e.spsr_abt, spsr, "the interrupted IT state is in SPSR_abt");
        assert_eq!(e.cpsr, 0x2000_0000 | mode::ABT | CPSR_I | CPSR_A | CPSR_T | CPSR_E);
        assert_eq!(e.fsr, 0x008);
        assert_eq!(fsr(Kind::Data { write: true }, true), 0xa10);
    }
}
