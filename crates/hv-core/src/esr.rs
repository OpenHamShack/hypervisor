//! ESR_EL2 for the exceptions an AArch32 EL1 guest sends us.
//!
//! Only the classes the hypervisor configures traps for are decoded; the
//! rest come back as `Trap::Other` with the raw class, so an unexpected one
//! is logged by number rather than misread as something it is not.
//! Field layouts are from the Arm ARM (DDI 0487), D17.2.37 "ESR_EL2".

/// Exception classes we act on.
pub mod ec {
    pub const UNKNOWN: u32 = 0x00;
    pub const WFX: u32 = 0x01;
    pub const CP15_32: u32 = 0x03;
    pub const CP15_64: u32 = 0x04;
    pub const CP14_32: u32 = 0x05;
    pub const CP14_LS: u32 = 0x06;
    pub const FP: u32 = 0x07;
    pub const CP10_ID: u32 = 0x08;
    pub const CP14_64: u32 = 0x0c;
    pub const ILLEGAL: u32 = 0x0e;
    pub const SVC32: u32 = 0x11;
    pub const HVC32: u32 = 0x12;
    pub const SMC32: u32 = 0x13;
    pub const IABT_LOW: u32 = 0x20;
    pub const DABT_LOW: u32 = 0x24;
    pub const BRK_LOW: u32 = 0x30;
    /// Debug exceptions a debugger of the guest takes (MDCR_EL2.TDE
    /// routes them here): a software step completed, a watchpoint, and a
    /// BKPT instruction executed in AArch32.
    pub const STEP_LOW: u32 = 0x32;
    pub const WATCH_LOW: u32 = 0x34;
    pub const BKPT32: u32 = 0x38;
}

/// An MCR/MRC (EC 0x03, 0x05) or a VMRS/VMSR of an ID register (EC 0x08,
/// where `crn` is the FP system register number and the rest are zero).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cp32 {
    pub read: bool,
    pub opc1: u8,
    pub crn: u8,
    pub crm: u8,
    pub opc2: u8,
    /// The AArch64 view of the transfer register (X0-X30), or 15 for an
    /// MRC to APSR_nzcv. The Arm ARM states this mapping for an AArch32
    /// source, so the trap frame's x[] is indexed with it directly.
    pub rt: u8,
    /// Whether `cond` is valid; when it is, an instruction that fails its
    /// condition may still trap and must then be skipped, not emulated.
    pub cv: bool,
    pub cond: u8,
}

/// An MCRR/MRRC (EC 0x04, 0x0c).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cp64 {
    pub read: bool,
    pub opc1: u8,
    pub crm: u8,
    pub rt: u8,
    pub rt2: u8,
    pub cv: bool,
    pub cond: u8,
}

/// A data abort from the guest (EC 0x24).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DataAbort {
    /// The syndrome describes the access (single register load or store).
    /// When false (LDM, STM, LDRD, a write-back form...), the instruction
    /// has to be fetched and decoded to emulate it.
    pub isv: bool,
    /// Access size in bytes: 1, 2, 4 or 8.
    pub size: u8,
    pub sign_extend: bool,
    pub srt: u8,
    pub write: bool,
    /// Data fault status code: translation fault at some level (0b0001LL),
    /// permission fault (0b0011LL) and the rest.
    pub dfsc: u8,
    /// The fault was on the stage-1 table walk itself, not the access.
    pub s1ptw: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trap {
    Wfi,
    Wfe,
    Cp15(Cp32),
    Cp15Wide(Cp64),
    Cp14(Cp32),
    Cp14Wide(Cp64),
    FpId(Cp32),
    Smc,
    Hvc(u16),
    InstrAbort { ifsc: u8 },
    DataAbort(DataAbort),
    /// A hardware breakpoint on guest code: one of the hypervisor's own.
    Breakpoint,
    Other(u32),
}

pub fn class(esr: u64) -> u32 {
    ((esr >> 26) & 0x3f) as u32
}

/// The trapped instruction was 32 bits (ARM, or Thumb-2), not 16.
pub fn il32(esr: u64) -> bool {
    esr & (1 << 25) != 0
}

fn cp32(iss: u32) -> Cp32 {
    Cp32 {
        cv: iss & (1 << 24) != 0,
        cond: ((iss >> 20) & 0xf) as u8,
        opc2: ((iss >> 17) & 7) as u8,
        opc1: ((iss >> 14) & 7) as u8,
        crn: ((iss >> 10) & 0xf) as u8,
        rt: ((iss >> 5) & 0x1f) as u8,
        crm: ((iss >> 1) & 0xf) as u8,
        read: iss & 1 != 0,
    }
}

fn cp64(iss: u32) -> Cp64 {
    Cp64 {
        cv: iss & (1 << 24) != 0,
        cond: ((iss >> 20) & 0xf) as u8,
        opc1: ((iss >> 16) & 0xf) as u8,
        rt2: ((iss >> 10) & 0x1f) as u8,
        rt: ((iss >> 5) & 0x1f) as u8,
        crm: ((iss >> 1) & 0xf) as u8,
        read: iss & 1 != 0,
    }
}

/// A data abort from the guest, or None for any other trap: `decode`'s
/// answer for EC 0x24 alone, small enough to inline on a hot path that
/// wants nothing else (hv's short path for the board's busiest registers).
#[inline(always)]
pub fn data_abort(esr: u64) -> Option<DataAbort> {
    (class(esr) == ec::DABT_LOW).then(|| data_abort_iss((esr & 0x1ff_ffff) as u32))
}

#[inline(always)]
fn data_abort_iss(iss: u32) -> DataAbort {
    DataAbort {
        isv: iss & (1 << 24) != 0,
        size: 1 << ((iss >> 22) & 3),
        sign_extend: iss & (1 << 21) != 0,
        srt: ((iss >> 16) & 0x1f) as u8,
        write: iss & (1 << 6) != 0,
        dfsc: (iss & 0x3f) as u8,
        s1ptw: iss & (1 << 7) != 0,
    }
}

pub fn decode(esr: u64) -> Trap {
    let iss = (esr & 0x1ff_ffff) as u32;
    match class(esr) {
        ec::WFX => {
            if iss & 1 != 0 {
                Trap::Wfe
            } else {
                Trap::Wfi
            }
        }
        ec::CP15_32 => Trap::Cp15(cp32(iss)),
        ec::CP15_64 => Trap::Cp15Wide(cp64(iss)),
        ec::CP14_32 => Trap::Cp14(cp32(iss)),
        ec::CP14_64 => Trap::Cp14Wide(cp64(iss)),
        // VMRS of FPSID/MVFRx/MVFR2 under HCR_EL2.TID0/TID3: the ISS is the
        // MCR/MRC layout with opc1=7, and the FP register number in CRn.
        ec::CP10_ID => Trap::FpId(cp32(iss)),
        ec::SMC32 => Trap::Smc,
        ec::HVC32 => Trap::Hvc((iss & 0xffff) as u16),
        ec::IABT_LOW => Trap::InstrAbort { ifsc: (iss & 0x3f) as u8 },
        ec::DABT_LOW => Trap::DataAbort(data_abort_iss(iss)),
        ec::BRK_LOW => Trap::Breakpoint,
        other => Trap::Other(other),
    }
}

/// Whether HPFAR_EL2 holds the faulting IPA for this fault status code.
///
/// Only for translation and access-flag faults (and stage-2 faults on a
/// stage-1 walk). For a stage-2 *permission* fault an ARMv8.0 CPU leaves
/// HPFAR_EL2 UNKNOWN - the Cortex-A53 on the board reported the output
/// address there (0x08005000 for IPA 0x20005000), where QEMU had given the
/// IPA - so the IPA has to come from FAR_EL2 through the guest's stage 1.
pub fn hpfar_valid(fsc: u8, s1ptw: bool) -> bool {
    s1ptw || matches!(fsc & 0x3c, 0x04 | 0x08)
}

/// The faulting intermediate physical address of a stage-2 abort: page from
/// HPFAR_EL2.FIPA, offset within the page from FAR_EL2. Valid only when
/// `hpfar_valid` says so.
pub fn fault_ipa(hpfar: u64, far: u64) -> u64 {
    ((hpfar & 0x0000_0fff_ffff_fff0) << 8) | (far & 0xfff)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn data_abort_is_decode_for_ec_0x24_alone() {
        let mut e = 0x1234_5678_9abc_def0u64;
        for _ in 0..10_000 {
            e ^= e << 13;
            e ^= e >> 7;
            e ^= e << 17;
            // Half of them data aborts, the rest any class.
            let esr = if e & 1 != 0 { (e & !(0x3f << 26)) | (0x24 << 26) } else { e } & 0xffff_ffff;
            let want = match decode(esr) {
                Trap::DataAbort(d) => Some(d),
                _ => None,
            };
            assert_eq!(data_abort(esr), want, "{esr:#x}");
        }
    }

    #[test]
    fn data_abort_word_write() {
        // EC=0x24, IL, ISV, SAS=word, SRT=3, WnR, DFSC=translation level 2.
        let esr = (0x24u64 << 26) | (1 << 25) | (1 << 24) | (2 << 22) | (3 << 16) | (1 << 6) | 0x06;
        let Trap::DataAbort(d) = decode(esr) else { panic!() };
        assert!(d.isv && d.write && !d.sign_extend);
        assert_eq!((d.size, d.srt, d.dfsc), (4, 3, 6));
        assert!(il32(esr));
    }

    #[test]
    fn data_abort_halfword_signed_read() {
        let esr = (0x24u64 << 26) | (1 << 24) | (1 << 22) | (1 << 21) | (19 << 16) | 0x05;
        let Trap::DataAbort(d) = decode(esr) else { panic!() };
        assert_eq!((d.size, d.sign_extend, d.srt, d.write), (2, true, 19, false));
        assert!(!il32(esr));
    }

    #[test]
    fn mrc_fields() {
        // MRC p15, 1, X4, c0, c0, 1 (CLIDR), unconditional (cond 0xE, CV set).
        let iss = (1 << 24) | (0xe << 20) | (1 << 17) | (1 << 14) | (4 << 5) | 1;
        let Trap::Cp15(c) = decode((0x03u64 << 26) | (1 << 25) | iss) else { panic!() };
        assert_eq!(c, Cp32 { read: true, opc1: 1, crn: 0, crm: 0, opc2: 1, rt: 4, cv: true, cond: 0xe });
    }

    #[test]
    #[allow(clippy::identity_op)] // `(0 << n)` terms document the fields left clear.
    fn mcrr_fields() {
        let iss = (0 << 16) | (5 << 10) | (6 << 5) | (2 << 1);
        let Trap::Cp15Wide(c) = decode((0x04u64 << 26) | iss) else { panic!() };
        assert_eq!((c.opc1, c.crm, c.rt, c.rt2, c.read), (0, 2, 6, 5, false));
    }

    #[test]
    fn wfi_wfe() {
        assert_eq!(decode(0x01u64 << 26), Trap::Wfi);
        assert_eq!(decode((0x01u64 << 26) | 1), Trap::Wfe);
        assert_eq!(decode(0x3cu64 << 26), Trap::Other(0x3c));
        assert_eq!(decode(0x30u64 << 26 | 0x22), Trap::Breakpoint);
    }

    #[test]
    fn hpfar_only_for_translation_and_access_flag() {
        assert!(hpfar_valid(0x06, false)); // translation, level 2
        assert!(hpfar_valid(0x0b, false)); // access flag, level 3
        assert!(!hpfar_valid(0x0f, false)); // permission, level 3
        assert!(hpfar_valid(0x0f, true)); // ...unless on the stage-1 walk
        assert!(!hpfar_valid(0x10, false)); // synchronous external abort
    }

    #[test]
    fn ipa_from_hpfar_and_far() {
        // IPA 0x3fefa048: HPFAR holds IPA[47:12] at bits [39:4].
        assert_eq!(fault_ipa(0x3fefa << 4, 0xdead_0048), 0x3fef_a048);
    }
}
