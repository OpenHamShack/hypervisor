//! EL2 register access and the trap configuration for an AArch32 guest.
//! AArch64 only; register access, barriers and maintenance operations.
//! Stateful accesses clobber compiler memory; callers still supply the
//! architectural DSB/ISB sequence required for each register transition.

use core::arch::asm;

macro_rules! sysreg {
    ($read:ident, $write:ident, $reg:literal $(, $read_option:ident)?) => {
        #[inline(always)]
        pub fn $read() -> u64 {
            // Order stateful reads; only fixed CPU properties opt into nomem.
            let v: u64;
            unsafe { asm!(concat!("mrs {}, ", $reg), out(reg) v, options($($read_option,)? nostack)) };
            v
        }
        #[inline(always)]
        pub fn $write(v: u64) {
            // Order memory against MMU, exception, timer and guest-state changes.
            unsafe { asm!(concat!("msr ", $reg, ", {}"), in(reg) v, options(nostack)) };
        }
    };
}

sysreg!(hcr_el2, set_hcr_el2, "hcr_el2");
sysreg!(vttbr_el2, set_vttbr_el2, "vttbr_el2");
sysreg!(vtcr_el2, set_vtcr_el2, "vtcr_el2");
sysreg!(vpidr_el2, set_vpidr_el2, "vpidr_el2");
sysreg!(vmpidr_el2, set_vmpidr_el2, "vmpidr_el2");
sysreg!(hstr_el2, set_hstr_el2, "hstr_el2");
sysreg!(cptr_el2, set_cptr_el2, "cptr_el2");
sysreg!(mdcr_el2, set_mdcr_el2, "mdcr_el2");
sysreg!(cnthctl_el2, set_cnthctl_el2, "cnthctl_el2");
sysreg!(cntvoff_el2, set_cntvoff_el2, "cntvoff_el2");
sysreg!(cnthp_ctl_el2, set_cnthp_ctl_el2, "cnthp_ctl_el2");
sysreg!(cnthp_tval_el2, set_cnthp_tval_el2, "cnthp_tval_el2");
sysreg!(cnthp_cval_el2, set_cnthp_cval_el2, "cnthp_cval_el2");
sysreg!(esr_el2, set_esr_el2, "esr_el2");
sysreg!(far_el2, set_far_el2, "far_el2");
sysreg!(hpfar_el2, set_hpfar_el2, "hpfar_el2");
sysreg!(sctlr_el1, set_sctlr_el1, "sctlr_el1");
sysreg!(tcr_el1, set_tcr_el1, "tcr_el1");
sysreg!(cpacr_el1, set_cpacr_el1, "cpacr_el1");
sysreg!(vbar_el1, set_vbar_el1, "vbar_el1");
sysreg!(par_el1, set_par_el1, "par_el1");
sysreg!(dacr32_el2, set_dacr32_el2, "dacr32_el2");
sysreg!(ifsr32_el2, set_ifsr32_el2, "ifsr32_el2");
sysreg!(fpexc32_el2, set_fpexc32_el2, "fpexc32_el2");
sysreg!(cntpct_el0, set_cntpct_el0_unused, "cntpct_el0");
// nomem read: Fixed counter frequency is independent of memory.
sysreg!(cntfrq_el0, set_cntfrq_el0, "cntfrq_el0", nomem);
// nomem read: Immutable CPU identity/cache geometry is independent of memory.
sysreg!(clidr_el1, set_clidr_el1_unused, "clidr_el1", nomem);
// nomem read: Immutable CPU identity/cache geometry is independent of memory.
sysreg!(ctr_el0, set_ctr_el0_unused, "ctr_el0", nomem);
// nomem read: Immutable CPU identity/cache geometry is independent of memory.
sysreg!(midr_el1, set_midr_el1_unused, "midr_el1", nomem);
sysreg!(ttbr0_el2, set_ttbr0_el2, "ttbr0_el2");
sysreg!(mair_el2, set_mair_el2, "mair_el2");
sysreg!(tcr_el2, set_tcr_el2, "tcr_el2");
sysreg!(sctlr_el2, set_sctlr_el2, "sctlr_el2");
sysreg!(pmcr_el0, set_pmcr_el0, "pmcr_el0");
sysreg!(ttbr0_el1, set_ttbr0_el1, "ttbr0_el1");
sysreg!(ttbr1_el1, set_ttbr1_el1, "ttbr1_el1");
sysreg!(mair_el1, set_mair_el1, "mair_el1");
sysreg!(contextidr_el1, set_contextidr_el1, "contextidr_el1");
sysreg!(elr_el2, set_elr_el2, "elr_el2");
// The AArch32 guest's fault registers: DFSR is ESR_EL1, DFAR and IFAR are
// FAR_EL1's low and high halves, IFSR is IFSR32_EL2.
sysreg!(esr_el1, set_esr_el1, "esr_el1");
sysreg!(far_el1, set_far_el1, "far_el1");
// Self-hosted debug, for the hypervisor's own breakpoints on guest code
// (MDCR_EL2.TDE routes them to EL2; the guest sees none of this).
sysreg!(mdscr_el1, set_mdscr_el1, "mdscr_el1");
sysreg!(oslsr_el1, set_oslsr_el1_unused, "oslsr_el1");

// Debug writes must stay ordered with the memory accesses being observed.
/// Breakpoint `n` (0-5 on a Cortex-A53): its address and control.
pub fn set_breakpoint(n: usize, addr: u64, ctrl: u64) {
    macro_rules! bp {
        ($($i:literal),*) => {
            match n {
                $($i => unsafe {
                    asm!(concat!("msr dbgbvr", $i, "_el1, {}"), in(reg) addr, options(nostack));
                    asm!(concat!("msr dbgbcr", $i, "_el1, {}"), in(reg) ctrl, options(nostack));
                },)*
                _ => {}
            }
        };
    }
    bp!(0, 1, 2, 3, 4, 5);
}

/// Watchpoint `n` (0-3 on a Cortex-A53): its address and control.
pub fn set_watchpoint(n: usize, addr: u64, ctrl: u64) {
    macro_rules! wp {
        ($($i:literal),*) => {
            match n {
                $($i => unsafe {
                    asm!(concat!("msr dbgwvr", $i, "_el1, {}"), in(reg) addr, options(nostack));
                    asm!(concat!("msr dbgwcr", $i, "_el1, {}"), in(reg) ctrl, options(nostack));
                },)*
                _ => {}
            }
        };
    }
    wp!(0, 1, 2, 3);
}

// The debug features: breakpoints (BRPs + 1, bits 15:12) and watchpoints
// (WRPs + 1, bits 23:20) this CPU has.
// nomem read: Immutable debug feature counts are independent of memory.
sysreg!(id_aa64dfr0_el1, set_id_aa64dfr0_el1_unused, "id_aa64dfr0_el1", nomem);
// The AArch32 guest's other banked SPSRs (SPSR_svc is SPSR_EL1).
sysreg!(spsr_el1, set_spsr_el1, "spsr_el1");
sysreg!(spsr_irq, set_spsr_irq, "spsr_irq");
sysreg!(spsr_fiq, set_spsr_fiq, "spsr_fiq");

/// The guest's VFP/NEON registers, which stay live in the CPU while EL2
/// runs (EL2 is built soft-float and never touches them, and CPTR_EL2
/// does not trap them). An AArch32 guest's D2n and D2n+1 are the low and
/// high halves of Vn, so V0-V15 are all of D0-D31. The instructions are
/// written as words because the soft-float target's assembler refuses
/// FP mnemonics outright: STR/LDR Qn, [x0, #16n].
pub fn fp_save(v: &mut [u128; 16]) {
    unsafe {
        asm!(
            ".inst 0x3d800000", ".inst 0x3d800401", ".inst 0x3d800802", ".inst 0x3d800c03",
            ".inst 0x3d801004", ".inst 0x3d801405", ".inst 0x3d801806", ".inst 0x3d801c07",
            ".inst 0x3d802008", ".inst 0x3d802409", ".inst 0x3d80280a", ".inst 0x3d802c0b",
            ".inst 0x3d80300c", ".inst 0x3d80340d", ".inst 0x3d80380e", ".inst 0x3d803c0f",
            in("x0") v.as_mut_ptr(), options(nostack)
        )
    };
}

pub fn fp_load(v: &[u128; 16]) {
    unsafe {
        asm!(
            ".inst 0x3dc00000", ".inst 0x3dc00401", ".inst 0x3dc00802", ".inst 0x3dc00c03",
            ".inst 0x3dc01004", ".inst 0x3dc01405", ".inst 0x3dc01806", ".inst 0x3dc01c07",
            ".inst 0x3dc02008", ".inst 0x3dc02409", ".inst 0x3dc0280a", ".inst 0x3dc02c0b",
            ".inst 0x3dc0300c", ".inst 0x3dc0340d", ".inst 0x3dc0380e", ".inst 0x3dc03c0f",
            in("x0") v.as_ptr(), options(nostack, readonly)
        )
    };
}

// FPSR and FPCR by their encodings, for the same reason. The AArch32
// guest's FPSCR is the two together: FPSR holds its status bits (31:27,
// 7, 4:0), FPCR its controls (26:15, 12:8).
sysreg!(fpsr, set_fpsr, "s3_3_c4_c4_1");
sysreg!(fpcr, set_fpcr, "s3_3_c4_c4_0");
pub const FPSR_BITS: u32 = 0xf800_009f;
pub const FPCR_BITS: u32 = 0x07ff_9f00;

/// Unlock the OS lock and double lock, which hold debug exceptions off
/// from reset.
pub fn debug_unlock() {
    unsafe { asm!("msr oslar_el1, xzr", "msr osdlr_el1, xzr", "isb", options(nostack)) };
}

/// Wait for an interrupt at EL2. With PSTATE.I set (as in a trap handler)
/// a pending IRQ still ends the wait; it is just not taken.
#[inline(always)]
pub fn wfi() {
    unsafe { asm!("dsb sy", "wfi", options(nostack)) };
}

// SPSR_abt and SPSR_und, banked for AArch32 EL1.
sysreg!(spsr_abt, set_spsr_abt, "spsr_abt");
sysreg!(spsr_und, set_spsr_und, "spsr_und");

/// HCR_EL2 bits we use.
pub mod hcr {
    pub const VM: u64 = 1 << 0;
    pub const SWIO: u64 = 1 << 1;
    pub const FMO: u64 = 1 << 3;
    pub const IMO: u64 = 1 << 4;
    pub const AMO: u64 = 1 << 5;
    pub const VI: u64 = 1 << 7;
    pub const FB: u64 = 1 << 9;
    pub const BSU_IS: u64 = 1 << 10;
    /// Default Cacheable: with the guest's stage 1 off, its data accesses
    /// are Normal write-back instead of Device-nGnRnE.
    pub const DC: u64 = 1 << 12;
    pub const TWI: u64 = 1 << 13;
    pub const TWE: u64 = 1 << 14;
    pub const TID0: u64 = 1 << 15;
    pub const TID1: u64 = 1 << 16;
    pub const TID2: u64 = 1 << 17;
    pub const TID3: u64 = 1 << 18;
    pub const TSC: u64 = 1 << 19;
    pub const TIDCP: u64 = 1 << 20;
    pub const TACR: u64 = 1 << 21;
    pub const TSW: u64 = 1 << 22;
    pub const TPU: u64 = 1 << 24;
    /// RW=0: EL1 is AArch32. Named for the bit; we leave it clear.
    pub const RW: u64 = 1 << 31;
}

#[inline(always)]
pub fn isb() {
    unsafe { asm!("isb", options(nostack)) };
}

#[inline(always)]
pub fn dsb_sy() {
    unsafe { asm!("dsb sy", options(nostack)) };
}

/// Every stage-1 and stage-2 entry of the current VMID.
pub fn tlbi_guest_all() {
    unsafe { asm!("dsb ishst", "tlbi vmalls12e1is", "dsb ish", "isb", options(nostack)) };
}

/// Stage-2 entries for one IPA page, then the stage-1 entries that may have
/// cached it (Arm ARM D8.13.5: a stage-2 change needs both).
pub fn tlbi_ipa(ipa: u64) {
    unsafe {
        asm!("dsb ishst", "tlbi ipas2e1is, {}", "dsb ish", "tlbi vmalle1is", "dsb ish", "isb",
             in(reg) ipa >> 12, options(nostack))
    };
}

/// Clean and invalidate `[start, start+len)` to the point of coherency.
pub fn dc_civac_range(start: u64, len: u64) {
    let line = 4u64 << ((ctr_el0() >> 16) & 0xf);
    let mut a = start & !(line - 1);
    while a < start + len {
        unsafe { asm!("dc civac, {}", in(reg) a, options(nostack)) };
        a += line;
    }
    dsb_sy();
}

/// Make `[start, start+len)`, written through the data cache, what an
/// instruction fetch sees: clean the data lines to the point of
/// unification, then invalidate the instruction lines. By address when the
/// instruction cache is PIPT (CTR_EL0.L1Ip 0b11, the A72's), so a hv alias
/// of the guest's page reaches the guest's own fetches; otherwise the
/// whole local instruction cache. Context synchronisation is the caller's
/// ERET.
pub fn sync_icache_range(start: u64, len: u64) {
    let ctr = ctr_el0();
    let dline = 4u64 << ((ctr >> 16) & 0xf);
    let mut a = start & !(dline - 1);
    while a < start + len {
        unsafe { asm!("dc cvau, {}", in(reg) a, options(nostack)) };
        a += dline;
    }
    unsafe { asm!("dsb ish", options(nostack)) };
    if (ctr >> 14) & 3 == 3 {
        let iline = 4u64 << (ctr & 0xf);
        let mut a = start & !(iline - 1);
        while a < start + len {
            unsafe { asm!("ic ivau, {}", in(reg) a, options(nostack)) };
            a += iline;
        }
        unsafe { asm!("dsb ish", options(nostack)) };
    } else {
        unsafe { asm!("ic iallu", "dsb ish", options(nostack)) };
    }
}

pub fn ic_iallu() {
    unsafe { asm!("ic iallu", "dsb sy", "isb", options(nostack)) };
}

/// Stage-1 translate a guest virtual address as an EL1 read would, with
/// the guest's own tables: the IPA, or None if the guest has it unmapped.
pub fn guest_va_to_ipa(va: u32) -> Option<u64> {
    unsafe { asm!("at s1e1r, {}", "isb", in(reg) va as u64, options(nostack)) };
    let par = par_el1();
    if par & 1 != 0 { None } else { Some((par & 0x0000_ffff_ffff_f000) | (va as u64 & 0xfff)) }
}

// Additional native guest state needed for a resumable snapshot.
#[cfg(feature = "snapshot")]
sysreg!(amair_el1, set_amair_el1, "amair_el1");
#[cfg(feature = "snapshot")]
sysreg!(afsr0_el1, set_afsr0_el1, "afsr0_el1");
#[cfg(feature = "snapshot")]
sysreg!(afsr1_el1, set_afsr1_el1, "afsr1_el1");
#[cfg(feature = "snapshot")]
sysreg!(tpidr_el0, set_tpidr_el0, "tpidr_el0");
#[cfg(feature = "snapshot")]
sysreg!(tpidrro_el0, set_tpidrro_el0, "tpidrro_el0");
#[cfg(feature = "snapshot")]
sysreg!(tpidr_el1, set_tpidr_el1, "tpidr_el1");
