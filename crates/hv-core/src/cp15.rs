//! The CP15 (and CP10 ID) registers a guest reaches only through a trap.
//!
//! Which registers trap is set by HCR_EL2 (see `arch::Hcr`); the choice,
//! register by register, is argued in notes/cp15-scan.md. In short, most of
//! what an AArch32 guest touches runs natively on the A53, and what traps
//! here is:
//!
//! - the ID registers (TID1, TID3; VMRS FPSID/MVFR under TID0/TID3): the
//!   guest is told it is on the CPU it was built for, from `Identity`,
//!   which the SoC crate supplies. MIDR and MPIDR are not here: the CPU
//!   answers those itself from VPIDR_EL2/VMPIDR_EL2;
//! - ACTLR (TACR): its layout is per-implementation, so the guest gets a
//!   shadow that holds what it wrote and changes nothing real;
//! - the IMPLEMENTATION DEFINED space (TIDCP): CRn=9 c0-c2/c5-c8, CRn=10
//!   c0/c1/c4/c8, CRn=11, CRn=15. Known names from `Identity` are given
//!   a value or swallowed; anything else is `Unknown` and logged;
//! - the PMU (MDCR_EL2.TPM/TPMCR, set alongside the debug trap: the A9
//!   has no generic timer or PMU interrupt we would otherwise need to
//!   virtualise, and nothing here needed trapping before OHS started
//!   reading PMCCNTR to budget module CPU time). No event counters are
//!   modelled (PMCR.N reads 0); only the cycle counter, derived from the
//!   same guest time hv already keeps for OSTM, so it stays correct
//!   across a debugger pause or stolen time rather than drifting from
//!   the host's own clock.
//!
//! The cache geometry registers (CTR, CLIDR, CCSIDR, CSSELR) are left
//! native on purpose: a guest that cleans by set/way computes its loop from
//! them, and it has to walk the A53's real caches, not a description of an
//! A9's.

use crate::esr::{Cp32, Cp64};

/// What a Cortex-A9 (or whatever the SoC has) answers. Values per SoC, in
/// the SoC crate.
#[derive(Clone, Copy, Debug)]
pub struct Identity {
    pub midr: u32,
    pub mpidr: u32,
    pub revidr: u32,
    pub tcmtr: u32,
    pub tlbtr: u32,
    pub aidr: u32,
    pub id_pfr: [u32; 2],
    pub id_dfr0: u32,
    pub id_afr0: u32,
    pub id_mmfr: [u32; 4],
    pub id_isar: [u32; 6],
    pub fpsid: u32,
    pub mvfr: [u32; 2],
    pub actlr_reset: u32,
    /// Read-only IMPLEMENTATION DEFINED registers, (opc1, CRn, CRm, opc2)
    /// to value: a Cortex-A9's Configuration Base Address, say.
    pub impdef_ro: &'static [((u8, u8, u8, u8), u32)],
    /// IMPLEMENTATION DEFINED registers that hold what is written and do
    /// nothing else (power control, TLB lockdown...). Up to 8.
    pub impdef_rw: &'static [(u8, u8, u8, u8)],
    /// The modelled core clock, for PMCCNTR: 384 MHz on the Icom RZ/A1H boards
    /// (12.8 MHz crystal x30; silicon measured 385.5 cycles/us, see the
    /// rza1 crate's ID).
    pub cpu_hz: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Done: for a read, the value is in the guest register already.
    Handled,
    /// Not a register we know; the caller logs it. Reads have been given 0.
    Unknown,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Cp15 {
    // The PMU fields are `binding`, not saved: a restored snapshot keeps
    // the stream (and its version 1) that desk-radio snapshots already
    // hold, and its PMU restarts from reset. OHS recalibrates PMCCNTR at
    // every module load, and stock firmware never touches the PMU.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub id: Identity,
    actlr: u32,
    rw: [u32; 8],
    /// PMCR.E (enable) and PMCR.D (count-every-64th-cycle divider); P and
    /// C are write-only pulses, not state, and N (event counters) is
    /// fixed at 0 since none are modelled.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pmcr_e: bool,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pmcr_d: bool,
    /// PMCNTENSET/CLR bit 31, the only counter there is.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pmc_cycle_en: bool,
    /// PMOVSR bit 31, sticky until written back with that bit set.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pmovsr: bool,
    /// PMUSERENR bit 0. Stored so a guest that reads it back after
    /// writing sees its own value; PL0's UNDEFINED-unless-set rule is not
    /// enforced (see `access`'s PMUSERENR arm).
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pmuserenr: bool,
    /// PMCCNTR's value as of `pmccntr_epoch_ns`, guest time. Whenever
    /// anything that changes the counting rule is written (PMCR, the
    /// enable, PMCCNTR itself), the counter is first rolled forward under
    /// the *old* rule to "now" and banked here, so the new rule only ever
    /// applies going forward.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pmccntr: u32,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pmccntr_epoch_ns: u64,
}

impl Cp15 {
    pub fn new(id: Identity) -> Cp15 {
        Cp15 {
            id,
            actlr: id.actlr_reset,
            rw: [0; 8],
            pmcr_e: false,
            pmcr_d: false,
            pmc_cycle_en: false,
            pmovsr: false,
            pmuserenr: false,
            pmccntr: 0,
            pmccntr_epoch_ns: 0,
        }
    }

    /// The guest is entering WFI/WFE at `now_ns`. On the Cortex-A9 the core
    /// clock is gated in WFI and PMCCNTR counts core cycles, so it stops:
    /// bank the count now and skip the idle span in [`Cp15::pmu_wake`].
    /// (6 Dec 2026: OHS calibrated PMCCNTR across an async wait on the radio
    /// and got 87 "MHz", its busy fraction; hv counted through idle and
    /// could not show it.)
    pub fn pmu_sleep(&mut self, now_ns: u64) {
        self.pmu_settle(now_ns);
    }

    /// The guest left WFI at `now_ns`: count from here, not from sleep.
    pub fn pmu_wake(&mut self, now_ns: u64) {
        self.pmccntr_epoch_ns = now_ns;
    }

    /// Roll PMCCNTR forward to `now_ns` under the counting rule in force
    /// up to now, and bank the result. Called before anything reads or
    /// changes PMU state, so every PMU register sees a value that is
    /// current as of this access; a wrap during the interval latches
    /// PMOVSR bit 31 (write-1-to-clear, never cleared here).
    fn pmu_settle(&mut self, now_ns: u64) {
        if self.pmcr_e && self.pmc_cycle_en {
            let dt_ns = now_ns.saturating_sub(self.pmccntr_epoch_ns);
            let cycles = (dt_ns as u128 * self.id.cpu_hz as u128 / 1_000_000_000) as u64;
            let ticks = if self.pmcr_d { cycles / 64 } else { cycles };
            let next = self.pmccntr as u64 + ticks;
            if next >= 1u64 << 32 {
                self.pmovsr = true;
            }
            self.pmccntr = next as u32;
        }
        self.pmccntr_epoch_ns = now_ns;
    }

    /// Emulate one trapped MCR/MRC. `value` is the register written for an
    /// MCR; for an MRC the result is returned. `now_ns` is the guest's own
    /// clock (hv's existing virtual time for its timers, OSTM included),
    /// needed only to derive PMCCNTR.
    pub fn access(&mut self, c: &Cp32, value: u32, now_ns: u64) -> (Outcome, u32) {
        let id = &self.id;
        let key = (c.opc1, c.crn, c.crm, c.opc2);
        let ro = |v: u32| (Outcome::Handled, if c.read { v } else { 0 });
        // PMU: MDCR_EL2.TPM/TPMCR send every one of these here (why, at
        // the EL2 set-up). OHS's module-budget check reads PMCCNTR twice
        // a call; with no model it read 0 every time and logged a line
        // each time, which is OHS's "200 lines/s" problem. No event
        // counters are modelled (N=0 in PMCR), so the event-counter
        // registers are RAZ/WI rather than Unknown.
        if c.opc1 == 0 && c.crn == 9 {
            self.pmu_settle(now_ns);
            return match (c.crm, c.opc2) {
                (12, 0) => {
                    // PMCR: P (bit 1) and C (bit 2) are one-shot resets,
                    // not stored; E and D persist.
                    if c.read {
                        (Outcome::Handled, (self.pmcr_d as u32) << 3 | (self.pmcr_e as u32))
                    } else {
                        if value & (1 << 2) != 0 {
                            self.pmccntr = 0;
                        }
                        self.pmcr_e = value & 1 != 0;
                        self.pmcr_d = value & (1 << 3) != 0;
                        (Outcome::Handled, 0)
                    }
                }
                // PMCNTENSET and PMCNTENCLR report the same enabled-set on
                // read; they differ only in what a write does to it.
                (12, 1) => {
                    if c.read {
                        (Outcome::Handled, (self.pmc_cycle_en as u32) << 31)
                    } else {
                        self.pmc_cycle_en |= value & (1 << 31) != 0;
                        (Outcome::Handled, 0)
                    }
                }
                (12, 2) => {
                    if c.read {
                        (Outcome::Handled, (self.pmc_cycle_en as u32) << 31)
                    } else {
                        if value & (1 << 31) != 0 {
                            self.pmc_cycle_en = false;
                        }
                        (Outcome::Handled, 0)
                    }
                }
                (12, 3) => {
                    // PMOVSR: write-1-to-clear.
                    if c.read {
                        (Outcome::Handled, (self.pmovsr as u32) << 31)
                    } else {
                        if value & (1 << 31) != 0 {
                            self.pmovsr = false;
                        }
                        (Outcome::Handled, 0)
                    }
                }
                // PMSELR: RAZ/WI, no event counter to select.
                (12, 5) => ro(0),
                (13, 0) => {
                    // PMCCNTR, writable: a write re-bases the counter, and
                    // `pmu_settle` above has already banked `epoch_ns` to
                    // `now_ns`, so counting resumes from the new value.
                    if c.read {
                        (Outcome::Handled, self.pmccntr)
                    } else {
                        self.pmccntr = value;
                        (Outcome::Handled, 0)
                    }
                }
                // PMXEVTYPER / PMXEVCNTR: RAZ/WI, same reason as PMSELR.
                (13, 1) | (13, 2) => ro(0),
                (14, 0) => {
                    // PMUSERENR, bit 0 only. Readable/writable at PL1; the
                    // trap handler that calls `access` does not thread the
                    // guest's current mode through (every other CP15 trap
                    // here answers the same way regardless of PL), so a
                    // PL0 access is not sent UNDEFINED as the architecture
                    // asks - noted rather than built, since OHS's firmware
                    // runs this module-budget check from its own
                    // privileged mode and never reaches PL0 here.
                    if c.read {
                        (Outcome::Handled, self.pmuserenr as u32)
                    } else {
                        self.pmuserenr = value & 1 != 0;
                        (Outcome::Handled, 0)
                    }
                }
                // PMINTENSET / PMINTENCLR: RAZ/WI, no PMU interrupt wired.
                (14, 1) | (14, 2) => ro(0),
                _ => (Outcome::Unknown, 0),
            };
        }
        match key {
            (0, 0, 0, 0) => ro(id.midr),
            (0, 0, 0, 2) => ro(id.tcmtr),
            (0, 0, 0, 3) => ro(id.tlbtr),
            (0, 0, 0, 5) => ro(id.mpidr),
            (0, 0, 0, 6) => ro(id.revidr),
            // MIDR aliases at opc2=4 and 7 on ARMv7.
            (0, 0, 0, 4) | (0, 0, 0, 7) => ro(id.midr),
            (0, 0, 1, n) => ro(match n {
                0 => id.id_pfr[0],
                1 => id.id_pfr[1],
                2 => id.id_dfr0,
                3 => id.id_afr0,
                4..=7 => id.id_mmfr[(n - 4) as usize],
                _ => 0,
            }),
            (0, 0, 2, n) => ro(if n < 6 { id.id_isar[n as usize] } else { 0 }),
            // The rest of the ID space is RAZ on ARMv7 (B3.17.1).
            (0, 0, 3..=7, _) => ro(0),
            (1, 0, 0, 7) => ro(id.aidr),
            (0, 1, 0, 1) => {
                if c.read {
                    (Outcome::Handled, self.actlr)
                } else {
                    self.actlr = value;
                    (Outcome::Handled, 0)
                }
            }
            _ => {
                if let Some(&(_, v)) = id.impdef_ro.iter().find(|(k, _)| *k == key) {
                    return ro(v);
                }
                if let Some(i) = id.impdef_rw.iter().position(|k| *k == key)
                    && i < self.rw.len() {
                    if c.read {
                        return (Outcome::Handled, self.rw[i]);
                    }
                    self.rw[i] = value;
                    return (Outcome::Handled, 0);
                }
                (Outcome::Unknown, 0)
            }
        }
    }

    /// VMRS of an FP ID register (EC 0x08). `crn` is the register: 0 FPSID,
    /// 6 MVFR1, 7 MVFR0. MVFR2 does not exist on ARMv7.
    pub fn fp_id(&self, c: &Cp32) -> (Outcome, u32) {
        match c.crn {
            0 => (Outcome::Handled, self.id.fpsid),
            6 => (Outcome::Handled, self.id.mvfr[1]),
            7 => (Outcome::Handled, self.id.mvfr[0]),
            5 => (Outcome::Handled, 0),
            _ => (Outcome::Unknown, 0),
        }
    }

    /// MCRR/MRRC: nothing 64-bit traps under our settings (TTBRs and PAR
    /// are native), so any arrival is unexpected.
    pub fn access64(&mut self, _c: &Cp64) -> (Outcome, u64) {
        (Outcome::Unknown, 0)
    }

    pub fn actlr(&self) -> u32 {
        self.actlr
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID: Identity = Identity {
        midr: 0x413f_c090,
        mpidr: 0x8000_0000,
        revidr: 0,
        tcmtr: 0,
        tlbtr: 0,
        aidr: 0,
        id_pfr: [0x1031, 0x11],
        id_dfr0: 0x10444,
        id_afr0: 0,
        id_mmfr: [0x0010_0103, 0x2000_0000, 0x0123_0000, 0x0000_2111],
        id_isar: [0x0010_1111, 0x1311_2111, 0x2123_2041, 0x1111_2131, 0x0011_1142, 0],
        fpsid: 0x4103_3093,
        mvfr: [0x1111_0222, 0x0111_1111],
        actlr_reset: 0,
        impdef_ro: &[((4, 15, 0, 0), 0xe820_0000)],
        impdef_rw: &[(0, 15, 0, 0)],
        cpu_hz: 400_000_000,
    };

    fn mrc(opc1: u8, crn: u8, crm: u8, opc2: u8) -> Cp32 {
        Cp32 { read: true, opc1, crn, crm, opc2, rt: 0, cv: true, cond: 0xe }
    }

    fn mcr(opc1: u8, crn: u8, crm: u8, opc2: u8) -> Cp32 {
        Cp32 { read: false, ..mrc(opc1, crn, crm, opc2) }
    }

    #[test]
    fn id_registers_come_from_identity() {
        let mut c = Cp15::new(ID);
        assert_eq!(c.access(&mrc(0, 0, 1, 4), 0, 0), (Outcome::Handled, 0x0010_0103));
        assert_eq!(c.access(&mrc(0, 0, 2, 3), 0, 0), (Outcome::Handled, 0x1111_2131));
        assert_eq!(c.access(&mrc(0, 0, 0, 7), 0, 0), (Outcome::Handled, 0x413f_c090));
        assert_eq!(c.access(&mrc(0, 0, 5, 0), 0, 0), (Outcome::Handled, 0));
    }

    #[test]
    fn actlr_is_a_shadow() {
        let mut c = Cp15::new(ID);
        let w = Cp32 { read: false, ..mrc(0, 1, 0, 1) };
        c.access(&w, 0x41, 0);
        assert_eq!(c.access(&mrc(0, 1, 0, 1), 0, 0).1, 0x41);
    }

    #[test]
    fn impdef_known_and_unknown() {
        let mut c = Cp15::new(ID);
        assert_eq!(c.access(&mrc(4, 15, 0, 0), 0, 0), (Outcome::Handled, 0xe820_0000));
        c.access(&Cp32 { read: false, ..mrc(0, 15, 0, 0) }, 3, 0);
        assert_eq!(c.access(&mrc(0, 15, 0, 0), 0, 0).1, 3);
        assert_eq!(c.access(&mrc(5, 15, 4, 2), 0, 0), (Outcome::Unknown, 0));
    }

    #[test]
    fn fp_ids() {
        let c = Cp15::new(ID);
        let v = |crn| c.fp_id(&Cp32 { crn, opc1: 7, ..mrc(7, 0, 0, 0) });
        assert_eq!(v(0).1, 0x4103_3093);
        assert_eq!(v(7).1, 0x1111_0222);
        assert_eq!(v(8).0, Outcome::Unknown);
    }

    /// Enable the cycle counter (PMCR.E and PMCNTENSET[31]), let guest
    /// time pass, and read PMCCNTR twice: this is OHS's own load-time
    /// calibration and per-call budget check.
    #[test]
    fn pmccntr_tracks_guest_time_at_400mhz() {
        let mut c = Cp15::new(ID);
        c.access(&mcr(0, 9, 12, 0), 1, 0); // PMCR.E
        c.access(&mcr(0, 9, 12, 1), 1 << 31, 0); // PMCNTENSET[31]
        let first = c.access(&mrc(0, 9, 13, 0), 0, 1_000).1; // +1000 ns
        let second = c.access(&mrc(0, 9, 13, 0), 0, 2_000).1; // +1000 ns more
        assert_eq!(first, 400); // 1000 ns * 400 MHz = 400 cycles
        assert_eq!(second - first, 400); // same delta, same elapsed guest time
    }

    /// PMCR.D (bit 3) divides the cycle counter by 64.
    #[test]
    fn pmccntr_stops_while_the_guest_sleeps_in_wfi() {
        let mut c = Cp15::new(ID);
        c.access(&mcr(0, 9, 12, 0), 1, 0); // PMCR.E
        c.access(&mcr(0, 9, 12, 1), 1 << 31, 0); // PMCNTENSET[31]
        c.pmu_sleep(1_000); // 1 us busy, then WFI
        c.pmu_wake(1_001_000); // 1 ms asleep
        let v = c.access(&mrc(0, 9, 13, 0), 0, 1_002_000).1; // 1 us busy again
        assert_eq!(v, 800, "only the 2 us awake count at 400 MHz");
    }

    #[test]
    fn pmccntr_honours_the_divider() {
        let mut c = Cp15::new(ID);
        c.access(&mcr(0, 9, 12, 0), 1 | 1 << 3, 0); // E and D
        c.access(&mcr(0, 9, 12, 1), 1 << 31, 0);
        let v = c.access(&mrc(0, 9, 13, 0), 0, 64_000).1; // 64000 ns -> 25600 cycles
        assert_eq!(v, 25_600 / 64);
    }

    /// PMCR.C (bit 2) resets PMCCNTR to 0 without touching E or D.
    #[test]
    fn pmcr_c_resets_the_cycle_counter() {
        let mut c = Cp15::new(ID);
        c.access(&mcr(0, 9, 12, 0), 1, 0);
        c.access(&mcr(0, 9, 12, 1), 1 << 31, 0);
        assert_ne!(c.access(&mrc(0, 9, 13, 0), 0, 10_000).1, 0);
        c.access(&mcr(0, 9, 12, 0), 1 | 1 << 2, 10_000); // E still set, C pulsed
        assert_eq!(c.access(&mrc(0, 9, 13, 0), 0, 10_000).1, 0);
        // Still enabled afterwards: counting resumes from the reset value.
        assert_eq!(c.access(&mrc(0, 9, 13, 0), 0, 11_000).1, 400);
    }

    /// With PMCR.E clear, or the cycle counter not enabled in
    /// PMCNTENSET, PMCCNTR must not move - either on its own is enough
    /// to hold it, and both are needed to let it run.
    #[test]
    fn disabled_counter_holds() {
        // Enabled in PMCNTENSET, but PMCR.E clear.
        let mut e_clear = Cp15::new(ID);
        e_clear.access(&mcr(0, 9, 12, 1), 1 << 31, 0);
        assert_eq!(e_clear.access(&mrc(0, 9, 13, 0), 0, 1_000_000).1, 0);

        // PMCR.E set, but never enabled in PMCNTENSET.
        let mut unset = Cp15::new(ID);
        unset.access(&mcr(0, 9, 12, 0), 1, 0);
        assert_eq!(unset.access(&mrc(0, 9, 13, 0), 0, 1_000_000).1, 0);
    }

    /// A 32-bit wrap during the measured interval must latch PMOVSR[31],
    /// which a write of that same bit then clears.
    #[test]
    fn overflow_sets_and_clears_pmovsr() {
        let mut c = Cp15::new(ID);
        c.access(&mcr(0, 9, 12, 0), 1, 0);
        c.access(&mcr(0, 9, 12, 1), 1 << 31, 0);
        assert_eq!(c.access(&mrc(0, 9, 12, 3), 0, 0).1, 0);
        // 2^32 cycles at 400 MHz is 2^32 / 400e6 s; go well past it.
        let wrap_ns = (1u64 << 32) * 1_000_000_000 / 400_000_000 + 1;
        assert_eq!(c.access(&mrc(0, 9, 12, 3), 0, wrap_ns).1, 1 << 31);
        c.access(&mcr(0, 9, 12, 3), 1 << 31, wrap_ns);
        assert_eq!(c.access(&mrc(0, 9, 12, 3), 0, wrap_ns).1, 0);
    }

    /// No event counters are modelled: PMSELR, PMXEVTYPER and PMXEVCNTR
    /// read 0, handled rather than logged as unknown.
    #[test]
    fn event_counter_registers_are_raz() {
        let mut c = Cp15::new(ID);
        assert_eq!(c.access(&mrc(0, 9, 12, 5), 0, 0), (Outcome::Handled, 0));
        assert_eq!(c.access(&mrc(0, 9, 13, 1), 0, 0), (Outcome::Handled, 0));
        assert_eq!(c.access(&mrc(0, 9, 13, 2), 0, 0), (Outcome::Handled, 0));
        assert_eq!(c.access(&mrc(0, 9, 14, 1), 0, 0), (Outcome::Handled, 0));
        assert_eq!(c.access(&mrc(0, 9, 14, 2), 0, 0), (Outcome::Handled, 0));
    }

    /// PMUSERENR shadows what was written.
    #[test]
    fn pmuserenr_is_a_shadow() {
        let mut c = Cp15::new(ID);
        c.access(&mcr(0, 9, 14, 0), 1, 0);
        assert_eq!(c.access(&mrc(0, 9, 14, 0), 0, 0), (Outcome::Handled, 1));
    }

    /// No PMU register covered above is ever Unknown; a register this
    /// model does not cover (PMSWINC, PMCEID0/1, PMOVSSET) still is, same
    /// as before this change.
    #[test]
    fn no_unknown_outcome_for_modelled_pmu_registers() {
        let mut c = Cp15::new(ID);
        for &(crm, opc2) in &[(12, 0), (12, 1), (12, 2), (12, 3), (12, 5), (13, 0), (13, 1), (13, 2), (14, 0), (14, 1), (14, 2)] {
            assert_eq!(c.access(&mrc(0, 9, crm, opc2), 0, 0).0, Outcome::Handled, "c9 c{crm} {opc2}");
        }
        assert_eq!(c.access(&mrc(0, 9, 12, 4), 0, 0).0, Outcome::Unknown); // PMSWINC, not modelled
        assert_eq!(c.access(&mrc(0, 9, 14, 3), 0, 0).0, Outcome::Unknown); // PMOVSSET, not modelled
    }
}
