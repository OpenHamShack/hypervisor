//! CP15, the system control coprocessor, as a Cortex-A9 presents it (DDI
//! 0406C B4.1, Cortex-A9 TRM chapter 4).
//!
//! What the firmware uses is in notes/cp15-scan.md: SCTLR, CPACR, the
//! translation registers, fault status/address, VBAR, CONTEXTIDR, the cache
//! identification trio and maintenance. Cache and branch-predictor
//! maintenance do nothing because there are no caches here; TLB maintenance
//! empties the translation cache. The identification values are public
//! fields so a comparison run can match another engine's choice exactly.
use crate::{Bus, Cpu};

pub struct Cp15 {
    pub midr: u32,
    pub ctr: u32,
    pub mpidr: u32,
    /// CCSIDR for CSSELR 0 (L1 data) and 1 (L1 instruction).
    pub ccsidr: [u32; 2],
    pub clidr: u32,
    pub id_pfr: [u32; 2],
    pub id_dfr0: u32,
    pub id_mmfr: [u32; 4],
    pub id_isar: [u32; 6],
    pub cbar: u32,
    pub sctlr: u32,
    pub actlr: u32,
    pub cpacr: u32,
    pub scr: u32,
    pub sder: u32,
    pub nsacr: u32,
    pub ttbr0: u32,
    pub ttbr1: u32,
    pub ttbcr: u32,
    pub dacr: u32,
    pub dfsr: u32,
    pub ifsr: u32,
    pub adfsr: u32,
    pub aifsr: u32,
    pub dfar: u32,
    pub ifar: u32,
    pub par: u32,
    pub prrr: u32,
    pub nmrr: u32,
    pub vbar: u32,
    pub mvbar: u32,
    pub fcseidr: u32,
    pub contextidr: u32,
    pub tpidr: [u32; 3],
    pub csselr: u32,
    /// A9 c15 power control and diagnostic registers: stored, no effect.
    pub c15: [u32; 4],
}

impl Default for Cp15 {
    fn default() -> Self {
        Self::new()
    }
}

impl Cp15 {
    /// Cortex-A9 r3p0 out of reset, with the RZ/A1's 32 KiB L1 caches.
    pub fn new() -> Self {
        Self {
            midr: 0x413f_c090,
            ctr: 0x8333_8003,
            mpidr: 0x8000_0000,
            ccsidr: [0xe01f_e019, 0x201f_e019],
            clidr: 0x0920_0003,
            id_pfr: [0x0000_1231, 0x0000_0011],
            id_dfr0: 0x0001_0444,
            id_mmfr: [0x0010_0103, 0x2000_0000, 0x0123_0000, 0x0010_2111],
            id_isar: [0x0010_1111, 0x1311_2111, 0x2123_2041, 0x1111_2131, 0x0001_1142, 0],
            cbar: 0,
            sctlr: 0x00c5_0078,
            actlr: 0,
            cpacr: 0,
            scr: 0,
            sder: 0,
            nsacr: 0,
            ttbr0: 0,
            ttbr1: 0,
            ttbcr: 0,
            dacr: 0,
            dfsr: 0,
            ifsr: 0,
            adfsr: 0,
            aifsr: 0,
            dfar: 0,
            ifar: 0,
            par: 0,
            prrr: 0x0009_8aa4,
            nmrr: 0x44e0_48e0,
            vbar: 0,
            mvbar: 0,
            fcseidr: 0,
            contextidr: 0,
            tpidr: [0; 3],
            csselr: 0,
            c15: [0; 4],
        }
    }
}

/// The register a coprocessor access names: (opc1, CRn, CRm, opc2).
#[derive(Clone, Copy)]
pub(crate) struct Sel {
    pub opc1: u32,
    pub crn: u32,
    pub crm: u32,
    pub opc2: u32,
}

impl Cpu {
    /// MRC p15. `None` is UNDEFINED.
    pub(crate) fn cp15_read(&mut self, s: Sel) -> Option<u32> {
        let c = &self.cp15;
        let user = !self.privileged();
        let v = match (s.opc1, s.crn, s.crm, s.opc2) {
            (0, 13, 0, 2) => c.tpidr[0],
            (0, 13, 0, 3) => c.tpidr[1],
            _ if user => return None,
            (0, 0, 0, 0) | (0, 0, 0, 4) | (0, 0, 0, 7) => c.midr,
            (0, 0, 0, 1) => c.ctr,
            (0, 0, 0, 2) | (0, 0, 0, 3) | (0, 0, 0, 6) => 0,
            (0, 0, 0, 5) => c.mpidr,
            (0, 0, 1, 0) => c.id_pfr[0],
            (0, 0, 1, 1) => c.id_pfr[1],
            (0, 0, 1, 2) => c.id_dfr0,
            (0, 0, 1, 3) => 0,
            (0, 0, 1, n @ 4..=7) => c.id_mmfr[n as usize - 4],
            (0, 0, 2, n @ 0..=5) => c.id_isar[n as usize],
            (0, 0, 2, 6 | 7) => 0,
            (1, 0, 0, 0) => c.ccsidr[(c.csselr & 1) as usize],
            (1, 0, 0, 1) => c.clidr,
            (1, 0, 0, 7) => 0,
            (2, 0, 0, 0) => c.csselr,
            (0, 1, 0, 0) => c.sctlr,
            (0, 1, 0, 1) => c.actlr,
            (0, 1, 0, 2) => c.cpacr,
            (0, 1, 1, 0) => c.scr,
            (0, 1, 1, 1) => c.sder,
            (0, 1, 1, 2) => c.nsacr,
            (0, 2, 0, 0) => c.ttbr0,
            (0, 2, 0, 1) => c.ttbr1,
            (0, 2, 0, 2) => c.ttbcr,
            (0, 3, 0, 0) => c.dacr,
            (0, 5, 0, 0) => c.dfsr,
            (0, 5, 0, 1) => c.ifsr,
            (0, 5, 1, 0) => c.adfsr,
            (0, 5, 1, 1) => c.aifsr,
            (0, 6, 0, 0) => c.dfar,
            (0, 6, 0, 2) => c.ifar,
            (0, 7, 4, 0) => c.par,
            (0, 9, 12..=14, _) => 0,
            (0, 10, 0, _) => 0,
            (0, 10, 2, 0) => c.prrr,
            (0, 10, 2, 1) => c.nmrr,
            (0, 12, 0, 0) => c.vbar,
            (0, 12, 0, 1) => c.mvbar,
            // ISR: which of A/I/F are pending; the CPU cannot see the lines.
            (0, 12, 1, 0) => 0,
            (0, 13, 0, 0) => c.fcseidr,
            (0, 13, 0, 1) => c.contextidr,
            (0, 13, 0, 4) => c.tpidr[2],
            (4, 15, 0, 0) => c.cbar,
            (0, 15, 0, n @ 0..=3) => c.c15[n as usize],
            _ => return None,
        };
        Some(v)
    }

    /// MCR p15. `false` is UNDEFINED.
    pub(crate) fn cp15_write<B: Bus>(&mut self, bus: &mut B, s: Sel, v: u32) -> bool {
        let user = !self.privileged();
        let c = &mut self.cp15;
        match (s.opc1, s.crn, s.crm, s.opc2) {
            (0, 13, 0, 2) => c.tpidr[0] = v,
            // CP15ISB, CP15DSB, CP15DMB: User mode may use these.
            (0, 7, 5, 4) => self.block_exit = true,
            (0, 7, 10, 4) | (0, 7, 10, 5) => {}
            _ if user => return false,
            (2, 0, 0, 0) => c.csselr = v & 0xf,
            (0, 1, 0, 0) => {
                let old = c.sctlr;
                // Bits that read as fixed on an A9 keep their values.
                c.sctlr = v;
                if (old ^ v) & ((1 << 0) | (1 << 29) | (1 << 28)) != 0 {
                    self.flush_tlb();
                } else if old != v {
                    // Cache/alignment/control changes invalidate decoded
                    // code, but do not discard unchanged address translations.
                    self.invalidate_code();
                }
            }
            (0, 1, 0, 1) => c.actlr = v,
            (0, 1, 0, 2) => c.cpacr = v & 0xc0f0_0000,
            (0, 1, 1, 0) => c.scr = v,
            (0, 1, 1, 1) => c.sder = v,
            (0, 1, 1, 2) => c.nsacr = v,
            (0, 2, 0, 0) => {
                c.ttbr0 = v;
                self.flush_tlb();
            }
            (0, 2, 0, 1) => {
                c.ttbr1 = v;
                self.flush_tlb();
            }
            (0, 2, 0, 2) => {
                c.ttbcr = v & 0x37;
                self.flush_tlb();
            }
            (0, 3, 0, 0) => {
                c.dacr = v;
                self.flush_tlb();
            }
            (0, 5, 0, 0) => c.dfsr = v,
            (0, 5, 0, 1) => c.ifsr = v,
            (0, 5, 1, 0) => c.adfsr = v,
            (0, 5, 1, 1) => c.aifsr = v,
            (0, 6, 0, 0) => c.dfar = v,
            (0, 6, 0, 2) => c.ifar = v,
            (0, 7, 4, 0) => c.par = v,
            // Legacy CP15 wait for interrupt.
            (0, 7, 0, 4) => self.stop(crate::Step::Wait),
            // Conservative for both instruction and branch maintenance,
            // including the inner-shareable variants.
            (0, 7, 1, 0 | 6) | (0, 7, 5, 0 | 1 | 6 | 7) => self.invalidate_code(),
            (0, 7, 6, 1 | 2) => {}
            (0, 7, 10, 1 | 2) | (0, 7, 11, 1) | (0, 7, 14, 1 | 2) => {}
            (0, 7, 8, n @ 0..=3) => {
                let (write, user) = (n & 1 != 0, n & 2 != 0);
                self.cp15.par = match self.translate(bus, v, write, user) {
                    Ok(pa) => pa & 0xffff_f000,
                    Err(a) => ((a.fs & 0x400) >> 4) | ((a.fs & 0xf) << 1) | 1,
                };
            }
            (0, 8, 3 | 5 | 6 | 7, 0..=3) => self.flush_tlb(),
            (0, 9, 12..=14, _) => {}
            (0, 10, 0, _) => {}
            (0, 10, 2, 0) => c.prrr = v,
            (0, 10, 2, 1) => c.nmrr = v,
            (0, 12, 0, 0) => c.vbar = v & !0x1f,
            (0, 12, 0, 1) => c.mvbar = v & !0x1f,
            (0, 13, 0, 0) => {
                c.fcseidr = v;
                self.flush_tlb();
            }
            (0, 13, 0, 1) => {
                c.contextidr = v;
                self.flush_tlb();
            }
            (0, 13, 0, 3) => c.tpidr[1] = v,
            (0, 13, 0, 4) => c.tpidr[2] = v,
            (0, 15, 0, n @ 0..=3) => c.c15[n as usize] = v,
            _ => return false,
        }
        true
    }
}
