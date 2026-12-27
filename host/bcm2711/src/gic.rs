//! The GIC-400: EL2's own interrupts at its physical CPU interface, and
//! the guest's interrupts through its virtualisation extensions.
//!
//! **Where it is.** The BCM2711 datasheet (6.5.1) puts the GIC-400 at
//! 0xFF84_0000 in low peripheral mode; the GIC-400 TRM's memory map puts
//! the distributor at +0x1000, the CPU interface at +0x2000, the virtual
//! interface control (GICH, this core's) at +0x4000 and the virtual CPU
//! interface (GICV) at +0x6000. The sibling kernel proved GICD and GICC on this
//! board (TYPER 0x466: 224 lines, four CPUs, security extensions);
//! GICH_VTR is printed at boot, which proves GICH.
//!
//! **Who owns what.**
//! - The distributor and the physical CPU interface are EL2's. Only two
//!   interrupts are ever enabled, both core 0's banked PPIs: 26, the EL2
//!   physical timer (CNTHP, our housekeeping and every device deadline),
//!   and 25, the virtualisation maintenance interrupt. HCR_EL2.IMO routes
//!   every physical IRQ to EL2, so the guest never sees either.
//! - The guest's own interrupt controller is a model (hv_core::vgic): its
//!   numbering is the RZ/A1H's, 587 IDs that mean nothing to this GIC, so
//!   its distributor page traps and is emulated as on the Zero.
//! - The guest's CPU interface page is GICV, mapped at stage 2 (hv), so
//!   its acknowledge, end-of-interrupt, mask and priority accesses run on
//!   the hardware with no trap. The model's pending interrupts reach GICV
//!   through the four list registers ([`ListRegs`], which implements
//!   hv_core::vgic::ListRegs over [`Gich`]).
//!
//! **Security.** zboot enters us at EL2 non-secure, after the firmware's
//! Arm stub has put every interrupt in group 1 (the sibling kernel's gic.rs: the
//! only combination that works, proven by its tick). So our writes of 1 to
//! GICD_CTLR and GICC_CTLR are the non-secure "enable group 1", and the
//! priorities we write are halved into the non-secure range; 0xa0 is a
//! middling priority either way, and a mask of 0xff admits it.
//!
//! Register offsets are the GICv2 architecture's (Arm IHI 0048B), which
//! the GIC-400 implements unchanged.

use crate::{rd, wr};

pub const GIC: usize = crate::LOCAL + 0x4_0000;
pub const GICD: usize = GIC + 0x1000;
pub const GICC: usize = GIC + 0x2000;
pub const GICH: usize = GIC + 0x4000;
pub const GICV: usize = GIC + 0x6000;

/// Core 0's PPIs we use (the GIC-400 TRM's fixed assignments).
pub const PPI_MAINTENANCE: u32 = 25;
pub const PPI_HYP_TIMER: u32 = 26;


const D_CTLR: usize = 0x000;
const D_TYPER: usize = 0x004;
const D_ISENABLER: usize = 0x100;
const D_IPRIORITYR: usize = 0x400;
const C_CTLR: usize = 0x00;
const C_PMR: usize = 0x04;
const C_BPR: usize = 0x08;
const C_IAR: usize = 0x0c;
const C_EOIR: usize = 0x10;
const C_IIDR: usize = 0xfc;

const PRIORITY: u8 = 0xa0;

/// The IDs EL2 enables at its core's banked registers: its two PPIs.
const OWN: [u32; 2] = [PPI_MAINTENANCE, PPI_HYP_TIMER];



/// Core 0's PPIs 25 and 26 on, the distributor and the physical CPU
/// interface open. The distributor may already be on (the firmware's
/// stub) and other cores' banked state is not ours to touch, so only our
/// two enable bits and priority bytes are written.
pub fn init_host() {
    for ppi in OWN {
        let at = GICD + D_IPRIORITYR + (ppi as usize & !3);
        let sh = (ppi % 4) * 8;
        wr(at, rd(at) & !(0xff << sh) | (PRIORITY as u32) << sh);
    }
    wr(GICD + D_ISENABLER, OWN.iter().fold(0, |m, &id| m | 1 << id));

    // Only this core's banked registers (IDs 0-31) belong to EL2.

    if rd(GICD + D_CTLR) & 1 == 0 {
        wr(GICD + D_CTLR, 1);
    }
    wr(GICC + C_PMR, 0xff);
    wr(GICC + C_BPR, 0);
    wr(GICC + C_CTLR, 1);
}

pub fn ack() -> u32 {
    rd(GICC + C_IAR)
}

pub fn eoi(iar: u32) {
    wr(GICC + C_EOIR, iar)
}

/// Host-only rendezvous for the paired radio CPUs. This physical SGI
/// never enters the modelled PL390 or the guest's virtual interrupt list.
pub fn enable_doorbell(id: u32) {
    assert!(id < 16);
    let at = GICD + D_IPRIORITYR + (id as usize & !3);
    let shift = (id % 4) * 8;
    wr(at, rd(at) & !(0xff << shift) | (PRIORITY as u32) << shift);
    wr(GICD + D_ISENABLER, 1 << id);
}
pub fn doorbell(core: u32, id: u32) {
    assert!(core < 4 && id < 16);
    wr(GICD + 0xf00, (1 << (16 + core)) | id);
}

// core's CPU interface as the park gave it.

/// GICD_TYPER and GICC_IIDR, for the boot banner.
pub fn ident() -> (u32, u32) {
    (rd(GICD + D_TYPER), rd(GICC + C_IIDR))
}

/// The virtual interface control registers (GICH_*), offsets from GICH.
pub mod gich {
    pub const HCR: usize = 0x00;
    pub const VTR: usize = 0x04;
    pub const VMCR: usize = 0x08;
    pub const MISR: usize = 0x10;
    pub const EISR0: usize = 0x20;
    pub const ELRSR0: usize = 0x30;
    pub const APR: usize = 0xf0;
    pub const LR0: usize = 0x100;

    /// GICH_HCR.En: the virtual CPU interface operates.
    pub const HCR_EN: u32 = 1 << 0;
    /// GICH_HCR.NPIE: maintenance interrupt while no list register holds
    /// a pending interrupt.
    pub const HCR_NPIE: u32 = 1 << 3;

    /// A list register's fields (IHI 0048B 5.3.6). Bit 31 HW (a physical
    /// interrupt behind it: never, ours are all models), bit 30 Grp1 (0:
    /// group 0, which the guest's "enable" bit, GICV_CTLR bit 0, governs -
    /// the PL390 has no groups and writes 1 to ICCICR), bits 29:28 state,
    /// 27:23 priority (the top five bits), 19 EOI (maintenance on EOI:
    /// unused, see hv_core::vgic), 12:10 the SGI's source CPU (0), 9:0 the
    /// virtual ID.
    pub const LR_PENDING: u32 = 1 << 28;
    pub const LR_ACTIVE: u32 = 1 << 29;

    pub const fn encode(id: u16, prio: u8, pending: bool, active: bool) -> u32 {
        (id as u32 & 0x3ff) | ((prio as u32 >> 3) << 23) | if pending { LR_PENDING } else { 0 } | if active { LR_ACTIVE } else { 0 }
    }

    /// (id, priority, pending, active).
    pub const fn decode(v: u32) -> (u16, u8, bool, bool) {
        ((v & 0x3ff) as u16, ((v >> 23 & 0x1f) << 3) as u8, v & LR_PENDING != 0, v & LR_ACTIVE != 0)
    }

    /// GICH_VTR: (list registers, priority bits).
    pub const fn vtr(v: u32) -> (usize, u32) {
        ((v & 0x3f) as usize + 1, (v >> 29) + 1)
    }
}

/// This core's virtual interface control block.
pub struct Gich;

impl Gich {
    /// The number of list registers and of virtual priority bits (GIC-400:
    /// 4 and 5).
    pub fn vtr() -> (usize, u32) {
        gich::vtr(rd(GICH + gich::VTR))
    }

    /// The virtual CPU interface on, every list register empty and the
    /// guest's view (GICH_VMCR, the active priorities) at reset: the guest
    /// programs GICV_CTLR and GICV_PMR itself, as it did the PL390's.
    pub fn reset() {
        let (n, _) = Self::vtr();
        for i in 0..n {
            wr(GICH + gich::LR0 + 4 * i, 0);
        }
        wr(GICH + gich::APR, 0);
        wr(GICH + gich::VMCR, 0);
        wr(GICH + gich::HCR, gich::HCR_EN);
    }

    pub fn lr(n: usize) -> u32 {
        rd(GICH + gich::LR0 + 4 * n)
    }

    pub fn set_lr(n: usize, v: u32) {
        wr(GICH + gich::LR0 + 4 * n, v)
    }

    pub fn set_hcr(v: u32) {
        wr(GICH + gich::HCR, v)
    }

    /// GICH_MISR, GICH_ELRSR0 and GICH_VMCR, for the report.
    pub fn status() -> (u32, u32, u32) {
        (rd(GICH + gich::MISR), rd(GICH + gich::ELRSR0), rd(GICH + gich::VMCR))
    }

    /// Passive, banked state on the calling core. Never read GICV_IAR:
    /// diagnosing a stalled guest must not acknowledge its interrupt.
    /// CTLR, PMR, BPR, running priority, highest pending ID, HCR, APR.
    pub fn diagnostic() -> [u32; 7] {
        [rd(GICV), rd(GICV + 4), rd(GICV + 8), rd(GICV + 0x14),
         rd(GICV + 0x18), rd(GICH + gich::HCR), rd(GICH + gich::APR)]
    }
}

/// The model's view of the list registers (hv_core::vgic::ListRegs) on
/// this GIC: one MMIO access per read or write, and GICH_HCR written only
/// when the refill request changes, since it is asked at every exit.
pub struct ListRegs {
    count: usize,
    npie: bool,
}

impl ListRegs {
    /// The virtual interface reset (`Gich::reset`) and its registers.
    pub fn take() -> ListRegs {
        Gich::reset();
        ListRegs { count: Gich::vtr().0, npie: false }
    }
}

impl hv_core::vgic::ListRegs for ListRegs {
    fn count(&self) -> usize {
        self.count
    }
    fn read(&mut self, n: usize) -> hv_core::vgic::Lr {
        let (id, prio, pending, active) = gich::decode(Gich::lr(n));
        hv_core::vgic::Lr { id, prio, pending, active }
    }
    fn write(&mut self, n: usize, lr: hv_core::vgic::Lr) {
        Gich::set_lr(n, gich::encode(lr.id, lr.prio, lr.pending, lr.active));
    }
    fn refill_when_drained(&mut self, on: bool) {
        if on != self.npie {
            self.npie = on;
            Gich::set_hcr(gich::HCR_EN | if on { gich::HCR_NPIE } else { 0 });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::gich::*;

    #[test]
    fn list_registers_round_trip_and_match_the_architecture() {
        // OSTM0's tick as the IC-7300 sets it up: ID 134, priority 0xf0.
        let v = encode(134, 0xf0, true, false);
        assert_eq!(v, 134 | (0x1e << 23) | (1 << 28));
        assert_eq!(decode(v), (134, 0xf0, true, false));
        assert_eq!(decode(encode(154, 0x10, true, true)), (154, 0x10, true, true));
        assert_eq!(v >> 30, 0, "group 0, no hardware interrupt behind it");
        // The priority's low three bits do not exist in five-bit hardware.
        assert_eq!(decode(encode(1, 0x17, false, true)).1, 0x10);
    }

    #[test]
    fn the_gic_400s_vtr() {
        // GICH_VTR on a GIC-400: five priority and preemption bits, four
        // list registers (ListRegs = 3).
        assert_eq!(vtr(0x9000_0003), (4, 5));
    }
}
