//! TEST ONLY (fw_try --test-handover-census): every register of the silicon
//! census (the replacement firmware's IC-9700 port's O9CENSUS 1, 3,101 readable rows of 5,390) as
//! hv holds it at the instant the SD hook jumps into the card image, as
//! `hc:` lines for tools/handover_census.py to hold against the radio's.
//!
//! Why (gap 18, 15 Dec 2026): a FreeRTOS port's front-panel input worked
//! after the warm hand-over under hv and not on the IC-9700. Its BOOT read
//! the census at its own entry on the radio (stock E1.50, the hook, the
//! hook's quiesce, nothing of its own yet), so the question "what does hv
//! hand over that silicon does not" has an answer register by register.
//!
//! When. The hook runs only from its gap in E1.50's image
//! (ic9700::ohs::HOOK_GAP); once an exit has seen it there holding the CPU
//! (`exit`), the first exit of any kind from the card image's own code (it
//! links at 0x20005000, below the gap) with the hand-over block sealed is
//! the snapshot. Every MMIO access traps, so up to that
//! exit the image cannot have changed a register hv models: this is the
//! state the image's first instruction met, bar what devices did on their
//! own in between (counters, timers - the diff's "volatile" rows).
//!
//! Without side effects: rza1::Soc::peek, which refuses what it cannot read
//! harmlessly (FIFO data, acknowledges, read-to-clear status, and devices
//! whose read path has not been audited); a refusal prints its reason. With
//! the GIC-400's GICV as the guest's CPU interface (the Pi, and QEMU's
//! default build) the GICC rows come from GICV's passive registers instead,
//! in the PL390's layout (GICV_CTLR bit 0 is ICCICR's enable).
//!
//! Lines (index = census row, CPU n = O9CENSUS's CPU order):
//!   hc: B pc cpsr ns          the snapshot's moment
//!   hc: C n value             CPSR, SCTLR, ACTLR, TTBR0, TTBR1, TTBCR, DACR, VBAR
//!   hc: R index value         one register
//!   hc: X index reason        one register hv will not read
//!   hc: E lines               the end
use super::*;

mod table {
    include!("handover_census_table.rs");
}
use table::REGS;

const N: usize = REGS.len();
/// The card image's own code (ohs9700 and Open 9700 both link at
/// 0x20005000), below the hook's gap in E1.50's .data load image.
const IMAGE: core::ops::Range<u32> = 0x2000_0000..radio::ohs::HOOK_GAP.start;

static mut STATE: u8 = 0; // 0 waiting for the hook, 1 hook seen, 2 taken
static mut VALUES: [u32; N] = [0; N];
static mut WHY: [&str; N] = [""; N];
static mut CPU: [u32; 8] = [0; 8];
static mut GICV: [(u16, u32); 5] = [(0, 0); 5];
static mut GICV_N: usize = 0;
static mut DRAIN: usize = 0;
static mut LAST_DRAIN: u64 = 0;

pub fn install() {
    println!("hc: armed schema={:08x} rows={} readable={N}", table::SCHEMA, table::ROWS);
}

/// At every exit, before anything else in it. Stock also calls into the
/// gap early in its start-up (the hook's EXIT-key check, which returns), so
/// "the hook has the CPU" is ic9700::ohs's own test - in the gap, IRQs
/// masked, the block's magic written - and the jump is confirmed by the
/// block being sealed when the image's first exit comes; if it is not, the
/// hook declined and returned to stock, and the watch starts again.
pub fn exit(vm: &mut Vm, f: &Frame) {
    use radio::ohs::{HANDOVER_BLOCK, HANDOVER_SPACE, HOOK_GAP, MAGIC};
    let (pc, cpsr) = (f.pc(), f.spsr as u32);
    unsafe {
        match STATE {
            0 if HOOK_GAP.contains(&pc) && cpsr & 1 << 7 != 0 => {
                let mut magic = [0u8; 8];
                if guest_ram().read(HANDOVER_BLOCK, &mut magic).is_ok() && magic == MAGIC {
                    STATE = 1;
                    println!("hc: hook pc={pc:08x} cpsr={cpsr:08x}");
                }
            }
            1 if IMAGE.contains(&pc) => {
                let mut block = [0u8; HANDOVER_SPACE];
                if guest_ram().read(HANDOVER_BLOCK, &mut block).is_ok() && radio::ohs::sealed(&block) {
                    STATE = 2;
                    println!("hc: B pc={pc:08x} cpsr={cpsr:08x} ns={}", guest_ns(vm, now()));
                    snapshot(vm, f);
                } else {
                    STATE = 0;
                    println!("hc: back to stock at pc={pc:08x} (block not sealed)");
                }
            }
            _ => {}
        }
    }
}

fn snapshot(vm: &mut Vm, f: &Frame) {
    let ctx = Ctx { now_ns: guest_ns(vm, now()) };
    let cpu = [f.spsr as u32, arch::sctlr_el1() as u32, vm.cp15.actlr(), arch::ttbr0_el1() as u32,
               arch::ttbr1_el1() as u32, arch::tcr_el1() as u32, arch::dacr32_el2() as u32, arch::vbar_el1() as u32];
    let soc = &mut vm.board.soc;
    unsafe {
        CPU = cpu;
        for (k, &(_, addr, width)) in REGS.iter().enumerate() {
            match soc.peek(&ctx, addr, width) {
                Ok(v) => { VALUES[k] = v; WHY[k] = ""; }
                Err(e) => WHY[k] = e,
            }
        }
    }
    // The GIC-400's virtual CPU interface: passive registers only (never
    // GICV_IAR), onto the census rows of ICCICR, ICCPMR, ICCBPR, ICCRPR and
    // ICCHPIR (ICCABPR has no passive GICV reading here: refused).
    #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
    {
        let [ctlr, pmr, bpr, rpr, hppir, _hcr, _apr] = host::gic::Gich::diagnostic();
        let gicc = rza1::map::GIC_CPU_BASE;
        let row = |o: u32| REGS.iter().find(|r| r.1 == gicc + o).map(|r| r.0);
        let mut n = 0;
        for (o, v) in [(0x00, ctlr & 1), (0x04, pmr), (0x08, bpr), (0x14, rpr), (0x18, hppir)] {
            if let Some(i) = row(o) {
                unsafe { GICV[n] = (i, v); }
                n += 1;
            }
        }
        unsafe { GICV_N = n; }
    }
}

/// A few dozen lines per 50 ms of host time; netlink's service pass calls it.
pub fn poll() {
    #[cfg(feature = "qemu-sd")] const LINES: usize = 128;
    #[cfg(not(feature = "qemu-sd"))] const LINES: usize = 24;
    let t = now();
    unsafe {
        if STATE != 2 || DRAIN > N + 9 || t.wrapping_sub(LAST_DRAIN) < arch::cntfrq_el0() / 20 { return; }
        LAST_DRAIN = t;
        for _ in 0..LINES {
            let d = DRAIN;
            DRAIN += 1;
            if d < 8 {
                println!("hc: C {d} {:08x}", CPU[d]);
            } else if d < 8 + N {
                let k = d - 8;
                let (i, _, _) = REGS[k];
                match (&*(&raw const GICV))[..GICV_N].iter().find(|g| g.0 == i) {
                    Some(&(_, v)) => println!("hc: R {i} {v:08x} gicv"),
                    None if WHY[k].is_empty() => println!("hc: R {i} {:08x}", VALUES[k]),
                    None => println!("hc: X {i} {}", WHY[k]),
                }
            } else if d == 8 + N {
                println!("hc: E {}", 8 + N);
            } else {
                return;
            }
        }
    }
}
