//! TEST ONLY (fw_try --test-giccsnap): the GIC CPU interface, the guest's
//! CP15/MMU state and stock's own translation of the GIC pages, at one
//! moment of guest time, as `gs:` lines.
//!
//! Why (15 Dec 2026): a FreeRTOS port handed over from stock reads ICCBPR
//! back as 3 after writing 0 on silicon. The register catalogue had no
//! GICC rows because QEMU's default hv build gives the guest the GIC-400's
//! GICV page untrapped; with `soft-vgic` every GICC access traps, so
//! regcat records stock's write sequence and this module can read the
//! model's CPU interface at stock idle. The emulator says nothing about
//! Secure versus Non-secure (hv's GIC has no Security Extensions and the
//! guest is Non-secure EL1 under QEMU); what it does give is what stock
//! writes, in which order, and the descriptor stock builds for 0xE8200000,
//! whose NS bit decides how a Secure-state A9 addresses the GIC on silicon.
//!
//! When: the first trapped store at or after ICOM_HV_GICC_AT_S seconds of
//! guest time (default 30 s, well past the main loop's start).
//!
//! Lines:
//!   gs: B ns pc cpsr
//!   gs: V group name addr value
//!   gs: E
use super::*;

const fn num_env(v: Option<&str>, default: u64) -> u64 {
    let Some(s) = v else { return default };
    let b = s.as_bytes();
    let mut i = 0; let mut n = 0u64;
    while i < b.len() { n = n * 10 + (b[i] - b'0') as u64; i += 1; }
    n
}
const AT_NS: u64 = num_env(option_env!("ICOM_HV_GICC_AT_S"), 30) * 1_000_000_000;
static mut DONE: bool = false;

pub fn install() {
    println!("gs: armed at {} s of guest time", AT_NS / 1_000_000_000);
}

fn v(group: &str, name: &str, addr: u32, val: Result<u32, &'static str>) {
    match val {
        Ok(x) => println!("gs: V {group} {name} {addr:08x} {x:08x}"),
        Err(e) => println!("gs: V {group} {name} {addr:08x} refused:{e}"),
    }
}

fn word(addr: u32) -> Result<u32, &'static str> {
    let mut b = [0u8; 4];
    guest_ram().read(addr, &mut b).map_err(|_| "not RAM")?;
    Ok(u32::from_le_bytes(b))
}

pub fn after_write(vm: &mut Vm, f: &Frame) {
    let ns = guest_ns(vm, now());
    if ns < AT_NS || unsafe { DONE } { return; }
    unsafe { DONE = true; }
    println!("gs: B {ns} pc={:08x} cpsr={:08x}", f.pc(), f.spsr as u32);
    let ctx = Ctx { now_ns: ns };
    let soc = &mut vm.board.soc;

    // The CPU interface, every register but the acknowledge (which would take an interrupt).
    let gc = rza1::map::GIC_CPU_BASE;
    for (o, name) in [(0x00, "ICCICR"), (0x04, "ICCPMR"), (0x08, "ICCBPR"), (0x14, "ICCRPR"),
                      (0x18, "ICCHPIR"), (0x1c, "ICCABPR"), (0xfc, "ICCIIDR")] {
        v("gicc", name, gc + o, soc.peek(&ctx, gc + o, 4));
    }
    let gd = rza1::map::GIC_DIST_BASE;
    for (o, name) in [(0x000, "ICDDCR"), (0x004, "ICDICTR"), (0x008, "ICDIIDR"), (0x080, "ICDISR0")] {
        v("gicd", name, gd + o, soc.peek(&ctx, gd + o, 4));
    }
    // Implemented priority bits: 0xFF into an unused SPI's priority byte
    // (ID 575, the last line; not enabled by stock), read back, restore.
    let id = 575u32;
    let a = gd + 0x400 + id;
    let old = soc.gic.dist_read(0x400 + id, 1);
    soc.gic.dist_write(0x400 + id, 1, 0xff);
    v("gicd", "ICDIPR[575]<-ff", a, Ok(soc.gic.dist_read(0x400 + id, 1)));
    soc.gic.dist_write(0x400 + id, 1, old);
    // The PL310's control and auxiliary control.
    let l2 = rza1::map::L2C_BASE;
    for (o, name) in [(0x000, "CACHE_ID"), (0x100, "CTRL"), (0x104, "AUX_CTRL")] {
        v("pl310", name, l2 + o, soc.peek(&ctx, l2 + o, 4));
    }

    // The guest's CP15 (AArch32 EL1 state as the EL1 registers hold it).
    let ttbr0 = arch::ttbr0_el1() as u32;
    let ttbcr = arch::tcr_el1() as u32;
    for (name, x) in [("SCTLR", arch::sctlr_el1() as u32), ("ACTLR(shadow)", vm.cp15.actlr()),
                      ("TTBR0", ttbr0), ("TTBR1", arch::ttbr1_el1() as u32), ("TTBCR", ttbcr),
                      ("DACR", arch::dacr32_el2() as u32), ("VBAR", arch::vbar_el1() as u32),
                      ("CONTEXTIDR", arch::contextidr_el1() as u32), ("PRRR", arch::mair_el1() as u32),
                      ("NMRR", (arch::mair_el1() >> 32) as u32), ("CPACR", arch::cpacr_el1() as u32)] {
        v("cp15", name, 0, Ok(x));
    }

    // Stock's first-level descriptors (short-descriptor format, TTBCR.N
    // assumed 0 as stock never writes TTBCR) for the GIC and neighbours.
    let base = ttbr0 & !0x3fff;
    for va in [0xe820_1000u32, 0xe820_2000, 0xe800_0000, 0xfcf0_0000, 0x3fff_f000, 0x2000_0000] {
        let l1a = base + (va >> 20) * 4;
        let d = word(l1a);
        v("tt", "L1", va, d);
        if let Ok(d) = d && d & 3 == 1 {
            let l2a = (d & !0x3ff) + ((va >> 12) & 0xff) * 4;
            v("tt", "L2", va, word(l2a));
        }
    }
    println!("gs: E");
}
