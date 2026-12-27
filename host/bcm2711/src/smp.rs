//! Starting another core at EL2, beside the guest on core 0: the
//! renderer's (V3D 4.2, gfx42) on core 1, and whatever else later.
//!
//! The Zero's mechanism, unchanged: the Pi 4 firmware's Arm stub parks
//! cores 1-3 at EL2 with their MMUs off, each waiting in WFE for an
//! address in its spin-table slot at 0xd8 + 8 x core. That this stub uses
//! the same table is not in a public document; the sibling kernel proved it on
//! this board (bsp/pi400/src/spin.rs, "cores online: 4"). `start` writes
//! the slot and wakes it.
//!
//! A started core stays at EL2, takes no interrupts (DAIF masked; it
//! polls), has its own stack and vectors, and shares core 0's EL2 page
//! tables read-only by the same TTBR0/MAIR/TCR/SCTLR, so both cores see
//! one memory map with one set of attributes (memmap.rs) - bcm2710::smp's
//! reasoning, which this file repeats in code because the two host crates
//! are never linked together.
//!
//! What differs on the Pi 400: its GIC. A started core never touches the
//! GIC-400's banked CPU interface or its own PPIs, so core 0's EL2 timer
//! and the guest's list registers (gic.rs) are core 0's alone.

#[repr(C)]
#[derive(Clone, Copy)]
struct Start {
    ttbr: u64,
    mair: u64,
    tcr: u64,
    sctlr: u64,
    sp: u64,
    vbar: u64,
    entry: u64,
    arg: u64,
}

/// What each core loads on its way in, read with its MMU and caches off:
/// `start` cleans its entry to memory first.
#[unsafe(no_mangle)]
static mut SECONDARY_START: [Start; 4] = [Start { ttbr: 0, mair: 0, tcr: 0, sctlr: 0, sp: 0, vbar: 0, entry: 0, arg: 0 }; 4];

#[cfg(target_arch = "aarch64")]
const SPIN_TABLE: usize = 0xd8;

#[cfg(target_arch = "aarch64")]
core::arch::global_asm!(
    r#"
.section .text.secondary, "ax"
.balign 8
.global secondary_entry
secondary_entry:
    msr     daifset, #0xf
    mrs     x19, mpidr_el1
    and     x19, x19, #3
    ldr     x20, =SECONDARY_START
    add     x20, x20, x19, lsl #6
    ldp     x0, x1, [x20]
    ldp     x2, x3, [x20, #16]
    ldp     x4, x5, [x20, #32]
    ldp     x6, x7, [x20, #48]
    msr     vbar_el2, x5
    msr     mair_el2, x1
    msr     tcr_el2, x2
    msr     ttbr0_el2, x0
    dsb     sy
    tlbi    alle2
    ic      iallu
    dsb     sy
    isb
    msr     sctlr_el2, x3
    isb
    mov     sp, x4
    mov     x0, x7
    blr     x6
1:  wfe
    b       1b

// A started core's vectors: every exception is a fault (it takes no
// interrupts), reported and parked. The guest on core 0 runs on.
.macro SVEC kind
    .balign 0x80
    mov     x0, #\kind
    b       secondary_trap
.endm
.balign 0x800
.global secondary_vectors
secondary_vectors:
    SVEC 0
    SVEC 1
    SVEC 2
    SVEC 3
    SVEC 4
    SVEC 5
    SVEC 6
    SVEC 7
    SVEC 8
    SVEC 9
    SVEC 10
    SVEC 11
    SVEC 12
    SVEC 13
    SVEC 14
    SVEC 15
secondary_trap:
    mrs     x1, esr_el2
    mrs     x2, elr_el2
    mrs     x3, far_el2
    bl      secondary_fault
2:  wfe
    b       2b
"#
);

#[cfg(target_arch = "aarch64")]
unsafe extern "C" {
    fn secondary_entry();
    static secondary_vectors: u8;
}

/// What a started core runs: it gets `arg` and never returns.
pub type Entry = extern "C" fn(u64) -> !;

#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    /// Not a core the spin table has a slot for (1-3).
    NoSuchCore,
    /// Its slot is not zero: it was released already (or never parked).
    NotParked,
}

/// Release `core` (1-3) into `entry(arg)` at EL2, on the stack whose top
/// is `stack_top` (16-byte aligned), with the calling core's EL2
/// translation regime. Call with the MMU on.
///
/// # Safety
/// `stack_top` must be the top of memory nothing else uses, and `entry`
/// must keep to what core 1 may touch (module docs).
#[cfg(target_arch = "aarch64")]
pub unsafe fn start(core: usize, stack_top: usize, entry: Entry, arg: u64) -> Result<(), Error> {
    if !(1..=3).contains(&core) {
        return Err(Error::NoSuchCore);
    }
    let slot = SPIN_TABLE + 8 * core;
    // The parked core reads the slot with its caches off: so do we.
    civac(slot);
    if unsafe { (slot as *const u64).read_volatile() } != 0 {
        return Err(Error::NotParked);
    }
    let rd = |r: &str| -> u64 {
        let v: u64;
        match r {
            "ttbr" => unsafe { core::arch::asm!("mrs {}, ttbr0_el2", out(reg) v) },
            "mair" => unsafe { core::arch::asm!("mrs {}, mair_el2", out(reg) v) },
            "tcr" => unsafe { core::arch::asm!("mrs {}, tcr_el2", out(reg) v) },
            _ => unsafe { core::arch::asm!("mrs {}, sctlr_el2", out(reg) v) },
        }
        v
    };
    let s = Start {
        ttbr: rd("ttbr"),
        mair: rd("mair"),
        tcr: rd("tcr"),
        sctlr: rd("sctlr"),
        sp: stack_top as u64,
        vbar: (&raw const secondary_vectors) as u64,
        entry: entry as usize as u64,
        arg,
    };
    let at = unsafe { (&raw mut SECONDARY_START).cast::<Start>().add(core) };
    unsafe { at.write_volatile(s) };
    civac(at as usize);
    civac(at as usize + 63);
    // The page tables were written through core 0's cache. The new core
    // turns M and C on together, so its walks are cacheable and coherent
    // from the first; cleaning the tables to memory as well costs
    // nothing and does not depend on that reading of the architecture.
    clean_tables(s.ttbr as usize & !0xfff);
    unsafe {
        (slot as *mut u64).write_volatile(secondary_entry as *const () as usize as u64);
        core::arch::asm!("dsb sy");
    }
    civac(slot);
    unsafe { core::arch::asm!("dsb sy", "sev") };
    Ok(())
}











/// Clean a 4 KB level-1 table and every level-2 table it points to.
#[cfg(target_arch = "aarch64")]
fn clean_tables(l1: usize) {
    for i in 0..512 {
        let d = unsafe { (l1 as *const u64).add(i).read_volatile() };
        if d & 3 == 3 {
            let l2 = (d & 0x0000_ffff_ffff_f000) as usize;
            for line in (0..4096).step_by(64) {
                civac(l2 + line);
            }
        }
    }
    for line in (0..4096).step_by(64) {
        civac(l1 + line);
    }
}

#[cfg(target_arch = "aarch64")]
fn civac(a: usize) {
    unsafe { core::arch::asm!("dc civac, {}", "dsb sy", in(reg) a) };
}

/// Which core this is.
pub fn core_id() -> usize {
    #[cfg(target_arch = "aarch64")]
    {
        let v: u64;
        // nomem: physical core identity is fixed and independent of memory.
        unsafe { core::arch::asm!("mrs {}, mpidr_el1", out(reg) v, options(nomem, nostack)) };
        (v & 3) as usize
    }
    #[cfg(not(target_arch = "aarch64"))]
    0
}

/// A started core's exception: said once on the console, then it parks.
/// The guest's core is not involved, and the watchdog is core 0's, so the
/// run goes on without the renderer.
#[cfg(target_arch = "aarch64")]
#[unsafe(no_mangle)]
extern "C" fn secondary_fault(kind: u64, esr: u64, elr: u64, far: u64) -> ! {
    crate::uart::print_line(format_args!(
        "core {}: exception {kind} (ESR {esr:#x} ELR {elr:#x} FAR {far:#x}); parked, the guest runs on",
        core_id()
    ));
    loop {
        unsafe { core::arch::asm!("wfe") };
    }
}
