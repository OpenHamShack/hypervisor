//! Read-only owner-core MMIO census for a standalone QEMU image. No models,
//! guards or guest RAM are modified. CPU counts exclude DMA bus transactions.
use super::*;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

#[cfg(any(
    feature = "picked",
    feature = "card",
    feature = "picker",
    feature = "netboot",
    feature = "sd-image"
))]
compile_error!("ic9700-stockdiff requires a standalone diagnostic image");

#[derive(Clone, Copy)]
struct Row {
    address: u32,
    size: u8,
    reads: u64,
    writes: u64,
    changes: u64,
    last: u32,
    first_ns: u64,
    last_ns: u64,
    pc: u32,
}
const ZERO: Row = Row {
    address: 0,
    size: 0,
    reads: 0,
    writes: 0,
    changes: 0,
    last: 0,
    first_ns: 0,
    last_ns: 0,
    pc: 0,
};
static mut ROWS: [Row; 4096] = [ZERO; 4096];
static mut USED: usize = 0;
static TIME: AtomicU64 = AtomicU64::new(0);

pub fn context(ns: u64) {
    TIME.store(ns, Relaxed);
}
pub fn wire(id: u64) {
    println!("stockdiff-wire: {id} {}", TIME.load(Relaxed));
}
pub fn access(ns: u64, pc: u32, address: u32, size: u8, write: bool, value: u32) {
    context(ns);
    // Exclude GIC/boot-flash polling: these are not requested peripherals.
    if !(0x04000000..0x08000020).contains(&address)
        && !(0xe8000000..0xf0000000).contains(&address)
        && !(0xfcfe0000..0xfd000000).contains(&address)
    {
        return;
    }
    let rows = unsafe { &mut *(&raw mut ROWS) };
    let used = unsafe { &mut *(&raw mut USED) };
    let mut slot = (((address >> 1) ^ (address >> 13)) as usize + size as usize) % rows.len();
    let first = slot;
    loop {
        if rows[slot].size == 0 {
            assert!(*used < rows.len(), "stockdiff census overflow");
            *used += 1;
            rows[slot] = Row {
                address,
                size,
                first_ns: ns,
                ..ZERO
            };
            break;
        }
        if rows[slot].address == address && rows[slot].size == size {
            break;
        }
        slot = (slot + 1) % rows.len();
        assert_ne!(slot, first, "stockdiff census overflow");
    }
    let r = &mut rows[slot];
    if write {
        r.writes += 1;
    } else {
        r.reads += 1;
    }
    if r.reads + r.writes > 1 && value != r.last {
        r.changes += 1;
    }
    r.last = value;
    r.last_ns = ns;
    r.pc = pc;
}
pub fn dump(vm: &mut Vm) {
    vm.clock.pause(now());
    let ns = guest_ns(vm, now());
    println!("stockdiff-begin: {ns}");
    let rows = unsafe { &*(&raw const ROWS) };
    for r in rows.iter().filter(|r| r.size != 0) {
        println!(
            "stockdiff-row: {:08x} {} {} {} {} {:08x} {} {} {:08x}",
            r.address, r.size, r.reads, r.writes, r.changes, r.last, r.first_ns, r.last_ns, r.pc
        );
    }
    let s = &vm.board.stats;
    println!(
        "stockdiff-links: {} {} {} {} {} {}",
        s.fp_from_cpu,
        s.fp_to_cpu,
        s.sub_from_cpu,
        s.sub_to_cpu,
        s.port10_words,
        vm.board.parts.fpga.parameters.commits
    );
    println!("stockdiff-end: {ns}");
    vm.clock.resume(now());
    arm_timer(vm);
}
