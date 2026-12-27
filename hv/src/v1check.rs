//! TEST ONLY (test-v1, IC-9700): the V1 SD-boot loader's hand-over to
//! stock, checked at the moment it happens.
//!
//! V1 (cold-boot plan, 24 Dec 2026) puts only a small OHS loader in slot
//! B. Icom's bootstrap and RAM loader are untouched and expand that loader
//! to 0x20005000 as they would any main image. On no card, a bad CRC, two
//! watchdog resets or any doubt, the OHS loader must itself expand stock
//! from slot A to 0x20005000 and jump to stock's reset at 0x20005060,
//! leaving the CPU as Icom's RAM loader would have. Stock's MAIN reset
//! trusts that state: it never sets the SVC stack (boot-handover.md, "MAIN
//! reset 20005060"), and it expects the MMU and caches off.
//!
//! The moment is caught without any breakpoint: with the instruction cache
//! off, hv makes every page written since its last fetch non-executable
//! (fetchcoh), so the first instruction fetched from the main page after
//! the loader rewrote it traps here. At that trap this prints the CPU state
//! and the CRC of slot A's length of RAM from 0x20005000; tools/v1_proofs.py
//! compares it with the stock decompressor's output for the same flash.
//! Observes only; the fetch is then retried as usual.
use super::*;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

/// The entry time of the boot last reported, so each boot (power-on or
/// watchdog restart, which sets a new `t_entry`) reports once.
static REPORTED: AtomicU64 = AtomicU64::new(u64::MAX);
static BOOTS: AtomicU64 = AtomicU64::new(0);
/// The entry time of the boot whose first main-page fetch has been seen.
static FIRST: AtomicU64 = AtomicU64::new(u64::MAX);

/// Stock's MAIN reset handler, the V1 loader's documented jump target.
pub const STOCK_RESET: u32 = 0x2000_5060;

pub fn exec_fault(vm: &Vm, f: &Frame, page: u32) {
    if page != radio::MAIN_ENTRY & !0xfff {
        return;
    }
    // Icom's loader's own jump lands here too, at 0x20005000, as the first
    // fetch of the boot (fetchcoh treats the page it just expanded as
    // written): that is the image starting, not a hand-over. Later
    // fetches elsewhere in the page (stock writing its own vectors, say)
    // are not one either; only an entry at one of the two places a loader
    // can enter stock counts, once per boot.
    let first = FIRST.swap(vm.t_entry, Relaxed) != vm.t_entry;
    if first && f.pc() == radio::MAIN_ENTRY {
        return;
    }
    if f.pc() != STOCK_RESET && f.pc() != radio::MAIN_ENTRY {
        return;
    }
    if REPORTED.swap(vm.t_entry, Relaxed) == vm.t_entry {
        return;
    }
    let boot = BOOTS.fetch_add(1, Relaxed) + 1;
    let ram_size = radio::SOC.ram_size as u64;
    arch::dc_civac_range(ram_pa(), ram_size);
    let ram = unsafe { core::slice::from_raw_parts(ram_pa() as *const u8, ram_size as usize) };
    let off = (radio::MAIN_ENTRY - rza1::map::RAM_BASE) as usize;
    let image = &ram[off..(off + vm.body_len as usize).min(ram.len())];
    let sctlr = arch::sctlr_el1();
    println!("icom-hv: v1: main page fetched again at PC {:#010x} (hand-over {boot}): CPSR {:#x} SCTLR {:#x} (M {} C {} I {} V {}) VBAR {:#x} sp_svc {:08x} lr_svc {:08x} r0-r3 {:08x} {:08x} {:08x} {:08x}",
             f.pc(), f.spsr, sctlr, sctlr & 1, (sctlr >> 2) & 1, (sctlr >> 12) & 1, (sctlr >> 13) & 1,
             arch::vbar_el1(), f.reg(19), f.reg(18), f.reg(0), f.reg(1), f.reg(2), f.reg(3));
    println!("icom-hv: v1: RAM from {:#010x}, slot A's {} bytes: CRC {:08x}",
             radio::MAIN_ENTRY, image.len(), crc32::update(0, image));
}
