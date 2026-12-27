//! TEST ONLY (test-ramfill, IC-9700): which internal-RAM pages the stock
//! firmware never writes (Q5 of the cold-boot plan, 24 Dec 2026).
//!
//! A V1 SD-boot loader keeps its "two watchdog resets, give up" guard in
//! internal RAM, because a WDT reset also resets the BSC and SDRAM is then
//! unrefreshed until MAIN sets it up again. The guard must sit where
//! neither Icom's bootstrap, its RAM loader nor MAIN ever stores, or stock
//! itself would clear or corrupt it between the two resets.
//!
//! Before the first guest instruction every word of the 10 MiB is set to a
//! value derived from its own address (so a copy of the pattern from one
//! place to another does not read as untouched); at the end of the run the
//! report lists the 4 KiB pages still holding it, as ranges. A page listed
//! is one this run never wrote; only the intersection of several runs, and
//! then the radio, can call it free. The real RAM powers up with noise, not
//! zeros, so a fill is also nearer the radio than QEMU's zeroed RAM.
use super::*;

const PAGE: usize = 4096;

fn pattern(addr: u32) -> u32 {
    addr ^ 0x5aa5_c33c
}

/// Fill the guest's internal RAM (at host PA `pa`). Words hv has already
/// put there are left alone and counted, so the fill can never corrupt
/// something the host loaded.
pub fn fill(pa: u64, size: usize) {
    let words = unsafe { core::slice::from_raw_parts_mut(pa as *mut u32, size / 4) };
    let mut kept = 0usize;
    for (i, w) in words.iter_mut().enumerate() {
        if *w != 0 { kept += 1; continue; }
        *w = pattern(rza1::map::RAM_BASE + (i * 4) as u32);
    }
    arch::dc_civac_range(pa, size as u64);
    println!("icom-hv: ramfill: internal RAM filled with its address pattern ({kept} words already set were kept)");
}

pub fn report(pa: u64, size: usize) {
    arch::dc_civac_range(pa, size as u64);
    let words = unsafe { core::slice::from_raw_parts(pa as *const u32, size / 4) };
    let untouched = |p: usize| (p * PAGE / 4..(p + 1) * PAGE / 4)
        .all(|i| words[i] == pattern(rza1::map::RAM_BASE + (i * 4) as u32));
    let pages = size / PAGE;
    let (mut n, mut start, mut total) = (0usize, None, 0usize);
    let mut line = heapless_line();
    let flush = |l: &mut Line, a: usize, b: usize| {
        use core::fmt::Write;
        let _ = write!(l, " {:08x}-{:08x}", rza1::map::RAM_BASE as usize + a * PAGE, rza1::map::RAM_BASE as usize + b * PAGE);
        if l.len >= 90 { println!("icom-hv: ramfill: untouched{}", l.as_str()); l.clear(); }
    };
    for p in 0..=pages {
        let u = p < pages && untouched(p);
        match (u, start) {
            (true, None) => start = Some(p),
            (false, Some(s)) => { flush(&mut line, s, p); total += p - s; n += 1; start = None; }
            _ => {}
        }
    }
    if line.len > 0 { println!("icom-hv: ramfill: untouched{}", line.as_str()); }
    println!("icom-hv: ramfill: {total} of {pages} pages never written, in {n} ranges");
}
