//! Data-cache maintenance for DMA buffers in cacheable RAM. The DWC2's
//! DMA is not coherent with the ARM's caches: a buffer is cleaned (and
//! invalidated) before the controller reads or writes it, and invalidated
//! again before the CPU reads what it wrote, so no line evicted in between
//! lands on top of the data.

#[cfg_attr(not(target_arch = "aarch64"), allow(dead_code))]
const LINE: usize = 64;

#[cfg(target_arch = "aarch64")]
pub fn clean_invalidate(start: usize, len: usize) {
    let mut a = start & !(LINE - 1);
    while a < start + len {
        unsafe { core::arch::asm!("dc civac, {}", in(reg) a, options(nostack)) };
        a += LINE;
    }
    unsafe { core::arch::asm!("dsb sy", options(nostack)) };
}

#[cfg(target_arch = "aarch64")]
pub fn invalidate(start: usize, len: usize) {
    let mut a = start & !(LINE - 1);
    while a < start + len {
        unsafe { core::arch::asm!("dc ivac, {}", in(reg) a, options(nostack)) };
        a += LINE;
    }
    unsafe { core::arch::asm!("dsb sy", options(nostack)) };
}

#[cfg(not(target_arch = "aarch64"))]
pub fn clean_invalidate(_start: usize, _len: usize) {}
#[cfg(not(target_arch = "aarch64"))]
pub fn invalidate(_start: usize, _len: usize) {}
