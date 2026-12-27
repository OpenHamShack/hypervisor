//! The system counter: the same clock core 0 times the guest with.

#[cfg(target_arch = "aarch64")]
pub fn now() -> u64 {
    let v: u64;
    // Keep the ISB and timeout sample ordered with polled memory.
    unsafe { core::arch::asm!("isb", "mrs {}, cntpct_el0", out(reg) v, options(nostack)) };
    v
}

#[cfg(target_arch = "aarch64")]
pub fn freq() -> u64 {
    let v: u64;
    // nomem: fixed counter frequency is independent of memory.
    unsafe { core::arch::asm!("mrs {}, cntfrq_el0", out(reg) v, options(nomem, nostack)) };
    v
}

#[cfg(target_arch = "aarch64")]
pub fn delay_us(us: u64) {
    let end = now() + us * freq() / 1_000_000;
    while now() < end {
        core::hint::spin_loop();
    }
}

/// Ticks to microseconds.
pub fn us(ticks: u64, freq: u64) -> u64 {
    ticks * 1_000_000 / freq.max(1)
}

/// On the build host (tests only) a counter that steps a microsecond
/// each read, so the renderer's loop runs there against a fake GPU.
#[cfg(not(target_arch = "aarch64"))]
static FAKE: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

#[cfg(not(target_arch = "aarch64"))]
pub fn now() -> u64 {
    FAKE.fetch_add(1, core::sync::atomic::Ordering::Relaxed)
}

#[cfg(not(target_arch = "aarch64"))]
pub fn freq() -> u64 {
    1_000_000
}

#[cfg(not(target_arch = "aarch64"))]
pub fn delay_us(us: u64) {
    FAKE.fetch_add(us, core::sync::atomic::Ordering::Relaxed);
}
