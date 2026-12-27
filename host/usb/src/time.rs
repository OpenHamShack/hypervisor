//! Time for a polled driver: the generic counter, read directly. The
//! core that owns USB has no scheduler and takes no interrupts, so every
//! wait is a spin on CNTPCT, which is what the sibling kernel's zboot does too.

#[cfg(target_arch = "aarch64")]
fn ticks() -> u64 {
    let v: u64;
    // Keep the ISB and timeout sample ordered with polled memory.
    unsafe { core::arch::asm!("isb", "mrs {}, cntpct_el0", out(reg) v, options(nostack)) };
    v
}

#[cfg(target_arch = "aarch64")]
fn frequency() -> u64 {
    let v: u64;
    // nomem: fixed counter frequency is independent of memory.
    unsafe { core::arch::asm!("mrs {}, cntfrq_el0", out(reg) v, options(nomem, nostack)) };
    v
}

// A host build (the tests) never waits on hardware: time stands still.
#[cfg(not(target_arch = "aarch64"))]
fn ticks() -> u64 {
    0
}
#[cfg(not(target_arch = "aarch64"))]
fn frequency() -> u64 {
    1_000_000
}

/// Microseconds since the counter started, without a 128-bit divide
/// (the A53 has none; the sibling kernel's board/src/timer.rs found the u128
/// form was a bit-serial library call on every read).
pub fn micros() -> u64 {
    let (t, f) = (ticks(), frequency());
    t / f * 1_000_000 + t % f * 1_000_000 / f
}

pub fn delay_us(us: u64) {
    let end = micros() + us;
    while micros() < end {
        core::hint::spin_loop();
    }
}

/// Wait for `cond` for up to `us`; whether it came true.
pub fn wait(cond: impl Fn() -> bool, us: u64) -> bool {
    let end = micros() + us;
    while !cond() {
        if micros() > end {
            return false;
        }
    }
    true
}
