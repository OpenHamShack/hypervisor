//! The emulated companion CPUs run serially at EL2. Board/MMIO execution cost
//! cannot also clock their virtual peripherals: a 122 us TIM14 reply
//! otherwise expires inside four emulated main-CPU register accesses.
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::Relaxed};
static DEPTH: AtomicU32 = AtomicU32::new(0);
static TICKS: AtomicU64 = AtomicU64::new(0);

pub struct Scope { began: u64 }
impl Scope {
    pub fn new() -> Self {
        Self { began: if DEPTH.fetch_add(1, Relaxed) == 0 { super::now() } else { 0 } }
    }
}
impl Drop for Scope {
    fn drop(&mut self) {
        if DEPTH.fetch_sub(1, Relaxed) == 1 {
            TICKS.fetch_add(super::now().saturating_sub(self.began), Relaxed);
        }
    }
}
pub fn take() -> u64 { TICKS.swap(0, Relaxed) }
pub fn active() -> bool { DEPTH.load(Relaxed) != 0 }
