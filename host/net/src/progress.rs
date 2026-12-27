//! The hardware watchdog is fed only while the main loop AND core 3 run.
//! Link/address/screen state is deliberately irrelevant to liveness.
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};
static START: AtomicU64 = AtomicU64::new(0);
static LAST: AtomicU64 = AtomicU64::new(0);
static FAILED: AtomicBool = AtomicBool::new(false);
pub const STALE_US: u64 = 5_000_000;
pub fn starting(now: u64) {
    START.store(now, Ordering::Release);
}
pub fn network(now: u64) {
    LAST.store(now, Ordering::Release);
}
/// A completed storage command is core-3 progress too, particularly during
/// journal replay before interfaces exist. A stalled command still expires.
pub fn storage(now:u64) { LAST.store(now,Ordering::Release); }
pub fn failed() {
    FAILED.store(true, Ordering::Release);
}
pub fn may_feed(now: u64) -> bool {
    healthy(
        now,
        START.load(Ordering::Acquire),
        LAST.load(Ordering::Acquire),
        FAILED.load(Ordering::Acquire),
    )
}
pub fn healthy(now: u64, start: u64, last: u64, failed: bool) -> bool {
    !failed
        && (now.saturating_sub(start) < 10_000_000
            || (last != 0 && now.saturating_sub(last) < STALE_US))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stalled_network_and_panic_stop_feeding_even_with_a_live_picker() {
        assert!(healthy(2_000_000, 1_000_000, 0, false));
        assert!(!healthy(12_000_000, 1_000_000, 0, false));
        assert!(healthy(12_000_000, 1_000_000, 11_999_000, false));
        assert!(!healthy(18_000_000, 1_000_000, 12_000_000, false));
        assert!(!healthy(2_000_000, 1_000_000, 1_999_000, true));
    }
}
