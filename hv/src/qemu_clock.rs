//! Single owner clock for firmware under TCG; paired guests use PairClock.
use super::*;

static CLOCK: Global<hv_core::guestclock::EmulationClock> = Global::new();
pub fn init(epoch: HostEpoch) {
    // qemu-lan's guest-ohs checkpoint takes an exit at least every 50 us
    // of host time, so a stretch of 1 ms is the host, not the guest:
    // under four parallel instances on a loaded build host stretches of 10-30
    // ms were measured, each one charged to ohs9700's 63 ms WDT window.
    #[cfg(feature = "qemu-lan")]
    let clock = hv_core::guestclock::EmulationClock::with_quantum(epoch, epoch.freq().div_ceil(1000));
    #[cfg(not(feature = "qemu-lan"))]
    let clock = hv_core::guestclock::EmulationClock::new(epoch);
    unsafe { CLOCK.init(clock); }
}
/// The end of an idle wait.
pub fn stop() { unsafe { CLOCK.get().stop_idle(now()); } }
/// Stop as of `entered`, the vector's entry stamp, when it is this exit's.
fn stop_at(entered: u64) { let t = now(); unsafe { CLOCK.get().stop(if entered == 0 || entered > t { t } else { entered }); } }
pub fn resume() { unsafe { CLOCK.get().resume(now()); } }
pub fn ns(t: u64) -> u64 { unsafe { CLOCK.shared().ns(t) } }
pub fn host_ticks(ns: u64) -> u64 { unsafe { CLOCK.shared().host_ticks(ns) } }
pub struct Emulation;
impl Emulation {
    /// From the EL2 vector's entry stamp (vectors.s PERF_ENTER, after the
    /// register save): hv_trap's prologue and everything before its first
    /// line are emulator work too.
    pub fn enter_from_vector() -> Self {
        stop_at(unsafe { (*crate::context::current().timing.get()).entered });
        Self
    }
}
impl Drop for Emulation {
    fn drop(&mut self) {
        resume();
        arm_timer_if_sooner(unsafe { guest().vm.get() }, true);
    }
}
