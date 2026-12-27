//! IC-7300 live timing. No feature gate: instrumentation survives release builds.
use crate::*;
use hv_core::timing::{Counters, MAIN};

pub fn classify(k: u64) {
    let reason = match k {
        kind::GUEST_IRQ => 5,
        kind::GUEST_FIQ => 6,
        kind::GUEST_SYNC => match esr::class(arch::esr_el2()) {
            0x24 => 1,
            0x03 | 0x04 => 2,
            0x01 => 3,
            0x30..=0x35 => 4,
            _ => 7,
        },
        _ => 7,
    };
    unsafe {
        (*context::current().residency.get()).reason = reason;
    }
}
pub fn before_wait() {
    unsafe {
        (*context::current().residency.get()).end(now());
    }
}
pub fn after_wait() {
    unsafe {
        (*context::current().residency.get()).start = now();
    }
}
pub fn main_started(vm: &Vm) {
    let c = context::current();
    let r = unsafe { &mut *c.residency.get() };
    r.rows = [[0; hv_core::timing::ROW]; 8];
    let s = unsafe { &mut *c.tick_timing.get() };
    *s = Counters::new();
    s.origin = now();
    s.guest_origin_ns = guest_ns(vm, s.origin);
    sample(vm);
}
pub fn ack(id: u32, t: u64) {
    let s = unsafe { &mut *context::current().tick_timing.get() };
    s.ack(id, t.saturating_sub(s.paused));
}
pub fn pause(vm: &Vm) {
    before_wait();
    let s = unsafe { &mut *context::current().tick_timing.get() };
    if s.stopped_at == 0 {
        s.stopped_at = now();
    }
    s.published = 0;
    sample(vm);
}
#[cfg(feature = "gdb")]
pub fn resume() {
    let s = unsafe { &mut *context::current().tick_timing.get() };
    if s.stopped_at != 0 {
        s.paused += now() - s.stopped_at;
        s.stopped_at = 0;
    }
    after_wait();
}
pub fn sample(vm: &Vm) {
    let t = now();
    let c = context::current();
    let s = unsafe { &mut *c.tick_timing.get() };
    if s.origin == 0 || t.saturating_sub(s.published) < vm.freq / 10 {
        return;
    }
    s.published = t;
    let paused = s.paused
        + if s.stopped_at == 0 {
            0
        } else {
            t - s.stopped_at
        };
    let at = if s.stopped_at == 0 { t } else { s.stopped_at };
    MAIN.publish(
        [
            t,
            vm.freq,
            s.origin,
            t.saturating_sub(s.origin),
            paused,
            guest_ns(vm, at),
            vm.clock.debt(),
            vm.clock.peak,
            vm.clock.refused,
            vm.clock.repaid,
            s.ui,
            s.ostm,
            s.gap,
            (s.stopped_at != 0) as u64,
            if cfg!(feature = "stolen-time") {
                vm.freq * MAX_DEBT_MS / 1000
            } else {
                0
            },
            s.guest_origin_ns,
        ],
        unsafe { &*c.residency.get() },
    );
}
