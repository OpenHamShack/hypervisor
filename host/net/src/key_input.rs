//! Core-3 to core-0 input events; no physical output or device handle.
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::*};
use hv_core::bytering::ByteRing;
static GENERATION: AtomicU32 = AtomicU32::new(0);
static SEEN: AtomicU32 = AtomicU32::new(0);
static EDGES: ByteRing<512> = ByteRing::new();
pub static FAULT: AtomicBool = AtomicBool::new(false);
pub static HEARTBEAT: AtomicU64 = AtomicU64::new(0);
pub static MAX_DISPATCH_US: AtomicU64 = AtomicU64::new(0);
pub static RAW: AtomicU32 = AtomicU32::new(0);
pub static DETECTED: [AtomicU64; 8] = [const { AtomicU64::new(0) }; 8];
/// Producer only. Reconfiguration invalidates every queued closure.
pub fn reset() {
    GENERATION.fetch_add(1, AcqRel);
    RAW.store(0, Release);
    FAULT.store(false, Release);
}
/// Producer only. Overflow latches released until an explicit setting change.
pub fn publish(now_us: u64, state: [bool; 2]) {
    if FAULT.load(Acquire) {
        return;
    }
    let bits = state[0] as u32 | ((state[1] as u32) << 1);
    if RAW.swap(bits, AcqRel) == bits {
        return;
    }
    if EDGES.free() < 16 {
        FAULT.store(true, Release);
        RAW.store(0, Release);
        return;
    }
    let mut record = [0; 16];
    record[..8].copy_from_slice(&now_us.to_le_bytes());
    record[8] = bits as u8;
    record[9..13].copy_from_slice(&GENERATION.load(Acquire).to_le_bytes());
    EDGES.push(&record);
}
/// Consumer only. Preserve transitions across calls; stale edges release.
pub fn take(now_us: u64) -> Option<[bool; 2]> {
    let generation = GENERATION.load(Acquire);
    let mut result = (SEEN.swap(generation, AcqRel) != generation).then_some([false; 2]);
    while EDGES.len() >= 16 {
        let mut record = [0; 16];
        EDGES.pop(&mut record);
        if u32::from_le_bytes(record[9..13].try_into().unwrap()) != generation {
            continue;
        }
        let at = u64::from_le_bytes(record[..8].try_into().unwrap());
        let age = now_us.saturating_sub(at);
        MAX_DISPATCH_US.fetch_max(age, Relaxed);
        result = Some(if age <= 100_000 {
            [record[8] & 1 != 0, record[8] & 2 != 0]
        } else {
            [false; 2]
        });
        break;
    }
    if FAULT.load(Acquire) || now_us.saturating_sub(HEARTBEAT.load(Acquire)) > 250_000 {
        return Some([false; 2]);
    }
    result
}
pub fn status() -> alloc::string::String {
    use core::fmt::Write;
    let mut out = alloc::format!(
        "ok input_only=1 raw={} fault={} max_dispatch_us={} devices=",
        RAW.load(Acquire),
        FAULT.load(Acquire) as u8,
        MAX_DISPATCH_US.load(Relaxed)
    );
    for d in &DETECTED {
        let d = d.load(Acquire);
        if d == 0 {
            continue;
        }
        let _ = write!(
            out,
            "{:04x}:{:04x}/slot{}/class{}/interval{};",
            d as u16,
            (d >> 16) as u16,
            (d >> 32) as u8,
            (d >> 40) as u8,
            (d >> 48) as u8
        );
    }
    out.push('\n');
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn closures_preserve_order_and_lost_stale_or_reconfigured_input_releases() {
        HEARTBEAT.store(1000, Release);
        reset();
        assert_eq!(take(1000), Some([false; 2]));
        for state in [
            [true, false],
            [false, false],
            [false, true],
            [true, true],
            [false, false],
        ] {
            publish(1000, state);
        }
        for state in [
            [true, false],
            [false, false],
            [false, true],
            [true, true],
            [false, false],
        ] {
            assert_eq!(take(1001), Some(state));
        }
        assert_eq!(take(1001), None);
        publish(1000, [true, false]);
        assert_eq!(take(101_001), Some([false; 2]));
        publish(1000, [false, true]);
        reset();
        assert_eq!(take(1001), Some([false; 2]));
        for n in 0..34 {
            publish(1000, [n % 2 == 0, false]);
        }
        assert!(FAULT.load(Acquire));
        assert_eq!(take(1001), Some([false; 2]));
        reset();
        assert_eq!(take(251_001), Some([false; 2]));
    }
}
