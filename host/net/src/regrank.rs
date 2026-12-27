//! One bounded request/reply handoff. Core 0 owns the census; core 3 owns
//! requests, cancellation and copies. A stalled client never holds core 0.
use core::{cell::UnsafeCell, sync::atomic::{AtomicU8, AtomicUsize, Ordering}};

pub const MAX: usize = 32 + 2064 * 16 + 16 + 16 * 16;
pub static PHASE: AtomicU8 = AtomicU8::new(0);
pub static EXCHANGE: Exchange = Exchange::new();

pub fn parse_args(words: &mut core::str::SplitAsciiWhitespace<'_>) -> Result<Option<u8>, &'static str> {
    match words.next() {
        Some("dump") => Ok(None),
        Some("phase") => {
            let word = words.next().ok_or("phase must be 4..15")?;
            let n = if let Some(hex) = word.strip_prefix("0x") { u8::from_str_radix(hex, 16) }
                else { word.parse::<u8>() }.map_err(|_| "phase must be 4..15")?;
            if !(4..=15).contains(&n) { return Err("phase must be 4..15"); }
            Ok(Some(n))
        }
        _ => Err("regrank dump | phase 4..15"),
    }
}

pub struct Exchange {
    // 0 idle, 1 requested, 2 writing, 3 ready, 4 abandoned writer, 5 copying.
    state: AtomicU8,
    len: AtomicUsize,
    bytes: UnsafeCell<[u8; MAX]>,
}
unsafe impl Sync for Exchange {}
impl Exchange {
    pub const fn new() -> Self {
        Self { state: AtomicU8::new(0), len: AtomicUsize::new(0), bytes: UnsafeCell::new([0; MAX]) }
    }
    /// Core 3 only.
    pub fn request(&self) -> Result<(), &'static str> {
        self.state.compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
            .map(|_| ()).map_err(|_| "register dump busy")
    }
    /// Core 0 only. Buffer ownership passes on the release store.
    pub fn service(&self, fill: impl FnOnce(&mut [u8]) -> usize) {
        if self.state.compare_exchange(1, 2, Ordering::Acquire, Ordering::Relaxed).is_err() { return; }
        let n = fill(unsafe { &mut *self.bytes.get() });
        assert!(n <= MAX);
        self.len.store(n, Ordering::Relaxed);
        if self.state.compare_exchange(2, 3, Ordering::Release, Ordering::Relaxed).is_err() {
            self.state.store(0, Ordering::Release);
        }
    }
    /// Core 3 only; copy before freeing the owner's buffer.
    pub fn take(&self, out: &mut [u8]) -> Option<usize> {
        if self.state.compare_exchange(3, 5, Ordering::Acquire, Ordering::Relaxed).is_err() { return None; }
        let n = self.len.load(Ordering::Relaxed);
        out[..n].copy_from_slice(&unsafe { &*self.bytes.get() }[..n]);
        self.state.store(0, Ordering::Release);
        Some(n)
    }
    /// Core 3 only. A concurrent writer finishes before the next request.
    pub fn cancel(&self) {
        loop {
            let old = self.state.load(Ordering::Acquire);
            let new = if old == 2 { 4 } else if old == 4 || old == 5 { return; } else { 0 };
            if self.state.compare_exchange(old, new, Ordering::AcqRel, Ordering::Acquire).is_ok() { return; }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn strict_dump_and_annotation_commands_are_telemetry_only() {
        use crate::ctl::{parse, writes, Cmd};
        assert_eq!(parse(b"regrank dump"), Ok(Cmd::Regrank { phase: None }));
        for n in 4..=15 {
            let line = std::format!("regrank phase {n}");
            let cmd = parse(line.as_bytes()).unwrap();
            assert!(!writes(&cmd));
        }
        for line in ["regrank", "regrank dump extra", "regrank phase 3", "regrank phase 16", "regrank reset", "regrank write 4"] {
            assert!(parse(line.as_bytes()).is_err(), "{line}");
        }
    }
    #[test]
    fn handoff_cancellation_and_busy_requests() {
        let e = Exchange::new();
        let mut out = [0; MAX];
        assert_eq!(e.take(&mut out), None);
        e.request().unwrap();
        assert!(e.request().is_err());
        e.cancel();
        e.service(|_| panic!("cancelled"));
        e.request().unwrap();
        e.service(|b| { b[..3].copy_from_slice(b"abc"); 3 });
        assert_eq!(e.take(&mut out), Some(3));
        assert_eq!(&out[..3], b"abc");
        e.request().unwrap();
        e.service(|_| { e.cancel(); assert!(e.request().is_err()); 0 });
        e.request().unwrap();
        e.service(|_| 0);
        e.cancel();
        e.request().unwrap();
    }
}
