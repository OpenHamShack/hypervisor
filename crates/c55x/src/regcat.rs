//! Opt-in I/O-space tap (feature `regcat`), the C5517 half of
//! radios/ic9700/src/regcat.rs: every `*port()` read and write the
//! interpreter makes, handed to one host-installed sink, so a host run can
//! catalogue what IC331's firmware programs into the device's peripherals.
//! Kept separate because this crate is independent of the radio crate.
//! CPU memory-mapped registers (ST0..3, IER, IVPD...) are core state, not
//! I/O space, and do not pass through here.

#[derive(Clone, Copy, Debug)]
pub struct Access {
    /// Instructions executed (the interpreter's only clock).
    pub step: u64,
    /// Byte program address of the instruction, or BOOT for boot-table
    /// register entries applied by the ROM loader before any instruction.
    pub pc: u32,
    /// I/O word address.
    pub port: u16,
    pub value: u16,
    pub write: bool,
}
pub const BOOT: u32 = u32::MAX;
pub type Sink = fn(&Access);

#[cfg(feature = "regcat")]
mod imp {
    use super::{Access, Sink};
    use core::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering::Relaxed};
    static SINK: AtomicUsize = AtomicUsize::new(0);
    static PC: AtomicU32 = AtomicU32::new(super::BOOT);
    static STEP: AtomicU64 = AtomicU64::new(0);
    pub fn install(sink: Option<Sink>) { SINK.store(sink.map_or(0, |f| f as usize), Relaxed); }
    #[inline]
    pub fn instruction(pc: u32) { PC.store(pc, Relaxed); if pc != super::BOOT { STEP.fetch_add(1, Relaxed); } }
    #[inline]
    pub fn record(port: u16, value: u16, write: bool) {
        let f = SINK.load(Relaxed);
        if f == 0 { return; }
        // SAFETY: only `install` stores here, and only a `Sink` or zero.
        let f: Sink = unsafe { core::mem::transmute::<usize, Sink>(f) };
        f(&Access { step: STEP.load(Relaxed), pc: PC.load(Relaxed), port, value, write });
    }
}
#[cfg(not(feature = "regcat"))]
mod imp {
    use super::Sink;
    pub fn install(_: Option<Sink>) {}
    #[inline(always)]
    pub fn instruction(_: u32) {}
    #[inline(always)]
    pub fn record(_: u16, _: u16, _: bool) {}
}
pub use imp::{install, instruction, record};
