//! A passive counter of guest egress writes, independently of ingress policy
//! or features. It no longer refuses anything: the emulator has no RF
//! hardware, so a guest TX register write applies like any other write (that
//! is done at each call site), and this observer only records that it
//! happened. The count is kept because it is a firmware test-bed signal -
//! running modified firmware, you want to see what TX activity it attempts -
//! not because it gates a transmit path. There is deliberately no clear or
//! enable command, and no payload, allocation or output device is retained.
use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(usize)]
pub enum GuestTxKind {
    SubCpu,
    Front8,
    Front16,
    Dac6,
    Dac7,
    FpgaReceiver,
    FpgaBand,
    FpgaCommon,
    FpgaRoute,
    FpgaPower,
    FpgaAudio,
    Ssif0Enable,
    DrMod,
    SubCpuLo,
    SubCpuEnable,
    SubCpuBand,
}
pub const GUEST_TX_KINDS: [GuestTxKind; 16] = [
    GuestTxKind::SubCpu, GuestTxKind::Front8, GuestTxKind::Front16,
    GuestTxKind::Dac6, GuestTxKind::Dac7, GuestTxKind::FpgaReceiver,
    GuestTxKind::FpgaBand, GuestTxKind::FpgaCommon, GuestTxKind::FpgaRoute,
    GuestTxKind::FpgaPower, GuestTxKind::FpgaAudio, GuestTxKind::Ssif0Enable,
    GuestTxKind::DrMod,
    GuestTxKind::SubCpuLo, GuestTxKind::SubCpuEnable, GuestTxKind::SubCpuBand,
];
impl GuestTxKind {
    pub const fn name(self) -> &'static str {
        ["subcpu", "front8", "front16", "dac6", "dac7", "fpga-rx",
         "fpga-band", "fpga-common", "fpga-route", "fpga-power",
         "fpga-audio", "ssif0-enable", "dr-mod", "subcpu-lo", "subcpu-enable", "subcpu-band"][self as usize]
    }
}
const N: usize = GUEST_TX_KINDS.len();
static TOTALS: [AtomicU32; N] = [const { AtomicU32::new(0) }; N];

/// How a refused select-1 (Front16) word differs from the select-1 word
/// before it. An observation, never an allowance: every one of these words
/// is still refused as Front16 and reaches no output. It exists because
/// the companion firmware project has approval to write exactly one port-10 control, the
/// select-1 word with only its mode bits (7:6) changed from Icom's last
/// word, on a receive-only mode change, and a QEMU run of it must be able
/// to show that it never tried anything else (`front16-other=0`). These are
/// classifications of words already counted as Front16, so they are not
/// added to the attempt total.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(usize)]
pub enum Front16Change {
    /// No bit outside 7:6 changed (a repeat of the word counts here too).
    ModeOnly,
    /// Any other bit changed, or there was no earlier word to compare with.
    Other,
}
pub const FRONT16_CHANGES: [Front16Change; 2] = [Front16Change::ModeOnly, Front16Change::Other];
impl Front16Change {
    pub const fn name(self) -> &'static str { ["front16-mode-only", "front16-other"][self as usize] }
}
static FRONT16: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];

fn add(a: &AtomicU32, n: u32) {
    let _ = a.fetch_update(Relaxed, Relaxed, |v| Some(v.saturating_add(n)));
}

/// PC is the MMIO trigger, or interrupted guest PC for timer-driven DMA.
/// It is never guessed from firmware addresses. Time is the model's clock.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct GuestTxOrigin { pub pc: u32, pub ns: u64 }
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct GuestTxEvent { pub kind: GuestTxKind, pub origin: GuestTxOrigin }
impl core::fmt::Display for GuestTxEvent {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "tx blocked kind={} pc={:08x} ns={}", self.kind.name(), self.origin.pc, self.origin.ns)
    }
}

/// Per-device evidence. Keep this as a host binding in snapshots: restoring
/// guest state must not roll back an audit or replay a first-attempt log.
/// The global totals also survive guest restart and are readable on core 3.
#[derive(Clone)]
pub struct GuestTxObserver {
    counts: [u32; N],
    front16: [u32; 2],
    first: [GuestTxOrigin; N],
    pending: u16,
    origin: GuestTxOrigin,
}
impl Default for GuestTxObserver { fn default() -> Self { Self::new() } }
impl GuestTxObserver {
    pub const fn new() -> Self {
        Self { counts: [0; N], front16: [0; 2], first: [GuestTxOrigin { pc: 0, ns: 0 }; N],
            pending: 0, origin: GuestTxOrigin { pc: 0, ns: 0 } }
    }
    pub fn context(&mut self, pc: u32, ns: u64) { self.origin = GuestTxOrigin { pc, ns }; }
    pub fn count(&self, kind: GuestTxKind) -> u32 { self.counts[kind as usize] }
    /// Record applied writes (DR_MOD counts words), even zero-valued
    /// setup/data. The write has already been applied at the call site; this
    /// only counts it. Formerly `refuse`, when the write was dropped here.
    pub fn observe(&mut self, kind: GuestTxKind, n: u32) {
        if n == 0 { return; }
        let k = kind as usize;
        if self.counts[k] == 0 {
            self.first[k] = self.origin;
            self.pending |= 1 << k;
        }
        self.counts[k] = self.counts[k].saturating_add(n);
        add(&TOTALS[k], n);
        add(&super::COUNTS[super::Denial::GuestTransmit as usize], n);
    }
    pub fn front16(&self, change: Front16Change) -> u32 { self.front16[change as usize] }
    /// Classify a select-1 word that is also being refused; changes nothing else.
    pub fn note_front16(&mut self, change: Front16Change) {
        let c = &mut self.front16[change as usize];
        *c = c.saturating_add(1);
        add(&FRONT16[change as usize], 1);
    }
    pub fn take_event(&mut self) -> Option<GuestTxEvent> {
        if self.pending == 0 { return None; }
        let k = self.pending.trailing_zeros() as usize;
        self.pending &= !(1 << k);
        Some(GuestTxEvent { kind: GUEST_TX_KINDS[k], origin: self.first[k] })
    }
}

pub fn guest_tx_count(kind: GuestTxKind) -> u32 { TOTALS[kind as usize].load(Relaxed) }
pub fn front16_count(change: Front16Change) -> u32 { FRONT16[change as usize].load(Relaxed) }
pub fn guest_tx_attempts() -> u64 { TOTALS.iter().map(|v| u64::from(v.load(Relaxed))).sum() }
/// No state is reset by reading this report; there is deliberately no clear
/// or enable command. Saturation is explicit, never counter wraparound.
pub fn guest_tx_log(out: &mut (impl core::fmt::Write + ?Sized)) -> core::fmt::Result {
    write!(out, " tx attempts={}", guest_tx_attempts())?;
    guest_tx_counters(out)?;
    write!(out, " rf=0 pa=0 ptt=0 modulation=0")
}

/// Numeric key=value fields keep the existing tx-safety parser compatible.
pub fn guest_tx_counters(out: &mut (impl core::fmt::Write + ?Sized)) -> core::fmt::Result {
    for kind in GUEST_TX_KINDS { write!(out, " {}={}", kind.name(), guest_tx_count(kind))?; }
    for change in FRONT16_CHANGES { write!(out, " {}={}", change.name(), front16_count(change))?; }
    Ok(())
}
