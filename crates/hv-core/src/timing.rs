//! Fixed-size timing telemetry. Owner-core writes; bounded atomic publication.
use core::sync::atomic::{AtomicU64, Ordering::SeqCst};

pub const REASONS: [&str; 8] = [
    "cpacr", "mmio", "cp15", "wfx", "debug", "irq", "fiq", "other",
];
pub const BINS: usize = 29;
pub const ROW: usize = 32;
const WORDS: usize = 16 + REASONS.len() * ROW;

/// Assembly contract: start at 0, reason at 8, 256-byte rows at 16.
/// Each row is count, sum, max, then log2(counter ticks) buckets. Bucket
/// zero includes 0..1; bucket 28 includes everything >= 2^28 ticks.
#[repr(C)]
pub struct Residency {
    pub start: u64,
    pub reason: u64,
    pub rows: [[u64; ROW]; 8],
}
impl Default for Residency {
    fn default() -> Self {
        Self::new()
    }
}
impl Residency {
    pub const fn new() -> Self {
        Self {
            start: 0,
            reason: 0,
            rows: [[0; ROW]; 8],
        }
    }
    /// Split active residency around WFI and debugger waits. Neither counts
    /// as an EL2 stretch. Assembly records the last segment before ERET.
    pub fn end(&mut self, now: u64) {
        let dt = now.saturating_sub(self.start);
        self.start = now;
        let row = &mut self.rows[self.reason as usize];
        row[0] += 1;
        row[1] = row[1].saturating_add(dt);
        row[2] = row[2].max(dt);
        let bin = (63 - dt.max(1).leading_zeros() as usize).min(BINS - 1);
        row[3 + bin] += 1;
    }
}

/// The measurement origin is host time and never moves on debugger resume.
pub struct Counters {
    pub origin: u64,
    pub published: u64,
    pub guest_origin_ns: u64,
    pub paused: u64,
    pub stopped_at: u64,
    pub ui: u64,
    pub ostm: u64,
    pub last_ui: u64,
    pub gap: u64,
}
impl Default for Counters {
    fn default() -> Self {
        Self::new()
    }
}
impl Counters {
    pub const fn new() -> Self {
        Self {
            origin: 0,
            published: 0,
            guest_origin_ns: 0,
            paused: 0,
            stopped_at: 0,
            ui: 0,
            ostm: 0,
            last_ui: 0,
            gap: 0,
        }
    }
    pub fn ack(&mut self, id: u32, active: u64) {
        if self.origin == 0 {
            return;
        }
        match id {
            154 => {
                self.ui += 1;
                if self.last_ui != 0 {
                    self.gap = self.gap.max(active.saturating_sub(self.last_ui));
                }
                self.last_ui = active;
            }
            134 => self.ostm += 1,
            _ => {}
        }
    }
}

/// Bounded live UI-rate windows for unbudgeted picked images. Start after
/// eight seconds of boot, include zero-tick windows, and never stop at the
/// end-of-run report's fixed 256-second storage limit.
pub struct UiRate {
    from: u64,
    ticks: u64,
}
impl UiRate {
    pub const fn new() -> Self { Self { from: 0, ticks: 0 } }
    pub fn ack(&mut self, elapsed: u64, freq: u64) {
        if freq != 0 && elapsed >= 8 * freq { self.ticks += 1; }
    }
    /// (window start second, window end second, ticks per wall second).
    pub fn sample(&mut self, elapsed: u64, freq: u64) -> Option<(u64, u64, u64)> {
        if freq == 0 { return None; }
        let from = self.from.max(8 * freq);
        if elapsed.saturating_sub(from) < 10 * freq { return None; }
        let rate = self.ticks * freq / (elapsed - from);
        self.from = elapsed;
        self.ticks = 0;
        Some((from / freq, elapsed / freq, rate))
    }
}
impl Default for UiRate {
    fn default() -> Self { Self::new() }
}

#[cfg(test)]
mod live_rate_tests {
    use super::UiRate;
    #[test]
    fn boot_partial_windows_silence_and_long_card_runs() {
        let mut rate = UiRate::new();
        let freq = 4000;
        for second in 0..318 {
            for tick in 0..freq {
                // A fully silent ten-second interval must report zero.
                if !(28..38).contains(&second) {
                    rate.ack(second * freq + tick, freq);
                }
            }
            let sample = rate.sample((second + 1) * freq, freq);
            if second + 1 >= 18 && (second + 1 - 18) % 10 == 0 {
                let (from, to, mean) = sample.unwrap();
                assert_eq!((from, to), (second + 1 - 10, second + 1));
                assert_eq!(mean, if to == 38 { 0 } else { 4000 });
            } else { assert!(sample.is_none()); }
        }
        assert!(UiRate::new().sample(100, 0).is_none());
    }
}


pub struct Snapshot {
    seq: AtomicU64,
    words: [AtomicU64; WORDS],
}
impl Default for Snapshot {
    fn default() -> Self {
        Self::new()
    }
}
impl Snapshot {
    pub const fn new() -> Self {
        Self {
            seq: AtomicU64::new(0),
            words: [const { AtomicU64::new(0) }; WORDS],
        }
    }
    /// One writer, no locks, allocations or guest bytes. seq stays even if
    /// publication completes; a stalled writer cannot block a control read.
    pub fn publish(&self, meta: [u64; 16], residency: &Residency) {
        self.seq.fetch_add(1, SeqCst);
        for (word, value) in self.words.iter().zip(
            meta.into_iter()
                .chain(residency.rows.iter().flatten().copied()),
        ) {
            word.store(value, SeqCst);
        }
        self.seq.fetch_add(1, SeqCst);
    }
    pub fn report(&self, out: &mut impl core::fmt::Write) -> core::fmt::Result {
        let mut w = [0; WORDS];
        for _ in 0..3 {
            let seq = self.seq.load(SeqCst);
            if seq & 1 != 0 {
                continue;
            }
            for (v, word) in w.iter_mut().zip(&self.words) {
                *v = word.load(SeqCst);
            }
            if seq != self.seq.load(SeqCst) {
                continue;
            }
            writeln!(out, "timing version=1 bins=log2_ticks")?;
            writeln!(
                out,
                "clock at={} freq={} origin={} wall={} paused={} guest_ns={} debt={} peak={} refused={} repaid={} ui={} ostm={} gap={} stopped={} cap={} guest_origin_ns={}",
                w[0],
                w[1],
                w[2],
                w[3],
                w[4],
                w[5],
                w[6],
                w[7],
                w[8],
                w[9],
                w[10],
                w[11],
                w[12],
                w[13],
                w[14],
                w[15]
            )?;
            for (i, reason) in REASONS.iter().enumerate() {
                let r = &w[16 + i * ROW..16 + (i + 1) * ROW];
                write!(
                    out,
                    "exit reason={reason} count={} sum={} max={} bins=",
                    r[0], r[1], r[2]
                )?;
                for (b, n) in r[3..].iter().enumerate() {
                    if b != 0 {
                        write!(out, ",")?;
                    }
                    write!(out, "{n}")?;
                }
                writeln!(out)?;
            }
            return writeln!(out, ".");
        }
        writeln!(out, "busy timing\n.")
    }
}
pub static MAIN: Snapshot = Snapshot::new();

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn layout_and_histogram_cover_zero_boundaries_and_long_stretches() {
        assert_eq!(core::mem::offset_of!(Residency, rows), 16);
        assert_eq!(core::mem::size_of::<[u64; ROW]>(), 256);
        let mut r = Residency::new();
        for dt in [0, 1, 2, 3, 4, 1 << 27, 1 << 28, 1 << 40] {
            r.end(r.start + dt);
        }
        assert_eq!(r.rows[0][0], 8);
        assert_eq!(r.rows[0][2], 1 << 40);
        assert_eq!(&r.rows[0][3..6], &[2, 2, 1]);
        assert_eq!(r.rows[0][31], 2);
        assert_eq!(r.rows[0][3..].iter().sum::<u64>(), 8);
        let s = Snapshot::new();
        s.publish([1; 16], &r);
        let mut out = String::new();
        s.report(&mut out).unwrap();
        assert!(out.contains("reason=cpacr count=8"));
        assert!(out.ends_with(".\n"));
        s.seq.store(1, SeqCst);
        out.clear();
        s.report(&mut out).unwrap();
        assert_eq!(out, "busy timing\n.\n");
    }
    #[test]
    fn counts_are_64_bit_and_gaps_use_active_time() {
        let mut c = Counters::new();
        c.origin = 1;
        c.ui = u32::MAX as u64;
        c.ack(154, 10);
        c.ack(134, 20);
        c.ack(154, 260);
        c.ack(1, 900);
        assert_eq!(c.ui, u32::MAX as u64 + 2);
        assert_eq!(c.ostm, 1);
        assert_eq!(c.gap, 250);
    }
}
