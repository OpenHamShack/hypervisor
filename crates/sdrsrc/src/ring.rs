//! The one buffer between a source's thread and the emulator: a single-
//! producer, single-consumer ring of complex samples with a small side ring
//! of marks, each saying "from sample N on, this centre and this rate, and
//! this many samples were lost just before it".
//!
//! Why this shape:
//! - **It drops, never blocks, on a live source.** A radio model that falls
//!   behind (a slow PC, a debugger stop) must not stall the network thread,
//!   or the TCP window closes and the server drops us; the samples that do
//!   not fit are counted and the consumer is told how many went missing.
//!   A recording paced by the emulator is the exception and waits for room
//!   (`Producer::wait_for_room`), because there nothing is live to lose.
//! - **No lock per sample.** Positions are two atomics; the samples
//!   themselves are written before the head moves (Release) and read after
//!   it is seen (Acquire), the usual SPSC protocol.
//! - **Metadata travels in step with the samples.** A retune is a mark at
//!   the sample where the new centre starts, so the consumer can never apply
//!   a new centre to samples the old one produced (the scope would jump a
//!   few milliseconds early otherwise).
//! - **Bounded.** Both rings are allocated once, at start.

use std::cell::UnsafeCell;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread::Thread;
use std::sync::OnceLock;

/// Where a run of samples starts and what it is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mark {
    /// Absolute index of the first sample this mark covers.
    pub at: u64,
    /// The source's centre frequency, Hz.
    pub centre_hz: i64,
    /// The sample rate the ring carries, Hz (the output rate, after
    /// resampling).
    pub rate: u32,
    /// Samples lost immediately before `at` (0 for a plain retune).
    pub gap: u64,
    /// Nanoseconds since the source started, when sample `at` arrived.
    pub t_ns: u64,
}

const MARKS: usize = 64;

struct Shared {
    buf: Box<[UnsafeCell<[i16; 2]>]>,
    marks: Box<[UnsafeCell<Mark>]>,
    head: AtomicU64,
    tail: AtomicU64,
    mhead: AtomicU64,
    mtail: AtomicU64,
    dropped: AtomicU64,
    producer: OnceLock<Thread>,
}

// Safety: a slot is written only by the producer while it is outside
// [tail, head) and read only by the consumer while it is inside; the
// atomics order those accesses (see the module comment).
unsafe impl Sync for Shared {}
unsafe impl Send for Shared {}

pub fn ring(capacity: usize) -> (Producer, Consumer) {
    let capacity = capacity.max(1);
    let shared = Arc::new(Shared {
        buf: (0..capacity).map(|_| UnsafeCell::new([0; 2])).collect(),
        marks: (0..MARKS).map(|_| UnsafeCell::new(Mark::default())).collect(),
        head: AtomicU64::new(0),
        tail: AtomicU64::new(0),
        mhead: AtomicU64::new(0),
        mtail: AtomicU64::new(0),
        dropped: AtomicU64::new(0),
        producer: OnceLock::new(),
    });
    (
        Producer { s: shared.clone(), current: None, pending_gap: 0, pending_mark: false },
        Consumer { s: shared, current: None, fresh: false },
    )
}

pub struct Producer {
    s: Arc<Shared>,
    current: Option<Mark>,
    pending_gap: u64,
    pending_mark: bool,
}

impl Producer {
    /// The centre or rate the next samples carry. A change (or the first
    /// call) starts a new mark at the next sample written.
    pub fn set_format(&mut self, centre_hz: i64, rate: u32) {
        if self.current.map(|m| (m.centre_hz, m.rate)) != Some((centre_hz, rate)) {
            let at = self.s.head.load(Ordering::Relaxed);
            self.current = Some(Mark { at, centre_hz, rate, gap: 0, t_ns: 0 });
            self.pending_mark = true;
        }
    }

    /// Samples the producer knows are missing (a skipped network frame),
    /// reported on the next mark.
    pub fn lose(&mut self, n: u64) {
        if n > 0 {
            self.pending_gap += n;
            self.pending_mark = true;
            self.s.dropped.fetch_add(n, Ordering::Relaxed);
        }
    }

    /// Start a new run at the next sample with the same centre and rate
    /// (a recording looping back to its start), so the consumer resets.
    pub fn split(&mut self) {
        if self.current.is_some() {
            self.pending_mark = true;
        }
    }

    pub fn free(&self) -> usize {
        let head = self.s.head.load(Ordering::Relaxed);
        let tail = self.s.tail.load(Ordering::Acquire);
        self.s.buf.len() - (head - tail) as usize
    }

    /// Write what fits; the rest is dropped and counted. Returns how many
    /// were written. Samples before the first `set_format` are discarded.
    pub fn push(&mut self, t_ns: u64, samples: &[[i16; 2]]) -> usize {
        let Some(mut mark) = self.current else { return 0 };
        if samples.is_empty() {
            return 0;
        }
        let head = self.s.head.load(Ordering::Relaxed);
        if self.pending_mark {
            let mhead = self.s.mhead.load(Ordering::Relaxed);
            let mtail = self.s.mtail.load(Ordering::Acquire);
            if (mhead - mtail) as usize >= MARKS || self.free() == 0 {
                // No room to say where the boundary is: lose these too.
                self.lose(samples.len() as u64);
                return 0;
            }
            mark.at = head;
            mark.gap = self.pending_gap;
            mark.t_ns = t_ns;
            unsafe { *self.s.marks[mhead as usize % MARKS].get() = mark };
            self.s.mhead.store(mhead + 1, Ordering::Release);
            self.current = Some(mark);
            self.pending_gap = 0;
            self.pending_mark = false;
        }
        let n = samples.len().min(self.free());
        let cap = self.s.buf.len() as u64;
        for (k, &v) in samples[..n].iter().enumerate() {
            unsafe { *self.s.buf[((head + k as u64) % cap) as usize].get() = v };
        }
        self.s.head.store(head + n as u64, Ordering::Release);
        if n < samples.len() {
            self.lose((samples.len() - n) as u64);
        }
        n
    }

    /// For sources paced by the consumer (a recording at the emulator's
    /// speed): park until `n` samples fit or `timeout` passes.
    pub fn wait_for_room(&self, n: usize, timeout: std::time::Duration) -> bool {
        let _ = self.s.producer.set(std::thread::current());
        let deadline = std::time::Instant::now() + timeout;
        let n = n.min(self.s.buf.len());
        while self.free() < n {
            let now = std::time::Instant::now();
            if now >= deadline {
                return false;
            }
            std::thread::park_timeout(deadline - now);
        }
        true
    }
}

/// A run of samples handed to the consumer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Chunk {
    /// Samples written into the caller's buffer.
    pub len: usize,
    pub centre_hz: i64,
    pub rate: u32,
    /// Samples missing just before this chunk (dropped because the reader
    /// was slow, lost on the network, or skipped by `skip_to_live`). Only
    /// the first chunk after a gap carries it.
    pub gap: u64,
    /// True on the first chunk of a new centre or rate (or after a gap):
    /// a radio resets its filters here rather than ringing across the join.
    pub discontinuity: bool,
    /// Nanoseconds since the source started, for this chunk's first sample.
    pub t_ns: u64,
    /// Absolute index of this chunk's first sample.
    pub first: u64,
}

pub struct Consumer {
    s: Arc<Shared>,
    current: Option<Mark>,
    fresh: bool,
}

impl Consumer {
    fn next_mark(&self) -> Option<Mark> {
        let mtail = self.s.mtail.load(Ordering::Relaxed);
        let mhead = self.s.mhead.load(Ordering::Acquire);
        (mtail < mhead).then(|| unsafe { *self.s.marks[mtail as usize % MARKS].get() })
    }

    fn take_mark(&mut self, m: Mark, skipped: u64) {
        let mtail = self.s.mtail.load(Ordering::Relaxed);
        self.s.mtail.store(mtail + 1, Ordering::Release);
        let mut m = m;
        m.gap += skipped;
        self.current = Some(m);
        self.fresh = true;
    }

    /// Samples waiting.
    pub fn available(&self) -> usize {
        let tail = self.s.tail.load(Ordering::Relaxed);
        (self.s.head.load(Ordering::Acquire) - tail) as usize
    }

    /// Total samples the producer has dropped or lost so far.
    pub fn dropped(&self) -> u64 {
        self.s.dropped.load(Ordering::Relaxed)
    }

    /// Copy up to `out.len()` samples of one centre and rate. Never waits;
    /// `None` when nothing is ready.
    pub fn read(&mut self, out: &mut [[i16; 2]]) -> Option<Chunk> {
        let tail = self.s.tail.load(Ordering::Relaxed);
        let head = self.s.head.load(Ordering::Acquire);
        if let Some(m) = self.next_mark()
            && m.at <= tail {
                self.take_mark(m, 0);
            }
        let cur = self.current?;
        let mut end = head;
        if let Some(m) = self.next_mark() {
            end = end.min(m.at);
        }
        let n = ((end - tail) as usize).min(out.len());
        if n == 0 {
            return None;
        }
        let cap = self.s.buf.len() as u64;
        for (k, o) in out[..n].iter_mut().enumerate() {
            *o = unsafe { *self.s.buf[((tail + k as u64) % cap) as usize].get() };
        }
        self.s.tail.store(tail + n as u64, Ordering::Release);
        if let Some(t) = self.s.producer.get() {
            t.unpark();
        }
        let fresh = core::mem::take(&mut self.fresh);
        let since = (tail - cur.at) as u128;
        Some(Chunk {
            len: n,
            centre_hz: cur.centre_hz,
            rate: cur.rate,
            gap: if fresh { cur.gap } else { 0 },
            discontinuity: fresh,
            t_ns: cur.t_ns + (since * 1_000_000_000 / cur.rate.max(1) as u128) as u64,
            first: tail,
        })
    }

    /// Throw away everything waiting, so the next read is the newest
    /// sample (after a pause, a radio wants now, not a second ago). The
    /// skipped samples are reported as a gap.
    pub fn skip_to_live(&mut self) {
        let tail = self.s.tail.load(Ordering::Relaxed);
        let head = self.s.head.load(Ordering::Acquire);
        let mut skipped = head - tail;
        let mut last = None;
        while let Some(m) = self.next_mark() {
            if m.at > head {
                break;
            }
            let mtail = self.s.mtail.load(Ordering::Relaxed);
            self.s.mtail.store(mtail + 1, Ordering::Release);
            skipped += m.gap;
            last = Some(m);
        }
        if let Some(m) = last.or(self.current) {
            let mut m = m;
            m.gap = skipped;
            m.at = head;
            self.current = Some(m);
            self.fresh = skipped > 0 || last.is_some();
        }
        self.s.tail.store(head, Ordering::Release);
        if let Some(t) = self.s.producer.get() {
            t.unpark();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(n: i16) -> [i16; 2] {
        [n, -n]
    }

    #[test]
    fn samples_before_a_format_are_discarded_and_then_flow_in_order() {
        let (mut p, mut c) = ring(8);
        assert_eq!(p.push(0, &[s(1)]), 0);
        p.set_format(7_000_000, 48_000);
        assert_eq!(p.push(5, &[s(1), s(2), s(3)]), 3);
        let mut out = [[0; 2]; 8];
        let k = c.read(&mut out).unwrap();
        assert_eq!((k.len, k.centre_hz, k.rate, k.gap, k.discontinuity, k.t_ns), (3, 7_000_000, 48_000, 0, true, 5));
        assert_eq!(&out[..3], &[s(1), s(2), s(3)]);
        assert!(c.read(&mut out).is_none());
    }

    #[test]
    fn a_full_ring_drops_and_the_next_chunk_reports_the_gap() {
        let (mut p, mut c) = ring(4);
        p.set_format(1, 48_000);
        assert_eq!(p.push(0, &[s(1), s(2), s(3), s(4), s(5), s(6)]), 4);
        let mut out = [[0; 2]; 4];
        assert_eq!(c.read(&mut out).unwrap().len, 4);
        p.push(0, &[s(7)]);
        let k = c.read(&mut out).unwrap();
        assert_eq!((k.len, k.gap, k.discontinuity), (1, 2, true));
        assert_eq!(out[0], s(7));
        assert_eq!(c.dropped(), 2);
    }

    #[test]
    fn a_retune_splits_the_read_exactly_at_the_new_centre() {
        let (mut p, mut c) = ring(16);
        p.set_format(100, 48_000);
        p.push(0, &[s(1), s(2)]);
        p.set_format(200, 48_000);
        p.push(0, &[s(3)]);
        let mut out = [[0; 2]; 16];
        let a = c.read(&mut out).unwrap();
        assert_eq!((a.len, a.centre_hz), (2, 100));
        let b = c.read(&mut out).unwrap();
        assert_eq!((b.len, b.centre_hz, b.discontinuity, b.gap), (1, 200, true, 0));
        assert_eq!(out[0], s(3));
    }

    #[test]
    fn chunk_time_advances_with_the_sample_index() {
        let (mut p, mut c) = ring(16);
        p.set_format(0, 1000);
        p.push(1_000, &[s(0); 10]);
        let mut out = [[0; 2]; 4];
        assert_eq!(c.read(&mut out).unwrap().t_ns, 1_000);
        assert_eq!(c.read(&mut out).unwrap().t_ns, 1_000 + 4_000_000);
    }

    #[test]
    fn skip_to_live_reports_what_it_threw_away() {
        let (mut p, mut c) = ring(16);
        p.set_format(5, 48_000);
        p.push(0, &[s(1); 6]);
        c.skip_to_live();
        p.push(0, &[s(9)]);
        let mut out = [[0; 2]; 4];
        let k = c.read(&mut out).unwrap();
        assert_eq!((k.len, k.gap, k.centre_hz), (1, 6, 5));
    }

    #[test]
    fn threads_agree_on_every_sample() {
        let (mut p, mut c) = ring(256);
        let t = std::thread::spawn(move || {
            p.set_format(0, 1);
            let mut n = 0i16;
            while n < 20_000 {
                let v = [n, n.wrapping_mul(3)];
                if p.free() > 0 {
                    p.push(0, &[v]);
                    n += 1;
                }
            }
        });
        let mut want = 0i16;
        let mut out = [[0; 2]; 64];
        while want < 20_000 {
            if let Some(k) = c.read(&mut out) {
                assert_eq!(k.gap, 0);
                for v in &out[..k.len] {
                    assert_eq!(*v, [want, want.wrapping_mul(3)]);
                    want += 1;
                }
            }
        }
        t.join().unwrap();
    }
}
