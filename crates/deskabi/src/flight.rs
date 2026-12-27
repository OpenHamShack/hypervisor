//! Flight-recorder rings of 32-byte records: the trace and the events.
//!
//! One producer (hv), any number of readers, and the producer **never
//! waits**: it overwrites the oldest record whether or not anyone has read
//! it. Each reader keeps its own cursor (a record number) and learns when
//! it has been overtaken, rather than the producer learning about readers.
//! That is what lets the trace run at 300,000 records a second beside a
//! Desk app that copies it to a file when it gets round to it, and lets
//! several debug apps follow the same events.
//!
//! The control line holds two record counts: `claim`, stored before a
//! record's words are written, and `head`, stored after. A reader copies
//! record n, then (after an acquire fence) loads `claim`: if the producer
//! had claimed record n + cap or later, slot n may have been written while
//! it copied, and the copy is thrown away. That is the seqlock's argument
//! made per ring rather than per record, so the producer spends two stores
//! on bookkeeping and nothing else. The record's own sequence field (its
//! number, truncated to u32) is a second, cheap check.
//!
//! ```text
//! control line (64 bytes): head u64, claim u64, cap u32 (records), 44 reserved
//! records: cap x 32 bytes, record n in slot n % cap
//! ```
//!
//! The events ring has its control line and records together in the
//! window. The trace keeps its control line in the window's header and
//! its 64 MB of records in their own region, which apps map read-only.

use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::{Acquire, Relaxed, Release}, fence};

pub const RECORD: usize = 32;
pub const FLIGHT_CTL: usize = 64;

/// Four little-endian u64 words. Word 1's low half is always the
/// record's sequence number, filled in by [`Flight::push`].
pub type Words = [u64; 4];

#[repr(C, align(64))]
pub struct FlightCtl {
    /// Records completely written.
    pub head: AtomicU64,
    /// Records begun: `head` or `head + 1`.
    pub claim: AtomicU64,
    /// Capacity in records: informational (the reader's own copy, from
    /// the layout or config, is what it uses).
    pub cap: AtomicU32,
    _r: [u32; 11],
}

const _: () = assert!(core::mem::size_of::<FlightCtl>() == FLIGHT_CTL);

#[derive(Clone, Copy)]
pub struct Flight<'w> {
    ctl: &'w FlightCtl,
    recs: *const [AtomicU64; 4],
    cap: u64,
}

// The producer is single by contract; readers only load.
unsafe impl Send for Flight<'_> {}
unsafe impl Sync for Flight<'_> {}

/// What a reader got.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Read {
    Record(Words),
    /// Nothing newer than the cursor.
    Empty,
    /// The producer overwrote records before they were read: `lost` of
    /// them. The cursor has been moved forward and the next read goes on
    /// from there.
    Overtaken { lost: u64 },
}

impl<'w> Flight<'w> {
    /// # Safety
    /// `ctl` and `cap` 32-byte records at `recs` are valid for `'w`, and
    /// `cap` is a power of two. The records may be mapped read-only if
    /// this side never pushes.
    pub unsafe fn new(ctl: &'w FlightCtl, recs: *const u8, cap: u32) -> Flight<'w> {
        debug_assert!(cap.is_power_of_two() && (recs as usize).is_multiple_of(8));
        Flight { ctl, recs: recs as *const [AtomicU64; 4], cap: cap as u64 }
    }

    pub fn capacity(&self) -> u64 {
        self.cap
    }

    /// Records written since the ring was formatted.
    pub fn head(&self) -> u64 {
        self.ctl.head.load(Acquire)
    }

    fn slot(&self, n: u64) -> &[AtomicU64; 4] {
        // Masked: always inside the ring.
        unsafe { &*self.recs.add((n & (self.cap - 1)) as usize) }
    }

    /// Producer (one only): append a record, overwriting the oldest.
    /// Returns its number.
    pub fn push(&self, mut w: Words) -> u64 {
        let n = self.ctl.head.load(Relaxed);
        w[1] = (w[1] & !0xffff_ffff) | (n as u32 as u64);
        self.ctl.claim.store(n + 1, Relaxed);
        // Orders the claim before the words: a reader that sees any new
        // word sees the claim too (module comment).
        fence(Release);
        let s = self.slot(n);
        for (d, v) in s.iter().zip(w) {
            d.store(v, Relaxed);
        }
        self.ctl.head.store(n + 1, Release);
        n
    }

    /// Where a new reader starts to see only what comes next.
    pub fn tail_cursor(&self) -> u64 {
        self.head()
    }

    /// Where a new reader starts to see everything still held.
    pub fn oldest_cursor(&self) -> u64 {
        self.head().saturating_sub(self.cap)
    }

    /// Reader: record `*next`, advancing the cursor.
    pub fn read(&self, next: &mut u64) -> Read {
        let head = self.ctl.head.load(Acquire);
        if *next >= head {
            // A cursor from the future (a reset ring, a bad caller) is
            // brought back to now.
            *next = head;
            return Read::Empty;
        }
        if head - *next > self.cap {
            return self.overtaken(next, head);
        }
        let s = self.slot(*next);
        let w = [s[0].load(Relaxed), s[1].load(Relaxed), s[2].load(Relaxed), s[3].load(Relaxed)];
        fence(Acquire);
        let claim = self.ctl.claim.load(Relaxed);
        if claim > *next + self.cap || w[1] as u32 != *next as u32 {
            return self.overtaken(next, claim.max(head));
        }
        *next += 1;
        Read::Record(w)
    }

    /// Skip to half a ring behind the producer: far enough back to keep
    /// most of what is there, far enough ahead not to be overtaken again
    /// at once.
    fn overtaken(&self, next: &mut u64, head: u64) -> Read {
        let to = head.saturating_sub(self.cap / 2).max(*next + 1);
        let lost = to - *next;
        *next = to;
        Read::Overtaken { lost }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;

    /// `mem` has 8 spare words, to align the control line to 64.
    fn ring(mem: &mut std::vec::Vec<u64>, cap: u32) -> Flight<'static> {
        mem.resize(mem.len() + 8, 0);
        let p = mem.as_mut_ptr();
        let p = unsafe { p.add((p as *mut u8).align_offset(64) / 8) };
        let ctl = unsafe { &*(p as *const FlightCtl) };
        unsafe { Flight::new(ctl, p.add(8) as *const u8, cap) }
    }

    #[test]
    fn a_reader_follows_then_is_overtaken_and_told_how_far() {
        let mut mem = vec![0u64; 8 + 4 * 16];
        let f = ring(&mut mem, 16);
        let mut cur = f.tail_cursor();
        assert_eq!(f.read(&mut cur), Read::Empty);
        for k in 0..10u64 {
            f.push([k, 0, k * 2, k * 3]);
        }
        for k in 0..10u64 {
            match f.read(&mut cur) {
                Read::Record(w) => assert_eq!((w[0], w[1] as u32 as u64, w[3]), (k, k, k * 3)),
                r => panic!("{:?}", r),
            }
        }
        // 40 more: the reader at 10 has lost 10..34 (the ring holds 16).
        for k in 10..50u64 {
            f.push([k, 0, 0, 0]);
        }
        match f.read(&mut cur) {
            Read::Overtaken { lost } => assert_eq!(cur, 10 + lost),
            r => panic!("{:?}", r),
        }
        assert!((34..50).contains(&cur));
        let mut last = cur;
        while let Read::Record(w) = f.read(&mut cur) {
            assert_eq!(w[0], last);
            last += 1;
        }
        assert_eq!(last, 50);
    }

    #[test]
    fn a_cursor_from_the_future_is_brought_back() {
        let mut mem = vec![0u64; 8 + 4 * 4];
        let f = ring(&mut mem, 4);
        f.push([1, 0, 0, 0]);
        let mut cur = 99;
        assert_eq!(f.read(&mut cur), Read::Empty);
        assert_eq!(cur, 1);
    }

    #[test]
    fn a_racing_reader_never_returns_a_torn_record() {
        // Every word of record n is derived from n: a torn copy would mix
        // two records' words and fail the check.
        let mut mem = vec![0u64; 8 + 4 * 64];
        let f = ring(&mut mem, 64);
        let total = 300_000u64;
        std::thread::scope(|s| {
            s.spawn(|| {
                for n in 0..total {
                    f.push([n, n << 32, !n, n.wrapping_mul(0x9e37_79b9)]);
                }
            });
            let mut cur = 0;
            let (mut got, mut lost) = (0u64, 0u64);
            while cur < total {
                match f.read(&mut cur) {
                    Read::Record(w) => {
                        let n = w[0];
                        assert_eq!(n, cur - 1);
                        assert_eq!((w[1] >> 32, w[2], w[3]), (n, !n, n.wrapping_mul(0x9e37_79b9)));
                        got += 1;
                    }
                    Read::Overtaken { lost: l } => lost += l,
                    Read::Empty => std::hint::spin_loop(),
                }
            }
            assert_eq!(got + lost, total);
        });
    }
}
