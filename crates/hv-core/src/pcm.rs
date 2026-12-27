//! A single-producer, single-consumer ring of 16-bit PCM samples between
//! two cores: the radio's speaker, made on the guest's core as the DSP
//! model's audio is read, and the host's audio output, which plays it on
//! another core.
//!
//! Lock-free because the producer is the hypervisor's trap path: it must
//! never wait for the player, and a full ring drops the newest samples
//! (counted) rather than block. The two indices are free-running u32s, so
//! `head - tail` is the fill even across wrap-around, and each side writes
//! only its own: the producer publishes samples with a release store of
//! `head` after writing them, the consumer frees space with a release
//! store of `tail` after reading. Both cores map the ring as ordinary
//! cacheable, inner-shareable memory, where that is all the ordering the
//! hardware needs.
//!
//! Radio-agnostic and host-agnostic: the radio crate holds a `&'static`
//! one to push to, the host crate one to pop from, and the binary owns the
//! static that joins them.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};

pub struct Ring<const N: usize> {
    buf: UnsafeCell<[i16; N]>,
    head: AtomicU32,
    tail: AtomicU32,
    /// Samples the producer could not fit.
    dropped: AtomicU32,
}

// One producer and one consumer, each touching only the slots the indices
// give it (module comment).
unsafe impl<const N: usize> Sync for Ring<N> {}

/// A consistent pair of free-running sample cursors, including u32 wrap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    pub head: u32,
    pub tail: u32,
    pub len: usize,
}

impl<const N: usize> Ring<N> {
    const MASK: u32 = {
        assert!(N.is_power_of_two() && N <= 1 << 30);
        N as u32 - 1
    };

    pub const fn new() -> Ring<N> {
        Ring { buf: UnsafeCell::new([0; N]), head: AtomicU32::new(0), tail: AtomicU32::new(0), dropped: AtomicU32::new(0) }
    }

    pub const fn capacity(&self) -> usize {
        N
    }

    /// Samples waiting to be played.
    pub fn len(&self) -> usize {
        self.snapshot().len
    }

    /// Observe the actual shared cursors, without caching either endpoint's
    /// position. Retry if the consumer moved during the observation: a
    /// head-then-tail read by a third core can otherwise report a huge fill
    /// when tail has already passed the sampled head. No payload is read.
    pub fn snapshot(&self) -> Snapshot {
        loop {
            let tail = self.tail.load(Ordering::Acquire);
            let head = self.head.load(Ordering::Acquire);
            if tail == self.tail.load(Ordering::Acquire) {
                return Snapshot { head, tail, len: head.wrapping_sub(tail) as usize };
            }
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Producer: append what fits of `s`; returns how many went in.
    pub fn push(&self, s: &[i16]) -> usize {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        let room = N - head.wrapping_sub(tail) as usize;
        let n = s.len().min(room);
        let buf = self.buf.get() as *mut i16;
        for (k, &v) in s[..n].iter().enumerate() {
            let i = (head.wrapping_add(k as u32) & Self::MASK) as usize;
            // Slots between head and tail + N belong to the producer.
            unsafe { buf.add(i).write(v) };
        }
        self.head.store(head.wrapping_add(n as u32), Ordering::Release);
        if n < s.len() {
            self.dropped.fetch_add((s.len() - n) as u32, Ordering::Relaxed);
        }
        n
    }

    /// Consumer: take up to `out.len()` samples; returns how many.
    pub fn pop(&self, out: &mut [i16]) -> usize {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        let n = out.len().min(head.wrapping_sub(tail) as usize);
        let buf = self.buf.get() as *const i16;
        for (k, o) in out[..n].iter_mut().enumerate() {
            let i = (tail.wrapping_add(k as u32) & Self::MASK) as usize;
            // Slots between tail and head belong to the consumer.
            *o = unsafe { buf.add(i).read() };
        }
        self.tail.store(tail.wrapping_add(n as u32), Ordering::Release);
        n
    }

    /// Consumer: throw away up to `n` of the oldest samples.
    pub fn skip(&self, n: usize) -> usize {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        let n = n.min(head.wrapping_sub(tail) as usize);
        self.tail.store(tail.wrapping_add(n as u32), Ordering::Release);
        n
    }
}

/// Where a producer's samples go, whatever the ring's size: the radio's
/// DSP model holds one of these rather than a `Ring<N>`.
pub trait PcmSink: Sync {
    /// Append what fits; returns how many went in.
    fn push(&self, s: &[i16]) -> usize;
}

impl<const N: usize> PcmSink for Ring<N> {
    fn push(&self, s: &[i16]) -> usize {
        Ring::push(self, s)
    }
}

impl<const N: usize> Default for Ring<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_come_out_in_order_across_the_wrap() {
        let r: Ring<8> = Ring::new();
        let mut out = [0i16; 8];
        for round in 0..5i16 {
            assert_eq!(r.push(&[round, round + 100, round + 200]), 3);
            assert_eq!(r.len(), 3);
            assert_eq!(r.pop(&mut out[..2]), 2);
            assert_eq!(out[..2], [round, round + 100]);
            assert_eq!(r.pop(&mut out), 1);
            assert_eq!(out[0], round + 200);
        }
        assert!(r.is_empty());
    }

    #[test]
    fn a_full_ring_drops_the_newest_and_counts_them() {
        let r: Ring<4> = Ring::new();
        assert_eq!(r.push(&[1, 2, 3]), 3);
        assert_eq!(r.push(&[4, 5, 6]), 1);
        assert_eq!(r.dropped(), 2);
        assert_eq!(r.skip(1), 1);
        let mut out = [0i16; 4];
        assert_eq!(r.pop(&mut out), 3);
        assert_eq!(out[..3], [2, 3, 4]);
    }

    #[test]
    fn cursors_and_fill_cross_u32_wrap_with_pop_and_skip() {
        let r: Ring<8> = Ring::new();
        r.head.store(u32::MAX - 2, Ordering::Relaxed);
        r.tail.store(u32::MAX - 2, Ordering::Relaxed);
        assert_eq!(r.push(&[1, 2, 3, 4, 5]), 5);
        assert_eq!(r.snapshot(), Snapshot { head: 2, tail: u32::MAX - 2, len: 5 });
        assert_eq!(r.skip(2), 2);
        let mut out = [0; 8];
        assert_eq!(r.pop(&mut out), 3);
        assert_eq!(&out[..3], &[3, 4, 5]);
        assert_eq!(r.snapshot(), Snapshot { head: 2, tail: 2, len: 0 });
    }

    #[test]
    fn two_threads_move_every_sample_once() {
        // The producer retries what did not fit (the speaker's never does:
        // it counts and moves on), so every sample arrives once, in order.
        extern crate std;
        let r = std::sync::Arc::new(Ring::<64>::new());
        // Exercise the real release/acquire handoff over u32 wrap, without
        // a clock/barrier publishing payload on the ring's behalf.
        r.head.store(u32::MAX - 1000, Ordering::Relaxed);
        r.tail.store(u32::MAX - 1000, Ordering::Relaxed);
        let writer = r.clone();
        let total = 3_000_000u32;
        let done = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let finished = done.clone();
        let observer = r.clone();
        let observing = done.clone();
        let monitor = std::thread::spawn(move || {
            while !observing.load(Ordering::Relaxed) {
                let s = observer.snapshot();
                assert!(s.len <= observer.capacity(), "{s:?}");
                std::thread::yield_now();
            }
        });
        let t = std::thread::spawn(move || {
            let mut next = 0u32;
            while next < total {
                let s = [next as i16, (next + 1) as i16, (next + 2) as i16];
                let n = (total - next).min(3) as usize;
                next += writer.push(&s[..n]) as u32;
            }
        });
        let mut want = 0u32;
        let mut out = [0i16; 7];
        while want < total {
            let n = r.pop(&mut out);
            for &v in &out[..n] {
                assert_eq!(v, want as i16);
                want += 1;
            }
        }
        t.join().unwrap();
        finished.store(true, Ordering::Relaxed);
        monitor.join().unwrap();
        assert_eq!(r.snapshot().len, 0);
    }
}
