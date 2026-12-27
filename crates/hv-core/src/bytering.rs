//! A single-producer, single-consumer ring of bytes between two cores:
//! the network core's sockets on one side, the guest's core (the radio's
//! CI-V port and live receiver) on the other.
//!
//! The same design as `pcm::Ring` on the audio branch, for bytes: the
//! guest's side must never wait for the network (it is the trap and timer
//! path), so a full ring takes what fits and says how much; the indices
//! are free-running u32s, so `head - tail` is the fill across wrap-around;
//! each side stores only its own index, with release ordering after
//! touching the slots it owns. Both cores map it as ordinary cacheable,
//! inner-shareable memory, where that is all the ordering needed.
//!
//! One addition: `mark` and `skip_to`, for a stream that restarts. When a
//! new client connects, the producer notes where its bytes begin, and the
//! consumer, when it sees the new connection, skips anything older, so a
//! parser never starts on the tail of the last client's stream.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};

pub struct ByteRing<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: AtomicU32,
    tail: AtomicU32,
}

// One producer and one consumer, each touching only the slots the indices
// give it (module comment).
unsafe impl<const N: usize> Sync for ByteRing<N> {}

impl<const N: usize> ByteRing<N> {
    const MASK: u32 = {
        assert!(N.is_power_of_two() && N <= 1 << 30);
        N as u32 - 1
    };

    pub const fn new() -> Self {
        ByteRing { buf: UnsafeCell::new([0; N]), head: AtomicU32::new(0), tail: AtomicU32::new(0) }
    }

    /// Bytes waiting.
    pub fn len(&self) -> usize {
        self.head.load(Ordering::Acquire).wrapping_sub(self.tail.load(Ordering::Acquire)) as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Room for the producer.
    pub fn free(&self) -> usize {
        N - self.len()
    }

    /// Producer: append what fits of `data`; how much went in.
    pub fn push(&self, data: &[u8]) -> usize {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        let n = data.len().min(N - head.wrapping_sub(tail) as usize);
        let buf = self.buf.get() as *mut u8;
        for (k, &b) in data[..n].iter().enumerate() {
            let i = (head.wrapping_add(k as u32) & Self::MASK) as usize;
            // Slots from head to tail + N belong to the producer.
            unsafe { buf.add(i).write(b) };
        }
        self.head.store(head.wrapping_add(n as u32), Ordering::Release);
        n
    }

    /// Consumer: take up to `out.len()` bytes; how many.
    pub fn pop(&self, out: &mut [u8]) -> usize {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        let n = out.len().min(head.wrapping_sub(tail) as usize);
        let buf = self.buf.get() as *const u8;
        for (k, o) in out[..n].iter_mut().enumerate() {
            let i = (tail.wrapping_add(k as u32) & Self::MASK) as usize;
            // Slots from tail to head belong to the consumer.
            *o = unsafe { buf.add(i).read() };
        }
        self.tail.store(tail.wrapping_add(n as u32), Ordering::Release);
        n
    }

    /// Consumer: drop everything waiting.
    pub fn clear(&self) {
        self.tail.store(self.head.load(Ordering::Acquire), Ordering::Release);
    }

    /// Producer: where the next byte pushed will be, for `skip_to`.
    pub fn mark(&self) -> u32 {
        self.head.load(Ordering::Relaxed)
    }

    /// Consumer: drop the bytes before `mark` (a position `mark` gave),
    /// if they are still waiting.
    pub fn skip_to(&self, mark: u32) {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        // Only forwards, and never past what has been written.
        let ahead = mark.wrapping_sub(tail);
        if ahead != 0 && ahead <= head.wrapping_sub(tail) {
            self.tail.store(mark, Ordering::Release);
        }
    }
}

impl<const N: usize> Default for ByteRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn bytes_come_out_in_order_across_the_wrap() {
        let r: ByteRing<8> = ByteRing::new();
        let mut out = [0u8; 8];
        for round in 0..20u8 {
            let data = [round, round + 1, round + 2, round + 3, round + 4];
            assert_eq!(r.push(&data), 5);
            assert_eq!(r.pop(&mut out), 5);
            assert_eq!(&out[..5], &data);
        }
        assert!(r.is_empty());
    }

    #[test]
    fn a_full_ring_takes_what_fits() {
        let r: ByteRing<4> = ByteRing::new();
        assert_eq!(r.push(&[1, 2, 3]), 3);
        assert_eq!(r.push(&[4, 5, 6]), 1);
        assert_eq!(r.free(), 0);
        let mut out = [0u8; 8];
        assert_eq!(r.pop(&mut out), 4);
        assert_eq!(&out[..4], &[1, 2, 3, 4]);
    }

    #[test]
    fn a_new_stream_starts_at_its_mark() {
        let r: ByteRing<16> = ByteRing::new();
        r.push(b"old tail");
        let m = r.mark();
        r.push(b"RF");
        r.skip_to(m);
        let mut out = [0u8; 16];
        assert_eq!(r.pop(&mut out), 2);
        assert_eq!(&out[..2], b"RF");
        // A mark already consumed past, or never reached, changes nothing.
        r.push(b"x");
        r.skip_to(m);
        r.skip_to(m.wrapping_add(100));
        assert_eq!(r.pop(&mut out), 1);
    }

    #[test]
    fn two_threads_move_a_long_stream_intact() {
        static R: ByteRing<64> = ByteRing::new();
        let producer = std::thread::spawn(|| {
            let mut next = 0u32;
            while next < 100_000 {
                let chunk: std::vec::Vec<u8> = (next..next + 7).map(|v| v as u8).collect();
                next += R.push(&chunk) as u32;
            }
        });
        let mut want = 0u32;
        let mut out = [0u8; 13];
        while want < 100_000 {
            let n = R.pop(&mut out);
            for &b in &out[..n] {
                assert_eq!(b, want as u8);
                want += 1;
            }
        }
        producer.join().unwrap();
    }
}
