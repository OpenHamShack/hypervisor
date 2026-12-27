//! A lock-free queue of short lines from one core to another: exactly one
//! producer (core 1's gestures) and one consumer (core 0's housekeeping
//! tick). Neither side ever waits for the other. A full queue refuses the
//! line and the producer keeps it for the next frame (gesture.rs), so a
//! slow consumer delays commands rather than losing a key's release.
//!
//! Head and tail are free-running counters. The producer fills a slot and
//! then stores the tail with Release; the consumer loads the tail with
//! Acquire before reading the slot, and stores the head with Release only
//! after it is done with it. Both cores map the queue as ordinary
//! cacheable memory, which the A53's coherency keeps in step.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering::{Acquire, Relaxed, Release}};

/// Longest line, newline excluded. fpctl's lines from gestures are at most
/// `key SPEECH_LOCK 1` or `touch 479 271` long.
pub const LINE: usize = 46;

struct Slot {
    len: u8,
    bytes: [u8; LINE],
}

pub struct Queue<const N: usize> {
    head: AtomicU32,
    tail: AtomicU32,
    slots: [UnsafeCell<Slot>; N],
}

// The slots are shared under the single-producer, single-consumer
// discipline the counters enforce.
unsafe impl<const N: usize> Sync for Queue<N> {}

impl<const N: usize> Default for Queue<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Queue<N> {
    pub const fn new() -> Self {
        assert!(N.is_power_of_two());
        Queue {
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            slots: [const { UnsafeCell::new(Slot { len: 0, bytes: [0; LINE] }) }; N],
        }
    }

    /// Producer only. False if the queue is full or the line too long.
    pub fn push(&self, line: &[u8]) -> bool {
        if line.len() > LINE {
            return false;
        }
        let tail = self.tail.load(Relaxed);
        if tail.wrapping_sub(self.head.load(Acquire)) as usize >= N {
            return false;
        }
        let slot = unsafe { &mut *self.slots[tail as usize % N].get() };
        slot.bytes[..line.len()].copy_from_slice(line);
        slot.len = line.len() as u8;
        self.tail.store(tail.wrapping_add(1), Release);
        true
    }

    /// Consumer only: the oldest line, left in the queue until `pop`, so a
    /// consumer that cannot take it all yet (fpctl's buffer behind a
    /// deferred reply) leaves it where it is.
    pub fn front(&self) -> Option<&[u8]> {
        let head = self.head.load(Relaxed);
        if head == self.tail.load(Acquire) {
            return None;
        }
        let slot = unsafe { &*self.slots[head as usize % N].get() };
        Some(&slot.bytes[..slot.len as usize])
    }

    /// Consumer only: drop the line `front` gave.
    pub fn pop(&self) {
        let head = self.head.load(Relaxed);
        if head != self.tail.load(Acquire) {
            self.head.store(head.wrapping_add(1), Release);
        }
    }

    pub fn len(&self) -> usize {
        self.tail.load(Acquire).wrapping_sub(self.head.load(Acquire)) as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_come_out_in_order_and_a_full_queue_refuses() {
        let q: Queue<4> = Queue::new();
        assert!(q.front().is_none());
        for i in 0..4u8 {
            assert!(q.push(&[b'a' + i; 3]));
        }
        assert!(!q.push(b"x"), "full");
        assert_eq!(q.front(), Some(&b"aaa"[..]));
        assert_eq!(q.front(), Some(&b"aaa"[..]), "front does not consume");
        q.pop();
        assert!(q.push(b"e"));
        let mut got = Vec::new();
        while let Some(l) = q.front() {
            got.push(l.to_vec());
            q.pop();
        }
        assert_eq!(got, [b"bbb".to_vec(), b"ccc".to_vec(), b"ddd".to_vec(), b"e".to_vec()]);
        assert!(!q.push(&[0; LINE + 1]));
    }

    #[test]
    fn the_counters_wrap() {
        let q: Queue<2> = Queue::new();
        q.head.store(u32::MAX, Relaxed);
        q.tail.store(u32::MAX, Relaxed);
        assert!(q.push(b"1") && q.push(b"2") && !q.push(b"3"));
        assert_eq!(q.front(), Some(&b"1"[..]));
        q.pop();
        assert_eq!(q.front(), Some(&b"2"[..]));
        q.pop();
        assert!(q.is_empty());
    }

    #[test]
    fn two_threads_pass_every_line_in_order() {
        static Q: Queue<8> = Queue::new();
        let n = 20_000u32;
        let producer = std::thread::spawn(move || {
            for i in 0..n {
                let s = i.to_string();
                while !Q.push(s.as_bytes()) {
                    std::hint::spin_loop();
                }
            }
        });
        let mut next = 0u32;
        while next < n {
            if let Some(l) = Q.front() {
                assert_eq!(std::str::from_utf8(l).unwrap(), next.to_string());
                Q.pop();
                next += 1;
            }
        }
        producer.join().unwrap();
    }
}
