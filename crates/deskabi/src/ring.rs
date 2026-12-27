//! Single-producer, single-consumer rings in the window: bytes, whole
//! messages, PCM samples and tap records.
//!
//! `hv_core::bytering`'s design in `repr(C)` form, so that two programs
//! built apart (hv at EL2, the kernel and an app at EL1) agree on every
//! byte. The indices are free-running u32s, so `head - tail` is the fill
//! across wrap-around; each side stores only its own index, with release
//! ordering after touching the bytes it owns; each index sits on its own
//! 64-byte line so the two sides never write the same line. Both sides map
//! the window Normal write-back, inner shareable, where that is all the
//! ordering the hardware needs (notes/desk-radios.md, "Cache maintenance").
//!
//! **The producer never waits.** hv is a producer from its trap and timer
//! paths: a full ring takes what fits (bytes) or refuses the whole unit
//! (a message, a tap record, a sample pair), and `dropped` counts what was
//! lost, so a stalled app costs the radio nothing.
//!
//! **Indices are not trusted.** The other side of every ring can be a
//! buggy or hostile program. Every slot index is masked, so a garbage head
//! or tail can garble the data but never reach outside the ring; a fill
//! larger than the capacity is treated as the capacity (consumer) or as
//! full (producer).
//!
//! ```text
//! +0    producer line: head u32, dropped u32, aux u64, 48 bytes reserved
//! +64   consumer line: tail u32, reserved u32, aux u64, 48 bytes reserved
//! +128  data, cap bytes (a power of two)
//! ```

use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::{Acquire, Relaxed, Release}};

pub const RING_CTL: usize = 128;

/// The producer's cache line.
#[repr(C, align(64))]
pub struct ProdLine {
    pub head: AtomicU32,
    /// Units the producer could not fit: bytes, messages, samples or tap
    /// records, as the ring's kind says.
    pub dropped: AtomicU32,
    /// Per kind: a link's session (`Ring::new_session`); the speaker's
    /// rate and channels.
    pub aux: AtomicU64,
    _r: [u64; 6],
}

/// The consumer's cache line.
#[repr(C, align(64))]
pub struct ConsLine {
    pub tail: AtomicU32,
    _r0: u32,
    /// Per kind: a tap's "someone is listening" flag.
    pub aux: AtomicU64,
    _r: [u64; 6],
}

#[repr(C)]
pub struct RingCtl {
    pub prod: ProdLine,
    pub cons: ConsLine,
}

const _: () = assert!(core::mem::size_of::<RingCtl>() == RING_CTL);
const _: () = assert!(core::mem::offset_of!(RingCtl, cons) == 64);

/// A ring in the window. Copyable: it is two pointers and a size.
#[derive(Clone, Copy)]
pub struct Ring<'w> {
    ctl: &'w RingCtl,
    data: *mut u8,
    cap: u32,
}

// The bytes are shared under the single-producer, single-consumer rule the
// indices enforce (module comment).
unsafe impl Send for Ring<'_> {}
unsafe impl Sync for Ring<'_> {}

impl<'w> Ring<'w> {
    /// # Safety
    /// `at` points at a ring's control lines followed by `cap` bytes, all
    /// valid for `'w`, and `cap` is a power of two (the layout's check).
    pub unsafe fn at(at: *mut u8, cap: u32) -> Ring<'w> {
        debug_assert!(cap.is_power_of_two());
        Ring { ctl: unsafe { &*(at as *const RingCtl) }, data: unsafe { at.add(RING_CTL) }, cap }
    }

    pub fn ctl(&self) -> &'w RingCtl {
        self.ctl
    }

    pub fn capacity(&self) -> usize {
        self.cap as usize
    }

    fn fill(head: u32, tail: u32, cap: u32) -> u32 {
        head.wrapping_sub(tail).min(cap)
    }

    /// Bytes waiting.
    pub fn len(&self) -> usize {
        Self::fill(self.ctl.prod.head.load(Acquire), self.ctl.cons.tail.load(Acquire), self.cap) as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Room for the producer.
    pub fn free(&self) -> usize {
        self.cap as usize - self.len()
    }

    pub fn dropped(&self) -> u32 {
        self.ctl.prod.dropped.load(Relaxed)
    }

    /// Producer: count units lost.
    pub fn count_dropped(&self, n: u32) {
        let d = &self.ctl.prod.dropped;
        d.store(d.load(Relaxed).wrapping_add(n), Relaxed);
    }

    fn copy_in(&self, at: u32, src: &[u8]) {
        let mask = self.cap - 1;
        let i = (at & mask) as usize;
        let first = src.len().min(self.cap as usize - i);
        // The slots from head to tail + cap are the producer's; the
        // index is masked, so this stays inside the ring.
        unsafe {
            core::ptr::copy_nonoverlapping(src.as_ptr(), self.data.add(i), first);
            core::ptr::copy_nonoverlapping(src.as_ptr().add(first), self.data, src.len() - first);
        }
    }

    fn copy_out(&self, at: u32, dst: &mut [u8]) {
        let mask = self.cap - 1;
        let i = (at & mask) as usize;
        let first = dst.len().min(self.cap as usize - i);
        unsafe {
            core::ptr::copy_nonoverlapping(self.data.add(i), dst.as_mut_ptr(), first);
            core::ptr::copy_nonoverlapping(self.data, dst.as_mut_ptr().add(first), dst.len() - first);
        }
    }

    /// Producer: append what fits of `data`; how much went in. The rest
    /// is the caller's to keep or count.
    pub fn push(&self, data: &[u8]) -> usize {
        let head = self.ctl.prod.head.load(Relaxed);
        let tail = self.ctl.cons.tail.load(Acquire);
        let room = self.cap - Self::fill(head, tail, self.cap);
        let n = data.len().min(room as usize);
        self.copy_in(head, &data[..n]);
        self.ctl.prod.head.store(head.wrapping_add(n as u32), Release);
        n
    }

    /// Producer: append every part, all or nothing, in one publish, so
    /// the consumer never sees half of a unit. False (and nothing
    /// written) if they do not all fit.
    pub fn push_all(&self, parts: &[&[u8]]) -> bool {
        let total: usize = parts.iter().map(|p| p.len()).sum();
        let head = self.ctl.prod.head.load(Relaxed);
        let tail = self.ctl.cons.tail.load(Acquire);
        if total > (self.cap - Self::fill(head, tail, self.cap)) as usize {
            return false;
        }
        let mut at = head;
        for p in parts {
            self.copy_in(at, p);
            at = at.wrapping_add(p.len() as u32);
        }
        self.ctl.prod.head.store(at, Release);
        true
    }

    /// Consumer: copy up to `out.len()` waiting bytes without taking them.
    pub fn peek(&self, out: &mut [u8]) -> usize {
        let tail = self.ctl.cons.tail.load(Relaxed);
        let head = self.ctl.prod.head.load(Acquire);
        let n = out.len().min(Self::fill(head, tail, self.cap) as usize);
        self.copy_out(tail, &mut out[..n]);
        n
    }

    /// Consumer: drop `n` bytes (at most what is waiting).
    pub fn consume(&self, n: usize) {
        let tail = self.ctl.cons.tail.load(Relaxed);
        let head = self.ctl.prod.head.load(Acquire);
        let n = n.min(Self::fill(head, tail, self.cap) as usize);
        self.ctl.cons.tail.store(tail.wrapping_add(n as u32), Release);
    }

    /// Consumer: take up to `out.len()` bytes; how many.
    pub fn pop(&self, out: &mut [u8]) -> usize {
        let n = self.peek(out);
        self.consume(n);
        n
    }

    /// Consumer: drop everything waiting.
    pub fn clear(&self) {
        self.ctl.cons.tail.store(self.ctl.prod.head.load(Acquire), Release);
    }

    // ---- whole messages (control rings) ----

    /// Producer: one message, prefixed with its length (u32, little
    /// endian), or nothing. False, and `dropped` not counted, when it
    /// does not fit: a control producer waits for room, it never loses a
    /// request or a response.
    pub fn push_msg(&self, msg: &[u8]) -> bool {
        msg.len() <= u32::MAX as usize && self.push_all(&[&(msg.len() as u32).to_le_bytes(), msg])
    }

    /// Room for a message of `len` bytes.
    pub fn fits_msg(&self, len: usize) -> bool {
        self.free() >= 4 + len
    }

    /// Consumer: the next whole message into `out`: `Ok(None)` when none
    /// is waiting. A length longer than `out` or the ring cannot be a
    /// message this side would accept, and the framing cannot be trusted
    /// after it, so everything waiting is dropped and the error says so.
    pub fn pop_msg(&self, out: &mut [u8]) -> Result<Option<usize>, Malformed> {
        let mut len = [0u8; 4];
        if self.peek(&mut len) < 4 {
            return Ok(None);
        }
        let len = u32::from_le_bytes(len) as usize;
        if len > out.len() || len + 4 > self.cap as usize {
            self.clear();
            return Err(Malformed);
        }
        if self.len() < 4 + len {
            // A producer publishes a message whole, so this is one that
            // broke the rule: wait, as if nothing were there.
            return Ok(None);
        }
        let tail = self.ctl.cons.tail.load(Relaxed);
        self.copy_out(tail.wrapping_add(4), &mut out[..len]);
        self.ctl.cons.tail.store(tail.wrapping_add(4 + len as u32), Release);
        Ok(Some(len))
    }

    // ---- link sessions ----

    /// The in-ring's producer (the kernel): a new client starts here. Its
    /// first byte is the next one pushed; the consumer (hv), seeing the
    /// session change, skips anything older, so a parser never starts on
    /// the tail of the last client's stream (`hv_core::bytering`'s
    /// `mark`). Session and mark are one word so neither is seen without
    /// the other.
    pub fn new_session(&self) -> u32 {
        let old = self.ctl.prod.aux.load(Relaxed);
        let session = ((old >> 32) as u32).wrapping_add(1);
        let mark = self.ctl.prod.head.load(Relaxed);
        self.ctl.prod.aux.store((session as u64) << 32 | mark as u64, Release);
        session
    }

    /// The consumer: if the session has changed since `seen`, drop the
    /// bytes before its mark, note it, and say so (the caller resets its
    /// parser: GDB's no-ack mode, a half-read CI-V frame).
    pub fn take_session(&self, seen: &mut u32) -> bool {
        let w = self.ctl.prod.aux.load(Acquire);
        let session = (w >> 32) as u32;
        if session == *seen {
            return false;
        }
        *seen = session;
        let mark = w as u32;
        let tail = self.ctl.cons.tail.load(Relaxed);
        let head = self.ctl.prod.head.load(Acquire);
        // Only forwards, and never past what has been written.
        let ahead = mark.wrapping_sub(tail);
        if ahead != 0 && ahead <= Self::fill(head, tail, self.cap) {
            self.ctl.cons.tail.store(mark, Release);
        }
        true
    }

    // ---- taps ----

    /// The tap's consumer says whether anyone is listening; hv makes no
    /// records while nobody is.
    pub fn set_listening(&self, on: bool) {
        self.ctl.cons.aux.store(on as u64, Release);
    }

    pub fn listening(&self) -> bool {
        self.ctl.cons.aux.load(Relaxed) != 0
    }

    /// Producer: `bytes` seen on the tapped link at `time_ns`, in
    /// direction `dir` (0 into the guest, 1 out of it). Split into
    /// records of up to six; a record that does not fit is dropped whole
    /// and its bytes counted.
    pub fn push_tap(&self, time_ns: u64, dir: u8, bytes: &[u8]) {
        for chunk in bytes.chunks(TapRecord::MAX) {
            let r = TapRecord::new(time_ns, dir, chunk).encode();
            if !self.push_all(&[&r]) {
                self.count_dropped(chunk.len() as u32);
            }
        }
    }

    /// Consumer: the next tap record.
    pub fn pop_tap(&self) -> Option<TapRecord> {
        if self.len() < TapRecord::SIZE {
            return None;
        }
        let mut b = [0u8; TapRecord::SIZE];
        self.pop(&mut b);
        Some(TapRecord::decode(&b))
    }

    // ---- PCM ----

    /// The speaker's producer: its format, once, before any samples.
    pub fn set_pcm_format(&self, rate: u32, channels: u16) {
        self.ctl.prod.aux.store(rate as u64 | (channels as u64) << 32, Release);
    }

    /// (rate, channels); (0, 0) before hv has said.
    pub fn pcm_format(&self) -> (u32, u16) {
        let w = self.ctl.prod.aux.load(Acquire);
        (w as u32, (w >> 32) as u16)
    }

    /// Producer: append what fits of `s` (16-bit little endian); how many
    /// went in. The rest are dropped and counted: the speaker never waits.
    pub fn push_pcm(&self, s: &[i16]) -> usize {
        let room = self.free() / 2;
        let n = s.len().min(room);
        let head = self.ctl.prod.head.load(Relaxed);
        let mut at = head;
        for chunk in s[..n].chunks(64) {
            let mut b = [0u8; 128];
            for (k, v) in chunk.iter().enumerate() {
                b[2 * k..2 * k + 2].copy_from_slice(&v.to_le_bytes());
            }
            self.copy_in(at, &b[..2 * chunk.len()]);
            at = at.wrapping_add(2 * chunk.len() as u32);
        }
        self.ctl.prod.head.store(at, Release);
        if n < s.len() {
            self.count_dropped((s.len() - n) as u32);
        }
        n
    }

    /// Consumer: take up to `out.len()` samples; how many.
    pub fn pop_pcm(&self, out: &mut [i16]) -> usize {
        let mut done = 0;
        while done < out.len() {
            let mut b = [0u8; 128];
            let want = (2 * (out.len() - done)).min(b.len());
            // Whole samples only: a hostile odd head leaves its last byte.
            let n = self.peek(&mut b[..want]) & !1;
            if n == 0 {
                break;
            }
            self.consume(n);
            for k in 0..n / 2 {
                out[done + k] = i16::from_le_bytes([b[2 * k], b[2 * k + 1]]);
            }
            done += n / 2;
        }
        done
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Malformed;

/// One tap record, 16 bytes:
///
/// ```text
/// +0  time_ns u64   guest time the bytes crossed the link
/// +8  dir u8        0 into the guest (received by its UART), 1 out of it
/// +9  n u8          bytes used of data, 1 to 6
/// +10 data [u8; 6]
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TapRecord {
    pub time_ns: u64,
    pub dir: u8,
    pub n: u8,
    pub data: [u8; 6],
}

impl TapRecord {
    pub const SIZE: usize = 16;
    pub const MAX: usize = 6;

    pub fn new(time_ns: u64, dir: u8, bytes: &[u8]) -> TapRecord {
        let n = bytes.len().min(Self::MAX);
        let mut data = [0; 6];
        data[..n].copy_from_slice(&bytes[..n]);
        TapRecord { time_ns, dir, n: n as u8, data }
    }

    pub fn bytes(&self) -> &[u8] {
        &self.data[..(self.n as usize).min(Self::MAX)]
    }

    pub fn encode(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[..8].copy_from_slice(&self.time_ns.to_le_bytes());
        b[8] = self.dir;
        b[9] = self.n;
        b[10..].copy_from_slice(&self.data);
        b
    }

    pub fn decode(b: &[u8; 16]) -> TapRecord {
        let mut data = [0; 6];
        data.copy_from_slice(&b[10..]);
        TapRecord { time_ns: u64::from_le_bytes(b[..8].try_into().unwrap()), dir: b[8], n: b[9], data }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    extern crate std;
    use super::*;
    use std::vec;
    use std::vec::Vec;

    /// A ring on the heap, 64-byte aligned.
    pub(crate) struct Heap(Vec<u64>);

    impl Heap {
        pub(crate) fn new(cap: u32) -> Heap {
            Heap(vec![0u64; (RING_CTL + cap as usize) / 8 + 8])
        }
        pub(crate) fn ring(&mut self, cap: u32) -> Ring<'static> {
            let p = self.0.as_mut_ptr() as *mut u8;
            let p = unsafe { p.add(p.align_offset(64)) };
            // Leaked lifetime: the test keeps the Heap alive.
            unsafe { Ring::at(p, cap) }
        }
    }

    #[test]
    fn bytes_come_out_in_order_across_the_wrap() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        let mut out = [0u8; 64];
        for round in 0..100u8 {
            let data: Vec<u8> = (0..23).map(|k| round.wrapping_add(k)).collect();
            assert_eq!(r.push(&data), 23);
            assert_eq!(r.pop(&mut out), 23);
            assert_eq!(&out[..23], &data[..]);
        }
        // The indices have gone round the ring 35 times.
        assert!(r.ctl().prod.head.load(Relaxed) > 64 * 30);
        assert!(r.is_empty());
    }

    #[test]
    fn a_full_ring_takes_what_fits_and_whole_units_or_nothing() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        assert_eq!(r.push(&[7; 60]), 60);
        assert_eq!(r.push(&[8; 10]), 4);
        assert!(!r.push_all(&[&[1], &[2]]));
        assert!(!r.push_msg(&[]));
        let mut out = [0u8; 64];
        assert_eq!(r.pop(&mut out), 64);
        assert_eq!(out[63], 8);
    }

    #[test]
    fn messages_survive_the_wrap_whole() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        let mut out = [0u8; 64];
        for k in 0..50u8 {
            let m: Vec<u8> = (0..(k % 29)).map(|i| i ^ k).collect();
            assert!(r.push_msg(&m));
            assert!(r.push_msg(&[k]));
            assert_eq!(r.pop_msg(&mut out), Ok(Some(m.len())));
            assert_eq!(&out[..m.len()], &m[..]);
            assert_eq!(r.pop_msg(&mut out), Ok(Some(1)));
            assert_eq!(out[0], k);
            assert_eq!(r.pop_msg(&mut out), Ok(None));
        }
    }

    #[test]
    fn a_length_that_cannot_be_a_message_drops_the_ring() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        r.push(&1000u32.to_le_bytes());
        r.push(b"junk");
        let mut out = [0u8; 64];
        assert_eq!(r.pop_msg(&mut out), Err(Malformed));
        assert!(r.is_empty());
        // Longer than the reader's buffer, though it would fit the ring.
        assert!(r.push_msg(&[0; 40]));
        assert_eq!(r.pop_msg(&mut out[..8]), Err(Malformed));
        // Framing is sound again afterwards.
        assert!(r.push_msg(b"ok"));
        assert_eq!(r.pop_msg(&mut out), Ok(Some(2)));
    }

    #[test]
    fn hostile_indices_stay_inside_the_ring() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        // A consumer with a tail far ahead, a producer with a head far behind.
        r.ctl().cons.tail.store(0x8000_0000, Relaxed);
        r.ctl().prod.head.store(5, Relaxed);
        let mut out = [0u8; 200];
        assert!(r.pop(&mut out) <= 64);
        assert!(r.push(&[1; 200]) <= 64);
        assert!(r.len() <= 64);
    }

    #[test]
    fn a_new_session_skips_the_last_clients_tail() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        let mut seen = 0;
        r.push(b"old tail");
        assert!(!r.take_session(&mut seen));
        assert_eq!(r.new_session(), 1);
        r.push(b"$qSupported");
        assert!(r.take_session(&mut seen));
        assert!(!r.take_session(&mut seen));
        let mut out = [0u8; 64];
        let n = r.pop(&mut out);
        assert_eq!(&out[..n], b"$qSupported");
    }

    #[test]
    fn taps_carry_time_direction_and_bytes() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        assert!(!r.listening());
        r.set_listening(true);
        assert!(r.listening());
        r.push_tap(1234, 1, b"\xfe\xfe\x94\xe0\x03\xfd\x00");
        let a = r.pop_tap().unwrap();
        assert_eq!((a.time_ns, a.dir, a.bytes()), (1234, 1, &b"\xfe\xfe\x94\xe0\x03\xfd"[..]));
        assert_eq!(r.pop_tap().unwrap().bytes(), b"\x00");
        assert_eq!(r.pop_tap(), None);
        // Four records fill 64 bytes; the fifth is dropped and counted.
        r.push_tap(1, 0, &[9; 30]);
        assert_eq!(r.dropped(), 6);
    }

    #[test]
    fn pcm_samples_round_trip_and_overflow_is_counted() {
        let mut h = Heap::new(64);
        let r = h.ring(64);
        r.set_pcm_format(48_000, 1);
        assert_eq!(r.pcm_format(), (48_000, 1));
        let mut out = [0i16; 40];
        for round in 0..20i16 {
            let s: Vec<i16> = (0..13).map(|k| round * 1000 - k * 77).collect();
            assert_eq!(r.push_pcm(&s), 13);
            assert_eq!(r.pop_pcm(&mut out), 13);
            assert_eq!(&out[..13], &s[..]);
        }
        assert_eq!(r.push_pcm(&[5; 40]), 32);
        assert_eq!(r.dropped(), 8);
    }

    #[test]
    fn two_threads_move_a_long_stream_intact() {
        let mut h = Heap::new(256);
        let r = h.ring(256);
        let total = 200_000u32;
        std::thread::scope(|s| {
            s.spawn(|| {
                let mut next = 0u32;
                while next < total {
                    let chunk: Vec<u8> = (next..next + 11).map(|v| v as u8).collect();
                    let n = (total - next).min(11) as usize;
                    next += r.push(&chunk[..n]) as u32;
                }
            });
            let mut want = 0u32;
            let mut out = [0u8; 37];
            while want < total {
                let n = r.pop(&mut out);
                for &b in &out[..n] {
                    assert_eq!(b, want as u8);
                    want += 1;
                }
            }
        });
    }
}
