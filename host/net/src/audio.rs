//! Bounded SPSC speaker packets: only core 0 calls PcmSink::push, only
//! core 3 consumes/changes sessions. Never wait, allocate or touch HDMI.
use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering},
};
use hv_core::pcm::PcmSink;
use speaker_wire::{Frame, SAMPLES};
struct Builder {
    frame: Frame,
    used: usize,
}
pub struct AudioRing<const N: usize> {
    frames: UnsafeCell<[Frame; N]>,
    builder: UnsafeCell<Builder>,
    head: AtomicU32,
    tail: AtomicU32,
    channels: AtomicU8,
    connected: AtomicBool,
    /// Accepted sessions, as the other services' clients counters.
    pub clients: AtomicU32,
    /// Whole 20 ms packets discarded (absent/slow client or stale queue).
    pub dropped: AtomicU32,
}
// A single producer owns builder and free slots; the single consumer owns
// occupied slots. Release/acquire publishes ownership, as pcm::Ring does.
unsafe impl<const N: usize> Sync for AudioRing<N> {}
impl<const N: usize> Default for AudioRing<N> {
    fn default() -> Self {
        Self::new()
    }
}
impl<const N: usize> AudioRing<N> {
    pub const fn new() -> Self {
        assert!(N.is_power_of_two() && N < (1 << 30));
        Self {
            frames: UnsafeCell::new([Frame::EMPTY; N]),
            builder: UnsafeCell::new(Builder {
                frame: Frame::EMPTY,
                used: 0,
            }),
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            channels: AtomicU8::new(0),
            connected: AtomicBool::new(false),
            clients: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
        }
    }
    /// Set once on core 0 before installing the producer sink. Zero means
    /// this radio has no modelled speaker; its port sends no invented PCM.
    pub fn configure(&self, channels: u8) {
        assert!((1..=2).contains(&channels));
        self.channels.store(channels, Ordering::Release);
    }
    pub fn channels(&self) -> u8 {
        self.channels.load(Ordering::Acquire)
    }
    pub fn session(&self, connected: bool) {
        self.connected.store(false, Ordering::Release);
        self.discard();
        if connected {
            self.clients.fetch_add(1, Ordering::Relaxed);
        }
        self.connected.store(connected, Ordering::Release);
    }
    pub fn discard(&self) {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        self.dropped
            .fetch_add(head.wrapping_sub(tail), Ordering::Relaxed);
        self.tail.store(head, Ordering::Release);
    }
    pub fn pop(&self) -> Option<Frame> {
        let tail = self.tail.load(Ordering::Relaxed);
        if tail == self.head.load(Ordering::Acquire) {
            return None;
        }
        let f = unsafe { (*self.frames.get())[(tail as usize) % N] };
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(f)
    }
}
impl<const N: usize> PcmSink for AudioRing<N> {
    fn push(&self, pcm: &[i16]) -> usize {
        let channels = self.channels() as usize;
        if channels == 0 {
            return 0;
        }
        // Sole producer. The consumer never touches the builder.
        let b = unsafe { &mut *self.builder.get() };
        for &s in pcm {
            b.frame.pcm[b.used] = s;
            b.used += 1;
            if b.used == SAMPLES * channels {
                b.frame.header.channels = channels as u8;
                let head = self.head.load(Ordering::Relaxed);
                if self.connected.load(Ordering::Acquire)
                    && head.wrapping_sub(self.tail.load(Ordering::Acquire)) < N as u32
                {
                    unsafe {
                        (*self.frames.get())[head as usize % N] = b.frame;
                    }
                    self.head.store(head.wrapping_add(1), Ordering::Release);
                } else {
                    self.dropped.fetch_add(1, Ordering::Relaxed);
                }
                b.frame.header.sequence = b.frame.header.sequence.wrapping_add(1);
                b.used = 0;
            }
        }
        pcm.len()
    }
}

/// The socket mover is host-testable; hardware loops supply storage and
/// arbitrate exactly one active instance across all interfaces.
pub struct Service {
    pub handle: smoltcp::iface::SocketHandle,
    pub client: bool,
    bytes: [u8; speaker_wire::MAX_PACKET],
    offset: usize,
    length: usize,
    stalled_at: Option<i64>,
    queued: usize,
}
impl Service {
    pub fn new(handle: smoltcp::iface::SocketHandle) -> Self {
        Self {
            handle,
            client: false,
            bytes: [0; speaker_wire::MAX_PACKET],
            offset: 0,
            length: 0,
            stalled_at: None,
            queued: 0,
        }
    }
    pub fn step(&mut self, sockets: &mut smoltcp::iface::SocketSet, now_ms: i64) {
        self.step_ring(sockets, now_ms, &crate::links::AUDIO);
    }
    pub fn step_ring<const N: usize>(
        &mut self,
        sockets: &mut smoltcp::iface::SocketSet,
        now_ms: i64,
        ring: &AudioRing<N>,
    ) {
        let _perf = hv_core::perf::Scope::new(hv_core::perf::AUDIO);
        use smoltcp::socket::tcp;
        let s = sockets.get_mut::<tcp::Socket>(self.handle);
        if !s.is_open() {
            let _ = s.listen(crate::links::AUDIO_PORT);
        }
        if crate::tcp_close::accepted(s) && !self.client {
            ring.session(true);
            self.client = true;
            self.offset = 0;
            self.length = 0;
            self.stalled_at = None;
            self.queued = 0;
        }
        if self.client && !s.is_active() {
            self.client = false;
            ring.session(false);
        }
        if !self.client {
            ring.discard();
            return;
        }
        // Receive-only service. Stray input cannot operate the radio.
        if s.can_recv() {
            let _ = s.recv(|b| (b.len(), ()));
        }
        if s.state() == tcp::State::CloseWait {
            // Stop producing new stream frames. Finish an already started frame
            // and let TCP deliver its queued bytes and FIN in order.
            ring.discard();
            if self.offset < self.length {
                self.offset += s.send_slice(&self.bytes[self.offset..self.length]).unwrap_or(0);
            }
            crate::tcp_close::finish(s, self.offset == self.length);
            return;
        }
        // TCP cannot remove already queued stale bytes. Bound their age by
        // resetting a slow session after 250 ms without any TCP ACK progress.
        if s.send_queue() == 0 || s.send_queue() < self.queued {
            self.stalled_at = None;
        } else if now_ms - *self.stalled_at.get_or_insert(now_ms) > 250 {
            ring.dropped.fetch_add(
                1 + (s.send_queue()
                    / (speaker_wire::HEADER + SAMPLES * ring.channels().max(1) as usize * 2))
                    as u32,
                Ordering::Relaxed,
            );
            s.abort();
            self.client = false;
            ring.session(false);
            return;
        }
        // A partial frame must be finished before its successor. Bound the
        // work each pass so USB/control services retain their polling time.
        for _ in 0..2 {
            if self.offset == self.length {
                let Some(frame) = ring.pop() else {
                    break;
                };
                self.length = frame.encode(&mut self.bytes);
                self.offset = 0;
            }
            match s.send_slice(&self.bytes[self.offset..self.length]) {
                Ok(0) | Err(_) => break,
                Ok(n) => self.offset += n,
            }
        }
        self.queued = s.send_queue();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn concurrent_cores_publish_whole_packets_and_account_for_every_drop() {
        use std::sync::{Arc, atomic::AtomicBool};
        let ring = Arc::new(AudioRing::<8>::new());
        ring.configure(1);
        ring.session(true);
        let done = Arc::new(AtomicBool::new(false));
        let (producer, finished) = (ring.clone(), done.clone());
        let writer = std::thread::spawn(move || {
            for sequence in 0..1000i16 {
                producer.push(&[sequence; SAMPLES]);
            }
            finished.store(true, Ordering::Release);
        });
        let mut got = 0u32;
        let mut previous = None;
        loop {
            if let Some(f) = ring.pop() {
                assert!(previous.is_none_or(|p| f.header.sequence > p));
                previous = Some(f.header.sequence);
                assert!(
                    f.pcm[..SAMPLES]
                        .iter()
                        .all(|&v| v == f.header.sequence as i16)
                );
                got += 1;
            } else if done.load(Ordering::Acquire) {
                // Recheck after acquire: the final head precedes done.
                if let Some(f) = ring.pop() {
                    assert!(
                        f.pcm[..SAMPLES]
                            .iter()
                            .all(|&v| v == f.header.sequence as i16)
                    );
                    got += 1;
                } else {
                    break;
                }
            } else {
                std::thread::yield_now();
            }
        }
        writer.join().unwrap();
        assert!(got > 0);
        assert_eq!(got + ring.dropped.load(Ordering::Relaxed), 1000);
    }

    #[test]
    fn absent_overflow_underflow_and_session_counters() {
        let r: AudioRing<2> = AudioRing::new();
        r.configure(2);
        let block = [123; SAMPLES * 2];
        assert!(r.pop().is_none());
        r.push(&block);
        assert_eq!(r.dropped.load(Ordering::Relaxed), 1);
        r.session(true);
        for _ in 0..3 {
            r.push(&block);
        }
        assert_eq!(r.dropped.load(Ordering::Relaxed), 2);
        let f = r.pop().unwrap();
        assert_eq!(f.header.sequence, 1);
        assert_eq!(f.header.channels, 2);
        assert_eq!(f.pcm, block);
        assert_eq!(r.pop().unwrap().header.sequence, 2);
        assert!(r.pop().is_none());
        r.push(&block);
        assert_eq!(r.pop().unwrap().header.sequence, 4);
        r.push(&block);
        r.session(false);
        assert!(r.pop().is_none());
        assert_eq!(r.clients.load(Ordering::Relaxed), 1);
        assert_eq!(r.dropped.load(Ordering::Relaxed), 3);
        r.session(true);
        assert_eq!(r.clients.load(Ordering::Relaxed), 2);
    }
}
