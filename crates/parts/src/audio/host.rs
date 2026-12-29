//! Bounded PC speaker queue. A mutex protects payload as well as indices:
//! overwriting the oldest entry in the firmware SPSC ring would race its
//! consumer. This host-only sink is called on the guest worker, never EL2.
use hv_core::pcm::PcmSink;
use std::{collections::VecDeque, sync::Mutex};

struct Queue {
    pcm: VecDeque<i16>,
    dropped: u64,
}
pub struct PcmRing<const N: usize> {
    queue: Mutex<Queue>,
}
impl<const N: usize> Default for PcmRing<N> {
    fn default() -> Self {
        Self::new()
    }
}
impl<const N: usize> PcmRing<N> {
    pub fn new() -> Self {
        assert!(N > 0);
        Self {
            queue: Mutex::new(Queue {
                pcm: VecDeque::with_capacity(N),
                dropped: 0,
            }),
        }
    }
    pub fn pop(&self, out: &mut [i16]) -> usize {
        let mut q = self.queue.lock().unwrap();
        let n = out.len().min(q.pcm.len());
        for v in &mut out[..n] {
            *v = q.pcm.pop_front().unwrap();
        }
        n
    }
    pub fn dropped(&self) -> u64 {
        self.queue.lock().unwrap().dropped
    }
}
impl<const N: usize> PcmSink for PcmRing<N> {
    fn push(&self, pcm: &[i16]) -> usize {
        let mut q = self.queue.lock().unwrap();
        let discard = (q.pcm.len() + pcm.len()).saturating_sub(N);
        let old = discard.min(q.pcm.len());
        q.pcm.drain(..old);
        q.dropped += discard as u64;
        q.pcm.extend(&pcm[discard - old..]);
        pcm.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn retains_newest_in_order_across_wrap_and_oversized_push() {
        let r = PcmRing::<4>::new();
        assert_eq!(r.push(&[1, 2, 3]), 3);
        let mut out = [0; 8];
        assert_eq!(r.pop(&mut out[..2]), 2);
        assert_eq!(&out[..2], &[1, 2]);
        r.push(&[4, 5, 6, 7]);
        assert_eq!(r.dropped(), 1);
        assert_eq!(r.pop(&mut out), 4);
        assert_eq!(&out[..4], &[4, 5, 6, 7]);
        r.push(&[-8, -7, -6, -5, -4, -3]);
        assert_eq!(r.dropped(), 3);
        assert_eq!(r.pop(&mut out), 4);
        assert_eq!(&out[..4], &[-6, -5, -4, -3]);
        assert_eq!(r.pop(&mut out), 0);
    }
    #[test]
    fn concurrent_overflow_retains_order_without_torn_samples() {
        let r = std::sync::Arc::new(PcmRing::<32>::new());
        let w = r.clone();
        let writer = std::thread::spawn(move || {
            for i in 1..=30_000i16 {
                w.push(&[i]);
            }
        });
        let mut previous = 0;
        let mut received = 0;
        let mut out = [0; 7];
        loop {
            // Read "finished" before popping: checked after, a pop that came
            // up empty just before the writer's last pushes would end the
            // loop with up to N samples still queued (seen as 29968 of 30000
            // under a loaded parallel test run).
            let finished = writer.is_finished();
            let n = r.pop(&mut out);
            for &v in &out[..n] {
                assert!(v > previous);
                previous = v;
                received += 1;
            }
            if finished && n == 0 {
                break;
            }
        }
        writer.join().unwrap();
        assert_eq!(received + r.dropped(), 30_000);
    }
}
