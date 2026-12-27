// SPDX-License-Identifier: MIT
//! Bounded bridge from the blocking PCM writer to CoreAudio's callback.
//! Also serves as a device-free sink in host tests.
use std::{
    collections::VecDeque,
    io,
    sync::{Condvar, Mutex},
    time::{Duration, Instant},
};

const CAPACITY: usize = 48_000 * 2 * 40 / 1000; // At most 40 ms of stereo.
#[derive(Default)]
struct State {
    pcm: VecDeque<i16>,
    started: bool,
    underruns: u64,
    error: Option<String>,
}
#[derive(Default)]
pub(crate) struct Sink {
    state: Mutex<State>,
    consumed: Condvar,
}
impl Sink {
    pub(crate) fn write(&self, pcm: &[i16]) -> io::Result<()> {
        self.write_until(pcm, Instant::now() + Duration::from_millis(250))
    }
    fn write_until(&self, pcm: &[i16], end: Instant) -> io::Result<()> {
        if !pcm.len().is_multiple_of(2) || pcm.len() > CAPACITY {
            return Err(io::Error::other("unaligned or oversized stereo PCM"));
        }
        let mut state = self.state.lock().unwrap();
        loop {
            if let Some(error) = &state.error {
                return Err(io::Error::other(error.clone()));
            }
            if state.pcm.len() + pcm.len() <= CAPACITY {
                break;
            }
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "audio device stopped consuming",
                ));
            }
            state = self.consumed.wait_timeout(state, left).unwrap().0;
        }
        state.pcm.extend(pcm);
        state.started |= !pcm.is_empty();
        Ok(())
    }
    pub(crate) fn render<T>(&self, out: &mut [T], convert: impl Fn(i16) -> T) {
        let mut state = self.state.lock().unwrap();
        if state.started && state.pcm.len() < out.len() {
            state.underruns += 1;
        }
        for sample in out {
            *sample = convert(state.pcm.pop_front().unwrap_or(0));
        }
        self.consumed.notify_one();
    }
    pub(crate) fn fail(&self, message: String) {
        self.state.lock().unwrap().error = Some(message);
        self.consumed.notify_one();
    }
    pub(crate) fn underruns(&self) -> u64 {
        self.state.lock().unwrap().underruns
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fake_callback_keeps_stereo_order_converts_and_silences_underruns() {
        let sink = Sink::default();
        let mut out = [1f32; 4];
        sink.render(&mut out, |s| s as f32 / 32768.0);
        assert_eq!(out, [0.; 4]);
        assert_eq!(sink.underruns(), 0);
        sink.write(&[i16::MIN, i16::MAX, 16384, -16384]).unwrap();
        sink.render(&mut out, |s| s as f32 / 32768.0);
        assert_eq!(out, [-1., 32767. / 32768., 0.5, -0.5]);
        sink.render(&mut out, |s| s as f32 / 32768.0);
        assert_eq!(out, [0.; 4]);
        assert_eq!(sink.underruns(), 1);
        assert!(sink.write(&[1]).is_err());
    }
    #[test]
    fn fake_device_stall_is_bounded_and_device_errors_reach_the_writer() {
        let sink = Sink::default();
        sink.write(&vec![0; CAPACITY]).unwrap();
        assert_eq!(
            sink.write_until(&[0, 0], Instant::now())
                .unwrap_err()
                .kind(),
            io::ErrorKind::TimedOut
        );
        sink.render(&mut [0; 2], |s| s);
        sink.write(&[12, -12]).unwrap();
        sink.fail("device disconnected".into());
        assert!(
            sink.write(&[0, 0])
                .unwrap_err()
                .to_string()
                .contains("disconnected")
        );
    }
    #[test]
    fn fake_callback_wakes_a_blocked_writer() {
        let sink = std::sync::Arc::new(Sink::default());
        sink.write(&vec![0; CAPACITY]).unwrap();
        let writer = sink.clone();
        let thread = std::thread::spawn(move || writer.write(&[123, -123]));
        sink.render(&mut [0; CAPACITY], |s| s);
        thread.join().unwrap().unwrap();
        let mut out = [0; 2];
        sink.render(&mut out, |s| s);
        assert_eq!(out, [123, -123]);
    }
}
