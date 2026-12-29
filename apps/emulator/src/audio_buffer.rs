//! Mono 48 kHz Board PCM to the device clock. No device or firmware is needed
//! to exercise this policy. Any unpaced speed (Fastest, Faithful) deliberately
//! drops PCM; it cannot queue guest time for later playback. Muting also
//! discards, including old tails.
use crate::pace::Speed;
use std::collections::VecDeque;

const RATE: f64 = 48_000.0;
const TARGET: usize = 48 * 60;
const MAX: usize = 48 * 160;

pub struct Buffer {
    samples: VecDeque<i16>,
    phase: f64,
    buffering: bool,
    muted: bool,
    volume: f32,
    speed: Speed,
    pub error: Option<String>,
}
impl Default for Buffer {
    fn default() -> Self {
        Self {
            samples: VecDeque::with_capacity(MAX),
            phase: 0.0,
            buffering: true,
            muted: true,
            volume: 0.5,
            speed: Speed::Fastest,
            error: None,
        }
    }
}
impl Buffer {
    pub fn configure(&mut self, muted: bool, volume: f32, speed: Speed) {
        let volume = if volume.is_finite() {
            volume.clamp(0.0, 1.0)
        } else {
            0.5
        };
        if (self.muted, self.volume, self.speed) != (muted, volume, speed) {
            self.error = None; // an explicit control change permits a device retry
        }
        if self.muted != muted || self.speed != speed {
            self.clear();
        }
        self.muted = muted;
        self.volume = volume;
        self.speed = speed;
    }
    pub fn set_speed(&mut self, speed: Speed) {
        self.configure(self.muted, self.volume, speed);
    }
    pub fn enabled(&self) -> bool {
        !self.muted && self.speed.paced()
    }
    fn clear(&mut self) {
        self.samples.clear();
        self.phase = 0.0;
        self.buffering = true;
    }
    pub fn push(&mut self, pcm: &[i16]) {
        if !self.enabled() || self.error.is_some() {
            self.clear();
            return;
        }
        for &s in pcm {
            if self.samples.len() == MAX {
                // A stalled device or fast producer skips to recent audio,
                // never allocates another queue or accumulates old seconds.
                self.samples.drain(..MAX - TARGET);
                self.phase = 0.0;
            }
            self.samples.push_back(s);
        }
    }
    /// Linear interpolation supports the device's native sample rate, with
    /// one persistent fractional phase across callbacks. Underruns restart
    /// the 60 ms prebuffer; silence never leaves a stale tail to replay.
    pub fn sample(&mut self, output_rate: u32) -> f32 {
        if !self.enabled() || self.error.is_some() {
            self.clear();
            return 0.0;
        }
        if self.buffering {
            if self.samples.len() < TARGET {
                return 0.0;
            }
            self.buffering = false;
        }
        let step = RATE / output_rate.max(1) as f64;
        let consume = (self.phase + step).floor() as usize;
        if self.samples.len() < (consume + 1).max(2) {
            self.clear();
            return 0.0;
        }
        let a = self.samples[0] as f64;
        let b = self.samples[1] as f64;
        let value = a + (b - a) * self.phase;
        self.phase += step;
        self.samples.drain(..consume);
        self.phase -= consume as f64;
        (value / 32768.0) as f32 * self.volume
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn playing() -> Buffer {
        let mut b = Buffer::default();
        b.configure(false, 1.0, Speed::RealTime);
        b
    }
    #[test]
    fn default_mute_and_fastest_drop_without_building_a_queue() {
        let mut b = Buffer::default();
        for _ in 0..100 {
            b.push(&[1000; 1024]);
        }
        assert!(b.samples.is_empty());
        b.configure(false, 1.0, Speed::Fastest);
        b.push(&[1000; MAX * 4]);
        assert!(b.samples.is_empty());
        assert_eq!(b.sample(48_000), 0.0);
    }
    #[test]
    fn bursts_are_bounded_and_keep_recent_pcm() {
        let mut b = playing();
        b.push(&[1000; MAX]);
        b.push(&[2000; MAX * 10]);
        assert!(b.samples.len() <= MAX);
        assert_eq!(b.samples.front(), Some(&2000));
        assert_eq!(b.samples.back(), Some(&2000));
    }
    #[test]
    fn prebuffer_and_underrun_produce_silence_then_rebuffer() {
        let mut b = playing();
        b.push(&[1000; TARGET - 1]);
        assert_eq!(b.sample(48_000), 0.0);
        b.push(&[1000]);
        assert_eq!(b.sample(48_000), 1000.0 / 32768.0);
        for _ in 0..TARGET {
            b.sample(48_000);
        }
        assert_eq!(b.sample(48_000), 0.0);
        b.push(&[2000; TARGET - 1]);
        assert_eq!(b.sample(48_000), 0.0);
        b.push(&[2000]);
        assert_eq!(b.sample(48_000), 2000.0 / 32768.0);
    }
    #[test]
    fn resampling_preserves_phase_and_consumes_on_the_device_clock() {
        let mut b = playing();
        b.push(&(0..MAX as i16).collect::<Vec<_>>());
        for i in 0..100 {
            assert!((b.sample(96_000) - i as f32 * 0.5 / 32768.0).abs() < 1e-7);
        }
        assert_eq!(b.samples.len(), MAX - 50);
        b.clear();
        b.push(&(0..MAX as i16).collect::<Vec<_>>());
        for i in 0..441 {
            let want = i as f32 * 48_000.0 / 44_100.0 / 32768.0;
            assert!((b.sample(44_100) - want).abs() < 1e-6);
        }
        assert!((b.samples.len() as isize - (MAX - 480) as isize).abs() <= 1);
    }
    #[test]
    fn mute_speed_change_and_volume_take_effect_without_old_tails() {
        let mut b = playing();
        b.push(&[1000; TARGET]);
        b.configure(false, 0.25, Speed::RealTime);
        assert_eq!(b.sample(48_000), 250.0 / 32768.0);
        b.configure(true, 0.25, Speed::RealTime);
        assert_eq!(b.sample(48_000), 0.0);
        b.configure(false, 1.0, Speed::RealTime);
        assert_eq!(b.sample(48_000), 0.0);
        b.push(&[1000; TARGET]);
        b.configure(false, 1.0, Speed::Fastest);
        b.configure(false, 1.0, Speed::RealTime);
        assert_eq!(b.sample(48_000), 0.0);
    }
}
