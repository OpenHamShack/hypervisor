//! Receive signal sources for the PC emulator: somewhere real for an
//! emulated radio to listen to, since a PC has no RF front end.
//!
//! A [`Source`] runs one receiver on its own thread and hands the emulator
//! complex 16-bit samples at the rate the radio asked for, each run of them
//! labelled with the centre frequency it was taken at, through a ring that
//! drops rather than blocks (`ring`). The emulator moves the source with
//! [`Source::tune`] (or [`Source::follow`], which retunes only when the
//! radio's dial leaves the band the source covers) and shows
//! [`Source::status`] in its Receiver panel.
//!
//! Sources, all written here from public descriptions and from watching
//! real servers (no third-party client code was read):
//! - [`rtltcp`]: an `rtl_tcp` server, and the servers that speak its
//!   protocol for other hardware;
//! - [`kiwi`]: a public KiwiSDR over WebSocket (12 kHz of I/Q, plus its
//!   waterfall for a wider picture), with the public receiver directory;
//! - [`wav`]: an I/Q recording, looped, at real time or the emulator's pace;
//! - [`spyserver`]: not implemented, for the reason given there.
//!
//! **What a radio needs (phase 2).** Every radio's receive input ends in
//! `parts::iq::Chain::new(rate, centre)`, which takes I/Q as `[i32; 2]` in
//! the 16-bit range (full scale = -30 dBm on its relative meter) and halves
//! the rate up to four times to 25 kHz or less; the IC-7610's wire frame
//! also insists the rate is 8-200 kHz and halves evenly. So ask for
//! [`radio_rate`]'s choice (48 000 or 96 000 Hz for a wideband source,
//! 12 000 for a KiwiSDR), feed each [`Chunk`] straight into the chain, and
//! rebuild the chain whenever a chunk's `centre_hz` or `rate` differs from
//! the last (`discontinuity` says so).

pub mod geo;
mod http;
pub mod kiwi;
pub mod level;
pub mod resample;
pub mod ring;
pub mod rtltcp;
pub mod spyserver;
pub mod wav;
mod ws;

pub use ring::Chunk;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// How long the ring holds at the output rate: enough to ride out a
/// stalled frame on a slow PC, short enough that a retune is heard soon.
const RING_SECONDS: f64 = 0.5;

/// Which receiver, and how to reach it.
#[derive(Clone, Debug)]
pub enum Config {
    RtlTcp(rtltcp::Config),
    Kiwi(kiwi::Config),
    Wav(wav::Config),
    SpyServer(spyserver::Config),
}

/// The output rate to ask for, given what the source can deliver: the
/// largest of 12 000 x 2^k (k = 0..4, so 12 to 192 kHz) at or below it.
/// Every radio's chain accepts these, and each halves exactly to its
/// demodulator's 12 or 24 kHz. A wider rate only widens the scope picture;
/// the radio's own scope shows +/- rate/2 around the source centre.
pub fn radio_rate(native_hz: f64) -> u32 {
    let mut r = 12_000u32;
    while r < 192_000 && (r * 2) as f64 <= native_hz {
        r *= 2;
    }
    r
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Not started, or stopped by the app.
    Idle,
    Connecting,
    Streaming,
    /// Lost the server; trying again in `Status::retry_in`.
    Waiting,
    /// A recording played to its end without looping.
    Ended,
    /// Will not work without the user changing something (`message`).
    Failed,
}

/// What the Receiver panel shows. All text is plain words for a user, not
/// a log line; `detail` holds the technical reason for a bug report.
#[derive(Clone, Debug)]
pub struct Status {
    pub state: State,
    /// "rtl_tcp", "KiwiSDR", "Recording", "SpyServer".
    pub kind: &'static str,
    /// e.g. "Listening to G4ABC, Edinburgh" or "Can't reach 10.0.0.2:1234".
    pub message: String,
    pub detail: String,
    /// The centre the samples now arriving were taken at.
    pub centre_hz: Option<i64>,
    /// The hardware's rate, which may be fractional (a GPS-corrected Kiwi).
    pub native_rate: Option<f64>,
    /// The rate the samples are delivered at.
    pub rate: u32,
    /// Lowest and highest centre this receiver can tune to.
    pub range_hz: Option<(i64, i64)>,
    /// Whether `tune` does anything (a recording is fixed).
    pub tunable: bool,
    /// Samples delivered and lost (ring overflow or network gaps), at the
    /// output rate.
    pub received: u64,
    pub dropped: u64,
    /// Seconds until the next attempt, while `Waiting`.
    pub retry_in: Option<Duration>,
    /// The receiver's own signal reading, when it gives one (a Kiwi's
    /// S-meter), dBm.
    pub signal_dbm: Option<f32>,
    /// What the samples mean in dBm at the antenna (`level`), once known.
    pub level: Option<level::Level>,
    /// Source-specific facts for the panel ("R820T tuner", "3 of 8 users").
    pub facts: Vec<(String, String)>,
    /// How `follow` places the centre: this far from the dial (an RTL
    /// dongle's DC spike is kept off the frequency being listened to).
    pub follow_offset_hz: i64,
}

impl Status {
    fn new(kind: &'static str, rate: u32) -> Self {
        Status {
            state: State::Idle,
            kind,
            message: String::new(),
            detail: String::new(),
            centre_hz: None,
            native_rate: None,
            rate,
            range_hz: None,
            tunable: true,
            received: 0,
            dropped: 0,
            retry_in: None,
            signal_dbm: None,
            level: None,
            facts: Vec::new(),
            follow_offset_hz: 0,
        }
    }
}

/// Requests from the app to a source's thread.
#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Tune(i64),
    /// The output rate; a source with a choice of hardware rates picks the
    /// nearest it can at or above this.
    Rate(u32),
    /// Tuner gain in dB, or None for the receiver's automatic gain.
    Gain(Option<f32>),
    Stop,
}

/// The source thread's half: status, commands and the sample feed.
pub(crate) struct Ctx {
    pub status: Arc<Mutex<Status>>,
    pub commands: Receiver<Command>,
    pub stop: Arc<AtomicBool>,
    pub feed: Feed,
}

impl Ctx {
    pub fn set(&self, f: impl FnOnce(&mut Status)) {
        if let Ok(mut s) = self.status.lock() {
            f(&mut s);
        }
    }
    pub fn stopping(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }
    /// Wait between attempts without missing a stop.
    pub fn pause(&self, d: Duration) -> bool {
        let end = Instant::now() + d;
        while Instant::now() < end {
            if self.stopping() {
                return false;
            }
            let left = end - Instant::now();
            self.set(|s| s.retry_in = Some(left));
            std::thread::sleep(left.min(Duration::from_millis(100)));
        }
        self.set(|s| s.retry_in = None);
        !self.stopping()
    }
    /// The latest of each kind of command waiting (a dial spun quickly
    /// sends dozens of tunes; only the last matters).
    pub fn drain(&self) -> Vec<Command> {
        let mut tune = None;
        let mut rate = None;
        let mut gain = None;
        let mut stop = false;
        while let Ok(c) = self.commands.try_recv() {
            match c {
                Command::Tune(h) => tune = Some(h),
                Command::Rate(r) => rate = Some(r),
                Command::Gain(g) => gain = Some(g),
                Command::Stop => stop = true,
            }
        }
        if stop {
            self.stop.store(true, Ordering::Relaxed);
        }
        let mut v = Vec::new();
        v.extend(rate.map(Command::Rate));
        v.extend(gain.map(Command::Gain));
        v.extend(tune.map(Command::Tune));
        v
    }
}

/// Native samples in, output-rate samples into the ring.
pub(crate) struct Feed {
    producer: ring::Producer,
    resampler: Option<resample::Resampler>,
    rate: u32,
    centre: Option<i64>,
    native: f64,
    start: Instant,
    scratch: Vec<[f32; 2]>,
    out: Vec<[i16; 2]>,
    status: Arc<Mutex<Status>>,
    received: u64,
    lost: f64,
    /// Measuring the noise floor, for a source that cannot say its level.
    noise: Option<level::NoiseFloor>,
}

impl Feed {
    /// The source cannot say what its samples mean in dBm: estimate it
    /// from the band noise of the samples that follow (`level`), again
    /// after every retune.
    pub fn estimate_level(&mut self) {
        self.noise = Some(level::NoiseFloor::default());
    }

    /// The source knows its level: no estimate.
    pub fn set_level(&mut self, l: level::Level) {
        self.noise = None;
        if let Ok(mut s) = self.status.lock() {
            s.level = Some(l);
        }
    }

    /// The centre and native rate of the samples about to be pushed. A
    /// change starts a new run and forgets the resampler's history.
    pub fn format(&mut self, centre_hz: i64, native_rate: f64) {
        let same_rate = self.resampler.as_ref().is_some_and(|r| r.in_rate() == native_rate && r.out_rate() == self.rate);
        if !same_rate {
            self.resampler = Some(resample::Resampler::new(native_rate, self.rate));
        } else if self.centre != Some(centre_hz)
            && let Some(r) = &mut self.resampler {
                r.reset();
            }
        if self.noise.is_some() && self.centre != Some(centre_hz) {
            self.noise = Some(level::NoiseFloor::default());
        }
        self.native = native_rate;
        self.centre = Some(centre_hz);
        self.producer.set_format(centre_hz, self.rate);
        if let Ok(mut s) = self.status.lock() {
            s.centre_hz = Some(centre_hz);
            s.native_rate = Some(native_rate);
            s.rate = self.rate;
        }
    }

    /// A join in otherwise continuous samples (a loop): new run, no gap.
    pub fn split(&mut self) {
        self.producer.split();
        if let Some(r) = &mut self.resampler {
            r.reset();
        }
    }

    pub fn set_rate(&mut self, rate: u32) {
        if rate != self.rate && rate > 0 {
            self.rate = rate;
            self.resampler = None;
            if let Some(c) = self.centre {
                let n = self.native;
                self.format(c, n);
            }
        }
    }

    /// Native samples the source knows it missed.
    pub fn lose(&mut self, native: u64) {
        self.lost += native as f64 * self.rate as f64 / self.native.max(1.0);
        let n = self.lost as u64;
        self.lost -= n as f64;
        self.producer.lose(n);
        if let Some(r) = &mut self.resampler {
            r.reset();
        }
    }

    /// Samples in 16-bit units (full scale +/-32767), at the native rate.
    pub fn push(&mut self, samples: &[[f32; 2]]) {
        let Some(r) = &mut self.resampler else { return };
        self.scratch.clear();
        r.process(samples, &mut self.scratch);
        self.out.clear();
        self.out.extend(self.scratch.iter().map(|&x| resample::to_i16(x)));
        let t = self.start.elapsed().as_nanos() as u64;
        self.producer.push(t, &self.out);
        self.received += self.out.len() as u64;
        let estimate = match (&mut self.noise, self.centre) {
            (Some(n), Some(centre)) => n.push(&self.out, self.rate).map(|floor| level::Level {
                full_scale_dbm: level::full_scale_for_floor(floor, centre),
                from: level::From::NoiseFloor,
            }),
            _ => None,
        };
        if let Ok(mut s) = self.status.lock() {
            s.received = self.received;
            if estimate.is_some() {
                s.level = estimate;
            }
        }
    }

    /// For a recording at the emulator's pace: wait until the ring has
    /// room for about `native` input samples' worth of output.
    pub fn wait_for_room(&self, native: usize, timeout: Duration) -> bool {
        let n = (native as f64 * self.rate as f64 / self.native.max(1.0)).ceil() as usize + 1;
        self.producer.wait_for_room(n, timeout)
    }
}

/// One receiver on its own thread. Dropping it stops the thread.
pub struct Source {
    consumer: ring::Consumer,
    commands: Sender<Command>,
    status: Arc<Mutex<Status>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    last_tune: Option<i64>,
}

impl Source {
    /// Start `config`, delivering samples at `rate` Hz (see [`radio_rate`]).
    pub fn start(config: Config, rate: u32) -> Source {
        let rate = rate.max(1000);
        let cap = (rate as f64 * RING_SECONDS) as usize;
        let (producer, consumer) = ring::ring(cap.max(4096));
        let kind = match &config {
            Config::RtlTcp(_) => "rtl_tcp",
            Config::Kiwi(_) => "KiwiSDR",
            Config::Wav(_) => "Recording",
            Config::SpyServer(_) => "SpyServer",
        };
        let status = Arc::new(Mutex::new(Status::new(kind, rate)));
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();
        let ctx = Ctx {
            status: status.clone(),
            commands: rx,
            stop: stop.clone(),
            feed: Feed {
                producer,
                resampler: None,
                rate,
                centre: None,
                native: rate as f64,
                start: Instant::now(),
                scratch: Vec::new(),
                out: Vec::new(),
                status: status.clone(),
                received: 0,
                lost: 0.0,
                noise: None,
            },
        };
        let thread = std::thread::Builder::new()
            .name(format!("sdrsrc {kind}"))
            .spawn(move || {
                let mut ctx = ctx;
                match config {
                    Config::RtlTcp(c) => rtltcp::run(c, &mut ctx),
                    Config::Kiwi(c) => kiwi::run(c, &mut ctx),
                    Config::Wav(c) => wav::run(c, &mut ctx),
                    Config::SpyServer(c) => spyserver::run(c, &mut ctx),
                }
                ctx.set(|s| {
                    if !matches!(s.state, State::Failed | State::Ended) {
                        s.state = State::Idle;
                    }
                    s.retry_in = None;
                });
            })
            .ok();
        Source { consumer, commands: tx, status, stop, thread, last_tune: None }
    }

    /// Up to `out.len()` samples of one centre and rate; never waits.
    pub fn read(&mut self, out: &mut [[i16; 2]]) -> Option<Chunk> {
        self.consumer.read(out)
    }

    /// Samples ready to read.
    pub fn available(&self) -> usize {
        self.consumer.available()
    }

    /// Drop what is queued so the next read is the newest sample.
    pub fn skip_to_live(&mut self) {
        self.consumer.skip_to_live();
    }

    /// Put the source's centre at `hz`. Tunes are coalesced on the source's
    /// thread, so calling this for every step of a spinning dial is fine.
    pub fn tune(&mut self, hz: i64) {
        self.last_tune = Some(hz);
        let _ = self.commands.send(Command::Tune(hz));
    }

    /// Retune only if `dial_hz`, with `half_width_hz` of passband either
    /// side, would fall outside the middle 80% of what the source covers.
    /// Returns the centre asked for, if it asked.
    pub fn follow(&mut self, dial_hz: i64, half_width_hz: i64) -> Option<i64> {
        let (centre, rate, offset, range, tunable) = {
            let s = self.status.lock().ok()?;
            (s.centre_hz, s.rate, s.follow_offset_hz, s.range_hz, s.tunable)
        };
        if !tunable {
            return None;
        }
        let edge = (rate as i64 / 2) * 8 / 10;
        let here = self.last_tune.or(centre);
        let inside = here.is_some_and(|c| (dial_hz - c).abs() + half_width_hz <= edge);
        if inside {
            return None;
        }
        let mut want = dial_hz + offset;
        if let Some((lo, hi)) = range {
            want = want.clamp(lo, hi);
        }
        if Some(want) == self.last_tune {
            return None;
        }
        self.tune(want);
        Some(want)
    }

    /// Change the output rate. Samples after the change carry the new rate
    /// in their chunk.
    pub fn set_rate(&mut self, rate: u32) {
        let _ = self.commands.send(Command::Rate(rate));
    }

    pub fn set_gain(&mut self, db: Option<f32>) {
        let _ = self.commands.send(Command::Gain(db));
    }

    pub fn status(&self) -> Status {
        let mut s = self.status.lock().map(|s| s.clone()).unwrap_or_else(|e| e.into_inner().clone());
        s.dropped = self.consumer.dropped();
        s
    }

    /// Stop the thread and wait for it (at most a few hundred ms: every
    /// source reads with a short timeout).
    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        let _ = self.commands.send(Command::Stop);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for Source {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn radio_rates_halve_to_the_demodulators_rate() {
        assert_eq!(radio_rate(2_400_000.0), 192_000);
        assert_eq!(radio_rate(96_000.0), 96_000);
        assert_eq!(radio_rate(50_000.0), 48_000);
        assert_eq!(radio_rate(12_001.1), 12_000);
        assert_eq!(radio_rate(8_000.0), 12_000);
        for r in [12_000u32, 24_000, 48_000, 96_000, 192_000] {
            // parts::iq's rule: halve while above 25 kHz, at most 4 times;
            // the IC-7610's: halving must be exact.
            let mut a = r;
            let mut k = 0;
            while a > 25_000 && k < 4 {
                assert_eq!(a % 2, 0);
                a /= 2;
                k += 1;
            }
            assert!(a <= 25_000, "{r}");
        }
    }
}
