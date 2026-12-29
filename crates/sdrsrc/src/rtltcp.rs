//! An `rtl_tcp` server: the RTL-SDR dongle's network server, and the
//! servers for other hardware that speak the same protocol.
//!
//! The protocol, as the rtl-sdr project's documentation and many client
//! write-ups describe it:
//! - **Server to client:** 12 bytes once, "RTL0", then the tuner type and
//!   the number of gain steps, each a big-endian u32; then an endless
//!   stream of unsigned 8-bit samples, I then Q, centred on 127.5.
//! - **Client to server:** 5-byte commands, a command byte and a big-endian
//!   u32 argument (`Cmd`). Nothing is acknowledged.
//!
//! Because nothing is acknowledged, a retune takes effect somewhere in the
//! bytes already on their way (the TCP window, the dongle's USB buffers).
//! The samples for `SETTLE` after a retune are therefore discarded and the
//! new centre starts after them; otherwise the first tens of milliseconds
//! of each retune would be labelled with the wrong frequency, and the
//! radio's scope would draw the old band at the new place.
//!
//! **HF.** Most dongles' tuners stop near 24 MHz. Below that a dongle with
//! direct sampling (the "V3"/"V4" kind, which samples HF on the ADC's Q
//! input) is the way in; `DirectSampling::Auto` switches it on below
//! 24 MHz and off above, so one dongle follows a radio across HF and VHF.
//!
//! **Bias tee** puts DC on the antenna socket. It is off unless the user
//! turns it on, and is never turned on by a retune.
//!
//! Receive only: there is no transmit command in this protocol.

use crate::{Command, Ctx, State};
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::{Duration, Instant};

/// Discarded after each retune (see the module comment).
const SETTLE: Duration = Duration::from_millis(60);
/// Below this the tuner usually cannot go; `Auto` direct-samples instead.
const DIRECT_BELOW_HZ: i64 = 24_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectSampling {
    Off,
    /// The ADC's I input (some home-made HF mods).
    I,
    /// The ADC's Q input: the usual HF dongle.
    Q,
    /// Q below 24 MHz, off above.
    Auto,
}

#[derive(Clone, Debug)]
pub struct Config {
    /// "host:port", e.g. "192.168.1.20:1234".
    pub address: String,
    /// The dongle's rate. 1.024 MS/s is plenty for a 192 kHz radio
    /// picture and half the network and CPU of 2.048.
    pub sample_rate: u32,
    /// Tuner gain in dB, or None for the tuner's automatic gain.
    pub gain_db: Option<f32>,
    /// Crystal correction, parts per million.
    pub ppm: i32,
    pub direct_sampling: DirectSampling,
    pub bias_tee: bool,
    /// The RTL2832's digital AGC (usually best off; the radio has its own).
    pub rtl_agc: bool,
    /// E4000 tuners only: move the LO so its DC spike leaves the band.
    pub offset_tuning: bool,
    /// Where the centre starts.
    pub start_hz: i64,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            address: "127.0.0.1:1234".into(),
            sample_rate: 1_024_000,
            gain_db: None,
            ppm: 0,
            direct_sampling: DirectSampling::Auto,
            bias_tee: false,
            rtl_agc: false,
            offset_tuning: false,
            start_hz: 14_100_000,
        }
    }
}

/// The command bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Cmd {
    Frequency = 0x01,
    SampleRate = 0x02,
    /// 0 automatic, 1 manual.
    GainMode = 0x03,
    /// Tenths of a dB.
    Gain = 0x04,
    FreqCorrection = 0x05,
    IfGain = 0x06,
    TestMode = 0x07,
    AgcMode = 0x08,
    /// 0 off, 1 I branch, 2 Q branch.
    DirectSampling = 0x09,
    OffsetTuning = 0x0a,
    RtlXtal = 0x0b,
    TunerXtal = 0x0c,
    GainByIndex = 0x0d,
    BiasTee = 0x0e,
}

pub fn command(cmd: Cmd, arg: u32) -> [u8; 5] {
    let a = arg.to_be_bytes();
    [cmd as u8, a[0], a[1], a[2], a[3]]
}

/// The tuner named in the header, and the centres it is known to reach.
pub fn tuner(kind: u32) -> (&'static str, Option<(i64, i64)>) {
    match kind {
        1 => ("Elonics E4000", Some((52_000_000, 2_200_000_000))),
        2 => ("Fitipower FC0012", Some((22_000_000, 948_600_000))),
        3 => ("Fitipower FC0013", Some((22_000_000, 1_100_000_000))),
        4 => ("FCI FC2580", Some((146_000_000, 924_000_000))),
        5 => ("Rafael R820T", Some((24_000_000, 1_766_000_000))),
        6 => ("Rafael R828D", Some((24_000_000, 1_766_000_000))),
        _ => ("unknown tuner", None),
    }
}

/// What a dongle sampling its ADC directly can hear (half its 28.8 MHz
/// clock, less a little).
const DIRECT_RANGE: (i64, i64) = (500_000, 28_800_000);

fn direct_mode(cfg: DirectSampling, hz: i64) -> u32 {
    match cfg {
        DirectSampling::Off => 0,
        DirectSampling::I => 1,
        DirectSampling::Q => 2,
        DirectSampling::Auto if hz < DIRECT_BELOW_HZ => 2,
        DirectSampling::Auto => 0,
    }
}

pub(crate) fn run(cfg: Config, ctx: &mut Ctx) {
    ctx.set(|s| {
        s.follow_offset_hz = s.rate as i64 / 4;
        s.facts.push(("Server".into(), cfg.address.clone()));
    });
    let mut backoff = Duration::from_secs(2);
    let mut centre = cfg.start_hz;
    let mut gain = cfg.gain_db;
    while !ctx.stopping() {
        ctx.set(|s| {
            s.state = State::Connecting;
            s.message = format!("Connecting to {}", cfg.address);
        });
        match session(&cfg, ctx, &mut centre, &mut gain) {
            Ok(()) => return,
            Err(Fail::Fatal(msg, detail)) => {
                ctx.set(|s| {
                    s.state = State::Failed;
                    s.message = msg;
                    s.detail = detail;
                });
                return;
            }
            Err(Fail::Retry(msg, detail, streamed)) => {
                if streamed {
                    backoff = Duration::from_secs(2);
                }
                ctx.set(|s| {
                    s.state = State::Waiting;
                    s.message = msg;
                    s.detail = detail;
                });
                if !ctx.pause(backoff) {
                    return;
                }
                backoff = (backoff * 2).min(Duration::from_secs(60));
            }
        }
    }
}

/// What the samples mean in dBm: a typical figure for a fixed tuner gain;
/// otherwise (the tuner's automatic gain, or direct sampling, which goes
/// round the tuner) estimated from the band noise.
fn level(ctx: &mut Ctx, gain: Option<f32>, direct: u32) {
    match gain {
        Some(db) if direct == 0 => ctx.feed.set_level(crate::level::Level {
            full_scale_dbm: crate::level::RTL_FULL_SCALE_DBM_AT_0DB - db,
            from: crate::level::From::TunerGain,
        }),
        _ => ctx.feed.estimate_level(),
    }
}

enum Fail {
    /// Retrying will not help (not an rtl_tcp server).
    Fatal(String, String),
    /// Try again; the bool says whether it had been streaming.
    Retry(String, String, bool),
}

fn session(cfg: &Config, ctx: &mut Ctx, centre: &mut i64, gain: &mut Option<f32>) -> Result<(), Fail> {
    let addr = cfg.address.as_str();
    let addrs: Vec<_> = addr
        .to_socket_addrs()
        .map_err(|e| Fail::Fatal(format!("\"{addr}\" isn't an address I can look up"), e.to_string()))?
        .collect();
    let mut sock = None;
    let mut last = String::new();
    for a in &addrs {
        match TcpStream::connect_timeout(a, Duration::from_secs(5)) {
            Ok(s) => {
                sock = Some(s);
                break;
            }
            Err(e) => last = e.to_string(),
        }
    }
    let mut sock = sock.ok_or_else(|| Fail::Retry(format!("Can't reach {addr}; is rtl_tcp running?"), last, false))?;
    let _ = sock.set_nodelay(true);
    sock.set_read_timeout(Some(Duration::from_secs(5))).ok();
    let mut hdr = [0u8; 12];
    sock.read_exact(&mut hdr)
        .map_err(|e| Fail::Retry(format!("{addr} answered but sent nothing"), e.to_string(), false))?;
    if &hdr[..4] != b"RTL0" {
        return Err(Fail::Fatal(
            format!("{addr} isn't an rtl_tcp server"),
            format!("header {:02x?}", &hdr[..4]),
        ));
    }
    let kind = u32::from_be_bytes(hdr[4..8].try_into().unwrap());
    let gains = u32::from_be_bytes(hdr[8..12].try_into().unwrap());
    let (name, tuner_range) = tuner(kind);
    let range = |hz: i64| {
        if direct_mode(cfg.direct_sampling, hz) != 0 {
            Some(DIRECT_RANGE)
        } else {
            tuner_range
        }
    };
    let both = match (cfg.direct_sampling, tuner_range) {
        (DirectSampling::Auto, Some((_, hi))) => Some((DIRECT_RANGE.0, hi)),
        _ => range(*centre),
    };
    ctx.set(|s| {
        s.facts.retain(|(k, _)| k == "Server");
        s.facts.push(("Tuner".into(), name.into()));
        s.facts.push(("Gain steps".into(), gains.to_string()));
        s.range_hz = both;
    });

    let send = |sock: &mut TcpStream, c: Cmd, a: u32| -> Result<(), Fail> {
        sock.write_all(&command(c, a))
            .map_err(|e| Fail::Retry(format!("Lost the connection to {addr}"), e.to_string(), true))
    };
    let set_gain = |sock: &mut TcpStream, g: Option<f32>| -> Result<(), Fail> {
        match g {
            None => send(sock, Cmd::GainMode, 0),
            Some(db) => {
                send(sock, Cmd::GainMode, 1)?;
                send(sock, Cmd::Gain, (db * 10.0).round().max(0.0) as u32)
            }
        }
    };
    send(&mut sock, Cmd::SampleRate, cfg.sample_rate)?;
    send(&mut sock, Cmd::FreqCorrection, cfg.ppm as u32)?;
    send(&mut sock, Cmd::AgcMode, cfg.rtl_agc as u32)?;
    send(&mut sock, Cmd::OffsetTuning, cfg.offset_tuning as u32)?;
    send(&mut sock, Cmd::BiasTee, cfg.bias_tee as u32)?;
    set_gain(&mut sock, *gain)?;
    let mut direct = direct_mode(cfg.direct_sampling, *centre);
    send(&mut sock, Cmd::DirectSampling, direct)?;
    level(ctx, *gain, direct);
    send(&mut sock, Cmd::Frequency, *centre as u32)?;
    sock.set_read_timeout(Some(Duration::from_millis(100))).ok();

    let native = cfg.sample_rate as f64;
    let mut settle_until = Instant::now() + SETTLE;
    let mut formatted = false;
    let mut buf = vec![0u8; 65_536];
    let mut carry: Option<u8> = None;
    let mut iq: Vec<[f32; 2]> = Vec::with_capacity(32_768);
    let mut silent_since = Instant::now();
    loop {
        for c in ctx.drain() {
            match c {
                Command::Tune(hz) => {
                    let hz = hz.max(0).min(u32::MAX as i64);
                    if let Some((lo, hi)) = range(hz)
                        && (hz < lo || hz > hi) {
                            ctx.set(|s| {
                                s.message = format!(
                                    "{:.3} MHz is outside what this {name} can tune ({:.3}-{:.0} MHz)",
                                    hz as f64 / 1e6, lo as f64 / 1e6, hi as f64 / 1e6
                                )
                            });
                            continue;
                        }
                    let d = direct_mode(cfg.direct_sampling, hz);
                    if d != direct {
                        direct = d;
                        send(&mut sock, Cmd::DirectSampling, d)?;
                        level(ctx, *gain, direct);
                    }
                    send(&mut sock, Cmd::Frequency, hz as u32)?;
                    *centre = hz;
                    settle_until = Instant::now() + SETTLE;
                    formatted = false;
                }
                Command::Gain(g) => {
                    *gain = g;
                    set_gain(&mut sock, g)?;
                    level(ctx, g, direct);
                }
                // The dongle's own rate stays put; the output rate is the
                // resampler's business.
                Command::Rate(r) => ctx.feed.set_rate(r),
                Command::Stop => {}
            }
        }
        if ctx.stopping() {
            return Ok(());
        }
        let n = match sock.read(&mut buf) {
            Ok(0) => return Err(Fail::Retry(format!("{addr} closed the connection"), String::new(), true)),
            Ok(n) => n,
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                if silent_since.elapsed() > Duration::from_secs(5) {
                    return Err(Fail::Retry(format!("{addr} stopped sending samples"), String::new(), true));
                }
                continue;
            }
            Err(e) => return Err(Fail::Retry(format!("Lost the connection to {addr}"), e.to_string(), true)),
        };
        silent_since = Instant::now();
        let mut bytes = &buf[..n];
        iq.clear();
        if let Some(i) = carry.take()
            && let Some((&q, rest)) = bytes.split_first() {
                iq.push(u8_pair(i, q));
                bytes = rest;
            }
        let pairs = bytes.chunks_exact(2);
        if let [last] = pairs.remainder() {
            carry = Some(*last);
        }
        iq.extend(pairs.map(|p| u8_pair(p[0], p[1])));
        if Instant::now() < settle_until {
            continue;
        }
        if !formatted {
            ctx.feed.format(*centre, native);
            formatted = true;
            ctx.set(|s| {
                s.state = State::Streaming;
                s.message = format!("Receiving from {addr} ({name})");
                s.detail.clear();
                s.range_hz = both;
            });
        }
        ctx.feed.push(&iq);
    }
}

/// Unsigned 8-bit around 127.5 to 16-bit units.
fn u8_pair(i: u8, q: u8) -> [f32; 2] {
    [(i as f32 - 127.5) * 256.0, (q as f32 - 127.5) * 256.0]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Config as Src, Source, radio_rate};
    use std::net::TcpListener;
    use std::sync::mpsc;

    /// A server built from our reading of the protocol: header, then a
    /// tone `offset` Hz above whatever centre it was last told, at `rate`.
    /// Records every command it receives.
    fn fake(offset: f64, rate: f64, header: &'static [u8; 4]) -> (String, mpsc::Receiver<[u8; 5]>) {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = l.local_addr().unwrap().to_string();
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            let mut h = header.to_vec();
            h.extend(5u32.to_be_bytes());
            h.extend(29u32.to_be_bytes());
            if s.write_all(&h).is_err() {
                return;
            }
            let mut r = s.try_clone().unwrap();
            std::thread::spawn(move || {
                let mut c = [0u8; 5];
                while r.read_exact(&mut c).is_ok() {
                    if tx.send(c).is_err() {
                        break;
                    }
                }
            });
            let mut k = 0u64;
            let mut block = vec![0u8; 16_384];
            let start = Instant::now();
            loop {
                for p in block.as_chunks_mut::<2>().0 {
                    let a = std::f64::consts::TAU * offset * k as f64 / rate;
                    p[0] = (127.5 + 100.0 * a.cos()).round() as u8;
                    p[1] = (127.5 + 100.0 * a.sin()).round() as u8;
                    k += 1;
                }
                if s.write_all(&block).is_err() {
                    return;
                }
                // Real time, roughly, so the client's ring is not flooded.
                let due = Duration::from_secs_f64(k as f64 / rate);
                if let Some(w) = due.checked_sub(start.elapsed()) {
                    std::thread::sleep(w);
                }
            }
        });
        (addr, rx)
    }

    fn wait<T>(what: &str, mut f: impl FnMut() -> Option<T>) -> T {
        let end = Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(v) = f() {
                return v;
            }
            assert!(Instant::now() < end, "timed out waiting for {what}");
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn opens_with_rate_gain_and_frequency_then_streams_the_tone_at_its_offset() {
        let rate = 256_000.0;
        let (addr, cmds) = fake(10_000.0, rate, b"RTL0");
        let cfg = Config {
            address: addr,
            sample_rate: rate as u32,
            gain_db: Some(29.7),
            start_hz: 145_500_000,
            ..Config::default()
        };
        let out_rate = radio_rate(rate);
        assert_eq!(out_rate, 192_000);
        let mut src = Source::start(Src::RtlTcp(cfg), 48_000);
        let mut got = Vec::new();
        let mut buf = [[0i16; 2]; 4096];
        wait("samples", || {
            while let Some(c) = src.read(&mut buf) {
                assert_eq!((c.centre_hz, c.rate), (145_500_000, 48_000));
                got.extend_from_slice(&buf[..c.len]);
            }
            (got.len() > 24_000).then_some(())
        });
        let st = src.status();
        assert_eq!(st.state, State::Streaming);
        assert!(st.facts.iter().any(|(k, v)| k == "Tuner" && v == "Rafael R820T"));
        assert_eq!(st.range_hz, Some((500_000, 1_766_000_000)), "direct sampling extends an R820T to HF");
        let level = st.level.unwrap();
        assert_eq!(level.from, crate::level::From::TunerGain);
        assert!((level.full_scale_dbm - (crate::level::RTL_FULL_SCALE_DBM_AT_0DB - 29.7)).abs() < 0.01, "{level:?}");

        let sent: Vec<[u8; 5]> = cmds.try_iter().collect();
        let find = |c: Cmd| sent.iter().find(|x| x[0] == c as u8).map(|x| u32::from_be_bytes([x[1], x[2], x[3], x[4]]));
        assert_eq!(find(Cmd::SampleRate), Some(256_000));
        assert_eq!(find(Cmd::GainMode), Some(1));
        assert_eq!(find(Cmd::Gain), Some(297));
        assert_eq!(find(Cmd::Frequency), Some(145_500_000));
        assert_eq!(find(Cmd::DirectSampling), Some(0), "VHF: tuner, not direct");
        assert_eq!(find(Cmd::BiasTee), Some(0), "never DC on the antenna unless asked");

        // The tone is at +10 kHz after decimation to 48 kHz.
        let x: Vec<[f32; 2]> = got[2_000..12_000].iter().map(|v| [v[0] as f32, v[1] as f32]).collect();
        let (mut best, mut at) = (0.0, 0.0);
        for f in (-20_000..=20_000).step_by(250) {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (k, v) in x.iter().enumerate() {
                let a = -std::f64::consts::TAU * f as f64 * k as f64 / 48_000.0;
                re += v[0] as f64 * a.cos() - v[1] as f64 * a.sin();
                im += v[0] as f64 * a.sin() + v[1] as f64 * a.cos();
            }
            let m = re * re + im * im;
            if m > best {
                best = m;
                at = f as f64;
            }
        }
        assert_eq!(at, 10_000.0);
    }

    #[test]
    fn a_retune_below_24_mhz_switches_to_direct_sampling_and_relabels_after_settling() {
        let (addr, cmds) = fake(0.0, 256_000.0, b"RTL0");
        let cfg = Config { address: addr, sample_rate: 256_000, start_hz: 50_000_000, ..Config::default() };
        let mut src = Source::start(Src::RtlTcp(cfg), 48_000);
        let mut buf = [[0i16; 2]; 4096];
        wait("first samples", || src.read(&mut buf).map(|_| ()));
        src.tune(7_100_000);
        let c = wait("the new centre", || loop {
            match src.read(&mut buf) {
                Some(c) if c.centre_hz == 7_100_000 => break Some(c),
                Some(_) => continue,
                None => break None,
            }
        });
        assert!(c.discontinuity);
        let sent: Vec<[u8; 5]> = cmds.try_iter().collect();
        let ds = sent.iter().rposition(|x| x[0] == Cmd::DirectSampling as u8).unwrap();
        let fq = sent.iter().rposition(|x| x[0] == Cmd::Frequency as u8).unwrap();
        assert_eq!(sent[ds][4], 2, "Q branch");
        assert!(ds < fq, "direct sampling before the frequency it is for");
        assert_eq!(u32::from_be_bytes(sent[fq][1..].try_into().unwrap()), 7_100_000);
    }

    #[test]
    fn something_that_is_not_rtl_tcp_fails_in_plain_words() {
        let (addr, _) = fake(0.0, 48_000.0, b"HTTP");
        let mut src = Source::start(Src::RtlTcp(Config { address: addr.clone(), ..Config::default() }), 48_000);
        let st = wait("failure", || {
            let s = src.status();
            (s.state == State::Failed).then_some(s)
        });
        assert_eq!(st.message, format!("{addr} isn't an rtl_tcp server"));
        src.stop();
    }

    #[test]
    fn nobody_listening_means_waiting_to_retry_not_failing() {
        let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let mut src = Source::start(Src::RtlTcp(Config { address: format!("127.0.0.1:{port}"), ..Config::default() }), 48_000);
        let st = wait("waiting", || {
            let s = src.status();
            (s.state == State::Waiting && s.retry_in.is_some()).then_some(s)
        });
        assert!(st.message.starts_with("Can't reach 127.0.0.1:"), "{}", st.message);
        let t = Instant::now();
        src.stop();
        assert!(t.elapsed() < Duration::from_secs(1), "stop does not wait out the backoff");
    }
}
