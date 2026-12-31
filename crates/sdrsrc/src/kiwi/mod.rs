//! A public KiwiSDR: one receiver channel's I/Q over WebSocket, and
//! (`Waterfall`) its spectrum rows for a wider picture.
//!
//! **The protocol**, as watched on two public v1.902 receivers on 29
//! December 2026 (no client source was read; kiwiclient is GPL-2.0):
//! - Connect `ws://host:port/<unix time>/SND` (or `/W/F` for the
//!   waterfall). Every message either way is a binary frame whose first
//!   three bytes say what it is: `MSG` (text, space-separated key=value),
//!   `SND`, `W/F`.
//! - The client says `SET auth t=kiwi p=<password>` and `SET ident_user=`,
//!   the name the receiver's owner sees in their user list.
//! - The server answers with `MSG` facts (`rx_chans=8`, `badp=0` for a
//!   password accepted, ...), then `sample_rate=11998.9313`, the
//!   GPS-corrected true rate, nominally 12 000 (some receivers run 20 250).
//! - The client asks for I/Q: `SET mod=iq low_cut=-5000 high_cut=5000
//!   freq=<kHz, 3 decimals>`, a fixed gain (`SET agc=0 ... manGain=50`),
//!   `SET compression=0` (otherwise the audio is ADPCM), `SET AR OK
//!   in=12000 out=48000`, and `SET keepalive` every few seconds.
//! - `SND` frames: a flags byte (0x08 in I/Q mode), a little-endian u32
//!   sequence number, the S-meter as a big-endian u16 (dBm = v/10 - 127),
//!   ten bytes of GPS time, then big-endian i16 pairs, I then Q, centred on
//!   `freq` (240 or 512 pairs a frame). Checked with a broadcast carrier:
//!   909 kHz appears at -1000 Hz tuned to 910 and at -2000 tuned to 911.
//! - A receiver can accept the connection and then send nothing (one did
//!   above 1 MHz for a guest); that is reported, not waited on forever.
//!
//! **Manners.** One channel only (a public Kiwi has a handful, shared with
//! the world); the client names itself honestly in `ident_user` and the
//! HTTP User-Agent; a refused password stops it rather than retrying; a
//! full receiver or a dropped connection is retried with a backoff that
//! starts at 5 s and doubles to 5 minutes, and at least a minute after
//! "all channels busy"; it never connects a second socket for audio.
//! The waterfall is a second connection, as the Kiwi's own web page makes,
//! and is off unless the app starts it.
//!
//! **Coverage:** 0-30 MHz, whatever a receiver's listing claims above that.
//!
//! **Waterfall calibration.** The W/F bytes are raw: one receiver's own
//! page applies an admin-set "waterfall calibration" (`wf_cal`) before
//! drawing them, and a separate, usually different, `sm_cal` before
//! showing its S-meter - both client-side, neither on the wire. The
//! public receiver directory (`directory`, fetched legitimately; no
//! client source read) publishes both per receiver: surveyed on 786
//! active ones on 30 December 2026, `wf_cal` was -13 or -11 for 84% of
//! them (the KiwiSDR software's own two factory defaults - -13 unmodified,
//! -11 after a firmware upgrade that left it behind while `sm_cal` was
//! recalibrated to -16), and only -13/-13 or -16/-11 account for 88% of
//! receivers between them. Since we connect without a password and
//! cannot read a given receiver's own `wf_cal`, [`parse_wf`] applies
//! [`WF_CAL_DB`], the commoner of the two bare-byte-to-S-meter gaps those
//! defaults leave (-11, not 0): a live comparison against a real
//! receiver's own S-meter (sdr.rogerh.co.nz, 10.136 MHz, 30 December 2026)
//! found the uncorrected bytes read a consistent 11-14 dB above it. Good
//! for a picture, not a meter - like [`crate::level::RTL_FULL_SCALE_DBM_AT_0DB`],
//! right to within the 2-5 dB an individual receiver's own calibration
//! choice can still leave.

pub mod directory;

use crate::ws::{Message, Ws, WsError};
use crate::{Command, Ctx, State};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const TOP_HZ: i64 = 30_000_000;
/// Discarded after a retune: the Kiwi does not say which frame is the new
/// frequency, and a few frames are already on their way.
const SETTLE: Duration = Duration::from_millis(150);
const KEEPALIVE: Duration = Duration::from_secs(5);
/// Connected but no samples for this long: something is refusing us.
const SILENT: Duration = Duration::from_secs(10);

#[derive(Clone, Debug)]
pub struct Config {
    pub host: String,
    pub port: u16,
    /// Blank for public receivers.
    pub password: String,
    /// What the receiver's owner sees in their user list.
    pub user: String,
    /// Shown in messages ("Listening to <name>").
    pub name: String,
    pub start_hz: i64,
    /// The receiver's own coverage if its listing gives one (clamped to
    /// 0-30 MHz either way).
    pub range_hz: Option<(i64, i64)>,
    /// Kiwi manual gain 0-120, or None for its AGC. Fixed gain suits a
    /// radio model, which runs its own AGC.
    pub gain: Option<u8>,
}

impl Config {
    pub fn new(host: &str, port: u16) -> Config {
        Config {
            host: host.into(),
            port,
            password: String::new(),
            user: "OpenHamShack emulator".into(),
            name: format!("{host}:{port}"),
            start_hz: 7_100_000,
            range_hz: None,
            gain: Some(50),
        }
    }
}

/// "host:port" or "http://host:port/..." as typed by a user.
pub fn parse_address(s: &str) -> Result<(String, u16), String> {
    let t = s.trim();
    let t = t.strip_prefix("http://").or_else(|| t.strip_prefix("ws://")).unwrap_or(t);
    let t = t.split('/').next().unwrap_or("");
    let (h, p) = match t.rsplit_once(':') {
        Some((h, p)) => (h, p.parse::<u16>().map_err(|_| format!("\"{p}\" isn't a port number"))?),
        None => (t, 8073),
    };
    if h.is_empty() || h.contains(char::is_whitespace) {
        return Err("enter the receiver as host:port, e.g. kiwi.example.org:8073".into());
    }
    Ok((h.to_string(), p))
}

fn url_encode(s: &str) -> String {
    s.bytes()
        .map(|b| if b.is_ascii_alphanumeric() || b"-_.~".contains(&b) { (b as char).to_string() } else { format!("%{b:02X}") })
        .collect()
}

/// The key=value pairs of a `MSG` frame.
pub fn msg_pairs(text: &str) -> Vec<(&str, &str)> {
    text.split(' ').filter(|s| !s.is_empty()).map(|kv| kv.split_once('=').unwrap_or((kv, ""))).collect()
}

/// One `SND` frame, I/Q mode.
#[derive(Debug, PartialEq)]
pub struct Snd {
    pub flags: u8,
    pub seq: u32,
    pub smeter_dbm: f32,
    /// Big-endian i16 I/Q pairs, already decoded.
    pub iq: Vec<[f32; 2]>,
}

pub const FLAG_IQ: u8 = 0x08;

pub fn parse_snd(p: &[u8]) -> Option<Snd> {
    if p.len() < 10 || &p[..3] != b"SND" {
        return None;
    }
    let flags = p[3];
    let seq = u32::from_le_bytes(p[4..8].try_into().ok()?);
    let smeter_dbm = u16::from_be_bytes([p[8], p[9]]) as f32 / 10.0 - 127.0;
    let iq = if flags & FLAG_IQ != 0 && p.len() >= 20 {
        p[20..].as_chunks::<4>().0.iter().map(|c| [i16::from_be_bytes([c[0], c[1]]) as f32, i16::from_be_bytes([c[2], c[3]]) as f32]).collect()
    } else {
        Vec::new()
    };
    Some(Snd { flags, seq, smeter_dbm, iq })
}

fn path(kind: &str) -> String {
    let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    format!("/{t}/{kind}")
}

enum End {
    Stop,
    /// Will not get better by retrying.
    Fatal(String, String),
    /// Retry after at least this long.
    Retry(String, String, Duration, bool),
}

pub(crate) fn run(cfg: Config, ctx: &mut Ctx) {
    let range = cfg.range_hz.map(|(lo, hi)| (lo.max(0), hi.min(TOP_HZ))).unwrap_or((0, TOP_HZ));
    ctx.set(|s| {
        s.range_hz = Some(range);
        s.follow_offset_hz = 0;
        s.facts = vec![("Receiver".into(), cfg.name.clone())];
    });
    let mut centre = cfg.start_hz.clamp(range.0, range.1);
    let mut backoff = Duration::from_secs(5);
    loop {
        if ctx.stopping() {
            return;
        }
        ctx.set(|s| {
            s.state = State::Connecting;
            s.message = format!("Connecting to {}", cfg.name);
        });
        match session(&cfg, ctx, range, &mut centre) {
            End::Stop => return,
            End::Fatal(m, d) => {
                ctx.set(|s| {
                    s.state = State::Failed;
                    s.message = m;
                    s.detail = d;
                });
                return;
            }
            End::Retry(m, d, at_least, streamed) => {
                if streamed {
                    backoff = Duration::from_secs(5);
                }
                let wait = backoff.max(at_least);
                ctx.set(|s| {
                    s.state = State::Waiting;
                    s.message = m;
                    s.detail = d;
                    s.signal_dbm = None;
                });
                if !ctx.pause(wait) {
                    return;
                }
                backoff = (backoff * 2).min(Duration::from_secs(300));
            }
        }
    }
}

fn tune_line(hz: i64, rate: f64) -> String {
    // The passband is the whole I/Q bandwidth, less a little at the edges.
    let half = ((rate * 0.45) as i64 / 100) * 100;
    format!("SET mod=iq low_cut={} high_cut={half} freq={:.3}", -half, hz as f64 / 1000.0)
}

fn session(cfg: &Config, ctx: &mut Ctx, range: (i64, i64), centre: &mut i64) -> End {
    let ua = crate::http::user_agent();
    let mut ws = match Ws::connect(&cfg.host, cfg.port, &path("SND"), &ua, Duration::from_secs(8)) {
        Ok(w) => w,
        Err(e) => return End::Retry(format!("Can't reach {}", cfg.name), e.to_string(), Duration::ZERO, false),
    };
    let lost = |e: WsError, streamed| {
        let why = e.to_string();
        let m = if why.is_empty() { format!("{} closed the connection", cfg.name) } else { format!("{} closed the connection: {why}", cfg.name) };
        End::Retry(m, why, Duration::ZERO, streamed)
    };
    let send = |ws: &mut Ws, s: &str| ws.send_text(s);
    if let Err(e) = send(&mut ws, &format!("SET auth t=kiwi p={}", url_encode(&cfg.password)))
        .and_then(|_| send(&mut ws, &format!("SET ident_user={}", url_encode(&cfg.user))))
    {
        return lost(e, false);
    }
    ws.set_read_timeout(Duration::from_millis(100));
    let mut rate: Option<f64> = None;
    let mut started: Option<Instant> = None;
    let opened = Instant::now();
    let mut keepalive = Instant::now();
    let mut settle_until = Instant::now();
    let mut formatted = false;
    let mut meter = crate::level::KiwiMeter::default();
    let mut next_seq: Option<u32> = None;
    let mut chans = None;
    let mut last_tune = Instant::now() - Duration::from_secs(1);
    let mut pending_tune: Option<i64> = None;
    loop {
        for c in ctx.drain() {
            match c {
                Command::Tune(hz) => {
                    if hz < range.0 || hz > range.1 {
                        ctx.set(|s| {
                            s.message = format!(
                                "{:.3} MHz is outside this KiwiSDR's {:.0}-{:.0} MHz",
                                hz as f64 / 1e6, range.0 as f64 / 1e6, range.1 as f64 / 1e6
                            )
                        });
                    } else {
                        pending_tune = Some(hz);
                    }
                }
                Command::Rate(r) => ctx.feed.set_rate(r),
                Command::Gain(g) => {
                    let line = match g {
                        None => "SET agc=1 hang=0 thresh=-100 slope=6 decay=1000 manGain=50".to_string(),
                        Some(db) => format!("SET agc=0 hang=0 thresh=-100 slope=6 decay=1000 manGain={}", db.clamp(0.0, 120.0) as u32),
                    };
                    if let Err(e) = send(&mut ws, &line) {
                        return lost(e, started.is_some());
                    }
                }
                Command::Stop => {}
            }
        }
        if ctx.stopping() {
            ws.close();
            return End::Stop;
        }
        // At most ten retunes a second: a spun dial would otherwise send
        // the receiver a command per pixel.
        if let (Some(hz), Some(r)) = (pending_tune, rate)
            && last_tune.elapsed() >= Duration::from_millis(100) {
                pending_tune = None;
                if hz != *centre {
                    if let Err(e) = send(&mut ws, &tune_line(hz, r)) {
                        return lost(e, started.is_some());
                    }
                    *centre = hz;
                    settle_until = Instant::now() + SETTLE;
                    formatted = false;
                    last_tune = Instant::now();
                }
            }
        if keepalive.elapsed() >= KEEPALIVE {
            keepalive = Instant::now();
            if let Err(e) = send(&mut ws, "SET keepalive") {
                return lost(e, started.is_some());
            }
        }
        if started.is_none() && opened.elapsed() > SILENT {
            ws.close();
            return End::Retry(
                format!("{} accepted the connection but isn't sending a signal", cfg.name),
                "it may limit guests to some frequencies or times".into(),
                Duration::from_secs(60),
                false,
            );
        }
        let m = match ws.recv() {
            Ok(None) => continue,
            Ok(Some(Message::Text(_))) => continue,
            Ok(Some(Message::Binary(b))) => b,
            Err(e) => return lost(e, started.is_some_and(|t| t.elapsed() > Duration::from_secs(60))),
        };
        if m.starts_with(b"MSG") {
            let text = String::from_utf8_lossy(&m[3..]).into_owned();
            for (k, v) in msg_pairs(&text) {
                match k {
                    "badp" if v == "1" => {
                        let msg = if cfg.password.is_empty() {
                            format!("{} needs a password", cfg.name)
                        } else {
                            format!("{} didn't accept the password", cfg.name)
                        };
                        return End::Fatal(msg, String::new());
                    }
                    "too_busy" => {
                        return End::Retry(
                            format!("All {} channels on {} are in use", v, cfg.name),
                            String::new(),
                            Duration::from_secs(60),
                            false,
                        );
                    }
                    "down" | "redirect" => {
                        return End::Retry(format!("{} is not taking listeners just now", cfg.name), k.to_string(), Duration::from_secs(60), false);
                    }
                    "rx_chans" => chans = v.parse::<u32>().ok(),
                    "sample_rate" if rate.is_none() => {
                        let Ok(r) = v.parse::<f64>() else { continue };
                        if !(1000.0..100_000.0).contains(&r) {
                            continue;
                        }
                        rate = Some(r);
                        let gain = match cfg.gain {
                            Some(g) => format!("SET agc=0 hang=0 thresh=-100 slope=6 decay=1000 manGain={}", g.min(120)),
                            None => "SET agc=1 hang=0 thresh=-100 slope=6 decay=1000 manGain=50".into(),
                        };
                        let nominal = ((r / 1000.0).round() * 1000.0) as u32;
                        for line in [
                            tune_line(*centre, r),
                            gain,
                            "SET compression=0".into(),
                            format!("SET AR OK in={nominal} out=48000"),
                            "SET squelch=0 max=0".into(),
                        ] {
                            if let Err(e) = send(&mut ws, &line) {
                                return lost(e, false);
                            }
                        }
                        last_tune = Instant::now();
                        settle_until = Instant::now() + SETTLE;
                        ctx.set(|s| {
                            s.native_rate = Some(r);
                            if let Some(c) = chans {
                                s.facts.retain(|(k, _)| k != "Channels");
                                s.facts.push(("Channels".into(), c.to_string()));
                            }
                        });
                    }
                    _ => {}
                }
            }
            continue;
        }
        let Some(snd) = parse_snd(&m) else { continue };
        let Some(r) = rate else { continue };
        if snd.flags & FLAG_IQ == 0 {
            // Audio frames from before our mode change; not I/Q.
            continue;
        }
        if let Some(want) = next_seq {
            let missed = snd.seq.wrapping_sub(want);
            if missed > 0 && missed < 1000 && formatted {
                ctx.feed.lose(missed as u64 * snd.iq.len() as u64);
            }
        }
        next_seq = Some(snd.seq.wrapping_add(1));
        ctx.set(|s| s.signal_dbm = Some(snd.smeter_dbm));
        if let Some(l) = meter.frame(snd.smeter_dbm, &snd.iq) {
            ctx.feed.set_level(l);
        }
        if Instant::now() < settle_until {
            continue;
        }
        if !formatted {
            ctx.feed.format(*centre, r);
            formatted = true;
            if started.is_none() {
                started = Some(Instant::now());
            }
            ctx.set(|s| {
                s.state = State::Streaming;
                s.message = format!("Listening to {}", cfg.name);
                s.detail.clear();
            });
        }
        ctx.feed.push(&snd.iq);
    }
}

/// One row of a Kiwi's waterfall: `bins` dB values from `start_hz`, each
/// `bin_hz` wide. The values are the receiver's (byte - 255) plus
/// [`WF_CAL_DB`] - roughly dBm, comparable with the S-meter's; good for a
/// picture, not a meter.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub start_hz: f64,
    pub bin_hz: f64,
    pub db: Vec<f32>,
    pub seq: u64,
}

/// How much the bare byte value overreads the S-meter's own calibration,
/// as the module doc derives it: the commoner of the two factory-default
/// gaps a receiver's unmodified `wf_cal`/`sm_cal` pair leaves, and close
/// to what a live receiver measured. Added (it is negative) here, not
/// left for the scope code to guess at, since every consumer wants the
/// same number.
pub const WF_CAL_DB: f32 = -11.0;

/// The waterfall's zoom (0 = the whole 0-30 MHz) and `start`, in bins of
/// the deepest zoom, for a span centred on `centre_hz`, as watched: at
/// zoom z the span is 30 MHz / 2^z over 1024 bins, and `start=` echoes
/// back as the frame's first-bin index (MW stations land where this puts
/// them).
pub fn waterfall_view(centre_hz: f64, span_hz: f64, bandwidth_hz: f64, zoom_max: u32, bins: u32) -> (u32, u32) {
    let mut z = 0;
    while z < zoom_max && bandwidth_hz / 2f64.powi(z as i32 + 1) >= span_hz {
        z += 1;
    }
    let span = bandwidth_hz / 2f64.powi(z as i32);
    let finest = bandwidth_hz / (bins as f64 * 2f64.powi(zoom_max as i32));
    let lo = (centre_hz - span / 2.0).clamp(0.0, (bandwidth_hz - span).max(0.0));
    (z, (lo / finest).round() as u32)
}

pub fn parse_wf(p: &[u8], bandwidth_hz: f64, zoom_max: u32, bins: u32) -> Option<(f64, f64, Vec<f32>)> {
    if p.len() < 16 || &p[..3] != b"W/F" {
        return None;
    }
    let x_bin = u32::from_le_bytes(p[4..8].try_into().ok()?) as f64;
    let zoom = u32::from_le_bytes(p[8..12].try_into().ok()?);
    let finest = bandwidth_hz / (bins as f64 * 2f64.powi(zoom_max as i32));
    let bin = bandwidth_hz / (bins as f64 * 2f64.powi(zoom as i32));
    Some((x_bin * finest, bin, p[16..].iter().map(|&b| b as f32 - 255.0 + WF_CAL_DB).collect()))
}

/// A Kiwi's waterfall on its own thread: the newest row, for the app to
/// draw as the radio's scope where a Kiwi's 12 kHz of I/Q is too narrow.
pub struct Waterfall {
    latest: Arc<Mutex<Option<Row>>>,
    view: Arc<Mutex<(f64, f64)>>,
    stop: Arc<AtomicBool>,
    status: Arc<Mutex<String>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Waterfall {
    pub fn start(cfg: &Config, centre_hz: f64, span_hz: f64) -> Waterfall {
        let latest = Arc::new(Mutex::new(None));
        let view = Arc::new(Mutex::new((centre_hz, span_hz)));
        let stop = Arc::new(AtomicBool::new(false));
        let status = Arc::new(Mutex::new(String::new()));
        let (l, v, s, st, cfg) = (latest.clone(), view.clone(), stop.clone(), status.clone(), cfg.clone());
        let thread = std::thread::Builder::new().name("sdrsrc kiwi W/F".into()).spawn(move || wf_run(cfg, l, v, s, st)).ok();
        Waterfall { latest, view, stop, status, thread }
    }
    pub fn latest(&self) -> Option<Row> {
        self.latest.lock().ok()?.clone()
    }
    pub fn set_view(&self, centre_hz: f64, span_hz: f64) {
        if let Ok(mut v) = self.view.lock() {
            *v = (centre_hz, span_hz);
        }
    }
    /// Plain words, empty while it is working.
    pub fn status(&self) -> String {
        self.status.lock().map(|s| s.clone()).unwrap_or_default()
    }
    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for Waterfall {
    fn drop(&mut self) {
        self.stop();
    }
}

fn wf_run(cfg: Config, latest: Arc<Mutex<Option<Row>>>, view: Arc<Mutex<(f64, f64)>>, stop: Arc<AtomicBool>, status: Arc<Mutex<String>>) {
    let say = |m: String| {
        if let Ok(mut s) = status.lock() {
            *s = m;
        }
    };
    let mut backoff = Duration::from_secs(5);
    let mut seq = 0u64;
    while !stop.load(Ordering::Relaxed) {
        let r = (|| -> Result<(), String> {
            let mut ws = Ws::connect(&cfg.host, cfg.port, &path("W/F"), &crate::http::user_agent(), Duration::from_secs(8))
                .map_err(|e| e.to_string())?;
            ws.send_text(&format!("SET auth t=kiwi p={}", url_encode(&cfg.password))).map_err(|e| e.to_string())?;
            ws.send_text(&format!("SET ident_user={}", url_encode(&cfg.user))).map_err(|e| e.to_string())?;
            ws.set_read_timeout(Duration::from_millis(100));
            let (mut bw, mut zmax, mut bins) = (30e6, 14u32, 1024u32);
            let mut asked: Option<(u32, u32)> = None;
            let mut ready = false;
            let mut keepalive = Instant::now();
            while !stop.load(Ordering::Relaxed) {
                if keepalive.elapsed() >= KEEPALIVE {
                    keepalive = Instant::now();
                    ws.send_text("SET keepalive").map_err(|e| e.to_string())?;
                }
                if ready {
                    let (c, s) = *view.lock().map_err(|_| "poisoned")?;
                    let want = waterfall_view(c, s, bw, zmax, bins);
                    if asked != Some(want) {
                        if asked.is_none() {
                            for l in ["SET maxdb=0 mindb=-100", "SET wf_speed=2", "SET wf_comp=0"] {
                                ws.send_text(l).map_err(|e| e.to_string())?;
                            }
                        }
                        ws.send_text(&format!("SET zoom={} start={}", want.0, want.1)).map_err(|e| e.to_string())?;
                        asked = Some(want);
                    }
                }
                let m = match ws.recv() {
                    Ok(Some(Message::Binary(b))) => b,
                    Ok(_) => continue,
                    Err(e) => return Err(e.to_string()),
                };
                if m.starts_with(b"MSG") {
                    let text = String::from_utf8_lossy(&m[3..]).into_owned();
                    for (k, v) in msg_pairs(&text) {
                        match k {
                            "bandwidth" => bw = v.parse().unwrap_or(bw),
                            "zoom_max" => zmax = v.parse().unwrap_or(zmax),
                            "wf_fft_size" => bins = v.parse().unwrap_or(bins),
                            "wf_setup" => ready = true,
                            "badp" if v == "1" => return Err(format!("{} needs a password", cfg.name)),
                            "too_busy" => return Err(format!("{}'s waterfall is busy", cfg.name)),
                            _ => {}
                        }
                    }
                } else if let Some((start_hz, bin_hz, db)) = parse_wf(&m, bw, zmax, bins) {
                    seq += 1;
                    if let Ok(mut l) = latest.lock() {
                        *l = Some(Row { start_hz, bin_hz, db, seq });
                    }
                    say(String::new());
                    backoff = Duration::from_secs(5);
                }
            }
            ws.close();
            Ok(())
        })();
        match r {
            Ok(()) => return,
            Err(e) => say(format!("Waterfall: {e}")),
        }
        let end = Instant::now() + backoff;
        while Instant::now() < end && !stop.load(Ordering::Relaxed) {
            std::thread::sleep(Duration::from_millis(100));
        }
        backoff = (backoff * 2).min(Duration::from_secs(300));
    }
}

#[cfg(test)]
mod tests;
