//! Something for the emulated radio to hear. A PC has no RF front end, so
//! the Receiver panel (`panel`) connects a real one, through crates/sdrsrc:
//! a public KiwiSDR, a network SDR speaking rtl_tcp, or an I/Q recording.
//! Its samples go into the radio's own receive path (each radio's pchost
//! `rf_iq`), so the speaker, the S-meter, the scope and the waterfall are
//! the radio's, drawn by its firmware.
//!
//! The source follows the radio, never the other way round: the radio's
//! frequency and mode are read from it over CI-V (interfaces::ask), and the
//! source is retuned only when the dial leaves the band it covers
//! (`Source::follow`), so tuning across a band costs no reconnects.
//!
//! **Speed.** The worker runs the guest in 16 ms slices, at real time or
//! flat out, and calls [`Receiver::service`] once per slice with the guest
//! clock. Each slice takes the samples that span of guest time holds. A
//! recording is read at the emulator's pace (wav::Pace::Emulator), so it
//! plays at whatever speed the radio runs, and Fastest decodes a minute of
//! FT8 in seconds. A live receiver cannot run ahead of the air: when the
//! guest is faster the radio hears gaps, and when it is slower the backlog
//! is thrown away (`skip_to_live`) rather than heard ever later. Audio
//! reaches the PC's speaker only at the Real time clock, as always.
pub mod overlay;
pub mod panel;
#[cfg(test)]
mod firmware;

use crate::interfaces::Hub;
use crate::radio::Model;
use parts::iq::{Mode, Slice};
use sdrsrc::{kiwi, rtltcp, wav, Source, State, Status};
use std::path::PathBuf;
use std::sync::Mutex;

/// The radio's side: each radio's pchost rf_iq, rf_spectrum and rf_off.
pub trait Ears {
    fn rf_iq(&mut self, slice: &Slice, iq: &[[i16; 2]]);
    fn rf_spectrum(&mut self, ns: u64, start_hz: f64, bin_hz: f64, floor_dbm10: i32, dbm10: &[i16]);
    fn rf_off(&mut self);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Kind {
    #[default]
    Kiwi,
    RtlTcp,
    Recording,
}

impl Kind {
    pub const ALL: [Kind; 3] = [Kind::Kiwi, Kind::RtlTcp, Kind::Recording];
    pub fn key(self) -> &'static str {
        match self {
            Kind::Kiwi => "kiwi",
            Kind::RtlTcp => "rtl_tcp",
            Kind::Recording => "recording",
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Kind::Kiwi => "Public KiwiSDR",
            Kind::RtlTcp => "Network SDR (rtl_tcp)",
            Kind::Recording => "Recording",
        }
    }
    fn parse(s: &str) -> Kind {
        Kind::ALL.into_iter().find(|k| k.key() == s).unwrap_or_default()
    }
}

/// What the panel remembers between runs of the app.
#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub kind: Kind,
    /// host:port of the KiwiSDR, and its name from the directory if picked
    /// there.
    pub kiwi: String,
    pub kiwi_name: String,
    pub rtl: String,
    /// None: the tuner's own automatic gain.
    pub rtl_gain: Option<f32>,
    pub recording: String,
    pub looped: bool,
    /// Connected when the app last closed: connect again at start.
    pub connected: bool,
    /// The user's Maidenhead locator, for nearest-first (never guessed).
    pub locator: String,
    /// The continent filter's name, empty for the whole world.
    pub region: String,
    pub hide_full: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            kind: Kind::Kiwi,
            kiwi: String::new(),
            kiwi_name: String::new(),
            rtl: "127.0.0.1:1234".into(),
            rtl_gain: None,
            recording: String::new(),
            looped: true,
            connected: false,
            locator: String::new(),
            region: String::new(),
            hide_full: false,
        }
    }
}

impl Settings {
    pub fn from_json(v: &serde_json::Value) -> Settings {
        let d = Settings::default();
        let text = |k: &str, d: String| v[k].as_str().map_or(d, str::to_string);
        Settings {
            kind: Kind::parse(v["kind"].as_str().unwrap_or("")),
            kiwi: text("kiwi", d.kiwi),
            kiwi_name: text("kiwi_name", d.kiwi_name),
            rtl: text("rtl", d.rtl),
            rtl_gain: v["rtl_gain"].as_f64().filter(|g| g.is_finite()).map(|g| g.clamp(0.0, 60.0) as f32),
            recording: text("recording", d.recording),
            looped: v["looped"].as_bool().unwrap_or(d.looped),
            connected: v["connected"].as_bool().unwrap_or(false),
            locator: text("locator", d.locator),
            region: text("region", d.region),
            hide_full: v["hide_full"].as_bool().unwrap_or(false),
        }
    }
    pub fn to_json(&self) -> serde_json::Value {
        serde_json::json!({
            "kind": self.kind.key(), "kiwi": self.kiwi, "kiwi_name": self.kiwi_name,
            "rtl": self.rtl, "rtl_gain": self.rtl_gain, "recording": self.recording,
            "looped": self.looped, "connected": self.connected, "locator": self.locator,
            "region": self.region, "hide_full": self.hide_full,
        })
    }

    /// The source these settings describe, starting at `start_hz`, and the
    /// rate to ask it for; or why not, in plain words.
    pub fn config(&self, start_hz: i64) -> Result<(sdrsrc::Config, u32), String> {
        match self.kind {
            Kind::Kiwi => {
                let (host, port) = kiwi::parse_address(self.kiwi.trim())?;
                let mut c = kiwi::Config::new(&host, port);
                c.name = self.kiwi_name.clone();
                c.start_hz = start_hz.clamp(0, kiwi::TOP_HZ);
                Ok((sdrsrc::Config::Kiwi(c), 12_000))
            }
            Kind::RtlTcp => {
                let address = self.rtl.trim();
                if address.is_empty() {
                    return Err("Enter the rtl_tcp server's address, as host:port".into());
                }
                let c = rtltcp::Config { address: address.into(), gain_db: self.rtl_gain, start_hz, ..Default::default() };
                // Wider would only widen the scope picture, at a cost in
                // CPU on every slice; 96 kHz covers a radio's usual span.
                let rate = sdrsrc::radio_rate(c.sample_rate as f64).min(96_000);
                Ok((sdrsrc::Config::RtlTcp(c), rate))
            }
            Kind::Recording => {
                let path = PathBuf::from(self.recording.trim());
                if self.recording.trim().is_empty() {
                    return Err("Choose a recording: type its path, or drop the file on the window".into());
                }
                let (_, info) = wav::probe(&path)?;
                let rate = sdrsrc::radio_rate(info.rate).min(96_000);
                let c = wav::Config { path, centre_hz: None, looped: self.looped, pace: wav::Pace::Emulator };
                Ok((sdrsrc::Config::Wav(c), rate))
            }
        }
    }
}

/// A file dropped on the window is a recording for the Receiver panel, not
/// firmware: an I/Q .wav, or either half of a SigMF pair.
pub fn is_recording(path: &std::path::Path) -> bool {
    let name = path.file_name().map(|n| n.to_string_lossy().to_lowercase()).unwrap_or_default();
    [".wav", ".sigmf-data", ".sigmf-meta"].iter().any(|e| name.ends_with(e))
}

/// How far either side of the dial a mode's passband reaches, for
/// `Source::follow`: generous, so the filter edges are never cut.
pub fn half_width(civ_mode: u8) -> i64 {
    match Mode::civ(civ_mode) {
        Mode::Cw | Mode::Cwr => 1_000,
        Mode::Am => 6_000,
        Mode::Fm | Mode::Dv => 9_000,
        _ => 3_500,
    }
}

/// How long a live source may deliver nothing before the radio is told it
/// went (its meter and scope fall back), in guest time.
const QUIET_NS: u64 = 1_000_000_000;
/// A live source's backlog beyond this is thrown away, not played late.
const BACKLOG_S: f64 = 0.25;
/// The span of a KiwiSDR's waterfall asked for: wider than most radios'
/// scope spans, which pick their window out of it by frequency.
const WATERFALL_SPAN_HZ: f64 = 100_000.0;
/// The scope's bottom for a KiwiSDR's waterfall, dBm: its rows (corrected
/// by `kiwi::WF_CAL_DB`) read about -120 to -130 dBm of band noise per
/// bin, which then sits just above it.
const WATERFALL_FLOOR_DBM10: i32 = -1_400;

/// The running source, while connected.
struct Live {
    source: Source,
    kind: Kind,
    waterfall: Option<kiwi::Waterfall>,
    waterfall_centre: f64,
    seq: u64,
    /// Guest ns of the last service, and the fraction of a sample owed.
    last_ns: Option<u64>,
    carry: f64,
    heard_ns: u64,
    fed: bool,
    buf: Vec<[i16; 2]>,
}

/// What the overlay and the panel show about the receiver.
#[derive(Clone, Debug, Default)]
pub struct Seen {
    pub status: Option<Status>,
    /// The radio's frequency and CI-V mode, as last read.
    pub tuned: Option<(u64, u8)>,
    /// Plain words for something about the radio rather than the source
    /// ("this KiwiSDR stops at 30 MHz").
    pub note: Option<String>,
}

/// The receiver, shared between the window and the worker. Outlives runs
/// (as the interfaces do), so a Reset does not drop a KiwiSDR session.
#[derive(Default)]
pub struct Receiver {
    live: Mutex<Option<Live>>,
    seen: Mutex<Seen>,
    asking: Mutex<bool>,
}

impl Receiver {
    /// Connect `settings`' source, replacing any.
    pub fn connect(&self, settings: &Settings) -> Result<(), String> {
        let start = self.seen.lock().unwrap().tuned.map_or(14_074_000, |(hz, _)| hz as i64);
        let (config, rate) = settings.config(start)?;
        let kind = settings.kind;
        let waterfall = match &config {
            sdrsrc::Config::Kiwi(c) => Some(kiwi::Waterfall::start(c, start as f64, WATERFALL_SPAN_HZ)),
            _ => None,
        };
        let source = Source::start(config, rate);
        let live = Live {
            source,
            kind,
            waterfall,
            waterfall_centre: start as f64,
            seq: 0,
            last_ns: None,
            carry: 0.0,
            heard_ns: 0,
            fed: false,
            buf: Vec::new(),
        };
        // Dropping the old one stops its threads; outside the lock.
        let old = self.live.lock().unwrap().replace(live);
        drop(old);
        Ok(())
    }

    pub fn disconnect(&self) {
        let old = self.live.lock().unwrap().take();
        drop(old);
        let mut seen = self.seen.lock().unwrap();
        seen.status = None;
        seen.note = None;
    }

    pub fn connected(&self) -> bool {
        self.live.lock().unwrap().is_some()
    }

    pub fn seen(&self) -> Seen {
        let mut seen = self.seen.lock().unwrap().clone();
        if let Some(live) = &*self.live.lock().unwrap() {
            seen.status = Some(live.source.status());
        }
        seen
    }

    /// Once per guest slice, after the CPU ran, at guest time `ns`.
    pub fn service(&self, model: Model, radio: &mut impl Ears, hub: Option<&Hub>, ns: u64) {
        let mut guard = self.live.lock().unwrap();
        let connected = guard.is_some();
        {
            let mut asking = self.asking.lock().unwrap();
            if *asking != connected {
                *asking = connected;
                if let Some(hub) = hub {
                    hub.set_asking(connected);
                }
            }
        }
        let tuned = hub.and_then(Hub::tuned);
        let Some(live) = guard.as_mut() else {
            self.seen.lock().unwrap().tuned = tuned;
            return;
        };
        let elapsed = live.last_ns.map_or(0, |t| ns.saturating_sub(t));
        live.last_ns = Some(ns);
        let status = live.source.status();
        let note = note(model, live.kind, &status, tuned);
        {
            let mut seen = self.seen.lock().unwrap();
            seen.tuned = tuned;
            seen.note = note;
        }
        // Until the radio has said where it is, there is nothing to hear:
        // the source's band could be anywhere.
        let Some((dial, civ_mode)) = tuned else { return };
        let dial = dial as i64;
        live.source.follow(dial, half_width(civ_mode));

        let rate = status.rate.max(1) as f64;
        let want = rate * elapsed as f64 / 1e9 + live.carry;
        let mut n = want.floor() as usize;
        live.carry = want - n as f64;
        if live.kind != Kind::Recording && live.source.available() as f64 > want + rate * BACKLOG_S {
            live.source.skip_to_live();
        }
        let sweeps = live.waterfall.is_none();
        let mut heard = false;
        while n > 0 {
            live.buf.resize(n.min(4096), [0, 0]);
            let Some(chunk) = live.source.read(&mut live.buf) else { break };
            if chunk.len == 0 {
                break;
            }
            n -= chunk.len;
            heard = true;
            let slice = Slice {
                now_ns: ns,
                rate: chunk.rate,
                centre_hz: chunk.centre_hz,
                fresh: chunk.discontinuity,
                dial_hz: dial,
                mode: Mode::civ(civ_mode),
                sweeps,
                full_scale_dbm10: status.level.map(|l| (l.full_scale_dbm * 10.0).round() as i32),
            };
            radio.rf_iq(&slice, &live.buf[..chunk.len]);
        }
        if heard {
            live.heard_ns = ns;
            live.fed = true;
        } else if live.fed && ns.saturating_sub(live.heard_ns) > QUIET_NS {
            live.fed = false;
            radio.rf_off();
        }

        if let Some(wf) = &live.waterfall {
            // Keep the dial in the middle half of the picture.
            if (dial as f64 - live.waterfall_centre).abs() > WATERFALL_SPAN_HZ / 4.0 {
                live.waterfall_centre = dial as f64;
                wf.set_view(dial as f64, WATERFALL_SPAN_HZ);
            }
            if live.fed
                && let Some(row) = wf.latest()
                && row.seq != live.seq
            {
                live.seq = row.seq;
                let bins: Vec<i16> = row.db.iter().map(|&db| (db * 10.0) as i16).collect();
                radio.rf_spectrum(ns, row.start_hz, row.bin_hz, WATERFALL_FLOOR_DBM10, &bins);
            }
        }
    }
}

/// Something to say about where the radio is against what the source can
/// reach: a KiwiSDR stops at 30 MHz, so the IC-9700's bands are beyond any
/// of them, and a tuner has its own limits.
pub fn note(model: Model, kind: Kind, status: &Status, tuned: Option<(u64, u8)>) -> Option<String> {
    if status.state != State::Streaming {
        return None;
    }
    let (dial, _) = tuned?;
    let dial = dial as i64;
    let reach = |(lo, hi): (i64, i64)| dial >= lo - status.rate as i64 / 2 && dial <= hi + status.rate as i64 / 2;
    let inside = match (status.tunable, status.range_hz, status.centre_hz) {
        (true, Some(range), _) => reach(range),
        (false, _, Some(centre)) => reach((centre, centre)),
        _ => true,
    };
    if inside {
        return None;
    }
    Some(match (kind, status.tunable) {
        (Kind::Kiwi, _) if model == Model::Ic9700 => {
            "KiwiSDRs stop at 30 MHz, below every IC-9700 band. Use a network SDR (rtl_tcp) or a recording".into()
        }
        (Kind::Kiwi, _) => "KiwiSDRs stop at 30 MHz: tune the radio below that to hear this one".into(),
        (_, false) => {
            let mhz = status.centre_hz.unwrap_or(0) as f64 / 1e6;
            format!("This recording is around {mhz:.4} MHz: tune the radio there to hear it")
        }
        _ => "This receiver cannot tune where the radio is".into(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_round_trip_and_bad_values_keep_defaults() {
        let s = Settings {
            kind: Kind::Recording,
            kiwi: "31.125.21.159:8073".into(),
            kiwi_name: "Edinburgh".into(),
            rtl: "10.0.0.2:1234".into(),
            rtl_gain: Some(29.7),
            recording: "C:\\IQ\\ft8 20m.wav".into(),
            looped: false,
            connected: true,
            locator: "IO85".into(),
            region: "Europe".into(),
            hide_full: true,
        };
        assert_eq!(Settings::from_json(&s.to_json()), s);
        let v = serde_json::json!({ "kind": "spectrum", "rtl_gain": "loud", "looped": 3 });
        assert_eq!(Settings::from_json(&v), Settings::default());
    }

    /// Each source type turns into a source with a rate every radio's chain
    /// takes, or a sentence saying what is missing.
    #[test]
    fn settings_become_sources_or_plain_reasons() {
        let mut s = Settings { kiwi: "kiwi.example.org".into(), ..Settings::default() };
        let (c, rate) = s.config(7_074_000).unwrap();
        assert!(matches!(c, sdrsrc::Config::Kiwi(ref k) if k.port == 8073 && k.start_hz == 7_074_000));
        assert_eq!(rate, 12_000);
        s.kind = Kind::RtlTcp;
        let (c, rate) = s.config(145_500_000).unwrap();
        assert!(matches!(c, sdrsrc::Config::RtlTcp(ref r) if r.address == "127.0.0.1:1234" && r.gain_db.is_none()));
        assert_eq!(rate, 96_000);
        s.kind = Kind::Recording;
        assert!(s.config(0).unwrap_err().contains("drop the file"));
        s.recording = "/nonexistent/x.wav".into();
        assert!(s.config(0).is_err());
    }

    fn streaming(tunable: bool, range: Option<(i64, i64)>, centre: i64) -> Status {
        let mut s = Source::start(sdrsrc::Config::Wav(wav::Config {
            path: "/nonexistent".into(),
            centre_hz: None,
            looped: false,
            pace: wav::Pace::Emulator,
        }), 12_000)
        .status();
        s.state = State::Streaming;
        s.tunable = tunable;
        s.range_hz = range;
        s.centre_hz = Some(centre);
        s
    }

    #[test]
    fn recordings_are_told_from_firmware_by_name() {
        assert!(is_recording(std::path::Path::new("/iq/m9psy-20m.WAV")));
        assert!(is_recording(std::path::Path::new("C:\\iq\\pass.sigmf-meta")));
        assert!(!is_recording(std::path::Path::new("/dl/IC-705_E141.zip")));
    }

    #[test]
    fn out_of_reach_is_said_plainly_and_in_reach_is_not() {
        let kiwi = streaming(true, Some((0, 30_000_000)), 14_074_000);
        assert_eq!(note(Model::Ic705, Kind::Kiwi, &kiwi, Some((14_074_000, 1))), None);
        assert!(note(Model::Ic9700, Kind::Kiwi, &kiwi, Some((145_500_000, 5))).unwrap().contains("rtl_tcp"));
        assert!(note(Model::Ic705, Kind::Kiwi, &kiwi, Some((50_313_000, 1))).unwrap().contains("30 MHz"));
        let file = streaming(false, None, 14_076_500);
        assert_eq!(note(Model::Ic7300, Kind::Recording, &file, Some((14_074_000, 1))), None);
        assert!(note(Model::Ic7300, Kind::Recording, &file, Some((7_074_000, 1))).unwrap().contains("14.0765 MHz"));
        assert_eq!(note(Model::Ic7300, Kind::Recording, &file, None), None, "the dial not read yet");
    }
}
