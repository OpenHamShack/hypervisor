//! Each radio's own firmware hearing a recording: a test, ignored by
//! default because it needs the radio's update file, that a carrier put
//! in through the Receiver reaches the S-meter and the speaker as the
//! radio's firmware sees it.
//!
//! The recording is made here: one carrier 1 kHz above the radio's dial,
//! at a level any receiver hears well over its noise, in an I/Q .wav named
//! for its centre as a user's would be. The radio is set to that frequency
//! and USB over CI-V, as a client would set it, and then judged by its own
//! answers: CI-V 15 02 (the S-meter) before and after, and what its
//! speaker played (Shared::speaker_tap), which must be mostly a 1 kHz
//! tone. Nothing here reads a board's internals, so the same test holds
//! for a radio whose receive path is the firmware's DSP (705, 9700, 7610)
//! and for one fed through its RF frames (7300).
//!
//! `meter_*` puts the same carrier in at three known levels (a recording
//! whose meta.json gives its full scale in dBm, as a calibrated recorder's
//! would) and reads CI-V 15 02 at each: every radio must read the same S
//! for the same dBm, within an S-unit, on the IARU scale (S9 at -73 dBm, 6
//! dB an S-unit; 15 02 gives 0 for S0, 120 for S9, 241 for S9+60).
//!
//!   ICOM705_UPDATE=… XDG_CONFIG_HOME=<empty dir> cargo test -p emulator \
//!     --release --lib receiver::firmware -- --ignored --test-threads 1

use super::{Kind, Receiver, Settings};
use crate::interfaces::firmware::{ask, bcd};
use crate::interfaces::{Hub, Offers, Status, Wire};
use crate::pace::Speed;
use crate::radio::Model;
use crate::worker::{self, Input, Shared};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

const RATE: u32 = 48_000;
const TONE_HZ: f64 = 1000.0;

/// `seconds` of stereo 16-bit I/Q at RATE: one carrier `offset_hz` from
/// the centre, at a quarter of full scale.
fn write_recording(path: &Path, offset_hz: f64, seconds: u32) {
    let frames = RATE * seconds;
    let mut out = Vec::with_capacity(44 + frames as usize * 4);
    let data = frames * 4;
    out.extend(b"RIFF");
    out.extend((36 + data).to_le_bytes());
    out.extend(b"WAVEfmt ");
    out.extend(16u32.to_le_bytes());
    out.extend(1u16.to_le_bytes());
    out.extend(2u16.to_le_bytes());
    out.extend(RATE.to_le_bytes());
    out.extend((RATE * 4).to_le_bytes());
    out.extend(4u16.to_le_bytes());
    out.extend(16u16.to_le_bytes());
    out.extend(b"data");
    out.extend(data.to_le_bytes());
    for n in 0..frames {
        let a = std::f64::consts::TAU * offset_hz * f64::from(n) / f64::from(RATE);
        out.extend(((a.cos() * 8192.0) as i16).to_le_bytes());
        out.extend(((a.sin() * 8192.0) as i16).to_le_bytes());
    }
    std::fs::write(path, out).unwrap();
}

/// The share of `pcm`'s power within about 10 Hz of `hz`, 0 to 1:
/// Goertzel over 50 ms blocks, so a carrier a few hertz off (the radio's
/// own tuning step and offsets) still counts, where one filter across the
/// whole two seconds would be a fraction of a hertz wide.
fn share_at(pcm: &[i16], hz: f64) -> f64 {
    let w = std::f64::consts::TAU * hz / 48_000.0;
    let (mut at, mut total) = (0.0, 0.0);
    for block in pcm.chunks_exact(2400) {
        let (mut s1, mut s2) = (0.0f64, 0.0f64);
        for &x in block {
            let x = f64::from(x);
            total += x * x;
            let s = x + 2.0 * w.cos() * s1 - s2;
            s2 = s1;
            s1 = s;
        }
        at += 2.0 * (s1 * s1 + s2 * s2 - 2.0 * w.cos() * s1 * s2) / block.len() as f64;
    }
    if total == 0.0 { 0.0 } else { at / total }
}

fn bcd5(hz: u64) -> Vec<u8> {
    let mut v = hz;
    (0..5)
        .map(|_| {
            let b = ((v / 10 % 10) << 4 | v % 10) as u8;
            v /= 100;
            b
        })
        .collect()
}

/// A booted radio, tuned to `dial_hz` USB, with a receiver to connect.
struct Bench {
    model: Model,
    config: PathBuf,
    link: crate::interfaces::bus::Link,
    receiver: Arc<Receiver>,
    shared: Arc<Shared>,
    input: std::sync::mpsc::Sender<Input>,
    worker: std::thread::JoinHandle<()>,
    wall: Instant,
}

impl Bench {
    fn start(model: Model, update_var: &str, dial_hz: u64) -> Bench {
        let update = PathBuf::from(std::env::var_os(update_var).unwrap_or_else(|| panic!("{update_var} names the radio's update")));
        let config = std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).expect("XDG_CONFIG_HOME: a settings folder for this test alone");
        assert!(std::env::var_os("HOME").is_none_or(|h| PathBuf::from(h).join(".config") != config), "not the user's own settings");
        let _ = std::fs::remove_file(crate::firmware::data_dir().join("eeprom").join(format!("{}.img", model.key())));
        std::fs::create_dir_all(&config).unwrap();
        let offers = Offers::of(model);
        let hub = Arc::new(Hub::new(offers.wires, None).with_civ(model.civ()));
        let link = hub.attach(Wire::Usb, false, Arc::new(Status::default())).unwrap();
        let receiver = Arc::new(Receiver::default());
        let shared = Arc::new(Shared::default());
        *shared.hub.lock().unwrap() = Some(hub);
        *shared.receiver.lock().unwrap() = Some(receiver.clone());
        shared.running.store(true, Ordering::Relaxed);
        let (input, rx) = std::sync::mpsc::channel();
        if model != Model::Ic705 {
            let id = crate::cli::press_key(model.tables(), "POWER").unwrap();
            input.send(Input::KeyAt { id, down: true, at_ns: 5_000_000_000 }).unwrap();
            input.send(Input::KeyAt { id, down: false, at_ns: 6_500_000_000 }).unwrap();
        }
        let seen = shared.clone();
        let worker = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                worker::run(model, update, Speed::Fastest, rx, seen, || {}, |_| -> Result<(), String> {
                    panic!("a muted test never opens an audio device")
                })
            })
            .unwrap();
        let b = Bench { model, config, link, receiver, shared, input, worker, wall: Instant::now() };
        let address = model.civ();
        ask(&b.link, &b.shared, address, &[0x03], &[0x03], 600);
        ask(&b.link, &b.shared, address, &[[0x05].as_slice(), &bcd5(dial_hz)].concat(), &[0xfb], 120);
        ask(&b.link, &b.shared, address, &[0x06, 0x01], &[0xfb], 120);
        b
    }

    fn guest(&self) -> f64 {
        self.shared.guest_ns.load(Ordering::Relaxed) as f64 / 1e9
    }

    fn meter(&self) -> u64 {
        if let Some(e) = self.shared.error.lock().unwrap().as_ref() {
            panic!("the radio stopped: {e}");
        }
        bcd(&ask(&self.link, &self.shared, self.model.civ(), &[0x15, 0x02], &[0x15, 0x02], 120)[6..])
    }

    /// Wait `seconds` of guest time.
    fn run_for(&self, seconds: f64) {
        let from = self.guest();
        while self.guest() < from + seconds {
            assert!(self.wall.elapsed() < Duration::from_secs(1500), "the guest stopped");
            std::thread::sleep(Duration::from_millis(100));
        }
    }

    fn stop(self) {
        self.input.send(Input::Stop).unwrap();
        self.worker.join().unwrap();
    }
}

/// The IARU S-meter's CI-V 15 02 reading for `dbm`: 0 at S0 (-127 dBm),
/// 120 at S9 (-73 dBm), 241 at S9+60.
fn iaru(dbm: f64) -> f64 {
    if dbm <= -73.0 { (dbm + 127.0).max(0.0) * 120.0 / 54.0 } else { (120.0 + (dbm + 73.0) * 121.0 / 60.0).min(255.0) }
}

/// The carrier at S4 (-103 dBm), S9 (-73) and S9+40 (-33), each from a
/// recording that says its full scale; each read once the meter settles.
/// METER_LEVELS="-127,-121,..." reads other levels instead, to see a new
/// release's or radio's meter curve when fitting its level map.
fn meters(model: Model, update_var: &str, dial_hz: u64) {
    let levels: Vec<f64> = std::env::var("METER_LEVELS")
        .map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect())
        .unwrap_or_else(|_| vec![-103.0, -73.0, -33.0]);
    let bench = Bench::start(model, update_var, dial_hz);
    eprintln!("{}: S-meter {} with nothing to hear, guest {:.1} s", model.label(), bench.meter(), bench.guest());
    let mut wrong = Vec::new();
    for dbm in levels {
        let dir = bench.config.join(format!("level{}", (-dbm * 10.0) as i32));
        std::fs::create_dir_all(&dir).unwrap();
        let recording = dir.join(format!("tone_{dial_hz}Hz.wav"));
        write_recording(&recording, TONE_HZ, 10);
        // The carrier is a quarter of full scale, -12.04 dBFS.
        let full_scale = dbm + 20.0 * 4f64.log10();
        std::fs::write(dir.join("meta.json"), format!("{{\"full_scale_dbm\": {full_scale}}}")).unwrap();
        let settings = Settings { kind: Kind::Recording, recording: recording.display().to_string(), looped: true, ..Settings::default() };
        bench.receiver.connect(&settings).unwrap();
        bench.run_for(3.0);
        let readings: Vec<u64> = (0..4).map(|_| { bench.run_for(0.5); bench.meter() }).collect();
        let got = *readings.iter().max().unwrap() as f64;
        // An S-unit: 6 dB, which is 13.3 counts below S9 and 12.1 above.
        let unit = if dbm <= -73.0 { 120.0 / 9.0 } else { 121.0 / 10.0 };
        let s = |v: f64| if v <= 120.0 { format!("S{:.1}", v * 9.0 / 120.0) } else { format!("S9+{:.0}", (v - 120.0) * 60.0 / 121.0) };
        eprintln!("{}: {dbm} dBm reads {readings:?}, {} (want {:.0}, {})", model.label(), s(got), iaru(dbm), s(iaru(dbm)));
        if (got - iaru(dbm)).abs() > unit {
            wrong.push(format!("{dbm} dBm read {got} ({}), want {:.0} ({})", s(got), iaru(dbm), s(iaru(dbm))));
        }
        bench.receiver.disconnect();
        bench.run_for(1.0);
    }
    bench.stop();
    assert!(wrong.is_empty(), "{}: {}", model.label(), wrong.join("; "));
}

fn hears(model: Model, update_var: &str, dial_hz: u64) {
    let update = PathBuf::from(std::env::var_os(update_var).unwrap_or_else(|| panic!("{update_var} names the radio's update")));
    let config = std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).expect("XDG_CONFIG_HOME: a settings folder for this test alone");
    assert!(std::env::var_os("HOME").is_none_or(|h| PathBuf::from(h).join(".config") != config), "not the user's own settings");
    let _ = std::fs::remove_file(crate::firmware::data_dir().join("eeprom").join(format!("{}.img", model.key())));
    std::fs::create_dir_all(&config).unwrap();
    let recording = config.join(format!("tone_{dial_hz}Hz.wav"));
    write_recording(&recording, TONE_HZ, 20);

    let offers = Offers::of(model);
    let hub = Arc::new(Hub::new(offers.wires, None).with_civ(model.civ()));
    let link = hub.attach(Wire::Usb, false, Arc::new(Status::default())).unwrap();
    let receiver = Arc::new(Receiver::default());
    let shared = Arc::new(Shared::default());
    *shared.hub.lock().unwrap() = Some(hub);
    *shared.receiver.lock().unwrap() = Some(receiver.clone());
    *shared.speaker_tap.lock().unwrap() = Some(Vec::new());
    shared.running.store(true, Ordering::Relaxed);
    let (input, rx) = std::sync::mpsc::channel();
    if model != Model::Ic705 {
        let id = crate::cli::press_key(model.tables(), "POWER").unwrap();
        input.send(Input::KeyAt { id, down: true, at_ns: 5_000_000_000 }).unwrap();
        input.send(Input::KeyAt { id, down: false, at_ns: 6_500_000_000 }).unwrap();
    }
    let seen = shared.clone();
    let worker = std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || {
            // HEARS_SPEED=faithful (or realtime) runs the radio on the 2 ns
            // clock the speaker plays at, rather than Fastest's 32 ns. It is
            // how the IC-705's silence at 2 ns was found: its IF DSP's
            // S-meter report raised P7_6 just as the firmware sent the
            // unmute, which the firmware then dropped (radios/ic705's
            // ifdsp.rs, "A report waits for a poll").
            let speed = match std::env::var("HEARS_SPEED").as_deref() {
                Ok("realtime") => Speed::RealTime,
                Ok("faithful") => Speed::Faithful,
                _ => Speed::Fastest,
            };
            worker::run(model, update, speed, rx, seen, || {}, |_| -> Result<(), String> {
                panic!("a muted test never opens an audio device")
            })
        })
        .unwrap();
    let address = model.civ();
    let guest = |s: &Shared| s.guest_ns.load(Ordering::Relaxed) as f64 / 1e9;

    // Booted once it reads a frequency; then where a client would put it.
    ask(&link, &shared, address, &[0x03], &[0x03], 600);
    ask(&link, &shared, address, &[[0x05].as_slice(), &bcd5(dial_hz)].concat(), &[0xfb], 120);
    ask(&link, &shared, address, &[0x06, 0x01], &[0xfb], 120);
    // AF gain to the middle, in case a new radio's is down.
    ask(&link, &shared, address, &[0x14, 0x01, 0x01, 0x28], &[0xfb], 120);
    let meter = |shared: &Shared| bcd(&ask(&link, shared, address, &[0x15, 0x02], &[0x15, 0x02], 120)[6..]);
    let quiet = meter(&shared);
    eprintln!("{}: S-meter {quiet} with nothing to hear, guest {:.1} s", model.label(), guest(&shared));

    let settings = Settings { kind: Kind::Recording, recording: recording.display().to_string(), looped: true, ..Settings::default() };
    receiver.connect(&settings).unwrap();
    let wall = Instant::now();
    let loud = loop {
        if let Some(e) = shared.error.lock().unwrap().as_ref() {
            panic!("the radio stopped: {e}");
        }
        let m = meter(&shared);
        if m >= quiet + 40 {
            break m;
        }
        assert!(wall.elapsed() < Duration::from_secs(300), "the S-meter stayed at {m} (was {quiet}); {:?}", receiver.seen());
        std::thread::sleep(Duration::from_millis(500));
    };
    eprintln!("{}: S-meter {loud} hearing the recording, guest {:.1} s", model.label(), guest(&shared));

    // Two guest seconds of what the speaker played, from now.
    shared.speaker_tap.lock().unwrap().as_mut().unwrap().clear();
    let from = guest(&shared);
    while guest(&shared) < from + 2.0 {
        assert!(wall.elapsed() < Duration::from_secs(600), "the guest stopped");
        std::thread::sleep(Duration::from_millis(100));
    }
    let pcm = shared.speaker_tap.lock().unwrap().take().unwrap();
    input.send(Input::Stop).unwrap();
    worker.join().unwrap();
    let _ = std::fs::remove_file(&recording);

    let rms = (pcm.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>() / pcm.len().max(1) as f64).sqrt();
    let (tone, beside) = (share_at(&pcm, TONE_HZ), share_at(&pcm, 1700.0));
    // Where the speaker's power is, in 50 Hz steps, for a failure to say.
    let peak = (2..80).map(|k| k as f64 * 50.0).max_by(|a, b| share_at(&pcm, *a).total_cmp(&share_at(&pcm, *b))).unwrap();
    eprintln!(
        "{}: speaker {} samples, rms {rms:.0}, {:.0}% at 1 kHz, {:.1}% at 1.7 kHz, strongest near {peak:.0} Hz",
        model.label(),
        pcm.len(),
        tone * 100.0,
        beside * 100.0
    );
    assert!(pcm.len() > 48_000, "the speaker played {} samples in two guest seconds", pcm.len());
    assert!(rms > 100.0, "the speaker is near silent: rms {rms:.0}");
    assert!(tone > 0.5 && tone > 20.0 * beside, "not the carrier's 1 kHz: {tone:.3} at 1 kHz, {beside:.3} at 1.7 kHz");
}

#[test]
#[ignore = "requires ICOM705_UPDATE and XDG_CONFIG_HOME"]
fn ic705() {
    hears(Model::Ic705, "ICOM705_UPDATE", 14_074_000);
}
#[test]
#[ignore = "requires ICOM7300_UPDATE and XDG_CONFIG_HOME"]
fn ic7300() {
    hears(Model::Ic7300, "ICOM7300_UPDATE", 14_074_000);
}
#[test]
#[ignore = "requires ICOM9700_UPDATE and XDG_CONFIG_HOME"]
fn ic9700() {
    hears(Model::Ic9700, "ICOM9700_UPDATE", 144_300_000);
}
#[test]
#[ignore = "requires ICOM7610_UPDATE and XDG_CONFIG_HOME"]
fn ic7610() {
    hears(Model::Ic7610, "ICOM7610_UPDATE", 14_074_000);
}

#[test]
#[ignore = "requires ICOM705_UPDATE and XDG_CONFIG_HOME"]
fn meter_ic705() {
    meters(Model::Ic705, "ICOM705_UPDATE", 14_074_000);
}
#[test]
#[ignore = "requires ICOM7300_UPDATE and XDG_CONFIG_HOME"]
fn meter_ic7300() {
    meters(Model::Ic7300, "ICOM7300_UPDATE", 14_074_000);
}
#[test]
#[ignore = "requires ICOM9700_UPDATE and XDG_CONFIG_HOME"]
fn meter_ic9700() {
    meters(Model::Ic9700, "ICOM9700_UPDATE", 144_300_000);
}
#[test]
#[ignore = "requires ICOM7610_UPDATE and XDG_CONFIG_HOME"]
fn meter_ic7610() {
    meters(Model::Ic7610, "ICOM7610_UPDATE", 14_074_000);
}
