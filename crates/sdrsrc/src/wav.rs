//! I/Q recordings: a stereo .wav (I left, Q right) or a SigMF pair, played
//! in a loop.
//!
//! **Formats.** WAV with 8-bit unsigned, 16/24/32-bit signed or 32-bit
//! float samples (plain or WAVE_FORMAT_EXTENSIBLE); SigMF `.sigmf-data`
//! with its `.sigmf-meta`, as ci16_le, ci8, cu8 or cf32_le (what
//! common SDR recorders and I/Q libraries write).
//!
//! **The centre frequency**, first found of:
//! 1. what the app was told (`Config::centre_hz`, the user's override);
//! 2. an `auxi` chunk (SpectraVue's layout, which SDR# and SDRuno also
//!    write): two 16-byte SYSTEMTIMEs, then the centre as a u32 Hz;
//! 3. SigMF's `core:frequency`, or a `meta.json` sidecar beside the
//!    file (`centre_hz`), which is all some KiwiSDR recordings carry;
//! 4. the file name: SDR# "..._7074000Hz_IQ.wav", SDRconnect
//!    "..._14074000HZ.wav", HDSDR "..._7074kHz_RF.wav", SDR++
//!    "baseband_14074000Hz_...", or "...-21.060MHz-..." (the last number
//!    with a unit wins, since dates and times come first in all of these).
//!
//! Without one the source fails with a plain request to enter it, rather
//! than playing a recording the radio would put at the wrong frequency.
//!
//! **Pace.** `RealTime` plays at the file's own rate by the wall clock, as
//! a live receiver would. `Emulator` fills the ring whenever it has room,
//! so the emulator's own clock sets the pace (a radio running at half
//! speed hears the recording at half speed, with nothing dropped).

use crate::{Command, Ctx, State};
use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pace {
    RealTime,
    Emulator,
}

#[derive(Clone, Debug)]
pub struct Config {
    pub path: PathBuf,
    /// Overrides whatever the file says.
    pub centre_hz: Option<i64>,
    pub looped: bool,
    pub pace: Pace,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sample {
    U8,
    I8,
    I16,
    I24,
    I32,
    F32,
}

impl Sample {
    fn bytes(self) -> usize {
        match self {
            Sample::U8 | Sample::I8 => 1,
            Sample::I16 => 2,
            Sample::I24 => 3,
            Sample::I32 | Sample::F32 => 4,
        }
    }
    /// One value in 16-bit units.
    fn value(self, b: &[u8]) -> f32 {
        match self {
            Sample::U8 => (b[0] as f32 - 128.0) * 256.0,
            Sample::I8 => b[0] as i8 as f32 * 256.0,
            Sample::I16 => i16::from_le_bytes([b[0], b[1]]) as f32,
            Sample::I24 => (i32::from_le_bytes([0, b[0], b[1], b[2]]) >> 8) as f32 / 256.0,
            Sample::I32 => i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f32 / 65_536.0,
            Sample::F32 => f32::from_le_bytes([b[0], b[1], b[2], b[3]]) * 32_767.0,
        }
    }
}

/// What a recording is, before playing it.
#[derive(Clone, Debug, PartialEq)]
pub struct Info {
    pub rate: f64,
    pub sample: Sample,
    pub centre_hz: Option<i64>,
    /// Where the centre came from, for the panel ("auxi chunk", "file name").
    pub centre_from: &'static str,
    pub data_offset: u64,
    pub data_bytes: u64,
    /// What full scale is in dBm at the antenna, if the metadata says
    /// (`level`).
    pub full_scale_dbm: Option<f32>,
}

impl Info {
    pub fn frames(&self) -> u64 {
        self.data_bytes / (2 * self.sample.bytes() as u64)
    }
    pub fn seconds(&self) -> f64 {
        self.frames() as f64 / self.rate
    }
}

fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}

/// Read a WAV's header chunks (not its samples).
pub fn parse_wav(r: &mut (impl Read + Seek)) -> Result<Info, String> {
    let mut h = [0u8; 12];
    r.read_exact(&mut h).map_err(|_| "it is too short to be a WAV file".to_string())?;
    if &h[..4] != b"RIFF" || &h[8..12] != b"WAVE" {
        return Err("it isn't a WAV file".into());
    }
    let mut fmt: Option<(u16, u16, u32, u16)> = None;
    let mut auxi_centre = None;
    let mut data = None;
    loop {
        let mut c = [0u8; 8];
        if r.read_exact(&mut c).is_err() {
            break;
        }
        let len = u32_at(&c, 4) as u64;
        let here = r.stream_position().map_err(|e| e.to_string())?;
        match &c[..4] {
            b"fmt " => {
                let mut b = vec![0u8; len.min(64) as usize];
                r.read_exact(&mut b).map_err(|_| "its format chunk is cut short".to_string())?;
                if b.len() < 16 {
                    return Err("its format chunk is cut short".into());
                }
                let mut tag = u16_at(&b, 0);
                // WAVE_FORMAT_EXTENSIBLE: the real tag leads the sub-format GUID.
                if tag == 0xfffe && b.len() >= 26 {
                    tag = u16_at(&b, 24);
                }
                fmt = Some((tag, u16_at(&b, 2), u32_at(&b, 4), u16_at(&b, 14)));
            }
            b"auxi" if len >= 36 => {
                let mut b = [0u8; 36];
                r.read_exact(&mut b).map_err(|e| e.to_string())?;
                let hz = u32_at(&b, 32);
                if hz > 0 {
                    auxi_centre = Some(hz as i64);
                }
            }
            b"data" => {
                // A recording still being written can claim 0 or ~4 GB.
                let end = r.seek(SeekFrom::End(0)).map_err(|e| e.to_string())?;
                let real = end.saturating_sub(here);
                data = Some((here, if len == 0 || len > real { real } else { len }));
            }
            _ => {}
        }
        let next = here + len + (len & 1);
        if r.seek(SeekFrom::Start(next)).is_err() {
            break;
        }
        // Chunks after data (SDR# writes auxi first, others after) still count.
    }
    let (tag, channels, rate, bits) = fmt.ok_or("it has no format chunk")?;
    if channels != 2 {
        return Err(format!("it has {channels} channel(s); an I/Q recording has two"));
    }
    let sample = match (tag, bits) {
        (1, 8) => Sample::U8,
        (1, 16) => Sample::I16,
        (1, 24) => Sample::I24,
        (1, 32) => Sample::I32,
        (3, 32) => Sample::F32,
        _ => return Err(format!("its samples ({bits}-bit, format {tag}) aren't a kind I can play")),
    };
    let (data_offset, data_bytes) = data.ok_or("it has no sample data")?;
    if rate == 0 {
        return Err("it says its sample rate is 0".into());
    }
    Ok(Info {
        rate: rate as f64,
        sample,
        centre_hz: auxi_centre,
        centre_from: if auxi_centre.is_some() { "the file's auxi chunk" } else { "" },
        data_offset,
        data_bytes,
        full_scale_dbm: None,
    })
}

/// The last "<number><Hz|kHz|MHz>" in a file name.
pub fn centre_from_name(name: &str) -> Option<i64> {
    let mut best = None;
    for tok in name.split(['_', '-', ' ', ',']) {
        let t = tok.trim_end_matches(".wav").trim_end_matches(".sigmf-data").trim_end_matches(".sigmf-meta");
        let lower = t.to_ascii_lowercase();
        let (num, mult) = if let Some(n) = lower.strip_suffix("mhz") {
            (n, 1e6)
        } else if let Some(n) = lower.strip_suffix("khz") {
            (n, 1e3)
        } else if let Some(n) = lower.strip_suffix("hz") {
            (n, 1.0)
        } else {
            continue;
        };
        if let Ok(v) = num.parse::<f64>()
            && v > 0.0 && v.is_finite() {
                best = Some((v * mult).round() as i64);
            }
    }
    best
}

/// An I/Q library's sidecar: `meta.json` beside the recording.
fn meta_json(path: &Path) -> Option<serde_json::Value> {
    let meta = path.parent()?.join("meta.json");
    serde_json::from_slice(&std::fs::read(meta).ok()?).ok()
}

fn centre_from_meta_json(path: &Path) -> Option<i64> {
    let hz = meta_json(path)?.get("centre_hz")?.as_f64()?;
    (hz > 0.0).then_some(hz.round() as i64)
}

/// `full_scale_dbm` in the sidecar: dBm at the antenna of a full-scale
/// complex sinusoid, for a recorder that knows its gain.
fn full_scale_from_meta_json(path: &Path) -> Option<f32> {
    meta_json(path)?.get("full_scale_dbm")?.as_f64().filter(|v| v.is_finite()).map(|v| v as f32)
}

/// A SigMF pair: from either file's path, the data file and its info.
pub fn parse_sigmf(path: &Path) -> Result<(PathBuf, Info), String> {
    let s = path.to_string_lossy();
    let base = s.strip_suffix(".sigmf-data").or_else(|| s.strip_suffix(".sigmf-meta")).unwrap_or(&s);
    let meta_path = PathBuf::from(format!("{base}.sigmf-meta"));
    let data_path = PathBuf::from(format!("{base}.sigmf-data"));
    let meta: serde_json::Value = serde_json::from_slice(
        &std::fs::read(&meta_path).map_err(|_| "its .sigmf-meta file is missing".to_string())?,
    )
    .map_err(|_| "its .sigmf-meta file isn't valid JSON".to_string())?;
    let g = &meta["global"];
    let dt = g["core:datatype"].as_str().unwrap_or("");
    let sample = match dt {
        "ci16_le" => Sample::I16,
        "ci8" => Sample::I8,
        "cu8" => Sample::U8,
        "cf32_le" => Sample::F32,
        _ => return Err(format!("its sample type \"{dt}\" isn't one I can play")),
    };
    let rate = g["core:sample_rate"].as_f64().filter(|r| *r > 0.0).ok_or("it doesn't give a sample rate")?;
    let centre = meta["captures"][0]["core:frequency"].as_f64().map(|f| f.round() as i64);
    let bytes = std::fs::metadata(&data_path).map_err(|_| "its .sigmf-data file is missing".to_string())?.len();
    Ok((
        data_path,
        Info {
            rate,
            sample,
            centre_hz: centre,
            centre_from: if centre.is_some() { "its SigMF metadata" } else { "" },
            data_offset: 0,
            data_bytes: bytes,
            full_scale_dbm: g["ohs:full_scale_dbm"].as_f64().filter(|v| v.is_finite()).map(|v| v as f32),
        },
    ))
}

/// Everything about a recording the panel shows before it plays.
pub fn probe(path: &Path) -> Result<(PathBuf, Info), String> {
    let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let (data, mut info) = if name.ends_with(".sigmf-data") || name.ends_with(".sigmf-meta") {
        parse_sigmf(path)?
    } else {
        let f = File::open(path).map_err(|e| format!("it can't be opened ({e})"))?;
        (path.to_path_buf(), parse_wav(&mut BufReader::new(f))?)
    };
    if info.full_scale_dbm.is_none() {
        info.full_scale_dbm = full_scale_from_meta_json(path);
    }
    if info.centre_hz.is_none() {
        if let Some(hz) = centre_from_meta_json(path) {
            info.centre_hz = Some(hz);
            info.centre_from = "the library's meta.json";
        } else if let Some(hz) = centre_from_name(&name) {
            info.centre_hz = Some(hz);
            info.centre_from = "the file name";
        }
    }
    Ok((data, info))
}

pub(crate) fn run(cfg: Config, ctx: &mut Ctx) {
    let name = cfg.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let fail = |ctx: &Ctx, m: String| {
        ctx.set(|s| {
            s.state = State::Failed;
            s.message = m;
        })
    };
    let (data_path, info) = match probe(&cfg.path) {
        Ok(v) => v,
        Err(why) => return fail(ctx, format!("Can't play {name}: {why}")),
    };
    let (centre, from) = match (cfg.centre_hz, info.centre_hz) {
        (Some(c), _) => (c, "you"),
        (None, Some(c)) => (c, info.centre_from),
        (None, None) => {
            return fail(ctx, format!("{name} doesn't say what frequency it was recorded at; enter it to play it"));
        }
    };
    let mut f = match File::open(&data_path) {
        Ok(f) => BufReader::with_capacity(1 << 16, f),
        Err(e) => return fail(ctx, format!("Can't open {name} ({e})")),
    };
    let half = (info.rate / 2.0) as i64;
    ctx.set(|s| {
        s.tunable = false;
        s.range_hz = Some((centre, centre));
        s.facts = vec![
            ("File".into(), name.clone()),
            ("Centre".into(), format!("{:.6} MHz (from {from})", centre as f64 / 1e6)),
            ("Covers".into(), format!("{:.3}-{:.3} MHz", (centre - half) as f64 / 1e6, (centre + half) as f64 / 1e6)),
            ("Length".into(), format!("{:.1} s", info.seconds())),
        ];
    });
    let width = 2 * info.sample.bytes();
    // 10 ms a block in real time; bigger blocks at the emulator's pace.
    let frames = ((info.rate / 100.0) as usize).clamp(64, 16_384);
    let mut raw = vec![0u8; frames * width];
    let mut iq = Vec::with_capacity(frames);
    let mut pos = 0u64;
    let total = info.frames();
    if f.seek(SeekFrom::Start(info.data_offset)).is_err() || total == 0 {
        return fail(ctx, format!("{name} has no samples"));
    }
    match info.full_scale_dbm {
        Some(full_scale_dbm) => ctx.feed.set_level(crate::level::Level { full_scale_dbm, from: crate::level::From::Metadata }),
        None => ctx.feed.estimate_level(),
    }
    ctx.feed.format(centre, info.rate);
    ctx.set(|s| {
        s.state = State::Streaming;
        s.message = format!("Playing {name}");
    });
    let start = Instant::now();
    let mut played = 0u64;
    loop {
        for c in ctx.drain() {
            if let Command::Rate(r) = c {
                ctx.feed.set_rate(r);
            }
        }
        if ctx.stopping() {
            return;
        }
        if pos >= total {
            if !cfg.looped {
                ctx.set(|s| {
                    s.state = State::Ended;
                    s.message = format!("{name} has finished");
                });
                return;
            }
            if f.seek(SeekFrom::Start(info.data_offset)).is_err() {
                return fail(ctx, format!("Can't rewind {name}"));
            }
            pos = 0;
            ctx.feed.split();
        }
        let n = (frames as u64).min(total - pos) as usize;
        if cfg.pace == Pace::Emulator {
            if !ctx.feed.wait_for_room(n, Duration::from_millis(100)) {
                continue;
            }
        } else {
            let due = Duration::from_secs_f64(played as f64 / info.rate);
            if let Some(w) = due.checked_sub(start.elapsed()) {
                std::thread::sleep(w.min(Duration::from_millis(50)));
                if w > Duration::from_millis(50) {
                    continue;
                }
            }
        }
        if f.read_exact(&mut raw[..n * width]).is_err() {
            pos = total;
            continue;
        }
        iq.clear();
        let b = info.sample.bytes();
        iq.extend(raw[..n * width].chunks_exact(width).map(|p| [info.sample.value(&p[..b]), info.sample.value(&p[b..])]));
        ctx.feed.push(&iq);
        pos += n as u64;
        played += n as u64;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Config as Src, Source};
    use std::io::Cursor;

    /// A WAV of `n` frames of a tone at `hz`, `rate`, in `sample` form,
    /// with an optional auxi chunk saying `centre`.
    pub(crate) fn wav(sample: Sample, rate: u32, hz: f64, n: usize, centre: Option<u32>) -> Vec<u8> {
        let (tag, bits) = match sample {
            Sample::U8 => (1u16, 8u16),
            Sample::I16 => (1, 16),
            Sample::I24 => (1, 24),
            Sample::I32 => (1, 32),
            Sample::F32 => (3, 32),
            Sample::I8 => unreachable!(),
        };
        let mut data = Vec::new();
        for k in 0..n {
            let a = std::f64::consts::TAU * hz * k as f64 / rate as f64;
            for v in [0.5 * a.cos(), 0.5 * a.sin()] {
                match sample {
                    Sample::U8 => data.push((128.0 + v * 127.0).round() as u8),
                    Sample::I16 => data.extend(((v * 32767.0).round() as i16).to_le_bytes()),
                    Sample::I24 => data.extend(&((v * 8_388_607.0).round() as i32).to_le_bytes()[..3]),
                    Sample::I32 => data.extend(((v * 2_147_483_647.0).round() as i32).to_le_bytes()),
                    Sample::F32 => data.extend((v as f32).to_le_bytes()),
                    Sample::I8 => unreachable!(),
                }
            }
        }
        let mut out = b"RIFF\0\0\0\0WAVE".to_vec();
        if let Some(c) = centre {
            // SDR# puts auxi before fmt; parse in any order.
            let mut aux = vec![0u8; 32];
            aux.extend(c.to_le_bytes());
            aux.extend([0u8; 4]);
            out.extend(b"auxi");
            out.extend((aux.len() as u32).to_le_bytes());
            out.extend(aux);
        }
        let block = 2 * bits / 8;
        out.extend(b"fmt ");
        out.extend(16u32.to_le_bytes());
        out.extend(tag.to_le_bytes());
        out.extend(2u16.to_le_bytes());
        out.extend(rate.to_le_bytes());
        out.extend((rate * block as u32).to_le_bytes());
        out.extend(block.to_le_bytes());
        out.extend(bits.to_le_bytes());
        out.extend(b"data");
        out.extend((data.len() as u32).to_le_bytes());
        out.extend(data);
        let len = (out.len() - 8) as u32;
        out[4..8].copy_from_slice(&len.to_le_bytes());
        out
    }

    #[test]
    fn every_sample_kind_parses_and_scales_to_the_same_level() {
        for s in [Sample::U8, Sample::I16, Sample::I24, Sample::I32, Sample::F32] {
            let w = wav(s, 48_000, 1_000.0, 100, Some(7_074_000));
            let info = parse_wav(&mut Cursor::new(&w)).unwrap();
            assert_eq!((info.sample, info.rate, info.centre_hz, info.frames()), (s, 48_000.0, Some(7_074_000), 100));
            let b = s.bytes();
            let first = &w[info.data_offset as usize..];
            let i = s.value(&first[..b]);
            assert!((i - 16_383.0).abs() < 70.0, "{s:?}: {i}");
        }
    }

    #[test]
    fn mono_and_non_wav_files_are_refused_in_words() {
        let mut w = wav(Sample::I16, 8_000, 0.0, 4, None);
        let at = w.windows(4).position(|x| x == b"fmt ").unwrap() + 10;
        w[at] = 1;
        assert_eq!(parse_wav(&mut Cursor::new(&w)).unwrap_err(), "it has 1 channel(s); an I/Q recording has two");
        assert_eq!(parse_wav(&mut Cursor::new(b"ID3\x04garbage...")).unwrap_err(), "it isn't a WAV file");
    }

    #[test]
    fn centre_frequencies_come_from_each_programs_naming() {
        assert_eq!(centre_from_name("SDRSharp_20170815_154805Z_7074000Hz_IQ.wav"), Some(7_074_000));
        assert_eq!(centre_from_name("SDRconnect_IQ_20240117_112031_14074000HZ.wav"), Some(14_074_000));
        assert_eq!(centre_from_name("HDSDR_20170815_154805Z_7074kHz_RF.wav"), Some(7_074_000));
        assert_eq!(centre_from_name("baseband_14074000Hz_11-20-31_17-01-2024.wav"), Some(14_074_000));
        assert_eq!(centre_from_name("linkbox-ham-20261014-214923Z-21.060MHz-CW.sigmf-data"), Some(21_060_000));
        assert_eq!(centre_from_name("m9psy-20m-20261013T122445Z.wav"), None);
    }

    fn scratch(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("sdrsrc-test-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn the_library_sidecar_supplies_a_kiwi_recordings_centre() {
        let d = scratch("meta");
        let p = d.join("m9psy-20m-20261013T122445Z.wav");
        std::fs::write(&p, wav(Sample::I16, 12_000, 0.0, 10, None)).unwrap();
        std::fs::write(d.join("meta.json"), br#"{"centre_hz": 14076500.0}"#).unwrap();
        let (_, info) = probe(&p).unwrap();
        assert_eq!((info.centre_hz, info.centre_from), (Some(14_076_500), "the library's meta.json"));
        assert_eq!(info.full_scale_dbm, None);
        std::fs::write(d.join("meta.json"), br#"{"centre_hz": 14076500.0, "full_scale_dbm": -42.5}"#).unwrap();
        assert_eq!(probe(&p).unwrap().1.full_scale_dbm, Some(-42.5));
        std::fs::remove_dir_all(d).unwrap();
    }

    #[test]
    fn sigmf_pairs_play_from_their_metadata() {
        let d = scratch("sigmf");
        let base = d.join("rec");
        std::fs::write(
            d.join("rec.sigmf-meta"),
            br#"{"global":{"core:datatype":"ci16_le","core:sample_rate":96000,"ohs:full_scale_dbm":-60},"captures":[{"core:frequency":144800000}]}"#,
        )
        .unwrap();
        std::fs::write(d.join("rec.sigmf-data"), vec![0u8; 400]).unwrap();
        let (data, info) = probe(&base.with_extension("sigmf-meta")).unwrap();
        assert_eq!(data, d.join("rec.sigmf-data"));
        assert_eq!((info.rate, info.centre_hz, info.frames()), (96_000.0, Some(144_800_000), 100));
        assert_eq!(info.full_scale_dbm, Some(-60.0));
        std::fs::remove_dir_all(d).unwrap();
    }

    #[test]
    fn a_recording_without_a_centre_asks_for_one() {
        let d = scratch("nocentre");
        let p = d.join("capture.wav");
        std::fs::write(&p, wav(Sample::I16, 12_000, 0.0, 10, None)).unwrap();
        let src = Source::start(Src::Wav(Config { path: p, centre_hz: None, looped: true, pace: Pace::RealTime }), 12_000);
        let end = Instant::now() + Duration::from_secs(5);
        while src.status().state != State::Failed && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(src.status().message, "capture.wav doesn't say what frequency it was recorded at; enter it to play it");
        std::fs::remove_dir_all(d).unwrap();
    }

    #[test]
    fn emulator_pace_loses_nothing_and_loops_with_a_marked_join() {
        let d = scratch("loop");
        let p = d.join("tone.wav");
        std::fs::write(&p, wav(Sample::I16, 48_000, 1_500.0, 4_800, Some(10_000_000))).unwrap();
        let mut src = Source::start(Src::Wav(Config { path: p, centre_hz: None, looped: true, pace: Pace::Emulator }), 48_000);
        let mut buf = [[0i16; 2]; 1000];
        let (mut total, mut joins) = (0usize, 0);
        let end = Instant::now() + Duration::from_secs(10);
        while total < 4_800 * 3 + 10 && Instant::now() < end {
            match src.read(&mut buf) {
                Some(c) => {
                    assert_eq!((c.centre_hz, c.gap), (10_000_000, 0));
                    if c.discontinuity {
                        joins += 1;
                    }
                    total += c.len;
                }
                None => std::thread::sleep(Duration::from_millis(1)),
            }
        }
        assert!(total > 4_800 * 3, "{total}");
        assert_eq!(joins, 4, "the start and three loop joins");
        let st = src.status();
        assert_eq!((st.dropped, st.tunable), (0, false));
        assert!(st.facts.iter().any(|(k, v)| k == "Centre" && v.contains("auxi")));
        std::fs::remove_dir_all(d).unwrap();
    }

    #[test]
    fn real_time_pace_takes_about_as_long_as_the_recording() {
        let d = scratch("rt");
        let p = d.join("x_1000000Hz.wav");
        std::fs::write(&p, wav(Sample::I16, 24_000, 0.0, 7_200, None)).unwrap();
        let mut src = Source::start(Src::Wav(Config { path: p, centre_hz: None, looped: false, pace: Pace::RealTime }), 24_000);
        let t = Instant::now();
        let mut buf = [[0i16; 2]; 4096];
        let mut n = 0;
        while src.status().state != State::Ended || src.available() > 0 {
            if let Some(c) = src.read(&mut buf) {
                n += c.len;
            } else {
                std::thread::sleep(Duration::from_millis(2));
            }
            assert!(t.elapsed() < Duration::from_secs(5));
        }
        let s = t.elapsed().as_secs_f64();
        assert!((0.2..0.6).contains(&s), "0.3 s of samples took {s} s");
        assert!((7_000..=7_200).contains(&n), "{n}");
        std::fs::remove_dir_all(d).unwrap();
    }

    /// A recording says its level, or has it estimated from its noise once
    /// it plays: here a bare carrier with no noise, which the estimate
    /// keeps within a receiver's reach rather than at +60 dBm.
    #[test]
    fn a_recording_reports_its_level_from_metadata_or_its_noise() {
        let d = scratch("level");
        let p = d.join("tone_7074000Hz.wav");
        std::fs::write(&p, wav(Sample::I16, 48_000, 1_000.0, 48_000, None)).unwrap();
        let level = |p: &Path| {
            let mut src = Source::start(Src::Wav(Config { path: p.into(), centre_hz: None, looped: true, pace: Pace::Emulator }), 48_000);
            let mut buf = [[0i16; 2]; 4096];
            let end = Instant::now() + Duration::from_secs(10);
            while src.status().level.is_none() && Instant::now() < end {
                if src.read(&mut buf).is_none() {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
            src.status().level.unwrap()
        };
        let l = level(&p);
        assert_eq!((l.full_scale_dbm, l.from), (0.0, crate::level::From::NoiseFloor));
        std::fs::write(d.join("meta.json"), br#"{"full_scale_dbm": -40}"#).unwrap();
        let l = level(&p);
        assert_eq!((l.full_scale_dbm, l.from), (-40.0, crate::level::From::Metadata));
        std::fs::remove_dir_all(d).unwrap();
    }
}
