//! Speaker FT8: bounded UTC slots, PCM conversion, and cancellable Python jobs.
use crate::{audio, audio_capture::Wav, client::Client, image::invalid, python::Python};
use speaker_wire::{Frame, SAMPLES};
use std::{
    collections::VecDeque,
    fs::{self, File},
    io::{self, Read, Seek, SeekFrom},
    path::{Path, PathBuf},
    process::Stdio,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc::{self, Receiver, SyncSender},
    },
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
pub const SLOT: usize = 15 * 12_000;
#[derive(Clone, Debug)]
pub struct Decode {
    pub time: String,
    pub snr: f64,
    pub dt: f64,
    pub freq: f64,
    pub message: String,
}
#[derive(Default)]
pub struct Model {
    pub live_available: bool,
    pub rows: VecDeque<Decode>,
}
impl Model {
    pub fn refresh(client: &Client) -> io::Result<Self> {
        Ok(Self {
            live_available: audio::Model::refresh(client)?.available,
            ..Self::default()
        })
    }
    pub fn accept(&mut self, rows: Vec<Decode>) {
        for row in rows {
            if self.rows.len() >= 1000 {
                self.rows.pop_front();
            }
            self.rows.push_back(row);
        }
    }
}
pub fn parse(raw: &[u8], offset: f64) -> io::Result<Vec<Decode>> {
    let json: serde_json::Value = serde_json::from_slice(raw).map_err(io::Error::other)?;
    json.as_array()
        .ok_or_else(|| invalid("FT8 output must be a JSON list"))?
        .iter()
        .map(|r| {
            let number = |k: &str| {
                r[k].as_f64()
                    .filter(|n| n.is_finite())
                    .ok_or_else(|| invalid(format!("FT8 lacks {k}")))
            };
            Ok(Decode {
                time: match &r["time"] {
                    serde_json::Value::String(s) => s.clone(),
                    v => format!(
                        "{:.2} s",
                        v.as_f64().ok_or_else(|| invalid("FT8 lacks time"))? + offset
                    ),
                },
                snr: number("snr")?,
                dt: number("dt")?,
                freq: number("freq")?,
                message: r["message"]
                    .as_str()
                    .ok_or_else(|| invalid("FT8 lacks message"))?
                    .into(),
            })
        })
        .collect()
}
/// Windowed-sinc low-pass before 4:1 decimation; stereo is mixed before filtering.
pub struct Downsample {
    history: [f64; 63],
    coeff: [f64; 63],
    pos: usize,
    phase: usize,
}
impl Default for Downsample {
    fn default() -> Self {
        let mut coeff = [0.0; 63];
        for (i, c) in coeff.iter_mut().enumerate() {
            let x = i as f64 - 31.0;
            let f = 5_000.0 / 48_000.0;
            *c = if x == 0.0 {
                2.0 * f
            } else {
                (2.0 * std::f64::consts::PI * f * x).sin() / (std::f64::consts::PI * x)
            } * (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / 62.0).cos());
        }
        let sum: f64 = coeff.iter().sum();
        for c in &mut coeff {
            *c /= sum;
        }
        Self {
            history: [0.0; 63],
            coeff,
            pos: 0,
            phase: 0,
        }
    }
}
impl Downsample {
    pub fn convert(&mut self, pcm: &[i16], channels: usize) -> Vec<i16> {
        let mut out = Vec::with_capacity(pcm.len() / channels / 4);
        for frame in pcm.chunks_exact(channels) {
            self.history[self.pos] = frame.iter().map(|s| *s as f64).sum::<f64>() / channels as f64;
            self.pos = (self.pos + 1) % 63;
            self.phase += 1;
            if self.phase == 4 {
                self.phase = 0;
                let value: f64 = self
                    .coeff
                    .iter()
                    .enumerate()
                    .map(|(i, c)| c * self.history[(self.pos + 62 - i) % 63])
                    .sum();
                out.push(value.round().clamp(-32768.0, 32767.0) as i16);
            }
        }
        out
    }
}
pub struct Slot {
    pub pcm: Vec<i16>,
    pub unix: u64,
}
#[derive(Default)]
pub struct Slotter {
    filter: Downsample,
    next: Option<u64>,
    expected: Option<u32>,
    collect: bool,
    pcm: Vec<i16>,
}
impl Slotter {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    /// IHA1 lacks timestamps: anchor sample zero to first arrival minus 20 ms,
    /// then count samples so TCP jitter cannot move later slot boundaries.
    pub fn push(&mut self, f: &Frame, received: SystemTime) -> Option<Slot> {
        if self.expected.is_some_and(|seq| seq != f.header.sequence) {
            self.reset();
        }
        self.expected = Some(f.header.sequence.wrapping_add(1));
        let first = received
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos()
            .saturating_sub(20_000_000)
            * 12_000
            / 1_000_000_000;
        let mut at = self.next.unwrap_or(first as u64);
        let mut ready = None;
        for sample in self.filter.convert(
            &f.pcm[..SAMPLES * f.header.channels as usize],
            f.header.channels as usize,
        ) {
            let pos = at % SLOT as u64;
            if pos == 0 {
                self.pcm.clear();
                self.collect = true;
            }
            if self.collect {
                self.pcm.push(sample);
            }
            if pos == SLOT as u64 - 1 && self.collect {
                ready = Some(Slot {
                    pcm: std::mem::take(&mut self.pcm),
                    unix: at / 12_000 - 14,
                });
                self.collect = false;
            }
            at += 1;
        }
        self.next = Some(at);
        ready
    }
}
pub enum Job {
    Live(Slot),
    File(PathBuf),
}
pub enum Event {
    Busy,
    Rows(Vec<Decode>),
    Done(Result<(), String>),
}
pub struct Decoder {
    pub jobs: SyncSender<Job>,
    pub events: Receiver<Event>,
    stop: Arc<AtomicBool>,
}
impl Decoder {
    pub fn new(python: Python) -> Self {
        let (jobs, rx) = mpsc::sync_channel(1);
        let (tx, events) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let end = stop.clone();
        std::thread::spawn(move || {
            while !end.load(Ordering::Relaxed) {
                let job = match rx.recv_timeout(Duration::from_millis(50)) {
                    Ok(job) => job,
                    Err(mpsc::RecvTimeoutError::Timeout) => continue,
                    Err(_) => break,
                };
                let _ = tx.send(Event::Busy);
                let result = (|| {
                    match job {
                        Job::Live(slot) => {
                            let rows = decode_pcm(&python, &slot.pcm, Some(slot.unix), 0.0, &end)?;
                            let _ = tx.send(Event::Rows(rows));
                        }
                        Job::File(path) => {
                            let mut source = WavInput::open(&path)?;
                            let mut filter = Downsample::default();
                            let mut offset = 0.0;
                            while let Some(pcm) = source.slot(&mut filter)? {
                                if end.load(Ordering::Relaxed) {
                                    return Err(io::Error::other("FT8 cancelled"));
                                }
                                if pcm.len() < 151_680 {
                                    break;
                                }
                                let rows = decode_pcm(&python, &pcm, None, offset, &end)?;
                                let _ = tx.send(Event::Rows(rows));
                                offset += 15.0;
                            }
                        }
                    }
                    Ok(())
                })()
                .map_err(|e: io::Error| e.to_string());
                let _ = tx.send(Event::Done(result));
            }
        });
        Self { jobs, events, stop }
    }
}
impl Drop for Decoder {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}
struct Temp(PathBuf);
impl Temp {
    fn new() -> io::Result<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let path = std::env::temp_dir().join(format!(
            "icom-hv-ft8-{}-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path)?;
        Ok(Self(path))
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
fn decode_pcm(
    python: &Python,
    pcm: &[i16],
    unix: Option<u64>,
    offset: f64,
    stop: &AtomicBool,
) -> io::Result<Vec<Decode>> {
    let temp = Temp::new()?;
    let input = temp.0.join("slot.wav");
    let mut wav = Wav::create(&input, 1, 12_000)?;
    wav.write(pcm)?;
    wav.finish()?;
    let stdout = temp.0.join("stdout.json");
    let stderr = temp.0.join("stderr.txt");
    let mut command = python.command();
    command.args(["-c","import json,sys; from datetime import datetime,timezone; from tools.ft8 import decode_wav; start=datetime.fromtimestamp(int(sys.argv[2]),timezone.utc) if sys.argv[2] else None; print(json.dumps(decode_wav(sys.argv[1],start),allow_nan=False))"]).arg(&input).arg(unix.map_or(String::new(),|n|n.to_string())).stdout(Stdio::from(File::create(&stdout)?)).stderr(Stdio::from(File::create(&stderr)?));
    let mut child = command
        .spawn()
        .map_err(|e| io::Error::other(format!("Cannot run Python FT8 decoder: {e}")))?;
    let deadline = Instant::now() + Duration::from_secs(120);
    let status = loop {
        if let Some(status) = child.try_wait()? {
            break status;
        }
        if stop.load(Ordering::Relaxed) || Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            return Err(io::Error::other(
                "FT8 decode cancelled or exceeded 120 seconds",
            ));
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    fn bounded(path: &Path) -> io::Result<Vec<u8>> {
        let mut bytes = vec![];
        File::open(path)?.take(1_048_577).read_to_end(&mut bytes)?;
        if bytes.len() > 1_048_576 {
            return Err(invalid("oversized FT8 response"));
        }
        Ok(bytes)
    }
    if !status.success() {
        return Err(io::Error::other(
            String::from_utf8_lossy(&bounded(&stderr)?)
                .trim()
                .to_owned(),
        ));
    }
    parse(&bounded(&stdout)?, offset)
}
/// Stream recorded WAVs in 15 s chunks, accepting our 48 kHz stereo files and
/// the tools/ft8 native 12 kHz mono format. Ancillary RIFF chunks are skipped.
struct WavInput {
    file: File,
    rate: u32,
    channels: usize,
    remaining: u64,
}
impl WavInput {
    fn open(path: &Path) -> io::Result<Self> {
        let mut file = File::open(path)?;
        let length = file.metadata()?.len();
        let mut head = [0; 12];
        file.read_exact(&mut head)?;
        if &head[..4] != b"RIFF" || &head[8..] != b"WAVE" {
            return Err(invalid("Choose a PCM16 WAV recording"));
        }
        let mut format = None;
        loop {
            let mut chunk = [0; 8];
            file.read_exact(&mut chunk)?;
            let n = u32::from_le_bytes(chunk[4..].try_into().unwrap()) as u64;
            let start = file.stream_position()?;
            if start + n > length {
                return Err(invalid("truncated WAV chunk"));
            }
            if &chunk[..4] == b"fmt " {
                if n < 16 {
                    return Err(invalid("short WAV format"));
                }
                let mut fmt = [0; 16];
                file.read_exact(&mut fmt)?;
                let channels = u16::from_le_bytes(fmt[2..4].try_into().unwrap()) as usize;
                let rate = u32::from_le_bytes(fmt[4..8].try_into().unwrap());
                if fmt[..2] != [1, 0]
                    || fmt[14..16] != [16, 0]
                    || !(1..=2).contains(&channels)
                    || !matches!(rate, 12_000 | 48_000)
                {
                    return Err(invalid(
                        "FT8 accepts PCM16 WAV at 12 or 48 kHz, mono or stereo",
                    ));
                }
                format = Some((rate, channels));
            } else if &chunk[..4] == b"data" {
                let (rate, channels) = format.ok_or_else(|| invalid("WAV data precedes format"))?;
                if n % (channels as u64 * 2) != 0 {
                    return Err(invalid("partial WAV frame"));
                }
                return Ok(Self {
                    file,
                    rate,
                    channels,
                    remaining: n,
                });
            }
            file.seek(SeekFrom::Start(start + n + (n % 2)))?;
        }
    }
    fn slot(&mut self, filter: &mut Downsample) -> io::Result<Option<Vec<i16>>> {
        if self.remaining == 0 {
            return Ok(None);
        }
        let n = self
            .remaining
            .min(15 * self.rate as u64 * self.channels as u64 * 2) as usize;
        let mut raw = vec![0; n];
        self.file.read_exact(&mut raw)?;
        self.remaining -= n as u64;
        let pcm: Vec<_> = raw
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]))
            .collect();
        Ok(Some(if self.rate == 48_000 {
            filter.convert(&pcm, self.channels)
        } else {
            pcm.chunks_exact(self.channels)
                .map(|s| (s.iter().map(|v| *v as i32).sum::<i32>() / self.channels as i32) as i16)
                .collect()
        }))
    }
}
