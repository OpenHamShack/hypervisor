//! Host-only replay / throughput harness. No source dependencies or firmware.
//! cargo run --release -p parts --example sdr_replay --target x86_64-unknown-linux-gnu -- /tmp/sdr-replay
//! Optional arguments: IQ ci16_le file, rate, source centre, tuned Hz.
use parts::{
    iq::{Adapter, Calibration, Chain, Mode, ScopeConfig, ScopeRow, Tuning},
    rflink::RfSink,
};
use std::{env, error::Error, fs, path::PathBuf, time::Instant};

#[derive(Default)]
struct Capture {
    audio: Vec<i16>,
    rows: Vec<u8>,
    times: Vec<u64>,
    rate: u32,
    level: i32,
}
impl RfSink for Capture {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.rate = rate;
        self.audio.extend(pcm);
    }
    fn level(&mut self, level: i32) {
        self.level = level;
    }
    fn off(&mut self) {}
}
impl Adapter for Capture {
    fn calibration(&self) -> Calibration {
        Calibration { offset_db10: 0 }
    }
    fn scope_row(&mut self, now: u64, row: &ScopeRow<'_>) {
        self.rows.extend_from_slice(row.magnitudes);
        self.times.push(now);
    }
}
fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = env::args().skip(1).collect();
    let output = PathBuf::from(
        args.first()
            .map(String::as_str)
            .unwrap_or("/tmp/sdr-replay"),
    );
    let rate: u32 = args
        .get(2)
        .map(|s| s.parse())
        .transpose()?
        .unwrap_or(192_000);
    let centre: i64 = args
        .get(3)
        .map(|s| s.parse())
        .transpose()?
        .unwrap_or(14_100_000);
    let tuned: i64 = args
        .get(4)
        .map(|s| s.parse())
        .transpose()?
        .unwrap_or(centre);
    let samples: Vec<[i32; 2]> = if let Some(file) = args.get(1) {
        let b = fs::read(file)?;
        if b.len() % 4 != 0 {
            return Err("ci16_le file has a partial I/Q sample".into());
        }
        b.chunks_exact(4)
            .map(|p| {
                [
                    i16::from_le_bytes([p[0], p[1]]) as i32,
                    i16::from_le_bytes([p[2], p[3]]) as i32,
                ]
            })
            .collect()
    } else {
        (0..rate)
            .map(|n| {
                let tone = |hz: f64| {
                    let a = 2.0 * std::f64::consts::PI * (hz + (tuned - centre) as f64) * n as f64
                        / rate as f64;
                    [a.cos(), a.sin()]
                };
                let a = tone(750.0);
                let b = tone(2250.0);
                [
                    (a[0] * 6000.0 + b[0] * 4000.0) as i32,
                    (a[1] * 6000.0 + b[1] * 4000.0) as i32,
                ]
            })
            .collect()
    };
    let mut c = Chain::<2048, 689>::new(rate, centre);
    let mut view = ScopeConfig::new(centre, rate);
    view.rows_per_second = 25.min((rate / 2048).max(1));
    c.configure(Tuning {
        hz: tuned,
        mode: Mode::Usb,
        scope: view,
    });
    let mut capture = Capture::default();
    capture.audio.reserve(samples.len() / 2);
    capture
        .rows
        .reserve((samples.len() as u64 * 25 / rate as u64 + 1) as usize * 689);
    capture.times.reserve(capture.rows.capacity() / 689);
    let start = Instant::now();
    for block in samples.chunks(4093) {
        c.process(block, &mut capture);
    }
    let elapsed = start.elapsed();
    fs::create_dir_all(&output)?;
    let mut pgm = format!("P5\n689 {}\n255\n", capture.times.len()).into_bytes();
    pgm.extend(&capture.rows);
    fs::write(output.join("scope.pgm"), pgm)?;
    let bytes = capture.audio.len() as u32 * 2;
    let mut wav = b"RIFF".to_vec();
    wav.extend((bytes + 36).to_le_bytes());
    wav.extend(b"WAVEfmt ");
    wav.extend(16u32.to_le_bytes());
    wav.extend(1u16.to_le_bytes());
    wav.extend(1u16.to_le_bytes());
    wav.extend(capture.rate.to_le_bytes());
    wav.extend((capture.rate * 2).to_le_bytes());
    wav.extend(2u16.to_le_bytes());
    wav.extend(16u16.to_le_bytes());
    wav.extend(b"data");
    wav.extend(bytes.to_le_bytes());
    for s in &capture.audio {
        wav.extend(s.to_le_bytes());
    }
    fs::write(output.join("audio.wav"), wav)?;
    let timing = capture
        .times
        .iter()
        .enumerate()
        .map(|(n, t)| format!("{n},{t}\n"))
        .collect::<String>();
    fs::write(output.join("rows.csv"), format!("row,source_ns\n{timing}"))?;
    println!(
        "{} samples in {:.6}s: {:.1} ns/input, {:.2}x realtime; {} rows, {} audio samples at {} Hz, {} dBFS/10; chain {} bytes",
        samples.len(),
        elapsed.as_secs_f64(),
        elapsed.as_secs_f64() * 1e9 / samples.len() as f64,
        samples.len() as f64 / rate as f64 / elapsed.as_secs_f64(),
        capture.times.len(),
        capture.audio.len(),
        capture.rate,
        capture.level,
        std::mem::size_of_val(&c)
    );
    Ok(())
}
