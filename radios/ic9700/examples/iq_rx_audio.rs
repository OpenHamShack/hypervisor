//! Radio-free analog-path gauge: play a known I/Q capture through the exact
//! IC-9700 receive chain the emulator runs (`ic9700::receive::chain`, generic
//! or the private `faithful-rx` table profile) and write the demodulated
//! speaker audio as a WAV. A decoder then scores that audio against the
//! capture's known content; the score is the fidelity number thrust 2 drives
//! upward. Nothing here re-implements the DSP: the same NCO, channel FIRs and
//! demodulator that core 0 consumes on a Pi produce these samples.
//!
//!   cargo run --release -p ic9700 --example iq_rx_audio -- \
//!       IQ.wav RATE CENTRE_HZ TUNE_HZ MODE OUT.wav [--span HZ] [--faithful BLOB]
//!
//! IQ.wav is stereo PCM16, I on the left channel and Q on the right (the
//! `tools/decode_iq.py` convention); a `.ci16` file is raw interleaved
//! little-endian I,Q instead. RATE is the capture sample rate, CENTRE_HZ the
//! capture's RF centre, TUNE_HZ where the receiver is tuned, MODE one of
//! lsb/usb/cw/cwr/am/fm/dv. OUT.wav is mono PCM16 at the chain's own audio
//! rate, which the tool prints. `--faithful BLOB` needs the `faithful-rx`
//! feature and the private packed RX table blob; without it the generic chain
//! runs and the tool says which profile was selected.
use ic9700::{fpga::BINS, receive};
use parts::{
    iq::{Adapter, Calibration, Chain, Mode, ScopeConfig, Tuning},
    rflink::RfSink,
};
use std::{env, error::Error, fs, io::Write, path::Path};

/// Audio-only capture: the chain calls `audio()` with the speaker PCM and its
/// rate; everything else (level, scope, VFO) is ignored for this gauge.
struct AudioSink {
    pcm: Vec<i16>,
    rate: u32,
}
impl RfSink for AudioSink {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.rate = rate;
        self.pcm.extend_from_slice(pcm);
    }
    // DV delivers a discriminator stream rather than speaker audio; treat it
    // as the gauge's audio so a DV capture still produces a WAV to score.
    fn discriminator(&mut self, rate: u32, pcm: &[i16]) {
        self.rate = rate;
        self.pcm.extend_from_slice(pcm);
    }
    fn off(&mut self) {}
}
impl Adapter for AudioSink {
    fn calibration(&self) -> Calibration {
        receive::CALIBRATION
    }
}

fn mode(name: &str) -> Result<Mode, Box<dyn Error>> {
    Ok(match name.to_ascii_lowercase().as_str() {
        "lsb" => Mode::Lsb,
        "usb" => Mode::Usb,
        "cw" => Mode::Cw,
        "cwr" => Mode::Cwr,
        "am" => Mode::Am,
        "fm" => Mode::Fm,
        "dv" => Mode::Dv,
        other => return Err(format!("unknown mode {other}").into()),
    })
}

/// Minimal RIFF/PCM16 reader: returns interleaved channels and the channel
/// count. Only the uncompressed PCM16 WAVs this gauge produces are accepted.
fn read_wav(bytes: &[u8]) -> Result<(Vec<i16>, u16), Box<dyn Error>> {
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err("not a RIFF/WAVE file".into());
    }
    let mut pos = 12;
    let mut channels = 0u16;
    let mut bits = 0u16;
    let mut format = 0u16;
    let mut data: Option<&[u8]> = None;
    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let size = u32::from_le_bytes(bytes[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let body = pos + 8;
        if body + size > bytes.len() {
            return Err("truncated WAV chunk".into());
        }
        if id == b"fmt " && size >= 16 {
            format = u16::from_le_bytes(bytes[body..body + 2].try_into().unwrap());
            channels = u16::from_le_bytes(bytes[body + 2..body + 4].try_into().unwrap());
            bits = u16::from_le_bytes(bytes[body + 14..body + 16].try_into().unwrap());
        } else if id == b"data" {
            data = Some(&bytes[body..body + size]);
        }
        pos = body + size + (size & 1); // chunks are word-aligned
    }
    if format != 1 || bits != 16 {
        return Err("WAV must be uncompressed PCM16".into());
    }
    let data = data.ok_or("WAV has no data chunk")?;
    let samples = data
        .chunks_exact(2)
        .map(|b| i16::from_le_bytes([b[0], b[1]]))
        .collect();
    Ok((samples, channels))
}

/// Load the capture as complex samples scaled to the chain's i32 domain.
fn load_iq(path: &Path) -> Result<Vec<[i32; 2]>, Box<dyn Error>> {
    let bytes = fs::read(path)?;
    if path.extension().and_then(|e| e.to_str()) == Some("ci16") {
        if bytes.len() % 4 != 0 {
            return Err("ci16 file is not whole I,Q sample pairs".into());
        }
        return Ok(bytes
            .chunks_exact(4)
            .map(|b| {
                [
                    i16::from_le_bytes([b[0], b[1]]) as i32,
                    i16::from_le_bytes([b[2], b[3]]) as i32,
                ]
            })
            .collect());
    }
    let (samples, channels) = read_wav(&bytes)?;
    if channels != 2 {
        return Err("I/Q WAV must be stereo (I left, Q right)".into());
    }
    Ok(samples
        .chunks_exact(2)
        .map(|c| [c[0] as i32, c[1] as i32])
        .collect())
}

fn write_wav(path: &Path, pcm: &[i16], rate: u32) -> Result<(), Box<dyn Error>> {
    let data_len = (pcm.len() * 2) as u32;
    let byte_rate = rate * 2;
    let mut out = Vec::with_capacity(44 + pcm.len() * 2);
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&(36 + data_len).to_le_bytes());
    out.extend_from_slice(b"WAVE");
    out.extend_from_slice(b"fmt ");
    out.extend_from_slice(&16u32.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes()); // PCM
    out.extend_from_slice(&1u16.to_le_bytes()); // mono
    out.extend_from_slice(&rate.to_le_bytes());
    out.extend_from_slice(&byte_rate.to_le_bytes());
    out.extend_from_slice(&2u16.to_le_bytes()); // block align
    out.extend_from_slice(&16u16.to_le_bytes()); // bits
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data_len.to_le_bytes());
    for &s in pcm {
        out.extend_from_slice(&s.to_le_bytes());
    }
    fs::File::create(path)?.write_all(&out)?;
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.len() < 6 {
        return Err("iq_rx_audio IQ.wav RATE CENTRE_HZ TUNE_HZ MODE OUT.wav \
                    [--span HZ] [--faithful BLOB]"
            .into());
    }
    let iq_path = Path::new(&args[0]);
    let rate: u32 = args[1].parse()?;
    let centre: i64 = args[2].parse()?;
    let tune: i64 = args[3].parse()?;
    let md = mode(&args[4])?;
    let out = Path::new(&args[5]);
    let mut span: u32 = 200_000;
    let mut faithful_blob: Option<String> = None;
    let mut i = 6;
    while i < args.len() {
        match args[i].as_str() {
            "--span" => {
                span = args.get(i + 1).ok_or("--span needs a value")?.parse()?;
                i += 2;
            }
            "--faithful" => {
                faithful_blob = Some(args.get(i + 1).ok_or("--faithful needs a blob")?.clone());
                i += 2;
            }
            other => return Err(format!("unexpected argument {other}").into()),
        }
    }

    let iq = load_iq(iq_path)?;
    if iq.is_empty() {
        return Err("capture has no samples".into());
    }

    // Build the generic chain the production image uses when no private
    // table blob is installed; it is the always-available radio-free baseline.
    // The `faithful-rx` build additionally loads the private FPGA-table
    // profile, the same way `ic9700::receive::chain` does for a Pi player.
    let mut chain = Chain::<2048, BINS>::new(rate, centre);
    match &faithful_blob {
        None => eprintln!("profile: generic"),
        Some(_path) => {
            #[cfg(feature = "faithful-rx")]
            {
                // The chain borrows the table bytes for the receive run, so
                // they must outlive it; leak the one-shot blob to 'static.
                let bytes: &'static [u8] = Box::leak(fs::read(_path)?.into_boxed_slice());
                match parts::iq::tables::Tables::parse(bytes) {
                    Ok(t) if chain.use_tables(t) => eprintln!("profile: faithful (private table)"),
                    Ok(_) => eprintln!("profile: generic (faithful rate unsupported)"),
                    Err(why) => eprintln!("profile: generic (faithful fallback: {why})"),
                }
            }
            #[cfg(not(feature = "faithful-rx"))]
            return Err("--faithful needs `--features faithful-rx`".into());
        }
    }

    // Build the receiver view directly, as `receive::tuning` does from an
    // FPGA: this gauge needs no scope hardware, only the audio path.
    let mut scope = ScopeConfig::new(tune, span);
    scope.floor_dbfs10 = -1100;
    scope.ceiling_dbfs10 = -300;
    scope.rows_per_second = 25;
    chain.configure(Tuning {
        hz: tune,
        mode: md,
        scope,
    });

    let mut sink = AudioSink {
        pcm: Vec::new(),
        rate: chain.audio_rate,
    };
    chain.process(&iq, &mut sink);

    write_wav(out, &sink.pcm, sink.rate)?;
    println!(
        "ok iq_in={} audio_out={} audio_rate={} seconds={:.2}",
        iq.len(),
        sink.pcm.len(),
        sink.rate,
        sink.pcm.len() as f64 / sink.rate.max(1) as f64
    );
    Ok(())
}
