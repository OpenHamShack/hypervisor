//! Replay saved, private IF words through the production receiver and Audio.
//! No firmware execution, network or hardware. Buffer latency is excluded by
//! pre-filling the production RF ring; all interpolation/gain/gates are real.
#[allow(dead_code)]
#[path = "support/capture.rs"]
mod capture;
use ic7300::dsp_audio::{Audio, Config, cw_pitch_hz};
use parts::iq::{Chain, Mode, Response};
use std::{io::Write, path::Path, sync::Mutex};
struct Speaker(Mutex<Vec<i16>>);
impl hv_core::pcm::PcmSink for Speaker {
    fn push(&self, pcm: &[i16]) -> usize {
        self.0.lock().unwrap().extend_from_slice(pcm);
        pcm.len()
    }
}
fn private_new(path: &Path) -> Result<std::fs::File, Box<dyn std::error::Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../private/out")
        .canonicalize()?;
    if !path
        .parent()
        .ok_or("missing parent")?
        .canonicalize()?
        .starts_with(root)
    {
        return Err("model output must stay in private/out".into());
    }
    Ok(std::fs::OpenOptions::new()
        .create_new(true)
        .write(true)
        .open(path)?)
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() < 3 {
        return Err("usage: rx_model7300 RELEASE CAPTURE.af OUTPUT.rx [--unscaled]".into());
    }
    let source = Path::new(&args[1]);
    let words = capture::read(&source.with_extension("cap"), Path::new(&args[0]))?;
    let mut p = [0; 256];
    for w in words {
        p[(w >> 24) as usize] = w;
    }
    let raw = std::fs::read(source)?;
    if raw.len() != 16 + 96000 * 40 || &raw[..8] != b"IHVAF001" {
        return Err("requires a complete one-second 96 kHz IF capture".into());
    }
    let mode = match (p[0x22] >> 8) & 255 {
        0 => Mode::Usb,
        1 => Mode::Lsb,
        2 => Mode::Cw,
        10 => Mode::Am,
        12 => Mode::Fm,
        _ => return Err("unmeasured mode".into()),
    };
    let mut chain = Chain::<512>::new(96000, 0);
    if !args.iter().any(|s| s == "--unscaled") {
        chain.set_response(Response::Ic7300);
    }
    let pitch = cw_pitch_hz(p[0x41]);
    chain.set_cw_pitch_hz(pitch);
    // Explicit native-IF -> RF carrier convention, lower IF alias only.
    chain.tune(
        12000 + if mode == Mode::Cw { pitch as i64 } else { 0 },
        mode,
    );
    let pcm: Vec<_> = raw[16..]
        .chunks_exact(40)
        .filter_map(|row| {
            let input = i32::from_le_bytes(row[..4].try_into().unwrap());
            chain.push([input >> 8, 0])
        })
        .collect();
    assert_eq!(chain.audio_rate, 24000);
    let mut audio = Audio::new(Config::SILENT);
    let sink = Box::leak(Box::new(Speaker(Mutex::new(Vec::new()))));
    audio.set_speaker(sink);
    const PREFILL: usize = 4096;
    audio.rf_audio(24000, &pcm[..PREFILL]);
    let mut out = private_new(Path::new(&args[2]))?;
    out.write_all(b"IHVRX001")?;
    for block in 0..1000 {
        let mut feed = [0; 24];
        for (n, x) in feed.iter_mut().enumerate() {
            *x = pcm.get(PREFILL + block * 24 + n).copied().unwrap_or(0);
        }
        audio.rf_audio(24000, &feed);
        let mut rec = [0u32; 192];
        let mut fmt = [0u32; 192];
        audio.rx_block(&p, 0, 0, 2, &mut rec);
        audio.rx_block(&p, 1, 0, 2, &mut fmt);
        for frame in 0..96 {
            for x in [rec[frame * 2] as i32 >> 8, fmt[frame * 2] as i32 >> 8] {
                out.write_all(&x.to_le_bytes())?;
            }
        }
    }
    let mut out = private_new(&Path::new(&args[2]).with_extension("speaker.i16"))?;
    for x in sink.0.lock().unwrap().iter() {
        out.write_all(&x.to_le_bytes())?;
    }
    Ok(())
}
