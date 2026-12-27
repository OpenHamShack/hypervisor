//! The IC-9700's DX_FMT (SSIF5) for an I/Q WAV, on the host: what a guest
//! would read from MAIN's word, as a 48 kHz mono PCM16 WAV.
//!
//!   cargo run --release -p ic9700 --target x86_64-unknown-linux-gnu \
//!       --example dxfmt_tap -- IQ.wav OUT.wav [OFFSET_HZ] [SECONDS]
//!
//! IQ.wav is stereo PCM16, I left and Q right, 8..200 kS/s, the same files
//! `tools/rf_feed.py --source file:` takes. MAIN is tuned OFFSET_HZ (default
//! 0) from the recording's centre, in FM. The I/Q goes through the Chain
//! with the IC-9700 demodulator units that the feeders use, then the
//! production `receive::Receive` adapter, `FpgaAudio` and its SSIF5 slot
//! pump, read in DMA-sized blocks, so the samples are the model's own.
//! In FM the stream is the discriminator low-passed at 270 Hz, DC coupled,
//! with PCM16 full scale at 545 Hz deviation (6 kHz/11), 0.0166 Hz per
//! count, clipping beyond (notes/ic9700-dxfmt.md, "hv model").
//!
//! Why: the hand-over software's tone-squelch (CTCSS/DTCS) code can then be run on
//! exactly the stream the guest sees, without a guest. Since 6 Dec 2026
//! this is not a 4FSK/GMSK source: the real DX_FMT drops everything above
//! ~300 Hz, so digital voice needs DX_IF. The first ~170 ms are zero while
//! the model's ring reader fills, as in a running hv.
use ic9700::{audio::{Config, FpgaAudio}, fpga::Fpga, receive::Receive};
use parts::iq::{Chain, IfFilter, Mode};
use rza1::ssif::SsifPeer;
use std::{env, error::Error, fs};

/// The fmt/data chunks of a canonical PCM WAV; nothing else is accepted.
fn read_wav(bytes: &[u8]) -> Result<(u32, Vec<[i32; 2]>), Box<dyn Error>> {
    if bytes.len() < 12 || &bytes[..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err("not a RIFF/WAVE file".into());
    }
    let (mut at, mut format, mut data) = (12, None, None);
    while at + 8 <= bytes.len() {
        let size = u32::from_le_bytes(bytes[at + 4..at + 8].try_into()?) as usize;
        let body = bytes.get(at + 8..at + 8 + size).ok_or("truncated WAV chunk")?;
        match &bytes[at..at + 4] {
            b"fmt " => format = Some(body),
            b"data" => data = Some(body),
            _ => {}
        }
        at += 8 + size + (size & 1);
    }
    let (format, data) = (format.ok_or("no fmt chunk")?, data.ok_or("no data chunk")?);
    let u16_at = |n: usize| u16::from_le_bytes([format[n], format[n + 1]]);
    if format.len() < 16 || u16_at(0) != 1 || u16_at(2) != 2 || u16_at(14) != 16 {
        return Err("I/Q WAV must be stereo PCM16 (I left, Q right)".into());
    }
    let rate = u32::from_le_bytes(format[4..8].try_into()?);
    Ok((rate, data.chunks_exact(4)
        .map(|b| [i16::from_le_bytes([b[0], b[1]]) as i32, i16::from_le_bytes([b[2], b[3]]) as i32])
        .collect()))
}

fn wav(rate: u32, pcm: &[i16]) -> Vec<u8> {
    let data = pcm.len() as u32 * 2;
    let mut out = Vec::with_capacity(44 + data as usize);
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&(36 + data).to_le_bytes());
    out.extend_from_slice(b"WAVEfmt ");
    for v in [16u32, 0x0001_0001, rate, rate * 2, 0x0010_0002] { out.extend_from_slice(&v.to_le_bytes()); }
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data.to_le_bytes());
    for s in pcm { out.extend_from_slice(&s.to_le_bytes()); }
    out
}

fn main() -> Result<(), Box<dyn Error>> {
    let a: Vec<String> = env::args().skip(1).collect();
    if !(2..=4).contains(&a.len()) {
        return Err("dxfmt_tap IQ.wav OUT.wav [OFFSET_HZ] [SECONDS]".into());
    }
    let (rate, mut samples) = read_wav(&fs::read(&a[0])?)?;
    if !(8_000..=200_000).contains(&rate) || samples.is_empty() {
        return Err("expected 8..200 kS/s and at least one I/Q sample".into());
    }
    let offset: i64 = a.get(2).map(|s| s.parse()).transpose()?.unwrap_or(0);
    if let Some(s) = a.get(3) {
        let n = (s.parse::<f64>()? * rate as f64) as usize;
        let one = samples.clone();
        while samples.len() < n { samples.extend_from_slice(&one); }
        samples.truncate(n);
    }
    // Any in-band RF frequency; only the offset from it matters.
    let centre = 145_000_000i64;
    let mut fpga = Fpga::new("3.27");
    fpga.set_rf_tuned([Some((centre + offset) as u64), None]);
    let mut audio = Box::new(FpgaAudio::new(Config::SILENT));
    audio.set_rx_mode(0, Some(5));
    let mut chain = Box::new(Chain::<2048, 1024>::new(rate, centre));
    chain.set_ic9700_demodulation(true);
    chain.tune(centre + offset, Mode::Fm);
    chain.set_if_filter(Some(IfFilter::modelled(Mode::Fm, 15_000)));
    let mut pcm = Vec::with_capacity(samples.len() * 48_000 / rate as usize + 48_000);
    let block = (rate / 100) as usize; // 10 ms, as the file feeder sends
    let mut words = vec![0u32; 4 * 480];
    for chunk in samples.chunks(block) {
        chain.process(chunk, &mut Receive(&mut audio, &mut fpga));
        // 10 ms of 96 kHz frames, two slots each: MAIN is word 1 of every
        // second frame (the first of each held pair).
        audio.rx_block(5, 0, 2, &mut words);
        pcm.extend(words.chunks_exact(4).map(|w| (w[1] as i32 >> 16) as i16));
    }
    if pcm.iter().all(|&s| s == 0) {
        return Err("SSIF5 stayed silent: no live receive path".into());
    }
    fs::write(&a[1], wav(48_000, &pcm))?;
    let peak = pcm.iter().map(|s| s.unsigned_abs()).max().unwrap_or(0);
    eprintln!("dxfmt_tap: {} samples at 48 kHz, peak {peak} ({:.0} Hz deviation)",
        pcm.len(), peak as f64 * 6000. / 11. / 32768.);
    Ok(())
}
