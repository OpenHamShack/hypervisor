//! Original receive vectors, independent of proprietary firmware.
use ic9700::audio::{Config,FpgaAudio};
use rza1::ssif::SsifPeer;

#[test]
fn fmt_uses_both_ungated_sources_with_independent_readers_and_fragmented_slots() {
    let mut a = Box::new(FpgaAudio::new(Config::SILENT));
    a.rf_audio_for(0,48_000,&vec![4096;8000]);
    a.rf_audio_for(1,48_000,&vec![-8192;8000]);
    for rx in 0..2 { a.set_af(rx,0); a.set_gate(rx,false); }
    // No mode committed: DX_FMT carries the demodulator output unfiltered,
    // MAIN in word 1 (silicon, 6 Dec), SUB in word 0. DX_AF has MAIN in L.
    let mut fmt = [0;144]; a.rx_block(5,0,2,&mut fmt);
    assert_eq!(fmt[81] as i32,4096<<16);
    assert_eq!(fmt[80] as i32,-8192<<16);
    let mut af = [0;144]; a.rx_block(0,0,2,&mut af);
    assert_eq!(af[80],fmt[81]); assert_eq!(af[81],fmt[80]);
    let mut split = [0;3]; a.rx_block(5,1,2,&mut split);
    assert_eq!(split.map(|x| x as i32),[4096<<16,-8192<<16,4096<<16]);
    a.rf_off_for(0); a.rx_block(5,0,2,&mut fmt);
    assert!(fmt.chunks_exact(2).all(|f|f[1]==0 && ((f[0] as i32 >> 16) + 8192).abs() <= 4));
    a.rf_off(); a.rx_block(5,0,2,&mut fmt); assert_eq!(fmt,[0;144]);
    assert_eq!(a.tx_words,[0;6]); assert_eq!(a.speaker(),(0,0));
}

// ---- IQ -> shared Chain -> FpgaAudio -> SSIF5, as the RF feed delivers it.
// The Chain runs with the IC-9700 demodulator units that both feeders use
// (host/net iq and parts' rf_if_chain). Model scale: notes/ic9700-dxfmt.md.

use parts::iq::{Adapter, Calibration, Chain, Mode};
use parts::rflink::RfSink;

const RATE: u32 = 48_000;
const DIAL: i64 = 145_000_000;
/// The discriminator's law: PCM16 full scale is 6 kHz deviation. DX_REC
/// carries it; DX_FMT in FM adds FMT_GAIN after its low-pass.
const LSB_PER_HZ: f64 = 32768.0 / 6000.0;

struct Feed<'a>(&'a mut FpgaAudio, usize);
impl Adapter for Feed<'_> {
    fn calibration(&self) -> Calibration { Calibration::RELATIVE }
}
impl RfSink for Feed<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) { self.0.rf_audio_for(self.1, rate, pcm); }
    fn off(&mut self) { self.0.rf_off_for(self.1); }
}

/// Complex baseband FM at 48 kHz from a deviation law in Hz.
fn fm(seconds: f64, deviation: impl Fn(usize) -> f64) -> Vec<[i32; 2]> {
    let mut phase = 0f64;
    (0..(seconds * RATE as f64) as usize).map(|n| {
        phase += std::f64::consts::TAU * deviation(n) / RATE as f64;
        [(phase.cos() * 12_000.).round() as i32, (phase.sin() * 12_000.).round() as i32]
    }).collect()
}

/// SSIF5 MAIN (word 1) and SUB (word 0) and DX_REC's MAIN (odd word) for an IQ stream on MAIN,
/// read in 10 ms DMA-sized steps as the guest's pump would.
struct Taps { fmt_main: Vec<i32>, fmt_sub: Vec<i32>, held: bool, rec_main: Vec<i32> }

fn run(iq: &[[i32; 2]], fm_mode: Option<u8>) -> Taps {
    let mut audio = Box::new(FpgaAudio::new(Config::SILENT));
    audio.set_rx_mode(0, fm_mode);
    let mut chain = Box::new(Chain::<512, 475>::new(RATE, DIAL));
    chain.set_ic9700_demodulation(true);
    chain.tune(DIAL, Mode::Fm);
    let mut t = Taps { fmt_main: vec![], fmt_sub: vec![], held: true, rec_main: vec![] };
    for block in iq.chunks(480) {
        for &x in block { chain.receive(x, &mut Feed(&mut audio, 0)); }
        chain.finish(&mut Feed(&mut audio, 0));
        let mut fmt = vec![0u32; block.len() * 4];
        audio.rx_block(5, 0, 2, &mut fmt);
        for pair in fmt.chunks_exact(4) {
            t.held &= pair[0] == pair[2] && pair[1] == pair[3];
            t.fmt_main.push(pair[1] as i32 >> 16);
            t.fmt_sub.push(pair[0] as i32 >> 16);
        }
        let mut rec = vec![0u32; block.len() * 4];
        audio.rx_block(1, 0, 2, &mut rec);
        t.rec_main.extend(rec.chunks_exact(4).map(|p| p[1] as i32 >> 16));
    }
    assert_eq!(audio.tx_words, [0; 6]);
    t
}

/// Hann-windowed single-bin amplitude over the second half (settled).
fn amplitude(x: &[i32], hz: f64) -> f64 {
    let x = &x[x.len() / 2..];
    let (mut re, mut im, mut w_sum) = (0., 0., 0.);
    for (n, &v) in x.iter().enumerate() {
        let w = 0.5 - 0.5 * (std::f64::consts::TAU * n as f64 / x.len() as f64).cos();
        let p = std::f64::consts::TAU * hz * n as f64 / RATE as f64;
        re += w * v as f64 * p.cos();
        im += w * v as f64 * p.sin();
        w_sum += w;
    }
    2. * (re * re + im * im).sqrt() / w_sum
}

/// DX_FMT's gain over the 6 kHz-full-scale discriminator in FM
/// (notes/ic9700-dxfmt.md, "hv model"): full scale is 545 Hz deviation.
const FMT_GAIN: f64 = 11.0;

/// Power per 10 Hz bin of `x` (48 kHz), summed over 0.1 s Hann-windowed
/// segments of its settled second half: a plain DFT, no FFT dependency.
fn spectrum(x: &[i32]) -> Vec<f64> {
    const N: usize = 4800;
    let x = &x[x.len() / 2..];
    let mut p = vec![0f64; N / 2];
    for seg in x.chunks_exact(N).take(6) {
        let w: Vec<f64> = seg.iter().enumerate()
            .map(|(n, &v)| v as f64 * (0.5 - 0.5 * (std::f64::consts::TAU * n as f64 / N as f64).cos()))
            .collect();
        for (k, bin) in p.iter_mut().enumerate() {
            let (s, c) = (std::f64::consts::TAU * k as f64 / N as f64).sin_cos();
            let (mut re, mut im, mut wr, mut wi) = (0., 0., 1f64, 0f64);
            for &v in &w {
                re += v * wr; im -= v * wi;
                (wr, wi) = (wr * c - wi * s, wr * s + wi * c);
            }
            *bin += re * re + im * im;
        }
    }
    p
}

/// Fraction of power in [lo, hi) Hz.
fn share(p: &[f64], lo: f64, hi: f64) -> f64 {
    let total: f64 = p.iter().sum();
    p.iter().enumerate().filter(|(k, _)| (lo..hi).contains(&(*k as f64 * 10.))).map(|(_, v)| v).sum::<f64>() / total
}

#[test]
fn dx_fmt_passes_ctcss_and_drops_speech_in_fm() {
    // 67.0 Hz at 100 Hz deviation (small enough not to clip at DX_FMT's
    // gain) under a 1 kHz tone at 1.5 kHz deviation.
    let tau = std::f64::consts::TAU;
    let iq = fm(2.0, |n| {
        let t = n as f64 / RATE as f64;
        100. * (tau * 67. * t).sin() + 1500. * (tau * 1000. * t).sin()
    });
    let t = run(&iq, Some(5));
    assert!(t.held, "each 48 kHz sample repeats in the second frame");
    assert!(t.fmt_sub.iter().all(|&s| s == 0), "word 0 (SUB) is zero while SUB is idle");
    let unit = LSB_PER_HZ * FMT_GAIN;
    let ctcss = amplitude(&t.fmt_main, 67.) / (100. * unit);
    let speech = amplitude(&t.fmt_main, 1000.) / (1500. * unit);
    assert!((0.97..1.16).contains(&ctcss), "67 Hz passes within the 1 dB ripple: {ctcss:.3}");
    assert!(speech < 0.1, "1 kHz attenuated at least 20 dB: {:.1} dB", 20. * speech.log10());
    // The AF side is the opposite: CTCSS gone, speech kept at 6 kHz FS.
    assert!(amplitude(&t.rec_main, 67.) < 100. * LSB_PER_HZ * 0.01, "AF/DX_REC removes CTCSS");
    let af_voice = amplitude(&t.rec_main, 1000.) / (1500. * LSB_PER_HZ);
    assert!((af_voice - 1.).abs() < 0.05, "AF keeps speech: {af_voice:.3}");
    eprintln!("DX_FMT: 67 Hz x{ctcss:.3}, 1 kHz {:.1} dB", 20. * speech.log10());

    // 88.5 Hz at a usual 650 Hz deviation drives DX_FMT past full scale
    // (545 Hz), as the radio's own clipping suggests; the consumer is a
    // tone detector on bits 15:8, so what must survive is the frequency.
    let iq = fm(2.0, |n| 650. * (tau * 88.5 * n as f64 / RATE as f64).sin());
    let t = run(&iq, Some(5));
    let tail = &t.fmt_main[t.fmt_main.len() / 2..];
    let crossings = tail.windows(2).filter(|w| (w[0] < 0) != (w[1] < 0)).count();
    let hz = crossings as f64 * RATE as f64 / tail.len() as f64 / 2.;
    assert!((hz - 88.5).abs() < 1., "88.5 Hz tone at {hz:.2} Hz");
    let peak = tail.iter().map(|v| v.abs()).max().unwrap();
    assert!(peak >= 32767, "650 Hz deviation reaches the rails: {peak}");

    // Unknown demodulator: neither path filters (RTTY/SSB keep their audio).
    let raw = run(&fm(1.0, |n| 1500. * (tau * 1000. * n as f64 / RATE as f64).sin()), None);
    let flat = amplitude(&raw.fmt_main, 1000.) / (1500. * LSB_PER_HZ);
    assert!((flat - 1.).abs() < 0.03, "no FM filter without a mode: {flat:.3}");
}

#[test]
fn dmr_4fsk_is_not_recoverable_from_dx_fmt() {
    // DMR's +3 +1 -1 -3 at +-1944/+-648 Hz, 4800 baud, raised-cosine
    // shaped: a busy DMR channel, as in the 6 Dec silicon capture.
    let mut seed = 0x1234_5678u32;
    let symbols: Vec<i32> = (0..4800 * 3).map(|_| {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        [3, 1, -1, -3][(seed >> 30) as usize]
    }).collect();
    fn rc(t: f64) -> f64 {
        let (pi, a) = (std::f64::consts::PI, 0.2);
        let sinc = |x: f64| if x.abs() < 1e-9 { 1. } else { (pi * x).sin() / (pi * x) };
        if ((2. * a * t).abs() - 1.).abs() < 1e-9 { pi / 4. * sinc(1. / (2. * a)) }
        else { sinc(t) * (pi * a * t).cos() / (1. - (2. * a * t).powi(2)) }
    }
    let mut deviation = vec![0f64; symbols.len() * 10];
    for (k, &s) in symbols.iter().enumerate() {
        let centre = k as i64 * 10 + 5;
        for n in (centre - 120).max(0)..(centre + 120).min(deviation.len() as i64) {
            deviation[n as usize] += s as f64 * 648. * rc((n - centre) as f64 / 10.);
        }
    }
    let t = run(&fm(3.0, |n| deviation[n]), Some(5));
    let fmt = spectrum(&t.fmt_main);
    let above_1k = share(&fmt, 1000., 24_000.);
    let (b0, b1, b2) = (share(&fmt, 0., 100.), share(&fmt, 100., 300.), share(&fmt, 300., 1000.));
    // DX_REC (AF) is no longer a flat decode-grade copy: `RecAf`, fitted to
    // a real IC-9700's silicon DX_REC response (notes/ic9700-dxfmt.md,
    // "silicon DX_REC response"), also drops most of 4FSK's content above
    // 1 kHz, just by a different mechanism (a ~2.2 kHz low-pass, not
    // DX_FMT's own separate tone-squelch filter). Both now lose the data.
    let af_spec = spectrum(&t.rec_main);
    let af_above_1k = share(&af_spec, 1000., 24_000.);
    let (afb0, afb1, afb2) = (share(&af_spec, 0., 100.), share(&af_spec, 100., 300.), share(&af_spec, 300., 1000.));
    eprintln!("AF DMR split: {:.1}% 0-100, {:.1}% 100-300, {:.1}% 300-1k, {:.1}% >1k", afb0*100., afb1*100., afb2*100., af_above_1k*100.);
    let tail = &t.fmt_main[t.fmt_main.len() / 2..];
    let rms = (tail.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
    let dbfs = 20. * (rms / 32768.).log10();
    let clipped = tail.iter().filter(|v| v.abs() >= 32767).count() as f64 / tail.len() as f64;
    let mean = tail.iter().map(|&v| v as f64).sum::<f64>() / tail.len() as f64;
    eprintln!("DX_FMT DMR: {:.1}% 0-100, {:.1}% 100-300, {:.2}% 300-1k, {:.3}% >1k; AF {:.1}% >1k; \
               {dbfs:.2} dBFS, {:.1}% clipped, mean {mean:.0}",
              b0 * 100., b1 * 100., b2 * 100., above_1k * 100., af_above_1k * 100., clipped * 100.);
    // Silicon (busy DMR channel, 6 Dec 2026): 75% of DX_REC's own power
    // sits in 300-1000 Hz; hv's synthetic DMR lands close to that on AF
    // too, independent confirmation of the fit (it was not chosen against
    // this number).
    assert!(afb2 > 0.6, "AF mostly in 300-1000 Hz (silicon ~75%): {afb2:.3}");
    assert!(af_above_1k < 0.3, "AF also loses most content above 1 kHz now: {af_above_1k:.3}");
    assert!(above_1k < 0.01, "DX_FMT above 1 kHz: {:.3}%", above_1k * 100.);
    // Silicon (busy 438.800 DMR): 35% / 62% / 3%, -2.9 dBFS, 30.8% clipped.
    assert!(b0 + b1 > 0.9 && b2 < 0.08, "split {b0:.3} {b1:.3} {b2:.3}");
    assert!((dbfs + 2.9).abs() < 1.5, "RMS {dbfs:.2} dBFS");
    // hv clips less than silicon at the same RMS (16% here, 31% there):
    // the synthetic stream's level distribution is narrower than the air's.
    assert!((0.1..0.4).contains(&clipped), "clipped {clipped:.3}");
    assert!(mean.abs() < 0.05 * 32768., "mean {mean:.0}");
}

#[test]
fn dx_fmt_level_for_an_unmodulated_noise_channel() {
    // Receiver noise alone at the discriminator: the other case the gain
    // was chosen against (notes/ic9700-dxfmt.md, "hv model").
    let mut seed = 0x9700_0001u32;
    let mut g = || {
        let mut s = 0f64;
        for _ in 0..12 {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            s += (seed >> 8) as f64 / (1u32 << 24) as f64;
        }
        s - 6.
    };
    let iq: Vec<[i32; 2]> = (0..RATE as usize * 2).map(|_| [(g() * 3000.) as i32, (g() * 3000.) as i32]).collect();
    let t = run(&iq, Some(5));
    let tail = &t.fmt_main[t.fmt_main.len() / 2..];
    let rms = (tail.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
    let clipped = tail.iter().filter(|v| v.abs() >= 32767).count() as f64 / tail.len() as f64;
    let fmt = spectrum(&t.fmt_main);
    let dbfs = 20. * (rms / 32768.).log10();
    eprintln!("DX_FMT noise: {dbfs:.2} dBFS, {:.1}% clipped, {:.3}% >1k",
              clipped * 100., share(&fmt, 1000., 24_000.) * 100.);
    assert!(share(&fmt, 1000., 24_000.) < 0.01);
    assert!((dbfs + 2.9).abs() < 2.5 && (0.1..0.45).contains(&clipped), "noise {dbfs:.2} dBFS, {clipped:.3}");
}

#[test]
fn committed_fm_processing_selects_the_af_speech_filter() {
    use hv_core::mmio::{Ctx, testkit::Ram};
    use ic9700::board::{Board, CS1_BASE};
    let mut board = Box::new(Board::new(&[], 0, &[]));
    let mut mem = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    for (case, mode) in [(12u32, Some(5)), (11, Some(5)), (0, Some(1))] {
        for rx in 0..2u32 {
            board.write(&ctx, CS1_BASE + 0x400 + rx * 0x100, 4, 1 << 22, &mut mem).unwrap();
            board.write(&ctx, CS1_BASE + 0x444 + rx * 0x100, 4, case << 8, &mut mem).unwrap();
        }
        board.write(&ctx, CS1_BASE + 0x73c, 4, case + 1, &mut mem).unwrap();
        board.read(&ctx, CS1_BASE, 4, &mut mem).unwrap();
        assert_eq!(board.parts.audio.rx_mode(0), mode, "processing case {case}");
        assert_eq!(board.parts.audio.rx_mode(1), mode);
    }
}
