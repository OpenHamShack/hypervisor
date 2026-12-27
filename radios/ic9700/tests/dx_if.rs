//! Original synthetic RF -> Chain -> fragmented RF link -> SSIF3 words.
//! These qualify the provisional host format, not silicon centre/repetition.
use ic9700::{audio::Config, board::Board};
use hv_core::mmio::{Ctx, testkit::Ram};
use parts::{iq::{Adapter, Calibration, Chain, IfFilter, Mode}, rflink::{RfSink, if_payload}};
use rza1::ssif::SsifPeer;
use std::f64::consts::PI;
struct Wire { rx: u8, bytes: Vec<u8> }
impl RfSink for Wire {
    fn audio(&mut self, _: u32, _: &[i16]) {}
    fn if_audio(&mut self, pcm: &[i16]) {
        let mut body = vec![0; 8 + pcm.len() * 2];
        if_payload(pcm, &mut body).unwrap();
        self.bytes.extend([b'R', b'F', b'F', self.rx]);
        self.bytes.extend((body.len() as u32).to_le_bytes());
        self.bytes.extend(body);
    }
    fn off(&mut self) {}
}
impl Adapter for Wire { fn calibration(&self) -> Calibration { Calibration::RELATIVE } }
fn capture(mode: Mode, rx: u8, fm: bool) -> (Vec<f64>, Vec<f64>) {
    let rate = 96000;
    let mut chain = Chain::<512>::new(rate, 145_500_000);
    chain.tune(145_507_000, mode);
    chain.set_if_filter(Some(IfFilter::modelled(mode, if fm { 15000 } else { 2400 })));
    let mut board = Box::new(Board::new(&[], 0, &[]));
    board.soc.ungate_all();
    board.parts.audio.set_config(Config::default());
    board.rf_connect();
    let mut mem = Ram::new(0, 0);
    let (mut main, mut sub) = (Vec::new(), Vec::new());
    let mut phase = 0.;
    for block in 0..80 {
        let mut wire = Wire { rx, bytes: Vec::new() };
        for k in 0..960 {
            let n = block * 960 + k;
            let hz = 7000. + if fm { 1500. * (2. * PI * 750. * n as f64 / rate as f64).sin() }
                else if mode == Mode::Lsb { -1000. } else { 1000. };
            phase += 2. * PI * hz / rate as f64;
            chain.receive([(12000. * phase.cos()) as i32, (12000. * phase.sin()) as i32], &mut wire);
        }
        chain.finish(&mut wire);
        for bytes in wire.bytes.chunks(19) { board.rf_feed(&Ctx { now_ns: block * 10_000_000 }, bytes, &mut mem); }
        let mut words = [0; 1920];
        board.parts.audio.rx_block(3, 0, 2, &mut words);
        for pair in words.chunks_exact(4) {
            assert_eq!(pair[..2], pair[2..], "48 kHz sample repeated in 96 kHz frames");
            assert_eq!((pair[0] | pair[1]) & 0xffff, 0, "PCM16 left-justified in 24/32-bit slots");
            // MAIN in the odd word, SUB in the even (audio.rs; a real IC-9700).
            sub.push(((pair[0] as i32) >> 16) as f64);
            main.push(((pair[1] as i32) >> 16) as f64);
        }
    }
    assert_eq!(board.rf.bad, 0);
    (main[12000..].to_vec(), sub[12000..].to_vec())
}
fn amplitude(pcm: &[f64], hz: f64) -> f64 {
    let (mut re, mut im) = (0., 0.);
    for (n, v) in pcm.iter().enumerate() {
        let a = 2. * PI * hz * n as f64 / 48000.;
        re += v * a.cos(); im += v * a.sin();
    }
    2. * re.hypot(im) / pcm.len() as f64
}
#[test]
fn provisional_if_preserves_both_sidebands_and_receiver_slots() {
    for (mode, wanted_hz, image_hz) in [(Mode::Usb, 13000., 11000.), (Mode::Lsb, 11000., 13000.)] {
        for rx in 0..2 {
            let (main, sub) = capture(mode, rx, false);
            let (wanted, quiet) = if rx == 0 { (main, sub) } else { (sub, main) };
            assert!(amplitude(&wanted, wanted_hz) > 10000.);
            assert!(amplitude(&wanted, image_hz) < 50.);
            assert!(quiet.iter().all(|&v| v == 0.));
        }
    }
}

#[test]
fn provisional_hold_and_slot_order_survive_odd_word_dma_boundaries() {
    use ic9700::audio::FpgaAudio;
    let mut audio = Box::new(FpgaAudio::new(Config::SILENT));
    // Distinct receiver ramps identify every word and duplicate independently
    // of the generator's oscillator. Fill enough to start the exact reader.
    // RfIn starts at its target latency (4096 samples with this ring), so
    // preload that amount: the first observed sample is then pcm[0].
    let pcm: Vec<i16> = (0..4096).map(|n| n - 6000).collect();
    audio.rf_if_for(0, &pcm);
    audio.rf_if_for(1, &pcm.iter().map(|v| -*v).collect::<Vec<_>>());
    let mut words = Vec::new();
    for len in [1, 6, 13, 27, 101, 252] {
        let mut block = vec![0; len];
        audio.rx_block(3, (words.len() % 2) as u32, 2, &mut block);
        words.extend(block);
    }
    for (n, pair) in words.chunks_exact(2).enumerate() {
        let main = (pair[1] as i32 >> 16) as i16;
        let sub = (pair[0] as i32 >> 16) as i16;
        assert_eq!(main, pcm[n / 2], "consecutive odd-slot words, frame {n}");
        assert_eq!(sub, -main, "independent SUB in even slot");
        assert_eq!((pair[0] | pair[1]) & 0xffff, 0);
    }
}
#[test]
fn provisional_main_fm_preserves_centre_and_deviation_with_sub_silent() {
    let (main, sub) = capture(Mode::Fm, 0, true);
    assert!(sub.iter().all(|&v| v == 0.));
    // Independent test-only Hilbert FIR and phase discriminator. Neither
    // the model's NCO/filter nor its AF output supplies this measurement.
    let mut analytic = Vec::new();
    for n in 64..main.len()-64 {
        let mut q = 0.;
        for k in -64i32..=64 {
            if k % 2 == 0 { continue; }
            let window = 0.42 + 0.5 * (PI * k as f64 / 64.).cos()
                + 0.08 * (2. * PI * k as f64 / 64.).cos();
            q += main[(n as i32 - k) as usize] * 2. / (PI * k as f64) * window;
        }
        analytic.push((main[n], q));
    }
    let frequency: Vec<_> = analytic.windows(2).map(|z| {
        let cross = z[1].1*z[0].0 - z[1].0*z[0].1;
        let dot = z[1].0*z[0].0 + z[1].1*z[0].1;
        cross.atan2(dot) * 48000. / (2. * PI)
    }).collect();
    let mean = frequency.iter().sum::<f64>() / frequency.len() as f64;
    let deviation = amplitude(&frequency, 750.);
    assert!((mean - 12000.).abs() < 10., "IF centre {mean}");
    assert!((deviation - 1500.).abs() < 80., "FM deviation {deviation}");
}

/// Exercise CHCTRL.SETEN through the SoC rather than calling the audio
/// peer's phase hook directly. Recover group boundaries from content.
#[test]
fn ch8_starts_align_after_every_forced_fifo_rotation() {
    use hv_core::mmio::GuestMem;
    use rza1::map;
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.soc.ungate_all();
    let mut ram = Ram::new(map::RAM_BASE, 0x4000);
    let ss = map::SSIF0_BASE + 3 * map::SSIF_STRIDE;
    let ch = map::DMAC_BASE + 0x400;
    let mut now = 0;
    macro_rules! wr { ($a:expr, $v:expr) => { b.write(&Ctx { now_ns: now }, $a, 4, $v, &mut ram); }; }
    wr!(map::DMARS_BASE + 16, 0x00ed_00ee);
    wr!(ss + 0x10, 0xcc);
    wr!(ss, 0x3c2b0033);
    for phase in 0..4 {
        now += 10_000_000; // REN kept running, FIFO overflows between starts.
        b.soc.dev.ssif.set_rx_fifo_phase(3, 743, Some(phase));
        b.parts.audio.rf_off();
        let pcm: Vec<i16> = (0..4096).map(|n| 1000 + n).collect();
        b.parts.audio.rf_if_for(0, &pcm);
        wr!(ch + 0x28, 8);
        for (i, v) in [ss + 0x1c, map::RAM_BASE, 0x240,
                        ss + 0x1c, map::RAM_BASE + 0x240, 0x240].into_iter().enumerate() {
            wr!(ch + i as u32 * 4, v);
        }
        wr!(ch + 0x2c, 0x61122260);
        wr!(ch + 0x28, 1);
        now += 750_000;
        let st = b.read(&Ctx { now_ns: now }, ch + 0x24, 4, &mut ram).unwrap().0;
        assert_ne!(st & 0x40, 0, "ch8 completed a half");
        let mut data = [0; 576];
        ram.read(map::RAM_BASE, &mut data).unwrap();
        let words: Vec<_> = data.chunks_exact(4).map(|w| u32::from_le_bytes(w.try_into().unwrap())).collect();
        // Group alignment uses both louder parity and the repeated pair.
        let aligned = (0..4).find(|&k| words[k] == 0 && words[k+1] != 0
            && words[k..k+2] == words[k+2..k+4]).unwrap_or_else(|| panic!("phase={phase} stat={:x} rx_words={} first={:?}", b.soc.dmac.chstat(8), b.parts.audio.rx_words[3], &words[..8]));
        assert_eq!((phase as usize + aligned) % 4, 0);
        for group in words[aligned..].chunks_exact(4) {
            assert_eq!((group[0], group[2]), (0, 0), "SUB silent");
            assert_eq!(group[1], group[3], "MAIN odd and held");
            assert_ne!(group[1], 0);
        }
        wr!(ch + 0x28, 2);
        assert_eq!(b.parts.audio.tx_words[0], 0, "no DR_MOD");
    }
}

#[test]
fn simultaneous_receivers_use_their_own_dial_and_if_filter() {
    use ic9700::audio::FpgaAudio;
    // Same wideband RF contains carriers at +1 and +7 kHz. Independent
    // dials isolate one each; changing MAIN must not retune SUB's Chain.
    let mut chains = [Chain::<512>::new(96000, 145_500_000), Chain::new(96000, 145_500_000)];
    let mut audio = Box::new(FpgaAudio::new(Config::SILENT));
    let mut outputs = [Vec::new(), Vec::new()];
    for rx in 0..2 {
        chains[rx].tune(145_500_000 + 6000 * rx as i64, Mode::Usb);
        chains[rx].set_if_filter(Some(IfFilter::modelled(Mode::Usb, 2400)));
        let mut wire = Wire { rx: rx as u8, bytes: Vec::new() };
        for n in 0..19200 {
            let (a, c) = (2. * PI * 1000. * n as f64 / 96000., 2. * PI * 7000. * n as f64 / 96000.);
            chains[rx].receive([(8000. * a.cos() + 3000. * c.cos()) as i32,
                               (8000. * a.sin() + 3000. * c.sin()) as i32], &mut wire);
        }
        chains[rx].finish(&mut wire);
        // Decode original synthetic RF frames into the receiver's IF queue.
        let mut at = 0;
        while at < wire.bytes.len() {
            let n = u32::from_le_bytes(wire.bytes[at+4..at+8].try_into().unwrap()) as usize;
            let pcm: Vec<_> = wire.bytes[at+16..at+8+n].chunks_exact(2)
                .map(|v| i16::from_le_bytes(v.try_into().unwrap())).collect();
            outputs[rx].extend(pcm);
            at += 8 + n;
        }
        audio.rf_if_for(rx, &outputs[rx]);
    }
    let mut words = vec![0; 2048 * 4];
    audio.rx_block(3, 0, 2, &mut words);
    let main: Vec<_> = words.chunks_exact(4).map(|g| (g[1] as i32 >> 16) as f64).collect();
    let sub: Vec<_> = words.chunks_exact(4).map(|g| (g[0] as i32 >> 16) as f64).collect();
    assert!(amplitude(&main[256..], 13000.) > 7000.);
    assert!(amplitude(&sub[256..], 13000.) > 2500.);
    assert!(amplitude(&sub[256..], 13000.) < 3500.);
    assert!(amplitude(&main[256..], 19000.) < 100.);
    // Replace only MAIN; SUB's queued IF and reader remain untouched.
    audio.rf_off_for(0);
    audio.rx_block(3, 0, 2, &mut words[..512]);
    assert!(words[..512].chunks_exact(4).all(|g| g[1] == 0 && g[3] == 0));
    assert!(words[..512].chunks_exact(4).any(|g| g[0] != 0));
}
