use hv_core::{
    mmio::{Ctx, GuestMem},
    pcm::Ring,
};
use ic7610::{
    audio::Audio,
    board::{Board, CS2_BASE},
    receive::{BINS, Link},
    settings::{LIVE_AF, LIVE_VFO},
};
use rza1::ssif::SsifPeer;

struct Memory {
    ram: Vec<u8>,
    cs2: Vec<u8>,
}
impl Memory {
    fn new() -> Self {
        let mut m = Self {
            ram: vec![0; 10 << 20],
            cs2: vec![0; 65536],
        };
        m.write(LIVE_AF, &[255, 255]).unwrap();
        m
    }
    fn at(&mut self, addr: u32, n: usize) -> Result<&mut [u8], ()> {
        if let Some(p) = addr.checked_sub(0x20000000)
            && let Some(b) = self.ram.get_mut(p as usize..p as usize + n) {
                return Ok(b);
            }
        if let Some(p) = addr.checked_sub(CS2_BASE)
            && let Some(b) = self.cs2.get_mut(p as usize..p as usize + n) {
            return Ok(b);
        }
        Err(())
    }
    fn tune(&mut self, rx: usize, hz: u32, mode: u8) {
        self.write(LIVE_VFO + 16 * rx as u32 + 4, &hz.to_le_bytes())
            .unwrap();
        self.write(LIVE_VFO + 16 * rx as u32 + 8, &[mode]).unwrap();
    }

}
impl GuestMem for Memory {
    fn read(&mut self, a: u32, out: &mut [u8]) -> Result<(), ()> {
        out.copy_from_slice(self.at(a, out.len())?);
        Ok(())
    }
    fn write(&mut self, a: u32, data: &[u8]) -> Result<(), ()> {
        self.at(a, data.len())?.copy_from_slice(data);
        Ok(())
    }
}
fn frame(kind: u8, payload: &[u8]) -> Vec<u8> {
    let mut b = vec![b'R', b'F', kind, 0];
    b.extend((payload.len() as u32).to_le_bytes());
    b.extend(payload);
    b
}
fn tone(hz: f64, amplitude: f64, count: usize) -> Vec<u8> {
    let mut p = 12000u32.to_le_bytes().to_vec();
    p.extend(14_074_000f64.to_le_bytes());
    for n in 0..count {
        let phase = 2.0 * std::f64::consts::PI * hz * n as f64 / 12000.0;
        p.extend(((phase.cos() * amplitude) as i16).to_le_bytes());
        p.extend(((phase.sin() * amplitude) as i16).to_le_bytes());
    }
    frame(b'I', &p)
}
fn frequency(pcm: &[i16]) -> f64 {
    let x = &pcm[pcm.len() / 3..];
    x.windows(2).filter(|w| w[0] <= 0 && w[1] > 0).count() as f64 * 48000.0 / x.len() as f64
}
fn sink() -> &'static Ring<65536> {
    Box::leak(Box::new(Ring::new()))
}

#[test]
fn live_carrier_has_the_right_cs2_bin_and_tone_and_meter_rises() {
    let mut mem = Memory::new();
    mem.tune(0, 14_074_000, 0x10);
    mem.tune(1, 7_074_000, 0);
    let mut link = Link::new();
    let mut audio = Audio::new();
    let pcm = sink();
    audio.set_speaker(pcm);
    link.connect();
    mem.ram[0x6d5ccc..0x6d5d54].fill(0xa5);
    for fragment in tone(1500.0, 200.0, 4800).chunks(7) {
        link.feed(400_000_000, fragment, &mut mem, &mut audio);
    }
    let weak = link.levels()[0];
    assert!(mem.ram[0x6d5ccc..0x6d5d54].iter().all(|&v| v == 0xa5),
        "RF ingress must leave native measurement/ready records to the SCIF parser");
    // Neither Main's paint/meter handshake nor unrelated data is ours.
    assert_eq!((mem.cs2[0x9cc], mem.cs2[0xa20]), (0, 0));
    let row = &mem.cs2[0xba..0x36b];
    let old_row = row.to_vec();
    let peak = row.iter().enumerate().max_by_key(|&(_, v)| v).unwrap().0;
    assert!((peak as i32 - 431).abs() <= 3, "carrier in bin {peak}");
    assert_eq!(&mem.cs2[0x36b..0x36e], &[1, 0, 0], "HOLD must stay clear");
    assert_eq!((mem.cs2[0xb8], mem.cs2[0xb9]), (1, 1));
    assert_eq!(mem.cs2[0x1882], 0);
    for p in [0x1868, 0x1869, 0x187d] {
        assert_eq!(mem.cs2[p], 1);
    }
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert!((frequency(&out) - 1500.0).abs() < 20.0);
    assert_eq!(out.len(), 19200);
    link.feed(
        800_000_000,
        &tone(1500.0, 8000.0, 4800),
        &mut mem,
        &mut audio,
    );
    assert!(
        link.levels()[0] > weak + 100,
        "weak {weak}, strong {}",
        link.levels()[0]
    );
    assert_eq!(link.levels()[1], 0, "uncovered SUB is silent");
    // A busy receiver leaves its published bytes untouched until SUB acks.
    assert_eq!(&mem.cs2[0xba..0x36b], old_row.as_slice());
}

#[test]
fn main_and_sub_retune_independently_and_mailbox_alternates_after_ack() {
    let mut mem = Memory::new();
    mem.tune(0, 14_074_000, 0x10);
    mem.tune(1, 14_074_000, 0);
    let mut link = Link::new();
    let mut audio = Audio::new();
    let pcm = sink();
    audio.set_speaker(pcm);
    link.connect();
    link.feed(0, &tone(1500.0, 8000.0, 4800), &mut mem, &mut audio);
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert!((frequency(&out) - 1500.0).abs() < 20.0);
    mem.cs2[0xb8] = 0;
    link.tick(1, &mut mem, &mut audio, true);
    assert_eq!(mem.cs2[0xb9], 2);
    // Main moves 1 kHz, and its audio changes by 1 kHz without a source retune.
    mem.tune(0, 14_075_000, 0x10);
    link.feed(
        400_000_000,
        &tone(1500.0, 8000.0, 4800),
        &mut mem,
        &mut audio,
    );
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert!((frequency(&out) - 500.0).abs() < 20.0);
    // SUB selects LSB and an independent frequency. Its own audio is 1500 Hz.
    mem.write(0x202014b7, &[0x40]).unwrap();
    link.feed(
        800_000_000,
        &tone(-1500.0, 8000.0, 4800),
        &mut mem,
        &mut audio,
    );
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert!((frequency(&out) - 1500.0).abs() < 20.0);
    link.tick(2_400_000_001, &mut mem, &mut audio, true);
    assert_eq!((link.levels()[0], link.levels()[1]), (0, 0));
    assert_eq!(audio.rx_word(0, 0), 0);
    assert_eq!(audio.rx_word(0, 1), 0);
}

#[test]
fn each_ssif_link_holds_two_slots_and_advances_independently() {
    let mut a = Audio::new();
    a.feed(0, 48000, &[1234, -2345]);
    a.feed(1, 48000, &[5678, -6789]);
    for ch in [0, 1, 3, 4, 5] {
        for _ in 0..2 {
            // each 48 kHz sample occupies two 96 kHz frames
            assert_eq!(a.rx_word(ch, 0), 1234u32 << 16);
            assert_eq!(a.rx_word(ch, 1), 5678u32 << 16);
        }
        assert_eq!(a.rx_word(ch, 0), (-2345i32 as u32) << 16);
        assert_eq!(a.rx_word(ch, 1), (-6789i32 as u32) << 16);
    }
    a.off_rx(1);
    assert_eq!(a.rx_word(1, 1), 0, "off clears the held SUB slot too");
    assert_eq!(
        a.rx_word(0, 0),
        (-2345i32 as u32) << 16,
        "MAIN survives SUB off"
    );
    assert_eq!(a.rx_word(2, 0), 0);
    a.tx_word(0, 0, 0xffff_ffff);
    assert_eq!(a.tx_words, 1);
}

#[test]
fn production_dmac_fills_both_ssif_halves_with_the_same_pcm() {
    let mut b = Board::new(&[], 0, &[]);
    let mut mem = Memory::new();
    b.parts.audio.feed(0, 48000, &[1000; 144]);
    b.parts.audio.feed(1, 48000, &[-2000; 144]);
    let write = |b: &mut Board, m: &mut Memory, a, v| {
        b.write(&Ctx { now_ns: 0 }, a, 4, v, m).unwrap();
    };
    let ch = 0xe82000c0;
    write(&mut b, &mut mem, 0xfcfe1004, 0xe2 << 16);
    write(&mut b, &mut mem, ch + 0x2c, 0x61122263);
    for (k, v) in [0xe820b01c, 0x202c9180, 0x240, 0xe820b01c, 0x202c93c0, 0x240]
        .into_iter()
        .enumerate()
    {
        write(&mut b, &mut mem, ch + 4 * k as u32, v);
    }
    write(&mut b, &mut mem, 0xe820b000, 0x0c2b0031);
    write(&mut b, &mut mem, ch + 0x28, 1);
    for (t, base) in [(750_000, 0x2c9180), (1_500_000, 0x2c93c0)] {
        let ctx = Ctx { now_ns: t };
        let status = b.read(&ctx, ch + 0x24, 4, &mut mem).unwrap().0;
        assert_ne!(status & 0x40, 0);
        for pair in mem.ram[base..base + 0x240].chunks_exact(8) {
            assert_eq!(
                u32::from_le_bytes(pair[..4].try_into().unwrap()),
                1000u32 << 16
            );
            assert_eq!(
                u32::from_le_bytes(pair[4..].try_into().unwrap()),
                (-2000i32 as u32) << 16
            );
        }
        b.write(&ctx, ch + 0x28, 4, 0x20, &mut mem);
    }
}

#[test]
fn fragmented_legacy_frames_and_bad_raw_rate_are_bounded() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    let mut l = Link::new();
    let mut a = Audio::new();
    let pcm = sink();
    a.set_speaker(pcm);
    l.connect();
    let mut p = 12000u32.to_le_bytes().to_vec();
    p.extend([1i16, -2, 3].into_iter().flat_map(i16::to_le_bytes));
    for b in frame(b'A', &p) {
        l.feed(0, &[b], &mut m, &mut a);
    }
    assert_eq!(pcm.len(), 12);
    let mut invalid = vec![0; 16];
    invalid[4..12].copy_from_slice(&14_074_000f64.to_le_bytes());
    l.feed(0, &frame(b'I', &invalid), &mut m, &mut a);
    assert!(l.bad > 0);
    assert_eq!(pcm.len(), 12);
    l.feed(1, &frame(b'O', &[]), &mut m, &mut a);
    assert_eq!(a.rx_word(0, 0), 0);
    assert_eq!(BINS, 689);
}

#[test]
fn native_axis_and_metadata_keep_hold_geometry_and_generations_distinct() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    m.tune(1, 7_074_000, 0);
    m.write(0x202c8504, &25_000u32.to_le_bytes()).unwrap();
    m.write(0x202c8510, &14_074_000u32.to_le_bytes()).unwrap(); // carrier-centre flag below disables SSB offset
    m.write(0x202c8521, &[1, 2, 3, 4, 5]).unwrap();
    m.write(0x20200476, &[0x40]).unwrap(); // HOLD, while geometry is in range
    for (addr, v) in [
        (0x20868e9a, 1),
        (0x20868e9b, 1),
        (0x20868e9f, 2),
        (0x20868ea0, 1),
        (0x20868eab, 3),
    ] {
        m.write(addr, &[v]).unwrap();
    }
    m.cs2[0xa28] = 0x7f; // Main's page-change byte is not ours
    m.cs2[0xa20] = 2; // pending paint config must remain immutable
    let mut link = Link::new();
    link.connect();
    link.feed(0, &tone(1500.0, 8000.0, 4800), &mut m, &mut Audio::new());
    let row = &m.cs2[0xba..0x36b];
    let peak = row.iter().enumerate().max_by_key(|&(_, v)| v).unwrap().0;
    assert!(
        (peak as i32 - 365).abs() <= 2,
        "native 50-kHz axis: bin {peak}"
    );
    assert_eq!(&m.cs2[0x36b..0x373], &[1, 0, 1, 1, 2, 3, 4, 5]);
    assert_eq!(&m.cs2[0x37b..0x383], &[1, 1, 2, 1, 1, 0, 3, 0]);
    // A partially covered 50-kHz window still shows its in-band carrier.
    assert_eq!(m.cs2[0x1882], 0);
    assert_eq!((m.cs2[0xa28], m.cs2[0xa20], m.cs2[0x1868]), (0x7f, 2, 0));
}

#[test]
fn clearing_a_vfo_or_rejecting_a_source_cannot_retain_previous_audio() {
    let mut mem = Memory::new();
    mem.tune(0, 14_074_000, 0x10);
    let mut link = Link::new();
    let mut audio = Audio::new();
    let pcm = sink();
    audio.set_speaker(pcm);
    link.connect();
    link.feed(0, &tone(1500.0, 8000.0, 4800), &mut mem, &mut audio);
    assert!(link.levels()[0] > 0);
    pcm.skip(pcm.len());
    mem.tune(0, 0, 0x10);
    link.feed(1, &tone(1500.0, 8000.0, 4800), &mut mem, &mut audio);
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert_eq!(out.len(), 19200);
    assert!(out.iter().all(|&v| v == 0));
    assert_eq!(link.levels()[0], 0);
    mem.tune(0, 14_074_000, 0x10);
    link.feed(2, &tone(1500.0, 8000.0, 4800), &mut mem, &mut audio);
    assert!(link.levels()[0] > 0);
    let mut invalid = 96001u32.to_le_bytes().to_vec();
    invalid.extend(14_074_000f64.to_le_bytes());
    invalid.extend([0; 4]);
    link.feed(3, &frame(b'I', &invalid), &mut mem, &mut audio);
    assert!(link.bad > 0);
    assert_eq!(link.levels()[0], 0);
    assert_eq!(audio.rx_word(0, 0), 0);
    assert_eq!(audio.rx_word(0, 1), 0);
}

#[test]
fn firmware_af_and_mode_gate_the_speaker_but_preserve_dma_and_scope() {
    let mut mem = Memory::new();
    mem.tune(0, 14_074_000, 0x10);
    mem.tune(1, 14_074_000, 0x10);
    let mut link = Link::new();
    let mut audio = Audio::new();
    let pcm = sink();
    audio.set_speaker(pcm);
    assert!(!audio.listening(), "no speaker before firmware AF refresh");
    link.connect();
    let block = tone(1500.0, 8000.0, 4800);
    let mut peaks = Vec::new();
    for gain in [255, 64, 0] {
        mem.write(LIVE_AF, &[gain]).unwrap();
        link.feed(0, &block, &mut mem, &mut audio);
        assert_eq!(audio.listening(), gain != 0);
        let mut out = vec![0; pcm.len()];
        pcm.pop(&mut out);
        assert_eq!(out.len(), 19200, "muting preserves stream cadence");
        peaks.push(
            out[out.len() / 3..]
                .iter()
                .map(|&v| (v as i32).abs())
                .max()
                .unwrap(),
        );
        assert!(link.levels()[0] > 0, "AF must not change the meter");
    }
    assert!(peaks[0] > 1000);
    assert!((peaks[1] * 4 - peaks[0]).abs() < 100);
    assert_eq!(peaks[2], 0);
    assert!(mem.cs2[0xba..0x36b].iter().any(|&v| v > 128));
    assert!(
        (0..600).any(|_| {
            let l = audio.rx_word(0, 0);
            audio.rx_word(0, 1);
            l != 0
        }),
        "recorder tap remains pre-AF"
    );
    // SUB has its own AF and mode, even while MAIN is muted.
    mem.write(0x202014b7, &[0x40]).unwrap();
    link.feed(0, &block, &mut mem, &mut audio);
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert!((frequency(&out) - 1500.0).abs() < 20.0);
    mem.tune(1, 14_074_000, 0x40); // unsupported RTTY
    link.feed(0, &block, &mut mem, &mut audio);
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert!(out.iter().all(|&v| v == 0));
    assert!(!audio.listening());
}

#[test]
fn weak_kiwi_iq_has_gain_before_af_and_reports_each_audio_stage() {
    let mut mem = Memory::new();
    mem.tune(0, 14_074_000, 0x10);
    mem.tune(1, 7_074_000, 0);
    mem.write(LIVE_AF, &[200, 200]).unwrap();
    let mut board = Board::new(&[], 0, &[]);
    let pcm = sink();
    board.set_speaker(pcm);
    board.rf_connect();
    // Comparable to the Pi's relative level around 380, far below the old
    // strong 8000-Q15 test. Fragmentation uses the Pi's actual RF I parser.
    let rf = tone(1500.0, 12.0, 4800);
    for fragment in rf.chunks(37) {
        board.rf_feed(&Ctx { now_ns: 0 }, fragment, &mut mem);
    }
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    let rms = |x: &[i16]| (x.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>() / x.len() as f64).sqrt();
    assert_eq!(out.len(), 19200);
    assert!(rms(&out[6400..]) > 2000.0, "weak source must be audible at AF 200");
    assert!((frequency(&out) - 1500.0).abs() < 20.0);
    let d = board.rf_diagnostic();
    let a = &board.parts.audio;
    assert_eq!(d.input.samples, 4800);
    assert!((10..=12).contains(&d.input.rms));
    assert_eq!(a.demod[0].samples, 4800);
    assert!((1..50).contains(&a.demod[0].rms));
    assert!(a.agc[0].rms > 2000);
    assert!(a.speaker_signal.rms > 2000);
    assert_eq!(a.demod[1].rms, 0, "uncovered SUB stays silent");
    mem.write(LIVE_AF, &[0]).unwrap();
    board.rf_feed(&Ctx { now_ns: 1 }, &rf, &mut mem);
    let mut muted = vec![0; pcm.len()];
    pcm.pop(&mut muted);
    assert!(muted.iter().all(|&v| v == 0));
    assert_eq!(board.parts.audio.speaker_signal.rms, 0);
    assert!(board.parts.audio.agc[0].rms > 2000, "AF must not stop demodulation");
}

fn targeted_tone(rx: usize, centre: f64, hz: f64, count: usize) -> Vec<u8> {
    let mut b = tone(hz, 5000.0, count);
    b[3] = rx as u8 + 1;
    b[12..20].copy_from_slice(&centre.to_le_bytes());
    b
}
fn component(pcm: &[i16], hz: f64) -> f64 {
    let x = &pcm[pcm.len() / 3..];
    let (mut re, mut im) = (0.0, 0.0);
    for (n, &v) in x.iter().enumerate() {
        let a = 2.0 * std::f64::consts::PI * hz * n as f64 / 48000.0;
        re += v as f64 * a.cos();
        im += v as f64 * a.sin();
    }
    (re * re + im * im).sqrt() / x.len() as f64
}

#[test]
fn two_split_band_sources_mix_independently_and_keep_both_scopes() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    m.tune(1, 7_074_000, 0);
    m.write(0x208686c4, &[0x20]).unwrap(); // actual dualwatch state
    let mut l = Link::new();
    l.connect();
    let mut a = Audio::new();
    let pcm = sink();
    a.set_speaker(pcm);
    for n in 0..12 {
        let now = n * 40_000_000;
        for (rx, centre, tone) in [(0, 14_074_000.0, 1500.0), (1, 7_074_000.0, -1000.0)] {
            for fragment in targeted_tone(rx, centre, tone, 480).chunks(13) {
                l.feed(now, fragment, &mut m, &mut a);
            }
            m.cs2[0xb8] = 0;
        }
    }
    assert!(l.levels()[0] > 100 && l.levels()[1] > 100);
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert_eq!(
        out.len(),
        12 * 480 * 4,
        "one mixed sample clock, not concatenated sources"
    );
    assert!(component(&out, 1500.0) > 100.0);
    assert!(component(&out, 1000.0) > 100.0);
    assert_eq!(a.dropped, 0);
    // Drain the latest pending rows before checking fresh targeted rows.
    for _ in 0..2 {
        m.cs2[0xb8] = 0;
        l.tick(500_000_000, &mut m, &mut a, true);
    }
    // Independent source FFTs must retain their own axes and peak bins.
    for (rx, expected) in [(0, 431), (1, 287)] {
        m.cs2[0xb8] = 0;
        l.feed(
            600_000_000,
            &targeted_tone(
                rx,
                [14_074_000.0, 7_074_000.0][rx],
                [1500.0, -1000.0][rx],
                2048,
            ),
            &mut m,
            &mut a,
        );
        let peak = m.cs2[0xba..0x36b]
            .iter()
            .enumerate()
            .max_by_key(|&(_, v)| v)
            .unwrap()
            .0;
        assert_eq!(m.cs2[0xb9], 1 << rx);
        assert!(
            (peak as i32 - expected).abs() <= 3,
            "receiver {rx} peak {peak}"
        );
    }
    // A malformed SUB packet must not tear down or change MAIN's source.
    let main_meter = l.levels()[0];
    let mut bad = targeted_tone(1, 7_074_000.0, -1000.0, 1);
    bad[8..12].copy_from_slice(&0u32.to_le_bytes());
    l.feed(700_000_000, &bad, &mut m, &mut a);
    assert!(l.bad > 0);
    assert_eq!(l.levels()[0], main_meter);
    let mut stop = frame(b'O', &[]);
    stop[3] = 2;
    l.feed(710_000_000, &stop, &mut m, &mut a);
    assert_eq!(l.levels()[1], 0);
    assert_eq!(l.levels()[0], main_meter);
    let before = pcm.len();
    l.feed(
        720_000_000,
        &targeted_tone(0, 14_074_000.0, 1500.0, 480),
        &mut m,
        &mut a,
    );
    assert!(
        pcm.len() >= before + 1920,
        "MAIN keeps playing with SUB disconnected"
    );
    // SUB restarts on another band without resetting MAIN, then only SUB expires.
    m.tune(1, 21_074_000, 0x10);
    l.feed(
        800_000_000,
        &targeted_tone(1, 21_074_000.0, 1000.0, 480),
        &mut m,
        &mut a,
    );
    l.feed(
        2_000_000_000,
        &targeted_tone(0, 14_074_000.0, 1500.0, 480),
        &mut m,
        &mut a,
    );
    l.tick(2_400_000_001, &mut m, &mut a, true);
    assert!(l.levels()[0] > 100);
    assert_eq!(l.levels()[1], 0);
    let report: Vec<u8> = core::iter::from_fn(|| l.out_take()).collect();
    let report = String::from_utf8(report).unwrap();
    assert!(report.contains("rx channel=0 hz=14074000 mode=USB"));
    assert!(report.contains("rx channel=1 hz=21074000 mode=USB"));
}

#[test]
fn firmware_af_levels_dualwatch_and_selection_control_the_mono_mix() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    m.tune(1, 7_074_000, 0);
    let mut l = Link::new();
    let mut a = Audio::new();
    let pcm = sink();
    a.set_speaker(pcm);
    for (dual, selected, af, expected) in [
        (true, 0, [255, 255], 3000),
        (true, 1, [255, 0], 1000),
        (true, 0, [0, 255], 2000),
        (true, 0, [128, 64], 1002),
        (false, 0, [255, 255], 1000),
        (false, 1, [255, 255], 2000),
        (true, 0, [0, 0], 0),
    ] {
        a.off();
        m.write(0x208686c4, &[if dual { 0x20 } else { 0 }]).unwrap();
        m.write(0x202014b7, &[selected << 6]).unwrap();
        m.write(0x202014c7, &af).unwrap();
        l.refresh(&mut m, &mut a);
        a.feed(0, 48000, &[1000; 64]);
        a.feed(1, 48000, &[2000; 64]);
        let mut out = vec![0; pcm.len()];
        pcm.pop(&mut out);
        assert_eq!(out.len(), 64);
        assert!(
            out.iter().all(|&v| v == expected),
            "got {out:?}, expected {expected}"
        );
    }
    a.off();
    a.controls(0, true, [255, 255]);
    a.feed(1, 24000, &[30000; 32]);
    assert_eq!(pcm.len(), 0, "wait for MAIN when SUB arrives first");
    a.feed(0, 48000, &[30000; 64]);
    let mut out = [0; 64];
    assert_eq!(pcm.pop(&mut out), 64);
    assert_eq!(out, [32767; 64], "saturate instead of wrapping");
}

#[test]
fn scope_activity_reports_consumption_per_second_and_bad_selector_is_ignored() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    let mut l = Link::new();
    let mut a = Audio::new();
    l.connect();
    l.feed(0, &tone(1500.0, 5000.0, 4800), &mut m, &mut a);
    l.tick(1_000_000_000, &mut m, &mut a, false);
    let _: Vec<u8> = core::iter::from_fn(|| l.out_take()).collect();
    // No SUB acknowledgment: incoming samples alone must not keep Kiwi busy.
    l.feed(1_500_000_000, &tone(1500.0, 5000.0, 4800), &mut m, &mut a);
    l.tick(2_000_000_000, &mut m, &mut a, false);
    let report: Vec<u8> = core::iter::from_fn(|| l.out_take()).collect();
    assert!(
        String::from_utf8(report)
            .unwrap()
            .contains("status listening=0 scope=0")
    );
    let meter = l.levels()[0];
    let mut bad = targeted_tone(0, 1_000_000.0, 0.0, 480);
    bad[3] = 3;
    l.feed(2_000_000_001, &bad, &mut m, &mut a);
    assert_eq!(l.levels()[0], meter);
    assert!(l.bad > 0);
}

#[test]
fn unsupported_sub_does_not_discard_main_on_fragmented_dual_input() {
    let mut memory = Memory::new();
    memory.tune(0, 14_074_000, 0x10);
    memory.tune(1, 7_074_000, 0x40);
    memory.write(0x208686c4, &[0x20]).unwrap();
    let mut link = Link::new();
    let mut audio = Audio::new();
    let pcm = sink();
    audio.set_speaker(pcm);
    for fragment in tone(1500.0, 5000.0, 4800).chunks(37) {
        link.feed(0, fragment, &mut memory, &mut audio);
    }
    assert!(audio.listening());
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert_eq!(out.len(), 19200, "invalid SUB must not reset MAIN's sample clock");
    assert!((frequency(&out) - 1500.0).abs() < 20.0);
}

#[test]
fn legacy_mono_audio_remains_live_with_dualwatch_and_receiver_switches() {
    let mut memory = Memory::new();
    memory.tune(0, 14_074_000, 0x10);
    memory.tune(1, 7_074_000, 0);
    memory.write(0x208686c4, &[0x20]).unwrap();
    let mut link = Link::new();
    let mut audio = Audio::new();
    let pcm = sink();
    audio.set_speaker(pcm);
    let mut payload = 48_000u32.to_le_bytes().to_vec();
    payload.extend((0..640).flat_map(|_| 1000i16.to_le_bytes()));
    let packet = frame(b'A', &payload);
    for selected in [0, 1, 0] {
        memory.write(0x202014b7, &[selected << 6]).unwrap();
        for fragment in packet.chunks(17) { link.feed(0, fragment, &mut memory, &mut audio); }
        let mut out = vec![0; pcm.len()];
        pcm.pop(&mut out);
        assert_eq!(out.len(), 640, "legacy mono must keep its sample clock for receiver {selected}");
        assert!(out.iter().all(|&sample| sample > 0));
    }
}

fn scope_axis(m: &mut Memory, rx: usize, centre: u32, span: u32, fixed: bool) {
    let state = 0x202c84e8 + rx as u32 * 0x40;
    m.write(state + 0x1c, &(span / 2).to_le_bytes()).unwrap();
    let mode = m.ram[0x8693e4 + rx*16] >> 4;
    let bias = if fixed { 0 } else { match mode { 0 => -1500, 1 => 1500, _ => 0 } };
    m.write(state + 0x28, &centre.saturating_add_signed(bias).to_le_bytes()).unwrap();
    m.write(0x208686ee + rx as u32, &[u8::from(fixed)]).unwrap();
}

fn iq_tones(rate: u32, centre: u32, tones: &[(f64, f64)], count: usize) -> Vec<u8> {
    let mut p = rate.to_le_bytes().to_vec();
    p.extend(f64::from(centre).to_le_bytes());
    for n in 0..count {
        let mut x = [0.0; 2];
        for &(hz, amplitude) in tones {
            let phase = 2.0 * std::f64::consts::PI * hz * n as f64 / f64::from(rate);
            x[0] += phase.cos() * amplitude;
            x[1] += phase.sin() * amplitude;
        }
        for v in x { p.extend((v as i16).to_le_bytes()); }
    }
    frame(b'I', &p)
}

#[test]
fn native_scope_pixels_follow_frequency_in_centre_and_fixed_modes_and_both_receivers() {
    for (rate, span) in [(12000, 5000), (12000, 10000), (96000, 50000), (192000, 100000)] {
        for fixed in [false, true] {
            for rx in 0..2 {
                // Fixed windows need not be centred on the receive VFO.
                let centre = 14_074_000;
                let dial = if fixed { centre - 1000 } else { centre };
                for fraction in [-0.3, 0.0, 0.3] {
                    let offset = f64::from(span) * fraction;
                    let mut m = Memory::new();
                    m.tune(rx, dial, 0x10);
                    scope_axis(&mut m, rx, centre, span, fixed);
                    let mut link = Link::new();
                    let mut audio = Audio::new();
                    link.feed(0, &iq_tones(rate, centre, &[(offset, 8000.0)], 10000), &mut m, &mut audio);
                    if rx == 1 { m.cs2[0xb8] = 0; link.tick(1, &mut m, &mut audio, true); }
                    assert_eq!(m.cs2[0xb9], 1 << rx);
                    assert_eq!(m.cs2[0x36c + rx * 8], u8::from(fixed));
                    let row = &m.cs2[0xba..0x36b];
                    let peak = row.iter().enumerate().max_by_key(|&(_, v)| v).unwrap().0;
                    let expected = ((fraction + 0.5) * BINS as f64).round() as i32;
                    assert!((peak as i32 - expected).abs() <= 2,
                        "rate={rate} span={span} fixed={fixed} rx={rx} offset={offset}: {peak} != {expected}");
                    assert!(row.iter().all(|&v| v <= 200), "D2 table index exceeded 200");
                }
            }
        }
    }
}

#[test]
fn native_scope_scale_is_twenty_counts_per_ten_db_and_never_wraps() {
    let mut heights = Vec::new();
    for amplitude in [80.0, 253.0, 800.0, 2530.0, 32760.0] {
        let mut m = Memory::new();
        m.tune(0, 14_074_000, 0x10);
        scope_axis(&mut m, 0, 14_074_000, 5000, false);
        Link::new().feed(0, &tone(1500.0, amplitude, 4800), &mut m, &mut Audio::new());
        heights.push(*m.cs2[0xba..0x36b].iter().max().unwrap() as i32);
    }
    for pair in heights[..4].windows(2) {
        assert!((pair[1] - pair[0] - 20).abs() <= 2, "10 dB grid: {heights:?}");
    }
    assert!(heights.windows(2).all(|w| w[1] >= w[0]));
    assert!(heights[4] <= 200);
}

#[test]
fn ft8_like_tones_change_rows_after_ack_without_resetting_history_generations() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    scope_axis(&mut m, 0, 14_074_000, 5000, false);
    let mut link = Link::new();
    let mut audio = Audio::new();
    let mut rows = Vec::new();
    for slot in 0..3 {
        let tones: Vec<_> = [500.0, 1250.0, 2125.0].into_iter()
            .map(|f| (f + slot as f64 * 6.25, 2000.0)).collect();
        m.cs2[0xb8] = 0;
        link.feed(slot * 400_000_000, &iq_tones(12000, 14_074_000, &tones, 4800), &mut m, &mut audio);
        // Drain the SUB row and publish MAIN's newest complete row.
        while m.cs2[0xb9] != 1 {
            m.cs2[0xb8] = 0;
            assert!(link.scope.publish(&mut m));
        }
        let row = m.cs2[0xba..0x36b].to_vec();
        for &(hz, _) in &tones {
            let k = ((hz + 2500.0) * BINS as f64 / 5000.0).round() as usize;
            assert!(row[k-2..=k+2].iter().max().unwrap() > &140);
        }
        assert_eq!(&m.cs2[0x36e..0x373], &[0; 5], "rows must not reset D2 history");
        rows.push(row);
    }
    assert!(rows.windows(2).all(|w| w[0] != w[1]));
}

#[test]
fn usable_source_edges_floor_only_missing_bins_without_hold_or_wrapping() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    scope_axis(&mut m, 0, 14_074_000, 10000, false);
    let mut link = Link::new();
    let mut audio = Audio::new();
    let mut bounds = 14_073_000f64.to_le_bytes().to_vec();
    bounds.extend(14_076_000f64.to_le_bytes());
    for b in frame(b'W', &bounds) { link.feed(0, &[b], &mut m, &mut audio); }
    link.feed(0, &iq_tones(12000, 14_074_000,
        &[(-2000.0, 8000.0), (1500.0, 8000.0)], 4800), &mut m, &mut audio);
    assert!(m.cs2[0xba..0xba+275].iter().all(|&v| v == 0));
    assert!(m.cs2[0xba+483..0x36b].iter().all(|&v| v == 0));
    let peak = m.cs2[0xba..0x36b].iter().enumerate().max_by_key(|&(_,v)| v).unwrap().0;
    assert!((peak as i32 - 448).abs() <= 2, "covered carrier: {peak}");
    assert_eq!(m.cs2[0x36d], 0, "partial coverage is not HOLD");
    let invalid = frame(b'W', &[0; 16]);
    link.feed(1, &invalid, &mut m, &mut audio);
    assert_eq!(link.bad, 1);
}

#[test]
fn executing_main_alone_owns_cs2_and_acquisition_backpressure_preserves_rows() {
    let mut m = Memory::new();
    m.tune(0, 14_074_000, 0x10);
    scope_axis(&mut m, 0, 14_074_000, 5000, false);
    m.cs2.fill(0xa5); // Includes Main's paint, metadata, ready and UI config.
    let mut board = Board::new(&[], 0, &[]);
    board.use_shared_cs2();
    let feed = |board: &mut Board, m: &mut Memory, offset| {
        board.rf_feed(&Ctx { now_ns: 0 }, &tone(offset, 8000.0, 4800), m);
    };
    feed(&mut board, &mut m, 750.0);
    assert!(m.cs2.iter().all(|&v| v == 0xa5), "RF acquisition cannot race Main's CS2 producer");
    let bank = 0x866d74 + 0xde;
    let first = m.ram[bank..bank+BINS].to_vec();
    assert_eq!(m.ram[0x867103], 1, "completed row must be published last");
    feed(&mut board, &mut m, 2250.0);
    assert_eq!(&m.ram[bank..bank+BINS], first.as_slice(), "Main has not consumed this row");
    m.ram[0x867103] = 0; // Native 0x2007d560 takes the completed RF input.
    board.rf_tick(&Ctx { now_ns: 1 }, &mut m, true);
    assert_ne!(&m.ram[bank..bank+BINS], first.as_slice());
    assert_eq!(m.ram[0x867103], 1);
    assert!(m.cs2.iter().all(|&v| v == 0xa5));
}

#[test]
fn native_rf_ssb_offsets_are_not_applied_to_the_display_axis_twice() {
    for rx in 0..2 {
        for (mode, bias) in [(0x00,-1500), (0x10,1500), (0x20,0), (0x30,0), (0x80,0), (0xa0,0)] {
            for fixed in [false,true] {
                let mut m = Memory::new();
                m.tune(rx,14_074_000,mode);
                scope_axis(&mut m,rx,14_074_000,5000,fixed);
                let tuning = ic7610::settings::tuning(&mut m,rx,5000).unwrap();
                assert_eq!(tuning.scope.centre_hz,14_074_000,"mode={mode:x} bias={bias} fixed={fixed}");
                // Carrier-centre explicitly disables Main's SSB offset.
                m.write(0x20868ea0,&[1]).unwrap();
                m.write(0x202c8510+rx as u32*0x40,&14_074_000u32.to_le_bytes()).unwrap();
                assert_eq!(icom_tuning(&mut m,rx).scope.centre_hz,14_074_000);
            }
        }
    }
    fn icom_tuning(m: &mut Memory,rx: usize) -> parts::iq::Tuning {
        ic7610::settings::tuning(m,rx,5000).unwrap()
    }
}

#[test]
fn native_scope_reference_moves_trace_and_waterfall_together_by_ten_db() {
    let mut peaks = Vec::new();
    for reference in [300u16, 400u16] {
        let mut m = Memory::new();
        m.tune(0, 14_074_000, 0x10);
        scope_axis(&mut m, 0, 14_074_000, 5000, false);
        m.write(0x2086_6d74 + 0xdc, &reference.to_le_bytes()).unwrap();
        let mut board = Board::new(&[], 0, &[]);
        board.use_shared_cs2();
        board.rf_feed(&Ctx { now_ns: 0 }, &tone(1500.0, 800.0, 4800), &mut m);
        assert_eq!(m.ram[0x867103], 1);
        peaks.push(*m.ram[0x866d74+0xde..0x866d74+0xde+BINS].iter().max().unwrap());
    }
    assert_eq!(peaks[1] - peaks[0], 20, "reference bypassed native RF normalization");
}

#[test]
fn independent_rf_coverage_never_masks_the_other_receiver() {
    let centre = 14_074_000;
    let mut memory = Memory::new();
    for rx in 0..2 {
        memory.tune(rx, centre, 0x10);
        scope_axis(&mut memory, rx, centre, 10000, false);
    }
    let mut link = Link::new();
    let mut audio = Audio::new();
    // MAIN excludes the carrier; SUB includes it. A global W bound would
    // let the second source overwrite MAIN's measurement contract.
    for (rx, width) in [(0, 1000), (1, 5000)] {
        let mut bounds = f64::from(centre - width).to_le_bytes().to_vec();
        bounds.extend(f64::from(centre + width).to_le_bytes());
        let mut packet = frame(b'W', &bounds);
        packet[3] = rx + 1;
        link.feed(0, &packet, &mut memory, &mut audio);
    }
    for rx in 0..2 {
        memory.cs2[0xb8] = 0;
        link.feed(0, &targeted_tone(rx, f64::from(centre), 1500.0, 4800),
                  &mut memory, &mut audio);
        assert_eq!(memory.cs2[0xb9], 1 << rx);
        let k = ((1500.0 + 5000.0) * BINS as f64 / 10000.0).round() as usize;
        let peak = *memory.cs2[0xba+k-2..=0xba+k+2].iter().max().unwrap();
        if rx == 0 { assert_eq!(peak, 0); }
        else { assert!(peak > 100, "SUB coverage was lost: {peak}"); }
    }
}

fn usb_capture(dual: bool, level: u8, sql: u8, gates: [u8; 2], af: [u8; 2], output: u8) -> Vec<i16> {
    use ic7610::settings::{USB_OUTPUT, USB_LEVEL, USB_SQL, LIVE_SQL};
    let mut mem = Memory::new();
    mem.tune(0, 14_074_000, 0x10);
    mem.tune(1, 14_074_500, 0x10);
    mem.write(0x2086_86c4, &[if dual { 0x20 } else { 0 }]).unwrap();
    // Selecting SUB for controls must not move MAIN from the USB left side.
    mem.write(0x2020_14b7, &[0x40]).unwrap();
    mem.write(LIVE_AF, &af).unwrap();
    mem.write(USB_OUTPUT, &[output]).unwrap();
    mem.write(USB_LEVEL, &[level]).unwrap();
    mem.write(USB_SQL, &[sql]).unwrap();
    mem.write(LIVE_SQL, &gates).unwrap();
    let mut link = Link::new();
    let mut audio = Audio::new();
    let pcm = sink();
    audio.set_usb_af(pcm);
    assert!(audio.listening(), "speaker AF zero must not stop capture");
    link.connect();
    for fragment in tone(1500.0, 8000.0, 4800).chunks(257) {
        link.feed(400_000_000, fragment, &mut mem, &mut audio);
    }
    let mut out = vec![0; pcm.len()];
    pcm.pop(&mut out);
    assert_eq!(out.len(), 2 * 19200, "48 kHz complete stereo frames");
    assert_eq!(audio.usb_dropped, 0);
    out
}

#[test]
fn usb_rf_tone_main_left_sub_right_and_main_only_ignores_selected_band() {
    let split = usb_capture(true, 255, 0, [0; 2], [0; 2], 0);
    let left: Vec<_> = split.chunks_exact(2).map(|p| p[0]).collect();
    let right: Vec<_> = split.chunks_exact(2).map(|p| p[1]).collect();
    assert!((frequency(&left) - 1500.0).abs() < 20.0);
    assert!((frequency(&right) - 1000.0).abs() < 20.0);
    let main = usb_capture(false, 255, 0, [0; 2], [0; 2], 0);
    assert!(main.chunks_exact(2).all(|p| p[0] == p[1]));
    assert_eq!(main.iter().step_by(2).copied().collect::<Vec<_>>(), left);
}

#[test]
fn usb_firmware_level_sql_and_af_if_select_are_respected_before_speaker_gain() {
    let full = usb_capture(true, 255, 0, [0; 2], [0; 2], 0);
    let half = usb_capture(true, 128, 0, [0; 2], [255; 2], 0);
    for (&a, &b) in full.iter().zip(&half) {
        assert_eq!(b, (i32::from(a) * 128 / 255) as i16);
    }
    let gated = usb_capture(true, 255, 1, [2, 0], [0; 2], 0);
    assert!(gated.chunks_exact(2).zip(full.chunks_exact(2)).all(|(g, f)| g == [f[0], 0]));
    let gated = usb_capture(true, 255, 1, [0, 2], [0; 2], 0);
    assert!(gated.chunks_exact(2).zip(full.chunks_exact(2)).all(|(g, f)| g == [0, f[1]]));
    for (level, output, sql) in [(0, 0, 0), (255, 1, 0), (255, 0, 1), (255, 255, 0)] {
        assert!(usb_capture(true, level, sql, [0; 2], [255; 2], output).iter().all(|&v| v == 0));
    }
    // Weak RF has already passed the declared behavioral AGC, not AF gain.
    let tail = &full[full.len()/2..];
    let rms = (tail.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
    assert!((7000.0..10000.0).contains(&rms), "USB AF RMS {rms}");
}

#[test]
fn usb_cursor_and_backpressure_do_not_drain_speaker_or_ssif_and_changes_drop_pending_tail() {
    use ic7610::settings::UsbAf;
    let mut a = Audio::new();
    let speaker = sink();
    let usb = Box::leak(Box::new(Ring::<8>::new()));
    a.set_speaker(speaker);
    a.set_usb_af(usb);
    a.controls(0, true, [255; 2]);
    let mut c = UsbAf { level: 255, split: true, open: [true; 2] };
    a.usb_controls(c);
    a.feed(0, 48000, &[100; 16]);
    a.feed(1, 48000, &[200; 16]);
    assert_eq!((a.usb_samples, a.usb_dropped), (32, 24));
    let mut out = [0; 32];
    assert_eq!(speaker.pop(&mut out), 16);
    assert!(out[..16].iter().all(|&v| v == 300));
    assert_eq!(a.rx_word(0, 0), 100 << 16);
    assert_eq!(a.rx_word(0, 1), 200 << 16);
    usb.skip(8);
    // A skewed MAIN tail from before closing SQL cannot escape later.
    a.feed(0, 48000, &[300; 4]);
    c.open[0] = false;
    a.usb_controls(c);
    a.feed(1, 48000, &[400; 4]);
    assert_eq!(usb.len(), 0);
    a.feed(0, 48000, &[500; 4]);
    a.feed(1, 48000, &[600; 4]);
    assert_eq!(usb.pop(&mut out), 8);
    assert!(out[..8].chunks_exact(2).all(|p| p == [0, 600]));
    a.off_rx(1);
    a.feed(0, 48000, &[700; 4]);
    assert_eq!(usb.pop(&mut out), 8);
    assert!(out[..8].iter().all(|&v| v == 0));
    a.off();
    a.start_rx(0);
    a.feed(0, 48000, &[800; 4]);
    a.off_rx(1);
    a.feed(0, 48000, &[900; 4]);
    assert_eq!(usb.pop(&mut out), 8);
    assert!(out[..8].iter().all(|&v| v == 0));
    assert_eq!(a.tx_words, 0);
}
