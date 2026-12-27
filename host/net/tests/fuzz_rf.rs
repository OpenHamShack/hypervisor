//! RF parsers and their real receive adapters, with synthetic guest memory.
#[path = "../../../tools/test_support/fuzz.rs"]
mod fuzz;
use fuzz::{Rng, no_alloc};
use hv_core::mmio::GuestMem;
use parts::rflink::{MAX_PAYLOAD, RfLink, RfSink, STALE_NS};
fn frame(kind: u8, payload: &[u8]) -> Vec<u8> {
    let mut b = vec![b'R', b'F', kind, 0];
    b.extend((payload.len() as u32).to_le_bytes());
    b.extend(payload);
    b
}
fn spectrum(start: f64, step: f64, count: u32, bins: usize) -> Vec<u8> {
    let mut p = start.to_le_bytes().to_vec();
    p.extend(step.to_le_bytes());
    p.extend(count.to_le_bytes());
    for n in 0..bins {
        p.extend((n as i16).wrapping_mul(101).to_le_bytes());
    }
    frame(b'S', &p)
}
#[derive(Default, Debug, PartialEq)]
struct Sink {
    calls: u64,
    hash: u64,
    samples: usize,
}
impl Sink {
    fn record(&mut self, n: u64) {
        self.calls += 1;
        self.hash = self.hash.wrapping_mul(31).wrapping_add(n);
    }
}
impl RfSink for Sink {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        assert!(pcm.len() <= 64);
        self.record(rate as u64);
        self.samples += pcm.len();
        for &v in pcm {
            self.record(v as u64);
        }
    }
    fn level(&mut self, n: i32) {
        self.record(n as u64);
    }
    fn vfo(&mut self, n: i64) {
        self.record(n as u64);
    }
    fn spectrum(&mut self, _: u64, start: i64, step: i64, pcm: &[i16]) {
        assert!(pcm.len() <= 1024);
        self.record(start as u64);
        self.record(step as u64);
        for &v in pcm {
            self.record(v as u64);
        }
    }
    fn reference(&mut self, n: i32) {
        self.record(n as u64);
    }
    fn off(&mut self) {
        self.record(u64::MAX);
    }
}
fn corpus() -> Vec<Vec<u8>> {
    let mut rng = Rng::new(0x7301_5eed);
    let mut cases = Vec::new();
    for kind in *b"ALVSROI?" {
        for n in [
            0, 1, 3, 4, 5, 7, 8, 11, 12, 15, 16, 19, 20, 21, 22, 127, 128, 129, 4096,
        ] {
            let mut payload = vec![0; n];
            rng.fill(&mut payload);
            cases.push(frame(kind, &payload));
        }
    }
    for rate in [
        0,
        1,
        7999,
        8000,
        12000,
        25000,
        48000,
        96000,
        192000,
        200000,
        200001,
        u32::MAX,
    ] {
        let mut a = rate.to_le_bytes().to_vec();
        a.extend([0x7f; 260]);
        cases.push(frame(b'A', &a));
        let mut i = rate.to_le_bytes().to_vec();
        i.extend(14_000_000f64.to_le_bytes());
        i.extend([0x7f; 64]);
        cases.push(frame(b'I', &i));
    }
    for hz in [
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::MAX,
        -f64::MAX,
        -1.,
        0.,
        0.0001,
        0.001,
        100.,
        1e11,
    ] {
        cases.push(frame(b'V', &hz.to_le_bytes()));
        cases.push(frame(b'R', &hz.to_le_bytes()));
        cases.push(spectrum(hz, 100., u32::MAX, 65));
        cases.push(spectrum(14_000_000., hz, u32::MAX, 65));
        let mut i = 12000u32.to_le_bytes().to_vec();
        i.extend(hz.to_le_bytes());
        i.extend([0x55; 4]);
        cases.push(frame(b'I', &i));
    }
    // A full maximum payload, an enormous advertised length, and a
    // malicious bin count. Corpus memory is capped independently of lengths.
    cases.push(spectrum(-1e11, 1e11, u32::MAX, 32754));
    for n in [MAX_PAYLOAD, MAX_PAYLOAD + 1, u32::MAX] {
        let mut b = b"RFS\0".to_vec();
        b.extend(n.to_le_bytes());
        if n == MAX_PAYLOAD {
            b.resize(8 + n as usize, 0xff);
        }
        cases.push(b);
    }
    for case in 0..128 {
        let mut b = vec![0; rng.below(4097)];
        rng.fill(&mut b);
        if case % 4 == 0 {
            b.fill(b'R');
        }
        if case % 4 == 1 {
            let p = spectrum(14_000_000., 100., 64, 64);
            b = p[..rng.below(p.len() + 1)].to_vec();
        }
        cases.push(b);
    }
    cases
}
#[test]
fn rf_chunk_boundaries_preserve_results_and_storage_never_scales_with_lengths() {
    let mut rng = Rng::new(0x5eed_7301);
    for (case, bytes) in corpus().iter().enumerate() {
        let mut a = RfLink::<1024>::new();
        let mut b = RfLink::<1024>::new();
        let mut sa = Sink::default();
        let mut sb = Sink::default();
        no_alloc(|| {
            a.connect();
            b.connect();
            a.feed(123, bytes, &mut sa);
            rng.chunks(bytes, |p| b.feed(123, p, &mut sb));
            assert_eq!(
                (&sa, a.frames, a.bad, a.samples, a.is_live()),
                (&sb, b.frames, b.bad, b.samples, b.is_live()),
                "case {case}"
            );
            assert!(sa.samples <= bytes.len() / 2);
            a.disconnect(&mut sa);
            a.connect();
            a.feed(124, b"RFL\0\x04\0\0\0\0\0\0\0", &mut sa);
            assert!(a.is_live(), "recovery case {case}");
            a.tick(STALE_NS + 125, &mut sa, true, u64::MAX);
            assert!(!a.is_live());
            let mut n = 0;
            while a.out_take().is_some() {
                n += 1;
                assert!(n <= 1024);
            }
        });
    }
    // Also exercise the zero-bin specialization used by spectrum-less sinks.
    let mut zero = RfLink::<0>::new();
    let mut sink = Sink::default();
    let bytes = spectrum(0., 1., u32::MAX, 200);
    no_alloc(|| zero.feed(0, &bytes, &mut sink));
}
#[test]
fn invalid_coordinates_are_rejected_and_a_following_frame_recovers() {
    for hz in [
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::MAX,
        -f64::MAX,
    ] {
        let mut bytes = frame(b'V', &hz.to_le_bytes());
        bytes.extend(spectrum(hz, 100., 2, 2));
        bytes.extend(spectrum(1., hz, 2, 2));
        let mut link = RfLink::<1024>::new();
        let mut sink = Sink::default();
        no_alloc(|| link.feed(0, &bytes, &mut sink));
        assert_eq!((sink.calls, link.bad), (0, 3));
        let good = frame(b'V', &14_000_000f64.to_le_bytes());
        no_alloc(|| link.feed(0, &good, &mut sink));
        assert_eq!((sink.calls, link.vfo_hz), (1, 14_000_000));
    }
}

// Only recognize a synthetic tuning record. No firmware bytes or board I/O.
#[derive(Default)]
struct Memory {
    writes: usize,
}
impl GuestMem for Memory {
    fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
        out.fill(0);
        if (addr == ic7610::settings::LIVE_VFO || addr == ic7610::settings::LIVE_VFO + 16)
            && out.len() == 16
        {
            out[4..8].copy_from_slice(&14_000_000u32.to_le_bytes());
            out[8] = 0x10;
        }
        Ok(())
    }
    fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> {
        self.writes += 1;
        Ok(())
    }
}
struct Radios {
    rf7300: ic7300::rf::Rf,
    fp7300: ic7300::fpga::Fpga,
    dsp7300: ic7300::dsp::Dsp,
    rf9700: RfLink<4096>,
    fp9700: ic9700::fpga::Fpga,
    audio9700: ic9700::audio::FpgaAudio,
    rf705: RfLink<4096>,
    dsp705: ic705::ifdsp::IfDsp,
    audio705: ic705::audio::Audio,
    dv705: ic705::dvdsp::DvDsp,
    rf7610: ic7610::receive::Link,
    audio7610: ic7610::audio::Audio,
    mem: Memory,
}
impl Radios {
    fn new() -> Self {
        let mut fp9700 = ic9700::fpga::Fpga::new("0");
        for s in &mut fp9700.scopes {
            s.regs[0] = 1;
        }
        Self {
            rf7300: ic7300::rf::Rf::new(None),
            fp7300: ic7300::fpga::Fpga::new(Default::default()),
            dsp7300: ic7300::dsp::Dsp::new(Default::default()),
            rf9700: RfLink::new(),
            fp9700,
            audio9700: ic9700::audio::FpgaAudio::new(Default::default()),
            rf705: RfLink::new(),
            dsp705: ic705::ifdsp::IfDsp::new(),
            audio705: ic705::audio::Audio::new(),
            dv705: ic705::dvdsp::DvDsp::new(),
            rf7610: ic7610::receive::Link::new(),
            audio7610: ic7610::audio::Audio::new(),
            mem: Memory::default(),
        }
    }
    fn connect(&mut self) {
        self.rf7300.connect(&self.fp7300);
        self.rf9700.connect();
        self.rf705.connect();
        self.rf7610.connect();
    }
    fn feed(&mut self, now: u64, bytes: &[u8]) {
        self.rf7300.feed(
            now,
            bytes,
            &mut self.fp7300,
            &mut self.dsp7300,
            &mut self.mem,
        );
        self.rf9700.feed(
            now,
            bytes,
            &mut ic9700::receive::Receive(&mut self.audio9700, &mut self.fp9700),
        );
        self.rf705.feed(
            now,
            bytes,
            &mut ic705::receive::Receive {
                dsp: &mut self.dsp705,
                dv: &mut self.dv705,
                audio: &mut self.audio705,
            },
        );
        self.rf7610
            .feed(now, bytes, &mut self.mem, &mut self.audio7610);
    }
    fn finish(&mut self, now: u64) {
        // Consume the 7300 scope too: overflow may surface after parsing.
        self.fp7300.begin();
        self.fp7300.xfer(now, 0x90);
        self.fp7300.xfer(now, 0);
        self.rf7300.tick(
            now + STALE_NS + 1,
            &mut self.fp7300,
            &mut self.dsp7300,
            &mut self.mem,
            false,
            "",
        );
        self.rf7610.tick(
            now + STALE_NS + 1,
            &mut self.mem,
            &mut self.audio7610,
            false,
        );
        self.rf7300.disconnect(&mut self.fp7300, &mut self.dsp7300);
        self.rf9700.disconnect(&mut ic9700::receive::Receive(
            &mut self.audio9700,
            &mut self.fp9700,
        ));
        self.rf705.disconnect(&mut ic705::receive::Receive {
            dsp: &mut self.dsp705,
                dv: &mut self.dv705,
            audio: &mut self.audio705,
        });
        self.rf7610.disconnect(&mut self.mem, &mut self.audio7610);
        // Even a client that never reads status cannot grow output storage.
        for _ in 0..4096 {
            self.rf7300.out_take();
            self.rf9700.out_take();
            self.rf705.out_take();
            self.rf7610.out_take();
        }
        assert!(
            self.rf7300.out_take().is_none()
                && self.rf9700.out_take().is_none()
                && self.rf705.out_take().is_none()
                && self.rf7610.out_take().is_none()
        );
    }
}
#[test]
fn all_radio_receive_paths_accept_bounded_mutations_without_allocating() {
    let mut radios = Radios::new();
    let mut rng = Rng::new(0x7610_7301);
    for (case, bytes) in corpus().iter().enumerate() {
        no_alloc(|| {
            radios.connect();
            rng.chunks(bytes, |b| radios.feed(case as u64 * 2_000_000_000, b));
            radios.finish(case as u64 * 2_000_000_000);
        });
    }
}

#[test]
fn raw_iq_bad_rates_lengths_and_centres_do_not_poison_the_next_session() {
    let mut link = ic7610::receive::Link::new();
    let mut audio = ic7610::audio::Audio::new();
    let mut mem = Memory::default();
    #[allow(clippy::unusual_byte_groupings)] // the seed spells the radio's model number
    let mut rng = Rng::new(0x7610_1);
    for (rate, hz) in [
        (0u32, 14e6),
        (u32::MAX, 14e6),
        (7999, 14e6),
        (200001, 14e6),
        (12000, f64::NAN),
        (12000, f64::INFINITY),
    ] {
        let mut payload = rate.to_le_bytes().to_vec();
        payload.extend(hz.to_le_bytes());
        payload.extend([0; 4]);
        let bytes = frame(b'I', &payload);
        no_alloc(|| {
            link.connect();
            let before = link.bad;
            rng.chunks(&bytes, |b| link.feed(0, b, &mut mem, &mut audio));
            assert!(link.bad > before);
            link.disconnect(&mut mem, &mut audio);
        });
    }
    let mut payload = 12000u32.to_le_bytes().to_vec();
    payload.extend(14e6f64.to_le_bytes());
    payload.extend([0x12; 1024]);
    let bytes = frame(b'I', &payload);
    let before = link.bad;
    no_alloc(|| {
        link.connect();
        rng.chunks(&bytes, |b| link.feed(0, b, &mut mem, &mut audio));
        assert_eq!(link.bad, before);
        link.tick(STALE_NS + 1, &mut mem, &mut audio, false);
    });
}

#[test]
fn legacy_numeric_overflow_regression_is_exercised_at_the_scope_consumer() {
    let mut radios = Radios::new();
    let mut bytes = frame(b'V', &f64::MAX.to_le_bytes());
    bytes.extend(spectrum(-f64::MAX, f64::MAX, 2, 2));
    bytes.extend(frame(b'V', &14e6f64.to_le_bytes()));
    bytes.extend(spectrum(14e6, 100., 2, 2));
    no_alloc(|| {
        radios.connect();
        radios.feed(0, &bytes);
        radios.finish(0);
        assert!(radios.rf7300.bad >= 2 && radios.rf9700.bad >= 2 && radios.rf705.bad >= 2);
    });
}
