use super::*;
#[path = "../../tests/support/dstar.rs"]
mod fixture;

#[test]
fn public_crc_and_slow_mask() {
    assert_eq!(fcs(b"123456789"), 0x906e);
    assert_eq!(slow_data([0x70, 0x4f, 0x93]), [0; 3]);
}
#[test]
fn header_fec_crc_polarity_opaque_frames_and_end() {
    for invert in [0, 1] {
        let h = fixture::header();
        let mut bits = fixture::burst(h, 42);
        bits[175 + 100] ^= 1; // single header channel error corrected by Viterbi
        let mut rx = Receiver::new();
        let events: Vec<_> = bits
            .into_iter()
            .filter_map(|b| rx.bit(b ^ invert))
            .collect();
        assert_eq!(events.first(), Some(&Event::Header(h)));
        assert_eq!(events.last(), Some(&Event::End));
        assert_eq!(rx.frames, 42);
        match events[2] {
            Event::Frame {
                ambe,
                slow,
                sequence,
            } => {
                assert_eq!(ambe, [0xff, 0x12, 0xff, 0x34, 0, 0xff, 0x56, 0, 0xff]);
                assert_eq!(sequence, 1);
                assert_eq!(slow_data(slow), [0x40, b'I', b'C']);
            }
            _ => panic!("missing voice frame"),
        }
    }
}
#[test]
fn bad_fcs_data_mode_loss_and_reset_do_not_invent_headers() {
    let mut h = fixture::header();
    h[27] ^= 1;
    let mut rx = Receiver::new();
    assert!(
        !fixture::burst(h, 0)
            .into_iter()
            .filter_map(|b| rx.bit(b))
            .any(|e| matches!(e, Event::Header(_)))
    );
    assert_eq!(rx.bad_headers, 1);
    // A valid data-mode header is not a DV call.
    let mut dd = fixture::header();
    dd[0] = 0x80;
    let crc = fcs(&dd[..39]);
    dd[39..].copy_from_slice(&crc.to_le_bytes());
    rx.reset();
    assert!(
        !fixture::burst(dd, 0)
            .into_iter()
            .filter_map(|b| rx.bit(b))
            .any(|e| matches!(e, Event::Header(_)))
    );
    rx.sample(24000, 1000); // establish the input rate before the bit fixture
    for b in fixture::burst(fixture::header(), 1) {
        if matches!(rx.bit(b), Some(Event::Header(_))) {
            break;
        }
    }
    assert!(rx.active());
    let events: Vec<_> = (0..5000).filter_map(|_| rx.sample(24000, 0)).collect();
    assert_eq!(events, [Event::End]);
    rx.reset();
    assert!(!rx.active());
}

#[test]
fn gaussian_iq_through_channel_filter_and_discriminator() {
    use crate::{
        iq::{Adapter, Calibration, Chain, Mode},
        rflink::RfSink,
    };
    struct Sink {
        rx: Receiver,
        events: Vec<Event>,
        audio: usize,
    }
    impl RfSink for Sink {
        fn audio(&mut self, _: u32, p: &[i16]) {
            self.audio += p.len();
        }
        fn discriminator(&mut self, r: u32, p: &[i16]) {
            for &s in p {
                if let Some(e) = self.rx.sample(r, s) {
                    self.events.push(e);
                }
            }
        }
        fn off(&mut self) {
            self.rx.reset();
        }
    }
    impl Adapter for Sink {
        fn calibration(&self) -> Calibration {
            Calibration::RELATIVE
        }
    }
    for (rate, offset, invert) in [
        (48000, 0., false),
        (48000, 2400., true),
        (96000, -2400., false),
    ] {
        let iq = fixture::gmsk(&fixture::burst(fixture::header(), 42), rate, offset, invert);
        let mut c = Chain::<512>::new(rate, 145_500_000);
        c.tune(145_500_000 + offset as i64, Mode::Dv);
        let mut sink = Sink {
            rx: Receiver::new(),
            events: Vec::new(),
            audio: 0,
        };
        for chunk in iq.chunks(257) {
            c.process(chunk, &mut sink);
        }
        assert_eq!(
            sink.events.first(),
            Some(&Event::Header(fixture::header())),
            "rate {rate} offset {offset}"
        );
        assert_eq!(sink.rx.frames, 42, "rate {rate} offset {offset}");
        assert_eq!(sink.events.last(), Some(&Event::End));
        assert_eq!(sink.audio, 0, "discriminator leaked to speaker");
    }
}

#[test]
fn missing_periodic_sync_and_rate_changes_end_a_call() {
    let mut bits = fixture::burst(fixture::header(), 42);
    bits[175 + 660 + 21 * 96 + 72] ^= 1;
    let mut r = Receiver::new();
    let events: Vec<_> = bits.into_iter().filter_map(|b| r.bit(b)).collect();
    assert_eq!(r.frames, 21);
    assert_eq!(events.last(), Some(&Event::End));
    r.sample(24000, 1000);
    for b in fixture::burst(fixture::header(), 0) {
        if matches!(r.bit(b), Some(Event::Header(_))) {
            break;
        }
    }
    assert_eq!(r.sample(12000, 1000), Some(Event::End));
    assert!(!r.active());
}
