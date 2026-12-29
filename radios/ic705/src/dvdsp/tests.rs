use super::*;
#[path = "../../../../crates/parts/tests/support/dstar.rs"]
mod fixture;

fn drain(d: &mut DvDsp) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    while d.data_waiting() {
        d.select(0, 0);
        let n = d.transfer(0, 0xff) as usize;
        let f: Vec<_> = (0..n).map(|_| d.transfer(0, 0xff)).collect();
        d.deselect(0);
        assert_eq!(f.last(), Some(&0xff));
        out.push(f);
    }
    out
}
#[test]
fn version_and_length_framed_full_duplex_with_ff_payload() {
    let mut d = DvDsp::new();
    d.step(REPORT_AT_NS - 1);
    assert!(!d.data_waiting());
    d.step(REPORT_AT_NS);
    let reports = drain(&mut d);
    assert_eq!(reports[0].len(), 22);
    assert_eq!(&reports[0][9..13], VERSION);
    for b in [5, 0x31, 0xff, 0, 0xff, 0xff] {
        d.transfer(0, b);
    }
    assert_eq!((d.from_cpu, d.last_type), (1, Some(0x31)));
    // An incomplete or malformed message cannot change settings or reply.
    for b in [3, 1, 0, 0] {
        d.transfer(0, b);
    }
    assert_eq!(d.from_cpu, 1);
    for b in [3, 0, 1, 0xff] {
        d.transfer(0, b);
    }
    assert!(d.data_waiting());
    assert_eq!(drain(&mut d)[0][0], 0);
}
#[test]
fn the_version_report_carries_the_version_a_release_names() {
    let mut d = DvDsp::new();
    d.set_version("1.32");
    d.set_version("1.4");
    d.step(REPORT_AT_NS);
    assert_eq!(&drain(&mut d)[0][9..13], b"1.32");
}
#[test]
fn receiver_reports_header_opaque_ambe_slow_data_and_end() {
    let mut d = DvDsp::new();
    let mut reports = Vec::new();
    for b in fixture::burst(fixture::header(), 42) {
        if let Some(e) = d.receiver.bit(b) {
            d.event(e);
            reports.extend(drain(&mut d));
        }
    }
    let header = reports.iter().find(|r| r[0] == 4).unwrap();
    assert_eq!(&header[1..40], &fixture::header()[..39]);
    let voice: Vec<_> = reports.iter().filter(|r| r[0] == 0x60).collect();
    assert_eq!(voice.len(), 42);
    assert_eq!(voice[1][1], 1);
    assert_eq!(
        &voice[1][3..12],
        &[0xff, 0x12, 0xff, 0x34, 0, 0xff, 0x56, 0, 0xff]
    );
    let blocks: Vec<_> = reports.iter().filter(|r| r[0] == 8).collect();
    assert_eq!(&blocks[0][1..7], b"\x40IC705");
    assert!(reports.iter().any(|r| r[0] == 0x0c));
    assert_eq!(
        (d.rx_headers, d.rx_frames, d.rx_ends, d.dropped),
        (1, 42, 1, 0)
    );
}
#[test]
fn bounded_queue_never_splices_reports_and_stop_clears_partial_slow_data() {
    let mut d = DvDsp::new();
    for b in fixture::burst(fixture::header(), 200) {
        if let Some(e) = d.receiver.bit(b) {
            d.event(e);
        }
    }
    assert!(d.dropped > 0);
    assert!(!d.receiver.active());
    let reports = drain(&mut d);
    assert_eq!(reports.last().unwrap()[0], 2);
    d.stop_receive();
    assert!(!d.half);
}

#[test]
fn gaussian_iq_to_705_peer_preserves_callsign_and_never_produces_voice_audio() {
    use parts::iq::{Chain, Mode};
    let mut d = DvDsp::new();
    let mut ifdsp = crate::ifdsp::IfDsp::new();
    let mut audio = crate::audio::Audio::new();
    let mut chain = Chain::<512>::new(48000, 145_500_000);
    chain.tune(145_500_000, Mode::Dv);
    let iq = fixture::gmsk(&fixture::burst(fixture::header(), 42), 48000, 0., false);
    let mut reports = Vec::new();
    for chunk in iq.chunks(480) {
        chain.process(
            chunk,
            &mut crate::receive::Receive {
                dsp: &mut ifdsp,
                audio: &mut audio,
                dv: &mut d,
            },
        );
        reports.extend(drain(&mut d));
    }
    assert_eq!((d.rx_headers, d.rx_frames, d.rx_ends), (1, 42, 1));
    assert!(
        reports
            .iter()
            .any(|r| r[0] == 4 && &r[28..36] == b"N0CALL  ")
    );
    assert_eq!(audio.speaker().0, 0);
}
