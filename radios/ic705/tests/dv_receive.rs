//! Acceptance of the real RF parser/705 adapter, without proprietary firmware.
mod support {
    pub mod dv;
}
use ic705::{audio::Audio, dvdsp::DvDsp, ifdsp::IfDsp, receive::Receive};
use parts::rflink::{RfLink, STALE_NS};
use rza1::spi::SpiTarget;
use support::dv::{fixture as f, wire};

fn drain(d: &mut DvDsp, reports: &mut Vec<Vec<u8>>) {
    while d.data_waiting() {
        let n = d.transfer(0, 0xff) as usize;
        let frame: Vec<_> = (0..n).map(|_| d.transfer(0, 0xff)).collect();
        assert_eq!(frame.last(), Some(&0xff));
        reports.push(frame);
    }
}

#[test]
fn reviewed_gmsk_rf_clean_end_loss_and_reacquisition() {
    // Exercise explicit disconnect and missing-source timeout separately.
    for stale in [false, true] {
        let (mut dv, mut dsp, mut audio) = (DvDsp::new(), IfDsp::new(), Audio::new());
        let mut link = RfLink::<0>::new();
        let mut now = 0;
        for (index, loss) in [false, true, false].into_iter().enumerate() {
            let mut reports = Vec::new();
            let iq = f::acceptance_iq(loss);
            for frame in wire(&iq) {
                // Odd fragments split lengths, rates and individual i16s.
                for fragment in frame.chunks(31) {
                    link.feed(
                        now,
                        fragment,
                        &mut Receive {
                            dsp: &mut dsp,
                            dv: &mut dv,
                            audio: &mut audio,
                        },
                    );
                    drain(&mut dv, &mut reports);
                }
                if frame[2] == b'D' {
                    now += 10_000_000;
                }
            }
            assert_eq!(
                dv.receiver.active(),
                loss,
                "clean end must arrive over the air"
            );
            let before = dv.rx_ends;
            if stale {
                now += STALE_NS + 1;
                link.tick(
                    now,
                    &mut Receive {
                        dsp: &mut dsp,
                        dv: &mut dv,
                        audio: &mut audio,
                    },
                    true,
                    0,
                );
            } else {
                link.disconnect(&mut Receive {
                    dsp: &mut dsp,
                    dv: &mut dv,
                    audio: &mut audio,
                });
            }
            drain(&mut dv, &mut reports);
            assert_eq!(dv.rx_ends, before + u64::from(loss));
            assert!(!dv.receiver.active());
            assert_eq!(
                (dv.rx_headers, dv.rx_frames, dv.rx_ends, dv.dropped),
                (
                    (index + 1) as u64,
                    ((index + 1) * f::FRAMES) as u64,
                    (index + 1) as u64,
                    0
                )
            );
            let h = reports.iter().find(|r| r[0] == 4).expect("received header");
            assert_eq!(&h[1..40], &f::acceptance_header(loss)[..39]);
            let frames: Vec<_> = reports.iter().filter(|r| r[0] == 0x60).collect();
            assert_eq!(frames.len(), f::FRAMES);
            for (n, frame) in frames.iter().enumerate() {
                assert_eq!(frame[1], (n % 21) as u8);
                let ambe = if n % 2 == 0 {
                    [0; 9]
                } else {
                    [0xff, 0x12, 0xff, 0x34, 0, 0xff, 0x56, 0, 0xff]
                };
                assert_eq!(&frame[3..12], &ambe);
            }
            let mut text = Vec::new();
            for block in reports
                .iter()
                .filter(|r| r[0] == 8 && (0x40..=0x43).contains(&r[1]))
                .take(4)
            {
                assert_eq!(block[1], 0x40 + (text.len() / 5) as u8);
                text.extend_from_slice(&block[2..7]);
            }
            assert_eq!(&text, if loss { f::LOSS_MESSAGE } else { f::MESSAGE });
            assert_eq!(reports.iter().filter(|r| r[0] == 0x0c).count(), 1);
            assert_eq!(&reports.last().unwrap()[..3], &[2, 0, 0]);
            assert_eq!(audio.speaker().0, 0, "opaque AMBE must never become PCM");
            assert_eq!(link.bad, 0);
        }
    }
}
