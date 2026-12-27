#![cfg(feature = "usb-audio")]
//! RF -> production 7610 USB AF -> independent LAN/USB rings -> UAC packets.
use bcm2710_net::{
    audio::AudioRing,
    usb_audio::{CODEC, CodecSink},
};
use hv_core::{
    mmio::{Ctx, GuestMem, testkit::Ram},
    pcm::PcmSink,
};
use ic7610::{
    board::Board,
    settings::{LIVE_AF, LIVE_VFO, USB_LEVEL, USB_OUTPUT},
};
use vl805::audio::{Format, Pcm, Synchronization};

struct Fanout(AudioRing<32>);
impl PcmSink for Fanout {
    fn push(&self, pcm: &[i16]) -> usize {
        self.0.push(pcm);
        CodecSink.push(pcm)
    }
}

#[test]
fn rf_to_usb_packets_and_network_frames_retains_stereo_and_usb_gain_at_af_zero() {
    let sink = Box::leak(Box::new(Fanout(AudioRing::new())));
    sink.0.configure(2);
    sink.0.session(true);
    let mut board = Board::new(&[], 0, &[]);
    let mut mem = Ram::new(0x2000_0000, 10 << 20);
    for (rx, hz) in [14_074_000u32, 14_074_500].into_iter().enumerate() {
        mem.write(LIVE_VFO + 16 * rx as u32 + 4, &hz.to_le_bytes())
            .unwrap();
        mem.write(LIVE_VFO + 16 * rx as u32 + 8, &[0x10]).unwrap();
    }
    mem.write(LIVE_AF, &[0; 2]).unwrap();
    mem.write(0x2086_86c4, &[0x20]).unwrap();
    mem.write(USB_OUTPUT, &[0]).unwrap();
    mem.write(USB_LEVEL, &[128]).unwrap();
    board.set_usb_af(sink);
    assert!(board.listening());
    board.rf_connect();
    let mut payload = 12_000u32.to_le_bytes().to_vec();
    payload.extend(14_074_000f64.to_le_bytes());
    for n in 0..4800 {
        let phase = std::f64::consts::TAU * 1500.0 * n as f64 / 12_000.0;
        payload.extend(((phase.cos() * 8000.0) as i16).to_le_bytes());
        payload.extend(((phase.sin() * 8000.0) as i16).to_le_bytes());
    }
    let mut rf = b"RFI\0".to_vec();
    rf.extend((payload.len() as u32).to_le_bytes());
    rf.extend(payload);
    let mut usb = Vec::new();
    let mut block = [0; 1024];
    for fragment in rf.chunks(128) {
        board.rf_feed(
            &Ctx {
                now_ns: 400_000_000,
            },
            fragment,
            &mut mem,
        );
        let n = CODEC.pop(&mut block);
        assert!(n.is_multiple_of(2));
        usb.extend_from_slice(&block[..n]);
    }
    assert_eq!(usb.len(), 38_400);
    assert_eq!(CODEC.dropped(), 0);
    for sequence in 0..20 {
        let frame = sink.0.pop().unwrap();
        assert_eq!(
            (frame.header.channels, frame.header.sequence),
            (2, sequence)
        );
        assert_eq!(
            u32::from_le_bytes(frame.header.encode()[4..8].try_into().unwrap()),
            48_000
        );
        let start = sequence as usize * 1920;
        assert_eq!(&frame.pcm[..1920], &usb[start..start + 1920]);
    }
    assert!(sink.0.pop().is_none());
    let f = Format {
        configuration: 1,
        control: 0,
        interface: 1,
        alternate: 1,
        terminal: 1,
        endpoint: 1,
        mps: 192,
        interval: 3,
        channels: 2,
        rate: 48_000,
        frequency_control: false,
        synchronization: Synchronization::Adaptive,
        feedback: None,
    };
    let mut pcm = Pcm::new();
    let mut frames = usb.chunks_exact(2);
    let mut bytes = [0; 192];
    let mut played = Vec::new();
    for _ in 0..400 {
        assert_eq!(
            pcm.packet_stereo(f, 0, &mut bytes, &mut || {
                Some(frames.next().map_or([0; 2], |p| [p[0], p[1]]))
            }),
            192
        );
        played.extend(
            bytes
                .chunks_exact(2)
                .map(|p| i16::from_le_bytes(p.try_into().unwrap())),
        );
    }
    assert_eq!(played, usb, "UAC PCM16 L/R order and level must match LAN");
    for (channel, want) in [(0, 1500.0), (1, 1000.0)] {
        let tail: Vec<_> = played[played.len() / 2..]
            .chunks_exact(2)
            .map(|p| p[channel])
            .collect();
        let hz = tail.windows(2).filter(|w| w[0] <= 0 && w[1] > 0).count() as f64 * 48_000.0
            / tail.len() as f64;
        let rms =
            (tail.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
        assert!((hz - want).abs() < 20.0, "channel {channel}: {hz} Hz");
        assert!(
            (3500.0..5000.0).contains(&rms),
            "channel {channel}: {rms} RMS at 128/255"
        );
    }
}
