mod support;
use icom_hv_desktop::audio::{Jitter, Parser, Shared, receive_from};
use speaker_wire::{Frame, MAX_PACKET, SAMPLES};
use std::{
    io::{self, Read},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
fn frame(seq: u32, channels: u8) -> Frame {
    let mut f = Frame::EMPTY;
    f.header.sequence = seq;
    f.header.channels = channels;
    if channels == 2 {
        for s in f.pcm.chunks_exact_mut(2) {
            s.copy_from_slice(&[12000, -6000]);
        }
    } else {
        f.pcm[..SAMPLES].fill(12000);
    }
    f
}
#[test]
fn parser_handles_every_split_coalescing_and_bad_headers() {
    let f = frame(0xffff_fffe, 2);
    let mut b = [0; MAX_PACKET];
    let n = f.encode(&mut b);
    for split in 0..=n {
        let mut p = Parser::default();
        let mut got = Vec::new();
        p.feed(&b[..split], |f| got.push(f)).unwrap();
        p.feed(&b[split..n], |f| got.push(f)).unwrap();
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].header, f.header);
        assert_eq!(got[0].pcm, f.pcm);
    }
    let mut p = Parser::default();
    let mut count = 0;
    p.feed(&[&b[..n], &b[..n]].concat(), |_| count += 1)
        .unwrap();
    assert_eq!(count, 2);
    for i in [0, 4, 12, 13, 14] {
        let mut bad = b;
        bad[i] = 255;
        assert!(
            Parser::default()
                .feed(&bad, |_| panic!("bad header accepted"))
                .is_err()
        );
    }
}
#[test]
fn jitter_primes_mono_stereo_volume_and_rebuffers_adaptively() {
    let mut j = Jitter::default();
    let mut out = [1; 960];
    for seq in 0..4 {
        j.push(frame(seq, 1));
    }
    j.render(&mut out, 1.0);
    assert!(out.iter().all(|&x| x == 0));
    assert_eq!(j.stats().underruns, 0);
    j.push(frame(4, 1));
    j.render(&mut out, 0.5);
    assert!(out.iter().all(|&x| x == 6000));
    for _ in 0..12 {
        j.render(&mut out, 1.0);
    }
    assert_eq!(j.stats().underruns, 1);
    assert_eq!(j.stats().target_ms, 120);
    j.reset();
    for seq in 0..6 {
        j.push(frame(seq, 2));
    }
    j.render(&mut out, 1.0);
    assert_eq!(&out[..2], &[12000, -6000]);
    j.render(&mut out, 0.0);
    assert!(out.iter().all(|&x| x == 0));
    for seq in 6..256 {
        j.push(frame(seq, 2));
        j.render(&mut out, 1.0);
        j.render(&mut out, 1.0);
    }
    assert_eq!(j.stats().target_ms, 100);
}
#[test]
fn late_lost_bursty_and_wrapping_sequences_stay_bounded() {
    let mut j = Jitter::default();
    j.push(frame(u32::MAX, 2));
    j.push(frame(0, 2));
    j.push(frame(2, 2));
    assert_eq!(j.stats().lost, 1);
    j.push(frame(1, 2));
    assert_eq!(j.stats().late, 1);
    j.push(frame(3, 2));
    let mut out = [0; 960];
    // Gap is represented by 20 ms silence rather than compressing time.
    for _ in 0..4 {
        j.render(&mut out, 1.0);
    }
    j.render(&mut out, 1.0);
    assert!(
        out.iter().filter(|&&x| x == 0).count() >= 940,
        "lost packet becomes silence, allowing clock interpolation"
    );
    for seq in 4..100 {
        j.push(frame(seq, 2));
    }
    assert!(j.stats().queued_ms <= 180);
    assert!(j.stats().trimmed > 0);
    // Huge gaps cannot cause unbounded allocation.
    j.push(frame(1_000_000, 2));
    assert!(j.stats().queued_ms <= 180);
    j.reset();
    j.push(frame(0, 1));
    assert_eq!(j.stats().queued_ms, 20);
}
#[test]
fn fake_server_ring_to_parser_to_playback_reconnects_after_pick() {
    use bcm2710_net::audio::AudioRing;
    use hv_core::pcm::PcmSink;
    // A timed byte pipe supplies exactly Read's stream/timeout/EOF semantics.
    // Ethernet/TCP fragmentation is covered by host/net/tests/audio.rs.
    struct Pipe {
        rx: std::sync::mpsc::Receiver<Vec<u8>>,
        pending: std::io::Cursor<Vec<u8>>,
    }
    impl Read for Pipe {
        fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
            if self.pending.position() as usize == self.pending.get_ref().len() {
                match self.rx.recv_timeout(Duration::from_millis(100)) {
                    Ok(b) => self.pending = std::io::Cursor::new(b),
                    Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                        return Err(io::ErrorKind::TimedOut.into());
                    }
                    Err(_) => return Ok(0),
                }
            }
            self.pending.read(out)
        }
    }
    let (connections, accepts) = std::sync::mpsc::channel();
    let done = Arc::new(AtomicBool::new(false));
    let end = done.clone();
    let (sent, received) = std::sync::mpsc::channel();
    let server = thread::spawn(move || {
        // Two separate runs, sequence restarts and stereo becomes mono.
        for channels in [2, 1] {
            let (bytes, rx) = std::sync::mpsc::channel();
            connections
                .send(Pipe {
                    rx,
                    pending: std::io::Cursor::new(vec![]),
                })
                .unwrap();
            let ring: AudioRing<8> = AudioRing::new();
            ring.configure(channels);
            ring.session(true);
            for seq in 0..5 {
                let f = frame(seq, channels);
                ring.push(&f.pcm[..SAMPLES * channels as usize]);
            }
            while let Some(f) = ring.pop() {
                let mut b = [0; MAX_PACKET];
                let n = f.encode(&mut b);
                for fragment in b[..n].chunks(37) {
                    bytes.send(fragment.to_vec()).unwrap();
                }
            }
            sent.send(channels).unwrap();
            // Keep session live until the fake output has rendered it.
            let until = Instant::now() + Duration::from_secs(3);
            while !end.swap(false, Ordering::Relaxed) {
                assert!(Instant::now() < until);
                thread::sleep(Duration::from_millis(2));
            }
        }
    });
    let shared = Arc::new(Mutex::new(Shared::default()));
    let stop = Arc::new(AtomicBool::new(false));
    let (s, flag) = (shared.clone(), stop.clone());
    let client = thread::spawn(move || {
        receive_from(s, flag, || {
            accepts
                .recv_timeout(Duration::from_millis(100))
                .map_err(|_| io::ErrorKind::TimedOut.into())
        })
    });
    for channels in [2, 1] {
        assert_eq!(
            received.recv_timeout(Duration::from_secs(5)).unwrap(),
            channels
        );
        let until = Instant::now() + Duration::from_secs(2);
        loop {
            if shared.lock().unwrap().jitter.stats().queued_ms >= 100 {
                break;
            }
            assert!(Instant::now() < until);
            thread::sleep(Duration::from_millis(2));
        }
        let mut pcm = [0; 960];
        shared.lock().unwrap().jitter.render(&mut pcm, 1.0);
        assert_eq!(
            &pcm[..2],
            if channels == 2 {
                &[12000, -6000]
            } else {
                &[12000, 12000]
            }
        );
        done.store(true, Ordering::Relaxed);
    }
    stop.store(true, Ordering::Relaxed);
    server.join().unwrap();
    client.join().unwrap();
}

#[test]
fn running_image_advertisement_controls_speaker_and_live_ft8_for_any_radio() {
    use icom_hv_desktop::{audio::{self, Model}, client::Info, ft8};
    // Includes future names: capabilities are independent of model names.
    for radio in ["picker", "ic7300", "ic9700", "ic705", "ic7610", "future"] {
        for (field, expected) in [("audio_channels=1", true), ("audio_channels=2", true),
            ("audio_channels=0", false), ("", false), ("audio_channels=bad", false),
            ("audio_channels=3", false)] {
            let reply = format!("ok tag=test radio={radio} lcd=1,1,3 {field}\n");
            assert_eq!(audio::available(&Info::parse(reply.clone()).unwrap()), expected);
            let (client, server) = support::control(vec![
                ("info".into(), reply.clone()), ("info".into(), reply),
            ]);
            assert_eq!(Model::refresh(&client).unwrap().available, expected);
            assert_eq!(ft8::Model::refresh(&client).unwrap().live_available, expected);
            server.join().unwrap();
        }
    }
}
