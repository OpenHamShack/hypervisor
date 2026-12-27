mod support;
use icom_hv_desktop::{
    audio::receive_from,
    audio::{Model, Parser, Shared},
    audio_capture::{Capture, Command, Event, Input},
};
use speaker_wire::{Frame, MAX_PACKET, SAMPLES};
use std::{
    io,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant, SystemTime},
};
#[test]
fn panel_source_meter_and_raw_wav_work_without_an_output_device() {
    let (client, server) = support::control(vec![
        ("info".into(), "ok tag=fake radio=ic9700 lcd=1,1,3 audio_channels=2\n".into()),
        ("info".into(), "ok tag=fake radio=picker lcd=1,1,3 audio_channels=0\n".into()),
    ]);
    assert!(Model::refresh(&client).unwrap().available);
    assert!(!Model::refresh(&client).unwrap().available);
    server.join().unwrap();
    let capture = Capture::default();
    let path =
        std::env::temp_dir().join(format!("ihv-deskpanels-capture-{}.wav", std::process::id()));
    let _ = std::fs::remove_file(&path);
    capture
        .commands
        .send(Command::Record(path.clone()))
        .unwrap();
    assert!(matches!(
        capture.events.recv_timeout(Duration::from_secs(3)).unwrap(),
        Event::Recording(_)
    ));
    let mut f = Frame::EMPTY;
    f.header.channels = 2;
    f.pcm = [-32768; SAMPLES * 2];
    let mut bytes = [0; MAX_PACKET];
    let n = f.encode(&mut bytes);
    let shared = Arc::new(Mutex::new(Shared {
        tap: Some(capture.input.clone()),
        ..Shared::default()
    }));
    let stop = Arc::new(AtomicBool::new(false));
    // Use the production transport/parser/meter/tap, ending after one frame.
    struct Stream {
        bytes: io::Cursor<Vec<u8>>,
        stop: Arc<AtomicBool>,
    }
    impl io::Read for Stream {
        fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
            let n = self.bytes.read(b)?;
            self.stop.store(true, Ordering::Relaxed);
            Ok(n)
        }
    }
    receive_from(shared.clone(), stop.clone(), || {
        Ok(Stream {
            bytes: io::Cursor::new(bytes[..n].to_vec()),
            stop: stop.clone(),
        })
    });
    let s = shared.lock().unwrap();
    assert_eq!(s.peak, 1.0);
    assert_eq!(s.rms, 1.0);
    drop(s);
    let until = Instant::now() + Duration::from_secs(3);
    while std::fs::metadata(&path).unwrap().len() < 44 + (SAMPLES * 4) as u64 {
        assert!(Instant::now() < until);
        std::thread::sleep(Duration::from_millis(2));
    }
    capture.commands.send(Command::Stop).unwrap();
    assert!(matches!(
        capture.events.recv_timeout(Duration::from_secs(3)).unwrap(),
        Event::Saved(_)
    ));
    let wav = std::fs::read(&path).unwrap();
    assert_eq!(&wav[..4], b"RIFF");
    assert_eq!(&wav[8..12], b"WAVE");
    assert_eq!(u16::from_le_bytes(wav[22..24].try_into().unwrap()), 2);
    assert_eq!(u32::from_le_bytes(wav[24..28].try_into().unwrap()), 48000);
    assert_eq!(
        u32::from_le_bytes(wav[40..44].try_into().unwrap()),
        (SAMPLES * 4) as u32
    );
    assert_eq!(&wav[44..48], &[0, 128, 0, 128]);
    capture
        .commands
        .send(Command::Record(path.clone()))
        .unwrap();
    assert!(matches!(
        capture.events.recv_timeout(Duration::from_secs(3)).unwrap(),
        Event::Error(_)
    ));
    assert_eq!(std::fs::read(&path).unwrap(), wav);
    std::fs::remove_file(path).unwrap();
    // Fragmented frames remain valid input to a tap.
    let mut parser = Parser::default();
    let mut count = 0;
    for part in bytes[..n].chunks(17) {
        parser.feed(part, |_| count += 1).unwrap();
    }
    assert_eq!(count, 1);
    let _ = capture.input.try_send(Input::Frame(f, SystemTime::now()));
}

#[test]
fn wav_tap_preserves_missing_packet_time_and_closes_on_reconnect() {
    let capture = Capture::default();
    let path = std::env::temp_dir().join(format!("ihv-deskpanels-gaps-{}.wav", std::process::id()));
    let _ = std::fs::remove_file(&path);
    capture
        .commands
        .send(Command::Record(path.clone()))
        .unwrap();
    assert!(matches!(
        capture.events.recv_timeout(Duration::from_secs(3)).unwrap(),
        Event::Recording(_)
    ));
    let mut f = Frame::EMPTY;
    f.header.sequence = u32::MAX;
    f.pcm.fill(1000);
    capture
        .input
        .send(Input::Frame(f, SystemTime::now()))
        .unwrap();
    f.header.sequence = 1;
    f.pcm.fill(2000);
    capture
        .input
        .send(Input::Frame(f, SystemTime::now()))
        .unwrap();
    capture.input.send(Input::Reset).unwrap();
    assert!(matches!(
        capture.events.recv_timeout(Duration::from_secs(3)).unwrap(),
        Event::Saved(_)
    ));
    let wav = std::fs::read(&path).unwrap();
    assert_eq!(wav.len(), 44 + SAMPLES * 4 * 3);
    assert_eq!(&wav[44..48], &[232, 3, 232, 3]);
    assert!(
        wav[44 + SAMPLES * 4..44 + SAMPLES * 8]
            .iter()
            .all(|b| *b == 0)
    );
    assert_eq!(&wav[44 + SAMPLES * 8..48 + SAMPLES * 8], &[208, 7, 208, 7]);
    std::fs::remove_file(path).unwrap();
}
