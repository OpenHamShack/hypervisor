//! A fake KiwiSDR built from what real ones were seen to do (see the
//! module comment), driven through the public `Source`.
use super::*;
use crate::ws::server;
use crate::{Config as Src, Source};
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc;

const RATE: f64 = 11_998.931_3;

fn msg(s: &mut TcpStream, text: &str) {
    server::send(s, 0x2, format!("MSG {text}").as_bytes()).unwrap();
}

/// I/Q frame: flags, seq, S-meter, GPS, then big-endian pairs.
fn snd(seq: u32, smeter: u16, iq: &[[i16; 2]]) -> Vec<u8> {
    let mut f = b"SND".to_vec();
    f.push(FLAG_IQ);
    f.extend(seq.to_le_bytes());
    f.extend(smeter.to_be_bytes());
    f.extend([0u8; 10]);
    for v in iq {
        f.extend(v[0].to_be_bytes());
        f.extend(v[1].to_be_bytes());
    }
    f
}

enum Script {
    /// Stream a carrier at this absolute frequency; skip sequence `skip`.
    Carrier { hz: f64, skip: Option<u32> },
    Say(&'static str),
}

/// Serves one client; returns every text command it was sent.
fn fake(script: Script) -> (u16, mpsc::Receiver<String>) {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        let req = server::accept(&mut s);
        let _ = tx.send(req.lines().next().unwrap().to_string());
        let _ = tx.send(req.lines().find(|l| l.starts_with("User-Agent")).unwrap_or("").to_string());
        for _ in 0..2 {
            let _ = tx.send(server::recv_text(&mut s).unwrap());
        }
        msg(&mut s, "rx_chans=4");
        msg(&mut s, "chan_no_pwd=0");
        let hz = match script {
            Script::Say(t) => {
                msg(&mut s, t);
                std::thread::sleep(Duration::from_millis(300));
                return;
            }
            Script::Carrier { hz, skip } => (hz, skip),
        };
        msg(&mut s, "badp=0");
        msg(&mut s, &format!("sample_rate={RATE:.6}"));
        msg(&mut s, "audio_init=0 audio_rate=12000");
        let (carrier, skip) = hz;
        let freq = Arc::new(Mutex::new(None::<f64>));
        let mut r = s.try_clone().unwrap();
        let f2 = freq.clone();
        std::thread::spawn(move || {
            while let Ok(t) = server::recv_text(&mut r) {
                if let Some(k) = t.split(' ').find_map(|kv| kv.strip_prefix("freq=")) {
                    *f2.lock().unwrap() = k.parse::<f64>().ok().map(|k| k * 1000.0);
                }
                if tx.send(t).is_err() {
                    break;
                }
            }
        });
        let start = Instant::now();
        let mut k = 0u64;
        for seq in 0u32.. {
            let Some(f) = *freq.lock().unwrap() else {
                std::thread::sleep(Duration::from_millis(5));
                continue;
            };
            let off = carrier - f;
            let iq: Vec<[i16; 2]> = (0..512)
                .map(|n| {
                    let a = std::f64::consts::TAU * off * (k + n) as f64 / RATE;
                    [(8000.0 * a.cos()) as i16, (8000.0 * a.sin()) as i16]
                })
                .collect();
            k += 512;
            if Some(seq) != skip && server::send(&mut s, 0x2, &snd(seq, 476, &iq)).is_err() {
                return;
            }
            let due = Duration::from_secs_f64(k as f64 / RATE / 8.0);
            if let Some(w) = due.checked_sub(start.elapsed()) {
                std::thread::sleep(w);
            }
        }
    });
    (port, rx)
}

fn wait<T>(what: &str, mut f: impl FnMut() -> Option<T>) -> T {
    let end = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(v) = f() {
            return v;
        }
        assert!(Instant::now() < end, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn peak_hz(x: &[[i16; 2]], rate: f64) -> f64 {
    let (mut best, mut at) = (0.0, 0.0);
    for f in (-5_500..=5_500).step_by(50) {
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (k, v) in x.iter().enumerate() {
            let a = -std::f64::consts::TAU * f as f64 * k as f64 / rate;
            re += v[0] as f64 * a.cos() - v[1] as f64 * a.sin();
            im += v[0] as f64 * a.sin() + v[1] as f64 * a.cos();
        }
        if re * re + im * im > best {
            best = re * re + im * im;
            at = f as f64;
        }
    }
    at
}

#[test]
fn snd_frames_decode_as_watched() {
    let f = snd(7, 476, &[[1, -2], [300, -32768]]);
    let s = parse_snd(&f).unwrap();
    assert_eq!((s.flags, s.seq), (FLAG_IQ, 7));
    assert!((s.smeter_dbm + 79.4).abs() < 1e-3);
    assert_eq!(s.iq, vec![[1.0, -2.0], [300.0, -32768.0]]);
}

#[test]
fn waterfall_coordinates_match_the_observed_mw_frame() {
    // Watched: zoom=4 start=314573 put 909 kHz in bin 189 of 1024.
    assert_eq!(waterfall_view(1_500_000.0, 1_875_000.0, 30e6, 14, 1024), (4, 314_573));
    let mut f = b"W/F\x20".to_vec();
    f.extend(314_573u32.to_le_bytes());
    f.extend(4u32.to_le_bytes());
    f.extend([0u8; 4]);
    f.extend([200u8; 1024]);
    let (start, bin, db) = parse_wf(&f, 30e6, 14, 1024).unwrap();
    assert!(((start + 189.0 * bin) - 909_000.0).abs() < bin, "{}", start + 189.0 * bin);
    // byte 200 -> -55 dBFS, plus the waterfall calibration gap.
    assert_eq!((db.len(), db[0]), (1024, -55.0 + WF_CAL_DB));
    // Narrower than the deepest zoom stays at the deepest zoom.
    assert_eq!(waterfall_view(7e6, 100.0, 30e6, 14, 1024).0, 14);
}

#[test]
fn addresses_parse_as_users_type_them() {
    assert_eq!(parse_address("kiwi.example.org:8074").unwrap(), ("kiwi.example.org".into(), 8074));
    assert_eq!(parse_address("http://21804.proxy.kiwisdr.com/").unwrap(), ("21804.proxy.kiwisdr.com".into(), 8073));
    assert!(parse_address("my kiwi").is_err());
}

#[test]
fn identifies_itself_asks_for_iq_and_delivers_the_carrier_at_its_offset() {
    let (port, cmds) = fake(Script::Carrier { hz: 909_000.0, skip: Some(70) });
    let mut cfg = Config::new("127.0.0.1", port);
    cfg.start_hz = 910_000;
    cfg.name = "Test Kiwi".into();
    let mut src = Source::start(Src::Kiwi(cfg), 12_000);
    let mut got = Vec::new();
    let mut buf = [[0i16; 2]; 2048];
    let mut gap = 0;
    wait("12 000 samples", || {
        while let Some(c) = src.read(&mut buf) {
            assert_eq!((c.centre_hz, c.rate), (910_000, 12_000));
            gap += c.gap;
            got.extend_from_slice(&buf[..c.len]);
        }
        (got.len() > 18_000 && gap > 0).then_some(())
    });
    let st = src.status();
    assert_eq!((st.state, st.message.as_str()), (State::Streaming, "Listening to Test Kiwi"));
    assert!((st.signal_dbm.unwrap() + 79.4).abs() < 0.01);
    assert_eq!(st.range_hz, Some((0, 30_000_000)));
    assert_eq!(peak_hz(&got[1_000..9_000], 12_000.0), -1_000.0);
    assert!((500..=530).contains(&gap), "one skipped 512-sample frame, at 12 000: {gap}");

    src.tune(911_000);
    wait("the retune", || loop {
        match src.read(&mut buf) {
            Some(c) if c.centre_hz == 911_000 => break Some(()),
            Some(_) => continue,
            None => break None,
        }
    });
    let mut after = Vec::new();
    wait("samples after the retune", || {
        while let Some(c) = src.read(&mut buf) {
            after.extend_from_slice(&buf[..c.len]);
        }
        (after.len() > 9_000).then_some(())
    });
    assert_eq!(peak_hz(&after[500..8_500], 12_000.0), -2_000.0);
    src.stop();

    let sent: Vec<String> = cmds.try_iter().collect();
    assert!(sent[0].starts_with("GET /") && sent[0].ends_with("/SND HTTP/1.1"), "{}", sent[0]);
    assert!(sent[1].starts_with("User-Agent: OpenHamShack-Emulator/"));
    assert_eq!(sent[2], "SET auth t=kiwi p=");
    assert_eq!(sent[3], "SET ident_user=OpenHamShack%20emulator");
    assert!(sent.contains(&"SET mod=iq low_cut=-5300 high_cut=5300 freq=910.000".to_string()), "{sent:?}");
    assert!(sent.contains(&"SET compression=0".to_string()));
    assert!(sent.iter().any(|s| s.ends_with("freq=911.000")));
    assert!(sent.iter().any(|s| s.starts_with("SET agc=0 ") && s.ends_with("manGain=50")));
}

#[test]
fn a_refused_password_stops_instead_of_retrying() {
    let (port, _) = fake(Script::Say("badp=1"));
    let src = Source::start(Src::Kiwi(Config::new("127.0.0.1", port)), 12_000);
    let st = wait("failure", || {
        let s = src.status();
        (s.state == State::Failed).then_some(s)
    });
    assert_eq!(st.message, format!("127.0.0.1:{port} needs a password"));
}

#[test]
fn a_full_receiver_waits_at_least_a_minute() {
    let (port, _) = fake(Script::Say("too_busy=4"));
    let mut src = Source::start(Src::Kiwi(Config::new("127.0.0.1", port)), 12_000);
    let st = wait("waiting", || {
        let s = src.status();
        (s.state == State::Waiting && s.retry_in.is_some()).then_some(s)
    });
    assert_eq!(st.message, format!("All 4 channels on 127.0.0.1:{port} are in use"));
    assert!(st.retry_in.unwrap() > Duration::from_secs(50));
    src.stop();
}

#[test]
fn tuning_above_30_mhz_is_refused_in_words() {
    let (port, _) = fake(Script::Carrier { hz: 7_000_000.0, skip: None });
    let mut src = Source::start(Src::Kiwi(Config::new("127.0.0.1", port)), 12_000);
    let mut buf = [[0i16; 2]; 512];
    wait("streaming", || src.read(&mut buf).map(|_| ()));
    src.tune(50_313_000);
    let st = wait("refusal", || {
        let s = src.status();
        s.message.contains("outside").then_some(s)
    });
    assert_eq!(st.message, "50.313 MHz is outside this KiwiSDR's 0-30 MHz");
    assert_eq!(st.centre_hz, Some(7_100_000));
}
