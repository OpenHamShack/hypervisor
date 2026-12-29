//! Checks against real receivers and files, run by hand:
//!
//! ```text
//! cargo test -p sdrsrc --release --test live -- --ignored --nocapture
//! ```
//!
//! Each reads its target from the environment and says so when it is not
//! set, so none of them assumes where the person running it lives:
//! - `SDRSRC_KIWI=host:port`, `SDRSRC_KIWI_CARRIER_HZ` (a broadcast
//!   carrier that receiver hears; the source is tuned 1 kHz above it);
//! - `SDRSRC_LOCATOR` (for the directory's nearest five; unset = the
//!   whole world by free channels);
//! - `SDRSRC_RTL_TCP=host:port`, `SDRSRC_RTL_HZ`;
//! - `SDRSRC_WAV=path` (an I/Q recording with a known centre).
//!
//! Be brief with public KiwiSDRs: each test holds one channel for seconds.

use sdrsrc::kiwi::{self, directory};
use sdrsrc::{Config, Source, State, geo, rtltcp, wav};
use std::time::{Duration, Instant};

fn env(k: &str) -> Option<String> {
    std::env::var(k).ok().filter(|v| !v.is_empty())
}

/// Collect `n` samples (or give up after `limit`), printing status changes.
fn collect(src: &mut Source, n: usize, limit: Duration) -> (Vec<[i16; 2]>, Option<sdrsrc::Chunk>) {
    let mut out = Vec::new();
    let mut buf = [[0i16; 2]; 4096];
    let mut last = None;
    let mut said = String::new();
    let end = Instant::now() + limit;
    while out.len() < n && Instant::now() < end {
        let s = src.status();
        if s.message != said {
            println!("  [{:?}] {}", s.state, s.message);
            said = s.message;
        }
        match src.read(&mut buf) {
            Some(c) => {
                out.extend_from_slice(&buf[..c.len]);
                last = Some(c);
            }
            None => std::thread::sleep(Duration::from_millis(10)),
        }
    }
    (out, last)
}

/// Power spectrum by direct correlation, step `step` Hz over +/-`span`.
fn spectrum(x: &[[i16; 2]], rate: f64, span: i64, step: i64) -> Vec<(i64, f64)> {
    (-span..=span)
        .step_by(step as usize)
        .map(|f| {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (k, v) in x.iter().enumerate() {
                let a = -std::f64::consts::TAU * f as f64 * k as f64 / rate;
                let (s, c) = a.sin_cos();
                re += v[0] as f64 * c - v[1] as f64 * s;
                im += v[0] as f64 * s + v[1] as f64 * c;
            }
            (f, 10.0 * ((re * re + im * im) / (x.len() as f64).powi(2)).max(1e-12).log10())
        })
        .collect()
}

fn median(v: &[(i64, f64)]) -> f64 {
    let mut d: Vec<f64> = v.iter().map(|p| p.1).collect();
    d.sort_by(f64::total_cmp);
    d[d.len() / 2]
}

#[test]
#[ignore = "fetches the real public KiwiSDR list"]
fn live_directory_parses_and_sorts() {
    let home = env("SDRSRC_LOCATOR").and_then(|l| geo::place(&l));
    let d = directory::fetch_from(directory::URL, None).expect("fetch");
    let mut e = d.entries.clone();
    directory::sort(&mut e, home);
    println!("{} receivers parsed, {} skipped", e.len(), d.skipped);
    for r in geo::Region::ALL {
        println!("  {:14} {}", r.name(), directory::filter(&e, Some(r), "", None, false).len());
    }
    println!("  full: {}", e.iter().filter(|x| x.full()).count());
    for x in e.iter().take(5) {
        println!(
            "  {:>7} {}:{} users {}/{} snr {:?} - {} ({})",
            x.distance_km.map(|d| format!("{d:.0} km")).unwrap_or_default(),
            x.host, x.port, x.users, x.users_max, x.snr, x.name, x.location
        );
    }
    assert!(e.len() > 100, "the public list usually has several hundred");
}

#[test]
#[ignore = "connects to a public KiwiSDR for about 10 seconds"]
fn live_kiwi_hears_a_carrier_at_its_offset() {
    let (Some(addr), Some(carrier)) = (env("SDRSRC_KIWI"), env("SDRSRC_KIWI_CARRIER_HZ")) else {
        println!("set SDRSRC_KIWI=host:port and SDRSRC_KIWI_CARRIER_HZ to run this");
        return;
    };
    let carrier: i64 = carrier.parse().unwrap();
    let (host, port) = kiwi::parse_address(&addr).unwrap();
    let mut cfg = kiwi::Config::new(&host, port);
    cfg.start_hz = carrier + 1_000;
    let mut src = Source::start(Config::Kiwi(cfg), 12_000);
    let (x, last) = collect(&mut src, 12_000 * 6, Duration::from_secs(30));
    let st = src.status();
    src.stop();
    println!("  native rate {:?}, S-meter {:?} dBm, dropped {}", st.native_rate, st.signal_dbm, st.dropped);
    assert_eq!(st.state, State::Streaming, "{}", st.message);
    let c = last.unwrap();
    assert_eq!((c.centre_hz, c.rate), (carrier + 1_000, 12_000));
    let s = spectrum(&x[x.len() - 24_000..], 12_000.0, 5_000, 50);
    let (f, p) = s.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
    println!("  strongest {f:+} Hz, {:.1} dB over the median", p - median(&s));
    assert_eq!(f, -1_000, "the carrier sits 1 kHz below the centre");
    assert!(p - median(&s) > 20.0);
}

#[test]
#[ignore = "needs an rtl_tcp server"]
fn live_rtl_tcp_streams() {
    let Some(addr) = env("SDRSRC_RTL_TCP") else {
        println!("set SDRSRC_RTL_TCP=host:port to run this");
        return;
    };
    let hz = env("SDRSRC_RTL_HZ").and_then(|v| v.parse().ok()).unwrap_or(100_000_000);
    let cfg = rtltcp::Config { address: addr, start_hz: hz, ..rtltcp::Config::default() };
    let mut src = Source::start(Config::RtlTcp(cfg), 192_000);
    let (x, _) = collect(&mut src, 192_000 * 3, Duration::from_secs(20));
    let st = src.status();
    println!("  {:?} {:?} received {} dropped {}", st.state, st.facts, st.received, st.dropped);
    assert_eq!(st.state, State::Streaming, "{}", st.message);
    assert!(x.len() >= 192_000 * 3);
}

#[test]
#[ignore = "needs an I/Q recording"]
fn live_recording_plays_with_its_centre() {
    let Some(path) = env("SDRSRC_WAV") else {
        println!("set SDRSRC_WAV=path to run this");
        return;
    };
    let (_, info) = wav::probe(path.as_ref()).unwrap();
    println!("  {info:?}");
    let rate = sdrsrc::radio_rate(info.rate);
    let cfg = wav::Config { path: path.into(), centre_hz: None, looped: true, pace: wav::Pace::Emulator };
    let mut src = Source::start(Config::Wav(cfg), rate);
    let (x, last) = collect(&mut src, rate as usize * 4, Duration::from_secs(20));
    let st = src.status();
    for (k, v) in &st.facts {
        println!("  {k}: {v}");
    }
    let c = last.unwrap();
    assert_eq!((c.centre_hz, c.rate), (info.centre_hz.unwrap(), rate));
    assert_eq!(st.dropped, 0, "the emulator's pace loses nothing");
    let half = (rate / 2) as i64 * 9 / 10;
    let s = spectrum(&x[..rate as usize * 2], rate as f64, half / 100 * 100, 100);
    let mut top = s.clone();
    top.sort_by(|a, b| b.1.total_cmp(&a.1));
    println!("  strongest offsets: {:?}", top.iter().take(6).map(|p| (p.0, (p.1 - median(&s)) as i32)).collect::<Vec<_>>());
}

#[test]
#[ignore = "connects to a public KiwiSDR's waterfall for a few seconds"]
fn live_kiwi_waterfall_puts_the_carrier_in_its_bin() {
    let (Some(addr), Some(carrier)) = (env("SDRSRC_KIWI"), env("SDRSRC_KIWI_CARRIER_HZ")) else {
        println!("set SDRSRC_KIWI=host:port and SDRSRC_KIWI_CARRIER_HZ to run this");
        return;
    };
    let carrier: f64 = carrier.parse().unwrap();
    let (host, port) = kiwi::parse_address(&addr).unwrap();
    // A span ~1.9 MHz wide with the carrier off-centre.
    let mut wf = kiwi::Waterfall::start(&kiwi::Config::new(&host, port), carrier + 400_000.0, 1_800_000.0);
    let end = Instant::now() + Duration::from_secs(20);
    let mut rows = Vec::new();
    while rows.len() < 20 && Instant::now() < end {
        if let Some(r) = wf.latest() {
            if rows.last().is_none_or(|l: &kiwi::Row| l.seq != r.seq) {
                rows.push(r);
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let status = wf.status();
    wf.stop();
    assert!(!rows.is_empty(), "no rows: {status}");
    let r = rows.last().unwrap();
    let n = r.db.len();
    let mean: Vec<f32> = (0..n).map(|i| rows.iter().map(|r| r.db[i]).sum::<f32>() / rows.len() as f32).collect();
    let k = ((carrier - r.start_hz) / r.bin_hz) as usize;
    let near = mean[k.saturating_sub(1)..(k + 2).min(n)].iter().copied().fold(f32::MIN, f32::max);
    let mut sorted = mean.clone();
    sorted.sort_by(f32::total_cmp);
    println!("  start {:.1} kHz, bin {:.1} Hz, {} rows; carrier bin {k}: {near:.0} dB, median {:.0}", r.start_hz / 1e3, r.bin_hz, rows.len(), sorted[n / 2]);
    assert!(near - sorted[n / 2] > 15.0);
}
