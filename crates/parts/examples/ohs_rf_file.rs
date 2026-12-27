//! Original host file receiver. Hardware ABI tuning arrives on the RF return
//! stream; the existing Chain generates A/F/L/S frames. No CI-V or external engine.
use parts::{
    iq::{Chain, IfFilter, Mode, ScopeConfig, Tuning},
    rflink::RfSink,
};
use std::{
    env,
    error::Error,
    fs,
    io::{Read, Write},
    net::TcpStream,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Update {
    rx: usize,
    hz: i64,
    mode: u8,
    centre: i64,
    span: u32,
    avg: u8,
    rows: u32,
}
#[derive(Clone, Copy)]
enum Control { Tune(Update), Filter(usize, u32), Pace(u64, u64) }
fn control(line: &str) -> Option<Control> {
    let w: Vec<_> = line.split_whitespace().collect();
    if w.len() == 3 && w[0] == "pace" {
        return Some(Control::Pace(w[1].parse().ok()?, w[2].parse().ok()?));
    }
    if w.len() == 3 && w[0] == "if-filter" {
        let rx = w[1].parse::<usize>().ok()?;
        let hz = w[2].parse::<u32>().ok()?;
        return (rx < 2 && hz <= 21_000).then_some(Control::Filter(rx, hz));
    }
    update(line).map(Control::Tune)
}
fn update(line: &str) -> Option<Update> {
    let words: Vec<_> = line.split_whitespace().collect();
    if words.len() != 8 || words[0] != "tune" {
        return None;
    }
    let u = Update {
        rx: words[1].parse().ok()?,
        hz: words[2].parse().ok()?,
        mode: words[3].parse().ok()?,
        centre: words[4].parse().ok()?,
        span: words[5].parse().ok()?,
        avg: words[6].parse().ok()?,
        rows: words[7].parse().ok()?,
    };
    (u.rx < 2
        && (0..=u32::MAX as i64).contains(&u.hz)
        && (0..=u32::MAX as i64).contains(&u.centre)
        && u.span > 0
        && u.avg <= 3
        // 29: the fastest cadence a real IC-9700's scope runs (speed 0).
        && u.rows <= 30)
        .then_some(u)
}
#[path = "support/rf_frames.rs"]
mod rf_frames;
use rf_frames::Frames;
#[path = "support/file_pace.rs"]
mod file_pace;
#[derive(Default)]
struct Receiver {
    widths: [u32; 2],
    settings: [Option<Update>; 2],
    fresh: [Option<Instant>; 2],
    pace: file_pace::FilePace,
}
impl Receiver {
    fn apply(&mut self, c: Control, paced: bool) -> Result<(), Box<dyn Error>> {
        match c {
            Control::Filter(rx, hz) => self.widths[rx] = hz,
            Control::Tune(u) => { self.fresh[u.rx] = Some(Instant::now()); self.settings[u.rx] = Some(u); }
            Control::Pace(bytes, ns) if paced => self.pace.acknowledge(bytes, ns)?,
            Control::Pace(..) => {},
        }
        Ok(())
    }
    fn wait(&mut self, recv: &mpsc::Receiver<Control>, paced: bool) -> Result<(), Box<dyn Error>> {
        match recv.recv_timeout(Duration::from_millis(100)) {
            Ok(c) => self.apply(c, paced)?,
            Err(mpsc::RecvTimeoutError::Timeout) => {}, // a paused QEMU is fine
            Err(mpsc::RecvTimeoutError::Disconnected) => return Err("RF serial stream closed".into()),
        }
        Ok(())
    }
}
fn receiver_mask(name: &str) -> Result<[bool; 2], &'static str> {
    match name {
        "main" => Ok([true, false]),
        "sub" => Ok([false, true]),
        "both" => Ok([true, true]),
        _ => Err("--receivers expects main, sub or both"),
    }
}
fn run() -> Result<(), Box<dyn Error>> {
    let mut args: Vec<_> = env::args().skip(1).collect();
    // A file is a source for MAIN unless explicitly connected to SUB.
    // With `both`, each receiver still has its own dial, filter and Chain.
    let selected = if let Some(i) = args.iter().position(|s| s == "--receivers") {
        if i + 1 == args.len() { return Err("missing --receivers value".into()); }
        let mask = receiver_mask(&args[i + 1])?;
        args.drain(i..i + 2);
        mask
    } else { [true, false] };
    let paced = args.last().is_some_and(|s| s == "--qemu-pace");
    if paced { args.pop(); }
    if !(4..=5).contains(&args.len()) {
        return Err("ohs_rf_file IQ.ci16 RATE CENTRE HOST:PORT [SECONDS] [--qemu-pace] [--receivers main|sub|both]".into());
    }
    let rate: u32 = args[1].parse()?;
    let centre: i64 = args[2].parse()?;
    let seconds: Option<f64> = args.get(4).map(|x| x.parse()).transpose()?;
    if !(8_000..=200_000).contains(&rate)
        || !(1..=u32::MAX as i64).contains(&centre)
        || seconds.is_some_and(|s| !s.is_finite() || s <= 0.)
    {
        return Err("invalid source rate/centre/duration".into());
    }
    let len = fs::metadata(&args[0])?.len();
    if len == 0 || len % 4 != 0 || len > 128_000_000 {
        return Err("expected 1..32M whole ci16 I/Q samples".into());
    }
    let raw = fs::read(&args[0])?;
    let samples: Vec<[i32; 2]> = raw
        .chunks_exact(4)
        .map(|b| {
            [
                i16::from_le_bytes([b[0], b[1]]) as i32,
                i16::from_le_bytes([b[2], b[3]]) as i32,
            ]
        })
        .collect();
    let mut socket = TcpStream::connect(&args[3])?;
    socket.set_nodelay(true)?;
    // Files are lossless. Backpressure can wait indefinitely, including
    // with a stopped QEMU; transport EOF/errors still end the session.
    socket.set_write_timeout(None)?;
    let mut input = socket.try_clone()?;
    let (send, recv) = mpsc::sync_channel(16);
    thread::spawn(move || {
        let mut line = Vec::new();
        let mut overflow = false;
        let mut buf = [0; 256];
        loop {
            let n = match input.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => n,
            };
            for &b in &buf[..n] {
                if b == b'\n' {
                    if !overflow {
                        if let Ok(s) = std::str::from_utf8(&line) {
                            if let Some(u) = control(s) {
                                if send.send(u).is_err() {
                                    return;
                                }
                            }
                        }
                    }
                    line.clear();
                    overflow = false;
                } else if line.len() < 255 {
                    line.push(b);
                } else {
                    overflow = true;
                }
            }
        }
    });
    let mut chains: [Chain<2048, 1024>; 2] = std::array::from_fn(|_| Chain::new(rate, centre));
    // This feeds the IC-9700 OHS guest: the 9700's rate-invariant units and
    // DC-coupled FM discriminator, which its DX_FMT (SSIF5) carries,
    // low-passed and scaled, with a documented Hz-per-LSB law
    // (notes/ic9700-dxfmt.md, "hv model").
    for chain in &mut chains { chain.set_ic9700_demodulation(true); }
    let mut receiver = Receiver::default();
    let mut active = [false; 2];
    let start = Instant::now();
    let mut elapsed = Duration::ZERO;
    let mut at = 0;
    let mut deadline = Instant::now();
    let mut report = Instant::now();
    loop {
        loop {
            match recv.try_recv() {
                Ok(c) => receiver.apply(c, paced)?,
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    return Err("RF serial stream closed".into());
                }
            }
        }
        if paced && !receiver.pace.time_ready(elapsed.as_nanos() as u64) {
            receiver.wait(&recv, paced)?;
            continue;
        }
        let n = (rate as usize / 100).min(samples.len() - at); // <=10 ms per pass
        let mut bytes = Vec::new();
        for rx in 0..2 {
            let enabled = selected[rx] && receiver.settings[rx].is_some_and(|u| u.hz != 0)
                && (paced || receiver.fresh[rx].is_some_and(|t| t.elapsed() < Duration::from_secs(3)));
            let mut frames = Frames {
                rx: rx as u8,
                rows: false,
                bytes: Vec::new(),
            };
            if enabled {
                let u = receiver.settings[rx].unwrap();
                let mut scope = ScopeConfig::new(u.centre, u.span);
                scope.average_shift = u.avg;
                scope.rows_per_second = u.rows.max(1);
                scope.floor_dbfs10 = -1100;
                scope.ceiling_dbfs10 = -300;
                frames.rows = u.rows > 0;
                if !active[rx] {
                    chains[rx].reset();
                }
                chains[rx].configure(Tuning {
                    hz: u.hz,
                    mode: Mode::civ(u.mode),
                    scope,
                });
                chains[rx].set_if_filter(Some(IfFilter::modelled(Mode::civ(u.mode), receiver.widths[rx])));
                chains[rx].process(&samples[at..at + n], &mut frames);
            } else if active[rx] {
                frames.off();
            }
            active[rx] = enabled;
            bytes.extend_from_slice(&frames.bytes);
        }
        if paced {
            if bytes.len() as u64 > file_pace::WINDOW { return Err("RF block exceeds pacing window".into()); }
            while !receiver.pace.room(bytes.len()) { receiver.wait(&recv, paced)?; }
        }
        socket.write_all(&bytes)?;
        receiver.pace.sent(bytes.len());
        if paced && report.elapsed() >= Duration::from_secs(5) {
            eprintln!("pace wall_s={:.3} sent={} consumed={} pending={} max_pending={} source_s={:.3}",
                start.elapsed().as_secs_f64(), receiver.pace.sent, receiver.pace.consumed,
                receiver.pace.sent - receiver.pace.consumed, receiver.pace.max_pending, elapsed.as_secs_f64());
            report = Instant::now();
        }
        at += n;
        if at == samples.len() {
            at = 0;
            for chain in &mut chains {
                chain.reset();
            }
        }
        elapsed += Duration::from_secs_f64(n as f64 / rate as f64);
        if seconds.is_some_and(|s| elapsed.as_secs_f64() >= s) {
            break;
        }
        if !paced {
            // Resume at normal speed after a blocked write, without a
            // catch-up burst for the time spent waiting on the receiver.
            deadline = (deadline + Duration::from_secs_f64(n as f64 / rate as f64)).max(Instant::now());
            if let Some(wait) = deadline.checked_duration_since(Instant::now()) { thread::sleep(wait); }
        }
    }
    for rx in 0..2 {
        socket.write_all(&[b'R', b'F', b'O', rx, 0, 0, 0, 0])?;
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("ohs_rf_file: {e}");
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sources_are_explicit_per_receiver() {
        assert_eq!(receiver_mask("main"), Ok([true, false]));
        assert_eq!(receiver_mask("sub"), Ok([false, true]));
        assert_eq!(receiver_mask("both"), Ok([true, true]));
        assert!(receiver_mask("2").is_err());
    }
    #[test]
    fn additive_if_filter_line_preserves_legacy_tuning() {
        assert!(matches!(control("if-filter 0 10000"), Some(Control::Filter(0, 10000))));
        assert!(matches!(control("if-filter 1 2400"), Some(Control::Filter(1, 2400))));
        assert!(matches!(control("tune 1 433500000 1 433500000 50000 2 25"), Some(Control::Tune(_))));
        for line in ["if-filter 2 2400", "if-filter 0 21001", "if-filter 0 -1", "if-filter 0 2400 trailing"] {
            assert!(control(line).is_none(), "{line}");
        }
    }
    #[test]
    fn tuning_rejects_malformed_or_unsafe_fields() {
        assert!(update("tune 0 145500000 5 145500000 1000000 0 25").is_some());
        assert_eq!(
            update("tune 1 433500000 5 433500000 50000 2 25")
                .unwrap()
                .rx,
            1
        );
        for s in [
            "tune 2 1 5 1 50000 0 25",
            "tune 0 -1 5 1 50000 0 25",
            "tune 0 1 5 1 0 0 25",
            "tune 0 1 5 1 50000 255 25",
            "status listening=1 scope=2",
            "tune 0 1 5 1 50000 0 25 trailing",
        ] {
            assert!(update(s).is_none(), "{s}");
        }
    }
}
