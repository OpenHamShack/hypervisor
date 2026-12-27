//! Receive-only TCP speaker playback. Network and device work run off the UI.
use speaker_wire::{Frame, HEADER, Header, MAX_PACKET, RATE, SAMPLES};
use std::{
    collections::VecDeque,
    io::{self, Read},
    net::{SocketAddr, TcpStream},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU32, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

/// Bounded incremental parser: handles fragmented/coalesced TCP reads without
/// losing a partial header/payload on a read timeout. Bad headers end a session.
pub struct Parser {
    bytes: [u8; MAX_PACKET],
    used: usize,
    want: usize,
}
impl Default for Parser {
    fn default() -> Self {
        Self {
            bytes: [0; MAX_PACKET],
            used: 0,
            want: HEADER,
        }
    }
}
impl Parser {
    pub fn feed(&mut self, mut input: &[u8], mut receive: impl FnMut(Frame)) -> io::Result<()> {
        while !input.is_empty() {
            let n = (self.want - self.used).min(input.len());
            self.bytes[self.used..self.used + n].copy_from_slice(&input[..n]);
            self.used += n;
            input = &input[n..];
            if self.used != self.want {
                continue;
            }
            let h = Header::parse(self.bytes[..HEADER].try_into().unwrap()).ok_or_else(|| {
                io::Error::new(io::ErrorKind::InvalidData, "unsupported speaker frame")
            })?;
            if self.want == HEADER {
                self.want += h.pcm_bytes();
                continue;
            }
            let mut f = Frame::EMPTY;
            f.header = h;
            for (s, b) in f
                .pcm
                .iter_mut()
                .zip(self.bytes[HEADER..self.want].chunks_exact(2))
            {
                *s = i16::from_le_bytes([b[0], b[1]]);
            }
            receive(f);
            self.used = 0;
            self.want = HEADER;
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Default, Debug)]
pub struct Stats {
    pub queued_ms: usize,
    pub target_ms: usize,
    pub underruns: u64,
    pub lost: u64,
    pub late: u64,
    pub trimmed: u64,
}
pub struct Jitter {
    samples: VecDeque<[i16; 2]>,
    expected: Option<u32>,
    buffering: bool,
    stable: usize,
    stats: Stats,
}
impl Default for Jitter {
    fn default() -> Self {
        Self {
            samples: VecDeque::with_capacity(48 * 340),
            expected: None,
            buffering: true,
            stable: 0,
            stats: Stats {
                target_ms: 100,
                ..Stats::default()
            },
        }
    }
}
impl Jitter {
    pub fn reset(&mut self) {
        self.samples.clear();
        self.expected = None;
        self.buffering = true;
        self.stable = 0;
    }
    pub fn push(&mut self, frame: Frame) {
        if let Some(want) = self.expected {
            let gap = frame.header.sequence.wrapping_sub(want) as i32;
            if gap < 0 {
                self.stats.late += 1;
                return;
            }
            self.stats.lost += gap as u64;
            if gap > 10 {
                self.samples.clear();
                self.buffering = true;
            } else {
                for _ in 0..gap as usize * SAMPLES {
                    self.samples.push_back([0; 2]);
                }
            }
        }
        self.expected = Some(frame.header.sequence.wrapping_add(1));
        for i in 0..SAMPLES {
            self.samples.push_back(if frame.header.channels == 1 {
                [frame.pcm[i]; 2]
            } else {
                [frame.pcm[2 * i], frame.pcm[2 * i + 1]]
            });
        }
        // TCP bursts must not turn a Wi-Fi stall into seconds of latency.
        let max = (self.stats.target_ms + 80) * 48;
        if self.samples.len() > max {
            let trim = self.samples.len() - self.stats.target_ms * 48;
            self.samples.drain(..trim);
            self.stats.trimmed += trim as u64;
        }
        self.stable += 1;
        if self.stable >= 250 && self.stats.target_ms > 100 {
            self.stats.target_ms -= 20;
            self.stable = 0;
        }
    }
    pub fn render(&mut self, out: &mut [i16], volume: f32) {
        out.fill(0);
        if self.buffering {
            if self.samples.len() < self.stats.target_ms * 48 {
                return;
            }
            self.buffering = false;
        }
        let frames = out.len() / 2;
        if self.samples.len() < frames {
            self.stats.underruns += 1;
            self.stats.target_ms = (self.stats.target_ms + 20).min(240);
            self.stable = 0;
            self.buffering = true;
            self.samples.clear();
            return;
        }
        // Small clock correction by linear interpolation, at most 0.5%,
        // keeps independent guest/device clocks from building latency.
        let target = self.stats.target_ms * 48;
        let consume = if self.samples.len() > target + 960 {
            frames + 2
        } else if self.samples.len() + 960 < target {
            frames.saturating_sub(2)
        } else {
            frames
        };
        if self.samples.len() < consume {
            return;
        }
        for (i, dst) in out.chunks_exact_mut(2).enumerate() {
            let pos = i as f32 * consume as f32 / frames as f32;
            let a = pos as usize;
            let frac = pos.fract();
            let x = self.samples[a];
            let y = self.samples.get(a + 1).copied().unwrap_or(x);
            for ch in 0..2 {
                dst[ch] = ((x[ch] as f32 + (y[ch] as f32 - x[ch] as f32) * frac)
                    * volume.clamp(0.0, 1.0)) as i16;
            }
        }
        self.samples.drain(..consume);
    }
    pub fn stats(&self) -> Stats {
        Stats {
            queued_ms: self.samples.len() * 1000 / RATE as usize,
            ..self.stats
        }
    }
}
#[derive(Default)]
pub struct Shared {
    pub jitter: Jitter,
    pub status: String,
    pub device_underruns: u64,
    pub output_error: String,
    pub peak: f32,
    pub rms: f32,
    pub last_frame: Option<Instant>,
    pub capture_drops: u64,
    pub tap: Option<std::sync::mpsc::SyncSender<crate::audio_capture::Input>>,
}
pub struct Session {
    stop: Arc<AtomicBool>,
    pub shared: Arc<Mutex<Shared>>,
    pub volume: Arc<AtomicU32>,
    pub monitor: Arc<AtomicBool>,
}
impl Session {
    pub fn start(addr: SocketAddr, device: String, volume: f32) -> Self {
        Self::with_tap(addr, device, volume, true, None)
    }
    pub fn with_tap(
        addr: SocketAddr,
        device: String,
        volume: f32,
        monitor: bool,
        tap: Option<std::sync::mpsc::SyncSender<crate::audio_capture::Input>>,
    ) -> Self {
        let shared = Arc::new(Mutex::new(Shared {
            tap,
            ..Shared::default()
        }));
        let monitoring = Arc::new(AtomicBool::new(monitor));
        let stop = Arc::new(AtomicBool::new(false));
        let gain = Arc::new(AtomicU32::new(volume.to_bits()));
        let (s, end) = (shared.clone(), stop.clone());
        thread::spawn(move || receive(addr, s, end));
        let (s, end, v, play) = (
            shared.clone(),
            stop.clone(),
            gain.clone(),
            monitoring.clone(),
        );
        thread::spawn(move || {
            let mut output: Option<speaker_output::Output> = None;
            while !end.load(Ordering::Relaxed) {
                if !play.load(Ordering::Relaxed) {
                    output = None;
                    thread::sleep(Duration::from_millis(20));
                    continue;
                }
                if output.is_none() {
                    match speaker_output::Output::open(&device) {
                        Ok(device) => {
                            output = Some(device);
                            s.lock().unwrap().output_error.clear();
                        }
                        Err(e) => {
                            s.lock().unwrap().output_error = format!("Output: {e}");
                            play.store(false, Ordering::Relaxed);
                            continue;
                        }
                    }
                }
                let mut pcm = [0i16; 960];
                s.lock()
                    .unwrap()
                    .jitter
                    .render(&mut pcm, f32::from_bits(v.load(Ordering::Relaxed)));
                if let Some(device) = &mut output {
                    if let Err(e) = device.write(&pcm) {
                        s.lock().unwrap().output_error = format!("Output: {e}");
                        play.store(false, Ordering::Relaxed);
                        output = None;
                    } else {
                        s.lock().unwrap().device_underruns = device.underruns();
                    }
                }
            }
        });
        Self {
            stop,
            shared,
            volume: gain,
            monitor: monitoring,
        }
    }
}
impl Drop for Session {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Same network worker used by playback and the fake-server test. Cancellation
/// and complete-frame timeout also handle an image that sends no PCM.
pub fn receive(addr: SocketAddr, shared: Arc<Mutex<Shared>>, stop: Arc<AtomicBool>) {
    receive_from(shared, stop, || {
        let stream = TcpStream::connect_timeout(&addr, Duration::from_millis(500))?;
        stream.set_read_timeout(Some(Duration::from_millis(100)))?;
        Ok(stream)
    });
}

/// Transport seam for a deterministic fake server on hosts that disallow
/// loopback sockets. The production reconnect/parser/buffer path is shared.
pub fn receive_from<R: Read>(
    shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    mut connect: impl FnMut() -> io::Result<R>,
) {
    while !stop.load(Ordering::Relaxed) {
        let result = (|| -> io::Result<()> {
            shared.lock().unwrap().status = "Connecting audio…".into();
            let mut stream = connect()?;
            let mut parser = Parser::default();
            let mut buf = [0; 8192];
            {
                let mut state = shared.lock().unwrap();
                state.jitter.reset();
                if let Some(tap) = &state.tap {
                    let _ = tap.try_send(crate::audio_capture::Input::Reset);
                }
            }
            let mut last = Instant::now();
            while !stop.load(Ordering::Relaxed) {
                match stream.read(&mut buf) {
                    Ok(0) => {
                        return Err(io::Error::new(
                            io::ErrorKind::UnexpectedEof,
                            "audio stream closed",
                        ));
                    }
                    Ok(n) => parser.feed(&buf[..n], |f| {
                        let mut state = shared.lock().unwrap();
                        let pcm = &f.pcm[..SAMPLES * f.header.channels as usize];
                        state.peak = pcm
                            .iter()
                            .map(|s| s.unsigned_abs() as f32 / 32768.0)
                            .fold(0.0, f32::max);
                        state.rms = (pcm
                            .iter()
                            .map(|s| (*s as f64 / 32768.0).powi(2))
                            .sum::<f64>()
                            / pcm.len() as f64)
                            .sqrt() as f32;
                        state.last_frame = Some(Instant::now());
                        if let Some(tap) = &state.tap {
                            if tap
                                .try_send(crate::audio_capture::Input::Frame(
                                    f,
                                    std::time::SystemTime::now(),
                                ))
                                .is_err()
                            {
                                state.capture_drops += 1;
                            }
                        }
                        state.jitter.push(f);
                        state.status = "Receiving speaker audio".into();
                        last = Instant::now();
                    })?,
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                        ) => {}
                    Err(e) => return Err(e),
                }
                if last.elapsed() > Duration::from_secs(1) {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "no speaker frames"));
                }
            }
            Ok(())
        })();
        {
            let mut state = shared.lock().unwrap();
            state.jitter.reset();
            if !stop.load(Ordering::Relaxed) {
                state.status = format!(
                    "Reconnecting: {}",
                    result
                        .err()
                        .map_or_else(|| "disconnected".into(), |e| e.to_string())
                );
            }
        }
        for _ in 0..10 {
            if stop.load(Ordering::Relaxed) {
                return;
            }
            thread::sleep(Duration::from_millis(50));
        }
    }
}

/// Speaker source availability follows the running image, not the output device.
pub fn available(info: &crate::client::Info) -> bool {
    matches!(info.audio_channels(), Some(1 | 2))
}
pub struct Model {
    pub radio: String,
    pub available: bool,
}
impl Model {
    pub fn refresh(client: &crate::client::Client) -> io::Result<Self> {
        let info = client.info()?;
        Ok(Self {
            available: available(&info),
            radio: info.radio,
        })
    }
}
