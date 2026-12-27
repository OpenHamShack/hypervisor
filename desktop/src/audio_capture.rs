//! Bounded raw-speaker tap. Disk writes run outside the network and UI threads.
use speaker_wire::{Frame, RATE, SAMPLES};
use std::{
    fs::{File, OpenOptions},
    io::{self, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, SyncSender},
    time::{Duration, SystemTime},
};
pub enum Input {
    Reset,
    Frame(Frame, SystemTime),
}
pub enum Command {
    Record(PathBuf),
    Stop,
    Ft8(Option<SyncSender<crate::ft8::Job>>),
}
pub enum Event {
    Recording(PathBuf),
    Saved(PathBuf),
    Error(String),
    Warning(String),
}
pub struct Capture {
    pub input: SyncSender<Input>,
    pub commands: SyncSender<Command>,
    pub events: Receiver<Event>,
}
impl Default for Capture {
    fn default() -> Self {
        let (input, frames) = mpsc::sync_channel(64);
        let (commands, requests) = mpsc::sync_channel(8);
        let (tx, events) = mpsc::channel();
        std::thread::spawn(move || run(frames, requests, tx));
        Self {
            input,
            commands,
            events,
        }
    }
}
/// PCM16 RIFF writer; create_new prevents accidental replacement of a recording.
pub struct Wav {
    file: File,
    pub path: PathBuf,
    bytes: u32,
    channels: u16,
    rate: u32,
}
impl Wav {
    pub fn create(path: &Path, channels: u16, rate: u32) -> io::Result<Self> {
        if !(1..=2).contains(&channels) || !matches!(rate, 12_000 | 48_000) {
            return Err(io::Error::other("unsupported WAV format"));
        }
        let file = OpenOptions::new().write(true).create_new(true).open(path)?;
        let mut wav = Self {
            file,
            path: path.into(),
            bytes: 0,
            channels,
            rate,
        };
        wav.header()?;
        Ok(wav)
    }
    fn header(&mut self) -> io::Result<()> {
        self.file.seek(SeekFrom::Start(0))?;
        let mut b = Vec::with_capacity(44);
        b.extend_from_slice(b"RIFF");
        b.extend_from_slice(&(36 + self.bytes).to_le_bytes());
        b.extend_from_slice(b"WAVEfmt ");
        b.extend_from_slice(&16u32.to_le_bytes());
        b.extend_from_slice(&1u16.to_le_bytes());
        b.extend_from_slice(&self.channels.to_le_bytes());
        b.extend_from_slice(&self.rate.to_le_bytes());
        b.extend_from_slice(&(self.rate * self.channels as u32 * 2).to_le_bytes());
        b.extend_from_slice(&(self.channels * 2).to_le_bytes());
        b.extend_from_slice(&16u16.to_le_bytes());
        b.extend_from_slice(b"data");
        b.extend_from_slice(&self.bytes.to_le_bytes());
        self.file.write_all(&b)?;
        Ok(())
    }
    pub fn write(&mut self, pcm: &[i16]) -> io::Result<()> {
        if pcm.len() % self.channels as usize != 0 {
            return Err(io::Error::other("partial WAV frame"));
        }
        let len = u32::try_from(pcm.len() * 2).map_err(io::Error::other)?;
        let bytes = self
            .bytes
            .checked_add(len)
            .filter(|n| *n <= u32::MAX - 36)
            .ok_or_else(|| io::Error::other("WAV reached RIFF's 4 GiB limit"))?;
        let raw: Vec<_> = pcm.iter().flat_map(|s| s.to_le_bytes()).collect();
        self.file.write_all(&raw)?;
        self.bytes = bytes;
        Ok(())
    }
    pub fn finish(mut self) -> io::Result<PathBuf> {
        self.header()?;
        self.file.flush()?;
        Ok(self.path.clone())
    }
}
impl Drop for Wav {
    fn drop(&mut self) {
        let _ = self.header();
        let _ = self.file.flush();
    }
}
fn finish(recording: &mut Option<Wav>, out: &mpsc::Sender<Event>) {
    if let Some(wav) = recording.take() {
        let _ = out.send(match wav.finish() {
            Ok(path) => Event::Saved(path),
            Err(e) => Event::Error(e.to_string()),
        });
    }
}
fn run(frames: Receiver<Input>, commands: Receiver<Command>, out: mpsc::Sender<Event>) {
    let mut recording = None;
    let mut expected: Option<u32> = None;
    let mut had_frame = false;
    let mut decoder = None;
    let mut slots = crate::ft8::Slotter::default();
    loop {
        loop {
            match commands.try_recv() {
                Ok(Command::Record(path)) => {
                    expected = None;
                    had_frame = false;
                    finish(&mut recording, &out);
                    match Wav::create(&path, 2, RATE) {
                        Ok(wav) => {
                            recording = Some(wav);
                            let _ = out.send(Event::Recording(path));
                        }
                        Err(e) => {
                            let _ = out.send(Event::Error(e.to_string()));
                        }
                    }
                }
                Ok(Command::Ft8(sender)) => {
                    decoder = sender;
                    slots.reset();
                }
                Ok(Command::Stop) => finish(&mut recording, &out),
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    finish(&mut recording, &out);
                    return;
                }
            }
        }
        let (frame, at) = match frames.recv_timeout(Duration::from_millis(10)) {
            Ok(Input::Frame(f, t)) => (f, t),
            Ok(Input::Reset) => {
                if had_frame {
                    finish(&mut recording, &out);
                }
                expected = None;
                had_frame = false;
                slots.reset();
                continue;
            }
            Err(mpsc::RecvTimeoutError::Timeout) => continue,
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                finish(&mut recording, &out);
                return;
            }
        };
        if let Some(sender) = &decoder {
            if let Some(slot) = slots.push(&frame, at) {
                if sender.try_send(crate::ft8::Job::Live(slot)).is_err() {
                    let _ = out.send(Event::Warning(
                        "FT8 decoder busy; skipped a live slot".into(),
                    ));
                }
            }
        }
        let gap = expected.map_or(0, |seq| frame.header.sequence.wrapping_sub(seq) as i32);
        if gap < 0 {
            continue;
        }
        expected = Some(frame.header.sequence.wrapping_add(1));
        had_frame = true;
        if gap > 100 {
            finish(&mut recording, &out);
            let _ = out.send(Event::Error(
                "Speaker gap exceeded two seconds; recording closed".into(),
            ));
            continue;
        }
        if let Some(wav) = &mut recording {
            let result = (|| {
                for _ in 0..gap {
                    wav.write(&[0; SAMPLES * 2])?;
                }
                let mut stereo = [0; SAMPLES * 2];
                for (i, dst) in stereo.chunks_exact_mut(2).enumerate() {
                    if frame.header.channels == 1 {
                        dst.fill(frame.pcm[i]);
                    } else {
                        dst.copy_from_slice(&frame.pcm[2 * i..2 * i + 2]);
                    }
                }
                wav.write(&stereo)
            })();
            if let Err(e) = result {
                finish(&mut recording, &out);
                let _ = out.send(Event::Error(e.to_string()));
            }
        }
    }
}
