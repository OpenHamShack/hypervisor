//! Optional receive-speaker evidence for the PC runners. No signal generator.
//! Missing samples are explicitly counted and zero-padded in the WAV container.
use std::{io::Write, path::PathBuf};

pub struct Capture {
    path: PathBuf,
    start_ns: u64,
    end_ns: u64,
    previous_ns: u64,
    frames: usize,
    samples: Vec<i16>,
}
impl Capture {
    pub fn args() -> Result<Option<Self>, String> {
        let args: Vec<_> = std::env::args().collect();
        let value = |name: &str| args.windows(2).find(|w| w[0] == name).map(|w| w[1].clone());
        let Some(path) = value("--speaker-wav") else {
            return Ok(None);
        };
        let seconds = |name, default| -> Result<f64, String> {
            let v =
                value(name).map_or(Ok(default), |s| s.parse::<f64>().map_err(|e| e.to_string()))?;
            if !v.is_finite() || v < 0.0 {
                return Err(format!("invalid {name}"));
            }
            Ok(v)
        };
        let start = seconds("--speaker-start", 30.0)?;
        let duration = seconds("--speaker-seconds", 10.0)?;
        if duration == 0.0 || duration > 3600.0 {
            return Err("speaker duration must be in (0, 3600]".into());
        }
        Ok(Some(Self {
            path: path.into(),
            start_ns: (start * 1e9) as u64,
            end_ns: ((start + duration) * 1e9) as u64,
            previous_ns: 0,
            frames: (duration * 48_000.0).round() as usize,
            samples: Vec::new(),
        }))
    }
    pub fn poll(&mut self, ns: u64, mut drain: impl FnMut(&mut [i16]) -> usize) {
        // Paired CPUs can yield every few microseconds. Drain on a 10 ms
        // guest cadence instead of locking an empty queue for every quantum.
        if ns.saturating_sub(self.previous_ns) < 10_000_000 && ns < self.end_ns {
            return;
        }
        let mut pcm = [0; 8192];
        let mut block = Vec::new();
        loop {
            let n = drain(&mut pcm);
            if n == 0 {
                break;
            }
            block.extend_from_slice(&pcm[..n]);
        }
        if ns > self.start_ns && self.previous_ns < self.end_ns {
            // A poll crossing a window edge retains only that edge's share.
            let span = ns.saturating_sub(self.previous_ns).max(1) as u128;
            let first = (block.len() as u128
                * self.start_ns.saturating_sub(self.previous_ns) as u128
                / span) as usize;
            let last = block.len()
                - (block.len() as u128 * ns.saturating_sub(self.end_ns) as u128 / span) as usize;
            let room = self.frames - self.samples.len();
            self.samples
                .extend(block[first.min(last)..last].iter().take(room));
        }
        self.previous_ns = ns;
    }
    pub fn finish(mut self, guest_ns: u64) -> Result<(), String> {
        if guest_ns < self.end_ns {
            return Err("run ended before the speaker capture window".into());
        }
        let source = self.samples.len();
        self.samples.resize(self.frames, 0);
        let bytes = (self.frames * 2) as u32;
        let mut f = std::fs::File::create(&self.path).map_err(|e| e.to_string())?;
        f.write_all(b"RIFF")
            .and_then(|_| f.write_all(&(36 + bytes).to_le_bytes()))
            .and_then(|_| f.write_all(b"WAVEfmt \x10\0\0\0\x01\0\x01\0"))
            .and_then(|_| f.write_all(&48_000u32.to_le_bytes()))
            .and_then(|_| f.write_all(&96_000u32.to_le_bytes()))
            .and_then(|_| f.write_all(b"\x02\0\x10\0data"))
            .and_then(|_| f.write_all(&bytes.to_le_bytes()))
            .map_err(|e| e.to_string())?;
        let payload: Vec<_> = self.samples.iter().flat_map(|v| v.to_le_bytes()).collect();
        f.write_all(&payload).map_err(|e| e.to_string())?;
        println!(
            "speaker WAV {}: 48000 Hz mono, {} source samples, {} missing samples zero-padded, guest {}..{} ns",
            self.path.display(),
            source,
            self.frames - source,
            self.start_ns,
            self.end_ns
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wav_keeps_pcm_order_rate_and_explicitly_pads_missing_frames() {
        let path = std::env::temp_dir().join(format!("speaker-{}.wav", std::process::id()));
        let mut c = Capture {
            path: path.clone(),
            start_ns: 0,
            end_ns: 83_334,
            previous_ns: 0,
            frames: 4,
            samples: Vec::new(),
        };
        let mut supplied = false;
        c.poll(83_334, |out| {
            if supplied {
                return 0;
            }
            supplied = true;
            out[..3].copy_from_slice(&[100, -200, 300]);
            3
        });
        assert_eq!(c.samples, [100, -200, 300]);
        c.finish(83_334).unwrap();
        let b = std::fs::read(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(b.len(), 52);
        assert_eq!(&b[..4], b"RIFF");
        assert_eq!(u32::from_le_bytes(b[24..28].try_into().unwrap()), 48_000);
        assert_eq!(u16::from_le_bytes(b[22..24].try_into().unwrap()), 1);
        let pcm: Vec<_> = b[44..]
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]))
            .collect();
        assert_eq!(pcm, [100, -200, 300, 0]);
    }
    #[test]
    fn an_incomplete_run_cannot_be_reported_as_a_complete_capture() {
        let c = Capture {
            path: PathBuf::new(),
            start_ns: 0,
            end_ns: 1_000_000_000,
            previous_ns: 0,
            frames: 48_000,
            samples: Vec::new(),
        };
        assert!(c.finish(999_999_999).is_err());
    }
}
