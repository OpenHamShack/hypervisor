//! Receive-only IF stimulus and independent behavioral AF reference. Raw output
//! may be saved only to ignored private/out/ by the host example.
use c674x::{ic7300::SampleFrame, machine::TransmitSlot};
use ic7300::dsp_audio::{Audio, Config, Tone};
use std::{io::Write, path::Path, sync::Mutex};
struct Recording(Mutex<Vec<i16>>);
impl hv_core::pcm::PcmSink for Recording {
    fn push(&self, samples: &[i16]) -> usize {
        self.0.lock().unwrap().extend_from_slice(samples);
        samples.len()
    }
}
#[derive(Clone, Copy, Default)]
struct Stats {
    n: u64,
    nonzero: u64,
    peak: i32,
    square: f64,
}
impl Stats {
    fn add(&mut self, x: i32) {
        self.n += 1;
        self.nonzero += u64::from(x != 0);
        self.peak = self.peak.max(x.saturating_abs());
        self.square += (x as f64).powi(2);
    }
    fn rms(&self) -> f64 {
        (self.square / self.n.max(1) as f64).sqrt()
    }
}
#[derive(Clone, Copy, Debug)]
enum Stimulus {
    RealIf(u32, bool),
    Comb,
    PairedIq(bool),
}
impl Stimulus {
    fn from_environment() -> Result<Self, String> {
        match std::env::var("C674X_STIMULUS").as_deref() {
            Ok("real-if") | Err(std::env::VarError::NotPresent) => {
                let hz = std::env::var("C674X_IF_CENTER_HZ")
                    .unwrap_or_else(|_| "36000".into())
                    .parse::<u32>()
                    .map_err(|_| "invalid IF centre")?;
                if hz > 47000 {
                    return Err("IF centre must be 0..47000 Hz".into());
                }
                let inverted = match std::env::var("C674X_IF_INVERT").as_deref() {
                    Ok("1") => true,
                    Ok("0") => false,
                    Err(std::env::VarError::NotPresent) => hz > 24000,
                    _ => return Err("C674X_IF_INVERT must be 0 or 1".into()),
                };
                Ok(Self::RealIf(hz, inverted))
            }
            Ok("comb") => Ok(Self::Comb),
            Ok("paired-iq") => match std::env::var("C674X_IQ_CONJUGATE").as_deref() {
                Ok("1") => Ok(Self::PairedIq(true)),
                Ok("0") | Err(std::env::VarError::NotPresent) => Ok(Self::PairedIq(false)),
                _ => Err("C674X_IQ_CONJUGATE must be 0 or 1".into()),
            },
            _ => Err("C674X_STIMULUS must be real-if, paired-iq or comb".into()),
        }
    }
}
pub struct Comparison {
    audio: Audio,
    speaker: &'static Recording,
    params: [u32; 256],
    mode: u8,
    stimulus: Stimulus,
    reference: [u32; 2],
    lanes: [Stats; 8],
    rows: Vec<[i32; 10]>,
    row: [i32; 10],
    pub stages: [u64; 5],
    pub input_peak: i32,
    pub fmt_inputs: u64,
    pub fmt_nonzero: u64,
    pub fmt_peak: f32,
}
pub struct Report {
    cycles: u64,
    frames: u64,
    blocks: u32,
    packets: u64,
    wall_seconds: f64,
    lanes: [Stats; 8],
    rows: Vec<[i32; 10]>,
    speaker: Vec<i16>,
    mode: u8,
    stimulus: Stimulus,
    stages: [u64; 5],
    input_peak: i32,
    fmt_inputs: u64,
    fmt_nonzero: u64,
    fmt_peak: f32,
}
impl Comparison {
    pub fn new(capture: &[u32]) -> Result<Self, String> {
        let stimulus = Stimulus::from_environment()?;
        let mut params = [0; 256];
        for &word in capture {
            params[(word >> 24) as usize] = word;
        }
        let mode = (params[0x22] >> 8) as u8;
        let mut audio = Audio::new(Config {
            af: [
                Tone::new(if mode == 2 { 600 } else { 1000 }, 250),
                Tone::OFF,
            ],
            fmt: None,
            noise: 0,
        });
        let speaker = Box::leak(Box::new(Recording(Mutex::new(Vec::new()))));
        audio.set_speaker(speaker);
        Ok(Self {
            audio,
            speaker,
            params,
            mode,
            stimulus,
            reference: [0; 2],
            lanes: [Stats::default(); 8],
            rows: Vec::new(),
            row: [0; 10],
            stages: [0; 5],
            input_peak: 0,
            fmt_inputs: 0,
            fmt_nonzero: 0,
            fmt_peak: 0.,
        })
    }
    pub fn input(&mut self) -> SampleFrame {
        let n = self.rows.len();
        // The real-IF fixture demodulates correctly at this guest boundary.
        // Physical FPGA transformations remain opaque. Pair loads and stride-
        // two loops alone do not establish the alternative I/Q assignment.
        let t = match self.stimulus {
            Stimulus::PairedIq(_) => (n / 2) as f64 / 48000.,
            Stimulus::RealIf(_, _) | Stimulus::Comb => n as f64 / 96000.,
        };
        let tau = std::f64::consts::TAU;
        let (amplitude, phase) = match self.mode {
            1 => (0.2, -tau * 1000. * t),
            2 => (0.2, tau * 600. * t), // The native CW IF includes the selected pitch offset.
            10 => (0.125 * (1. + 0.5 * (tau * 1000. * t).sin()), 0.),
            12 => (0.2, 2.5 * (tau * 1000. * t).sin()),
            _ => (0.2, tau * 1000. * t),
        };
        let wave = match self.stimulus {
            Stimulus::PairedIq(conjugate) => {
                amplitude
                    * if n & 1 == 0 {
                        phase.cos()
                    } else if conjugate {
                        -phase.sin()
                    } else {
                        phase.sin()
                    }
            }
            Stimulus::RealIf(hz, inverted) => {
                amplitude * (tau * hz as f64 * t + if inverted { -phase } else { phase }).cos()
            }
            Stimulus::Comb => (0..16)
                .map(|k| 0.0125 * (tau * (500 + 3100 * k) as f64 * t).cos())
                .sum(),
        };
        // Known edges let acceptance distinguish an input response from
        // a self-generated tone. Measurements use
        // the middle of the record, away from these edges and settling.
        let active = (9600..86400).contains(&n);
        let word = if active {
            ((wave * i32::MAX as f64) as i32 as u32) & !255
        } else {
            0
        };
        self.audio
            .rx_block(&self.params, 0, 0, 2, &mut self.reference);
        self.row = [0; 10];
        self.row[0] = word as i32 >> 8;
        self.row[1] = self.reference[0] as i32 >> 8;
        SampleFrame {
            fpga: [word, 0],
            ..SampleFrame::default()
        }
    }
    pub fn output(&mut self, slot: usize, output: &TransmitSlot) {
        for (index, lane) in [0, 2, 4, 6].into_iter().enumerate() {
            let x = output.words[lane] as i32 >> 8;
            self.lanes[index * 2 + slot].add(x);
            self.row[2 + index * 2 + slot] = x;
        }
        if slot == 1 {
            self.rows.push(self.row);
        }
    }
    pub fn report(
        &self,
        cycles: u64,
        frames: u64,
        blocks: u32,
        packets: u64,
        wall_seconds: f64,
    ) -> Report {
        Report {
            cycles,
            frames,
            blocks,
            packets,
            wall_seconds,
            lanes: self.lanes,
            rows: self.rows.clone(),
            speaker: self.speaker.0.lock().unwrap().clone(),
            mode: self.mode,
            stimulus: self.stimulus,
            stages: self.stages,
            input_peak: self.input_peak,
            fmt_inputs: self.fmt_inputs,
            fmt_nonzero: self.fmt_nonzero,
            fmt_peak: self.fmt_peak,
        }
    }
}
impl Report {
    pub fn save(&self, path: &Path) -> Result<(), String> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../private/out")
            .canonicalize()
            .map_err(|_| "create ignored private/out/ first")?;
        let parent = path
            .parent()
            .ok_or("missing output parent")?
            .canonicalize()
            .map_err(|_| "output parent missing")?;
        if !parent.starts_with(root) {
            return Err("raw outputs must be in ignored private/out/".into());
        }
        let mut out = std::fs::OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(path)
            .map_err(|e| e.to_string())?;
        out.write_all(b"IHVAF001").map_err(|e| e.to_string())?;
        for x in [96000u32, 10] {
            out.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?;
        }
        for row in &self.rows {
            for x in row {
                out.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?;
            }
        }
        let mut out = std::fs::OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(path.with_extension("model.i16"))
            .map_err(|e| e.to_string())?;
        for x in &self.speaker {
            out.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?;
        }
        // Existing behavioral receiver at the SAME IF input boundary, with
        // only its Q23 -> Q15 input quantization. Its fixed
        // filters, 700 Hz CW pitch and AGC omission are not tuned to match.
        let mode = match self.mode {
            1 => parts::iq::Mode::Lsb,
            2 => parts::iq::Mode::Cw,
            10 => parts::iq::Mode::Am,
            12 => parts::iq::Mode::Fm,
            _ => parts::iq::Mode::Usb,
        };
        // A real 36 kHz IF aliases with reversed sideband orientation after
        // the firmware's even-frame extraction. Declare that adapter rather
        // than changing the behavioral receiver's demodulator.
        let mode = if matches!(self.stimulus, Stimulus::RealIf(_, true)) {
            match mode {
                parts::iq::Mode::Usb => parts::iq::Mode::Lsb,
                parts::iq::Mode::Lsb => parts::iq::Mode::Usb,
                parts::iq::Mode::Cw => parts::iq::Mode::Cwr,
                other => other,
            }
        } else {
            mode
        };
        let paired = matches!(self.stimulus, Stimulus::PairedIq(_));
        let mut receiver = parts::iq::Chain::<512, 512>::new(if paired { 48000 } else { 96000 }, 0);
        receiver.tune(
            match self.stimulus {
                Stimulus::RealIf(hz, _) => hz as i64,
                _ => 0,
            },
            mode,
        );
        let mut out = std::fs::OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(path.with_extension("iq.i16"))
            .map_err(|e| e.to_string())?;
        if paired {
            for pair in self.rows.chunks_exact(2) {
                if let Some(x) = receiver.push([
                    pair[0][0] >> 8,
                    (pair[1][0] >> 8)
                        * if matches!(self.stimulus, Stimulus::PairedIq(true)) {
                            -1
                        } else {
                            1
                        },
                ]) {
                    out.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?;
                }
            }
        } else {
            for row in &self.rows {
                if let Some(x) = receiver.push([row[0] >> 8, 0]) {
                    out.write_all(&x.to_le_bytes()).map_err(|e| e.to_string())?;
                }
            }
        }
        Ok(())
    }
    pub fn print(&self) {
        println!(
            "FPGA input hypothesis: {:?}; acceptance requires a non-silent correctly demodulated output",
            self.stimulus
        );
        println!(
            "steady receive: {} cycles / {} frames / {} completed blocks",
            self.cycles, self.frames, self.blocks
        );
        println!(
            "host steady cost: {:.3} wall seconds, {} interpreter steps",
            self.wall_seconds, self.packets
        );
        println!(
            "RX trace: input peak {} Q23; coordinator/gate-open/conversion/AGC/detector {:?}",
            self.input_peak, self.stages
        );
        println!(
            "FMT common-branch source: {} observations, {} nonzero, float peak {} (FM uses a separate branch)",
            self.fmt_inputs, self.fmt_nonzero, self.fmt_peak
        );
        println!("AXR/slot samples nonzero peak_Q23 rms_Q23");
        for (i, s) in self.lanes.iter().enumerate() {
            println!(
                "{}/{} {} {} {} {:.3}",
                [0, 2, 4, 6][i / 2],
                i % 2,
                s.n,
                s.nonzero,
                s.peak,
                s.rms()
            );
        }
        println!(
            "References: existing behavioral AF source/speaker and parts::iq at the same IF boundary (Q15 quantization). Delay and level must be reported separately."
        );
    }
}
