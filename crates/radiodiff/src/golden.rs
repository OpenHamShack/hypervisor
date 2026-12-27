//! [`GoldenRadio`]: replay a committed baseline capture.
//!
//! Decision: the rig must prove itself with no hardware and no firmware
//! run, so the baseline is "the emulator's own captured output, committed".
//! [`GoldenRecorder`] runs any [`Radio`] over a script and serialises every
//! step's captures to a small, git-diffable text format (no serde, no
//! external crate — the house rule). [`GoldenRadio`] loads that text and
//! replays it step for step. A golden-vs-emulator run then yields zero
//! divergences: the self-test that the whole harness works.
//!
//! When the firmware backend or a real radio comes online, its captures are
//! recorded the same way and become the baseline the emulator is diffed
//! against — the golden format is the single interchange for all three.
//!
//! Serialisation is implemented for the channels the skeleton produces
//! (register, CI-V, LAN) plus the "no evidence" markers; display/audio/I·Q
//! captures are not yet serialisable and the recorder says so rather than
//! dropping them silently.

use crate::channel::{Capture, CaptureData, Channel, CivFrame, LanFrame, RegTrace};
use crate::radio::{Descriptor, Model, Radio, RadioKind, StepOutput, Unavailable};
use crate::script::{InputScript, Step};

/// A radio whose every step is a replay of a recorded [`StepOutput`].
pub struct GoldenRadio {
    model: Model,
    detail: String,
    steps: Vec<StepOutput>,
    cursor: usize,
}

impl GoldenRadio {
    /// Build directly from recorded per-step outputs (used in tests and by
    /// the firmware/real adapters once they capture). Defaults to the
    /// IC-9700 (phase 1's only radio); use [`Self::from_steps_for`] for
    /// another model so the report names it correctly.
    pub fn from_steps(detail: impl Into<String>, steps: Vec<StepOutput>) -> Self {
        Self::from_steps_for(Model::Ic9700, detail, steps)
    }

    /// As [`Self::from_steps`], naming the radio model explicitly.
    pub fn from_steps_for(model: Model, detail: impl Into<String>, steps: Vec<StepOutput>) -> Self {
        GoldenRadio {
            model,
            detail: detail.into(),
            steps,
            cursor: 0,
        }
    }

    /// Parse a committed golden text file. Defaults to the IC-9700; use
    /// [`Self::parse_for`] for another model.
    pub fn parse(detail: impl Into<String>, text: &str) -> Result<Self, String> {
        Self::parse_for(Model::Ic9700, detail, text)
    }

    /// As [`Self::parse`], naming the radio model explicitly.
    pub fn parse_for(model: Model, detail: impl Into<String>, text: &str) -> Result<Self, String> {
        Ok(GoldenRadio {
            model,
            detail: detail.into(),
            steps: deserialize(text)?,
            cursor: 0,
        })
    }
}

impl Radio for GoldenRadio {
    fn descriptor(&self) -> Descriptor {
        Descriptor {
            model: self.model,
            kind: RadioKind::Golden,
            detail: self.detail.clone(),
        }
    }
    fn reset(&mut self) -> Result<(), String> {
        self.cursor = 0;
        Ok(())
    }
    fn drive(&mut self, _step: &Step) -> StepOutput {
        let out = self.steps.get(self.cursor).cloned().unwrap_or_default();
        self.cursor += 1;
        out
    }
}

/// Runs a radio over a script and records every step's output.
pub struct GoldenRecorder;

impl GoldenRecorder {
    /// Drive `radio` through `script` and serialise the result.
    pub fn record(radio: &mut dyn Radio, script: &InputScript) -> Result<String, String> {
        radio.reset()?;
        let mut outputs = Vec::new();
        for step in &script.steps {
            outputs.push(radio.drive(step));
        }
        serialize(&script.name, &outputs)
    }
}

// --- text format ----------------------------------------------------------
//
// One record per line, `|`-separated fields. `STEP` delimits steps. Labels
// and reasons never contain `|`. Mailbox words and probes are hex.
//
//   STEP
//   REG|<label>|<commits>|<seq>|<off:val,...>|<w,w,...>
//   CIV|<label>|<hex>
//   LAN|<label>|<kind-hex>|<payload-hex>
//   NA|<channel>|<label>|<reason>

fn hex_bytes(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn parse_hex_bytes(s: &str) -> Result<Vec<u8>, String> {
    if s.len() % 2 != 0 {
        return Err("odd-length hex".into());
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).map_err(|e| e.to_string()))
        .collect()
}

fn serialize(name: &str, outputs: &[StepOutput]) -> Result<String, String> {
    let mut s = String::new();
    s.push_str(&format!("# radiodiff golden v1 | {name}\n"));
    for out in outputs {
        s.push_str("STEP\n");
        for cap in &out.captures {
            s.push_str(&serialize_capture(cap)?);
            s.push('\n');
        }
        for na in &out.unavailable {
            s.push_str(&format!(
                "NA|{}|{}|{}\n",
                na.channel.as_str(),
                "",
                na.reason
            ));
        }
    }
    Ok(s)
}

fn serialize_capture(cap: &Capture) -> Result<String, String> {
    match &cap.data {
        CaptureData::Register(t) => {
            let probes = t
                .probes
                .iter()
                .map(|(o, v)| format!("{o:x}:{v:x}"))
                .collect::<Vec<_>>()
                .join(",");
            let mailbox = t
                .mailbox
                .iter()
                .map(|w| format!("{w:x}"))
                .collect::<Vec<_>>()
                .join(",");
            Ok(format!(
                "REG|{}|{}|{}|{}|{}",
                cap.label, t.commits, t.sequence, probes, mailbox
            ))
        }
        CaptureData::Civ(f) => Ok(format!("CIV|{}|{}", cap.label, hex_bytes(&f.bytes))),
        CaptureData::Lan(f) => Ok(format!(
            "LAN|{}|{:x}|{}",
            cap.label,
            f.kind,
            hex_bytes(&f.payload)
        )),
        CaptureData::Display(_) | CaptureData::Audio(_) | CaptureData::Iq(_) => Err(format!(
            "channel {} is not yet serialisable in the skeleton golden format",
            cap.channel.as_str()
        )),
    }
}

fn deserialize(text: &str) -> Result<Vec<StepOutput>, String> {
    let mut steps: Vec<StepOutput> = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if line == "STEP" {
            steps.push(StepOutput::none());
            continue;
        }
        let cur = steps.last_mut().ok_or("record before first STEP")?;
        let f: Vec<&str> = line.split('|').collect();
        match f[0] {
            "REG" => {
                if f.len() != 6 {
                    return Err(format!("REG needs 6 fields, got {}", f.len()));
                }
                let commits = f[2].parse::<u64>().map_err(|e| e.to_string())?;
                let sequence = f[3].parse::<u8>().map_err(|e| e.to_string())?;
                let probes = parse_pairs(f[4])?;
                let mailbox = parse_words(f[5])?;
                cur.captures.push(Capture::register(
                    f[1],
                    RegTrace {
                        mailbox,
                        commits,
                        sequence,
                        probes,
                    },
                ));
            }
            "CIV" => {
                if f.len() != 3 {
                    return Err("CIV needs 3 fields".into());
                }
                cur.captures.push(Capture {
                    channel: Channel::Civ,
                    label: f[1].to_string(),
                    data: CaptureData::Civ(CivFrame {
                        bytes: parse_hex_bytes(f[2])?,
                    }),
                });
            }
            "LAN" => {
                if f.len() != 4 {
                    return Err("LAN needs 4 fields".into());
                }
                let kind = u16::from_str_radix(f[2], 16).map_err(|e| e.to_string())?;
                cur.captures.push(Capture::lan(
                    f[1],
                    LanFrame {
                        kind,
                        payload: parse_hex_bytes(f[3])?,
                    },
                ));
            }
            "NA" => {
                if f.len() != 4 {
                    return Err("NA needs 4 fields".into());
                }
                let channel = match f[1] {
                    "civ" => Channel::Civ,
                    "lan" => Channel::Lan,
                    "display" => Channel::Display,
                    "audio" => Channel::Audio,
                    "iq" => Channel::Iq,
                    "register" => Channel::Register,
                    other => return Err(format!("unknown channel {other}")),
                };
                cur.unavailable.push(Unavailable {
                    channel,
                    reason: f[3].to_string(),
                });
            }
            other => return Err(format!("unknown record {other}")),
        }
    }
    Ok(steps)
}

fn parse_pairs(s: &str) -> Result<Vec<(u32, u32)>, String> {
    if s.is_empty() {
        return Ok(vec![]);
    }
    s.split(',')
        .map(|p| {
            let (o, v) = p.split_once(':').ok_or("probe needs off:val")?;
            Ok((
                u32::from_str_radix(o, 16).map_err(|e: std::num::ParseIntError| e.to_string())?,
                u32::from_str_radix(v, 16).map_err(|e: std::num::ParseIntError| e.to_string())?,
            ))
        })
        .collect()
}

fn parse_words(s: &str) -> Result<Vec<u32>, String> {
    if s.is_empty() {
        return Ok(vec![]);
    }
    s.split(',')
        .map(|w| u32::from_str_radix(w, 16).map_err(|e| e.to_string()))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::emulator::EmulatorRadio;

    #[test]
    fn a_recorded_model_run_round_trips_through_the_text_format() {
        let script = InputScript::parse("rt", "shot a\nrx-frequency 145000000\nshot b\n").unwrap();
        let mut emu = EmulatorRadio::model();
        let text = GoldenRecorder::record(&mut emu, &script).unwrap();
        let golden = GoldenRadio::parse("replay", &text).unwrap();
        let text2 = {
            // Re-record from the golden to confirm the parse is lossless.
            let mut g = golden;
            g.reset().unwrap();
            let mut outs = vec![];
            for step in &script.steps {
                outs.push(g.drive(step));
            }
            serialize(&script.name, &outs).unwrap()
        };
        assert_eq!(text, text2, "golden text must round-trip");
    }
}
