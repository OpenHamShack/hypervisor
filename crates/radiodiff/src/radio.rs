//! The [`Radio`] abstraction: anything the harness can drive and diff.
//!
//! Decision: one trait, three implementors, no knowledge of "emulated vs
//! real" above this line. The runner treats every radio the same; the only
//! thing it ever learns about a radio's nature is through [`Descriptor`]
//! (for the report) and [`Unavailable`] (so a stubbed channel is recorded
//! as "no evidence", never silently scored as agreement — the
//! gate-check-the-picture / "no evidence is never a pass" rule).

use crate::channel::{Capture, Channel};
use crate::script::Step;

/// Which radio family a run is about. IC-9700, IC-705 and IC-7300 are
/// implemented (phase 1 and phase 2); IC-7610 is named here so the report
/// and the corpus can refer to it before its implementor exists.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Model {
    Ic9700,
    Ic7610,
    Ic705,
    Ic7300,
}

impl Model {
    pub fn as_str(self) -> &'static str {
        match self {
            Model::Ic9700 => "IC-9700",
            Model::Ic7610 => "IC-7610",
            Model::Ic705 => "IC-705",
            Model::Ic7300 => "IC-7300",
        }
    }
}

/// What kind of radio this is — for the report, and so a divergence can say
/// which side could not answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadioKind {
    /// Our firmware-on-emulated-silicon side (model or firmware backend).
    Emulator,
    /// A real radio over CI-V / LAN / frame grabber / USB codec.
    Real,
    /// A committed baseline replayed from disk.
    Golden,
}

impl RadioKind {
    pub fn as_str(self) -> &'static str {
        match self {
            RadioKind::Emulator => "emulator",
            RadioKind::Real => "real",
            RadioKind::Golden => "golden",
        }
    }
}

/// Identifies a radio in a report line.
#[derive(Debug, Clone)]
pub struct Descriptor {
    pub model: Model,
    pub kind: RadioKind,
    /// A short free-text note: the backend, the firmware version, the
    /// capture date — whatever makes a divergence line unambiguous.
    pub detail: String,
}

/// A channel this radio could not produce at this step. Carries a reason so
/// the report can say *why* there is no evidence (hardware absent, backend
/// is the deterministic model which has no CI-V codec, feature off, …).
#[derive(Debug, Clone)]
pub struct Unavailable {
    pub channel: Channel,
    pub reason: String,
}

/// What a single driven step produced.
///
/// A step is either an input (tune, key, sleep — no captures) or a capture
/// point (`shot` snapshots every channel the radio can produce; `civ`/
/// `expect-civ` produces the CI-V reply). Channels the radio cannot answer
/// at this step are listed in `unavailable`, never omitted.
#[derive(Debug, Default, Clone)]
pub struct StepOutput {
    pub captures: Vec<Capture>,
    pub unavailable: Vec<Unavailable>,
}

impl StepOutput {
    pub fn none() -> Self {
        Self::default()
    }
    pub fn with(mut self, cap: Capture) -> Self {
        self.captures.push(cap);
        self
    }
    pub fn unavailable(mut self, channel: Channel, reason: impl Into<String>) -> Self {
        self.unavailable.push(Unavailable {
            channel,
            reason: reason.into(),
        });
        self
    }
}

/// The abstraction both the emulator and (later) the real radio implement.
///
/// It is deliberately tiny: identify yourself, start a fresh run, drive one
/// step. All comparison lives outside, in [`crate::compare`], so a new
/// radio implementor need never touch tolerance policy.
pub trait Radio {
    fn descriptor(&self) -> Descriptor;

    /// Start a fresh run (boot / reset / open the session). A deterministic
    /// model may rebuild its state; a real radio reconnects. Returning an
    /// error means the whole radio is unavailable for this run — the runner
    /// records that and diffs nothing against it.
    fn reset(&mut self) -> Result<(), String>;

    /// Drive one [`Step`] and return whatever it produced.
    fn drive(&mut self, step: &Step) -> StepOutput;
}
