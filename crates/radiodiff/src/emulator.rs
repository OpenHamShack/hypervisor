//! [`EmulatorRadio`]: our firmware-on-emulated-silicon side of the diff.
//!
//! Decision: the emulator is driven through an [`EmulatorBackend`] seam, so
//! the one [`Radio`] implementor serves two very different depths without
//! the runner knowing which:
//!
//!   * [`ModelBackend`] — the fast, in-tree, deterministic path. It drives
//!     the IC-9700 *component* models that `radios/ic9700` already exposes
//!     with no cargo features (`fpga::Fpga` and its committed register
//!     mailbox). No firmware, no QEMU, no private binaries, so it runs in
//!     `cargo test` and is the one the self-proving golden demo uses. It
//!     answers the Register channel from genuine model state; it does NOT
//!     answer CI-V, display, audio or I/Q, because those need the running
//!     firmware — it says so, it does not fake them.
//!
//!   * [`FirmwareBackend`] — the deep path and the real fidelity engine:
//!     it runs Icom's stock firmware under `tools/fw_try --host qemu` with
//!     a private flash image and the same [`InputScript`] (`script.rs`'s
//!     grammar is deliberately `fw_try`-compatible), then ingests the run's
//!     `summary.json` under the pinned contract in [`crate::firmware`]. It
//!     needs a real QEMU boot and the private flash, so it is not driven by
//!     `cargo test -p radiodiff`; the contract enforcement itself
//!     (`firmware::ingest_run`) is pure and IS tested, with fixture
//!     `summary.json` files standing in for a real run. It is wired
//!     exactly like [`RealRadio`] drops in — same trait, and it reports
//!     `Unavailable` (never a fabricated capture) for the one channel it
//!     structurally cannot give yet (Register — see `firmware.rs`).
//!
//! Why a seam and not two radio types: the firmware backend and the real
//! radio should be comparable to EACH OTHER later (firmware-vs-silicon is
//! the whole point), and the model backend is a cheap stand-in that proves
//! the rig today. One trait keeps all three honest about what they can and
//! cannot produce.

use crate::channel::{Capture, Channel, RegTrace};
use crate::radio::{Descriptor, Model, Radio, RadioKind, StepOutput};
use crate::script::Step;

/// The backend an [`EmulatorRadio`] drives.
pub trait EmulatorBackend {
    /// Which radio this backend speaks for, so [`EmulatorRadio::descriptor`]
    /// names it correctly in the report (a backend is not necessarily
    /// IC-9700 any more — phase 2 adds IC-705 and IC-7300).
    fn model(&self) -> Model;
    /// A short detail string for the report (which backend, what firmware).
    fn detail(&self) -> String;
    fn reset(&mut self) -> Result<(), String>;
    fn drive(&mut self, step: &Step) -> StepOutput;
}

/// The emulator side of the diff, generic over its backend.
pub struct EmulatorRadio<B: EmulatorBackend> {
    backend: B,
}

impl<B: EmulatorBackend> EmulatorRadio<B> {
    pub fn new(backend: B) -> Self {
        EmulatorRadio { backend }
    }
}

impl EmulatorRadio<ModelBackend> {
    /// The in-tree deterministic IC-9700 model backend.
    pub fn model() -> Self {
        EmulatorRadio::new(ModelBackend::new())
    }
}

impl EmulatorRadio<FirmwareBackend> {
    /// The deep `fw_try --host qemu` backend. See [`FirmwareBackend::new`].
    pub fn firmware(
        radio: &'static str,
        flash: impl Into<std::path::PathBuf>,
        script_path: impl Into<std::path::PathBuf>,
        label: impl Into<String>,
    ) -> Self {
        EmulatorRadio::new(FirmwareBackend::new(radio, flash, script_path, label))
    }
}

impl EmulatorRadio<NullModelBackend> {
    /// The honest stand-in for a radio with no in-tree component model yet
    /// (IC-705, IC-7300: neither crate exposes a committed register
    /// mailbox the way `ic9700::fpga::Fpga` does). It declines every
    /// channel on every step rather than fabricate one — the same "no
    /// evidence is never a pass" posture [`ModelBackend`] already applies
    /// to CI-V, just for everything. This is what the three required
    /// proof tests' "ModelBackend honest NoEvidence" case runs against for
    /// those two radios.
    pub fn null_model(model: Model) -> Self {
        EmulatorRadio::new(NullModelBackend::new(model))
    }
}

impl<B: EmulatorBackend> Radio for EmulatorRadio<B> {
    fn descriptor(&self) -> Descriptor {
        Descriptor {
            model: self.backend.model(),
            kind: RadioKind::Emulator,
            detail: self.backend.detail(),
        }
    }
    fn reset(&mut self) -> Result<(), String> {
        self.backend.reset()
    }
    fn drive(&mut self, step: &Step) -> StepOutput {
        self.backend.drive(step)
    }
}

// --- The in-tree deterministic model backend ------------------------------

/// Probe registers read into every [`RegTrace`], in a fixed order. 0x720 /
/// 0x724 are the receive LOs the firmware publishes (see
/// `radios/ic9700/tests/frequency_record.rs`); keeping them beside the
/// mailbox words makes a tune visible in the register channel.
const PROBE_OFFSETS: &[u32] = &[0x720, 0x724];

/// Drives `ic9700::fpga::Fpga` deterministically. The only state it keeps
/// is the model and the two receive LOs, so a given script always produces
/// byte-identical captures — which is what lets the emulator's own output
/// serve as a committed golden baseline.
pub struct ModelBackend {
    fpga: ic9700::fpga::Fpga,
    lo: [Option<u64>; 2],
    /// A monotonic model clock in nanoseconds, advanced by `sleep`.
    now_ns: u64,
}

impl ModelBackend {
    pub fn new() -> Self {
        ModelBackend {
            fpga: ic9700::fpga::Fpga::new("327"),
            lo: [None, None],
            now_ns: 0,
        }
    }

    /// Snapshot the committed register mailbox and the probe reads.
    fn snapshot(&mut self) -> RegTrace {
        let mailbox = self.fpga.parameters.words().to_vec();
        let commits = self.fpga.parameters.commits;
        let sequence = self.fpga.parameters.sequence();
        let probes = PROBE_OFFSETS
            .iter()
            .map(|&off| (off, self.fpga.read(off, 4)))
            .collect();
        RegTrace {
            mailbox,
            commits,
            sequence,
            probes,
        }
    }
}

impl Default for ModelBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl EmulatorBackend for ModelBackend {
    fn model(&self) -> Model {
        Model::Ic9700
    }
    fn detail(&self) -> String {
        "model backend (ic9700::fpga, deterministic, no firmware)".to_string()
    }

    fn reset(&mut self) -> Result<(), String> {
        self.fpga = ic9700::fpga::Fpga::new("327");
        self.lo = [None, None];
        self.now_ns = 0;
        Ok(())
    }

    fn drive(&mut self, step: &Step) -> StepOutput {
        match step.op.as_str() {
            "sleep" => {
                let secs: f64 = step
                    .args
                    .first()
                    .and_then(|s| s.parse().ok())
                    .unwrap_or(0.0);
                self.now_ns = self.now_ns.saturating_add((secs * 1e9) as u64);
                self.fpga.step(self.now_ns);
                StepOutput::none()
            }
            "rx-frequency" => {
                if let Some(hz) = step.freq_hz() {
                    self.lo[0] = Some(hz);
                    self.fpga.set_rf_tuned(self.lo);
                    // Publish the tuned frequency into the mailbox so a tune
                    // is visible in the committed register state.
                    self.fpga.publish_receive_frequency_result(0, hz as u32);
                }
                StepOutput::none()
            }
            "civ" | "expect-civ" => {
                // The model has no CI-V codec (framing lives in firmware /
                // tx-guard). Say so; do not fabricate a reply.
                StepOutput::none().unavailable(
                    Channel::Civ,
                    "model backend has no CI-V codec; the firmware backend / real radio answer CI-V",
                )
            }
            "shot" => {
                // Register is genuine model state; the picture, audio and
                // I/Q need the running firmware and are declared unavailable
                // rather than invented.
                let mut out =
                    StepOutput::none().with(Capture::register(step.label(), self.snapshot()));
                for (ch, why) in [
                    (
                        Channel::Display,
                        "no framebuffer without firmware + VDC5 rendering",
                    ),
                    (
                        Channel::Audio,
                        "no audio without the firmware-driven receive chain",
                    ),
                    (Channel::Iq, "no LAN I/Q without the ethernet firmware path"),
                    (
                        Channel::Lan,
                        "no LAN frames without the ethernet firmware path",
                    ),
                ] {
                    out = out.unavailable(ch, why);
                }
                out
            }
            // press / enc / pot / console-send drive no component-model
            // state in this backend; they are accepted no-ops here and are
            // honoured by the firmware backend and the real radio.
            _ => StepOutput::none(),
        }
    }
}

// --- The honest no-model stand-in (IC-705, IC-7300) -----------------------

/// A backend for a radio that has no in-tree deterministic component model
/// (yet). Every channel is declared `Unavailable` on every capturing step
/// -- never a fabricated agreement -- so the "ModelBackend honest
/// NoEvidence" proof test is still meaningful for a radio whose only real
/// backend today is [`FirmwareBackend`].
pub struct NullModelBackend {
    model: Model,
}

impl NullModelBackend {
    pub fn new(model: Model) -> Self {
        NullModelBackend { model }
    }
}

impl EmulatorBackend for NullModelBackend {
    fn model(&self) -> Model {
        self.model
    }
    fn detail(&self) -> String {
        format!(
            "null model backend ({} has no in-tree component model yet; always no-evidence)",
            self.model.as_str()
        )
    }
    fn reset(&mut self) -> Result<(), String> {
        Ok(())
    }
    fn drive(&mut self, step: &Step) -> StepOutput {
        match step.op.as_str() {
            "civ" | "expect-civ" => StepOutput::none().unavailable(
                Channel::Civ,
                "null model backend: no CI-V codec, no component model at all",
            ),
            "shot" => {
                let mut out = StepOutput::none();
                for ch in Channel::ALL {
                    out = out.unavailable(ch, "null model backend: no component model at all");
                }
                out
            }
            _ => StepOutput::none(),
        }
    }
}

// --- The deep firmware backend --------------------------------------------

/// Runs Icom's stock firmware under `tools/fw_try --host qemu` and ingests
/// its artefacts under the pinned contract in [`crate::firmware`]. One
/// `fw_try` invocation runs a WHOLE script in one QEMU boot, so this
/// backend runs it once, on `reset()`, and `drive()` then replays the
/// ingested per-step outputs by cursor — the same shape [`crate::golden`]
/// uses, which is exactly right here since `fw_try`'s own artefact (one
/// `summary.json` for the whole run) is itself a recording, not a live
/// session.
///
/// Needs the private flash image and a real QEMU boot (seconds to tens of
/// seconds), so it is not driven in `cargo test -p radiodiff`; the
/// contract enforcement in `firmware::ingest_run` is what is actually
/// tested (`tests/firmware_contract.rs`), with fixture `summary.json`
/// files standing in for a real run.
pub struct FirmwareBackend {
    /// Which radio (`"ic9700"`): must match the `fw_try` run's own
    /// `"radio"` field, or ingestion fails loud.
    pub radio: &'static str,
    /// Path to the private stock (or patched) flash input `fw_try` takes
    /// (a `.dat`/`.zip` or a raw flash image — whatever `tools/fw_try`
    /// itself accepts).
    pub flash: std::path::PathBuf,
    /// The exact script file driven, both by this backend's own `fw_try`
    /// invocation and by whatever else (the model backend, a golden) the
    /// same [`DiffRunner`](crate::runner::DiffRunner) run is driving — the
    /// whole point of `script.rs`'s "also runs unchanged under `fw_try`"
    /// decision.
    pub script_path: std::path::PathBuf,
    /// `fw_try --host`: `"qemu"` for the local, parallel-lane target, or
    /// `"board1"`/`"pi4"` for real hardware.
    pub host: String,
    /// A run-directory label (`fw_try --label`); kept distinct per backend
    /// instance so parallel runs do not collide.
    pub label: String,
    /// Run budget in seconds (`fw_try --secs`).
    pub secs: u32,
    fw_try_bin: std::path::PathBuf,
    outputs: Option<Vec<StepOutput>>,
    cursor: usize,
}

impl FirmwareBackend {
    pub fn new(
        radio: &'static str,
        flash: impl Into<std::path::PathBuf>,
        script_path: impl Into<std::path::PathBuf>,
        label: impl Into<String>,
    ) -> Self {
        FirmwareBackend {
            radio,
            flash: flash.into(),
            script_path: script_path.into(),
            host: "qemu".to_string(),
            label: label.into(),
            secs: 70,
            fw_try_bin: default_fw_try_path(),
            outputs: None,
            cursor: 0,
        }
    }

    pub fn with_host(mut self, host: impl Into<String>) -> Self {
        self.host = host.into();
        self
    }

    pub fn with_secs(mut self, secs: u32) -> Self {
        self.secs = secs;
        self
    }
}

/// `tools/fw_try`, found relative to this crate (`crates/radiodiff`), the
/// same `CARGO_MANIFEST_DIR` trick `tests/demo_golden.rs` already uses for
/// `scripts/*.rdscript`.
fn default_fw_try_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/fw_try")
}

/// Map `fw_try`'s own radio key (`tools/fw_try`'s `RADIOS` dict) to
/// [`Model`], for the report. Panics on an unknown key -- an internal
/// invariant of this crate's own callers (`EmulatorRadio::firmware`'s
/// `radio` argument), never user input from a script or the wire.
fn model_for_radio(radio: &str) -> Model {
    match radio {
        "ic9700" => Model::Ic9700,
        "ic705" => Model::Ic705,
        "ic7300" => Model::Ic7300,
        other => panic!("radiodiff: unknown fw_try radio key `{other}`"),
    }
}

impl EmulatorBackend for FirmwareBackend {
    fn model(&self) -> Model {
        model_for_radio(self.radio)
    }
    fn detail(&self) -> String {
        format!(
            "firmware backend (fw_try --host {}, {} on {})",
            self.host,
            self.radio,
            self.flash.display()
        )
    }
    fn reset(&mut self) -> Result<(), String> {
        let script_text = std::fs::read_to_string(&self.script_path)
            .map_err(|e| format!("reading {}: {e}", self.script_path.display()))?;
        let script = crate::script::InputScript::parse(
            self.script_path.display().to_string(),
            &script_text,
        )
        .map_err(|e| e.to_string())?;

        let stdout = crate::firmware::invoke_fw_try(
            &self.fw_try_bin,
            self.radio,
            &self.flash,
            &self.script_path,
            &self.label,
            &self.host,
            self.secs,
        )?;
        let run_dir = crate::firmware::find_run_dir(&stdout)?;
        let outputs = crate::firmware::ingest_run(&run_dir, &script, self.radio)?;

        self.outputs = Some(outputs);
        self.cursor = 0;
        Ok(())
    }
    fn drive(&mut self, _step: &Step) -> StepOutput {
        let Some(outputs) = &self.outputs else {
            // reset() was never called, or it failed and the caller drove
            // anyway: say so loudly rather than inventing agreement.
            let mut out = StepOutput::none();
            for ch in Channel::ALL {
                out = out.unavailable(
                    ch,
                    "firmware backend: reset() was not called or did not succeed",
                );
            }
            return out;
        };
        let out = outputs.get(self.cursor).cloned().unwrap_or_default();
        self.cursor += 1;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::channel::CaptureData;
    use crate::script::InputScript;

    #[test]
    fn the_model_backend_is_deterministic_and_a_tune_moves_the_register_state() {
        let script =
            InputScript::parse("t", "shot before\nrx-frequency 145000000\nshot after\n").unwrap();
        let run = |s: &InputScript| {
            let mut r = EmulatorRadio::model();
            r.reset().unwrap();
            let mut caps = vec![];
            for step in &s.steps {
                caps.extend(r.drive(step).captures);
            }
            caps
        };
        let a = run(&script);
        let b = run(&script);
        // Two runs are byte-identical: the basis for a committed golden.
        let reg = |caps: &[Capture]| -> Vec<RegTrace> {
            caps.iter()
                .filter_map(|c| match &c.data {
                    CaptureData::Register(t) => Some(t.clone()),
                    _ => None,
                })
                .collect()
        };
        assert_eq!(reg(&a), reg(&b), "the model backend must be deterministic");
        let traces = reg(&a);
        assert_eq!(traces.len(), 2);
        // The tune is visible: a probe read changed between the two shots.
        assert_ne!(
            traces[0].probes, traces[1].probes,
            "a tune must move the register channel"
        );
    }

    #[test]
    fn the_null_model_backend_declines_every_channel_for_the_named_radio() {
        let mut r = EmulatorRadio::null_model(Model::Ic705);
        assert_eq!(r.descriptor().model, Model::Ic705);
        r.reset().unwrap();
        let civ_step = InputScript::parse("t", "civ fefea4e003fd\n").unwrap().steps.remove(0);
        let out = r.drive(&civ_step);
        assert!(out.captures.is_empty());
        assert_eq!(out.unavailable.len(), 1);
        assert_eq!(out.unavailable[0].channel, Channel::Civ);

        let shot_step = InputScript::parse("t", "shot x\n").unwrap().steps.remove(0);
        let out = r.drive(&shot_step);
        assert!(out.captures.is_empty());
        assert_eq!(out.unavailable.len(), Channel::ALL.len());
    }

    #[test]
    fn the_model_backend_declines_civ_rather_than_faking_it() {
        let mut r = EmulatorRadio::model();
        r.reset().unwrap();
        let step = InputScript::parse("t", "civ fefea2e003fd\n")
            .unwrap()
            .steps
            .remove(0);
        let out = r.drive(&step);
        assert!(out.captures.is_empty());
        assert_eq!(out.unavailable.len(), 1);
        assert_eq!(out.unavailable[0].channel, Channel::Civ);
    }
}
