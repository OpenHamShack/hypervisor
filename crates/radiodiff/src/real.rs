//! [`RealRadio`]: the real-radio adapter.
//!
//! Decision: build the whole rig now with the real radio STUBBED, so the
//! emulator side and the plumbing are proven before the hardware is wired
//! in (~2 Jan 2027, per the program plan). The stub is not empty: it fixes
//! the exact drop-in shape, so wiring the hardware later is filling methods,
//! not changing the harness.
//!
//! How the real radio drops in (each maps to one channel):
//!
//!   * CI-V — over USB/serial (the existing `tools/civ_hub.py` / `rf_feed.py`
//!     transport) or inside the LAN protocol. Reads always proceed.
//!     Recoverable writes (mode/VFO/frequency/filter, memory channels) are
//!     admitted by the grammar (`script.rs` design fork 6) but this
//!     adapter still refuses them until save+restore wrapping and an
//!     explicit allow-list are wired — see [`drive`](Radio::drive) below.
//!     Transmit/keying (`1C`) and anything destructive (firmware, resets,
//!     network settings, the repeater list) are refused unconditionally,
//!     for every build of this adapter, feature-gated or not (memory
//!     `real-radio-writes`).
//!   * LAN — the Icom RS-BA1 control/audio protocol; payload compared,
//!     transport sequence/timestamps normalised out.
//!   * Display — a frame grabber on the DVI/HDMI capture the bench already
//!     has (memory: IC-7610 DVI capture); decoded to the same RGB form the
//!     emulator's framebuffer gives.
//!   * Audio — the radio's USB codec, reduced to the same windowed metrics.
//!   * I/Q — the LAN I/Q stream (7610/9700), reduced to the same spectral
//!     metrics.
//!   * Register — NOT available from a real radio (we cannot see its
//!     internal bus); this channel stays emulator-vs-firmware-backend only,
//!     and the real radio reports it as no-evidence.
//!
//! The adapter is behind the `real-radio` cargo feature so the rig compiles
//! and the demo runs with no hardware. With the feature off, [`RealRadio`]
//! still exists and still implements [`Radio`]; it simply reports every
//! channel unavailable, which the runner records as no-evidence (never as
//! agreement).

use crate::channel::Channel;
use crate::radio::{Descriptor, Model, Radio, RadioKind, StepOutput};
use crate::script::{CivOpClass, Step};

/// Where the real radio is reached. Filled in when the hardware is wired.
#[derive(Debug, Clone)]
pub struct Endpoint {
    /// CI-V serial device or LAN host:port, e.g. `/dev/ttyUSB0` or
    /// `192.0.2.1:50001`.
    pub civ: String,
    /// Frame-grabber device for the display channel, if present.
    pub grabber: Option<String>,
}

/// The real-radio adapter. Stubbed until the `real-radio` feature and the
/// hardware are present.
pub struct RealRadio {
    model: Model,
    #[allow(dead_code)]
    endpoint: Endpoint,
}

impl RealRadio {
    pub fn new(model: Model, endpoint: Endpoint) -> Self {
        RealRadio { model, endpoint }
    }
}

impl Radio for RealRadio {
    fn descriptor(&self) -> Descriptor {
        Descriptor {
            model: self.model,
            kind: RadioKind::Real,
            detail: if cfg!(feature = "real-radio") {
                "real radio (adapter)".to_string()
            } else {
                "real radio (stub — feature `real-radio` off, no hardware)".to_string()
            },
        }
    }

    fn reset(&mut self) -> Result<(), String> {
        // A fresh run reconnects and puts the radio in a known RX state.
        // Not implemented in the stub.
        Ok(())
    }

    fn drive(&mut self, step: &Step) -> StepOutput {
        // The per-target CI-V policy (DESIGN.md §8 fork 6's resolution):
        // reads always proceed; transmit/keying is refused unconditionally
        // (never admitted to a real radio from this harness, hardware
        // wired or not); recoverable writes are refused too, FOR NOW --
        // the allow-list and save+restore wrapping the house
        // real-radio-writes policy requires are not implemented yet, and
        // a stub that silently accepted a write the moment the grammar
        // started admitting it would be exactly the loophole the fork-6
        // write-up promised not to leave open. This panics rather than
        // quietly dropping the step: a caller that reaches here with a
        // write/TX script against RealRadio has a contract bug to fix,
        // not a radio that stayed safely uninvolved.
        match step.civ_class() {
            Some(CivOpClass::Tx) => panic!(
                "RealRadio policy: CI-V transmit/keying ({}) is never admitted from this \
                 harness, hardware wired or not -- refused before any hardware would see it",
                step.line()
            ),
            Some(CivOpClass::Write) => panic!(
                "RealRadio policy: CI-V recoverable writes ({}) are refused until save+restore \
                 wrapping and an explicit allow-list are wired (see real.rs's module docs); the \
                 grammar admitting write commands (DESIGN.md fork 6) is not the same as this \
                 adapter admitting them yet",
                step.line()
            ),
            Some(CivOpClass::Read) | None => {}
        }
        // The real radio can never give the register channel; every other
        // channel is unavailable in the stub. Only capture steps declare
        // channels, so input steps stay silent.
        if !step.is_capture() {
            return StepOutput::none();
        }
        let reason = "real radio not wired (stub)";
        let mut out = StepOutput::none().unavailable(
            Channel::Register,
            "real radio has no internal bus visibility",
        );
        for ch in [
            Channel::Civ,
            Channel::Lan,
            Channel::Display,
            Channel::Audio,
            Channel::Iq,
        ] {
            out = out.unavailable(ch, reason);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::script::InputScript;

    #[test]
    fn the_stub_reports_no_evidence_never_agreement() {
        let mut r = RealRadio::new(
            Model::Ic9700,
            Endpoint {
                civ: "stub".into(),
                grabber: None,
            },
        );
        r.reset().unwrap();
        let step = InputScript::parse("t", "shot x\n").unwrap().steps.remove(0);
        let out = r.drive(&step);
        assert!(out.captures.is_empty(), "the stub produces no captures");
        assert_eq!(out.unavailable.len(), Channel::ALL.len());
    }

    /// Design fork 6's per-target seam: the grammar now admits `civ`
    /// reads AND this adapter still has no CI-V channel wired up, so a
    /// read step still falls through to the ordinary unavailable-channel
    /// reporting above -- it must not panic just because the grammar now
    /// recognises a wider taxonomy.
    #[test]
    fn a_read_civ_step_still_reports_no_evidence_rather_than_panicking() {
        let mut r = RealRadio::new(
            Model::Ic9700,
            Endpoint {
                civ: "stub".into(),
                grabber: None,
            },
        );
        r.reset().unwrap();
        let step = InputScript::parse("t", "civ fefea2e003fd\n")
            .unwrap()
            .steps
            .remove(0);
        let out = r.drive(&step); // must not panic
        assert!(out.captures.is_empty());
    }

    /// The RealRadio half of design fork 6's contract: transmit/keying is
    /// refused unconditionally, never silently ignored, regardless of
    /// whether the grammar admits the command for other targets.
    #[test]
    fn the_stub_refuses_a_transmit_civ_command_rather_than_sending_it() {
        let mut r = RealRadio::new(
            Model::Ic9700,
            Endpoint {
                civ: "stub".into(),
                grabber: None,
            },
        );
        r.reset().unwrap();
        let step = InputScript::parse("t", "civ fefea2e01c0001fd\n")
            .unwrap()
            .steps
            .remove(0);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| r.drive(&step)));
        assert!(
            result.is_err(),
            "RealRadio must refuse (panic on) a transmit CI-V command, not silently drive it"
        );
    }

    /// The other half: a recoverable write is refused too, until
    /// save+restore wrapping and an allow-list are actually wired --
    /// the grammar admitting the command (fork 6) must not be mistaken
    /// for this adapter admitting it.
    #[test]
    fn the_stub_refuses_an_unwrapped_recoverable_write() {
        let mut r = RealRadio::new(
            Model::Ic9700,
            Endpoint {
                civ: "stub".into(),
                grabber: None,
            },
        );
        r.reset().unwrap();
        let step = InputScript::parse("t", "civ fefea2e0050000104501fd\n")
            .unwrap()
            .steps
            .remove(0);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| r.drive(&step)));
        assert!(
            result.is_err(),
            "RealRadio must refuse (panic on) a recoverable write it cannot yet wrap, not silently send it"
        );
    }
}
