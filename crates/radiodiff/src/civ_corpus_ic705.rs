//! The IC-705 CI-V conformance corpus, built the exact same way as
//! [`crate::civ_corpus`] (the IC-9700's): a generator from one fact
//! table, never a hand-maintained golden file.
//!
//! **Phase 3 expansion (design fork 6 resolved -- see `script.rs`'s
//! module docs and `notes/diff-harness/DESIGN.md` §8): the corpus now
//! covers the full set of `tools/coverage_705.py` `ROWS` facts this
//! harness's grammar can express, not just the one cold-boot read Phase 2
//! shipped.** Phase 2's grammar refused every CI-V command that was not a
//! plain read, so almost all of `coverage_705.py`'s facts -- reached only
//! after a `civ` SET command (tune a frequency, pick a mode, select a
//! VFO, toggle the scope, ...) -- were unreachable. `script.rs` now
//! classifies commands (read / recoverable write / transmit) instead of
//! banning writes outright, so every set-then-read-back fact
//! `coverage_705.py` documents with no front-panel dependency is included
//! here.
//!
//! **Still not the WHOLE plan, for two remaining reasons, both
//! independent of the grammar:**
//!
//! 1. `tools/fw_try`'s own argparse still refuses any radio but the
//!    IC-9700 under `--host qemu` (`tools/fw_try:2015`), so this corpus
//!    cannot be grown with a fresh disposable QEMU capture the way
//!    `civ_corpus.rs`'s was, and real IC-705 hardware is parked until
//!    the maintainer is back (~2 Jan) -- unparking it is their call. See the scope
//!    assessment in `notes/diff-harness/DESIGN.md` §8 fork 7.
//! 2. Seven rows are excluded by the coordinator's explicit decision
//!    (2026-12-27) because they need RF/GNSS/power state this harness
//!    does not model: `rf-hf`/`rf-6m`/`rf-2m`/`rf-70cm` (`15 02` needs an
//!    RF feed), `dv` (`20 02 02`), `gps` (`23 00`), `power` (`03` expects
//!    `"off"` -- power-down is not modelled). A further, mechanical
//!    exclusion this module applies on its own: any `civ` read whose row
//!    reaches it only after a front-panel (`fp`) action this harness
//!    cannot reproduce (no `press`/`enc`/`pot` steps appear in this
//!    corpus at all) is left out too -- a read step is included only when
//!    nothing but earlier `civ` steps (which this corpus DOES send, in
//!    the same order) could have changed what it reads. A write (`FB`
//!    ack) is always includable regardless of row position: it is an
//!    unconditional SET, not a value that depends on history.
//!
//! Provenance, per the clean-room rule: every fact below is a verbatim
//! quotation of the named row's own `civ(cmd, expect)` tuple in
//! `tools/coverage_705.py` `ROWS` (mechanically extracted from that file,
//! not retyped by hand, to keep the hex exact); the id fact is further
//! corroborated by the already-committed `tools/fw_scripts/
//! ic705_ui_observe.txt`'s `expect-civ 1900` line from a real prior
//! `fw_try` run. Never `icom-emu`, `wfview` or LINCE-7300.

use crate::channel::Capture;
use crate::firmware::parse_hex_bytes_spaced;
use crate::golden::{GoldenRadio, GoldenRecorder};
use crate::radio::{Model, StepOutput};
use crate::script::InputScript;

pub use crate::civ_corpus::CivFact;

/// IC-705 (CI-V address `A4`). See the module docs for the two remaining
/// reasons this is not the whole `coverage_705.py` plan.
pub const IC705_CIV_FACTS: &[CivFact] = &[
    CivFact {
        ask_frame_hex: "fefea4e01900fd",
        reply_hex: "fe fe e0 a4 19 00 a4 fd",
        label: "transceiver-id",
        source: "tools/coverage_705.py ROWS['boot'] (civ 19 00 -> a4); corroborated by \
                 tools/fw_scripts/ic705_ui_observe.txt's own expect-civ 1900 line from a real \
                 prior fw_try run",
    },
    CivFact {
        ask_frame_hex: "fefea4e007fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "baseline-select-vfo-toggle",
        source: "tools/coverage_705.py ROWS['baseline'] (write: civ '07' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e00700fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "baseline-select-vfo-a",
        source: "tools/coverage_705.py ROWS['baseline'] (write: civ '07 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0050000101400fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "baseline-set-freq-14-1",
        source: "tools/coverage_705.py ROWS['baseline'] (write: civ '05 00 00 10 14 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0060102fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "baseline-set-mode-usb",
        source: "tools/coverage_705.py ROWS['baseline'] (write: civ '06 01 02' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e003fd",
        reply_hex: "fe fe e0 a4 03 00 00 10 14 00 fd",
        label: "baseline-read-freq-14-1",
        source: "tools/coverage_705.py ROWS['baseline'] (read: civ '03' -> '00 00 10 14 00')",
    },
    CivFact {
        ask_frame_hex: "fefea4e004fd",
        reply_hex: "fe fe e0 a4 04 01 02 fd",
        label: "baseline-read-mode-usb",
        source: "tools/coverage_705.py ROWS['baseline'] (read: civ '04' -> '01 02')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0050000101400fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "dial-restore-freq-14-1",
        source: "tools/coverage_705.py ROWS['dial'] (write: civ '05 00 00 10 14 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0050040070700fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "bands-set-hf-7074",
        source: "tools/coverage_705.py ROWS['bands'] (write: civ '05 00 40 07 07 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e003fd",
        reply_hex: "fe fe e0 a4 03 00 40 07 07 00 fd",
        label: "bands-read-hf-7074",
        source: "tools/coverage_705.py ROWS['bands'] (read: civ '03' -> '00 40 07 07 00')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0050050125000fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "bands-set-6m-50125",
        source: "tools/coverage_705.py ROWS['bands'] (write: civ '05 00 50 12 50 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e003fd",
        reply_hex: "fe fe e0 a4 03 00 50 12 50 00 fd",
        label: "bands-read-6m-50125",
        source: "tools/coverage_705.py ROWS['bands'] (read: civ '03' -> '00 50 12 50 00')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0050000504501fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "bands-set-2m-145500",
        source: "tools/coverage_705.py ROWS['bands'] (write: civ '05 00 00 50 45 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e003fd",
        reply_hex: "fe fe e0 a4 03 00 00 50 45 01 fd",
        label: "bands-read-2m-145500",
        source: "tools/coverage_705.py ROWS['bands'] (read: civ '03' -> '00 00 50 45 01')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0050000503304fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "bands-set-70cm-433500",
        source: "tools/coverage_705.py ROWS['bands'] (write: civ '05 00 00 50 33 04' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e003fd",
        reply_hex: "fe fe e0 a4 03 00 00 50 33 04 fd",
        label: "bands-read-70cm-433500",
        source: "tools/coverage_705.py ROWS['bands'] (read: civ '03' -> '00 00 50 33 04')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0050000101400fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "bands-restore-freq-14-1",
        source: "tools/coverage_705.py ROWS['bands'] (write: civ '05 00 00 10 14 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0060501fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "mode-set-fm",
        source: "tools/coverage_705.py ROWS['mode'] (write: civ '06 05 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e004fd",
        reply_hex: "fe fe e0 a4 04 05 01 fd",
        label: "mode-read-fm",
        source: "tools/coverage_705.py ROWS['mode'] (read: civ '04' -> '05 01')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0060102fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "mode-set-usb",
        source: "tools/coverage_705.py ROWS['mode'] (write: civ '06 01 02' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e004fd",
        reply_hex: "fe fe e0 a4 04 01 02 fd",
        label: "mode-read-usb",
        source: "tools/coverage_705.py ROWS['mode'] (read: civ '04' -> '01 02')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0271001fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "scope-set-on",
        source: "tools/coverage_705.py ROWS['scope'] (write: civ '27 10 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e02710fd",
        reply_hex: "fe fe e0 a4 27 10 01 fd",
        label: "scope-read-on",
        source: "tools/coverage_705.py ROWS['scope'] (read: civ '27 10' -> '01')",
    },
    CivFact {
        ask_frame_hex: "fefea4e0060501fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "audio-set-mode-fm",
        source: "tools/coverage_705.py ROWS['audio'] (write: civ '06 05 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e014010200fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "audio-set-af-level",
        source: "tools/coverage_705.py ROWS['audio'] (write: civ '14 01 02 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefea4e014030000fd",
        reply_hex: "fe fe e0 a4 fb fd",
        label: "audio-set-rf-level",
        source: "tools/coverage_705.py ROWS['audio'] (write: civ '14 03 00 00' -> 'FB')",
    },
];

/// The generated `.rdscript`: one `civ ASK_FRAME` line per fact, in table
/// order. See `crate::civ_corpus::script`'s docs for why this has no
/// `sleep`/`shot` (those belong to the separate, committed
/// `scripts/705-civ-conformance.rdscript`).
pub fn script() -> InputScript {
    let mut text =
        String::from("# generated by radiodiff::civ_corpus_ic705::script()\n");
    for f in IC705_CIV_FACTS {
        text.push_str(&format!("civ {}\n", f.ask_frame_hex));
    }
    InputScript::parse("705-civ-conformance (generated)", &text)
        .expect("civ_corpus_ic705::script(): must parse under this harness's own grammar")
}

/// The committed golden text for [`script`], built directly from the
/// table's real replies.
pub fn golden_text() -> Result<String, String> {
    let script = script();
    let mut outputs: Vec<StepOutput> = Vec::with_capacity(IC705_CIV_FACTS.len());
    for f in IC705_CIV_FACTS {
        let bytes = parse_hex_bytes_spaced(f.reply_hex)
            .ok_or_else(|| format!("civ_corpus_ic705: fact `{}` has unparseable reply hex `{}`", f.label, f.reply_hex))?;
        outputs.push(StepOutput::none().with(Capture::civ(f.label, bytes)));
    }
    let mut golden = GoldenRadio::from_steps_for(
        Model::Ic705,
        "ic705 CI-V conformance corpus (real firmware captures, civ_corpus_ic705.rs)",
        outputs,
    );
    GoldenRecorder::record(&mut golden, &script)
}

/// The golden for the committed capture script
/// (`scripts/705-civ-conformance.rdscript`), consuming facts in table
/// order for each `civ`/`expect-civ` step; `shot`/`sleep` steps carry no
/// capture at all. Used only by the opt-in live test
/// (`tests/firmware_backend_705_live.rs`).
pub fn capture_script_golden(script: &InputScript) -> Result<String, String> {
    let mut facts = IC705_CIV_FACTS.iter();
    let mut outputs: Vec<StepOutput> = Vec::with_capacity(script.steps.len());
    for step in &script.steps {
        if matches!(step.op.as_str(), "civ" | "expect-civ") {
            let f = facts.next().ok_or_else(|| {
                "capture_script_golden: the script has more civ/expect-civ steps than \
                 IC705_CIV_FACTS has facts for"
                    .to_string()
            })?;
            let bytes = parse_hex_bytes_spaced(f.reply_hex).ok_or_else(|| {
                format!("civ_corpus_ic705: fact `{}` has unparseable reply hex `{}`", f.label, f.reply_hex)
            })?;
            outputs.push(StepOutput::none().with(Capture::civ(f.label, bytes)));
        } else {
            outputs.push(StepOutput::none());
        }
    }
    let mut golden = GoldenRadio::from_steps_for(
        Model::Ic705,
        "ic705 civ conformance capture script (civ_corpus_ic705::capture_script_golden)",
        outputs,
    );
    GoldenRecorder::record(&mut golden, script)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_source_and_the_generated_script_stay_aligned() {
        let script = script();
        assert_eq!(script.steps.len(), IC705_CIV_FACTS.len());
        for (step, fact) in script.steps.iter().zip(IC705_CIV_FACTS) {
            assert_eq!(step.op, "civ");
            assert_eq!(step.args[0], fact.ask_frame_hex);
        }
    }

    #[test]
    fn every_fact_names_a_real_non_private_source() {
        for f in IC705_CIV_FACTS {
            assert!(!f.source.is_empty(), "fact `{}` has no provenance", f.label);
            for banned in ["icom-emu", "wfview", "LINCE"] {
                assert!(
                    !f.source.contains(banned),
                    "fact `{}` cites a disallowed source tree: {}",
                    f.label,
                    f.source
                );
            }
        }
    }

    #[test]
    fn golden_text_round_trips_through_a_fresh_golden_radio() {
        use crate::channel::{CaptureData, Channel};
        use crate::radio::Radio;

        let text = golden_text().unwrap();
        let mut golden = GoldenRadio::parse_for(Model::Ic705, "roundtrip", &text).unwrap();
        golden.reset().unwrap();
        let script = script();
        for (step, fact) in script.steps.iter().zip(IC705_CIV_FACTS) {
            let out = golden.drive(step);
            assert_eq!(out.captures.len(), 1);
            assert_eq!(out.captures[0].channel, Channel::Civ);
            let CaptureData::Civ(frame) = &out.captures[0].data else {
                panic!("expected a CI-V capture");
            };
            assert_eq!(
                frame.bytes,
                parse_hex_bytes_spaced(fact.reply_hex).unwrap(),
                "fact `{}` did not round-trip",
                fact.label
            );
        }
    }
}
