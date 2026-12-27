//! The IC-9700 CI-V conformance corpus: a GENERATOR, not a hand-maintained
//! golden file.
//!
//! [`IC9700_CIV_FACTS`] is the one source of truth: a table of (full CI-V
//! request frame, the real reply observed for it, where it came from).
//! [`script`] and [`golden_text`] are both DERIVED from that table, so
//! adding a documented command only ever means adding one table row —
//! never hand-editing a `.rdscript` and a `.golden` file in lockstep.
//!
//! **Provenance, per the clean-room rule**: every reply here is either (a)
//! a byte-for-byte quotation of an `expect-civ`/`civ` line already
//! committed in this repo's own `tools/fw_scripts/*.txt` (themselves
//! records of real `fw_try` runs against stock firmware — never from
//! `icom-emu`, `wfview`, LINCE-7300 or any other GPL/private source tree),
//! or (b) captured by this task's own `tools/fw_try --host qemu` run
//! against the IC-9700's stock E1.50 flash. Each [`CivFact`] names its
//! source so a reader can check it without re-running anything.
//!
//! No sidecar files are needed here (DESIGN.md §8 fork 3's sidecar
//! decision is about the BINARY channels — display, I/Q; CI-V replies are
//! already small scalar text, "inline text today" per the channel table in
//! `notes/diff-harness/DESIGN.md` §3). [`golden_text`] is exactly
//! `golden.rs`'s existing text format.

use crate::channel::Capture;
use crate::firmware::parse_hex_bytes_spaced;
use crate::golden::{GoldenRadio, GoldenRecorder};
use crate::radio::StepOutput;
use crate::script::InputScript;

/// One documented CI-V conformance fact.
pub struct CivFact {
    /// The script line this becomes (`civ <hex>`): a full `FE FE .. FD`
    /// request frame, no spaces (this harness's `civ` grammar —
    /// `script.rs` — takes the full frame, not just the command, unlike
    /// `fw_try`'s own `expect-civ` which frames a bare command itself;
    /// using `civ` with a full frame throughout keeps one unambiguous
    /// shape that both tools agree on).
    pub ask_frame_hex: &'static str,
    /// The real reply: space-separated hex bytes, `fe fe .. fd`.
    pub reply_hex: &'static str,
    /// A human label (the command name), for the generated script/report.
    pub label: &'static str,
    /// Where this reply was observed. Never a GPL/private source tree.
    pub source: &'static str,
}

/// IC-9700 (CI-V address `A2`), read commands only — the same `READ_CMDS`
/// set `script.rs::refuse_tx_civ` admits (03 frequency, 04 mode, 15
/// meters, 19 identity, 1A sub-reads), so every row here is parseable and
/// RX-safe under this harness's own grammar.
pub const IC9700_CIV_FACTS: &[CivFact] = &[
    CivFact {
        ask_frame_hex: "fefea2e01900fd",
        reply_hex: "fe fe e0 a2 19 00 a2 fd",
        label: "transceiver-id",
        source: "tools/fw_try --host qemu ic9700 9700E150.dat --script crates/radiodiff/scripts/9700-civ-conformance.rdscript \
                 (this task, 27 Dec 2026, run 20261227-111134-2140344-ic9700-diffharness-civ-corpus2, stock E1.50, cold boot EEPROM)",
    },
    CivFact {
        ask_frame_hex: "fefea2e003fd",
        reply_hex: "fe fe e0 a2 03 00 00 00 45 01 fd",
        label: "operating-frequency-cold-boot",
        source: "tools/fw_try --host qemu ic9700 9700E150.dat --script crates/radiodiff/scripts/9700-civ-conformance.rdscript \
                 (this task, 27 Dec 2026, run 20261227-111134-2140344-ic9700-diffharness-civ-corpus2, stock E1.50, cold boot EEPROM)",
    },
    CivFact {
        ask_frame_hex: "fefea2e004fd",
        reply_hex: "fe fe e0 a2 04 05 01 fd",
        label: "operating-mode-cold-boot",
        source: "tools/fw_try --host qemu ic9700 9700E150.dat --script crates/radiodiff/scripts/9700-civ-conformance.rdscript \
                 (this task, 27 Dec 2026, run 20261227-111134-2140344-ic9700-diffharness-civ-corpus2, stock E1.50, cold boot EEPROM)",
    },
    CivFact {
        ask_frame_hex: "fefea2e01502fd",
        reply_hex: "fe fe e0 a2 15 02 00 00 fd",
        label: "s-meter",
        source: "tools/fw_try --host qemu ic9700 9700E150.dat --script crates/radiodiff/scripts/9700-civ-conformance.rdscript \
                 (this task, 27 Dec 2026, run 20261227-111134-2140344-ic9700-diffharness-civ-corpus2, stock E1.50, cold boot EEPROM, no signal)",
    },
    CivFact {
        ask_frame_hex: "fefea2e01a050001fd",
        reply_hex: "fe fe e0 a2 1a 05 00 01 00 25 fd",
        label: "sub-read-0001",
        source: "tools/fw_try --host qemu ic9700 9700E150.dat --script crates/radiodiff/scripts/9700-civ-conformance.rdscript \
                 (this task, 27 Dec 2026, run 20261227-111134-2140344-ic9700-diffharness-civ-corpus2, stock E1.50, cold boot EEPROM; \
                 this is the same sub-command `tools/fw_try`'s own default `civ()` capture uses -- CIV_FRAMES's `1a 05 00 01`)",
    },
    CivFact {
        ask_frame_hex: "fefea2e003fd",
        reply_hex: "fe fe e0 a2 03 00 00 00 45 01 fd",
        label: "operating-frequency-stock-prep-2m",
        source: "tools/fw_scripts/ic9700-stock-prep-2m-subOFF-pi4.txt:15 (expect-civ 03, stock E1.50, MAIN 145.000 FM, SUB off)",
    },
    CivFact {
        ask_frame_hex: "fefea2e004fd",
        reply_hex: "fe fe e0 a2 04 05 01 fd",
        label: "operating-mode-stock-prep-2m",
        source: "tools/fw_scripts/ic9700-stock-prep-2m-subOFF-pi4.txt:16 (expect-civ 04, stock E1.50, MAIN FM, SUB off)",
    },
];

/// The generated `.rdscript`: one `civ ASK_FRAME` line per [`CivFact`], in
/// table order (which [`golden_text`] relies on for its positional
/// mapping). No `sleep`/`shot` steps — those belong to the separate,
/// committed `scripts/9700-civ-conformance.rdscript`, which is the real
/// capture recipe (it has the settle time a live boot needs); this
/// generated script is for self-testing the comparator/runner machinery
/// against the table with no device/QEMU dependency at all.
pub fn script() -> InputScript {
    let mut text = String::from(
        "# generated by radiodiff::civ_corpus::script() -- see crates/radiodiff/src/civ_corpus.rs\n",
    );
    for f in IC9700_CIV_FACTS {
        text.push_str(&format!("civ {}\n", f.ask_frame_hex));
    }
    InputScript::parse("9700-civ-conformance (generated)", &text)
        .expect("civ_corpus::script(): the generated script must parse under this harness's own grammar")
}

/// The committed golden text (`golden.rs`'s format) for [`script`], built
/// directly from the table's real replies -- never by running anything,
/// so the corpus has no hidden dependency on `fw_try` being available.
/// Reuses [`GoldenRecorder`] (rather than reaching into `golden.rs`'s
/// private serializer) by replaying the table through a [`GoldenRadio`]:
/// the shortest path to the one text format every golden already uses.
pub fn golden_text() -> Result<String, String> {
    let script = script();
    let mut outputs: Vec<StepOutput> = Vec::with_capacity(IC9700_CIV_FACTS.len());
    for f in IC9700_CIV_FACTS {
        let bytes = parse_hex_bytes_spaced(f.reply_hex)
            .ok_or_else(|| format!("civ_corpus: fact `{}` has unparseable reply hex `{}`", f.label, f.reply_hex))?;
        outputs.push(StepOutput::none().with(Capture::civ(f.label, bytes)));
    }
    let mut golden = GoldenRadio::from_steps(
        "ic9700 CI-V conformance corpus (real firmware captures, civ_corpus.rs)",
        outputs,
    );
    GoldenRecorder::record(&mut golden, &script)
}

/// The golden for the COMMITTED capture script
/// (`scripts/9700-civ-conformance.rdscript`), built from the first five
/// (cold-boot) facts in table order — the same order that script sends
/// its `civ` lines. `shot`/`sleep` steps carry no capture at all (not
/// even an `Unavailable`): the firmware backend's own `Unavailable` for
/// Display/Register then has nothing to disagree with (`runner.rs` only
/// records a no-evidence divergence when BOTH sides said something about
/// the channel), so this golden stays silent about channels it was never
/// meant to judge. Used only by the opt-in live test
/// (`tests/firmware_backend_live.rs`); every other test uses the
/// self-contained [`golden_text`]/[`script`] pair above, which has no
/// live dependency at all.
pub fn capture_script_golden(script: &InputScript) -> Result<String, String> {
    let cold_boot = &IC9700_CIV_FACTS[..5];
    let mut facts = cold_boot.iter();
    let mut outputs: Vec<StepOutput> = Vec::with_capacity(script.steps.len());
    for step in &script.steps {
        if matches!(step.op.as_str(), "civ" | "expect-civ") {
            let f = facts.next().ok_or_else(|| {
                "capture_script_golden: the script has more civ/expect-civ steps than this \
                 function has cold-boot facts for"
                    .to_string()
            })?;
            let bytes = parse_hex_bytes_spaced(f.reply_hex).ok_or_else(|| {
                format!("civ_corpus: fact `{}` has unparseable reply hex `{}`", f.label, f.reply_hex)
            })?;
            outputs.push(StepOutput::none().with(Capture::civ(f.label, bytes)));
        } else {
            outputs.push(StepOutput::none());
        }
    }
    let mut golden = GoldenRadio::from_steps(
        "ic9700 civ conformance capture script, cold boot (civ_corpus::capture_script_golden)",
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
        assert_eq!(script.steps.len(), IC9700_CIV_FACTS.len());
        for (step, fact) in script.steps.iter().zip(IC9700_CIV_FACTS) {
            assert_eq!(step.op, "civ");
            assert_eq!(step.args[0], fact.ask_frame_hex);
        }
    }

    #[test]
    fn every_fact_names_a_real_non_private_source() {
        for f in IC9700_CIV_FACTS {
            assert!(
                !f.source.is_empty(),
                "fact `{}` has no provenance",
                f.label
            );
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
        let mut golden = GoldenRadio::parse("roundtrip", &text).unwrap();
        golden.reset().unwrap();
        let script = script();
        for (step, fact) in script.steps.iter().zip(IC9700_CIV_FACTS) {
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
