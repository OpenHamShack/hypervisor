//! The IC-7300 CI-V conformance corpus, built the exact same way as
//! [`crate::civ_corpus`] (the IC-9700's): a generator from one fact
//! table, never a hand-maintained golden file.
//!
//! **Phase 3 expansion (design fork 6 resolved -- see `script.rs`'s
//! module docs and `notes/diff-harness/DESIGN.md` §8): the corpus now
//! covers the full set of `tools/coverage_7300.py` `ROWS` facts this
//! harness's grammar can express, not just the three cold-boot reads
//! Phase 2 shipped.** Phase 2's grammar refused every CI-V command that
//! was not a plain read, so almost all of `coverage_7300.py`'s facts --
//! reached only after a `civ` SET command (tune a frequency, pick a
//! mode, select a VFO, toggle AGC, the attenuator, the scope, ...) --
//! were unreachable. `script.rs` now classifies commands (read /
//! recoverable write / transmit) instead of banning writes outright, so
//! every set-then-read-back fact `coverage_7300.py` documents with no
//! front-panel dependency is included here.
//!
//! **Still not the whole 57-row plan, for reasons independent of the
//! grammar:**
//!
//! 1. `tools/fw_try`'s own argparse still refuses any radio but the
//!    IC-9700 under `--host qemu` (`tools/fw_try:2015`), so this corpus
//!    cannot be grown with a fresh disposable QEMU capture the way
//!    `civ_corpus.rs`'s was, and real IC-7300 hardware is parked until
//!    the maintainer is back (~2 Jan). See the scope assessment in
//!    `notes/diff-harness/DESIGN.md` §8 fork 7.
//! 2. Rows needing RF/power state this harness does not model are
//!    excluded, the same spirit as the 705's coordinator-named 7 gap
//!    rows: `rf-slot`/`rf-tone`/`rx-model` (`requires_rf`), and `power`
//!    (a physical power-cycle; EEPROM persistence across a real restart
//!    is not something this corpus can assert). Rows whose purpose IS
//!    transmit/keying are excluded outright, not merely their TX step:
//!    `tx` (CI-V `1C`), `cw` (`tx=True`; `17 43 51` is a keyer SEND),
//!    `tuner` (CI-V `1C 01`, antenna-tuner key; also "not detected", no
//!    model). The one TX-adjacent step inside an otherwise-safe row
//!    (`voice`'s `civ("28 00 01","FB")`, a voice-memory TX trigger) is
//!    dropped on its own rather than excluding that whole row, since
//!    everything else in it is plain menu display with no CI-V at all.
//!    A further, mechanical exclusion this module applies on its own:
//!    any `civ` read whose row reaches it only after a front-panel
//!    (`fp`) action this harness cannot reproduce (no `press`/`enc`/`pot`
//!    steps appear in this corpus at all) is left out -- a read step is
//!    included only when nothing but earlier `civ` steps (which this
//!    corpus DOES send, in the same order) could have changed what it
//!    reads. A write (`FB` ack) is always includable regardless of row
//!    position: it is an unconditional SET, not a value that depends on
//!    history.
//!
//! Provenance, per the clean-room rule -- every fact below is the named
//! row's own `civ(cmd, expect)` tuple from `tools/coverage_7300.py`
//! `ROWS` (mechanically extracted from that file, not retyped by hand, to
//! keep the hex exact), with the boot id and frequency ones independently
//! corroborated by two more already-committed real captures, never
//! `icom-emu`, `wfview` or LINCE-7300:
//!   - id: also `tools/fw_tests/ic7300-stock/boot.txt`'s `expect-civ
//!     1900` line.
//!   - frequency: also the same file's `expect-civ 03` line and
//!     `tools/civ_watch.md`'s own separate real capture log
//!     (`"IC-7300 Read operating frequency = 14,100,000 Hz"`) -- three
//!     independent real observations agreeing byte-for-byte.

use crate::channel::Capture;
use crate::firmware::parse_hex_bytes_spaced;
use crate::golden::{GoldenRadio, GoldenRecorder};
use crate::radio::{Model, StepOutput};
use crate::script::InputScript;

pub use crate::civ_corpus::CivFact;

/// IC-7300 (CI-V address `94`). See the module docs for why this is
/// three facts rather than several dozen.
pub const IC7300_CIV_FACTS: &[CivFact] = &[
    CivFact {
        ask_frame_hex: "fefe94e01900fd",
        reply_hex: "fe fe e0 94 19 00 94 fd",
        label: "transceiver-id",
        source: "tools/coverage_7300.py ROWS['boot'] (civ 19 00 -> 94, qemu: works); \
                 corroborated by tools/fw_tests/ic7300-stock/boot.txt's own expect-civ 1900 line",
    },
    CivFact {
        ask_frame_hex: "fefe94e003fd",
        reply_hex: "fe fe e0 94 03 00 00 10 14 00 fd",
        label: "boot-frequency-14-1",
        source: "tools/coverage_7300.py ROWS['boot'] (qemu: works); corroborated by \
                 tools/fw_tests/ic7300-stock/boot.txt's expect-civ 03 line and tools/civ_watch.md's \
                 independent real capture log, same frame",
    },
    CivFact {
        ask_frame_hex: "fefe94e004fd",
        reply_hex: "fe fe e0 94 04 01 02 fd",
        label: "boot-mode-usb",
        source: "tools/coverage_7300.py ROWS['boot'] (civ 04 -> 01 02, qemu: works)",
    },
    CivFact {
        ask_frame_hex: "fefe94e0050040070700fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "bandciv-set-7074",
        source: "tools/coverage_7300.py ROWS['band-civ'] (write: civ '05 00 40 07 07 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e003fd",
        reply_hex: "fe fe e0 94 03 00 40 07 07 00 fd",
        label: "bandciv-read-7074",
        source: "tools/coverage_7300.py ROWS['band-civ'] (read: civ '03' -> '00 40 07 07 00')",
    },
    CivFact {
        ask_frame_hex: "fefe94e00603fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "mode-set-cw",
        source: "tools/coverage_7300.py ROWS['mode'] (write: civ '06 03' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0060102fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "mode-set-usb",
        source: "tools/coverage_7300.py ROWS['mode'] (write: civ '06 01 02' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e004fd",
        reply_hex: "fe fe e0 94 04 01 02 fd",
        label: "mode-read-usb",
        source: "tools/coverage_7300.py ROWS['mode'] (read: civ '04' -> '01 02')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0060101fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "filter-set-usb-fil1",
        source: "tools/coverage_7300.py ROWS['filter'] (write: civ '06 01 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e004fd",
        reply_hex: "fe fe e0 94 04 01 01 fd",
        label: "filter-read-usb-fil1",
        source: "tools/coverage_7300.py ROWS['filter'] (read: civ '04' -> '01 01')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0060102fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "filter-set-usb-fil2",
        source: "tools/coverage_7300.py ROWS['filter'] (write: civ '06 01 02' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e00700fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "vfoab-select-vfo-a",
        source: "tools/coverage_7300.py ROWS['vfo-ab'] (write: civ '07 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0050040070700fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "vfoab-set-freq-a-7074",
        source: "tools/coverage_7300.py ROWS['vfo-ab'] (write: civ '05 00 40 07 07 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e00701fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "vfoab-select-vfo-b",
        source: "tools/coverage_7300.py ROWS['vfo-ab'] (write: civ '07 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0050000201400fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "vfoab-set-freq-b-14200",
        source: "tools/coverage_7300.py ROWS['vfo-ab'] (write: civ '05 00 00 20 14 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e003fd",
        reply_hex: "fe fe e0 94 03 00 40 07 07 00 fd",
        label: "vfoab-read-freq-a-isolated-7074",
        source: "tools/coverage_7300.py ROWS['vfo-ab'] (read: civ '03' -> '00 40 07 07 00')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0080002fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "memory-set-ch02",
        source: "tools/coverage_7300.py ROWS['memory'] (write: civ '08 00 02' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e007fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "memory-select-toggle",
        source: "tools/coverage_7300.py ROWS['memory'] (write: civ '07' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e009fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "memory-write-channel",
        source: "tools/coverage_7300.py ROWS['memory'] (write: civ '09' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0050000100700fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "memory-set-freq-7100",
        source: "tools/coverage_7300.py ROWS['memory'] (write: civ '05 00 00 10 07 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e01120fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "att-set-20",
        source: "tools/coverage_7300.py ROWS['att'] (write: civ '11 20' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e011fd",
        reply_hex: "fe fe e0 94 11 20 fd",
        label: "att-read-20",
        source: "tools/coverage_7300.py ROWS['att'] (read: civ '11' -> '20')",
    },
    CivFact {
        ask_frame_hex: "fefe94e01100fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "att-set-off",
        source: "tools/coverage_7300.py ROWS['att'] (write: civ '11 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e01407fd",
        reply_hex: "fe fe e0 94 14 07 01 28 fd",
        label: "pbt-read-default-0128",
        source: "tools/coverage_7300.py ROWS['pbt'] (read: civ '14 07' -> '01 28')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0161201fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "agc-set-fast",
        source: "tools/coverage_7300.py ROWS['agc'] (write: civ '16 12 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e01612fd",
        reply_hex: "fe fe e0 94 16 12 01 fd",
        label: "agc-read-fast",
        source: "tools/coverage_7300.py ROWS['agc'] (read: civ '16 12' -> '01')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0161202fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "agc-set-slow",
        source: "tools/coverage_7300.py ROWS['agc'] (write: civ '16 12 02' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0271001fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "scope-set-on",
        source: "tools/coverage_7300.py ROWS['scope'] (write: civ '27 10 01' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0271000fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "scope-set-off",
        source: "tools/coverage_7300.py ROWS['scope'] (write: civ '27 10 00' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e01a0500210050fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "setwrite-set-beepgain-0050",
        source: "tools/coverage_7300.py ROWS['set-write'] (write: civ '1A 05 00 21 00 50' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e01a050021fd",
        reply_hex: "fe fe e0 94 1a 05 00 21 00 50 fd",
        label: "setwrite-read-beepgain-0050",
        source: "tools/coverage_7300.py ROWS['set-write'] (read: civ '1A 05 00 21' -> '00 50')",
    },
    CivFact {
        ask_frame_hex: "fefe94e01a0500210128fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "setwrite-restore-beepgain-0128",
        source: "tools/coverage_7300.py ROWS['set-write'] (write: civ '1A 05 00 21 01 28' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e00604fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "rtty-set-mode-rtty",
        source: "tools/coverage_7300.py ROWS['rtty'] (write: civ '06 04' -> 'FB')",
    },
    CivFact {
        ask_frame_hex: "fefe94e0060102fd",
        reply_hex: "fe fe e0 94 fb fd",
        label: "rtty-restore-mode-usb",
        source: "tools/coverage_7300.py ROWS['rtty'] (write: civ '06 01 02' -> 'FB')",
    },
];

/// The generated `.rdscript`: one `civ ASK_FRAME` line per fact, in table
/// order. See `crate::civ_corpus::script`'s docs for why this has no
/// `sleep`/`shot` (those belong to the separate, committed
/// `scripts/7300-civ-conformance.rdscript`).
pub fn script() -> InputScript {
    let mut text =
        String::from("# generated by radiodiff::civ_corpus_ic7300::script()\n");
    for f in IC7300_CIV_FACTS {
        text.push_str(&format!("civ {}\n", f.ask_frame_hex));
    }
    InputScript::parse("7300-civ-conformance (generated)", &text)
        .expect("civ_corpus_ic7300::script(): must parse under this harness's own grammar")
}

/// The committed golden text for [`script`], built directly from the
/// table's real replies.
pub fn golden_text() -> Result<String, String> {
    let script = script();
    let mut outputs: Vec<StepOutput> = Vec::with_capacity(IC7300_CIV_FACTS.len());
    for f in IC7300_CIV_FACTS {
        let bytes = parse_hex_bytes_spaced(f.reply_hex)
            .ok_or_else(|| format!("civ_corpus_ic7300: fact `{}` has unparseable reply hex `{}`", f.label, f.reply_hex))?;
        outputs.push(StepOutput::none().with(Capture::civ(f.label, bytes)));
    }
    let mut golden = GoldenRadio::from_steps_for(
        Model::Ic7300,
        "ic7300 CI-V conformance corpus (real firmware captures, civ_corpus_ic7300.rs)",
        outputs,
    );
    GoldenRecorder::record(&mut golden, &script)
}

/// The golden for the committed capture script
/// (`scripts/7300-civ-conformance.rdscript`), consuming facts in table
/// order for each `civ`/`expect-civ` step; `shot`/`sleep` steps carry no
/// capture at all. Used only by the opt-in live test
/// (`tests/firmware_backend_7300_live.rs`).
pub fn capture_script_golden(script: &InputScript) -> Result<String, String> {
    let mut facts = IC7300_CIV_FACTS.iter();
    let mut outputs: Vec<StepOutput> = Vec::with_capacity(script.steps.len());
    for step in &script.steps {
        if matches!(step.op.as_str(), "civ" | "expect-civ") {
            let f = facts.next().ok_or_else(|| {
                "capture_script_golden: the script has more civ/expect-civ steps than \
                 IC7300_CIV_FACTS has facts for"
                    .to_string()
            })?;
            let bytes = parse_hex_bytes_spaced(f.reply_hex).ok_or_else(|| {
                format!("civ_corpus_ic7300: fact `{}` has unparseable reply hex `{}`", f.label, f.reply_hex)
            })?;
            outputs.push(StepOutput::none().with(Capture::civ(f.label, bytes)));
        } else {
            outputs.push(StepOutput::none());
        }
    }
    let mut golden = GoldenRadio::from_steps_for(
        Model::Ic7300,
        "ic7300 civ conformance capture script (civ_corpus_ic7300::capture_script_golden)",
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
        assert_eq!(script.steps.len(), IC7300_CIV_FACTS.len());
        for (step, fact) in script.steps.iter().zip(IC7300_CIV_FACTS) {
            assert_eq!(step.op, "civ");
            assert_eq!(step.args[0], fact.ask_frame_hex);
        }
    }

    #[test]
    fn every_fact_names_a_real_non_private_source() {
        for f in IC7300_CIV_FACTS {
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
        let mut golden = GoldenRadio::parse_for(Model::Ic7300, "roundtrip", &text).unwrap();
        golden.reset().unwrap();
        let script = script();
        for (step, fact) in script.steps.iter().zip(IC7300_CIV_FACTS) {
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
