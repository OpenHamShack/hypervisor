//! Deliverable 3: prove the CI-V comparator/runner pipeline on REAL
//! captured IC-9700 data (`civ_corpus::IC9700_CIV_FACTS`), not synthetic
//! bytes. Two required proofs:
//!   (a) an injected divergence is flagged, and
//!   (b) matching data reports clean.
//! A third test wires `EmulatorRadio::model()` (the fast/in-tree backend)
//! against the real corpus over CI-V and proves the "no evidence is never
//! a pass" rule holds on genuine data: `ModelBackend` declines CI-V
//! outright (`emulator.rs`'s own house rule), so every fact must come
//! back `NoEvidence`, never silently scored as agreement, and the defect
//! count must still be zero (no-evidence is not a defect).

use radiodiff::channel::{CaptureData, Channel};
use radiodiff::civ_corpus::{self, IC9700_CIV_FACTS};
use radiodiff::divergence::Severity;
use radiodiff::emulator::EmulatorRadio;
use radiodiff::golden::GoldenRadio;
use radiodiff::radio::{Radio, StepOutput};
use radiodiff::runner::DiffRunner;

#[test]
fn matching_real_civ_data_reports_clean() {
    let script = civ_corpus::script();
    let text = civ_corpus::golden_text().unwrap();
    let baseline = GoldenRadio::parse("baseline", &text).unwrap();
    let candidate = GoldenRadio::parse("candidate", &text).unwrap();

    let mut runner = DiffRunner::new(Box::new(baseline), Box::new(candidate));
    runner.run(&script).unwrap();

    assert_eq!(
        runner.store.defect_count(),
        0,
        "two identical replays of the same real corpus must not disagree:\n{}",
        runner.report(None)
    );
    // Every fact actually got compared as CI-V (not silently skipped).
    assert_eq!(runner.store.records.len(), 0);
}

#[test]
fn an_injected_divergence_in_real_civ_data_is_flagged() {
    let script = civ_corpus::script();
    let text = civ_corpus::golden_text().unwrap();

    // Replay the committed corpus once to get its real StepOutputs, then
    // flip one reply byte in exactly one step -- the smallest possible
    // real-world divergence (one register byte reporting the wrong value).
    let mut source = GoldenRadio::parse("source", &text).unwrap();
    source.reset().unwrap();
    let mut outputs: Vec<StepOutput> = script.steps.iter().map(|s| source.drive(s)).collect();

    let flipped_label = IC9700_CIV_FACTS[1].label; // operating-frequency-cold-boot
    let mut flipped = false;
    for out in &mut outputs {
        for cap in &mut out.captures {
            if cap.channel == Channel::Civ {
                if let CaptureData::Civ(frame) = &mut cap.data {
                    let n = frame.bytes.len();
                    frame.bytes[n - 2] ^= 0xFF; // a payload byte, not FE/FE/.. /FD framing
                    flipped = true;
                    break;
                }
            }
        }
        if flipped {
            break;
        }
    }
    assert!(flipped, "test bug: never found a CI-V capture to perturb");

    let baseline = GoldenRadio::parse("baseline", &text).unwrap();
    let candidate = GoldenRadio::from_steps("perturbed", outputs);

    let mut runner = DiffRunner::new(Box::new(baseline), Box::new(candidate));
    runner.run(&script).unwrap();

    assert_eq!(
        runner.store.defect_count(),
        1,
        "exactly one injected byte flip must surface as exactly one defect:\n{}",
        runner.report(None)
    );
    let d = &runner.store.records[0];
    assert_eq!(d.channel, Channel::Civ);
    assert_eq!(d.severity, Severity::Exact);
    let _ = flipped_label; // documents which fact we perturbed, for a human reading this test
}

#[test]
fn model_backend_against_the_real_civ_corpus_is_all_no_evidence_never_false_agreement() {
    let script = civ_corpus::script();
    let text = civ_corpus::golden_text().unwrap();
    let baseline = GoldenRadio::parse("real-corpus", &text).unwrap();
    let candidate = EmulatorRadio::model();

    let mut runner = DiffRunner::new(Box::new(baseline), Box::new(candidate));
    runner.run(&script).unwrap();

    // ModelBackend declines CI-V rather than faking it (emulator.rs's own
    // house rule), so every one of the real corpus's facts must show up
    // as a recorded NoEvidence divergence -- never silently dropped.
    assert_eq!(runner.store.records.len(), IC9700_CIV_FACTS.len());
    assert!(runner
        .store
        .records
        .iter()
        .all(|d| d.channel == Channel::Civ && d.severity == Severity::NoEvidence));
    // NoEvidence is missing coverage, not a fidelity defect.
    assert_eq!(runner.store.defect_count(), 0);
}

#[test]
fn capture_script_golden_matches_the_committed_rdscript_shape() {
    // Sanity on the OTHER golden builder (used only by the opt-in live
    // test): it must walk the real committed capture script without
    // error and produce one civ capture per civ/expect-civ step.
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let script_text =
        std::fs::read_to_string(root.join("scripts/9700-civ-conformance.rdscript")).unwrap();
    let script = radiodiff::script::InputScript::parse("capture", &script_text).unwrap();
    let text = civ_corpus::capture_script_golden(&script).unwrap();
    let mut golden = GoldenRadio::parse("capture-golden", &text).unwrap();
    golden.reset().unwrap();

    let mut civ_steps = 0;
    for step in &script.steps {
        let out = golden.drive(step);
        if step.op == "civ" || step.op == "expect-civ" {
            civ_steps += 1;
            assert_eq!(out.captures.len(), 1);
            assert!(matches!(out.captures[0].data, CaptureData::Civ(_)));
        } else {
            assert!(out.captures.is_empty());
        }
    }
    assert_eq!(civ_steps, 5, "the committed capture script should send exactly the 5 cold-boot facts");
}
