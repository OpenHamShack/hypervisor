//! The IC-7300 analogue of `tests/civ_corpus_conformance.rs`: the same
//! three DiffRunner proofs, on the (smaller, genuinely-sourced) IC-7300
//! corpus. See `civ_corpus_ic7300.rs`'s module docs for why it is two
//! facts rather than several.

use radiodiff::channel::{CaptureData, Channel};
use radiodiff::civ_corpus_ic7300::{self, IC7300_CIV_FACTS};
use radiodiff::divergence::Severity;
use radiodiff::emulator::EmulatorRadio;
use radiodiff::golden::GoldenRadio;
use radiodiff::radio::{Model, Radio, StepOutput};
use radiodiff::runner::DiffRunner;

#[test]
fn matching_real_civ_data_reports_clean() {
    let script = civ_corpus_ic7300::script();
    let text = civ_corpus_ic7300::golden_text().unwrap();
    let baseline = GoldenRadio::parse_for(Model::Ic7300, "baseline", &text).unwrap();
    let candidate = GoldenRadio::parse_for(Model::Ic7300, "candidate", &text).unwrap();

    let mut runner = DiffRunner::new(Box::new(baseline), Box::new(candidate));
    runner.run(&script).unwrap();

    assert_eq!(
        runner.store.defect_count(),
        0,
        "two identical replays of the same real corpus must not disagree:\n{}",
        runner.report(None)
    );
    assert_eq!(runner.store.records.len(), 0);
}

#[test]
fn an_injected_divergence_in_real_civ_data_is_flagged() {
    let script = civ_corpus_ic7300::script();
    let text = civ_corpus_ic7300::golden_text().unwrap();

    let mut source = GoldenRadio::parse_for(Model::Ic7300, "source", &text).unwrap();
    source.reset().unwrap();
    let mut outputs: Vec<StepOutput> = script.steps.iter().map(|s| source.drive(s)).collect();

    let mut flipped = false;
    for out in &mut outputs {
        for cap in &mut out.captures {
            if cap.channel == Channel::Civ {
                if let CaptureData::Civ(frame) = &mut cap.data {
                    let n = frame.bytes.len();
                    frame.bytes[n - 2] ^= 0xFF;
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

    let baseline = GoldenRadio::parse_for(Model::Ic7300, "baseline", &text).unwrap();
    let candidate = GoldenRadio::from_steps_for(Model::Ic7300, "perturbed", outputs);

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
}

#[test]
fn null_model_backend_against_the_real_civ_corpus_is_all_no_evidence_never_false_agreement() {
    let script = civ_corpus_ic7300::script();
    let text = civ_corpus_ic7300::golden_text().unwrap();
    let baseline = GoldenRadio::parse_for(Model::Ic7300, "real-corpus", &text).unwrap();
    let candidate = EmulatorRadio::null_model(Model::Ic7300);
    assert_eq!(candidate.descriptor().model, Model::Ic7300);

    let mut runner = DiffRunner::new(Box::new(baseline), Box::new(candidate));
    runner.run(&script).unwrap();

    // IC-7300 has no in-tree component model wired into this harness
    // (its fpga.rs models RF signal paths, not a committed register
    // mailbox) so NullModelBackend is honest: every fact must show up as
    // a recorded NoEvidence divergence, never silently dropped.
    assert_eq!(runner.store.records.len(), IC7300_CIV_FACTS.len());
    assert!(runner
        .store
        .records
        .iter()
        .all(|d| d.channel == Channel::Civ && d.severity == Severity::NoEvidence));
    assert_eq!(runner.store.defect_count(), 0);
}
