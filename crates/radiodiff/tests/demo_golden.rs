//! The emulator-vs-golden demo: the rig proving itself with no hardware.
//!
//! The golden is the emulator model backend's OWN captured output, committed
//! as the baseline. Diffing the emulator against it must yield zero
//! divergences — that is the end-to-end proof that the script parser, the
//! model backend, the capture forms, the comparators, the divergence store
//! and the runner all agree. The CI-V comparator and the no-evidence path
//! are proven through the same runner with programmatic goldens, since the
//! model backend has no CI-V codec (the firmware backend answers CI-V).
//!
//! House rule honoured: these tests EXECUTE the harness (record, diff,
//! perturb) and assert on behaviour — never on source text.

use radiodiff::channel::{Capture, CaptureData, Channel};
use radiodiff::compare::{Attribution, Tolerances};
use radiodiff::divergence::Severity;
use radiodiff::emulator::EmulatorRadio;
use radiodiff::golden::{GoldenRadio, GoldenRecorder};
use radiodiff::radio::{Radio, StepOutput};
use radiodiff::{DiffRunner, InputScript};

const SCRIPTS: &[&str] = &[
    "9700-boot",
    "9700-civ-roundtrip",
    "9700-tune",
    "9700-mode-change",
    "9700-scope",
];

fn load(name: &str) -> InputScript {
    let path = format!("{}/scripts/{name}.rdscript", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("reading {path}: {e}"));
    InputScript::parse(name, &text).unwrap_or_else(|e| panic!("parsing {name}: {e}"))
}

/// Drive a fresh model emulator over a script, collecting per-step outputs.
fn drive_model(script: &InputScript) -> Vec<StepOutput> {
    let mut emu = EmulatorRadio::model();
    emu.reset().unwrap();
    script.steps.iter().map(|s| emu.drive(s)).collect()
}

#[test]
fn every_seed_script_records_and_self_diffs_clean() {
    for name in SCRIPTS {
        let script = load(name);
        // Record the model's own output as the golden baseline.
        let mut emu = EmulatorRadio::model();
        let golden_text = GoldenRecorder::record(&mut emu, &script).unwrap();
        let golden = GoldenRadio::parse(format!("{name}.golden"), &golden_text).unwrap();

        // Diff a fresh emulator against that baseline.
        let mut runner = DiffRunner::new(Box::new(golden), Box::new(EmulatorRadio::model()));
        runner.run(&script).unwrap();

        assert_eq!(
            runner.store.defect_count(),
            0,
            "{name}: emulator must agree with its own golden:\n{}",
            runner.report(None)
        );
    }
}

#[test]
fn the_emulator_matches_its_committed_golden_baselines() {
    // The committed tests/data/*.golden files were recorded from this same
    // model backend (`radiodiff record`). Diffing the emulator against them
    // must be clean: a regression guard against any change that silently
    // alters the model's output, and the concrete "golden = the emulator's
    // own captured output, committed" proof.
    for name in SCRIPTS {
        let script = load(name);
        let path = format!("{}/tests/data/{name}.golden", env!("CARGO_MANIFEST_DIR"));
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| {
            panic!("missing committed golden {path}: {e} (run `radiodiff record`)")
        });
        let golden = GoldenRadio::parse(path, &text).unwrap();
        let mut runner = DiffRunner::new(Box::new(golden), Box::new(EmulatorRadio::model()));
        runner.run(&script).unwrap();
        assert_eq!(
            runner.store.defect_count(),
            0,
            "{name}: emulator drifted from its committed baseline:\n{}",
            runner.report(None)
        );
    }
}

#[test]
fn the_register_channel_is_actually_exercised_not_vacuously_green() {
    // At least one seed script must produce a register capture, or the
    // clean diff above would prove nothing.
    let outs = drive_model(&load("9700-tune"));
    let register_caps: usize = outs
        .iter()
        .flat_map(|o| &o.captures)
        .filter(|c| c.channel == Channel::Register)
        .count();
    assert!(
        register_caps >= 2,
        "tune script should snapshot the register channel twice"
    );
}

#[test]
fn a_tune_is_visible_in_the_committed_register_baseline() {
    // The pre-tune and post-tune register snapshots must differ, so the
    // register channel carries real state, not constant zeros.
    let outs = drive_model(&load("9700-tune"));
    let traces: Vec<_> = outs
        .iter()
        .flat_map(|o| &o.captures)
        .filter_map(|c| match &c.data {
            CaptureData::Register(t) => Some(t.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(traces.len(), 2);
    assert_ne!(
        traces[0], traces[1],
        "the tune must move the register state"
    );
}

#[test]
fn a_perturbed_register_word_is_caught_as_an_exact_divergence() {
    let script = load("9700-tune");
    // Golden = the model's output, with one register snapshot's first probe
    // value flipped. Diffing the real model against it must flag exactly
    // that register divergence, at EXACT severity.
    let mut outs = drive_model(&script);
    let mut perturbed = false;
    for out in &mut outs {
        for cap in &mut out.captures {
            if let CaptureData::Register(t) = &mut cap.data {
                if let Some(p) = t.probes.first_mut() {
                    p.1 ^= 0xDEAD_BEEF;
                    perturbed = true;
                }
            }
        }
    }
    assert!(perturbed, "expected a register capture to perturb");

    let golden = GoldenRadio::from_steps("perturbed", outs);
    let mut runner = DiffRunner::new(Box::new(golden), Box::new(EmulatorRadio::model()));
    runner.run(&script).unwrap();

    let reg_exacts: Vec<_> = runner
        .store
        .records
        .iter()
        .filter(|d| d.channel == Channel::Register && d.severity == Severity::Exact)
        .collect();
    assert!(
        !reg_exacts.is_empty(),
        "a changed register word must be caught:\n{}",
        runner.report(None)
    );
    assert!(reg_exacts.iter().any(|d| d.locus.starts_with("probe")));
}

#[test]
fn the_civ_comparator_runs_through_the_runner_and_catches_a_changed_reply() {
    // A one-step script; both goldens replay by cursor, so the step content
    // only has to drive one capture point.
    let script = InputScript::parse("civ-demo", "civ fefea2e003fd\n").unwrap();
    let reply = vec![
        0xFE, 0xFE, 0xE0, 0xA2, 0x03, 0x00, 0x00, 0x00, 0x45, 0x01, 0xFD,
    ];

    let baseline = || StepOutput::none().with(Capture::civ("freq", reply.clone()));

    // Identical replies: clean.
    {
        let mut r = DiffRunner::new(
            Box::new(GoldenRadio::from_steps("ref", vec![baseline()])),
            Box::new(GoldenRadio::from_steps("cand", vec![baseline()])),
        );
        r.run(&script).unwrap();
        assert_eq!(
            r.store.count(),
            0,
            "identical CI-V replies must not diverge"
        );
    }

    // One byte changed: one EXACT civ divergence.
    {
        let mut changed = reply.clone();
        changed[8] = 0x50; // the frequency BCD differs
        let mut r = DiffRunner::new(
            Box::new(GoldenRadio::from_steps("ref", vec![baseline()])),
            Box::new(GoldenRadio::from_steps(
                "cand",
                vec![StepOutput::none().with(Capture::civ("freq", changed))],
            )),
        );
        r.run(&script).unwrap();
        assert_eq!(r.store.defect_count(), 1);
        assert_eq!(r.store.records[0].channel, Channel::Civ);
        assert_eq!(r.store.records[0].severity, Severity::Exact);
    }
}

#[test]
fn a_channel_only_the_baseline_has_is_surfaced_as_no_evidence() {
    // Baseline (golden) produced a CI-V reply; the candidate (model
    // emulator) declines CI-V. That must appear as a NoEvidence record, not
    // be silently scored as agreement — and it must not count as a defect.
    let script = InputScript::parse("na-demo", "civ fefea2e003fd\n").unwrap();
    let reply = vec![
        0xFE, 0xFE, 0xE0, 0xA2, 0x03, 0x00, 0x00, 0x00, 0x45, 0x01, 0xFD,
    ];
    let golden = GoldenRadio::from_steps(
        "ref",
        vec![StepOutput::none().with(Capture::civ("freq", reply))],
    );

    let mut r = DiffRunner::new(Box::new(golden), Box::new(EmulatorRadio::model()));
    r.run(&script).unwrap();

    assert_eq!(
        r.store.defect_count(),
        0,
        "no-evidence is not a fidelity defect"
    );
    assert!(
        r.store
            .records
            .iter()
            .any(|d| d.channel == Channel::Civ && d.severity == Severity::NoEvidence),
        "the missing CI-V channel must be surfaced:\n{}",
        r.store.report(None)
    );
}

#[test]
fn tolerances_carry_the_reused_faithful_rx_and_picture_constants() {
    // Execute the policy (not assert on text): the documented house values
    // must be the defaults the comparators use.
    let t = Tolerances::default();
    assert_eq!(t.picture_channel, 24);
    assert_eq!(t.picture_fraction, 0.60);
    assert_eq!(t.flat_panel_colours, 8);
    assert_eq!(t.scope_peak_bins, 1);
    // And an Attribution is constructible (used by every comparator).
    let _ = Attribution {
        script: "s".into(),
        step_line_no: 1,
        step: "x".into(),
        label: "l".into(),
    };
}
