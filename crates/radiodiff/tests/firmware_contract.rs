//! Fixture tests for the pinned `fw_try` artefact contract
//! (`src/firmware.rs::ingest_run`). No subprocess, no QEMU: each fixture
//! under `tests/data/fw_contract_*` is a hand-built `summary.json` (plus
//! sidecar PNGs where the contract needs one), standing in for a real
//! `fw_try` run directory. House rule honoured: every assertion here
//! executes `ingest_run` and inspects its *behaviour* (the `Result`, the
//! captures/`Unavailable` records it returns) -- never reads a fixture's
//! JSON text and calls that a test.

use radiodiff::channel::{CaptureData, Channel};
use radiodiff::firmware::ingest_run;
use radiodiff::script::InputScript;

fn fixture(name: &str) -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("tests/data/{name}"))
}

fn script(text: &str) -> InputScript {
    InputScript::parse("t", text).unwrap()
}

#[test]
fn a_compliant_run_ingests_civ_and_declines_display_and_register_loudly_not_silently() {
    let script = script("shot before\nciv fefea2e003fd\nshot after\n");
    let outputs = ingest_run(&fixture("fw_contract_ok"), &script, "ic9700").unwrap();
    assert_eq!(outputs.len(), 3);

    // Step 0 ("shot before"): no CI-V, but Display and Register are each
    // *stated* unavailable -- never silently empty.
    assert!(outputs[0].captures.is_empty());
    let reasons: Vec<Channel> = outputs[0].unavailable.iter().map(|u| u.channel).collect();
    assert!(reasons.contains(&Channel::Display));
    assert!(reasons.contains(&Channel::Register));

    // Step 1 ("civ ..."): exactly the real reply bytes, and Register is
    // still unavailable (the contract has no register channel at all).
    assert_eq!(outputs[1].captures.len(), 1);
    let CaptureData::Civ(frame) = &outputs[1].captures[0].data else {
        panic!("expected a CI-V capture");
    };
    assert_eq!(
        frame.bytes,
        vec![0xfe, 0xfe, 0xe0, 0xa2, 0x03, 0x00, 0x00, 0x00, 0x45, 0x01, 0xfd]
    );
    assert!(outputs[1]
        .unavailable
        .iter()
        .any(|u| u.channel == Channel::Register));
    assert!(!outputs[1]
        .unavailable
        .iter()
        .any(|u| u.channel == Channel::Civ));

    // Step 2 ("shot after"): same shape as step 0.
    assert!(outputs[2].captures.is_empty());
    assert!(outputs[2]
        .unavailable
        .iter()
        .any(|u| u.channel == Channel::Display));
}

#[test]
fn a_crashed_run_fails_the_whole_ingest_rather_than_handing_back_partial_captures() {
    let script = script("shot before\nciv fefea2e003fd\nshot after\n");
    let err = ingest_run(&fixture("fw_contract_crash"), &script, "ic9700").unwrap_err();
    assert!(err.contains("crash"), "error should name the crash: {err}");
}

#[test]
fn a_radio_mismatch_between_the_contract_and_the_caller_is_a_hard_error() {
    let script = script("civ fefea2e003fd\n");
    let err = ingest_run(&fixture("fw_contract_wrong_radio"), &script, "ic9700").unwrap_err();
    assert!(
        err.contains("ic7300") && err.contains("ic9700"),
        "error should name both radios: {err}"
    );
}

#[test]
fn a_civ_record_count_mismatch_is_a_hard_error_not_a_best_effort_zip() {
    // The script asks for two civ replies; the fixture's summary.json has
    // only one record. Silently zipping the shorter list would attribute
    // the wrong reply to the wrong request -- this must fail loud instead.
    let script = script("civ fefea2e003fd\nciv fefea2e004fd\n");
    let err = ingest_run(&fixture("fw_contract_civ_mismatch"), &script, "ic9700").unwrap_err();
    assert!(err.contains('2') && err.contains('1'), "error should name both counts: {err}");
}

#[test]
fn a_missing_sidecar_png_is_a_hard_error_even_though_the_hash_is_present() {
    let script = script("shot before\n");
    let err = ingest_run(&fixture("fw_contract_missing_png"), &script, "ic9700").unwrap_err();
    assert!(err.contains("before"), "error should name the shot: {err}");
}

#[test]
fn a_null_lcd_hash_is_unavailable_not_an_error_fw_try_itself_could_not_read_the_plane() {
    // "lcd": {"before": null} -- fw_try's own `lcd_png` returning None
    // (`tools/fw_try`: "no LCD plane available"). This is a real, honest
    // absence of evidence, not a contract violation, so it must come back
    // as an `Unavailable`, never as an `Err` that would abort the whole run.
    let script = script("shot before\n");
    let outputs = ingest_run(&fixture("fw_contract_null_lcd"), &script, "ic9700").unwrap();
    assert_eq!(outputs.len(), 1);
    assert!(outputs[0].captures.is_empty());
    assert!(outputs[0]
        .unavailable
        .iter()
        .any(|u| u.channel == Channel::Display));
}

#[test]
fn find_run_dir_and_invoke_contract_examples_from_this_tasks_own_real_capture() {
    // Confirms this module's docs against the genuine `fw_try --host qemu`
    // run this task captured (27 Dec 2026, IC-9700 stock E1.50): the
    // "summary in ..." line it actually prints, verbatim.
    let stdout = "fw_try: QEMU slot 1 of 8\n\
                  fw_try: QEMU MAIN after 8.21 wall seconds; scripts use device time\n\
                  fw_try: run 20261227-111134-2140344-ic9700-diffharness-civ-corpus2: decode_s 0.01, hv_s 0.01, pack_s 0.08, to_main_s 8.21, total_s 390.67\n\
                  fw_try: summary in /home/x/private/fw/runs/20261227-111134-2140344-ic9700-diffharness-civ-corpus2/summary.json\n\
                  fw_try: PASS: /home/x/private/fw/runs/20261227-111134-2140344-ic9700-diffharness-civ-corpus2\n";
    let dir = radiodiff::firmware::find_run_dir(stdout).unwrap();
    assert_eq!(
        dir,
        std::path::PathBuf::from(
            "/home/x/private/fw/runs/20261227-111134-2140344-ic9700-diffharness-civ-corpus2"
        )
    );
}
