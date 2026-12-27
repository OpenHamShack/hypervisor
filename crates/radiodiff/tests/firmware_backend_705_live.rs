//! Opt-in: the real `FirmwareBackend` against the committed IC-705 CI-V
//! conformance capture script, under a real `tools/fw_try --host qemu`
//! boot.
//!
//! Self-skips three times over, for three independent reasons, the same
//! way `tests/firmware_backend_live.rs` (IC-9700) now does too:
//!   1. absence of the private IC-705 stock `.dat` (the ic705 precedent,
//!      `radios/ic705/tests/firmware_boot.rs`);
//!   2. `tools/fw_try --host qemu` refusing any radio but the IC-9700
//!      (`tools/fw_try:2015`). This is the live, environmental version of
//!      the same fact `civ_corpus_ic705.rs`'s module docs record;
//!   3. the `qemu-system-aarch64` binary itself being absent from this
//!      worktree (`qemu/bin/qemu-system-aarch64`, or `$QEMU_SYSTEM_AARCH64`)
//!      -- a worktree-setup gap, not a conformance failure. Phase 2 hit
//!      this for real on the IC-9700 live test: `fw_try` exits before any
//!      CI-V step runs, so `ingest_run`'s own contract check reports
//!      `"civ" with 0 record(s)`, which used to hard-FAIL this test
//!      rather than skip it. [`qemu_binary_missing`] checks for the gap
//!      up front; [`looks_like_a_missing_qemu_launch_failure`] also
//!      catches the symptom from `runner.run`'s `Err` as a second line of
//!      defense, in case the binary exists but still cannot launch.
//! This test lights up on its own the moment every condition clears, with
//! no flag needed to notice it.
use radiodiff::civ_corpus_ic705;
use radiodiff::emulator::{EmulatorRadio, FirmwareBackend};
use radiodiff::golden::GoldenRadio;
use radiodiff::radio::Model;
use radiodiff::runner::DiffRunner;

/// `qemu/bin/qemu-system-aarch64` relative to the repo root (two levels
/// up from this crate), or `$QEMU_SYSTEM_AARCH64` if that is set --
/// mirrors the memory-capped invocation template's own
/// `--setenv=QEMU_SYSTEM_AARCH64=...` convention. Absence means `fw_try`'s
/// QEMU launch cannot even start, which is a worktree-setup gap, not a
/// conformance failure -- see the module docs.
fn qemu_binary_missing() -> bool {
    let candidate = std::env::var_os("QEMU_SYSTEM_AARCH64")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .parent()
                .and_then(std::path::Path::parent)
                .expect("crates/radiodiff has two ancestors: crates/, then the repo root")
                .join("qemu/bin/qemu-system-aarch64")
        });
    !candidate.is_file()
}

/// A second, environmental line of defense alongside [`qemu_binary_missing`]'s
/// proactive check: if `fw_try`'s QEMU launch still failed for any
/// missing-tool reason (the binary existed but could not run, a stale
/// symlink, ...), `ingest_run`'s contract check reports zero CI-V records
/// for a script that has some, or the process exits 127 ("command not
/// found") -- both are a launch failure, not a conformance failure.
fn looks_like_a_missing_qemu_launch_failure(e: &str) -> bool {
    e.contains("currently supports ic9700")
        || e.contains("\"civ\" with 0 record")
        || e.contains("exited Some(127)")
        || e.contains("No such file or directory")
}

#[test]
fn firmware_backend_matches_the_committed_capture_script_under_real_qemu() {
    let flash = std::env::var_os("ICOM705_STOCK_DAT")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            std::path::PathBuf::from(std::env::var("HOME").unwrap())
                .join("icom-emu/private/ic705/705E140.dat")
        });
    if !flash.is_file() {
        eprintln!("SKIP: IC-705 stock .dat absent: {}", flash.display());
        return;
    }
    if qemu_binary_missing() {
        eprintln!(
            "SKIP: qemu-system-aarch64 absent (checked $QEMU_SYSTEM_AARCH64 and \
             qemu/bin/qemu-system-aarch64); fw_try's QEMU launch would fail before any CI-V step runs"
        );
        return;
    }

    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let script_path = root.join("scripts/705-civ-conformance.rdscript");
    let script_text = std::fs::read_to_string(&script_path).unwrap();
    let script = radiodiff::script::InputScript::parse("capture", &script_text).unwrap();

    let label = format!("diffharness-705-live-{}", std::process::id());
    let backend = FirmwareBackend::new("ic705", flash, &script_path, label).with_secs(70);
    let candidate = EmulatorRadio::new(backend);

    let golden = civ_corpus_ic705::capture_script_golden(&script).unwrap();
    let baseline = GoldenRadio::parse_for(Model::Ic705, "committed cold-boot facts", &golden).unwrap();

    let mut runner = DiffRunner::new(Box::new(baseline), Box::new(candidate));
    match runner.run(&script) {
        Ok(()) => {}
        Err(e) if looks_like_a_missing_qemu_launch_failure(&e) => {
            eprintln!(
                "SKIP: tools/fw_try --host qemu either does not support ic705 yet \
                 (tools/fw_try:2015) or its QEMU launch failed for a missing-tool reason; \
                 this test activates once that clears: {e}"
            );
            return;
        }
        Err(e) => panic!("firmware backend run failed: {e}"),
    }
    assert_eq!(
        runner.store.defect_count(),
        0,
        "a fresh stock boot must reproduce the committed cold-boot facts:\n{}",
        runner.report(None)
    );
}
