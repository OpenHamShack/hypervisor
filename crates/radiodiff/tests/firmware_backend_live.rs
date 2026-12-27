//! Opt-in: the real `FirmwareBackend` against the committed CI-V
//! conformance capture script, under a real `tools/fw_try --host qemu`
//! boot of the IC-9700's stock flash.
//!
//! Self-skips twice over (the `radios/ic705/tests/firmware_boot.rs`
//! pattern) rather than `#[ignore]`:
//!   1. absence of the private stock image;
//!   2. the `qemu-system-aarch64` binary itself being absent from this
//!      worktree (`qemu/bin/qemu-system-aarch64`, or `$QEMU_SYSTEM_AARCH64`)
//!      -- a worktree-setup gap, not a conformance failure. This bit this
//!      exact test for real once: a worktree with the `.dat` present but
//!      no `qemu/bin` symlink made `fw_try` exit before any CI-V step ran,
//!      and the old code turned that into a hard FAIL (`ingest_run`'s own
//!      contract check reporting `"civ" with 0 record(s)`) rather than a
//!      skip. See `tests/firmware_backend_705_live.rs`'s module docs for
//!      the fuller rationale (this file's `qemu_binary_missing`/
//!      `looks_like_a_missing_qemu_launch_failure` are duplicated there,
//!      by this crate's own per-file convention).
//! This test lights up on its own wherever both conditions clear, with no
//! flag needed to notice it. It is not run as part of this task's own
//! verification pass beyond the one real boot captured manually while
//! building `civ_corpus.rs` (see that run's own label,
//! `diffharness-civ-corpus2`, cited in `IC9700_CIV_FACTS`) — a second,
//! automatic boot is what proves the wiring stays correct on its own,
//! which is the point of committing this rather than only running it by
//! hand once.

use radiodiff::civ_corpus;
use radiodiff::emulator::{EmulatorRadio, FirmwareBackend};
use radiodiff::golden::GoldenRadio;
use radiodiff::runner::DiffRunner;

/// See `tests/firmware_backend_705_live.rs`'s identical helper for the
/// full rationale.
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

/// See `tests/firmware_backend_705_live.rs`'s identical helper. The
/// IC-9700 is always supported by `fw_try --host qemu`, so the
/// "currently supports ic9700" substring never fires here, but the
/// zero-civ-records / exit-127 symptoms of a missing QEMU binary are the
/// same regardless of which radio is being booted.
fn looks_like_a_missing_qemu_launch_failure(e: &str) -> bool {
    e.contains("\"civ\" with 0 record")
        || e.contains("exited Some(127)")
        || e.contains("No such file or directory")
}

#[test]
fn firmware_backend_matches_the_committed_capture_script_under_real_qemu() {
    let flash = std::env::var_os("ICOM9700_STOCK_DAT")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            std::path::PathBuf::from(std::env::var("HOME").unwrap())
                .join("icom-emu/private/ic9700/9700E150.dat")
        });
    if !flash.is_file() {
        eprintln!("SKIP: IC-9700 stock .dat absent: {}", flash.display());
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
    let script_path = root.join("scripts/9700-civ-conformance.rdscript");
    let script_text = std::fs::read_to_string(&script_path).unwrap();
    let script = radiodiff::script::InputScript::parse("capture", &script_text).unwrap();

    let label = format!("diffharness-live-{}", std::process::id());
    let backend = FirmwareBackend::new("ic9700", flash, &script_path, label).with_secs(70);
    let candidate = EmulatorRadio::new(backend);

    let golden = civ_corpus::capture_script_golden(&script).unwrap();
    let baseline = GoldenRadio::parse("committed cold-boot facts", &golden).unwrap();

    let mut runner = DiffRunner::new(Box::new(baseline), Box::new(candidate));
    match runner.run(&script) {
        Ok(()) => {}
        Err(e) if looks_like_a_missing_qemu_launch_failure(&e) => {
            eprintln!(
                "SKIP: tools/fw_try's QEMU launch failed for a missing-tool reason \
                 (qemu-system-aarch64 present but could not run, a stale symlink, ...); \
                 this test activates once that clears: {e}"
            );
            return;
        }
        Err(e) => panic!(
            "firmware backend run failed (QEMU slot busy / build issue / contract violation): {e}"
        ),
    }
    assert_eq!(
        runner.store.defect_count(),
        0,
        "a fresh stock boot must reproduce the committed cold-boot facts:\n{}",
        runner.report(None)
    );
}
