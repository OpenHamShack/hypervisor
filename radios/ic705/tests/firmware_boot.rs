//! Opt-in stock loader/main regression against the production Board.
//! Firmware and LCD/RAM evidence remain in ignored private/out/.
//!
//! Self-skips (like the IC-7610/IC-9700 firmware tests) rather than using
//! #[ignore]: absence of the private image is the only skip condition, so
//! this test lights up on its own the moment private/ic705/flash.bin (or
//! ICOM705_FLASH) exists, with no flag needed to notice it.
use std::{path::PathBuf, process::Command};

#[test]
fn stock_cold_boot_has_no_version_warning_or_arm_abort() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let flash = std::env::var_os("ICOM705_FLASH")
        .map(PathBuf::from)
        .unwrap_or_else(|| root.join("private/ic705/flash.bin"));
    if !flash.is_file() {
        eprintln!("SKIP: IC-705 main flash absent: {}", flash.display());
        return;
    }
    let python = std::env::var_os("ICOM705_PYTHON").unwrap_or_else(|| "python3".into());
    let run_id = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let output = root.join(format!(
        "private/out/ihv-705hostboot/boot-{}-{run_id}",
        std::process::id()
    ));
    let mut run = Command::new(python);
    run.arg(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware_rx.py"))
        .arg("--flash")
        .arg(&flash)
        .args([
            "--boot-only",
            "--seconds",
            "40",
            "--wall-seconds",
            "1800",
            "--out",
        ])
        .arg(output);
    if let Some(model) = std::env::var_os("ICOM705_HOST_MODEL") {
        run.arg("--model").arg(model);
    }
    assert!(
        run.status()
            .expect("launch native cold boot regression")
            .success()
    );
}
