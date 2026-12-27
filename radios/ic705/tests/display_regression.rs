//! Display-regression wrapper for the IC-705 (parity dimension 3):
//! launches tests/display_regression.py, which boots the stock E1.40
//! image via firmware_rx.py --boot-only (the same path firmware_boot.rs
//! already exercises) and compares the rendered operating screen against
//! a private, gitignored self-consistency golden under
//! private/ic705/board-lcd/ - see that script's module docstring for why
//! it is self-consistency-only (no real-board capture exists yet) and
//! exact pixel equality rather than best-of-several (fully deterministic
//! Unicorn boot, no board-to-board variance to tolerate).
//!
//! Self-skips like firmware_boot.rs: absence of ICOM705_FLASH/private
//! flash is the only skip condition, no #[ignore], so a bare checkout
//! stays green with zero operator action. The Python script ALSO skips
//! cleanly (exit 0) on its own first run when no golden exists yet - it
//! captures one and returns - so this test only starts asserting pixel
//! identity once a golden already exists from a prior run.
use std::{path::PathBuf, process::Command};

#[test]
fn boot_screen_matches_self_consistency_golden() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let flash = std::env::var_os("ICOM705_FLASH")
        .map(PathBuf::from)
        .unwrap_or_else(|| root.join("private/ic705/flash.bin"));
    if !flash.is_file() {
        eprintln!("SKIP: IC-705 main flash absent: {}", flash.display());
        return;
    }
    let python = std::env::var_os("ICOM705_PYTHON").unwrap_or_else(|| "python3".into());
    let mut run = Command::new(python);
    run.arg(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/display_regression.py"))
        .arg("--flash")
        .arg(&flash);
    if let Some(model) = std::env::var_os("ICOM705_HOST_MODEL") {
        run.arg("--model").arg(model);
    }
    assert!(
        run.status()
            .expect("launch IC-705 display regression")
            .success()
    );
}
