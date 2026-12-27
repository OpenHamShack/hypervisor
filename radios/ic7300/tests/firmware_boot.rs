//! Boot-to-panel regression for the stock IC-7300, parity with
//! radios/ic7610/tests/firmware_boot.rs: desktop-reproducible (Unicorn, not
//! QEMU, not a Pi), self-skipping when the private baseline is absent, a
//! hard failure (not a skip) once it is present.
//!
//! STATUS (2026-12-26): passes against private/FLASH.bin. Getting here
//! closed three native-boot bugs in the runner (all detailed in
//! tests/boot_main.py's docstring): (1) the RAM-resident unpack loop ran
//! away because the harness restored an erased A/B slot marker and booted
//! the empty update bank instead of the factory bank; (2) RTX's 1 ms tick
//! (OSTM0, IRQ 134) was never delivered because the harness sampled a stale
//! GIC line, storming RTX's SGI0 scheduler handler with spurious interrupts
//! so it never EOI'd its SGI; (3) the tick IRQ returned past the interrupted
//! block (pc + size) instead of to it (pc + 4), so a skipped leaf-helper
//! prologue sent the firmware into its fatal spin. With those fixed the
//! stock v1.42 image reaches all six boot landmarks through main_idle_loop.
use std::{path::PathBuf, process::Command};

// Host runners share one cdylib output and Unicorn uses process-global
// translation state (matches ic7610's rationale) - keep fixtures sequential
// if this file ever grows a second test.
static FIRMWARE: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn private_input(env_var: &str, default_relative: &str) -> Option<PathBuf> {
    let path = std::env::var_os(env_var).map(PathBuf::from).unwrap_or_else(|| {
        PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../")).join(default_relative)
    });
    if path.is_file() {
        Some(path)
    } else {
        eprintln!("SKIP: {env_var} absent: {}", path.display());
        None
    }
}

#[test]
fn main_flash_reaches_boot_milestones() {
    let _guard = FIRMWARE.lock().unwrap_or_else(|e| e.into_inner());
    let Some(flash) = private_input("ICOM7300_FLASH", "private/FLASH.bin") else { return };
    let Some(eeprom) = private_input("ICOM7300_EEPROM", "private/eeprom.img") else { return };
    let python = std::env::var_os("ICOM7300_PYTHON").unwrap_or_else(|| "python3".into());
    let status = Command::new(python)
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/boot_main.py"))
        .arg("--flash")
        .arg(flash)
        .arg("--eeprom")
        .arg(eeprom)
        .status()
        .expect("launch the host ARM runner (requires Python unicorn)");
    assert!(status.success(), "IC-7300 firmware boot failed: {status}");
}
