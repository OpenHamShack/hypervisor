//! Display-regression suite for the IC-7300 (parity dimension 3), mirroring
//! radios/ic7610/tests/display_host.py and meter_host.py's role for the
//! 7610: render the panel and assert it against goldens, picture by
//! picture, never by landmark or frame-counter (gate-check-the-picture -
//! a blank panel that still advances every counter is a known false
//! pass; radios/ic7300/tests/lcd_compare.py's is_drawn exists to catch
//! exactly that).
//!
//! All the boot/capture/compare logic lives in
//! tests/display_regression.py, run the same way firmware_boot.rs runs
//! boot_main.py: one native Unicorn boot (reusing boot_main.py's own,
//! already-debugged boot sequence via its `driver` hook - see that
//! file's docstring), the settled operating panel captured and compared
//! against private/board-lcd/*/lcd-end.png (hv-on-Pi captures: the test
//! host's board 1, a Pi Zero 2 W running icom-hv, NOT a real IC-7300 - a second
//! emulation path, not silicon ground truth).
//!
//! Absence is the only skip condition, same as firmware_boot.rs: present
//! private/FLASH.bin, private/eeprom.img AND at least one
//! private/board-lcd/*/lcd-end.png make this an executing regression,
//! not a skip (the goldens are as private as the firmware - there is
//! nothing to compare the operating-panel render against otherwise).
//!
//! Menu/scope/set pages: IN this suite, against committed emulator-origin
//! goldens (radios/ic7300/tests/goldens/*.png - there is no hv-on-Pi
//! capture of these to compare against instead). display_regression.py's
//! own docstring has the history: an earlier version of this comment
//! reported touch producing no visible change in what was tried - that
//! was a real, now-fixed bug in boot_main.py's post-boot settle hook
//! (froze the guest CPU for every post-boot driver, not specific to
//! touch), not an input-model gap. notes/ic7300-touchnav.md has the full
//! capture-first investigation.
use std::{path::PathBuf, process::Command};

// Shares firmware_boot.rs's rationale for being sequential: one cdylib
// output, Unicorn's process-global translation state.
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
fn operating_panel_and_reachable_pages_match_goldens() {
    let _guard = FIRMWARE.lock().unwrap_or_else(|e| e.into_inner());
    let Some(flash) = private_input("ICOM7300_FLASH", "private/FLASH.bin") else { return };
    let Some(eeprom) = private_input("ICOM7300_EEPROM", "private/eeprom.img") else { return };
    let python = std::env::var_os("ICOM7300_PYTHON").unwrap_or_else(|| "python3".into());
    let status = Command::new(python)
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/display_regression.py"))
        .arg("--flash")
        .arg(flash)
        .arg("--eeprom")
        .arg(eeprom)
        .status()
        .expect("launch the host ARM runner (requires Python unicorn)");
    assert!(status.success(), "IC-7300 display regression failed: {status}");
}
