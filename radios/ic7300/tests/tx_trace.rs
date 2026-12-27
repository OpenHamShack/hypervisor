//! IC-7300 keyed TX-trace campaign (emulator-only): boots the private
//! v1.42 image the same way tests/firmware_boot.rs does and runs the
//! 8-mode `TxTraceDriver` sweep (tools/ic7300_civ_native.py) over it, via
//! `boot_main.py --tx-trace-out`. Self-skipping when the private baseline
//! is absent, a hard failure (not a skip) once it is present - parity with
//! firmware_boot.rs's convention.
//!
//! All 8 modes key in-emulator. The blocker the earlier pass could not get
//! past was the host-edge CI-V allowlist tx_guard::CivStream (reached via
//! Serial::feed from Board::civ_feed) silently dropping this radio's PTT/DATA
//! frames before the firmware's receiver; the sweep now injects past it
//! through the tx-trace raw ingress (Board::trace_civ / model_civ_raw). See
//! notes/ic7300-reference/transmit-keyed.md and ledger-transmit-keyed.json
//! (IC7300-TXK-03..11) for the root cause, the fix and the evidence.
//!
//! This asserts behaviour, from the generated report (never project source
//! text): the sweep runs to completion for all 8 modes AND every mode keys
//! and unkeys (TXS asserted at the GPIO pin on key, cleared on unkey).
//! Emulator-only; there is no real IC-7300 to confirm it against.
use std::{path::PathBuf, process::Command};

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
fn tx_trace_sweep_completes_all_eight_modes() {
    let _guard = FIRMWARE.lock().unwrap_or_else(|e| e.into_inner());
    let Some(flash) = private_input("ICOM7300_FLASH", "private/FLASH.bin") else { return };
    let Some(eeprom) = private_input("ICOM7300_EEPROM", "private/eeprom.img") else { return };
    let python = std::env::var_os("ICOM7300_PYTHON").unwrap_or_else(|| "python3".into());

    let out_dir = std::env::temp_dir().join(format!("ic7300-tx-trace-{}", std::process::id()));
    std::fs::create_dir_all(&out_dir).expect("create a scratch dir for the report");
    let out = out_dir.join("report.json");

    let status = Command::new(python)
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/boot_main.py"))
        .arg("--flash")
        .arg(&flash)
        .arg("--eeprom")
        .arg(&eeprom)
        .arg("--tx-trace-out")
        .arg(&out)
        .arg("--civ-timeout-s")
        .arg("4")
        .arg("--seconds")
        .arg("400")
        .status()
        .expect("launch the host ARM runner (requires Python unicorn)");
    assert!(status.success(), "IC-7300 TX-trace sweep failed: {status}");

    let body = std::fs::read_to_string(&out).expect("read the written report");
    let _ = std::fs::remove_dir_all(&out_dir);

    // No JSON crate in this workspace; the report is small and regular
    // enough that a handful of substring/count checks on the actual
    // generated output (not project source text) are enough to catch a
    // broken sweep without pulling in a new dependency for one test.
    assert!(body.contains("\"planned\": 8"), "the campaign sweeps 8 modes: {body}");
    assert!(body.contains("\"attempted\": 8"), "every planned case should run: {body}");
    assert!(body.contains("\"complete\": true"), "the sweep should finish all 8 cases: {body}");
    for id in ["USB", "LSB", "CW", "AM", "FM", "RTTY", "USB-D", "LSB-D"] {
        assert!(
            body.contains(&format!("\"id\": \"{id}\"")),
            "case {id} missing from the report: {body}"
        );
    }
    assert_eq!(
        body.matches("\"keyed\":").count(), 8,
        "every case should report a keyed verdict: {body}"
    );
    assert_eq!(
        body.matches("\"unkeyed\":").count(), 8,
        "every case should report an unkeyed verdict: {body}"
    );
    // The fix: every mode now keys and unkeys. The report sets keyed/unkeyed
    // true only when the CI-V key command, the 1c 00 status readback and the
    // direct PPR9 GPIO peek all agree TX is asserted (resp. cleared), so these
    // counts are the behavioural proof, taken from the sweep's own output.
    assert!(body.contains("\"passed\": true"),
        "the sweep should pass (all 8 modes keyed and unkeyed): {body}");
    assert_eq!(body.matches("\"keyed\": true").count(), 8,
        "every mode should key (TXS asserted on 1c 00 01): {body}");
    assert_eq!(body.matches("\"unkeyed\": true").count(), 8,
        "every mode should unkey (TXS cleared on 1c 00 00): {body}");
}
