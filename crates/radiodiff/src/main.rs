//! `radiodiff` — the harness runner.
//!
//! Two subcommands, both EMULATOR-ONLY until the firmware backend / real
//! radio are wired in:
//!
//!   radiodiff record <script> <out.golden>
//!       Drive the deterministic IC-9700 model backend through <script> and
//!       write its captures as a committed golden baseline.
//!
//!   radiodiff diff <script> <golden> [prev_defects]
//!       Diff the model backend against <golden> and print the ranked
//!       divergence report. Exit status is the fidelity-defect count, so a
//!       green run exits 0 and CI can gate on it.

use std::process::ExitCode;

use radiodiff::emulator::EmulatorRadio;
use radiodiff::golden::{GoldenRadio, GoldenRecorder};
use radiodiff::{DiffRunner, InputScript};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    match run(&args) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("radiodiff: {e}");
            eprintln!(
                "usage:\n  radiodiff record <script> <out.golden>\n  radiodiff diff <script> <golden> [prev_defects]"
            );
            ExitCode::from(2)
        }
    }
}

fn read_script(path: &str) -> Result<InputScript, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("reading {path}: {e}"))?;
    InputScript::parse(path, &text).map_err(|e| e.to_string())
}

fn run(args: &[String]) -> Result<ExitCode, String> {
    match args.get(1).map(String::as_str) {
        Some("record") => {
            let script_path = args.get(2).ok_or("record needs <script>")?;
            let out = args.get(3).ok_or("record needs <out.golden>")?;
            let script = read_script(script_path)?;
            let mut emu = EmulatorRadio::model();
            let text = GoldenRecorder::record(&mut emu, &script)?;
            std::fs::write(out, &text).map_err(|e| format!("writing {out}: {e}"))?;
            eprintln!("recorded {} step(s) to {out}", script.steps.len());
            Ok(ExitCode::SUCCESS)
        }
        Some("diff") => {
            let script_path = args.get(2).ok_or("diff needs <script>")?;
            let golden_path = args.get(3).ok_or("diff needs <golden>")?;
            let prev = args.get(4).and_then(|s| s.parse::<usize>().ok());
            let script = read_script(script_path)?;
            let golden_text = std::fs::read_to_string(golden_path)
                .map_err(|e| format!("reading {golden_path}: {e}"))?;
            let golden = GoldenRadio::parse(golden_path.clone(), &golden_text)?;
            let emu = EmulatorRadio::model();
            let mut runner = DiffRunner::new(Box::new(golden), Box::new(emu));
            runner.run(&script)?;
            println!("{}", runner.report(prev));
            let defects = runner.store.defect_count();
            Ok(ExitCode::from(defects.min(1) as u8))
        }
        _ => Err("unknown or missing subcommand".to_string()),
    }
}
