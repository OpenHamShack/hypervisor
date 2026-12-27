//! The firmware backend: shells out to `tools/fw_try --host qemu` and
//! ingests its artefacts under a PINNED contract, instead of parsing
//! `fw_try`'s output ad hoc (the condition DESIGN.md §8 fork 2 attached to
//! "shell out, don't embed hv"). Split in two so the half that matters for
//! correctness is testable without hardware or QEMU:
//!
//!   * [`invoke_fw_try`] / [`find_run_dir`] — the I/O half: start the
//!     subprocess, locate the run directory it wrote. Not unit-tested here
//!     (that would mean a real QEMU boot); exercised by hand against a real
//!     run (see the module docs' provenance notes in `civ_corpus.rs`).
//!   * [`ingest_run`] — a PURE function, `(run directory, the script that
//!     produced it) -> Vec<StepOutput>` or a loud `Err`. This is where the
//!     contract is actually enforced, and it is exercised with fixture
//!     `summary.json` files in `tests/firmware_contract.rs`, both the
//!     compliant case and every violation this backend refuses to paper
//!     over.
//!
//! ## The pinned `fw_try` artefact contract
//!
//! One `tools/fw_try RADIO FLASH --host qemu --script SCRIPT --label LABEL`
//! invocation runs the WHOLE script in one QEMU boot and writes one run
//! directory, `private/fw/runs/STAMP-RADIO-LABEL.../` (`tools/fw_try`'s
//! `write_summary`/`finish`). This backend reads exactly:
//!
//! 1. **The run directory path** — parsed from `fw_try`'s own stdout line
//!    `fw_try: summary in <run>/summary.json` ([`find_run_dir`]). `fw_try`
//!    names run directories with a PID and a timestamp this backend has no
//!    way to predict, so the printed line is the one place the contract
//!    names *where* the record lives; a missing line is a hard failure,
//!    never a guessed directory name.
//! 2. **`summary.json`**, a JSON object (parsed with [`crate::jsonlite`],
//!    not `serde_json` — see that module's docs):
//!    - `"radio"` (string) — must equal the radio this backend was built
//!      for. A mismatch (wrong image, or `fw_try` itself changed shape)
//!      fails loud rather than silently diffing the wrong radio's data.
//!    - `"civ"` (array of `{"ask": string, "answer": [string, ...]}`) — one
//!      record per `civ`/`expect-civ` script step, in SCRIPT ORDER
//!      (`tools/fw_try`'s `run_script` appends to `s["civ"]` exactly as it
//!      executes each such step). This backend maps records back to steps
//!      POSITIONALLY: the Nth `civ`/`expect-civ` step in the script gets
//!      the Nth record. A count mismatch between the script and the
//!      record is a contract violation, not something to zip-and-truncate.
//!    - `"lcd"` (object, `shot` name -> sha256 hex string | `null`) — one
//!      entry per `shot NAME` step, with the PNG itself at the sibling
//!      file `<run>/lcd-<name>.png`. A `shot` step whose name is absent
//!      from `"lcd"`, or whose PNG does not exist on disk, is a contract
//!      violation.
//!    - `"landmarks"."crash"` (bool | null) — `true` means the run
//!      crashed and every capture in it is meaningless; ingestion fails
//!      loud for the WHOLE run rather than handing back whatever partial
//!      data happens to exist.
//! 3. **Register is explicitly NOT in this contract.** `fw_try`'s artefact
//!    set carries no final-state register dump: `regcat` gives an
//!    ordered, PC-tagged write TRACE, not a folded final state, and that
//!    trace is deliberately deferred and left unscored
//!    (`notes/diff-harness/DESIGN.md` §8 fork 1). So [`Channel::Register`]
//!    is reported [`Unavailable`] for every capture-point step, with this
//!    reason, for every run — never a fabricated or zeroed trace.
//! 4. **Display is captured but not yet decoded.** The sidecar PNG path
//!    and its sha256 (from `"lcd"`) are read and checked to exist, but
//!    turning a PNG into [`crate::channel::DisplayImage`] needs a decoder,
//!    and the house rule (`channel.rs`) is no Rust PNG codec — "the
//!    Python tooling already encodes PNG with the stdlib". Until a decode
//!    helper lands, [`Channel::Display`] is [`Unavailable`] with the
//!    sidecar path named in the reason, so the evidence is visible and
//!    locatable even though it is not yet a comparable [`Capture`].
//!
//! Anything the contract does not account for — missing `summary.json`, a
//! JSON parse error, a missing or wrong-shaped field, a missing PNG file, a
//! crashed run, `fw_try` exiting without ever printing the summary line —
//! is a loud `Err`, never a silently empty capture. That is the explicit
//! instruction this module exists to satisfy: "fail loudly... rather than
//! silently returning empty data."

use std::path::{Path, PathBuf};
use std::process::Command;

use crate::channel::{Capture, Channel};
use crate::jsonlite::Value;
use crate::radio::StepOutput;
use crate::script::InputScript;

/// Locate the run directory from `fw_try`'s own stdout (see contract
/// item 1). Pure string search, no filesystem access, so it is trivially
/// unit-tested without a real run.
pub fn find_run_dir(stdout: &str) -> Result<PathBuf, String> {
    for line in stdout.lines().rev() {
        if let Some(rest) = line.trim().strip_prefix("fw_try: summary in ") {
            let p = Path::new(rest.trim());
            return p.parent().map(Path::to_path_buf).ok_or_else(|| {
                format!("fw_try printed an unparseable summary path: `{rest}`")
            });
        }
    }
    Err(
        "fw_try's stdout never printed `fw_try: summary in ...` -- the contract's only named \
         location for the run directory; treating this as a hard failure rather than guessing \
         a run directory name from the label and a timestamp"
            .to_string(),
    )
}

/// Run `tools/fw_try RADIO FLASH --host qemu --script SCRIPT --label LABEL`
/// and return its combined stdout+stderr. `fw_try` logs to stdout
/// (`tools/fw_try`'s `log()`), so this is also where [`find_run_dir`]'s
/// input comes from.
///
/// A script assertion failure (`expect-civ`/`expect-lcd` not holding)
/// still leaves a complete, ingestible run (`notes/fwtry.md`: "a failed
/// assertion ... preserves its run record"), so only a run that never
/// wrote a summary at all is treated as fatal here; [`ingest_run`] makes
/// its own judgement about whether the run's data is usable.
pub fn invoke_fw_try(
    fw_try: &Path,
    radio: &str,
    flash: &Path,
    script_path: &Path,
    label: &str,
    host: &str,
    secs: u32,
) -> Result<String, String> {
    let out = Command::new(fw_try)
        .arg(radio)
        .arg(flash)
        .arg("--host")
        .arg(host)
        .arg("--script")
        .arg(script_path)
        .arg("--label")
        .arg(label)
        .arg("--secs")
        .arg(secs.to_string())
        .output()
        .map_err(|e| format!("could not start {}: {e}", fw_try.display()))?;
    let combined = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    if !combined.contains("fw_try: summary in ") {
        return Err(format!(
            "fw_try exited {:?} with no summary ever written:\n{}",
            out.status.code(),
            tail(&combined, 2000)
        ));
    }
    Ok(combined)
}

fn tail(s: &str, n: usize) -> &str {
    if s.len() <= n {
        s
    } else {
        // Fall back a few bytes if we land inside a UTF-8 sequence.
        let mut start = s.len() - n;
        while !s.is_char_boundary(start) {
            start += 1;
        }
        &s[start..]
    }
}

/// Ingest one run directory against the exact script that produced it, per
/// the pinned contract above. Pure (no subprocess, no QEMU) — fixture-
/// tested in `tests/firmware_contract.rs`.
pub fn ingest_run(
    run_dir: &Path,
    script: &InputScript,
    radio: &str,
) -> Result<Vec<StepOutput>, String> {
    let summary_path = run_dir.join("summary.json");
    let text = std::fs::read_to_string(&summary_path).map_err(|e| {
        format!(
            "fw_try contract: could not read {}: {e}",
            summary_path.display()
        )
    })?;
    let v = Value::parse(&text).map_err(|e| {
        format!(
            "fw_try contract: {} is not valid JSON: {e}",
            summary_path.display()
        )
    })?;

    let got_radio = v.get("radio").and_then(Value::as_str).ok_or_else(|| {
        format!(
            "fw_try contract: {} has no \"radio\" string field",
            summary_path.display()
        )
    })?;
    if got_radio != radio {
        return Err(format!(
            "fw_try contract: {} is a `{got_radio}` run, expected `{radio}`",
            summary_path.display()
        ));
    }

    if let Some(true) = v
        .get("landmarks")
        .and_then(|l| l.get("crash"))
        .and_then(Value::as_bool)
    {
        return Err(format!(
            "fw_try contract: {} shows the run crashed (landmarks.crash); its captures are not usable",
            summary_path.display()
        ));
    }

    let civ_records = v.get("civ").and_then(Value::as_arr).unwrap_or(&[]);
    let lcd_map = v.get("lcd").and_then(Value::as_obj);

    let civ_step_indices: Vec<usize> = script
        .steps
        .iter()
        .enumerate()
        .filter(|(_, s)| matches!(s.op.as_str(), "civ" | "expect-civ"))
        .map(|(i, _)| i)
        .collect();
    if civ_step_indices.len() != civ_records.len() {
        return Err(format!(
            "fw_try contract: script `{}` has {} civ/expect-civ step(s) but {} has \"civ\" with {} record(s)",
            script.name,
            civ_step_indices.len(),
            summary_path.display(),
            civ_records.len()
        ));
    }

    let mut outputs: Vec<StepOutput> = (0..script.steps.len())
        .map(|_| StepOutput::none())
        .collect();

    for (slot, &step_idx) in civ_step_indices.iter().enumerate() {
        let rec = &civ_records[slot];
        let step = &script.steps[step_idx];
        let answers = rec.get("answer").and_then(Value::as_arr).ok_or_else(|| {
            format!(
                "fw_try contract: {} civ record {slot} (for `{}`) has no \"answer\" array",
                summary_path.display(),
                step.line()
            )
        })?;
        if answers.is_empty() {
            outputs[step_idx] = StepOutput::none().unavailable(
                Channel::Civ,
                format!(
                    "fw_try: no CI-V reply to `{}` within this run (see console.txt)",
                    step.line()
                ),
            );
            continue;
        }
        let first = answers[0].as_str().ok_or_else(|| {
            format!(
                "fw_try contract: {} civ record {slot}'s answer[0] is not a string",
                summary_path.display()
            )
        })?;
        let bytes = parse_hex_bytes_spaced(first).ok_or_else(|| {
            format!(
                "fw_try contract: {} civ record {slot}'s answer `{first}` does not decode as hex bytes",
                summary_path.display()
            )
        })?;
        outputs[step_idx] = StepOutput::none().with(Capture::civ(step.label(), bytes));
    }

    for (i, step) in script.steps.iter().enumerate() {
        if step.op != "shot" {
            continue;
        }
        let name = step.label();
        let hash = lcd_map
            .and_then(|m| m.get(&name))
            .ok_or_else(|| {
                format!(
                    "fw_try contract: {} has no \"lcd\" entry for `shot {name}`",
                    summary_path.display()
                )
            })?;
        let png = run_dir.join(format!("lcd-{name}.png"));
        let reason = match hash {
            Value::Str(h) => {
                if !png.is_file() {
                    return Err(format!(
                        "fw_try contract: shot `{name}` has a hash ({h}) but no sidecar PNG at {}",
                        png.display()
                    ));
                }
                format!(
                    "display captured ({}, sha256 {h}) but not yet decoded: no Rust PNG codec \
                     (house rule, see channel.rs); needs a decode helper",
                    png.display()
                )
            }
            Value::Null => format!(
                "fw_try could not read the LCD plane for `shot {name}` (summary.json's lcd[{name}] is null)"
            ),
            _ => {
                return Err(format!(
                    "fw_try contract: {} lcd[{name}] is neither a string nor null",
                    summary_path.display()
                ))
            }
        };
        outputs[i] = std::mem::take(&mut outputs[i]).unavailable(Channel::Display, reason);
    }

    // Register is never in this contract (see module docs, item 3): every
    // capture-point step gets the same statement, regardless of whether it
    // was a `shot` or a `civ`/`expect-civ` step.
    const NO_REGISTER: &str = "fw_try's artefact contract has no final-state register dump \
         (regcat's ordered write-trace is deferred and unscored, see \
         notes/diff-harness/DESIGN.md §8 fork 1)";
    for (i, step) in script.steps.iter().enumerate() {
        if step.is_capture() {
            outputs[i] = std::mem::take(&mut outputs[i]).unavailable(Channel::Register, NO_REGISTER);
        }
    }

    Ok(outputs)
}

/// Parse hex bytes that may have whitespace between pairs (`fw_try`'s own
/// `"fe fe e0 a2 .. fd"` reply rendering). `pub(crate)` so `civ_corpus.rs`
/// can build captures from the same table format without duplicating it.
pub(crate) fn parse_hex_bytes_spaced(s: &str) -> Option<Vec<u8>> {
    let hex: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if hex.is_empty() || hex.len() % 2 != 0 {
        return None;
    }
    let b = hex.as_bytes();
    let mut out = Vec::with_capacity(hex.len() / 2);
    for pair in b.chunks(2) {
        let hi = (pair[0] as char).to_digit(16)?;
        let lo = (pair[1] as char).to_digit(16)?;
        out.push((hi * 16 + lo) as u8);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn find_run_dir_reads_fw_trys_own_announced_path() {
        let stdout = "fw_try: QEMU slot 1 of 8\nfw_try: summary in /x/y/run1/summary.json\n";
        assert_eq!(find_run_dir(stdout).unwrap(), PathBuf::from("/x/y/run1"));
    }

    #[test]
    fn find_run_dir_fails_loud_with_no_summary_line() {
        let err = find_run_dir("fw_try: QEMU slot 1 of 8\nfw_try: FAIL: ...\n").unwrap_err();
        assert!(err.contains("never printed"));
    }

    #[test]
    fn hex_parser_rejects_odd_length_and_empty() {
        assert_eq!(parse_hex_bytes_spaced("fe fe fd"), Some(vec![0xfe, 0xfe, 0xfd]));
        assert_eq!(parse_hex_bytes_spaced("fef"), None);
        assert_eq!(parse_hex_bytes_spaced(""), None);
    }
}
