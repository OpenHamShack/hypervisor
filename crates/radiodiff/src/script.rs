//! The [`InputScript`] format.
//!
//! Decision: do NOT invent a format. The repo already has one —
//! `tools/fw_script.py` — that is line-oriented text, already drives the
//! `tools/fw_try` firmware harness, and has been through security review
//! (its whole point is to refuse anything that could key a transmitter).
//! A differential script written here therefore also runs unchanged under
//! `fw_try`, so the same corpus drives both the deep firmware backend and
//! this fast model backend. See `notes/diff-harness/DESIGN.md`.
//!
//! This Rust parser recognises the input- and capture-driving subset the
//! harness needs. It is intentionally strict: any verb it does not know is
//! refused at parse time (the canonical, exhaustive grammar remains the
//! Python parser). It never reads the Python; it re-implements the same
//! line shapes.
//!
//! **Design fork 6 resolution (DESIGN.md §8): the grammar classifies CI-V
//! commands, it does not ban them.** Phase 2 made this grammar admit only
//! a short list of read commands, banning every SET/write and `1C`
//! transmit/PTT outright. That was over-conservative for this harness's
//! real targets: `EmulatorRadio` (model or `fw_try`-backed firmware) is a
//! VM with no antenna, and TX already round-trips there natively since the
//! tx-guard removal (`9fd8a811`); the heart of CI-V conformance is
//! set-then-read-back, which a read-only grammar cannot express at all.
//! So the grammar now ADMITS every command it can classify
//! ([`classify_civ_cmd`]/[`CivOpClass`]: read, recoverable write, or
//! transmit) and tags each step with that class; the ban moved to where
//! it belongs — a *target's* policy, not the parser's. `press`/`enc`/`pot`
//! stay on the RX-safe front-panel allow-list unchanged: the taxonomy
//! change is about CI-V commands only, not physical controls.
//!
//! [`EmulatorRadio`](crate::emulator::EmulatorRadio) accepts every class —
//! it is the VM target this grammar exists to drive fully.
//! [`RealRadio`](crate::real::RealRadio) is the other end of the same
//! contract: reads always proceed; recoverable writes and transmit are
//! refused in code (see `real.rs`) until the hardware is wired with the
//! save+restore wrapping the house real-radio-writes policy requires —
//! this is a documented seam, not a loophole the grammar quietly leaves
//! open.
//!
//! Grammar recognised here (one verb per line, `#` begins a comment):
//!
//! ```text
//! sleep SECS                 # advance time; models step their clock
//! rx-frequency HZ            # tune a receive frequency (bounded to bands)
//! civ HEX                    # send a full FE FE..FD CI-V frame as-is
//! expect-civ ASKHEX WANT..   # ASKHEX is COMMAND-ONLY; framed like fw_try's
//!                             # civ_ask() before sending. WANT.. is the
//!                             # expected-reply matcher (rest of the line)
//! press NAME                 # a front-panel key (RX-safe keys only)
//! enc NAME COUNT             # an encoder, signed detents
//! pot NAME VALUE             # a potentiometer, 0..255
//! console-send WORDS         # an OHS RX-only console line (mode/band)
//! shot NAME                  # capture every channel this radio can give
//! ```

/// One parsed line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Step {
    pub op: String,
    pub args: Vec<String>,
    /// 1-based line number in the source, for divergence records.
    pub line_no: usize,
}

impl Step {
    /// The original line, reconstructed, for report lines.
    pub fn line(&self) -> String {
        if self.args.is_empty() {
            self.op.clone()
        } else {
            format!("{} {}", self.op, self.args.join(" "))
        }
    }

    /// Does this step snapshot output channels (rather than only drive
    /// input)? `shot` snapshots all channels; `civ`/`expect-civ` produce a
    /// CI-V reply.
    pub fn is_capture(&self) -> bool {
        matches!(self.op.as_str(), "shot" | "civ" | "expect-civ")
    }

    /// For `shot NAME` / `civ`: a label for the capture in the report.
    pub fn label(&self) -> String {
        match self.op.as_str() {
            "shot" => self.args.first().cloned().unwrap_or_default(),
            _ => self.line(),
        }
    }

    /// The CI-V request bytes actually put on the wire. `civ`'s HEX
    /// argument is already a full frame, sent as-is. `expect-civ`'s ASK
    /// argument is command-only by convention (`tools/fw_try`'s own
    /// `expect-civ`/`civ_ask()`), so it is framed here exactly as
    /// `civ_ask()` frames it before sending — see [`frame_civ_request`].
    /// The two ops must end up putting identical bytes on the wire for
    /// the same command; a test holds them to that.
    pub fn civ_bytes(&self) -> Option<Vec<u8>> {
        match self.op.as_str() {
            "civ" => decode_hex(self.args.first()?),
            "expect-civ" => Some(frame_civ_request(&decode_hex(self.args.first()?)?)),
            _ => None,
        }
    }

    /// The command-class ([`CivOpClass`]) of a `civ`/`expect-civ` step, for
    /// a *target* (not the grammar, which is target-agnostic — see
    /// `classify_civ_cmd`) to decide what it will actually do with this
    /// step. `None` for every other op (they carry no CI-V command) and
    /// for a malformed frame the parser should already have refused.
    pub fn civ_class(&self) -> Option<CivOpClass> {
        let bytes = self.civ_bytes()?;
        let cmd = *bytes.get(4)?;
        classify_civ_cmd(cmd)
    }

    /// The tune target in Hz, for `rx-frequency`.
    pub fn freq_hz(&self) -> Option<u64> {
        if self.op != "rx-frequency" {
            return None;
        }
        self.args.first()?.parse().ok()
    }
}

/// A parsed script: its name and its steps.
#[derive(Debug, Clone)]
pub struct InputScript {
    pub name: String,
    pub steps: Vec<Step>,
}

/// IC-9700 receive bands (Hz). `rx-frequency` is bounded to these, the same
/// bounds `fw_script.py::rx_frequency` applies.
const RX_BANDS: &[(u64, u64)] = &[
    (144_000_000, 148_000_000),
    (430_000_000, 450_000_000),
    (1_240_000_000, 1_300_000_000),
];

/// Front-panel keys that cannot transmit. A `press`/`enc`/`pot` naming
/// anything not on this allow-list is refused — the RX-only posture the
/// memory rules require of everything that is not a person at the radio.
const RX_SAFE_CONTROLS: &[&str] = &[
    "power", "menu", "exit", "main", "sub", "band", "mode", "filter", "func", "quick", "scope",
    "clear", "enter", "up", "down", "f1", "f2", "f3", "f4", "multi", "af", "rf-sql", "ref", "div",
    "vol", "squelch", "preamp", "att",
];

/// OHS console lines this harness will emit (RX-only; a subset of
/// `fw_script.py`'s allow-list). Mode and band selection for the diff.
const CONSOLE_RX_LINES: &[&str] = &[
    "mode usb",
    "mode lsb",
    "mode cw",
    "mode am",
    "mode fm",
    "mode fmn",
    "bandchange 2m",
    "bandchange 70cm",
    "bandchange 23cm",
    "follow on",
    "freq",
];

/// The IC-9700's CI-V address and the controller's, exactly as
/// `tools/fw_try`'s `RADIOS["ic9700"]["civ"]` and `civ_ask()`'s hard-coded
/// `0xe0` use them. This harness is IC-9700-only today (see `RX_BANDS`
/// above), so these are not yet parameterised per radio.
const IC9700_CIV_ADDR: u8 = 0xA2;
const CONTROLLER_CIV_ADDR: u8 = 0xE0;

/// Frame a command-only CI-V request byte-for-byte like `tools/fw_try`'s
/// `civ_ask()` does: `FE FE <to> <from> <command bytes> FD`. This is the
/// one place that framing convention lives, so `expect-civ` validation
/// and `Step::civ_bytes()` cannot drift apart from each other or from
/// `fw_try`.
fn frame_civ_request(command: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(command.len() + 5);
    frame.push(0xFE);
    frame.push(0xFE);
    frame.push(IC9700_CIV_ADDR);
    frame.push(CONTROLLER_CIV_ADDR);
    frame.extend_from_slice(command);
    frame.push(0xFD);
    frame
}

fn decode_hex(s: &str) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 {
        return None;
    }
    let mut out = Vec::with_capacity(s.len() / 2);
    let b = s.as_bytes();
    for pair in b.chunks(2) {
        let hi = (pair[0] as char).to_digit(16)?;
        let lo = (pair[1] as char).to_digit(16)?;
        out.push((hi * 16 + lo) as u8);
    }
    Some(out)
}

/// A parse error, with the 1-based line number.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParseError {
    pub line_no: usize,
    pub message: String,
}

impl std::fmt::Display for ParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "line {}: {}", self.line_no, self.message)
    }
}

impl std::error::Error for ParseError {}

impl InputScript {
    /// Parse `text` into a script named `name`.
    pub fn parse(name: impl Into<String>, text: &str) -> Result<InputScript, ParseError> {
        let mut steps = Vec::new();
        for (i, raw) in text.lines().enumerate() {
            let line_no = i + 1;
            // Comments and blank lines, the same stripping fw_script uses.
            let line = match raw.split('#').next() {
                Some(l) => l.trim(),
                None => "",
            };
            if line.is_empty() {
                continue;
            }
            let mut words = line.split_whitespace();
            let op = words.next().unwrap().to_ascii_lowercase();
            let args: Vec<String> = words.map(str::to_string).collect();
            validate(&op, &args, line_no)?;
            steps.push(Step { op, args, line_no });
        }
        Ok(InputScript {
            name: name.into(),
            steps,
        })
    }
}

fn err(line_no: usize, message: impl Into<String>) -> ParseError {
    ParseError {
        line_no,
        message: message.into(),
    }
}

fn validate(op: &str, args: &[String], line_no: usize) -> Result<(), ParseError> {
    let arity = |n: usize| -> Result<(), ParseError> {
        if args.len() == n {
            Ok(())
        } else {
            Err(err(
                line_no,
                format!("{op}: expected {n} argument(s), got {}", args.len()),
            ))
        }
    };
    match op {
        "sleep" => {
            arity(1)?;
            args[0]
                .parse::<f64>()
                .ok()
                .filter(|s| s.is_finite() && (0.0..=86_400.0).contains(s))
                .ok_or_else(|| err(line_no, "sleep: seconds must be 0..=86400"))?;
        }
        "rx-frequency" => {
            arity(1)?;
            let hz: u64 = args[0]
                .parse()
                .map_err(|_| err(line_no, "rx-frequency: integer Hz"))?;
            if !RX_BANDS.iter().any(|&(lo, hi)| (lo..=hi).contains(&hz)) {
                return Err(err(
                    line_no,
                    "rx-frequency: outside the IC-9700 receive bands",
                ));
            }
        }
        "civ" => {
            if args.is_empty() {
                return Err(err(line_no, "civ: needs a request hex"));
            }
            let bytes = decode_hex(&args[0]).ok_or_else(|| err(line_no, "invalid CI-V hex"))?;
            classify_civ_frame(&bytes, line_no)?;
        }
        "expect-civ" => {
            // fw_try's own grammar: `expect-civ ASK WANT` where ASK is
            // command-only (civ_ask() adds the FE FE/FD framing itself) and
            // WANT is the rest of the line. A pre-framed ASK here would be
            // framed AGAIN by fw_try, so it is refused loudly rather than
            // silently double-framed or silently accepted as something
            // other than what fw_try would actually send.
            if args.len() < 2 {
                return Err(err(
                    line_no,
                    "expect-civ: needs ASK (command-only hex) and a WANT reply matcher",
                ));
            }
            let ask =
                decode_hex(&args[0]).ok_or_else(|| err(line_no, "expect-civ: invalid ASK hex"))?;
            if ask.is_empty() {
                return Err(err(line_no, "expect-civ: ASK must not be empty"));
            }
            if ask.len() >= 2 && ask[0] == 0xFE && ask[1] == 0xFE {
                return Err(err(
                    line_no,
                    "expect-civ: ASK must be command-only, with no FE FE framing -- fw_try's \
                     civ_ask() frames it (FE FE <to> <from> ASK FD) before sending, so a \
                     pre-framed ASK here would be sent double-framed against the real radio",
                ));
            }
            classify_civ_cmd(ask[0]).ok_or_else(|| {
                err(
                    line_no,
                    format!("CI-V command {:#04x} is not a command this grammar classifies", ask[0]),
                )
            })?;
        }
        "press" => {
            arity(1)?;
            refuse_tx_control(&args[0], line_no)?;
        }
        "enc" => {
            arity(2)?;
            refuse_tx_control(&args[0], line_no)?;
            args[1]
                .parse::<i32>()
                .map_err(|_| err(line_no, "enc: signed detent count"))?;
        }
        "pot" => {
            arity(2)?;
            refuse_tx_control(&args[0], line_no)?;
            let v: u32 = args[1].parse().map_err(|_| err(line_no, "pot: 0..255"))?;
            if v > 255 {
                return Err(err(line_no, "pot: 0..255"));
            }
        }
        "console-send" => {
            let joined = args.join(" ");
            if !CONSOLE_RX_LINES.contains(&joined.as_str()) {
                return Err(err(
                    line_no,
                    format!("console-send: refused non-RX line `{joined}`"),
                ));
            }
        }
        "shot" => {
            arity(1)?;
            if !args[0]
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-' | b'.'))
            {
                return Err(err(line_no, "shot: capture name must be [A-Za-z0-9_.-]"));
            }
        }
        other => {
            return Err(err(
                line_no,
                format!("unsupported verb `{other}` (RX-only harness subset of fw_script)"),
            ));
        }
    }
    Ok(())
}

/// A control name must be a known RX-safe key. This is the parse-time
/// backstop for "never key a transmitter unless a person is at the radio".
fn refuse_tx_control(name: &str, line_no: usize) -> Result<(), ParseError> {
    let n = name.to_ascii_lowercase();
    if RX_SAFE_CONTROLS.contains(&n.as_str()) {
        Ok(())
    } else {
        Err(err(
            line_no,
            format!("control `{name}` is not on the RX-safe allow-list"),
        ))
    }
}

/// What a target may need to do differently with a CI-V command: read it
/// (always safe, never changes radio state), send a recoverable write (a
/// SET that a real radio must only ever send save+restore-wrapped and
/// allow-listed — see `real.rs`), or transmit/key (`1C`, never admitted to
/// a real radio from this harness at all). Grammar-level, not
/// target-level: parsing a step successfully only means this harness
/// recognises what KIND of thing it is, never that every target will do
/// it — see the module docs' design-fork-6 note and `real.rs`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CivOpClass {
    Read,
    Write,
    Tx,
}

/// Commands that only ever read firmware state in this harness's corpora:
/// 03/04 (frequency/mode), 15 (meters), 19 (identity). They never carry
/// trailing data bytes, so there is no write form to confuse them with.
const READ_ONLY_CMDS: &[u8] = &[0x03, 0x04, 0x15, 0x19];

/// Commands this harness's corpora use as a recoverable SET/action (always
/// replying a bare `FB` ack) or, sent with no trailing data, as the paired
/// bare-read of the same register (06 mode, 07 VFO-select, 08/09 memory,
/// 0A/0B memory-VFO, 0E scan, 0F split, 11 attenuator, 14 level/filter
/// width, 16 function toggles, 17 keyer send, 1A sub-item read/write, 21
/// RIT/DTX, 27 scope, 28 voice memory) plus 05 (set frequency, which has
/// no bare-read form — 03 is its dedicated read command instead). None of
/// these can transmit on their own; whether a *specific* use is actually
/// recoverable (and, for a real radio, allow-listed and save+restore
/// wrapped) is the target's call, not the grammar's — see `real.rs`.
const WRITE_ADMISSIBLE_CMDS: &[u8] = &[
    0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0E, 0x0F, 0x11, 0x14, 0x16, 0x17, 0x1A, 0x21, 0x27, 0x28,
];

/// Classify a CI-V command byte. `None` for anything this harness has not
/// deliberately reasoned about (including every destructive class —
/// firmware/reset/network/repeater-list commands have no representation
/// in this grammar at all, so they are refused by simply never being
/// classified, the same fail-closed default a totally unknown command
/// gets).
pub fn classify_civ_cmd(cmd: u8) -> Option<CivOpClass> {
    if cmd == 0x1C {
        Some(CivOpClass::Tx)
    } else if READ_ONLY_CMDS.contains(&cmd) {
        Some(CivOpClass::Read)
    } else if WRITE_ADMISSIBLE_CMDS.contains(&cmd) {
        Some(CivOpClass::Write)
    } else {
        None
    }
}

/// Classify a full `civ` frame (`FE FE <to> <from> <cmd> .. FD`) by its
/// command byte. Used for `civ`, whose HEX argument is already a full
/// frame. `expect-civ` classifies its (command-only) ASK with
/// [`classify_civ_cmd`] directly, so both ops share the one taxonomy
/// without duplicating it.
fn classify_civ_frame(bytes: &[u8], line_no: usize) -> Result<CivOpClass, ParseError> {
    if bytes.len() < 6 || bytes[0] != 0xFE || bytes[1] != 0xFE || *bytes.last().unwrap() != 0xFD {
        return Err(err(
            line_no,
            "CI-V frame must be FE FE <to> <from> <cmd> .. FD",
        ));
    }
    classify_civ_cmd(bytes[4]).ok_or_else(|| {
        err(
            line_no,
            format!("CI-V command {:#04x} is not a command this grammar classifies", bytes[4]),
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn comments_and_blank_lines_are_dropped_and_verbs_parse() {
        let s = InputScript::parse(
            "t",
            "# a boot script\n\nsleep 2\nrx-frequency 145000000\nshot boot\n",
        )
        .unwrap();
        assert_eq!(s.steps.len(), 3);
        assert_eq!(s.steps[0].line(), "sleep 2");
        assert_eq!(s.steps[1].freq_hz(), Some(145_000_000));
        assert!(s.steps[2].is_capture());
        assert_eq!(s.steps[2].label(), "boot");
    }

    #[test]
    fn civ_frames_decode_for_every_known_command_class_the_grammar_is_target_agnostic() {
        // Design fork 6 resolution: the grammar classifies, it does not
        // ban. A read, a recoverable write and a transmit/PTT command all
        // parse successfully here — refusing TX/writes for a particular
        // target (RealRadio) is that target's job now, proven in real.rs,
        // not the parser's.
        let read = InputScript::parse("t", "civ fefea2e003fd\n").unwrap();
        assert_eq!(
            read.steps[0].civ_bytes().unwrap(),
            vec![0xFE, 0xFE, 0xA2, 0xE0, 0x03, 0xFD]
        );
        assert_eq!(read.steps[0].civ_class(), Some(CivOpClass::Read));

        let write = InputScript::parse("t", "civ fefea2e0050000104501fd\n").unwrap();
        assert_eq!(write.steps[0].civ_class(), Some(CivOpClass::Write));

        // 1C 00 is transmit on/off: it parses (the grammar admits it for
        // EmulatorRadio's sake) but is tagged Tx, not Read or Write.
        let tx = InputScript::parse("t", "civ fefea2e01c0001fd\n").unwrap();
        assert_eq!(tx.steps[0].civ_class(), Some(CivOpClass::Tx));

        // A genuinely unclassified command byte (destructive/unknown) is
        // still refused at parse time -- the fail-closed default for
        // anything this harness has not deliberately reasoned about.
        let unknown = InputScript::parse("t", "civ fefea2e0ff00fd\n");
        assert!(unknown.is_err(), "an unclassified CI-V command must not parse");
    }

    #[test]
    fn frequencies_outside_the_bands_and_unknown_verbs_are_refused() {
        assert!(InputScript::parse("t", "rx-frequency 7000000\n").is_err());
        assert!(InputScript::parse("t", "key f-inp 1\n").is_err());
        assert!(InputScript::parse("t", "press ptt\n").is_err());
    }

    /// Design fork 5 (DESIGN.md §8): the script grammar must mirror
    /// fw_try's exactly, so a script is portable between the two and the
    /// diff stays apples-to-apples. `expect-civ`'s ASK is command-only;
    /// this proves the wire bytes `civ_bytes()` produces for it are
    /// byte-for-byte what fw_try's own `civ_ask()` would frame and send.
    #[test]
    fn expect_civ_frames_its_command_only_ask_exactly_like_fw_trys_civ_ask() {
        let s = InputScript::parse("t", "expect-civ 1900 fe fe e0 a2 19 00 a2 fd\n").unwrap();
        assert_eq!(
            s.steps[0].civ_bytes().unwrap(),
            vec![0xFE, 0xFE, 0xA2, 0xE0, 0x19, 0x00, 0xFD],
            "expect-civ's wire bytes must equal fw_try civ_ask()'s FE FE <to> <from> <cmd> FD"
        );
        // civ and expect-civ must agree on the wire for the same command:
        // civ already takes the full frame, so this is the same assertion
        // from the other op's own convention.
        let c = InputScript::parse("t", "civ fefea2e01900fd\n").unwrap();
        assert_eq!(c.steps[0].civ_bytes().unwrap(), s.steps[0].civ_bytes().unwrap());
    }

    #[test]
    fn expect_civ_rejects_an_already_framed_ask_rather_than_double_framing_it() {
        let bad = InputScript::parse("t", "expect-civ fefea2e01900fd fe fe e0 a2 19 00 a2 fd\n");
        assert!(
            bad.is_err(),
            "a pre-framed ASK must be refused at parse time, not silently sent double-framed"
        );
    }

    #[test]
    fn expect_civ_classifies_a_transmit_command_given_command_only_the_same_as_civ() {
        // 1C 00 (transmit on/off) as a bare command-only ASK parses and is
        // tagged Tx, exactly like civ's full-frame equivalent -- the two
        // ops must never drift apart on classification any more than they
        // do on wire bytes.
        let s = InputScript::parse("t", "expect-civ 1c00 fe fe e0 a2 fb fd\n").unwrap();
        assert_eq!(s.steps[0].civ_class(), Some(CivOpClass::Tx));
    }
}
