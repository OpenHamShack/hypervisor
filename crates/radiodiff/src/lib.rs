//! `radiodiff` — the differential fidelity harness.
//!
//! One scripted input, two radios, every output channel diffed. The point
//! of the whole icom-hv program is that we run Icom's real firmware on
//! emulated silicon AND (from ~2 Jan 2027) own the real radios, so we can
//! drive both from the same [`InputScript`] and turn "we think it is
//! faithful" into a ranked, shrinking list of concrete divergences.
//!
//! The design and the reasoning behind every choice here are in
//! `notes/diff-harness/DESIGN.md`; this module doc only names the pieces.
//!
//!   * [`Radio`] — the abstraction both sides implement. [`EmulatorRadio`]
//!     drives our existing IC-9700 models; [`RealRadio`] is the hardware
//!     adapter, feature-gated and stubbed until the radios are wired in;
//!     [`GoldenRadio`] replays a committed baseline so the rig proves
//!     itself with no hardware at all.
//!   * [`script`] — the input format. It is the repo's existing, already
//!     security-reviewed `tools/fw_script.py` grammar, so a script written
//!     here also runs unchanged under `tools/fw_try`.
//!   * [`channel`] / [`compare`] — the output channels, each captured in a
//!     canonical comparable form with its own comparator and tolerance
//!     policy (exact where the path is deterministic, windowed where it is
//!     analog — the `faithful-rx` philosophy, reused not reinvented).
//!   * [`divergence`] — the ranked work queue: per (script, step, channel)
//!     expected/actual/severity, a count and a trend.
//!   * [`runner`] — drives a script across two radios and fills a
//!     [`DivergenceStore`].

pub mod channel;
pub mod civ_corpus;
pub mod civ_corpus_ic7300;
pub mod civ_corpus_ic705;
pub mod compare;
pub mod divergence;
pub mod emulator;
pub mod firmware;
pub mod golden;
pub mod jsonlite;
pub mod radio;
pub mod real;
pub mod runner;
pub mod script;

pub use channel::{Capture, Channel};
pub use divergence::{Divergence, DivergenceStore, Severity};
pub use emulator::EmulatorRadio;
pub use golden::GoldenRadio;
pub use radio::{Descriptor, Radio, RadioKind, StepOutput, Unavailable};
pub use real::RealRadio;
pub use runner::DiffRunner;
pub use script::{InputScript, Step};
