//! [`DiffRunner`]: drive one script across two radios and diff every
//! channel, step by step.
//!
//! Convention: the `baseline` radio is the reference (a golden capture, or
//! — later — a real radio); the `candidate` is the one under test (the
//! emulator). A channel that only one side can produce is recorded as a
//! `NoEvidence` divergence so a stubbed or firmware-only channel is visible
//! and never silently counted as agreement.

use std::collections::BTreeMap;

use crate::channel::{Capture, Channel};
use crate::compare::{self, Attribution, Tolerances};
use crate::divergence::{Divergence, DivergenceStore, Severity};
use crate::radio::Radio;
use crate::script::InputScript;

pub struct DiffRunner {
    baseline: Box<dyn Radio>,
    candidate: Box<dyn Radio>,
    tol: Tolerances,
    pub store: DivergenceStore,
}

impl DiffRunner {
    pub fn new(baseline: Box<dyn Radio>, candidate: Box<dyn Radio>) -> Self {
        DiffRunner {
            baseline,
            candidate,
            tol: Tolerances::default(),
            store: DivergenceStore::new(),
        }
    }

    pub fn with_tolerances(mut self, tol: Tolerances) -> Self {
        self.tol = tol;
        self
    }

    /// Run one script, accumulating divergences into `self.store`.
    /// Returns an error only if a radio could not start a run.
    pub fn run(&mut self, script: &InputScript) -> Result<(), String> {
        self.baseline
            .reset()
            .map_err(|e| format!("baseline radio reset: {e}"))?;
        self.candidate
            .reset()
            .map_err(|e| format!("candidate radio reset: {e}"))?;

        for step in &script.steps {
            let b = self.baseline.drive(step);
            let c = self.candidate.drive(step);
            let at = Attribution {
                script: script.name.clone(),
                step_line_no: step.line_no,
                step: step.line(),
                label: step.label(),
            };

            // Index each side's captures by channel. A step produces at most
            // one capture per channel (the `shot` snapshot / CI-V reply).
            let b_caps = index(&b.captures);
            let c_caps = index(&c.captures);

            // The reasons each side gave for a missing channel.
            let b_na: BTreeMap<Channel, String> = b
                .unavailable
                .iter()
                .map(|u| (u.channel, u.reason.clone()))
                .collect();
            let c_na: BTreeMap<Channel, String> = c
                .unavailable
                .iter()
                .map(|u| (u.channel, u.reason.clone()))
                .collect();

            for ch in Channel::ALL {
                match (b_caps.get(&ch), c_caps.get(&ch)) {
                    (Some(be), Some(ca)) => {
                        self.store.extend(compare::compare(be, ca, &at, &self.tol));
                    }
                    (Some(_), None) => {
                        // Baseline had evidence, candidate did not.
                        if let Some(reason) = present_reason(&c_na, &ch) {
                            self.store
                                .push(no_evidence(&at, ch, "candidate missing", reason));
                        }
                    }
                    (None, Some(_)) => {
                        if let Some(reason) = present_reason(&b_na, &ch) {
                            self.store
                                .push(no_evidence(&at, ch, "baseline missing", reason));
                        }
                    }
                    // Neither produced it: the channel is simply not covered
                    // by this step. Not recorded.
                    (None, None) => {}
                }
            }
        }
        Ok(())
    }

    /// Report helper, forwarding the trend baseline.
    pub fn report(&self, previous_defects: Option<usize>) -> String {
        let b = self.baseline.descriptor();
        let c = self.candidate.descriptor();
        let header = format!(
            "baseline: {} [{}] {}\ncandidate: {} [{}] {}\n",
            b.model.as_str(),
            b.kind.as_str(),
            b.detail,
            c.model.as_str(),
            c.kind.as_str(),
            c.detail,
        );
        header + &self.store.report(previous_defects)
    }
}

fn index(caps: &[Capture]) -> BTreeMap<Channel, Capture> {
    caps.iter().map(|c| (c.channel, c.clone())).collect()
}

/// Only record a no-evidence divergence when the missing side actually
/// declared the channel unavailable (so we have a reason to show). A
/// channel neither side ever mentions is just uncovered.
fn present_reason<'a>(na: &'a BTreeMap<Channel, String>, ch: &Channel) -> Option<&'a str> {
    na.get(ch).map(String::as_str)
}

fn no_evidence(at: &Attribution, channel: Channel, which: &str, reason: &str) -> Divergence {
    Divergence {
        script: at.script.clone(),
        step_line_no: at.step_line_no,
        step: at.step.clone(),
        label: at.label.clone(),
        channel,
        severity: Severity::NoEvidence,
        expected: which.to_string(),
        actual: reason.to_string(),
        locus: "coverage".to_string(),
    }
}
