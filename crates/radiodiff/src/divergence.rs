//! The [`DivergenceStore`]: the ranked work queue the whole program exists
//! to produce.
//!
//! Every comparator emits [`Divergence`] records; the store collects them
//! and prints a count, a per-channel breakdown, and a trend against a prior
//! run's count. "Trending to zero" is the program's success metric, so the
//! store's report is designed to be read that way: a number that should
//! only ever go down, with each remaining divergence a concrete,
//! attributable fidelity task.

use crate::channel::Channel;

/// How much a divergence matters, so the queue can be ranked. Severity is
/// set by the comparator, which alone knows whether a difference is a hard
/// protocol break or an analog metric just past its window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// An exact channel disagreed (CI-V/register/LAN payload). A protocol
    /// or state break: the firmware and the radio did different things.
    Exact,
    /// An analog metric fell outside its tolerance window.
    OutOfTolerance,
    /// One side could not produce the channel while the other did. Not a
    /// fidelity defect — missing evidence — but it must be visible so a
    /// stubbed channel is never mistaken for agreement.
    NoEvidence,
}

impl Severity {
    pub fn as_str(self) -> &'static str {
        match self {
            Severity::Exact => "EXACT",
            Severity::OutOfTolerance => "WINDOW",
            Severity::NoEvidence => "NO-EVIDENCE",
        }
    }
}

/// One attributable difference.
#[derive(Debug, Clone)]
pub struct Divergence {
    /// The script that was running.
    pub script: String,
    /// 1-based step line number, and the step text.
    pub step_line_no: usize,
    pub step: String,
    /// The capture label (`shot` name or CI-V request).
    pub label: String,
    pub channel: Channel,
    pub severity: Severity,
    /// A short rendering of what was expected vs what was seen. Kept small:
    /// the full captures live in the baseline files, not here.
    pub expected: String,
    pub actual: String,
    /// Where in the capture it diverged (bin, offset, mailbox index …).
    pub locus: String,
}

/// Collects divergences for one or more script runs and reports them.
#[derive(Debug, Default)]
pub struct DivergenceStore {
    pub records: Vec<Divergence>,
}

impl DivergenceStore {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, d: Divergence) {
        self.records.push(d);
    }

    pub fn extend(&mut self, ds: impl IntoIterator<Item = Divergence>) {
        self.records.extend(ds);
    }

    /// Total count, the headline fidelity number.
    pub fn count(&self) -> usize {
        self.records.len()
    }

    /// Count of genuine fidelity defects (excludes `NoEvidence`, which is
    /// missing coverage rather than a defect).
    pub fn defect_count(&self) -> usize {
        self.records
            .iter()
            .filter(|d| d.severity != Severity::NoEvidence)
            .count()
    }

    /// Per-channel counts, in [`Channel::ALL`] order.
    pub fn by_channel(&self) -> Vec<(Channel, usize)> {
        Channel::ALL
            .iter()
            .map(|&c| (c, self.records.iter().filter(|d| d.channel == c).count()))
            .collect()
    }

    /// A plain-text report. `previous_defects`, if given, is the last run's
    /// defect count, so the report can show the trend the program is judged
    /// on. No external assets; no colour; safe to log anywhere.
    pub fn report(&self, previous_defects: Option<usize>) -> String {
        let mut s = String::new();
        let defects = self.defect_count();
        let no_evidence = self.count() - defects;
        s.push_str("=== radiodiff divergence report ===\n");
        s.push_str(&format!("{defects} fidelity divergence(s)"));
        if let Some(prev) = previous_defects {
            let arrow = match defects.cmp(&prev) {
                std::cmp::Ordering::Less => "down",
                std::cmp::Ordering::Greater => "UP",
                std::cmp::Ordering::Equal => "flat",
            };
            let delta = defects.abs_diff(prev);
            s.push_str(&format!(" (was {prev}; {arrow} {delta})"));
        }
        s.push('\n');
        if no_evidence > 0 {
            s.push_str(&format!(
                "{no_evidence} channel(s) with no evidence (stubbed/unavailable)\n"
            ));
        }
        s.push_str("by channel: ");
        s.push_str(
            &self
                .by_channel()
                .iter()
                .map(|(c, n)| format!("{}={}", c.as_str(), n))
                .collect::<Vec<_>>()
                .join("  "),
        );
        s.push('\n');
        if self.records.is_empty() {
            s.push_str("no divergences: the two radios agreed on every captured channel.\n");
            return s;
        }
        s.push_str("--- ranked ---\n");
        // Exact first, then out-of-tolerance, then no-evidence; stable
        // within a severity so the queue reads top-down as priority.
        let mut idx: Vec<usize> = (0..self.records.len()).collect();
        idx.sort_by_key(|&i| self.records[i].severity);
        for i in idx {
            let d = &self.records[i];
            s.push_str(&format!(
                "[{}] {}/{} @ line {} `{}` ({}): {}\n      expected {} | actual {}\n",
                d.severity.as_str(),
                d.script,
                d.channel.as_str(),
                d.step_line_no,
                d.step,
                d.locus,
                if d.label.is_empty() { "-" } else { &d.label },
                d.expected,
                d.actual,
            ));
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn div(channel: Channel, severity: Severity) -> Divergence {
        Divergence {
            script: "s".into(),
            step_line_no: 1,
            step: "shot x".into(),
            label: "x".into(),
            channel,
            severity,
            expected: "a".into(),
            actual: "b".into(),
            locus: "bin 3".into(),
        }
    }

    #[test]
    fn defects_exclude_no_evidence_and_trend_reads_down() {
        let mut st = DivergenceStore::new();
        st.push(div(Channel::Civ, Severity::Exact));
        st.push(div(Channel::Audio, Severity::NoEvidence));
        assert_eq!(st.count(), 2);
        assert_eq!(st.defect_count(), 1);
        let report = st.report(Some(4));
        assert!(report.contains("1 fidelity divergence"));
        assert!(report.contains("down 3"));
        assert!(report.contains("no evidence"));
    }

    #[test]
    fn an_empty_store_reports_agreement() {
        let report = DivergenceStore::new().report(None);
        assert!(report.contains("agreed on every captured channel"));
    }
}
