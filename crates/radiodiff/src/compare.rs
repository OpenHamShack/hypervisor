//! Per-channel comparators and their tolerance policy.
//!
//! Decision: the tolerances are not invented here. They are the ones the
//! `faithful-rx` suite (`radios/ic9700/tests/faithful.rs`) and the picture
//! gate (`tools/ohs_go_lane.py`) already trust, lifted into [`Tolerances`]
//! so there is one place to read and change them. The philosophy, reused
//! verbatim: EXACT where the path is deterministic (CI-V, register,
//! LAN payload, S-meter code), a bounded window where it is analog (audio
//! RMS/correlation, scope dB, picture similarity).
//!
//! A comparator never invents a reference value: it is handed the two
//! captures and reports only where they disagree beyond tolerance. The
//! baseline capture is the reference.

use crate::channel::{
    AudioWindow, Capture, CaptureData, Channel, CivFrame, DisplayImage, IqSpectrum, LanFrame,
    RegTrace,
};
use crate::divergence::{Divergence, Severity};

/// Attribution for a divergence: which script, step and label produced it.
#[derive(Debug, Clone)]
pub struct Attribution {
    pub script: String,
    pub step_line_no: usize,
    pub step: String,
    pub label: String,
}

/// The reused tolerance constants. Sources are in `notes/diff-harness/DESIGN.md`.
#[derive(Debug, Clone, Copy)]
pub struct Tolerances {
    /// Picture: a pixel counts as different only if its worst channel
    /// differs by more than this (0..255). `ohs_go_lane.py` = 24.
    pub picture_channel: u8,
    /// Picture: the capture passes only if at most this fraction of pixels
    /// so differ. `ohs_go_lane.py` = 0.60.
    pub picture_fraction: f64,
    /// Picture: fewer than this many distinct colours means a blank panel
    /// (the gate-check-the-picture guard). `ohs_go_lane.py` = 8.
    pub flat_panel_colours: usize,
    /// Audio RMS: allowed fractional difference of the tail RMS. The suite
    /// gates RMS > 50 absolutely; for a differential we compare two RMS
    /// values and allow a ratio window.
    pub audio_rms_ratio: f64,
    /// Audio 1 kHz correlation: allowed absolute difference (suite floor
    /// 0.90, so 0.05 keeps both well inside the modulation-retained band).
    pub audio_corr: f64,
    /// Scope peak bin: allowed bin difference. faithful.rs = 1.
    pub scope_peak_bins: u32,
    /// Scope/I·Q noise floor: allowed dB difference (×10). The mean-dB-diff
    /// faithful.rs measures but leaves ungated; 20 = 2.0 dB.
    pub floor_dbfs10: i32,
}

impl Default for Tolerances {
    fn default() -> Self {
        Tolerances {
            picture_channel: 24,
            picture_fraction: 0.60,
            flat_panel_colours: 8,
            audio_rms_ratio: 0.15,
            audio_corr: 0.05,
            scope_peak_bins: 1,
            floor_dbfs10: 20,
        }
    }
}

/// Compare two captures of the same channel. `expected` is the baseline
/// (golden / real radio), `actual` the candidate (emulator). Panics never;
/// a channel mismatch between the two captures is itself a divergence.
pub fn compare(
    expected: &Capture,
    actual: &Capture,
    at: &Attribution,
    tol: &Tolerances,
) -> Vec<Divergence> {
    match (&expected.data, &actual.data) {
        (CaptureData::Civ(e), CaptureData::Civ(a)) => civ(e, a, at),
        (CaptureData::Register(e), CaptureData::Register(a)) => register(e, a, at),
        (CaptureData::Lan(e), CaptureData::Lan(a)) => lan(e, a, at),
        (CaptureData::Display(e), CaptureData::Display(a)) => display(e, a, at, tol),
        (CaptureData::Audio(e), CaptureData::Audio(a)) => audio(e, a, at, tol),
        (CaptureData::Iq(e), CaptureData::Iq(a)) => iq(e, a, at, tol),
        _ => vec![one(
            at,
            expected.channel,
            Severity::Exact,
            "capture kind",
            "mismatched capture kinds",
            "",
            "",
        )],
    }
}

fn one(
    at: &Attribution,
    channel: Channel,
    severity: Severity,
    locus: impl Into<String>,
    expected: impl Into<String>,
    actual: impl Into<String>,
    _unused: &str,
) -> Divergence {
    Divergence {
        script: at.script.clone(),
        step_line_no: at.step_line_no,
        step: at.step.clone(),
        label: at.label.clone(),
        channel,
        severity,
        expected: expected.into(),
        actual: actual.into(),
        locus: locus.into(),
    }
}

// Shorter helper for the common case (no trailing arg).
fn d(
    at: &Attribution,
    channel: Channel,
    severity: Severity,
    locus: impl Into<String>,
    expected: impl Into<String>,
    actual: impl Into<String>,
) -> Divergence {
    one(at, channel, severity, locus, expected, actual, "")
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// CI-V: EXACT. The reply frame must be byte-identical.
fn civ(e: &CivFrame, a: &CivFrame, at: &Attribution) -> Vec<Divergence> {
    if e.bytes == a.bytes {
        return vec![];
    }
    // Report the first differing byte offset as the locus.
    let locus = e
        .bytes
        .iter()
        .zip(&a.bytes)
        .position(|(x, y)| x != y)
        .map(|p| format!("byte {p}"))
        .unwrap_or_else(|| "length".to_string());
    vec![d(
        at,
        Channel::Civ,
        Severity::Exact,
        locus,
        hex(&e.bytes),
        hex(&a.bytes),
    )]
}

/// LAN: payload EXACT; transport sequence/timestamps already normalised out
/// of [`LanFrame`] before it reaches here.
fn lan(e: &LanFrame, a: &LanFrame, at: &Attribution) -> Vec<Divergence> {
    let mut out = vec![];
    if e.kind != a.kind {
        out.push(d(
            at,
            Channel::Lan,
            Severity::Exact,
            "kind",
            format!("{:#06x}", e.kind),
            format!("{:#06x}", a.kind),
        ));
    }
    if e.payload != a.payload {
        out.push(d(
            at,
            Channel::Lan,
            Severity::Exact,
            "payload",
            hex(&e.payload),
            hex(&a.payload),
        ));
    }
    out
}

/// Register: EXACT. Mailbox words, commit scalars and probe reads must match.
fn register(e: &RegTrace, a: &RegTrace, at: &Attribution) -> Vec<Divergence> {
    let mut out = vec![];
    if e.mailbox.len() != a.mailbox.len() {
        out.push(d(
            at,
            Channel::Register,
            Severity::Exact,
            "mailbox len",
            e.mailbox.len().to_string(),
            a.mailbox.len().to_string(),
        ));
    } else {
        for (i, (x, y)) in e.mailbox.iter().zip(&a.mailbox).enumerate() {
            if x != y {
                out.push(d(
                    at,
                    Channel::Register,
                    Severity::Exact,
                    format!("mailbox[{i}]"),
                    format!("{x:#010x}"),
                    format!("{y:#010x}"),
                ));
            }
        }
    }
    if e.probes != a.probes {
        // Report each differing probe offset.
        let mut reported = false;
        for (ep, ap) in e.probes.iter().zip(&a.probes) {
            if ep != ap {
                out.push(d(
                    at,
                    Channel::Register,
                    Severity::Exact,
                    format!("probe {:#06x}", ep.0),
                    format!("{:#010x}", ep.1),
                    format!("{:#010x}", ap.1),
                ));
                reported = true;
            }
        }
        if !reported {
            out.push(d(
                at,
                Channel::Register,
                Severity::Exact,
                "probe set",
                format!("{} probes", e.probes.len()),
                format!("{} probes", a.probes.len()),
            ));
        }
    }
    if e.commits != a.commits {
        out.push(d(
            at,
            Channel::Register,
            Severity::Exact,
            "commits",
            e.commits.to_string(),
            a.commits.to_string(),
        ));
    }
    if e.sequence != a.sequence {
        out.push(d(
            at,
            Channel::Register,
            Severity::Exact,
            "sequence",
            e.sequence.to_string(),
            a.sequence.to_string(),
        ));
    }
    out
}

/// Count distinct colours in a decoded RGB image (the flat-panel guard).
fn distinct_colours(img: &DisplayImage, cap: usize) -> usize {
    let mut seen = std::collections::HashSet::new();
    for px in img.rgb.chunks_exact(3) {
        seen.insert([px[0], px[1], px[2]]);
        if seen.len() >= cap {
            break;
        }
    }
    seen.len()
}

/// Display: judged as a PICTURE, not as frame counters (the
/// gate-check-the-picture lesson). Two guards, both from `ohs_go_lane.py`:
/// a blank-panel guard (too few distinct colours), and a bounded per-pixel
/// difference (worst-channel delta over a tolerance, over a fraction of
/// pixels). Identical geometry is required.
fn display(
    e: &DisplayImage,
    a: &DisplayImage,
    at: &Attribution,
    tol: &Tolerances,
) -> Vec<Divergence> {
    if (e.width, e.height) != (a.width, a.height) {
        return vec![d(
            at,
            Channel::Display,
            Severity::Exact,
            "geometry",
            format!("{}x{}", e.width, e.height),
            format!("{}x{}", a.width, a.height),
        )];
    }
    let mut out = vec![];
    // Flat-panel guard on the candidate: a blank screen that passed frame
    // counters is exactly the failure this program was told to catch.
    let colours = distinct_colours(a, tol.flat_panel_colours.max(1) + 1);
    if colours < tol.flat_panel_colours {
        out.push(d(
            at,
            Channel::Display,
            Severity::OutOfTolerance,
            "flat panel",
            format!(">= {} colours", tol.flat_panel_colours),
            format!("{colours} colour(s) — blank panel"),
        ));
    }
    // Bounded picture difference.
    let total = (e.rgb.len() / 3).max(1);
    let mut differing = 0usize;
    for (pe, pa) in e.rgb.chunks_exact(3).zip(a.rgb.chunks_exact(3)) {
        let worst = (0..3).map(|k| pe[k].abs_diff(pa[k])).max().unwrap_or(0);
        if worst > tol.picture_channel {
            differing += 1;
        }
    }
    let fraction = differing as f64 / total as f64;
    if fraction > tol.picture_fraction {
        out.push(d(
            at,
            Channel::Display,
            Severity::OutOfTolerance,
            format!("{:.1}% pixels differ", fraction * 100.0),
            format!(
                "<= {:.0}% over channel-tol {}",
                tol.picture_fraction * 100.0,
                tol.picture_channel
            ),
            format!("{:.1}%", fraction * 100.0),
        ));
    }
    out
}

/// Audio: windowed, except the deterministic S-meter code (EXACT) and the
/// scope peak bin (within 1 bin, as faithful.rs gates it).
fn audio(e: &AudioWindow, a: &AudioWindow, at: &Attribution, tol: &Tolerances) -> Vec<Divergence> {
    let mut out = vec![];
    if e.meter_code != a.meter_code {
        out.push(d(
            at,
            Channel::Audio,
            Severity::Exact,
            "meter code",
            e.meter_code.to_string(),
            a.meter_code.to_string(),
        ));
    }
    if e.scope_peak_bin.abs_diff(a.scope_peak_bin) > tol.scope_peak_bins {
        out.push(d(
            at,
            Channel::Audio,
            Severity::OutOfTolerance,
            "scope peak bin",
            e.scope_peak_bin.to_string(),
            a.scope_peak_bin.to_string(),
        ));
    }
    let rms_ref = e.rms.abs().max(1e-9);
    if (e.rms - a.rms).abs() / rms_ref > tol.audio_rms_ratio {
        out.push(d(
            at,
            Channel::Audio,
            Severity::OutOfTolerance,
            "tail RMS",
            format!("{:.1}", e.rms),
            format!("{:.1}", a.rms),
        ));
    }
    if (e.corr_1khz - a.corr_1khz).abs() > tol.audio_corr {
        out.push(d(
            at,
            Channel::Audio,
            Severity::OutOfTolerance,
            "1 kHz correlation",
            format!("{:.3}", e.corr_1khz),
            format!("{:.3}", a.corr_1khz),
        ));
    }
    if (e.noise_floor_dbfs10 - a.noise_floor_dbfs10).abs() > tol.floor_dbfs10 {
        out.push(d(
            at,
            Channel::Audio,
            Severity::OutOfTolerance,
            "noise floor",
            format!("{} dBFS10", e.noise_floor_dbfs10),
            format!("{} dBFS10", a.noise_floor_dbfs10),
        ));
    }
    out
}

/// I/Q: spectral. Peak bin within 1 bin (deterministic), and the mean
/// per-bin dB difference within the floor tolerance (the hook faithful.rs
/// measures but leaves ungated — this is where a differential run gates it).
fn iq(e: &IqSpectrum, a: &IqSpectrum, at: &Attribution, tol: &Tolerances) -> Vec<Divergence> {
    let mut out = vec![];
    if e.peak_bin.abs_diff(a.peak_bin) > tol.scope_peak_bins {
        out.push(d(
            at,
            Channel::Iq,
            Severity::OutOfTolerance,
            "peak bin",
            e.peak_bin.to_string(),
            a.peak_bin.to_string(),
        ));
    }
    if e.bins_dbfs10.len() != a.bins_dbfs10.len() {
        out.push(d(
            at,
            Channel::Iq,
            Severity::Exact,
            "spectrum len",
            e.bins_dbfs10.len().to_string(),
            a.bins_dbfs10.len().to_string(),
        ));
        return out;
    }
    let n = e.bins_dbfs10.len().max(1);
    let mean: i64 = e
        .bins_dbfs10
        .iter()
        .zip(&a.bins_dbfs10)
        .map(|(x, y)| (x - y).unsigned_abs() as i64)
        .sum::<i64>()
        / n as i64;
    if mean as i32 > tol.floor_dbfs10 {
        out.push(d(
            at,
            Channel::Iq,
            Severity::OutOfTolerance,
            "mean per-bin dB",
            format!("<= {} dBFS10", tol.floor_dbfs10),
            format!("{mean} dBFS10"),
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::channel::Capture;

    fn at() -> Attribution {
        Attribution {
            script: "s".into(),
            step_line_no: 1,
            step: "civ".into(),
            label: "x".into(),
        }
    }

    #[test]
    fn identical_civ_is_clean_and_a_changed_byte_is_an_exact_divergence() {
        let a = Capture::civ(
            "x",
            vec![
                0xFE, 0xFE, 0xE0, 0xA2, 0x03, 0x00, 0x00, 0x00, 0x45, 0x01, 0xFD,
            ],
        );
        let b = a.clone();
        assert!(compare(&a, &b, &at(), &Tolerances::default()).is_empty());
        let mut c = match &b.data {
            CaptureData::Civ(f) => f.clone(),
            _ => unreachable!(),
        };
        c.bytes[5] = 0x99;
        let c = Capture::civ("x", c.bytes);
        let divs = compare(&a, &c, &at(), &Tolerances::default());
        assert_eq!(divs.len(), 1);
        assert_eq!(divs[0].severity, Severity::Exact);
        assert_eq!(divs[0].locus, "byte 5");
    }

    #[test]
    fn a_blank_candidate_panel_is_flagged_even_if_it_matches_pixel_wise() {
        // Both all-black: pixel diff is zero, but the flat-panel guard must
        // still fire on the candidate (counters-pass-but-screen-blank).
        let black = DisplayImage {
            width: 4,
            height: 1,
            rgb: vec![0; 12],
        };
        let e = Capture::display("x", black.clone());
        let a = Capture::display("x", black);
        let divs = compare(&e, &a, &at(), &Tolerances::default());
        assert!(divs.iter().any(|x| x.locus == "flat panel"));
    }

    #[test]
    fn a_rich_identical_picture_is_clean() {
        let mut rgb = Vec::new();
        for k in 0..64u16 {
            rgb.extend_from_slice(&[(k * 3) as u8, (k * 5) as u8, (k * 7) as u8]);
        }
        let img = DisplayImage {
            width: 8,
            height: 8,
            rgb,
        };
        let e = Capture::display("x", img.clone());
        let a = Capture::display("x", img);
        assert!(compare(&e, &a, &at(), &Tolerances::default()).is_empty());
    }
}
