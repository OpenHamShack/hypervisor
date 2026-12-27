//! A synthetic RX signal source for scope rows, for a capture with no RF
//! plugged in (hv has none: see lib.rs).
//!
//! With no live spectrum feed, fpga.rs's idle acquisition clock
//! (`scope_clock`) publishes an all-zero row at the scope's own cadence -
//! correct for a real receiver with nothing on the antenna, but a
//! waterfall painting that solid black cannot show new display work (the
//! VDC5 scroll/palette path) in a picture, only in counters. This module
//! replaces that all-zero fill with a configurable carrier, noise floor
//! and extra tones, in the same byte scale `receive.rs`'s real spectrum
//! path writes (`((dbm10 + 1400) / 5).clamp(44, 255)`: floor around 44-48,
//! peak 255).
//!
//! TEST SIGNAL ONLY, behind the `scope-testsig` feature. Off, this module
//! does not exist and `scope_clock` keeps publishing all zero, so stock/
//! default scope output is byte-identical to before this file existed.
//! Mirrors `audio.rs`'s `Config { tones, noise }` test-source shape.

use super::BINS;

/// One synthetic carrier: `offset_hz` from the scope's centre (bin 237;
/// negative is below centre), `level` in the scope row's own byte scale
/// (0 is off; see the module doc for the floor/peak convention).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Tone {
    pub offset_hz: i32,
    pub level: u8,
}

impl Tone {
    pub const OFF: Tone = Tone { offset_hz: 0, level: 0 };
}

/// The synthetic source's settings, changed while running (board.rs holds
/// one `Config` per `Fpga`, applied the next time `scope_clock` publishes
/// an idle row).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Config {
    /// The main carrier.
    pub carrier: Tone,
    /// Up to two further carriers, beyond `carrier`.
    pub tones: [Tone; 2],
    /// The level every bin without a carrier sits at (0: no floor, the
    /// same all-zero bins the feature being off would leave).
    pub noise_floor: u8,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            // A few bins off centre (237) at a typical few-hundred-kHz
            // span, clearly apart from the centre bin on a waterfall
            // rather than looking like a stray DC artefact there.
            carrier: Tone { offset_hz: 6_000, level: 200 },
            tones: [Tone::OFF; 2],
            noise_floor: 60,
        }
    }
}

impl Config {
    /// Every bin at the all-zero level `scope_clock` already publishes
    /// with the feature off: no floor, no carrier, no tones.
    pub const SILENT: Config = Config { carrier: Tone::OFF, tones: [Tone::OFF; 2], noise_floor: 0 };
}

/// The bin nearest `offset_hz` from the scope's centre (bin 237) at
/// `span_hz`: the inverse of `receive.rs`'s real mapping (`frequency =
/// centre + (k - 237) * span / BINS`), so an injected carrier lands where
/// a real one at the same offset would.
fn bin_for(offset_hz: i32, span_hz: u32) -> usize {
    let span = i64::from(span_hz.max(1));
    let num = i64::from(offset_hz) * BINS as i64;
    // Round to the nearest bin rather than truncating towards zero, so a
    // small offset at a wide span still lands predictably.
    let half = span / 2;
    let rounded = if num >= 0 { num + half } else { num - half };
    (237 + rounded / span).clamp(0, BINS as i64 - 1) as usize
}

/// A small deterministic generator (the same multiply-add `Tones` in
/// `parts::audio` uses) so the noise floor visibly varies row to row
/// without needing a persistent RNG field: each row's bins are seeded
/// from `seed` (the scope's own completed-row count) and the bin index.
fn jitter(seed: u32, bin: usize) -> u8 {
    let x = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
    let x = x.wrapping_add((bin as u32).wrapping_mul(2_654_435_761))
        .wrapping_mul(1_103_515_245)
        .wrapping_add(12_345);
    ((x >> 24) & 7) as u8
}

/// One synthetic row at `span_hz`, for a scope unit whose idle clock
/// would otherwise publish all zero. `seed` (the scope's row count)
/// varies the floor's jitter from row to row.
pub fn row(config: &Config, span_hz: u32, seed: u32) -> [u8; BINS] {
    let mut out = [0u8; BINS];
    if config.noise_floor > 0 {
        for (k, v) in out.iter_mut().enumerate() {
            *v = config.noise_floor.saturating_add(jitter(seed, k));
        }
    }
    for tone in core::iter::once(&config.carrier).chain(config.tones.iter()) {
        if tone.level == 0 {
            continue;
        }
        let k = bin_for(tone.offset_hz, span_hz);
        out[k] = out[k].max(tone.level);
    }
    out
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn silent_config_is_all_zero() {
        assert_eq!(row(&Config::SILENT, 20_000, 7), [0u8; BINS]);
    }

    #[test]
    fn carrier_lands_on_centre_with_zero_offset() {
        let cfg = Config { carrier: Tone { offset_hz: 0, level: 200 }, tones: [Tone::OFF; 2], noise_floor: 0 };
        let r = row(&cfg, 20_000, 0);
        assert_eq!(r[237], 200);
        assert_eq!(r.iter().filter(|&&v| v != 0).count(), 1);
    }

    #[test]
    fn carrier_offset_moves_the_bin_in_the_expected_direction() {
        let span = 20_000u32;
        let cfg = Config { carrier: Tone { offset_hz: 2_000, level: 255 }, tones: [Tone::OFF; 2], noise_floor: 0 };
        let r = row(&cfg, span, 0);
        let bin = r.iter().position(|&v| v == 255).unwrap();
        assert!(bin > 237, "a positive offset must move the carrier above centre, got bin {bin}");
    }

    #[test]
    fn noise_floor_fills_every_bin_without_drowning_the_carrier() {
        let cfg = Config { carrier: Tone { offset_hz: 4_000, level: 220 }, tones: [Tone::OFF; 2], noise_floor: 50 };
        let r = row(&cfg, 20_000, 3);
        assert!(r.iter().all(|&v| v >= 50), "every bin must sit at or above the floor");
        assert!(r.iter().any(|&v| v == 220), "the carrier bin must keep its own level");
    }
}
