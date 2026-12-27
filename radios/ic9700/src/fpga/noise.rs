//! Receive noise publication. V: SYS 010027bc, 0100a78c..0100a964.
//! The relative signal-to-noise law is I, not discriminator calibration.
//! See notes/ic9700-squelch.md for units, firmware SQL and limits.

/// Existing model's relative FM idle pedestal, not measured antenna dBm.
pub const RELATIVE_FLOOR_DBM10: i32 = -1170;

fn scale(selector: u8) -> Option<(u32, f32)> {
    match selector {
        0 => Some((100, 0.2)),
        1 => Some((95, 0.5)),
        2 => Some((60, 0.7)),
        _ => None,
    }
}

/// V: unsigned low-24-bit fabric count, subtract pedestal, binary32
/// multiply, truncate, clip at 127. Selector 3 does not publish.
pub fn transform(raw: u32, selector: u8) -> Option<u8> {
    let (offset, gain) = scale(selector)?;
    Some((((raw & 0xff_ffff).saturating_sub(offset) as f32 * gain) as u32).min(127) as u8)
}

/// V: the FM width-format builder reads SIX width bits (q), then selects
/// R+14[15:14]. The thresholds correspond to 7.5 and 10.5 kHz requests.
pub fn selector(passband: u32) -> u8 {
    match (passband >> 16) & 63 {
        0..=23 => 2,
        24..=29 => 1,
        _ => 0,
    }
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct Noise {
    pub level: Option<i32>,
    pub floor: i32,
    previous: u8,
    held: u8,
}

impl Noise {
    pub const fn new() -> Self {
        Self { level: None, floor: RELATIVE_FLOOR_DBM10, previous: 0, held: 0 }
    }

    /// I: residual noise amplitude falls as 10^(-margin/20), with the
    /// unquiet count normalized to the selected Nios scale. Q24 power by
    /// squaring avoids libm, tables and per-sample floating point work.
    fn raw(&self, selector: u8) -> u32 {
        let margin = self.level.map_or(0, |level| level.saturating_sub(self.floor).clamp(0, 960));
        let mut exponent = margin as u32;
        let mut factor = 1u64 << 24;
        // round(2^24 * 10^(-0.1/20)), an analytic model constant.
        let mut power = 16_585_169u64;
        while exponent != 0 {
            if exponent & 1 != 0 { factor = (factor * power) >> 24; }
            power = (power * power) >> 24;
            exponent >>= 1;
        }
        let (offset, span) = match selector {
            0 => (100, 635),
            1 => (95, 254),
            _ => (60, 182),
        };
        offset + (span * factor).div_ceil(1 << 24) as u32
    }

    /// V: average the current and PREVIOUS transformed sample (not an
    /// exponential average), with three initial passes before sequence
    /// advancement. I: a fresh synthetic fabric event each 10 ms; no
    /// R+14 bit-20 suppression in this active receiver model.
    /// Coalesced steps assume the latest level held throughout the gap.
    pub fn advance(&mut self, ticks: u64, selector: u8, word: u16) -> u16 {
        debug_assert!(ticks != 0);
        let sample = transform(self.raw(selector), selector).unwrap();
        let payload = if ticks == 1 { ((u16::from(self.previous) + u16::from(sample)) / 2) as u8 } else { sample };
        self.previous = sample;
        let held = ticks.min(u64::from(3 - self.held));
        self.held += held as u8;
        let sequence = ((word >> 8) as u8).wrapping_add((ticks - held) as u8);
        u16::from_le_bytes([payload, sequence])
    }
}
