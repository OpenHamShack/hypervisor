//! Shared receive FSK slicer. Radio wiring owns UART/Baudot and gating;
//! no text is injected. Original model first used by IC-7300 (notes/rtty.md).
//!
//! Original noncoherent quadrature correlators, fixed point. This is a
//! behavioural tone detector, not a port of the C6745's filter coefficients.
use crate::audio::{phase_inc, sin_q15};

pub const RATE: u32 = 12_000;
const WINDOW: usize = 96; // 8 ms, independent of the input's baud rate.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Settings {
    pub mark: u32,
    pub shift: u32,
    pub reverse: bool,
}
impl Settings {
    /// RTD's receive filters are fixed. P[0x41]'s configurable mark/shift
    /// feed another path; they do not retune the stock receive decoder.
    /// P[0x22] byte 1 selects normal/reverse. See notes/rtty.md.
    pub fn from_commands(mode: u8, _tone: u32) -> Option<Self> {
        if !matches!(mode, 4 | 5) {
            return None;
        }
        Some(Self {
            mark: 2125,
            shift: 170,
            reverse: mode == 5,
        })
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Demodulator {
    phase: [u32; 2],
    increment: [u32; 2],
    history: [[[i32; 2]; 2]; WINDOW],
    sums: [[i64; 2]; 2],
    power: [i64; WINDOW],
    total_power: i64,
    cursor: usize,
    filled: usize,
    reverse: bool,
    high: bool,
}
impl Demodulator {
    pub fn new(s: Settings) -> Self {
        Self {
            phase: [0; 2],
            increment: [phase_inc(s.mark, RATE), phase_inc(s.mark + s.shift, RATE)],
            history: [[[0; 2]; 2]; WINDOW],
            sums: [[0; 2]; 2],
            power: [0; WINDOW],
            total_power: 0,
            cursor: 0,
            filled: 0,
            reverse: s.reverse,
            high: true,
        }
    }
    /// Signed PCM16. Silence/unresolved tones leave the wire at idle mark.
    pub fn sample(&mut self, pcm: i16) -> bool {
        let x = pcm as i32;
        for tone in 0..2 {
            let phase = self.phase[tone];
            let pair = [sin_q15(phase), sin_q15(phase.wrapping_add(1 << 30))];
            for (k, oscillator) in pair.into_iter().enumerate() {
                let v = (x * oscillator) >> 15;
                self.sums[tone][k] += (v - self.history[self.cursor][tone][k]) as i64;
                self.history[self.cursor][tone][k] = v;
            }
            self.phase[tone] = phase.wrapping_add(self.increment[tone]);
        }
        self.total_power += (x as i64 * x as i64) - self.power[self.cursor];
        self.power[self.cursor] = x as i64 * x as i64;
        self.cursor = (self.cursor + 1) % WINDOW;
        self.filled = (self.filled + 1).min(WINDOW);
        let energy = self.sums.map(|q| q[0] * q[0] + q[1] * q[1]);
        let best = energy[0].max(energy[1]);
        // Reject silence and signals outside the two tone passbands. These
        // acquisition floors are model choices, not the radio's SQL knob.
        if self.filled < WINDOW
            || self.total_power < WINDOW as i64 * 16
            || best * 5 < self.total_power * WINDOW as i64
        {
            self.high = true;
        } else if energy[0] != energy[1] {
            self.high = (energy[0] > energy[1]) ^ self.reverse;
        }
        self.high
    }
    pub fn high(&self) -> bool {
        self.high
    }
}
