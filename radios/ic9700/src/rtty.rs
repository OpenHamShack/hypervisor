//! FPGA receive decision wires to CPLD +4 bits 2/3, clocked independently
//! of SSIF and speaker. E1.50 owns UART, Baudot and text. Evidence/limits:
//! notes/ic9700-dxfmt.md. This uses the original shared quadrature slicer.
use parts::{audio::{Reader, RfIn}, rtty::{Demodulator, Settings}};
use crate::audio::FRAME_HZ;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Receiver {
    settings: Option<Settings>,
    slicer: Option<Demodulator>,
    reader: Reader,
    origin_ns: u64,
    frames: u64,
    sum: i64,
}
impl Receiver {
    pub fn new() -> Self {
        Self { settings: None, slicer: None, reader: Reader::default(), origin_ns: 0, frames: 0, sum: 0 }
    }
    pub fn reset(&mut self) { *self = Self::new(); }
    pub fn read(&mut self, source: &mut RfIn, mode: Option<u8>, now_ns: u64) -> bool {
        let settings = mode.and_then(|m| Settings::from_commands(m, 0)).filter(|_| source.live());
        if settings != self.settings || now_ns < self.origin_ns {
            self.reset();
            self.settings = settings;
            self.slicer = settings.map(Demodulator::new);
            self.origin_ns = now_ns;
        }
        let frames = (now_ns.saturating_sub(self.origin_ns) as u128 * FRAME_HZ as u128 / 1_000_000_000) as u64;
        if frames.saturating_sub(self.frames) > (FRAME_HZ / 10) as u64 {
            self.reset();
            return true;
        }
        let Some(slicer) = &mut self.slicer else { return true; };
        source.steer(&mut self.reader, frames.saturating_sub(self.frames));
        while self.frames < frames {
            self.sum += i64::from(source.sample(&mut self.reader));
            self.frames += 1;
            if self.frames.is_multiple_of(8) {
                slicer.sample((self.sum >> 11).clamp(-32768, 32767) as i16);
                self.sum = 0;
            }
        }
        slicer.high()
    }
}
impl Default for Receiver { fn default() -> Self { Self::new() } }
