//! Shared-chain output at the IC-9700's FPGA boundary. The RF wire carries
//! these same audio, level and absolute-frequency spectrum frames.
use crate::{
    audio::FpgaAudio,
    fpga::{BINS, Fpga},
};
use parts::{
    iq::{Adapter, Calibration, Mode, ScopeConfig, Tuning},
    rflink::RfSink,
};

pub const CALIBRATION: Calibration = Calibration::RELATIVE;

/// E150's two 40-byte scope state records, produced by 0x201034a0.
/// Match the programmed acquisition generation before removing its bias.
/// FIX keeps its native window displacement; special sources stay raw.
pub fn sync_scope_axes(fpga: &mut Fpga, mem: &mut dyn hv_core::mmio::GuestMem) {
    #[cfg(feature = "guest-ohs")]
    {
        // This guest supplies the display axis directly in +804/+c04.
        // Even plausible-looking foreign RAM must never select E1.50 bias.
        let _ = mem;
        for scope in &mut fpga.scopes { scope.set_display_bias(0); }
    }
    #[cfg(not(feature = "guest-ohs"))]
    for (unit, scope) in fpga.scopes.iter_mut().enumerate() {
        let mut state = [0; 40];
        let bias = (|| {
            mem.read(0x204b_7fbc + unit as u32 * 40, &mut state).ok()?;
            let word = |n| i64::from(u32::from_le_bytes(state[n..n + 4].try_into().unwrap()));
            let dial = word(0x10);
            let raw = word(0x1c) as i32;
            if dial == 0 || word(0x14) == 0 || state[5] > 1
                || scope.receiver() != Some(state[3])
                || dial + i64::from(raw) != scope.centre_hz() {
                return None;
            }
            let display = if state[5] == 1 { word(0x0c) - dial } else { 0 };
            i32::try_from(i64::from(raw) - display).ok()
        })();
        scope.set_display_bias(bias.unwrap_or(0));
    }
}

pub struct Receive<'a>(pub &'a mut FpgaAudio, pub &'a mut Fpga);

/// Configure a local Chain and its real scope coordinates. Production callers
/// resolve RF-unit/mailbox controls through receiver_words before CI-V fallback.
pub fn tuning(fpga: &Fpga, hz: i64, mode: Mode) -> Tuning {
    let s = &fpga.scopes[0];
    let mut scope = ScopeConfig::new(s.display_centre_hz(), s.span_hz());
    scope.floor_dbfs10 = -1100;
    scope.ceiling_dbfs10 = -300; // 80 dB / 160 half-dB display units
    scope.average_shift = ((s.regs[0] >> 5) & 3) as u8;
    scope.rows_per_second = s.rows_per_second();
    Tuning { hz, mode, scope }
}

impl Adapter for Receive<'_> {
    fn calibration(&self) -> Calibration {
        CALIBRATION
    }
}
impl RfSink for Receive<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.audio_for(0, rate, pcm);
    }
    fn level(&mut self, dbm10: i32) {
        self.level_for(0, dbm10);
    }
    fn spectrum(&mut self, now: u64, start: i64, step: i64, bins: &[i16]) {
        self.spectrum_for(0, now, start, step, bins);
    }
    fn audio_for(&mut self, rx: u8, rate: u32, pcm: &[i16]) {
        if crate::adc_routing::available(self.1, rx as usize) {
            self.0.rf_audio_for(rx as usize, rate, pcm);
        } else { self.off_for(rx); }
    }
    fn if_audio_for(&mut self, rx: u8, pcm: &[i16]) {
        if crate::adc_routing::available(self.1, rx as usize) {
            self.0.rf_if_for(rx as usize, pcm);
        } else { self.off_for(rx); }
    }
    fn if_audio(&mut self, pcm: &[i16]) { self.if_audio_for(0, pcm); }
    fn level_for(&mut self, rx: u8, dbm10: i32) {
        if crate::adc_routing::available(self.1, rx as usize) {
            self.1.set_level(rx as usize, dbm10);
        } else { self.off_for(rx); }
    }
    fn spectrum_for(&mut self, rx: u8, now: u64, start: i64, step: i64, bins: &[i16]) {
        // Before the routing check: an unavailable route still means a
        // live source, whose silence fpga.rs's idle clock must not fill.
        self.1.spectrum_seen(rx, now);
        if !crate::adc_routing::available(self.1, rx as usize) {
            self.off_for(rx);
            return;
        }
        if step <= 0 || bins.is_empty() {
            return;
        }
        let centres = [self.1.scope_content_centre(0), self.1.scope_content_centre(1)];
        for (s, centre) in self.1.scopes.iter_mut().zip(centres) {
            if !s.enabled() || s.receiver() != Some(rx) {
                continue;
            }
            // HOLD (control bit 0): rows still go, all zero, as on a real
            // IC-9700 with control 1.
            if s.held() {
                s.publish(&[0; BINS]);
                continue;
            }
            // The scope's content follows the receiver's LO, the frequency
            // the sub CPU was last told (on silicon, retuning MAIN through
            // the sub CPU moved a beacon across the scope while +0x804
            // stayed put): with no real tuning the FPGA sees nothing and the
            // row is all floor, at Icom's cadence.
            let Some(centre) = centre else {
                s.publish(&[0; BINS]);
                continue;
            };
            let width = (s.span_hz() as i64 * 1000 / BINS as i64).max(1);
            // Bin k is at centre + (k - 237) * span / 475: a real IC-9700
            // put a station on its scope centre in bins 236-237 and one
            // 65 kHz below in bins 87-93 at a 200 kHz span (real hardware,
            // 2 Dec 2026). Before, the centre fell half a bin past 237.
            let mut row = [0; BINS];
            for (k, v) in row.iter_mut().enumerate() {
                // Divide each coordinate once: accumulating a truncated bin
                // width would skew the right edge of the measured axis.
                let frequency = centre * 1000 + (k as i64 - 237) * s.span_hz() as i64 * 1000 / BINS as i64;
                let d = frequency - start;
                // A missing RF frequency is the floor, never the other edge.
                if d < -step / 2 || d >= bins.len() as i64 * step - step / 2 {
                    continue;
                }
                let a = ((d - width / 2 + step / 2).div_euclid(step))
                    .clamp(0, bins.len() as i64 - 1) as usize;
                let b = ((d + width / 2 + step / 2).div_euclid(step))
                    .clamp(a as i64, bins.len() as i64 - 1) as usize;
                let dbm10 = *bins[a..=b].iter().max().unwrap() as i32;
                // Firmware adds reference level in software, then clips at 160.
                // The model's -140 dBm origin is relative (-110 dBFS).
                // The measured receive floor is 44-48 half-dB. Even an
                // ideal digital source has this modelled receiver floor;
                // absent RF/LO, HOLD and out-of-window bins remain zero.
                *v = ((dbm10 + 1400) / 5).clamp(44, 255) as u8;
            }
            s.publish(&row);
        }
    }
    fn off_for(&mut self, rx: u8) {
        if rx < 2 {
            self.0.rf_off_for(rx as usize);
            self.1.rf_off_for(rx);
        }
    }
    fn off(&mut self) {
        self.0.rf_off();
        self.1.rf_off();
    }
}

/// Generic remains the default. The coordinator owns the private blob and
/// its lifetime; malformed, absent or unsupported data falls back as a unit.
#[cfg(feature = "faithful-rx")]
#[derive(Clone, Copy, Default)]
pub enum Profile {
    #[default]
    Generic,
    Faithful(Option<&'static [u8]>),
}
#[cfg(feature = "faithful-rx")]
#[derive(Debug, PartialEq, Eq)]
pub enum Selection { Generic, Faithful, Fallback(&'static str) }
#[cfg(feature = "faithful-rx")]
pub fn chain<const F: usize, const N: usize>(rate: u32, centre: i64, profile: Profile)
    -> (parts::iq::Chain<F, N>, Selection)
{
    use parts::iq::tables::Tables;
    let mut chain = parts::iq::Chain::new(rate, centre);
    let selected = match profile {
        Profile::Generic => Selection::Generic,
        Profile::Faithful(None) => Selection::Fallback("private RX tables absent"),
        Profile::Faithful(Some(bytes)) => match Tables::parse(bytes) {
            Err(why) => Selection::Fallback(why),
            Ok(t) if chain.use_tables(t) => Selection::Faithful,
            Ok(_) => Selection::Fallback("unsupported private RX source clock"),
        },
    };
    (chain, selected)
}
