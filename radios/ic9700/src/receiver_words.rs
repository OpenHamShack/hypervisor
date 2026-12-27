//! Real receive controls: RF-unit SCIF3 register block and committed X words.
//! See notes/ic9700-receiver-words.md for evidence and limits. These decode
//! requests, not PLL lock, calibration or a physical filter response.
use crate::{board::Parts, fpga::Fpga, subcpu::SubCpu};

/// Keep requested Hz readbacks intact while withdrawing unavailable receive
/// outputs, including queued AF/IF from a previously valid allocation.
pub fn sync_routing(parts: &mut Parts) {
    let words = (parts.fpga.parameters.commits != 0).then(||
        [parts.fpga.parameters.word(0x684), parts.fpga.parameters.word(0x6c4)]);
    parts.audio.speaker_routing(words, parts.cpld.serial.speaker_select1());
    parts.fpga.receive_paths = parts.cpld.serial.receive_paths();
    parts.fpga.set_rf_tuned(core::array::from_fn(|rx| rf_hz(&parts.sub, rx)));
    for rx in 0..2 {
        // The AF side of DX_FMT's tap follows the committed demodulator;
        // the OHS guest commits none, so its own tuning stands in, as in
        // tuning(). DX_FMT itself never depends on this.
        let demod = mode(&parts.fpga, rx);
        #[cfg(feature = "guest-ohs")]
        let demod = demod.or_else(|| parts.fpga.guest_rx.tuning(rx).map(|t| t.1));
        parts.audio.set_rx_mode(rx, demod);
        if !crate::adc_routing::available(&parts.fpga, rx) {
            parts.audio.rf_off_for(rx);
            parts.fpga.rf_off_for(rx as u8);
        }
    }
}

/// Last receive LO, independent of path enable. SUB-off emits no LO record
/// (SUB 0x08003c28..7c); use tuning(), not this readback, for availability.
pub fn rf_hz(sub: &SubCpu, rx: usize) -> Option<u64> {
    sub.rf_hz(rx)
}

fn processing(fpga: &Fpga, rx: usize) -> Option<u32> {
    #[cfg(feature = "fpga-real")]
    { return (rx < 2 && fpga.real.commits != 0 && fpga.real.healthy()).then(|| fpga.real.system.hw.receive[rx].demod as u32); }
    #[cfg(not(feature = "fpga-real"))]
    (rx < 2 && fpga.parameters.commits != 0)
        .then(|| (fpga.parameters.word(0x444 + rx as u32 * 0x100) >> 8) & 255)
}
/// Return the RF link's CI-V-numbered demodulator selector. Known codec
/// cases without a supported demodulator explicitly mute, rather than
/// silently reusing an unrelated fallback mode.
pub fn mode(fpga: &Fpga, rx: usize) -> Option<u8> {
    Some(match processing(fpga, rx)? {
        0 => 1, 1 => 0, 2 => 3, 3 => 7, 10 => 2, 11 | 12 => 5,
        4 => 4, 5 => 8, 16 | 17 => 255,
        _ => return None,
    })
}
fn s13(word: u32) -> i32 { ((word as i32) << 19) >> 19 }

/// Committed receive controls only. No settings inference or TX requests.
pub fn dsp_controls(fpga: &Fpga, rx: usize) -> Option<parts::iq::ic9700::Controls> {
    processing(fpga, rx)?;
    let w = |offset| fpga.parameters.word(offset + rx as u32 * 0x100);
    Some(parts::iq::ic9700::Controls { passband: w(0x440), mode: w(0x444),
        enable: w(0x400), agc: w(0x448), nb: w(0x44c), notch: w(0x450), nr: w(0x48c) })
}

/// Packed receive observations for the I/Q worker. Bit 31 qualifies a
/// complete select-1 word; bit 24 is the committed RFB selector. Only
/// preamp/ATT bits cross cores; no physical latch output can be driven.
pub fn frontend_controls(parts: &Parts, rx: usize) -> u32 {
    if parts.cpld.serial.receive_paths().is_none() { return 0; }
    let Some(input) = crate::adc_routing::selected(&parts.fpga, rx) else { return 0; };
    (1 << 31) | (u32::from(input == crate::adc_routing::Input::Rfb) << 24)
        | u32::from(parts.cpld.serial.requested8 & 0xb4)
        | (u32::from(parts.cpld.serial.requested16 & 0xb000) << 8)
}

/// Producer-input width for the generic model, not measured -3dB width or
/// recovered coefficients. The narrow SSB/CW width format is qualified by
/// task 042's producer sweep and the Nios 0100a730 consumer; niosrun-p2's
/// width-only sweep (state +0x28) extends it to processing cases 0..5.
/// Sideband orientation/shift do not change the model here and coefficient
/// response remains unresolved. The width-only builder consumes six
/// selector bits; reject larger producer fields rather than treating their
/// truncated value as Hz.
pub fn if_width(fpga: &Fpga, rx: usize) -> Option<u32> {
    let case = processing(fpga, rx)?;
    #[cfg(feature = "fpga-real")]
    if fpga.real.system.hw.receive[rx].passband_writes == 0 { return None; }
    let word = fpga.parameters.word(0x440 + rx as u32 * 0x100);
    let q = ((word >> 16) & 511) as i32;
    let width = match (word >> 31, case) {
        (0, 0..=5 | 10) => 25 * s13(word) - (25 * q - 8000),
        (1, 0..=5) if q < 64 => 50 * q,
        (1, 11 | 12 | 16) => 500 * (q - 9),
        _ => return None,
    };
    (1..=21_000).contains(&width).then_some(width as u32)
}

/// Resolve each decoded field before consulting the deprecated guest bank.
/// Stock callers retain CI-V observation when this returns no RF tuning.
pub fn tuning(parts: &Parts, rx: usize) -> Option<(u64, u8)> {
    if rx > 1 { return None; }
    // An explicit stop prevents CI-V/guest fallback from resurrecting a
    // known unavailable input. Read the current applied LO, not a stale sync.
    let hz = core::array::from_fn(|r| rf_hz(&parts.sub, r));
    if !crate::adc_routing::available_for(&parts.fpga, hz, rx) {
        return Some((0, 255));
    }
    #[cfg(feature = "guest-ohs")]
    let fallback = parts.fpga.guest_rx.tuning(rx);
    #[cfg(not(feature = "guest-ohs"))]
    let fallback: Option<(u64, u8)> = None;
    let real = rf_hz(&parts.sub, rx);
    let hz = real.or_else(|| fallback.map(|t| t.0))?;
    let decoded_mode = real.and_then(|_| mode(&parts.fpga, rx));
    #[cfg(not(feature = "guest-ohs"))]
    let mode = decoded_mode?; // Leave the stock CI-V source in control.
    #[cfg(feature = "guest-ohs")]
    let mode = decoded_mode.or_else(|| fallback.map(|t| t.1)).unwrap_or(255);
    Some((hz, mode))
}
pub fn resolved_if_width(parts: &Parts, rx: usize) -> u32 {
    if rx > 1 { return 0; }
    if tuning(parts, rx) == Some((0, 255)) { return 0; }
    if rf_hz(&parts.sub, rx).is_some()
        && let Some(width) = if_width(&parts.fpga, rx) { return width; }
    #[cfg(feature = "guest-ohs")]
    { parts.fpga.guest_rx.if_width(rx) }
    #[cfg(not(feature = "guest-ohs"))]
    { 0 }
}

/// Existing RF-feed return protocol, now shared by stock and non-Icom guests.
/// An absent stock decode emits nothing so CI-V remains the fallback.
pub fn tuning_line(parts: &Parts, rx: usize, out: &mut [u8]) -> Option<usize> {
    if rx > 1 { return None; }
    use core::fmt::Write;
    struct Buffer<'a> { out: &'a mut [u8], len: usize }
    impl Write for Buffer<'_> {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let end = self.len + s.len();
            self.out.get_mut(self.len..end).ok_or(core::fmt::Error)?.copy_from_slice(s.as_bytes());
            self.len = end;
            Ok(())
        }
    }
    #[cfg(not(feature = "guest-ohs"))]
    let (hz, mode) = tuning(parts, rx)?;
    #[cfg(feature = "guest-ohs")]
    let (hz, mode) = tuning(parts, rx).unwrap_or((0, 255));
    let unit = parts.fpga.scopes.iter().position(|s| s.receiver() == Some(rx as u8) && s.enabled());
    let scope = unit.map(|u| &parts.fpga.scopes[u]);
    let (centre, span, avg, rows) = scope.map_or((hz as i64, 48_000, 0, 0), |s| (
        // Where the scope's content is (receive.rs, fpga.rs), so the
        // feeder's spectrum covers it.
        unit.and_then(|u| parts.fpga.scope_content_centre(u)).unwrap_or(s.display_centre_hz()), s.span_hz(), (s.regs[0] >> 5) & 3,
        s.rows_per_second(),
    ));
    let mut b = Buffer { out, len: 0 };
    writeln!(b, "tune {rx} {hz} {mode} {centre} {span} {avg} {rows}").ok()?;
    writeln!(b, "if-filter {rx} {}", resolved_if_width(parts, rx)).ok()?;
    Some(b.len)
}
