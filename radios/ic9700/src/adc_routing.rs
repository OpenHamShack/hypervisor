//! RX input allocation, inferred from E1.50's band-pair producer and 3.27's
//! selector consumer. See notes/ic9700-adc-routing.md for C/I/U evidence.
//! RFA/RFB are schematic paths, not a proven LTC2156 AINA/AINB pin binding.
use crate::fpga::Fpga;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input { Rfa, Rfb }

/// The Nios frequency branches (0x0100744c..0x010075d8), not regional
/// receive limits. The transport still retains out-of-band requests.
fn band(hz: u64) -> u8 {
    if hz < 300_000_000 { 0 } else if hz <= 500_000_000 { 1 } else { 2 }
}

/// Model allocation: direct VHF uses RFA, direct UHF uses RFB; 23 cm
/// shares whichever path the other band leaves free (alone: RFA).
/// Stock disallows equal bands (Basic Manual 3-3); a malformed pair keeps
/// MAIN and silences SUB. That priority is a model policy, not measured
/// silicon behavior for a state the stock UI cannot request.
pub fn allocation(hz: [Option<u64>; 2]) -> [Option<Input>; 2] {
    let bands = hz.map(|h| h.map(band));
    let mut result = [None; 2];
    for rx in 0..2 {
        result[rx] = bands[rx].map(|b| match b {
            0 => Input::Rfa,
            1 => Input::Rfb,
            _ if bands[1 - rx] == Some(0) => Input::Rfb,
            _ => Input::Rfa,
        });
    }
    if bands[0].is_some() && bands[0] == bands[1] { result[1] = None; }
    result
}

/// C: the committed +420/+520 bit 15 reaches receiver +0 bit 31 in
/// 0x010073a0..0x010073ec. I: 0 selects schematic RFA, 1 selects RFB.
pub fn selected(fpga: &Fpga, rx: usize) -> Option<Input> {
    if rx >= 2 || fpga.parameters.commits == 0 { return None; }
    Some(if fpga.parameters.word(0x420 + rx as u32 * 0x100) & (1 << 15) == 0 {
        Input::Rfa
    } else { Input::Rfb })
}

/// Enforce complete modeled receive controls. The old injection interface
/// remains usable before mailbox/LO setup; it cannot certify physical routing.
pub fn available(fpga: &Fpga, rx: usize) -> bool {
    available_for(fpga, [fpga.rf_tuned(0), fpga.rf_tuned(1)], rx)
}

/// Tuning returns can precede the next cached-LO sync. Use the same rule
/// there with the current applied frequencies, including an explicit loss.
pub(crate) fn available_for(fpga: &Fpga, hz: [Option<u64>; 2], rx: usize) -> bool {
    if rx >= 2 { return false; }
    // SUB-off leaves its last LO latched. Exclude disabled physical paths
    // before allocating 23 cm; otherwise that stale LO steals MAIN's input.
    let hz = core::array::from_fn(|r| if path_enabled(fpga, r) { hz[r] } else { None });
    if !path_enabled(fpga, rx) { return false; }
    if fpga.parameters.commits == 0 || !fpga.rf_tuning_seen() && hz == [None; 2] { return true; }
    allocation(hz)[rx].is_some_and(|expected| selected(fpga, rx) == Some(expected))
}

fn path_enabled(fpga: &Fpga, rx: usize) -> bool {
    match (fpga.receive_paths, selected(fpga, rx)) {
        (Some(mask), Some(input)) => mask & (1 << usize::from(input == Input::Rfb)) != 0,
        (Some(0), _) => false,
        _ => true,
    }
}
