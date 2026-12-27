//! Native receive state locations; defaults belong to the firmware.
//! 1.45 restore 0x20034768 copies the selected 0x3c-byte slot to
//! 0x208693dc. Its two 16-byte VFO records hold flags, binary Hz at +4,
//! and mode/filter nibbles at +8. Native blocks have no checksum trailer.
use hv_core::mmio::GuestMem;
use parts::iq::{Mode, ScopeConfig, Tuning};

pub const SNAPSHOT: usize = 0x1e20;
pub const LIVE_VFO: u32 = 0x2086_93dc;
/// Main 1.45's accepted AF bytes, also returned by CI-V 14 01 at
/// 0x20014ebc. Front ADC -> 0x20098af8 stores them; read these rather than
/// the raw knobs so remote AF changes follow the same firmware state.
pub const LIVE_AF: u32 = 0x2020_14c7;
/// Main 1.45 settings descriptors 91/93/94, accepted by menu and CI-V.
pub const USB_OUTPUT: u32 = 0x2086_8d4a;
pub const USB_LEVEL: u32 = USB_OUTPUT + 1;
pub const USB_SQL: u32 = USB_OUTPUT + 5;
/// Normalized receiver SQL state written by 0x2000a954; bit 1 = open.
pub const LIVE_SQL: u32 = 0x2020_0045;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct UsbAf {
    pub level: u8,
    pub split: bool,
    pub open: [bool; 2],
}

pub fn usb_af(mem: &mut dyn GuestMem, dual: bool) -> UsbAf {
    let mut output = [1; 6];
    let mut sql = [0; 2];
    if mem.read(USB_OUTPUT, &mut output).is_err() { return UsbAf::default(); }
    let _ = mem.read(LIVE_SQL, &mut sql);
    UsbAf {
        // IF output is outside this AF-only adapter; never emit AF as IF.
        level: if output[0] == 0 { output[1] } else { 0 },
        split: dual,
        open: sql.map(|s| output[5] == 0 || s & 2 != 0),
    }
}
/// Read both actual Main contexts, independent of CI-V's selected band.
/// A source may cover either or both; the chain silences an uncovered VFO.
pub fn tuning(mem: &mut dyn GuestMem, rx: usize, span: u32) -> Option<Tuning> {
    let mut r = [0u8; 16];
    mem.read(LIVE_VFO + (rx.min(1) * 16) as u32, &mut r).ok()?;
    let hz = u32::from_le_bytes(r[4..8].try_into().ok()?) as i64;
    if r[0] & 1 != 0 || hz == 0 {
        return None;
    }
    let mode = match r[8] >> 4 {
        0 => Mode::Lsb,
        1 => Mode::Usb,
        2 => Mode::Cw,
        3 => Mode::Cwr,
        8 | 9 => Mode::Am,
        10 => Mode::Fm,
        _ => Mode::Unsupported,
    };
    let mut state = [0u8; 64];
    let _ = mem.read(0x202c_84e8 + rx.min(1) as u32 * 0x40, &mut state);
    let half = u32::from_le_bytes(state[0x1c..0x20].try_into().ok()?);
    let centre = u32::from_le_bytes(state[0x28..0x2c].try_into().ok()?) as i64;
    // This is the RF/DDC centre, not always the dial at the middle of D2's
    // axis. Main 1.45 0x2007d4a8 -> 0x2007cb00 adds +/-1500 Hz for SSB
    // centre mode when the carrier-centre option is zero. Completed scope
    // magnitudes have already had that RF offset corrected by 0x200a95c0.
    // Reapplying it in our FFT moves every displayed signal by 1.5 kHz.
    let mut flags = [0u8; 2];
    let rx = rx.min(1) as u32;
    let _ = mem.read(0x2086_86ee + rx, &mut flags[..1]);
    let _ = mem.read(0x2086_89bc + rx, &mut flags[1..]);
    let mut carrier_centre = [0u8; 1];
    let _ = mem.read(0x2086_8ea0, &mut carrier_centre);
    let bias = if flags == [0, 0] && carrier_centre[0] == 0 {
        match mode { Mode::Usb => 1500, Mode::Lsb => -1500, _ => 0 }
    } else { 0 };
    let span = half
        .checked_mul(2)
        .filter(|n| (5000..=1_000_000).contains(n))
        .unwrap_or(span.max(1));
    Some(Tuning {
        hz,
        mode,
        scope: ScopeConfig::new(if centre > 0 { centre - bias } else { hz }, span),
    })
}

/// Main's CI-V 07 C2 serializer reads dualwatch from the saved live flags.
/// CI-V 14 01 reads the two AF bytes, indexed by its selected receiver.
/// Keep source tuning independent of that selection.
pub fn audio_controls(mem: &mut dyn GuestMem) -> (usize, bool, [u8; 2]) {
    let mut selected = [0];
    let mut flags = [0];
    let mut af = [0; 2];
    let _ = mem.read(0x2020_14b7, &mut selected);
    let _ = mem.read(0x2086_86c4, &mut flags);
    let _ = mem.read(0x2020_14c7, &mut af);
    (((selected[0] >> 6) & 1) as usize, flags[0] & 0x20 != 0, af)
}
