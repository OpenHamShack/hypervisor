//! Receive-only host policy. Keep this outside peripheral/firmware models.
//! Unaudited input is refused, with a bounded atomic log. USB playback has
//! one per-device exception, granted by the Pi's physical touchscreen only.
#![no_std]

use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

#[derive(Clone, Copy, Debug)]
#[repr(usize)]
pub enum Denial {
    Civ,
    Panel,
    Touch,
    GuestNetwork,
    SerialData,
    UsbKeying,
    UsbAudio,
    DebugWrite,
    NetworkTransmit,
    GuestTransmit,
}
const NAMES: [&str; 10] = [
    "civ",
    "panel",
    "touch",
    "guest-network",
    "serial-data",
    "usb-keying",
    "usb-audio",
    "debug-write",
    "network-transmit",
    "guest-transmit",
];
static COUNTS: [AtomicU32; 10] = [const { AtomicU32::new(0) }; 10];

/// Persistent until host reboot, shared by all guests/cores. No payloads or
/// credentials, allocation, UART locks, or user-controlled log strings.
pub fn refuse(why: Denial) -> bool {
    let count = &COUNTS[why as usize];
    let _ = count.fetch_update(Relaxed, Relaxed, |n| Some(n.saturating_add(1)));
    false
}

/// A lossless count per reason (saturating at u32::MAX), readable even if
/// the input stream is flooded. This is the refusal log, not a TX-state bit.
pub fn log(out: &mut (impl core::fmt::Write + ?Sized)) -> core::fmt::Result {
    for (name, count) in NAMES.iter().zip(&COUNTS) {
        write!(out, " {name}={}", count.load(Relaxed))?;
    }
    guest_tx_counters(out)?;
    Ok(())
}

/// Complete CI-V frames only, to one known radio, from a controller address.
/// TX gate removed (21 Dec 2026): every command the frame carries is
/// accepted, as the real transceiver's CI-V parser would - keying and settings
/// writes included. There is no RF output to key.
pub fn civ(frame: &[u8], radio: u8) -> bool {
    civ_addressed(frame, radio, radio)
}

/// Follow a firmware-selected address. Only CI-V framing is enforced: a
/// complete `fe fe <address> <src> .. fd` frame to a known radio id, from a
/// controller source (>=0xe0), with a valid non-broadcast destination and no
/// reserved (>=0xfc) byte in the body. The command itself is not inspected, so
/// CivStream forwards every well-formed frame and drops only malformed or
/// misaddressed ones.
pub fn civ_addressed(frame: &[u8], radio: u8, address: u8) -> bool {
    matches!(radio, 0x94 | 0xa2 | 0xa4 | 0x98)
        && (1..0xe0).contains(&address)
        && frame.len() >= 6
        && frame[..3] == [0xfe, 0xfe, address]
        && frame[3] >= 0xe0
        && frame.last() == Some(&0xfd)
        && !frame[4..frame.len() - 1].iter().any(|b| *b >= 0xfc)
}

/// Policy for resolved fpctl names, before timers or peripheral mutations.
/// Navigation, keys and coordinates belong to the real firmware's input path.
/// Only a structurally invalid control name or out-of-range sensor value is
/// refused; do not try to infer the current menu from a screen coordinate.
pub fn panel(verb: &str, args: &[&str], control: Option<&str>) -> bool {
    let is = |s: &str| verb.eq_ignore_ascii_case(s);
    let name = control.unwrap_or("");
    let safe_name = !name.is_empty() && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_');
    // TX gate removed (21 Dec 2026): TRANSMIT, PTT, MIC_PTT, SEND, TUNER,
    // VOX, CW/KEY/RTTY and the rest are now keyed like any other front-panel
    // control, as the real radio would - the emulator has no RF output to key.
    // Only structural validity survives: a safe (alphanumeric/underscore)
    // control name, and bounded rx-adc host sensor inputs.
    // cw-jack is a typed input to emulated pins only; its radio parser bounds
    // timestamps/levels. The ADC inputs are bounded before the radio sees them.
    let rx_adc = is("rx-adc") && args.len() == 2 && args.iter().all(|v|
        !v.is_empty() && v.bytes().all(|c| c.is_ascii_digit())
            && v.parse::<u16>().is_ok_and(|v| v <= 1023));
    let allowed = if rx_adc || is("cw-jack") || is("get") || is("usb") || is("list") || is("status")
        || is("tx-safety") || is("tx") && args == ["status"] ||
        is("txcap") && (matches!(args, ["start" | "stop" | "status"]) ||
            matches!(args, ["read", offset] if offset.parse::<usize>().is_ok())) || is("release") || is("power") || is("touch") || is("tap") {
        true
    } else if is("key") || is("press") || is("hold") || is("enc") || is("pot") {
        safe_name
    } else if is("ptt") {
        matches!(args, ["0" | "1"])
    } else {
        false
    };
    allowed || refuse(Denial::Panel)
}

/// TX gate removed (21 Dec 2026): the USB CDC modem lines (DTR/RTS, which a
/// radio can map to SEND, CW or RTTY) pass through as the real radio's serial
/// interface presents them. There is no RF output to key.
pub fn cdc_line_state(requested: u16) -> u16 {
    requested
}

/// Opaque auxiliary bytes, microphone PCM and firmware-server payloads.
/// TX gate removed (21 Dec 2026): passed through to the firmware like the
/// real radio, which has no RF output. (Argument kept for call-site parity.)
pub fn opaque(_why: Denial, _bytes: usize) -> bool {
    true
}

/// TX gate removed (21 Dec 2026): USB audio playback (including a radio's
/// microphone DAC) is allowed, as the real radio would accept it. There is no
/// RF output, so a mic DAC drives nothing.
pub fn usb_playback() -> bool {
    true
}

/// TX gate removed (21 Dec 2026): no longer a receive-only exception - all USB
/// audio playback is allowed, matching the real radio. (Arguments kept for
/// call-site parity.)
pub fn confirmed_usb_playback(_vendor: u16, _radio_composite: bool, _confirmed: bool) -> bool {
    true
}

/// TX gate removed (21 Dec 2026): the RS-BA1 stream request's TX-enable flag is
/// honoured like the real radio's LAN server (it granted SDR-Control's 16 kHz
/// TX codec cleanly). There is no RF output behind the grant.
pub fn rsba1_receive_only(_tx_enable: u8) -> bool {
    true
}

/// Fragments never reach a radio. No timeout flush; an overlong or aborted
/// frame is dropped as a whole. Backpressure retains the final byte until
/// the complete frame fits in the destination queue.
pub struct CivStream {
    bytes: [u8; 64],
    len: usize,
    overflow: bool,
}
impl Default for CivStream {
    fn default() -> Self {
        Self::new()
    }
}
impl CivStream {
    pub const fn new() -> Self {
        Self {
            bytes: [0; 64],
            len: 0,
            overflow: false,
        }
    }
    pub fn feed(
        &mut self,
        data: &[u8],
        radio: u8,
        room: usize,
        mut send: impl FnMut(&[u8]),
    ) -> usize {
        self.feed_addressed(data, radio, radio, room, &mut send)
    }

    pub fn feed_addressed(
        &mut self,
        data: &[u8],
        radio: u8,
        address: u8,
        room: usize,
        send: impl FnMut(&[u8]),
    ) -> usize {
        self.feed_with(data, room, send, |frame| civ_addressed(frame, radio, address))
    }

    /// Every well-formed frame to any valid destination, for a radio whose
    /// own firmware filters by its CI-V address. The IC-7610 model used to
    /// read that address out of Main's RAM, from where 1.45 keeps it; in
    /// other releases the same location holds something else, so 1.30
    /// answered nothing at all. The firmware ignores a frame for another
    /// address exactly as the radio does, so nothing is lost by not
    /// knowing it here.
    pub fn feed_any_address(
        &mut self,
        data: &[u8],
        radio: u8,
        room: usize,
        send: impl FnMut(&[u8]),
    ) -> usize {
        self.feed_with(data, room, send, |frame| {
            frame.len() > 2 && civ_addressed(frame, radio, frame[2])
        })
    }

    fn feed_with(
        &mut self,
        data: &[u8],
        mut room: usize,
        mut send: impl FnMut(&[u8]),
        accept: impl Fn(&[u8]) -> bool,
    ) -> usize {
        for (i, &b) in data.iter().enumerate() {
            if b == 0xfd && !self.overflow && room < self.len + 1 {
                return i;
            }
            if b == 0xfc {
                if self.len > 0 || self.overflow {
                    refuse(Denial::Civ);
                }
                self.len = 0;
                self.overflow = false;
                continue;
            }
            if self.len == self.bytes.len() {
                self.overflow = true;
            }
            if !self.overflow {
                self.bytes[self.len] = b;
                self.len += 1;
            }
            if b == 0xfd {
                if self.overflow {
                    refuse(Denial::Civ);
                } else if accept(&self.bytes[..self.len]) {
                    send(&self.bytes[..self.len]);
                    room -= self.len;
                }
                self.len = 0;
                self.overflow = false;
            }
        }
        data.len()
    }
}

mod guest;
pub use guest::*;

#[cfg(test)]
mod rx_sensor_tests {
    use super::*;
    #[test]
    fn structural_validation_survives_the_removed_tx_gate() {
        // Bounded ADC host-sensor inputs are still validated - not a TX gate,
        // a malformed value must not reach the radio.
        for pair in [["743", "0"], ["0", "1023"], ["1023", "1023"]] {
            assert!(panel("rx-adc", &pair, None));
        }
        for args in [&["1024", "0"][..], &["-1", "0"], &["+1", "0"], &["743"],
                     &["743", "0", "1"], &["743", "1c0001"]] {
            assert!(!panel("rx-adc", args, None));
        }
        // TX keys now reach the firmware like any control (no RF output).
        assert!(panel("press", &["TRANSMIT", "300"], Some("TRANSMIT")));
        assert!(panel("key", &["TRANSMIT", "1"], Some("TRANSMIT")));
        assert!(panel("key", &["MIC_PTT", "1"], Some("MIC_PTT")));
        assert!(panel("press", &["MIC_PTT", "300"], Some("MIC_PTT")));
        assert!(panel("key", &["MIC_PTT", "0"], Some("MIC_PTT")));
        assert!(panel("ptt", &["1"], None));
        assert!(panel("ptt", &["0"], None));
        // A structurally invalid control name is still refused.
        assert!(!panel("key", &["bad name", "1"], Some("bad name")));
        // Well-formed CI-V addressed to the radio passes, including a PTT set,
        // but malformed framing is still dropped.
        assert!(civ(&[0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1, 0xfd], 0xa2));
        assert!(civ(&[0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 1, 1, 0xfd], 0xa2));
        assert!(!civ(&[0xfe, 0xfe, 0xa2, 0xe0, 0x1c, 0, 1], 0xa2));
        // The modem-line and USB-audio/LAN paths now pass through.
        assert_eq!(cdc_line_state(0x3), 0x3);
        assert!(usb_playback());
        assert!(confirmed_usb_playback(0x0c26, true, false));
        assert!(rsba1_receive_only(1));
        assert!(opaque(Denial::SerialData, 64));
    }
}
