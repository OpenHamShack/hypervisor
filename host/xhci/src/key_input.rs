//! Input-only key adapters, from USB HID 1.11 boot keyboard and CDC PSTN
//! 1.2 SERIAL_STATE (§6.3.5). No vendor protocol, serial data or modem OUT.
use crate::{
    Bus, Clock,
    tree::Addressed,
    usb,
    xhci::{Dma, EndpointSetup, Error, Xhci, interval_field},
};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    Keyboard = 1,
    Serial = 2,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interface {
    pub kind: Kind,
    pub configuration: u8,
    pub number: u8,
    pub endpoint: u8,
    pub mps: u16,
    pub interval: u8,
}
/// Refuse composite radio/audio/network/storage/vendor functions. Only a
/// dedicated keyboard or CDC serial configuration is eligible. Alternate
/// settings are rejected rather than silently enabling a different function.
pub fn parse(bytes: &[u8]) -> Option<Interface> {
    if bytes.len() < 9 || bytes[0..2] != [9, 2] || bytes[5] == 0 {
        return None;
    }
    let total = u16::from_le_bytes([bytes[2], bytes[3]]) as usize;
    let b = bytes.get(..total)?;
    let mut at = 9;
    let mut interface = None;
    let mut selected = None;
    let mut keyboard = false;
    let mut serial = false;
    while at < b.len() {
        let n = *b.get(at)? as usize;
        if n < 2 {
            return None;
        }
        let d = b.get(at..at + n)?;
        match d[1] {
            4 => {
                if n != 9 || d[3] != 0 {
                    return None;
                }
                interface = match (d[5], d[6], d[7]) {
                    (3, 1, 1) => {
                        keyboard = true;
                        Some((Kind::Keyboard, d[2]))
                    }
                    (2, 2, 0 | 1) => {
                        serial = true;
                        Some((Kind::Serial, d[2]))
                    }
                    (10, 0, 0) => {
                        serial = true;
                        None
                    }
                    _ => return None,
                };
            }
            5 => {
                if n < 7 {
                    return None;
                }
                if let Some((kind, number)) = interface {
                    if kind == Kind::Keyboard && d[2] & 0x80 == 0 {
                        return None;
                    }
                    if d[2] & 0x80 != 0 && d[2] & 15 != 0 && d[3] & 3 == 3 {
                        let mps = u16::from_le_bytes([d[4], d[5]]);
                        if selected.is_some() || !(8..=64).contains(&mps) || d[6] == 0 {
                            return None;
                        }
                        selected = Some(Interface {
                            kind,
                            configuration: b[5],
                            number,
                            endpoint: d[2],
                            mps,
                            interval: d[6],
                        });
                    }
                }
            }
            _ => {}
        }
        at += n;
    }
    if keyboard && serial {
        return None;
    }
    selected
}
/// HID boot keyboard: modifier usages E0..E7 or ordinary usage IDs.
/// Rollover/error reports release both lines, never become held keys.
pub fn keyboard(report: &[u8], tip: u8, ring: u8) -> Option<[bool; 2]> {
    if report.len() != 8 || report[1] != 0 || report[2..].iter().any(|v| (1..=3).contains(v)) {
        return None;
    }
    let down = |key: u8| {
        if (0xe0..=0xe7).contains(&key) {
            report[0] & (1 << (key - 0xe0)) != 0
        } else {
            key >= 4 && report[2..].contains(&key)
        }
    };
    Some([down(tip), down(ring)])
}
/// Standard SERIAL_STATE exposes DCD(0), DSR(1), RI(3). CTS is absent;
/// FTDI/CP210x/CH34x etc. require separate vendor-specific drivers.
pub fn serial(report: &[u8], interface: u8, tip_bit: u8, ring_bit: u8) -> Option<[bool; 2]> {
    if report.len() != 10
        || report[..4] != [0xa1, 0x20, 0, 0]
        || report[4..8] != [interface, 0, 2, 0]
        || ![0, 1, 3].contains(&tip_bit)
        || ![0, 1, 3].contains(&ring_bit)
    {
        return None;
    }
    Some([
        report[8] & (1 << tip_bit) != 0,
        report[8] & (1 << ring_bit) != 0,
    ])
}

pub struct Input {
    pub device: Addressed,
    pub interface: Interface,
    dci: u8,
}
impl Input {
    pub fn inspect<B: Bus, D: Dma, C: Clock>(
        x: &mut Xhci<B, D, C>,
        device: Addressed,
    ) -> Result<Option<Interface>, Error> {
        // A known radio vendor cannot become a key device, even if a
        // descriptor presents a single CDC function.
        if device.descriptor.vendor == 0x0c26 {
            return Ok(None);
        }
        // Inspect every configuration before changing configuration.
        let mut selected = None;
        let mut buf = [0; 2048];
        for index in 0..device.descriptor.configurations {
            let n = x.control(device.slot, usb::get_descriptor(2, index, 9), &mut buf[..9])?;
            if n != 9 {
                return Ok(None);
            }
            let len = u16::from_le_bytes([buf[2], buf[3]]) as usize;
            if !(9..=buf.len()).contains(&len) {
                return Ok(None);
            }
            let n = x.control(
                device.slot,
                usb::get_descriptor(2, index, len as u16),
                &mut buf[..len],
            )?;
            let Some(i) = parse(&buf[..n]) else {
                return Ok(None);
            };
            if selected.is_none() {
                selected = Some(i);
            }
        }
        Ok(selected)
    }
    pub fn attach_interface<B: Bus, D: Dma, C: Clock>(
        x: &mut Xhci<B, D, C>,
        device: Addressed,
        i: Interface,
    ) -> Result<Self, Error> {
        x.control(
            device.slot,
            usb::set_configuration(i.configuration),
            &mut [],
        )?;
        if i.kind == Kind::Keyboard {
            x.control(device.slot, usb::hid_set_protocol_boot(i.number), &mut [])?;
        }
        // Deliberately no SET_REPORT, SET_LINE_CODING, SET_CONTROL_LINE_STATE,
        // bulk OUT endpoint or serial payload. A key is an input source.
        let dci = x.configure(
            device.slot,
            Some(EndpointSetup {
                number: i.endpoint & 15,
                input: true,
                mps: i.mps,
                interval: interval_field(device.speed, i.interval),
            }),
            None,
        )?;
        x.interrupt_start(device.slot, dci, 64)?;
        Ok(Self {
            device,
            interface: i,
            dci,
        })
    }
    pub fn poll<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
        out: &mut [u8],
    ) -> Option<Result<usize, Error>> {
        let result = x.interrupt_poll_on(self.device.slot, self.dci, out);
        if result.is_some()
            && let Err(e) = x.interrupt_start(self.device.slot, self.dci, 64) {
            return Some(Err(e));
        }
        result
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn keyboard_modifiers_brackets_rollover_and_serial_notifications() {
        assert_eq!(
            keyboard(&[0x11, 0, 0, 0, 0, 0, 0, 0], 0xe0, 0xe4),
            Some([true; 2])
        );
        assert_eq!(
            keyboard(&[0, 0, 0x2f, 0, 0, 0, 0, 0], 0x2f, 0x30),
            Some([true, false])
        );
        assert_eq!(keyboard(&[0, 0, 1, 1, 1, 1, 1, 1], 0xe0, 0xe4), None);
        for bits in 0..16 {
            assert_eq!(
                serial(&[0xa1, 0x20, 0, 0, 4, 0, 2, 0, bits, 0], 4, 0, 3),
                Some([bits & 1 != 0, bits & 8 != 0])
            );
        }
        assert!(serial(&[0; 10], 0, 0, 1).is_none());
    }
    #[test]
    fn descriptors_reject_other_functions_bad_lengths_and_output_keyboards() {
        let b = [
            9, 2, 34, 0, 1, 1, 0, 0x80, 50, 9, 4, 0, 0, 1, 3, 1, 1, 0, 9, 0x21, 0x11, 1, 0, 1,
            0x22, 63, 0, 7, 5, 0x81, 3, 8, 0, 1,
        ];
        assert_eq!(parse(&b).unwrap().kind, Kind::Keyboard);
        for n in 0..b.len() {
            assert!(parse(&b[..n]).is_none());
        }
        for class in [1, 8, 0xff] {
            let mut bad = b;
            bad[14] = class;
            assert!(parse(&bad).is_none());
        }
        let mut bad = b;
        bad[29] = 1;
        assert!(parse(&bad).is_none());
        let mut bad = b;
        bad[18] = 0;
        assert!(parse(&bad).is_none());
    }
}
