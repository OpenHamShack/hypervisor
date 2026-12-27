//! CDC ACM, USB CDC PSTN 1.2 §§5.2.3, 6.3.10/12; CDC 1.2 §5.2.3.8.
//! Own descriptor walker and requests; no Linux or gpsd source consulted.
use crate::{
    Bus, Clock,
    tree::Addressed,
    usb::{self, Setup},
    xhci::{self, Dma, Error, Xhci},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Acm {
    pub configuration: u8,
    pub control: u8,
    pub data: u8,
    pub alternate: u8,
    pub input: u8,
    pub output: u8,
    pub mps: u16,
}
pub fn candidate(d: &usb::DeviceDescriptor) -> bool {
    d.vendor == 0x1546 || matches!(d.class, 0 | 2 | 0x0a | 0xef)
}
/// Link control and data interfaces by their CDC Union descriptor (or
/// Call Management descriptor on simple ACM devices). Unrelated bulk
/// endpoints on composite devices must never be claimed as serial.
pub fn parse(bytes: &[u8]) -> Option<Acm> {
    if bytes.len() < 9 || bytes[0] != 9 || bytes[1] != 2 || bytes[5] == 0 {
        return None;
    }
    let total = u16::from_le_bytes([bytes[2], bytes[3]]) as usize;
    let bytes = bytes.get(..total)?;
    let mut at = 0;
    while at < total {
        let n = *bytes.get(at)? as usize;
        if n < 2 || at + n > total {
            return None;
        }
        if (bytes[at + 1] == 4 && n < 9) || (bytes[at + 1] == 5 && n < 7) {
            return None;
        }
        at += n;
    }
    let descriptors = || {
        let mut at = 0;
        core::iter::from_fn(move || {
            if at == total {
                return None;
            }
            let n = bytes[at] as usize;
            let d = &bytes[at..at + n];
            at += n;
            Some(d)
        })
    };
    for control in descriptors().filter(|d| d[1] == 4 && d[3] == 0 && d[5..7] == [2, 2]) {
        let mut inside = false;
        let mut union = None;
        let mut call = None;
        for d in descriptors() {
            if d[1] == 4 {
                inside = d[2] == control[2] && d[3] == 0;
            }
            if inside && d[1] == 0x24 && d.len() >= 5 {
                if d[2] == 6 && d[3] == control[2] {
                    union = Some(d[4]);
                }
                if d[2] == 1 {
                    call = Some(d[4]);
                }
            }
        }
        let Some(data) = union.or(call) else {
            continue;
        };
        for iface in descriptors().filter(|d| d[1] == 4 && d[2] == data && d[5] == 0x0a) {
            let mut inside = false;
            let (mut input, mut output) = (None, None);
            for d in descriptors() {
                if d[1] == 4 {
                    inside = d[2] == data && d[3] == iface[3];
                }
                if inside && d[1] == 5 && d[3] & 3 == 2 && d[2] & 15 != 0 {
                    let mps = u16::from_le_bytes([d[4], d[5]]);
                    if mps == 0 || mps > 1024 {
                        return None;
                    }
                    if d[2] & 0x80 != 0 {
                        input = Some((d[2], mps));
                    } else {
                        output = Some(d[2]);
                    }
                }
            }
            if let (Some((input, mps)), Some(output)) = (input, output) {
                return Some(Acm {
                    configuration: bytes[5],
                    control: control[2],
                    data,
                    alternate: iface[3],
                    input,
                    output,
                    mps,
                });
            }
        }
    }
    None
}

pub fn line_coding(baud: u32) -> Option<[u8; 7]> {
    if baud == 0 {
        return None;
    }
    let r = baud.to_le_bytes();
    Some([r[0], r[1], r[2], r[3], 0, 0, 8])
}
pub struct Serial {
    pub device: Addressed,
    pub interface: Acm,
    dci: u8,
}
impl Serial {
    /// Enumeration uses the existing bounded control/command path. Only
    /// bulk IN remains queued while idle; it owns a per-slot report buffer
    /// so it cannot occupy the Ethernet adapter's bulk DMA buffers.
    pub fn attach<B: Bus, D: Dma, C: Clock>(
        x: &mut Xhci<B, D, C>,
        device: Addressed,
        baud: u32,
    ) -> Result<Option<Self>, Error> {
        if !candidate(&device.descriptor) {
            return Ok(None);
        }
        let mut coding = line_coding(baud).ok_or(Error::Unsupported("zero serial baud"))?;
        let mut buf = [0; xhci::DATA_BYTES];
        for index in 0..device.descriptor.configurations {
            let n = x.control(device.slot, usb::get_descriptor(2, index, 9), &mut buf)?;
            if n < 9 {
                return Err(Error::Unsupported("short CDC configuration"));
            }
            let total = u16::from_le_bytes([buf[2], buf[3]]) as usize;
            if total > buf.len() {
                continue;
            }
            let n = x.control(
                device.slot,
                usb::get_descriptor(2, index, total as u16),
                &mut buf,
            )?;
            let Some(interface) = parse(&buf[..n]) else {
                continue;
            };
            x.control(
                device.slot,
                usb::set_configuration(interface.configuration),
                &mut [],
            )?;
            if interface.alternate != 0 {
                x.control(
                    device.slot,
                    Setup::new(1, 11, interface.alternate as u16, interface.data as u16, 0),
                    &mut [],
                )?;
            }
            x.control(
                device.slot,
                Setup::new(0x21, 0x20, 0, interface.control as u16, 7),
                &mut coding,
            )?;
            x.control(
                device.slot,
                control_line_state(interface.control),
                &mut [],
            )?;
            let dci =
                x.configure_bulk(device.slot, interface.input & 15, true, interface.mps, 0)?;
            return Ok(Some(Self {
                device,
                interface,
                dci,
            }));
        }
        Ok(None)
    }
    pub fn set_rate<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
        baud: u32,
    ) -> Result<(), Error> {
        let mut coding = line_coding(baud).ok_or(Error::Unsupported("zero serial baud"))?;
        x.control(
            self.device.slot,
            Setup::new(0x21, 0x20, 0, self.interface.control as u16, 7),
            &mut coding,
        )?;
        Ok(())
    }
    pub fn poll<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
        out: &mut [u8],
    ) -> Option<Result<usize, Error>> {
        if x.interrupt_pending_on(self.device.slot, self.dci) {
            x.interrupt_poll_on(self.device.slot, self.dci, out)
        } else {
            x.interrupt_start(self.device.slot, self.dci, self.interface.mps as usize)
                .err()
                .map(Err)
        }
    }
}

/// A generic CDC function can be a radio's SEND/CW port. Opening a GPS
/// stream must leave both modem lines inactive, on attach and reattach.
pub fn control_line_state(interface: u8) -> Setup {
    Setup::new(0x21, 0x22, tx_guard::cdc_line_state(3), interface as u16, 0)
}
