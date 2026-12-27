//! The USB facts the enumeration needs, controller-independent: the
//! standard requests, the descriptors that come back and what to read from
//! them, the hub class's requests and port status, and the HID class's
//! boot protocol. From the USB 2.0 specification (chapter 9 for the
//! requests and descriptors, chapter 11 for hubs) and the HID 1.11
//! specification (7.2: Set_Protocol, Set_Idle; appendix B: the boot
//! keyboard report). Plain functions over byte slices, so the host tests
//! run them on descriptors written out in the tests.
//!
//! The kernel's class drivers (`kernel/src/usb/hid.rs` and the rest) speak
//! their host-controller contract, `kernel/src/usb/hcd.rs`; this is the
//! smaller set the bring-up program needs, written to the same facts, and
//! the xHCI driver here is shaped so an adapter to that contract is the
//! next step (tasks/pi400-d.REPORT.md).

/// The eight-byte setup packet of a control transfer (USB 2.0, 9.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setup {
    pub request_type: u8,
    pub request: u8,
    pub value: u16,
    pub index: u16,
    pub length: u16,
}

impl Setup {
    pub const fn new(request_type: u8, request: u8, value: u16, index: u16, length: u16) -> Self {
        Self { request_type, request, value, index, length }
    }

    pub const fn bytes(self) -> [u8; 8] {
        let v = self.value.to_le_bytes();
        let i = self.index.to_le_bytes();
        let l = self.length.to_le_bytes();
        [self.request_type, self.request, v[0], v[1], i[0], i[1], l[0], l[1]]
    }

    /// Device to host (bit 7 of bmRequestType).
    pub const fn device_to_host(self) -> bool {
        self.request_type & 0x80 != 0
    }
}

/// Standard request codes (USB 2.0, table 9-4) and descriptor types
/// (table 9-5).
pub mod req {
    pub const GET_STATUS: u8 = 0;
    pub const CLEAR_FEATURE: u8 = 1;
    pub const SET_FEATURE: u8 = 3;
    pub const SET_ADDRESS: u8 = 5;
    pub const GET_DESCRIPTOR: u8 = 6;
    pub const SET_CONFIGURATION: u8 = 9;
    pub const DEVICE: u8 = 1;
    pub const CONFIGURATION: u8 = 2;
    pub const STRING: u8 = 3;
    pub const INTERFACE: u8 = 4;
    pub const ENDPOINT: u8 = 5;
    pub const SS_ENDPOINT_COMPANION: u8 = 0x30;
    pub const HUB: u8 = 0x29;
    /// HID 1.11, 7.1: the class descriptor and the report descriptor.
    pub const HID: u8 = 0x21;
    pub const HID_REPORT: u8 = 0x22;
    /// HID 1.11, 7.2.
    pub const HID_SET_IDLE: u8 = 0x0A;
    pub const HID_SET_PROTOCOL: u8 = 0x0B;
    pub const HID_PROTOCOL_BOOT: u16 = 0;
}

/// GET_DESCRIPTOR for a standard descriptor of `ty`, `length` bytes.
pub const fn get_descriptor(ty: u8, index: u8, length: u16) -> Setup {
    Setup::new(0x80, req::GET_DESCRIPTOR, (ty as u16) << 8 | index as u16, 0, length)
}

pub const fn set_configuration(value: u8) -> Setup {
    Setup::new(0x00, req::SET_CONFIGURATION, value as u16, 0, 0)
}

/// HID: boot protocol on `interface`, and no idle reports (report only on
/// change), as the kernel's hid.rs asks.
/// The HID report descriptor of `interface` (HID 1.11 7.1.1: a standard
/// GET_DESCRIPTOR addressed to the interface).
pub const fn hid_report_descriptor(interface: u8, length: u16) -> Setup {
    Setup::new(0x81, req::GET_DESCRIPTOR, (req::HID_REPORT as u16) << 8, interface as u16, length)
}

/// SET_REPORT (HID 1.11 7.2.2), an output report with no id: the
/// stream controller's pictures when it has no interrupt OUT endpoint.
pub const fn hid_set_output_report(interface: u8, length: u16) -> Setup {
    Setup::new(0x21, 0x09, 0x0200, interface as u16, length)
}

pub const fn hid_set_protocol_boot(interface: u8) -> Setup {
    Setup::new(0x21, req::HID_SET_PROTOCOL, req::HID_PROTOCOL_BOOT, interface as u16, 0)
}

/// HID Set_Idle (7.2.4): `rate_4ms` of 0 reports only on change, as the
/// kernel's hid.rs asks; a rate makes the keyboard report every
/// rate x 4 ms even with nothing pressed, which is how an unattended
/// board proves the interrupt pipe without a hand on the keys.
pub const fn hid_set_idle(interface: u8, rate_4ms: u8) -> Setup {
    Setup::new(0x21, req::HID_SET_IDLE, (rate_4ms as u16) << 8, interface as u16, 0)
}

/// Hub class requests (USB 2.0, 11.24.2) and port features (table 11-17).
pub mod hub {
    use super::{Setup, req};
    pub const PORT_CONNECTION: u16 = 0;
    pub const PORT_ENABLE: u16 = 1;
    pub const PORT_SUSPEND: u16 = 2;
    pub const PORT_RESET: u16 = 4;
    pub const PORT_POWER: u16 = 8;
    pub const C_PORT_CONNECTION: u16 = 16;
    pub const C_PORT_ENABLE: u16 = 17;
    pub const C_PORT_SUSPEND: u16 = 18;
    pub const C_PORT_OVER_CURRENT: u16 = 19;
    pub const C_PORT_RESET: u16 = 20;

    /// wPortStatus bits (table 11-21).
    pub const STATUS_CONNECTION: u16 = 1 << 0;
    pub const STATUS_ENABLE: u16 = 1 << 1;
    pub const STATUS_SUSPEND: u16 = 1 << 2;
    pub const STATUS_OVER_CURRENT: u16 = 1 << 3;
    pub const STATUS_RESET: u16 = 1 << 4;
    pub const STATUS_POWER: u16 = 1 << 8;
    pub const STATUS_LOW_SPEED: u16 = 1 << 9;
    pub const STATUS_HIGH_SPEED: u16 = 1 << 10;
    /// wPortChange bits (table 11-22).
    pub const CHANGE_CONNECTION: u16 = 1 << 0;
    pub const CHANGE_ENABLE: u16 = 1 << 1;
    pub const CHANGE_SUSPEND: u16 = 1 << 2;
    pub const CHANGE_OVER_CURRENT: u16 = 1 << 3;
    pub const CHANGE_RESET: u16 = 1 << 4;

    pub const fn get_descriptor(length: u16) -> Setup {
        Setup::new(0xA0, req::GET_DESCRIPTOR, (req::HUB as u16) << 8, 0, length)
    }
    pub const fn get_port_status(port: u8) -> Setup {
        Setup::new(0xA3, req::GET_STATUS, 0, port as u16, 4)
    }
    pub const fn set_port_feature(port: u8, feature: u16) -> Setup {
        Setup::new(0x23, req::SET_FEATURE, feature, port as u16, 0)
    }
    pub const fn clear_port_feature(port: u8, feature: u16) -> Setup {
        Setup::new(0x23, req::CLEAR_FEATURE, feature, port as u16, 0)
    }

    /// The hub descriptor's first bytes (11.23.2.1).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Descriptor {
        pub ports: u8,
        /// wHubCharacteristics.
        pub characteristics: u16,
        /// bPwrOn2PwrGood, in 2 ms units.
        pub power_on_2ms: u8,
    }

    impl Descriptor {
        pub fn parse(d: &[u8]) -> Option<Self> {
            if d.len() < 7 || (d[1] != req::HUB && !(cfg!(feature = "usb-eth") && d[1] == 0x2a)) || d[2] == 0 {
                return None;
            }
            Some(Self { ports: d[2], characteristics: u16::from_le_bytes([d[3], d[4]]), power_on_2ms: d[5] })
        }

        /// TT think time code (bits 6:5 of wHubCharacteristics): 0 is 8
        /// FS bit times, 3 is 32 - what the xHCI slot context's TTT field
        /// takes as it is (xHCI 6.2.2).
        pub const fn tt_think_time(&self) -> u8 {
            ((self.characteristics >> 5) & 3) as u8
        }

        pub const fn power_on_us(&self) -> u64 {
            self.power_on_2ms as u64 * 2000
        }
    }

    /// A port's four status bytes.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct PortStatus {
        pub status: u16,
        pub change: u16,
    }

    impl PortStatus {
        pub fn parse(d: &[u8]) -> Option<Self> {
            if d.len() < 4 {
                return None;
            }
            Some(Self { status: u16::from_le_bytes([d[0], d[1]]), change: u16::from_le_bytes([d[2], d[3]]) })
        }
        pub const fn connected(&self) -> bool {
            self.status & STATUS_CONNECTION != 0
        }
        pub const fn enabled(&self) -> bool {
            self.status & STATUS_ENABLE != 0
        }
        pub const fn in_reset(&self) -> bool {
            self.status & STATUS_RESET != 0
        }
        pub const fn speed(&self) -> super::Speed {
            if self.status & STATUS_LOW_SPEED != 0 {
                super::Speed::Low
            } else if self.status & STATUS_HIGH_SPEED != 0 {
                super::Speed::High
            } else {
                super::Speed::Full
            }
        }
    }
}

/// A device's speed, numbered as the xHCI's port and slot contexts
/// number it (xHCI 7.2.2.1.1, the default speed IDs). SuperSpeed is hv's
/// addition, for a USB 3 stick in one of the Pi 4's blue sockets: those
/// connect on the VL805's USB 3 root ports, not behind its USB 2 hub.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    Full = 1,
    Low = 2,
    High = 3,
    Super = 4,
}

impl Speed {
    pub const fn from_id(id: u32) -> Option<Speed> {
        match id {
            1 => Some(Speed::Full),
            2 => Some(Speed::Low),
            3 => Some(Speed::High),
            4 => Some(Speed::Super),
            _ => None,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Speed::Full => "full",
            Speed::Low => "low",
            Speed::High => "high",
            Speed::Super => "super",
        }
    }

    /// Endpoint zero's packet size before the device descriptor says
    /// (USB 2.0, 5.5.3): 8 for low and full speed, 64 for high; 512 for
    /// SuperSpeed, which has only that (USB 3.2, 9.6.1).
    pub const fn default_mps0(self) -> u16 {
        match self {
            Speed::High => 64,
            Speed::Super => 512,
            _ => 8,
        }
    }

    /// Endpoint zero's packet size from the device descriptor's
    /// bMaxPacketSize0, which at SuperSpeed is an exponent (9: 512 bytes).
    pub const fn mps0_from_descriptor(self, b: u8) -> u16 {
        match self {
            Speed::Super if b < 16 => 1 << b,
            _ => b as u16,
        }
    }
}

/// The device descriptor (USB 2.0, 9.6.1): the fields enumeration acts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceDescriptor {
    pub usb: u16,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    pub mps0: u8,
    pub vendor: u16,
    pub product: u16,
    pub configurations: u8,
    pub product_string: u8,
    pub serial_string: u8,
}

impl DeviceDescriptor {
    /// From the first eight bytes (enough for bMaxPacketSize0) or all 18.
    pub fn parse(d: &[u8]) -> Option<Self> {
        if d.len() < 8 || d[1] != req::DEVICE || d[0] < 18 {
            return None;
        }
        let full = d.len() >= 18;
        Some(Self {
            usb: u16::from_le_bytes([d[2], d[3]]),
            class: d[4],
            subclass: d[5],
            protocol: d[6],
            mps0: d[7],
            vendor: if full { u16::from_le_bytes([d[8], d[9]]) } else { 0 },
            product: if full { u16::from_le_bytes([d[10], d[11]]) } else { 0 },
            configurations: if full { d[17] } else { 0 },
            product_string: if full { d[15] } else { 0 },
            serial_string: if full { d[16] } else { 0 },
        })
    }

    pub const fn is_hub(&self) -> bool {
        self.class == 9
    }
}

/// An interface and its first interrupt IN endpoint, from a configuration
/// descriptor (9.6.3 to 9.6.6).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interface {
    pub number: u8,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    pub interrupt_in: Option<Endpoint>,
    /// hv's additions, for the stream controller: its first interrupt OUT
    /// endpoint, and the length of its HID report descriptor (from the
    /// HID descriptor, HID 1.11 6.2.1; 0 if it has none).
    pub interrupt_out: Option<Endpoint>,
    pub hid_report_length: u16,
    /// And for a USB stick: its first bulk IN and bulk OUT endpoints,
    /// each with the SuperSpeed companion's burst (0 below SuperSpeed).
    pub bulk_in: Option<Endpoint>,
    pub bulk_out: Option<Endpoint>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Endpoint number, 1-15.
    pub number: u8,
    pub mps: u16,
    /// bInterval as the device gave it: frames for full/low speed,
    /// 2^(n-1) microframes for high.
    pub interval: u8,
    /// bMaxBurst from the SuperSpeed endpoint companion (USB 3.2,
    /// 9.6.7): packets the endpoint takes in a burst, less one.
    pub burst: u8,
}

impl Interface {
    /// A HID boot-protocol keyboard (HID 1.11, 4.2 and 4.3): class 3,
    /// subclass 1 (boot), protocol 1 (keyboard).
    pub const fn is_boot_keyboard(&self) -> bool {
        self.class == 3 && self.subclass == 1 && self.protocol == 1
    }

    /// USB mass storage speaking SCSI over Bulk-Only Transport (class 8,
    /// subclass 6, protocol 0x50): every stick and card reader, with both
    /// its bulk endpoints.
    pub const fn is_bulk_only_storage(&self) -> bool {
        self.class == 8 && self.subclass == 6 && self.protocol == 0x50 && self.bulk_in.is_some() && self.bulk_out.is_some()
    }
}

/// The configuration descriptor's header: its total length (to ask for
/// the whole thing) and configuration value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Configuration {
    pub total_length: u16,
    pub value: u8,
    pub interfaces: u8,
}

impl Configuration {
    pub fn parse(d: &[u8]) -> Option<Self> {
        if d.len() < 9 || d[1] != req::CONFIGURATION || d[0] < 9 {
            return None;
        }
        Some(Self { total_length: u16::from_le_bytes([d[2], d[3]]), value: d[5], interfaces: d[4] })
    }

    /// Walk the whole configuration descriptor's interfaces, each with
    /// its first interrupt IN endpoint; a damaged descriptor ends the walk
    /// rather than reading past it.
    pub fn interfaces(d: &[u8]) -> InterfaceIter<'_> {
        InterfaceIter { d, at: 0, pending: None, skipping: false, last_bulk: None }
    }
}

pub struct InterfaceIter<'a> {
    d: &'a [u8],
    at: usize,
    pending: Option<Interface>,
    /// Inside an alternate setting other than 0.
    skipping: bool,
    /// The bulk endpoint just read (IN: true), for its companion.
    last_bulk: Option<bool>,
}

impl Iterator for InterfaceIter<'_> {
    type Item = Interface;
    fn next(&mut self) -> Option<Interface> {
        loop {
            let d = &self.d[self.at.min(self.d.len())..];
            if d.len() < 2 || d[0] < 2 {
                return self.pending.take();
            }
            let len = d[0] as usize;
            if len > d.len() {
                return self.pending.take();
            }
            let desc = &d[..len];
            self.at += len;
            match desc[1] {
                req::INTERFACE if len >= 9 => {
                    let next = Interface {
                        number: desc[2],
                        class: desc[5],
                        subclass: desc[6],
                        protocol: desc[7],
                        interrupt_in: None,
                        interrupt_out: None,
                        hid_report_length: 0,
                        bulk_in: None,
                        bulk_out: None,
                    };
                    // Alternate settings other than 0 are not the ones a
                    // SET_CONFIGURATION selects: skipped.
                    if desc[3] != 0 {
                        self.skipping = true;
                        continue;
                    }
                    self.skipping = false;
                    self.last_bulk = None;
                    if let Some(done) = self.pending.replace(next) {
                        return Some(done);
                    }
                }
                // HID 1.11 6.2.1: bNumDescriptors at 5, then type and
                // length pairs; the report descriptor is type 0x22.
                req::HID if len >= 9 => {
                    if let Some(i) = self.pending.as_mut()
                        && desc[6] == req::HID_REPORT {
                        i.hid_report_length = u16::from_le_bytes([desc[7], desc[8]]);
                    }
                }
                req::ENDPOINT if len >= 7 && !self.skipping => {
                    if let Some(i) = self.pending.as_mut() {
                        let addr = desc[2];
                        let interrupt = desc[3] & 3 == 3;
                        let bulk = desc[3] & 3 == 2;
                        let e = Endpoint { number: addr & 0xf, mps: u16::from_le_bytes([desc[4], desc[5]]) & 0x7ff, interval: desc[6], burst: 0 };
                        self.last_bulk = None;
                        if addr & 0x80 != 0 && interrupt && i.interrupt_in.is_none() {
                            i.interrupt_in = Some(e);
                        } else if addr & 0x80 == 0 && interrupt && i.interrupt_out.is_none() {
                            i.interrupt_out = Some(e);
                        } else if addr & 0x80 != 0 && bulk && i.bulk_in.is_none() {
                            i.bulk_in = Some(e);
                            self.last_bulk = Some(true);
                        } else if addr & 0x80 == 0 && bulk && i.bulk_out.is_none() {
                            i.bulk_out = Some(e);
                            self.last_bulk = Some(false);
                        }
                    }
                }
                // The SuperSpeed companion follows its endpoint (USB 3.2,
                // 9.6.7): bMaxBurst at 2.
                req::SS_ENDPOINT_COMPANION if len >= 6 && !self.skipping => {
                    if let Some(i) = self.pending.as_mut() {
                        match self.last_bulk {
                            Some(true) => i.bulk_in.as_mut().map(|e| e.burst = desc[2].min(15)),
                            Some(false) => i.bulk_out.as_mut().map(|e| e.burst = desc[2].min(15)),
                            None => None,
                        };
                    }
                }
                _ => {}
            }
        }
    }
}

/// The boot keyboard report (HID 1.11, appendix B.1): modifiers, reserved,
/// six key usages. What changed between two reports, as the kernel's
/// `hid.rs` works it out: usages newly down, usages released, and the
/// modifier byte.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BootKeyboard {
    pub last: [u8; 8],
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct KeyChanges {
    pub modifiers: u8,
    pub pressed: [u8; 6],
    pub released: [u8; 6],
}

impl BootKeyboard {
    /// Usages 1-3 are the error states (roll-over, POST fail, undefined)
    /// a keyboard reports in every slot at once; ignored as hid.rs does.
    pub fn update(&mut self, report: &[u8; 8]) -> KeyChanges {
        let mut c = KeyChanges { modifiers: report[0], ..Default::default() };
        let (mut p, mut r) = (0, 0);
        for &code in &report[2..8] {
            if code > 3 && !self.last[2..8].contains(&code) {
                c.pressed[p] = code;
                p += 1;
            }
        }
        for &code in &self.last[2..8] {
            if code > 3 && !report[2..8].contains(&code) {
                c.released[r] = code;
                r += 1;
            }
        }
        self.last = *report;
        c
    }
}
