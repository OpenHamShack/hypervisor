//! Stage-1 USB peripheral control engine, independent of MMIO and DMA.
//!
//! The vendor-interface probe uses the public IC-7610 application pipe
//! addresses, but its descriptors are our own test layout, not FTDI's.
//! No vendor/class command is executed. See notes/ic7610-usb-device-design.md.

pub const EP0_PACKET: usize = 64;
pub const COMMAND_OUT: u8 = 0x02;
pub const REPLY_IN: u8 = 0x82;
pub const IQ_IN: u8 = 0x84;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    Full,
    High,
}

impl Speed {
    fn bulk_packet(self) -> u16 {
        match self {
            Self::Full => 64,
            Self::High => 512,
        }
    }

    fn other(self) -> Self {
        match self {
            Self::Full => Self::High,
            Self::High => Self::Full,
        }
    }
}

/// Supply an authorized identity before any future physical attachment.
/// There is deliberately no default VID/PID or borrowed bridge identity.
#[derive(Clone, Copy)]
pub struct Identity {
    pub vendor: u16,
    pub product: u16,
    pub revision: u16,
}

/// Boundary for a future DWC2 packet engine. Only the fake implements the
/// non-control endpoint lifecycle today. All calls run on one USB owner.
pub trait Controller {
    fn set_address(&mut self, address: u8);
    /// Check that SET_CONFIGURATION can be committed without failure.
    fn configuration_supported(&self, speed: Speed) -> bool;
    /// Quiesce/reset endpoints and toggles, even when reselecting a config.
    /// `false` must always work, including immediately after a bus reset.
    fn set_configured(&mut self, configured: bool, speed: Speed);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Change {
    None,
    Address(u8),
    Configuration(u8),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Idle,
    DataIn,
    StatusOut,
    StatusIn(Change),
    Stalled,
}

/// The packet engine must send/arm exactly this action. IN completion means
/// the host ACKed that packet, not merely that it was queued into a FIFO.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Action {
    In { bytes: [u8; EP0_PACKET], len: usize },
    ReceiveStatus,
    Idle,
    Stall,
}

/// Allocation-free EP0 skeleton. Each new SETUP aborts the previous request;
/// address/configuration changes become visible only after status IN ACK.
pub struct Device<C> {
    controller: C,
    identity: Identity,
    speed: Speed,
    address: u8,
    configuration: u8,
    phase: Phase,
}

impl<C: Controller> Device<C> {
    pub fn new(controller: C, identity: Identity) -> Self {
        let mut this = Self {
            controller,
            identity,
            speed: Speed::High,
            address: 0,
            configuration: 0,
            phase: Phase::Idle,
        };
        this.bus_reset(Speed::High);
        this
    }

    /// Called at USBRST, and again with the negotiated speed at ENUMDONE.
    /// Disconnect also uses this to discard every uncommitted request.
    pub fn bus_reset(&mut self, speed: Speed) {
        self.speed = speed;
        self.address = 0;
        self.configuration = 0;
        self.phase = Phase::Idle;
        self.controller.set_configured(false, speed);
        self.controller.set_address(0);
    }

    pub fn address(&self) -> u8 {
        self.address
    }

    pub fn configuration(&self) -> u8 {
        self.configuration
    }

    pub fn controller(&self) -> &C {
        &self.controller
    }

    /// Consume the eight bytes of a SETUP packet, including wLength. The
    /// caller clears the old EP0 stall/data toggle before executing Action.
    pub fn setup(&mut self, packet: [u8; 8]) -> Action {
        self.phase = Phase::Idle;
        let [kind, request, vl, vh, il, ih, ll, lh] = packet;
        let value = u16::from_le_bytes([vl, vh]);
        let index = u16::from_le_bytes([il, ih]);
        let length = u16::from_le_bytes([ll, lh]) as usize;
        match (kind, request) {
            (0x80, 6) => self.descriptor(value, index, length),
            (0, 5) if value <= 127 && index == 0 && length == 0 && self.configuration == 0 => {
                self.status(Change::Address(value as u8))
            }
            (0, 9)
                if value <= 1
                    && index == 0
                    && length == 0
                    && self.address != 0
                    && (value == 0 || self.controller.configuration_supported(self.speed)) =>
            {
                self.status(Change::Configuration(value as u8))
            }
            (0x80, 8) if value == 0 && index == 0 && length == 1 && self.address != 0 => {
                self.data(&[self.configuration], length)
            }
            // Self-powered, with remote wakeup unsupported.
            (0x80, 0) if value == 0 && index == 0 && length == 2 => self.data(&[1, 0], length),
            (0x81, 0) if value == 0 && index == 0 && length == 2 && self.configuration == 1 => {
                self.data(&[0, 0], length)
            }
            (0x81, 10) if value == 0 && index == 0 && length == 1 && self.configuration == 1 => {
                self.data(&[0], length)
            }
            // Only alternate 0 exists; reset endpoint state on reselect.
            (1, 11) if value == 0 && index == 0 && length == 0 && self.configuration == 1 => {
                self.status(Change::Configuration(1))
            }
            // Endpoint halt, remote wakeup, class/vendor controls and all
            // data-OUT requests are deliberately unsupported in stage 1.
            _ => self.stall(),
        }
    }

    fn descriptor(&mut self, value: u16, index: u16, length: usize) -> Action {
        if index != 0 || value as u8 != 0 {
            return self.stall();
        }
        match value >> 8 {
            1 => {
                let v = self.identity.vendor.to_le_bytes();
                let p = self.identity.product.to_le_bytes();
                let r = self.identity.revision.to_le_bytes();
                self.data(
                    &[
                        18, 1, 0, 2, 0, 0, 0, 64, v[0], v[1], p[0], p[1], r[0], r[1], 0, 0, 0, 1,
                    ],
                    length,
                )
            }
            2 => self.data(&configuration(self.speed, 2), length),
            6 => self.data(&[10, 6, 0, 2, 0, 0, 0, 64, 1, 0], length),
            7 => self.data(&configuration(self.speed.other(), 7), length),
            _ => self.stall(),
        }
    }

    fn data(&mut self, data: &[u8], requested: usize) -> Action {
        // All skeleton descriptors fit in one EP0 packet and end short.
        // A larger descriptor set needs a multi-packet/ZLP sender here.
        assert!(data.len() < EP0_PACKET);
        if requested == 0 {
            return self.status(Change::None);
        }
        let len = data.len().min(requested);
        let mut bytes = [0; EP0_PACKET];
        bytes[..len].copy_from_slice(&data[..len]);
        self.phase = Phase::DataIn;
        Action::In { bytes, len }
    }

    fn status(&mut self, change: Change) -> Action {
        self.phase = Phase::StatusIn(change);
        Action::In {
            bytes: [0; EP0_PACKET],
            len: 0,
        }
    }

    fn stall(&mut self) -> Action {
        self.phase = Phase::Stalled;
        Action::Stall
    }

    pub fn in_complete(&mut self) -> Action {
        match self.phase {
            Phase::DataIn => {
                self.phase = Phase::StatusOut;
                Action::ReceiveStatus
            }
            Phase::StatusIn(change) => {
                match change {
                    Change::None => {}
                    Change::Address(a) => {
                        self.controller.set_address(a);
                        self.address = a;
                    }
                    Change::Configuration(c) => {
                        self.controller.set_configured(c != 0, self.speed);
                        self.configuration = c;
                    }
                }
                self.phase = Phase::Idle;
                Action::Idle
            }
            _ => self.stall(),
        }
    }

    pub fn out_status(&mut self, len: usize) -> Action {
        if self.phase != Phase::StatusOut || len != 0 {
            return self.stall();
        }
        self.phase = Phase::Idle;
        Action::Idle
    }
}

fn configuration(speed: Speed, descriptor_type: u8) -> [u8; 39] {
    let m = speed.bulk_packet().to_le_bytes();
    [
        9,
        descriptor_type,
        39,
        0,
        1,
        1,
        0,
        0xc0,
        1,
        9,
        4,
        0,
        0,
        3,
        0xff,
        0,
        0,
        0,
        7,
        5,
        COMMAND_OUT,
        2,
        m[0],
        m[1],
        0,
        7,
        5,
        REPLY_IN,
        2,
        m[0],
        m[1],
        0,
        7,
        5,
        IQ_IN,
        2,
        m[0],
        m[1],
        0,
    ]
}
