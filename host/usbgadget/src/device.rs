use crate::descriptors::*;
use crate::{Bridge, RxCiv};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setup {
    pub kind: u8,
    pub request: u8,
    pub value: u16,
    pub index: u16,
    pub length: u16,
}
impl Setup {
    pub fn decode(b: [u8; 8]) -> Self {
        Self {
            kind: b[0],
            request: b[1],
            value: u16::from_le_bytes([b[2], b[3]]),
            index: u16::from_le_bytes([b[4], b[5]]),
            length: u16::from_le_bytes([b[6], b[7]]),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Idle,
    Progress,
    Reset,
    Disconnect,
    Suspend,
    Resume,
    Sof(u16),
    Setup(Setup),
    Out { ep: u8, len: usize },
    InComplete(u8),
}
/// Packet-level device controller boundary. The fake host uses the same
/// events as DWC2, including EP0 status completion and busy IN FIFOs.
pub trait Controller {
    fn profile(&self) -> Profile {
        Profile::Ic7610
    }
    fn event(&mut self, packet: &mut [u8; 128]) -> Event;
    fn reset(&mut self);
    fn address(&mut self, address: u8);
    fn configure(&mut self, configured: bool);
    fn audio_alt(&mut self, input: bool, enabled: bool);
    fn ready(&self, ep: u8) -> bool;
    fn write_in(&mut self, ep: u8, bytes: &[u8]) -> bool;
    fn arm_out(&mut self, ep: u8);
    fn halt(&mut self, ep: u8, halt: bool);
    /// Abort the previous transfer on SETUP, clear EP0 stalls/toggles.
    fn setup(&mut self);
}
#[derive(Clone, Copy)]
enum Pending {
    None,
    Address(u8),
    Config(u8),
    Alt(u8, u8),
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Control {
    Idle,
    DataIn,
    StatusOut,
    StatusIn,
    LineCoding,
}

pub struct Device<'a, C> {
    pub controller: C,
    bridge: &'a Bridge,
    identity: Identity,
    civ_address: u8,
    config: u8,
    profile: Profile,
    alt: [u8; 6],
    suspended: bool,
    control: Control,
    pending: Pending,
    data: [u8; 512],
    len: usize,
    pos: usize,
    zlp: bool,
    line: [[u8; 7]; 2],
    line_port: usize,
    halted: [bool; 32],
    civ: RxCiv,
    civ_zlp: bool,
    serial: [u8; 64],
    serial_len: usize,
    notify: u8,
    pub discarded_data_bytes: u64,
    pub discarded_audio_bytes: u64,
    pub missed_audio_frames: u64,
}
impl<'a, C: Controller> Device<'a, C> {
    pub fn new(
        controller: C,
        bridge: &'a Bridge,
        identity: Identity,
        civ_address: u8,
    ) -> Result<Self, &'static str> {
        if !identity.valid() {
            return Err("USB identity must be supplied and verified");
        }
        let profile = controller.profile();
        Ok(Self {
            controller,
            bridge,
            identity,
            civ_address,
            config: 0,
            profile,
            alt: [0; 6],
            suspended: false,
            control: Control::Idle,
            pending: Pending::None,
            data: [0; 512],
            len: 0,
            pos: 0,
            zlp: false,
            line: [[0x00, 0x4b, 0, 0, 0, 0, 8]; 2],
            line_port: 0,
            halted: [false; 32],
            civ: RxCiv::new(),
            civ_zlp: false,
            serial: [0; 64],
            serial_len: 0,
            notify: 0,
            discarded_data_bytes: 0,
            discarded_audio_bytes: 0,
            missed_audio_frames: 0,
        })
    }
    pub fn configured(&self) -> bool {
        self.config == 1
    }
    /// Bounded work, even if a hostile host keeps the RX FIFO full.
    pub fn poll(&mut self) {
        for _ in 0..32 {
            let mut b = [0; 128];
            match self.controller.event(&mut b) {
                Event::Idle => break,
                Event::Progress => {}
                Event::Reset | Event::Disconnect => {
                    self.controller.reset();
                    self.config = 0;
                    self.alt = [0; 6];
                    self.suspended = false;
                    self.control = Control::Idle;
                    self.pending = Pending::None;
                    self.halted = [false; 32];
                    self.civ = RxCiv::new();
                    self.civ_zlp = false;
                    self.serial_len = 0;
                    self.bridge.connection(false);
                }
                Event::Suspend => {
                    self.suspended = true;
                    self.bridge.capture(false);
                }
                Event::Resume => {
                    self.suspended = false;
                    self.bridge.capture(self.config == 1 && self.alt[3] == 1);
                }
                Event::Setup(s) => {
                    self.controller.setup();
                    self.setup_request(s);
                }
                Event::InComplete(0) => self.control_complete(),
                Event::InComplete(_) => {}
                Event::Out { ep: 0, len } => {
                    if self.control == Control::LineCoding && len == 7 {
                        self.line[self.line_port].copy_from_slice(&b[..7]); // Stored for GET; never a UART or keying operation.
                        self.status(Pending::None);
                    } else if (self.control == Control::StatusOut
                        || (self.control == Control::DataIn && self.pos == self.len && !self.zlp))
                        && len == 0
                    {
                        self.control = Control::Idle;
                        self.controller.arm_out(0);
                    } else {
                        self.stall();
                    }
                }
                Event::Out { ep: 1, len } if self.config == 1 && !self.suspended && len <= 64 => {
                    self.civ
                        .feed(&b[..len], self.civ_address, &self.bridge.to_guest);
                    // Backpressure before accepting another packet. A partial
                    // frame can finish because the reserve is a whole frame.
                    if self.bridge.to_guest.free() >= 128 {
                        self.controller.arm_out(1);
                    }
                }
                Event::Out { ep: 3, len }
                    if matches!(self.profile, Profile::Ic7610 | Profile::Ic7300)
                        && self.config == 1
                        && self.alt[4] == 1 =>
                {
                    self.discarded_audio_bytes += len as u64;
                    self.controller.arm_out(3); // Discard: no guest/sink/keying callback exists.
                }
                Event::Out { ep: 4, len }
                    if self.profile == Profile::Ic9700 && self.config == 1 =>
                {
                    self.discarded_data_bytes += len as u64;
                    self.controller.arm_out(4);
                }
                Event::Out { .. } => {}
                Event::Sof(_) if self.config == 1 && !self.suspended => self.audio_frame(),
                Event::Sof(_) => {}
            }
        }
        // PIO FIFO space may become available without an endpoint IRQ.
        // ready() stays false until the controller reports completion of
        // the previous packet, so this cannot queue a packet twice.
        if self.control == Control::DataIn && self.controller.ready(0) {
            self.next_in();
        }
        if self.config == 1 && !self.suspended {
            if self.bridge.to_guest.free() >= 128 && !self.halted[slot(1)] {
                self.controller.arm_out(1);
            }
            if self.notify & 1 != 0
                && self
                    .controller
                    .write_in(2, &[0xa1, 0x20, 0, 0, 0, 0, 2, 0, 3, 0])
            {
                self.notify &= !1;
            }
            if self.notify & 2 != 0
                && self
                    .controller
                    .write_in(5, &[0xa1, 0x20, 0, 0, 4, 0, 2, 0, 3, 0])
            {
                self.notify &= !2;
            }
            if !self.halted[slot(0x81)] && self.controller.ready(1) {
                if self.serial_len == 0 {
                    self.serial_len = self.bridge.from_guest.pop(&mut self.serial);
                }
                if self.serial_len != 0 {
                    if self.controller.write_in(1, &self.serial[..self.serial_len]) {
                        self.civ_zlp = self.serial_len == 64;
                        self.serial_len = 0;
                    }
                } else if self.civ_zlp && self.controller.write_in(1, &[]) {
                    self.civ_zlp = false;
                }
            }
        }
    }
    fn audio_frame(&mut self) {
        if self.alt[3] != 1 {
            return;
        }
        if !self.controller.ready(3) {
            self.missed_audio_frames += 1;
            self.bridge.audio.skip(48 * self.profile.channels()); // Never replay missed time later.
            return;
        }
        // At most 2 ms of buffered latency when the producer gets ahead.
        self.bridge.audio.skip(
            self.bridge
                .audio
                .len()
                .saturating_sub(96 * self.profile.channels()),
        );
        // IC-9700's source clock is independent of USB SOF. Variable complete
        // stereo frames follow small clock differences without claiming SOF
        // lock. Target 8..16 frames between packets so modest producer jitter
        // does not turn a clock correction into inserted silence. Empty/late
        // sources still send one nominal silent millisecond.
        let frames = if self.profile == Profile::Ic9700 {
            match self.bridge.audio.len() / 2 {
                65.. => 49,
                47..=55 => 47,
                _ => 48,
            }
        } else {
            48
        };
        let n = frames * self.profile.channels();
        let mut samples = [0i16; 98];
        self.bridge.audio.pop(&mut samples[..n]);
        let mut b = [0u8; 196];
        for (dst, s) in b[..2 * n].chunks_exact_mut(2).zip(&samples[..n]) {
            dst.copy_from_slice(&s.to_le_bytes());
        }
        self.controller.write_in(3, &b[..2 * n]);
    }
    fn stall(&mut self) {
        self.control = Control::Idle;
        self.pending = Pending::None;
        self.controller.halt(0, true);
        self.controller.halt(0x80, true);
    }
    fn reply(&mut self, n: usize, wanted: u16) {
        self.len = n.min(wanted as usize);
        self.pos = 0;
        self.zlp = self.len < wanted as usize && self.len.is_multiple_of(64);
        self.control = Control::DataIn;
        if wanted == 0 {
            self.control = Control::StatusOut;
            self.controller.arm_out(0);
        } else {
            self.next_in();
        }
    }
    fn next_in(&mut self) {
        if self.pos < self.len {
            let end = (self.pos + 64).min(self.len);
            if self.controller.write_in(0, &self.data[self.pos..end]) {
                self.pos = end;
            }
        } else if self.zlp {
            if self.controller.write_in(0, &[]) {
                self.zlp = false;
            }
        } else {
            self.control = Control::StatusOut;
            self.controller.arm_out(0);
        }
    }
    fn status(&mut self, pending: Pending) {
        self.pending = pending;
        self.control = Control::StatusIn;
        if !self.controller.write_in(0, &[]) {
            self.stall();
        }
    }
    fn control_complete(&mut self) {
        if self.control == Control::DataIn {
            self.next_in();
            return;
        }
        if self.control != Control::StatusIn {
            return;
        }
        match self.pending {
            Pending::Address(a) => self.controller.address(a),
            Pending::Config(c) => {
                self.config = c;
                self.alt = [0; 6];
                self.halted = [false; 32];
                self.civ = RxCiv::new();
                self.civ_zlp = false;
                self.serial_len = 0;
                self.notify = if c == 0 {
                    0
                } else if self.profile == Profile::Ic9700 {
                    3
                } else {
                    1
                };
                self.controller.configure(c == 1);
                self.bridge.connection(c == 1);
            }
            Pending::Alt(i, a) => {
                self.alt[i as usize] = a;
                self.controller.audio_alt(i == 3, a == 1);
                if i == 3 {
                    self.bridge.capture(a == 1);
                }
            }
            Pending::None => {}
        }
        self.pending = Pending::None;
        self.control = Control::Idle;
        self.controller.arm_out(0);
    }
    fn setup_request(&mut self, s: Setup) {
        self.pending = Pending::None;
        self.control = Control::Idle;
        let Setup {
            kind,
            request,
            value,
            index,
            length,
        } = s;
        match (kind, request) {
            (0x80, 6) => {
                let n = match (value >> 8, value as u8) {
                    (1, 0) if index == 0 => {
                        self.data[..18].copy_from_slice(&self.identity.device());
                        18
                    }
                    (2, 0) if index == 0 => match self.profile {
                        Profile::Ic7610 => configuration(&mut self.data),
                        Profile::Ic9700 => configuration_9700(&mut self.data),
                        Profile::Ic7300 => configuration_7300(&mut self.data),
                    },
                    (3, i) if (i == 0 && index == 0) || (i != 0 && index == 0x409) => {
                        let mut b = [0; 128];
                        let Some(n) = self.identity.string(i, &mut b) else {
                            self.stall();
                            return;
                        };
                        self.data[..n].copy_from_slice(&b[..n]);
                        n
                    }
                    // Full-speed-only device: no qualifier/other-speed descriptor.
                    _ => {
                        self.stall();
                        return;
                    }
                };
                self.reply(n, length);
            }
            (0x00, 5) if index == 0 && length == 0 && value < 128 && self.config == 0 => {
                self.status(Pending::Address(value as u8))
            }
            (0x00, 9) if index == 0 && length == 0 && value <= 1 => {
                self.status(Pending::Config(value as u8))
            }
            (0x80, 8) if index == 0 && value == 0 && length == 1 => {
                self.data[0] = self.config;
                self.reply(1, length);
            }
            (0x81, 10)
                if self.config == 1
                    && index < self.profile.interfaces()
                    && value == 0
                    && length == 1 =>
            {
                self.data[0] = self.alt[index as usize];
                self.reply(1, length);
            }
            (0x01, 11)
                if self.config == 1
                    && index < self.profile.interfaces()
                    && length == 0
                    && ((self.streaming_interface(index) && value <= 1)
                        || (!self.streaming_interface(index) && value == 0)) =>
            {
                if self.streaming_interface(index) {
                    self.status(Pending::Alt(index as u8, value as u8));
                } else {
                    self.status(Pending::None);
                }
            }
            (0x80, 0) if value == 0 && index == 0 && length == 2 => {
                self.data[..2].copy_from_slice(&[1, 0]);
                self.reply(2, 2);
            }
            (0x81, 0)
                if self.config == 1
                    && value == 0
                    && index < self.profile.interfaces()
                    && length == 2 =>
            {
                self.data[..2].fill(0);
                self.reply(2, 2);
            }
            (0x82, 0) if value == 0 && length == 2 && self.endpoint(index) => {
                self.data[0] = self.halted[slot(index as u8)] as u8;
                self.data[1] = 0;
                self.reply(2, 2);
            }
            (0x02, 1 | 3)
                if self.config == 1 && value == 0 && length == 0 && self.bulk_or_notify(index) =>
            {
                self.halted[slot(index as u8)] = request == 3;
                self.controller.halt(index as u8, request == 3);
                self.status(Pending::None);
            }
            (0xa1, 0x21)
                if self.config == 1 && self.cdc_interface(index) && value == 0 && length == 7 =>
            {
                self.data[..7].copy_from_slice(&self.line[(index / 4) as usize]);
                self.reply(7, length);
            }
            (0x21, 0x20)
                if self.config == 1 && self.cdc_interface(index) && value == 0 && length == 7 =>
            {
                self.line_port = (index / 4) as usize;
                self.control = Control::LineCoding;
                self.controller.arm_out(0);
            }
            // DTR/RTS and SEND_BREAK acknowledged, never acted on or published.
            (0x21, 0x22)
                if self.config == 1 && self.cdc_interface(index) && length == 0 && value <= 3 =>
            {
                self.status(Pending::None)
            }
            (0x21, 0x23) if self.config == 1 && self.cdc_interface(index) && length == 0 => {
                self.status(Pending::None)
            }
            _ => self.stall(),
        }
    }
    fn streaming_interface(&self, index: u16) -> bool {
        index == 3 || (matches!(self.profile, Profile::Ic7610 | Profile::Ic7300) && index == 4)
    }
    fn cdc_interface(&self, index: u16) -> bool {
        index == 0 || (self.profile == Profile::Ic9700 && index == 4)
    }
    fn bulk_or_notify(&self, index: u16) -> bool {
        matches!(index, 0x01 | 0x81 | 0x82)
            || (self.profile == Profile::Ic9700 && matches!(index, 4 | 0x84 | 0x85))
    }
    fn endpoint(&self, index: u16) -> bool {
        matches!(index, 0 | 0x80)
            || (self.config == 1
                && (self.bulk_or_notify(index)
                    || (index == 0x83 && self.alt[3] == 1)
                    || (matches!(self.profile, Profile::Ic7610 | Profile::Ic7300)
                        && index == 3
                        && self.alt[4] == 1)))
    }
}
fn slot(ep: u8) -> usize {
    (ep & 15) as usize + if ep & 0x80 != 0 { 16 } else { 0 }
}
