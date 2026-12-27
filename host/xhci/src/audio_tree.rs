//! Cooperative USB2/3 discovery for the playback build. USB 2.0 ch. 9/11,
//! xHCI ch. 4/6. Each pass issues or polls one operation. Reset recovery,
//! power-good and debounce delays use deadlines, never busy waits.
use crate::{
    Bus, Clock,
    tree::Addressed,
    usb::{self, DeviceDescriptor, Speed, hub},
    xhci::{self, DeviceSetup, Dma, Error, HubSetup, Xhci, isoch::Command},
};

#[derive(Clone, Copy, PartialEq, Eq)]
struct Location {
    root: u8,
    parent: Option<u8>,
    port: u8,
}
#[cfg(feature = "usb-audio-diag")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortObservation {
    pub hub: u8,
    pub port: u8,
    pub status: u16,
    pub change: u16,
}
#[derive(Clone, Copy)]
struct Node {
    device: Addressed,
    ports: u8,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Power,
    Scan,
    HubStatus,
    HubAck,
    HubResume,
    HubResumeWait,
    HubResumeClear,
    HubReset,
    HubResetStatus,
    HubResetClear,
    RootReset,
    Recovery,
    Enable,
    Address,
    First,
    Mps,
    Device,
    HubHeader,
    HubConfig,
    HubSet,
    HubDescriptor,
    HubContext,
    HubPower,
    HubGood,
    HubDepth,
    Removing,
    Disable,
}
#[derive(Debug)]
pub enum Event {
    Device(Addressed),
    Gone(u8),
    Failed(Error),
}

pub struct Discovery {
    watch: Option<Location>,
    recover_port: bool,
    ack_mask: u16,
    suspended: bool,
    #[cfg(feature = "usb-audio-diag")]
    observed: Option<PortObservation>,
    #[cfg(feature = "usb-audio-diag")]
    port_changed: bool,
    nodes: [Option<Node>; xhci::SLOTS + 1],
    remove: [bool; xhci::SLOTS + 1],
    tried: [[bool; 16]; xhci::SLOTS + 1],
    phase: Phase,
    cursor: usize,
    port: u8,
    scan_at: u64,
    deadline: u64,
    poll_at: u64,
    location: Location,
    slot: u8,
    speed: Speed,
    address: u8,
    command: Option<Command>,
    busy: bool,
    buffer: [u8; xhci::DATA_BYTES],
    len: usize,
    connected: bool,
    ports: u8,
    power_port: u8,
    power_delay: u64,
    config: u8,
}
impl Default for Discovery {
    fn default() -> Self {
        Self::new()
    }
}
impl Discovery {
    /// xHCI route in physical hub order; no volatile slot/address in a key.
    pub fn port_path(&self, mut d: Addressed) -> Option<(u8, u32)> {
        let root = d.root_port;
        let mut route = 0u32;
        for depth in 0..=5 {
            let Some(parent) = d.parent_slot else { return Some((root, route)); };
            if depth == 5 { return None; }
            route = (route << 4) | d.hub_port? as u32;
            d = self.nodes.get(parent as usize)?.as_ref()?.device;
        }
        None
    }
    pub const fn new() -> Self {
        Self {
            watch: None,
            recover_port: false,
            ack_mask: 0,
            suspended: false,
            #[cfg(feature = "usb-audio-diag")]
            observed: None,
            #[cfg(feature = "usb-audio-diag")]
            port_changed: false,
            nodes: [None; xhci::SLOTS + 1],
            remove: [false; xhci::SLOTS + 1],
            tried: [[false; 16]; xhci::SLOTS + 1],
            phase: Phase::Power,
            cursor: 0,
            port: 1,
            scan_at: 0,
            deadline: 0,
            poll_at: 0,
            location: Location {
                root: 1,
                parent: None,
                port: 1,
            },
            slot: 0,
            speed: Speed::Full,
            address: 0,
            command: None,
            busy: false,
            buffer: [0; xhci::DATA_BYTES],
            len: 0,
            connected: false,
            ports: 0,
            power_port: 0,
            power_delay: 0,
            config: 0,
        }
    }
    /// Queue subtree removal, children before the hub. Disable completion
    /// fences DMA before any of the slots or buffers may be reused.
    pub fn release(&mut self, slot: u8) {
        if slot == 0 || slot as usize > xhci::SLOTS {
            return;
        }
        self.remove[slot as usize] = true;
        for _ in 0..xhci::SLOTS {
            for i in 1..=xhci::SLOTS {
                if self.nodes[i].is_some_and(|n| {
                    n.device
                        .parent_slot
                        .is_some_and(|p| self.remove[p as usize])
                }) {
                    self.remove[i] = true;
                }
            }
        }
    }
    pub fn watch_audio(&mut self, d: Addressed) {
        let loc = Location {
            root: d.root_port,
            parent: d.parent_slot,
            port: d.hub_port.unwrap_or(d.root_port),
        };
        if self.watch != Some(loc) {
            #[cfg(feature = "usb-audio-diag")]
            {
                self.observed = None;
            }
            self.watch = Some(loc);
        }
    }
    #[cfg(feature = "usb-audio-diag")]
    pub fn take_port_change(&mut self) -> Option<PortObservation> {
        if !self.port_changed {
            return None;
        }
        self.port_changed = false;
        self.observed
    }
    #[cfg(feature = "usb-audio-diag")]
    fn observe(&mut self, st: hub::PortStatus) {
        if self.watch != Some(self.location) {
            return;
        }
        let observation = PortObservation {
            hub: self.location.parent.unwrap_or(0),
            port: self.port,
            status: st.status,
            change: st.change,
        };
        if self.observed != Some(observation) {
            self.observed = Some(observation);
            self.port_changed = true;
        }
    }
    pub fn recover_audio_port(&mut self, on: bool) {
        self.recover_port = on;
    }
    /// Retry failed discovery locations without disrupting devices that are
    /// still present (deck, storage and Ethernet may share this tree).
    pub fn retry_failed(&mut self) {
        for parent in 0..=xhci::SLOTS {
            for port in 1..16 {
                let occupied = self.nodes.iter().flatten().any(|n| {
                    n.device.parent_slot.unwrap_or(0) as usize == parent
                        && n.device.hub_port.unwrap_or(n.device.root_port) as usize == port
                });
                if !occupied {
                    self.tried[parent][port] = false;
                }
            }
        }
    }
    fn ack_next<B: Bus, D: Dma, C: Clock>(&mut self, x: &mut Xhci<B, D, C>) -> Result<(), Error> {
        if self.ack_mask != 0 {
            let bit = self.ack_mask.trailing_zeros();
            self.ack_mask &= !(1 << bit);
            self.phase = Phase::HubAck;
            return self.control(
                x,
                self.location.parent.unwrap(),
                hub::clear_port_feature(self.port, 16 + bit as u16),
            );
        }
        if self.connected && !self.tried[self.cursor][self.port as usize] {
            if self.suspended {
                self.phase = Phase::HubResume;
                self.control(
                    x,
                    self.location.parent.unwrap(),
                    hub::clear_port_feature(self.port, hub::PORT_SUSPEND),
                )?;
            } else {
                self.phase = Phase::HubReset;
            }
        } else {
            self.next();
        }
        Ok(())
    }
    /// User-requested audio restart, including a retry after setup failure.
    pub fn retry(&mut self, slot: u8) {
        if let Some(n) = self.nodes.get(slot as usize).and_then(|n| *n) {
            let parent = n.device.parent_slot.unwrap_or(0) as usize;
            let port = n.device.hub_port.unwrap_or(n.device.root_port) as usize;
            self.tried[parent][port] = false;
        }
        self.release(slot);
    }
    fn at(&self, loc: Location) -> Option<u8> {
        self.nodes
            .iter()
            .flatten()
            .find(|n| {
                n.device.root_port == loc.root
                    && n.device.parent_slot == loc.parent
                    && n.device.hub_port == loc.parent.map(|_| loc.port)
            })
            .map(|n| n.device.slot)
    }
    fn next(&mut self) {
        self.port += 1;
        self.phase = Phase::Scan;
        self.slot = 0;
    }
    fn control<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
        slot: u8,
        req: usb::Setup,
    ) -> Result<(), Error> {
        x.control_start(slot, req, &self.buffer[..req.length as usize])?;
        self.busy = true;
        Ok(())
    }
    pub fn step<B: Bus, D: Dma, C: Clock>(&mut self, x: &mut Xhci<B, D, C>) -> Option<Event> {
        let _ = x.poll_event(); // discard port notifications after reading PORTSC ourselves
        match self.advance(x) {
            Ok(e) => e,
            Err(e) => {
                if self.slot != 0 {
                    self.release(self.slot);
                }
                // A failed Disable Slot is a controller fault: keep its
                // DMA storage quarantined, never release it to a new slot.
                if self.phase == Phase::Disable {
                    self.phase = Phase::Removing;
                } else {
                    self.next();
                }
                self.busy = false;
                self.command = None;
                Some(Event::Failed(e))
            }
        }
    }
    fn advance<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
    ) -> Result<Option<Event>, Error> {
        let now = x.micros();
        if self.phase == Phase::Removing {
            return Ok(None);
        }
        if self.phase == Phase::Power {
            for port in 1..=x.info().max_ports.min(15) {
                x.port_power_begin(port);
            }
            self.scan_at = now + 100_000;
            self.phase = Phase::Scan;
            return Ok(None);
        }
        if self.phase == Phase::Scan {
            if let Some(slot) = (1..=xhci::SLOTS).find(|&i| {
                self.remove[i]
                    && !self.nodes.iter().flatten().any(|n| {
                        n.device.parent_slot == Some(i as u8) && self.remove[n.device.slot as usize]
                    })
            }) {
                self.slot = slot as u8;
                self.phase = Phase::Disable;
                self.command = Some(x.disable_slot_start(self.slot));
                return Ok(Some(Event::Gone(self.slot)));
            }
            if now < self.scan_at {
                return Ok(None);
            }
            // Cursor 0 is the root hub; the rest are addressed hubs.
            let ports = if self.cursor == 0 {
                x.info().max_ports.min(15)
            } else {
                self.nodes[self.cursor].map_or(0, |n| n.ports.min(15))
            };
            if self.port > ports {
                self.cursor += 1;
                self.port = 1;
                if self.cursor > xhci::SLOTS {
                    self.cursor = 0;
                    self.scan_at = now + 250_000;
                }
                return Ok(None);
            }
            self.location = if self.cursor == 0 {
                Location {
                    root: self.port,
                    parent: None,
                    port: self.port,
                }
            } else {
                Location {
                    root: self.nodes[self.cursor].unwrap().device.root_port,
                    parent: Some(self.cursor as u8),
                    port: self.port,
                }
            };
            self.slot = 0;
            if self.cursor != 0 {
                self.phase = Phase::HubStatus;
                self.control(x, self.cursor as u8, hub::get_port_status(self.port))?;
                return Ok(None);
            }
            let sc = x.port_status(self.port);
            let changed = sc & xhci::reg::PORT_CONNECT_CHANGE != 0;
            let connected = sc & xhci::reg::PORT_CONNECTED != 0;
            if changed {
                x.port_ack(self.port);
                self.tried[0][self.port as usize] = false;
            }
            if changed || !connected {
                if let Some(slot) = self.at(self.location) {
                    self.release(slot);
                    return Ok(None);
                }
            }
            if connected && !self.tried[0][self.port as usize] {
                self.tried[0][self.port as usize] = true;
                x.port_reset_begin(self.port);
                self.deadline = now + 500_000;
                self.phase = Phase::RootReset;
            } else {
                self.next();
            }
            return Ok(None);
        }
        if let Some(ticket) = self.command {
            let Some(result) = x.command_poll(ticket) else {
                return Ok(None);
            };
            let event = result?;
            self.command = None;
            match self.phase {
                Phase::Disable => {
                    x.forget_slot(self.slot);
                    self.nodes[self.slot as usize] = None;
                    self.remove[self.slot as usize] = false;
                    self.tried[self.slot as usize].fill(false);
                    self.phase = Phase::Scan;
                    self.slot = 0;
                    return Ok(None);
                }
                Phase::Enable => {
                    self.slot = x.enable_slot_finish(event)?;
                    let parent = self.location.parent.map(|p| (p, self.location.port));
                    let route = x.child_route(parent)?;
                    let tt = x.tt_parent(parent, self.speed);
                    self.command = Some(x.address_start(
                        self.slot,
                        DeviceSetup {
                            route,
                            speed: self.speed,
                            root_port: self.location.root,
                            parent: tt,
                            mps0: self.speed.default_mps0(),
                        },
                    ));
                    self.phase = Phase::Address;
                }
                Phase::Address => {
                    self.address = x.device_address(self.slot);
                    self.phase = Phase::First;
                    self.control(x, self.slot, usb::get_descriptor(1, 0, 8))?;
                }
                Phase::Mps => {
                    self.phase = Phase::Device;
                    self.control(x, self.slot, usb::get_descriptor(1, 0, 18))?;
                }
                Phase::HubContext => {
                    self.power_port = 1;
                    self.phase = Phase::HubPower;
                }
                _ => return Err(Error::Unsupported("discovery command state")),
            }
            return Ok(None);
        }
        if self.busy {
            let target = if matches!(
                self.phase,
                Phase::HubStatus
                    | Phase::HubAck
                    | Phase::HubResume
                    | Phase::HubResumeClear
                    | Phase::HubReset
                    | Phase::HubResetStatus
                    | Phase::HubResetClear
            ) {
                self.location.parent.unwrap()
            } else {
                self.slot
            };
            let Some(r) = x.control_poll(target, &mut self.buffer) else {
                return Ok(None);
            };
            let n = r?;
            self.busy = false;
            match self.phase {
                Phase::HubStatus => {
                    let st = hub::PortStatus::parse(&self.buffer[..n])
                        .ok_or(Error::Unsupported("hub status"))?;
                    #[cfg(feature = "usb-audio-diag")]
                    self.observe(st);
                    let recover = self.recover_port && self.watch == Some(self.location);
                    let changes = st.change
                        & if recover {
                            0x1f
                        } else {
                            hub::CHANGE_CONNECTION
                        };
                    let unhealthy = recover
                        && (st.status & (hub::STATUS_SUSPEND | hub::STATUS_OVER_CURRENT) != 0
                            || !st.enabled()
                            || st.status & hub::STATUS_POWER == 0);
                    self.connected = st.connected()
                        && (!recover
                            || (st.status & hub::STATUS_OVER_CURRENT == 0
                                && st.status & hub::STATUS_POWER != 0));
                    self.suspended = recover && st.status & hub::STATUS_SUSPEND != 0;
                    if changes != 0 || unhealthy {
                        self.tried[self.cursor][self.port as usize] = false;
                    }
                    if changes != 0 || !st.connected() || unhealthy {
                        if let Some(slot) = self.at(self.location) {
                            self.release(slot);
                            self.phase = Phase::Scan;
                            return Ok(None);
                        }
                    }
                    // Log/observe first, then acknowledge each observed bit.
                    // A power loss/over-current blocks reset until it clears.
                    self.ack_mask = changes;
                    self.ack_next(x)?;
                }
                Phase::HubAck => self.ack_next(x)?,
                Phase::HubResume => {
                    self.phase = Phase::HubResumeWait;
                    self.deadline = now + 20_000;
                }
                Phase::HubResumeClear => self.phase = Phase::HubReset,
                Phase::HubReset => {
                    self.phase = Phase::HubResetStatus;
                    self.deadline = now + 500_000;
                    self.poll_at = now + 1000;
                }
                Phase::HubResetStatus => {
                    let st = hub::PortStatus::parse(&self.buffer[..n])
                        .ok_or(Error::Unsupported("hub reset status"))?;
                    #[cfg(feature = "usb-audio-diag")]
                    self.observe(st);
                    if !st.connected() {
                        self.next();
                    } else if st.enabled() && !st.in_reset() {
                        self.speed = st.speed();
                        self.phase = Phase::HubResetClear;
                        self.control(
                            x,
                            target,
                            hub::clear_port_feature(self.port, hub::C_PORT_RESET),
                        )?;
                    } else if now >= self.deadline {
                        return Err(Error::Timeout("hub port reset"));
                    } else {
                        self.poll_at = now + 1000;
                    }
                }
                Phase::HubResetClear => {
                    self.phase = Phase::Recovery;
                    self.deadline = now + 10_000;
                }
                Phase::First => {
                    let d = DeviceDescriptor::parse(&self.buffer[..n])
                        .ok_or(Error::Unsupported("device descriptor"))?;
                    let mps = self.speed.mps0_from_descriptor(d.mps0);
                    if mps != self.speed.default_mps0() {
                        self.command = Some(x.mps0_start(self.slot, mps));
                        self.phase = Phase::Mps;
                    } else {
                        self.phase = Phase::Device;
                        self.control(x, self.slot, usb::get_descriptor(1, 0, 18))?;
                    }
                }
                Phase::Device => {
                    if n != 18 {
                        return Err(Error::Unsupported("short device descriptor"));
                    }
                    let descriptor = DeviceDescriptor::parse(&self.buffer[..n])
                        .ok_or(Error::Unsupported("device descriptor"))?;
                    let d = Addressed {
                        slot: self.slot,
                        address: self.address,
                        speed: self.speed,
                        descriptor,
                        root_port: self.location.root,
                        hub_port: self.location.parent.map(|_| self.location.port),
                        parent_slot: self.location.parent,
                    };
                    self.nodes[self.slot as usize] = Some(Node {
                        device: d,
                        ports: 0,
                    });
                    if descriptor.is_hub() {
                        self.phase = Phase::HubHeader;
                        self.control(x, self.slot, usb::get_descriptor(2, 0, 9))?;
                    } else {
                        self.next();
                        return Ok(Some(Event::Device(d)));
                    }
                }
                Phase::HubHeader => {
                    if n != 9 || self.buffer[1] != 2 {
                        return Err(Error::Unsupported("hub configuration header"));
                    }
                    self.len = u16::from_le_bytes([self.buffer[2], self.buffer[3]]) as usize;
                    if self.len < 9 || self.len > self.buffer.len() {
                        return Err(Error::Unsupported("hub configuration size"));
                    }
                    self.phase = Phase::HubConfig;
                    self.control(x, self.slot, usb::get_descriptor(2, 0, self.len as u16))?;
                }
                Phase::HubConfig => {
                    if n != self.len {
                        return Err(Error::Unsupported("hub configuration"));
                    }
                    self.config = self.buffer[5];
                    self.phase = Phase::HubSet;
                    self.control(x, self.slot, usb::set_configuration(self.config))?;
                }
                Phase::HubSet => {
                    self.phase = Phase::HubDescriptor;
                    let kind = if self.speed == Speed::Super {
                        0x2a
                    } else {
                        0x29
                    };
                    self.control(x, self.slot, usb::Setup::new(0xa0, 6, kind << 8, 0, 9))?;
                }
                Phase::HubDescriptor => {
                    if n < 7 || ![0x29, 0x2a].contains(&self.buffer[1]) || self.buffer[2] == 0 {
                        return Err(Error::Unsupported("hub descriptor"));
                    }
                    self.ports = self.buffer[2].min(15);
                    self.power_delay = self.buffer[5] as u64 * 2000 + 100_000;
                    let characteristics = u16::from_le_bytes([self.buffer[3], self.buffer[4]]);
                    self.command = Some(x.hub_start(
                        self.slot,
                        HubSetup {
                            ports: self.ports,
                            tt_think_time: if self.speed == Speed::High {
                                ((characteristics >> 5) & 3) as u8
                            } else {
                                0
                            },
                            multi_tt: false,
                        },
                    ));
                    self.phase = Phase::HubContext;
                }
                Phase::HubPower => self.power_port += 1,
                Phase::HubDepth => self.finish_hub(),
                _ => return Err(Error::Unsupported("discovery control state")),
            }
            return Ok(None);
        }
        match self.phase {
            Phase::RootReset => {
                if let Some(result) = x.port_reset_poll(self.location.root) {
                    self.speed = result?;
                    self.phase = Phase::Recovery;
                    self.deadline = now + 10_000;
                } else if now >= self.deadline {
                    return Err(Error::Timeout("root port reset"));
                }
            }
            Phase::Recovery if now >= self.deadline => {
                self.command = Some(x.enable_slot_start());
                self.phase = Phase::Enable;
            }
            Phase::HubResumeWait if now >= self.deadline => {
                self.phase = Phase::HubResumeClear;
                self.control(
                    x,
                    self.location.parent.unwrap(),
                    hub::clear_port_feature(self.port, hub::C_PORT_SUSPEND),
                )?;
            }
            Phase::HubReset => {
                self.tried[self.cursor][self.port as usize] = true;
                self.control(
                    x,
                    self.location.parent.unwrap(),
                    hub::set_port_feature(self.port, hub::PORT_RESET),
                )?;
            }
            Phase::HubResetStatus if now >= self.poll_at => self.control(
                x,
                self.location.parent.unwrap(),
                hub::get_port_status(self.port),
            )?,
            Phase::HubPower => {
                if self.power_port <= self.ports {
                    self.control(
                        x,
                        self.slot,
                        hub::set_port_feature(self.power_port, hub::PORT_POWER),
                    )?;
                } else {
                    self.phase = Phase::HubGood;
                    self.deadline = now + self.power_delay;
                }
            }
            Phase::HubGood if now >= self.deadline => {
                if self.speed == Speed::Super {
                    self.phase = Phase::HubDepth;
                    let depth = x.hub_depth(self.slot);
                    self.control(x, self.slot, usb::Setup::new(0x20, 12, depth as u16, 0, 0))?;
                } else {
                    self.finish_hub();
                }
            }
            _ => {}
        }
        Ok(None)
    }
    fn finish_hub(&mut self) {
        self.nodes[self.slot as usize].as_mut().unwrap().ports = self.ports;
        self.next();
    }
}
