//! The Pi Zero 2 W's USB host, for the hypervisor: the DWC2 controller
//! (`dwc2`), enumeration and the root port (here), hubs (`hub`), and class
//! drivers, of which there is one so far: the AX88179 Ethernet adapter
//! the test host's board 1 has (`axge`).
//!
//! Ported from the sibling kernel's kernel/src/usb (same owner) and cut
//! down to what one polling core needs. The sibling kernel's USB thread shares the
//! controller with a network thread and an audio engine, under locks and
//! a scheduler; here one core owns all of it, takes no interrupts and has
//! no allocator, so the state is plain structs passed by `&mut`, buffers
//! are fixed, and every wait is a spin on the counter.
//!
//! **Class drivers.** The stack enumerates whatever is plugged in (through
//! hubs), configures it, and offers it to the owner's [`Drivers`], which
//! claims what it drives and is told when it goes. The network core's
//! drivers claim the Ethernet adapter. HID (a mouse or touchscreen on the
//! 3D radio) is meant to be a second claimant in the same `Drivers`: it
//! needs an interrupt IN poll, which [`Bus::transfer`] already does on
//! channel 0 (and a channel of its own to wait armed on, as the Ethernet
//! bulk IN does, if polling it costs too much), and full- and low-speed
//! devices behind a hub, which the split path in `dwc2` handles.
#![cfg_attr(not(test), no_std)]

pub mod axge;
pub mod cache;
#[cfg(feature = "dwc2-device")]
pub mod device;
#[cfg(not(feature = "axge-only"))] pub mod dwc2;
#[cfg(feature = "dwc2-device")]
pub mod dwc2_device;
pub mod eth;
#[cfg(not(feature = "axge-only"))] pub mod hub;
#[cfg(not(feature = "axge-only"))] pub mod split;
pub mod time;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Speed {
    High,
    Full,
    Low,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EpType {
    Control = 0,
    Isochronous = 1,
    Bulk = 2,
    Interrupt = 3,
}

/// The data PIDs as HCTSIZ encodes them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Pid {
    Data0 = 0,
    Data1 = 2,
    Setup = 3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Nak,
    Stall,
    Timeout,
    Transaction,
    NoDevice,
}

/// The hub whose transaction translator reaches a full- or low-speed
/// device, and the port it is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Split {
    pub hub_addr: u8,
    pub port: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    pub addr: u8,
    pub num: u8,
    pub ty: EpType,
    pub mps: u16,
    pub speed: Speed,
    pub split: Option<Split>,
}

/// What a bulk IN moved, the PID for the next one, and whether it ended
/// with a short packet (the end of a frame, for most framings).
pub struct InTransfer {
    pub n: usize,
    pub next: Pid,
    pub short: bool,
}

/// The controller, as class drivers see it: transfers on endpoints.
#[cfg(not(feature = "axge-only"))] pub struct Bus {
    pub hc: dwc2::Dwc2,
}

/// The longest one control request may take, all stages: USB 2.0's own
/// limit for a request's data stage (9.2.6.4).
#[cfg(not(feature = "axge-only"))] const CONTROL_DEADLINE_US: u64 = 5_000_000;

#[cfg(not(feature = "axge-only"))] impl Bus {
    pub const fn new() -> Self {
        Bus { hc: dwc2::Dwc2::new() }
    }

    /// A control request on `ep0`: SETUP, the data stage if any, status.
    /// NAKs are retried within one deadline for the whole request.
    pub fn control(&mut self, ep0: &Endpoint, request_type: u8, request: u8, value: u16, index: u16, data: &mut [u8]) -> Result<usize, Error> {
        let mut setup = [0u8; 8];
        setup[0] = request_type;
        setup[1] = request;
        setup[2..4].copy_from_slice(&value.to_le_bytes());
        setup[4..6].copy_from_slice(&index.to_le_bytes());
        setup[6..8].copy_from_slice(&(data.len() as u16).to_le_bytes());
        let deadline = time::micros() + CONTROL_DEADLINE_US;
        let hc = &mut self.hc;
        retry_until(deadline, || hc.transfer(ep0, false, Pid::Setup, &mut setup))?;
        let dir_in = request_type & 0x80 != 0;
        let mut moved = 0;
        if !data.is_empty() && dir_in {
            // The data stage packet by packet as the device sends it,
            // ending at a short packet (the sibling kernel's ep0in.rs).
            let mut pid = Pid::Data1;
            let mut naks = 0;
            while moved < data.len() {
                if time::micros() > deadline {
                    return Err(Error::Timeout);
                }
                match hc.transfer_in(ep0, pid, &mut data[moved..]) {
                    Ok(t) => {
                        moved += t.n;
                        pid = t.next;
                        if t.short {
                            break;
                        }
                    }
                    Err(Error::Nak) if naks < 200 => {
                        naks += 1;
                        time::delay_us(1000);
                    }
                    Err(Error::Nak) => return Err(Error::Timeout),
                    Err(e) => return Err(e),
                }
            }
        } else if !data.is_empty() {
            moved = retry_until(deadline, || hc.transfer(ep0, false, Pid::Data1, data))?.0;
        }
        // Status stage: the other direction, empty, DATA1.
        retry_until(deadline, || hc.transfer(ep0, !dir_in || data.is_empty(), Pid::Data1, &mut []))?;
        Ok(moved)
    }

    pub fn get_descriptor(&mut self, ep0: &Endpoint, ty: u8, index: u8, buf: &mut [u8]) -> Result<usize, Error> {
        self.control(ep0, 0x80, 6, (ty as u16) << 8 | index as u16, 0, buf)
    }

    /// CLEAR_FEATURE(ENDPOINT_HALT) through the device's `ep0`: un-stall
    /// an endpoint, which also resets its data toggle to DATA0.
    pub fn clear_halt(&mut self, ep0: &Endpoint, ep: &Endpoint, dir_in: bool) -> Result<(), Error> {
        self.control(ep0, 0x02, 1, 0, ep.num as u16 | if dir_in { 0x80 } else { 0 }, &mut []).map(|_| ())
    }
}

#[cfg(not(feature = "axge-only"))] impl Default for Bus {
    fn default() -> Self {
        Self::new()
    }
}

/// NAKs are retried for a while (each after a millisecond); anything else
/// is the answer.
#[cfg(not(feature = "axge-only"))] fn retry_until<T>(deadline: u64, mut f: impl FnMut() -> Result<T, Error>) -> Result<T, Error> {
    for _ in 0..200 {
        match f() {
            Err(Error::Nak) if time::micros() <= deadline => time::delay_us(1000),
            Err(Error::Nak) => return Err(Error::Timeout),
            r => return r,
        }
    }
    Err(Error::Timeout)
}

/// An enumerated, configured device.
#[derive(Clone, Copy, Debug)]
pub struct Device {
    pub addr: u8,
    pub speed: Speed,
    pub split: Option<Split>,
    /// The hub address and port it is on; None on the root port.
    pub parent: Option<(u8, u8)>,
    pub vendor: u16,
    pub product: u16,
    /// bcdDevice.
    pub revision: u16,
    /// The device class, or the first interface's when the device says 0.
    pub class: u8,
    pub ep0: Endpoint,
}

/// The owner's class drivers.
#[cfg(not(feature = "axge-only"))] pub trait Drivers {
    /// Whether, of a device's configurations, this one is the one to use
    /// (the first is used when none is preferred). Network adapters often
    /// list a CDC or RNDIS configuration beside their vendor one.
    fn prefer(&self, _vendor: u16, _product: u16, _cfg: &[u8]) -> bool {
        false
    }
    /// A device is configured with `cfg` (its whole configuration
    /// descriptor): claim it if this owner drives it.
    fn attach(&mut self, bus: &mut Bus, dev: &Device, cfg: &[u8]) -> bool;
    /// A device at `addr` has gone: unplugged, or its hub or the root
    /// port has. Stop using its endpoints.
    fn detach(&mut self, bus: &mut Bus, addr: u8);
}

#[cfg(not(feature = "axge-only"))] const MAX_DEVICES: usize = 16;
#[cfg(not(feature = "axge-only"))] const MAX_HUBS: usize = 4;
/// Hubs inside hubs, at most (USB allows five below the root).
#[cfg(not(feature = "axge-only"))] const MAX_DEPTH: u8 = 4;
/// The largest configuration descriptor taken.
#[cfg(not(feature = "axge-only"))] const MAX_CONFIG: usize = 1024;
/// How often the root port and the hubs' ports are looked at.
#[cfg(not(feature = "axge-only"))] const PORT_POLL_US: u64 = 250_000;
/// A device must have been connected this long before it is reset.
#[cfg(not(feature = "axge-only"))] const DEBOUNCE_US: u64 = 100_000;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg(not(feature = "axge-only"))] enum Root {
    /// Nothing there (or never looked).
    Absent,
    /// Something there since `since`, waiting out the debounce.
    Settling { since: u64 },
    /// Enumerated.
    Ready,
    /// Enumeration failed; try again at `at`.
    Retry { at: u64, failures: u32 },
}

/// The bus and everything on it.
#[cfg(not(feature = "axge-only"))] pub struct Host {
    pub bus: Bus,
    devices: [Option<Device>; MAX_DEVICES],
    hubs: [Option<hub::Hub>; MAX_HUBS],
    root: Root,
    next_poll: u64,
}

#[cfg(not(feature = "axge-only"))] impl Host {
    pub const fn new() -> Self {
        Host { bus: Bus::new(), devices: [None; MAX_DEVICES], hubs: [None; MAX_HUBS], root: Root::Absent, next_poll: 0 }
    }

    /// Bring the controller up and power the root port. What is on it is
    /// enumerated by `poll`.
    pub fn start(&mut self) -> Result<(), &'static str> {
        self.bus.hc.init()
    }

    pub fn devices(&self) -> impl Iterator<Item = &Device> {
        self.devices.iter().flatten()
    }

    /// Look at the ports every `PORT_POLL_US`: enumerate what has arrived,
    /// forget what has gone. Cheap between looks.
    pub fn poll(&mut self, now: u64, drivers: &mut dyn Drivers) {
        if now < self.next_poll {
            return;
        }
        self.next_poll = now + PORT_POLL_US;
        self.poll_root(now, drivers);
        if self.root == Root::Ready {
            self.poll_hubs(drivers);
        }
    }

    fn poll_root(&mut self, now: u64, drivers: &mut dyn Drivers) {
        let connected = self.bus.hc.root_connected();
        match self.root {
            Root::Ready if !self.bus.hc.root_up() => {
                bcm2710::uart::print_line(format_args!("usb: the root port's device has gone"));
                self.forget_all(drivers);
                self.root = Root::Retry { at: now + DEBOUNCE_US, failures: 0 };
                return;
            }
            Root::Ready => return,
            _ if !connected => {
                self.root = Root::Absent;
                return;
            }
            Root::Absent => {
                self.root = Root::Settling { since: now };
                return;
            }
            Root::Settling { since } if now - since < DEBOUNCE_US => return,
            Root::Retry { at, .. } if now < at => return,
            _ => {}
        }
        let failures = match self.root {
            Root::Retry { failures, .. } => failures,
            _ => 0,
        };
        let r = self.bus.hc.reset_root().and_then(|speed| self.enumerate(speed, None, None, 0, drivers));
        match r {
            Ok(()) => self.root = Root::Ready,
            Err(e) => {
                let delay = (500_000u64 << failures.min(6)).min(30_000_000);
                bcm2710::uart::print_line(format_args!("usb: the root port's device did not enumerate ({e:?}); again in {} ms", delay / 1000));
                self.forget_all(drivers);
                self.root = Root::Retry { at: now + delay, failures: failures + 1 };
            }
        }
    }

    fn poll_hubs(&mut self, drivers: &mut dyn Drivers) {
        for i in 0..MAX_HUBS {
            let Some(mut h) = self.hubs[i] else { continue };
            let event = h.poll(&mut self.bus);
            self.hubs[i] = Some(h);
            match event {
                hub::Event::Nothing => {}
                hub::Event::Gone => {
                    bcm2710::uart::print_line(format_args!("usb: hub {} stopped answering", h.ep0.addr));
                    self.forget(h.ep0.addr, drivers);
                }
                hub::Event::Detached { child, .. } => self.forget(child, drivers),
                hub::Event::Attached { port, speed } => {
                    // A full- or low-speed device behind a high-speed hub
                    // is reached through that hub's transaction
                    // translator (or the one above it already in use).
                    let split = match (h.ep0.speed, speed, h.ep0.split) {
                        (_, _, Some(s)) => Some(s),
                        (Speed::High, Speed::Full | Speed::Low, None) => Some(Split { hub_addr: h.ep0.addr, port }),
                        _ => None,
                    };
                    match self.enumerate(speed, split, Some((h.ep0.addr, port)), h.depth + 1, drivers) {
                        Ok(()) => {
                            let child = self.devices().find(|d| d.parent == Some((h.ep0.addr, port))).map(|d| d.addr);
                            if let (Some(c), Some(hh)) = (child, self.hubs[i].as_mut()) {
                                hh.adopt(port, c);
                            }
                        }
                        Err(e) => {
                            bcm2710::uart::print_line(format_args!("usb: device on hub {} port {port} ({speed:?} speed): {e:?}", h.ep0.addr));
                            if let Some(hh) = self.hubs[i].as_mut() {
                                hh.failed(port);
                            }
                        }
                    }
                }
            }
        }
    }

    fn take_addr(&self) -> Option<u8> {
        (1..=127u8).find(|a| !self.devices().any(|d| d.addr == *a))
    }

    /// Bring up the device at address 0: give it an address, read what it
    /// is, configure it, and hand it to the hub driver or the owner's.
    fn enumerate(&mut self, speed: Speed, split: Option<Split>, parent: Option<(u8, u8)>, depth: u8, drivers: &mut dyn Drivers) -> Result<(), Error> {
        let slot = self.devices.iter().position(|d| d.is_none()).ok_or(Error::NoDevice)?;
        let addr = self.take_addr().ok_or(Error::NoDevice)?;
        let mut ep0 = Endpoint { addr: 0, num: 0, ty: EpType::Control, mps: 8, speed, split };
        let mut dd = [0u8; 18];
        if self.bus.get_descriptor(&ep0, 1, 0, &mut dd[..8])? < 8 {
            return Err(Error::Transaction);
        }
        ep0.mps = dd[7].max(8) as u16;
        self.bus.control(&ep0, 0x00, 5, addr as u16, 0, &mut [])?;
        time::delay_us(10_000);
        ep0.addr = addr;
        if self.bus.get_descriptor(&ep0, 1, 0, &mut dd)? < 18 {
            return Err(Error::Transaction);
        }
        let vendor = u16::from_le_bytes([dd[8], dd[9]]);
        let product = u16::from_le_bytes([dd[10], dd[11]]);
        let revision = u16::from_le_bytes([dd[12], dd[13]]);

        // The first configuration, unless the owner prefers another.
        let mut cfg = [0u8; MAX_CONFIG];
        let mut chosen = None;
        for index in 0..dd[17].max(1) {
            let mut head = [0u8; 9];
            if self.bus.get_descriptor(&ep0, 2, index, &mut head)? < 9 {
                return Err(Error::Transaction);
            }
            let total = u16::from_le_bytes([head[2], head[3]]) as usize;
            if !(9..=MAX_CONFIG).contains(&total) {
                return Err(Error::Transaction);
            }
            let mut this = [0u8; MAX_CONFIG];
            if self.bus.get_descriptor(&ep0, 2, index, &mut this[..total])? != total || !well_formed(&this[..total]) {
                return Err(Error::Transaction);
            }
            let preferred = drivers.prefer(vendor, product, &this[..total]);
            if chosen.is_none() || preferred {
                cfg = this;
                chosen = Some((head[5], total));
            }
            if preferred {
                break;
            }
        }
        let (value, total) = chosen.ok_or(Error::Transaction)?;
        let cfg = &cfg[..total];
        self.bus.control(&ep0, 0x00, 9, value as u16, 0, &mut [])?;

        let class = match dd[4] {
            0 => first_interface_class(cfg).unwrap_or(0),
            c => c,
        };
        let dev = Device { addr, speed, split, parent, vendor, product, revision, class, ep0 };
        self.devices[slot] = Some(dev);
        let indent = depth as usize * 2;
        bcm2710::uart::print_line(format_args!(
            "usb: {:indent$}{vendor:04x}:{product:04x} class {class:#04x} at address {addr} ({speed:?} speed)",
            ""
        ));
        if class == 9 {
            if depth >= MAX_DEPTH {
                bcm2710::uart::print_line(format_args!("usb: hub at address {addr} is too deep; its ports are left alone"));
                return Ok(());
            }
            let free = self.hubs.iter().position(|h| h.is_none());
            match free {
                Some(i) => self.hubs[i] = Some(hub::Hub::start(&mut self.bus, ep0, depth)?),
                None => bcm2710::uart::print_line(format_args!("usb: too many hubs; the one at {addr} is left alone")),
            }
            return Ok(());
        }
        if !drivers.attach(&mut self.bus, &dev, cfg) {
            bcm2710::uart::print_line(format_args!("usb: {vendor:04x}:{product:04x} at address {addr}: no driver here"));
        }
        Ok(())
    }

    /// Forget a device and everything below it (a hub's children).
    fn forget(&mut self, addr: u8, drivers: &mut dyn Drivers) {
        for d in self.devices.clone().iter().flatten() {
            if d.parent.map(|p| p.0) == Some(addr) {
                self.forget(d.addr, drivers);
            }
        }
        for h in self.hubs.iter_mut() {
            if h.is_some_and(|h| h.ep0.addr == addr) {
                *h = None;
            }
            if let Some(h) = h {
                h.orphan(addr);
            }
        }
        for d in self.devices.iter_mut() {
            if d.is_some_and(|d| d.addr == addr) {
                *d = None;
                drivers.detach(&mut self.bus, addr);
            }
        }
    }

    fn forget_all(&mut self, drivers: &mut dyn Drivers) {
        for d in self.devices.clone().iter().flatten() {
            drivers.detach(&mut self.bus, d.addr);
        }
        self.devices = [None; MAX_DEVICES];
        self.hubs = [None; MAX_HUBS];
    }
}

#[cfg(not(feature = "axge-only"))] impl Default for Host {
    fn default() -> Self {
        Self::new()
    }
}

/// Every descriptor in a configuration has a sane length, and interface
/// and endpoint descriptors are long enough for the fields drivers read.
pub fn well_formed(cfg: &[u8]) -> bool {
    let mut i = 0;
    while i < cfg.len() {
        let len = cfg[i] as usize;
        if len < 2 || i + len > cfg.len() {
            return false;
        }
        let ty = cfg[i + 1];
        if (ty == 4 && len < 9) || (ty == 5 && len < 7) {
            return false;
        }
        i += len;
    }
    true
}

/// The class of a configuration's first interface.
pub fn first_interface_class(cfg: &[u8]) -> Option<u8> {
    descriptors(cfg).find(|d| d[1] == 4).map(|d| d[5])
}

/// A well-formed configuration's descriptors, one slice each.
pub fn descriptors(cfg: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut i = 0;
    core::iter::from_fn(move || {
        let len = *cfg.get(i)? as usize;
        if len < 2 || i + len > cfg.len() {
            return None;
        }
        let d = &cfg[i..i + len];
        i += len;
        Some(d)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    // A hub's configuration: config, interface (class 9), one interrupt
    // endpoint.
    const HUB_CFG: [u8; 25] = [
        9, 2, 25, 0, 1, 1, 0, 0xe0, 0, //
        9, 4, 0, 0, 1, 9, 0, 0, 0, //
        7, 5, 0x81, 3, 1, 0, 12,
    ];

    #[test]
    fn a_configuration_is_walked_descriptor_by_descriptor() {
        assert!(well_formed(&HUB_CFG));
        assert_eq!(descriptors(&HUB_CFG).map(|d| d[1]).collect::<Vec<_>>(), [2, 4, 5]);
        assert_eq!(first_interface_class(&HUB_CFG), Some(9));
    }

    #[test]
    fn a_truncated_or_short_descriptor_is_refused() {
        assert!(!well_formed(&HUB_CFG[..24]));
        let mut short_interface = HUB_CFG;
        short_interface[9] = 5; // an interface descriptor of 5 bytes
        assert!(!well_formed(&short_interface));
        assert!(!well_formed(&[1, 2]));
    }
}

#[cfg(feature = "axge-async")]
pub mod axge_async;

#[cfg(feature = "usb-eth")]
pub mod rtl8152;
