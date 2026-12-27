//! Walking the USB tree behind the VL805: root ports, the VL805's own hub,
//! the devices on its ports. The sibling kernel's bring-up walk (bsp/pi400
//! usbhost.rs, which looked for the Pi 400's keyboard) cut into the steps
//! hv's network core needs to do it again later, one port at a time, when
//! something is plugged in or pulled out: [`walk`] at start, then
//! [`hub_port_status`], [`hub_port_reset`] and [`address`] per port.
//!
//! Why a hub: the VL805's USB 2 ports hang off a hub of its own (VIA
//! 2109:3431 on every Pi 4 and 400), so a device in one of the Pi 4's
//! USB-A sockets is root port, hub, port, device. A device straight on a
//! root port is handled one tier shorter; a hub behind the hub is
//! reported and not followed.
//!
//! Every step is one log line (`usb: ...`), so the first step that fails
//! on the board is the last line.
#![cfg_attr(any(feature = "usb-eth", feature = "usb-audio"), allow(unused_variables, unused_mut, dead_code, unused_braces, unreachable_code))]
use crate::usb::{self, Configuration, DeviceDescriptor, Speed, hub, req};
use crate::xhci::{self, DeviceSetup, Error, HubSetup, Xhci};
use crate::{Bus, Clock};
use core::fmt::Write;

/// How long a hub's port gets to finish its reset (USB 2.0 11.5.1.5:
/// 10-20 ms of reset; the hub reports it done).
const HUB_RESET_TIMEOUT_US: u64 = 500_000;
/// After a reset, before addressing (USB 2.0 9.2.6.2: 10 ms recovery).
pub const RESET_RECOVERY_US: u64 = 10_000;

/// A device addressed and read: enough to say what it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Addressed {
    pub slot: u8,
    pub address: u8,
    pub speed: Speed,
    pub descriptor: DeviceDescriptor,
    pub root_port: u8,
    /// The hub port it is on, if behind the hub.
    pub hub_port: Option<u8>, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] pub parent_slot: Option<u8>,
}

/// The hub, once configured.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hub {
    pub slot: u8,
    pub ports: u8,
    pub root_port: u8, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] pub parent_slot: Option<u8>, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] pub hub_port: Option<u8>, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] pub speed: Speed,
}

pub fn fail<W: Write>(log: &mut W, step: &str, e: Error) -> Error {
    match e {
        Error::Code(c) => {
            let _ = writeln!(log, "usb: FAILED {step}: completion code {c}");
        }
        e => {
            let _ = writeln!(log, "usb: FAILED {step}: {}", e.describe());
        }
    }
    e
}

/// Address a device on `root_port` (or on the hub's port, `parent` being
/// the hub's slot and port), read its device descriptor, fix endpoint
/// zero's packet size (4.3: the first eight bytes say what it is).
pub fn address<B: Bus, D: xhci::Dma, C: Clock, W: Write>(
    x: &mut Xhci<B, D, C>,
    log: &mut W,
    speed: Speed,
    root_port: u8,
    parent: Option<(u8, u8)>,
) -> Result<Addressed, Error> {
    let slot = x.enable_slot().map_err(|e| fail(log, "enable slot", e))?;
    match address_slot(x, log, slot, speed, root_port, parent) {
        Ok(a) => Ok(a),
        Err(e) => {
            // The slot would otherwise be lost to the driver's eight.
            let _ = x.disable_slot(slot);
            Err(e)
        }
    }
}

fn address_slot<B: Bus, D: xhci::Dma, C: Clock, W: Write>(
    x: &mut Xhci<B, D, C>,
    log: &mut W,
    slot: u8,
    speed: Speed,
    root_port: u8,
    parent: Option<(u8, u8)>,
) -> Result<Addressed, Error> {
    let route = parent.map_or(0, |(_, port)| port as u32 & 0xf); #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] let route = x.child_route(parent)?;
    let setup = DeviceSetup { route, speed, root_port, parent, mps0: speed.default_mps0() }; #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] let setup = DeviceSetup { parent: x.tt_parent(parent, speed), ..setup };
    let address = x.address_device(slot, &setup).map_err(|e| fail(log, "address device", e))?;
    let mut buf = [0u8; 18];
    let n = x.control(slot, usb::get_descriptor(req::DEVICE, 0, 8), &mut buf[..8]).map_err(|e| fail(log, "device descriptor (8 bytes)", e))?;
    let first = DeviceDescriptor::parse(&buf[..n])
        .ok_or(Error::Unsupported("not a device descriptor"))
        .map_err(|e| fail(log, "device descriptor (8 bytes)", e))?;
    let mps0 = speed.mps0_from_descriptor(first.mps0);
    if mps0 != setup.mps0 {
        x.set_mps0(slot, mps0).map_err(|e| fail(log, "evaluate context (packet size)", e))?;
    }
    let n = x.control(slot, usb::get_descriptor(req::DEVICE, 0, 18), &mut buf).map_err(|e| fail(log, "device descriptor", e))?;
    let descriptor = DeviceDescriptor::parse(&buf[..n])
        .ok_or(Error::Unsupported("short device descriptor"))
        .map_err(|e| fail(log, "device descriptor", e))?;
    let _ = writeln!(
        log,
        "usb: slot {slot}: device {:04x}:{:04x} class {} usb {:x}.{:02x}, {} speed, on root port {root_port}{}",
        descriptor.vendor,
        descriptor.product,
        descriptor.class,
        descriptor.usb >> 8,
        descriptor.usb & 0xff,
        speed.name(),
        match parent {
            Some((_, p)) => HubPort(p),
            None => HubPort(0),
        }
    );
    Ok(Addressed { slot, address, speed, descriptor, root_port, hub_port: parent.map(|p| p.1), #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] parent_slot: parent.map(|p| p.0) })
}

struct HubPort(u8);
impl core::fmt::Display for HubPort {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        if self.0 == 0 { Ok(()) } else { write!(f, ", hub port {}", self.0) }
    }
}

/// The whole configuration descriptor into `buf`: the header first for
/// its total length, then all of it.
pub fn configuration<B: Bus, D: xhci::Dma, C: Clock, W: Write>(
    x: &mut Xhci<B, D, C>,
    log: &mut W,
    slot: u8,
    buf: &mut [u8],
) -> Result<(Configuration, usize), Error> {
    let n = x.control(slot, usb::get_descriptor(req::CONFIGURATION, 0, 9), &mut buf[..9]).map_err(|e| fail(log, "configuration descriptor (9 bytes)", e))?;
    let c = Configuration::parse(&buf[..n])
        .ok_or(Error::Unsupported("not a configuration descriptor"))
        .map_err(|e| fail(log, "configuration descriptor (9 bytes)", e))?;
    let total = (c.total_length as usize).min(buf.len());
    let n = x.control(slot, usb::get_descriptor(req::CONFIGURATION, 0, total as u16), &mut buf[..total]).map_err(|e| fail(log, "configuration descriptor", e))?;
    Ok((c, n))
}

/// Read the whole configuration descriptor into `buf` and select that
/// configuration; what it says, and its length in `buf`.
pub fn configure_device<B: Bus, D: xhci::Dma, C: Clock, W: Write>(
    x: &mut Xhci<B, D, C>,
    log: &mut W,
    slot: u8,
    buf: &mut [u8],
) -> Result<(Configuration, usize), Error> {
    let (c, n) = configuration(x, log, slot, buf)?;
    x.control(slot, usb::set_configuration(c.value), &mut []).map_err(|e| fail(log, "set configuration", e))?;
    Ok((c, n))
}

/// A device that turned out to be a hub: configure it, tell the
/// controller it is one (4.3.9 and 6.2.2: before a device behind it can
/// be addressed), power its ports and wait for power good and the 100 ms a
/// device gets to signal its connection.
pub fn hub_start<B: Bus, D: xhci::Dma, C: Clock, W: Write>(x: &mut Xhci<B, D, C>, log: &mut W, d: &Addressed) -> Result<Hub, Error> {
    let mut buf = [0u8; 64];
    let (config, _) = configuration(x, log, d.slot, &mut buf)?;
    x.control(d.slot, usb::set_configuration(config.value), &mut buf[..0]).map_err(|e| fail(log, "hub set configuration", e))?;
    let descriptor_request = hub::get_descriptor(9); #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] let descriptor_request = if d.speed == Speed::Super { usb::Setup::new(0xa0, req::GET_DESCRIPTOR, 0x2a00, 0, 9) } else { descriptor_request }; let n = x.control(d.slot, descriptor_request, &mut buf[..9]).map_err(|e| fail(log, "hub descriptor", e))?;
    let desc = hub::Descriptor::parse(&buf[..n]).ok_or(Error::Unsupported("not a hub descriptor")).map_err(|e| fail(log, "hub descriptor", e))?;
    let _ = writeln!(
        log,
        "usb: hub on slot {}: {} ports, characteristics {:#06x} (TT think time code {}), power good after {} ms",
        d.slot,
        desc.ports,
        desc.characteristics,
        desc.tt_think_time(),
        desc.power_on_us() / 1000
    );
    x.configure(d.slot, None, Some(HubSetup { ports: desc.ports, tt_think_time: desc.tt_think_time(), multi_tt: false }))
        .map_err(|e| fail(log, "configure hub slot", e))?;
    for port in 1..=desc.ports {
        x.control(d.slot, hub::set_port_feature(port, hub::PORT_POWER), &mut []).map_err(|e| fail(log, "hub port power", e))?;
    }
    x.delay_us(desc.power_on_us() + 100_000);
    #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] if d.speed == Speed::Super { let depth = x.hub_depth(d.slot); x.control(d.slot, usb::Setup::new(0x20, 12, depth as u16, 0, 0), &mut [])?; } Ok(Hub { slot: d.slot, ports: desc.ports, root_port: d.root_port, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] parent_slot: d.parent_slot, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] hub_port: d.hub_port, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] speed: d.speed })
}

pub fn hub_port_status<B: Bus, D: xhci::Dma, C: Clock>(x: &mut Xhci<B, D, C>, h: &Hub, port: u8) -> Result<hub::PortStatus, Error> {
    let mut buf = [0u8; 4];
    let n = x.control(h.slot, hub::get_port_status(port), &mut buf)?;
    hub::PortStatus::parse(&buf[..n]).ok_or(Error::Unsupported("short port status"))
}

/// Acknowledge a connection change on a hub port.
pub fn hub_port_seen<B: Bus, D: xhci::Dma, C: Clock>(x: &mut Xhci<B, D, C>, h: &Hub, port: u8) -> Result<(), Error> {
    x.control(h.slot, hub::clear_port_feature(port, hub::C_PORT_CONNECTION), &mut []).map(|_| ())
}

/// Reset a connected hub port and wait for it to finish: the device's
/// speed, or None if the port did not enable.
#[allow(unused_braces)] // the braces hold a cfg-gated early return
pub fn hub_port_reset<B: Bus, D: xhci::Dma, C: Clock, W: Write>(x: &mut Xhci<B, D, C>, log: &mut W, h: &Hub, port: u8) -> Result<Option<Speed>, Error> {
    x.control(h.slot, hub::set_port_feature(port, hub::PORT_RESET), &mut []).map_err(|e| fail(log, "hub port reset", e))?;
    let t0 = x.micros();
    let st = loop {
        let st = hub_port_status(x, h, port).map_err(|e| fail(log, "hub port status after reset", e))?;
        if st.change & hub::CHANGE_RESET != 0 || (!st.in_reset() && st.enabled()) {
            break st;
        }
        if x.micros() - t0 > HUB_RESET_TIMEOUT_US {
            return Err(fail(log, "hub port reset", Error::Timeout("hub port reset never completed")));
        }
        x.delay_us(1000);
    };
    x.control(h.slot, hub::clear_port_feature(port, hub::C_PORT_RESET), &mut []).map_err(|e| fail(log, "hub clear reset change", e))?;
    if !st.enabled() {
        let _ = writeln!(log, "usb: hub port {port}: not enabled after reset (status {:#06x})", st.status);
        return Ok(None);
    }
    x.delay_us(RESET_RECOVERY_US);
    Ok(Some({ #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] if h.speed == Speed::Super { return Ok(Some(Speed::Super)); } st.speed() }))
}

/// A hub port with something on it: reset and addressed. None if the
/// port is empty or would not enable.
pub fn hub_port_device<B: Bus, D: xhci::Dma, C: Clock, W: Write>(x: &mut Xhci<B, D, C>, log: &mut W, h: &Hub, port: u8) -> Result<Option<Addressed>, Error> {
    let st = hub_port_status(x, h, port).map_err(|e| fail(log, "hub port status", e))?;
    if st.change & hub::CHANGE_CONNECTION != 0 {
        hub_port_seen(x, h, port).map_err(|e| fail(log, "hub clear connection change", e))?;
    }
    if !st.connected() {
        return Ok(None);
    }
    let Some(speed) = hub_port_reset(x, log, h, port)? else { return Ok(None) };
    address(x, log, speed, h.root_port, Some((h.slot, port))).map(Some)
}

/// The most devices [`walk`] leaves addressed for its caller.
pub const FOUND: usize = 4;

/// What [`walk`] found.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Walk {
    pub hub: Option<Hub>, #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] pub hubs: [Option<Hub>; xhci::SLOTS],
    /// The devices `want` accepted, left addressed (hv: the stream
    /// controller and a USB stick can both be in at once).
    pub found: [Option<Addressed>; FOUND],
}

impl Walk {
    /// The first device kept.
    pub fn first(&self) -> Option<Addressed> {
        self.found.iter().flatten().next().copied()
    }

    fn keep(&mut self, d: Addressed) -> bool {
        match self.found.iter_mut().find(|f| f.is_none()) {
            Some(f) => {
                *f = Some(d);
                true
            }
            None => false,
        }
    }
}

/// Root ports first, then each one with a device: reset, addressed,
/// read, followed into the hub if it is one. Devices `want` does not
/// accept are let go (their slots disabled), so the driver's eight slots
/// last; the hub is kept, for watching its ports afterwards.
///
/// USB 3 root ports too (hv's addition): a USB 3 stick in one of the Pi
/// 4's blue sockets connects there at SuperSpeed, not behind the hub. Its
/// port has trained the link already; the reset here is a hot reset,
/// which leaves it enabled, and gives every port one path.
pub fn walk<B: Bus, D: xhci::Dma, C: Clock, W: Write>(
    x: &mut Xhci<B, D, C>,
    log: &mut W,
    want: &impl Fn(&DeviceDescriptor) -> bool,
) -> Result<Walk, Error> {
    #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] return many::walk(x, log, want); let info = x.info();
    for port in 1..=info.max_ports {
        x.port_power(port);
    }
    let mut out = Walk::default();
    for port in 1..=info.max_ports {
        let sc = x.port_status(port);
        let connected = sc & xhci::reg::PORT_CONNECTED != 0;
        if !connected {
            continue;
        }
        let speed = match x.port_reset(port) {
            Ok(s) => s,
            Err(e) => {
                let _ = writeln!(log, "usb: root port {port}: reset failed ({}), PORTSC {:#010x}", e.describe(), x.port_status(port));
                continue;
            }
        };
        x.delay_us(RESET_RECOVERY_US);
        let Ok(d) = address(x, log, speed, port, None) else { continue };
        if d.descriptor.is_hub() {
            if out.hub.is_some() {
                let _ = writeln!(log, "usb: slot {}: a second hub on root port {port}; not followed", d.slot);
                let _ = x.disable_slot(d.slot);
                continue;
            }
            let h = hub_start(x, log, &d)?;
            out.hub = Some(h);
            for hp in 1..=h.ports {
                // One port's failure is that port's: the others are still
                // looked at (tree's lines say what failed).
                let Ok(Some(child)) = hub_port_device(x, log, &h, hp) else { continue };
                if !(want(&child.descriptor) && out.keep(child)) {
                    let _ = x.disable_slot(child.slot);
                }
            }
        } else if !(want(&d.descriptor) && out.keep(d)) {
            let _ = x.disable_slot(d.slot);
        }
    }
    Ok(out)
}

#[cfg(any(feature = "usb-eth", feature = "usb-audio"))]
#[path = "tree_many.rs"] mod many;
