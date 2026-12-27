//! AX88179 or RTL8152/8152B on the shared VL805. Only core 3 accesses this state.
use crate::{
    ctl,
    usb_ether::Frames,
    usb3::{Log, X},
};
use bcm2710_usb::{
    Error,
    axge::MAX_AGGREGATE,
    axge_async::{Adapter, Kind, Transport},
    eth::Link,
};
use bcm2711::uart::print_line;
use core::sync::atomic::{AtomicU32, Ordering};
use vl805::{
    tree::{self, Addressed},
    usb::{Configuration, Setup},
    xhci,
};
pub static ADDRESS: AtomicU32 = AtomicU32::new(0);
pub static MBPS: AtomicU32 = AtomicU32::new(0);
pub static CHIP: AtomicU32 = AtomicU32::new(0);
pub static GENERATION: AtomicU32 = AtomicU32::new(0);
static mut BUFFER: [u8; MAX_AGGREGATE] = [0; MAX_AGGREGATE];
static mut STATE: Option<Ethernet> = None;
static mut FRAMES: Frames = Frames::new();
struct Ethernet {
    dev: Addressed,
    driver: Adapter,
    input: u8,
    output: u8,
    since_tx: Option<u64>,
}
struct Pipes<'a> {
    x: &'a mut X,
    slot: u8,
    input: u8,
    output: u8,
}
fn error(e: xhci::Error) -> Error {
    match e {
        xhci::Error::Stall => Error::Stall,
        xhci::Error::Timeout(_) => Error::Timeout,
        _ => Error::Transaction,
    }
}
impl Transport for Pipes<'_> {
    fn control_start(&mut self, k: u8, r: u8, v: u16, i: u16, d: &[u8]) -> Result<(), Error> {
        self.x
            .control_start(self.slot, Setup::new(k, r, v, i, d.len() as u16), d)
            .map_err(error)
    }
    fn control_poll(&mut self, d: &mut [u8]) -> Option<Result<usize, Error>> {
        self.x.control_poll(self.slot, d).map(|r| r.map_err(error))
    }
    fn in_start(&mut self, len: usize) -> Result<(), Error> {
        self.x
            .bulk_in_start(self.slot, self.input, len)
            .map_err(error)
    }
    fn in_poll(&mut self, d: &mut [u8]) -> Option<Result<usize, Error>> {
        self.x
            .bulk_poll(self.slot, self.input, d)
            .map(|r| r.map_err(error))
    }
    fn out_start(&mut self, d: &[u8]) -> Result<(), Error> {
        self.x.bulk_start(self.slot, self.output, d).map_err(error)
    }
    fn out_poll(&mut self) -> Option<Result<usize, Error>> {
        self.x
            .bulk_poll(self.slot, self.output, &mut [])
            .map(|r| r.map_err(error))
    }
}
/// Claim before the class-based stick probe, including vendor-class rebadges.
pub(crate) fn claim(x: &mut X, d: Addressed) -> bool {
    let Some(kind) = Kind::claims(d.descriptor.vendor, d.descriptor.product) else {
        return false;
    };
    let state = unsafe { &mut *(&raw mut STATE) };
    if state.is_some() {
        #[cfg(not(feature = "usb-audio"))] let _ = x.disable_slot(d.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(d.slot);
        return true;
    }
    let result = (|| {
        let mut cfg = [0; 512];
        let (_, n) = tree::configure_device(x, &mut Log::new(), d.slot, &mut cfg)?;
        let i = Configuration::interfaces(&cfg[..n])
            .find(|i| i.number == 0)
            .ok_or(xhci::Error::Unsupported("USB Ethernet interface 0"))?;
        let bi = i
            .bulk_in
            .ok_or(xhci::Error::Unsupported("USB Ethernet bulk IN"))?;
        let bo = i
            .bulk_out
            .ok_or(xhci::Error::Unsupported("USB Ethernet bulk OUT"))?;
        let input = x.configure_bulk(d.slot, bi.number, true, bi.mps, bi.burst)?;
        let output = x.configure_bulk(d.slot, bo.number, false, bo.mps, bo.burst)?;
        let serial = bcm2711::mbox::call(0x0001_0004, [0, 0, 0])
            .map_or(0, |v| v[0] as u64 | (v[1] as u64) << 32);
        // bcdDevice selects the same compatibility request as on the Zero.
        let mut descriptor = [0u8; 18];
        let n = x.control(
            d.slot,
            vl805::usb::get_descriptor(vl805::usb::req::DEVICE, 0, 18),
            &mut descriptor,
        )?;
        if n != 18 {
            return Err(xhci::Error::Unsupported("short USB Ethernet descriptor"));
        }
        let compatibility =
            kind == Kind::Ax88179 && u16::from_le_bytes([descriptor[12], descriptor[13]]) >= 0x200;
        let driver = Adapter::selected(
            kind,
            compatibility,
            d.speed == vl805::usb::Speed::Full,
            serial,
            d.address,
            bo.mps,
            unsafe { &mut *(&raw mut BUFFER) },
        );
        Ok(Ethernet {
            dev: d,
            driver,
            input,
            output,
            since_tx: None,
        })
    })();
    match result {
        Ok(e) => {
            *state = Some(e);
            GENERATION.fetch_add(1, Ordering::Relaxed);
        }
        Err(e) => {
            #[cfg(not(feature = "usb-audio"))] let _ = x.disable_slot(d.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(d.slot);
            print_line(format_args!(
                "net: USB Ethernet setup failed: {}; replug to retry",
                e.describe()
            ));
        }
    }
    true
}
/// Cross-core diagnostics use an atomic identity, never core 3's state.
pub(crate) fn chip() -> &'static str {
    match CHIP.load(Ordering::Relaxed) {
        1 => "AX88179",
        2 => "AX88178A",
        3 => "RTL8152",
        4 => "RTL8152B",
        _ => "none",
    }
}
pub(crate) fn mac() -> Option<[u8; 6]> {
    unsafe {
        let d = &(*(&raw const STATE)).as_ref()?.driver;
        (!d.derived_mac).then_some(d.mac).flatten()
    }
}
pub(crate) fn configure(up: Option<bool>, speed: Option<u16>) -> Result<(), &'static str> {
    let e = unsafe { &mut *(&raw mut STATE) }.as_mut().ok_or("radio adapter absent")?;
    let mut c = e.driver.link_config();
    if let Some(up) = up { c.up = up; }
    if let Some(speed) = speed { c.speed = speed; }
    e.driver.configure_link(c).map_err(|_| "unsupported radio speed")?;
    MBPS.store(0, Ordering::Relaxed);
    frames().clear();
    Ok(())
}
/// Exclusive, short-lived access; callers never retain this across a USB step.
pub(crate) fn frames() -> &'static mut Frames {
    unsafe { &mut *(&raw mut FRAMES) }
}
pub(crate) fn location() -> Option<Addressed> {
    unsafe { (*(&raw const STATE)).as_ref().map(|s| s.dev) }
}
pub(crate) fn gone(x: &mut X) {
    detach(x, "unplugged");
}
fn detach(x: &mut X, why: &str) { #[cfg(feature = "usb-audio")] let _ = &x;
    let state = unsafe { &mut *(&raw mut STATE) };
    if let Some(e) = state.take() {
        let mbps = MBPS.swap(0, Ordering::Relaxed);
        // Disable Slot stops all DMA before the aggregate storage is reused.
        #[cfg(not(feature = "usb-audio"))] if x.disable_slot(e.dev.slot).is_err() {
            crate::usb3::quiesce();
        }
        #[cfg(feature = "usb-audio")] crate::usb_audio3::release(e.dev.slot); let _ = e.driver.into_buffer();
        ADDRESS.store(0, Ordering::Relaxed);
        CHIP.store(0, Ordering::Relaxed);
        GENERATION.fetch_add(1, Ordering::Relaxed);
        frames().clear();
        clear_note();
        print_line(format_args!("net: USB Ethernet {why} ({mbps} Mb/s)"));
    }
}
pub(crate) fn clear_note() {
    unsafe {
        core::ptr::write_bytes(ctl::USB_NOTE as *mut u8, 0, 24);
    }
    hv_core::arch::dc_civac_range(ctl::USB_NOTE as u64, 24);
}
pub(crate) fn step(x: &mut X, now: u64) {
    let Some(e) = (unsafe { &mut *(&raw mut STATE) }).as_mut() else {
        return;
    };
    let before = e.driver.link;
    let mut p = Pipes {
        x,
        slot: e.dev.slot,
        input: e.input,
        output: e.output,
    };
    let result = (|| {
        e.driver.step(&mut p, now)?;
        CHIP.store(
            match e.driver.chip() {
                "AX88179" => 1,
                "AX88178A" => 2,
                "RTL8152" => 3,
                "RTL8152B" => 4,
                _ => 0,
            },
            Ordering::Relaxed,
        );
        let linked = e.driver.link_config().up && matches!(e.driver.link, Link::Up { .. });
        frames().linked = linked;
        MBPS.store(if linked { match e.driver.link { Link::Up { mbps, .. } => mbps as u32, _ => 0 } } else { 0 }, Ordering::Relaxed);
        if e.driver.link != before {
            match e.driver.link {
                Link::Up { mbps, full, .. } => {
                    MBPS.store(mbps as u32, Ordering::Relaxed);
                    let m = e.driver.mac.unwrap();
                    print_line(format_args!(
                        "net: USB Ethernet {} link up, {mbps} Mb/s {} duplex, mac {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                        e.driver.chip(),
                        if full { "full" } else { "half" },
                        m[0],
                        m[1],
                        m[2],
                        m[3],
                        m[4],
                        m[5]
                    ));
                }
                _ => {
                    MBPS.store(0, Ordering::Relaxed);
                    print_line(format_args!("net: USB Ethernet link down (0 Mb/s)"));
                }
            }
        }
        let mut frame = [0; 2048];
        // Bounded work per pass, with backpressure to the USB aggregate.
        for _ in 0..4 {
            if !frames().rx_room() {
                break;
            }
            let Some(n) = e.driver.recv(&mut p, &mut frame)? else {
                break;
            };
            frames().received(&frame[..n]);
        }
        if e.driver.can_send() {
            e.since_tx = None;
            if let Some(n) = frames().outgoing(&mut frame) {
                e.driver.send(&mut p, &frame[..n])?;
                e.since_tx = Some(now);
            }
        }
        if e.since_tx.is_some_and(|at| now - at >= 2_000_000) {
            return Err(Error::Timeout);
        }
        Ok(())
    })();
    if result == Err(Error::NoDevice) {
        print_line(format_args!(
            "net: Realtek chip version {:#06x} is not an RTL8152: no driver",
            e.driver.chip_version().unwrap_or(0)
        ));
    }
    if result.is_err() {
        detach(x, "transfer failed; replug to retry");
    }
}
