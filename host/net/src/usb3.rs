//! USB on the network core of the Pi 4 and Pi 400 (the `usb` feature),
//! for two devices: the Ajazz AKP03E stream controller, whose keys and
//! knobs work the radio (input::deck) and whose six key screens show what
//! each key does (akp03e); and a USB stick of firmware files (stick.rs),
//! read and never written, whose update files become the radio's SD card
//! and whose raw images the picker loads.
//!
//! **Where and how.** Core 3, polled, no interrupts, beside GENET, the
//! Wi-Fi and the touchscreen in genet3.rs's loop, as the task asked: core
//! 0 runs the radio and never waits on USB; core 3 already does
//! everything that is I/O and not the radio. The controller is the VL805
//! behind PCIe (host/xhci, `vl805`, from the sibling kernel's Pi 400 bring-up).
//!
//! **What blocks, and for how long.** The bring-up is one blocking call,
//! as the Wi-Fi's is: the PCIe link (PERST# held 100 ms), the VL805's
//! firmware loaded by the VideoCore if the board needs that (up to a
//! second), the xHCI reset, and the walk to the hub (its ports powered:
//! about 200 ms). Enumerating the stream controller when it is plugged in
//! is a few dozen control transfers, some milliseconds. Watching the
//! hub's ports is four control transfers every [`WATCH_US`]. GENET keeps
//! receiving into its 256 buffers meanwhile and TCP covers any pause; the
//! radio does not notice. Everything else - the controller's reports in,
//! the pictures out - is a transfer queued and its completion looked for
//! on a later pass, never waited on.
//!
//! **Failure is one line.** A bring-up that fails says so and USB stays
//! off for this run; a stream controller that stops answering is let go
//! and found again when the hub says it is back. Nothing here stops the
//! network or the radio.
//!
//! **The VL805's firmware** (the task's question): on newer Pi 4s
//! (and every Pi 400) the VL805 has no EEPROM and the VideoCore loads its
//! firmware after each PCIe reset when asked by the property tag
//! NOTIFY_XHCI_RESET (0x00030058, the device's PCI address as its one
//! word); older boards load it themselves. As the sibling kernel does, config
//! register 0x50 decides: it reads non-zero once firmware is in, and the
//! tag is sent only when it is not.
#![cfg_attr(feature = "usb-eth", allow(unused_variables, unused_mut, dead_code, unused_braces, unreachable_code))]
use crate::ctl;
use akp03e::{Out, Turn};
use bcm2711::uart::print_line;
use core::fmt::Write;
use core::sync::atomic::Ordering;
use input::deck::{self, Deck};
use vl805::tree::{self, Addressed, Hub};
use vl805::usb::{self, Configuration, DeviceDescriptor};
use vl805::msc::{self, Bot};
use vl805::xhci::{self, EndpointSetup, Error, Memory, Xhci};
use crate::stick;
use vl805::{Bus, Clock, pcie};

pub(crate) struct Mmio;
impl Bus for Mmio {
    fn read(&self, addr: usize) -> u32 {
        unsafe { core::ptr::read_volatile(addr as *const u32) }
    }
    fn write(&self, addr: usize, value: u32) {
        unsafe { core::ptr::write_volatile(addr as *mut u32, value) }
    }
}

pub(crate) struct Ticks;
impl Clock for Ticks {
    fn micros(&self) -> u64 {
        bcm2711::micros()
    }
}

/// The controller reads and writes RAM past the A72's caches (the Pi's
/// PCIe is not coherent): clean what we wrote, and clean-and-invalidate
/// before reading what it wrote (never a bare invalidate, which could
/// drop a line of ours that shares nothing with it but has not gone out).
// dc_civac_range uses CTR_EL0's line size, DC CIVAC to PoC and DSB SY.
// MEM is identity-mapped Normal WB/inner-shareable ARM RAM, not the GPU
// arena. IsoMemory aligns every 1 KiB packet independently; each OUT is
// cleaned before its TRB is published, including on every subsequent lap.
pub(crate) struct Caches;
impl xhci::Dma for Caches {
    fn clean(&self, addr: usize, len: usize) {
        hv_core::arch::dc_civac_range(addr as u64, len as u64);
    }
    fn invalidate(&self, addr: usize, len: usize) {
        hv_core::arch::dc_civac_range(addr as u64, len as u64);
    }
}

static MMIO: Mmio = Mmio;
static TICKS: Ticks = Ticks;
static CACHES: Caches = Caches;
/// What the controller shares with us: rings, contexts, buffers. In
/// .bss, below 1 GB, inside the root complex's inbound window.
static mut MEM: Memory = Memory::new();
/// The pictures for the keys and the state that sends them (36 KB).
static mut OUT: Out = Out::new();
/// The keys' page for the run (0-2) is input::deck::PAGE: a replugged
/// controller comes back on it, and core 0 reads that page's lit keys.
use input::deck::PAGE;

pub(crate) type X = Xhci<'static, Mmio, Caches, Ticks>;

/// When the bring-up starts, after core 3's: GENET's link and the first
/// DHCP exchange go first.
const START_AFTER_US: u64 = 2_000_000;
/// How often the hub's ports are looked at for a plug or an unplug.
const WATCH_US: u64 = 250_000;
/// The property tag that has the VideoCore load the VL805's firmware.
const NOTIFY_XHCI_RESET: u32 = 0x0003_0058;
/// Input reports are 512 bytes (the sibling kernel's driver; Flex's captures).
const IN_REPORT: usize = 512;
/// Errors in a row on the input endpoint before the device is taken to
/// be gone (the hub's port is looked at anyway).
const MAX_ERRORS: u32 = 8;

/// The key faces' font, from hv (its Terminus): a glyph's row as bits,
/// and the cell's width and height. Set before core 3 starts.
static mut FONT: Option<(fn(u8, usize) -> u16, usize, usize)> = None;

/// Hand the driver hv's font for the key labels. Call before `start`.
pub fn font(row: fn(u8, usize) -> u16, w: usize, h: usize) {
    unsafe { FONT = Some((row, w, h)) };
}

/// The radio whose table the keys follow (radios' NAME). Set before
/// core 3 starts.
static mut RADIO: &str = "";

pub fn radio(name: &'static str) {
    unsafe { RADIO = name };
}

/// Stop the controller's DMA and hold the VL805 in reset: before the
/// board resets under it, so the next program's RAM is never written by
/// a transfer still queued here. Two register writes; any core.
pub fn quiesce() {
    let op = OPERATIONAL.swap(0, Ordering::Relaxed);
    if op != 0 {
        let v = MMIO.read(op + xhci::reg::USBCMD);
        MMIO.write(op + xhci::reg::USBCMD, v & !xhci::reg::CMD_RUN);
    }
    if PCIE_UP.swap(false, Ordering::Relaxed) {
        pcie::hold_in_reset(&MMIO);
    }
}

static OPERATIONAL: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static PCIE_UP: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// tree.rs's lines onto the UART (and so `read log`): `writeln!` hands
/// over a line in pieces, so they are gathered up to each newline.
pub(crate) struct Log {
    line: [u8; 160],
    len: usize,
}
impl Log {
    pub(crate) const fn new() -> Log {
        Log { line: [0; 160], len: 0 }
    }
}
impl Write for Log {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &b in s.as_bytes() {
            if b == b'\n' {
                print_line(format_args!("{}", core::str::from_utf8(&self.line[..self.len]).unwrap_or("?")));
                self.len = 0;
            } else if self.len < self.line.len() {
                self.line[self.len] = b;
                self.len += 1;
            }
        }
        Ok(())
    }
}

/// The stream controller, once configured.
struct Stream {
    dev: Addressed,
    interface: u8,
    in_dci: u8,
    /// None: pictures go by SET_REPORT on endpoint 0 instead.
    out_dci: Option<u8>,
    out_busy: bool,
    errors: u32,
    deck: Deck,
    turn: u8,
    /// What each face was last drawn as: page, and on or off (None: an
    /// unknown state, or not an on/off key).
    shown: [Option<(u8, Option<deck::Lit>)>; 6],
    light: u8,
    reports: u32,
}

enum Phase {
    Waiting { at: u64 },
    Off,
    Up { x: X, hub: Option<Hub>, stream: Option<Stream>, stick: Option<Stick>, next_watch: u64 },
}

pub struct Usb {
    phase: Phase,
    buf: [u8; xhci::REPORT_BYTES],
}

impl Usb {
    pub fn new(now: u64) -> Usb {
        Usb { phase: Phase::Waiting { at: now + START_AFTER_US }, buf: [0; xhci::REPORT_BYTES] }
    }

    /// Settings are on this device, so cooperative enumeration must finish
    /// before the network/settings initialization can run. Never publish a
    /// discovery-in-progress as an unplug. The loader's trial watchdog remains
    /// bounded by this deadline, even for a missing stick or a broken hub.
    pub fn start_boot_medium(&mut self) {
        let deadline = bcm2711::micros() + 30_000_000;
        if let Phase::Waiting { at } = &mut self.phase { *at = bcm2711::micros(); }
        loop {
            self.step(bcm2711::micros());
            self.publish_boot_device();
            if (unsafe { BOOT_ENDPOINT }).is_some() { return; }
            if matches!(self.phase, Phase::Off) || bcm2711::micros() >= deadline { break; }
            bcm2711::watchdog::arm(15);
            bcm2711::delay_us(1000);
        }
        BOOT_FAILED.store(true, Ordering::Relaxed);
        print_line(format_args!("card: USB boot stick not found; SD untouched; swap sticks and reboot"));
    }

    /// One pass of core 3's loop.
    pub fn step(&mut self, now: u64) {
        // No card borrow may survive across USB polling or a hot-unplug.
        unsafe { BOOT_ENDPOINT=None; }
        if let Phase::Waiting { at } = self.phase {
            if now >= at {
                self.phase = match bring_up() {
                    Ok((x, hub, stream, stick)) => Phase::Up { x, hub, stream, stick, next_watch: now + WATCH_US },
                    Err(e) => {
                        print_line(format_args!("usb: {e}; USB is off for this run, everything else carries on"));
                        Phase::Off
                    }
                };
            }
            return;
        }
        match &mut self.phase {
            Phase::Waiting { .. } | Phase::Off => {}
            Phase::Up { x, hub, stream, stick, next_watch } => { #[cfg(feature="usb-key")] crate::usb_key3::step(x, now); #[cfg(feature = "usb-eth")] crate::usbeth3::step(x, now); #[cfg(feature = "usb-audio")] audio_step(x, stream, stick); #[cfg(feature="usb-gps")] crate::usb_gps3::step(x, now); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] gps_discovery_step(x, stream, stick);
                if let Some(s) = stream.as_mut() {
                    if !s.pump(x, &mut self.buf, now) {
                        let s = stream.take().unwrap();
                        #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(s.dev.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(s.dev.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,s.dev.slot);
                        detach(s, "it stopped answering");
                    }
                }
                if now >= *next_watch && !cfg!(any(feature = "usb-audio",feature="usb-gps")) {
                    *next_watch = now + WATCH_US;
                    #[cfg(feature = "usb-eth")] hubs::watch(x, stream, stick); #[cfg(not(feature = "usb-eth"))] if let Some(h) = hub {
                        watch(x, h, stream, stick);
                    }
                    #[cfg(not(feature = "usb-eth"))] watch_roots(x, stream, stick);
                }
                #[cfg(feature = "stick-install")] if !boot_usb() {install_step(x, stick);} if let Some(s) = stick.as_mut().filter(|s|!s.boot) {
                    s.work(x, now);
                }
                if let Some((radio, item)) = crate::radios::take_job(crate::radios::JOB_LOAD) {
                    match stick.as_mut() {
                        Some(s) if s.read => s.load(x, radio, item),
                        _ => crate::radios::job_done(format_args!("Not loaded: the USB stick has gone")),
                    }
                }
            }
        }
    }
    /// Called after step, on core 3, with Usb kept in place by the main loop.
    /// Generic firmware sticks remain read-only; only this boot identity is
    /// eligible for the separate Card<BootRaw> capability.
    pub fn publish_boot_device(&mut self) {
        if let Phase::Up{x,stick:Some(s),..}=&mut self.phase {
            if s.boot { unsafe {BOOT_ENDPOINT=Some(BootEndpoint{x:x as *mut X,bot:&mut s.bot,e:s.e});}
                if let Some(c)=unsafe{(&mut *(&raw mut BOOT_CARD)).as_mut()}{if c.locked()&&!c.checked_after_error(){c.mark_checked_after_error();let _=crate::cardcheck::command(c);}}
                return;
            }
        }
        if boot_usb() && (unsafe { BOOT_ENDPOINT }).is_some() {
            unsafe { BOOT_ENDPOINT = None; }
            BOOT_FAILED.store(true,Ordering::Relaxed);
        }
    }
}

/// PCIe, the VL805's firmware, the xHCI, the walk.
fn bring_up() -> Result<(X, Option<Hub>, Option<Stream>, Option<Stick>), &'static str> {
    let t0 = bcm2711::micros();
    let link = pcie::bring_up(&MMIO, &TICKS).inspect_err(|e| {
        print_line(format_args!("usb: {e} (PCIE_STATUS {:#010x})", MMIO.read(pcie::BASE + pcie::PCIE_STATUS)));
    })?;
    PCIE_UP.store(true, Ordering::Relaxed);
    print_line(format_args!(
        "usb: pcie revision {:#x}, link up in {} ms ({} x{})",
        link.revision,
        (bcm2711::micros() - t0) / 1000,
        match link.speed {
            1 => "2.5 GT/s",
            2 => "5 GT/s",
            _ => "?",
        },
        link.width
    ));
    let dev = pcie::enumerate(&MMIO, bcm2711::memmap::PCIE_WINDOW_VA)?;
    print_line(format_args!(
        "usb: {:04x}:{:04x} class {:06x}{} on bus 1, registers at {:#x} (EL2 {:#x})",
        dev.vendor,
        dev.device,
        dev.class,
        if (dev.vendor, dev.device) == (0x1106, 0x3483) { " (VIA VL805)" } else { " (not the VL805!)" },
        bcm2711::memmap::PCIE_WINDOW_PA,
        dev.mmio
    ));
    match pcie::vl805_firmware(&MMIO, dev.bdf) {
        Some(rev) => print_line(format_args!("usb: vl805 firmware already loaded, revision {rev:#x}")),
        None => {
            let addr = dev.bdf.index();
            let mut m = [32u32, 0, NOTIFY_XHCI_RESET, 4, 4, addr, 0, 0];
            let answered = bcm2711::mbox::message(&mut m).is_some();
            let t1 = bcm2711::micros();
            let mut rev = None;
            while rev.is_none() && bcm2711::micros() - t1 < 1_000_000 {
                bcm2711::delay_us(1000);
                rev = pcie::vl805_firmware(&MMIO, dev.bdf);
            }
            match rev {
                Some(r) => print_line(format_args!(
                    "usb: vl805 firmware loaded by the VideoCore in {} ms, revision {r:#x}{}",
                    (bcm2711::micros() - t1) / 1000,
                    if answered { "" } else { " (the mailbox did not answer the notify)" }
                )),
                None => return Err("the VL805's firmware did not load (register 0x50 still 0 a second after NOTIFY_XHCI_RESET)"),
            }
        }
    }
    #[allow(static_mut_refs)]
    let mem = unsafe { &mut MEM };
    let mut x = Xhci::new(&MMIO, &CACHES, &TICKS, dev.mmio, mem).map_err(|e| e.describe())?;
    let i = x.start().map_err(|e| e.describe())?;
    OPERATIONAL.store(dev.mmio + (MMIO.read(dev.mmio) & 0xff) as usize, Ordering::Relaxed);
    print_line(format_args!(
        "usb: xhci {:x}.{:02x}: {} slots, {} ports (usb2 {}+{}, usb3 {}+{}), {}-byte contexts, {} scratchpads",
        i.version >> 8,
        i.version & 0xff,
        i.max_slots,
        i.max_ports,
        i.usb2_ports.0,
        i.usb2_ports.1,
        i.usb3_ports.0,
        i.usb3_ports.1,
        if i.context64 { 64 } else { 32 },
        i.scratchpads
    ));
    let w = { #[cfg(any(feature = "usb-audio",feature="usb-gps"))] { tree::Walk::default() } #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] { tree::walk(&mut x, &mut Log::new(), &worth_a_look).map_err(|e| e.describe())? } }; #[cfg(feature = "usb-eth")] hubs::remember(&w);
    let (mut stream, mut stick) = (None, None);
    for d in w.found.into_iter().flatten() {
        take(&mut x, d, &mut stream, &mut stick);
    }
    print_line(format_args!(
        "usb: up in {} ms; {}{}",
        (bcm2711::micros() - t0) / 1000,
        match w.hub {
            Some(_) => "watching the hub's ports",
            None => if cfg!(feature = "usb-audio") { "cooperative USB port discovery" } else { "no hub, so no plugging in later" },
        },
        if stream.is_some() { "; the stream controller is in use" } else { "; no stream controller yet" }
    ));
    if stream.is_none() {
        ctl::DECK_STATE.set(b"none");
    }
    if stick.is_none() {
        print_line(format_args!("usb: no USB stick yet"));
    }
    Ok((x, w.hub, stream, stick))
}

fn is_stream(d: &DeviceDescriptor) -> bool {
    (d.vendor, d.product) == (akp03e::VENDOR, akp03e::PRODUCT)
}

/// Devices kept addressed by the walk: the stream controller, and any
/// whose class is in its interfaces (0) or is mass storage (8), which
/// [`take`] then looks inside.
fn worth_a_look(d: &DeviceDescriptor) -> bool {
    is_stream(d) || d.class == 0 || d.class == 8 || cfg!(feature="usb-key") && matches!(d.class, 2 | 3 | 0xef) || { #[cfg(feature = "usb-eth")] { bcm2710_usb::axge_async::Kind::claims(d.vendor, d.product).is_some() } #[cfg(not(feature = "usb-eth"))] { false } }
}

/// An addressed device: the stream controller, a stick, or let go.
fn take(x: &mut X, d: Addressed, stream: &mut Option<Stream>, stick: &mut Option<Stick>) {
    #[cfg(feature="usb-key")] if unsafe { RADIO == "ic7300" } && crate::usb_key3::claim(x, d) { return; }
    #[cfg(feature = "usb-eth")] if crate::usbeth3::claim(x, d) { return; } #[cfg(feature="usb-gps")] if crate::usb_gps3::claim(x,d) {return;} if is_stream(&d.descriptor) {
        if stream.is_none() {
            *stream = attach(x, d);
        } else {
            #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(d.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(d.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,d.slot);
        }
        return;
    }
    if stick.is_none() {
        match Stick::attach(x, d) {
            Ok(Some(s)) => {
                *stick = Some(s);
                return;
            }
            Ok(None) => print_line(format_args!(
                "usb: slot {}: {:04x}:{:04x} is neither a stream controller nor a USB stick; left alone",
                d.slot, d.descriptor.vendor, d.descriptor.product
            )),
            Err(e) => print_line(format_args!("usb: slot {}: the USB stick was not set up ({e}); unplug it and plug it in again to retry", d.slot)),
        }
    } else {
        print_line(format_args!("usb: slot {}: a second USB stick; only the first is read", d.slot));
    }
    #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(d.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(d.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,d.slot);
}

/// Look at each hub port: a stream controller or a stick plugged in is
/// taken; one in use pulled out is let go.
fn watch(x: &mut X, h: &Hub, stream: &mut Option<Stream>, stick: &mut Option<Stick>) {
    for port in 1..=h.ports {
        let st = match tree::hub_port_status(x, h, port) {
            Ok(st) => st,
            Err(e) => {
                print_line(format_args!("usb: hub port {port}: status not read ({})", e.describe()));
                return;
            }
        };
        let changed = st.change & usb::hub::CHANGE_CONNECTION != 0; #[cfg(feature = "usb-eth")] if crate::usbeth3::location().is_some_and(|d| d.root_port == h.root_port && d.hub_port == Some(port)) && (changed || !st.connected()) { crate::usbeth3::gone(x); }
        let ours = stream.as_ref().is_some_and(|s| s.dev.hub_port == Some(port));
        if ours && (changed || !st.connected()) {
            let s = stream.take().unwrap();
            #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(s.dev.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(s.dev.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,s.dev.slot);
            detach(s, "unplugged");
        }
        if stick.as_ref().is_some_and(|s| s.dev.hub_port == Some(port)) && (changed || !st.connected()) {
            let s = stick.take().unwrap();
            #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(s.dev.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(s.dev.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,s.dev.slot);
            s.gone("unplugged");
        }
        if !changed {
            continue;
        }
        if !st.connected() {
            let _ = tree::hub_port_seen(x, h, port);
            continue;
        }
        if stream.is_some() && stick.is_some() && !cfg!(feature = "usb-eth") {
            // A third device while both are in use: acknowledged, not
            // looked at.
            let _ = tree::hub_port_seen(x, h, port);
            continue;
        }
        match tree::hub_port_device(x, &mut Log::new(), h, port) {
            Ok(Some(d)) if worth_a_look(&d.descriptor) => take(x, d, stream, stick),
            Ok(Some(d)) => {
                print_line(format_args!("usb: hub port {port}: {:04x}:{:04x} (class {}) is not one hv drives; left alone", d.descriptor.vendor, d.descriptor.product, d.descriptor.class));
                #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(d.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(d.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,d.slot);
            }
            Ok(None) => {}
            Err(_) => {} // tree.rs said what failed
        }
    }
}

/// Configure the stream controller: its HID interface, its report
/// descriptor's output length, its endpoints; wake it and draw its keys.
fn attach(x: &mut X, d: Addressed) -> Option<Stream> {
    let r = (|| -> Result<Stream, Error> {
        let mut buf = [0u8; 512];
        let (_, n) = tree::configure_device(x, &mut Log::new(), d.slot, &mut buf)?;
        let Some(i) = Configuration::interfaces(&buf[..n]).find(|i| i.class == 3 && i.interrupt_in.is_some()) else {
            print_line(format_args!("usb: slot {}: the stream controller has no HID interface with an input endpoint", d.slot));
            return Err(Error::Unsupported("no HID interface"));
        };
        let mut rd = [0u8; 512];
        let len = (i.hid_report_length as usize).min(rd.len());
        let report = match x.control(d.slot, usb::hid_report_descriptor(i.number, len as u16), &mut rd[..len]) {
            Ok(n) => akp03e::output_report_bytes(&rd[..n]),
            Err(e) => {
                if e == Error::Stall {
                    let _ = x.recover_ep0(d.slot);
                }
                None
            }
        };
        let report_len = report.unwrap_or(akp03e::DEFAULT_REPORT).min(akp03e::MAX_REPORT);
        let inp = i.interrupt_in.unwrap();
        let in_dci = x.configure(d.slot, Some(EndpointSetup { number: inp.number, input: true, mps: inp.mps, interval: xhci::interval_field(d.speed, inp.interval) }), None)?;
        let out_dci = match i.interrupt_out {
            Some(o) => Some(x.configure(d.slot, Some(EndpointSetup { number: o.number, input: false, mps: o.mps, interval: xhci::interval_field(d.speed, o.interval) }), None)?),
            None => None,
        };
        print_line(format_args!(
            "usb: Ajazz AKP03E stream controller {:04x}:{:04x} on slot {}, interface {}: input endpoint {} ({} bytes a packet), {}, output reports of {} bytes{}",
            d.descriptor.vendor,
            d.descriptor.product,
            d.slot,
            i.number,
            inp.number,
            inp.mps,
            match i.interrupt_out {
                Some(o) => Pick::Out(o.number, o.mps),
                None => Pick::SetReport,
            },
            report_len,
            if report.is_some() { " (its report descriptor's)" } else { " (guessed: the report descriptor named none)" }
        ));
        let mapping = deck::for_radio(unsafe { RADIO }).unwrap_or(&deck::IC7300);
        if deck::for_radio(unsafe { RADIO }).is_none() {
            print_line(format_args!("usb: no stream controller table for {}; the IC-7300's is used", unsafe { RADIO }));
        }
        #[allow(static_mut_refs)]
        let out = unsafe { &mut OUT };
        out.attach(report_len);
        // The run's page, kept across an unplug (23 Nov).
        let mut s = Stream { dev: d, interface: i.number, in_dci, out_dci, out_busy: false, errors: 0, deck: Deck::new(mapping), turn: 255, shown: [None; 6], light: 255, reports: 0 };
        s.deck.set_page(PAGE.load(Ordering::Relaxed));
        s.settings(out);
        Ok(s)
    })();
    match r {
        Ok(s) => {
            deck::CONNECTED.store(true, Ordering::Release);
            ctl::DECK_STATE.set(b"connected");
            Some(s)
        }
        Err(e) => {
            print_line(format_args!("usb: the stream controller on slot {} was not set up ({}); unplug it and plug it in again to retry", d.slot, e.describe()));
            #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(d.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(d.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,d.slot);
            None
        }
    }
}

enum Pick {
    Out(u8, u16),
    SetReport,
}
impl core::fmt::Display for Pick {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        match self {
            Pick::Out(n, mps) => write!(f, "output endpoint {n} ({mps} bytes a packet)"),
            Pick::SetReport => write!(f, "no output endpoint (pictures by SET_REPORT)"),
        }
    }
}

fn detach(mut s: Stream, why: &str) {
    s.deck.release_all(&mut |l| input::DECK.push(l));
    deck::CONNECTED.store(false, Ordering::Release);
    ctl::DECK_STATE.set(b"none");
    print_line(format_args!("usb: the stream controller is gone ({why}) after {} reports; the on-screen keys are back", s.reports));
}

impl Stream {
    /// The faces and brightness, again if the control port changed them.
    fn settings(&mut self, out: &mut Out) {
        let (turn, light) = (ctl::DECK_TURN.load(Ordering::Relaxed) & 3, ctl::DECK_LIGHT.load(Ordering::Relaxed));
        if light != self.light {
            self.light = light;
            out.brightness(light);
        }
        let page = self.deck.page();
        PAGE.store(page, Ordering::Release);
        if turn != self.turn {
            self.turn = turn;
            self.shown = [None; 6];
        }
        // Each face as it should be: its page, and its function's state
        // as core 0 last read it from the radio (input::civ).
        let keys = &self.deck.mapping.pages[page as usize];
        let want: [(u8, Option<deck::Lit>); 6] = core::array::from_fn(|k| {
            let st = if keys[k].state.is_empty() { None } else { deck::state_of(deck::STATE[k].load(Ordering::Acquire), page) };
            (page, st)
        });
        if (0..6).all(|k| self.shown[k] == Some(want[k])) {
            return;
        }
        let t = [Turn::None, Turn::Clockwise, Turn::Half, Turn::Anticlockwise][turn as usize];
        #[allow(static_mut_refs)]
        let Some((row, gw, gh)) = (unsafe { FONT }) else { return };
        let mut px = [0u32; akp03e::SIDE * akp03e::SIDE];
        let mut jpeg = [0u8; akp03e::MAX_JPEG];
        let t0 = bcm2711::micros();
        let (mut bytes, mut drawn) = (0, 0);
        for k in 0..6 {
            if self.shown[k] == Some(want[k]) {
                continue;
            }
            self.shown[k] = Some(want[k]);
            let style = akp03e::Style::on(want[k].1.map_or(deck::PLAIN, deck::Lit::paper));
            akp03e::draw_face(deck::label_for(&keys[k], want[k].1), None, &style, gw, gh, &row, &mut px);
            if let Some(n) = akp03e::jpeg::encode64(&px, t, &mut jpeg) {
                out.set_face(k as u8 + 1, &jpeg[..n]);
                bytes += n;
                drawn += 1;
            }
        }
        if drawn == 6 || self.reports < 200 {
            print_line(format_args!(
                "usb: page {}: {drawn} face(s) drawn in {} us, {bytes} bytes of JPEG, lit {:?}",
                page + 1,
                bcm2711::micros() - t0,
                want.map(|w| match w.1 {
                    Some(deck::Lit::On) => 'L',
                    Some(deck::Lit::Preamp1) => '1',
                    Some(deck::Lit::Preamp2) => '2',
                    Some(deck::Lit::Att) => 'A',
                    Some(deck::Lit::Off) => '-',
                    None => '.',
                })
            ));
        }
    }

    /// Reports in, lines out, pictures out. False if the device has
    /// stopped answering.
    fn pump(&mut self, x: &mut X, buf: &mut [u8; xhci::REPORT_BYTES], now: u64) -> bool {
        #[allow(static_mut_refs)]
        let out = unsafe { &mut OUT };
        let slot = self.dev.slot;
        // Input: one transfer always queued.
        if !x.interrupt_pending_on(slot, self.in_dci) {
            if let Err(e) = x.interrupt_start(slot, self.in_dci, IN_REPORT) {
                print_line(format_args!("usb: stream controller: input not queued ({})", e.describe()));
                return false;
            }
        }
        match x.interrupt_poll_on(slot, self.in_dci, &mut buf[..IN_REPORT]) {
            Some(Ok(n)) => {
                self.errors = 0;
                self.reports += 1;
                if let Some(e) = deck::decode(&buf[..n]) {
                    let now_ms = now / 1000;
                    self.deck.event(e, now_ms, &|id| input::share::PANEL.pot(id), &mut |l| input::DECK.push(l));
                    if self.reports <= 40 {
                        print_line(format_args!("usb: stream controller: {} {:?}", e.control.name(), e.action));
                    }
                }
            }
            Some(Err(e)) => {
                self.errors += 1;
                print_line(format_args!("usb: stream controller: input failed ({})", e.describe()));
                if self.errors >= MAX_ERRORS || x.reset_endpoint(slot, self.in_dci).is_err() {
                    return false;
                }
            }
            None => {}
        }
        if self.deck.pending() {
            self.deck.flush(&mut |l| input::DECK.push(l));
        }
        // Output: the next report when the last has gone.
        self.settings(out);
        match self.out_dci {
            Some(dci) => {
                if self.out_busy {
                    match x.interrupt_poll_on(slot, dci, &mut []) {
                        Some(Ok(_)) => {
                            self.out_busy = false;
                            out.sent();
                        }
                        Some(Err(e)) => {
                            self.out_busy = false;
                            print_line(format_args!("usb: stream controller: a picture report failed ({}); sent again", e.describe()));
                            let _ = x.reset_endpoint(slot, dci);
                        }
                        None => {}
                    }
                }
                if !self.out_busy {
                    if let Some(n) = out.next(&mut buf[..]) {
                        match x.interrupt_out_start(slot, dci, &buf[..n]) {
                            Ok(()) => self.out_busy = true,
                            Err(e) => print_line(format_args!("usb: stream controller: output not queued ({})", e.describe())),
                        }
                    }
                }
            }
            None => {
                if let Some(n) = out.next(&mut buf[..]) {
                    match x.control(slot, usb::hid_set_output_report(self.interface, n as u16), &mut buf[..n]) {
                        Ok(_) => out.sent(),
                        Err(e) => {
                            print_line(format_args!("usb: stream controller: SET_REPORT failed ({})", e.describe()));
                            if e == Error::Stall {
                                let _ = x.recover_ep0(slot);
                            }
                        }
                    }
                }
            }
        }
        true
    }
}

// ---- The USB stick ----

use vl805::msc_xhci::Ends;
type Pipes<'a> = vl805::msc_xhci::Pipes<'a, 'static, Mmio, Caches, Ticks>;

/// The stick as fatfs sees it: sectors read through SCSI, never written.
struct StickDev<'a> {
    x: &'a mut X,
    e: Ends,
    bot: &'a mut Bot,
}

impl fatfs::BlockDevice for StickDev<'_> {
    fn sectors(&self) -> u64 {
        self.bot.blocks
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> fatfs::Result<()> {
        let mut p = Pipes { x: self.x, e: self.e };
        self.bot.read(&mut p, lba, buf).map_err(|f| {
            print_line(format_args!("usb: stick: reading sectors {lba}+{}: {}", buf.len() / 512, f.describe()));
            fatfs::Error::Io
        })
    }
    /// The firmware stick: never written (agreed, 24 Nov).
    fn write(&mut self, _: u64, _: &[u8]) -> fatfs::Result<()> {
        Err(fatfs::Error::ReadOnly)
    }
}

/// The radio's SD card in RAM (memmap::SD_CARD), which core 0's SDHI
/// model reads once it is inserted (hv's fwup.rs).
struct RamCard;

impl RamCard {
    fn bytes() -> &'static mut [u8] {
        let r = bcm2711::memmap::SD_CARD;
        unsafe { core::slice::from_raw_parts_mut(r.start as *mut u8, r.end - r.start) }
    }
}

impl fatfs::BlockDevice for RamCard {
    fn sectors(&self) -> u64 {
        (Self::bytes().len() / 512) as u64
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> fatfs::Result<()> {
        let at = lba as usize * 512;
        buf.copy_from_slice(Self::bytes().get(at..at + buf.len()).ok_or(fatfs::Error::Io)?);
        Ok(())
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> fatfs::Result<()> {
        let at = lba as usize * 512;
        Self::bytes().get_mut(at..at + buf.len()).ok_or(fatfs::Error::Io)?.copy_from_slice(buf);
        Ok(())
    }
}

/// Where a file from the stick is read whole before it goes on: the
/// card's install staging, which nothing else uses while a radio runs or
/// the picker waits (64 MB, so any update file or flash image fits).
fn staging() -> &'static mut [u8] {
    let r = bcm2711::memmap::INSTALL_STAGING;
    unsafe { core::slice::from_raw_parts_mut(r.start as *mut u8, r.end - r.start) }
}

struct Stick {
    dev: Addressed,
    e: Ends,
    bot: Bot,
    /// Whether its catalogue was read (a stick that could not be read
    /// stays attached, and says so once).
    read: bool,
    /// The radio's card was made from it (or there was nothing to make).
    card_done: bool,
    boot: bool,
}

impl Stick {
    /// A mass storage interface: its endpoints configured, the stick
    /// started, its files catalogued. None if the device is not one.
    fn attach(x: &mut X, d: Addressed) -> Result<Option<Stick>, &'static str> {
        let mut buf = [0u8; 512];
        let (_, n) = tree::configure_device(x, &mut Log::new(), d.slot, &mut buf).map_err(|e| e.describe())?;
        let Some(i) = Configuration::interfaces(&buf[..n]).find(|i| i.is_bulk_only_storage()) else { return Ok(None) };
        let (bi, bo) = (i.bulk_in.unwrap(), i.bulk_out.unwrap());
        let in_dci = x.configure_bulk(d.slot, bi.number, true, bi.mps, bi.burst).map_err(|e| e.describe())?;
        let out_dci = x.configure_bulk(d.slot, bo.number, false, bo.mps, bo.burst).map_err(|e| e.describe())?;
        let e = Ends { slot: d.slot, interface: i.number, in_dci, out_dci, in_ep: bi.number, out_ep: bo.number };
        stick::publish(None, stick::READING); #[cfg(feature = "stick-install")] crate::stickinstall::publish([crate::stickinstall::Offer::EMPTY; 4]);
        let t0 = bcm2711::micros();
        let bot = match Bot::start(&mut Pipes { x, e }) {
            Ok(b) => b,
            Err(f) => {
                stick::publish(None, stick::FAILED);
                return Err(f.describe());
            }
        };
        let mut name = [0u8; 25];
        let nl = bot.name(&mut name);
        print_line(format_args!(
            "usb: USB stick \"{}\" {:04x}:{:04x} on slot {}, {} speed, root port {}{}: {} MB, unit {}, bulk IN {} / OUT {} of {} bytes (burst {}), started in {} ms",
            core::str::from_utf8(&name[..nl]).unwrap_or("?"),
            d.descriptor.vendor,
            d.descriptor.product,
            d.slot,
            d.speed.name(),
            d.root_port,
            match d.hub_port {
                Some(p) => HubText(p),
                None => HubText(0),
            },
            bot.blocks / 2048,
            bot.lun,
            bi.number,
            bo.number,
            bi.mps,
            bi.burst,
            (bcm2711::micros() - t0) / 1000
        ));
        let mut s = Stick { dev: d, e, bot, read: false, card_done: false, boot:false };
        if boot_usb() {
            let expected=zboot_slots::policy::current().unwrap().id;
            let found=fatfs::layout::Layout::read(&mut s.device(x)).map_err(fatfs::Error::describe)?;
            if expected==0 || found.id!=expected {return Ok(None);}
            s.boot=true;s.read=true;s.card_done=true;
        } else {s.catalogue(x);}
        Ok(Some(s))
    }

    fn device<'a>(&'a mut self, x: &'a mut X) -> StickDev<'a> {
        StickDev { x, e: self.e, bot: &mut self.bot }
    }


    /// Mount, list the top folder and every firmware file to the log, and
    /// publish the catalogue for the picker and the card.
    fn catalogue(&mut self, x: &mut X) {
        let t0 = bcm2711::micros();
        let r = (|| -> Result<stick::Catalogue, &'static str> {
            // As a trait object: genet3.rs `card` says why.
            let mut dev = self.device(x);
            let mut v = fatfs::Volume::open(&mut dev as &mut dyn fatfs::BlockDevice).map_err(|e| e.describe())?;
            let label = v.label();
            print_line(format_args!(
                "usb: stick: {} volume \"{}\", {} MB",
                v.kind(),
                label.as_deref().unwrap_or(""),
                v.size() >> 20
            ));
            if let Ok(top) = v.read_dir("/") {
                let mut line = Line::new();
                for e in top.iter().take(40) {
                    if line.len + e.name.len() + 4 > 150 {
                        print_line(format_args!("usb: stick: top folder:{}", line.as_str()));
                        line = Line::new();
                    }
                    let _ = write!(line, " {}{}", e.name, if e.dir { "/" } else { "" });
                }
                if line.len > 0 || top.is_empty() {
                    print_line(format_args!("usb: stick: top folder:{}", if top.is_empty() { " (empty)" } else { line.as_str() }));
                }
            }
            let (iq, dropped) = crate::iq::scan(&mut v)?;
            print_line(format_args!("iq: {} recordings, {} omitted; high rates are listed with limits", iq.len(), dropped));
            crate::iq::publish(&iq, dropped);
            stick::scan(&mut v)
        })();
        match r {
            Ok(cat) => {
                for it in cat.items() {
                    print_line(format_args!(
                        "usb: stick: {} {} ({} bytes){}",
                        match it.kind {
                            stick::Kind::Update => "update",
                            stick::Kind::Image => "image ",
                        },
                        it.path(),
                        it.size,
                        match it.model() {
                            Some(m) => ModelText(m.folder),
                            None => ModelText(""),
                        }
                    ));
                }
                print_line(format_args!(
                    "usb: stick: {} firmware files among {} entries{}, read in {} ms",
                    cat.n,
                    cat.entries,
                    if cat.dropped > 0 { " (more than the catalogue holds: some left out)" } else { "" },
                    (bcm2711::micros() - t0) / 1000
                ));
                stick::publish(Some(&cat), stick::READY);
                self.read = true; #[cfg(feature = "stick-install")] crate::stickinstall::RESCAN.store(true, Ordering::Release);
            }
            Err(e) => {
                print_line(format_args!("usb: stick: not read: {e}"));
                stick::publish(None, stick::FAILED);
            }
        }
    }

    fn gone(self, why: &str) {
        if self.boot {
            unsafe { BOOT_ENDPOINT = None; }
            BOOT_FAILED.store(true,Ordering::Relaxed);
        }
        crate::iq::removed();
        stick::publish(None, stick::NONE); #[cfg(feature = "stick-install")] crate::stickinstall::publish([crate::stickinstall::Offer::EMPTY; 4]);
        print_line(format_args!("usb: the USB stick is gone ({why}); {} resets while it was in", self.bot.resets));
    }

    /// Once a loop pass: the radio's card, when a radio runs.
    fn work(&mut self, x: &mut X, _now: u64) {
        if self.read && crate::iq::wanted(bcm2711::micros()) {
            let mount_start = bcm2711::micros();
            let mut dev = self.device(x);
            match fatfs::Volume::open(&mut dev as &mut dyn fatfs::BlockDevice) {
                Ok(mut v) => crate::iq::work(&mut v, bcm2711::micros, bcm2711::micros()-mount_start, |line| print_line(format_args!("iq: {line}"))),
                Err(e) => crate::iq::stop(e.describe(), &|line| print_line(format_args!("iq: {line}"))),
            }
        }
        if self.read && !self.card_done && radio_running() && ctl::SD_STATE.load(Ordering::Acquire) == ctl::SD_OUT && ctl::SD_REQUEST.load(Ordering::Acquire) == 0 {
            self.card_done = true;
            self.make_card(x);
        }
    }

    /// The running radio's SD card from the stick's update files for it
    /// (stick.rs), into the slot.
    fn make_card(&mut self, x: &mut X) {
        #[cfg(feature="self-update")] if crate::update::client::BUSY.load(Ordering::Acquire) {return;}
        let mut nm = [0u8; 64];
        let n = ctl::RADIO.get(&mut nm);
        let name = core::str::from_utf8(&nm[..n]).unwrap_or("");
        let Some(m) = stick::model(name) else {
            print_line(format_args!("usb: stick: no SD card for {name}: not a radio the stick's files are sorted for"));
            return;
        };
        let cat = stick::catalogue();
        let updates = cat.updates(m).count();
        if updates == 0 {
            print_line(format_args!("usb: stick: no update files for the {} on the stick; no SD card put in", m.folder));
            return;
        }
        let t0 = bcm2711::micros();
        let r = (|| -> Result<stick::Card, &'static str> {
            // As a trait object: genet3.rs `card` says why.
            let mut dev = self.device(x);
            let mut v = fatfs::Volume::open(&mut dev as &mut dyn fatfs::BlockDevice).map_err(|e| e.describe())?;
            let mut card = RamCard;
            stick::build_card(&mut v, &cat, m, &mut card as &mut dyn fatfs::BlockDevice, staging())
        })();
        match r {
            Ok(c) => {
                let blocks = (RamCard::bytes().len() / 512) as u32;
                hv_core::arch::dsb_sy();
                ctl::SD_REQUEST.store(ctl::SD_INSERT | blocks, Ordering::Release);
                print_line(format_args!(
                    "usb: stick: the {}'s SD card made in {} ms: {} update file(s), {} bytes, in {}\\{}; put in the radio's slot (MENU > SET > SD Card > Firmware Update)",
                    m.folder,
                    (bcm2711::micros() - t0) / 1000,
                    c.files,
                    c.bytes,
                    m.folder,
                    if c.skipped > 0 { " (some did not fit the 64 MB card)" } else { "" }
                ));
            }
            Err(e) => print_line(format_args!("usb: stick: the {}'s SD card was not made: {e}", m.folder)),
        }
    }
}

impl Stick {
    /// The picker's "load": a raw image from the stick saved as the
    /// radio's flash on the card (radios::save_flash), the one it had
    /// kept for Undo. Read whole into the install staging first, its size
    /// checked against the radio's part.
    fn load(&mut self, x: &mut X, radio: usize, item: usize) {
        #[cfg(feature="self-update")] if crate::update::client::BUSY.load(Ordering::Acquire) {crate::radios::job_done(format_args!("Network update in progress; try again later"));return;}
        let Some(r) = input::tiles::RADIOS.get(radio) else { return };
        let cat = stick::catalogue();
        let (Some(m), Some(it)) = (stick::model(r.name), cat.items().get(item)) else {
            crate::radios::job_done(format_args!("Not loaded: the stick's list changed; try again"));
            return;
        };
        if it.kind != stick::Kind::Image || it.size != m.flash {
            crate::radios::job_done(format_args!("Not loaded: {} is not a {} MB flash image", it.name(), m.flash >> 20));
            return;
        }
        let t0 = bcm2711::micros();
        let buf = staging();
        let read = (|| -> Result<usize, &'static str> {
            // As a trait object: genet3.rs `card` says why.
            let mut dev = self.device(x);
            let mut v = fatfs::Volume::open(&mut dev as &mut dyn fatfs::BlockDevice).map_err(|e| e.describe())?;
            stick::read_file(&mut v, it.path(), buf)
        })();
        let n = match read {
            Ok(n) if n as u64 == m.flash => n,
            Ok(_) => {
                crate::radios::job_done(format_args!("Not loaded: {} read short", it.name()));
                return;
            }
            Err(e) => {
                print_line(format_args!("usb: stick: {} not read: {e}", it.path()));
                crate::radios::job_done(format_args!("Not loaded: the stick could not be read ({e})"));
                return;
            }
        };
        let t1 = bcm2711::micros();
        let name = crate::radios::save_name(r.name);
        let mut src = Line::new();
        let _ = write!(src, "{} from the USB stick", it.name());
        match crate::save_flash(&name, &buf[..n], src.as_str(), 0) {
            Ok(us) => {
                print_line(format_args!(
                    "usb: stick: {} loaded as the {}'s flash ({}, CRC {:08x}): read in {} ms, saved in {} ms; the one before kept for Undo",
                    it.path(),
                    r.label,
                    crate::radios::flash_path(&name),
                    hv_core::crc32::update(0, &buf[..n]),
                    (t1 - t0) / 1000,
                    us / 1000
                ));
                crate::radios::job_done(format_args!("Loaded {} into the {}", it.name(), r.label));
            }
            Err(e) => {
                print_line(format_args!("usb: stick: {} not saved as the {}'s flash: {e}", it.path(), r.label));
                crate::radios::job_done(format_args!("Not loaded: {e}"));
            }
        }
        crate::radios::FLASH_INFO_WANTED.store(true, Ordering::Release);
    }
}

/// A radio runs here (not the picker), and its main image has started.
fn radio_running() -> bool {
    let mut nm = [0u8; 64];
    let n = ctl::RADIO.get(&mut nm);
    n > 0 && &nm[..n] != b"picker" && crate::links::MAIN_AT.load(Ordering::Relaxed) != 0
}

/// The USB 3 root ports (the Pi 4's blue sockets at SuperSpeed): a stick
/// coming or going. The USB 2 port is the hub's, watched through it.
fn watch_roots(x: &mut X, stream: &mut Option<Stream>, stick: &mut Option<Stick>) {
    let ports = x.info().max_ports;
    for port in 1..=ports {
        if x.is_usb2_port(port) {
            continue;
        }
        let sc = x.port_status(port);
        let connected = sc & xhci::reg::PORT_CONNECTED != 0;
        let changed = sc & xhci::reg::PORT_CONNECT_CHANGE != 0; #[cfg(feature = "usb-eth")] if crate::usbeth3::location().is_some_and(|d| d.root_port == port && d.hub_port.is_none()) && (changed || !connected) { crate::usbeth3::gone(x); }
        let ours = stick.as_ref().is_some_and(|s| s.dev.hub_port.is_none() && s.dev.root_port == port);
        if ours && (changed || !connected) {
            let s = stick.take().unwrap();
            #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(s.dev.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(s.dev.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,s.dev.slot);
            s.gone("unplugged");
        }
        if !changed {
            continue;
        }
        x.port_ack(port);
        if !connected {
            continue;
        }
        let speed = match x.port_reset(port) {
            Ok(s) => s,
            Err(e) => {
                print_line(format_args!("usb: root port {port}: reset failed ({})", e.describe()));
                continue;
            }
        };
        bcm2711::delay_us(tree::RESET_RECOVERY_US);
        if let Ok(d) = tree::address(x, &mut Log::new(), speed, port, None) {
            if worth_a_look(&d.descriptor) {
                take(x, d, stream, stick);
            } else {
                #[cfg(not(any(feature = "usb-audio",feature="usb-gps")))] let _ = x.disable_slot(d.slot); #[cfg(feature = "usb-audio")] crate::usb_audio3::release(d.slot); #[cfg(all(feature="usb-gps",not(feature="usb-audio")))] crate::usb_gps3::release(x,d.slot);
            }
        }
    }
}

struct HubText(u8);
impl core::fmt::Display for HubText {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        if self.0 == 0 { Ok(()) } else { write!(f, ", hub port {}", self.0) }
    }
}

struct ModelText(&'static str);
impl core::fmt::Display for ModelText {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        if self.0.is_empty() { Ok(()) } else { write!(f, ", the {}'s", self.0) }
    }
}

/// A log line built in pieces.
struct Line {
    b: [u8; 160],
    len: usize,
}
impl Line {
    fn new() -> Line {
        Line { b: [0; 160], len: 0 }
    }
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.b[..self.len]).unwrap_or("?")
    }
}
impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let k = s.len().min(self.b.len() - self.len);
        self.b[self.len..self.len + k].copy_from_slice(&s.as_bytes()[..k]);
        self.len += k;
        Ok(())
    }
}


// Kept behind the picker's feature: running radios retain their USB path.
#[cfg(feature = "stick-install")]
fn install_step(x: &mut X, stick: &mut Option<Stick>) {
    #[cfg(feature="self-update")] if crate::update::client::BUSY.load(Ordering::Acquire) {return;}
    use crate::stickinstall as si;
    let job = si::JOB.swap(0, Ordering::AcqRel);
    let Some(s) = stick.as_mut().filter(|s| s.read) else {
        if job != 0 { crate::radios::job_done(format_args!("Not installed: the USB stick has gone")); }
        return;
    };
    if job != 0 {
        let r = (|| -> Result<si::Applied, &'static str> {
            let (rev, offers) = si::offers();
            if job >> 8 != rev as u64 { return Err("stick list changed; reopen Install"); }
            let i = ((job & 255) - 1) as usize;
            let t = *si::TARGETS.get(i).ok_or("unknown install target")?;
            let offer = offers[i];
            if !offer.decision.allowed() { return Err("image is not installable"); }
            let c = offer.checksum.ok_or("missing checksum")?;
            si::PHASE.store(si::READING, Ordering::Release);
            let buf = staging();
            let n = {
                let mut dev = s.device(x);
                let mut v = fatfs::Volume::open(&mut dev as &mut dyn fatfs::BlockDevice).map_err(fatfs::Error::describe)?;
                si::read(&mut v, t, c, buf, |done, total| { si::PERCENT.store((done * 100 / total) as u32, Ordering::Release); })?
            };
            si::PHASE.store(si::WRITING, Ordering::Release);
            si::apply(crate::card()?, t, c, &buf[..n])
        })();
        print_line(format_args!("usb: offline install: {r:?}"));
        match r {
            Ok(si::Applied::Picker) => {
                crate::radios::job_done(format_args!("Picker installed; restarting on trial"));
                si::PHASE.store(si::RESTARTING, Ordering::Release);
                // Core 0 must stop feeding the watchdog before core 3 resets.
                // Otherwise its 15-second arm can overwrite this reset.
                let until = bcm2711::micros() + 1_000_000;
                while bcm2711::micros() < until { core::hint::spin_loop(); }
                crate::install_reset();
            }
            Ok(si::Applied::Radio) => {
                crate::radios::LIST_WANTED.store(true, Ordering::Release);
                crate::radios::job_done(format_args!("Installed {}; settings kept", si::TARGETS[((job & 255) - 1) as usize].name()));
            }
            Ok(si::Applied::Same) => crate::radios::job_done(format_args!("Already on the card; nothing changed")),
            Err(e) => crate::radios::job_done(format_args!("Not installed: {e}")),
        }
        si::PHASE.store(si::IDLE, Ordering::Release);
        si::RESCAN.store(true, Ordering::Release);
    }
    if si::RESCAN.swap(false, Ordering::AcqRel) {
        si::PHASE.store(si::SCANNING, Ordering::Release);
        let r = (|| {
            let mut dev = s.device(x);
            let mut v = fatfs::Volume::open(&mut dev as &mut dyn fatfs::BlockDevice).map_err(fatfs::Error::describe)?;
            Ok::<_, &'static str>(si::scan(&mut v, crate::card()?, staging()))
        })();
        match r {
            Ok(offers) => si::publish(offers),
            Err(e) => {
                print_line(format_args!("usb: offline catalogue: {e}"));
                si::publish([si::Offer { present: true, decision: si::Decision::Refused("card or stick unreadable"), ..si::Offer::EMPTY }; 4]);
            }
        }
        si::PHASE.store(si::IDLE, Ordering::Release);
    }
}

#[cfg(feature = "usb-eth")]
#[path = "usb_hubs.rs"] mod hubs;

#[cfg(feature = "usb-audio")]
fn audio_step(x: &mut X, stream: &mut Option<Stream>, stick: &mut Option<Stick>) {
    let _perf = hv_core::perf::Scope::new(hv_core::perf::AUDIO);
    use vl805::audio_tree::Event;
    match crate::usb_audio3::step(x) {
        Some(Event::Device(d)) => take(x, d, stream, stick),
        Some(Event::Gone(slot)) => {
            #[cfg(feature="usb-key")] crate::usb_key3::gone(slot);
            crate::usb_audio3::gone(slot); #[cfg(feature="usb-gps")] crate::usb_gps3::gone(slot);
            if stream.as_ref().is_some_and(|s| s.dev.slot == slot) {
                detach(stream.take().unwrap(), "unplugged");
            }
            if stick.as_ref().is_some_and(|s| s.dev.slot == slot) {
                stick.take().unwrap().gone("unplugged");
            }
            #[cfg(feature = "usb-eth")]
            if crate::usbeth3::location().is_some_and(|d| d.slot == slot) { crate::usbeth3::gone(x); }
        }
        Some(Event::Failed(e)) => print_line(format_args!("usb: discovery failed ({})", e.describe())),
        None => {},
    }
}

#[cfg(feature = "usb-audio")]
pub(crate) fn stream_descriptor(d: &DeviceDescriptor) -> bool { is_stream(d) }

#[cfg(all(feature="usb-gps",not(feature="usb-audio")))]
fn gps_discovery_step(x:&mut X,stream:&mut Option<Stream>,stick:&mut Option<Stick>) {
    use vl805::audio_tree::Event;
    match crate::usb_gps3::discover(x) {
        Some(Event::Device(d))=>take(x,d,stream,stick),
        Some(Event::Gone(slot))=>{
            crate::usb_gps3::gone(slot);
            if stream.as_ref().is_some_and(|s|s.dev.slot==slot){detach(stream.take().unwrap(),"unplugged");}
            if stick.as_ref().is_some_and(|s|s.dev.slot==slot){stick.take().unwrap().gone("unplugged");}
            #[cfg(feature="usb-eth")] if crate::usbeth3::location().is_some_and(|d|d.slot==slot){crate::usbeth3::gone(x);}
        }
        Some(Event::Failed(e))=>print_line(format_args!("usb: discovery failed ({})",e.describe())),
        None=>{}
    }
}

// The main loop lends these endpoints only between Usb::step calls. Card I/O
// callbacks may poll Ethernet/Wi-Fi but cannot poll USB or enter another card job.
#[derive(Clone,Copy)]
struct BootEndpoint { x:*mut X, bot:*mut Bot, e:Ends }
static mut BOOT_ENDPOINT:Option<BootEndpoint>=None;
static mut BOOT_CARD:Option<fatfs::card::Card<BootRaw>>=None;
static BOOT_FAILED:core::sync::atomic::AtomicBool=core::sync::atomic::AtomicBool::new(false);
static mut BOOT_IO: msc::Io = msc::Io::new();
fn boot_usb()->bool{zboot_slots::policy::current().is_some_and(|p|p.medium==zboot_slots::policy::USB)}
struct BootRaw;
impl BootRaw {
    fn endpoint()->fatfs::Result<BootEndpoint>{
        unsafe {BOOT_ENDPOINT}.ok_or(fatfs::Error::Io)
    }
}
impl fatfs::BlockDevice for BootRaw {
    fn sectors(&self)->u64{Self::endpoint().map_or(0,|e|unsafe{(*e.bot).blocks})}
    fn read(&mut self,lba:u64,b:&mut[u8])->fatfs::Result<()> {
        crate::card_io::service();
        let e=Self::endpoint()?;
        let r=unsafe{(&mut *(&raw mut BOOT_IO)).read(&mut *e.bot,&mut Pipes{x:&mut *e.x,e:e.e},lba,b)};
        if r.is_ok(){crate::progress::storage(bcm2711::micros());}
        r.map_err(boot_fault)
    }
    fn write(&mut self,lba:u64,b:&[u8])->fatfs::Result<()> {
        if BOOT_FAILED.load(Ordering::Relaxed){return Err(fatfs::Error::WriteLocked);}
        crate::card_io::service();
        if BOOT_FAILED.load(Ordering::Relaxed){return Err(fatfs::Error::WriteLocked);}
        let e=Self::endpoint()?;
        let r=unsafe{(&mut *(&raw mut BOOT_IO)).write(&mut *e.bot,&mut Pipes{x:&mut *e.x,e:e.e},lba,b)};
        if r.is_ok(){crate::progress::storage(bcm2711::micros());}
        r.map_err(boot_fault)
    }
    fn flush(&mut self)->fatfs::Result<()> {
        if BOOT_FAILED.load(Ordering::Relaxed){return Err(fatfs::Error::WriteLocked);}
        crate::card_io::service();
        if BOOT_FAILED.load(Ordering::Relaxed){return Err(fatfs::Error::WriteLocked);}
        let e=Self::endpoint()?;let r=unsafe{(&mut *(&raw mut BOOT_IO)).flush(&mut *e.bot,&mut Pipes{x:&mut *e.x,e:e.e})};
        if r.is_ok(){crate::progress::storage(bcm2711::micros());}
        r.map_err(boot_fault)
    }
}
fn boot_fault(fault: msc::Fault) -> fatfs::Error {
    print_line(format_args!("card: USB {fault:?}; writes disabled until reboot"));
    if fault == msc::Fault::WriteLocked { fatfs::Error::WriteLocked } else { fatfs::Error::Io }
}
pub(crate) fn boot_card()->Result<&'static mut dyn fatfs::BlockDevice,&'static str>{
    let stored=unsafe{&mut *(&raw mut BOOT_CARD)};
    if BOOT_FAILED.load(Ordering::Relaxed)&&stored.is_none(){return Err("USB boot stick failed; writes disabled until reboot");}
    if stored.is_none(){
        if BOOT_FAILED.load(Ordering::Relaxed){return Err("USB boot stick failed; writes disabled until reboot");}
        // Qualify cache durability before journal replay or any other write.
        let mut raw = BootRaw;
        if let Err(e) = fatfs::BlockDevice::flush(&mut raw) {
            BOOT_FAILED.store(true,Ordering::Relaxed); return Err(e.describe());
        }
        let mut card=match crate::cardcheck::open(raw,true){Ok(c)=>c,Err(e)=>{BOOT_FAILED.store(true,Ordering::Relaxed);return Err(e.describe());}};
        let mut h=[0;zboot_slots::HANDOFF_LEN];for(i,v)in h.iter_mut().enumerate(){*v=unsafe{((zboot_slots::HANDOFF+i)as *const u8).read_volatile()};}
        if zboot_slots::Handoff::decode(&h).is_some_and(|h|h.source==zboot_slots::Source::Card){
            if let Err(e)=zboot_slots::fixed::Bank::open(&mut card).and_then(|mut b|b.settle_external_rollback()) {BOOT_FAILED.store(true,Ordering::Relaxed);return Err(e);}
        }
        *stored=Some(card);
    }
    let card=stored.as_mut().unwrap();
    if card.locked()&&!card.checked_after_error(){card.mark_checked_after_error();let _=crate::cardcheck::command(&mut *card);}
    Ok(card)
}
