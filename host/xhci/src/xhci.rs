//! An xHCI host controller driver, the small part the bring-up program
//! needs: reset and start, one event ring polled (no interrupts), the
//! command ring, a slot per device with its control endpoint and up to
//! [`INT_EPS`] interrupt IN endpoints, and the port registers. Written from Intel's
//! "eXtensible Host Controller Interface for Universal Serial Bus"
//! revision 1.2 - the register sets (chapter 5), the data structures
//! (chapter 6: TRBs, contexts, the rings), and the operational model
//! (chapter 4: initialisation 4.2, device slot assignment 4.3, the TRB
//! ring rules 4.9, control transfers 4.11.2.2). Section numbers at the
//! lines they justify. The VL805 behind the Pi 400's PCIe root complex
//! is an ordinary xHCI 1.0 controller once its firmware is in; nothing
//! here is specific to it.
//!
//! Three things the controller shares with us, and how each is handled:
//!
//! - **Registers**, through [`Bus`]: 32-bit accesses, the 64-bit
//!   registers as two halves, low first (5.1: "64-bit registers may be
//!   accessed as two 32-bit values").
//! - **Memory**, in one [`Memory`] block the caller owns: the device
//!   context base array, the command and event rings, the event ring
//!   segment table, the scratchpad pages, and per slot an input context,
//!   the device context, two transfer rings and a data buffer. Everything
//!   is at a 64-byte boundary and a multiple of 64 bytes long, so a cache
//!   line is never shared between something we write and something the
//!   controller writes; the block is 64 KB aligned so no ring crosses a
//!   64 KB boundary (4.9.2.1). Addresses handed to the controller are
//!   the structures' own (the program is identity mapped); the host
//!   tests' fake controller reads them as pointers.
//! - **Caches**, through [`Dma`]: the controller reads RAM past the A72's
//!   caches, so every structure is cleaned after we write it and
//!   invalidated before we read what the controller wrote. The host
//!   tests pass a no-op.
//!
//! No interrupts: the event ring is read when the caller asks (commands
//! and control transfers wait on it; the interrupt endpoint is polled),
//! and events for something else - a port change, the keyboard's report
//! during a command - are kept in a small stash for their reader.

use crate::{Bus, Clock, usb::{Setup, Speed}};
use core::ptr::{read_volatile, write_volatile};

/// Cache maintenance for memory the controller shares.
pub trait Dma {
    /// Our writes in [addr, addr + len) out to the point of coherency.
    /// Must complete maintenance (including its DMA barrier) before returning:
    /// a caller may immediately publish a TRB and ring the MMIO doorbell.
    fn clean(&self, addr: usize, len: usize);
    /// Stale lines over [addr, addr + len) dropped, before reading what
    /// the controller put there.
    fn invalidate(&self, addr: usize, len: usize);
}

/// A no-op [`Dma`] for a coherent or emulated host (the tests).
pub struct NoCache;
impl Dma for NoCache {
    fn clean(&self, _: usize, _: usize) {}
    fn invalidate(&self, _: usize, _: usize) {}
}

/// Slots this driver manages (slot ids 1 to SLOTS). Stage (d) needed the
/// hub and the keyboard; the kernel's adapter (kernel/src/usb/xhci.rs)
/// enumerates everything on the bus as the Zero's kernel does - on the
/// Pi 400 that is the VL805's hub, the built-in keyboard and whatever is
/// in the three sockets, a hub in a socket counting one more - so eight.
pub const SLOTS: usize = 8;
/// Interrupt IN endpoints per slot, each on its own transfer ring. The
/// Pi 400's keyboard has two HID interfaces (boot keys, and media keys)
/// and the kernel polls both; three leaves room for a composite pad.
pub const INT_EPS: usize = 3;
pub const CMD_TRBS: usize = 64;
pub const EVENT_TRBS: usize = 256;
pub const RING_TRBS: usize = 32;
/// Scratchpad pages offered (6.6): the controller says how many it needs
/// in HCSPARAMS2; more than this is refused with a clear message.
pub const SCRATCH_MAX: usize = 32;
pub const PAGE: usize = 4096;
/// Control transfer data per slot. The kernel reads whole configuration
/// descriptors in one transfer, up to 4 KB (usb::enumerate's bound), so
/// this is that, not stage (d)'s 1 KB.
pub const DATA_BYTES: usize = 4096;
/// An interrupt endpoint's buffer: 1024, not the sibling kernel's 64, since
/// hv's one interrupt device (the AKP03E stream controller) has 512-byte
/// input reports and output reports of up to 1024.
pub const REPORT_BYTES: usize = 1024;
/// The one bulk transfer buffer (hv's addition, for a USB stick): 64 KB,
/// aligned to its size so a transfer is always one TRB (4.11.7.1: a TRB's
/// buffer must not cross a 64 KB boundary). One stick at a time, one
/// transfer at a time, so one buffer.
pub const BULK_BYTES: usize = 65536;
#[repr(C, align(65536))]
pub struct BulkBuffer(pub [u8; BULK_BYTES]);

/// Context size in words when HCCPARAMS1.CSZ is set (64 bytes); the
/// memory is laid out for that, and 32-byte contexts use half of it.
pub const CONTEXT_WORDS: usize = 16;
/// Device context index 0 (slot) to 31 (endpoint 15 IN).
pub const CONTEXTS: usize = 32;

/// A transfer request block (6.4): four little-endian words.
#[repr(C, align(16))]
#[derive(Clone, Copy, Default)]
pub struct Trb(pub [u32; 4]);

/// Aligned to its own size (32 TRBs, 512 bytes) so it can never cross a
/// 64 KB boundary (4.9.2.1) wherever it falls in the block, which is
/// now larger than 64 KB before the scratchpad pages.
#[repr(C, align(512))]
pub struct Ring(pub [Trb; RING_TRBS]);

#[repr(C, align(64))]
pub struct SlotMemory {
    /// Input context (6.2.5): control context, then slot and 31 endpoints.
    pub input: [u32; CONTEXT_WORDS * (CONTEXTS + 1)],
    /// Device context (6.2.1), written by the controller.
    pub output: [u32; CONTEXT_WORDS * CONTEXTS],
    /// Transfer rings: 0 for the control endpoint, 1.. for the interrupt
    /// ones in the order they were configured.
    pub rings: [Ring; 1 + INT_EPS],
    /// Control transfer data.
    pub data: [u8; DATA_BYTES],
    /// The interrupt endpoints' buffers, one per ring, each its own so a
    /// control transfer and pending interrupt INs on the same slot never
    /// share lines.
    pub reports: [[u8; REPORT_BYTES]; INT_EPS],
}

#[repr(C, align(4096))]
pub struct Pages(pub [[u8; PAGE]; SCRATCH_MAX]);

#[repr(C, align(65536))]
pub struct Memory {
    /// Device context base address array (6.1), indexed by slot id; entry
    /// 0 points at the scratchpad index.
    pub dcbaa: [u64; 256],
    pub scratch_index: [u64; SCRATCH_MAX],
    pub cmd: [Trb; CMD_TRBS],
    /// Event ring segment table (6.5), one entry (16 bytes), 64-byte aligned.
    pub erst: [u64; 8],
    pub event: [Trb; EVENT_TRBS],
    pub slots: [SlotMemory; SLOTS],
    pub scratch: Pages,
    pub bulk: BulkBuffer, #[cfg(feature = "usb-audio")] pub isoch: isoch::IsoMemory, #[cfg(feature = "usb-eth")] pub eth_bulk: [BulkBuffer; 2],
}

impl Memory {
    pub const fn new() -> Self {
        // Zero is "no entry", a TRB nobody owns (cycle 0) and a context
        // with everything off.
        unsafe { core::mem::zeroed() }
    }
}

impl Default for Memory {
    fn default() -> Self {
        Self::new()
    }
}

/// TRB types (table 6-91).
pub mod trb {
    pub const NORMAL: u32 = 1;
    pub const SETUP: u32 = 2;
    pub const DATA: u32 = 3;
    pub const STATUS: u32 = 4;
    pub const LINK: u32 = 6; #[cfg(feature = "usb-audio")] pub const ISOCH: u32 = 5;
    pub const ENABLE_SLOT: u32 = 9;
    pub const DISABLE_SLOT: u32 = 10;
    pub const ADDRESS_DEVICE: u32 = 11;
    pub const CONFIGURE_ENDPOINT: u32 = 12;
    pub const EVALUATE_CONTEXT: u32 = 13;
    pub const RESET_ENDPOINT: u32 = 14;
    pub const STOP_ENDPOINT: u32 = 15;
    pub const SET_TR_DEQUEUE: u32 = 16;
    pub const NOOP_COMMAND: u32 = 23;
    pub const TRANSFER_EVENT: u32 = 32;
    pub const COMMAND_COMPLETION: u32 = 33;
    pub const PORT_STATUS_CHANGE: u32 = 34;
    pub const HOST_CONTROLLER_EVENT: u32 = 37;

    /// Control word bits shared by most TRBs (6.4.1).
    pub const CYCLE: u32 = 1;
    pub const TOGGLE_CYCLE: u32 = 1 << 1;
    pub const INTERRUPT_ON_SHORT: u32 = 1 << 2;
    pub const CHAIN: u32 = 1 << 4;
    pub const INTERRUPT_ON_COMPLETION: u32 = 1 << 5;
    pub const IMMEDIATE_DATA: u32 = 1 << 6;
    /// Data and status stages: direction IN.
    pub const DIR_IN: u32 = 1 << 16;
    /// Setup stage: transfer type (table 6-26).
    pub const TRT_NO_DATA: u32 = 0 << 16;
    pub const TRT_OUT: u32 = 2 << 16;
    pub const TRT_IN: u32 = 3 << 16;
    /// Address Device: block the SET_ADDRESS request.
    pub const BSR: u32 = 1 << 9;

    pub const fn control(ty: u32) -> u32 {
        ty << 10
    }
    pub const fn ty(control: u32) -> u32 {
        (control >> 10) & 0x3f
    }
}

/// Completion codes (table 6-90).
pub mod code {
    pub const SUCCESS: u8 = 1;
    pub const DATA_BUFFER: u8 = 2;
    pub const BABBLE: u8 = 3;
    pub const TRANSACTION: u8 = 4;
    pub const TRB: u8 = 5;
    pub const STALL: u8 = 6;
    pub const NO_SLOTS: u8 = 9;
    pub const SLOT_NOT_ENABLED: u8 = 11;
    pub const ENDPOINT_NOT_ENABLED: u8 = 12;
    pub const SHORT_PACKET: u8 = 13;
    pub const PARAMETER: u8 = 17;
    pub const CONTEXT_STATE: u8 = 19;
}

/// Endpoint types (table 6-9).
pub mod ep_type {
    pub const CONTROL: u32 = 4;
    pub const INTERRUPT_OUT: u32 = 3;
    pub const INTERRUPT_IN: u32 = 7;
    pub const BULK_OUT: u32 = 2;
    pub const BULK_IN: u32 = 6;
}

/// Register offsets (chapter 5).
pub mod reg {
    // Capability registers (5.3), from the base.
    pub const CAPLENGTH_HCIVERSION: usize = 0x00;
    pub const HCSPARAMS1: usize = 0x04;
    pub const HCSPARAMS2: usize = 0x08;
    pub const HCCPARAMS1: usize = 0x10;
    pub const DBOFF: usize = 0x14;
    pub const RTSOFF: usize = 0x18;
    // Operational registers (5.4), from base + CAPLENGTH.
    pub const USBCMD: usize = 0x00;
    pub const USBSTS: usize = 0x04;
    pub const PAGESIZE: usize = 0x08;
    pub const CRCR: usize = 0x18;
    pub const DCBAAP: usize = 0x30;
    pub const CONFIG: usize = 0x38;
    pub const PORTSC: usize = 0x400;
    pub const PORT_STRIDE: usize = 0x10;
    // Runtime registers (5.5), from base + RTSOFF: interrupter 0.
    /// Microframe index (5.5.1), runtime base.
    pub const MFINDEX: usize = 0x00;
    pub const IMAN: usize = 0x20;
    pub const IMOD: usize = 0x24;
    pub const ERSTSZ: usize = 0x28;
    pub const ERSTBA: usize = 0x30;
    pub const ERDP: usize = 0x38;

    pub const CMD_RUN: u32 = 1 << 0;
    pub const CMD_RESET: u32 = 1 << 1;
    pub const STS_HALTED: u32 = 1 << 0;
    pub const STS_ERROR: u32 = 1 << 2;
    pub const STS_NOT_READY: u32 = 1 << 11;
    pub const STS_HC_ERROR: u32 = 1 << 12;
    pub const CRCR_RCS: u32 = 1;
    pub const ERDP_BUSY: u32 = 1 << 3;

    /// PORTSC (5.4.8).
    pub const PORT_CONNECTED: u32 = 1 << 0;
    pub const PORT_ENABLED: u32 = 1 << 1;
    pub const PORT_RESET: u32 = 1 << 4;
    pub const PORT_POWER: u32 = 1 << 9;
    pub const PORT_SPEED_SHIFT: u32 = 10;
    pub const PORT_CONNECT_CHANGE: u32 = 1 << 17;
    pub const PORT_RESET_CHANGE: u32 = 1 << 21;
    /// All the write-1-to-clear change bits, 17 to 23.
    pub const PORT_CHANGES: u32 = 0x7f << 17;
    /// The read-write bits a write may carry over unchanged: PP, the
    /// indicator control and the wake-on bits. Everything else is either
    /// write-1-to-clear (the changes, PED - writing it disables the
    /// port) or a trigger (PR, LWS, WPR), so a read-modify-write must
    /// drop them.
    pub const PORT_KEEP: u32 = PORT_POWER | (3 << 14) | (7 << 25);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The controller refused a step before anything ran.
    Unsupported(&'static str),
    Timeout(&'static str),
    Stall,
    Transaction,
    Babble,
    NoDevice,
    /// Any other completion code.
    Code(u8),
}

impl Error {
    pub fn from_code(c: u8) -> Error {
        match c {
            code::STALL => Error::Stall,
            code::TRANSACTION => Error::Transaction,
            code::BABBLE => Error::Babble,
            c => Error::Code(c),
        }
    }

    pub fn describe(&self) -> &'static str {
        match self {
            Error::Unsupported(s) | Error::Timeout(s) => s,
            Error::Stall => "stall",
            Error::Transaction => "transaction error",
            Error::Babble => "babble",
            Error::NoDevice => "no device",
            Error::Code(_) => "completion code",
        }
    }
}

/// What the capability registers say.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Info {
    pub version: u16,
    pub max_slots: u8,
    pub max_ports: u8,
    pub max_interrupters: u16,
    pub context64: bool,
    pub scratchpads: u16,
    pub pagesize: u32,
    /// First port and port count of the USB 2 protocol, from the
    /// Supported Protocol capabilities (7.2); (0, 0) if none was listed.
    pub usb2_ports: (u8, u8),
    pub usb3_ports: (u8, u8),
}

/// One event TRB, read off the ring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    pub ty: u32,
    pub param: u64,
    pub status: u32,
    pub control: u32,
}

impl Event {
    pub const fn code(&self) -> u8 {
        (self.status >> 24) as u8
    }
    pub const fn slot(&self) -> u8 {
        (self.control >> 24) as u8
    }
    pub const fn endpoint_id(&self) -> u8 {
        ((self.control >> 16) & 0x1f) as u8
    }
    /// Transfer events: bytes not transferred.
    pub const fn residual(&self) -> u32 {
        self.status & 0xff_ffff
    }
    /// Port status change events: the port.
    pub const fn port(&self) -> u8 {
        (self.param >> 24) as u8
    }
}

/// How to address a device (6.2.2, the slot context).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceSetup {
    /// Route string (bits 19:0): the port number at each hub tier.
    pub route: u32,
    pub speed: Speed,
    /// The root hub port the device is on or behind (1-based).
    pub root_port: u8,
    /// For a low- or full-speed device behind a high-speed hub: the hub's
    /// slot id and the hub port. The hub's TT think time is the hub's
    /// own slot context's business (6.2.2: TTT "shall be 0" for anything
    /// that is not a high-speed hub); the VL805 answered Parameter Error
    /// to a child slot that carried it, on the board, 12 Nov.
    pub parent: Option<(u8, u8)>,
    /// Endpoint zero's packet size.
    pub mps0: u16,
}

/// An interrupt endpoint to configure (6.2.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EndpointSetup {
    pub number: u8,
    /// IN (device to host), or OUT: an OUT endpoint is hv's addition, for
    /// the stream controller's pictures.
    pub input: bool,
    pub mps: u16,
    /// The Interval field: 2^n * 125 us (6.2.3.6).
    pub interval: u8,
}

/// Slot context fields of a hub (6.2.2 and 4.3.x "Configure the Hub").
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HubSetup {
    pub ports: u8,
    pub tt_think_time: u8,
    pub multi_tt: bool,
}

/// The xHCI interval field for an interrupt endpoint's bInterval
/// (6.2.3.6): full and low speed count frames (1 ms), and the field is
/// 2^n * 125 us, so n = 3 + log2(frames); high speed gives 2^(b-1)
/// microframes, so n = b - 1. Clamped to the table's range.
pub const fn interval_field(speed: Speed, b_interval: u8) -> u8 {
    match speed {
        Speed::High => {
            if b_interval == 0 {
                0
            } else if b_interval > 16 {
                15
            } else {
                b_interval - 1
            }
        }
        _ => {
            let frames = if b_interval == 0 { 1 } else { b_interval as u32 };
            (3 + (31 - frames.leading_zeros())) as u8
        }
    }
}

#[derive(Clone, Copy, Default)]
struct RingState {
    enqueue: usize,
    cycle: bool,
}

impl RingState {
    const fn fresh() -> Self {
        Self { enqueue: 0, cycle: true }
    }
}

#[derive(Clone, Copy)]
struct PendingIn {
    slot: u8,
    dci: u8,
    trb: u64,
    len: usize,
}

/// One pending interrupt IN per configured endpoint, at most.
const PENDING: usize = SLOTS * INT_EPS;
/// Events kept for a reader other than the one waiting. With an
/// interrupt IN pending on every endpoint of every slot, their
/// completions can all arrive while a command waits.
const STASH: usize = PENDING + 8 + if cfg!(feature = "usb-audio") { 2 * (RING_TRBS - 1) } else { 0 };
const COMMAND_TIMEOUT_US: u64 = 1_000_000;
const TRANSFER_TIMEOUT_US: u64 = 2_000_000;
const RESET_TIMEOUT_US: u64 = 1_000_000;
const PORT_RESET_TIMEOUT_US: u64 = 500_000;

fn addr<T>(p: *const T) -> u64 {
    p as usize as u64
}

pub struct Xhci<'a, B: Bus, D: Dma, C: Clock> {
    bus: &'a B,
    dma: &'a D,
    clock: &'a C,
    base: usize,
    op: usize,
    rt: usize,
    db: usize,
    mem: &'a mut Memory,
    info: Info,
    cmd: RingState,
    event_dequeue: usize,
    event_cycle: bool,
    rings: [[RingState; 1 + INT_EPS]; SLOTS + 1],
    /// Per slot, the device context index on each interrupt ring (0:
    /// the ring is free).
    endpoints: [[u8; INT_EPS]; SLOTS + 1],
    stash: [Option<Event>; STASH],
    dropped: u32, #[cfg(feature = "usb-audio")] iso: isoch::IsoState,
    pending: [Option<PendingIn>; PENDING], #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] control_pending: [Option<cooperative::ControlPending>; SLOTS + 1], #[cfg(feature = "usb-eth")] bulk_owner: [Option<(u8,u8)>; 2],
}

impl<'a, B: Bus, D: Dma, C: Clock> Xhci<'a, B, D, C> {
    /// Read the capability registers at `base` (BAR0 as the ARM sees it)
    /// and check they describe a controller this driver can run.
    pub fn new(bus: &'a B, dma: &'a D, clock: &'a C, base: usize, mem: &'a mut Memory) -> Result<Self, Error> {
        let cap = bus.read(base + reg::CAPLENGTH_HCIVERSION);
        let caplength = (cap & 0xff) as usize;
        let version = (cap >> 16) as u16;
        if cap == 0xffff_ffff || caplength < 0x1c || version < 0x0090 {
            return Err(Error::Unsupported("no xHCI capability registers at BAR0"));
        }
        let hcs1 = bus.read(base + reg::HCSPARAMS1);
        let hcs2 = bus.read(base + reg::HCSPARAMS2);
        let hcc1 = bus.read(base + reg::HCCPARAMS1);
        let dboff = (bus.read(base + reg::DBOFF) & !3) as usize;
        let rtsoff = (bus.read(base + reg::RTSOFF) & !0x1f) as usize;
        if dboff == 0 || rtsoff == 0 || dboff > 0xffff || rtsoff > 0xffff {
            return Err(Error::Unsupported("doorbell or runtime offset out of range"));
        }
        let info = Info {
            version,
            max_slots: (hcs1 & 0xff) as u8,
            max_ports: (hcs1 >> 24) as u8,
            max_interrupters: ((hcs1 >> 8) & 0x7ff) as u16,
            context64: hcc1 & (1 << 2) != 0,
            scratchpads: (((hcs2 >> 21) & 0x1f) << 5 | (hcs2 >> 27) & 0x1f) as u16,
            pagesize: 0,
            usb2_ports: (0, 0),
            usb3_ports: (0, 0),
        };
        if info.max_slots == 0 || info.max_ports == 0 {
            return Err(Error::Unsupported("controller reports no slots or no ports"));
        }
        Ok(Self {
            bus,
            dma,
            clock,
            base,
            op: base + caplength,
            rt: base + rtsoff,
            db: base + dboff,
            mem,
            info,
            cmd: RingState::fresh(),
            event_dequeue: 0,
            event_cycle: true,
            rings: [[RingState::fresh(); 1 + INT_EPS]; SLOTS + 1],
            endpoints: [[0; INT_EPS]; SLOTS + 1],
            stash: [None; STASH],
            dropped: 0, #[cfg(feature = "usb-audio")] iso: isoch::IsoState::new(),
            pending: [None; PENDING], #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] control_pending: [None; SLOTS + 1], #[cfg(feature = "usb-eth")] bulk_owner: [None; 2],
        })
    }

    pub fn info(&self) -> Info {
        self.info
    }

    /// Events that arrived for nobody and could not be kept.
    pub fn dropped_events(&self) -> u32 {
        self.dropped
    }

    fn op_read(&self, r: usize) -> u32 {
        self.bus.read(self.op + r)
    }
    fn op_write(&self, r: usize, v: u32) {
        self.bus.write(self.op + r, v)
    }
    fn write64(&self, at: usize, v: u64) {
        self.bus.write(at, v as u32);
        self.bus.write(at + 4, (v >> 32) as u32);
    }

    fn wait_until(&self, what: &'static str, timeout_us: u64, mut done: impl FnMut() -> bool) -> Result<(), Error> {
        let t0 = self.clock.micros();
        while !done() {
            if self.clock.micros() - t0 > timeout_us {
                return Err(Error::Timeout(what));
            }
            core::hint::spin_loop();
        }
        Ok(())
    }

    pub fn micros(&self) -> u64 {
        self.clock.micros()
    }

    pub fn delay_us(&self, us: u64) {
        let t0 = self.clock.micros();
        while self.clock.micros() - t0 < us {
            core::hint::spin_loop();
        }
    }

    /// 4.2: halt, reset, size the slots, point the controller at the
    /// device context array, the command ring and the event ring, and
    /// run. Then read the Supported Protocol capabilities for which ports
    /// are USB 2.
    pub fn start(&mut self) -> Result<Info, Error> {
        self.wait_until("controller not ready (CNR) before reset", RESET_TIMEOUT_US, || {
            self.op_read(reg::USBSTS) & reg::STS_NOT_READY == 0
        })?;
        if self.op_read(reg::USBCMD) & reg::CMD_RUN != 0 {
            self.op_write(reg::USBCMD, self.op_read(reg::USBCMD) & !reg::CMD_RUN);
            self.wait_until("controller did not halt", RESET_TIMEOUT_US, || self.op_read(reg::USBSTS) & reg::STS_HALTED != 0)?;
        }
        self.op_write(reg::USBCMD, reg::CMD_RESET);
        self.wait_until("reset did not complete (HCRST stays set)", RESET_TIMEOUT_US, || {
            self.op_read(reg::USBCMD) & reg::CMD_RESET == 0
        })?;
        self.wait_until("controller not ready (CNR) after reset", RESET_TIMEOUT_US, || {
            self.op_read(reg::USBSTS) & reg::STS_NOT_READY == 0
        })?;

        let ps = self.op_read(reg::PAGESIZE);
        if ps & 1 == 0 {
            return Err(Error::Unsupported("controller does not support 4 KB pages"));
        }
        self.info.pagesize = 4096;
        if self.info.scratchpads as usize > SCRATCH_MAX {
            return Err(Error::Unsupported("controller wants more scratchpad pages than offered"));
        }

        // 4.2 step 4 onward: slots, DCBAA (with the scratchpad index in
        // entry 0 when asked for), command ring, event ring.
        self.op_write(reg::CONFIG, self.info.max_slots as u32);
        let m = &mut *self.mem;
        m.dcbaa = [0; 256];
        m.scratch_index = [0; SCRATCH_MAX];
        for i in 0..self.info.scratchpads as usize {
            m.scratch_index[i] = addr(m.scratch.0[i].as_ptr());
        }
        if self.info.scratchpads > 0 {
            m.dcbaa[0] = addr(m.scratch_index.as_ptr());
        }
        m.cmd = [Trb::default(); CMD_TRBS];
        m.event = [Trb::default(); EVENT_TRBS];
        m.erst = [0; 8];
        m.erst[0] = addr(m.event.as_ptr());
        m.erst[1] = EVENT_TRBS as u64;
        self.dma.clean(m.dcbaa.as_ptr() as usize, 256 * 8);
        self.dma.clean(m.scratch_index.as_ptr() as usize, SCRATCH_MAX * 8);
        self.dma.clean(m.cmd.as_ptr() as usize, CMD_TRBS * 16);
        self.dma.clean(m.event.as_ptr() as usize, EVENT_TRBS * 16);
        self.dma.clean(m.erst.as_ptr() as usize, 64);
        self.cmd = RingState::fresh();
        self.event_dequeue = 0;
        self.event_cycle = true;
        self.stash = [None; STASH];
        self.pending = [None; PENDING];
        self.rings = [[RingState::fresh(); 1 + INT_EPS]; SLOTS + 1];
        self.endpoints = [[0; INT_EPS]; SLOTS + 1];

        let dcbaa = addr(self.mem.dcbaa.as_ptr());
        let cmd = addr(self.mem.cmd.as_ptr());
        let event = addr(self.mem.event.as_ptr());
        let erst = addr(self.mem.erst.as_ptr());
        self.write64(self.op + reg::DCBAAP, dcbaa);
        self.write64(self.op + reg::CRCR, cmd | reg::CRCR_RCS as u64);
        // 4.2 step 6: ERSTSZ, then ERDP, then ERSTBA last - its write is
        // what latches the segment table.
        self.bus.write(self.rt + reg::ERSTSZ, 1);
        self.write64(self.rt + reg::ERDP, event);
        self.write64(self.rt + reg::ERSTBA, erst);
        self.bus.write(self.rt + reg::IMOD, 0);
        self.bus.write(self.rt + reg::IMAN, 0);

        self.op_write(reg::USBCMD, reg::CMD_RUN);
        self.wait_until("controller did not leave the halted state", RESET_TIMEOUT_US, || {
            self.op_read(reg::USBSTS) & reg::STS_HALTED == 0
        })?;
        self.read_protocols();
        Ok(self.info)
    }

    /// The Supported Protocol capabilities (7.2): which ports speak USB 2
    /// and which USB 3. Walks the extended capability list from
    /// HCCPARAMS1.xECP, bounded so a broken list cannot loop.
    fn read_protocols(&mut self) {
        let mut at = ((self.bus.read(self.base + reg::HCCPARAMS1) >> 16) as usize) << 2;
        for _ in 0..32 {
            if at == 0 {
                break;
            }
            let dw0 = self.bus.read(self.base + at);
            if dw0 & 0xff == 2 {
                let major = (dw0 >> 24) & 0xff;
                let dw2 = self.bus.read(self.base + at + 8);
                let ports = ((dw2 & 0xff) as u8, ((dw2 >> 8) & 0xff) as u8);
                match major {
                    2 => self.info.usb2_ports = ports,
                    3 => self.info.usb3_ports = ports,
                    _ => {}
                }
            }
            let next = ((dw0 >> 8) & 0xff) as usize;
            if next == 0 {
                break;
            }
            at += next << 2;
        }
    }

    /// Whether `port` is a USB 2 port, per the protocol capabilities; true
    /// for every port when the controller listed none.
    pub fn is_usb2_port(&self, port: u8) -> bool {
        let (first, count) = self.info.usb2_ports;
        count == 0 || (port >= first && port < first + count)
    }

    pub fn usbsts(&self) -> u32 {
        self.op_read(reg::USBSTS)
    }

    // --- ports ---------------------------------------------------------

    pub fn port_status(&self, port: u8) -> u32 {
        self.op_read(reg::PORTSC + reg::PORT_STRIDE * (port as usize - 1))
    }

    fn port_write(&self, port: u8, bits: u32) {
        let keep = self.port_status(port) & reg::PORT_KEEP;
        self.op_write(reg::PORTSC + reg::PORT_STRIDE * (port as usize - 1), keep | bits);
    }

    /// Acknowledge a root port's change bits (write 1 to clear), keeping
    /// its power: for watching a USB 3 root port for a stick coming and
    /// going (hv's addition).
    pub fn port_ack(&mut self, port: u8) {
        self.port_write(port, reg::PORT_CHANGES);
    }

    /// Power the port if it is not, and give a device the 100 ms the USB
    /// specification allows it to show its connection after power.
    pub fn port_power(&mut self, port: u8) {
        if self.port_status(port) & reg::PORT_POWER == 0 {
            self.port_write(port, reg::PORT_POWER);
            self.delay_us(100_000);
        }
    }

    /// Reset the port (4.19.5: USB 2 ports need a reset before they
    /// enable) and read the attached device's speed from PORTSC.
    pub fn port_reset(&mut self, port: u8) -> Result<Speed, Error> {
        if self.port_status(port) & reg::PORT_CONNECTED == 0 {
            return Err(Error::NoDevice);
        }
        self.port_write(port, reg::PORT_RESET);
        self.wait_until("port reset did not complete", PORT_RESET_TIMEOUT_US, || {
            let sc = self.port_status(port);
            sc & reg::PORT_RESET == 0 && sc & (reg::PORT_RESET_CHANGE | reg::PORT_ENABLED) != 0
        })?;
        // Acknowledge the changes (write 1 to clear), keep PP.
        self.port_write(port, reg::PORT_CHANGES);
        let sc = self.port_status(port);
        if sc & reg::PORT_ENABLED == 0 {
            return Err(Error::NoDevice);
        }
        Speed::from_id((sc >> reg::PORT_SPEED_SHIFT) & 0xf).ok_or(Error::Unsupported("port reports a speed this driver does not handle"))
    }

    // --- rings and events ----------------------------------------------

    fn write_trb(&self, trb: *mut Trb, w: [u32; 4]) {
        unsafe {
            write_volatile(&mut (*trb).0[0], w[0]);
            write_volatile(&mut (*trb).0[1], w[1]);
            write_volatile(&mut (*trb).0[2], w[2]);
            // The cycle bit's word last: it is what hands the TRB over.
            write_volatile(&mut (*trb).0[3], w[3]);
        }
        self.dma.clean(trb as usize, 16);
    }

    /// Append a TRB to a ring, placing a link TRB back to the start when
    /// the last slot is reached (4.9.2.2: the link carries Toggle Cycle,
    /// and our cycle state flips with it). The TRB's address, which its
    /// completion event will name.
    fn push(&self, ring: *mut Trb, len: usize, state: &mut RingState, mut w: [u32; 4]) -> u64 {
        if state.enqueue == len - 1 {
            let base = addr(ring);
            let link = [base as u32, (base >> 32) as u32, 0, trb::control(trb::LINK) | trb::TOGGLE_CYCLE | state.cycle as u32];
            self.write_trb(unsafe { ring.add(state.enqueue) }, link);
            state.enqueue = 0;
            state.cycle = !state.cycle;
        }
        w[3] = (w[3] & !trb::CYCLE) | state.cycle as u32;
        let at = unsafe { ring.add(state.enqueue) };
        self.write_trb(at, w);
        state.enqueue += 1;
        addr(at)
    }

    fn doorbell(&self, slot: u8, dci: u8) {
        self.bus.write(self.db + 4 * slot as usize, dci as u32);
    }

    /// The next event on the ring, if the controller has written one
    /// (4.9.4: ours while its cycle bit matches our consumer cycle state).
    fn next_event(&mut self) -> Option<Event> {
        let at = unsafe { self.mem.event.as_ptr().add(self.event_dequeue) };
        self.dma.invalidate(at as usize, 16);
        let w3 = unsafe { read_volatile(&(*at).0[3]) };
        if (w3 & trb::CYCLE != 0) != self.event_cycle {
            return None;
        }
        let w0 = unsafe { read_volatile(&(*at).0[0]) };
        let w1 = unsafe { read_volatile(&(*at).0[1]) };
        let w2 = unsafe { read_volatile(&(*at).0[2]) };
        self.event_dequeue += 1;
        if self.event_dequeue == EVENT_TRBS {
            self.event_dequeue = 0;
            self.event_cycle = !self.event_cycle;
        }
        let next = addr(unsafe { self.mem.event.as_ptr().add(self.event_dequeue) });
        self.write64(self.rt + reg::ERDP, next | reg::ERDP_BUSY as u64);
        Some(Event { ty: trb::ty(w3), param: w0 as u64 | (w1 as u64) << 32, status: w2, control: w3 })
    }

    fn stash(&mut self, e: Event) {
        match self.stash.iter_mut().find(|s| s.is_none()) {
            Some(slot) => *slot = Some(e),
            None => self.dropped += 1,
        }
    }

    fn take_stashed(&mut self, matches: &impl Fn(&Event) -> bool) -> Option<Event> {
        for s in &mut self.stash {
            if s.is_some_and(|e| matches(&e)) {
                return s.take();
            }
        }
        None
    }

    /// Wait for the event `matches` picks, keeping the others for their
    /// readers.
    fn wait_event(&mut self, what: &'static str, timeout_us: u64, matches: impl Fn(&Event) -> bool) -> Result<Event, Error> {
        if let Some(e) = self.take_stashed(&matches) {
            return Ok(e);
        }
        let t0 = self.clock.micros();
        loop {
            match self.next_event() {
                Some(e) if matches(&e) => return Ok(e),
                Some(e) => self.stash(e),
                None => {
                    if self.clock.micros() - t0 > timeout_us {
                        return Err(Error::Timeout(what));
                    }
                    core::hint::spin_loop();
                }
            }
        }
    }

    /// Any event waiting that no transfer or command is: a port status
    /// change, typically.
    #[allow(unused_braces)] // the braces hold cfg-gated early returns
    pub fn poll_event(&mut self) -> Option<Event> {
        let pending = self.pending; #[cfg(feature = "usb-audio")] let iso = self.iso.endpoints(); #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] let controls = self.control_pending;
        let other = |e: &Event| { #[cfg(any(feature = "usb-eth", feature = "usb-audio"))] if e.ty == trb::TRANSFER_EVENT && controls.iter().flatten().any(|p| p.data == Some(e.param) || p.status == e.param) { return false; } { #[cfg(feature = "usb-audio")] if (e.ty == trb::TRANSFER_EVENT && iso.contains(&(e.slot(), e.endpoint_id()))) || e.ty == trb::COMMAND_COMPLETION { return false; } !(e.ty == trb::TRANSFER_EVENT && pending.iter().flatten().any(|p| p.trb == e.param)) } };
        if let Some(e) = self.take_stashed(&other) {
            return Some(e);
        }
        match self.next_event() {
            Some(e) if other(&e) => Some(e),
            Some(e) => {
                self.stash(e);
                None
            }
            None => None,
        }
    }

    /// Issue a command and wait for its completion event; the event, or
    /// its completion code as an error.
    fn command(&mut self, what: &'static str, w: [u32; 4]) -> Result<Event, Error> {
        let ring = self.mem.cmd.as_ptr() as *mut Trb;
        let mut state = self.cmd;
        let at = self.push(ring, CMD_TRBS, &mut state, w);
        self.cmd = state;
        self.doorbell(0, 0);
        let e = self.wait_event(what, COMMAND_TIMEOUT_US, |e| e.ty == trb::COMMAND_COMPLETION && e.param == at)?;
        if e.code() != code::SUCCESS {
            return Err(Error::from_code(e.code()));
        }
        Ok(e)
    }

    pub fn noop(&mut self) -> Result<(), Error> {
        self.command("no-op command never completed", [0, 0, 0, trb::control(trb::NOOP_COMMAND)]).map(|_| ())
    }

    // --- slots and contexts --------------------------------------------

    fn ctx_words(&self) -> usize {
        if self.info.context64 { 16 } else { 8 }
    }

    /// 4.3.2: a slot id from the controller, 1 to MaxSlots. This driver
    /// has memory for [`SLOTS`]; a controller handing out more is
    /// reported rather than indexed.
    pub fn enable_slot(&mut self) -> Result<u8, Error> {
        let e = self.command("Enable Slot never completed", [0, 0, 0, trb::control(trb::ENABLE_SLOT)])?;
        let slot = e.slot();
        if slot == 0 || slot as usize > SLOTS {
            return Err(Error::Unsupported("slot id outside this driver's memory"));
        }
        self.rings[slot as usize] = [RingState::fresh(); 1 + INT_EPS];
        self.endpoints[slot as usize] = [0; INT_EPS]; #[cfg(feature = "usb-eth")] { self.control_pending[slot as usize] = None; for owner in &mut self.bulk_owner { if owner.is_some_and(|(s,_)| s == slot) { *owner = None; } } self.stash.iter_mut().filter(|s| s.is_some_and(|e| e.ty == trb::TRANSFER_EVENT && e.slot() == slot)).for_each(|s| *s = None); }
        Ok(slot)
    }

    /// 4.6.4, Disable Slot: the controller stops every endpoint of the
    /// slot and forgets it; its transfers are not completed. Ours are
    /// forgotten with it, and the device context entry cleared so a
    /// later Enable Slot of the same id starts clean.
    pub fn disable_slot(&mut self, slot: u8) -> Result<(), Error> {
        if slot == 0 || slot as usize > SLOTS {
            return Err(Error::Unsupported("slot id outside this driver's memory"));
        }
        for p in self.pending.iter_mut() {
            if p.is_some_and(|p| p.slot == slot) {
                *p = None;
            }
        }
        self.endpoints[slot as usize] = [0; INT_EPS];
        let r = self.command("Disable Slot never completed", [0, 0, 0, trb::control(trb::DISABLE_SLOT) | (slot as u32) << 24]).map(|_| ()); #[cfg(feature = "usb-eth")] self.discard_slot_events(slot);
        self.mem.dcbaa[slot as usize] = 0;
        self.dma.clean(self.mem.dcbaa.as_ptr() as usize + slot as usize * 8, 8);
        r
    }

    /// The frame number (1 ms) from MFINDEX, which counts microframes in
    /// 14 bits (5.5.1); 11 bits of frame, as USB's SOF carries.
    pub fn frame_number(&self) -> u16 {
        ((self.bus.read(self.rt + reg::MFINDEX) >> 3) & 0x7ff) as u16
    }

    /// 4.3.3 and 4.3.4: the input context for the device's slot and
    /// control endpoint, the device context entry, and Address Device
    /// with BSR clear - the controller sends SET_ADDRESS itself. The
    /// address it chose.
    pub fn address_device(&mut self, slot: u8, d: &DeviceSetup) -> Result<u8, Error> {
        let cw = self.ctx_words();
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.input = [0; CONTEXT_WORDS * (CONTEXTS + 1)];
        sm.output = [0; CONTEXT_WORDS * CONTEXTS];
        sm.rings[0] = Ring([Trb::default(); RING_TRBS]);
        // Input control context: add the slot (A0) and endpoint 0 (A1).
        sm.input[1] = 0b11;
        // Slot context (6.2.2): route, speed, one context entry (EP0),
        // the root port, and the TT fields for a slow device behind a
        // high-speed hub.
        let s = cw;
        sm.input[s] = (d.route & 0xf_ffff) | (d.speed as u32) << 20 | 1 << 27;
        sm.input[s + 1] = (d.root_port as u32) << 16;
        if let Some((hub_slot, hub_port)) = d.parent
            && d.speed != Speed::High {
            sm.input[s + 2] = hub_slot as u32 | (hub_port as u32) << 8;
        }
        // Endpoint 0 (6.2.3): control, 3 retries, the ring with DCS 1.
        let e = 2 * cw;
        let ring0 = addr(sm.rings[0].0.as_ptr());
        sm.input[e + 1] = 3 << 1 | ep_type::CONTROL << 3 | (d.mps0 as u32) << 16;
        sm.input[e + 2] = ring0 as u32 | 1;
        sm.input[e + 3] = (ring0 >> 32) as u32;
        sm.input[e + 4] = 8;
        let input = addr(sm.input.as_ptr());
        let output = addr(sm.output.as_ptr());
        let (ip, op, rp) = (sm.input.as_ptr() as usize, sm.output.as_ptr() as usize, sm.rings[0].0.as_ptr() as usize);
        self.dma.clean(ip, CONTEXT_WORDS * (CONTEXTS + 1) * 4);
        self.dma.clean(op, CONTEXT_WORDS * CONTEXTS * 4);
        self.dma.clean(rp, RING_TRBS * 16);
        self.mem.dcbaa[slot as usize] = output;
        self.dma.clean(self.mem.dcbaa.as_ptr() as usize + slot as usize * 8, 8);
        self.rings[slot as usize][0] = RingState::fresh();
        self.command(
            "Address Device never completed",
            [input as u32, (input >> 32) as u32, 0, trb::control(trb::ADDRESS_DEVICE) | (slot as u32) << 24],
        )?;
        Ok(self.output_slot_context(slot)[3] as u8)
    }

    /// The device's slot context as the controller keeps it.
    fn output_slot_context(&mut self, slot: u8) -> [u32; 8] {
        let cw = self.ctx_words();
        let sm = &mut self.mem.slots[slot as usize - 1];
        let p = sm.output.as_ptr() as usize;
        self.dma.invalidate(p, cw * 4);
        let mut out = [0; 8];
        for (k, w) in out.iter_mut().enumerate() {
            *w = unsafe { read_volatile(&sm.output[k]) };
        }
        out
    }

    fn output_endpoint_context(&mut self, slot: u8, dci: u8) -> [u32; 8] {
        let cw = self.ctx_words();
        let sm = &mut self.mem.slots[slot as usize - 1];
        let at = dci as usize * cw;
        let p = sm.output.as_ptr() as usize + at * 4;
        self.dma.invalidate(p, cw * 4);
        let mut out = [0; 8];
        for (k, w) in out.iter_mut().enumerate() {
            *w = unsafe { read_volatile(&sm.output[at + k]) };
        }
        out
    }

    /// 4.6.7, Evaluate Context: endpoint zero's packet size once the
    /// device descriptor has said what it really is.
    pub fn set_mps0(&mut self, slot: u8, mps: u16) -> Result<(), Error> {
        let cw = self.ctx_words();
        let ep0 = self.output_endpoint_context(slot, 1);
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.input = [0; CONTEXT_WORDS * (CONTEXTS + 1)];
        sm.input[1] = 1 << 1;
        let e = 2 * cw;
        sm.input[e..e + 8].copy_from_slice(&ep0);
        sm.input[e] = 0;
        sm.input[e + 1] = (ep0[1] & 0xffff) | (mps as u32) << 16;
        let input = addr(sm.input.as_ptr());
        self.dma.clean(sm.input.as_ptr() as usize, CONTEXT_WORDS * (CONTEXTS + 1) * 4);
        self.command(
            "Evaluate Context never completed",
            [input as u32, (input >> 32) as u32, 0, trb::control(trb::EVALUATE_CONTEXT) | (slot as u32) << 24],
        )?;
        Ok(())
    }

    /// 4.6.6, Configure Endpoint: an interrupt IN endpoint on a ring of
    /// its own and, for a hub, the slot's hub fields. The endpoint's
    /// device context index, to poll with. An endpoint already
    /// configured on the slot is left as it is (adding it again would
    /// need its drop flag too, 6.2.5.1) and its index returned.
    pub fn configure(&mut self, slot: u8, ep: Option<EndpointSetup>, hub: Option<HubSetup>) -> Result<u8, Error> {
        self.configure_endpoint(slot, ep, None, hub)
    }

    /// The same for a bulk endpoint (hv's addition, for a USB stick): its
    /// own ring among the slot's [`INT_EPS`], bulk type, no interval, and
    /// at SuperSpeed the companion's burst. Its device context index.
    pub fn configure_bulk(&mut self, slot: u8, number: u8, input: bool, mps: u16, burst: u8) -> Result<u8, Error> {
        self.configure_endpoint(slot, Some(EndpointSetup { number, input, mps, interval: 0 }), Some(burst), None)
    }

    /// `bulk`: None for an interrupt endpoint, else its burst.
    fn configure_endpoint(&mut self, slot: u8, ep: Option<EndpointSetup>, bulk: Option<u8>, hub: Option<HubSetup>) -> Result<u8, Error> {
        let cw = self.ctx_words();
        let wanted = ep.map_or(0, |e| e.number * 2 + e.input as u8);
        let known = wanted != 0 && self.ring_of(slot, wanted).is_some();
        if known && hub.is_none() {
            return Ok(wanted);
        }
        let ep = if known { None } else { ep };
        let ring_index = match ep {
            Some(_) => match self.endpoints[slot as usize].iter().position(|&d| d == 0) {
                Some(i) => i + 1,
                None => return Err(Error::Unsupported("no interrupt ring left on this slot")),
            },
            None => 0,
        };
        let dci = if ep.is_some() { wanted } else { 0 };
        let slot_ctx = self.output_slot_context(slot);
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.input = [0; CONTEXT_WORDS * (CONTEXTS + 1)];
        sm.input[1] = 1 | if dci > 0 { 1 << dci } else { 0 };
        let s = cw;
        // The slot context as the controller has it, with the fields
        // this command may change (6.2.2.2): context entries, and the
        // hub fields.
        sm.input[s..s + 8].copy_from_slice(&slot_ctx);
        sm.input[s + 3] = 0;
        let entries = ((slot_ctx[0] >> 27) & 0x1f).max(dci as u32).max(1);
        sm.input[s] = (slot_ctx[0] & !(0x1f << 27)) | entries << 27;
        if let Some(h) = hub {
            sm.input[s] |= 1 << 26 | (h.multi_tt as u32) << 25;
            sm.input[s + 1] = (slot_ctx[1] & 0x00ff_ffff) | (h.ports as u32) << 24;
            sm.input[s + 2] = (slot_ctx[2] & !(3 << 16)) | (h.tt_think_time as u32 & 3) << 16;
        }
        if let Some(e) = ep {
            sm.rings[ring_index] = Ring([Trb::default(); RING_TRBS]);
            let ring = addr(sm.rings[ring_index].0.as_ptr());
            let at = (dci as usize + 1) * cw;
            sm.input[at] = (e.interval as u32 & 0xff) << 16;
            let ty = match (bulk.is_some(), e.input) {
                (false, true) => ep_type::INTERRUPT_IN,
                (false, false) => ep_type::INTERRUPT_OUT,
                (true, true) => ep_type::BULK_IN,
                (true, false) => ep_type::BULK_OUT,
            };
            let burst = bulk.unwrap_or(0) as u32;
            sm.input[at + 1] = 3 << 1 | ty << 3 | burst << 8 | (e.mps as u32) << 16;
            sm.input[at + 2] = ring as u32 | 1;
            sm.input[at + 3] = (ring >> 32) as u32;
            // Average TRB length; a bulk endpoint has no ESIT payload
            // (6.2.3.8: 3 KB is the suggested average for bulk).
            sm.input[at + 4] = if bulk.is_some() { 3072 } else { e.mps as u32 | (e.mps as u32) << 16 };
            self.dma.clean(sm.rings[ring_index].0.as_ptr() as usize, RING_TRBS * 16);
        }
        let input = addr(sm.input.as_ptr());
        self.dma.clean(sm.input.as_ptr() as usize, CONTEXT_WORDS * (CONTEXTS + 1) * 4);
        if ep.is_some() {
            self.rings[slot as usize][ring_index] = RingState::fresh();
        }
        self.command(
            "Configure Endpoint never completed",
            [input as u32, (input >> 32) as u32, 0, trb::control(trb::CONFIGURE_ENDPOINT) | (slot as u32) << 24],
        )?;
        if ep.is_some() {
            self.endpoints[slot as usize][ring_index - 1] = dci;
        }
        Ok(wanted)
    }

    /// The interrupt ring (1..) an endpoint was configured on.
    fn ring_of(&self, slot: u8, dci: u8) -> Option<usize> {
        if slot == 0 || slot as usize > SLOTS || dci < 2 {
            return None;
        }
        self.endpoints[slot as usize].iter().position(|&d| d == dci).map(|i| i + 1)
    }

    // --- transfers -----------------------------------------------------

    /// A control transfer on endpoint 0 (4.11.2.2): setup, data (if any,
    /// with an event on a short packet so the length received is known),
    /// status. Bytes received for an IN transfer. A STALL leaves the
    /// endpoint halted; [`recover_ep0`] brings it back.
    pub fn control(&mut self, slot: u8, setup: Setup, data: &mut [u8]) -> Result<usize, Error> {
        let len = setup.length as usize;
        if len > DATA_BYTES || len > data.len() {
            return Err(Error::Unsupported("control transfer longer than the data buffer"));
        }
        let input = setup.device_to_host();
        let sm = &mut self.mem.slots[slot as usize - 1];
        let buf = sm.data.as_mut_ptr();
        if len > 0 && !input {
            sm.data[..len].copy_from_slice(&data[..len]);
        }
        // Clean either way: for an IN, a dirty line of ours evicted later
        // would land on top of the device's bytes.
        self.dma.clean(buf as usize, DATA_BYTES);
        if input {
            self.dma.invalidate(buf as usize, DATA_BYTES);
        }
        let ring = self.mem.slots[slot as usize - 1].rings[0].0.as_ptr() as *mut Trb;
        let mut state = self.rings[slot as usize][0];
        let sb = setup.bytes();
        let trt = if len == 0 {
            trb::TRT_NO_DATA
        } else if input {
            trb::TRT_IN
        } else {
            trb::TRT_OUT
        };
        self.push(
            ring,
            RING_TRBS,
            &mut state,
            [
                u32::from_le_bytes([sb[0], sb[1], sb[2], sb[3]]),
                u32::from_le_bytes([sb[4], sb[5], sb[6], sb[7]]),
                8,
                trb::control(trb::SETUP) | trb::IMMEDIATE_DATA | trt,
            ],
        );
        let data_trb = (len > 0).then(|| {
            let b = buf as u64;
            self.push(
                ring,
                RING_TRBS,
                &mut state,
                [
                    b as u32,
                    (b >> 32) as u32,
                    len as u32,
                    trb::control(trb::DATA) | trb::INTERRUPT_ON_COMPLETION | trb::INTERRUPT_ON_SHORT | if input { trb::DIR_IN } else { 0 },
                ],
            )
        });
        // Status stage direction is the opposite of the data's; IN when
        // there was no data (table 4-7).
        let status_dir = if len == 0 || !input { trb::DIR_IN } else { 0 };
        let status_trb = self.push(ring, RING_TRBS, &mut state, [0, 0, 0, trb::control(trb::STATUS) | trb::INTERRUPT_ON_COMPLETION | status_dir]);
        self.rings[slot as usize][0] = state;
        self.doorbell(slot, 1);

        let mut got = len;
        if let Some(dt) = data_trb {
            let e = self.wait_event("control data stage never completed", TRANSFER_TIMEOUT_US, |e| {
                e.ty == trb::TRANSFER_EVENT && e.param == dt
            })?;
            match e.code() {
                code::SUCCESS | code::SHORT_PACKET => got = len.saturating_sub(e.residual() as usize),
                c => return Err(Error::from_code(c)),
            }
        }
        let e = self.wait_event("control status stage never completed", TRANSFER_TIMEOUT_US, |e| {
            e.ty == trb::TRANSFER_EVENT && e.param == status_trb
        })?;
        if e.code() != code::SUCCESS && e.code() != code::SHORT_PACKET {
            return Err(Error::from_code(e.code()));
        }
        if input && got > 0 {
            self.dma.invalidate(buf as usize, DATA_BYTES);
            let sm = &mut self.mem.slots[slot as usize - 1];
            for k in 0..got {
                data[k] = unsafe { read_volatile(&sm.data[k]) };
            }
        }
        Ok(got)
    }

    /// After a STALL on endpoint 0 (4.6.8, 4.6.10): Reset Endpoint, then
    /// Set TR Dequeue Pointer to where our enqueue is, so the next
    /// transfer starts clean.
    pub fn recover_ep0(&mut self, slot: u8) -> Result<(), Error> {
        self.reset_endpoint(slot, 1)
    }

    /// The same for any endpoint the controller halted: a STALL, or a
    /// transaction error once its retries ran out (4.10.2.1 - xHCI halts
    /// the endpoint for both, where DWC2 just reports the error and the
    /// next transfer may go). A transfer pending on it is forgotten: the
    /// controller will not complete it.
    pub fn reset_endpoint(&mut self, slot: u8, dci: u8) -> Result<(), Error> {
        let index = if dci == 1 {
            0
        } else {
            match self.ring_of(slot, dci) {
                Some(i) => i,
                None => return Err(Error::Unsupported("endpoint not configured")),
            }
        };
        for p in self.pending.iter_mut() {
            if p.is_some_and(|p| p.slot == slot && p.dci == dci) {
                *p = None;
            }
        }
        let target = (dci as u32) << 16 | (slot as u32) << 24;
        // Context State Error: the endpoint was not halted (a transfer
        // stopped some other way); the dequeue pointer still moves.
        match self.command("Reset Endpoint never completed", [0, 0, 0, trb::control(trb::RESET_ENDPOINT) | target]) {
            Ok(_) | Err(Error::Code(code::CONTEXT_STATE)) => {}
            Err(e) => return Err(e),
        }
        let state = self.rings[slot as usize][index];
        let ring = addr(self.mem.slots[slot as usize - 1].rings[index].0.as_ptr());
        let deq = (ring + state.enqueue as u64 * 16) | state.cycle as u64;
        self.command("Set TR Dequeue Pointer never completed", [deq as u32, (deq >> 32) as u32, 0, trb::control(trb::SET_TR_DEQUEUE) | target])?;
        Ok(())
    }

    /// One bulk transfer on `dci` of `slot`, waited for (hv's addition,
    /// for a USB stick's Bulk-Only Transport): `data` goes out on an OUT
    /// endpoint, or up to `data.len()` bytes come back into it on an IN.
    /// The bytes moved. At most [`BULK_BYTES`], through the one bulk
    /// buffer, so always a single Normal TRB (4.11.7.1).
    ///
    /// Waited for rather than queued and polled as the interrupt
    /// transfers are: a mass storage command is three of these in strict
    /// order, and the network core reads a file only when asked to. Other
    /// endpoints' completions arriving meanwhile (the stream controller's
    /// reports) are stashed for their own polls.
    ///
    /// A STALL leaves the endpoint halted: the caller clears the device's
    /// side (CLEAR_FEATURE ENDPOINT_HALT) and [`reset_endpoint`]s ours. A
    /// transfer that never completes is stopped (Stop Endpoint, 4.6.9)
    /// and the ring moved past it, so the next transfer starts clean.
    pub fn bulk(&mut self, slot: u8, dci: u8, data: &mut [u8], timeout_us: u64) -> Result<usize, Error> {
        let input = dci & 1 != 0;
        if !input { return self.bulk_out(slot, dci, data, timeout_us); }
        let got = self.bulk_transfer(slot, dci, data.len(), timeout_us)?;
        if got > 0 {
            self.dma.invalidate(self.mem.bulk.0.as_ptr() as usize, got);
            for (k, byte) in data[..got].iter_mut().enumerate() {
                *byte = unsafe { read_volatile(&self.mem.bulk.0[k]) };
            }
        }
        Ok(got)
    }

    /// Immutable OUT bytes, copied directly into the controller's DMA buffer.
    /// Both a CBW and a full SCSI data stage use this path, without a second
    /// stack buffer or truncating the payload to the size of a CBW.
    pub fn bulk_out(&mut self, slot: u8, dci: u8, data: &[u8], timeout_us: u64) -> Result<usize, Error> {
        if dci & 1 != 0 || data.len() > BULK_BYTES {
            return Err(Error::Unsupported("invalid bulk OUT"));
        }
        self.mem.bulk.0[..data.len()].copy_from_slice(data);
        self.bulk_transfer(slot, dci, data.len(), timeout_us)
    }

    fn bulk_transfer(&mut self, slot: u8, dci: u8, len: usize, timeout_us: u64) -> Result<usize, Error> {
        let Some(index) = self.ring_of(slot, dci) else {
            return Err(Error::Unsupported("endpoint not configured"));
        };
        let input = dci & 1 != 0;
        if len > BULK_BYTES {
            return Err(Error::Unsupported("a bulk transfer longer than the bulk buffer"));
        }
        let buf = self.mem.bulk.0.as_mut_ptr() as usize;
        self.dma.clean(buf, len.max(1));
        if input {
            self.dma.invalidate(buf, len.max(1));
        }
        let ring = self.mem.slots[slot as usize - 1].rings[index].0.as_ptr() as *mut Trb;
        let mut state = self.rings[slot as usize][index];
        let flags = trb::INTERRUPT_ON_COMPLETION | if input { trb::INTERRUPT_ON_SHORT } else { 0 };
        let trb = self.push(ring, RING_TRBS, &mut state, [buf as u32, (buf as u64 >> 32) as u32, len as u32, trb::control(trb::NORMAL) | flags]);
        self.rings[slot as usize][index] = state;
        self.doorbell(slot, dci);
        let e = match self.wait_event("bulk transfer never completed", timeout_us, |e| e.ty == trb::TRANSFER_EVENT && e.param == trb) {
            Ok(e) => e,
            Err(e) => {
                let target = (dci as u32) << 16 | (slot as u32) << 24;
                let _ = self.command("Stop Endpoint never completed", [0, 0, 0, trb::control(trb::STOP_ENDPOINT) | target]);
                // The stopped transfer's own event, if the stop raced it.
                let _ = self.take_stashed(&|e: &Event| e.ty == trb::TRANSFER_EVENT && e.param == trb);
                let _ = self.reset_endpoint(slot, dci);
                return Err(e);
            }
        };
        match e.code() {
            code::SUCCESS | code::SHORT_PACKET => {
                let got = len.saturating_sub(e.residual() as usize);
                Ok(got)
            }
            c => Err(Error::from_code(c)),
        }
    }

    /// Queue one IN transfer of up to `len` bytes on the interrupt
    /// endpoint `dci` of `slot` (a Normal TRB, 6.4.1.1), to be collected
    /// by [`interrupt_poll_on`](Self::interrupt_poll_on). One at a time
    /// per endpoint; endpoints run side by side.
    pub fn interrupt_start(&mut self, slot: u8, dci: u8, len: usize) -> Result<(), Error> {
        let Some(index) = self.ring_of(slot, dci) else {
            return Err(Error::Unsupported("endpoint not configured"));
        };
        if self.pending.iter().flatten().any(|p| p.slot == slot && p.dci == dci) {
            return Err(Error::Unsupported("an interrupt transfer is already pending"));
        }
        let Some(free) = self.pending.iter().position(|p| p.is_none()) else {
            return Err(Error::Unsupported("too many interrupt transfers pending"));
        };
        let len = len.min(REPORT_BYTES);
        let sm = &mut self.mem.slots[slot as usize - 1];
        let buf = sm.reports[index - 1].as_mut_ptr() as usize;
        self.dma.clean(buf, REPORT_BYTES);
        self.dma.invalidate(buf, REPORT_BYTES);
        let ring = self.mem.slots[slot as usize - 1].rings[index].0.as_ptr() as *mut Trb;
        let mut state = self.rings[slot as usize][index];
        let trb = self.push(
            ring,
            RING_TRBS,
            &mut state,
            [buf as u32, (buf as u64 >> 32) as u32, len as u32, trb::control(trb::NORMAL) | trb::INTERRUPT_ON_COMPLETION | trb::INTERRUPT_ON_SHORT],
        );
        self.rings[slot as usize][index] = state;
        self.pending[free] = Some(PendingIn { slot, dci, trb, len });
        self.doorbell(slot, dci);
        Ok(())
    }

    /// Queue one OUT transfer of `data` on the interrupt OUT endpoint
    /// `dci` of `slot` (hv's addition: a Normal TRB with the data, 6.4.1.1),
    /// collected as an IN is, by [`interrupt_poll_on`](Self::interrupt_poll_on),
    /// whose byte count is then what was sent. One at a time per endpoint.
    pub fn interrupt_out_start(&mut self, slot: u8, dci: u8, data: &[u8]) -> Result<(), Error> {
        let Some(index) = self.ring_of(slot, dci) else {
            return Err(Error::Unsupported("endpoint not configured"));
        };
        if dci & 1 != 0 {
            return Err(Error::Unsupported("not an OUT endpoint"));
        }
        if data.len() > REPORT_BYTES || data.is_empty() {
            return Err(Error::Unsupported("an OUT transfer longer than the report buffer"));
        }
        if self.pending.iter().flatten().any(|p| p.slot == slot && p.dci == dci) {
            return Err(Error::Unsupported("an interrupt transfer is already pending"));
        }
        let Some(free) = self.pending.iter().position(|p| p.is_none()) else {
            return Err(Error::Unsupported("too many interrupt transfers pending"));
        };
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.reports[index - 1][..data.len()].copy_from_slice(data);
        let buf = sm.reports[index - 1].as_ptr() as usize;
        self.dma.clean(buf, REPORT_BYTES);
        let ring = self.mem.slots[slot as usize - 1].rings[index].0.as_ptr() as *mut Trb;
        let mut state = self.rings[slot as usize][index];
        let len = data.len();
        let trb = self.push(
            ring,
            RING_TRBS,
            &mut state,
            [buf as u32, (buf as u64 >> 32) as u32, len as u32, trb::control(trb::NORMAL) | trb::INTERRUPT_ON_COMPLETION],
        );
        self.rings[slot as usize][index] = state;
        self.pending[free] = Some(PendingIn { slot, dci, trb, len });
        self.doorbell(slot, dci);
        Ok(())
    }

    /// The pending interrupt transfer's outcome on `slot`/`dci`, if it
    /// has one: the bytes received into `out`. None while the device has
    /// nothing to say, or nothing is pending there.
    pub fn interrupt_poll_on(&mut self, slot: u8, dci: u8, out: &mut [u8]) -> Option<Result<usize, Error>> {
        let at = self.pending.iter().position(|p| p.is_some_and(|p| p.slot == slot && p.dci == dci))?;
        let p = self.pending[at]?;
        let matches = |e: &Event| e.ty == trb::TRANSFER_EVENT && e.param == p.trb;
        let e = match self.take_stashed(&matches) {
            Some(e) => e,
            None => loop {
                // Drain what has arrived: completions for other pending
                // endpoints are kept for their own polls.
                match self.next_event() {
                    Some(e) if matches(&e) => break e,
                    Some(e) => self.stash(e),
                    None => return None,
                }
            },
        };
        self.pending[at] = None;
        match e.code() {
            code::SUCCESS | code::SHORT_PACKET => {
                let index = self.ring_of(slot, dci).unwrap_or(1);
                let got = p.len.saturating_sub(e.residual() as usize);
                if dci & 1 == 0 {
                    // An OUT: what was sent, nothing to read back.
                    return Some(Ok(got));
                }
                let got = got.min(out.len());
                let sm = &mut self.mem.slots[slot as usize - 1];
                let buf = sm.reports[index - 1].as_ptr() as usize;
                self.dma.invalidate(buf, REPORT_BYTES);
                for k in 0..got {
                    out[k] = unsafe { read_volatile(&sm.reports[index - 1][k]) };
                }
                Some(Ok(got))
            }
            c => Some(Err(Error::from_code(c))),
        }
    }

    /// The first pending interrupt transfer's outcome: what stage (d)'s
    /// single keyboard endpoint polls with.
    pub fn interrupt_poll(&mut self, out: &mut [u8]) -> Option<Result<usize, Error>> {
        let (slot, dci) = self.pending_endpoint()?;
        self.interrupt_poll_on(slot, dci, out)
    }

    /// Whether an interrupt transfer is waiting on the device.
    pub fn interrupt_pending(&self) -> bool {
        self.pending.iter().any(|p| p.is_some())
    }

    /// Whether one is waiting on this endpoint.
    pub fn interrupt_pending_on(&self, slot: u8, dci: u8) -> bool {
        self.pending.iter().flatten().any(|p| p.slot == slot && p.dci == dci)
    }

    /// The first pending transfer's endpoint, for a caller that wants to
    /// know what it would be dropping.
    pub fn pending_endpoint(&self) -> Option<(u8, u8)> {
        self.pending.iter().flatten().next().map(|p| (p.slot, p.dci))
    }
}

#[cfg(any(feature = "usb-eth", feature = "usb-audio"))]
#[path = "cooperative.rs"] mod cooperative;

#[cfg(feature = "usb-audio")]
#[path = "isoch.rs"] pub mod isoch;
