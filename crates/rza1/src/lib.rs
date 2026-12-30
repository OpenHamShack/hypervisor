//! The Renesas RZ/A1H as a guest sees it: its memory map, its CPU's
//! identity, and its peripherals as `hv_core::mmio::Device`s.
//!
//! Ported from icom-emu's hw/rza1 (our own MIT code), model by model, as
//! the firmware reaches them; the rest of the SoC is unmapped, and every
//! access to it is logged and reads as zero. `Soc` holds the models and
//! the GIC and is what the hypervisor calls; notes/porting.md says how a
//! model is added.
//!
//! What differs between radios built on this SoC (the IC-7300, IC-9700,
//! IC-705) is in `SocParams`, supplied by the radio crate; nothing here
//! knows which radio it is in.
#![cfg_attr(not(test), no_std)]

pub mod adc;
pub mod bsc;
pub mod axi_cache;
pub mod cpg;
pub mod dmac;
pub mod ether;
pub mod dstby;
pub mod fifo;
pub mod gpio;
pub mod l2c;
pub mod map;
pub mod mtu2;
pub mod openvg;
mod openvg_watermarks;
pub mod ostm;
pub mod riic;
pub mod rspi;
pub mod scif;
pub mod scux;
pub mod sdcard;
pub mod sdhi;
pub mod spi;
pub mod spibsc;
pub mod ssif;
pub mod stbc;
pub mod mstp;
#[cfg(any(test, feature = "test-dma-slow-stop", feature = "test-openvg-no-ack"))]
pub mod test_stimulus;
pub mod usb;
#[cfg_attr(feature = "ic7610-display", path = "vdc5_7610.rs")] pub mod vdc5;
mod vdc5_clut;
#[cfg(not(feature = "ic7610-display"))]
pub mod vdc5_pixel;
pub mod wdt;

use hv_core::cp15::Identity;
use hv_core::i2c::I2cTarget;
use hv_core::mdio::MdioTarget;
use hv_core::mmio::{Ctx, Device, GuestMem, Io};
use dmac::{DmaPort, Dmac, Dmars};
use spi::SpiTarget;
use ssif::SsifPeer;
use hv_core::vgic::Gic;

/// What a radio chooses about its RZ/A1H.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct SocParams {
    /// On-chip RAM the radio uses: 10 MB on every RZ/A1H, but kept a
    /// parameter because the RZ/A1M and A1L have less.
    pub ram_size: u32,
    /// How much of the SPIBSC0 XIP window is backed by flash: the part's
    /// size (IC-7300 EN25Q64: 8 MiB; IC-9700, IC-705: 16 MiB).
    pub flash_size: u32,
    /// Boot flash identity and reset defaults (including S25FL127S BP/BPNV).
    pub flash_part: spibsc::FlashPart,
    /// GIC interrupt IDs implemented (587 on the RZ/A1H; machines may say
    /// fewer).
    pub gic_irqs: u32,
    /// The SSIF links' frame (word-select) rate: set by whatever clocks
    /// them on the board (the IC-7300's FPGA: 96 kHz).
    pub ssif_frame_hz: u32,
    /// The LCD panel's refresh rate: VDC5's frame interrupts run at it.
    pub lcd_frame_hz: u32,
    /// A continuous DMAC channel loses CHCFG.REN (and DEM) at each set
    /// switch and ends if a set completes before the guest sets it again
    /// (dmac.rs), as the manual's clear conditions say (§9.4.9). On for the
    /// IC-9700 and the IC-7300 tests; the other radios keep it off until a
    /// run of theirs shows their pumps keep up (stock E1.50 under QEMU once
    /// lost its SSIF channels with it, 123 ends in 20 s).
    pub strict_dma_ren: bool,
    /// An SSIF requests DMA only with SSIFCR.RIE/TIE set and its STBCR11
    /// clock running (ssif.rs), for radios whose firmware is seen to cope.
    pub strict_ssif_requests: bool,
    /// Reads for which a just-cleared SCIF DR/RDF still reads set, as on
    /// a real IC-9700 (scif.rs, "Flag lag"); 0 for the documented part.
    /// 0 on every radio for now: with 3, stock E1.50 under QEMU lost a
    /// CI-V setting (ic9700_sat_qemu_test's RIT-off read back wrong, twice
    /// in two runs) though no FRDR read found an empty FIFO; the IC-7300
    /// reached its main screen with no empty pops either way.
    pub scif_flag_lag: u8,
    /// Module standby enforced (mstp.rs): STBCR2..13 start at the manual's
    /// initial values, a stopped module refuses register access (OpenVG's
    /// as a slave error), and MTU2 and the ADC re-initialise on entering
    /// standby. Off, the STBCRs start at 0 and only the device-level
    /// effects (VDC5's picture, SSIF's DMA, OpenVG's engine, the STBACK
    /// handshake) follow them, as before; on for radios whose firmware is
    /// seen to ungate everything it uses.
    pub module_stops: bool,
}

/// The Cortex-A9 in an RZ/A1H, r3p0, as its TRM (ARM DDI 0388I, tables
/// 4-1 and 4-2) gives the ID registers. The firmware reads none of these
/// today (notes/cp15-scan.md); they are what a trapped read is answered
/// with, so that a guest that does look sees an A9 rather than an A53.
pub const CORTEX_A9_R3P0: Identity = Identity {
    midr: 0x413f_c090,
    // Uniprocessor A9 MPCore: bit 31 set (multiprocessing extensions
    // format), U=0, cluster 0, CPU 0.
    mpidr: 0x8000_0000,
    revidr: 0,
    tcmtr: 0,
    tlbtr: 0,
    aidr: 0,
    id_pfr: [0x0000_1031, 0x0000_0011],
    id_dfr0: 0x0001_0444,
    id_afr0: 0,
    id_mmfr: [0x0010_0103, 0x2000_0000, 0x0123_0000, 0x0000_2111],
    id_isar: [0x0010_1111, 0x1311_2111, 0x2123_2041, 0x1111_2131, 0x0011_1142, 0],
    fpsid: 0x4103_3093,
    mvfr: [0x1011_0222, 0x0111_1111],
    actlr_reset: 0,
    // Configuration Base Address: PERIPHBASE. The RZ/A1H's GIC is the
    // separate PL390 at 0xE8201000, not the A9 MPCore's private one, so
    // nothing in the firmware should care; given as the GIC's page.
    impdef_ro: &[((4, 15, 0, 0), 0xe820_0000)],
    // Power Control, NEON busy (read-only, but harmless held), and the TLB
    // lockdown quartet: held, never acted on.
    impdef_rw: &[(0, 15, 0, 0), (0, 15, 1, 0), (5, 15, 4, 2), (5, 15, 5, 2), (5, 15, 6, 2), (5, 15, 7, 2), (0, 10, 0, 0)],
    // 384 MHz: a 12.8 MHz crystal times the x30 PLL that stock's FRQCR
    // 0x5035 selects. Measured on the IC-9700 (6 Dec 2026): OHS build 8's
    // PMCCNTR over a 50 us OSTM1 busy-wait read 385.5 cycles/us, matching
    // notes/ic9700-sm-nets.md's board measurement and the 32 MHz P0 every
    // Icom firmware's OSTM/MTU2 maths assumes (384 / 12). Renesas's 400 MHz
    // datasheet maximum, modelled before, made hv's module budgets read
    // 4% faster than silicon's. FRQCR alone cannot tell the two crystals
    // apart, so this follows the measurement.
    cpu_hz: 384_000_000,
};

/// The SoC's modelled peripherals. Adding one is three small hunks, all
/// in this file: a field here, its constructor in `Devices::new`, and a
/// line in `MAP`.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 5))]
pub struct Devices {
    pub spibsc0: spibsc::Spibsc,
    pub spibsc1: spibsc::Spibsc,
    pub l2c: l2c::L2c,
    pub bsc: bsc::Bsc,
    pub axi_cache: axi_cache::AxiCache,
    pub scux: scux::Scux,
    pub gpio: gpio::Gpio,
    pub cpg: cpg::Cpg,
    pub ostm: ostm::Ostm,
    pub extirq: gpio::ExtIrq,
    pub mtu2: mtu2::Mtu2,
    pub wdt: wdt::Wdt,
    pub stbc: stbc::Stbc,
    pub dstby: dstby::Dstby,
    pub adc: adc::Adc,
    pub scif: [scif::Scif; map::SCIF_COUNT as usize],
    pub riic: [riic::Riic; map::RIIC_COUNT as usize],
    pub rspi: [rspi::Rspi; map::RSPI_COUNT as usize],
    pub ssif: ssif::Ssif,
    pub usb: [usb::Usb; 2],
    pub sdhi0: sdhi::Sdhi,
    pub vdc5: vdc5::Vdc5, pub vdc5_clut: vdc5::Clut,
    pub ether: ether::Ether,
    /// About 330 KB (openvg.rs): the hypervisor's Soc lives in a static,
    /// and its stack is sized for the one-time construction.
    pub openvg: openvg::OpenVg,
}

impl Devices {
    fn new(p: &SocParams) -> Devices {
        Devices {
            spibsc0: spibsc::Spibsc::with_part(p.flash_part),
            spibsc1: spibsc::Spibsc::new(),
            l2c: l2c::L2c::new(),
            bsc: bsc::Bsc::new(),
            axi_cache: axi_cache::AxiCache::new(),
            scux: scux::Scux::new(),
            gpio: gpio::Gpio::new(),
            cpg: cpg::Cpg::new(),
            ostm: ostm::Ostm::new(map::OSTM_IRQS),
            extirq: gpio::ExtIrq::new(),
            mtu2: mtu2::Mtu2::new(map::P0_HZ),
            wdt: wdt::Wdt::new(map::P0_HZ),
            stbc: stbc::Stbc::new(),
            dstby: dstby::Dstby::new(),
            adc: adc::Adc::new(),
            scif: core::array::from_fn(|n| {
                let mut s = scif::Scif::new(n as u32, map::P1_HZ);
                s.flag_lag_reads = p.scif_flag_lag;
                s
            }),
            riic: core::array::from_fn(|n| riic::Riic::new(n as u32, map::P0_HZ)),
            rspi: core::array::from_fn(|n| rspi::Rspi::new(n as u32, map::P1_HZ)),
            ssif: { let mut s = ssif::Ssif::new(p.ssif_frame_hz); s.strict = p.strict_ssif_requests; s },
            usb: [usb::Usb::new(0), usb::Usb::new(1)],
            sdhi0: sdhi::Sdhi::new(sdhi::Irqs {
                card_detect: map::SDHI0_CD_IRQ,
                access: map::SDHI0_ACCESS_IRQ,
                sdio: map::SDHI0_SDIO_IRQ,
            }),
            vdc5: vdc5::Vdc5::new(map::VDC50_IRQ_BASE, p.lcd_frame_hz), vdc5_clut: vdc5::Clut::default(),
            ether: ether::Ether::new(map::ETHERI_IRQ),
            openvg: openvg::OpenVg::new(map::OPENVG_INT0_IRQ),
        }
    }
}

/// What the board lends the SoC for the length of one access: the parts at
/// the far end of a bus whose model needs them inside the access itself (a
/// byte clocked into an EEPROM, a word read from the DSP's audio link).
/// The SoC never owns a radio's parts; the radio's board does, and passes
/// itself (or `NoPeers`) to every `Soc` call. A channel with nothing lent
/// behaves as an empty bus.
pub trait Peers {
    /// Board audit before DMA peripheral writes, including unknown external
    /// windows which the SoC subsequently rejects. No bus effect/completion
    /// is granted by this notification. CPU writes use the board decoder.
    fn observe_dma_write(&mut self, _addr: u32, _size: u8, _values: &[u32]) {}
    fn i2c(&mut self, _ch: usize) -> Option<&mut dyn I2cTarget> {
        None
    }
    fn spi(&mut self, _ch: usize) -> Option<&mut dyn SpiTarget> {
        None
    }
    fn ssif(&mut self) -> Option<&mut dyn SsifPeer> {
        None
    }
    /// The PHY on ETHER's management pins.
    fn mdio(&mut self) -> Option<&mut dyn MdioTarget> {
        None
    }

    /// Whether a DMA write landing in GPIO's window should hand the board
    /// every pin it just moved (`gpio_dma_change`) before the next unit of
    /// the same transfer runs, rather than leaving them queued for the
    /// board's usual post-access drain (`Board::pins`, in a radio crate).
    /// GPIO is never a DMA source (see `DMA_SOURCES` in the radio crate
    /// that owns `Soc::new`), so a channel pointed at it runs `Mode::Paced`
    /// and `Dmac::transfer` moves its whole remaining count in one
    /// synchronous pass with no access or tick boundary in between; the
    /// pin-change queue's fixed entries (`gpio::Gpio`'s `QUEUE`) can be
    /// shorter than that pass. Default false: no behaviour change for a
    /// radio with no GPIO-targeted DMA channel.
    fn wants_gpio_drain(&self) -> bool {
        false
    }

    /// One pin GPIO moved, popped from the queue as `wants_gpio_drain`
    /// asked, oldest first and lowest bit first within one write (the
    /// same order `gpio::Gpio::pop_change` always gives).
    fn gpio_dma_change(&mut self, _c: gpio::PinChange) {}
}

/// No guest memory: for the SoC's construction, before the board has any.
struct NoMem;
impl GuestMem for NoMem {
    fn read(&mut self, _: u32, _: &mut [u8]) -> Result<(), ()> {
        Err(())
    }
    fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> {
        Err(())
    }
}

/// Nothing attached anywhere.
pub struct NoPeers;
impl Peers for NoPeers {}

/// Which peer, if any, a slot's device needs lent for an access.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Peer {
    None,
    I2c(u8),
    Spi(u8),
    Ssif,
    Mdio, VdcClut,
}

/// One device's window in the guest's physical address space.
pub struct Slot {
    pub base: u32,
    pub size: u32,
    pub dev: fn(&mut Devices) -> &mut dyn Device,
    pub peer: Peer,
}

const fn slot(base: u32, size: u32, dev: fn(&mut Devices) -> &mut dyn Device) -> Slot {
    Slot { base, size, dev, peer: Peer::None }
}

/// Device `i` of `MAP`, with its peer attached if the board lends one.
/// A free function rather than a `Soc` method so that the caller's closure
/// may borrow the GIC and guest memory at the same time.
fn with_dev<R>(dev: &mut Devices, i: usize, peers: &mut dyn Peers, f: impl FnOnce(&mut dyn Device) -> R) -> R {
    match MAP[i].peer {
        Peer::None => f((MAP[i].dev)(dev)), Peer::VdcClut => {
            #[cfg(not(feature = "ic7610-display"))]
            let banks = dev.vdc5.clut_banks5();
            #[cfg(feature = "ic7610-display")]
            let banks = dev.vdc5.clut_banks();
            f(&mut dev.vdc5_clut.port(banks))
        }
        Peer::I2c(n) => {
            let r = &mut dev.riic[n as usize];
            match peers.i2c(n as usize) {
                Some(t) => f(&mut r.port(t)),
                None => f(r),
            }
        }
        Peer::Spi(n) => {
            let r = &mut dev.rspi[n as usize];
            match peers.spi(n as usize) {
                Some(t) => f(&mut r.port(t)),
                None => f(r),
            }
        }
        Peer::Ssif => match peers.ssif() {
            Some(p) => f(&mut dev.ssif.port(p)),
            None => f(&mut dev.ssif),
        },
        Peer::Mdio => match peers.mdio() {
            Some(p) => f(&mut dev.ether.port(p)),
            None => f(&mut dev.ether),
        },
    }
}

/// RSPI's wire, played forward to `now` before its DMA requests are
/// polled (rspi::RspiPort::advance): the DMAC answers SPRI/SPTI before
/// the GIC can see them, as the firmware's driver expects.
fn advance_spi(dev: &mut Devices, i: usize, peers: &mut dyn Peers, now: u64) {
    if let Peer::Spi(n) = MAP[i].peer {
        let r = &mut dev.rspi[n as usize];
        match peers.spi(n as usize) {
            Some(t) => r.port(t).advance(now),
            None => r.port(&mut spi::NoTarget).advance(now),
        }
    }
}

/// The memory map of modelled devices (the GIC aside: see `Soc`).
///
/// A device may sit inside another's window (the WDT and STBC inside the
/// CPG's range, which is plain storage around them): list the inner one
/// first, since the first match wins. Otherwise order does not matter. A
/// test checks that any two that overlap are nested and in that order.
pub const MAP: &[Slot] = &[
    slot(map::SPIBSC0_BASE, map::SPIBSC_SIZE, |d| &mut d.spibsc0),
    slot(map::SPIBSC1_BASE, map::SPIBSC_SIZE, |d| &mut d.spibsc1),
    slot(map::AXI_CACHE_BASE, 24, |d| &mut d.axi_cache),
    slot(map::L2C_BASE, map::L2C_SIZE, |d| &mut d.l2c),
    slot(map::GPIO_BASE, map::GPIO_SIZE, |d| &mut d.gpio),
    // Inside the CPG's window: before it.
    slot(map::WDT_BASE, map::WDT_SIZE, |d| &mut d.wdt),
    slot(map::STBC_BASE, map::STBC_SIZE, |d| &mut d.stbc),
    slot(map::CPG_BASE, map::CPG_SIZE, |d| &mut d.cpg),
    slot(map::OSTM0_BASE, 2 * ostm::CHANNEL_STRIDE, |d| &mut d.ostm),
    slot(map::INTC_EXT_BASE, map::INTC_EXT_SIZE, |d| &mut d.extirq),
    slot(map::MTU2_BASE, map::MTU2_SIZE, |d| &mut d.mtu2),
    slot(map::ADC_BASE, map::ADC_SIZE, |d| &mut d.adc),
    slot(scif_base(0), map::SCIF_SIZE, |d| &mut d.scif[0]),
    slot(scif_base(1), map::SCIF_SIZE, |d| &mut d.scif[1]),
    slot(scif_base(2), map::SCIF_SIZE, |d| &mut d.scif[2]),
    slot(scif_base(3), map::SCIF_SIZE, |d| &mut d.scif[3]),
    slot(scif_base(4), map::SCIF_SIZE, |d| &mut d.scif[4]),
    slot(scif_base(5), map::SCIF_SIZE, |d| &mut d.scif[5]),
    slot(scif_base(6), map::SCIF_SIZE, |d| &mut d.scif[6]),
    slot(scif_base(7), map::SCIF_SIZE, |d| &mut d.scif[7]),
    Slot { base: riic_base(0), size: map::RIIC_SIZE, dev: |d| &mut d.riic[0], peer: Peer::I2c(0) },
    Slot { base: riic_base(1), size: map::RIIC_SIZE, dev: |d| &mut d.riic[1], peer: Peer::I2c(1) },
    Slot { base: riic_base(2), size: map::RIIC_SIZE, dev: |d| &mut d.riic[2], peer: Peer::I2c(2) },
    Slot { base: riic_base(3), size: map::RIIC_SIZE, dev: |d| &mut d.riic[3], peer: Peer::I2c(3) },
    Slot { base: rspi_base(0), size: map::RSPI_SIZE, dev: |d| &mut d.rspi[0], peer: Peer::Spi(0) },
    Slot { base: rspi_base(1), size: map::RSPI_SIZE, dev: |d| &mut d.rspi[1], peer: Peer::Spi(1) },
    Slot { base: rspi_base(2), size: map::RSPI_SIZE, dev: |d| &mut d.rspi[2], peer: Peer::Spi(2) },
    Slot { base: rspi_base(3), size: map::RSPI_SIZE, dev: |d| &mut d.rspi[3], peer: Peer::Spi(3) },
    Slot { base: rspi_base(4), size: map::RSPI_SIZE, dev: |d| &mut d.rspi[4], peer: Peer::Spi(4) },
    Slot { base: map::SSIF0_BASE, size: map::SSIF_SIZE, dev: |d| &mut d.ssif, peer: Peer::Ssif },
    slot(map::USB0_BASE, map::USB_SIZE, |d| &mut d.usb[0]),
    slot(map::USB1_BASE, map::USB_SIZE, |d| &mut d.usb[1]),
    slot(map::SDHI0_BASE, sdhi::SIZE, |d| &mut d.sdhi0),
    slot(map::VDC50_BASE, vdc5::SIZE, |d| &mut d.vdc5), Slot { base: vdc5::CLUT_BASE, size: vdc5::CLUT_SIZE, dev: |d| &mut d.vdc5_clut, peer: Peer::VdcClut },
    slot(map::OPENVG_BASE, openvg::SIZE, |d| &mut d.openvg),
    Slot { base: map::ETHER_BASE, size: ether::SIZE, dev: |d| &mut d.ether, peer: Peer::Mdio },
    slot(scux::BASE, scux::SIZE, |d| &mut d.scux),
    slot(map::DSTBY_BASE, dstby::SIZE, |d| &mut d.dstby),
];

const fn scif_base(n: u32) -> u32 {
    map::SCIF0_BASE + n * map::SCIF_STRIDE
}
const fn riic_base(n: u32) -> u32 {
    map::RIIC0_BASE + n * map::RIIC_STRIDE
}
const fn rspi_base(n: u32) -> u32 {
    map::RSPI0_BASE + n * map::RSPI_STRIDE
}

/// The `MAP` slot whose window starts at `base`.
const fn slot_of(base: u32) -> usize {
    let mut i = 0;
    while i < MAP.len() {
        if MAP[i].base == base {
            return i;
        }
        i += 1;
    }
    panic!("no slot at that base")
}
const STBC_SLOT: usize = slot_of(map::STBC_BASE);
const OSTM_SLOT: usize = slot_of(map::OSTM0_BASE);

/// Each slot's module-standby gate (mstp.rs), in `MAP` order.
const GATES: [mstp::Gate; MAP.len()] = {
    let mut g = [mstp::Gate::None; MAP.len()];
    let mut i = 0;
    while i < MAP.len() {
        g[i] = mstp::gate_for(MAP[i].base);
        i += 1;
    }
    g
};

/// A peripheral whose request line the DMAC follows (notes/porting.md,
/// "DMA"): its DMARS code, and how many accesses of its data register a
/// transfer could make now (0: no request). Listed here as each
/// DMA-capable model is wired in; `Soc::new` connects every one, so a
/// channel selecting it moves only on its requests, and any other channel
/// is paced by time.
pub struct DmaSource {
    pub code: u32,
    /// The base of the slot its device is in: an access there polls only
    /// that device's requests.
    pub base: u32,
    /// For a source whose requests come with time rather than with
    /// accesses (SSIF's frames): when `n` more accesses will be possible,
    /// None while it is off. Such a source is served a whole register set
    /// at a time, when that set falls due (`Soc::dma_for`), or whenever
    /// its own device is accessed.
    pub at: Option<fn(&Devices, u64) -> Option<u64>>,
    pub ready: fn(&Devices, u64) -> u32,
}


macro_rules! scif_dma {
    ($($n:literal)*) => {[$(
        DmaSource { code: map::dmars(map::SCIF0_DMA_MID, $n, map::DMA_RID_TX), base: scif_base($n), at: None, ready: |d, _| d.scif[$n].dma_tx_request() as u32 },
        DmaSource { code: map::dmars(map::SCIF0_DMA_MID, $n, map::DMA_RID_RX), base: scif_base($n), at: None, ready: |d, _| d.scif[$n].dma_rx_request() as u32 },
    )*]};
}
macro_rules! rspi_dma {
    ($($n:literal)*) => {[$(
        DmaSource { code: map::dmars(map::RSPI0_DMA_MID, $n, map::DMA_RID_TX), base: rspi_base($n), at: None, ready: |d, _| d.rspi[$n].dma_tx_request() as u32 },
        DmaSource { code: map::dmars(map::RSPI0_DMA_MID, $n, map::DMA_RID_RX), base: rspi_base($n), at: None, ready: |d, _| d.rspi[$n].dma_rx_request() as u32 },
    )*]};
}
macro_rules! ssif_dma {
    ($($n:literal)*) => {[$(
        DmaSource { code: map::dmars(map::SSIF0_DMA_MID, $n, map::DMA_RID_TX), base: map::SSIF0_BASE, at: Some(|d, n| d.ssif.tx_ready_at($n, n)), ready: |d, t| d.ssif.dma_tx_words($n, t).min(SSIF_BURST) as u32 },
        DmaSource { code: map::dmars(map::SSIF0_DMA_MID, $n, map::DMA_RID_RX), base: map::SSIF0_BASE, at: Some(|d, n| d.ssif.rx_ready_at($n, n)), ready: |d, t| d.ssif.dma_rx_words($n, t).min(SSIF_BURST) as u32 },
    )*]};
}

/// The most SSIF words one request moves: a whole word count at once,
/// since the link runs at 192,000 words a second a direction and one
/// request a word was most of the hypervisor's time on the board. Capped
/// so a stream left unserved for long cannot stall one trap for ever.
const SSIF_BURST: u64 = 4096;

const SCIF_DMA: [DmaSource; 16] = scif_dma!(0 1 2 3 4 5 6 7);
const RSPI_DMA: [DmaSource; 10] = rspi_dma!(0 1 2 3 4);
const SSIF_DMA: [DmaSource; 12] = ssif_dma!(0 1 2 3 4 5);

/// SDHI0's two requests: a block buffered to read, or room for one to
/// write (`Sdhi::dma_request`), a block's worth of words at a time. The
/// SD driver points its channel at SDHI0's base, the window the manual
/// names for DMA, and every word goes through SD_BUF0 whatever the
/// channel's address says (`Port`, `SDHI_DMA_CODES`), as icom-emu's
/// dmac.c moves it. Without these a channel pointed at the SDHI ran paced
/// by time against SD_CMD, so no sector ever arrived: nothing needed a
/// card before the radio's own firmware update did.
const SDHI_DMA: [DmaSource; 2] = [
    DmaSource { code: map::dmars(map::SDHI0_DMA_MID, 0, map::DMA_RID_TX), base: map::SDHI0_BASE, at: None, ready: |d, _| d.sdhi0.dma_words() },
    DmaSource { code: map::dmars(map::SDHI0_DMA_MID, 0, map::DMA_RID_RX), base: map::SDHI0_BASE, at: None, ready: |d, _| d.sdhi0.dma_words() },
];
const SDHI_DMA_CODES: [u32; 2] = [SDHI_DMA[0].code, SDHI_DMA[1].code];

/// SCUX's eight requests: FFD0_n wanting samples (into DMATDn_CIM) and
/// FFU0_n holding them (out of DMATUn_CIM). The model has no FIFO or
/// converter behind them (scux.rs), so both are always ready and a channel
/// pointed at one completes at bus speed, swallowing or reading zeros.
/// Connected rather than left to time pacing because the companion firmware
/// project's hardware SRC (audio_accel.c) gives a block 2000 us from SETEN to END,
/// and 4 us a byte for 768 bytes in and 1536 out would run that out and
/// fault the engine on its first block.
const SCUX_BURST: u32 = 64;
macro_rules! scux_dma {
    ($($n:literal)*) => {[$(
        DmaSource { code: map::dmars(map::SCUX_DMA_MID, $n, map::DMA_RID_TX), base: scux::BASE, at: None, ready: |_, _| SCUX_BURST },
        DmaSource { code: map::dmars(map::SCUX_DMA_MID, $n, map::DMA_RID_RX), base: scux::BASE, at: None, ready: |_, _| SCUX_BURST },
    )*]}
}
const SCUX_DMA: [DmaSource; 8] = scux_dma!(0 1 2 3);

/// RIIC's requests are left out: no radio uses them, and listing them
/// would connect their codes, so a channel pointed at one would wait
/// instead of running paced.
pub const DMA_SOURCES: &[&[DmaSource]] = &[&SCIF_DMA, &RSPI_DMA, &SSIF_DMA, &SDHI_DMA, &SCUX_DMA];

/// SDHI0's DMA window: any address in it is SD_BUF0 to the DMAC.
fn dma_addr(code: u32, addr: u32) -> u32 {
    if SDHI_DMA_CODES.contains(&code) && addr.wrapping_sub(map::SDHI0_BASE) < sdhi::SIZE {
        map::SDHI0_BASE + sdhi::SD_BUF0
    } else {
        addr
    }
}

const NONE: u64 = u64::MAX;
const _: () = assert!(MAP.len() <= 64, "Port::touched is a u64");

/// The DMAC's view of the bus: every device in `MAP`, never the DMAC
/// itself or the GIC. A device it touches is only read or written here;
/// its `update` runs once the transfer is over (`touched`), because the
/// DMAC holds the interrupt sink and guest memory while it moves data.
struct Port<'a> {
    clock: fn() -> u64,
    /// Clock ticks spent inside devices' bursts (read_many/write_many).
    dev_ticks: u64,
    dev: &'a mut Devices,
    peers: &'a mut dyn Peers,
    ctx: Ctx,
    touched: u64,
    /// The last slot hit: a transfer hits the same register every time.
    last: usize,
    accesses: u64,
}

impl Port<'_> {
    fn slot(&mut self, addr: u32) -> Option<usize> {
        self.accesses += 1;
        let hit = |i: usize| addr.wrapping_sub(MAP[i].base) < MAP[i].size;
        let i = if hit(self.last) { self.last } else { (0..MAP.len()).find(|&i| hit(i))? };
        self.last = i;
        self.touched |= 1 << i;
        Some(i)
    }

    /// After a write lands in GPIO's window, hand the board every pin it
    /// just moved at once, if it asked to see them this way
    /// (`Peers::wants_gpio_drain`): `Gpio::write` pushes a change in the
    /// same call that moves the pin, so leaving it queued across a
    /// transfer longer than the queue holds risks exactly the silent
    /// overflow `gpio::Gpio::push` no longer stays quiet about. A radio
    /// with no GPIO-targeted DMA channel asked for none of this: the
    /// check below is the only cost it pays.
    fn drain_gpio(&mut self, addr: u32) {
        if self.peers.wants_gpio_drain() && addr.wrapping_sub(map::GPIO_BASE) < map::GPIO_SIZE {
            while let Some(c) = self.dev.gpio.pop_change() {
                self.peers.gpio_dma_change(c);
            }
        }
    }
}

impl DmaPort for Port<'_> {
    fn start(&mut self, code: u32, now_ns: u64) {
        for ch in 0..ssif::CHANNELS {
            if code == map::dmars(map::SSIF0_DMA_MID, ch as u32, map::DMA_RID_TX) {
                self.dev.ssif.tx_dma_start(ch, now_ns);
            }
            if code == map::dmars(map::SSIF0_DMA_MID, ch as u32, map::DMA_RID_RX) {
                if let Some(peer) = self.peers.ssif() {
                    self.dev.ssif.rx_dma_start(ch, now_ns, peer);
                } else {
                    self.dev.ssif.rx_dma_start(ch, now_ns, &mut ssif::NoPeer);
                }
            }
        }
    }
    fn read(&mut self, code: u32, addr: u32, size: u8) -> Option<u32> {
        let addr = dma_addr(code, addr);
        let i = self.slot(addr)?;
        let ctx = self.ctx;
        Some(with_dev(self.dev, i, self.peers, |d| d.read(&ctx, addr - MAP[i].base, size)))
    }
    fn write(&mut self, code: u32, addr: u32, size: u8, value: u32) -> bool {
        let addr = dma_addr(code, addr);
        self.peers.observe_dma_write(addr, size, &[value]);
        let Some(i) = self.slot(addr) else { return false };
        let ctx = self.ctx;
        with_dev(self.dev, i, self.peers, |d| d.write(&ctx, addr - MAP[i].base, size, value));
        self.drain_gpio(addr);
        true
    }
    fn read_many(&mut self, code: u32, addr: u32, size: u8, out: &mut [u32]) -> bool {
        let addr = dma_addr(code, addr);
        let Some(i) = self.slot(addr) else { return false };
        self.accesses += out.len() as u64 - 1;
        let ctx = self.ctx;
        let t = (self.clock)();
        with_dev(self.dev, i, self.peers, |d| d.read_many(&ctx, addr - MAP[i].base, size, out));
        self.dev_ticks += (self.clock)() - t;
        true
    }
    fn write_many(&mut self, code: u32, addr: u32, size: u8, vals: &[u32]) -> bool {
        let addr = dma_addr(code, addr);
        self.peers.observe_dma_write(addr, size, vals);
        let Some(i) = self.slot(addr) else { return false };
        self.accesses += vals.len() as u64 - 1;
        let ctx = self.ctx;
        let t = (self.clock)();
        with_dev(self.dev, i, self.peers, |d| d.write_many(&ctx, addr - MAP[i].base, size, vals));
        self.dev_ticks += (self.clock)() - t;
        self.drain_gpio(addr);
        true
    }
}

/// Whether another slot of `map` starts inside slot `i`.
fn outer(map: &[Slot], i: usize) -> bool {
    // Smaller, not just starting inside: the WDT and the CPG share a base.
    (0..map.len()).any(|j| j != i && map[j].base.wrapping_sub(map[i].base) < map[i].size && map[j].size < map[i].size)
}

/// The slot `addr` falls in: the last one hit if it still matches, else
/// the first match in order (so an inner window beats its container).
/// Only a slot with nothing inside it becomes the new `last`.
fn lookup(map: &[Slot], outer: &[bool], last: &mut usize, addr: u32) -> Option<usize> {
    let hit = |i: usize| addr.wrapping_sub(map[i].base) < map[i].size;
    if hit(*last) {
        return Some(*last);
    }
    let i = (0..map.len()).find(|&i| hit(i))?;
    if !outer[i] {
        *last = i;
    }
    Some(i)
}

/// The whole SoC as the hypervisor drives it: a trapped access goes to
/// `read` or `write`, a timer deadline to `run_due`, and the guest's IRQ
/// input follows `irq_line`.
///
/// Built once and kept: milestone 1 assembled an `hv_core::mmio::Bus` of
/// borrowed devices on every trap, which was most of the cost of one.
/// Here the map is a constant table of accessors, the last device hit is
/// tried first (a guest polling a register hits the same one every
/// time), and each device's next deadline is cached so `run_due` and
/// `next_event_ns` touch no device until one is due.
///
/// The GIC is outside the table because it is every device's interrupt
/// sink (`Io::irq`), so it cannot also be one of the borrowed devices; its
/// two pages are checked first, as an interrupt handler makes three or
/// four accesses to them per interrupt.
///
/// The DMAC and DMARS are outside it too: a transfer reaches the devices
/// in the table (`Port`), so the DMAC cannot be one of them, and it needs
/// the GIC and guest memory at once. After any access to either, and at
/// the DMAC's own deadline, `dma` runs it; while a channel waits on a
/// peripheral's requests, after every device access too, so a FIFO the
/// CPU has just filled or drained is serviced before the guest's next
/// instruction, as the part's request line would be.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Soc {
    pub params: SocParams,
    pub gic: Gic,
    pub dmac: Dmac,
    pub dmars: Dmars,
    pub dev: Devices,
    /// The DMAC's next deadline, and whether a channel waits on requests.
    dma_next: u64,
    dma_requesting: bool,
    /// When the next register set of a time-paced source falls due.
    lazy_next: u64,
    /// Bit per slot: a channel waits on that device's requests.
    dma_waits: u64,
    /// Times the DMAC was brought up to date, and register accesses its
    /// transfers made: what DMA costs the hypervisor.
    pub dma_stats: (u64, u64),
    /// Where a DMA pass's time goes, in `clock` ticks: the DMAC's own run,
    /// serving requests (transfers included), the devices' side of
    /// bursts (inside the transfers), and the bookkeeping after.
    pub dma_ticks: [u64; 4],
    /// The host's clock, for `dma_ticks`; the hypervisor sets it.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub clock: fn() -> u64,
    /// The slowest device in the last `run_due`, in `clock` ticks, and its
    /// name ("dmac" for a DMA pass): what the hypervisor names when a timer
    /// event holds the guest off for long. A timer event's length alone
    /// said only whether OpenVG was busy at the time, and the IC-9700's
    /// 4.4 ms events were not OpenVG's at all.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub due_slowest: (u64, &'static str),
    next: [u64; MAP.len()],
    due: u64,
    last: usize,
    /// Slots with another inside them: never the last-hit shortcut, or a
    /// poll of the CPG would capture accesses meant for the WDT.
    outer: [bool; MAP.len()],
    /// STBCR2..13 as last written (index n), for the module gates.
    stbcr: [u8; 14],
    /// Register accesses refused because the module was in standby
    /// (`SocParams::module_stops`), and the first: address, write.
    pub stopped_accesses: u64,
    pub stopped_first: Option<(u32, bool)>,
    /// A slave error the last access raised (manual Table 5.5 note 5:
    /// OpenVG's window while it is stopped; every refused access under
    /// `mstp_strict`): the address, and whether it was a write. The
    /// hypervisor turns it into the guest's external abort and clears it
    /// (`take_slave_error`); until it does, the access reads 0 or is
    /// dropped, like any other refused one.
    pub slave_error: Option<(u32, bool)>,
    /// Every refused access is a slave error, not only OpenVG's.
    pub mstp_strict: bool,
}

impl Soc {
    /// What a guest read of `addr` would return, without the read's side
    /// effects, or Err(why) where this cannot be given that way. For hv's
    /// f9aleave hook (TEST ONLY): one snapshot of every register an image
    /// leaves behind, taken mid-run, must not itself change the run - no
    /// read-before-clear armed (SCIF FSR/LSR, RSPI SPSR, MTU2 TSR, WDT WRCSR),
    /// no FIFO popped, no GIC acknowledge, no device advanced to `now`
    /// (SCIF/RSPI show their state as of their last access or deadline).
    /// Only devices whose read paths were checked are answered; the rest
    /// are refused rather than guessed.
    pub fn peek(&mut self, ctx: &Ctx, addr: u32, size: u8) -> Result<u32, &'static str> {
        if let o @ 0..map::GIC_PAGE = addr.wrapping_sub(map::GIC_DIST_BASE) {
            return Ok(self.gic.dist_read(o, size));
        }
        if let o @ 0..map::GIC_PAGE = addr.wrapping_sub(map::GIC_CPU_BASE) {
            if self.gic.list_regs() != 0 { return Err("GICV hardware (see GICH_VMCR)"); }
            if o == hv_core::vgic::reg::ICCIAR { return Err("acknowledges"); }
            return Ok(self.gic.cpu_read(o, size));
        }
        if let o @ 0..map::DMAC_SIZE = addr.wrapping_sub(map::DMAC_BASE) {
            return Ok(self.dmac.read(ctx, o, size));
        }
        if let o @ 0..map::DMARS_SIZE = addr.wrapping_sub(map::DMARS_BASE) {
            return Ok(self.dmars.read(ctx, o, size));
        }
        let d = &mut self.dev;
        let within = |base: u32, len: u32| addr.wrapping_sub(base) < len;
        if within(map::WDT_BASE, map::WDT_SIZE) {
            return d.wdt.peek(addr - map::WDT_BASE, ctx.now_ns).ok_or("not a WDT register");
        }
        if within(map::STBC_BASE, map::STBC_SIZE) {
            return Ok(d.stbc.read(ctx, addr - map::STBC_BASE, size));
        }
        if within(map::CPG_BASE, map::CPG_SIZE) {
            return Ok(d.cpg.read(ctx, addr - map::CPG_BASE, size));
        }
        if within(map::GPIO_BASE, map::GPIO_SIZE) {
            return Ok(d.gpio.read(ctx, addr - map::GPIO_BASE, size));
        }
        if within(map::OSTM0_BASE, 2 * ostm::CHANNEL_STRIDE) {
            return Ok(d.ostm.read(ctx, addr - map::OSTM0_BASE, size));
        }
        if within(map::MTU2_BASE, map::MTU2_SIZE) {
            return d.mtu2.peek(addr - map::MTU2_BASE, size).ok_or("TCNT/TSR: a read syncs and arms the flag clear");
        }
        if within(map::VDC50_BASE, vdc5::SIZE) {
            return Ok(d.vdc5.read(ctx, addr - map::VDC50_BASE, size));
        }
        if within(map::ETHER_BASE, ether::SIZE) {
            return Ok(d.ether.peek(addr - map::ETHER_BASE));
        }
        // OpenVG's read path only returns stored words (status, enable,
        // tessellator results): no clear-on-read, and the FIFO offset reads
        // back its byte file rather than popping anything.
        if within(map::OPENVG_BASE, openvg::SIZE) {
            return Ok(d.openvg.read(ctx, addr - map::OPENVG_BASE, size));
        }
        if within(map::OPENVG_STATE_BASE, 0x1000) {
            return d.openvg.read_state(addr, size).ok_or("watermark readback not modelled");
        }
        if within(map::SSIF0_BASE, map::SSIF_SIZE) {
            return d.ssif.peek(addr - map::SSIF0_BASE).ok_or("SSIF data/status register not peeked");
        }
        for n in 0..map::SCIF_COUNT {
            if within(scif_base(n), map::SCIF_SIZE) {
                return d.scif[n as usize].peek(addr - scif_base(n)).ok_or("SCIF data register");
            }
        }
        for n in 0..map::RSPI_COUNT {
            if within(rspi_base(n), map::RSPI_SIZE) {
                return d.rspi[n as usize].peek(addr - rspi_base(n)).ok_or("RSPI data register");
            }
        }
        Err("device read path not audited for side effects")
    }

    pub fn new(params: SocParams) -> Soc {
        let mut dmac = Dmac::new();
        for s in DMA_SOURCES.iter().flat_map(|g| g.iter()) {
            dmac.connect(s.code);
        }
        dmac.strict_ren = params.strict_dma_ren;
        let mut soc = Soc {
            params,
            gic: Gic::new(params.gic_irqs, map::GIC_PRIORITY_BITS),
            dmac,
            dmars: Dmars::new(),
            dma_next: NONE,
            dma_requesting: false,
            lazy_next: 0,
            dma_waits: 0,
            dma_stats: (0, 0),
            dma_ticks: [0; 4],
            clock: || 0,
            due_slowest: (0, ""),
            dev: Devices::new(&params),
            next: [NONE; MAP.len()],
            due: NONE,
            last: 0,
            outer: core::array::from_fn(|i| outer(MAP, i)),
            stbcr: [0; 14],
            stopped_accesses: 0,
            stopped_first: None,
            slave_error: None,
            mstp_strict: false,
        };
        if params.module_stops {
            for n in 2..14 {
                let v = mstp::RESET[n];
                soc.dev.cpg.write(&Ctx { now_ns: 0 }, mstp::stbcr(n), 1, v as u32);
            }
        }
        soc.module_stops_changed(&Ctx { now_ns: 0 }, &mut NoMem, &mut NoPeers);
        soc
    }

    /// Every module's clock on (STBCR2..13 all 0), as a firmware that has
    /// ungated everything leaves them: for board tests that drive a
    /// module's registers directly rather than boot an image that would
    /// clear its MSTP bit first.
    pub fn ungate_all(&mut self) {
        for n in 2..14 {
            self.dev.cpg.write(&Ctx { now_ns: 0 }, mstp::stbcr(n), 1, 0);
        }
        self.module_stops_changed(&Ctx { now_ns: 0 }, &mut NoMem, &mut NoPeers);
    }

    /// The slave error the last access raised, if any (see `slave_error`).
    pub fn take_slave_error(&mut self) -> Option<(u32, bool)> {
        self.slave_error.take()
    }

    /// Whether the module behind slot `i` is in standby for an access at
    /// `addr`.
    #[inline]
    fn gated(&self, i: usize, addr: u32) -> bool {
        GATES[i].stopped(&self.stbcr, addr - MAP[i].base)
    }

    /// An access the module's standby refuses: counted, a slave error if
    /// the manual says so (OpenVG) or `mstp_strict` asks, and otherwise
    /// nothing (mstp.rs).
    fn refuse(&mut self, addr: u32, write: bool, slave_error: bool) -> &'static str {
        self.stopped_accesses += 1;
        self.stopped_first.get_or_insert((addr, write));
        if slave_error || self.mstp_strict {
            self.slave_error = Some((addr, write));
        }
        "module-stopped"
    }

    /// OpenVG's SLV5 window while MSTP100 is set: a slave error on silicon.
    #[inline]
    fn openvg_stopped(&self, addr: u32) -> bool {
        self.params.module_stops && mstp::OPENVG_SLV5.contains(&addr) && mstp::OPENVG.stopped(&self.stbcr, 0)
    }

    /// STBCR2..13 written (or the SoC built): reload them and carry the
    /// change to every device that follows its own clock.
    fn module_stops_changed(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) {
        let old = self.stbcr;
        for n in 2..14 {
            self.stbcr[n] = self.dev.cpg.read(ctx, mstp::stbcr(n), 1) as u8;
        }
        let new = self.stbcr;
        let entered = |g: mstp::Gate| g.stopped(&new, 0) && !g.stopped(&old, 0);
        if self.params.module_stops {
            // Table 58.3: these two are initialised by module standby.
            if entered(mstp::MTU2) {
                self.dev.mtu2.standby_reset();
                self.update(slot_of(map::MTU2_BASE), ctx, mem, peers);
            }
            if entered(mstp::ADC) {
                self.dev.adc.standby_reset();
            }
        }
        // VDC5 channel 0 shows nothing while its module is stopped.
        #[cfg(not(feature = "ic7610-display"))]
        self.dev.vdc5.set_module_stopped(new[9] & vdc5::STBCR9_VDC50 != 0);
        // An SSIF channel's DMA likewise.
        self.dev.ssif.set_module_stops(new[11]);
        // OpenVG's engine stops with its clock and restarts with it.
        let vg = mstp::OPENVG.stopped(&new, 0);
        if vg != self.dev.openvg.module_stopped() {
            self.dev.openvg.set_module_stopped(vg);
            self.update(slot_of(map::OPENVG_BASE), ctx, mem, peers);
        }
        self.dev.stbc.running = mstp::handshake_running(&new);
    }

    /// STBC's inputs brought up to date before an access to it: which
    /// masters are ready to stop. OpenVG is first settled if its work is
    /// due, so a poll of STBACK2 sees a queue that has drained.
    fn stbc_inputs(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) {
        let vg = slot_of(map::OPENVG_BASE);
        if self.next[vg] <= ctx.now_ns {
            self.settle(vg, ctx, mem, peers);
        }
        self.dev.stbc.ready = [0xff, 0xfe | self.dev.openvg.idle() as u8];
    }

    fn find(&mut self, addr: u32) -> Option<usize> {
        lookup(MAP, &self.outer, &mut self.last, addr)
    }

    fn reschedule(&mut self, i: usize, next: Option<u64>) {
        let old = core::mem::replace(&mut self.next[i], next.unwrap_or(NONE));
        // An access often leaves its device's deadline unchanged. In
        // particular, NONE == due used to rescan the entire schedule on
        // every access while idle. An unchanged entry cannot move the min.
        if self.next[i] == old {
            return;
        }
        if self.next[i] < self.due {
            self.due = self.next[i];
        } else if old == self.due {
            self.recompute_due();
        }
    }

    fn recompute_due(&mut self) {
        self.due = self.next.iter().copied().min().unwrap_or(NONE).min(self.dma_next);
    }

    /// Bring the DMAC up to date: time-paced sets that are due, then every
    /// connected peripheral's requests while a channel waits on one, then
    /// the `update` of each device a transfer touched.
    fn dma(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) {
        self.dma_for(ctx, mem, peers, None)
    }

    /// `dma`, polling only the request lines of the device at `only` (an
    /// access to it), or every line (`None`: the DMAC itself or a
    /// deadline).
    ///
    /// A time-paced source (SSIF's frames) moves a whole register set at
    /// once, at the first pass after the set's last word has fallen due,
    /// and is not looked at in between. Its ping-pong sets are 750 us long
    /// and the firmware sees them only through CHSTAT, which it polls from
    /// its 250 us tick, so a set completed at the first DMAC read after
    /// its time looks exactly like one filled word by word. Serving the
    /// streams every 50 us instead, as before, was the largest single EL2
    /// cost on the board (6.6 us a DMAC access, 170 ms a second): 3 x 4,000
    /// words a pass at 20,000 passes. Now it is one pass per set.
    fn dma_for(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers, only: Option<u32>) {
        let clock = self.clock;
        let t0 = clock();
        let mut port = Port { clock, dev_ticks: 0, dev: &mut self.dev, peers: &mut *peers, ctx: *ctx, touched: 0, last: 0, accesses: 0 };
        self.dmac.run(ctx, &mut self.gic, mem, &self.dmars, &mut port);
        let t1 = clock();
        let lazy_due = only.is_none() && ctx.now_ns >= self.lazy_next;
        let mut waiting = [(0u32, 0u32); dmac::CHANNELS];
        let mut n_waiting = self.dmac.waiting(&self.dmars, &mut waiting);
        if n_waiting > 0 {
            for s in DMA_SOURCES.iter().flat_map(|g| g.iter()) {
                let wanted = match only {
                    Some(b) => s.base == b,
                    None => s.at.is_none() || lazy_due,
                };
                // Only sources a channel waits on: the list is short.
                if !wanted || !waiting[..n_waiting].iter().any(|w| w.0 == s.code) {
                    continue;
                }
                // Bounded: a model whose request never drops must not hang
                // the hypervisor. 64 rounds is far more than a FIFO or a
                // 512-byte block needs.
                for _ in 0..64 {
                    let n = (s.ready)(port.dev, ctx.now_ns);
                    // A timed source, outside an access to its own device,
                    // only by whole sets (above).
                    if only.is_none()
                        && s.at.is_some()
                        && self.dmac.waiting_left(&self.dmars, s.code).is_some_and(|left| n < left.min(SSIF_BURST as u32))
                    {
                        break;
                    }
                    if n == 0 || self.dmac.request(s.code, n, &mut self.gic, mem, &self.dmars, &mut port) == 0 {
                        break;
                    }
                }
            }
            n_waiting = self.dmac.waiting(&self.dmars, &mut waiting);
        }
        let (touched, accesses, dev_ticks) = (port.touched, port.accesses, port.dev_ticks);
        let t2 = clock();
        // Which slots' devices a channel now waits on: only an access to
        // one of those needs the DMAC afterwards. And when the next set of
        // a timed source is due.
        let mut waits = 0u64;
        let mut lazy_next = NONE;
        for &(code, left) in &waiting[..n_waiting] {
            let Some(s) = DMA_SOURCES.iter().flat_map(|g| g.iter()).find(|s| s.code == code) else { continue };
            if let Some(i) = MAP.iter().position(|m| m.base == s.base) {
                waits |= 1 << i;
            }
            if let Some(at) = s.at {
                // A source that is off has no time: an access to its
                // device (turning it on) serves it.
                if let Some(t) = at(&self.dev, left.min(SSIF_BURST as u32) as u64) {
                    lazy_next = lazy_next.min(t);
                }
            }
        }
        self.lazy_next = lazy_next;
        self.dma_waits = waits;
        self.dma_stats.0 += 1;
        self.dma_stats.1 += accesses;
        self.dma_requesting = self.dmac.requesting();
        self.dma_next = self.dmac.next_run_ns().unwrap_or(NONE);
        for i in 0..MAP.len() {
            if touched & (1 << i) != 0 {
                self.update(i, ctx, mem, peers);
            }
        }
        self.recompute_due();
        let t3 = clock();
        self.dma_ticks[0] += t1 - t0;
        self.dma_ticks[1] += t2 - t1;
        self.dma_ticks[2] += dev_ticks;
        self.dma_ticks[3] += t3 - t2;
    }

    /// Device `i` after an access or at its deadline: outputs brought up
    /// to date, and its next deadline noted.
    fn update(&mut self, i: usize, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) -> &'static str {
        let gic = &mut self.gic;
        let (next, name) = with_dev(&mut self.dev, i, peers, |d| {
            d.update(ctx, &mut Io { irq: gic, mem });
            (d.next_event_ns(), d.name())
        });
        self.reschedule(i, next);
        name
    }

    /// Device `i` after the CPU or a deadline has moved it: RSPI's wire
    /// played forward, the DMAC's requests served (before the device's own
    /// interrupt lines are recomputed, so a request the DMAC answers never
    /// reaches the GIC, as on the part), then its update.
    fn settle(&mut self, i: usize, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) -> &'static str {
        advance_spi(&mut self.dev, i, peers, ctx.now_ns);
        if self.dma_waits & (1 << i) != 0 {
            self.dma_for(ctx, mem, peers, Some(MAP[i].base));
        }
        self.update(i, ctx, mem, peers)
    }

    /// A read of either GIC page, or None for any other address: the
    /// first thing `read` tries. On its own for the hypervisor's short
    /// path (hv's `fast_gic`), which answers GIC accesses without the rest
    /// of an exit: an access here moves no device deadline and touches
    /// nothing but `gic`, which is what makes skipping that safe.
    #[inline(always)]
    pub fn gic_read(gic: &mut Gic, addr: u32, size: u8) -> Option<(u32, &'static str)> {
        match addr.wrapping_sub(map::GIC_DIST_BASE) {
            o if o < map::GIC_PAGE => Some((gic.dist_read(o, size), "gic-dist")),
            o if o.wrapping_sub(map::GIC_CPU_BASE - map::GIC_DIST_BASE) < map::GIC_PAGE => {
                Some((gic.cpu_read(addr - map::GIC_CPU_BASE, size), "gic-cpu"))
            }
            _ => None,
        }
    }

    /// `gic_read`'s write.
    #[inline(always)]
    pub fn gic_write(gic: &mut Gic, addr: u32, size: u8, value: u32) -> Option<&'static str> {
        match addr.wrapping_sub(map::GIC_DIST_BASE) {
            o if o < map::GIC_PAGE => {
                gic.dist_write(o, size, value);
                Some("gic-dist")
            }
            o if o.wrapping_sub(map::GIC_CPU_BASE - map::GIC_DIST_BASE) < map::GIC_PAGE => {
                gic.cpu_write(addr - map::GIC_CPU_BASE, size, value);
                Some("gic-cpu")
            }
            _ => None,
        }
    }

    /// A read `read` would answer with no other effect, or None to take
    /// the full path. Only OSTM, the firmware's busy-wait clock: the IC-705
    /// polls OSTM1's CNT once per 90 guest instructions while it boots,
    /// and the full read's settle, and the IRQ line and next deadline a
    /// caller then reads back, cost far more than the count. Reading OSTM
    /// changes nothing; the update after it can only pulse a match that
    /// has fallen due, and none can be before `due`, the earliest of every
    /// device's deadlines. So this answers before `due`, while no DMA waits
    /// on the slot and module standby lets the read through, and its
    /// caller may keep the IRQ line, the deadline, memory and faults as
    /// they were.
    #[inline]
    pub fn quiet_read(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        let o = addr.wrapping_sub(map::OSTM0_BASE);
        if o >= 2 * ostm::CHANNEL_STRIDE || now_ns >= self.due || self.dma_waits & (1 << OSTM_SLOT) != 0 {
            return None;
        }
        if self.params.module_stops && self.gated(OSTM_SLOT, addr) {
            return None;
        }
        Some(self.dev.ostm.read(&Ctx { now_ns }, o, size))
    }

    /// A guest read: the value and the device's name, or None if nothing
    /// is mapped there (the caller logs it; the guest reads zero).
    pub fn read(&mut self, ctx: &Ctx, addr: u32, size: u8, mem: &mut dyn GuestMem, peers: &mut dyn Peers) -> Option<(u32, &'static str)> {
        if let Some(r) = Self::gic_read(&mut self.gic, addr, size) {
            return Some(r);
        }
        if let Some(r) = self.dma_read(ctx, addr, size, mem, peers) {
            return Some(r);
        }
        if let Some(value) = self.dev.bsc.read(addr, size) { return Some((value, "bsc")); }
        if self.openvg_stopped(addr) {
            return Some((0, self.refuse(addr, false, true)));
        }
        if let Some(value) = self.dev.openvg.read_state(addr, size) { return Some((value, "openvg-state")); }
        let i = self.find(addr)?;
        if self.params.module_stops && self.gated(i, addr) {
            return Some((0, self.refuse(addr, false, false)));
        }
        if i == STBC_SLOT {
            self.stbc_inputs(ctx, mem, peers);
        }
        // A late SCIF poll can empty the shift/FIFO before its DMA refill
        // is serviced. Return status only after that request has been
        // answered; otherwise a transient TEND stops a partial frame
        // (E1.50 20104168). Advance without publishing transient IRQs.
        if self.dma_waits & (1 << i) != 0
            && let Some(n) = (0..8).find(|&n| scif_base(n) == MAP[i].base) {
            self.dev.scif[n as usize].advance(ctx.now_ns);
            self.dma_for(ctx, mem, peers, Some(MAP[i].base));
        }
        let v = with_dev(&mut self.dev, i, peers, |d| d.read(ctx, addr - MAP[i].base, size));
        Some((v, self.settle(i, ctx, mem, peers)))
    }

    /// The DMAC's and DMARS's registers. A status read is brought up to
    /// date first: the firmware polls CHSTAT from its 250 us tick, and a
    /// paced set due since the last deadline must show as done.
    fn dma_read(&mut self, ctx: &Ctx, addr: u32, size: u8, mem: &mut dyn GuestMem, peers: &mut dyn Peers) -> Option<(u32, &'static str)> {
        if let o @ 0..map::DMAC_SIZE = addr.wrapping_sub(map::DMAC_BASE) {
            // Only when something can have moved since: a paced set due, or
            // the time-paced streams' turn. The firmware reads the DMAC
            // 18,000 times a second, and a full pass on each cost 6 us.
            if ctx.now_ns >= self.dma_next || (self.dma_requesting && ctx.now_ns >= self.lazy_next) {
                self.dma(ctx, mem, peers);
            }
            return Some((self.dmac.read(ctx, o, size), "dmac"));
        }
        if let o @ 0..map::DMARS_SIZE = addr.wrapping_sub(map::DMARS_BASE) {
            return Some((self.dmars.read(ctx, o, size), "dmars"));
        }
        None
    }

    fn dma_write(&mut self, ctx: &Ctx, addr: u32, size: u8, value: u32, mem: &mut dyn GuestMem, peers: &mut dyn Peers) -> Option<&'static str> {
        let name = if let o @ 0..map::DMAC_SIZE = addr.wrapping_sub(map::DMAC_BASE) {
            self.dmac.write(ctx, o, size, value);
            "dmac"
        } else if let o @ 0..map::DMARS_SIZE = addr.wrapping_sub(map::DMARS_BASE) {
            self.dmars.write(ctx, o, size, value);
            "dmars"
        } else {
            return None;
        };
        self.dma(ctx, mem, peers);
        Some(name)
    }

    pub fn write(&mut self, ctx: &Ctx, addr: u32, size: u8, value: u32, mem: &mut dyn GuestMem, peers: &mut dyn Peers) -> Option<&'static str> {
        if let Some(name) = Self::gic_write(&mut self.gic, addr, size, value) {
            return Some(name);
        }
        if let Some(name) = self.dma_write(ctx, addr, size, value, mem, peers) {
            return Some(name);
        }
        if self.dev.bsc.write(addr, size, value) { return Some("bsc"); }
        if self.openvg_stopped(addr) {
            return Some(self.refuse(addr, true, true));
        }
        if self.dev.openvg.configure_watermark(addr, size, value) { return Some("openvg-watermark"); }
        if addr == map::OPENVG_BASE + openvg::CTRL && !self.dev.openvg.watermark_allows_word() { return None; }
        let i = self.find(addr)?;
        if self.params.module_stops && self.gated(i, addr) {
            return Some(self.refuse(addr, true, false));
        }
        if i == STBC_SLOT {
            self.stbc_inputs(ctx, mem, peers);
        }
        with_dev(&mut self.dev, i, peers, |d| d.write(ctx, addr - MAP[i].base, size, value));
        // (The WDT shares the CPG's base, and STBC sits inside it too; no
        // STBCR falls in either.)
        if addr.wrapping_sub(map::CPG_BASE) < map::CPG_SIZE && mstp::is_stbcr(addr - map::CPG_BASE) {
            self.module_stops_changed(ctx, mem, peers);
        }
        Some(self.settle(i, ctx, mem, peers))
    }

    /// Update every device whose deadline has passed. Cheap when none has.
    pub fn run_due(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) {
        self.due_slowest = (0, "");
        if ctx.now_ns < self.due {
            return;
        }
        let clock = self.clock;
        for i in 0..MAP.len() {
            if self.next[i] <= ctx.now_ns {
                let t = clock();
                let name = self.settle(i, ctx, mem, peers);
                let dt = clock() - t;
                if dt > self.due_slowest.0 {
                    self.due_slowest = (dt, name);
                }
                // A request that rose in the device's own event (an SD
                // block buffered at its time) is served now: `settle`
                // serves the DMAC before the update, which is right after
                // a CPU access but would leave this one waiting for an
                // access that, with the driver asleep until DMA end, never
                // comes.
                if self.dma_waits & (1 << i) != 0 {
                    self.dma_for(ctx, mem, peers, Some(MAP[i].base));
                    self.update(i, ctx, mem, peers);
                }
            }
        }
        if self.dma_next <= ctx.now_ns {
            let t = clock();
            self.dma(ctx, mem, peers);
            let dt = clock() - t;
            if dt > self.due_slowest.0 {
                self.due_slowest = (dt, "dmac");
            }
        }
    }

    /// Update every device: after board code has changed a device's state
    /// from outside (a pin driven, bytes arriving from a part behind a
    /// UART), so its outputs and deadline catch up.
    pub fn update_all(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) {
        self.dma(ctx, mem, peers);
        for i in 0..MAP.len() {
            self.update(i, ctx, mem, peers);
        }
    }

    /// Settle the one device at `addr` after board code has changed it
    /// from outside (bytes pushed into a UART's receiver): cheaper than
    /// `update_all` on a path that runs often.
    pub fn touch(&mut self, addr: u32, ctx: &Ctx, mem: &mut dyn GuestMem, peers: &mut dyn Peers) {
        if let Some(i) = self.find(addr) {
            self.settle(i, ctx, mem, peers);
        }
    }

    /// The earliest guest time any device wants `run_due` called.
    pub fn next_event_ns(&self) -> Option<u64> {
        (self.due != NONE).then_some(self.due)
    }

    /// The CPU's IRQ input: HCR_EL2.VI.
    pub fn irq_line(&self) -> bool {
        self.gic.irq_line()
    }
}

/// The earliest of a board's deadlines, None if none is set: what
/// `.into_iter().flatten().min()` gives, written as a plain loop because
/// the compiler makes that one fast. A Board computes this after almost
/// every device access the CPU makes. On the IC-705, fourteen deadlines,
/// perf put half of Board::next_event_ns's samples in the iterator's own
/// code, and this loop took 0.8% of host instructions and 3-4% of cycles
/// off its PC emulator's first 70 guest seconds (29 Dec 2026).
#[inline]
pub fn earliest<const N: usize>(deadlines: [Option<u64>; N]) -> Option<u64> {
    let mut best = None;
    for d in deadlines {
        if let Some(t) = d
            && best.is_none_or(|b| t < b)
        {
            best = Some(t);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::Ram;
    use hv_core::vgic::reg::*;

    const T: Ctx = Ctx { now_ns: 0 };
    const IC7300: SocParams = SocParams { ram_size: 10 << 20, flash_size: 8 << 20, flash_part: spibsc::FlashPart::EN25Q64, gic_irqs: 587, ssif_frame_hz: 96_000, lcd_frame_hz: 60, strict_dma_ren: true, strict_ssif_requests: true, scif_flag_lag: 0, module_stops: false };

    #[test]
    fn boot_flash_uses_soc_part_and_protection_defaults() {
        let mut soc = Soc::new(SocParams {
            flash_size: 16 << 20,
            flash_part: spibsc::FlashPart { bpnv: true, ..spibsc::FlashPart::S25FL127S },
            ..IC7300
        });
        assert_eq!(soc.dev.spibsc0.status_at(0), spibsc::SR_BP);
        // Attachment must use the same board defaults as the unattached model.
        soc.dev.spibsc0.attach(Box::leak(vec![0xff; 16 << 20].into_boxed_slice()), soc.params.flash_part, |_, _| {});
        assert_eq!(soc.dev.spibsc0.status_at(0), spibsc::SR_BP);
        assert_eq!(soc.dev.spibsc1.status_at(0), 0, "boot defaults do not affect the second controller");
    }

    /// `quiet_read` gives what `read` gives, and stands aside whenever the
    /// full read could do more: at or after a deadline, where the full
    /// read pulses OSTM's match, and under module standby.
    #[test]
    fn quiet_reads_match_full_reads_and_stop_at_the_first_deadline() {
        let at = |now_ns| Ctx { now_ns };
        let ostm1 = map::OSTM0_BASE + ostm::CHANNEL_STRIDE;
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        let mut soc = Soc::new(IC7300);
        let mut twin = Soc::new(IC7300);
        for s in [&mut soc, &mut twin] {
            // OSTM1 free-running, matching 1000 counts in.
            s.write(&at(0), ostm1 + 0x20, 4, 2, &mut mem, &mut NoPeers);
            s.write(&at(0), ostm1, 4, 1000, &mut mem, &mut NoPeers);
            s.write(&at(0), ostm1 + 0x14, 4, 1, &mut mem, &mut NoPeers);
        }
        let due = soc.next_event_ns().unwrap();
        assert!(due > 1000, "the match is in the future: {due}");
        let (mut quiet, mut full_reads) = (0, 0);
        for now in (0..due + 500).step_by(97) {
            for reg in [0, 4, 0x10, 0x20] {
                // The deadline moves on once the full read has pulsed the match.
                let due = soc.next_event_ns().unwrap();
                let full = twin.read(&at(now), ostm1 + reg, 4, &mut mem, &mut NoPeers).unwrap().0;
                match soc.quiet_read(now, ostm1 + reg, 4) {
                    Some(v) => {
                        assert!(now < due);
                        assert_eq!(v, full, "register {reg:#x} at {now} ns");
                        quiet += 1;
                    }
                    None => {
                        assert!(now >= due, "stood aside early, at {now} ns");
                        assert_eq!(soc.read(&at(now), ostm1 + reg, 4, &mut mem, &mut NoPeers).unwrap().0, full);
                        full_reads += 1;
                    }
                }
                assert_eq!(soc.next_event_ns(), twin.next_event_ns(), "at {now} ns");
                assert_eq!(soc.irq_line(), twin.irq_line());
            }
        }
        assert!(quiet > 0 && full_reads == 1, "{quiet} quiet, {full_reads} full");
        assert!(soc.quiet_read(0, map::OSTM0_BASE - 4, 4).is_none(), "only OSTM");

        let mut gated = Soc::new(SocParams { module_stops: true, ..IC7300 });
        assert!(gated.quiet_read(0, ostm1 + 4, 4).is_none(), "OSTM is in module standby out of reset");
    }

    #[test]
    fn earliest_is_the_minimum_of_the_deadlines_that_are_set() {
        assert_eq!(earliest::<0>([]), None);
        assert_eq!(earliest([None, None]), None);
        assert_eq!(earliest([None, Some(u64::MAX), None]), Some(u64::MAX), "set, though as late as can be");
        let mut state = 0x9e37_79b9_7f4a_7c15u64;
        for _ in 0..10_000 {
            let mut d = [None; 14];
            for slot in &mut d {
                state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                *slot = (state >> 62 != 0).then_some((state >> 20) % 50);
            }
            assert_eq!(earliest(d), d.into_iter().flatten().min(), "{d:?}");
        }
    }

    #[test]
    fn reschedule_keeps_exact_minimum_through_repeats_ties_and_dma() {
        let mut soc = Soc::new(IC7300);
        let mut state = 0xa362_891bu64;
        for step in 0..100_000 {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let i = (state >> 32) as usize % MAP.len();
            let next = match step % 7 {
                0 => None,
                1 => Some(0),
                2 => Some(u64::MAX - 1),
                3 => Some(soc.due), // Tied minimum, including the sentinel.
                4 => (soc.next[i] != NONE).then_some(soc.next[i]),
                _ => Some(state % 1000),
            };
            if step % 11 == 0 {
                soc.dma_next = if step % 22 == 0 { NONE } else { state % 1000 };
                soc.recompute_due();
            }
            soc.reschedule(i, next);
            let expected = soc.next.iter().copied().chain([soc.dma_next]).min().unwrap();
            assert_eq!(soc.due, expected, "step {step}");
            assert_eq!(soc.next_event_ns(), (expected != NONE).then_some(expected));
        }
    }

    #[test]
    #[cfg(not(feature = "ic7610-display"))]
    fn gr2_gr3_clut_windows_are_mapped_without_the_7610_feature() {
        let mut soc = Soc::new(IC7300);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        for (addr, plane) in [(0xfcff_6800, 2), (0xfcff_6ffc, 3)] {
            assert_eq!(soc.write(&T, addr, 4, 0xff12_3456, &mut mem, &mut NoPeers), Some("vdc5-clut"));
            assert_eq!(soc.read(&T, addr, 4, &mut mem, &mut NoPeers), Some((0xff12_3456, "vdc5-clut")));
            assert_eq!(soc.dev.vdc5_clut.colors(plane, 1)[if plane == 2 { 0 } else { 255 }], 0xff12_3456);
        }
    }

    #[test]
    fn arm_memory_setup_registers_remain_strict() {
        let mut soc = Soc::new(IC7300);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        assert_eq!(soc.read(&T, 0x3fff_c04c, 4, &mut mem, &mut NoPeers), Some((0, "bsc")));
        assert_eq!(soc.write(&T, 0x3fff_c04c, 4, 0xc00, &mut mem, &mut NoPeers), Some("bsc"));
        assert_eq!(soc.read(&T, 0x3fff_c04c, 4, &mut mem, &mut NoPeers), Some((0xc00, "bsc")));
        assert!(soc.read(&T, 0x3fff_c020, 4, &mut mem, &mut NoPeers).is_none());
        assert!(soc.read(&T, 0x3fff_c04c, 2, &mut mem, &mut NoPeers).is_none());
        assert_eq!(soc.write(&T, 0xe812_0064, 4, 2, &mut mem, &mut NoPeers), Some("openvg-watermark"));
        // Watermark readback is the last-written value since 13 Dec 2026
        // (an assumption, openvg_watermarks.rs `read`), not a refusal.
        assert_eq!(soc.read(&T, 0xe812_0064, 4, &mut mem, &mut NoPeers), Some((2, "openvg-state")));
        assert!(soc.read(&T, 0xe812_0068, 4, &mut mem, &mut NoPeers).is_none(), "unwritten: no modelled reset");
        assert_eq!(soc.read(&T, 0xe812_0110, 4, &mut mem, &mut NoPeers), Some((0, "openvg-state")));
        assert_eq!(soc.write(&T, 0xe810_4000, 4, 0, &mut mem, &mut NoPeers), Some("openvg"));
        assert!(soc.write(&T, 0xe810_4000, 4, 0, &mut mem, &mut NoPeers).is_none());
        assert_eq!(soc.dev.openvg.words, 1, "boundary rejection must precede enqueue");
    }

    /// A watermark that cannot admit even its first word (0xe812_0064 = 1,
    /// `openvg_watermarks.rs`) must be refused at configure time, not left
    /// to silently starve the FIFO: a `vg.bench` probe waiting on INT0 for
    /// a batch that never got to queue a single word is exactly what the
    /// old, asymmetric boundary check produced. The FIFO keeps taking
    /// words and a batch still completes, whatever its size.
    #[test]
    fn a_degenerate_watermark_cannot_starve_the_fifo() {
        let mut soc = Soc::new(IC7300);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        assert!(soc.write(&T, 0xe812_0064, 4, 1, &mut mem, &mut NoPeers).is_none(), "refused, not configured");
        assert_eq!(soc.write(&T, FIFO + 0x14, 4, openvg::INT_DONE, &mut mem, &mut NoPeers), Some("openvg"));
        const DST: u32 = 0x2000_0000;
        // A 1x1 fill batch: dst format (addr, stride, RGB565), a zero
        // size/position/source word, colour, fill mode, the execute word,
        // the end-of-batch word.
        let words = [
            0xa002_0010, DST, 128, 3, // 0x010: addr, stride, format
            0xa002_0814, 0, 0, 0, // 0x814: 1x1 size, (0,0) dest, (0,0) src
            0xa001_080c, 0xf800, 0, // 0x80c: colour (red, raw RGB565)
            0xa000_0110, 0, // 0x110: fill, not blit
            0xda00_0000, // execute
            0, // end of batch
        ];
        for w in words {
            assert_eq!(soc.write(&T, FIFO, 4, w, &mut mem, &mut NoPeers), Some("openvg"), "word {w:08x} must still queue");
        }
        soc.run_due(&Ctx { now_ns: openvg::BATCH_NS }, &mut mem, &mut NoPeers);
        assert!(soc.dev.openvg.idle(), "the batch drained");
        assert_eq!(soc.gic.dist_read(ICDISPR + 4 * (map::OPENVG_INT0_IRQ / 32), 4) >> (map::OPENVG_INT0_IRQ % 32) & 1, 1);
        let mut px = [0u8; 2];
        mem.read(DST, &mut px).unwrap();
        assert_eq!(u16::from_le_bytes(px), 0xf800, "the one pixel was drawn");
    }

    const IC9700ISH: SocParams = SocParams { module_stops: true, ..IC7300 };
    const STBCR5: u32 = map::CPG_BASE + 0x428;
    const STBCR10: u32 = map::CPG_BASE + 0x43c;
    const FIFO: u32 = map::OPENVG_BASE + openvg::CTRL;

    #[test]
    fn stbcrs_start_at_the_manuals_values_with_spibsc0_running() {
        let mut soc = Soc::new(IC9700ISH);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        let got: Vec<u32> = (3..14).map(|n| soc.read(&T, map::CPG_BASE + mstp::stbcr(n), 1, &mut mem, &mut NoPeers).unwrap().0).collect();
        assert_eq!(got, [0xfd, 0xff, 0xff, 0xfe, 0x3f, 0xff, 0xf7, 0xff, 0xff, 0xff, 0xff]);
        assert_eq!(soc.read(&T, map::SPIBSC0_BASE, 4, &mut mem, &mut NoPeers).map(|r| r.1), Some("spibsc"), "the boot flash's controller runs");
        // Without the knob, as before: everything runs.
        let mut old = Soc::new(IC7300);
        assert_eq!(old.read(&T, STBCR10, 1, &mut mem, &mut NoPeers), Some((0, "cpg")));
        old.write(&T, map::OSTM0_BASE, 4, 1234, &mut mem, &mut NoPeers);
        assert_eq!(old.read(&T, map::OSTM0_BASE, 4, &mut mem, &mut NoPeers), Some((1234, "ostm")));
    }

    #[test]
    fn a_stopped_module_ignores_its_registers_until_ungated() {
        let mut soc = Soc::new(IC9700ISH);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        // OSTM0's CMP with MSTP51 set: the write is dropped, the read is 0.
        assert_eq!(soc.write(&T, map::OSTM0_BASE, 4, 1234, &mut mem, &mut NoPeers), Some("module-stopped"));
        assert_eq!(soc.read(&T, map::OSTM0_BASE, 4, &mut mem, &mut NoPeers), Some((0, "module-stopped")));
        assert_eq!(soc.stopped_accesses, 2);
        assert_eq!(soc.stopped_first, Some((map::OSTM0_BASE, true)));
        assert_eq!(soc.take_slave_error(), None, "the manual names no slave error for the OS timer");
        // E1.50's os_tick_init clears MSTP51 and dummy-reads STBCR5.
        soc.write(&T, STBCR5, 1, 0xfd, &mut mem, &mut NoPeers);
        soc.write(&T, map::OSTM0_BASE, 4, 1234, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&T, map::OSTM0_BASE, 4, &mut mem, &mut NoPeers), Some((1234, "ostm")));
        // One window, two clocks: OSTM1 (MSTP50) is still stopped.
        assert_eq!(soc.read(&T, map::OSTM0_BASE + ostm::CHANNEL_STRIDE, 4, &mut mem, &mut NoPeers), Some((0, "module-stopped")));
        // Registers survive standby (Table 58.3: OS timer "Retained").
        soc.write(&T, STBCR5, 1, 0xff, &mut mem, &mut NoPeers);
        soc.write(&T, STBCR5, 1, 0xfd, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&T, map::OSTM0_BASE, 4, &mut mem, &mut NoPeers), Some((1234, "ostm")));
        // Under mstp_strict any refused access is a slave error.
        soc.mstp_strict = true;
        soc.read(&T, scif_base(7), 2, &mut mem, &mut NoPeers);
        assert_eq!(soc.take_slave_error(), Some((scif_base(7), false)));
    }

    /// SCUX is one slot behind MSTP81 (STBCR8 bit 1, set at reset): its
    /// whole window refuses until the firmware clears the bit, as E1.50
    /// does before its SWRSR/SSIPMD writes; then the initialization
    /// registers read 1, the DMA ports answer 16-bit accesses, and the
    /// window ends where table 48.2 does.
    #[test]
    fn scux_is_a_slot_gated_by_mstp81() {
        let mut soc = Soc::new(IC9700ISH);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        let stbcr8 = map::CPG_BASE + mstp::stbcr(8);
        assert_eq!(soc.read(&T, scux::BASE + scux::SWRSR, 4, &mut mem, &mut NoPeers), Some((0, "module-stopped")));
        assert_eq!(soc.write(&T, scux::BASE, 4, 0, &mut mem, &mut NoPeers), Some("module-stopped"));
        assert_eq!(soc.read(&T, scux::BASE + 0x300, 4, &mut mem, &mut NoPeers), Some((0, "module-stopped")));
        let was = soc.read(&T, stbcr8, 1, &mut mem, &mut NoPeers).unwrap().0;
        soc.write(&T, stbcr8, 1, was & !2, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&T, scux::BASE + scux::SWRSR, 4, &mut mem, &mut NoPeers), Some((1, "scux")));
        assert_eq!(soc.read(&T, scux::BASE + 0x300, 4, &mut mem, &mut NoPeers), Some((1, "scux")), "IPCIR_IPC0_3 was never cleared by the refused write");
        assert_eq!(soc.write(&T, scux::BASE + scux::DMATD0, 2, 0x1234, &mut mem, &mut NoPeers), Some("scux"));
        assert_eq!(soc.read(&T, scux::BASE + scux::DMATU0, 2, &mut mem, &mut NoPeers), Some((0, "scux")));
        assert_eq!(soc.read(&T, scux::BASE + scux::SIZE, 4, &mut mem, &mut NoPeers), None, "past MIXRSEL nothing is mapped");
    }

    /// One hardware-SRC block as the companion firmware project's audio_accel.c moves it:
    /// channel 0 carries 384 16-bit samples from RAM into DMATD1_CIM on
    /// FFD0_1's request (DMARS 0x105), channel 6 brings 768 out of
    /// DMATU1_CIM on FFU0_1's (0x106), CHCFG as the driver writes it. Both
    /// finish with no guest time passing, within the few CHSTAT polls the
    /// driver makes, and what comes out is zeros.
    #[test]
    fn scux_dma_requests_complete_at_bus_speed_and_read_silence() {
        let mut soc = Soc::new(IC9700ISH);
        let mut m = Ram::new(map::RAM_BASE, 0x2000);
        let p = &mut NoPeers;
        let stbcr8 = map::CPG_BASE + mstp::stbcr(8);
        let was = soc.read(&T, stbcr8, 1, &mut m, p).unwrap().0;
        soc.write(&T, stbcr8, 1, was & !2, &mut m, p);
        let (input, output) = (map::RAM_BASE, map::RAM_BASE + 0x400);
        for i in 0..384usize {
            m.bytes[2 * i..2 * i + 2].copy_from_slice(&(0x1000 + i as u16).to_le_bytes());
        }
        m.bytes[0x400..0x400 + 1536].fill(0xaa);
        let (ch0, ch6) = (map::DMAC_BASE, map::DMAC_BASE + 6 * 0x40);
        soc.write(&T, map::DMARS_BASE, 4, 0x105, &mut m, p);
        soc.write(&T, map::DMARS_BASE + 12, 4, 0x106, &mut m, p);
        let cim = scux::BASE + scux::DMATD0 + 4;
        // Output first, as the driver arms it: source fixed at DMATU1.
        soc.write(&T, ch6, 4, scux::BASE + scux::DMATU0 + 4, &mut m, p);
        soc.write(&T, ch6 + 4, 4, output, &mut m, p);
        soc.write(&T, ch6 + 8, 4, 1536, &mut m, p);
        soc.write(&T, ch6 + 0x2c, 4, 0x0111_1160 | 6, &mut m, p);
        // Input: destination fixed at DMATD1.
        soc.write(&T, ch0, 4, input, &mut m, p);
        soc.write(&T, ch0 + 4, 4, cim, &mut m, p);
        soc.write(&T, ch0 + 8, 4, 768, &mut m, p);
        soc.write(&T, ch0 + 0x2c, 4, 0x0121_1168, &mut m, p);
        soc.write(&T, scux::BASE + scux::DMACR, 4, 1 << 1 | 1 << 5, &mut m, p);
        soc.write(&T, ch6 + 0x28, 4, 1, &mut m, p);
        soc.write(&T, ch0 + 0x28, 4, 1, &mut m, p);
        let mut polls = 0;
        loop {
            polls += 1;
            let (st_in, st_out) = (soc.read(&T, ch0 + 0x24, 4, &mut m, p).unwrap().0, soc.read(&T, ch6 + 0x24, 4, &mut m, p).unwrap().0);
            assert_eq!((st_in | st_out) & 0x10, 0, "no bus error: both ports are mapped");
            if st_in & 0x20 != 0 && st_out & 1 == 0 {
                break;
            }
            assert!(polls < 64, "stuck: in {st_in:#x} out {st_out:#x}");
        }
        assert_eq!(soc.read(&T, ch6 + 0x20, 4, &mut m, p).unwrap().0, 0, "the whole output set moved");
        assert!(m.bytes[0x400..0x400 + 1536].iter().all(|&b| b == 0), "silence replaced the 0xaa fill");
        soc.write(&T, scux::BASE + scux::DMACR, 4, 0, &mut m, p);
        // The driver's stop(): CLREN, then EN and TACT clear at once.
        for ch in [ch0, ch6] {
            soc.write(&T, ch + 0x28, 4, 2, &mut m, p);
            assert_eq!(soc.read(&T, ch + 0x24, 4, &mut m, p).unwrap().0 & 5, 0);
        }
        assert_eq!(soc.read(&T, scux::BASE + 0x91c, 4, &mut m, p).unwrap().0 & 0xe000_0000, 0, "DEVCR_FFD0_1 raised nothing");
    }

    #[test]
    fn mtu2_is_initialised_by_module_standby() {
        let mut soc = Soc::new(IC9700ISH);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        let stbcr3 = map::CPG_BASE + mstp::STBCR3;
        soc.write(&T, stbcr3, 1, 0xf5, &mut mem, &mut NoPeers);
        // TCR_0 at +0x300 (manual table 10.3).
        soc.write(&T, map::MTU2_BASE + 0x300, 1, 0x23, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&T, map::MTU2_BASE + 0x300, 1, &mut mem, &mut NoPeers), Some((0x23, "mtu2")));
        soc.write(&T, stbcr3, 1, 0xfd, &mut mem, &mut NoPeers);
        soc.write(&T, stbcr3, 1, 0xf5, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&T, map::MTU2_BASE + 0x300, 1, &mut mem, &mut NoPeers), Some((0, "mtu2")), "Table 58.3: Initialized");
    }

    #[test]
    fn openvg_in_standby_is_a_slave_error_and_does_no_work() {
        let mut soc = Soc::new(IC9700ISH);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        // Table 5.5 note 5, over the whole SLV5 window.
        for addr in [FIFO, map::OPENVG_BASE, map::OPENVG_STATE_BASE + 0x110] {
            assert_eq!(soc.write(&T, addr, 4, 0xa000_0010, &mut mem, &mut NoPeers), Some("module-stopped"));
            assert_eq!(soc.take_slave_error(), Some((addr, true)));
            assert_eq!(soc.read(&T, addr, 4, &mut mem, &mut NoPeers), Some((0, "module-stopped")));
            assert_eq!(soc.take_slave_error(), Some((addr, false)));
        }
        assert_eq!(soc.dev.openvg.words, 0);
        // Ungated (0x201819cc clears STBCR10 bit 0): words queue and drain.
        soc.write(&T, STBCR10, 1, 0xfe, &mut mem, &mut NoPeers);
        soc.write(&T, FIFO + 0x14, 4, openvg::INT_DONE, &mut mem, &mut NoPeers);
        soc.write(&T, FIFO, 4, 0xa000_0010, &mut mem, &mut NoPeers);
        soc.write(&T, FIFO, 4, 0, &mut mem, &mut NoPeers);
        assert_eq!(soc.dev.openvg.queued(), 2);
        // A guest that gates the clock with work queued, skipping STBREQ2:
        // nothing drains and nothing interrupts, however long it waits.
        soc.write(&T, STBCR10, 1, 0xff, &mut mem, &mut NoPeers);
        soc.run_due(&Ctx { now_ns: 10_000_000 }, &mut mem, &mut NoPeers);
        assert_eq!(soc.dev.openvg.queued(), 2);
        assert_eq!(soc.gic.dist_read(ICDISPR + 4 * (map::OPENVG_INT0_IRQ / 32), 4) >> (map::OPENVG_INT0_IRQ % 32) & 1, 0);
        // Clock back: the work, long due, runs at once and INT0 rises.
        soc.write(&Ctx { now_ns: 10_000_000 }, STBCR10, 1, 0xfe, &mut mem, &mut NoPeers);
        assert_eq!(soc.dev.openvg.queued(), 0);
        assert_eq!(soc.gic.dist_read(ICDISPR + 4 * (map::OPENVG_INT0_IRQ / 32), 4) >> (map::OPENVG_INT0_IRQ % 32) & 1, 1);
    }

    // test-openvg-no-ack withholds the acknowledgement on its own schedule.
    #[cfg(not(feature = "test-openvg-no-ack"))]
    #[test]
    fn stback2_waits_for_openvg_to_drain() {
        const STBREQ2: u32 = map::STBC_BASE + 4;
        const STBACK2: u32 = map::STBC_BASE + 0x14;
        let mut soc = Soc::new(IC9700ISH);
        let mut mem = Ram::new(0x2000_0000, 0x1000);
        // A request to OpenVG while its clock is stopped has no effect.
        soc.write(&T, STBREQ2, 1, 1, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&T, STBREQ2, 1, &mut mem, &mut NoPeers), Some((0, "stbc")));
        soc.write(&T, STBCR10, 1, 0xfe, &mut mem, &mut NoPeers);
        soc.write(&T, FIFO, 4, 0xa000_0010, &mut mem, &mut NoPeers);
        soc.write(&T, FIFO, 4, 0, &mut mem, &mut NoPeers);
        // Busy: requested, not acknowledged.
        soc.write(&T, STBREQ2, 1, 1, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&T, STBACK2, 1, &mut mem, &mut NoPeers), Some((0, "stbc")));
        // The poll itself brings the engine up to date once its work is due.
        let t = Ctx { now_ns: openvg::BATCH_NS };
        assert_eq!(soc.read(&t, STBACK2, 1, &mut mem, &mut NoPeers), Some((1, "stbc")));
        assert!(soc.dev.openvg.idle());
        // MSTP100 = 1: the leave state, STBREQ2 = STBACK2 = 1.
        soc.write(&t, STBCR10, 1, 0xff, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&t, STBACK2, 1, &mut mem, &mut NoPeers), Some((1, "stbc")));
        assert_eq!(soc.read(&t, STBREQ2, 1, &mut mem, &mut NoPeers), Some((1, "stbc")));
        // Release (0x201819cc): ungate, clear the request, ack clears.
        soc.write(&t, STBCR10, 1, 0xfe, &mut mem, &mut NoPeers);
        soc.write(&t, STBREQ2, 1, 0, &mut mem, &mut NoPeers);
        assert_eq!(soc.read(&t, STBACK2, 1, &mut mem, &mut NoPeers), Some((0, "stbc")));
    }

    #[test]
    fn map_entries_nest_or_stay_apart_and_miss_the_gic() {
        let gic = (map::GIC_DIST_BASE, 2 * map::GIC_PAGE);
        let all: Vec<(u32, u32)> = MAP.iter().map(|s| (s.base, s.size)).chain([gic]).collect();
        let inside = |a: &(u32, u32), b: &(u32, u32)| a.0 >= b.0 && a.0 + a.1 <= b.0 + b.1;
        for (i, a) in all.iter().enumerate() {
            for b in &all[i + 1..] {
                let apart = a.0 + a.1 <= b.0 || b.0 + b.1 <= a.0;
                assert!(apart || (inside(a, b) && *b != gic), "{a:x?} overlaps {b:x?}: an inner window goes first");
            }
        }
        let mut soc = Soc::new(IC7300);
        let names: Vec<&str> = MAP.iter().map(|s| (s.dev)(&mut soc.dev).name()).collect();
        assert_eq!(
            names,
            [
                "spibsc", "spibsc", "axi-cache", "l2c", "gpio", "wdt", "stbc", "cpg", "ostm", "extirq", "mtu2", "adc", "scif", "scif", "scif", "scif",
                "scif", "scif", "scif", "scif", "riic", "riic", "riic", "riic", "rspi", "rspi", "rspi", "rspi", "rspi", "ssif",
                "usb", "usb", "sdhi", "vdc5", "vdc5-clut", "openvg", "ether", "scux", "dstby"
            ]
        );
    }

    #[test]
    fn an_inner_window_wins_even_after_the_outer_one_was_hit() {
        // Two real devices at made-up, nested addresses: OSTM's 0x800
        // inside a 0x1000 window of storage (CPG), as the WDT sits in the
        // CPG on the part.
        const NESTED: &[Slot] = &[
            slot(0x1400, 0x800, |d| &mut d.ostm),
            slot(0x1000, 0x1000, |d| &mut d.cpg),
        ];
        let outer: Vec<bool> = (0..NESTED.len()).map(|i| super::outer(NESTED, i)).collect();
        assert_eq!(outer, [false, true]);
        let mut last = 0;
        let mut route = |addr| lookup(NESTED, &outer, &mut last, addr);
        assert_eq!(route(0x1000), Some(1));
        assert_eq!(route(0x1404), Some(0), "not captured by the last hit");
        assert_eq!(route(0x1408), Some(0), "and now the shortcut");
        assert_eq!(route(0x1c00), Some(1));
        assert_eq!(route(0x2000), None);
        // The real table: only the CPG has anything inside it.
        let mut soc = Soc::new(IC7300);
        let outer: Vec<&str> = (0..MAP.len()).filter(|&i| soc.outer[i]).map(|i| (MAP[i].dev)(&mut soc.dev).name()).collect();
        assert_eq!(outer, ["cpg"]);
    }

    /// hv's GIC short path (`fast_gic`) answers GIC accesses with
    /// `Soc::gic_read`/`gic_write` on the GIC alone and skips the device
    /// deadline check. Random traffic over both pages, and handlers as
    /// RTX runs them (IAR, PMR, EOIR) with device lines moving between,
    /// with a timer running: through `read`/`write` on one SoC and the
    /// short path on a copy of its GIC, every value read and the whole GIC
    /// after every access must agree, and no GIC access may move the SoC's
    /// next deadline.
    #[test]
    fn peek_reads_what_a_read_does_without_arming_a_flag_clear() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        let w = map::WDT_BASE;
        // Watchdog mode (WTIT), reset off, the fastest clock: it overflows
        // within microseconds, which sets WOVF in WRCSR.
        soc.write(&T, w, 2, 0xa560, &mut m, &mut NoPeers);
        let late = Ctx { now_ns: 1_000_000 };
        assert_eq!(soc.read(&late, w + 2, 2, &mut m, &mut NoPeers).unwrap().0 & 0xff, 0, "WTCNT read, which only syncs");
        let wrcsr = soc.peek(&late, w + 4, 2).unwrap();
        assert_eq!(wrcsr & 0x80, 0x80, "WOVF is set and peek shows it");
        // A clear without a real read first is ignored, as on the part: the
        // peek above must not have counted as that read.
        soc.write(&late, w + 4, 2, 0xa500, &mut m, &mut NoPeers);
        assert_eq!(soc.peek(&late, w + 4, 2).unwrap() & 0x80, 0x80, "a peek armed the read-before-clear");
        assert_eq!(soc.read(&late, w + 4, 2, &mut m, &mut NoPeers).unwrap().0, wrcsr);
        soc.write(&late, w + 4, 2, 0xa500, &mut m, &mut NoPeers);
        assert_eq!(soc.peek(&late, w + 4, 2).unwrap() & 0x80, 0, "read then clear clears");

        // Plain registers agree with a read; data registers and the GIC
        // acknowledge are refused rather than popped.
        let scif = map::SCIF0_BASE;
        soc.write(&T, scif + 0x08, 2, 0x30, &mut m, &mut NoPeers);
        assert_eq!(soc.peek(&T, scif + 0x08, 2), Ok(soc.read(&T, scif + 0x08, 2, &mut m, &mut NoPeers).unwrap().0));
        assert!(soc.peek(&T, scif + 0x14, 2).is_err(), "FRDR");
        assert!(soc.peek(&T, map::GIC_CPU_BASE + hv_core::vgic::reg::ICCIAR, 4).is_err(), "ICCIAR");
        soc.write(&T, map::DMARS_BASE + 4, 4, 0x0129_012a, &mut m, &mut NoPeers);
        assert_eq!(soc.peek(&T, map::DMARS_BASE + 4, 4), Ok(0x0129_012a));
    }

    /// The OpenVG rows of the f9a-leave snapshot: a peek shows the enable
    /// and the latched completion status as a read would, and leaves the
    /// status latched (a peek is not the handler's acknowledge); queued
    /// FIFO work stays queued; the unmodelled watermark readback is
    /// refused rather than shown as zero.
    #[test]
    fn peek_shows_openvg_state_without_consuming_it() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        let vg = map::OPENVG_BASE + openvg::CTRL;
        soc.write(&T, vg + 0x14, 4, 0x74f, &mut m, &mut NoPeers);
        soc.write(&T, vg, 4, 0, &mut m, &mut NoPeers);
        assert_eq!(soc.dev.openvg.queued(), 1);
        assert_eq!(soc.peek(&T, vg + 0x14, 4), Ok(0x74f));
        assert_eq!(soc.dev.openvg.queued(), 1, "a peek of the block drained the FIFO");
        // Let the engine finish the word: completion latches in status.
        let later = Ctx { now_ns: 10_000_000 };
        soc.read(&later, vg + 0x14, 4, &mut m, &mut NoPeers);
        let sts = soc.peek(&later, vg + 0x18, 4).unwrap();
        assert_eq!(sts & openvg::INT_DONE, openvg::INT_DONE);
        assert_eq!(soc.peek(&later, vg + 0x18, 4), Ok(sts), "a peek cleared the status");
        assert!(soc.peek(&T, map::OPENVG_STATE_BASE + 0x64, 4).is_err(), "watermark readback");
    }

    #[test]
    fn gic_short_path_matches_the_full_access() {
        use hv_core::mmio::IrqSink;
        use map::{GIC_CPU_BASE as CPU, GIC_DIST_BASE as DIST};
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        let mut ctx = T;
        // OSTM0 counting down with its interrupt on, so there is a deadline
        // for a GIC access to (wrongly) disturb.
        soc.write(&ctx, map::OSTM0_BASE, 4, 50_000, &mut m, &mut NoPeers);
        soc.write(&ctx, map::OSTM0_BASE + 0x20, 1, 2, &mut m, &mut NoPeers);
        soc.write(&ctx, map::OSTM0_BASE + 0x14, 1, 1, &mut m, &mut NoPeers);
        let mut both = |soc: &mut Soc, ctx: &Ctx, write: bool, addr: u32, size: u8, v: u32| -> u32 {
            let mut short = soc.gic.clone();
            let due = soc.next_event_ns();
            let got = if write {
                let a = soc.write(ctx, addr, size, v, &mut m, &mut NoPeers);
                assert_eq!(a, Soc::gic_write(&mut short, addr, size, v), "write {addr:#x}");
                0
            } else {
                let a = soc.read(ctx, addr, size, &mut m, &mut NoPeers);
                assert_eq!(a, Soc::gic_read(&mut short, addr, size), "read {addr:#x}");
                a.unwrap().0
            };
            assert!(short == soc.gic, "{addr:#x} left the two GICs different");
            assert_eq!(soc.next_event_ns(), due, "{addr:#x}: a GIC access moved a deadline");
            got
        };
        // Set up as the firmware does: both halves on, every line enabled
        // at a priority under the mask.
        both(&mut soc, &ctx, true, DIST + ICDDCR, 4, 1);
        both(&mut soc, &ctx, true, CPU + ICCICR, 4, 1);
        both(&mut soc, &ctx, true, CPU + ICCPMR, 4, 0xf8);
        for w in 0..19 {
            both(&mut soc, &ctx, true, DIST + 0x100 + 4 * w, 4, !0);
        }
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let hot = [
            CPU + ICCPMR, CPU + ICCHPIR, CPU + ICCRPR, CPU + ICCBPR, DIST + 0x110, DIST + 0x118, DIST + 0x11c,
            DIST + 0x190, DIST + 0x198, DIST + 0x19c, DIST + 0x300, DIST + 0x210, DIST + 0x290, DIST + ICDSGIR,
            DIST + 0x486, DIST + 0x4c8, DIST + 0xc10, DIST + 0x828,
        ];
        let (mut acks, mut ends) = (0, 0);
        for i in 0..100_000u64 {
            let r = rnd();
            ctx.now_ns = i * 1_000;
            // A device line moves between accesses, as at a timer event.
            if r % 3 == 0 {
                let irq = [134, 154, 192 + (r >> 8) as u32 % 64, 32 + (r >> 8) as u32 % 160][(r >> 20) as usize % 4];
                soc.gic.set_level(irq, (r >> 30) & 1 != 0);
            }
            if r & 0x30 == 0 {
                // A handler: acknowledge, mask, maybe something else, end.
                let id = both(&mut soc, &ctx, false, CPU + ICCIAR, 4, 0);
                if id != 1023 {
                    acks += 1;
                    both(&mut soc, &ctx, true, CPU + ICCPMR, 4, 0x80);
                    let a = hot[(r >> 40) as usize % hot.len()];
                    both(&mut soc, &ctx, (r >> 39) & 1 != 0, a, 4, (r >> 8) as u32 & 0x0f0f_00ff);
                    both(&mut soc, &ctx, true, CPU + ICCPMR, 4, 0xf8);
                    both(&mut soc, &ctx, true, CPU + ICCEOIR, 4, id);
                    ends += 1;
                }
                continue;
            }
            // Anything else in either page, mostly the hot registers.
            let addr = if r & 0x300 != 0 { hot[(r >> 40) as usize % hot.len()] } else { DIST + (((r >> 40) as u32 % 0x2000) & !3) };
            if addr == CPU + ICCIAR || addr == DIST + ICDDCR || addr == CPU + ICCICR {
                continue;
            }
            let size = if addr & 0xc00 == 0x400 && (r >> 7) & 1 != 0 { 1 } else { 4 };
            let v = match addr {
                a if a == DIST + ICDSGIR => (r >> 32) as u32 & 0xf | 2 << 24,
                a if a == CPU + ICCPMR => 0xc0 | (r >> 32) as u32 & 0x38,
                a if (DIST + 0x180..DIST + 0x200).contains(&a) => (r >> 32) as u32 & (r >> 50) as u32 & 0xff,
                _ => (r >> 32) as u32,
            };
            both(&mut soc, &ctx, (r >> 6) & 1 != 0, addr, size, v);
        }
        assert!(Soc::gic_read(&mut soc.gic, map::OSTM0_BASE, 4).is_none());
        assert!(acks > 5_000 && ends == acks, "{acks} interrupts taken, {ends} ended: the traffic never exercised the CPU interface");
    }

    #[test]
    fn base_dat_trace_reads_back_as_in_qemu() {
        // The reads in QEMU's trace of base.dat (notes/cp15-scan.md), in
        // order, each preceded by whatever base.dat wrote before it.
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        soc.write(&T, 0x3fff_ff80, 4, 1, &mut m, &mut NoPeers);
        assert_eq!(soc.read(&T, 0x3fff_ff80, 4, &mut m, &mut NoPeers).unwrap().0, 1);
        assert_eq!(soc.read(&T, 0x3fef_a048, 4, &mut m, &mut NoPeers).unwrap().0, 1);
        assert_eq!(soc.read(&T, 0xfcfe_3324, 2, &mut m, &mut NoPeers).unwrap().0, 0xffff);
        soc.write(&T, 0x3fef_a000, 4, 0x017f_7300, &mut m, &mut NoPeers);
        assert_eq!(soc.read(&T, 0x3fef_a000, 4, &mut m, &mut NoPeers).unwrap(), (0x017f_7300, "spibsc"));
        // CPG: written 16-bit, read back 32-bit, as base.dat does.
        soc.write(&T, 0xfcfe_0010, 2, 0x1035, &mut m, &mut NoPeers);
        assert_eq!(soc.read(&T, 0xfcfe_0010, 4, &mut m, &mut NoPeers).unwrap(), (0x1035, "cpg"));
        // ICDICTR: QEMU's icom-emu model said 18 (608 lines); the IC-9700's
        // silicon reads 0xFC31 (hv_core::vgic::ICTR), which base.dat's
        // line count (bits 4:0) takes as 576.
        assert_eq!(soc.read(&T, 0xe820_1004, 4, &mut m, &mut NoPeers).unwrap(), (0xfc31, "gic-dist"));
        assert!(soc.read(&T, 0x6000_0000, 4, &mut m, &mut NoPeers).is_none(), "nothing on the external bus");
    }

    /// The IC-9700's IC331 read through SPIBSC1, as its trace in QEMU has
    /// it: SPI mode, a READ with SSLKP, then TEND polled; SPIBSC0 untouched.
    #[test]
    fn spibsc1_is_a_second_controller() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        for (off, v) in [(0x00, 0x81ff_f368), (0x24, 0x0003_0000), (0x30, 0x4700), (0x28, 0x0010_0000), (0x20, 0x101)] {
            soc.write(&T, 0x3fef_b000 + off, 4, v, &mut m, &mut NoPeers);
        }
        assert_eq!(soc.read(&T, 0x3fef_b048, 4, &mut m, &mut NoPeers).unwrap(), (1, "spibsc"));
        assert_eq!(soc.read(&T, 0x3fef_b024, 4, &mut m, &mut NoPeers).unwrap().0, 0x0003_0000);
        assert_eq!(soc.read(&T, 0x3fef_a024, 4, &mut m, &mut NoPeers).unwrap().0, 0, "SPIBSC0 is its own");
    }

    /// The main image's GIC and OSTM0 set-up, then the first tick taken by
    /// its IRQ handler, all through the SoC as the hypervisor drives it.
    #[test]
    fn rtx_tick_reaches_the_cpu_and_is_acknowledged() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        let (d, c) = (map::GIC_DIST_BASE, map::GIC_CPU_BASE);
        let at = |ns| Ctx { now_ns: ns };
        soc.write(&T, d + ICDIPR + 134, 1, 0xf0, &mut m, &mut NoPeers);
        soc.write(&T, d + ICDICFR + 0x20, 4, 2 << 12, &mut m, &mut NoPeers);
        soc.write(&T, d + ICDISER + 16, 4, 1 << 6, &mut m, &mut NoPeers);
        soc.write(&T, d + ICDDCR, 4, 1, &mut m, &mut NoPeers);
        soc.write(&T, c + ICCPMR, 4, 0xf8, &mut m, &mut NoPeers);
        soc.write(&T, c + ICCICR, 4, 1, &mut m, &mut NoPeers);
        assert_eq!(soc.next_event_ns(), None);
        // os_tick_init: TT, CTL=MD0, CMP=32000 (written CMP last), TS.
        soc.write(&T, map::OSTM0_BASE + 0x18, 1, 1, &mut m, &mut NoPeers);
        soc.write(&T, map::OSTM0_BASE + 0x20, 1, 1, &mut m, &mut NoPeers);
        soc.write(&T, map::OSTM0_BASE, 4, 32_000, &mut m, &mut NoPeers);
        soc.write(&at(1_000), map::OSTM0_BASE + 0x14, 1, 1, &mut m, &mut NoPeers);
        assert!(soc.irq_line(), "MD0: a tick as counting starts");
        assert_eq!(soc.read(&at(2_000), c + ICCIAR, 4, &mut m, &mut NoPeers).unwrap().0, 134);
        soc.write(&at(2_000), c + ICCEOIR, 4, 134, &mut m, &mut NoPeers);
        assert!(!soc.irq_line());
        // The next tick needs nobody to touch OSTM: the deadline does it.
        let next = soc.next_event_ns().unwrap();
        assert_eq!(next, 1_000 + 1_000_032, "CMP+1 counts: 1.00003 ms");
        soc.run_due(&at(next - 1), &mut m, &mut NoPeers);
        assert!(!soc.irq_line());
        soc.run_due(&at(next), &mut m, &mut NoPeers);
        assert!(soc.irq_line());
        assert_eq!(soc.read(&at(next), c + ICCIAR, 4, &mut m, &mut NoPeers).unwrap().0, 134);
    }

    /// The IC-7300's UI tick, MTU2 channel 3 at 250 us, programmed as the
    /// firmware does and then left alone: the SoC's deadline alone must
    /// raise GIC 154 (QEMU's first interrupt in the main image).
    #[test]
    fn mtu2_ui_tick_reaches_the_cpu_by_deadline() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        let (d, c, b) = (map::GIC_DIST_BASE, map::GIC_CPU_BASE, map::MTU2_BASE);
        let at = |ns| Ctx { now_ns: ns };
        let id = map::MTU2_TGI3A_IRQ;
        soc.write(&T, d + ICDIPR + id, 1, 0x80, &mut m, &mut NoPeers);
        soc.write(&T, d + ICDISER + id / 32 * 4, 4, 1 << (id % 32), &mut m, &mut NoPeers);
        soc.write(&T, d + ICDDCR, 4, 1, &mut m, &mut NoPeers);
        soc.write(&T, c + ICCPMR, 4, 0xf8, &mut m, &mut NoPeers);
        soc.write(&T, c + ICCICR, 4, 1, &mut m, &mut NoPeers);
        // TCR_3 = P0/1, TGRA_3 = 8000, TIER_3.TGIEA, TSTR.CST3.
        soc.write(&T, b + 0x200, 1, 0, &mut m, &mut NoPeers);
        soc.write(&T, b + 0x218, 2, 8000, &mut m, &mut NoPeers);
        soc.write(&T, b + 0x208, 1, 1, &mut m, &mut NoPeers);
        soc.write(&T, b + 0x280, 1, 0x40, &mut m, &mut NoPeers);
        assert_eq!(soc.next_event_ns(), Some(250_000));
        soc.run_due(&at(250_000), &mut m, &mut NoPeers);
        assert!(soc.irq_line());
        assert_eq!(soc.read(&at(251_000), c + ICCIAR, 4, &mut m, &mut NoPeers).unwrap().0, id);
        // The ISR: clear TGFA (read it as 1, then write 0, as the part
        // requires), advance TGRA_3, EOI. The next one is due.
        assert_eq!(soc.read(&at(252_000), b + 0x22c, 1, &mut m, &mut NoPeers).unwrap().0 & 1, 1);
        soc.write(&at(252_000), b + 0x22c, 1, 0xc0, &mut m, &mut NoPeers);
        soc.write(&at(252_000), b + 0x218, 2, 16000, &mut m, &mut NoPeers);
        soc.write(&at(252_000), c + ICCEOIR, 4, id, &mut m, &mut NoPeers);
        assert!(!soc.irq_line());
        assert_eq!(soc.next_event_ns(), Some(500_000));
    }

    /// E1.50 201047e0/201042ec: SCIF3, DMAC15, a 22-byte boot frame.
    /// A late status poll must refill from DMA before returning TEND:
    /// 20104168 stops TE as soon as that returned flag is set.
    #[test]
    fn scif_status_does_not_end_a_dma_frame_at_a_refill_gap() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(map::RAM_BASE, 0x1000);
        let s = scif_base(3);
        let ch = map::DMAC_BASE + 0x400 + 7 * 0x40;
        let at = |ns| Ctx { now_ns: ns };
        let frame = [0xfc, 0, 0, 0, 0, 0, 0, 0, 0x7c, 0, 0, 0, 0, 0, 0x10, 4, 0x40, 4, 0x40, 4, 0x40, 0xfe];
        m.bytes[..frame.len()].copy_from_slice(&frame);
        for (off, v) in [(0, 0x80), (4, 7), (0x18, 0x30)] {
            soc.write(&T, s + off, 2, v, &mut m, &mut NoPeers);
        }
        soc.write(&T, map::DMARS_BASE + 28, 4, 0x6d0000, &mut m, &mut NoPeers);
        for (off, v) in [(0, map::RAM_BASE), (4, s + 0xc), (8, frame.len() as u32), (0x2c, 0x0020026f), (0x28, 1)] {
            soc.write(&T, ch + off, 4, v, &mut m, &mut NoPeers);
        }
        soc.write(&T, s + 8, 2, 0xa0, &mut m, &mut NoPeers);
        let mut complete = false;
        for n in 1..=32 {
            let t = at(n * 100_000); // overdue FIFO: host scheduling delay
            let fsr = soc.read(&t, s + 0x10, 2, &mut m, &mut NoPeers).unwrap().0;
            if fsr & scif::FSR_TEND as u32 != 0 {
                soc.write(&t, s + 8, 2, 0, &mut m, &mut NoPeers);
                complete = true;
                break;
            }
        }
        assert!(complete);
        let wire: std::vec::Vec<_> = core::iter::from_fn(|| soc.dev.scif[3].tx_take(4_000_000)).collect();
        assert_eq!(wire, frame, "TEND must not truncate a still-refilling DMA frame");
    }

    /// The IC-7300's channel 0 (FUN_200b5dc0): three words from RAM into
    /// PSR2, paced by time because nothing models its MTU2 trigger. The
    /// DMAC's deadline alone must finish it, through the bus to GPIO, and
    /// pulse DMAINT0 into the GIC.
    #[test]
    fn dma_channel_0_writes_port_2_and_ends_with_dmaint0() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(map::RAM_BASE, 0x1000);
        let (d, ch0) = (map::GIC_DIST_BASE, map::DMAC_BASE);
        let at = |ns| Ctx { now_ns: ns };
        for (i, w) in [0x0001_0001u32, 0x0001_0000, 0x0002_0002].iter().enumerate() {
            m.bytes[0x100 + 4 * i..0x104 + 4 * i].copy_from_slice(&w.to_le_bytes());
        }
        // DMAINT0 edge, as firmware sets ICDICFR2 (table 7.4): the GIC
        // drops a pulse on an input left level-sensitive.
        soc.write(&T, d + 0xc08, 4, 0xfffd_5555, &mut m, &mut NoPeers);
        soc.write(&T, map::GPIO_BASE + gpio::PM + 8, 2, 0, &mut m, &mut NoPeers);
        soc.write(&T, ch0 + 0x2c, 4, 0x0022_2160, &mut m, &mut NoPeers);
        soc.write(&T, ch0, 4, map::RAM_BASE + 0x100, &mut m, &mut NoPeers);
        soc.write(&T, ch0 + 4, 4, map::GPIO_BASE + 0x108, &mut m, &mut NoPeers);
        soc.write(&T, ch0 + 8, 4, 12, &mut m, &mut NoPeers);
        assert_eq!(soc.next_event_ns(), None);
        soc.write(&at(10), ch0 + 0x28, 4, 1, &mut m, &mut NoPeers);
        let due = soc.next_event_ns().expect("the paced set's deadline");
        soc.run_due(&at(due - 1), &mut m, &mut NoPeers);
        assert_eq!(soc.dev.gpio.out_level(2), 0);
        soc.run_due(&at(due), &mut m, &mut NoPeers);
        assert_eq!(soc.dev.gpio.out_level(2), 2, "bit 0 set then cleared, bit 1 set");
        assert_eq!(soc.read(&at(due), ch0 + 0x24, 4, &mut m, &mut NoPeers).unwrap().0 & 0x60, 0x60, "END and TC");
        assert_eq!(soc.read(&at(due), d + ICDISPR + 4, 4, &mut m, &mut NoPeers).unwrap().0 & (1 << 9), 1 << 9, "GIC 41 pending");
        assert_eq!(soc.next_event_ns(), None);
    }

    /// A board that asks for `wants_gpio_drain`, counting the pins it is
    /// handed on port 2 and nowhere else.
    struct CountGpioDrain {
        seen: u32,
    }
    impl Peers for CountGpioDrain {
        fn wants_gpio_drain(&self) -> bool {
            true
        }
        fn gpio_dma_change(&mut self, c: gpio::PinChange) {
            if c.port == 2 {
                self.seen += 1;
            }
        }
    }

    /// The same channel as `dma_channel_0_writes_port_2_and_ends_with_dmaint0`,
    /// but a burst of 70 words toggling one pin every time: more than the
    /// pin-change queue's 64 entries, moved in the one synchronous pass a
    /// time-paced channel into GPIO always was (`Dmac::transfer`, GPIO not
    /// being a DMA source). Before `Peers::wants_gpio_drain` this silently
    /// lost the burst's leading edges (`gpio::Gpio::push`'s `dropped`); a
    /// board that asks for per-unit draining must now see every one of
    /// them and the queue must never overflow.
    #[test]
    fn a_burst_past_the_queue_drains_as_it_goes_for_a_board_that_asks() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(map::RAM_BASE, 0x1000);
        let ch0 = map::DMAC_BASE;
        let at = |ns| Ctx { now_ns: ns };
        const WORDS: u32 = 70;
        for i in 0..WORDS {
            // Masked PSR write: bit 0 alternately driven high then low, so
            // every word is a pin change.
            let w: u32 = if i % 2 == 0 { 0x0001_0001 } else { 0x0001_0000 };
            let o = 0x100 + 4 * i as usize;
            m.bytes[o..o + 4].copy_from_slice(&w.to_le_bytes());
        }
        soc.write(&T, map::GPIO_BASE + gpio::PM + 8, 2, 0, &mut m, &mut NoPeers);
        // A board drains every ordinary GPIO write as it happens
        // (`Board::pins`, in a radio crate); do the same here so the
        // count below is only the burst's own changes.
        while soc.dev.gpio.pop_change().is_some() {}
        soc.write(&T, ch0 + 0x2c, 4, 0x0022_2160, &mut m, &mut NoPeers);
        soc.write(&T, ch0, 4, map::RAM_BASE + 0x100, &mut m, &mut NoPeers);
        soc.write(&T, ch0 + 4, 4, map::GPIO_BASE + 0x108, &mut m, &mut NoPeers);
        soc.write(&T, ch0 + 8, 4, 4 * WORDS, &mut m, &mut NoPeers);
        let mut peers = CountGpioDrain { seen: 0 };
        soc.write(&at(10), ch0 + 0x28, 4, 1, &mut m, &mut peers);
        let due = soc.next_event_ns().expect("the paced set's deadline");
        soc.run_due(&at(due), &mut m, &mut peers);
        assert_eq!(peers.seen, WORDS, "every word's pin change reached the board");
        assert_eq!(soc.dev.gpio.dropped, 0, "a board that drains as it goes must never overflow the queue");
        assert_eq!(soc.dev.gpio.out_level(2) & 1, 0, "bit 0 ends low (the last word, even count)");
    }

    /// A multi-block SD read the way the radios' SD driver makes it: DMAC
    /// channel 7 on SDHI0's receive request (DMARS 0xc2), its source the
    /// SDHI's base, every word through SD_BUF0, one block per request.
    #[test]
    fn sd_sectors_reach_ram_through_dma_channel_7() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(map::RAM_BASE, 0x1000);
        let p = &mut NoPeers;
        soc.dev.sdhi0.insert(crate::sdcard::tests::disk(64));
        let sd = map::SDHI0_BASE;
        let mut now = 0u64;
        let mut wr = |soc: &mut Soc, m: &mut Ram, now: u64, off: u32, size: u8, v: u32| {
            soc.write(&Ctx { now_ns: now }, sd + off, size, v, m, p);
        };
        wr(&mut soc, &mut m, now, 0xe0, 2, 0);
        wr(&mut soc, &mut m, now, 0xe0, 2, 1);
        // Identify and select, each command left its 20 us to answer.
        let mut rca = 0;
        for (cmd, arg) in [(0x0000u32, 0u32), (0x0408, 0x1aa), (0x0037, 0), (0x0769, 0x40ff_8000), (0x0002, 0), (0x0003, 0), (0x0007, 0)] {
            let arg = if cmd == 0x0007 { rca } else { arg };
            wr(&mut soc, &mut m, now, 0x1c, 2, 0);
            wr(&mut soc, &mut m, now, 0x04, 4, arg);
            wr(&mut soc, &mut m, now, 0x00, 2, cmd);
            now += sdhi::EVENT_NS;
            soc.run_due(&Ctx { now_ns: now }, &mut m, &mut NoPeers);
            if cmd == 0x0003 {
                rca = soc.read(&Ctx { now_ns: now }, sd + 0x0c, 4, &mut m, &mut NoPeers).unwrap().0 & 0xffff_0000;
            }
        }
        assert_eq!(soc.dev.sdhi0.card().unwrap().state(), crate::sdcard::State::Tran);
        // DMA mode, three sectors from 7, into RAM at +0x100.
        let ch7 = map::DMAC_BASE + 7 * 0x40;
        let at = |n| Ctx { now_ns: n };
        soc.write(&at(now), map::DMARS_BASE + 12, 4, 0xc2 << 16, &mut m, &mut NoPeers);
        soc.write(&at(now), ch7 + 0x2c, 4, 0x0012_2267, &mut m, &mut NoPeers);
        for (k, v) in [sd, map::RAM_BASE + 0x100, 3 * 512].into_iter().enumerate() {
            soc.write(&at(now), ch7 + 4 * k as u32, 4, v, &mut m, &mut NoPeers);
        }
        soc.write(&at(now), ch7 + 0x28, 4, 1, &mut m, &mut NoPeers);
        soc.write(&at(now), sd + 0xd8, 2, 1 << 1, &mut m, &mut NoPeers);
        soc.write(&at(now), sd + 0x08, 2, 1 << 8, &mut m, &mut NoPeers);
        soc.write(&at(now), sd + 0x0a, 2, 3, &mut m, &mut NoPeers);
        soc.write(&at(now), sd + 0x04, 4, 7 * 512, &mut m, &mut NoPeers);
        soc.write(&at(now), sd, 2, 0x0012, &mut m, &mut NoPeers);
        while let Some(t) = soc.next_event_ns() {
            if t > now + 1_000_000 {
                break;
            }
            now = t;
            soc.run_due(&at(now), &mut m, &mut NoPeers);
        }
        let got = |k: usize| u32::from_le_bytes(m.bytes[0x100 + 512 * k..0x104 + 512 * k].try_into().unwrap());
        assert_eq!((got(0), got(1), got(2)), (7, 8, 9), "three sectors, in order");
        assert_eq!(m.bytes[0x100 + 511], 7);
        assert_eq!(soc.read(&at(now), ch7 + 0x24, 4, &mut m, &mut NoPeers).unwrap().0 & 0x20, 0x20, "END");
        // Record/backup writes use the other request, RAM -> SDHI, with
        // the destination fixed. Three blocks must each re-arm DMA.
        m.bytes[0x100..0x700].fill(0xa7);
        soc.write(&at(now), ch7 + 0x28, 4, 8, &mut m, &mut NoPeers); // SWRST
        soc.write(&at(now), map::DMARS_BASE + 12, 4, 0xc1 << 16, &mut m, &mut NoPeers);
        soc.write(&at(now), ch7 + 0x2c, 4, 0x0022_2267, &mut m, &mut NoPeers);
        for (k, v) in [map::RAM_BASE + 0x100, sd, 3 * 512].into_iter().enumerate() {
            soc.write(&at(now), ch7 + 4 * k as u32, 4, v, &mut m, &mut NoPeers);
        }
        soc.write(&at(now), ch7 + 0x28, 4, 1, &mut m, &mut NoPeers);
        soc.write(&at(now), sd + 0x1c, 2, 0, &mut m, &mut NoPeers);
        soc.write(&at(now), sd + 0x04, 4, 7 * 512, &mut m, &mut NoPeers);
        soc.write(&at(now), sd, 2, 25, &mut m, &mut NoPeers);
        let deadline = now + 1_000_000;
        while let Some(t) = soc.next_event_ns() {
            if t > deadline { break; }
            now = t;
            soc.run_due(&at(now), &mut m, &mut NoPeers);
        }
        assert_eq!(soc.dev.sdhi0.card().unwrap().state(), crate::sdcard::State::Tran);
        assert_eq!(soc.read(&at(now), ch7 + 0x24, 4, &mut m, &mut NoPeers).unwrap().0 & 0x20, 0x20, "write END");
        // Eject and reinsert the same medium, as a reboot/remount does.
        let disk = soc.dev.sdhi0.eject().unwrap();
        let mut block = [0; 512];
        for lba in 7..10 { disk.read(lba, &mut block).unwrap(); assert_eq!(block, [0xa7; 512]); }
        disk.read(6, &mut block).unwrap(); assert_eq!(block[511], 6);
        soc.dev.sdhi0.insert(disk);
    }

    /// SSIF0's transmit stream (DMARS 0xe1, RAM into SSIFTDR) keeps up a
    /// set at a time too: the board once stalled it, offering only the
    /// FIFO's 8 words where the whole set was due.
    #[test]
    fn dr_ply_after_dma_gap_has_no_historical_credit_or_restart_storm() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(map::RAM_BASE, 0x10000);
        let ss = map::SSIF0_BASE + 3 * map::SSIF_STRIDE;
        let ch = map::DMAC_BASE + 0x440;
        macro_rules! wr { ($t:expr, $a:expr, $v:expr) => {
            soc.write(&Ctx { now_ns: $t }, $a, 4, $v, &mut m, &mut NoPeers);
        }; }
        wr!(0, ss + 0x10, 0xcc);
        wr!(0, ss, 0x3c2b0033);
        let start = 16_000_000_000;
        wr!(start, map::DMARS_BASE + 16, 0x00ed00ee);
        for (i, v) in [map::RAM_BASE, ss + 0x18, 0x6000,
                        map::RAM_BASE + 0x6000, ss + 0x18, 0x6000].into_iter().enumerate() {
            wr!(start, ch + 4 * i as u32, v);
        }
        wr!(start, ch + 0x2c, 0x61222269);
        wr!(start, ch + 0x28, 1);
        let st = soc.read(&Ctx { now_ns: start }, ch + 0x24, 4, &mut m, &mut NoPeers).unwrap().0;
        assert_eq!(st & 0x71, 1, "SETEN cannot drain past the FIFO into old serial clocks");
        let mut halves = 0;
        let mut previous_sr = 0;
        for tick in 1..=240_000u64 {
            let ns = start + tick * 500_000;
            let ctx = Ctx { now_ns: ns };
            // RX-only RMW/reset must not change TX timing or ch9.
            if tick % 1000 == 0 {
                wr!(ns, ss + 0x10, 0xcd);
                wr!(ns, ss + 0x10, 0xcc);
                wr!(ns, ss, 0x3c2b0033);
            }
            let st = soc.read(&ctx, ch + 0x24, 4, &mut m, &mut NoPeers).unwrap().0;
            assert_eq!(st & 0x411, 1, "ch9 EN, no ER/DER at {ns}");
            if st & 0x40 == 0 { continue; }
            halves += 1;
            assert_ne!(st & 0x80, previous_sr, "N0/N1 alternate");
            previous_sr = st & 0x80;
            wr!(ns, ch + 0x28, 0x60);
            let cfg = soc.read(&ctx, ch + 0x2c, 4, &mut m, &mut NoPeers).unwrap().0;
            wr!(ns, ch + 0x2c, cfg | 0x41000000);
        }
        assert_eq!(halves, 3750, "32 ms halves for 120 s");
        assert_eq!(soc.dmac.ren_ends, 0);
        assert_eq!(soc.dmac.overruns, 0);
        assert_eq!(soc.dmac.chstat(4), 0, "DR_MOD untouched");
        // A second start after another long DMA gap also discards empty clocks.
        wr!(start + 120_000_000_000, ch + 0x28, 2);
        wr!(start + 130_000_000_000, ch + 0x2c, 0x61222269);
        wr!(start + 130_000_000_000, ch + 0x28, 1);
        let st = soc.read(&Ctx { now_ns: start + 130_000_000_000 }, ch + 0x24, 4, &mut m, &mut NoPeers).unwrap().0;
        assert_eq!(st & 1, 1);
        assert_eq!(soc.dmac.ren_ends, 0);
    }

    #[test]
    fn ssif_transmit_moves_a_whole_set_when_it_falls_due() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(map::RAM_BASE, 0x1000);
        let ch4 = map::DMAC_BASE + 4 * 0x40;
        let at = |ns| Ctx { now_ns: ns };
        let p = &mut NoPeers;
        soc.write(&T, map::DMARS_BASE + 8, 4, 0xe1, &mut m, p);
        // REN | RSW | DEM, fixed destination (DAD), 32-bit units, channel 4.
        soc.write(&T, ch4 + 0x2c, 4, 0x6122_2264, &mut m, p);
        for (k, v) in [map::RAM_BASE + 0x400, map::SSIF0_BASE + 0x18, 0x240, map::RAM_BASE + 0x640, map::SSIF0_BASE + 0x18, 0x240].into_iter().enumerate() {
            soc.write(&T, ch4 + 4 * k as u32, 4, v, &mut m, p);
        }
        soc.write(&T, map::SSIF0_BASE + 0x10, 4, 0x08, &mut m, p); // SSIFCR.TIE
        soc.write(&T, map::SSIF0_BASE, 4, 2, &mut m, p);
        soc.write(&T, ch4 + 0x28, 4, 1, &mut m, p);
        let mut sets = 0;
        let p0 = soc.dma_stats.0;
        for k in 1..=40u64 {
            let t = k * 250_000;
            if soc.read(&at(t), ch4 + 0x24, 4, &mut m, p).unwrap().0 & 0x20 != 0 {
                sets += 1;
                soc.write(&at(t), ch4 + 0x28, 4, 0x20, &mut m, p);
                // The pump sets REN | DEM again, which the switch cleared.
                let cfg = soc.read(&at(t), ch4 + 0x2c, 4, &mut m, p).unwrap().0;
                soc.write(&at(t), ch4 + 0x2c, 4, cfg | 0x4100_0000, &mut m, p);
            }
        }
        // The first set goes 8 words (the FIFO) early.
        assert_eq!(sets, 13, "a set every 750 us");
        // A pass to move each set, one for each CLREND and one for each
        // REN re-arm (the firmware writes both every half).
        assert!(soc.dma_stats.0 - p0 <= 3 * sets + 1, "{} passes", soc.dma_stats.0 - p0);
    }

    /// SSIF0's receive stream as the IC-7300 runs it (DMARS 0xe2, words
    /// from SSIFRDR into RAM, ping-pong sets of 72 frames, polled from a
    /// 250 us tick): an access to some other DMA device does not serve it;
    /// a DMAC read moves a set only once all of it has arrived, then the
    /// whole set at once, with CHSTAT as the firmware expects; reads in
    /// between move nothing.
    #[test]
    fn ssif_stream_moves_one_whole_set_when_it_falls_due() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(map::RAM_BASE, 0x1000);
        let ch1 = map::DMAC_BASE + 0x40;
        let at = |ns| Ctx { now_ns: ns };
        let p = &mut NoPeers;
        const SET: u32 = 0x240;
        const SET_NS: u64 = 750_000;
        soc.write(&T, map::DMARS_BASE, 4, 0xe2 << 16, &mut m, p);
        // REN | RSW | DEM, SAD, 32-bit units, channel 1.
        soc.write(&T, ch1 + 0x2c, 4, 0x6112_2261, &mut m, p);
        for (k, v) in [map::SSIF0_BASE + 0x1c, map::RAM_BASE + 0x400, SET, map::SSIF0_BASE + 0x1c, map::RAM_BASE + 0x400 + SET, SET].into_iter().enumerate() {
            soc.write(&T, ch1 + 4 * k as u32, 4, v, &mut m, p);
        }
        soc.write(&T, map::SSIF0_BASE + 0x10, 4, 0x04, &mut m, p); // SSIFCR.RIE
        soc.write(&T, map::SSIF0_BASE, 4, 1, &mut m, p);
        soc.write(&T, ch1 + 0x28, 4, 1, &mut m, p);
        let ssif = MAP.iter().position(|m| m.base == map::SSIF0_BASE).unwrap();
        assert_eq!(soc.dma_waits, 1 << ssif, "only SSIF accesses need the DMAC now");
        let moved = |soc: &Soc| soc.dma_stats.1;
        let passes = |soc: &Soc| soc.dma_stats.0;
        let chstat = |soc: &mut Soc, m: &mut Ram, t| soc.read(&at(t), ch1 + 0x24, 4, m, &mut NoPeers).unwrap().0;
        let before = moved(&soc);
        soc.read(&at(200_000), scif_base(0) + 0x10, 2, &mut m, p);
        assert_eq!(moved(&soc), before, "a SCIF access polls only the SCIF's lines");
        assert_eq!(chstat(&mut soc, &mut m, 500_000) & 0x60, 0, "two thirds of a set: nothing yet");
        assert_eq!(moved(&soc), before);
        assert_eq!(chstat(&mut soc, &mut m, SET_NS - 1) & 0x60, 0);
        let p0 = passes(&soc);
        let st = chstat(&mut soc, &mut m, SET_NS);
        assert_eq!(st & 0xe1, 0xe1, "EN, END, TC and SR (N0 has filled): {st:#x}");
        assert_eq!(moved(&soc) - before, 144, "the whole set, in one pass");
        assert_eq!(passes(&soc) - p0, 1);
        // The firmware's tick: 250 us apart, CLREND after each set.
        // The pump sets REN | DEM again (0x41000000), which the switch cleared.
        let rearm = |soc: &mut Soc, m: &mut Ram, t| {
            let cfg = soc.read(&at(t), ch1 + 0x2c, 4, m, &mut NoPeers).unwrap().0;
            soc.write(&at(t), ch1 + 0x2c, 4, cfg | 0x4100_0000, m, &mut NoPeers);
        };
        soc.write(&at(SET_NS), ch1 + 0x28, 4, 0x20, &mut m, p);
        rearm(&mut soc, &mut m, SET_NS);
        let p1 = passes(&soc);
        let mut sets = 1;
        for k in 4..=40u64 {
            let t = k * 250_000;
            if chstat(&mut soc, &mut m, t) & 0x20 != 0 {
                sets += 1;
                soc.write(&at(t), ch1 + 0x28, 4, 0x20, &mut m, p);
                rearm(&mut soc, &mut m, t);
            }
        }
        assert_eq!(sets, 13, "a set every 750 us to 10 ms, seen on every third tick");
        assert_eq!(moved(&soc) - before, 144 * sets);
        // One pass to move each set, one for each CLREND write and one for
        // each REN re-arm; none for the reads in between.
        assert_eq!(passes(&soc) - p1, 3 * (sets - 1));
    }

    #[test]
    fn power_key_reaches_the_gic_through_the_intc() {
        let mut soc = Soc::new(IC7300);
        let mut m = Ram::new(0, 0);
        soc.write(&T, map::INTC_EXT_BASE + 2, 2, 1 << 14, &mut m, &mut NoPeers);
        soc.dev.extirq.set_pin(7, false);
        soc.update_all(&T, &mut m, &mut NoPeers);
        assert_eq!(soc.read(&T, map::GIC_DIST_BASE + ICDISPR + 4, 4, &mut m, &mut NoPeers).unwrap().0, 1 << 7);
    }
}
