//! The BCM2711's PCIe root complex, the bus behind the VL805 USB
//! controller (stage (d) of `build/q/pi400-bringup.md`).
//!
//! The BCM2711 datasheet does not describe this block: its address map
//! (1.2.1, figure 1) places the PCIe range at 0x6_0000_0000-0x7_FFFF_FFFF
//! in the full 35-bit map, and that is all. Everything else here - the
//! register block's address, its layout, the reset sequence, the window
//! encodings and the config-space mechanism - comes from two permissively
//! licensed drivers for the same block, read with their licence headers
//! fetched first and recorded in LICENSES/:
//!
//! - the Pi 4 UEFI firmware, tianocore edk2-platforms, BSD-2-Clause-Patent:
//!   `Silicon/Broadcom/Bcm27xx/Include/IndustryStandard/Bcm2711.h` (the
//!   register names and offsets), `.../Library/Bcm2711PciHostBridgeLib/
//!   Bcm2711PciHostBridgeLibConstructor.c` (the bring-up order),
//!   `.../Library/Bcm2711PciSegmentLib/PciSegmentLib.c` (config access) and
//!   `Platform/RaspberryPi/RPi4/RPi4.dsc` (the addresses);
//! - FreeBSD's `sys/arm/broadcom/bcm2835/bcm2838_pci.c`, ISC (the same
//!   sequence with its own names, the inbound window arithmetic, the
//!   warning that probing bus 0 beyond the root port locks the memory
//!   controller, and the DMA ceiling it found by experiment).
//!
//! Where the two differ the choice is noted at the line. No Linux, U-Boot
//! or circle source was read. The PCI-side facts (config header layout,
//! BARs, the bridge's bus numbers and memory window) are the PCI Local Bus
//! and PCI Express base specifications.
//!
//! The ARM reaches PCIe memory through one outbound window: a run of
//! CPU addresses inside the datasheet's PCIe range that the root complex
//! forwards to a run of PCI bus addresses. The VL805's registers are put
//! at the window's first page, so the xHCI driver sees them at
//! [`CPU_WINDOW`] - above 4 GB, which is why `mmu` maps that gigabyte.
//! Inbound, the controller's DMA reaches RAM through "RC_BAR2": PCI
//! address 0 maps to ARM address 0 for the first 4 GB, so a DMA address is
//! the ARM physical address. FreeBSD saw corruption above 960 MB with
//! that mapping and does not know why; every buffer this program hands
//! the controller lies in its own image, well below that.

use crate::{Bus, Clock};

/// The root complex's register block: edk2's RPi4.dsc
/// (`PcdBcm27xxPciRegBase 0xfd500000`), inside the main peripheral range
/// (datasheet 1.2.3), below the 0x7E window.
pub const BASE: usize = 0xFD50_0000;

// Register offsets, named as edk2's Bcm2711.h names them (FreeBSD's names
// in the comments where they differ).
/// The root port's own PCI config space, from offset 0; the PCIe
/// capability is at 0xAC, so its link status word is at 0xBC
/// (FreeBSD REG_BRIDGE_LINK_STATE, read `>> 16`).
pub const RC_CFG_PCIE_LINK_STATUS: usize = 0x00BC;
/// Endian mode for RC_BAR2 in bits 3:2; 0 is little endian.
pub const RC_CFG_VENDOR_SPECIFIC_REG1: usize = 0x0188;
/// The root port's class code (PCI_ID_VAL3 in FreeBSD): it comes up
/// calling itself an endpoint and must be told it is a bridge.
pub const RC_CFG_PRIV1_ID_VAL3: usize = 0x043C;
/// FreeBSD REG_DMA_CONFIG.
pub const MISC_CTRL: usize = 0x4008;
pub const CPU_2_PCIE_MEM_WIN0_LO: usize = 0x400C;
pub const CPU_2_PCIE_MEM_WIN0_HI: usize = 0x4010;
/// PCIe to GISB window (FreeBSD REG_BRIDGE_GISB_WINDOW): off.
pub const RC_BAR1_CONFIG_LO: usize = 0x402C;
/// The inbound window: PCI addresses to RAM (FreeBSD REG_DMA_WINDOW_LOW/HIGH).
pub const RC_BAR2_CONFIG_LO: usize = 0x4034;
pub const RC_BAR2_CONFIG_HI: usize = 0x4038;
/// A second inbound window (FreeBSD REG_DMA_WINDOW_1): off.
pub const RC_BAR3_CONFIG_LO: usize = 0x403C;
/// FreeBSD REG_BRIDGE_STATE.
pub const PCIE_STATUS: usize = 0x4068;
pub const REVISION: usize = 0x406C;
pub const CPU_2_PCIE_MEM_WIN0_BASE_LIMIT: usize = 0x4070;
pub const CPU_2_PCIE_MEM_WIN0_BASE_HI: usize = 0x4080;
pub const CPU_2_PCIE_MEM_WIN0_LIMIT_HI: usize = 0x4084;
pub const HARD_DEBUG: usize = 0x4204;
pub const INTR2_CPU_MASK_SET: usize = 0x4310;
pub const INTR2_CPU_MASK_CLR: usize = 0x4314;
/// The config space of the function named in EXT_CFG_INDEX, a 4 KB page.
pub const EXT_CFG_DATA: usize = 0x8000;
pub const EXT_CFG_INDEX: usize = 0x9000;
/// Bridge reset (FreeBSD REG_BRIDGE_CTRL).
pub const RGR1_SW_INIT_1: usize = 0x9210;

/// RGR1_SW_INIT_1: bit 1 resets the bridge, bit 0 holds PERST# (the
/// endpoint's reset) asserted. FreeBSD calls them RESET and DISABLE.
pub const SW_INIT: u32 = 0x2;
pub const SW_PERST: u32 = 0x1;
/// HARD_DEBUG: the SerDes power-down, cleared to bring the PHY up, and the
/// CLKREQ# debug enable both drivers set once the link is up.
pub const SERDES_IDDQ: u32 = 1 << 27;
pub const CLKREQ_DEBUG_ENABLE: u32 = 0x2;
/// MISC_CTRL fields.
pub const SCB_ACCESS_EN: u32 = 0x1000;
pub const CFG_READ_UR_MODE: u32 = 0x2000;
pub const MAX_BURST_SIZE_MASK: u32 = 0x30_0000;
pub const SCB0_SIZE_SHIFT: u32 = 27;
pub const SCB0_SIZE_MASK: u32 = 0xF800_0000;
/// PCIE_STATUS: bits 4 and 5 together are "link up" (both drivers wait for
/// 0x30), bit 7 says the controller is in root-complex mode.
pub const STATUS_LINK_UP: u32 = 0x30;
pub const STATUS_RC_MODE: u32 = 0x80;

/// Where the outbound window is, on each side. The PCI bus addresses are
/// edk2's (`PcdBcm27xxPciBusMmioAdr 0xf8000000`, 64 MB); the CPU side is
/// the datasheet's PCIe range from its start (edk2 `PcdBcm27xxPciCpuMmioAdr
/// 0x600000000`). Not 1:1: the ARM cannot address PCI 0xF800_0000 as
/// itself, since that is RAM on a 4 GB board.
pub const PCI_WINDOW: u64 = 0xF800_0000;
pub const CPU_WINDOW: usize = 0x6_0000_0000;
pub const WINDOW_SIZE: usize = 64 << 20;

/// The inbound window: 4 GB from PCI address 0 to ARM address 0 (edk2;
/// FreeBSD opens 8 GB). The size is encoded as log2(size) - 15
/// (edk2's comment: "1GB=0xf, 4G=0x11") in RC_BAR2_CONFIG_LO's low bits
/// and again in MISC_CTRL's SCB0_SIZE field.
pub const INBOUND_SIZE_LOG2: u32 = 32;
pub const INBOUND_SIZE_CODE: u32 = INBOUND_SIZE_LOG2 - 15;

/// How long the link gets to train after PERST# is released: both drivers
/// poll for 100 ms.
pub const LINK_TIMEOUT_US: u64 = 100_000;
/// How long PERST# is held before release. The two drivers hold it for
/// about a millisecond, after a firmware that has already brought the
/// endpoint up once; here it is the endpoint's only reset after whatever
/// the previous program left it doing (a running xHC with DMA in flight
/// when the watchdog fired, 12 Nov), so it gets the 100 ms the PCIe base
/// specification gives power-on (T_PVPERL).
pub const PERST_HOLD_US: u64 = 100_000;

/// A function on the bus: bus, device, function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bdf {
    pub bus: u8,
    pub dev: u8,
    pub func: u8,
}

impl Bdf {
    pub const ROOT: Bdf = Bdf { bus: 0, dev: 0, func: 0 };
    /// Where the VL805 is soldered (FreeBSD's `bcm2838_xhci.c`: "bus 1,
    /// slot 0, function 0").
    pub const VL805: Bdf = Bdf { bus: 1, dev: 0, func: 0 };

    /// The word EXT_CFG_INDEX takes, and the one the firmware's xHCI
    /// notify takes (`mbox::pci_device_address`): the same encoding.
    pub const fn index(self) -> u32 {
        (self.bus as u32) << 20 | (self.dev as u32) << 15 | (self.func as u32) << 12
    }
}

/// The VL805's identity: vendor 0x1106 (VIA), device 0x3483.
pub const VL805_ID: u32 = 0x3483_1106;
/// The VL805's config register that reads non-zero (and not all ones)
/// once its firmware is loaded (FreeBSD VL805_FIRMWARE_REG).
pub const VL805_FIRMWARE_REG: usize = 0x50;

/// What bring-up found out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// The controller's hardware revision (REVISION & 0xffff).
    pub revision: u32,
    /// PCIE_STATUS after the link came up.
    pub status: u32,
    /// Link speed code from the root port's link status: 1 is 2.5 GT/s, 2
    /// is 5 GT/s (PCIe base spec, Link Status register).
    pub speed: u32,
    /// Negotiated width, lanes.
    pub width: u32,
}

/// An endpoint found by [`enumerate`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Device {
    pub bdf: Bdf,
    pub vendor: u16,
    pub device: u16,
    /// Class code, 24 bits.
    pub class: u32,
    /// BAR0's size in bytes, from the all-ones probe.
    pub bar_size: u32,
    /// Where the ARM sees BAR0.
    pub mmio: usize,
}

/// The value the window's low/limit register takes for a CPU-side run
/// (FreeBSD `encode_cpu_window_low`): the base's megabyte number in bits
/// 15:4 and the last byte's megabyte number in bits 31:20. edk2 writes
/// the same two fields through masks 0xfff0 and 0xfff00000.
pub const fn cpu_window_base_limit(cpu: u64, size: u64) -> u32 {
    (((cpu >> 16) & 0xfff0) | ((cpu + size - 1) & 0xfff0_0000)) as u32
}

fn wait_us(clock: &impl Clock, us: u64) {
    let t0 = clock.micros();
    while clock.micros() - t0 < us {
        core::hint::spin_loop();
    }
}

/// Reset the root complex, open both windows, release the endpoint's reset
/// and wait for the link. The register sequence is edk2's constructor
/// with FreeBSD's order where they differ (FreeBSD releases the bridge's
/// disable flag only after the windows are set; edk2 de-asserts PERST#
/// last, after the windows and the interrupt masks - the two agree that
/// the endpoint's reset ends after the inbound window exists).
pub fn bring_up(bus: &impl Bus, clock: &impl Clock) -> Result<Link, &'static str> {
    let rmw = |reg: usize, clear: u32, set: u32| {
        let v = bus.read(BASE + reg);
        bus.write(BASE + reg, (v & !clear) | set);
    };
    // Bridge reset with PERST# held: edk2 waits 1 ms, FreeBSD 100 us; the
    // longer one costs nothing.
    rmw(RGR1_SW_INIT_1, 0, SW_INIT | SW_PERST);
    wait_us(clock, 1000);
    rmw(RGR1_SW_INIT_1, SW_INIT, 0);
    wait_us(clock, 1000);
    // The PHY out of power-down (FreeBSD zeroes the whole register; edk2
    // clears this one bit and reads the register back before its wait).
    rmw(HARD_DEBUG, SERDES_IDDQ, 0);
    let _ = bus.read(BASE + HARD_DEBUG);
    wait_us(clock, 1000);
    let revision = bus.read(BASE + REVISION) & 0xffff;

    // Inbound: PCI 0 .. 4 GB onto RAM from 0. MISC_CTRL carries the size
    // too, with SCB access and "unsupported request" on config reads of
    // absent functions (so a probe returns all ones rather than hanging),
    // burst size 128 (edk2's BURST_SIZE_128 is 0).
    rmw(
        MISC_CTRL,
        MAX_BURST_SIZE_MASK | SCB0_SIZE_MASK,
        SCB_ACCESS_EN | CFG_READ_UR_MODE | (INBOUND_SIZE_CODE << SCB0_SIZE_SHIFT),
    );
    bus.write(BASE + RC_BAR2_CONFIG_LO, INBOUND_SIZE_CODE);
    bus.write(BASE + RC_BAR2_CONFIG_HI, 0);
    bus.write(BASE + RC_BAR1_CONFIG_LO, 0);
    bus.write(BASE + RC_BAR3_CONFIG_LO, 0);

    // Outbound: the PCI side of the window, then the CPU side.
    bus.write(BASE + CPU_2_PCIE_MEM_WIN0_LO, PCI_WINDOW as u32);
    bus.write(BASE + CPU_2_PCIE_MEM_WIN0_HI, (PCI_WINDOW >> 32) as u32);
    bus.write(BASE + CPU_2_PCIE_MEM_WIN0_BASE_LIMIT, cpu_window_base_limit(CPU_WINDOW as u64, WINDOW_SIZE as u64));
    bus.write(BASE + CPU_2_PCIE_MEM_WIN0_BASE_HI, ((CPU_WINDOW as u64) >> 32) as u32 & 0xff);
    bus.write(BASE + CPU_2_PCIE_MEM_WIN0_LIMIT_HI, ((CPU_WINDOW as u64 + WINDOW_SIZE as u64 - 1) >> 32) as u32 & 0xff);

    // No interrupts from the bridge: everything here is polled.
    bus.write(BASE + INTR2_CPU_MASK_CLR, 0xffff_ffff);
    bus.write(BASE + INTR2_CPU_MASK_SET, 0xffff_ffff);

    // Release the endpoint's reset, held long enough to be one: the link
    // trains from here.
    wait_us(clock, PERST_HOLD_US);
    rmw(RGR1_SW_INIT_1, SW_PERST, 0);
    let t0 = clock.micros();
    let mut status;
    loop {
        status = bus.read(BASE + PCIE_STATUS);
        if status & STATUS_LINK_UP == STATUS_LINK_UP {
            break;
        }
        if clock.micros() - t0 > LINK_TIMEOUT_US {
            return Err("pcie: link did not come up");
        }
        wait_us(clock, 1000);
    }
    if status & STATUS_RC_MODE == 0 {
        return Err("pcie: controller is not in root-complex mode");
    }
    let link = bus.read(BASE + RC_CFG_PCIE_LINK_STATUS) >> 16;
    let speed = link & 0xf;
    let width = (link >> 4) & 0x3f;
    if speed == 0 {
        return Err("pcie: status says up but the link speed is 0");
    }

    // The root port as a PCI-PCI bridge (class 06, subclass 04), BAR2
    // little endian, CLKREQ# debug on - the three settings both drivers
    // make after the link is up.
    rmw(RC_CFG_PRIV1_ID_VAL3, 0x00ff_ffff, 0x06_04_00);
    rmw(RC_CFG_VENDOR_SPECIFIC_REG1, 0xC, 0);
    rmw(HARD_DEBUG, 0, CLKREQ_DEBUG_ENABLE);
    wait_us(clock, 100);
    Ok(Link { revision, status, speed, width })
}

/// Where `reg` of `bdf`'s config space is right now. The root port's is
/// at the block's own offset 0; any other function's is seen through the
/// EXT_CFG_DATA page after naming it in EXT_CFG_INDEX. None for a
/// function this controller must not be asked about: FreeBSD's driver
/// says probing other slots or functions on bus 0 "will lock up the
/// memory controller", and edk2's says bus 1 can hold one device only.
fn cfg_addr(bus: &impl Bus, bdf: Bdf, reg: usize) -> Option<usize> {
    if reg >= 4096 || !reg.is_multiple_of(4) || bdf.dev > 31 || bdf.func > 7 {
        return None;
    }
    if bdf == Bdf::ROOT {
        return Some(BASE + reg);
    }
    if bdf.bus == 0 || (bdf.bus == 1 && bdf.dev > 0) {
        return None;
    }
    bus.write(BASE + EXT_CFG_INDEX, bdf.index());
    Some(BASE + EXT_CFG_DATA + reg)
}

/// A 32-bit config read; all ones for a function that is not asked about
/// (which is also what the bus answers for an absent one).
pub fn cfg_read(bus: &impl Bus, bdf: Bdf, reg: usize) -> u32 {
    match cfg_addr(bus, bdf, reg) {
        Some(a) => bus.read(a),
        None => 0xffff_ffff,
    }
}

pub fn cfg_write(bus: &impl Bus, bdf: Bdf, reg: usize, value: u32) {
    if let Some(a) = cfg_addr(bus, bdf, reg) {
        bus.write(a, value);
    }
}

/// Config header offsets (PCI Local Bus spec 6.1).
pub mod cfg {
    pub const ID: usize = 0x00;
    pub const COMMAND: usize = 0x04;
    pub const CLASS: usize = 0x08;
    pub const BAR0: usize = 0x10;
    pub const BAR1: usize = 0x14;
    /// Type 1 header: primary, secondary, subordinate bus numbers.
    pub const BUS_NUMBERS: usize = 0x18;
    /// Type 1 header: the non-prefetchable memory window, base and limit
    /// in 1 MB units' top 12 bits.
    pub const MEMORY_WINDOW: usize = 0x20;
    pub const COMMAND_MEMORY: u32 = 0x2;
    pub const COMMAND_BUS_MASTER: u32 = 0x4;
}

/// Number the bus behind the root port, open its memory window onto the
/// outbound window, and find the VL805: bus 1, device 0, function 0,
/// with its BAR0 placed at the start of the window. `mapped_at` is where
/// the caller's page tables put [`CPU_WINDOW`] (hv's EL2 sees it at a
/// lower address than the physical one: its address space is 32 bits). The bridge's window
/// is the whole outbound window (FreeBSD "relocates" the window the port
/// came up with to the same place).
pub fn enumerate(bus: &impl Bus, mapped_at: usize) -> Result<Device, &'static str> {
    let root = Bdf::ROOT;
    let id = cfg_read(bus, root, cfg::ID);
    if id == 0xffff_ffff || id == 0 {
        return Err("pcie: root port config space does not answer");
    }
    let buses = cfg_read(bus, root, cfg::BUS_NUMBERS) & 0xff00_0000;
    cfg_write(bus, root, cfg::BUS_NUMBERS, buses | 0x00_01_01_00);
    let base_mb = (PCI_WINDOW >> 16) as u32 & 0xfff0;
    let limit_mb = ((PCI_WINDOW + WINDOW_SIZE as u64 - 1) >> 16) as u32 & 0xfff0;
    cfg_write(bus, root, cfg::MEMORY_WINDOW, limit_mb << 16 | base_mb);
    let cmd = cfg_read(bus, root, cfg::COMMAND) & 0xffff;
    cfg_write(bus, root, cfg::COMMAND, cmd | cfg::COMMAND_MEMORY | cfg::COMMAND_BUS_MASTER);

    let bdf = Bdf::VL805;
    let id = cfg_read(bus, bdf, cfg::ID);
    if id == 0xffff_ffff {
        return Err("pcie: nothing answers at bus 1 device 0");
    }
    let class = cfg_read(bus, bdf, cfg::CLASS) >> 8;
    // BAR0: a memory BAR (bit 0 clear), 64-bit if bits 2:1 are 10. Its
    // size from the all-ones probe (PCI spec 6.2.5.1), then placed at
    // the window's start.
    let bar = cfg_read(bus, bdf, cfg::BAR0);
    if bar & 1 != 0 {
        return Err("pcie: BAR0 is an I/O BAR");
    }
    cfg_write(bus, bdf, cfg::BAR0, 0xffff_ffff);
    let probe = cfg_read(bus, bdf, cfg::BAR0);
    let bar_size = (!(probe & !0xf)).wrapping_add(1);
    if bar_size == 0 || bar_size > WINDOW_SIZE as u32 {
        return Err("pcie: BAR0 has no usable size");
    }
    cfg_write(bus, bdf, cfg::BAR0, PCI_WINDOW as u32 | (bar & 0xf));
    if (bar >> 1) & 3 == 2 {
        cfg_write(bus, bdf, cfg::BAR1, (PCI_WINDOW >> 32) as u32);
    }
    let cmd = cfg_read(bus, bdf, cfg::COMMAND) & 0xffff;
    cfg_write(bus, bdf, cfg::COMMAND, cmd | cfg::COMMAND_MEMORY | cfg::COMMAND_BUS_MASTER);
    Ok(Device { bdf, vendor: id as u16, device: (id >> 16) as u16, class, bar_size, mmio: mapped_at })
}

/// Hold the endpoint in reset: what to do with a running controller before
/// the board resets under it, so the next boot's firmware and program find
/// it quiet rather than writing into memory they are loading.
pub fn hold_in_reset(bus: &impl Bus) {
    let v = bus.read(BASE + RGR1_SW_INIT_1);
    bus.write(BASE + RGR1_SW_INIT_1, v | SW_PERST);
}

/// The VL805's firmware revision, or None if no firmware is loaded
/// (FreeBSD `bcm_xhci_check_firmware`: zero or all ones means none).
pub fn vl805_firmware(bus: &impl Bus, bdf: Bdf) -> Option<u32> {
    match cfg_read(bus, bdf, VL805_FIRMWARE_REG) {
        0 | 0xffff_ffff => None,
        v => Some(v),
    }
}
