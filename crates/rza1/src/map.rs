//! RZ/A1H physical addresses (icom-emu hw/rza1/rz_a1h.h and
//! notes/memory-map.md; the RZ/A1H hardware manual, R01UH0403).

/// SPI multi-I/O bus space, channel 0: the boot flash, executed in place.
pub const FLASH0_BASE: u32 = 0x1800_0000;
/// On-chip RAM.
pub const RAM_BASE: u32 = 0x2000_0000;

pub const SPIBSC0_BASE: u32 = 0x3fef_a000;
/// The second SPI multi-I/O bus controller (XIP window 0x1c000000). The
/// IC-9700 drives its configuration flash (IC331) through it in SPI mode;
/// the IC-7300 leaves it alone.
pub const SPIBSC1_BASE: u32 = 0x3fef_b000;
pub const SPIBSC_SIZE: u32 = 0x100;
/// AXIBUSCTL3..8 (manual 5.10.5-10).
pub const AXI_CACHE_BASE: u32 = 0xfcfe_1a10;
/// Bus State Controller register base (manual table 8.4).
pub const BSC_BASE: u32 = 0x3fff_c000;
/// The PL310 L2 cache controller (an external block on this SoC: to the
/// guest just a device, nothing to do with the A53's own L2).
pub const L2C_BASE: u32 = 0x3fff_f000;
pub const L2C_SIZE: u32 = 0x1000;
/// Ports: P/PSR/PPR/PM/PMC/PFC/PFCE/PNOT/PMSR/PMCSR/PFCAE from here, and
/// the PIBC/PBDC/PIPC cluster 0x4000 above.
pub const GPIO_BASE: u32 = 0xfcfe_3000;
pub const GPIO_SIZE: u32 = 0x5000;

/// CPG (FRQCR at +0x10, FRQCR2 at +0x14, standby control further up).
pub const CPG_BASE: u32 = 0xfcfe_0000;
pub const CPG_SIZE: u32 = 0x500;

pub const GIC_DIST_BASE: u32 = 0xe820_1000;
pub const GIC_CPU_BASE: u32 = 0xe820_2000;
pub const GIC_PAGE: u32 = 0x1000;
/// The PL390 on the RZ/A1H implements priority bits [7:3] (Renesas's
/// driver: "Priority[7:3] of ICDIPRn is valid").
pub const GIC_PRIORITY_BITS: u32 = 5;
pub const OSTM0_BASE: u32 = 0xfcfe_c000;
/// OSTM0TINT and OSTM1TINT (Renesas's r_intc.h; absolute GIC IDs).
pub const OSTM_IRQS: [u32; 2] = [134, 135];
pub const MTU2_BASE: u32 = 0xfcff_0000;

/// SDHI channel 0 (manual chapter 50), the SD slot. Its three lines,
/// from the manual's interrupt table (all level): SDHI0_3 card detect,
/// SDHI0_0 card access, SDHI0_1 SDIO.
pub const SDHI0_BASE: u32 = 0xe804_e000;
pub const SDHI0_CD_IRQ: u32 = 302;
pub const SDHI0_ACCESS_IRQ: u32 = 303;
pub const SDHI0_SDIO_IRQ: u32 = 304;

/// VDC5 channel 0, the LCD controller (its LVDS block is inside, +0x630).
/// Interrupt types 0..22 are GIC 75..97 (r_intc.h INTC_ID_S0_VI_VSYNC0..).
pub const VDC50_BASE: u32 = 0xfcff_7400;
pub const VDC50_IRQ_BASE: u32 = 75;

/// The OpenVG engine, mapped as one device from its tessellator page
/// (0xE8102000) through its FIFO and interrupt block (0xE8104000..+0x100);
/// see openvg.rs. INT0 is the completion interrupt; the firmware also
/// unmasks INT1..3 (131..133), which nothing raises.
pub const OPENVG_BASE: u32 = 0xe810_2000;
/// FIFO register-state readback window; backed by OpenVg's register file.
pub const OPENVG_STATE_BASE: u32 = 0xe812_0000;
pub const OPENVG_INT0_IRQ: u32 = 130;
/// ETHER, the Ethernet controller (manual section 26): its E-DMAC from
/// EDSR here, the E-MAC at +0x500, and ARSTR and the TSU at +0x1800 to the
/// CAM table's end (ether.rs). ETHERI is its one interrupt, a level (the
/// manual's interrupt table, 7.3).
pub const ETHER_BASE: u32 = 0xe820_3000;
pub const ETHERI_IRQ: u32 = 359;

// ---- Serial channels: SCIF, RSPI, SSIF ----------------------------------
//
// GIC IDs are icom-emu's (hw/rza1/rz_a1h.h), each derived from the
// RZ/A1H's interrupt table and cross-checked where the firmware gave a
// literal: TXI3 = 236 is the ID the IC-7300's front-panel driver enables,
// SPRI2 = 277 the FPGA's sweep handler. DMA request codes are DMARS
// values (MID << 2 | RID) as the firmware writes them, which pin down the
// MID bases: 0x6d (IC-9700, SCIF3 TX), 0x129/0x12a (IC-7300, RSPI2
// TX/RX), 0xe1/0xe2/0xe6 (IC-7300, SSIF0 TX/RX and SSIF1 RX).

/// SCIF0-7, 0x800 apart. 0x2c bytes of registers (SCSMR..SCEMR).
pub const SCIF0_BASE: u32 = 0xe800_7000;
pub const SCIF_STRIDE: u32 = 0x800;
pub const SCIF_SIZE: u32 = 0x30;
pub const SCIF_COUNT: u32 = 8;
/// Each channel has four lines from here: BRI, ERI, RXI, TXI.
pub const SCIF0_BRI_IRQ: u32 = 221;
pub const SCIF_IRQ_STRIDE: u32 = 4;

/// RSPI0-4, 0x800 apart.
pub const RSPI0_BASE: u32 = 0xe800_c800;
pub const RSPI_STRIDE: u32 = 0x800;
pub const RSPI_COUNT: u32 = 5;
/// SPCR at +0 to SPBFDR, 16 bits at +0x22 (manual table 16.2).
pub const RSPI_SIZE: u32 = 0x24;
/// Each channel has three lines from here: SPEI, SPRI, SPTI.
pub const RSPI0_SPEI_IRQ: u32 = 270;
pub const RSPI_IRQ_STRIDE: u32 = 3;

/// RIIC0-3, 0x400 apart (manual table 18.3); ICCR1 at +0 to ICDRR at
/// +0x40, each a 32-bit register.
pub const RIIC0_BASE: u32 = 0xfcfe_e000;
pub const RIIC_STRIDE: u32 = 0x400;
pub const RIIC_SIZE: u32 = 0x44;
pub const RIIC_COUNT: u32 = 4;
/// Each channel has eight lines from here (manual table 7.3): TEI, RI,
/// TI, SPI, STI, NAKI, ALI, TMOI. RI and TI are edge-detected.
pub const RIIC0_TEI_IRQ: u32 = 189;
pub const RIIC_IRQ_STRIDE: u32 = 8;

/// USB 2.0 host/function modules 0 and 1 (manual table 29.2: SYSCFG0 at
/// +0 to D1FIFOB7 at +0x19c), and USBI0/USBI1 (table 7.3).
pub const USB0_BASE: u32 = 0xe801_0000;
pub const USB1_BASE: u32 = 0xe820_7000;
pub const USB_SIZE: u32 = 0x1a0;
pub const USB0_IRQ: u32 = 73;

/// SSIF0-5, one 0x800 page each; the model takes all six pages.
pub const SSIF0_BASE: u32 = 0xe820_b000;
pub const SSIF_STRIDE: u32 = 0x800;
pub const SSIF_COUNT: u32 = 6;
pub const SSIF_SIZE: u32 = SSIF_STRIDE * SSIF_COUNT;

/// DMA request sources (DMARS fields): MID << 2 | RID.
pub const DMA_RID_TX: u32 = 1;
pub const DMA_RID_RX: u32 = 2;
pub const SCIF0_DMA_MID: u32 = 0x18;
pub const RSPI0_DMA_MID: u32 = 0x48;
pub const SSIF0_DMA_MID: u32 = 0x38;
/// SDHI0 (manual table 9.4, MID 011_0000; SDHI1 is 011_0001).
pub const SDHI0_DMA_MID: u32 = 0x30;
/// RIIC TI/RI (manual table 9.4, MID 110_0000 + n).
pub const RIIC0_DMA_MID: u32 = 0x60;
/// SCUX FFD0_n / FFU0_n (manual table 9.4, MID 100_0000 + n): RID 1 is the
/// download request, samples into DMATDn_CIM; RID 2 the upload, out of
/// DMATUn_CIM.
pub const SCUX_DMA_MID: u32 = 0x40;

/// The DMARS code that selects channel `n` of a block whose channel 0 has
/// MID `mid0`, in direction `rid`. (The IC-9700 programs SSIF4 RX as 0xf3,
/// RID 3, the manual's combined request for that channel; that one does
/// not follow this pattern.)
pub const fn dmars(mid0: u32, n: u32, rid: u32) -> u32 {
    (mid0 + n) << 2 | rid
}
pub const MTU2_SIZE: u32 = 0x400;
/// TGI0A; the MTU2's 25 lines run contiguously to TCI4V (163), see
/// `mtu2::IRQS`. TGI3A, the IC-7300's 250 µs tick, is 154.
pub const MTU2_TGI0A_IRQ: u32 = 139;
pub const MTU2_TGI3A_IRQ: u32 = 154;

/// P0φ, the peripheral clock OSTM, MTU2 and the WDT count from:
/// 32 MHz with the 48 MHz crystal in clock mode 1 that the IC-7300 uses
/// (icom-emu took it from the schematic, ostm.c). The models take it as a
/// constructor argument, so a radio clocked differently passes its own;
/// this is the value every model was checked against.
pub const P0_HZ: u32 = 32_000_000;
/// P1φ, the clock SCIF's baud generator and RSPI's bit rate divide:
/// twice P0φ, 64 MHz on the IC-7300.
pub const P1_HZ: u32 = 64_000_000;

/// DMAC: channels 0-7 from here (0x40 each, DCTRL/DSTAT at +0x300), 8-15
/// from +0x400 in the same layout.
pub const DMAC_BASE: u32 = 0xe820_0000;
pub const DMAC_SIZE: u32 = 0x800;
/// DMAINT0; channel n is 41 + n. Edge-configured by the firmware.
pub const DMAC_DMAINT0_IRQ: u32 = 41;
/// DMARS0-7: each channel's request source, two channels a register.
pub const DMARS_BASE: u32 = 0xfcfe_1000;
pub const DMARS_SIZE: u32 = 0x20;

/// The watchdog, WTCSR/WTCNT/WRCSR at +0/+2/+4: inside the CPG's range,
/// which is plain storage around it.
pub const WDT_BASE: u32 = 0xfcfe_0000;
pub const WDT_SIZE: u32 = 6;

/// The A/D converter: DRA-DRH at +0..+0xe, ADCSR at +0x60. No interrupt:
/// the firmware never waits on one.
pub const ADC_BASE: u32 = 0xe800_5800;
pub const ADC_SIZE: u32 = 0x100;

/// STBREQ1/2 and STBACK1/2, inside the CPG's range like the WDT.
pub const STBC_BASE: u32 = 0xfcfe_0030;
/// Deep standby's registers (RRAMKP..XTALCTR), manual 55.2.25-30.
pub const DSTBY_BASE: u32 = 0xfcff_1800;
pub const STBC_SIZE: u32 = 0x18;

/// The IRQ0-7 pin front end (ICR0, ICR1, IRQRR): where the IC-7300's own
/// PWRK set-up points, not the INTC base of Renesas' sample headers.
pub const INTC_EXT_BASE: u32 = 0xfcfe_f800;
pub const INTC_EXT_SIZE: u32 = 8;
/// IRQn is GIC 32 + n (IC-7300: CI-V busy IRQ3 = 35, PWRK IRQ7 = 39).
pub const EXT_IRQ0_IRQ: u32 = 32;

// ---- What an address is on the bus (Table 5.5) -------------------------

/// Where a Cortex-A9 access lands on the RZ/A1H's buses, from manual
/// R01UH0403 Rev.7.00 section 5.4, Table 5.5 (pages 5-6 to 5-9). Used for
/// accesses no model claimed: only [`Area::Reserved`] has no slave behind
/// it, so only it answers with an AXI error (Table 5.5 notes 3 and 7: "a
/// decode error or a slave error will occur"), which the A9 takes as a
/// synchronous external abort. Everything else is real hardware that hv
/// may merely not model, and silicon would answer it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    /// No slave: DECERR.
    Reserved,
    /// External bus space CSn (BSC). The BSC runs a bus cycle whether or
    /// not anything is wired to that chip select; nothing in chapter 8
    /// returns an error response for an access, so an unwired CS space
    /// reads whatever the data bus floats to (section 8.4.8: the only
    /// way a cycle is cut short is a WAIT timeout, which needs WAIT
    /// enabled and driven). hv reads it as 0.
    Cs(u8),
    /// The 0x4000_0000 mirror of CSn.
    CsMirror(u8),
    /// SPI multi I/O bus space, channel n (SPIBSC external address mode).
    Spi(u8),
    SpiMirror(u8),
    /// On-chip large-capacity RAM, 0x2000_0000-0x209F_FFFF.
    Ram,
    /// Its 0x6000_0000 mirror.
    RamMirror,
    /// One of the table's I/O areas: peripheral registers. Gaps between
    /// modules inside one are not listed as reserved, so they are not
    /// treated as such.
    Io,
    /// Cortex-A9 private area, 0xF000_0000-0xF000_1FFF.
    Private,
    /// 0xFFFF_0000-0xFFFF_FFFF, the boot ROM's I/O area.
    Rom,
}

/// The reserved rows of Table 5.5, plus note 3's tail of the
/// 0xE820_0000 I/O area (0xE821_5800-0xE822_FFFF: "a decode error or
/// slave error will occur"). Inclusive ranges.
pub const RESERVED: [(u32, u32); 12] = [
    (0x20a0_0000, 0x3fef_9fff),
    (0x3fef_c000, 0x3fff_bfff),
    (0x60a0_0000, 0xdfff_ffff),
    (0xe000_0000, 0xe7ff_ffff),
    (0xe802_0000, 0xe802_ffff),
    (0xe805_0000, 0xe80f_ffff),
    (0xe814_0000, 0xe81f_ffff),
    (0xe821_5800, 0xe822_ffff),
    (0xe823_0000, 0xefff_ffff),
    (0xf000_2000, 0xfbff_ffff),
    (0xfc08_0000, 0xfcfd_ffff),
    (0xfd00_0000, 0xfffe_ffff),
];

pub fn area(a: u32) -> Area {
    if RESERVED.iter().any(|&(lo, hi)| (lo..=hi).contains(&a)) {
        return Area::Reserved;
    }
    match a {
        0x0000_0000..=0x17ff_ffff => Area::Cs((a >> 26) as u8),
        0x1800_0000..=0x1fff_ffff => Area::Spi(((a >> 26) & 1) as u8),
        0x2000_0000..=0x209f_ffff => Area::Ram,
        0x4000_0000..=0x57ff_ffff => Area::CsMirror(((a >> 26) & 7) as u8),
        0x5800_0000..=0x5fff_ffff => Area::SpiMirror(((a >> 26) & 1) as u8),
        0x6000_0000..=0x609f_ffff => Area::RamMirror,
        0xf000_0000..=0xf000_1fff => Area::Private,
        0xffff_0000..=0xffff_ffff => Area::Rom,
        // 0x3FEF_A000-0x3FEF_BFFF (SPIBSC), 0x3FFF_C000- (BSC, PL310),
        // 0xE800_0000-, 0xE803_0000-, 0xE810_0000- (OpenVG), 0xE820_0000-,
        // 0xFC00_0000- (CoreSight), 0xFCFE_0000-0xFCFF_FFFF.
        _ => Area::Io,
    }
}

#[cfg(test)]
mod area_tests {
    use super::*;

    #[test]
    fn the_reserved_rows_abort_and_their_neighbours_do_not() {
        // j1dsnap's turn-1 store (DFSR 0x808 on silicon).
        assert_eq!(area(0xe8be_3724), Area::Reserved);
        for &(lo, hi) in &RESERVED {
            assert_eq!(area(lo), Area::Reserved);
            assert_eq!(area(hi), Area::Reserved);
            // Rows that abut (0x60A0_0000-/0xE000_0000-, note 3's tail and
            // 0xE823_0000-) merge; otherwise the next address is a slave.
            let listed = |a: u32| RESERVED.iter().any(|&(l, h)| (l..=h).contains(&a));
            if !listed(lo - 1) {
                assert_ne!(area(lo - 1), Area::Reserved, "{lo:#x}");
            }
            if !listed(hi + 1) {
                assert_ne!(area(hi + 1), Area::Reserved, "{hi:#x}");
            }
        }
    }

    #[test]
    fn every_modelled_device_is_in_a_real_area() {
        // Each base hv models is somewhere the table says a slave answers;
        // a device here and "reserved" there would mean one of them is wrong.
        let bases = [
            FLASH0_BASE, RAM_BASE, SPIBSC0_BASE, SPIBSC1_BASE, AXI_CACHE_BASE, BSC_BASE, L2C_BASE,
            GPIO_BASE, GPIO_BASE + GPIO_SIZE - 1, CPG_BASE, GIC_DIST_BASE, GIC_CPU_BASE, OSTM0_BASE,
            MTU2_BASE, SDHI0_BASE, VDC50_BASE, OPENVG_BASE, OPENVG_STATE_BASE, ETHER_BASE, SCIF0_BASE,
            SCIF0_BASE + SCIF_STRIDE * (SCIF_COUNT - 1), RSPI0_BASE, RSPI0_BASE + RSPI_STRIDE * (RSPI_COUNT - 1),
            RIIC0_BASE, USB0_BASE, USB1_BASE, SSIF0_BASE, SSIF0_BASE + SSIF_SIZE - 1, DMAC_BASE, DMARS_BASE,
            WDT_BASE, ADC_BASE, STBC_BASE, DSTBY_BASE, INTC_EXT_BASE,
        ];
        for b in bases {
            assert_ne!(area(b), Area::Reserved, "{b:#x}");
        }
        assert_eq!(area(0x0400_0000), Area::Cs(1));
        assert_eq!(area(0x0800_0000), Area::Cs(2));
        assert_eq!(area(0x0c00_0000), Area::Cs(3));
        assert_eq!(area(0x1400_0000), Area::Cs(5));
        assert_eq!(area(0x0000_0004), Area::Cs(0));
        assert_eq!(area(0x5000_0000), Area::CsMirror(4));
        assert_eq!(area(0x1c00_0000), Area::Spi(1));
        assert_eq!(area(0x6000_0000), Area::RamMirror);
        assert_eq!(area(0x609f_ffff), Area::RamMirror);
        assert_eq!(area(0xe821_57ff), Area::Io);
    }
}
