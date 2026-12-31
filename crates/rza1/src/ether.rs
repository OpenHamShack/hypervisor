//! ETHER, the RZ/A1H's Ethernet controller: the E-DMAC, the E-MAC with
//! its PHY management pins (PIR), and the TSU's registers, as one window
//! from `map::ETHER_BASE` (EDSR, 0xE8203000) to the end of the CAM table
//! (0xE82049FC). Interrupt ETHERI, `map::ETHERI_IRQ`.
//!
//! Written from the RZ/A1H hardware manual (R01UH0403EJ, section 26), and
//! checked against what the IC-9700's firmware (9700E150) does to it in
//! QEMU's reference trace, where nothing answered:
//!
//! - **Boot, 0.23 s**: the PHY is powered down over MDIO (BMCR 0, then
//!   0x0800), through PIR.
//! - **LAN bring-up, 3.78 s**: ARSTR = 1; EDSR = 3; EDMR = 3 (software
//!   reset) and EDMR read until it clears; ECMR's set-up written later. The
//!   PHY is reset and configured over MDIO (parts::lan8710 lists the
//!   frames), and 50 ms later the E-DMAC: TDLAR/TDFAR, RDLAR/RDFAR, TDFXR
//!   and RDFXR at the last of 16 descriptors of 16 bytes each, TDFFR =
//!   RDFFR = 1, EDMR 0x40 (little-endian frames), TRSCER 0, TFTR 0, FDR
//!   0x707, RMCR 1, RPADIR 0, FCFTR 0x70007, ECMR 0, RFLR 0, APR/MPR/
//!   TPAUSER 0, ECMR 0x02 then 0x01 (the firmware's read-modify-writes),
//!   EESR = 0xff7f009f (clear all), EESIPR 0x3f7f009f, CSMR 0, ECSR = 0x11,
//!   ECSIPR 0, ECMR |= RE | TE, EDRRR = 1, and the MAC address in MAHR/
//!   MALR.
//! - **From then on**: one MDIO frame every 20 ms, from a task of its own:
//!   a read of the PHY's BMSR, for the link bit. Each frame is 512 PIR
//!   writes and 16 PIR reads (eight writes a bit: MDC low twice, high twice
//!   (read here when the PHY drives), high twice, low twice), so 26,400
//!   accesses a second at QEMU's pace. With the link down nothing else is
//!   ever touched: no frame is sent or received.
//!
//! What is modelled:
//!
//! - **PIR** (26.3.5, 26.5.2): MDC, MMD and MDO go to the PHY lent per
//!   access (`port`, an `hv_core::mdio::MdioTarget`) whenever they change;
//!   MDI reads the line's level it returned. Half of the firmware's writes
//!   repeat the previous value and cost nothing more than the trap. With no
//!   PHY lent, MDIO is its pull-up and reads 1.
//! - **Resets**: ARSTR (26.3.1) resets everything but TXALCR0, RXNLCR0 and
//!   RXALCR0 (which only count frames, so read 0 here); EDMR's SWRT|SWRR
//!   (26.3.36) the E-MAC and E-DMAC registers except TDLAR, RDLAR and
//!   RMFCR, leaving the TSU's. Both complete at once: the manual's 256 and
//!   64 bus cycles are less than one trapped access.
//! - **Registers**: every one in table 26.2 holds what is written within
//!   its documented bits and resets to its documented value (FDR 0x71f,
//!   FCFTR 0x1700ff, CSMR 0xc000001a; the rest 0). EESR and ECSR clear by
//!   writing 1 (ECI follows ECSR & ECSIPR); EDSR, TSU_ADSBSY and the frame
//!   counters read 0.
//! - **Transmit** (26.3.37, 26.4.1): TR = 11 with ECMR.TE walks the
//!   descriptors from TDFAR: each valid one is written back (TACT, TWBI,
//!   TFE and TFS cleared; a frame's middle descriptors are not written back,
//!   as the manual says), TDFXR/TDFFR follow, a frame's last descriptor sets
//!   TC and, with TWBI, TWB; TDLE returns to TDLAR; an invalid descriptor
//!   clears TR (with TDE if it cut a frame). The frame itself goes to the
//!   wire, which the MAC cannot see: a PHY without link drops it. Frames
//!   are counted (`tx_frames`), not kept: nothing yet carries them further.
//! - **Receive** (26.3.38): RR = 1 reads the descriptor at RDFAR; an
//!   invalid one sets RDE and clears RR, a valid one waits for a frame,
//!   which never comes.
//! - **ETHERI**: a level, EESR & EESIPR (with ECI) non-zero.
//!
//! - **EDSR** (26.3.35): neither unit moves until ENT/ENR start it. Stock
//!   writes EDSR = 3 once, before EDMR's software reset, so the software
//!   reset spares it; ARSTR does not.
//! - **EDTRR**: only TR = 11 transmits; 00, 01 and 10 halt and read back 0.
//!
//! With `ether-wire`, bounded frame egress and receive descriptor DMA are
//! available to a board's virtual wire. Without it no wire storage is linked.
//! On that path the E-MAC's receive side is the manual's: the address
//! filter (PRM, MAHR/MALR, broadcast, and multicast through the CAM's
//! TSU_TEN/TSU_FWSLC/TSU_POST entries and ECMR.MCT); RFS7 (RMAF) with RFE
//! unless TRSCER masks it, EESR.RMAF and MAFCR for multicast; RMFCR for a
//! frame with no E-DMAC to take it; CSMR's intelligent checksum, on at
//! reset, into RD0's RCS/RCSE; ECMR.RCSC's sum appended to the frame; and
//! PAUSE frames under ECMR.RXF/PFR/ZPF/RZPF, holding transmission for TIME
//! quanta at 100 Mbit/s and counted in PFRCR.
//!
//! Not modelled: the receive FIFO (a frame arriving with RR = 0 is missed
//! at once, where silicon would hold a few for a later RR), automatic and
//! manual PAUSE *transmission* (TXF, MPR/APR), RFLR's too-long frames, the
//! VLAN filter, the error counters other than RMFCR/MAFCR/PFRCR, and
//! transmit timing (a frame is done when TR is written).

use crate::map;
use hv_core::mdio::{MdioTarget, NoTarget};
use hv_core::mmio::{Ctx, Device, GuestMem, Io};

pub const SIZE: u32 = 0x1a00;
/// Ethernet frames without preamble or FCS. Storage exists only for a wired guest.
#[cfg(feature = "ether-wire")]
pub const FRAME_MAX: usize = 1518;
/// Result of the last virtual-wire delivery. Kept outside snapshot state.
#[cfg(feature = "ether-wire")]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RxResult {
    #[default]
    None,
    Accepted,
    FrameLength,
    MacDisabled,
    DmaStopped,
    Padding,
    AddressFilter,
    /// A multicast frame the CAM refused (ECMR.MCT with TSU_TEN/POST).
    MulticastFilter,
    /// A PAUSE frame the E-MAC consumed (ECMR.RXF with PFR = 0).
    PauseConsumed,
    /// EDSR.ENR never written: the E-DMAC's receiving unit is not started.
    UnitStopped,
    DescriptorRead,
    CpuOwned,
    ZeroCapacity,
    BufferWrite,
    DescriptorWrite,
    WalkLimit,
}

/// State at entry to `receive_frame`, before DMA changes any descriptor.
#[cfg(feature = "ether-wire")]
#[derive(Clone, Copy, Debug, Default)]
pub struct RxDebug {
    pub result: RxResult,
    pub edmr: u32,
    pub ecmr: u32,
    pub edrrr: u32,
    pub rmcr: u32,
    pub rpadir: u32,
    pub rdlar: u32,
    pub rdfar: u32,
    pub descriptor: Option<[u32; 3]>,
}
#[cfg(feature = "ether-wire")]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Wire {
    frames: [[u8; FRAME_MAX]; 16],
    lengths: [usize; 16],
    head: usize,
    count: usize,
    partial: [u8; FRAME_MAX],
    len: usize,
    valid: bool,
}
#[cfg(feature = "ether-wire")]
impl Wire {
    fn new() -> Self {
        Self { frames: [[0; FRAME_MAX]; 16], lengths: [0; 16], head: 0, count: 0,
            partial: [0; FRAME_MAX], len: 0, valid: false }
    }
}

// E-DMAC (offsets from EDSR, 0xE8203000).
const EDSR: u32 = 0x000;
const TDLAR: u32 = 0x010;
const TDFAR: u32 = 0x014;
const TDFXR: u32 = 0x018;
const TDFFR: u32 = 0x01c;
const RDLAR: u32 = 0x030;
const RDFAR: u32 = 0x034;
const RDFXR: u32 = 0x038;
const RDFFR: u32 = 0x03c;
const EDMR: u32 = 0x400;
const EDTRR: u32 = 0x408;
const EDRRR: u32 = 0x410;
const EESR: u32 = 0x428;
const EESIPR: u32 = 0x430;
const TRSCER: u32 = 0x438;
const RMFCR: u32 = 0x440;
const TFTR: u32 = 0x448;
const FDR: u32 = 0x450;
const RMCR: u32 = 0x458;
const RPADIR: u32 = 0x460;
const FCFTR: u32 = 0x468;
const CSMR: u32 = 0x4e4;
// E-MAC.
const ECMR: u32 = 0x500;
const RFLR: u32 = 0x508;
const ECSR: u32 = 0x510;
const ECSIPR: u32 = 0x518;
pub const PIR: u32 = 0x520;
const APR: u32 = 0x554;
const MPR: u32 = 0x558;
const PFRCR: u32 = 0x560;
const TPAUSER: u32 = 0x564;
const MAFCR: u32 = 0x778;
const MAHR: u32 = 0x5c0;
const MALR: u32 = 0x5c8;
// TSU: ARSTR first, then the CAM's registers to 0xE82049FC.
pub const ARSTR: u32 = 0x1800;
const TSU_BASE: u32 = 0x1800;
const TSU_WORDS: usize = 0x80;
/// TSU_CTRST, TSU_FWSLC, TSU_VTAG0, TSU_TEN, TSU_POST1-4, and the CAM.
const TSU_STORED: [u32; 8] = [0x1804, 0x1838, 0x1858, 0x1864, 0x1870, 0x1874, 0x1878, 0x187c];
const TSU_ADR: u32 = 0x1900;
const TSU_FWSLC: u32 = 0x1838;
const TSU_TEN: u32 = 0x1864;
const TSU_POST1: u32 = 0x1870;

const EDMR_SWR: u32 = 0x3;
const EDMR_DL: u32 = 0x30;
const ECMR_PRM: u32 = 1 << 0;
const ECMR_TE: u32 = 1 << 5;
const ECMR_RE: u32 = 1 << 6;
const ECMR_MCT: u32 = 1 << 13;
const ECMR_RXF: u32 = 1 << 17;
const ECMR_PFR: u32 = 1 << 18;
const ECMR_ZPF: u32 = 1 << 19;
const ECMR_RZPF: u32 = 1 << 20;
const ECMR_RCSC: u32 = 1 << 23;
const ECMR_TRCCM: u32 = 1 << 26;
/// EDSR (26.3.35): the E-DMAC's transmitting and receiving units.
const EDSR_ENT: u32 = 1 << 1;
const EDSR_ENR: u32 = 1 << 0;
/// CSMR's CSEBL|CSMD, both set at reset: the intelligent checksum's
/// result is written back into RD0 unless the driver clears CSMR.
const CSMR_ON: u32 = 3 << 30;
const EESR_FR: u32 = 1 << 18;
const EESR_RMAF: u32 = 1 << 7;
/// RD0: RFE, RCSE, and RFS7 (multicast address frame).
const RD0_RFE: u32 = 1 << 27;
const RD0_RCSE: u32 = 1 << 26;
const RD0_RFS_RMAF: u32 = 1 << 23;
/// One PAUSE quantum, 512 bit times, at the 100 Mbit/s the LAN8710A
/// negotiates on the radio's LAN (ECMR has no speed bit to say otherwise).
const PAUSE_QUANTUM_NS: u64 = 5_120;
const EESR_TWB: u32 = 3 << 30;
const EESR_TC: u32 = 1 << 29 | 1 << 21;
const EESR_ECI: u32 = 1 << 22;
const EESR_TDE: u32 = 1 << 20;
const EESR_RDE: u32 = 1 << 17;
/// EESR's bits written 1 to clear: all but ECI and the reserved ones.
const EESR_W1C: u32 = 0xff3f_009f;

const PIR_MDC: u32 = 1 << 0;
const PIR_MMD: u32 = 1 << 1;
const PIR_MDO: u32 = 1 << 2;
const PIR_MDI: u32 = 1 << 3;

const TACT: u32 = 1 << 31;
const TDLE: u32 = 1 << 30;
const TFP_START: u32 = 1 << 29;
const TFP_END: u32 = 1 << 28;
const TFE: u32 = 1 << 27;
const TWBI: u32 = 1 << 26;
const TFS: u32 = 0xfff;
const RACT: u32 = 1 << 31;
/// Descriptors walked per transmit request at most: a list the firmware
/// left all valid would otherwise be walked for ever.
const TX_WALK: usize = 256;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Ether {
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub last_rx: RxDebug,
    #[cfg(feature = "ether-wire")]
    wire: Wire,
    irq: u32,
    tdlar: u32,
    tdfar: u32,
    tdfxr: u32,
    tdffr: u32,
    rdlar: u32,
    rdfar: u32,
    rdfxr: u32,
    rdffr: u32,
    edmr: u32,
    edtrr: u32,
    edrrr: u32,
    eesr: u32,
    eesipr: u32,
    trscer: u32,
    rmfcr: u32,
    tftr: u32,
    fdr: u32,
    rmcr: u32,
    rpadir: u32,
    fcftr: u32,
    csmr: u32,
    ecmr: u32,
    rflr: u32,
    ecsr: u32,
    ecsipr: u32,
    pir: u32,
    apr: u32,
    mpr: u32,
    tpauser: u32,
    mahr: u32,
    malr: u32,
    /// EDSR's ENT/ENR (write-only on silicon; reads here give 0 as there).
    edsr: u32,
    /// MAFCR and PFRCR, the multicast and PAUSE receive counters.
    mafcr: u32,
    pfrcr: u32,
    /// Transmission held by a received PAUSE frame until this time, and the
    /// guest time last seen (a frame arrives without a `Ctx`).
    pause_until_ns: u64,
    now_ns: u64,
    tsu: [u32; TSU_WORDS],
    /// The levels last put on the PHY's pins, and MDIO's level it answered.
    pins: Option<u32>,
    mdi: bool,
    /// A transmit or receive request waiting for `update`'s guest memory.
    tx_due: bool,
    rx_due: bool,
    /// A frame's first descriptors are done, its last not yet.
    tx_mid_frame: bool,
    irq_high: bool,
    tx_partial_bytes: u64,
    pub tx_dropped: u64,
    /// Frames and bytes handed to the wire; PIR writes that changed a pin.
    pub tx_frames: u64,
    pub tx_bytes: u64,
    pub pin_changes: u64,
    /// ohs9700-relay's diagnostic (notes/fwtry.md): whether the guest ever
    /// writes RMCR/EDRRR at all, and what RMCR reads as each `receive_frame`
    /// call is attempted - distinguishing "never configured for continuous
    /// reception" from "configured, but something still clears EDRRR".
    /// Never present with `snapshot`: these are not part of its state.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub rmcr_writes: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edrrr_writes: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edrrr_model_cleared: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub rmcr_at_last_feed: u32,
    /// EDMR writes with the software-reset bit set: the only other code
    /// path (`reset_mac_dmac`) that zeroes RMCR/EDRRR without going
    /// through their own write handlers, so it would not otherwise show
    /// up in `rmcr_writes`/`edrrr_writes` at all.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edmr_swr_writes: u64,
    /// EESR as last seen right before an SWR cleared it (`reset_mac_dmac`
    /// zeroes it): whatever condition the guest's own driver reacted to,
    /// before this diagnostic erases the evidence of it.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub eesr_at_last_swr: u32,
    /// EDTRR (TX trigger) writes, and `run_tx`'s own two sides of
    /// completing one descriptor: the write-back attempted (TFP_START or
    /// TFP_END), and how many of those `mem.write` itself refused - a
    /// silently discarded failure (`let _ = mem.write(...)`) would leave
    /// TACT set in guest memory forever despite hv believing the
    /// descriptor done, and OHS's own 1000 ms TX-completion wait would
    /// time out exactly like this (notes/fwtry.md).
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edtrr_writes: u64,
    /// EDTRR writes of TR = 00/01/10: on silicon a transmit *halt*, not a
    /// start (26.3.37). A driver kicking with 1 sends nothing.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edtrr_halt_writes: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub tx_writeback_attempted: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub tx_writeback_failed: u64,
    /// What the guest's own first read of EDMR/EDRRR/EDTRR saw after each
    /// SWR - reset()'s own wait condition (hal-rza1 ether.rs :108-123),
    /// captured as the guest sees it rather than inferred from this
    /// model's internal state, which a write/read ordering bug could
    /// make differ from what the guest actually observes.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub swr_generation: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edmr_read_gen: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edrrr_read_gen: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edtrr_read_gen: u64,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edmr_first_read_after_swr: u32,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edrrr_first_read_after_swr: u32,
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub edtrr_first_read_after_swr: u32,
}

impl Ether {
    /// A register's value as a guest read would give it, without the read's
    /// side effects (hv's f9aleave hook: one snapshot must not disturb the run).
    /// `reg` is a pure lookup; only the read-after-SWR bookkeeping is skipped.
    pub fn peek(&self, offset: u32) -> u32 {
        self.reg(offset & !3)
    }

    /// ECMR.RE: the firmware has switched the E-MAC's receiver on. Only the
    /// guest sets or clears it (or a reset, ARSTR or EDMR's), unlike
    /// EDRRR, which the E-DMAC itself drops when it runs out of
    /// descriptors; so a board can take it as "the network stack is up".
    pub fn receiver_on(&self) -> bool {
        self.ecmr & ECMR_RE != 0
    }

    pub fn new(irq: u32) -> Ether {
        let mut e = Ether {
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            last_rx: RxDebug::default(),
            #[cfg(feature = "ether-wire")]
            wire: Wire::new(),
            irq,
            tdlar: 0,
            tdfar: 0,
            tdfxr: 0,
            tdffr: 0,
            rdlar: 0,
            rdfar: 0,
            rdfxr: 0,
            rdffr: 0,
            edmr: 0,
            edtrr: 0,
            edrrr: 0,
            eesr: 0,
            eesipr: 0,
            trscer: 0,
            rmfcr: 0,
            tftr: 0,
            fdr: 0,
            rmcr: 0,
            rpadir: 0,
            fcftr: 0,
            csmr: 0,
            ecmr: 0,
            rflr: 0,
            ecsr: 0,
            ecsipr: 0,
            pir: 0,
            apr: 0,
            mpr: 0,
            tpauser: 0,
            mahr: 0,
            malr: 0,
            edsr: 0,
            mafcr: 0,
            pfrcr: 0,
            pause_until_ns: 0,
            now_ns: 0,
            tsu: [0; TSU_WORDS],
            pins: None,
            mdi: true,
            tx_due: false,
            rx_due: false,
            tx_mid_frame: false,
            irq_high: false,
            tx_partial_bytes: 0,
            tx_dropped: 0,
            tx_frames: 0,
            tx_bytes: 0,
            pin_changes: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            rmcr_writes: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edrrr_writes: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edrrr_model_cleared: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            rmcr_at_last_feed: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edmr_swr_writes: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            eesr_at_last_swr: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edtrr_writes: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edtrr_halt_writes: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            tx_writeback_attempted: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            tx_writeback_failed: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            swr_generation: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edmr_read_gen: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edrrr_read_gen: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edtrr_read_gen: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edmr_first_read_after_swr: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edrrr_first_read_after_swr: 0,
            #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
            edtrr_first_read_after_swr: 0,
        };
        e.reset_all();
        e
    }

    /// Optional DD/LAN spelling of the same bounded virtual-wire queue.
    /// A short destination leaves the frame queued.
    pub fn tx_take(&mut self, out: &mut [u8]) -> Option<usize> {
        #[cfg(feature = "ether-wire")]
        { let n = self.take_frame(out); (n != 0).then_some(n) }
        #[cfg(not(feature = "ether-wire"))]
        { let _ = out; None }
    }

    /// Lend the PHY (whatever is on MDC/MDIO) for one access or `update`.
    pub fn port<'a>(&'a mut self, phy: &'a mut dyn MdioTarget) -> EtherPort<'a> {
        EtherPort { ether: self, phy }
    }

    /// ARSTR: every block, the TSU's registers included.
    fn reset_all(&mut self) {
        self.reset_mac_dmac(true);
        self.tsu = [0; TSU_WORDS];
        // EDSR survives EDMR's software reset: stock (and U-Boot's RZ
        // driver) write EDSR = 3 *before* SWRT|SWRR and never again, which
        // only works if it does. ARSTR, a whole-module reset, takes it.
        self.edsr = 0;
    }

    /// EDMR's software reset (`all`: ARSTR's, which takes the three
    /// registers EDMR's spares as well).
    fn reset_mac_dmac(&mut self, all: bool) {
        if all {
            self.tdlar = 0;
            self.rdlar = 0;
            self.rmfcr = 0;
        }
        self.tdfar = 0;
        self.tdfxr = 0;
        self.tdffr = 0;
        self.rdfar = 0;
        self.rdfxr = 0;
        self.rdffr = 0;
        self.edmr = 0;
        self.edtrr = 0;
        self.edrrr = 0;
        self.eesr = 0;
        self.eesipr = 0;
        self.trscer = 0;
        self.tftr = 0;
        self.fdr = 0x71f;
        self.rmcr = 0;
        self.rpadir = 0;
        self.fcftr = 0x0017_00ff;
        self.csmr = 0xc000_001a;
        self.ecmr = 0;
        self.rflr = 0;
        self.ecsr = 0;
        self.ecsipr = 0;
        self.pir = 0;
        self.apr = 0;
        self.mpr = 0;
        self.tpauser = 0;
        self.mahr = 0;
        self.malr = 0;
        self.mafcr = 0;
        self.pfrcr = 0;
        self.pause_until_ns = 0;
        self.tx_due = false;
        self.rx_due = false;
        self.tx_mid_frame = false;
        self.tx_partial_bytes = 0;
        #[cfg(feature = "ether-wire")] {
            self.wire.count = 0;
            self.wire.len = 0;
            self.wire.valid = false;
        }
    }

    /// EESR as read: ECI is ECSR's sources that ECSIPR enables.
    fn eesr_now(&self) -> u32 {
        let eci = if self.ecsr & self.ecsipr != 0 { EESR_ECI } else { 0 };
        self.eesr | eci
    }

    /// PIR's pins onto the PHY when they changed: the firmware writes each
    /// level twice, and the second costs nothing here.
    fn drive_pins(&mut self, now: u64, phy: &mut dyn MdioTarget) {
        let p = self.pir & (PIR_MDC | PIR_MMD | PIR_MDO);
        if self.pins == Some(p) {
            return;
        }
        self.pins = Some(p);
        self.pin_changes += 1;
        let mdio = (p & PIR_MMD != 0).then_some(p & PIR_MDO != 0);
        self.mdi = phy.drive(now, p & PIR_MDC != 0, mdio);
    }

    fn reg(&self, o: u32) -> u32 {
        match o {
            EDSR => 0,
            TDLAR => self.tdlar,
            TDFAR => self.tdfar,
            TDFXR => self.tdfxr,
            TDFFR => self.tdffr,
            RDLAR => self.rdlar,
            RDFAR => self.rdfar,
            RDFXR => self.rdfxr,
            RDFFR => self.rdffr,
            EDMR => self.edmr,
            EDTRR => self.edtrr,
            EDRRR => self.edrrr,
            EESR => self.eesr_now(),
            EESIPR => self.eesipr,
            TRSCER => self.trscer,
            RMFCR => self.rmfcr,
            TFTR => self.tftr,
            FDR => self.fdr,
            RMCR => self.rmcr,
            RPADIR => self.rpadir,
            FCFTR => self.fcftr,
            CSMR => self.csmr,
            ECMR => self.ecmr,
            RFLR => self.rflr,
            ECSR => self.ecsr,
            ECSIPR => self.ecsipr,
            PIR => self.pir | if self.mdi { PIR_MDI } else { 0 },
            APR => self.apr,
            MPR => self.mpr,
            TPAUSER => self.tpauser,
            PFRCR => self.pfrcr,
            MAFCR => self.mafcr,
            MAHR => self.mahr,
            MALR => self.malr,
            o if TSU_STORED.contains(&o) || (TSU_ADR..TSU_BASE + 4 * TSU_WORDS as u32).contains(&o) => {
                self.tsu[((o - TSU_BASE) / 4) as usize]
            }
            // ARSTR (reads 0), TSU_ADSBSY (never busy), the frame and error
            // counters (no traffic), CSSBM/CSSMR, and the gaps.
            _ => 0,
        }
    }

    /// A 32-bit write of `v` (`bytes`: which of its bytes the access
    /// carried).
    fn set_reg(&mut self, now: u64, o: u32, v: u32, bytes: u32, phy: &mut dyn MdioTarget) {
        let merge = |old: u32, mask: u32| (old & !(bytes & mask)) | (v & bytes & mask);
        match o {
            EDSR => {
                self.edsr = merge(self.edsr, EDSR_ENT | EDSR_ENR);
                // A request made while its unit was stopped starts now.
                self.tx_due |= self.edtrr == 3;
                self.rx_due |= self.edrrr == 1;
            }
            TDLAR => self.tdlar = merge(self.tdlar, !0),
            TDFAR => self.tdfar = merge(self.tdfar, !0),
            TDFXR => self.tdfxr = merge(self.tdfxr, !0),
            TDFFR => self.tdffr = merge(self.tdffr, 1),
            RDLAR => self.rdlar = merge(self.rdlar, !0),
            RDFAR => self.rdfar = merge(self.rdfar, !0),
            RDFXR => self.rdfxr = merge(self.rdfxr, !0),
            RDFFR => self.rdffr = merge(self.rdffr, 1),
            EDMR => {
                if v & bytes & EDMR_SWR == EDMR_SWR {
                    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
                    {
                        self.edmr_swr_writes += 1;
                        self.eesr_at_last_swr = self.eesr;
                        self.swr_generation += 1;
                    }
                    self.reset_mac_dmac(false);
                    self.drive_pins(now, phy);
                } else {
                    self.edmr = merge(self.edmr, 0x70);
                }
            }
            EDTRR => {
                // Only TR = 11 requests transmission. 00, 01 and 10 are all
                // "transmission-halted": the E-DMAC stops, finishes the
                // write-back it owes, and clears TR (26.3.37) - so a driver
                // that kicks with 1, as the RX62N's single-bit TR would
                // take, sends nothing on this chip and reads back 0.
                self.edtrr = merge(self.edtrr, 3);
                if self.edtrr != 3 {
                    self.edtrr = 0;
                    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
                    {
                        self.edtrr_halt_writes += 1;
                    }
                }
                self.tx_due = self.edtrr == 3;
                #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
                if self.tx_due {
                    self.edtrr_writes += 1;
                }
            }
            EDRRR => {
                // A 1 starts reception; a 0 is ignored. On silicon RR clears
                // only when the E-DMAC runs out of receive descriptors or on
                // EDMR's software reset (a real IC-9700, 2 December: ECMR
                // RE/TE off, then EDRRR = 0, and EDRRR still read 1 after
                // 21 ms with no link). Clearing it on a 0, as this model
                // did, let a stop that real hardware refuses pass here.
                let was = self.edrrr;
                self.edrrr |= v & bytes & 1;
                self.rx_due |= was == 0 && self.edrrr == 1;
                #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
                {
                    self.edrrr_writes += 1;
                }
            }
            EESR => self.eesr &= !(v & bytes & EESR_W1C),
            EESIPR => self.eesipr = merge(self.eesipr, 0xff7f_009f),
            TRSCER => self.trscer = merge(self.trscer, 0x0003_009e),
            RMFCR => self.rmfcr = 0,
            TFTR => self.tftr = merge(self.tftr, 0x7ff),
            FDR => self.fdr = merge(self.fdr, 0x71f),
            RMCR => {
                self.rmcr = merge(self.rmcr, 1);
                #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
                {
                    self.rmcr_writes += 1;
                }
            }
            RPADIR => self.rpadir = merge(self.rpadir, 0x001f_ffff),
            FCFTR => self.fcftr = merge(self.fcftr, 0x001f_00ff),
            CSMR => self.csmr = merge(self.csmr, 0x4000_003f),
            ECMR => {
                self.ecmr = merge(self.ecmr, 0x04bf_2063);
                // A transmit request waits for TE.
                self.tx_due |= self.edtrr == 3;
            }
            RFLR => self.rflr = merge(self.rflr, 0x3_ffff),
            ECSR => self.ecsr &= !(v & bytes & 0x11),
            ECSIPR => self.ecsipr = merge(self.ecsipr, 0x11),
            PIR => {
                self.pir = merge(self.pir, PIR_MDC | PIR_MMD | PIR_MDO);
                self.drive_pins(now, phy);
            }
            APR => self.apr = merge(self.apr, 0xffff),
            MPR => self.mpr = merge(self.mpr, 0xffff),
            TPAUSER => self.tpauser = merge(self.tpauser, 0xffff),
            // The receive counters clear on a write unless ECMR.TRCCM asks
            // for clear-on-read (26.3.2).
            PFRCR if self.ecmr & ECMR_TRCCM == 0 => self.pfrcr = 0,
            MAFCR if self.ecmr & ECMR_TRCCM == 0 => self.mafcr = 0,
            MAHR => self.mahr = merge(self.mahr, !0),
            MALR => self.malr = merge(self.malr, 0xffff),
            ARSTR => {
                if v & bytes & 1 != 0 {
                    self.reset_all();
                    self.drive_pins(now, phy);
                }
            }
            o if TSU_STORED.contains(&o) || (TSU_ADR..TSU_BASE + 4 * TSU_WORDS as u32).contains(&o) => {
                let i = ((o - TSU_BASE) / 4) as usize;
                self.tsu[i] = merge(self.tsu[i], !0);
            }
            _ => {}
        }
    }

    fn mmio_read(&mut self, offset: u32, size: u8) -> u32 {
        let aligned = offset & !3;
        let sh = 8 * (offset & 3);
        let reg = self.reg(aligned);
        #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
        {
            // The guest's own first read of each register after an SWR:
            // reset()'s wait condition, as the guest sees it, not as this
            // model's fields say internally (a write/read ordering bug
            // could make the two differ).
            let generation = self.swr_generation;
            match aligned {
                EDMR if self.edmr_read_gen != generation => {
                    self.edmr_read_gen = generation;
                    self.edmr_first_read_after_swr = reg;
                }
                EDRRR if self.edrrr_read_gen != generation => {
                    self.edrrr_read_gen = generation;
                    self.edrrr_first_read_after_swr = reg;
                }
                EDTRR if self.edtrr_read_gen != generation => {
                    self.edtrr_read_gen = generation;
                    self.edtrr_first_read_after_swr = reg;
                }
                _ => {}
            }
        }
        if self.ecmr & ECMR_TRCCM != 0 {
            match aligned {
                PFRCR => self.pfrcr = 0,
                MAFCR => self.mafcr = 0,
                _ => {}
            }
        }
        let v = reg >> sh;
        match size {
            1 => v & 0xff,
            2 => v & 0xffff,
            _ => v,
        }
    }

    fn mmio_write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32, phy: &mut dyn MdioTarget) {
        self.now_ns = self.now_ns.max(ctx.now_ns);
        let sh = 8 * (offset & 3);
        let bytes = match size {
            1 => 0xff,
            2 => 0xffff,
            _ => !0,
        } << sh;
        self.set_reg(ctx.now_ns, offset & !3, value << sh, bytes, phy);
    }

    /// The descriptor length EDMR.DL selects (11, prohibited, taken as 64).
    fn desc_len(&self) -> u32 {
        16 << ((self.edmr & EDMR_DL) >> 4).min(2)
    }

    /// Transmit: walk the valid descriptors from TDFAR (see the module
    /// comment). A descriptor outside guest memory stops the walk as an
    /// invalid one would.
    fn run_tx(&mut self, mem: &mut dyn GuestMem) {
        self.tx_due = false;
        if self.edtrr != 3 || self.ecmr & ECMR_TE == 0 || self.edsr & EDSR_ENT == 0 {
            // Waiting for TE (an ECMR write tries again) or for EDSR.ENT.
            return;
        }
        if self.now_ns < self.pause_until_ns {
            // Held by a PAUSE frame: `update` tries again once it expires.
            self.tx_due = true;
            return;
        }
        let step = self.desc_len();
        for _ in 0..TX_WALK {
            let at = self.tdfar;
            let mut d = [0u8; 12];
            let td0 = match mem.read(at, &mut d) {
                Ok(()) => u32::from_le_bytes([d[0], d[1], d[2], d[3]]),
                Err(()) => 0,
            };
            if td0 & TACT == 0 {
                if self.tx_mid_frame {
                    self.eesr |= EESR_TDE;
                }
                self.edtrr = 0;
                return;
            }
            let tdl = u32::from_le_bytes([d[4], d[5], d[6], d[7]]) >> 16;
            if td0 & TFP_START != 0 {
                self.tx_partial_bytes = 0;
            }
            self.tx_partial_bytes += tdl as u64;
            #[cfg(feature = "ether-wire")]
            {
                let w = &mut self.wire;
                if td0 & TFP_START != 0 { w.len = 0; w.valid = true; }
                let ptr = u32::from_le_bytes(d[8..12].try_into().unwrap());
                let n = tdl as usize;
                if w.valid && n <= FRAME_MAX - w.len {
                    w.valid = mem.read(ptr, &mut w.partial[w.len..w.len+n]).is_ok();
                    if self.edmr & 0x40 == 0 {
                        for word in w.partial[w.len..w.len+n].chunks_exact_mut(4) { word.reverse(); }
                    }
                    w.len += n;
                } else { w.valid = false; }
                if td0 & TFP_END != 0 {
                    if w.valid && w.len > 0 && w.count < w.frames.len() {
                        let k = (w.head + w.count) % w.frames.len();
                        w.frames[k][..w.len].copy_from_slice(&w.partial[..w.len]);
                        w.lengths[k] = w.len;
                        w.count += 1;
                    } else { self.tx_dropped += 1; }
                    w.valid = false;
                }
            }
            let end = td0 & TFP_END != 0;
            if td0 & (TFP_START | TFP_END) != 0 {
                let wb = td0 & !(TACT | TWBI | TFE | TFS);
                let failed = mem.write(at, &wb.to_le_bytes()).is_err();
                let _ = failed;
                #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
                {
                    self.tx_writeback_attempted += 1;
                    if failed {
                        self.tx_writeback_failed += 1;
                    }
                }
                self.tdfxr = at;
                self.tdffr = (td0 & TDLE != 0) as u32;
            }
            if end {
                self.tx_frames += 1;
                self.tx_bytes += self.tx_partial_bytes;
                self.eesr |= EESR_TC;
                if td0 & TWBI != 0 {
                    self.eesr |= EESR_TWB;
                }
            }
            self.tx_mid_frame = !end;
            self.tdfar = if td0 & TDLE != 0 { self.tdlar } else { at.wrapping_add(step) };
        }
    }

    /// Receive: the first descriptor read as RR is set.
    fn run_rx(&mut self, mem: &mut dyn GuestMem) {
        if self.edsr & EDSR_ENR == 0 {
            // The receiving unit is not started: RR waits for EDSR.ENR.
            return;
        }
        self.rx_due = false;
        let mut d = [0u8; 4];
        let rd0 = match mem.read(self.rdfar, &mut d) {
            Ok(()) => u32::from_le_bytes(d),
            Err(()) => 0,
        };
        if rd0 & RACT == 0 {
            self.eesr |= EESR_RDE;
            self.edrrr = 0;
        }
        // Valid: waiting for a frame, which does not come.
    }


    /// One frame emitted by the guest MAC, without FCS. Never blocks DMA.
    #[cfg(feature = "ether-wire")]
    pub fn take_frame(&mut self, out: &mut [u8]) -> usize {
        let w = &mut self.wire;
        if w.count == 0 { return 0; }
        let n = w.lengths[w.head];
        if out.len() < n { return 0; }
        out[..n].copy_from_slice(&w.frames[w.head][..n]);
        w.head = (w.head + 1) % w.frames.len();
        w.count -= 1;
        n
    }

    /// A good frame at the MAC. DMA owns only RACT descriptors. RD1.RDL
    /// excludes CRC, as does buffer data (R01UH0403EJ 26.4.1); RFLR's
    /// maximum wire length includes CRC (26.3.8). RFP marks first/last.
    /// Unsupported padding configurations are refused rather than mis-DMA'd.
    #[cfg(feature = "ether-wire")]
    pub fn receive_frame(&mut self, frame: &[u8], io: &mut Io) -> bool {
        #[cfg(not(feature = "snapshot"))]
        {
            self.rmcr_at_last_feed = self.rmcr;
            let mut d = [0; 12];
            let descriptor = io.mem.read(self.rdfar, &mut d).ok().map(|()| {
                core::array::from_fn(|i| u32::from_le_bytes(d[4*i..4*i+4].try_into().unwrap()))
            });
            self.last_rx = RxDebug {
                result: RxResult::None, edmr: self.edmr, ecmr: self.ecmr,
                edrrr: self.edrrr, rmcr: self.rmcr, rpadir: self.rpadir,
                rdlar: self.rdlar, rdfar: self.rdfar, descriptor,
            };
        }
        if frame.len() < 14 || frame.len() > FRAME_MAX { return self.rx_result(RxResult::FrameLength); }
        if self.ecmr & ECMR_RE == 0 { return self.rx_result(RxResult::MacDisabled); }
        // The E-MAC's address filter and PAUSE detection come first: a
        // frame they refuse never reaches the E-DMAC, so it costs no
        // descriptor and sets no EESR bit.
        let multicast = match self.address_filter(frame) {
            Ok(m) => m,
            Err(r) => return self.rx_result(r),
        };
        if is_pause(frame) && self.ecmr & ECMR_RXF != 0 {
            let time = u16::from_be_bytes([frame[16], frame[17]]);
            if time != 0 || self.ecmr & ECMR_RZPF != 0 {
                self.pfrcr = (self.pfrcr + 1).min(0xffff);
                self.pause_until_ns = if time == 0 {
                    // TIME = 0 lifts a wait only with ZPF (26.3.2).
                    if self.ecmr & ECMR_ZPF != 0 { 0 } else { self.pause_until_ns }
                } else {
                    self.now_ns + time as u64 * PAUSE_QUANTUM_NS
                };
            }
            if self.ecmr & ECMR_PFR == 0 { return self.rx_result(RxResult::PauseConsumed); }
        }
        if self.edsr & EDSR_ENR == 0 {
            self.rmfcr = (self.rmfcr + 1).min(0xffff);
            return self.rx_result(RxResult::UnitStopped);
        }
        if self.edrrr == 0 {
            // Silicon holds a few frames in its receive FIFO for a later RR;
            // this model has no FIFO and counts the frame missed at once.
            self.rmfcr = (self.rmfcr + 1).min(0xffff);
            return self.rx_result(RxResult::DmaStopped);
        }
        if self.rpadir != 0 { return self.rx_result(RxResult::Padding); }
        let mut wire = [0u8; FRAME_MAX + 2];
        wire[..frame.len()].copy_from_slice(frame);
        let mut payload = frame.len().max(60);
        // ECMR.RCSC: the data field's 16-bit sum replaces the CRC in the
        // buffer and counts in RDL (26.6.1).
        if self.ecmr & ECMR_RCSC != 0 {
            let sum = fold(ones_sum(&wire[14..payload], 0)) as u16;
            wire[payload..payload + 2].copy_from_slice(&sum.to_be_bytes());
            payload += 2;
        }
        // RFS: RMAF for a multicast frame; nothing else can go wrong on a
        // virtual wire (no CRC, PHY, residual-bit or short-frame errors -
        // the wire pads to 60). RFE follows the RFS bits TRSCER does not
        // mask (26.3.43). The intelligent checksum's verdict (CSMR, on at
        // reset) is written into RCSE/RCS[15:0].
        let rfs = if multicast { RD0_RFS_RMAF } else { 0 };
        let rfe = if rfs & !((self.trscer & 0x9f) << 16) != 0 { RD0_RFE } else { 0 };
        let csum = if self.csmr & CSMR_ON == CSMR_ON {
            let (rcs, rcse) = intelligent_checksum(&wire[..frame.len().max(60)]);
            rcs as u32 | if rcse { RD0_RCSE } else { 0 }
        } else { 0 };
        let frame = &wire[..payload];
        let mut pos = 0;
        let mut result = RxResult::WalkLimit;
        for _ in 0..TX_WALK {
            let at = self.rdfar;
            let mut d = [0; 12];
            if io.mem.read(at, &mut d).is_err() { result = RxResult::DescriptorRead; break; }
            let rd0 = u32::from_le_bytes(d[..4].try_into().unwrap());
            let rd1 = u32::from_le_bytes(d[4..8].try_into().unwrap());
            let ptr = u32::from_le_bytes(d[8..12].try_into().unwrap());
            let capacity = (rd1 >> 16) as usize;
            if rd0 & RACT == 0 { result = RxResult::CpuOwned; break; }
            if capacity == 0 { result = RxResult::ZeroCapacity; break; }
            let n = capacity.min(frame.len() - pos);
            let mut data = [0; FRAME_MAX];
            data[..n].copy_from_slice(&frame[pos..pos+n]);
            if self.edmr & 0x40 == 0 {
                for word in data[..n].chunks_exact_mut(4) { word.reverse(); }
            }
            if io.mem.write(ptr, &data[..n]).is_err() { result = RxResult::BufferWrite; break; }
            let end = pos + n == frame.len();
            // A good frame replaces the previous RFS/RFE/checksum result;
            // RDLE is the only software-owned bit retained on write-back.
            let status = (rd0 & TDLE)
                | if pos == 0 { 1 << 29 } else { 0 }
                | if end { 1 << 28 | rfs | rfe | csum } else { 0 };
            let length = (rd1 & 0xffff_0000) | if end { frame.len() as u32 } else { 0 };
            if io.mem.write(at + 4, &length.to_le_bytes()).is_err()
                || io.mem.write(at, &status.to_le_bytes()).is_err() { result = RxResult::DescriptorWrite; break; }
            self.rdfxr = at;
            self.rdffr = (rd0 & TDLE != 0) as u32;
            self.rdfar = if rd0 & TDLE != 0 { self.rdlar } else { at.wrapping_add(self.desc_len()) };
            pos += n;
            if end {
                self.eesr |= EESR_FR | if multicast { EESR_RMAF } else { 0 };
                if multicast {
                    self.mafcr = self.mafcr.saturating_add(1);
                }
                if self.rmcr & 1 == 0 {
                    self.edrrr = 0;
                    #[cfg(not(feature = "snapshot"))]
                    {
                        self.edrrr_model_cleared += 1;
                    }
                } else {
                    // RNC=1 fetches the next descriptor immediately (26.3.47).
                    // A full ring stops RR now, so a polling driver can refill
                    // and rearm before another arriving frame is discarded.
                    self.run_rx(io.mem);
                }
                self.mmio_update(io);
                return self.rx_result(RxResult::Accepted);
            }
        }
        self.eesr |= EESR_RDE;
        self.edrrr = 0;
        self.mmio_update(io);
        self.rx_result(result)
    }

    /// The E-MAC's receive filter (26.3.2 PRM/MCT, 26.3.21-30 the CAM):
    /// `Ok(true)` for an accepted multicast frame, `Ok(false)` for any
    /// other accepted one.
    ///
    /// - PRM: everything, still flagged RMAF when the group bit is set.
    /// - Unicast: MAHR/MALR only. There is no CAM path for unicast on this
    ///   single-port chip.
    /// - Broadcast: always, and not counted as multicast. The manual does
    ///   not say which way RMAF goes for ff:ff:ff:ff:ff:ff; Linux's sh_eth
    ///   keeps ARP working with ECMR.MCT set and only multicast entries in
    ///   the CAM, which only holds if broadcast bypasses the CAM. Whether
    ///   silicon also sets RMAF for it is an assumption (it does not here).
    /// - Other multicast: when no CAM entry is both enabled (TSU_TEN) and
    ///   referred to (POSTENU/POSTENL and TSU_POST1-4), all are received.
    ///   Otherwise MCT = 0 receives those *not* in the CAM and MCT = 1 only
    ///   those in it.
    #[cfg(feature = "ether-wire")]
    fn address_filter(&self, frame: &[u8]) -> Result<bool, RxResult> {
        let dest: [u8; 6] = frame[..6].try_into().unwrap();
        let group = dest[0] & 1 != 0;
        let broadcast = dest == [0xff; 6];
        if self.ecmr & ECMR_PRM != 0 {
            return Ok(group && !broadcast);
        }
        if !group {
            let mac = [(self.mahr >> 24) as u8, (self.mahr >> 16) as u8,
                (self.mahr >> 8) as u8, self.mahr as u8, (self.malr >> 8) as u8, self.malr as u8];
            return if dest == mac { Ok(false) } else { Err(RxResult::AddressFilter) };
        }
        if broadcast {
            return Ok(false);
        }
        let mut referenced = false;
        let mut hit = false;
        for n in 0..32 {
            if !self.cam_entry_live(n) {
                continue;
            }
            referenced = true;
            let h = self.tsu_word(TSU_ADR + 8 * n);
            let l = self.tsu_word(TSU_ADR + 8 * n + 4);
            let entry = [(h >> 24) as u8, (h >> 16) as u8, (h >> 8) as u8, h as u8, (l >> 8) as u8, l as u8];
            hit |= entry == dest;
        }
        let mct = self.ecmr & ECMR_MCT != 0;
        if !referenced || hit == mct { Ok(true) } else { Err(RxResult::MulticastFilter) }
    }

    #[cfg(feature = "ether-wire")]
    fn tsu_word(&self, o: u32) -> u32 {
        self.tsu[((o - TSU_BASE) / 4) as usize]
    }

    /// CAM entry `n` is enabled (TSU_TEN, entry 0 in bit 31) and referred
    /// to on reception: entries 0-15 always unless TSU_FWSLC.POSTENU hands
    /// the choice to TSU_POST1/2; 16-31 never unless POSTENL hands it to
    /// TSU_POST3/4 (26.3.21, 26.3.25-28: POSTk at bit 31 - 4k of its
    /// register, eight entries per register).
    #[cfg(feature = "ether-wire")]
    fn cam_entry_live(&self, n: u32) -> bool {
        if self.tsu_word(TSU_TEN) & (1 << (31 - n)) == 0 {
            return false;
        }
        let fwslc = self.tsu_word(TSU_FWSLC);
        let post_enabled = if n < 16 { fwslc & (1 << 13) != 0 } else { fwslc & (1 << 12) != 0 };
        if !post_enabled {
            return n < 16;
        }
        let post = self.tsu_word(TSU_POST1 + 4 * (n / 8));
        post & (1 << (31 - 4 * (n % 8))) != 0
    }

    #[cfg(feature = "ether-wire")]
    fn rx_result(&mut self, result: RxResult) -> bool {
        #[cfg(not(feature = "snapshot"))]
        { self.last_rx.result = result; }
        result == RxResult::Accepted
    }

    /// ohs9700-relay's diagnostic (notes/fwtry.md): (RMCR writes, EDRRR
    /// writes, times `receive_frame` cleared EDRRR itself because RMCR's
    /// continuous-reception bit was 0, RMCR's value as of the last
    /// `receive_frame` call). Read-only; changes nothing.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub fn rx_debug(&self) -> (u64, u64, u64, u32, u64, u32) {
        (self.rmcr_writes, self.edrrr_writes, self.edrrr_model_cleared, self.rmcr_at_last_feed,
         self.edmr_swr_writes, self.eesr_at_last_swr)
    }
    /// ohs9700-relay's diagnostic (notes/fwtry.md): (EDTRR writes, TX
    /// write-backs attempted, TX write-backs `mem.write` itself refused).
    /// If writes-attempted tracks edtrr_writes but never completes while
    /// OHS waits, or if any write-back failed outright, that is this
    /// model's own TX path, not OHS's firmware.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub fn tx_debug(&self) -> (u64, u64, u64) {
        (self.edtrr_writes, self.tx_writeback_attempted, self.tx_writeback_failed)
    }
    /// ohs9700-relay's diagnostic (notes/fwtry.md): the guest's own first
    /// read of (EDMR, EDRRR, EDTRR) after the most recent SWR.
    #[cfg(all(feature = "ether-wire", not(feature = "snapshot")))]
    pub fn swr_readback_debug(&self) -> (u32, u32, u32) {
        (self.edmr_first_read_after_swr, self.edrrr_first_read_after_swr, self.edtrr_first_read_after_swr)
    }

    fn mmio_update(&mut self, io: &mut Io) {
        if self.tx_due {
            self.run_tx(io.mem);
        }
        if self.rx_due {
            self.run_rx(io.mem);
        }
        let high = self.eesr_now() & self.eesipr != 0;
        if high != self.irq_high {
            self.irq_high = high;
            io.irq.set_level(self.irq, high);
        }
    }
}

/// An IEEE 802.3x PAUSE frame: MAC control (0x8808), opcode 1, to the
/// reserved multicast address. With ECMR.RXF clear it is just a multicast
/// frame and goes through the filter like any other.
#[cfg(feature = "ether-wire")]
fn is_pause(f: &[u8]) -> bool {
    f.len() >= 18 && f[..6] == [0x01, 0x80, 0xc2, 0, 0, 1] && f[12..14] == [0x88, 0x08] && f[14..16] == [0, 1]
}

/// The 16-bit one's-complement sum of `data` as big-endian words (an odd
/// last byte padded with zero), added to `acc`; not folded.
#[cfg(feature = "ether-wire")]
fn ones_sum(data: &[u8], mut acc: u32) -> u32 {
    let mut words = data.chunks_exact(2);
    for w in &mut words {
        acc += u16::from_be_bytes([w[0], w[1]]) as u32;
    }
    if let [b] = words.remainder() {
        acc += (*b as u32) << 8;
    }
    acc
}

#[cfg(feature = "ether-wire")]
fn fold(mut acc: u32) -> u32 {
    while acc > 0xffff {
        acc = (acc & 0xffff) + (acc >> 16);
    }
    acc
}

/// CSMR's intelligent checksum with CSEBL = CSMD = 1, the reset setting
/// (26.3.56, table 26.3): (RCS[15:0], RCSE) for RD0. A good TCP/UDP/ICMP
/// payload sums to 0xffff with RCSE clear; a bad one sets RCSE (its RCS is
/// "undefined" on silicon and is the raw sum here). Fragments are
/// undefined on silicon and give 0/0; ESP, Mobile IPv6 and unknown IPv6
/// next headers give 0 with RCSE set; anything not IP gives 0/0. VLAN-
/// tagged frames are not supported by the engine and give 0/0 here.
#[cfg(feature = "ether-wire")]
fn intelligent_checksum(f: &[u8]) -> (u16, bool) {
    let be16 = |i: usize| u16::from_be_bytes([f[i], f[i + 1]]) as usize;
    let verdict = |sum: u32| {
        let sum = fold(sum);
        if sum == 0xffff { (0xffff, false) } else { (sum as u16, true) }
    };
    match be16(12) {
        0x0800 if f.len() >= 34 => {
            let ihl = (f[14] & 0xf) as usize * 4;
            let total = be16(16);
            if ihl < 20 || total < ihl || 14 + total > f.len() || be16(20) & 0x3fff != 0 {
                return (0, false);
            }
            let l4 = &f[14 + ihl..14 + total];
            let proto = f[23];
            let pseudo = || ones_sum(&f[26..34], proto as u32 + l4.len() as u32);
            match proto {
                6 | 17 => verdict(ones_sum(l4, pseudo())),
                _ => verdict(ones_sum(l4, 0)),
            }
        }
        0x86dd if f.len() >= 54 => {
            let end = (54 + be16(18)).min(f.len());
            let (mut next, mut at) = (f[20], 54);
            loop {
                match next {
                    0 | 43 | 60 if at + 8 <= end => { let n = (f[at + 1] as usize + 1) * 8; next = f[at]; at += n; }
                    51 if at + 8 <= end => { let n = (f[at + 1] as usize + 2) * 4; next = f[at]; at += n; }
                    44 => return (0, false),
                    6 | 17 | 58 if at <= end => {
                        let l4 = &f[at..end];
                        let acc = ones_sum(&f[22..54], next as u32 + l4.len() as u32);
                        return verdict(ones_sum(l4, acc));
                    }
                    _ => return (0, true),
                }
            }
        }
        _ => (0, false),
    }
}

impl Device for Ether {
    fn name(&self) -> &'static str {
        "ether"
    }
    fn read(&mut self, _ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.mmio_read(offset, size)
    }
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.mmio_write(ctx, offset, size, value, &mut NoTarget)
    }
    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        self.now_ns = self.now_ns.max(ctx.now_ns);
        self.mmio_update(io)
    }
}

/// ETHER with its PHY attached, as the bus maps it.
pub struct EtherPort<'a> {
    pub ether: &'a mut Ether,
    pub phy: &'a mut dyn MdioTarget,
}

impl Device for EtherPort<'_> {
    fn name(&self) -> &'static str {
        "ether"
    }
    fn read(&mut self, _ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.ether.mmio_read(offset, size)
    }
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.ether.mmio_write(ctx, offset, size, value, self.phy)
    }
    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        self.ether.now_ns = self.ether.now_ns.max(ctx.now_ns);
        self.ether.mmio_update(io)
    }
}

/// `map::ETHER_BASE`, as a check that the window holds ARSTR.
const _: () = assert!(map::ETHER_BASE + ARSTR == 0xe820_4800);

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};

    #[cfg(feature = "ether-wire")]
    #[test]
    fn captures_split_frames_and_bounds_the_wire() {
        let mut e = Ether::new(IRQ);
        let mut m = Ram::new(RAM, 4096);
        m.write(RAM + 0x400, b"first-second").unwrap();
        // Two descriptors, with the second becoming owned on the next run.
        let descriptor = |status: u32, n: u32, ptr: u32| {
            [status.to_le_bytes(), (n << 16).to_le_bytes(), ptr.to_le_bytes(), [0; 4]].concat()
        };
        m.write(RAM, &descriptor(TACT | TFP_START, 6, RAM + 0x400)).unwrap();
        m.write(RAM + 16, &descriptor(0, 6, RAM + 0x406)).unwrap();
        e.tdlar = RAM;
        e.tdfar = RAM;
        e.ecmr = ECMR_TE;
        e.edmr = 0x40;
        e.edtrr = 3;
        e.edsr = 3;
        e.run_tx(&mut m);
        assert!(e.tx_take(&mut [0; 64]).is_none());
        m.write(RAM + 16, &descriptor(TACT | TFP_END | TDLE, 6, RAM + 0x406)).unwrap();
        e.edtrr = 3;
        e.run_tx(&mut m);
        assert!(e.tx_take(&mut [0; 4]).is_none());
        let mut out = [0; 64];
        assert_eq!(e.tx_take(&mut out), Some(12));
        assert_eq!(&out[..12], b"first-second");
        assert_eq!(e.tx_bytes, 12);
        for _ in 0..16 + 1 {
            m.write(RAM, &descriptor(TACT | TFP_START | TFP_END | TDLE, 12, RAM + 0x400)).unwrap();
            e.tdfar = RAM;
            e.edtrr = 3;
            e.run_tx(&mut m);
        }
        assert_eq!(e.tx_dropped, 1);
        for _ in 0..16 { assert_eq!(e.tx_take(&mut out), Some(12)); }
        assert_eq!(e.tx_take(&mut out), None);
    }

    const T: Ctx = Ctx { now_ns: 0 };
    const IRQ: u32 = map::ETHERI_IRQ;
    const RAM: u32 = 0x2080_0000;

    /// What the station's pins did, as a PHY sees them.
    #[derive(Default)]
    struct Pins {
        seen: std::vec::Vec<(bool, Option<bool>)>,
        /// What the PHY puts on MDIO.
        drive: Option<bool>,
    }
    impl MdioTarget for Pins {
        fn drive(&mut self, _: u64, mdc: bool, mdio: Option<bool>) -> bool {
            self.seen.push((mdc, mdio));
            self.drive.or(mdio).unwrap_or(true)
        }
    }

    struct Rig {
        e: Ether,
        phy: Pins,
        irqs: Irqs,
        ram: Ram,
    }
    impl Rig {
        fn new() -> Rig {
            let mut r = Rig { e: Ether::new(IRQ), phy: Pins::default(), irqs: Irqs::default(), ram: Ram::new(RAM, 0x1000) };
            r.w(EDSR, 3); // stock's first E-DMAC write
            r
        }
        fn w(&mut self, o: u32, v: u32) {
            let mut p = self.e.port(&mut self.phy);
            p.write(&T, o, 4, v);
            p.update(&T, &mut Io { irq: &mut self.irqs, mem: &mut self.ram });
        }
        fn r(&mut self, o: u32) -> u32 {
            self.e.port(&mut self.phy).read(&T, o, 4)
        }
        fn word(&self, a: u32) -> u32 {
            let i = (a - RAM) as usize;
            u32::from_le_bytes(self.ram.bytes[i..i + 4].try_into().unwrap())
        }
        fn set_word(&mut self, a: u32, v: u32) {
            let i = (a - RAM) as usize;
            self.ram.bytes[i..i + 4].copy_from_slice(&v.to_le_bytes());
        }
    }

    #[test]
    fn reset_values_are_the_manuals() {
        let mut r = Rig::new();
        assert_eq!(r.r(FDR), 0x71f);
        assert_eq!(r.r(FCFTR), 0x0017_00ff);
        assert_eq!(r.r(CSMR), 0xc000_001a);
        assert_eq!(r.r(EDMR), 0);
        assert_eq!(r.r(PIR), PIR_MDI, "MDIO's pull-up, before any PHY answers");
    }

    #[test]
    fn pir_puts_its_pins_on_the_phy_once_per_change() {
        let mut r = Rig::new();
        // One written bit of the firmware's, then one released bit read.
        for v in [6, 6, 7, 7, 7, 7, 6, 6, 0, 0, 1, 1] {
            r.w(PIR, v);
        }
        assert_eq!(r.phy.seen, [(false, Some(true)), (true, Some(true)), (false, Some(true)), (false, None), (true, None)]);
        assert_eq!(r.r(PIR) & PIR_MDI, PIR_MDI, "released: the pull-up");
        r.phy.drive = Some(false);
        r.w(PIR, 0);
        assert_eq!(r.r(PIR), 0, "the PHY drives 0");
        // MDO with MMD = 0 is not on the wire.
        r.w(PIR, PIR_MDO);
        assert_eq!(r.phy.seen.last(), Some(&(false, None)));
    }

    #[test]
    fn software_resets_spare_what_the_manual_says() {
        let mut r = Rig::new();
        r.w(TDLAR, 0x2080_c000);
        r.w(RDLAR, 0x2080_c100);
        r.w(TDFAR, 0x2080_c000);
        r.w(ECMR, 0x60);
        r.w(FDR, 0x707);
        r.w(0x1864, 0x8000_0000); // TSU_TEN
        r.w(EDMR, 3);
        assert_eq!(r.r(EDMR), 0, "done at once");
        assert_eq!((r.r(TDLAR), r.r(RDLAR)), (0x2080_c000, 0x2080_c100));
        assert_eq!((r.r(TDFAR), r.r(ECMR), r.r(FDR)), (0, 0, 0x71f));
        assert_eq!(r.r(0x1864), 0x8000_0000, "the TSU keeps its registers");
        r.w(ARSTR, 1);
        assert_eq!((r.r(ARSTR), r.r(TDLAR), r.r(0x1864)), (0, 0, 0));
    }

    #[test]
    fn status_bits_clear_by_writing_one_and_drive_etheri() {
        let mut r = Rig::new();
        r.w(EESIPR, 1 << 22);
        r.w(ECSIPR, 1);
        r.e.ecsr = 1; // an illegal carrier, say
        r.w(EESR, 0);
        assert_eq!(r.r(EESR), EESR_ECI);
        assert!(r.irqs.high(IRQ));
        r.w(EESR, EESR_ECI);
        assert!(r.irqs.high(IRQ), "ECI is cleared in ECSR, not EESR");
        r.w(ECSR, 1);
        assert_eq!(r.r(EESR), 0);
        assert!(!r.irqs.high(IRQ));
    }

    /// The IC-9700's lists: 16 transmit and 50 receive descriptors of 16
    /// bytes; one frame sent from a single descriptor with TWBI.
    #[test]
    fn a_frame_is_sent_and_its_descriptor_written_back() {
        let mut r = Rig::new();
        let (tx, rx) = (RAM, RAM + 0x100);
        r.set_word(tx, TACT | TFP_START | TFP_END | TWBI);
        r.set_word(tx + 4, 60 << 16);
        r.set_word(tx + 8, RAM + 0x800);
        r.set_word(rx, RACT);
        r.w(TDLAR, tx);
        r.w(TDFAR, tx);
        r.w(RDLAR, rx);
        r.w(RDFAR, rx);
        r.w(EDMR, 0x40);
        r.w(EESIPR, 0x3f7f_009f);
        r.w(ECMR, 0x60);
        r.w(EDRRR, 1);
        assert_eq!(r.r(EDRRR), 1, "a valid descriptor: waiting for a frame");
        r.w(EDTRR, 3);
        assert_eq!(r.word(tx), TFP_START | TFP_END, "TACT and TWBI cleared");
        assert_eq!(r.r(EDTRR), 0, "the next descriptor is not valid");
        assert_eq!((r.r(TDFAR), r.r(TDFXR)), (tx + 16, tx));
        assert_eq!(r.r(EESR), EESR_TWB | EESR_TC);
        assert!(r.irqs.high(IRQ));
        assert_eq!((r.e.tx_frames, r.e.tx_bytes), (1, 60));
        r.w(EESR, 0xff7f_009f);
        assert!(!r.irqs.high(IRQ));
    }

    #[test]
    fn edrrr_ignores_a_zero_and_only_a_software_reset_clears_it() {
        let mut r = Rig::new();
        r.set_word(RAM + 0x100, RACT);
        r.w(RDLAR, RAM + 0x100);
        r.w(RDFAR, RAM + 0x100);
        r.w(ECMR, 0x60);
        r.w(EDRRR, 1);
        assert_eq!(r.r(EDRRR), 1, "receiving: a valid descriptor and no frame");
        r.w(ECMR, 0);
        r.w(EDRRR, 0);
        assert_eq!(r.r(EDRRR), 1, "RE off and a 0 written: RR stays set, as on silicon");
        r.w(EDMR, 3);
        assert_eq!(r.r(EDMR) & 3, 0, "SWRT|SWRR read back clear");
        assert_eq!((r.r(EDRRR), r.r(EDTRR)), (0, 0), "the software reset clears both requests");
    }

    #[test]
    fn transmit_waits_for_te_and_an_empty_receive_list_says_so() {
        let mut r = Rig::new();
        r.set_word(RAM, TACT | TFP_START | TFP_END | TDLE);
        r.w(TDLAR, RAM);
        r.w(TDFAR, RAM);
        r.w(RDFAR, RAM + 0x100);
        r.w(EDTRR, 3);
        assert_eq!(r.e.tx_frames, 0);
        r.w(ECMR, ECMR_TE);
        assert_eq!(r.e.tx_frames, 1);
        assert_eq!((r.r(TDFAR), r.r(TDFFR)), (RAM, 1), "TDLE: back to TDLAR");
        r.w(EDRRR, 1);
        assert_eq!(r.r(EDRRR), 0);
        assert_eq!(r.r(EESR) & EESR_RDE, EESR_RDE);
    }
}

#[cfg(all(test, feature = "ether-wire"))]
mod wire_tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};
    #[test]
    fn wire_dma_wraps_splits_signals_and_resets() {
        let mut e = Ether::new(42);
        let mut mem = Ram::new(0x1000, 0x4000);
        let mut irq = Irqs::default();
        fn word(m: &mut Ram, a: u32, v: u32) { m.write(a, &v.to_le_bytes()).unwrap(); }
        fn read(m: &mut Ram, a: u32) -> u32 { let mut b = [0;4]; m.read(a,&mut b).unwrap(); u32::from_le_bytes(b) }
        let frame = [0xff; 100];
        mem.write(0x2000, &frame).unwrap();
        word(&mut mem, 0x1000, TACT | TFP_START);
        word(&mut mem, 0x1004, 40 << 16);
        word(&mut mem, 0x1008, 0x2000);
        word(&mut mem, 0x1010, TACT | TFP_END | TDLE);
        word(&mut mem, 0x1014, 60 << 16);
        word(&mut mem, 0x1018, 0x2028);
        e.edmr = 0x40; e.ecmr = 0x60; e.edtrr = 3; e.edsr = 3;
        e.tdlar = 0x1000; e.tdfar = 0x1000; e.tx_due = true;
        e.mmio_update(&mut Io { mem: &mut mem, irq: &mut irq });
        let mut out = [0; FRAME_MAX];
        assert_eq!(e.take_frame(&mut out),100);
        assert_eq!(&out[..100], &frame);
        assert_eq!(e.take_frame(&mut out),0);
        word(&mut mem, 0x1100, RACT);
        word(&mut mem, 0x1104, 64 << 16);
        word(&mut mem, 0x1108, 0x3000);
        word(&mut mem, 0x1110, RACT | TDLE);
        word(&mut mem, 0x1114, 64 << 16);
        word(&mut mem, 0x1118, 0x3100);
        e.rdlar = 0x1100; e.rdfar = 0x1100; e.edrrr = 1; e.rmcr = 1; e.eesipr = 1 << 18;
        assert!(e.receive_frame(&frame, &mut Io { mem: &mut mem, irq: &mut irq }));
        assert_eq!(read(&mut mem,0x1100),1 << 29);
        assert_eq!(read(&mut mem,0x1110),TDLE | 1 << 28);
        assert_eq!(read(&mut mem,0x1114),64 << 16 | 100);
        assert_eq!(&mem.bytes[0x2000..0x2040], &frame[..64]);
        assert_eq!(&mem.bytes[0x2100..0x2124], &frame[64..]);
        assert_eq!(e.rdfar,0x1100);
        assert!(irq.high(42));
        assert!(!e.receive_frame(&frame, &mut Io { mem: &mut mem, irq: &mut irq }));
        assert_eq!(e.edrrr,0);
        assert_ne!(e.eesr & EESR_RDE,0);
        e.reset_all();
        assert_eq!(e.take_frame(&mut out),0);
        assert!(!e.receive_frame(&frame, &mut Io { mem: &mut mem, irq: &mut irq }));
    }
}
