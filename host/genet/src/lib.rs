//! The Pi 400's wired Ethernet: Broadcom's GENET v5 MAC, inside the
//! BCM2711, and the BCM54213PE gigabit PHY beside it on the board, which
//! the MAC reaches over MDIO and talks frames to over RGMII.
//!
//! **Where this came from.** Ported unchanged in substance from the
//! sibling kernel (at 0fc801647, proven on
//! this same Pi 400 on 12 November: DHCP, ping, 8 MB transfers and network
//! boots). Only the crate around it differs: the `Bus` and `Clock` traits
//! it was written against live in other bsp-pi400 modules there and are
//! repeated below, so this crate has no dependencies and its host tests
//! (tests/genet.rs, against the model in tests/support/genet_model.rs,
//! both ported from the same commit) run on any machine. hv's network core
//! drives it from `bcm2710-net` (host/net/src/genet3.rs) on the `pi400`
//! host.
//!
//! What a polled network core needs and no more: one transmit and one
//! receive ring (hardware queue 16, the default queue, which takes every
//! frame no priority rule claims), polled rather than interrupt driven,
//! frames copied in and out of buffers this driver owns, the receive
//! filter set to broadcast and our own address, and the PHY's link
//! followed into the MAC's speed. No checksum offload, no status blocks,
//! no multicast list, no jumbo frames.
//!
//! **Sources.** GENET has no public datasheet. The register layout, the
//! reset and enable order and the MDIO command sequence come from
//! FreeBSD's driver, `sys/arm64/broadcom/genet/if_genet.c` and
//! `if_genetreg.h` (BSD-2-Clause, LICENSES/GENET-BSD-2-Clause.txt, which
//! names the commit); the PHY is driven with IEEE 802.3 clause 22
//! registers only (22.2.4: control, status, identifier, auto-negotiation
//! advertisement and link partner ability; 40.5: 1000BASE-T control and
//! status), because the only permissively licensed source for the
//! BCM54213PE's own registers the sibling kernel found was BSD-4-Clause and was
//! left unread. The block's address, 0xFD58_0000, is inside the BCM2711
//! datasheet's main peripheral range (1.2.3) but not listed there; the
//! revision register reading GENET v5 on the board is what confirms it.
//! The MAC address is the VideoCore's (mailbox tag 0x0001_0003). No Linux
//! (bcmgenet), U-Boot or circle source was read, for this port or the
//! original.
//!
//! **Three things the MAC shares with us** (as the sibling kernel's xhci.rs
//! handles the same three):
//!
//! - **Registers**, through [`Bus`]. The descriptors themselves are
//!   registers here, not memory: GENET keeps its rings on chip (256
//!   three-word descriptors per direction, at `RX_BASE` and `TX_BASE`),
//!   and only the frame buffers live in RAM.
//! - **Buffers**, in one [`Memory`] block the caller owns: a 2 KB buffer
//!   per descriptor, each 64-byte aligned and a whole number of cache
//!   lines, so a line is never shared between two buffers or with
//!   anything else. Addresses handed to the MAC are the buffers' own
//!   ([`Dma::bus`]; hv's EL2 map is the identity and GENET sits on the
//!   SCB, which sees ARM physical addresses unchanged - a board check).
//! - **Caches**, through [`Dma`]: a transmit buffer is cleaned after the
//!   frame is copied in and before its descriptor is handed over; a
//!   receive buffer is cleaned and invalidated once at start (it is in
//!   .bss, and a dirty line of zeros written back later would land on a
//!   received frame) and invalidated before every read of what the MAC
//!   wrote into it.
//!
//! **Rings.** GENET's rings are index driven, with no ownership bits: for
//! receive the MAC advances the producer index as it fills descriptors
//! and we advance the consumer index as we empty them; for transmit the
//! other way round. The indices are 16-bit counters, the descriptor slot
//! is the index modulo the ring size, and a ring is full when the
//! counters are a whole ring apart. Each descriptor keeps the same buffer
//! for life, so recycling one is only moving an index.

#![cfg_attr(not(test), no_std)]

/// Register access: volatile MMIO on the board, a model in the tests.
/// (bsp-pi400's `bus::Bus`.)
pub trait Bus {
    fn read(&self, addr: usize) -> u32;
    fn write(&self, addr: usize, value: u32);
}

/// Microseconds from any fixed start, for the driver's few waits.
/// (bsp-pi400's `emmc2::Clock`.)
pub trait Clock {
    fn micros(&self) -> u64;
}

/// The block, in low peripheral mode: below the 0x7E window `map::arm`
/// translates (like the PCIe root complex, `map::PCIE`), so written out.
/// Not in the datasheet's tables; confirmed on the board by the revision
/// register reading as GENET v5.
pub const BASE: usize = 0xFD58_0000;

/// Register offsets from [`BASE`] (if_genetreg.h's names, shortened).
pub mod reg {
    pub const SYS_REV_CTRL: usize = 0x000;
    pub const SYS_PORT_CTRL: usize = 0x004;
    pub const SYS_RBUF_FLUSH_CTRL: usize = 0x008;
    pub const SYS_TBUF_FLUSH_CTRL: usize = 0x00c;
    pub const EXT_RGMII_OOB_CTRL: usize = 0x08c;
    pub const INTRL2_CPU_STAT: usize = 0x200;
    pub const INTRL2_CPU_CLEAR: usize = 0x208;
    pub const INTRL2_CPU_SET_MASK: usize = 0x210;
    pub const INTRL2_CPU_CLEAR_MASK: usize = 0x214;
    pub const RBUF_CTRL: usize = 0x300;
    pub const RBUF_CHECK_CTRL: usize = 0x314;
    pub const RBUF_TBUF_SIZE_CTRL: usize = 0x3b4;
    pub const TBUF_CTRL: usize = 0x600;
    pub const UMAC_CMD: usize = 0x808;
    pub const UMAC_MAC0: usize = 0x80c;
    pub const UMAC_MAC1: usize = 0x810;
    pub const UMAC_MAX_FRAME_LEN: usize = 0x814;
    pub const UMAC_MIB_CTRL: usize = 0xd80;
    pub const MDIO_CMD: usize = 0xe14;
    pub const UMAC_MDF_CTRL: usize = 0xe50;
    pub const fn mdf_addr0(n: usize) -> usize {
        0xe54 + n * 8
    }
    pub const fn mdf_addr1(n: usize) -> usize {
        0xe58 + n * 8
    }

    pub const RX_BASE: usize = 0x2000;
    pub const TX_BASE: usize = 0x4000;
    /// Each queue's ring registers, 0x40 apart above the descriptors.
    const RING: usize = 0x40;
    pub const fn rx_ring(q: usize) -> usize {
        RX_BASE + 0xc00 + RING * q
    }
    pub const fn tx_ring(q: usize) -> usize {
        TX_BASE + 0xc00 + RING * q
    }
    // Receive ring registers, from rx_ring(q).
    pub const RX_WRITE_PTR_LO: usize = 0x00;
    pub const RX_WRITE_PTR_HI: usize = 0x04;
    pub const RX_PROD_INDEX: usize = 0x08;
    pub const RX_CONS_INDEX: usize = 0x0c;
    pub const RX_BUF_SIZE: usize = 0x10;
    pub const RX_START_LO: usize = 0x14;
    pub const RX_START_HI: usize = 0x18;
    pub const RX_END_LO: usize = 0x1c;
    pub const RX_END_HI: usize = 0x20;
    pub const RX_XON_XOFF: usize = 0x28;
    pub const RX_READ_PTR_LO: usize = 0x2c;
    pub const RX_READ_PTR_HI: usize = 0x30;
    // Transmit ring registers, from tx_ring(q).
    pub const TX_READ_PTR_LO: usize = 0x00;
    pub const TX_READ_PTR_HI: usize = 0x04;
    pub const TX_CONS_INDEX: usize = 0x08;
    pub const TX_PROD_INDEX: usize = 0x0c;
    pub const TX_BUF_SIZE: usize = 0x10;
    pub const TX_START_LO: usize = 0x14;
    pub const TX_START_HI: usize = 0x18;
    pub const TX_END_LO: usize = 0x1c;
    pub const TX_END_HI: usize = 0x20;
    pub const TX_MBUF_DONE_THRES: usize = 0x24;
    pub const TX_FLOW_PERIOD: usize = 0x28;
    pub const TX_WRITE_PTR_LO: usize = 0x2c;
    pub const TX_WRITE_PTR_HI: usize = 0x30;
    /// Descriptor `i`'s three words: status (length and flags), the
    /// buffer's address low and high.
    pub const fn rx_desc(i: usize) -> usize {
        RX_BASE + 12 * i
    }
    pub const fn tx_desc(i: usize) -> usize {
        TX_BASE + 12 * i
    }
    pub const DESC_STATUS: usize = 0;
    pub const DESC_ADDR_LO: usize = 4;
    pub const DESC_ADDR_HI: usize = 8;
    /// The DMA engines' own registers, above the ring registers.
    pub const RX_DMA_RING_CFG: usize = RX_BASE + 0x1040;
    pub const RX_DMA_CTRL: usize = RX_BASE + 0x1044;
    pub const RX_SCB_BURST_SIZE: usize = RX_BASE + 0x104c;
    pub const TX_DMA_RING_CFG: usize = TX_BASE + 0x1040;
    pub const TX_DMA_CTRL: usize = TX_BASE + 0x1044;
    pub const TX_SCB_BURST_SIZE: usize = TX_BASE + 0x104c;
}

/// Bits, by register.
pub mod bit {
    pub const REV_MAJOR_SHIFT: u32 = 24;
    /// GENET v5 reads 6 in the major field (if_genetreg.h REV_MAJOR_V5).
    pub const REV_MAJOR_V5: u32 = 6;
    pub const PORT_MODE_EXT_GPHY: u32 = 3;
    pub const RBUF_FLUSH_RESET: u32 = 1 << 1;
    pub const OOB_ID_MODE_DISABLE: u32 = 1 << 16;
    pub const OOB_RGMII_MODE_EN: u32 = 1 << 6;
    pub const OOB_DISABLE: u32 = 1 << 5;
    pub const OOB_RGMII_LINK: u32 = 1 << 4;
    pub const RBUF_ALIGN_2B: u32 = 1 << 1;
    pub const RBUF_64B_EN: u32 = 1 << 0;
    pub const RBUF_CHECK_EN: u32 = 1 << 0;
    pub const CMD_LCL_LOOP_EN: u32 = 1 << 15;
    pub const CMD_SW_RESET: u32 = 1 << 13;
    pub const CMD_PROMISC: u32 = 1 << 4;
    pub const CMD_SPEED_SHIFT: u32 = 2;
    pub const CMD_SPEED_MASK: u32 = 3 << 2;
    pub const CMD_RXEN: u32 = 1 << 1;
    pub const CMD_TXEN: u32 = 1 << 0;
    pub const MIB_RESET_TX: u32 = 1 << 2;
    pub const MIB_RESET_RUNT: u32 = 1 << 1;
    pub const MIB_RESET_RX: u32 = 1 << 0;
    pub const MDIO_START_BUSY: u32 = 1 << 29;
    pub const MDIO_READ_FAILED: u32 = 1 << 28;
    pub const MDIO_READ: u32 = 1 << 27;
    pub const MDIO_WRITE: u32 = 1 << 26;
    pub const MDIO_ADDR_SHIFT: u32 = 21;
    pub const MDIO_REG_SHIFT: u32 = 16;
    /// The perfect filters: 17 of them, filter n enabled by bit 16 - n of
    /// MDF_CTRL (if_genet.c gen_setup_rxfilter's mask arithmetic).
    pub const MDF_FILTERS: usize = 17;
    pub const DESC_LEN_SHIFT: u32 = 16;
    pub const RX_DESC_LEN_MASK: u32 = 0x0fff_0000;
    pub const DESC_OWN_OR_CSUM: u32 = 1 << 15;
    pub const DESC_EOP: u32 = 1 << 14;
    pub const DESC_SOP: u32 = 1 << 13;
    pub const TX_DESC_QTAG_MASK: u32 = 0x1f80;
    /// Have the MAC append the frame check sequence.
    pub const TX_DESC_CRC: u32 = 1 << 6;
    pub const RX_DESC_ERROR: u32 = 1 << 2;
    pub const fn dma_ring_en(q: usize) -> u32 {
        1 << (q + 1)
    }
    pub const DMA_EN: u32 = 1 << 0;
}

/// Clause 22 PHY registers and bits (IEEE 802.3 22.2.4, 40.5.1.1).
pub mod mii {
    pub const BMCR: u8 = 0;
    pub const BMSR: u8 = 1;
    pub const PHYID1: u8 = 2;
    pub const PHYID2: u8 = 3;
    pub const ANAR: u8 = 4;
    pub const ANLPAR: u8 = 5;
    pub const GBCR: u8 = 9;
    pub const GBSR: u8 = 10;
    pub const BMCR_SPEED1000: u16 = 1 << 6;
    pub const BMCR_DUPLEX: u16 = 1 << 8;
    pub const BMCR_RESTART_AN: u16 = 1 << 9;
    pub const BMCR_POWER_DOWN: u16 = 1 << 11;
    pub const BMCR_AN_ENABLE: u16 = 1 << 12;
    pub const BMCR_SPEED100: u16 = 1 << 13;
    pub const BMSR_LINK: u16 = 1 << 2;
    pub const BMSR_AN_COMPLETE: u16 = 1 << 5;
    pub const ANAR_SELECTOR_8023: u16 = 0x0001;
    pub const ANAR_10_HD: u16 = 1 << 5;
    pub const ANAR_10_FD: u16 = 1 << 6;
    pub const ANAR_100_HD: u16 = 1 << 7;
    pub const ANAR_100_FD: u16 = 1 << 8;
    pub const GBCR_1000_FD: u16 = 1 << 9;
    pub const GBCR_1000_HD: u16 = 1 << 8;
    pub const GBSR_LP_1000_FD: u16 = 1 << 11;
    pub const GBSR_LP_1000_HD: u16 = 1 << 10;
}

/// The one queue used: 16, the default queue (if_genetreg.h
/// GENET_DMA_DEFAULT_QUEUE), which every frame reaches when no priority
/// queue is set up.
pub const QUEUE: usize = 16;
/// Descriptors per direction: all of them, on the one queue.
pub const RING: usize = 256;
/// Each descriptor's buffer: a whole frame (1518 with the 2-byte pad in
/// front) with room to spare, and what RING_BUF_SIZE tells the MAC.
pub const BUF: usize = 2048;
/// The 2 bytes the MAC writes ahead of each received frame
/// (RBUF_ALIGN_2B), so the IP header after the 14-byte Ethernet header
/// lands 4-byte aligned.
pub const RX_PAD: usize = 2;
/// The longest frame sent (no FCS: the MAC appends it).
pub const MAX_FRAME: usize = 1514;
/// The shortest frame on the wire without its FCS. Shorter ones are padded
/// with zeros here rather than trusting the MAC to: nothing we read says
/// it pads, and a runt is dropped by the far end.
pub const MIN_FRAME: usize = 60;
/// UMAC_MAX_FRAME_LEN as FreeBSD sets it.
pub const MAX_FRAME_LEN: u32 = 1536;
/// How long one MDIO operation may take. A clause 22 frame is 64 bits at
/// a 2.5 MHz MDC, about 26 us; FreeBSD allows 1000 x 10 us.
pub const MDIO_TIMEOUT_US: u64 = 10_000;
/// A new gigabit link must deliver a valid receive descriptor within five
/// seconds. Checked by `poll_link`, using `Clock`, so no wall-clock waits
/// are needed in the model tests. A healthy link is never timed out later.
pub const GIGABIT_RX_TIMEOUT_US: u64 = 5_000_000;

#[repr(C, align(64))]
pub struct Buffer(pub [u8; BUF]);

/// The frame buffers the MAC reads and writes by DMA.
#[repr(C, align(64))]
pub struct Memory {
    pub rx: [Buffer; RING],
    pub tx: [Buffer; RING],
}

impl Memory {
    pub const fn new() -> Self {
        unsafe { core::mem::zeroed() }
    }
}

impl Default for Memory {
    fn default() -> Self {
        Self::new()
    }
}

/// Cache maintenance for the buffers, and their address as the MAC sees
/// them.
pub trait Dma {
    /// Our writes in [addr, addr + len) out to RAM.
    fn clean(&self, addr: usize, len: usize);
    /// Stale lines over [addr, addr + len) dropped, before reading what
    /// the MAC put there.
    fn invalidate(&self, addr: usize, len: usize);
    /// The bus address of `addr`. GENET is a 40-bit SCB master that sees
    /// ARM physical addresses as they are (FreeBSD gives it a 40-bit DMA
    /// tag and no translation), and hv's EL2 memory is identity
    /// mapped.
    fn bus(&self, addr: usize) -> u64 {
        addr as u64
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The revision register does not read as a GENET v5's: the block is
    /// not there, not clocked, or not this version.
    NotGenet(u32),
    /// No PHY answered on any MDIO address.
    NoPhy,
    /// An MDIO operation did not finish, or the PHY did not answer it.
    Mdio,
    /// Every transmit descriptor is still the MAC's.
    Full,
    /// A frame too long for a buffer, or with no Ethernet header.
    Length,
    /// No link: nothing would leave the port.
    NoLink,
}

impl Error {
    pub const fn describe(self) -> &'static str {
        match self {
            Error::NotGenet(_) => "the revision register does not read as GENET v5",
            Error::NoPhy => "no PHY answers on MDIO",
            Error::Mdio => "an MDIO operation timed out or failed",
            Error::Full => "the transmit ring is full",
            Error::Length => "frame length out of range",
            Error::NoLink => "no link",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    Down,
    Up { mbps: u16, full: bool },
}

/// How the RGMII clock delays are split between the MAC and the PHY.
/// GENET's "ID mode" has the MAC add the delay on its own side; FreeBSD
/// turns it off (OOB_ID_MODE_DISABLE) only for the plain `rgmii` mode,
/// where the board's traces or the PHY provide both delays, and leaves it
/// on for the `-id`, `-rxid` and `-txid` modes. Which the Pi 400 needs is
/// in its device tree, which we neither load nor read; ID mode on is what
/// three of FreeBSD's four modes do and the default here, and the sibling
/// kernel's shell can flip it (`pi400 genet idmode off`) if a link comes up and
/// every received frame is an error; on this board ID mode on is what
/// worked (step 3 of its docs/pi400.md 5g). The Pi 4B needs it off; see
/// [`BOARD_DELAY`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delay {
    MacIdMode,
    NoIdMode,
}

/// Per-board build choice. The Pi 400 keeps ID mode on; the Pi 4B
/// (feature `pi4`, which the picker and picked radios turn on) needs it
/// off. Measured on 24 Nov 2026 with `genet delay`/`genet test` over the
/// USB adapter: the Pi 4 at 1000 Mb/s received normally but its frames
/// never reached the switch with ID mode on (0 of 64 ARP replies), and
/// with it off got 64 of 64 at 1000, and 32 of 32 at 100 and with auto.
/// `ICOM_HV_GENET_DELAY=no-id|mac-id` overrides either default.
/// `no-id` is FreeBSD's plain `rgmii` MAC setting; `mac-id` its
/// `rgmii-id`, `rgmii-rxid` and `rgmii-txid` MAC setting. These are only two distinct MAC settings:
/// separate PHY TX/RX delays require PHY registers we have no permitted
/// source for. The PHY's existing setup is deliberately preserved.
/// Cargo tracks `option_env!`, so changing it rebuilds this crate.
pub const BOARD_DELAY: Delay = match option_env!("ICOM_HV_GENET_DELAY") {
    None if cfg!(feature = "pi4") => Delay::NoIdMode,
    None => Delay::MacIdMode,
    Some(s) => match s.as_bytes() {
        b"mac-id" => Delay::MacIdMode,
        b"no-id" => Delay::NoIdMode,
        _ => panic!("ICOM_HV_GENET_DELAY must be mac-id or no-id"),
    },
};

/// What the block said about itself at start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    pub major: u8,
    pub minor: u8,
    /// The low 16 bits of the revision register: an internal PHY's
    /// revision, unused with the external PHY.
    pub phy_rev: u16,
    pub phy_addr: u8,
    /// PHYID1 << 16 | PHYID2.
    pub phy_id: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub rx_frames: u32,
    pub rx_bytes: u64,
    /// Descriptors with an error flag, or a frame spread over several
    /// (longer than a buffer).
    pub rx_errors: u32,
    pub tx_frames: u32,
    pub tx_bytes: u64,
    pub tx_full: u32,
    pub tx_no_link: u32,
    pub link_changes: u32,
}

/// Counts during the failed gigabit trial, captured before restarting AN.
/// TX counts descriptors queued, not frames observed on the wire. RX
/// errors are the driver's aggregate descriptor errors, not a CRC MIB.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fallback {
    pub waited_us: u64,
    pub rx_frames: u32,
    pub rx_errors: u32,
    pub tx_frames: u32,
    pub tx_full: u32,
    pub tx_pending: u16,
}

impl core::fmt::Display for Fallback {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let symptom = if self.rx_errors != 0 {
            "RX errors"
        } else if self.tx_frames != 0 && self.tx_pending != 0 {
            "TX pending"
        } else {
            "no RX"
        };
        write!(f, "1000 Mb/s: no valid RX in {} ms ({symptom}); advertising 100/10 only (GBCR=0), restarting AN; rx={} errors={} tx={} full={} pending={}",
            self.waited_us / 1000, self.rx_frames, self.rx_errors, self.tx_frames, self.tx_full, self.tx_pending)
    }
}

#[derive(Clone, Copy)]
enum Gigabit {
    Idle,
    Checking { since_us: u64, counts: Counts },
    Healthy,
    /// Retained on an MDIO failure, so a partial GBCR write cannot cancel
    /// the attempt or turn it into a successful 100 Mb/s negotiation.
    Restarting(Fallback),
    /// Ignore our own AN link loss. Require evidence of it (including
    /// BMSR's latched-low bit if AN finished between polls) before calling
    /// the capped link established.
    Negotiating { saw_loss: bool },
    Limited,
}

/// The MAC address word pair the firmware answers BOARD_MAC with, as six
/// bytes in wire order; None for an address that cannot be a station's
/// (all zeros, or with the group bit set).
pub fn mac_from_words(words: [u32; 2]) -> Option<[u8; 6]> {
    let a = words[0].to_le_bytes();
    let b = words[1].to_le_bytes();
    let mac = [a[0], a[1], a[2], a[3], b[0], b[1]];
    if mac == [0; 6] || mac[0] & 1 != 0 { None } else { Some(mac) }
}

/// Stop both DMA engines and the MAC with plain register writes and no
/// waiting, so a reset path (a panic's, ZRST, a network boot) can call it
/// without the driver's lock: a receive engine still running across a
/// reset would write frames into whatever the next boot loads there.
pub fn quiesce(bus: &impl Bus, base: usize) {
    bus.write(base + reg::RX_DMA_CTRL, 0);
    bus.write(base + reg::TX_DMA_CTRL, 0);
    bus.write(base + reg::UMAC_CMD, 0);
}

pub struct Genet<'a, B: Bus, D: Dma, C: Clock> {
    bus: &'a B,
    dma: &'a D,
    clock: &'a C,
    base: usize,
    /// Raw rather than a reference: the MAC writes into these buffers
    /// behind the compiler's back (and the host tests' model does so
    /// through the same addresses), so every access is an explicit copy
    /// through the pointer.
    mem: *mut Memory,
    _mem: core::marker::PhantomData<&'a mut Memory>,
    mac: [u8; 6],
    info: Info,
    delay: Delay,
    link: Link,
    rx_cons: u16,
    tx_prod: u16,
    counts: Counts,
    gigabit: Gigabit,
    fallback: Option<Fallback>,
}

// The raw `mem` pointer stands for the `&'a mut Memory` it was made from
// (new() takes one), and a unique borrow may move between threads when
// what it is shared with may be shared. (The sibling kernel hands the driver from
// thread to thread behind a mutex; hv keeps it on core 3 alone.)
unsafe impl<B: Bus + Sync, D: Dma + Sync, C: Clock + Sync> Send for Genet<'_, B, D, C> {}

impl<'a, B: Bus, D: Dma, C: Clock> Genet<'a, B, D, C> {
    /// Bring the MAC up: check it is a GENET v5, reset it, find the PHY,
    /// set our address and filter, start both rings, enable the MAC and
    /// start auto-negotiation. Returns at once; the link comes later, seen
    /// by [`poll_link`](Self::poll_link).
    pub fn new(bus: &'a B, dma: &'a D, clock: &'a C, base: usize, mem: &'a mut Memory, mac: [u8; 6]) -> Result<Self, Error> {
        let rev = bus.read(base + reg::SYS_REV_CTRL);
        let major = (rev >> bit::REV_MAJOR_SHIFT) & 0xf;
        if major != bit::REV_MAJOR_V5 {
            return Err(Error::NotGenet(rev));
        }
        let mut g = Self {
            bus,
            dma,
            clock,
            base,
            mem: mem as *mut Memory,
            _mem: core::marker::PhantomData,
            mac,
            info: Info { major: 5, minor: ((rev >> 16) & 0xf) as u8, phy_rev: rev as u16, phy_addr: 0, phy_id: 0 },
            delay: BOARD_DELAY,
            link: Link::Down,
            rx_cons: 0,
            tx_prod: 0,
            counts: Counts::default(),
            gigabit: Gigabit::Idle,
            fallback: None,
        };
        g.reset();
        g.dma_disable();
        g.mask_interrupts();
        let (addr, id) = g.find_phy()?;
        g.info.phy_addr = addr;
        g.info.phy_id = id;
        // if_genet.c gen_init_locked's order: port mode, address, filter,
        // rings, enable, offload settings.
        g.w(reg::SYS_PORT_CTRL, bit::PORT_MODE_EXT_GPHY);
        g.set_address();
        g.set_filter();
        g.init_tx_ring();
        g.init_rx_ring();
        g.enable();
        g.start_autonegotiation(true)?;
        Ok(g)
    }

    fn r(&self, off: usize) -> u32 {
        self.bus.read(self.base + off)
    }
    fn w(&self, off: usize, v: u32) {
        self.bus.write(self.base + off, v)
    }
    fn delay_us(&self, us: u64) {
        let end = self.clock.micros() + us;
        while self.clock.micros() < end {}
    }

    pub fn info(&self) -> Info {
        self.info
    }
    pub fn mac(&self) -> [u8; 6] {
        self.mac
    }
    pub fn link(&self) -> Link {
        self.link
    }
    pub fn counts(&self) -> Counts {
        self.counts
    }
    /// One event per fallback, consumed by the network core for its one
    /// diagnostic line. Taking it does not rearm the gigabit trial.
    pub fn take_fallback(&mut self) -> Option<Fallback> {
        self.fallback.take()
    }
    pub fn delay(&self) -> Delay {
        self.delay
    }

    /// if_genet.c gen_reset: the receive buffer flushed, the UniMAC
    /// software-reset (with local loopback set, as FreeBSD does it, so
    /// nothing reaches the wire mid-reset) and its counters cleared.
    fn reset(&self) {
        let v = self.r(reg::SYS_RBUF_FLUSH_CTRL) | bit::RBUF_FLUSH_RESET;
        self.w(reg::SYS_RBUF_FLUSH_CTRL, v);
        self.delay_us(10);
        self.w(reg::SYS_RBUF_FLUSH_CTRL, v & !bit::RBUF_FLUSH_RESET);
        self.delay_us(10);
        self.w(reg::SYS_RBUF_FLUSH_CTRL, 0);
        self.delay_us(10);
        self.w(reg::UMAC_CMD, 0);
        self.w(reg::UMAC_CMD, bit::CMD_LCL_LOOP_EN | bit::CMD_SW_RESET);
        self.delay_us(10);
        self.w(reg::UMAC_CMD, 0);
        self.w(reg::UMAC_MIB_CTRL, bit::MIB_RESET_RUNT | bit::MIB_RESET_RX | bit::MIB_RESET_TX);
        self.w(reg::UMAC_MIB_CTRL, 0);
    }

    fn dma_disable(&self) {
        let t = self.r(reg::TX_DMA_CTRL) & !(bit::DMA_EN | bit::dma_ring_en(QUEUE));
        self.w(reg::TX_DMA_CTRL, t);
        let r = self.r(reg::RX_DMA_CTRL) & !(bit::DMA_EN | bit::dma_ring_en(QUEUE));
        self.w(reg::RX_DMA_CTRL, r);
    }

    /// Polled: every interrupt source masked and any pending one cleared.
    fn mask_interrupts(&self) {
        self.w(reg::INTRL2_CPU_SET_MASK, 0xffff_ffff);
        self.w(reg::INTRL2_CPU_CLEAR, 0xffff_ffff);
    }

    /// One clause 22 read (if_genet.c gen_miibus_readreg): the command
    /// written, then written again with START_BUSY, then polled.
    pub fn mdio_read(&self, phy: u8, r: u8) -> Result<u16, Error> {
        let cmd = bit::MDIO_READ | (phy as u32 & 31) << bit::MDIO_ADDR_SHIFT | (r as u32 & 31) << bit::MDIO_REG_SHIFT;
        self.w(reg::MDIO_CMD, cmd);
        let v = self.r(reg::MDIO_CMD);
        self.w(reg::MDIO_CMD, v | bit::MDIO_START_BUSY);
        let v = self.mdio_wait()?;
        if v & bit::MDIO_READ_FAILED != 0 {
            return Err(Error::Mdio);
        }
        Ok(v as u16)
    }

    pub fn mdio_write(&self, phy: u8, r: u8, value: u16) -> Result<(), Error> {
        let cmd = bit::MDIO_WRITE | (phy as u32 & 31) << bit::MDIO_ADDR_SHIFT | (r as u32 & 31) << bit::MDIO_REG_SHIFT | value as u32;
        self.w(reg::MDIO_CMD, cmd);
        let v = self.r(reg::MDIO_CMD);
        self.w(reg::MDIO_CMD, v | bit::MDIO_START_BUSY);
        self.mdio_wait().map(|_| ())
    }

    fn mdio_wait(&self) -> Result<u32, Error> {
        let end = self.clock.micros() + MDIO_TIMEOUT_US;
        loop {
            let v = self.r(reg::MDIO_CMD);
            if v & bit::MDIO_START_BUSY == 0 {
                return Ok(v);
            }
            if self.clock.micros() > end {
                return Err(Error::Mdio);
            }
        }
    }

    /// The PHY's MDIO address is in the board's device tree, which we do
    /// not have, so ask every address for an identifier, 1 first (where
    /// the Pi 4 family's PHY is commonly reported to answer) and then the
    /// rest. An address with no PHY reads back failed or all ones.
    fn find_phy(&self) -> Result<(u8, u32), Error> {
        for addr in core::iter::once(1u8).chain((0..32).filter(|&a| a != 1)) {
            let Ok(hi) = self.mdio_read(addr, mii::PHYID1) else { continue };
            let Ok(lo) = self.mdio_read(addr, mii::PHYID2) else { continue };
            if hi == 0xffff || (hi == 0 && lo == 0) {
                continue;
            }
            return Ok((addr, (hi as u32) << 16 | lo as u32));
        }
        Err(Error::NoPhy)
    }

    /// if_genet.c gen_set_enaddr.
    fn set_address(&self) {
        let m = self.mac;
        self.w(reg::UMAC_MAC0, u32::from_be_bytes([m[0], m[1], m[2], m[3]]));
        self.w(reg::UMAC_MAC1, u16::from_be_bytes([m[4], m[5]]) as u32);
    }

    /// Two perfect filters, broadcast and our own address, promiscuous
    /// off (if_genet.c gen_setup_rxfilter with no multicast list): the
    /// stack uses nothing else - DHCP's replies come broadcast or to us -
    /// and on a busy LAN promiscuous receive would cost the network thread
    /// a copy of every frame the switch floods.
    fn set_filter(&self) {
        let cmd = self.r(reg::UMAC_CMD) & !bit::CMD_PROMISC;
        let filter = |n: usize, ea: [u8; 6]| {
            self.w(reg::mdf_addr0(n), u16::from_be_bytes([ea[0], ea[1]]) as u32);
            self.w(reg::mdf_addr1(n), u32::from_be_bytes([ea[2], ea[3], ea[4], ea[5]]));
        };
        filter(0, [0xff; 6]);
        filter(1, self.mac);
        let n = 2;
        let all = (1u32 << bit::MDF_FILTERS) - 1;
        let ctrl = all & !((1u32 << (bit::MDF_FILTERS - n)) - 1);
        self.w(reg::UMAC_CMD, cmd);
        self.w(reg::UMAC_MDF_CTRL, ctrl);
    }

    fn rx_buf(&self, i: usize) -> usize {
        unsafe { core::ptr::addr_of!((*self.mem).rx[i]) as usize }
    }
    fn tx_buf(&self, i: usize) -> usize {
        unsafe { core::ptr::addr_of!((*self.mem).tx[i]) as usize }
    }

    /// if_genet.c gen_init_txring, for queue 16 with every descriptor.
    /// END is in 32-bit words: the last word of the last descriptor.
    fn init_tx_ring(&mut self) {
        let q = reg::tx_ring(QUEUE);
        self.w(reg::TX_SCB_BURST_SIZE, 0x08);
        for (off, v) in [
            (reg::TX_READ_PTR_LO, 0),
            (reg::TX_READ_PTR_HI, 0),
            (reg::TX_CONS_INDEX, 0),
            (reg::TX_PROD_INDEX, 0),
            (reg::TX_BUF_SIZE, (RING as u32) << 16 | BUF as u32),
            (reg::TX_START_LO, 0),
            (reg::TX_START_HI, 0),
            (reg::TX_END_LO, (RING * 12 / 4 - 1) as u32),
            (reg::TX_END_HI, 0),
            (reg::TX_MBUF_DONE_THRES, 1),
            (reg::TX_FLOW_PERIOD, 0),
            (reg::TX_WRITE_PTR_LO, 0),
            (reg::TX_WRITE_PTR_HI, 0),
        ] {
            self.w(q + off, v);
        }
        self.tx_prod = 0;
        self.w(reg::TX_DMA_RING_CFG, 1 << QUEUE);
        let v = self.r(reg::TX_DMA_CTRL) | bit::DMA_EN | bit::dma_ring_en(QUEUE);
        self.w(reg::TX_DMA_CTRL, v);
    }

    /// if_genet.c gen_init_rxring: the same for receive, with every
    /// descriptor given its buffer before the engine starts.
    fn init_rx_ring(&mut self) {
        let q = reg::rx_ring(QUEUE);
        self.w(reg::RX_SCB_BURST_SIZE, 0x08);
        for (off, v) in [
            (reg::RX_WRITE_PTR_LO, 0),
            (reg::RX_WRITE_PTR_HI, 0),
            (reg::RX_PROD_INDEX, 0),
            (reg::RX_CONS_INDEX, 0),
            (reg::RX_BUF_SIZE, (RING as u32) << 16 | BUF as u32),
            (reg::RX_START_LO, 0),
            (reg::RX_START_HI, 0),
            (reg::RX_END_LO, (RING * 12 / 4 - 1) as u32),
            (reg::RX_END_HI, 0),
            (reg::RX_XON_XOFF, 5 << 16 | (RING >> 4) as u32),
            (reg::RX_READ_PTR_LO, 0),
            (reg::RX_READ_PTR_HI, 0),
        ] {
            self.w(q + off, v);
        }
        self.rx_cons = 0;
        self.w(reg::RX_DMA_RING_CFG, 1 << QUEUE);
        for i in 0..RING {
            let at = self.rx_buf(i);
            // Clean first: .bss was zeroed through the cache, and a dirty
            // line evicted later would overwrite a frame the MAC wrote.
            self.dma.clean(at, BUF);
            self.dma.invalidate(at, BUF);
            let bus = self.dma.bus(at);
            self.w(reg::rx_desc(i) + reg::DESC_ADDR_LO, bus as u32);
            self.w(reg::rx_desc(i) + reg::DESC_ADDR_HI, (bus >> 32) as u32);
        }
        let v = self.r(reg::RX_DMA_CTRL) | bit::DMA_EN | bit::dma_ring_en(QUEUE);
        self.w(reg::RX_DMA_CTRL, v);
    }

    /// if_genet.c gen_enable and gen_enable_offload with every offload
    /// off: the 2-byte receive pad on, no 64-byte status blocks in either
    /// direction, receive checksumming off, transmitter and receiver on.
    fn enable(&self) {
        self.w(reg::UMAC_MAX_FRAME_LEN, MAX_FRAME_LEN);
        let rbuf = (self.r(reg::RBUF_CTRL) | bit::RBUF_ALIGN_2B) & !bit::RBUF_64B_EN;
        self.w(reg::RBUF_CTRL, rbuf);
        self.w(reg::RBUF_TBUF_SIZE_CTRL, 1);
        let check = self.r(reg::RBUF_CHECK_CTRL) & !bit::RBUF_CHECK_EN;
        self.w(reg::RBUF_CHECK_CTRL, check);
        let tbuf = self.r(reg::TBUF_CTRL) & !bit::RBUF_64B_EN;
        self.w(reg::TBUF_CTRL, tbuf);
        let cmd = self.r(reg::UMAC_CMD) | bit::CMD_TXEN | bit::CMD_RXEN;
        self.w(reg::UMAC_CMD, cmd);
    }

    /// Advertise the full-duplex modes only - 1000, 100 and 10 - and
    /// (re)start auto-negotiation, powering the PHY up if the firmware
    /// left it down. Half duplex is left out because the MAC's duplex is
    /// never set here (FreeBSD sets only its speed): a half-duplex link
    /// would come up and then lose frames to collisions the MAC does not
    /// expect. A partner that can only do half duplex gets no link, which
    /// says so plainly. No PHY reset: what the board's straps and the
    /// firmware set up in the PHY's own registers (the RGMII delays among
    /// them) is kept, since we have no permitted source for setting them.
    fn start_autonegotiation(&self, gigabit: bool) -> Result<(), Error> {
        let p = self.info.phy_addr;
        self.mdio_write(p, mii::ANAR, mii::ANAR_SELECTOR_8023 | mii::ANAR_100_FD | mii::ANAR_10_FD)?;
        self.mdio_write(p, mii::GBCR, if gigabit { mii::GBCR_1000_FD } else { 0 })?;
        self.mdio_write(p, mii::BMCR, mii::BMCR_AN_ENABLE | mii::BMCR_RESTART_AN)
    }

    /// The PHY's link as clause 22 reports it. BMSR's link bit latches
    /// low until read. The second read is current; retain the first as
    /// evidence of a link loss between polls (also during our own AN).
    fn phy_link(&self) -> Result<(Link, bool), Error> {
        let p = self.info.phy_addr;
        let lost = self.mdio_read(p, mii::BMSR)? & mii::BMSR_LINK == 0;
        let status = self.mdio_read(p, mii::BMSR)?;
        if status & mii::BMSR_LINK == 0 || status & mii::BMSR_AN_COMPLETE == 0 {
            return Ok((Link::Down, lost));
        }
        let ours = self.mdio_read(p, mii::GBCR)?;
        let theirs = self.mdio_read(p, mii::GBSR)?;
        if ours & mii::GBCR_1000_FD != 0 && theirs & mii::GBSR_LP_1000_FD != 0 {
            return Ok((Link::Up { mbps: 1000, full: true }, lost));
        }
        if ours & mii::GBCR_1000_HD != 0 && theirs & mii::GBSR_LP_1000_HD != 0 {
            return Ok((Link::Up { mbps: 1000, full: false }, lost));
        }
        let common = self.mdio_read(p, mii::ANAR)? & self.mdio_read(p, mii::ANLPAR)?;
        for (b, mbps, full) in [(mii::ANAR_100_FD, 100, true), (mii::ANAR_100_HD, 100, false), (mii::ANAR_10_FD, 10, true), (mii::ANAR_10_HD, 10, false)] {
            if common & b != 0 {
                return Ok((Link::Up { mbps, full }, lost));
            }
        }
        Ok((Link::Down, lost))
    }

    /// Read the PHY and, when the link has come up or changed speed, set
    /// the MAC to match (if_genet.c gen_update_link_locked): the RGMII
    /// out-of-band block told the link is up, and UMAC_CMD's speed field.
    /// Once a second is plenty. A gigabit link with no valid RX within
    /// `GIGABIT_RX_TIMEOUT_US` restarts AN at 100/10 only. This cap survives
    /// our own restart and lasts until the established 100/10 link drops;
    /// that later loss restores gigabit advertisement for a fresh trial.
    pub fn poll_link(&mut self) -> Result<Link, Error> {
        if matches!(self.gigabit, Gigabit::Restarting(_)) {
            return self.finish_fallback();
        }
        let (mut now, lost) = self.phy_link()?;
        match self.gigabit {
            Gigabit::Limited if now == Link::Down || lost => {
                self.start_autonegotiation(true)?;
                self.gigabit = Gigabit::Idle;
                now = Link::Down;
            }
            Gigabit::Negotiating { saw_loss } => {
                let saw_loss = saw_loss || lost || now == Link::Down;
                if saw_loss && matches!(now, Link::Up { mbps: 10 | 100, .. }) {
                    self.gigabit = Gigabit::Limited;
                } else {
                    self.gigabit = Gigabit::Negotiating { saw_loss };
                    now = Link::Down;
                }
            }
            _ => {}
        }
        if now != self.link || lost {
            if matches!(self.gigabit, Gigabit::Idle | Gigabit::Checking { .. } | Gigabit::Healthy) {
                self.gigabit = if matches!(now, Link::Up { mbps: 1000, .. }) {
                    Gigabit::Checking { since_us: self.clock.micros(), counts: self.counts }
                } else {
                    Gigabit::Idle
                };
            }
            self.update_link(now);
        }
        if let Gigabit::Checking { since_us, counts } = self.gigabit {
            if self.counts.rx_frames != counts.rx_frames {
                self.gigabit = Gigabit::Healthy;
            } else {
                let waited_us = self.clock.micros().wrapping_sub(since_us);
                if waited_us >= GIGABIT_RX_TIMEOUT_US {
                    self.gigabit = Gigabit::Restarting(Fallback {
                        waited_us,
                        rx_frames: self.counts.rx_frames.wrapping_sub(counts.rx_frames),
                        rx_errors: self.counts.rx_errors.wrapping_sub(counts.rx_errors),
                        tx_frames: self.counts.tx_frames.wrapping_sub(counts.tx_frames),
                        tx_full: self.counts.tx_full.wrapping_sub(counts.tx_full),
                        tx_pending: self.tx_pending(),
                    });
                    return self.finish_fallback();
                }
            }
        }
        Ok(now)
    }

    fn finish_fallback(&mut self) -> Result<Link, Error> {
        let Gigabit::Restarting(report) = self.gigabit else { unreachable!() };
        // Stop offering descriptors while AN is restarted, including on
        // the error path if only part of the MDIO sequence succeeded.
        self.update_link(Link::Down);
        self.start_autonegotiation(false)?;
        self.gigabit = Gigabit::Negotiating { saw_loss: false };
        self.fallback = Some(report);
        Ok(Link::Down)
    }

    fn update_link(&mut self, now: Link) {
        if now == self.link {
            return;
        }
        self.counts.link_changes = self.counts.link_changes.wrapping_add(1);
        if let Link::Up { mbps, .. } = now {
            self.program_link(mbps);
        }
        self.link = now;
    }

    fn program_link(&self, mbps: u16) {
        let mut oob = self.r(reg::EXT_RGMII_OOB_CTRL);
        oob &= !bit::OOB_DISABLE;
        oob |= bit::OOB_RGMII_LINK | bit::OOB_RGMII_MODE_EN;
        match self.delay {
            Delay::NoIdMode => oob |= bit::OOB_ID_MODE_DISABLE,
            Delay::MacIdMode => oob &= !bit::OOB_ID_MODE_DISABLE,
        }
        self.w(reg::EXT_RGMII_OOB_CTRL, oob);
        let speed = match mbps {
            1000 => 2,
            100 => 1,
            _ => 0,
        };
        let cmd = (self.r(reg::UMAC_CMD) & !bit::CMD_SPEED_MASK) | speed << bit::CMD_SPEED_SHIFT;
        self.w(reg::UMAC_CMD, cmd);
    }

    /// Change the RGMII delay split (a bench knob; see [`Delay`]). Takes
    /// effect at once on a link that is up.
    pub fn set_delay(&mut self, d: Delay) {
        self.delay = d;
        if let Link::Up { mbps, .. } = self.link {
            self.program_link(mbps);
        }
    }

    /// Frames handed to the MAC and not yet sent.
    pub fn tx_pending(&self) -> u16 {
        let cons = self.r(reg::tx_ring(QUEUE) + reg::TX_CONS_INDEX) as u16;
        self.tx_prod.wrapping_sub(cons)
    }

    /// Queue one frame (destination address first, no FCS). The copy is
    /// what makes the descriptor ours to reuse: a slot is free again as
    /// soon as the MAC's consumer index has passed it.
    pub fn send(&mut self, frame: &[u8]) -> Result<(), Error> {
        if !(14..=MAX_FRAME).contains(&frame.len()) {
            return Err(Error::Length);
        }
        if !matches!(self.link, Link::Up { .. }) {
            self.counts.tx_no_link = self.counts.tx_no_link.wrapping_add(1);
            return Err(Error::NoLink);
        }
        if self.tx_pending() as usize >= RING {
            self.counts.tx_full = self.counts.tx_full.wrapping_add(1);
            return Err(Error::Full);
        }
        let i = self.tx_prod as usize % RING;
        let at = self.tx_buf(i);
        let len = frame.len().max(MIN_FRAME);
        unsafe {
            core::ptr::copy_nonoverlapping(frame.as_ptr(), at as *mut u8, frame.len());
            core::ptr::write_bytes((at + frame.len()) as *mut u8, 0, len - frame.len());
        }
        self.dma.clean(at, len);
        let bus = self.dma.bus(at);
        let d = reg::tx_desc(i);
        self.w(d + reg::DESC_ADDR_LO, bus as u32);
        self.w(d + reg::DESC_ADDR_HI, (bus >> 32) as u32);
        self.w(d + reg::DESC_STATUS, (len as u32) << bit::DESC_LEN_SHIFT | bit::DESC_SOP | bit::DESC_EOP | bit::TX_DESC_CRC | bit::TX_DESC_QTAG_MASK);
        self.tx_prod = self.tx_prod.wrapping_add(1);
        self.w(reg::tx_ring(QUEUE) + reg::TX_PROD_INDEX, self.tx_prod as u32);
        self.counts.tx_frames = self.counts.tx_frames.wrapping_add(1);
        self.counts.tx_bytes += len as u64;
        Ok(())
    }

    /// The next received frame into `out` (destination address first, the
    /// MAC's pad dropped), or None if none is waiting. A descriptor with
    /// an error, or one of several holding a frame too long for a buffer,
    /// is skipped and counted; a frame longer than `out` is cut to fit.
    pub fn recv(&mut self, out: &mut [u8]) -> Option<usize> {
        let q = reg::rx_ring(QUEUE);
        loop {
            let prod = self.r(q + reg::RX_PROD_INDEX) as u16;
            if prod == self.rx_cons {
                return None;
            }
            let i = self.rx_cons as usize % RING;
            let status = self.r(reg::rx_desc(i) + reg::DESC_STATUS);
            let len = ((status & bit::RX_DESC_LEN_MASK) >> bit::DESC_LEN_SHIFT) as usize;
            let whole = status & (bit::DESC_SOP | bit::DESC_EOP | bit::RX_DESC_ERROR) == bit::DESC_SOP | bit::DESC_EOP;
            let got = if whole && (RX_PAD + 14..=BUF).contains(&len) {
                let at = self.rx_buf(i);
                self.dma.invalidate(at, len);
                let n = (len - RX_PAD).min(out.len());
                unsafe { core::ptr::copy_nonoverlapping((at + RX_PAD) as *const u8, out.as_mut_ptr(), n) };
                self.counts.rx_frames = self.counts.rx_frames.wrapping_add(1);
                self.counts.rx_bytes += n as u64;
                Some(n)
            } else {
                self.counts.rx_errors = self.counts.rx_errors.wrapping_add(1);
                None
            };
            // The descriptor back to the MAC, its buffer unchanged.
            self.rx_cons = self.rx_cons.wrapping_add(1);
            self.w(q + reg::RX_CONS_INDEX, self.rx_cons as u32);
            if got.is_some() {
                return got;
            }
        }
    }

    /// Stop both engines and the MAC (see [`quiesce`]).
    pub fn stop(&mut self) {
        quiesce(self.bus, self.base);
        self.link = Link::Down;
    }
}

#[cfg(feature = "diagnostics")]
pub mod diagnostics;
