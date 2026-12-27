//! Microchip (SMSC) LAN8710A/LAN8710Ai, a 10/100 Ethernet PHY with an MII,
//! as its management registers. The IC-9700's IC1901 (service manual parts
//! list: LAN8710AI-EZK; icom-docs ic9700/hardware.md), behind the RZ/A1H's
//! ETHER, its reset line LAN_RSTL on P9_0.
//!
//! Written from the LAN8710A/LAN8710Ai data sheet (Microchip DS00002164B,
//! section 4, register descriptions) and checked against what 9700E150
//! does with it: it bit-bangs MDIO through PIR (`smi` decodes the frames),
//! at address 0, and only ever
//!
//! - writes BMCR 0 then 0x0800 (power down) early in the boot;
//! - when it brings the LAN up, pulses nRST for 100 us, then writes
//!   register 18 = 0x00e0 (MODE 111, all capable; PHYAD 0), BMCR 0x8000
//!   (soft reset), waits 50 ms, and writes BMCR 0x1200 (auto-negotiation
//!   enabled and restarted);
//! - then, every 20 ms from its own task, reads BMSR and tests bit 2, the
//!   link; only with the link up does it read register 5, the partner's
//!   abilities, to choose ECMR's duplex.
//!
//! The firmware reads no identifier; they are the data sheet's: ID1
//! 0x0007, ID2 0xc0f0 with the silicon revision in bits 3:0, which the data
//! sheet leaves open. 1 is taken, the revision commonly shipped; nothing
//! here depends on it.
//!
//! What is modelled:
//!
//! - **Straps**: MODE[2:0] and PHYAD[2:0], latched at the end of a hardware
//!   reset into register 18; MII, not RMII (the RZ/A1H has only MII). The
//!   defaults are MODE 111 and PHYAD 0, which is what the IC-9700 writes
//!   back and the address it uses before it does. BMCR's and ANAR's reset
//!   values follow MODE (data sheet table 3-6); for MODE 111 BMCR's speed
//!   and duplex bits are "don't care" (auto-negotiation overrides them) and
//!   are taken as 100 Mb/s full duplex.
//! - **Resets**: nRST held low makes the PHY deaf on MDIO; its release
//!   reloads every register from the straps and restarts the 256 ms energy
//!   detect window. BMCR's soft reset (self-clearing, instant here; the
//!   standard allows 0.5 s) reloads everything except the NASR fields
//!   (register 18, and 27's SQEOFF), with BMCR and ANAR taken from register
//!   18's MODE rather than the pins.
//! - **The cable**: none by default, so the link is down and stays down:
//!   BMSR 0x7809 (100BASE-TX and 10BASE-T, both duplexes, auto-negotiation
//!   able, extended capabilities; link, auto-negotiation complete, jabber
//!   and remote fault 0), ENERGYON clears 256 ms after reset, and the
//!   partner registers read 0. `set_partner` plugs a cable in: with
//!   auto-negotiation enabled and the PHY powered up the link is up at once
//!   with the common abilities resolved, as register 31's speed indication
//!   shows. Link status is latching-low (BMSR 2: a drop reads 0 once even
//!   if the link is back).
//! - **Interrupt flags** (register 29, cleared by reading): ENERGYON,
//!   auto-negotiation complete and link down, as they happen. nINT is not
//!   wired on the IC-9700 as far as its firmware shows.
//! - Registers 7-15 read 0xffff (data sheet 3.5); any other register not in
//!   the data sheet's map reads 0 and ignores writes.

use crate::smi::{Clause22, Phy};

pub const BMCR: u8 = 0;
pub const BMSR: u8 = 1;
pub const PHYID1: u8 = 2;
pub const PHYID2: u8 = 3;
pub const ANAR: u8 = 4;
pub const ANLPAR: u8 = 5;
pub const ANER: u8 = 6;
pub const MCSR: u8 = 17;
pub const SMR: u8 = 18;
pub const SECR: u8 = 26;
pub const CSIR: u8 = 27;
pub const ISR: u8 = 29;
pub const IMR: u8 = 30;
pub const PSCSR: u8 = 31;

pub const ID1: u16 = 0x0007;
pub const ID2: u16 = 0xc0f1;

pub const BMCR_RESET: u16 = 1 << 15;
pub const BMCR_SPEED100: u16 = 1 << 13;
pub const BMCR_ANENABLE: u16 = 1 << 12;
pub const BMCR_PDOWN: u16 = 1 << 11;
pub const BMCR_ANRESTART: u16 = 1 << 9;
pub const BMCR_FULLDPLX: u16 = 1 << 8;
/// R/W bits other than the self-clearing ones; 6:0 are reserved.
const BMCR_RW: u16 = 0x7d80;

/// The abilities, auto-negotiation ability and extended registers.
pub const BMSR_FIXED: u16 = 0x7809;
pub const BMSR_LINK: u16 = 1 << 2;
pub const BMSR_ANDONE: u16 = 1 << 5;

/// ANAR's writable bits: remote fault, pause, the four abilities, selector.
const ANAR_RW: u16 = 0x2dff;
const AN_100FD: u16 = 1 << 8;
const AN_100: u16 = 1 << 7;
const AN_10FD: u16 = 1 << 6;
const AN_10: u16 = 1 << 5;
const SELECTOR_8023: u16 = 0x0001;

/// MCSR: EDPWRDOWN, FARLOOPBACK, ALTINT and bit 0 are R/W; ENERGYON is 1.
const MCSR_RW: u16 = 0x2241;
const MCSR_ENERGYON: u16 = 1 << 1;
/// SMR: MIIMODE, MODE, PHYAD.
const SMR_RW: u16 = 0x40ff;
/// CSIR: AMDIXCTRL, CH_SELECT, SQEOFF (the last survives a soft reset).
const CSIR_RW: u16 = 0xa800;
const CSIR_NASR: u16 = 0x0800;
const IMR_RW: u16 = 0x00fe;
/// PSCSR: autodone, the R/W reserved bits 11:7 and Enable 4B5B.
const PSCSR_RW: u16 = 0x0fc0;
const PSCSR_4B5B: u16 = 1 << 6;
const PSCSR_AUTODONE: u16 = 1 << 12;

const ISR_ENERGYON: u16 = 1 << 7;
const ISR_ANDONE: u16 = 1 << 6;
const ISR_LINKDOWN: u16 = 1 << 4;

/// ENERGYON falls this long after reset when nothing is on the wire.
const ENERGY_WINDOW_NS: u64 = 256_000_000;

/// The configuration straps, as the board ties them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Straps {
    pub mode: u8,
    pub phyad: u8,
}

impl Default for Straps {
    fn default() -> Self {
        Straps { mode: 0b111, phyad: 0 }
    }
}

/// BMCR's and ANAR's values for a MODE (data sheet table 3-6).
fn mode_defaults(mode: u8) -> (u16, u16) {
    let an = BMCR_ANENABLE;
    match mode & 7 {
        0b000 => (0, 0),
        0b001 => (BMCR_FULLDPLX, 0),
        0b010 => (BMCR_SPEED100, 0),
        0b011 => (BMCR_SPEED100 | BMCR_FULLDPLX, 0),
        0b100 | 0b101 => (BMCR_SPEED100 | an, AN_100 | SELECTOR_8023),
        // Power-down mode: wakes powered down.
        0b110 => (BMCR_PDOWN, SELECTOR_8023),
        _ => (BMCR_SPEED100 | an | BMCR_FULLDPLX, AN_100FD | AN_100 | AN_10FD | AN_10 | SELECTOR_8023),
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Lan8710 {
    straps: Straps,
    bmcr: u16,
    anar: u16,
    mcsr: u16,
    smr: u16,
    csir: u16,
    isr: u16,
    imr: u16,
    pscsr: u16,
    /// nRST held low.
    in_reset: bool,
    /// When the energy detect window ends.
    energy_until: u64,
    /// The link partner's advertised abilities (its ANAR); None: no cable.
    partner: Option<u16>,
    /// The link went down since BMSR was last read.
    link_dropped: bool,
    link_was_up: bool,
}

impl Lan8710 {
    pub fn new(straps: Straps) -> Lan8710 {
        let mut p = Lan8710 {
            straps,
            bmcr: 0,
            anar: 0,
            mcsr: 0,
            smr: 0,
            csir: 0,
            isr: 0,
            imr: 0,
            pscsr: 0,
            in_reset: false,
            energy_until: ENERGY_WINDOW_NS,
            partner: None,
            link_dropped: false,
            link_was_up: false,
        };
        p.hardware_reset(0);
        p
    }

    /// The PHY with its frame decoder, as a MAC's MDIO pins see it.
    pub fn phy(straps: Straps) -> Phy<Lan8710> {
        Phy::new(Lan8710::new(straps))
    }

    /// Registers from the straps, as at the end of a hardware reset.
    fn hardware_reset(&mut self, now_ns: u64) {
        self.smr = (self.straps.mode as u16 & 7) << 5 | self.straps.phyad as u16 & 7;
        self.csir = 0;
        self.soft_reset();
        // ENERGYON is reset to 1 by a hardware reset only.
        self.mcsr = MCSR_ENERGYON;
        self.energy_until = now_ns + ENERGY_WINDOW_NS;
        self.isr = 0;
        self.link_dropped = false;
    }

    /// Everything but the NASR fields, BMCR and ANAR from register 18's MODE.
    fn soft_reset(&mut self) {
        let (bmcr, anar) = mode_defaults((self.smr >> 5) as u8);
        self.bmcr = bmcr;
        self.anar = anar;
        self.mcsr &= MCSR_ENERGYON;
        self.csir &= CSIR_NASR;
        self.imr = 0;
        self.pscsr = PSCSR_4B5B;
    }

    /// nRST: held low (`asserted`) or released, at `now_ns`.
    pub fn set_reset(&mut self, now_ns: u64, asserted: bool) {
        if self.in_reset && !asserted {
            self.hardware_reset(now_ns);
        }
        self.in_reset = asserted;
        self.note_link();
    }

    /// A cable to a partner advertising `abilities` (an ANAR value), or
    /// unplugged (None).
    pub fn set_partner(&mut self, abilities: Option<u16>) {
        self.partner = abilities;
        if abilities.is_some() {
            self.isr |= ISR_ENERGYON;
        }
        self.note_link();
    }

    /// The link as the line sees it: a partner, powered up, auto-negotiation
    /// on (a forced mode would also link, against a partner that matched;
    /// not modelled) and something in common.
    pub fn link_up(&self) -> bool {
        !self.in_reset && self.bmcr & BMCR_PDOWN == 0 && self.bmcr & BMCR_ANENABLE != 0 && self.resolved() != 0
    }

    /// The highest ability both ends advertise (802.3 annex 28B priority).
    fn resolved(&self) -> u16 {
        let common = self.partner.map_or(0, |p| p & self.anar);
        [AN_100FD, AN_100, AN_10FD, AN_10].into_iter().find(|&a| common & a != 0).unwrap_or(0)
    }

    /// Latch a drop, and raise the flags of a change.
    fn note_link(&mut self) {
        let up = self.link_up();
        if up != self.link_was_up {
            if up {
                self.isr |= ISR_ANDONE;
            } else {
                self.isr |= ISR_LINKDOWN;
                self.link_dropped = true;
            }
            self.link_was_up = up;
        }
    }

    fn energy(&self, now_ns: u64) -> bool {
        self.partner.is_some() || now_ns < self.energy_until
    }

    /// Register 31's speed indication for the resolved mode.
    fn speed_bits(&self) -> u16 {
        match self.resolved() {
            AN_100FD => 0b110,
            AN_100 => 0b010,
            AN_10FD => 0b101,
            AN_10 => 0b001,
            _ => 0,
        }
    }
}

impl Clause22 for Lan8710 {
    fn address(&self) -> u8 {
        (self.smr & 31) as u8
    }

    fn responds(&self) -> bool {
        !self.in_reset
    }

    fn read(&mut self, now_ns: u64, reg: u8) -> u16 {
        let up = self.link_up();
        match reg {
            BMCR => self.bmcr,
            BMSR => {
                let link = up && !self.link_dropped;
                self.link_dropped = false;
                BMSR_FIXED | if link { BMSR_LINK } else { 0 } | if up { BMSR_ANDONE } else { 0 }
            }
            PHYID1 => ID1,
            PHYID2 => ID2,
            ANAR => self.anar,
            ANLPAR => match (up, self.partner) {
                // Acknowledge: its code word was received.
                (true, Some(p)) => p | 1 << 14,
                _ => 0,
            },
            ANER => up as u16,
            7..=15 => 0xffff,
            MCSR => {
                let e = if self.energy(now_ns) { MCSR_ENERGYON } else { 0 };
                self.mcsr & !MCSR_ENERGYON | e
            }
            SMR => self.smr,
            SECR => 0,
            CSIR => self.csir,
            ISR => core::mem::take(&mut self.isr),
            IMR => self.imr,
            PSCSR => {
                let done = if up { PSCSR_AUTODONE } else { 0 };
                self.pscsr | done | self.speed_bits() << 2
            }
            _ => 0,
        }
    }

    fn write(&mut self, _now_ns: u64, reg: u8, value: u16) {
        match reg {
            BMCR => {
                if value & BMCR_RESET != 0 {
                    self.soft_reset();
                } else {
                    // Restart auto-negotiation completes at once here, so
                    // the bit is never seen set.
                    self.bmcr = value & BMCR_RW;
                }
            }
            ANAR => self.anar = value & ANAR_RW,
            MCSR => self.mcsr = self.mcsr & !MCSR_RW | value & MCSR_RW,
            SMR => self.smr = value & SMR_RW,
            CSIR => self.csir = value & CSIR_RW,
            IMR => self.imr = value & IMR_RW,
            PSCSR => self.pscsr = value & PSCSR_RW,
            _ => {}
        }
        self.note_link();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::smi::station::{read, write};

    #[test]
    fn identifies_itself_as_a_lan8710a() {
        let mut p = Lan8710::phy(Straps::default());
        assert_eq!(read(&mut p, 0, PHYID1), 0x0007);
        assert_eq!(read(&mut p, 0, PHYID2) & 0xfff0, 0xc0f0, "OUI bits and model 0x0f");
        assert_eq!(read(&mut p, 0, 9), 0xffff, "unsupported register");
    }

    #[test]
    fn the_ic9700_bring_up_leaves_the_link_down_with_no_cable() {
        // 9700E150's sequence: power down at boot, then nRST, MODE 111 and
        // PHYAD 0 into register 18, a soft reset, and auto-negotiation on.
        let mut p = Lan8710::phy(Straps::default());
        write(&mut p, 0, BMCR, 0);
        write(&mut p, 0, BMCR, BMCR_PDOWN);
        assert_eq!(read(&mut p, 0, BMCR), BMCR_PDOWN);
        p.regs.set_reset(1_000, true);
        assert_eq!(read(&mut p, 0, BMSR), 0xffff, "deaf in reset");
        p.regs.set_reset(101_000, false);
        write(&mut p, 0, SMR, 0x00e0);
        write(&mut p, 0, BMCR, BMCR_RESET);
        assert_eq!(read(&mut p, 0, BMCR), 0x3100, "MODE 111 defaults, reset done");
        write(&mut p, 0, BMCR, 0x1200);
        assert_eq!(read(&mut p, 0, BMCR), 0x1000, "restart self-clears");
        assert_eq!(read(&mut p, 0, ANAR), 0x01e1);
        for _ in 0..3 {
            assert_eq!(read(&mut p, 0, BMSR), 0x7809, "link down, not negotiated");
        }
        assert_eq!(read(&mut p, 0, ANLPAR), 0);
        assert_eq!(read(&mut p, 0, PSCSR) & PSCSR_AUTODONE, 0);
    }

    #[test]
    fn energy_detect_lapses_256_ms_after_reset() {
        let mut r = Lan8710::new(Straps::default());
        r.set_reset(0, true);
        r.set_reset(1_000_000, false);
        assert_ne!(r.read(200_000_000, MCSR) & MCSR_ENERGYON, 0);
        assert_eq!(r.read(300_000_000, MCSR) & MCSR_ENERGYON, 0);
    }

    #[test]
    fn a_partner_brings_the_link_up_and_a_drop_latches() {
        let mut r = Lan8710::new(Straps::default());
        r.set_partner(Some(AN_100FD | AN_100 | AN_10FD | AN_10 | SELECTOR_8023));
        assert!(r.link_up());
        assert_eq!(r.read(0, BMSR), 0x7809 | BMSR_LINK | BMSR_ANDONE);
        assert_eq!(r.read(0, ANLPAR) & 0x01e0, 0x01e0);
        assert_eq!(r.read(0, PSCSR) >> 2 & 7, 0b110, "100BASE-TX full duplex");
        r.set_partner(None);
        r.set_partner(Some(AN_10 | SELECTOR_8023));
        assert_eq!(r.read(0, BMSR) & BMSR_LINK, 0, "the drop is seen once");
        assert_ne!(r.read(0, BMSR) & BMSR_LINK, 0);
        assert_eq!(r.read(0, PSCSR) >> 2 & 7, 0b001, "10BASE-T half duplex");
        assert_eq!(r.read(0, ISR), ISR_ENERGYON | ISR_ANDONE | ISR_LINKDOWN);
        assert_eq!(r.read(0, ISR), 0, "cleared by reading");
    }

    #[test]
    fn powered_down_there_is_no_link() {
        let mut r = Lan8710::new(Straps::default());
        r.set_partner(Some(AN_100FD | SELECTOR_8023));
        r.write(0, BMCR, BMCR_PDOWN);
        assert_eq!(r.read(0, BMSR) & BMSR_LINK, 0);
    }

    #[test]
    fn register_18_moves_the_address_and_survives_a_soft_reset() {
        let mut p = Lan8710::phy(Straps { mode: 0b111, phyad: 1 });
        assert_eq!(read(&mut p, 0, PHYID1), 0xffff, "strapped to 1");
        write(&mut p, 1, SMR, 0x00e5);
        assert_eq!(read(&mut p, 5, PHYID1), 0x0007);
        write(&mut p, 5, BMCR, BMCR_RESET);
        assert_eq!(read(&mut p, 5, SMR), 0x00e5);
        p.regs.set_reset(0, true);
        p.regs.set_reset(1, false);
        assert_eq!(read(&mut p, 1, SMR), 0x00e1, "the straps again");
    }
}
