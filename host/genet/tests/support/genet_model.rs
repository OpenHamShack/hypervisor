// A model of the GENET v5 MAC and a clause 22 PHY behind it, written from
// the register description the driver uses (if_genetreg.h's layout,
// IEEE 802.3 22.2.4 and 40.5) rather than from the driver: what a write
// does, what a read returns, and what the DMA engines do with the rings.
//
// What it holds the driver to, so a driver that skips a step fails:
// - MDIO: a command does nothing until START_BUSY is written; BUSY stays
//   set for a few reads; an address with no PHY reads back failed.
// - Transmit: only with queue 16 enabled in the ring config, the engine
//   on, the queue's ring enabled, the MAC's transmitter on and the RGMII
//   block told the link is up; a descriptor must be SOP|EOP with a length
//   and carry the CRC flag; its buffer must have been cleaned (the cache
//   model below) since the CPU last wrote it; and a frame sent with the
//   MAC's speed field not matching the PHY's negotiated speed is garbled
//   on the wire - counted, not delivered.
// - Receive: only with the engine, ring and receiver on; a frame must
//   pass the perfect filter (or promiscuous mode); a full ring drops; the
//   frame is written after a 2-byte pad when RBUF_ALIGN_2B is set, and a
//   frame longer than a buffer is spread over several descriptors (SOP on
//   the first, EOP on the last).
// - Caches: the model keeps a "line in cache" set. A buffer the MAC wrote
//   that the driver reads without invalidating first is caught when the
//   consumer index passes it (the driver must invalidate between the
//   MAC's write and handing the descriptor back).
//
// The buffers are the driver's own memory, read and written through the
// addresses in the descriptors, as the MAC's DMA does.

use genet::{self, bit, mii, reg, Bus, Clock, Dma};
use std::cell::{Cell, RefCell};
use std::collections::HashMap;

pub const BASE: usize = genet::BASE;
pub const MAC: [u8; 6] = [0xdc, 0xa6, 0x32, 0x01, 0x02, 0x03];

/// What the far end of the cable can do.
#[derive(Clone, Copy, Debug)]
pub struct Partner {
    pub fd1000: bool,
    pub fd100: bool,
    pub hd100: bool,
    pub fd10: bool,
}

impl Partner {
    pub const GIGABIT: Partner = Partner { fd1000: true, fd100: true, hd100: true, fd10: true };
    pub const FAST: Partner = Partner { fd1000: false, fd100: true, hd100: true, fd10: true };
    pub const HALF_ONLY: Partner = Partner { fd1000: false, fd100: false, hd100: true, fd10: false };
}

pub struct Phy {
    pub addr: u8,
    pub id: u32,
    pub bmcr: u16,
    pub anar: u16,
    pub gbcr: u16,
    pub partner: Option<Partner>,
    /// BMSR's link bit latches low: cleared by a link loss, set again only
    /// by a read while the link is up.
    pub link_latched_low: bool,
    /// A restart on an attached cable takes several status reads. Tests
    /// can set this to zero to model AN finishing between driver polls.
    pub an_down_reads: u8,
    pub an_restarts: u32,
    pub resets: u32,
    pub writes: Vec<(u8, u16)>,
}

impl Phy {
    fn negotiated(&self) -> Option<(u16, bool)> {
        let p = self.partner?;
        if self.bmcr & mii::BMCR_AN_ENABLE == 0 || self.bmcr & mii::BMCR_POWER_DOWN != 0 || self.an_restarts == 0 {
            return None;
        }
        if self.gbcr & mii::GBCR_1000_FD != 0 && p.fd1000 {
            return Some((1000, true));
        }
        if self.anar & mii::ANAR_100_FD != 0 && p.fd100 {
            return Some((100, true));
        }
        if self.anar & mii::ANAR_100_HD != 0 && p.hd100 {
            return Some((100, false));
        }
        if self.anar & mii::ANAR_10_FD != 0 && p.fd10 {
            return Some((10, true));
        }
        None
    }
    fn anlpar(&self) -> u16 {
        let Some(p) = self.partner else { return 0 };
        let mut v = mii::ANAR_SELECTOR_8023;
        if p.fd100 { v |= mii::ANAR_100_FD }
        if p.hd100 { v |= mii::ANAR_100_HD }
        if p.fd10 { v |= mii::ANAR_10_FD }
        v
    }
    fn read(&mut self, r: u8) -> u16 {
        match r {
            mii::BMCR => self.bmcr,
            mii::BMSR => {
                let up = self.negotiated().is_some() && self.an_down_reads == 0;
                self.an_down_reads = self.an_down_reads.saturating_sub(1);
                // 10/100/1000-capable, extended status, AN capable.
                let mut v = 0x7949 | 0x0100;
                if up && !self.link_latched_low {
                    v |= mii::BMSR_LINK;
                }
                if up {
                    v |= mii::BMSR_AN_COMPLETE;
                }
                self.link_latched_low = !up;
                v
            }
            mii::PHYID1 => (self.id >> 16) as u16,
            mii::PHYID2 => self.id as u16,
            mii::ANAR => self.anar,
            mii::ANLPAR => self.anlpar(),
            mii::GBCR => self.gbcr,
            mii::GBSR => match self.partner {
                Some(p) if p.fd1000 => mii::GBSR_LP_1000_FD,
                _ => 0,
            },
            _ => 0,
        }
    }
    fn write(&mut self, r: u8, v: u16) {
        self.writes.push((r, v));
        match r {
            mii::BMCR => {
                if v & 0x8000 != 0 {
                    self.resets += 1;
                }
                if v & mii::BMCR_RESTART_AN != 0 {
                    self.an_restarts += 1;
                    if self.partner.is_some() {
                        self.link_latched_low = true;
                        self.an_down_reads = 4;
                    }
                }
                self.bmcr = v & !(0x8000 | mii::BMCR_RESTART_AN);
            }
            mii::ANAR => self.anar = v,
            mii::GBCR => self.gbcr = v,
            _ => {}
        }
    }
}

pub struct State {
    pub regs: HashMap<usize, u32>,
    pub phy: Phy,
    /// Reads of MDIO_CMD left before BUSY clears.
    mdio_busy: u32,
    pub mdio_ops: u32,
    /// Frames that left the port, without the FCS.
    pub wire: Vec<Vec<u8>>,
    pub garbled: u32,
    /// Hold transmit completions (the consumer index does not move).
    pub tx_hold: bool,
    pub tx_cons: u16,
    pub rx_prod: u16,
    pub rx_dropped_full: u32,
    pub rx_filtered: u32,
    /// Cache lines (64-byte) the CPU may hold a stale copy of, and lines
    /// written by the CPU and not cleaned since.
    pub stale: std::collections::HashSet<usize>,
    pub dirty: std::collections::HashSet<usize>,
    /// Lines the MAC wrote that the driver read (copied out) while stale.
    pub stale_reads: u32,
    pub log: Vec<&'static str>,
}

pub struct Fake {
    pub st: RefCell<State>,
    now: Cell<u64>,
}

const LINE: usize = 64;
fn lines(addr: usize, len: usize) -> impl Iterator<Item = usize> {
    let first = addr / LINE;
    let last = (addr + len.max(1) - 1) / LINE;
    first..=last
}

impl Fake {
    pub fn new() -> Self {
        Self::with_phy_at(1)
    }

    pub fn with_phy_at(addr: u8) -> Self {
        let mut regs = HashMap::new();
        // GENET 5.0 (major field 6), as if_genet.c's attach expects.
        regs.insert(reg::SYS_REV_CTRL, 6 << 24);
        // As the firmware might leave it: flush bit set, ID mode disabled.
        regs.insert(reg::SYS_RBUF_FLUSH_CTRL, bit::RBUF_FLUSH_RESET);
        regs.insert(reg::EXT_RGMII_OOB_CTRL, bit::OOB_DISABLE | bit::OOB_ID_MODE_DISABLE);
        Self {
            st: RefCell::new(State {
                regs,
                phy: Phy {
                    addr,
                    id: 0x600d_84a2,
                    bmcr: mii::BMCR_POWER_DOWN,
                    anar: mii::ANAR_SELECTOR_8023 | 0x01e0,
                    gbcr: 0x0300,
                    partner: None,
                    link_latched_low: true,
                    an_down_reads: 0,
                    an_restarts: 0,
                    resets: 0,
                    writes: vec![],
                },
                mdio_busy: 0,
                mdio_ops: 0,
                wire: vec![],
                garbled: 0,
                tx_hold: false,
                tx_cons: 0,
                rx_prod: 0,
                rx_dropped_full: 0,
                rx_filtered: 0,
                stale: Default::default(),
                dirty: Default::default(),
                stale_reads: 0,
                log: vec![],
            }),
            now: Cell::new(0),
        }
    }

    pub fn reg(&self, off: usize) -> u32 {
        *self.st.borrow().regs.get(&off).unwrap_or(&0)
    }

    pub fn plug(&self, p: Partner) {
        self.st.borrow_mut().phy.partner = Some(p);
    }
    pub fn unplug(&self) {
        let mut s = self.st.borrow_mut();
        s.phy.partner = None;
        s.phy.link_latched_low = true;
    }

    fn rx_running(s: &State) -> bool {
        let r = |o| *s.regs.get(&o).unwrap_or(&0);
        r(reg::UMAC_CMD) & bit::CMD_RXEN != 0
            && r(reg::RX_DMA_CTRL) & (bit::DMA_EN | bit::dma_ring_en(genet::QUEUE)) == bit::DMA_EN | bit::dma_ring_en(genet::QUEUE)
            && r(reg::RX_DMA_RING_CFG) & (1 << genet::QUEUE) != 0
    }

    fn passes_filter(s: &State, dst: &[u8]) -> bool {
        let r = |o| *s.regs.get(&o).unwrap_or(&0);
        if r(reg::UMAC_CMD) & bit::CMD_PROMISC != 0 {
            return true;
        }
        let ctrl = r(reg::UMAC_MDF_CTRL);
        (0..bit::MDF_FILTERS).any(|n| {
            if ctrl & (1 << (bit::MDF_FILTERS - 1 - n)) == 0 {
                return false;
            }
            let a0 = r(reg::mdf_addr0(n));
            let a1 = r(reg::mdf_addr1(n));
            let ea = [(a0 >> 8) as u8, a0 as u8, (a1 >> 24) as u8, (a1 >> 16) as u8, (a1 >> 8) as u8, a1 as u8];
            ea == dst[..6]
        })
    }

    /// A frame (no FCS) arrives at the port. Returns whether the MAC took it.
    pub fn deliver(&self, frame: &[u8]) -> bool {
        let mut s = self.st.borrow_mut();
        if s.phy.negotiated().is_none() || !Self::rx_running(&s) {
            return false;
        }
        if !Self::passes_filter(&s, frame) {
            s.rx_filtered += 1;
            return false;
        }
        let r = |s: &State, o| *s.regs.get(&o).unwrap_or(&0);
        let q = reg::rx_ring(genet::QUEUE);
        let bufsize = (r(&s, q + reg::RX_BUF_SIZE) & 0xffff) as usize;
        let ring = (r(&s, q + reg::RX_BUF_SIZE) >> 16) as usize;
        assert_eq!(ring, genet::RING, "ring size as configured");
        assert_eq!(r(&s, q + reg::RX_END_LO) as usize, ring * 3 - 1, "ring end in words");
        let pad = if r(&s, reg::RBUF_CTRL) & bit::RBUF_ALIGN_2B != 0 { 2 } else { 0 };
        let mut data = vec![0u8; pad];
        data.extend_from_slice(frame);
        let pieces: Vec<&[u8]> = data.chunks(bufsize).collect();
        let cons = r(&s, q + reg::RX_CONS_INDEX) as u16;
        if (s.rx_prod.wrapping_sub(cons) as usize) + pieces.len() > ring {
            s.rx_dropped_full += 1;
            return false;
        }
        let n = pieces.len();
        for (k, piece) in pieces.into_iter().enumerate() {
            let i = s.rx_prod as usize % ring;
            let d = reg::rx_desc(i);
            let addr = (r(&s, d + reg::DESC_ADDR_LO) as u64 | (r(&s, d + reg::DESC_ADDR_HI) as u64) << 32) as usize;
            assert_ne!(addr, 0, "receive descriptor {i} has no buffer");
            unsafe { std::ptr::copy_nonoverlapping(piece.as_ptr(), addr as *mut u8, piece.len()) };
            for l in lines(addr, piece.len()) {
                // A dirty line the CPU later writes back would clobber
                // this; the driver must have cleaned the buffer.
                assert!(!s.dirty.contains(&l), "MAC wrote over a dirty cache line at {:#x}", l * LINE);
                s.stale.insert(l);
            }
            let mut status = (piece.len() as u32) << bit::DESC_LEN_SHIFT;
            if k == 0 {
                status |= bit::DESC_SOP;
            }
            if k == n - 1 {
                status |= bit::DESC_EOP;
            }
            s.regs.insert(d + reg::DESC_STATUS, status);
            s.rx_prod = s.rx_prod.wrapping_add(1);
        }
        let p = s.rx_prod as u32;
        s.regs.insert(q + reg::RX_PROD_INDEX, p);
        true
    }

    /// The MAC sends what the producer index offers.
    fn transmit(&self, s: &mut State) {
        let r = |s: &State, o| *s.regs.get(&o).unwrap_or(&0);
        let running = r(s, reg::UMAC_CMD) & bit::CMD_TXEN != 0
            && r(s, reg::TX_DMA_CTRL) & (bit::DMA_EN | bit::dma_ring_en(genet::QUEUE)) == bit::DMA_EN | bit::dma_ring_en(genet::QUEUE)
            && r(s, reg::TX_DMA_RING_CFG) & (1 << genet::QUEUE) != 0;
        if !running || s.tx_hold {
            return;
        }
        let q = reg::tx_ring(genet::QUEUE);
        let ring = (r(s, q + reg::TX_BUF_SIZE) >> 16) as usize;
        assert_eq!(ring, genet::RING);
        assert_eq!(r(s, q + reg::TX_END_LO) as usize, ring * 3 - 1, "ring end in words");
        let prod = r(s, q + reg::TX_PROD_INDEX) as u16;
        while s.tx_cons != prod {
            let i = s.tx_cons as usize % ring;
            let d = reg::tx_desc(i);
            let status = r(s, d + reg::DESC_STATUS);
            assert_eq!(status & (bit::DESC_SOP | bit::DESC_EOP), bit::DESC_SOP | bit::DESC_EOP, "one descriptor per frame");
            assert_ne!(status & bit::TX_DESC_CRC, 0, "the MAC must append the FCS");
            let len = ((status >> bit::DESC_LEN_SHIFT) & 0x7ff) as usize;
            let addr = (r(s, d + reg::DESC_ADDR_LO) as u64 | (r(s, d + reg::DESC_ADDR_HI) as u64) << 32) as usize;
            for l in lines(addr, len) {
                assert!(!s.dirty.contains(&l), "MAC read a line not cleaned since the CPU wrote it ({:#x})", l * LINE);
            }
            let frame = unsafe { std::slice::from_raw_parts(addr as *const u8, len) }.to_vec();
            let oob = r(s, reg::EXT_RGMII_OOB_CTRL);
            let speed = match (r(s, reg::UMAC_CMD) & bit::CMD_SPEED_MASK) >> bit::CMD_SPEED_SHIFT {
                2 => 1000,
                1 => 100,
                _ => 10,
            };
            let ok = s.phy.negotiated().is_some_and(|(m, _)| m == speed)
                && oob & bit::OOB_RGMII_LINK != 0
                && oob & bit::OOB_RGMII_MODE_EN != 0
                && oob & bit::OOB_DISABLE == 0;
            // The buffer is free again, and the driver will copy the next
            // frame into it through the cache: from the model's side its
            // lines are dirty until the driver cleans them, so a send that
            // skips the clean is caught at the next transmit from it.
            for l in lines(addr, len) {
                s.dirty.insert(l);
            }
            if ok {
                s.wire.push(frame);
            } else {
                s.garbled += 1;
            }
            s.tx_cons = s.tx_cons.wrapping_add(1);
        }
        let c = s.tx_cons as u32;
        s.regs.insert(q + reg::TX_CONS_INDEX, c);
    }

    /// Let held transmit completions go.
    pub fn release_tx(&self) {
        let mut s = self.st.borrow_mut();
        s.tx_hold = false;
        self.transmit(&mut s);
    }

    /// The driver has written into a buffer through the CPU (the model's
    /// view of a store: called by the test's Dma wrapper, see `Watched`).
    pub fn cpu_wrote(&self, addr: usize, len: usize) {
        let mut s = self.st.borrow_mut();
        for l in lines(addr, len) {
            s.dirty.insert(l);
        }
    }
}

impl Bus for Fake {
    fn read(&self, addr: usize) -> u32 {
        let off = addr.checked_sub(BASE).expect("below the GENET block");
        assert!(off < 0x10000, "outside the GENET block: {addr:#x}");
        let mut s = self.st.borrow_mut();
        if off == reg::MDIO_CMD && s.mdio_busy > 0 {
            s.mdio_busy -= 1;
            let v = *s.regs.get(&off).unwrap_or(&0);
            if s.mdio_busy == 0 {
                // The operation completes now.
                let phy = ((v >> bit::MDIO_ADDR_SHIFT) & 31) as u8;
                let r = ((v >> bit::MDIO_REG_SHIFT) & 31) as u8;
                let mut out = v & !bit::MDIO_START_BUSY;
                if phy != s.phy.addr {
                    out = (out & !0xffff) | bit::MDIO_READ_FAILED | 0xffff;
                } else if v & bit::MDIO_READ != 0 {
                    let val = s.phy.read(r);
                    out = (out & !0xffff & !bit::MDIO_READ_FAILED) | val as u32;
                } else if v & bit::MDIO_WRITE != 0 {
                    s.phy.write(r, v as u16);
                }
                s.regs.insert(off, out);
                return out;
            }
            return v;
        }
        *s.regs.get(&off).unwrap_or(&0)
    }

    fn write(&self, addr: usize, value: u32) {
        let off = addr.checked_sub(BASE).expect("below the GENET block");
        assert!(off < 0x10000, "outside the GENET block: {addr:#x}");
        let mut s = self.st.borrow_mut();
        match off {
            reg::SYS_REV_CTRL => panic!("write to the revision register"),
            reg::MDIO_CMD => {
                assert_eq!(s.mdio_busy, 0, "MDIO command written while one is in progress");
                if value & bit::MDIO_START_BUSY != 0 {
                    assert_ne!(value & (bit::MDIO_READ | bit::MDIO_WRITE), 0, "START_BUSY with no operation");
                    s.mdio_busy = 3;
                    s.mdio_ops += 1;
                }
                s.regs.insert(off, value);
            }
            reg::INTRL2_CPU_CLEAR => {
                let v = s.regs.get(&reg::INTRL2_CPU_STAT).copied().unwrap_or(0) & !value;
                s.regs.insert(reg::INTRL2_CPU_STAT, v);
            }
            reg::UMAC_CMD => {
                if value & bit::CMD_SW_RESET != 0 {
                    s.log.push("umac reset");
                }
                s.regs.insert(off, value);
            }
            o if o == reg::rx_ring(genet::QUEUE) + reg::RX_CONS_INDEX => {
                // Every descriptor handed back must have been invalidated
                // since the MAC wrote it, or what the driver copied out
                // may have been a stale cached line.
                let old = s.regs.get(&o).copied().unwrap_or(0) as u16;
                let new = value as u16;
                let mut k = old;
                while k != new {
                    let i = k as usize % genet::RING;
                    let d = reg::rx_desc(i);
                    let word = |o: usize| s.regs.get(&(d + o)).copied().unwrap_or(0) as u64;
                    let addr = (word(reg::DESC_ADDR_LO) | word(reg::DESC_ADDR_HI) << 32) as usize;
                    let len = ((s.regs.get(&(d + reg::DESC_STATUS)).copied().unwrap_or(0) >> 16) & 0xfff) as usize;
                    let whole = s.regs.get(&(d + reg::DESC_STATUS)).copied().unwrap_or(0) & (bit::DESC_SOP | bit::DESC_EOP) == bit::DESC_SOP | bit::DESC_EOP;
                    if whole && lines(addr, len).any(|l| s.stale.contains(&l)) {
                        s.stale_reads += 1;
                    }
                    k = k.wrapping_add(1);
                }
                s.regs.insert(o, value);
            }
            o if o == reg::tx_ring(genet::QUEUE) + reg::TX_PROD_INDEX => {
                s.regs.insert(o, value);
                self.transmit(&mut s);
            }
            o if o == reg::tx_ring(genet::QUEUE) + reg::TX_CONS_INDEX => {
                s.tx_cons = value as u16;
                s.regs.insert(o, value);
            }
            o if o == reg::rx_ring(genet::QUEUE) + reg::RX_PROD_INDEX => {
                s.rx_prod = value as u16;
                s.regs.insert(o, value);
            }
            _ => {
                s.regs.insert(off, value);
            }
        }
    }
}

impl Clock for Fake {
    fn micros(&self) -> u64 {
        let t = self.now.get() + 1;
        self.now.set(t);
        t
    }
}

impl Dma for Fake {
    fn clean(&self, addr: usize, len: usize) {
        let mut s = self.st.borrow_mut();
        for l in lines(addr, len) {
            s.dirty.remove(&l);
        }
    }
    fn invalidate(&self, addr: usize, len: usize) {
        let mut s = self.st.borrow_mut();
        for l in lines(addr, len) {
            // Invalidating a dirty line loses the CPU's write: on the
            // board `dc ivac` may discard it. The driver never should.
            assert!(!s.dirty.contains(&l), "invalidate of a dirty line at {:#x}", l * LINE);
            s.stale.remove(&l);
        }
    }
}

/// The driver's buffers, boxed and zeroed (1 MB: not on the stack).
pub fn memory() -> Box<genet::Memory> {
    unsafe { Box::<genet::Memory>::new_zeroed().assume_init() }
}

/// The CPU's stores into the buffers are invisible to the model, so the
/// tests mark the whole block dirty once (the .bss zeroing) - after that
/// the driver must clean every receive buffer before the MAC writes one -
/// and, for transmit, the model checks the lines a frame occupies were
/// cleaned after `send`'s copy by marking them dirty around each send.
pub fn zeroed_through_cache(fake: &Fake, mem: &genet::Memory) {
    fake.cpu_wrote(mem as *const _ as usize, std::mem::size_of::<genet::Memory>());
}
