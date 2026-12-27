//! The PCIe root complex driver against a model of the block written from
//! the two drivers `pcie.rs` cites: the bridge comes out of reset only in
//! the order they use (bridge reset released, SerDes powered, PERST#
//! released last), the link trains only after that and only once the
//! inbound window exists, config space of a function behind the port is
//! reachable only through the index/data window and only with the link
//! up, and bus 0 beyond the root port is never to be touched at all.
//! Behind the port, a model of the VL805's config header: its ID, a
//! 64-bit memory BAR of 4 KB that answers the all-ones probe, and the
//! firmware register.

use vl805::{Bus, Clock};
use vl805::pcie::{self, Bdf, cfg};
use std::cell::{Cell, RefCell};
use std::collections::HashMap;

struct Model {
    regs: HashMap<usize, u32>,
    /// The VL805's config space, by register offset.
    vl805: HashMap<usize, u32>,
    bar0_size: u32,
    link_up: bool,
    /// Polls of PCIE_STATUS before the link reports up.
    train_polls: u32,
    trains: bool,
    writes: Vec<(usize, u32)>,
    index_writes: Vec<u32>,
}

struct Fake {
    m: RefCell<Model>,
    now: Cell<u64>,
}

impl Clock for Fake {
    fn micros(&self) -> u64 {
        self.now.set(self.now.get() + 200);
        self.now.get()
    }
}

const RC_ID: u32 = 0x2711_14E4;

impl Fake {
    fn new() -> Fake {
        let mut regs = HashMap::new();
        // Out of reset: bridge reset asserted, PERST# asserted, SerDes
        // in power-down, link down, root port an endpoint by class.
        regs.insert(pcie::RGR1_SW_INIT_1, pcie::SW_INIT | pcie::SW_PERST);
        regs.insert(pcie::HARD_DEBUG, pcie::SERDES_IDDQ);
        regs.insert(pcie::REVISION, 0x0304);
        regs.insert(pcie::PCIE_STATUS, pcie::STATUS_RC_MODE);
        regs.insert(pcie::RC_CFG_PRIV1_ID_VAL3, 0x0b_80_00);
        regs.insert(pcie::RC_CFG_VENDOR_SPECIFIC_REG1, 0xC);
        regs.insert(pcie::MISC_CTRL, 0);
        regs.insert(cfg::ID, RC_ID);
        regs.insert(cfg::COMMAND, 0);
        regs.insert(cfg::BUS_NUMBERS, 0x0000_0000);
        regs.insert(cfg::MEMORY_WINDOW, 0x0000_fff0);
        let mut vl805 = HashMap::new();
        vl805.insert(cfg::ID, pcie::VL805_ID);
        vl805.insert(cfg::COMMAND, 0x0010_0000);
        vl805.insert(cfg::CLASS, 0x0c03_3001);
        vl805.insert(cfg::BAR0, 0x4);
        vl805.insert(cfg::BAR1, 0);
        vl805.insert(pcie::VL805_FIRMWARE_REG, 0);
        Fake {
            m: RefCell::new(Model { regs, vl805, bar0_size: 0x1000, link_up: false, train_polls: 5, trains: true, writes: vec![], index_writes: vec![] }),
            now: Cell::new(0),
        }
    }
}

impl Bus for Fake {
    fn read(&self, addr: usize) -> u32 {
        let mut m = self.m.borrow_mut();
        assert!((pcie::BASE..pcie::BASE + 0x1_0000).contains(&addr), "{addr:#x}");
        let off = addr - pcie::BASE;
        if off == pcie::PCIE_STATUS {
            let mut v = m.regs[&pcie::PCIE_STATUS];
            let r = m.regs[&pcie::RGR1_SW_INIT_1];
            let hd = m.regs[&pcie::HARD_DEBUG];
            let inbound = m.regs.get(&pcie::RC_BAR2_CONFIG_LO).copied().unwrap_or(0) != 0;
            if r & (pcie::SW_INIT | pcie::SW_PERST) == 0 && hd & pcie::SERDES_IDDQ == 0 && inbound && m.trains {
                if m.train_polls > 0 {
                    m.train_polls -= 1;
                } else {
                    m.link_up = true;
                }
            }
            if m.link_up {
                v |= pcie::STATUS_LINK_UP;
            }
            return v;
        }
        if off == pcie::RC_CFG_PCIE_LINK_STATUS {
            return if m.link_up { (1 | 1 << 4) << 16 } else { 0 };
        }
        if (pcie::EXT_CFG_DATA..pcie::EXT_CFG_DATA + 4096).contains(&off) {
            assert!(m.link_up, "config read behind the port with the link down");
            let index = *m.index_writes.last().expect("EXT_CFG_INDEX before EXT_CFG_DATA");
            if index != Bdf::VL805.index() {
                return 0xffff_ffff;
            }
            let reg = off - pcie::EXT_CFG_DATA;
            if reg == cfg::BAR0 && m.vl805[&cfg::BAR0] & !0xf == 0xffff_fff0 {
                return !(m.bar0_size - 1) | 0x4;
            }
            return m.vl805.get(&reg).copied().unwrap_or(0);
        }
        m.regs.get(&off).copied().unwrap_or(0)
    }

    fn write(&self, addr: usize, v: u32) {
        let mut m = self.m.borrow_mut();
        let off = addr - pcie::BASE;
        m.writes.push((off, v));
        if off == pcie::EXT_CFG_INDEX {
            assert!((v >> 20) & 0xff != 0 || (v >> 15) & 0x1f == 0, "bus 0 beyond device 0 must never be indexed: {v:#x}");
            m.index_writes.push(v);
            return;
        }
        if (pcie::EXT_CFG_DATA..pcie::EXT_CFG_DATA + 4096).contains(&off) {
            assert!(m.link_up);
            let index = *m.index_writes.last().unwrap();
            if index != Bdf::VL805.index() {
                return;
            }
            let reg = off - pcie::EXT_CFG_DATA;
            let v = if reg == cfg::BAR0 { (v & !0xf) | 0x4 } else { v };
            m.vl805.insert(reg, v);
            return;
        }
        if off == pcie::RGR1_SW_INIT_1 && v & pcie::SW_INIT != 0 {
            m.link_up = false;
            m.train_polls = 5;
        }
        m.regs.insert(off, v);
    }
}

#[test]
fn bring_up_resets_opens_the_windows_and_waits_for_the_link() {
    let f = Fake::new();
    let link = pcie::bring_up(&f, &f).unwrap();
    assert_eq!(link.revision, 0x0304);
    assert_eq!(link.speed, 1, "2.5 GT/s");
    assert_eq!(link.width, 1);
    assert_eq!(link.status & (pcie::STATUS_LINK_UP | pcie::STATUS_RC_MODE), pcie::STATUS_LINK_UP | pcie::STATUS_RC_MODE);
    let m = f.m.borrow();
    let pos = |pred: &dyn Fn(&(usize, u32)) -> bool| m.writes.iter().position(pred).expect("a write");
    // Order: bridge reset with PERST#, reset released, SerDes on,
    // inbound and outbound windows, PERST# released.
    let reset = pos(&|w| w.0 == pcie::RGR1_SW_INIT_1 && w.1 & (pcie::SW_INIT | pcie::SW_PERST) == (pcie::SW_INIT | pcie::SW_PERST));
    let released = pos(&|w| w.0 == pcie::RGR1_SW_INIT_1 && w.1 & pcie::SW_INIT == 0 && w.1 & pcie::SW_PERST != 0);
    let serdes = pos(&|w| w.0 == pcie::HARD_DEBUG && w.1 & pcie::SERDES_IDDQ == 0);
    let inbound = pos(&|w| w.0 == pcie::RC_BAR2_CONFIG_LO);
    let outbound = pos(&|w| w.0 == pcie::CPU_2_PCIE_MEM_WIN0_BASE_LIMIT);
    let perst = pos(&|w| w.0 == pcie::RGR1_SW_INIT_1 && w.1 & pcie::SW_PERST == 0);
    assert!(reset < released && released < serdes && serdes < inbound && inbound < perst && outbound < perst);
    // The windows' values.
    assert_eq!(m.regs[&pcie::RC_BAR2_CONFIG_LO], 0x11, "4 GB: log2 - 15");
    assert_eq!(m.regs[&pcie::RC_BAR2_CONFIG_HI], 0);
    let mc = m.regs[&pcie::MISC_CTRL];
    assert_eq!(mc >> 27, 0x11, "SCB0 size");
    assert_ne!(mc & pcie::SCB_ACCESS_EN, 0);
    assert_ne!(mc & pcie::CFG_READ_UR_MODE, 0);
    assert_eq!(mc & pcie::MAX_BURST_SIZE_MASK, 0, "128-byte bursts");
    assert_eq!(m.regs[&pcie::RC_BAR1_CONFIG_LO], 0);
    assert_eq!(m.regs[&pcie::RC_BAR3_CONFIG_LO], 0);
    assert_eq!(m.regs[&pcie::CPU_2_PCIE_MEM_WIN0_LO], 0xF800_0000);
    assert_eq!(m.regs[&pcie::CPU_2_PCIE_MEM_WIN0_HI], 0);
    assert_eq!(m.regs[&pcie::CPU_2_PCIE_MEM_WIN0_BASE_LIMIT], 0x03F0_0000, "base MB 0, limit MB 63");
    assert_eq!(m.regs[&pcie::CPU_2_PCIE_MEM_WIN0_BASE_HI], 6);
    assert_eq!(m.regs[&pcie::CPU_2_PCIE_MEM_WIN0_LIMIT_HI], 6);
    // After the link: a bridge, little-endian BAR2, CLKREQ debug.
    assert_eq!(m.regs[&pcie::RC_CFG_PRIV1_ID_VAL3] & 0xff_ffff, 0x06_04_00);
    assert_eq!(m.regs[&pcie::RC_CFG_VENDOR_SPECIFIC_REG1] & 0xC, 0);
    assert_ne!(m.regs[&pcie::HARD_DEBUG] & pcie::CLKREQ_DEBUG_ENABLE, 0);
    assert_eq!(m.regs[&pcie::INTR2_CPU_MASK_SET], 0xffff_ffff, "interrupts masked");
}

#[test]
fn a_link_that_never_trains_is_reported_within_the_timeout() {
    let f = Fake::new();
    f.m.borrow_mut().trains = false;
    let t0 = f.now.get();
    assert_eq!(pcie::bring_up(&f, &f), Err("pcie: link did not come up"));
    let waited = f.now.get() - t0;
    let floor = pcie::PERST_HOLD_US + pcie::LINK_TIMEOUT_US;
    assert!(waited >= floor && waited < floor + 50_000, "{waited}");
    assert!(f.m.borrow().writes.iter().all(|w| w.0 != pcie::RC_CFG_PRIV1_ID_VAL3), "nothing after the failure");
}

#[test]
fn enumerate_numbers_the_bus_and_places_the_vl805s_bar() {
    let f = Fake::new();
    pcie::bring_up(&f, &f).unwrap();
    // hv maps the window lower than its physical address (pcie::enumerate).
    let d = pcie::enumerate(&f, 0x4000_0000).unwrap();
    assert_eq!(d.bdf, Bdf::VL805);
    assert_eq!(d.vendor, 0x1106);
    assert_eq!(d.device, 0x3483);
    assert_eq!(d.class, 0x0c0330, "USB xHCI");
    assert_eq!(d.bar_size, 0x1000);
    assert_eq!(d.mmio, 0x4000_0000, "where the caller mapped the window");
    let m = f.m.borrow();
    assert_eq!(m.regs[&cfg::BUS_NUMBERS] & 0xff_ffff, 0x01_01_00, "primary 0, secondary 1, subordinate 1");
    assert_eq!(m.regs[&cfg::MEMORY_WINDOW], 0xFBF0_F800, "the bridge window is the outbound window");
    assert_eq!(m.regs[&cfg::COMMAND] & 0x6, 0x6);
    assert_eq!(m.vl805[&cfg::BAR0], 0xF800_0004, "PCI address, 64-bit memory BAR");
    assert_eq!(m.vl805[&cfg::BAR1], 0);
    assert_eq!(m.vl805[&cfg::COMMAND] & 0x6, 0x6, "memory space and bus master");
    assert!(m.index_writes.iter().all(|&i| i == Bdf::VL805.index()));
}

#[test]
fn bus_zero_beyond_the_root_port_is_never_probed() {
    let f = Fake::new();
    pcie::bring_up(&f, &f).unwrap();
    for bdf in [Bdf { bus: 0, dev: 1, func: 0 }, Bdf { bus: 0, dev: 0, func: 1 }, Bdf { bus: 1, dev: 1, func: 0 }] {
        assert_eq!(pcie::cfg_read(&f, bdf, cfg::ID), 0xffff_ffff, "{bdf:?}");
        pcie::cfg_write(&f, bdf, cfg::COMMAND, 7);
    }
    assert!(f.m.borrow().index_writes.is_empty(), "no function was selected");
    assert_eq!(pcie::cfg_read(&f, Bdf::ROOT, cfg::ID), RC_ID);
}

#[test]
fn firmware_register_distinguishes_loaded_from_not() {
    let f = Fake::new();
    pcie::bring_up(&f, &f).unwrap();
    assert_eq!(pcie::vl805_firmware(&f, Bdf::VL805), None);
    f.m.borrow_mut().vl805.insert(pcie::VL805_FIRMWARE_REG, 0xffff_ffff);
    assert_eq!(pcie::vl805_firmware(&f, Bdf::VL805), None);
    f.m.borrow_mut().vl805.insert(pcie::VL805_FIRMWARE_REG, 0x0001_38a1);
    assert_eq!(pcie::vl805_firmware(&f, Bdf::VL805), Some(0x0001_38a1));
}

#[test]
#[allow(clippy::assertions_on_constants)] // Layout invariants, pinned in a test so a failure names the test.
fn window_and_index_encodings_match_the_references() {
    // FreeBSD encode_cpu_window_low, edk2's two masks.
    assert_eq!(pcie::cpu_window_base_limit(0x6_0000_0000, 64 << 20), 0x03F0_0000);
    assert_eq!(pcie::cpu_window_base_limit(0x6_1000_0000, 1 << 20), 0x1000_1000);
    // bus << 20 | device << 15 | function << 12, as both drivers and the
    // firmware's notify tag have it.
    assert_eq!(Bdf::VL805.index(), 0x10_0000);
    assert_eq!(Bdf { bus: 2, dev: 3, func: 1 }.index(), 2 << 20 | 3 << 15 | 1 << 12);
    // The register block sits in the main peripheral range, below the
    // 0x7E window; the outbound window is in the datasheet's PCIe range.
    assert!(pcie::BASE >= 0xFC00_0000 && pcie::BASE < 0xFE00_0000);
    assert!(pcie::CPU_WINDOW >= 0x6_0000_0000 && pcie::CPU_WINDOW + pcie::WINDOW_SIZE <= 0x8_0000_0000);
}

#[test]
fn hold_in_reset_asserts_perst_and_nothing_else() {
    let f = Fake::new();
    pcie::bring_up(&f, &f).unwrap();
    let before = f.m.borrow().regs[&pcie::RGR1_SW_INIT_1];
    assert_eq!(before & pcie::SW_PERST, 0);
    pcie::hold_in_reset(&f);
    let after = f.m.borrow().regs[&pcie::RGR1_SW_INIT_1];
    assert_eq!(after, before | pcie::SW_PERST);
    // Bringing it up again trains a fresh link.
    assert!(pcie::bring_up(&f, &f).is_ok());
}
