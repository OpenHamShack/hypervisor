//! TEST ONLY (fw_try --test-f9aleave): the hardware state the replacement
//! firmware's card loader leaves at the instant it jumps into a RAM-pushed replacement
//! image, register by register, on hv's UART as `fl:` lines.
//!
//! Why (11 Dec 2026): OHS's hand-over contract is being written as "every
//! owner leaves its hardware the way the f9a loader does", and nobody had
//! that state written down - only f9a's source, which says what it means
//! to do (quiesce: IRQs off, scope off, E-DMAC receive stopped, every DMAC
//! channel stopped, SSIF stopped, VDC5 planes passed through, OSTM0
//! stopped) rather than what the SoC holds afterwards. This reads the
//! SoC's answer.
//!
//! When. f9a's `loader::execute` copies a trampoline to 0x0c7fe000 (just
//! below the format-2 hand-over block, LOAD_TRAMPOLINE = HANDOVER - 0x1000),
//! turns caches and the MMU off, and jumps to it; the trampoline copies the
//! image into place, installs the armed journal, arms the WDT
//! (`ohs_wdt_arm`, inside the trampoline so its bl reaches the relocated
//! copy) and then only moves registers and `bx r3` into the image's entry.
//! So the last trapped access before the new image runs is the trampoline's
//! WTCSR store with TME set, and every register below holds at that store
//! exactly what the image will find at its first instruction - no
//! breakpoint is needed, and none of the probe machinery is touched. The
//! trigger is that store from a PC inside the trampoline page; the card
//! image's own call of ohs_wdt_arm (at its link address, 0x2000xxxx) and
//! the hook's WDT use never match.
//!
//! Without side effects. Every SoC register is read through
//! `rza1::Soc::peek`, which refuses what it cannot give side-effect-free
//! (FIFO data registers, MTU2 TCNT/TSR, the GIC acknowledge) and never
//! arms a read-before-clear or advances a device; board registers through
//! the models' unaudited accessors. A refused register prints its reason.
//! On the Pi 4 the GIC CPU interface is the GIC-400's GICV (hardware), so
//! PMR/CTLR come from a passive read of GICV CTLR/PMR/BPR/RPR/HPPIR and
//! GICH_VMCR/APR/LRs, never GICV_IAR.
//!
//! Lines are queued and drained a few dozen per 50 ms (the Pi's UART
//! capture ring is 64 KiB read once a second), from netlink's service pass.
//!   fl: B n pc cpsr entry r0 r1         a jump seen (n counts them)
//!   fl: V n group name addr value       one register; value is hex
//!   fl: X n group name addr reason      one register refused
//!   fl: E n lines                       end of that jump's snapshot
use super::*;

#[derive(Clone, Copy)]
struct Line { n: u8, group: &'static str, name: &'static str, addr: u32, v: Result<u32, &'static str> }
const Z: Line = Line { n: 0, group: "", name: "", addr: 0, v: Ok(0) };
const OUT: usize = 4096;
static mut LOG: [Line; OUT] = [Z; OUT];
static mut LEN: usize = 0;
static mut DRAIN: usize = 0;
static mut DROPPED: u32 = 0;
static mut JUMPS: u8 = 0;
static mut LAST_DRAIN: u64 = 0;
/// One snapshot is ~1,500 lines; a few chained pushes are plenty.
const MAX_JUMPS: u8 = 2;

/// The trampoline page (f9a c462d54, board_ic9700::memory::LOAD_TRAMPOLINE).
const TRAMPOLINE: core::ops::Range<u32> = 0x0c7f_e000..0x0c7f_f000;

fn push(n: u8, group: &'static str, name: &'static str, addr: u32, v: Result<u32, &'static str>) {
    unsafe {
        if LEN >= OUT { DROPPED += 1; return; }
        (*(&raw mut LOG))[LEN] = Line { n, group, name, addr, v };
        LEN += 1;
    }
}

pub fn install() {
    println!("fl: armed trampoline={:08x}..{:08x} max_jumps={MAX_JUMPS}", TRAMPOLINE.start, TRAMPOLINE.end);
}

/// After every trapped store (mmio_access): the trigger test is a few compares.
pub fn after_write(vm: &mut Vm, f: &Frame, ipa: u32, size: u8, v: u32) {
    // Second trigger (15 Dec 2026, ohs9700 72f7de3 card-boot reproduction): the
    // SD hook's hand-over has no trampoline, so take the snapshot at the first
    // store the card image makes - ohs9700's handover_quiesce() starts with DMAC
    // ch0 CHCTRL = CLREN from its own code (0x20005000 upward); the hook's own
    // DMA stop runs from 0x204xxxxx and stock never CLRENs ch0.
    let card_entry = ipa == rza1::map::DMAC_BASE + 0x28 && size == 4 && v == 2
        && (0x2000_5000..0x2010_0000).contains(&f.pc());
    if !card_entry && (ipa != rza1::map::WDT_BASE || size != 2 || v & 0xff00 != 0xa500 || v & 0x20 == 0
        || !TRAMPOLINE.contains(&f.pc())) {
        return;
    }
    let n = unsafe {
        if JUMPS >= MAX_JUMPS { return; }
        JUMPS += 1;
        JUMPS
    };
    // r3 = the image's entry, r4/r5 = its r0/r1 (the trampoline's
    // convention; moved into place after this call returns).
    println!("fl: B {n} pc={:08x} cpsr={:08x} entry={:08x} r0={:08x} r1={:08x} ns={}",
             f.pc(), f.spsr as u32, f.reg(3), f.reg(4), f.reg(5), guest_ns(vm, now()));
    snapshot(vm, f, n);
}

fn snapshot(vm: &mut Vm, f: &Frame, n: u8) {
    let ctx = Ctx { now_ns: guest_ns(vm, now()) };
    // ICDICTR: how many 32-ID words the distributor has.
    let words = vm.board.soc.peek(&ctx, rza1::map::GIC_DIST_BASE + 4, 4).map_or(20, |t| (t & 31) + 1);
    let vg_model = (vm.board.soc.dev.openvg.busy(), vm.board.soc.dev.openvg.queued());
    let soc = &mut vm.board.soc;
    let mut p = |group: &'static str, name: &'static str, addr: u32, size: u8| {
        push(n, group, name, addr, soc.peek(&ctx, addr, size));
    };

    // CPU (EL1 state as hv holds it while the guest is trapped).
    push(n, "cpu", "CPSR", 0, Ok(f.spsr as u32));
    push(n, "cpu", "CPSR.mode", 0, Ok(f.spsr as u32 & 0x1f));
    push(n, "cpu", "CPSR.I", 0, Ok((f.spsr as u32 >> 7) & 1));
    push(n, "cpu", "CPSR.F", 0, Ok((f.spsr as u32 >> 6) & 1));
    push(n, "cpu", "CPSR.A", 0, Ok((f.spsr as u32 >> 8) & 1));
    push(n, "cpu", "SCTLR", 0, Ok(arch::sctlr_el1() as u32));
    push(n, "cpu", "VBAR", 0, Ok(arch::vbar_el1() as u32));
    push(n, "cpu", "CPACR", 0, Ok(arch::cpacr_el1() as u32));
    push(n, "cpu", "FPEXC", 0, Ok(arch::fpexc32_el2() as u32));
    push(n, "cpu", "DACR", 0, Ok(arch::dacr32_el2() as u32));
    push(n, "cpu", "TTBCR", 0, Ok(arch::tcr_el1() as u32));

    // GIC distributor: every word of enables, pending, active.
    let gd = rza1::map::GIC_DIST_BASE;
    p("gicd", "ICDDCR", gd, 4);
    for w in 0..words { p("gicd", "ICDISER", gd + 0x100 + 4 * w, 4); }
    for w in 0..words { p("gicd", "ICDISPR", gd + 0x200 + 4 * w, 4); }
    for w in 0..words { p("gicd", "ICDABR", gd + 0x300 + 4 * w, 4); }
    let gc = rza1::map::GIC_CPU_BASE;
    p("gicc", "ICCICR", gc, 4);
    p("gicc", "ICCPMR", gc + 4, 4);
    p("gicc", "ICCBPR", gc + 8, 4);

    // DMAC: every channel's 16 words, both banks' DCTRL/DSTAT, DMARS0-7.
    const CH: [&str; 16] = ["N0SA", "N0DA", "N0TB", "N1SA", "N1DA", "N1TB", "CRSA", "CRDA",
                            "CRTB", "CHSTAT", "CHCTRL", "CHCFG", "CHITVL", "CHEXT", "NXLA", "CRLA"];
    const DMA_GROUPS: [&str; 16] = ["dma0", "dma1", "dma2", "dma3", "dma4", "dma5", "dma6", "dma7",
                                    "dma8", "dma9", "dma10", "dma11", "dma12", "dma13", "dma14", "dma15"];
    for c in 0..16u32 {
        let base = rza1::map::DMAC_BASE + c / 8 * 0x400 + c % 8 * 0x40;
        for (k, name) in CH.iter().enumerate() {
            p(DMA_GROUPS[c as usize], name, base + 4 * k as u32, 4);
        }
    }
    for b in 0..2u32 {
        let base = rza1::map::DMAC_BASE + b * 0x400 + 0x300;
        for (o, name) in [(0x0, "DCTRL"), (0x10, "DSTAT_EN"), (0x14, "DSTAT_ER"), (0x18, "DSTAT_END"),
                          (0x1c, "DSTAT_TC"), (0x20, "DSTAT_SUS")] {
            p(if b == 0 { "dmac0-7" } else { "dmac8-15" }, name, base + o, 4);
        }
    }
    const DMARS: [&str; 8] = ["DMARS0", "DMARS1", "DMARS2", "DMARS3", "DMARS4", "DMARS5", "DMARS6", "DMARS7"];
    for (k, name) in DMARS.iter().enumerate() { p("dmars", name, rza1::map::DMARS_BASE + 4 * k as u32, 4); }

    // SCIF0-4.
    const SCIF: [&str; 5] = ["scif0", "scif1", "scif2", "scif3", "scif4"];
    for (k, g) in SCIF.iter().enumerate() {
        let b = rza1::map::SCIF0_BASE + k as u32 * rza1::map::SCIF_STRIDE;
        for (o, name) in [(0x00, "SMR"), (0x04, "BRR"), (0x08, "SCR"), (0x10, "FSR"), (0x18, "FCR"),
                          (0x1c, "FDR"), (0x20, "SPTR"), (0x24, "LSR"), (0x28, "EMR")] {
            p(g, name, b + o, 2);
        }
    }
    // RSPI0-4.
    const RSPI: [&str; 5] = ["rspi0", "rspi1", "rspi2", "rspi3", "rspi4"];
    for (k, g) in RSPI.iter().enumerate() {
        let b = rza1::map::RSPI0_BASE + k as u32 * rza1::map::RSPI_STRIDE;
        for (o, name) in [(0x00, "SPCR"), (0x03, "SPSR"), (0x08, "SPSCR"), (0x0a, "SPBR"), (0x0b, "SPDCR"), (0x20, "SPBFCR")] {
            p(g, name, b + o, 1);
        }
    }
    // ETHERC / E-DMAC (offsets: RZ/A1H 31.2, as hv's ether.rs).
    let e = rza1::map::ETHER_BASE;
    for (o, name) in [(0x010, "TDLAR"), (0x030, "RDLAR"), (0x400, "EDMR"), (0x408, "EDTRR"), (0x410, "EDRRR"),
                      (0x428, "EESR"), (0x430, "EESIPR"), (0x438, "TRSCER"), (0x458, "RMCR"), (0x500, "ECMR"),
                      (0x508, "RFLR"), (0x510, "ECSR"), (0x518, "ECSIPR"), (0x5c0, "MAHR"), (0x5c8, "MALR")] {
        p("ether", name, e + o, 4);
    }
    // VDC5: the four graphics planes' register blocks, and the interrupt status/enables.
    let v = rza1::map::VDC50_BASE;
    const GR: [(&str, u32); 4] = [("vdc5.gr0", 0x200), ("vdc5.gr1", 0x900), ("vdc5.gr2", 0x300), ("vdc5.gr3", 0x380)];
    const GRN: [&str; 21] = ["UPDATE", "FLM_RD", "FLM1", "FLM2", "FLM3", "FLM4", "FLM5", "FLM6", "AB1", "AB2",
                             "AB3", "AB4", "AB5", "AB6", "AB7", "AB8", "AB9", "AB10", "AB11", "BASE", "CLUT"];
    for (g, b) in GR {
        for (k, name) in GRN.iter().enumerate() { p(g, name, v + b + 4 * k as u32, 4); }
    }
    for (o, name) in [(0x000, "INP_UPDATE"), (0x100, "SC0_SCL0_UPDATE"), (0x110, "SC0_SCL0_FRC4"),
                      (0x3d4, "OUT_LINE"), (0x680, "SYSCNT_INT1"), (0x684, "SYSCNT_INT2"), (0x688, "SYSCNT_INT3"),
                      (0x68c, "SYSCNT_INT4"), (0x690, "SYSCNT_INT5"), (0x694, "SYSCNT_INT6"), (0x698, "SYSCNT_PANEL_CLK")] {
        p("vdc5", name, v + o, 4);
    }
    // OpenVG (2D engine): its clock gate and standby handshake, its GIC
    // lines' priority/target/config, and its own registers - added 12 Dec
    // for OHS's graphics hand-over (a new image must know whether the
    // engine is still running a queue or holding INT0 up when it arrives).
    for (o, name) in [(0x30, "STBREQ1"), (0x34, "STBREQ2"), (0x40, "STBACK1"), (0x44, "STBACK2")] {
        p("cpg", name, rza1::map::CPG_BASE + o, 1);
    }
    p("gicd", "ICDIPR[128..131]", gd + 0x480, 4);
    p("gicd", "ICDIPR[132..135]", gd + 0x484, 4);
    p("gicd", "ICDIPTR[128..131]", gd + 0x880, 4);
    p("gicd", "ICDIPTR[132..135]", gd + 0x884, 4);
    p("gicd", "ICDICFR[128..143]", gd + 0xc20, 4);
    let vg = rza1::map::OPENVG_BASE;
    for (o, name) in [(0x000, "TESS_CMD"), (0x070, "TESS_LIST"), (0x078, "TESS_078"), (0x090, "TESS_090"),
                      (0x098, "TESS_BBOX_MAX"), (0x09c, "TESS_BBOX_MIN"), (0x0fc, "TESS_0FC"), (0x1e80, "+3e80"),
                      (0x2004, "+4004"), (0x2008, "+4008"), (0x200c, "+400c"), (0x2010, "+4010"),
                      (0x2014, "INTEN"), (0x2018, "INTSTS"), (0x2020, "+4020"), (0x2024, "+4024")] {
        p("openvg", name, vg + o, 4);
    }
    for (o, name) in [(0x40, "+20040"), (0x44, "+20044"), (0x64, "WM_HI"), (0x68, "WM_LO"), (0x110, "+20110")] {
        p("openvg", name, rza1::map::OPENVG_STATE_BASE + o, 4);
    }
    push(n, "openvg", "model.busy", 0, Ok(vg_model.0 as u32));
    push(n, "openvg", "model.queued", 0, Ok(vg_model.1 as u32));
    // OSTM0/1.
    for (k, g) in ["ostm0", "ostm1"].iter().enumerate() {
        let b = rza1::map::OSTM0_BASE + k as u32 * rza1::ostm::CHANNEL_STRIDE;
        for (o, name, s) in [(0x00, "CMP", 4), (0x04, "CNT", 4), (0x10, "TE", 1), (0x20, "CTL", 1)] {
            p(g, name, b + o, s);
        }
    }
    // MTU2.
    let m = rza1::map::MTU2_BASE;
    for (o, name) in [(0x280, "TSTR"), (0x281, "TSYR"), (0x300, "TCR_0"), (0x301, "TMDR_0"), (0x304, "TIER_0"),
                      (0x380, "TCR_1"), (0x384, "TIER_1"), (0x000, "TCR_2"), (0x004, "TIER_2"),
                      (0x200, "TCR_3"), (0x208, "TIER_3"), (0x201, "TCR_4"), (0x209, "TIER_4")] {
        p("mtu2", name, m + o, 1);
    }
    // WDT (after the trampoline's own arming store: this is what the image inherits).
    let w = rza1::map::WDT_BASE;
    p("wdt", "WTCSR", w, 2);
    for o in [0x100u32, 0x104, 0x108, 0x10c] { p("pl310", "CTRL/AUX/TAG/DATA", 0x3fff_f000 + o, 4); }
    for k in 0..words * 2 { p("gicd", "ICDICFR", gd + 0xc00 + 4 * k, 4); }
    for (o, name, sz) in [(0x0u32, "SCSMR", 2u8), (0x8, "SCSCR", 2), (0x10, "SCFSR", 2), (0x18, "SCFCR", 2),
                          (0x1c, "SCFDR", 2), (0x24, "SCLSR", 2)] { p("scif4", name, 0xe800_9000 + o, sz); }
    p("wdt", "WTCNT", w + 2, 2);
    p("wdt", "WRCSR", w + 4, 2);
    // CPG standby control.
    let c = rza1::map::CPG_BASE;
    for (o, name) in [(0x010, "FRQCR"), (0x014, "FRQCR2"), (0x020, "STBCR1"), (0x024, "STBCR2"),
                      (0x420, "STBCR3"), (0x424, "STBCR4"), (0x428, "STBCR5"), (0x42c, "STBCR6"),
                      (0x430, "STBCR7"), (0x434, "STBCR8"), (0x438, "STBCR9"), (0x43c, "STBCR10"),
                      (0x440, "STBCR11"), (0x444, "STBCR12"), (0x460, "SWRSTCR1"), (0x464, "SWRSTCR2"),
                      (0x468, "SWRSTCR3")] {
        p("cpg", name, c + o, 1);
    }
    // GPIO, every port.
    const PORTS: [&str; 12] = ["p0", "p1", "p2", "p3", "p4", "p5", "p6", "p7", "p8", "p9", "p10", "p11"];
    let g = rza1::map::GPIO_BASE;
    for (k, port) in PORTS.iter().enumerate() {
        for (o, name) in [(0x000, "P"), (0x200, "PPR"), (0x300, "PM"), (0x400, "PMC"), (0x500, "PFC"),
                          (0x600, "PFCE"), (0xa00, "PFCAE"), (0x4000, "PIBC"), (0x4100, "PBDC"), (0x4200, "PIPC")] {
            p(port, name, g + o + 4 * k as u32, 2);
        }
    }
    // SSIF0-5.
    const SSIF: [&str; 6] = ["ssif0", "ssif1", "ssif2", "ssif3", "ssif4", "ssif5"];
    for (k, g) in SSIF.iter().enumerate() {
        let b = rza1::map::SSIF0_BASE + k as u32 * rza1::map::SSIF_STRIDE;
        p(g, "SSICR", b, 4);
        p(g, "SSISR", b + 4, 4);
        p(g, "SSIFCR", b + 0x10, 4);
    }

    // The board: FPGA mailbox/control words on CS1 (as a guest read gives
    // them, and the committed copy), CPLD bytes on CS2 (as last written).
    let parts = &vm.board.parts;
    for o in [0x400u32, 0x404, 0x444, 0x448, 0x500, 0x504, 0x620, 0x738, 0x73c] {
        push(n, "cs1", "read", 0x0400_0000 + o, parts.fpga.peek(o).ok_or("not a mailbox word"));
        if o < 0x738 { push(n, "cs1", "active", 0x0400_0000 + o, Ok(parts.fpga.parameters.word(o))); }
    }
    push(n, "cs1", "audio_gate_applied", 0x0400_0738, Ok(parts.fpga.audio_gate));
    for o in [0x0u32, 0x2, 0xc, 0xe] {
        push(n, "cs2", "written", 0x0800_0000 + o, Ok(parts.cpld.written(o) as u32));
    }

    // The GIC-400's virtual CPU interface (Pi): passive registers only.
    #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
    {
        let [ctlr, pmr, bpr, rpr, hppir, hcr, apr] = host::gic::Gich::diagnostic();
        let (_, _, vmcr) = host::gic::Gich::status();
        for (name, v) in [("GICV_CTLR", ctlr), ("GICV_PMR", pmr), ("GICV_BPR", bpr), ("GICV_RPR", rpr),
                          ("GICV_HPPIR", hppir), ("GICH_HCR", hcr), ("GICH_APR", apr), ("GICH_VMCR", vmcr)] {
            push(n, "gicv", name, 0, Ok(v));
        }
        const LR: [&str; 4] = ["GICH_LR0", "GICH_LR1", "GICH_LR2", "GICH_LR3"];
        for (k, name) in LR.iter().enumerate().take(vm.board.soc.gic.list_regs()) {
            push(n, "gicv", name, 0, Ok(host::gic::Gich::lr(k)));
        }
    }
    unsafe { push(n, "end", "lines", 0, Ok(LEN as u32)); }
}

/// A few dozen lines per 50 ms of host time; netlink's service pass calls it.
pub fn poll() {
    #[cfg(feature = "qemu-sd")] const LINES: usize = 128;
    #[cfg(not(feature = "qemu-sd"))] const LINES: usize = 24;
    let t = now();
    unsafe {
        if DRAIN == LEN || t.wrapping_sub(LAST_DRAIN) < arch::cntfrq_el0() / 20 { return; }
        LAST_DRAIN = t;
        for _ in 0..LINES {
            if DRAIN == LEN {
                if DROPPED != 0 { let d = DROPPED; println!("fl: dropped {d}"); DROPPED = 0; }
                return;
            }
            let l = (*(&raw const LOG))[DRAIN];
            DRAIN += 1;
            match l.v {
                _ if l.group == "end" => { let d = DRAIN; println!("fl: E {} lines={}", l.n, d) }
                Ok(v) => println!("fl: V {} {} {} {:08x} {:08x}", l.n, l.group, l.name, l.addr, v),
                Err(why) => println!("fl: X {} {} {} {:08x} {}", l.n, l.group, l.name, l.addr, why),
            }
        }
    }
}
