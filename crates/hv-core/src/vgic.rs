//! A virtual GICv1 (Arm PL390) for a single CPU: distributor, CPU
//! interface and the interrupt lines devices drive, with the guest's IRQ
//! input as its one output.
//!
//! Why a full model and not a pass-through: the host (a BCM2710) has no
//! GIC at all, and nothing like a virtual CPU interface, so the guest's
//! every access to both GIC pages traps here and the guest's IRQ line is
//! HCR_EL2.VI, which the hypervisor sets from `irq_line()` after each trap.
//!
//! Written from the architecture (Arm IHI 0048, the GIC v1 architecture
//! specification, and the PL390 TRM); no other implementation's source was
//! used. What the firmware we run relies on, and so what the tests drive:
//! enables and priorities by register, edge and level lines, the
//! acknowledge/end-of-interrupt handshake with nesting by priority, the
//! priority mask, and spurious 1023 when nothing qualifies.
//!
//! Choices, each where the architecture leaves room:
//! - No Security Extensions (ICDICTR.SecurityExtn = 0), as on the RZ/A1H
//!   (QEMU's model of it reads the same), so ICDISR is RAZ/WI and every
//!   interrupt is an IRQ, never an FIQ.
//! - One CPU interface, so SGIs come from CPU 0 and targets route nothing.
//!   ICDIPTR is nonetheless kept: the RZ/A1H manual (R01UH0403EJ0700,
//!   table 7.2 and 7.4 (4)) makes ICDIPTR8-146 (IDs 32+) R/W, reset 0, and
//!   ICDIPTR0-7 read-only zero. It was RAZ/WI here, the architecture's
//!   uniprocessor option, until the companion firmware project's FRONT receive attach (j1dsnap,
//!   12 Dec) wrote 01 to IDs 237-239, read 00 back, refused to attach and
//!   stayed polled - where silicon attached and went on to a watchdog reset.
//! - Priority bits implemented: a parameter (the RZ/A1H has 5, [7:3]);
//!   unimplemented low bits read as zero, which is how the firmware's
//!   0x7f writes become 0x78.
//! - SGIs (IDs 0-15) are always edge; PPIs (16-31) and SPIs are configured
//!   by ICDICFR. The model state is a latch per ID (edges, ISPENDR, SGIs)
//!   plus the level of each input line; a level-sensitive interrupt is
//!   pending while its line is high or its latch is set, so acknowledging
//!   one whose line is still high leaves it active and pending, and
//!   clearing the device's status is what ends it, as on silicon.
//!
//! Performance: every guest access to the GIC traps, and the guest's IRQ
//! handler makes three or four of them per interrupt, so the state is
//! bitmaps scanned word by word, and the output line is recomputed after
//! each change rather than on every query.
//!
//! **With a hardware CPU interface** (`use_list_regs`: the Pi 400's
//! GIC-400, whose virtual CPU interface the guest's CPU-interface page is
//! mapped to at stage 2) the model keeps only the distributor's half. The
//! guest's acknowledge, end of interrupt, priority mask, binary point and
//! running priority all happen in hardware without a trap; what the model
//! owes the hardware is the list of pending interrupts, through the host's
//! list registers (`ListRegs`), and the host calls two things around every
//! exit:
//!
//! - `lr_observe` first, before any device runs: what the guest did since
//!   the last exit. A list register that was pending and no longer is was
//!   acknowledged (its edge latch is spent; counted for the statistics);
//!   one now empty was also ended (no longer active).
//! - `lr_flush` last, before the guest runs: every list register made to
//!   agree with the model. One whose interrupt is no longer pending
//!   (disabled, cleared, a level line that fell) loses its pending state,
//!   or the register if it was only pending; one whose interrupt is pending
//!   again while it is active (a new edge, a level line still high) becomes
//!   active-and-pending, which is the GIC's own state for it, so the guest
//!   takes it again the moment it ends the first; and the free registers
//!   are filled with the highest-priority pending interrupts not yet in
//!   one, evicting a register that is only pending for a better candidate.
//!   If interrupts are left over, the host is asked for a maintenance
//!   interrupt when no register holds a pending one any more.
//!
//! This needs no exit at the guest's end of interrupt: a level interrupt
//! whose device is still asserting it is put back as active-and-pending
//! at the exit that sees it high (and in practice the guest's handler
//! quietens the device, a trapped access, before it ends the interrupt),
//! and devices change state only at exits.

use crate::mmio::{Ctx, Device, IrqSink};

/// The architecture's interrupt ID space: 0-1019 usable, 1020-1023 special.
pub const MAX_IRQS: u32 = 1020;
/// What ICCIAR returns when no interrupt qualifies.
pub const SPURIOUS: u32 = 1023;
/// The first ID after the implemented PPIs (16-19 on the RZ/A1H).
const PPI_END: u32 = 20;
/// ICDISER0's SGI bits: enabled, read-only.
const SGI_ALWAYS_ON: u32 = 0xffff;
/// ICDICTR as the IC-9700's PL390 reads it (companion firmware project probe, 2 Dec, and
/// the hand-over census, 15 Dec 2026): LSPI 31, Security Extensions
/// implemented, CPUNumber 1 (two CPU interfaces, so SPI targets keep two
/// bits), ITLinesNumber 0x11 - 576 lines, though IDs up to 586 exist.
/// hv models no Security Extensions beyond this identification: every
/// interrupt is Group 0 and ICDISR reads 0, as stock leaves them.
const ICTR: u32 = 0xfc31;
/// The CPU-interface bits an SPI's ICDIPTR byte keeps (CPUNumber 1).
const TARGET_BITS: u8 = 0x03;
const WORDS: usize = 32;
/// How deeply interrupts may nest (one per distinct group priority at
/// most; 32 is the architectural maximum of 5 priority bits).
const STACK: usize = 32;
const IDLE_PRIORITY: u8 = 0xff;

/// The distributor's and the CPU interface's register offsets.
pub mod reg {
    pub const ICDDCR: u32 = 0x000;
    pub const ICDICTR: u32 = 0x004;
    pub const ICDIIDR: u32 = 0x008;
    pub const ICDISR: u32 = 0x080;
    pub const ICDISER: u32 = 0x100;
    pub const ICDICER: u32 = 0x180;
    pub const ICDISPR: u32 = 0x200;
    pub const ICDICPR: u32 = 0x280;
    pub const ICDABR: u32 = 0x300;
    pub const ICDIPR: u32 = 0x400;
    pub const ICDIPTR: u32 = 0x800;
    pub const ICDICFR: u32 = 0xc00;
    pub const ICDSGIR: u32 = 0xf00;

    pub const ICCICR: u32 = 0x00;
    pub const ICCPMR: u32 = 0x04;
    pub const ICCBPR: u32 = 0x08;
    pub const ICCIAR: u32 = 0x0c;
    pub const ICCEOIR: u32 = 0x10;
    pub const ICCRPR: u32 = 0x14;
    pub const ICCHPIR: u32 = 0x18;
    pub const ICCABPR: u32 = 0x1c;
    pub const ICCIIDR: u32 = 0xfc;
}

/// PL390 identification: the implementer (Arm, 0x43B) in ICDIIDR, and in
/// ICCIIDR the part (0x390), architecture version 1, revision 0 and the
/// implementer, as a real IC-9700's RZ/A1H reads them (0x0000043B and
/// 0x3901043B; companion firmware project probe 4222749, 2 Dec 2026). This said
/// revision 2 before.
const DIST_IIDR: u32 = 0x0000_043b;
const CPU_IIDR: u32 = 0x3901_043b;
/// ICDPIDR4-7, ICDPIDR0-3, ICDCIDR0-3 (0xFD0-0xFFC): the PrimeCell IDs.
const DIST_IDS: [u8; 12] = [0x04, 0, 0, 0, 0x90, 0xb3, 0x1b, 0x00, 0x0d, 0xf0, 0x05, 0xb1];

/// One list register's contents as the model sees them: the host encodes
/// them for its hardware (a GIC-400 keeps the top five priority bits).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Lr {
    pub id: u16,
    pub prio: u8,
    pub pending: bool,
    pub active: bool,
}

/// A host's list registers (GICv2's GICH_LRn, or a model of them).
pub trait ListRegs {
    fn count(&self) -> usize;
    fn read(&mut self, n: usize) -> Lr;
    /// Write register `n`; an `Lr` neither pending nor active empties it.
    fn write(&mut self, n: usize, lr: Lr);
    /// Ask for (or stop asking for) a maintenance interrupt while no list
    /// register holds a pending interrupt (GICH_HCR.NPIE).
    fn refill_when_drained(&mut self, on: bool);
}

/// The most list registers the model tracks (GICv2 allows 64; a GIC-400
/// has four).
pub const MAX_LRS: usize = 16;

/// What the model last put in a list register: the interrupt, and its
/// state as last written or seen.
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
struct Slot {
    id: u16,
    /// The priority written with it, so a later ICDIPR write reaches the
    /// register (`lr_flush`).
    prio: u8,
    pending: bool,
    active: bool,
}

/// The fields every exit touches, list registers or not: the IRQ line
/// (`irq_line`, the Zero's HCR_EL2.VI), whether a flush has anything to
/// do, and the list registers' slots and acknowledges that `lr_observe`
/// walks. In one 64-byte-aligned block, laid out in this order, so that an
/// exit with nothing to do misses on one or two cache lines of the GIC
/// instead of one per field across its 5 KB (the board profile put the
/// Pi 400's nothing-to-do flush at 79 ns; notes/fastpath.md).
#[derive(Clone, PartialEq, Eq)]
#[repr(C, align(64))]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Hot {
    /// List registers in use (0: the CPU interface is this model's).
    lrs: usize,
    n_acks: usize,
    /// irq_line(), kept current by every change.
    line: bool,
    /// Something changed since the last `lr_flush` (the model's state, or
    /// a list register the guest moved on): until it does, a flush has
    /// nothing to do and returns at once. Most exits change nothing that
    /// concerns interrupts, and the flush runs at every one.
    dirty: bool,
    /// What the last flush returned.
    lr_pending: bool,
    slots: [Option<Slot>; MAX_LRS],
}

/// Clone and PartialEq for hv's `fast-check`, which runs a GIC access
/// through the short path on a copy and the ordinary path on the real one
/// and compares the two whole.
#[derive(Clone, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Gic {
    /// Interrupt lines implemented: the parameter rounded up to 32.
    lines: u32,
    /// The interrupt IDs that exist (`Gic::new`'s `irqs`): IDs from here
    /// to `lines` are RAZ/WI, as on silicon (`implemented`).
    irqs: u32,
    prio_mask: u8,
    dist_on: bool,
    cpu_on: bool,
    pmr: u8,
    bpr: u8,
    abpr: u8,
    enabled: [u32; WORDS],
    latch: [u32; WORDS],
    level: [u32; WORDS],
    active: [u32; WORDS],
    /// 1 = edge-triggered (ICDICFR's upper bit of each pair).
    edge: [u32; WORDS],
    /// ICDICFR's lower bit of each pair (the 1-N/N-N model): held only.
    model: [u32; WORDS],
    /// The first SPI the guest configured N-N (`take_nn_spi`), not yet
    /// reported.
    nn_spi: Option<u16>,
    prio: [u8; MAX_IRQS as usize],
    /// ICDIPTR bytes for SPIs (IDs 32+), kept as written: no routing effect
    /// with one CPU, but software reads them back (header).
    targets: [u8; MAX_IRQS as usize],
    /// The active interrupts in acknowledge order, with their priorities:
    /// the top is the running priority.
    stack: [(u16, u8); STACK],
    depth: usize,
    /// The IDs now in a list register.
    in_lr: [u32; WORDS],
    /// Interrupts the guest acknowledged in hardware, as `lr_observe` saw
    /// them, oldest first, for the host's statistics (`take_acks`).
    acks: [u16; 32],
    /// Fills that found no free register for every candidate.
    pub overflows: u64,
    /// What every exit reads when it has nothing to do: kept together
    /// (`Hot`) rather than wherever the compiler would scatter them.
    hot: Hot,
}

/// `Gic::state`.
pub struct GicState<'a>(&'a Gic);

impl core::fmt::Display for GicState<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let g = self.0;
        write!(f, "dist {} cpu {} pmr {:#x} line {}; active", g.dist_on, g.cpu_on, g.pmr, g.hot.line)?;
        for &(id, p) in &g.stack[..g.depth] {
            write!(f, " {id}@{p:#x}")?;
        }
        write!(f, "; pending")?;
        let mut n = 0;
        for w in 0..(g.lines as usize / 32) {
            let mut bits = g.latch[w] | g.level[w];
            while bits != 0 && n < 24 {
                let b = bits.trailing_zeros();
                bits &= bits - 1;
                let id = w * 32 + b as usize;
                let on = g.enabled[w] & (1 << b) != 0;
                write!(f, " {id}{}@{:#x}", if on { "" } else { "(off)" }, g.prio[id])?;
                n += 1;
            }
        }
        Ok(())
    }
}

impl Gic {
    /// A GIC with `irqs` interrupt IDs (SoC fact: the RZ/A1H's table runs
    /// to 586, so 587) and `prio_bits` implemented priority bits (4-8).
    pub fn new(irqs: u32, prio_bits: u32) -> Gic {
        let lines = irqs.clamp(32, MAX_IRQS).next_multiple_of(32).min(1024);
        let bits = prio_bits.clamp(4, 8);
        let mut g = Gic {
            lines,
            irqs: irqs.clamp(32, MAX_IRQS),
            prio_mask: (0xff00u32 >> bits) as u8,
            dist_on: false,
            cpu_on: false,
            pmr: 0,
            bpr: 0,
            abpr: 0,
            enabled: [0; WORDS],
            latch: [0; WORDS],
            level: [0; WORDS],
            active: [0; WORDS],
            edge: [0; WORDS],
            model: [0; WORDS],
            nn_spi: None,
            prio: [0; MAX_IRQS as usize],
            targets: [0; MAX_IRQS as usize],
            stack: [(0, 0); STACK],
            depth: 0,
            in_lr: [0; WORDS],
            acks: [0; 32],
            overflows: 0,
            hot: Hot { lrs: 0, n_acks: 0, line: false, dirty: true, lr_pending: false, slots: [None; MAX_LRS] },
        };
        g.bpr = g.min_bpr();
        g.abpr = g.bpr + 1;
        // SGIs are edge-triggered, always.
        g.edge[0] = 0x0000_ffff;
        // PPIs and SPIs reset to 0b01 a pair - level, 1-N - so ICDICFR1-36
        // read H'55555555 until written (RZ/A1H manual table 7.2). Firmware
        // then writes table 7.4's values; until it does, every source is
        // level-sensitive, which matters for `pulse` below.
        g.model[0] = 0xffff_0000;
        for w in 1..WORDS { g.model[w] = !0; }
        // SGIs are always enabled (ICDISER0 reads 0xFFFF on silicon after
        // stock wrote only bit 0; an ICDICER write does not clear them).
        g.enabled[0] = SGI_ALWAYS_ON;
        g
    }

    /// The state a stalled guest is diagnosed from, formatted when printed:
    /// enables, the priority mask, the active stack (the running priority),
    /// and every interrupt pending, enabled or not.
    pub fn state(&self) -> GicState<'_> {
        GicState(self)
    }

    /// Whether the CPU's IRQ input is asserted: what HCR_EL2.VI follows.
    pub fn irq_line(&self) -> bool {
        self.hot.line
    }

    /// The smallest binary point the implemented priority bits allow: with
    /// 5 bits, [7:3], a BPR of 2 makes all five the group priority.
    fn min_bpr(&self) -> u8 {
        7u32.saturating_sub(self.prio_mask.count_ones()) as u8
    }

    fn words(&self) -> usize {
        (self.lines / 32) as usize
    }

    /// Whether `id` exists. On the IC-9700's PL390 (its census at the SD
    /// hook's hand-over, 15 Dec 2026): SGIs 0-15, the four PPIs 16-19
    /// (ICDICFR1 H'00000055 in the manual's table 7.4) and SPIs 32 to
    /// `irqs` - IDs 20-31 read zero priority and target after stock wrote
    /// 0x78 to them, while 576-586 hold what it wrote though ICDICTR
    /// counts only 576 lines.
    fn valid(&self, id: u32) -> bool {
        id < self.irqs && !(PPI_END..32).contains(&id)
    }

    fn bit(map: &[u32; WORDS], id: u32) -> bool {
        map[(id / 32) as usize] & (1 << (id % 32)) != 0
    }

    fn put(map: &mut [u32; WORDS], id: u32, on: bool) {
        let w = &mut map[(id / 32) as usize];
        if on {
            *w |= 1 << (id % 32)
        } else {
            *w &= !(1 << (id % 32))
        }
    }

    fn pending_word(&self, w: usize) -> u32 {
        self.latch[w] | (self.level[w] & !self.edge[w])
    }

    fn running(&self) -> u8 {
        if self.depth == 0 { IDLE_PRIORITY } else { self.stack[self.depth - 1].1 }
    }

    fn group(&self, p: u8) -> u8 {
        // Group priority: the bits above the binary point.
        p & (0xffu32 << (self.bpr + 1)) as u8
    }

    /// The highest-priority interrupt that is pending, enabled and not
    /// already active (lowest ID on a tie), ignoring the CPU interface's
    /// masks: ICCHPIR's answer.
    fn highest(&self) -> Option<(u32, u8)> {
        let mut best: Option<(u32, u8)> = None;
        for w in 0..self.words() {
            let mut bits = self.pending_word(w) & self.enabled[w] & !self.active[w];
            while bits != 0 {
                let id = w as u32 * 32 + bits.trailing_zeros();
                bits &= bits - 1;
                let p = self.prio[id as usize];
                if best.is_none_or(|(_, bp)| p < bp) {
                    best = Some((id, p));
                }
            }
        }
        best
    }

    /// The interrupt the CPU interface would signal now: past the
    /// distributor, the CPU enable, the priority mask and preemption.
    fn signalled(&self) -> Option<(u32, u8)> {
        if !self.dist_on || !self.cpu_on {
            return None;
        }
        let (id, p) = self.highest()?;
        let running = self.running();
        let preempts = running == IDLE_PRIORITY || self.group(p) < self.group(running);
        (p < self.pmr && preempts).then_some((id, p))
    }

    pub fn perf_inject_soft(&self) {
        if let Some((id, _)) = self.signalled() { crate::perf::irq_inject(id); }
    }

    fn refresh(&mut self) {
        // With list registers the hardware signals the guest, not us.
        self.hot.line = self.hot.lrs == 0 && self.signalled().is_some();
        self.hot.dirty = true;
    }

    /// ICCIAR: take the signalled interrupt (active, and no longer pending
    /// unless a level line still holds it), or 1023.
    fn acknowledge(&mut self) -> u32 {
        let Some((id, p)) = self.signalled() else { return SPURIOUS };
        Self::put(&mut self.latch, id, false);
        Self::put(&mut self.active, id, true);
        if self.depth < STACK {
            self.stack[self.depth] = (id as u16, p);
            self.depth += 1;
        }
        self.refresh();
        // An SGI's IAR names its source CPU in bits 12:10: always CPU 0.
        id
    }

    /// ICCEOIR: the end of an interrupt's handling. The architecture makes
    /// an EOI out of order UNPREDICTABLE; here it drops that one entry.
    fn end(&mut self, value: u32) {
        let id = value & 0x3ff;
        if !self.valid(id) || !Self::bit(&self.active, id) {
            return;
        }
        Self::put(&mut self.active, id, false);
        if let Some(i) = self.stack[..self.depth].iter().rposition(|&(s, _)| s as u32 == id) {
            self.stack.copy_within(i + 1..self.depth, i);
            self.depth -= 1;
        }
        self.refresh();
    }

    /// The IDs an ICDICFR access covers: the first, and how many (four a
    /// byte). A byte or halfword access moves only its own lanes, its value
    /// low-aligned as the bus gives it. Firmware does use them: 705E140
    /// configures each interrupt with a byte read-modify-write
    /// (0x201245d0). Taking that byte as the whole word cleared the twelve
    /// IDs after it to level-sensitive - among them the WLAN module's edge
    /// interrupt (445), which then fired for as long as its line was high.
    fn cfr_lanes(offset: u32, size: u8) -> (u32, u32) {
        let size = if size == 0 || size > 4 { 4 } else { size as u32 };
        let base = offset - reg::ICDICFR;
        let base = if size == 4 { base & !3 } else { base };
        (base * 4, size * 4)
    }

    /// One bit per ID, set or clear by a 1 in `value` (ISER/ICER,
    /// ISPR/ICPR). Only whole words: these registers are word-access.
    fn set_clear(map: &mut [u32; WORDS], w: usize, value: u32, set: bool) {
        if set { map[w] |= value } else { map[w] &= !value }
    }

    pub fn dist_read(&mut self, offset: u32, size: u8) -> u32 {
        let w = ((offset & 0x7f) / 4) as usize;
        let in_range = w < self.words();
        match offset {
            reg::ICDDCR => self.dist_on as u32,
            reg::ICDICTR => ICTR,
            reg::ICDIIDR => DIST_IIDR,
            0x080..=0x0ff => 0,
            0x100..=0x1ff if in_range => self.enabled[w] & self.implemented(w),
            0x200..=0x2ff if in_range => self.pending_word(w),
            0x300..=0x37f if in_range => self.active[w],
            0x400..=0x7fb => {
                let mut v = 0;
                for i in 0..size.min(4) as u32 {
                    let id = offset - reg::ICDIPR + i;
                    if self.valid(id) {
                        v |= (self.prio[id as usize] as u32) << (8 * i);
                    }
                }
                v
            }
            0xc00..=0xcff => {
                // Two bits an ID, so each byte lane is four IDs, and a byte
                // or halfword read gives its own lanes (`cfr_lanes`).
                let (first, n) = Self::cfr_lanes(offset, size);
                let mut v = 0;
                for i in 0..n {
                    let id = first + i;
                    if self.valid(id) {
                        let pair = (Self::bit(&self.edge, id) as u32) << 1 | Self::bit(&self.model, id) as u32;
                        v |= pair << (2 * i);
                    }
                }
                v
            }
            0x800..=0xbfb => {
                let mut v = 0;
                for i in 0..size.min(4) as u32 {
                    let id = offset - reg::ICDIPTR + i;
                    // SGIs and PPIs read this CPU's own bit (0x01, the
                    // census; the manual's table 7.2 says zero) and are
                    // read-only; SPIs read back as written, two bits.
                    if id < 32 && self.valid(id) {
                        v |= 1 << (8 * i);
                    } else if self.valid(id) {
                        v |= (self.targets[id as usize] as u32) << (8 * i);
                    }
                }
                v
            }
            // The PL390's SPI status registers (spi_status0.. at 0xD04):
            // each SPI's input line as it is now, whatever its enable or
            // configuration; the census reads them beside ICDISPR.
            0xd04..=0xd7f => {
                let w = ((offset - 0xd04) / 4 + 1) as usize;
                if w < self.words() { self.level[w] & self.implemented(w) } else { 0 }
            }
            0xfd0..=0xffc => DIST_IDS[((offset - 0xfd0) / 4) as usize] as u32,
            _ => 0,
        }
    }

    /// The first SPI configured N-N (ICDICFR's low bit 0), once. Table 7.4
    /// requires 1 for every SPI and stock never writes 0; hv delivers such
    /// an SPI like any other, but on the IC-9700 it is the one setting that
    /// separated a port of the companion firmware project whose front input never arrived
    /// (SCIF4 237-239 written 00 at priority 0xC0, live PMR 0xF8) from the
    /// same port receiving every byte (01 at 0x10; gap 18, 15 Dec 2026).
    /// Not proven to be the cause, so not modelled: reported, so a run that
    /// leans on it says so.
    pub fn take_nn_spi(&mut self) -> Option<u32> {
        // u16::MAX: reported; the write path records only into None.
        match self.nn_spi {
            Some(id) if id != u16::MAX => {
                self.nn_spi = Some(u16::MAX);
                Some(id as u32)
            }
            _ => None,
        }
    }

    /// The IDs of word `w` that exist (`valid`), as a mask.
    fn implemented(&self, w: usize) -> u32 {
        (0..32).filter(|b| self.valid(w as u32 * 32 + b)).fold(0, |m, b| m | 1 << b)
    }

    pub fn dist_write(&mut self, offset: u32, size: u8, value: u32) {
        let w = ((offset & 0x7f) / 4) as usize;
        let in_range = w < self.words();
        match offset {
            reg::ICDDCR => self.dist_on = value & 1 != 0,
            0x100..=0x17f if in_range => {
                let can = self.implemented(w);
                Self::set_clear(&mut self.enabled, w, value & can, true)
            }
            0x180..=0x1ff if in_range => {
                let keep = if w == 0 { SGI_ALWAYS_ON } else { 0 };
                Self::set_clear(&mut self.enabled, w, value & !keep, false)
            }
            0x200..=0x2ff if in_range => {
                let set = offset < 0x280;
                Self::set_clear(&mut self.latch, w, value, set);
                let mut bits = value;
                while bits != 0 {
                    let id = w as u32 * 32 + bits.trailing_zeros();
                    bits &= bits - 1;
                    if set { crate::perf::irq_assert(id); }
                    else if self.pending_word(w) & (1 << (id % 32)) == 0 { crate::perf::irq_cancel(id); }
                }
            },
            0x400..=0x7fb => {
                for i in 0..size.min(4) as u32 {
                    let id = offset - reg::ICDIPR + i;
                    if self.valid(id) {
                        self.prio[id as usize] = (value >> (8 * i)) as u8 & self.prio_mask;
                    }
                }
            }
            0x800..=0xbfb => {
                for i in 0..size.min(4) as u32 {
                    let id = offset - reg::ICDIPTR + i;
                    if id >= 32 && self.valid(id) {
                        self.targets[id as usize] = (value >> (8 * i)) as u8 & TARGET_BITS;
                    }
                }
            }
            0xc00..=0xcff => {
                let (first, n) = Self::cfr_lanes(offset, size);
                for i in 0..n {
                    let id = first + i;
                    // SGIs' configuration is read-only.
                    if id >= 16 && self.valid(id) {
                        let pair = value >> (2 * i);
                        Self::put(&mut self.edge, id, pair & 2 != 0);
                        Self::put(&mut self.model, id, pair & 1 != 0);
                        if id >= 32 && pair & 1 == 0 && self.nn_spi.is_none() {
                            self.nn_spi = Some(id as u16);
                        }
                    }
                }
            }
            reg::ICDSGIR => {
                #[cfg(feature="pidebug")] crate::diagnostics::irq_event(10,value&15,value);
                // Target list filter: 0 the listed CPUs, 1 all but this
                // one (none, here), 2 this one.
                let to_us = match (value >> 24) & 3 {
                    0 => value & (1 << 16) != 0,
                    2 => true,
                    _ => false,
                };
                if to_us {
                    crate::perf::irq_assert(value & 0xf);
                    Self::put(&mut self.latch, value & 0xf, true);
                }
            }
            _ => {}
        }
        self.refresh();
    }

    pub fn cpu_read(&mut self, offset: u32, _size: u8) -> u32 {
        match offset {
            reg::ICCICR => self.cpu_on as u32,
            reg::ICCPMR => self.pmr as u32,
            reg::ICCBPR => self.bpr as u32,
            reg::ICCIAR => self.acknowledge(),
            reg::ICCRPR => self.running() as u32,
            reg::ICCHPIR => self.highest().map_or(SPURIOUS, |(id, _)| id),
            reg::ICCABPR => self.abpr as u32,
            reg::ICCIIDR => CPU_IIDR,
            _ => 0,
        }
    }

    pub fn cpu_write(&mut self, offset: u32, _size: u8, value: u32) {
        match offset {
            reg::ICCICR => self.cpu_on = value & 1 != 0,
            reg::ICCPMR => self.pmr = value as u8 & self.prio_mask,
            // A write below the minimum is ignored, not clamped: on the
            // IC-9700's PL390, stock's 3 still read 3 after a write of 0
            // (even past a DSB) and a write of 2 took (companion firmware
            // project port, on real hardware, 15 Dec 2026). GICv2 clamps; this part does
            // not, and FreeRTOS's CA9 port asserts BPR <= 2 at start.
            reg::ICCBPR => if value as u8 & 7 >= self.min_bpr() { self.bpr = value as u8 & 7 },
            reg::ICCEOIR => self.end(value),
            reg::ICCABPR => self.abpr = (value as u8 & 7).max(self.min_bpr() + 1),
            _ => {}
        }
        self.refresh();
    }

    /// Hand the CPU interface to hardware with `n` list registers (module
    /// docs). From here the CPU-interface registers are not this model's
    /// (cpu_read and cpu_write are never called), and `irq_line` stays low:
    /// the hardware signals the guest.
    pub fn use_list_regs(&mut self, n: usize) {
        self.hot.lrs = n.min(MAX_LRS);
        self.cpu_on = false;
        self.hot.line = false;
    }

    pub fn list_regs(&self) -> usize {
        self.hot.lrs
    }

    /// Whether `id` is pending, enabled and the distributor forwarding: what
    /// a list register should hold pending.
    fn deliverable(&self, id: u32) -> bool {
        let w = (id / 32) as usize;
        self.dist_on && (self.pending_word(w) & self.enabled[w]) & (1 << (id % 32)) != 0
    }

    /// The best deliverable interrupt not already in a list register
    /// (highest priority, lowest ID on a tie).
    fn best_candidate(&self) -> Option<(u32, u8)> {
        if !self.dist_on {
            return None;
        }
        let mut best: Option<(u32, u8)> = None;
        for w in 0..self.words() {
            let mut bits = self.pending_word(w) & self.enabled[w] & !self.in_lr[w];
            while bits != 0 {
                let id = w as u32 * 32 + bits.trailing_zeros();
                bits &= bits - 1;
                let p = self.prio[id as usize];
                if best.is_none_or(|(_, bp)| p < bp) {
                    best = Some((id, p));
                }
            }
        }
        best
    }

    /// At an exit, before anything else: what the guest did with the list
    /// registers since the last (module docs).
    pub fn lr_observe(&mut self, hw: &mut impl ListRegs) {
        for n in 0..self.hot.lrs {
            let Some(mut s) = self.hot.slots[n] else { continue };
            let now = hw.read(n);
            let id = s.id as u32;
            if now.pending != s.pending || now.active != s.active {
                self.hot.dirty = true;
            }
            if s.pending && !now.pending {
                // Acknowledged: the edge it stood for is spent.
                Self::put(&mut self.latch, id, false);
                self.acks[self.hot.n_acks % self.acks.len()] = s.id;
                self.hot.n_acks += 1;
            }
            Self::put(&mut self.active, id, now.active);
            if !now.pending && !now.active {
                self.hot.slots[n] = None;
                Self::put(&mut self.in_lr, id, false);
            } else {
                s.pending = now.pending;
                s.active = now.active;
                self.hot.slots[n] = Some(s);
            }
        }
    }

    /// At an exit, last: the list registers made to agree with the model.
    /// Whether any holds a pending interrupt (the guest has something to
    /// take, for a sleep's wake-up).
    pub fn lr_flush(&mut self, hw: &mut impl ListRegs) -> bool {
        if !self.hot.dirty {
            return self.hot.lr_pending;
        }
        self.hot.dirty = false;
        // What is in a register already.
        for n in 0..self.hot.lrs {
            let Some(mut s) = self.hot.slots[n] else { continue };
            let id = s.id as u32;
            let want = self.deliverable(id);
            let prio = self.prio[id as usize];
            // A pending one whose priority the guest has since rewritten is
            // written again: the hardware compares the list register's
            // priority with the mask, so a stale one would deliver an
            // interrupt the guest has just masked by priority (or hold one
            // back it has just raised).
            if want == s.pending && (!want || prio == s.prio) {
                continue;
            }
            if !want && !s.active {
                hw.write(n, Lr::default());
                self.hot.slots[n] = None;
                Self::put(&mut self.in_lr, id, false);
                continue;
            }
            if want && !s.pending { crate::perf::irq_inject(id); }
            s.pending = want;
            s.prio = prio;
            hw.write(n, Lr { id: s.id, prio, pending: want, active: s.active });
            self.hot.slots[n] = Some(s);
        }
        // New ones, best first, into free registers or over a worse one
        // that is only pending (it stays pending in the model and comes
        // back when there is room).
        let mut overflow = false;
        while let Some((id, p)) = self.best_candidate() {
            let n = match (0..self.hot.lrs).find(|&n| self.hot.slots[n].is_none()) {
                Some(n) => n,
                None => {
                    let worst = (0..self.hot.lrs)
                        .filter_map(|n| self.hot.slots[n].map(|s| (n, s)))
                        .filter(|(_, s)| !s.active)
                        .max_by_key(|(_, s)| (self.prio[s.id as usize], s.id));
                    match worst {
                        Some((n, s)) if self.prio[s.id as usize] > p => {
                            Self::put(&mut self.in_lr, s.id as u32, false);
                            n
                        }
                        _ => {
                            overflow = true;
                            break;
                        }
                    }
                }
            };
            #[cfg(feature="pidebug")] crate::diagnostics::irq_event(4,id,1);
            crate::perf::irq_inject(id);
            hw.write(n, Lr { id: id as u16, prio: p, pending: true, active: false });
            self.hot.slots[n] = Some(Slot { id: id as u16, prio: p, pending: true, active: false });
            Self::put(&mut self.in_lr, id, true);
        }
        if overflow {
            self.overflows += 1;
        }
        hw.refill_when_drained(overflow);
        self.hot.lr_pending = self.hot.slots[..self.hot.lrs].iter().flatten().any(|s| s.pending);
        self.hot.lr_pending
    }

    /// Whether `take_acks` has anything: a test cheap enough for every exit.
    pub fn has_acks(&self) -> bool {
        self.hot.n_acks != 0
    }

    /// The interrupts acknowledged in hardware since the last call, oldest
    /// first (the newest 32 if more).
    pub fn take_acks(&mut self, mut f: impl FnMut(u32)) {
        let n = self.hot.n_acks;
        let keep = n.min(self.acks.len());
        for k in n - keep..n {
            f(self.acks[k % self.acks.len()] as u32);
        }
        self.hot.n_acks = 0;
    }

    /// Lend the distributor page as a `Device`, for a bus or a test.
    pub fn dist(&mut self) -> Dist<'_> {
        Dist(self)
    }

    /// Lend the CPU interface page as a `Device`.
    pub fn cpu(&mut self) -> Cpu<'_> {
        Cpu(self)
    }
}

/// TEST ONLY observers (hv's test-vgcap): called with every change of an
/// interrupt line's level, and every pulse, as the devices drive them -
/// the moment a device asserts, which the guest's acknowledge (through the
/// hardware GICV on the Pi and QEMU) never shows hv. None in every
/// ordinary build; set once at start-up, before any device runs.
pub static mut LEVEL_HOOK: Option<fn(u32, bool)> = None;

// `&raw` on a `static mut` is deliberate: the plain reference clippy
// suggests is what edition 2024's `static_mut_refs` rejects.
#[allow(clippy::deref_addrof)]
fn level_hook(irq: u32, high: bool) {
    // SAFETY: written once at start-up, before devices run; read-only after.
    if let Some(h) = unsafe { *(&raw const LEVEL_HOOK) } { h(irq, high); }
}

impl IrqSink for Gic {
    fn set_level(&mut self, irq: u32, high: bool) {
        if !self.valid(irq) || Self::bit(&self.level, irq) == high {
            return;
        }
        level_hook(irq, high);
        #[cfg(feature="pidebug")] crate::diagnostics::irq_event(3,irq,high as u32);
        if high { crate::perf::irq_assert(irq); }
        Self::put(&mut self.level, irq, high);
        if !high && !Self::bit(&self.latch, irq) { crate::perf::irq_cancel(irq); }
        // A rising edge on an edge-triggered line latches it.
        if high && Self::bit(&self.edge, irq) {
            Self::put(&mut self.latch, irq, true);
        }
        self.refresh();
    }

    /// A device's one-cycle interrupt output. Latched only where ICDICFR
    /// says edge: a level-sensitive input is pending only while its line is
    /// high, and a pulse is high for a few P0 cycles, so on silicon it is
    /// gone long before the CPU could acknowledge it. Latching it whatever
    /// the configuration (as this did until 15 Dec 2026) delivered every
    /// OSTM or DMA-end interrupt an image left at its level-sensitive reset
    /// value, where silicon delivers none (notes/fidelity-review-20261212.md,
    /// "ICDICFR"). Every source the RZ/A1H firmware pulses is edge in table
    /// 7.3 (DMAINTn, OSTMn, RIIC TI/RI) and stock programs it so.
    fn pulse(&mut self, irq: u32) {
        if self.valid(irq) && Self::bit(&self.edge, irq) {
            level_hook(irq, true);
            #[cfg(feature="pidebug")] crate::diagnostics::irq_event(3,irq,1);
            crate::perf::irq_assert(irq);
            Self::put(&mut self.latch, irq, true);
            self.refresh();
        }
    }
}

pub struct Dist<'a>(&'a mut Gic);
pub struct Cpu<'a>(&'a mut Gic);

impl Device for Dist<'_> {
    fn name(&self) -> &'static str {
        "gic-dist"
    }
    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        self.0.dist_read(offset, size)
    }
    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        self.0.dist_write(offset, size, value)
    }
}

impl Device for Cpu<'_> {
    fn name(&self) -> &'static str {
        "gic-cpu"
    }
    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        self.0.cpu_read(offset, size)
    }
    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        self.0.cpu_write(offset, size, value)
    }
}

#[cfg(test)]
mod tests {
    use super::reg::*;
    use super::*;

    /// The GIC as the IC-7300's main image leaves it (from QEMU's state at
    /// its idle loop): distributor and CPU interface on, mask 0xf8, binary
    /// point 3, OSTM0 (134) edge at 0xf0 and MTU2 TGI3A (154) level at 0x10.
    fn as_firmware_sets_it_up() -> Gic {
        let mut g = Gic::new(587, 5);
        g.dist_write(ICDDCR, 4, 0);
        g.dist_write(ICDIPR + 134, 1, 0xf0);
        g.dist_write(ICDIPR + 152, 4, 0x10 << 16);
        g.dist_write(ICDICFR + 134 / 16 * 4, 4, 2 << ((134 % 16) * 2));
        g.dist_write(ICDISER + 4 * 4, 4, (1 << (134 - 128)) | (1 << (154 - 128)));
        g.dist_write(ICDDCR, 4, 1);
        g.cpu_write(ICCPMR, 4, 0xf8);
        g.cpu_write(ICCBPR, 4, 3);
        g.cpu_write(ICCICR, 4, 1);
        g
    }

    /// Configure `id` edge-triggered, as firmware does for every source it
    /// expects a pulse from (a pulse on a level input is lost).
    fn edge(g: &mut Gic, id: u32) {
        let off = ICDICFR + id / 4;
        let v = g.dist_read(off, 1);
        g.dist_write(off, 1, v | 2 << (2 * (id % 4)));
    }

    /// The firmware's IRQ handler (0x200051b8 in IC-7300 v1.42): HPIR,
    /// then IAR, the handler, then EOIR with what IAR gave.
    fn take(g: &mut Gic) -> u32 {
        g.cpu_read(ICCHPIR, 4);
        g.cpu_read(ICCIAR, 4)
    }

    /// OHS's FRONT attach: byte writes of 01 to IDs 237..239 must read back
    /// (it refuses to attach otherwise); SGI/PPI targets stay read-only zero.
    #[test]
    fn spi_targets_read_back_as_written_and_sgi_ppi_targets_are_read_only() {
        let mut g = Gic::new(587, 5);
        assert_eq!(g.dist_read(ICDIPTR + 236, 4), 0, "reset value 0");
        for id in 237..240 { g.dist_write(ICDIPTR + id, 1, 1); }
        for id in 237..240 { assert_eq!(g.dist_read(ICDIPTR + id, 1), 1, "ID {id}"); }
        assert_eq!(g.dist_read(ICDIPTR + 236, 4), 0x0101_0100, "word view of the same bytes");
        assert_eq!(g.dist_read(ICDIPTR + 238, 2), 0x0101, "halfword view");
        g.dist_write(ICDIPTR + 32, 4, 0x0f0f_0f0f);
        assert_eq!(g.dist_read(ICDIPTR + 32, 4), 0x0303_0303, "two CPU interfaces' bits kept (stock writes 0x0f)");
        g.dist_write(ICDIPTR, 4, 0x0303_0303);
        g.dist_write(ICDIPTR + 28, 4, 0x0101_0101);
        assert_eq!(g.dist_read(ICDIPTR, 4), 0x0101_0101, "ICDIPTR0: this CPU, read-only");
        assert_eq!(g.dist_read(ICDIPTR + 16, 4), 0x0101_0101, "the PPIs 16-19 too");
        assert_eq!(g.dist_read(ICDIPTR + 28, 4), 0, "IDs 20-31 do not exist");
        assert_eq!(g.dist_read(ICDIPTR + 1020, 4), 0, "beyond the implemented lines");
    }

    /// The IC-9700's distributor as its census at the SD hook's hand-over
    /// read it (15 Dec 2026), against what stock E1.50 writes: SGIs enabled
    /// whatever ICDICER says; IDs 20-31 absent (stock's 0x78 priorities
    /// read 0); IDs 576-586 present though ICDICTR counts 576; ICDIPTR keeps
    /// two bits of stock's 0x0f; spi_status gives the raw input lines.
    #[test]
    fn the_distributor_reads_as_the_ic9700_census_found_it() {
        let mut g = Gic::new(587, 5);
        g.dist_write(ICDISER, 4, 1);
        g.dist_write(ICDICER, 4, !0);
        assert_eq!(g.dist_read(ICDISER, 4), 0xffff, "SGIs stay enabled; PPIs 16-19 off");
        g.dist_write(ICDIPR + 16, 4, 0x7878_7878);
        g.dist_write(ICDIPR + 20, 4, 0x7878_7878);
        g.dist_write(ICDIPR + 28, 4, 0x7878_7878);
        assert_eq!(g.dist_read(ICDIPR + 16, 4), 0x7878_7878, "PPIs 16-19");
        assert_eq!(g.dist_read(ICDIPR + 20, 4), 0, "IDs 20-23 absent");
        assert_eq!(g.dist_read(ICDIPR + 28, 4), 0, "IDs 28-31 absent");
        g.dist_write(ICDISER, 4, 0xfff0_0000);
        assert_eq!(g.dist_read(ICDISER, 4), 0xffff, "nor can they be enabled");
        g.dist_write(ICDIPR + 576, 4, 0x7878_7878);
        g.dist_write(ICDIPR + 584, 4, 0x7878_7878);
        assert_eq!(g.dist_read(ICDIPR + 576, 4), 0x7878_7878, "576-579 exist");
        assert_eq!(g.dist_read(ICDIPR + 584, 4), 0x0078_7878, "584-586 exist, 587 does not");
        g.dist_write(ICDICFR + 4 * 36, 4, 0x5555_5555);
        assert_eq!(g.dist_read(ICDICFR + 4 * 36, 4), 0x0015_5555, "ICDICFR36 as silicon");
        assert_eq!(g.dist_read(ICDICTR, 4), 0xfc31);
        g.dist_write(ICDIPTR + 236, 4, 0x0f0f_0f0f);
        assert_eq!(g.dist_read(ICDIPTR + 236, 4), 0x0303_0303);
        // spi_status: the line, enabled or not, level or edge.
        g.set_level(239, true);
        g.set_level(134, true);
        assert_eq!(g.dist_read(0xd04 + 4 * 6, 4), 1 << 15, "spi_status6 holds 224-255");
        assert_eq!(g.dist_read(0xd04 + 4 * 3, 4), 1 << 6, "spi_status3 holds 128-159");
        g.set_level(239, false);
        assert_eq!(g.dist_read(0xd04 + 4 * 6, 4), 0);
    }

    #[test]
    fn an_spi_configured_n_n_is_reported_once() {
        let mut g = Gic::new(587, 5);
        g.dist_write(ICDICFR + 4 * 4, 4, 0x5555_5555);
        g.dist_write(ICDICFR + 4, 4, 0);
        assert_eq!(g.take_nn_spi(), None, "table 7.4's values, and PPIs, are not");
        let w = ICDICFR + 4 * (237 / 16);
        let v = g.dist_read(w, 4) & !(0x3f << (2 * (237 % 16)));
        g.dist_write(w, 4, v);
        assert_eq!(g.take_nn_spi(), Some(237));
        assert_eq!(g.take_nn_spi(), None, "once");
        g.dist_write(ICDICFR + 4 * 4, 4, 0);
        assert_eq!(g.take_nn_spi(), None, "once a run");
    }

    #[test]
    fn identifies_as_a_pl390_with_the_lines_asked_for() {
        let mut g = Gic::new(587, 5);
        assert_eq!(g.dist_read(ICDICTR, 4), 0xfc31, "as the IC-9700's PL390 reads it");
        assert_eq!(g.dist_read(ICDIIDR, 4), 0x43b);
        assert_eq!(g.cpu_read(ICCIIDR, 4), 0x3901_043b);
        assert_eq!(g.dist_read(0xfe0, 4), 0x90);
        assert_eq!(g.dist_read(0xffc, 4), 0xb1);
        // Five priority bits: the low three read as zero.
        g.dist_write(ICDIPR + 200, 1, 0x7f);
        assert_eq!(g.dist_read(ICDIPR + 200, 1), 0x78);
        assert_eq!(g.dist_read(ICDIPR + 200, 4), 0x78, "as a word");
        // Beyond the implemented lines: RAZ/WI.
        g.dist_write(ICDISER + 4 * 20, 4, !0);
        assert_eq!(g.dist_read(ICDISER + 4 * 20, 4), 0);
    }

    #[test]
    fn edge_interrupt_runs_the_handshake() {
        let mut g = as_firmware_sets_it_up();
        assert!(!g.irq_line());
        assert_eq!(take(&mut g), SPURIOUS, "nothing pending");
        g.pulse(134);
        assert!(g.irq_line());
        assert_eq!(g.cpu_read(ICCHPIR, 4), 134);
        assert_eq!(take(&mut g), 134);
        assert!(!g.irq_line(), "active, no longer pending");
        assert_eq!(g.cpu_read(ICCRPR, 4), 0xf0);
        assert_eq!(g.dist_read(ICDABR + 16, 4), 1 << 6);
        // A second tick while the first is still being handled waits.
        g.pulse(134);
        assert!(!g.irq_line());
        g.cpu_write(ICCEOIR, 4, 134);
        assert_eq!(g.cpu_read(ICCRPR, 4), 0xff);
        assert!(g.irq_line(), "the second tick, now that the first has ended");
        assert_eq!(take(&mut g), 134);
        g.cpu_write(ICCEOIR, 4, 134);
        assert!(!g.irq_line());
        // Several edges before an acknowledge are one interrupt.
        g.pulse(134);
        g.pulse(134);
        assert_eq!(take(&mut g), 134);
        g.cpu_write(ICCEOIR, 4, 134);
        assert_eq!(take(&mut g), SPURIOUS);
    }

    #[test]
    fn level_interrupt_lasts_until_the_device_drops_it() {
        let mut g = as_firmware_sets_it_up();
        g.set_level(154, true);
        assert_eq!(take(&mut g), 154);
        assert!(!g.irq_line(), "active and pending: not signalled again");
        assert_eq!(g.dist_read(ICDISPR + 16, 4), 1 << (154 - 128));
        g.cpu_write(ICCEOIR, 4, 154);
        assert!(g.irq_line(), "the handler ended without clearing the device");
        assert_eq!(take(&mut g), 154);
        g.set_level(154, false);
        g.cpu_write(ICCEOIR, 4, 154);
        assert!(!g.irq_line());
        assert_eq!(g.dist_read(ICDISPR + 16, 4), 0);
        // ICPR does not end a level interrupt whose line is high.
        g.set_level(154, true);
        g.dist_write(ICDICPR + 16, 4, 1 << (154 - 128));
        assert!(g.irq_line());
    }

    #[test]
    fn masks_and_enables_gate_the_line() {
        let mut g = as_firmware_sets_it_up();
        g.pulse(134);
        assert!(g.irq_line());
        g.cpu_write(ICCPMR, 4, 0xf0);
        assert!(!g.irq_line(), "priority 0xf0 is not below a mask of 0xf0");
        g.cpu_write(ICCPMR, 4, 0xf8);
        g.dist_write(ICDICER + 16, 4, 1 << 6);
        assert!(!g.irq_line(), "disabled, still pending");
        assert_eq!(g.dist_read(ICDISPR + 16, 4), 1 << 6);
        g.dist_write(ICDISER + 16, 4, 1 << 6);
        g.cpu_write(ICCICR, 4, 0);
        assert!(!g.irq_line());
        assert_eq!(take(&mut g), SPURIOUS);
        g.cpu_write(ICCICR, 4, 1);
        g.dist_write(ICDDCR, 4, 0);
        assert!(!g.irq_line());
        g.dist_write(ICDDCR, 4, 1);
        assert!(g.irq_line());
        // Pending cleared by software.
        g.dist_write(ICDICPR + 16, 4, 1 << 6);
        assert!(!g.irq_line());
    }

    #[test]
    fn higher_priority_preempts_and_nests() {
        let mut g = as_firmware_sets_it_up();
        g.pulse(134);
        assert_eq!(take(&mut g), 134);
        // The MTU2 tick at 0x10 preempts the OS tick at 0xf0.
        g.set_level(154, true);
        assert!(g.irq_line());
        assert_eq!(take(&mut g), 154);
        assert_eq!(g.cpu_read(ICCRPR, 4), 0x10);
        // A second 0xf0 cannot preempt anything now.
        g.dist_write(ICDIPR + 140, 1, 0xf0);
        g.dist_write(ICDISER + 16, 4, 1 << 12);
        edge(&mut g, 140);
        g.pulse(140);
        assert!(!g.irq_line());
        g.set_level(154, false);
        g.cpu_write(ICCEOIR, 4, 154);
        assert_eq!(g.cpu_read(ICCRPR, 4), 0xf0, "back to the OS tick's priority");
        assert!(!g.irq_line(), "140 has the same group priority as 134, which is running");
        g.cpu_write(ICCEOIR, 4, 134);
        assert!(g.irq_line());
        assert_eq!(take(&mut g), 140);
    }

    #[test]
    fn ties_go_to_the_lowest_id_and_binary_point_groups_priorities() {
        let mut g = as_firmware_sets_it_up();
        for id in [300, 301] {
            g.dist_write(ICDIPR + id, 1, 0x40);
            g.dist_write(ICDISER + id / 32 * 4, 4, 1 << (id % 32));
            edge(&mut g, id);
        }
        g.pulse(301);
        g.pulse(300);
        assert_eq!(take(&mut g), 300);
        // 0x38 differs from 0x40 only below a binary point of 6 (group
        // priority bit 7 alone): no preemption.
        g.cpu_write(ICCBPR, 4, 6);
        g.dist_write(ICDIPR + 302, 1, 0x38);
        g.dist_write(ICDISER + 302 / 32 * 4, 4, 1 << (302 % 32));
        edge(&mut g, 302);
        g.pulse(302);
        assert!(!g.irq_line());
        g.cpu_write(ICCBPR, 4, 2);
        assert!(g.irq_line());
        // Below what five bits allow, a write is ignored, as on the
        // IC-9700's PL390 (15 Dec 2026): not clamped to 2, as GICv2 would.
        g.cpu_write(ICCBPR, 4, 3);
        g.cpu_write(ICCBPR, 4, 0);
        assert_eq!(g.cpu_read(ICCBPR, 4), 3, "stock's 3 survives a write of 0");
        g.cpu_write(ICCBPR, 4, 1);
        assert_eq!(g.cpu_read(ICCBPR, 4), 3);
        g.cpu_write(ICCBPR, 4, 2);
        assert_eq!(g.cpu_read(ICCBPR, 4), 2, "the minimum itself takes");
    }

    /// 705E140 sets each interrupt's configuration with a byte
    /// read-modify-write of ICDICFR (0x201245d0): it must move that byte's
    /// four IDs and no others, and read back the same lane. Before, the
    /// byte was taken as the whole word, and the WLAN module's edge
    /// interrupt (445) came out level-sensitive.
    #[test]
    fn configuration_bytes_move_only_their_own_lanes() {
        let mut g = as_firmware_sets_it_up();
        g.dist_write(ICDISER + 445 / 32 * 4, 4, 1 << (445 % 32));
        let word = ICDICFR + 445 / 16 * 4;
        g.dist_write(word, 4, 0x5555_5555);
        // 445 is pair 13 of its word: byte 3, pair 1 within it.
        let byte = word + 3;
        let v = g.dist_read(byte, 1);
        assert_eq!(v, 0x55, "its own lane, low-aligned");
        g.dist_write(byte, 1, (v & !(3 << 2)) | (3 << 2));
        assert_eq!(g.dist_read(word, 4), 0x5d55_5555, "445 edge, every other ID as it was");
        assert_eq!(g.dist_read(word + 2, 2), 0x5d55, "a halfword: its two lanes");
        g.dist_write(word + 2, 2, 0x5d55);
        assert_eq!(g.dist_read(word, 4), 0x5d55_5555);
        // Edge-triggered: a line held high is one interrupt, not a stream.
        g.set_level(445, true);
        assert_eq!(take(&mut g), 445);
        g.cpu_write(ICCEOIR, 4, 445);
        assert!(!g.irq_line(), "the line still high, but no new edge");
        g.set_level(445, false);
        g.set_level(445, true);
        assert_eq!(take(&mut g), 445, "the next edge");
    }

    #[test]
    fn software_generated_interrupts() {
        let mut g = as_firmware_sets_it_up();
        g.dist_write(ICDISER, 4, 0xffff);
        assert_eq!(g.dist_read(ICDICFR, 4), 0xaaaa_aaaa, "SGIs are edge");
        g.dist_write(ICDICFR, 4, 0);
        assert_eq!(g.dist_read(ICDICFR, 4), 0xaaaa_aaaa, "and read-only");
        g.dist_write(ICDSGIR, 4, (2 << 24) | 5);
        assert_eq!(take(&mut g), 5);
        g.cpu_write(ICCEOIR, 4, 5);
        g.dist_write(ICDSGIR, 4, (1 << 24) | 6);
        assert!(!g.irq_line(), "to every other CPU: there are none");
        g.dist_write(ICDSGIR, 4, (1 << 16) | 7);
        assert_eq!(take(&mut g), 7);
    }

    #[test]
    fn rising_edges_latch_on_edge_lines_only() {
        let mut g = as_firmware_sets_it_up();
        g.set_level(134, true);
        g.set_level(134, false);
        assert_eq!(take(&mut g), 134, "an edge line latches the rising edge");
        g.cpu_write(ICCEOIR, 4, 134);
        g.set_level(154, true);
        g.set_level(154, false);
        assert_eq!(take(&mut g), SPURIOUS, "a level line that fell is gone");
    }

    /// RZ/A1H manual table 7.2: ICDICFR0 (SGIs) reads H'AAAAAAAA and
    /// ICDICFR1-36 reset to H'55555555 (level, 1-N) until firmware writes
    /// table 7.4's values.
    #[test]
    fn interrupt_configuration_resets_as_the_manual_gives_it() {
        let mut g = Gic::new(587, 5);
        assert_eq!(g.dist_read(ICDICFR, 4), 0xaaaa_aaaa);
        // Except where IDs do not exist (20-31, 587 up), as the IC-9700's
        // census reads them and table 7.4's settings already say.
        assert_eq!(g.dist_read(ICDICFR + 4, 4), 0x0000_0055, "ICDICFR1: PPIs 16-19");
        for w in 2..36 {
            assert_eq!(g.dist_read(ICDICFR + 4 * w, 4), 0x5555_5555, "ICDICFR{w}");
        }
        assert_eq!(g.dist_read(ICDICFR + 4 * 36, 4), 0x0015_5555, "ICDICFR36: 576-586");
        // Stock E1.50's OSTM word (table 7.4) reads back as written.
        g.dist_write(ICDICFR + 32, 4, 0x5555_f555);
        assert_eq!(g.dist_read(ICDICFR + 32, 4), 0x5555_f555);
    }

    /// A device's pulse on an input still level-sensitive (ICDICFR never
    /// written, or written level) is lost, as on silicon: an OSTM compare
    /// left at the reset configuration must never become pending.
    #[test]
    fn a_pulse_on_a_level_sensitive_input_is_lost() {
        let mut g = Gic::new(587, 5);
        g.dist_write(ICDIPR + 134, 1, 0xf0);
        g.dist_write(ICDISER + 4 * 4, 4, 1 << (134 - 128));
        g.dist_write(ICDDCR, 4, 1);
        g.cpu_write(ICCPMR, 4, 0xff);
        g.cpu_write(ICCICR, 4, 1);
        g.pulse(134);
        assert!(!g.irq_line(), "reset configuration is level: the pulse is gone");
        assert_eq!(g.dist_read(ICDISPR + 16, 4) & 1 << 6, 0, "not pending");
        assert_eq!(take(&mut g), SPURIOUS);
        // Programmed edge, as table 7.4 asks, the same pulse latches.
        g.dist_write(ICDICFR + 32, 4, 0x5555_f555);
        g.pulse(134);
        assert_eq!(take(&mut g), 134);
    }

    /// ohs9700 72f7de3's shape on silicon (15 Dec 2026): the tick (OSTM0,
    /// 134, edge, 0xF0) beside a level source at 0xE0 whose device status
    /// is never cleared. The level line is taken again at every EOI and,
    /// being the more urgent, wins every acknowledge: the tick stays
    /// pending for ever and the scheduler never ticks.
    #[test]
    fn a_level_line_never_quietened_starves_a_less_urgent_tick() {
        let mut g = Gic::new(587, 5);
        g.dist_write(ICDICFR + 32, 4, 0x5555_f555);
        g.dist_write(ICDIPR + 134, 1, 0xf0);
        g.dist_write(ICDIPR + 78, 1, 0xe0);
        g.dist_write(ICDISER + 4 * 2, 4, 1 << (78 - 64));
        g.dist_write(ICDISER + 4 * 4, 4, 1 << (134 - 128));
        g.dist_write(ICDDCR, 4, 1);
        g.cpu_write(ICCBPR, 4, 0);
        g.cpu_write(ICCICR, 4, 1);
        g.cpu_write(ICCPMR, 4, 0xff);
        g.set_level(78, true);
        g.pulse(134);
        for _ in 0..100 {
            assert_eq!(take(&mut g), 78, "the level source wins every time");
            g.cpu_write(ICCEOIR, 4, 78);
        }
        assert_ne!(g.dist_read(ICDISPR + 16, 4) & 1 << 6, 0, "the tick still waits");
        // Configured edge instead, the same held line is taken once.
        g.dist_write(ICDICER + 4 * 2, 4, 1 << (78 - 64));
        g.dist_write(ICDICFR + 4 * (78 / 16), 4, 0x5555_5555 | 2 << (2 * (78 % 16)));
        g.dist_write(ICDISER + 4 * 2, 4, 1 << (78 - 64));
        assert_eq!(take(&mut g), 134, "no new edge on 78: the tick runs");
    }

    /// Gap 18 (15 Dec 2026): a FreeRTOS port's front-panel input reached
    /// it under hv and not on the IC-9700. Whatever did it, the model must
    /// not deliver an SPI the distributor has disabled, however long its
    /// line stays high and however the rest is set up for it: SCIF4's RXI4
    /// (239) as stock leaves it - priority 0x10, CPU 0, level - but off.
    #[test]
    fn a_disabled_spi_with_its_line_high_never_reaches_the_cpu() {
        let mut g = as_firmware_sets_it_up();
        g.dist_write(ICDIPR + 236, 4, 0x1010_1000);
        g.dist_write(ICDIPTR + 236, 4, 0x0101_0100);
        g.set_level(239, true);
        assert_eq!(g.dist_read(ICDISPR + 28, 4), 1 << 15, "pending at the distributor");
        for _ in 0..3 {
            assert!(!g.irq_line(), "disabled: no IRQ");
            assert_eq!(g.cpu_read(ICCHPIR, 4), SPURIOUS, "not even the highest pending");
            assert_eq!(take(&mut g), SPURIOUS);
            g.cpu_write(ICCPMR, 4, 0xff);
        }
        g.dist_write(ICDISER + 28, 4, 1 << 15);
        assert!(g.irq_line(), "enabled: at once, the line being high");
        assert_eq!(take(&mut g), 239);
    }

    /// The same port attached 237-239 at 0xc0 (its IRQ_PRIO_DEFAULT) under
    /// FreeRTOS, whose critical sections raise the mask to 0x90: held off
    /// while the mask is up, taken when it falls back to 0xf8 (a write of
    /// 0xff, five bits), not before and not lost.
    #[test]
    fn a_priority_below_the_mask_waits_for_the_mask_to_fall() {
        let mut g = as_firmware_sets_it_up();
        g.dist_write(ICDIPR + 239, 1, 0xc0);
        g.dist_write(ICDISER + 28, 4, 1 << 15);
        g.cpu_write(ICCPMR, 4, 0x90);
        g.set_level(239, true);
        assert!(!g.irq_line(), "0xc0 is masked by 0x90");
        assert_eq!(take(&mut g), SPURIOUS);
        g.cpu_write(ICCPMR, 4, 0xc0);
        assert!(!g.irq_line(), "nor by an equal mask");
        g.cpu_write(ICCPMR, 4, 0xff);
        assert_eq!(g.cpu_read(ICCPMR, 4), 0xf8);
        assert!(g.irq_line());
        assert_eq!(take(&mut g), 239);
    }

    #[test]
    fn pages_as_devices() {
        let mut g = as_firmware_sets_it_up();
        let t = Ctx::default();
        g.pulse(134);
        assert_eq!(g.cpu().read(&t, ICCIAR, 4), 134);
        g.cpu().write(&t, ICCEOIR, 4, 134);
        assert_eq!(g.dist().read(&t, ICDDCR, 4), 1);
        assert_eq!(g.dist().name(), "gic-dist");
    }
    /// A GICv2 virtual CPU interface with four list registers, as the
    /// guest drives it: acknowledge takes the best pending register not
    /// blocked by an active one of equal or better priority, end of
    /// interrupt deactivates it. Only what the tests need of the real thing.
    struct Gicv {
        lr: [Lr; 4],
        npie: bool,
        writes: usize,
    }

    impl Gicv {
        fn new() -> Gicv {
            Gicv { lr: [Lr::default(); 4], npie: false, writes: 0 }
        }
        fn ack(&mut self) -> u32 {
            let running = self.lr.iter().filter(|l| l.active).map(|l| l.prio).min().unwrap_or(0xff);
            let best = (0..4).filter(|&n| self.lr[n].pending && !self.lr[n].active && self.lr[n].prio < running)
                .min_by_key(|&n| (self.lr[n].prio, self.lr[n].id));
            match best {
                Some(n) => {
                    self.lr[n].pending = false;
                    self.lr[n].active = true;
                    self.lr[n].id as u32
                }
                None => SPURIOUS,
            }
        }
        fn eoi(&mut self, id: u32) {
            if let Some(l) = self.lr.iter_mut().find(|l| l.active && l.id as u32 == id) {
                l.active = false;
            }
        }
        fn held(&self) -> Vec<(u16, bool, bool)> {
            let mut v: Vec<_> = self.lr.iter().filter(|l| l.pending || l.active).map(|l| (l.id, l.pending, l.active)).collect();
            v.sort();
            v
        }
    }

    impl ListRegs for Gicv {
        fn count(&self) -> usize {
            4
        }
        fn read(&mut self, n: usize) -> Lr {
            self.lr[n]
        }
        fn write(&mut self, n: usize, lr: Lr) {
            self.writes += 1;
            self.lr[n] = if lr.pending || lr.active { lr } else { Lr::default() };
        }
        fn refill_when_drained(&mut self, on: bool) {
            self.npie = on;
        }
    }

    /// The firmware's set-up with the CPU interface in hardware: only the
    /// distributor's half is the model's.
    fn with_list_regs() -> (Gic, Gicv) {
        let mut g = as_firmware_sets_it_up();
        g.use_list_regs(4);
        (g, Gicv::new())
    }

    /// One exit: observe, then whatever the devices do, then flush.
    fn exit(g: &mut Gic, hw: &mut Gicv, devices: impl FnOnce(&mut Gic)) -> bool {
        g.lr_observe(hw);
        devices(g);
        g.lr_flush(hw)
    }

    #[test]
    fn an_edge_goes_through_a_list_register_and_its_end_needs_no_exit() {
        let (mut g, mut hw) = with_list_regs();
        assert!(!g.irq_line(), "the hardware signals, not HCR_EL2.VI");
        assert!(exit(&mut g, &mut hw, |g| g.pulse(134)));
        assert_eq!(hw.held(), vec![(134, true, false)]);
        assert_eq!(hw.lr[0].prio, 0xf0);
        // The guest takes and ends it without trapping.
        assert_eq!(hw.ack(), 134);
        hw.eoi(134);
        assert!(!exit(&mut g, &mut hw, |_| {}));
        assert!(hw.held().is_empty());
        let mut acks = vec![];
        g.take_acks(|id| acks.push(id));
        assert_eq!(acks, vec![134]);
        assert_eq!(g.dist_read(ICDISPR + 16, 4), 0, "spent");
    }

    #[test]
    fn a_new_edge_while_active_becomes_active_and_pending() {
        let (mut g, mut hw) = with_list_regs();
        exit(&mut g, &mut hw, |g| g.pulse(134));
        assert_eq!(hw.ack(), 134);
        exit(&mut g, &mut hw, |g| g.pulse(134));
        assert_eq!(hw.held(), vec![(134, true, true)]);
        assert_eq!(g.dist_read(ICDABR + 16, 4), 1 << 6, "active, as the distributor shows it");
        hw.eoi(134);
        assert_eq!(hw.ack(), 134, "the second edge, taken once the first ended");
        hw.eoi(134);
        exit(&mut g, &mut hw, |_| {});
        assert!(hw.held().is_empty());
        let mut n = 0;
        g.take_acks(|_| n += 1);
        assert_eq!(n, 2);
    }

    #[test]
    fn a_level_line_stays_pending_while_high_and_goes_when_the_device_drops_it() {
        let (mut g, mut hw) = with_list_regs();
        exit(&mut g, &mut hw, |g| g.set_level(154, true));
        assert_eq!(hw.ack(), 154);
        // The handler's next access traps; the line is still high.
        exit(&mut g, &mut hw, |_| {});
        assert_eq!(hw.held(), vec![(154, true, true)], "active and pending, as a GIC holds it");
        // The access that clears the device.
        exit(&mut g, &mut hw, |g| g.set_level(154, false));
        assert_eq!(hw.held(), vec![(154, false, true)]);
        hw.eoi(154);
        exit(&mut g, &mut hw, |_| {});
        assert!(hw.held().is_empty());
        assert_eq!(hw.ack(), SPURIOUS);
    }

    #[test]
    fn disabling_clearing_or_a_falling_line_withdraws_what_was_not_yet_taken() {
        let (mut g, mut hw) = with_list_regs();
        exit(&mut g, &mut hw, |g| g.pulse(134));
        exit(&mut g, &mut hw, |g| g.dist_write(ICDICER + 16, 4, 1 << 6));
        assert!(hw.held().is_empty(), "disabled: withdrawn");
        assert_eq!(g.dist_read(ICDISPR + 16, 4), 1 << 6, "still pending in the distributor");
        exit(&mut g, &mut hw, |g| g.dist_write(ICDISER + 16, 4, 1 << 6));
        assert_eq!(hw.held(), vec![(134, true, false)], "enabled again: back");
        exit(&mut g, &mut hw, |g| g.dist_write(ICDICPR + 16, 4, 1 << 6));
        assert!(hw.held().is_empty(), "pending cleared");
        exit(&mut g, &mut hw, |g| g.set_level(154, true));
        exit(&mut g, &mut hw, |g| g.set_level(154, false));
        assert!(hw.held().is_empty(), "a level line that fell before it was taken");
        exit(&mut g, &mut hw, |g| {
            g.pulse(134);
            g.dist_write(ICDDCR, 4, 0);
        });
        assert!(hw.held().is_empty(), "the distributor off forwards nothing");
    }

    /// Through list registers, the same: a disabled SPI never enters one,
    /// whatever its line does, and enters at once when enabled.
    #[test]
    fn a_disabled_spi_never_enters_a_list_register() {
        let (mut g, mut hw) = with_list_regs();
        g.dist_write(ICDIPR + 239, 1, 0x10);
        for _ in 0..3 {
            exit(&mut g, &mut hw, |g| g.set_level(239, true));
            assert!(hw.held().is_empty());
            assert_eq!(hw.ack(), SPURIOUS);
        }
        exit(&mut g, &mut hw, |g| g.dist_write(ICDISER + 28, 4, 1 << 15));
        assert_eq!(hw.held(), vec![(239, true, false)]);
        assert_eq!(hw.lr[0].prio, 0x10);
    }

    /// A priority rewritten while the interrupt waits in a list register
    /// reaches the register. The hardware compares the register's own
    /// priority with GICV_PMR, so before this a guest that lowered a
    /// pending interrupt below its mask was still interrupted by it, at
    /// the old priority, until something else made the model rewrite it.
    #[test]
    fn a_priority_written_while_waiting_in_a_list_register_reaches_it() {
        let (mut g, mut hw) = with_list_regs();
        exit(&mut g, &mut hw, |g| g.set_level(154, true));
        assert_eq!((hw.lr[0].id, hw.lr[0].prio), (154, 0x10));
        let writes = hw.writes;
        exit(&mut g, &mut hw, |g| g.dist_write(ICDIPR + 152, 4, 0xc0 << 16));
        assert_eq!((hw.lr[0].id, hw.lr[0].prio, hw.lr[0].pending), (154, 0xc0, true));
        assert_eq!(hw.writes, writes + 1, "one write, for the priority");
        exit(&mut g, &mut hw, |_| {});
        assert_eq!(hw.writes, writes + 1, "and none when nothing changed");
    }

    #[test]
    fn more_than_four_wait_their_turn_best_first_and_ask_for_a_refill() {
        let (mut g, mut hw) = with_list_regs();
        for id in 300..306u32 {
            g.dist_write(ICDIPR + id, 1, 0x80 - 8 * (id - 300));
            g.dist_write(ICDISER + id / 32 * 4, 4, 1 << (id % 32));
            edge(&mut g, id);
        }
        exit(&mut g, &mut hw, |g| (300..306).for_each(|id| g.pulse(id)));
        assert_eq!(hw.held().iter().map(|h| h.0).collect::<Vec<_>>(), vec![302, 303, 304, 305], "the four best");
        assert!(hw.npie, "two left over: a maintenance interrupt when these drain");
        // The guest takes them all; the maintenance interrupt is an exit.
        for _ in 0..4 {
            let id = hw.ack();
            hw.eoi(id);
        }
        exit(&mut g, &mut hw, |_| {});
        assert_eq!(hw.held().iter().map(|h| h.0).collect::<Vec<_>>(), vec![300, 301]);
        assert!(!hw.npie);
        // A better one arriving while the registers are full of pending
        // ones evicts the worst.
        for id in [306u32, 307, 308] {
            g.dist_write(ICDIPR + id, 1, 0x60);
            g.dist_write(ICDISER + id / 32 * 4, 4, 1 << (id % 32));
            edge(&mut g, id);
        }
        exit(&mut g, &mut hw, |g| [306, 307, 308].iter().for_each(|&id| g.pulse(id)));
        g.dist_write(ICDIPR + 140, 1, 0x08);
        g.dist_write(ICDISER + 16, 4, 1 << 12);
        edge(&mut g, 140);
        exit(&mut g, &mut hw, |g| g.pulse(140));
        assert!(hw.held().iter().any(|h| h.0 == 140), "the best is in");
        assert!(!hw.held().iter().any(|h| h.0 == 300), "the worst made room");
        assert_eq!(g.dist_read(ICDISPR + 36, 4) & (1 << (300 % 32)), 1 << (300 % 32), "and is still pending");
    }
}
