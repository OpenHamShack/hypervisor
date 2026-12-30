//! RXv1 interpreter (RX610 and RX210 cores), independently derived from
//! Renesas R01US0032EJ0130, R01UH0032EJ0120 and R01UH0037EJ0150. See
//! README.md for provenance, timing and limitations.
#![no_std]

mod decode;
mod execute;
mod float;
pub use decode::{Instruction, Op, Operand, Size, decode};

pub mod psw {
    pub const C: u32 = 1;
    pub const Z: u32 = 2;
    pub const S: u32 = 4;
    pub const O: u32 = 8;
    pub const I: u32 = 1 << 16;
    pub const U: u32 = 1 << 17;
    pub const PM: u32 = 1 << 20;
    // The whole IPL[3:0] field; RX610 implements only its low three bits
    // (IPL[3] reserved), which Core::ipl_mask applies.
    pub const IPL: u32 = 15 << 24;
    pub const MASK: u32 = C | Z | S | O | I | U | PM | IPL;
}

/// Physical byte addresses. Numeric halfwords/longwords are big endian
/// unless the board sets LITTLE_ENDIAN (the data arrangement its MDE pin or
/// option-setting memory selects; hardware manual 2.5 of either part).
/// Override the width methods for MMIO: one read16 must be one device access.
/// Instruction fetches use peek8; they must never acknowledge device state.
/// Boards must report access failures through their own bus-error/ICU logic.
pub trait Bus {
    /// Data endianness. Instructions are always fetched in little-endian
    /// order; only a big-endian bus needs decode's per-byte lane swap.
    const LITTLE_ENDIAN: bool = false;
    fn read8(&mut self, addr: u32) -> u8;
    fn write8(&mut self, addr: u32, value: u8);
    fn peek8(&self, addr: u32) -> Option<u8>;
    fn read16(&mut self, addr: u32) -> u16 {
        let b = [self.read8(addr), self.read8(addr.wrapping_add(1))];
        if Self::LITTLE_ENDIAN {
            u16::from_le_bytes(b)
        } else {
            u16::from_be_bytes(b)
        }
    }
    fn read32(&mut self, addr: u32) -> u32 {
        let b: [u8; 4] = core::array::from_fn(|i| self.read8(addr.wrapping_add(i as u32)));
        if Self::LITTLE_ENDIAN {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        }
    }
    fn write16(&mut self, addr: u32, value: u16) {
        let b = if Self::LITTLE_ENDIAN {
            value.to_le_bytes()
        } else {
            value.to_be_bytes()
        };
        for (i, b) in b.into_iter().enumerate() {
            self.write8(addr.wrapping_add(i as u32), b);
        }
    }
    fn write32(&mut self, addr: u32, value: u32) {
        let b = if Self::LITTLE_ENDIAN {
            value.to_le_bytes()
        } else {
            value.to_be_bytes()
        };
        for (i, b) in b.into_iter().enumerate() {
            self.write8(addr.wrapping_add(i as u32), b);
        }
    }
    fn peek16(&self, addr: u32) -> Option<u16> {
        let b = [self.peek8(addr)?, self.peek8(addr.wrapping_add(1))?];
        Some(if Self::LITTLE_ENDIAN {
            u16::from_le_bytes(b)
        } else {
            u16::from_be_bytes(b)
        })
    }
    fn peek32(&self, addr: u32) -> Option<u32> {
        let b = [
            self.peek8(addr)?,
            self.peek8(addr.wrapping_add(1))?,
            self.peek8(addr.wrapping_add(2))?,
            self.peek8(addr.wrapping_add(3))?,
        ];
        Some(if Self::LITTLE_ENDIAN {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        })
    }
}

/// What differs between the RXv1 parts this crate runs. Everything else in
/// the instruction set is common to both.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Core {
    /// Highest interrupt priority level: the NMI level and the only fast
    /// interrupt level (RX610 7, three IPL bits; RX210 15, four).
    pub max_level: u8,
    /// Single-precision FPU and FPSW. Without one, the floating-point
    /// instructions are undefined and FPSW reads as zero.
    pub fpu: bool,
    /// MVTIPL is implemented (RX210 2.2.2.5 and its privileged list), not
    /// an undefined instruction as on RX610.
    pub mvtipl: bool,
}
impl Core {
    /// R01UH0032EJ0120 chapter 2.
    pub const RX610: Self = Self {
        max_level: 7,
        fpu: true,
        mvtipl: false,
    };
    /// R01UH0037EJ0150 chapter 2: eight control registers (no FPSW), four
    /// IPL bits, IPL set to 15 by NMI.
    pub const RX210: Self = Self {
        max_level: 15,
        fpu: false,
        mvtipl: true,
    };
    pub(crate) const fn ipl_mask(self) -> u32 {
        (self.max_level as u32) << 24
    }
    pub(crate) const fn psw_mask(self) -> u32 {
        psw::MASK & !psw::IPL | self.ipl_mask()
    }
}

/// Inclusive physical address range; unused slots have start > end.
#[derive(Clone, Copy, Debug)]
pub struct CodeRange {
    pub start: u32,
    pub end: u32,
}
impl CodeRange {
    pub const EMPTY: Self = Self { start: 1, end: 0 };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exception {
    Undefined,
    Privileged,
    Access,
    FloatingPoint,
    Nmi,
    Trap(u8),
}
impl Exception {
    fn vector(self, intb: u32) -> u32 {
        match self {
            Self::Undefined => 0xffff_ffdc,
            Self::Privileged => 0xffff_ffd0,
            Self::Access => 0xffff_ffd4,
            Self::FloatingPoint => 0xffff_ffe4,
            Self::Nmi => 0xffff_fff8,
            Self::Trap(n) => intb.wrapping_add(n as u32 * 4),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupt {
    pub vector: u8,
    pub level: u8,
    pub fast: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Instruction,
    StringIteration,
    Interrupt(Interrupt),
    Exception(Exception),
    Waiting,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    pub pc: u32,
    pub cycles: u32,
    pub event: Event,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Fetch { pc: u32, address: u32 },
    InvalidCacheSize,
}

#[derive(Clone, Copy)]
struct Entry {
    pc: u32,
    epoch: u64,
    instruction: Instruction,
}
impl Entry {
    const EMPTY: Self = Self {
        pc: 0,
        epoch: 0,
        instruction: Instruction::EMPTY,
    };
}

/// Architectural state. R0 aliases the currently selected stack pointer.
/// Call set_psw when changing stack selection; use set_isp/set_usp for the
/// banked stacks. Undefined reset register values are deterministically zero.
pub struct Cpu<const CACHE: usize = 1024> {
    pub r: [u32; 16],
    pub pc: u32,
    psw: u32,
    isp: u32,
    usp: u32,
    pub intb: u32,
    pub bpc: u32,
    pub bpsw: u32,
    pub fintv: u32,
    pub fpsw: u32,
    pub acc: u64,
    pub cycles: u64,
    pub retired: u64,
    pub waiting: bool,
    pending: Option<Interrupt>,
    nmi: bool,
    core: Core,
    cache: [Entry; CACHE],
    epoch: u64,
    /// First and last byte (inclusive) of every instruction decoded into
    /// the cache since it was last flushed; `cached.0 > cached.1` when
    /// none. A write outside it cannot make a cached decode stale.
    cached: (u64, u64),
    code: [CodeRange; 4],
}
impl<const CACHE: usize> Default for Cpu<CACHE> {
    fn default() -> Self {
        Self::new()
    }
}
impl<const CACHE: usize> Cpu<CACHE> {
    /// An RX610 core, as this crate was first written for.
    pub const fn new() -> Self {
        Self::with_core(Core::RX610)
    }
    pub const fn with_core(core: Core) -> Self {
        Self {
            r: [0; 16],
            pc: 0,
            psw: 0,
            isp: 0,
            usp: 0,
            intb: 0,
            bpc: 0,
            bpsw: 0,
            fintv: 0,
            fpsw: 0x100,
            acc: 0,
            cycles: 0,
            retired: 0,
            waiting: false,
            pending: None,
            nmi: false,
            core,
            cache: [Entry::EMPTY; CACHE],
            epoch: 1,
            cached: (u64::MAX, 0),
            code: [
                CodeRange {
                    start: 0,
                    end: u32::MAX,
                },
                CodeRange::EMPTY,
                CodeRange::EMPTY,
                CodeRange::EMPTY,
            ],
        }
    }
    pub fn psw(&self) -> u32 {
        self.psw
    }
    pub fn core(&self) -> Core {
        self.core
    }
    pub fn isp(&self) -> u32 {
        if self.psw & psw::U == 0 {
            self.r[0]
        } else {
            self.isp
        }
    }
    pub fn usp(&self) -> u32 {
        if self.psw & psw::U != 0 {
            self.r[0]
        } else {
            self.usp
        }
    }
    pub fn set_isp(&mut self, v: u32) {
        self.isp = v;
        if self.psw & psw::U == 0 {
            self.r[0] = v;
        }
    }
    pub fn set_usp(&mut self, v: u32) {
        self.usp = v;
        if self.psw & psw::U != 0 {
            self.r[0] = v;
        }
    }
    pub fn set_psw(&mut self, mut value: u32) {
        value &= self.core.psw_mask();
        if value & psw::PM != 0 {
            value |= psw::U;
        }
        if (value ^ self.psw) & psw::U != 0 {
            if self.psw & psw::U != 0 {
                self.usp = self.r[0];
                self.r[0] = self.isp;
            } else {
                self.isp = self.r[0];
                self.r[0] = self.usp;
            }
        }
        self.psw = value;
    }
    pub fn reset<B: Bus>(&mut self, bus: &mut B) {
        self.r = [0; 16];
        self.set_psw(0);
        self.set_isp(0);
        self.set_usp(0);
        self.intb = 0;
        self.bpc = 0;
        self.bpsw = 0;
        self.fintv = 0;
        self.fpsw = 0x100;
        self.acc = 0;
        self.waiting = false;
        self.pending = None;
        self.nmi = false;
        self.cycles = 0;
        self.retired = 0;
        self.flush_cache();
        self.pc = bus.read32(0xffff_fffc);
    }
    /// Board supplies its winning ICU request. Clear with None if deasserted.
    /// A returned Interrupt event is the acknowledgement; no implicit repoll.
    /// Fast requests must have the core's highest level (RX610 7, RX210 15).
    /// Invalid levels are not accepted.
    pub fn interrupt(&mut self, request: Option<Interrupt>) {
        self.pending = request;
    }
    pub fn nmi(&mut self) {
        self.nmi = true;
    }
    pub fn code_ranges(&mut self, ranges: [CodeRange; 4]) {
        self.code = ranges;
        self.flush_cache();
    }
    pub fn flush_cache(&mut self) {
        self.cached = (u64::MAX, 0);
        self.epoch = self.epoch.wrapping_add(1);
        if self.epoch == 0 {
            self.cache.fill(Entry::EMPTY);
            self.epoch = 1;
        }
    }
    /// Must also be called for DMA, debugger, ROM replacement and board writes.
    /// Conservatively invalidates all entries, in O(1), on code overlap.
    ///
    /// Only a write that could touch something actually decoded counts:
    /// a chip whose RAM is a code range (the RX210 Front CPU's is) but
    /// whose program runs from ROM would otherwise flush the whole cache
    /// on every stack push, and re-decode its hot loop after each one -
    /// that was an eighth of the 7610 Front CPU's run time.
    pub fn invalidate(&mut self, addr: u32, bytes: u32) {
        if bytes == 0 {
            return;
        }
        let (lo, hi) = self.cached;
        let last = addr as u64 + bytes as u64 - 1;
        // A write that wraps past the top of the address space is treated
        // as reaching everything, as it was before this check.
        if last <= u32::MAX as u64 && (last < lo || addr as u64 > hi) {
            return;
        }
        let end = addr.wrapping_add(bytes - 1);
        if self.code.iter().any(|r| {
            r.start <= r.end
                && (if end < addr {
                    addr <= r.end || r.start <= end
                } else {
                    addr <= r.end && r.start <= end
                })
        }) {
            self.flush_cache();
        }
    }
    fn store<B: Bus>(&mut self, bus: &mut B, addr: u32, value: u32, size: Size) {
        self.invalidate(addr, size.bytes());
        match size {
            Size::B | Size::Ub => bus.write8(addr, value as u8),
            Size::W | Size::Uw => bus.write16(addr, value as u16),
            Size::L => bus.write32(addr, value),
        }
    }
    fn push<B: Bus>(&mut self, bus: &mut B, value: u32) {
        self.r[0] = self.r[0].wrapping_sub(4);
        self.store(bus, self.r[0], value, Size::L);
    }
    fn pop<B: Bus>(&mut self, bus: &mut B) -> u32 {
        let value = bus.read32(self.r[0]);
        self.r[0] = self.r[0].wrapping_add(4);
        value
    }
    fn enter<B: Bus>(
        &mut self,
        bus: &mut B,
        vector: u32,
        return_pc: u32,
        level: Option<u8>,
        fast: bool,
    ) {
        let saved = self.psw;
        self.set_psw(self.psw & !(psw::U | psw::PM | psw::I));
        if fast {
            self.bpsw = saved;
            self.bpc = return_pc;
            self.pc = self.fintv;
        } else {
            self.push(bus, saved);
            self.push(bus, return_pc);
            self.pc = bus.read32(vector);
        }
        if let Some(level) = level {
            self.psw = (self.psw & !psw::IPL) | ((level as u32) << 24 & self.core.ipl_mask());
        }
        self.waiting = false;
    }
    /// Inject a synchronous board access exception before the next instruction.
    pub fn exception<B: Bus>(&mut self, bus: &mut B, e: Exception) {
        self.enter(
            bus,
            e.vector(self.intb),
            self.pc,
            if e == Exception::Nmi {
                Some(self.core.max_level)
            } else {
                None
            },
            false,
        );
    }
    #[inline]
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<Step, Fault> {
        if CACHE == 0 {
            return Err(Fault::InvalidCacheSize);
        }
        let pc = self.pc;
        let (cycles, event) = if self.nmi {
            self.nmi = false;
            self.exception(bus, Exception::Nmi);
            (6, Event::Exception(Exception::Nmi))
        } else if let Some(irq) = self.pending.filter(|irq| {
            irq.level > 0
                && irq.level <= self.core.max_level
                && (!irq.fast || irq.level == self.core.max_level)
                && self.psw & psw::I != 0
                && irq.level as u32 > ((self.psw & psw::IPL) >> 24)
        }) {
            self.pending = None;
            self.enter(
                bus,
                self.intb.wrapping_add(irq.vector as u32 * 4),
                pc,
                Some(irq.level),
                irq.fast,
            );
            (if irq.fast { 3 } else { 6 }, Event::Interrupt(irq))
        } else if self.waiting {
            (1, Event::Waiting)
        } else {
            let slot = (pc as usize ^ (pc as usize >> 10)) % CACHE;
            let entry = self.cache[slot];
            let inst = if entry.epoch == self.epoch && entry.pc == pc {
                entry.instruction
            } else {
                let inst = decode(bus, pc)?;
                self.cache[slot] = Entry {
                    pc,
                    epoch: self.epoch,
                    instruction: inst,
                };
                let last = pc as u64 + (inst.len as u64).max(1) - 1;
                // One that runs off the top of the address space wraps to
                // address 0, so the span then starts there.
                let first = if last > u32::MAX as u64 { 0 } else { pc as u64 };
                self.cached = (self.cached.0.min(first), self.cached.1.max(last));
                inst
            };
            let (cycles, event) = self.execute(bus, inst);
            if event == Event::Instruction {
                self.retired = self.retired.wrapping_add(1);
            }
            (cycles, event)
        };
        self.cycles = self.cycles.wrapping_add(cycles as u64);
        Ok(Step { pc, cycles, event })
    }
    /// Bounded cycle slice. May overshoot by one instruction; WAIT consumes the
    /// remaining budget without repeated fetch. Board polls ICU between slices.
    pub fn run<B: Bus>(&mut self, bus: &mut B, budget: u64) -> Result<u64, Fault> {
        let start = self.cycles;
        while self.cycles.wrapping_sub(start) < budget {
            let step = self.step(bus)?;
            if step.event == Event::Waiting {
                self.cycles = start.wrapping_add(budget);
                break;
            }
        }
        Ok(self.cycles.wrapping_sub(start))
    }
}
