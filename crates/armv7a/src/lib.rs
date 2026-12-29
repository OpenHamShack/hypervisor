//! A small, independent ARMv7-A interpreter: the Cortex-A9 as Icom's radio
//! firmware uses it, so that firmware can run unmodified on a PC.
//!
//! Why our own: this project is MIT and needs an engine it can ship, and an
//! engine driven through per-instruction hooks with an exit per interrupt
//! spends most of its wall time in those hooks. An interpreter that owns its
//! loop can take an interrupt between two instructions without leaving it.
//!
//! Written only from Arm's public documentation: ARM DDI 0406C (the ARMv7-A/R
//! Architecture Reference Manual), the Cortex-A9 TRM (DDI 0388) and its FPU
//! and NEON TRMs. No other emulator's source was read.
//!
//! Scope: one core, Secure state only (no Security/Virtualization extension
//! registers beyond what an A9 boot needs), little-endian data, ARM and
//! Thumb-2 instruction sets, VFPv3-D32 and the NEON the firmware executes,
//! the short-descriptor MMU. Guest time is not modelled here: the caller
//! counts instructions; [`Cpu::step`] runs exactly one and
//! [`Cpu::run_interpreted`] accepts an instruction budget, by direct
//! dispatch through a per-page memo (notes/armv7a.md has the figures against
//! the decoded-block cache this replaced, removed 29 Dec 2026).
#![no_std]

extern crate alloc;

mod alu;
mod arm;
pub mod cp15;
mod decode;
mod memo;
mod mmu;
mod neon;
mod ops;
mod thumb;
mod vfp;

pub use mmu::Region;

/// Everything outside the RAM/flash regions the CPU reads directly: devices,
/// and anything unmapped. Addresses are physical.
pub trait Bus {
    fn read(&mut self, addr: u32, size: u8) -> u32;
    fn write(&mut self, addr: u32, size: u8, value: u32);
    /// Before a block's device access, its zero-based instruction offset.
    /// Single-steppers and buses without a guest clock can ignore this.
    fn instruction_offset(&mut self, _offset: u32) {}
    /// After a data access through the bus: whether execution must return
    /// to the caller before the next instruction, because the access raised
    /// an interrupt, brought an event forward or faulted. Stopping is always
    /// correct (the default); a bus that knows its caller's deadline can let
    /// the CPU run on, which saves a full return per device access.
    fn stop_after_access(&mut self) -> bool { true }
}

impl<B: Bus + ?Sized> Bus for &mut B {
    fn read(&mut self, addr: u32, size: u8) -> u32 { (**self).read(addr, size) }
    fn write(&mut self, addr: u32, size: u8, value: u32) { (**self).write(addr, size, value) }
    fn instruction_offset(&mut self, offset: u32) { (**self).instruction_offset(offset) }
    fn stop_after_access(&mut self) -> bool { (**self).stop_after_access() }
}

pub const USR: u32 = 0x10;
pub const FIQ: u32 = 0x11;
pub const IRQ: u32 = 0x12;
pub const SVC: u32 = 0x13;
pub const MON: u32 = 0x16;
pub const ABT: u32 = 0x17;
pub const UND: u32 = 0x1b;
pub const SYS: u32 = 0x1f;

/// What one [`Cpu::step`] did, beyond running an instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Ran,
    /// WFI or WFE executed; PC is already past it.
    Wait,
    /// A watched address was executed (see [`Cpu::watch`]).
    Watch(u32),
}

/// A memory fault, before it becomes a Data or Prefetch Abort. `fs` is the
/// short-descriptor fault status with FS[4] already at bit 10.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Abort {
    pub fs: u32,
    pub addr: u32,
    pub write: bool,
    pub domain: u32,
}
pub(crate) type Res<T> = Result<T, Abort>;

/// Exception vector offsets (DDI 0406C B1.8.1).
const V_UNDEF: u32 = 0x04;
const V_SVC: u32 = 0x08;
const V_PABT: u32 = 0x0c;
const V_DABT: u32 = 0x10;
const V_IRQ: u32 = 0x18;
const V_FIQ: u32 = 0x1c;

/// For each condition code, a bit per NZCV value (N at bit 3) that passes.
const fn cond_table() -> [u16; 16] {
    let mut t = [0u16; 16];
    let mut c = 0;
    while c < 16 {
        let mut f = 0;
        while f < 16 {
            let (n, z, cy, v) = (f & 8 != 0, f & 4 != 0, f & 2 != 0, f & 1 != 0);
            let base = match c >> 1 {
                0 => z,
                1 => cy,
                2 => n,
                3 => v,
                4 => cy && !z,
                5 => n == v,
                6 => !z && n == v,
                _ => true,
            };
            // 0b1111 is "always" too (the unconditional space decodes it).
            let pass = if c >= 14 { true } else { base ^ (c & 1 != 0) };
            if pass {
                t[c] |= 1 << f;
            }
            f += 1;
        }
        c += 1;
    }
    t
}
const COND: [u16; 16] = cond_table();

fn bank(mode: u32) -> usize {
    match mode {
        FIQ => 1,
        IRQ => 2,
        SVC => 3,
        ABT => 4,
        UND => 5,
        MON => 6,
        _ => 0,
    }
}

pub struct Cpu {
    /// The registers of the current mode. While an instruction executes,
    /// r[15] reads as its address + 8 (ARM) or + 4 (Thumb); between steps it
    /// is the address of the next instruction.
    pub r: [u32; 16],
    /// N, Z, C, V at CPSR bits 31-28; the rest of the CPSR lives unpacked
    /// below because conditions and flag updates are on every hot path.
    nzcv: u32,
    q: bool,
    ge: u32,
    it: u32,
    e: bool,
    a: bool,
    i: bool,
    f: bool,
    t: bool,
    mode: u32,
    usr_r8_12: [u32; 5],
    fiq_r8_12: [u32; 5],
    /// SP and LR per bank; index 0 (User/System) is only live when saved.
    sp_lr: [[u32; 2]; 7],
    spsr: [u32; 7],
    pub cp15: cp15::Cp15,
    pub vfp: vfp::Vfp,
    mmu: mmu::Mmu,
    /// The local exclusive monitor: the address an LDREX tagged.
    excl: Option<u32>,
    /// The executing instruction's address and the next one's.
    cur: u32,
    next: u32,
    status: Step,
    watch: [u32; 32],
    nwatch: usize,
    /// One bit per (pc >> 1) & 1023 of every watch: a fetch from a watched
    /// page is usually not the watched instruction, and the full scan on
    /// each one was 3% of a profiled boot. With 64 bits, five marks in hot
    /// IC-705 boot code still let one fetch in thirteen on those pages
    /// through to the scan, and that was 3.6% again.
    watch_bits: [u64; 16],
    memo: memo::Memo,
    /// VFP arithmetic on the host's floating point where that is exact
    /// (vfp.rs, fp_arith_host). On by default.
    host_float: bool,
    block_exit: bool,
    block_offset: u32,
    exec_it: bool,
}

impl Default for Cpu {
    fn default() -> Self {
        Self::new()
    }
}

impl Cpu {
    /// The state out of reset: SVC mode, IRQ/FIQ/async aborts masked, ARM,
    /// PC 0, MMU and caches off.
    pub fn new() -> Self {
        Self {
            r: [0; 16],
            nzcv: 0,
            q: false,
            ge: 0,
            it: 0,
            e: false,
            a: true,
            i: true,
            f: true,
            t: false,
            mode: SVC,
            usr_r8_12: [0; 5],
            fiq_r8_12: [0; 5],
            sp_lr: [[0; 2]; 7],
            spsr: [0; 7],
            cp15: cp15::Cp15::new(),
            vfp: vfp::Vfp::new(),
            mmu: mmu::Mmu::new(),
            excl: None,
            cur: 0,
            next: 0,
            status: Step::Ran,
            watch: [0; 32],
            nwatch: 0,
            watch_bits: [0; 16],
            memo: memo::Memo::new(),
            host_float: true,
            block_exit: false,
            block_offset: 0,
            exec_it: false,
        }
    }

    /// Back a physical range with host memory the CPU reads and writes
    /// directly. `base` and `size` must be 4 KiB aligned.
    ///
    /// # Safety
    /// `ptr` must stay valid for `size` bytes for the life of this CPU. Other
    /// parties (DMA models) may write it between steps.
    pub unsafe fn map(&mut self, base: u32, size: u32, ptr: *mut u8) {
        self.mmu.add(Region { base, size, ptr });
        self.flush_tlb();
    }

    /// Use the host's floating point for VFP add, subtract, multiply and
    /// divide where it gives the soft path's exact result and flags (the
    /// default), or the soft path always. For checking one against the
    /// other; the results are the same either way.
    #[doc(hidden)]
    pub fn set_host_float(&mut self, on: bool) {
        self.host_float = on;
    }

    /// Report [`Step::Watch`] whenever `pc` executes. At most 32.
    pub fn watch(&mut self, pc: u32) {
        if self.nwatch < self.watch.len() {
            self.watch[self.nwatch] = pc;
            self.nwatch += 1;
            self.watch_bits[((pc >> 7) & 15) as usize] |= 1 << ((pc >> 1) & 63);
            self.mmu.fetch_invalidate();
            self.invalidate_code();
        }
    }

    pub fn cpsr(&self) -> u32 {
        self.nzcv
            | (self.q as u32) << 27
            | (self.it & 3) << 25
            | self.ge << 16
            | (self.it >> 2) << 10
            | (self.e as u32) << 9
            | (self.a as u32) << 8
            | (self.i as u32) << 7
            | (self.f as u32) << 6
            | (self.t as u32) << 5
            | self.mode
    }

    /// Write the whole CPSR, banking registers on a mode change. This is the
    /// exception-return and debugger path, not MSR (which may not change the
    /// execution state bits).
    pub fn set_cpsr(&mut self, v: u32) {
        if (self.cpsr() ^ v) & 0xff != 0 {
            self.block_exit = true;
        }
        self.nzcv = v & 0xf000_0000;
        self.q = v & (1 << 27) != 0;
        self.it = ((v >> 25) & 3) | ((v >> 10) & 0x3f) << 2;
        self.ge = (v >> 16) & 15;
        self.e = v & (1 << 9) != 0;
        self.a = v & (1 << 8) != 0;
        self.i = v & (1 << 7) != 0;
        self.f = v & (1 << 6) != 0;
        self.t = v & (1 << 5) != 0;
        self.switch_mode(v & 0x1f);
    }

    pub fn mode(&self) -> u32 {
        self.mode
    }
    pub fn thumb(&self) -> bool {
        self.t
    }
    pub fn pc(&self) -> u32 {
        self.r[15]
    }
    pub fn set_pc(&mut self, pc: u32) {
        self.r[15] = pc;
    }
    /// The current mode's SPSR (User/System have none and read 0).
    pub fn spsr(&self) -> u32 {
        self.spsr[bank(self.mode)]
    }
    pub fn set_spsr(&mut self, v: u32) {
        let b = bank(self.mode);
        if b != 0 {
            self.spsr[b] = v;
        }
    }
    /// Whether an asserted IRQ line would be taken now.
    pub fn irq_enabled(&self) -> bool {
        !self.i
    }
    /// The last execution call reached MMIO, a code write or a control-state
    /// boundary. Lets a host check device faults only where they can arise.
    pub fn stopped_block(&self) -> bool { self.block_exit }

    /// Take an IRQ between two instructions (CPSR.I must be clear).
    pub fn take_irq(&mut self) {
        let ret = self.r[15].wrapping_add(4);
        self.enter(V_IRQ, IRQ, ret);
    }
    pub fn take_fiq(&mut self) {
        let ret = self.r[15].wrapping_add(4);
        self.enter(V_FIQ, FIQ, ret);
    }

    pub(crate) fn switch_mode(&mut self, new: u32) {
        let old = self.mode;
        if old == new {
            return;
        }
        let (ob, nb) = (bank(old), bank(new));
        if ob != nb {
            self.sp_lr[ob] = [self.r[13], self.r[14]];
            [self.r[13], self.r[14]] = self.sp_lr[nb];
        }
        if old == FIQ && new != FIQ {
            self.fiq_r8_12.copy_from_slice(&self.r[8..13]);
            self.r[8..13].copy_from_slice(&self.usr_r8_12);
        } else if new == FIQ && old != FIQ {
            self.usr_r8_12.copy_from_slice(&self.r[8..13]);
            self.r[8..13].copy_from_slice(&self.fiq_r8_12);
        }
        self.mode = new;
        self.block_exit = true;
        // The fetch cache was filled for one privilege level.
        self.mmu.fetch_invalidate();
    }

    /// Exception entry (DDI 0406C B1.8.3), without the Security Extensions'
    /// SCR routing: everything is taken to its own mode, in this state.
    pub(crate) fn enter(&mut self, vector: u32, mode: u32, lr: u32) {
        self.block_exit = true;
        let spsr = self.cpsr();
        self.switch_mode(mode);
        self.spsr[bank(mode)] = spsr;
        self.r[14] = lr;
        self.i = true;
        if mode == FIQ {
            self.f = true;
        }
        if matches!(mode, FIQ | IRQ | ABT) {
            self.a = true;
        }
        self.it = 0;
        let sctlr = self.cp15.sctlr;
        self.t = sctlr & (1 << 30) != 0;
        self.e = sctlr & (1 << 25) != 0;
        let base = if sctlr & (1 << 13) != 0 { 0xffff_0000 } else { self.cp15.vbar & !0x1f };
        self.next = base.wrapping_add(vector);
        self.r[15] = self.next;
    }

    /// UNDEFINED: the preferred return address is the instruction itself;
    /// LR is that + 4 in ARM state and + 2 in Thumb (B1.9.6), whatever the
    /// instruction's length.
    pub(crate) fn undefined(&mut self) {
        let lr = self.cur.wrapping_add(if self.t { 2 } else { 4 });
        self.enter(V_UNDEF, UND, lr);
    }

    pub(crate) fn svc(&mut self) {
        let lr = self.next;
        self.enter(V_SVC, SVC, lr);
    }

    fn data_abort(&mut self, a: Abort) {
        self.cp15.dfsr = a.fs | (a.domain << 4) | (a.write as u32) << 11;
        self.cp15.dfar = a.addr;
        let lr = self.cur.wrapping_add(8);
        self.enter(V_DABT, ABT, lr);
    }

    fn prefetch_abort(&mut self, a: Abort, pc: u32) {
        self.cp15.ifsr = a.fs;
        self.cp15.ifar = a.addr;
        self.cur = pc;
        self.enter(V_PABT, ABT, pc.wrapping_add(4));
    }

    #[inline(always)]
    pub(crate) fn passed(&self, cond: u32) -> bool {
        COND[cond as usize] & (1 << (self.nzcv >> 28)) != 0
    }
    #[inline(always)]
    pub(crate) fn carry(&self) -> bool {
        self.nzcv & (1 << 29) != 0
    }
    #[inline(always)]
    pub(crate) fn set_nz(&mut self, v: u32) {
        self.nzcv = (self.nzcv & 0x3000_0000) | (v & 0x8000_0000) | ((v == 0) as u32) << 30;
    }
    #[inline(always)]
    pub(crate) fn set_nzc(&mut self, v: u32, c: bool) {
        self.nzcv = (self.nzcv & 0x1000_0000) | (v & 0x8000_0000) | ((v == 0) as u32) << 30 | (c as u32) << 29;
    }
    #[inline(always)]
    pub(crate) fn set_nzcv(&mut self, v: u32, c: bool, ov: bool) {
        self.nzcv = (v & 0x8000_0000) | ((v == 0) as u32) << 30 | (c as u32) << 29 | (ov as u32) << 28;
    }

    pub(crate) fn privileged(&self) -> bool {
        self.mode != USR
    }

    /// BranchWritePC: a jump that keeps the instruction set.
    #[inline(always)]
    pub(crate) fn branch(&mut self, v: u32) {
        self.next = if self.t { v & !1 } else { v & !3 };
    }
    /// BXWritePC: bit 0 selects the instruction set.
    #[inline(always)]
    pub(crate) fn bx(&mut self, v: u32) {
        // Only a change of instruction set ends a block: the memo page is
        // keyed on T, while a same-state BX is just a branch (every op that
        // can write PC is already a block end). Stopping on each one sent
        // every function return back to the host loop, about one exit per
        // nine guest instructions through the 705's boot.
        if (v & 1 != 0) != self.t {
            self.block_exit = true;
        }
        if v & 1 != 0 {
            self.t = true;
            self.next = v & !1;
        } else {
            self.t = false;
            self.next = v & !3;
        }
    }
    /// ALUWritePC: interworking in ARM state, a plain branch in Thumb (A2.3.1).
    #[inline(always)]
    pub(crate) fn alu_write_pc(&mut self, v: u32) {
        if self.t { self.branch(v) } else { self.bx(v) }
    }

    /// Write a register from a data-processing result.
    #[inline(always)]
    pub(crate) fn set_alu(&mut self, rd: usize, v: u32) {
        if rd == 15 { self.alu_write_pc(v) } else { self.r[rd] = v }
    }
    /// Write a register from a load: loads to PC interwork (LoadWritePC).
    #[inline(always)]
    pub(crate) fn set_load(&mut self, rd: usize, v: u32) {
        if rd == 15 { self.bx(v) } else { self.r[rd] = v }
    }

    /// The User-mode view of a register, for LDM/STM with ^ and SRS-style
    /// accesses from another mode.
    pub(crate) fn user_reg(&self, i: usize) -> u32 {
        match i {
            8..=12 if self.mode == FIQ => self.usr_r8_12[i - 8],
            13 | 14 if bank(self.mode) != 0 => self.sp_lr[0][i - 13],
            _ => self.r[i],
        }
    }
    pub(crate) fn set_user_reg(&mut self, i: usize, v: u32) {
        match i {
            8..=12 if self.mode == FIQ => self.usr_r8_12[i - 8] = v,
            13 | 14 if bank(self.mode) != 0 => self.sp_lr[0][i - 13] = v,
            _ => self.r[i] = v,
        }
    }
    /// Register `i` as `mode` sees it, whatever the current mode: the
    /// banked file for a checker or a debugger (r15 is the current PC).
    pub fn reg_of(&self, mode: u32, i: usize) -> u32 {
        match i {
            8..=12 if (mode == FIQ) != (self.mode == FIQ) => {
                if mode == FIQ { self.fiq_r8_12[i - 8] } else { self.usr_r8_12[i - 8] }
            }
            13 | 14 if bank(mode) != bank(self.mode) => self.sp_lr[bank(mode)][i - 13],
            15 => self.pc(),
            _ => self.r[i],
        }
    }
    /// Set register `i` as `mode` sees it.
    pub fn set_reg_of(&mut self, mode: u32, i: usize, v: u32) {
        match i {
            8..=12 if (mode == FIQ) != (self.mode == FIQ) => {
                if mode == FIQ { self.fiq_r8_12[i - 8] = v } else { self.usr_r8_12[i - 8] = v }
            }
            13 | 14 if bank(mode) != bank(self.mode) => self.sp_lr[bank(mode)][i - 13] = v,
            15 => self.set_pc(v),
            _ => self.r[i] = v,
        }
    }
    /// SPSR of an exception mode (User/System have none and read 0).
    pub fn spsr_of(&self, mode: u32) -> u32 {
        self.spsr[bank(mode)]
    }
    pub fn set_spsr_of(&mut self, mode: u32, v: u32) {
        if bank(mode) != 0 {
            self.spsr[bank(mode)] = v;
        }
    }

    /// SP of another mode (SRS).
    pub(crate) fn bank_sp(&self, mode: u32) -> u32 {
        if bank(mode) == bank(self.mode) { self.r[13] } else { self.sp_lr[bank(mode)][0] }
    }
    pub(crate) fn set_bank_sp(&mut self, mode: u32, v: u32) {
        if bank(mode) == bank(self.mode) { self.r[13] = v } else { self.sp_lr[bank(mode)][0] = v }
    }

    /// CPSRWriteByInstr (B1.3.3): MSR and CPS. Execution state bits (IT, J,
    /// T) are never written this way; User mode may change only the flags,
    /// GE and E.
    pub(crate) fn write_cpsr_by_instr(&mut self, v: u32, mask: u32) {
        let privileged = self.privileged();
        if mask & 8 != 0 {
            self.nzcv = v & 0xf000_0000;
            self.q = v & (1 << 27) != 0;
        }
        if mask & 4 != 0 {
            self.ge = (v >> 16) & 15;
        }
        if mask & 2 != 0 {
            self.e = v & (1 << 9) != 0;
            if privileged {
                self.a = v & (1 << 8) != 0;
            }
        }
        if mask & 1 != 0 && privileged {
            self.block_exit = true;
            self.i = v & (1 << 7) != 0;
            self.f = v & (1 << 6) != 0;
            let m = v & 0x1f;
            if bank(m) != 0 || m == USR || m == SYS {
                self.switch_mode(m);
            }
        }
    }

    /// Exception return: CPSR from SPSR, then a branch (B1.8.10).
    pub(crate) fn exception_return(&mut self, pc: u32) {
        let spsr = self.spsr();
        self.set_cpsr(spsr);
        self.branch(pc);
    }

    pub(crate) fn flush_tlb(&mut self) {
        // Direct dispatch holds the fetch page in registers between
        // instructions and relies on this to look again.
        self.block_exit = true;
        self.mmu.flush();
        self.invalidate_code();
    }

    /// End the current block on an instruction-cache or branch-predictor
    /// maintenance op, or a cache/alignment/control SCTLR change: direct
    /// dispatch re-reads every instruction's bytes from host memory on every
    /// fetch (memo.rs), so correctness never depended on this, but it keeps
    /// the same block boundaries the removed decoded-block cache had.
    pub(crate) fn invalidate_code(&mut self) {
        self.block_exit = true;
    }

    /// Run one instruction (or take the abort it causes), by direct
    /// dispatch: the path the radios run, so the unit tests check the code
    /// that ships.
    #[inline]
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Step {
        self.run_interpreted(bus, 1).1
    }

    /// Direct instruction dispatch under an event budget: the only engine
    /// path now (notes/armv7a.md records the decoded-block cache this
    /// replaced and why it lost).
    #[inline]
    pub fn run_interpreted<B: Bus>(&mut self, bus: &mut B, budget: u32) -> (u32, Step) {
        self.block_exit = false;
        // A status other than Ran is only ever set through stop(), which
        // also sets block_exit, so the loop tests one flag per instruction.
        self.status = Step::Ran;
        let done = self.run_memo(bus, budget);
        (done, self.status)
    }

    /// End the current run with `status` (a wait or a watchpoint).
    #[inline(always)]
    pub(crate) fn stop(&mut self, status: Step) {
        self.status = status;
        self.block_exit = true;
    }

    // run_memo's fallback when the memo cannot serve `pc`: a fetch through
    // devices, or (Thumb) a wide instruction split across pages. The
    // precise fetch path here, not a speculative one, so no extra device
    // reads or faults happen before the condition is known to pass.
    #[inline(always)]
    fn step_arm<B: Bus>(&mut self, bus: &mut B, pc: u32) {
        let insn = match self.fetch32(bus, pc) {
            Ok(i) => i,
            Err(a) => return self.prefetch_abort(a, pc),
        };
        if self.mmu.fwatch {
            self.check_watch(pc);
        }
        self.cur = pc;
        self.next = pc.wrapping_add(4);
        self.r[15] = pc.wrapping_add(8);
        let cond = insn >> 28;
        if cond < 14 && !self.passed(cond) {
            return;
        }
        if let Err(a) = self.exec_arm(bus, insn) {
            self.data_abort(a);
        }
    }

    #[inline(always)]
    fn step_thumb<B: Bus>(&mut self, bus: &mut B, pc: u32) {
        let hw = match self.fetch16(bus, pc) {
            Ok(i) => i,
            Err(a) => return self.prefetch_abort(a, pc),
        };
        if self.mmu.fwatch {
            self.check_watch(pc);
        }
        self.cur = pc;
        self.r[15] = pc.wrapping_add(4);
        let wide = hw >= 0xe800;
        let insn = if wide {
            match self.fetch16(bus, pc.wrapping_add(2)) {
                Ok(lo) => {
                    self.next = pc.wrapping_add(4);
                    hw << 16 | lo
                }
                Err(a) => return self.prefetch_abort(a, pc),
            }
        } else {
            self.next = pc.wrapping_add(2);
            hw
        };
        // Inside an IT block the condition comes from ITSTATE and the block
        // advances whether or not this instruction passes.
        let it = self.it;
        if it & 0xf != 0 {
            let cond = it >> 4;
            self.it = if it & 7 == 0 { 0 } else { (it & 0xe0) | ((it << 1) & 0x1f) };
            if !self.passed(cond) {
                return;
            }
        }
        let r = if wide { self.exec_t32(bus, insn) } else { self.exec_t16(bus, insn, it & 0xf != 0) };
        if let Err(a) = r {
            self.data_abort(a);
        }
    }

    pub(crate) fn watched_page(&self, page: u32) -> bool {
        self.watch[..self.nwatch].iter().any(|w| w >> 12 == page)
    }

    #[inline(always)]
    fn check_watch(&mut self, pc: u32) {
        if self.watch_bits[((pc >> 7) & 15) as usize] & (1 << ((pc >> 1) & 63)) != 0 {
            self.check_watch_list(pc);
        }
    }

    #[cold]
    fn check_watch_list(&mut self, pc: u32) {
        if self.watch[..self.nwatch].contains(&pc) {
            self.stop(Step::Watch(pc));
        }
    }
}
