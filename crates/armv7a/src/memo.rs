//! Direct dispatch through a memo of decoded instructions, one slot per
//! halfword of a physical code page, with specialised handlers for the
//! common forms.
//!
//! Why not blocks: the decoded-block cache paid a lookup, a validation and
//! a byte comparison per block, and the IC-705's blocks average about five
//! instructions, so it lost to plain decoding (notes/armv7a.md). Here the
//! fetch is unchanged (same page cache, same permissions, same aborts) and
//! the fetched bits are compared with the slot's copy before its handler is
//! used. A slot can therefore never be stale: DMA, host edits, CPU stores,
//! aliases and remaps all show up as a mismatch and a redecode, with no
//! invalidation protocol to get wrong. The decoders are pure functions of
//! the bits and the instruction set, so a slot is keyed by nothing else.
//!
//! Why specialised handlers that take and return the PC: the generic path
//! stores the instruction's address, the next address and the PC-read
//! value for every instruction, then re-reads them, and decodes the
//! operands again inside the shared helpers. For a register-only ALU
//! operation, an immediate-offset load or a branch none of that is needed,
//! so those forms (decided once, at decode) run without it. Anything that
//! reads or writes the PC as a register, sits in an IT block, or may fault
//! goes through the generic wrapper, which sets up the full state first.
use crate::alu::{self, shift_c};
use crate::decode::{Op, FAST, KEEP_C, SET_C};
use crate::{mmu, Bus, Cpu};
use alloc::boxed::Box;
use alloc::vec::Vec;

/// Direct dispatch's handler: runs the instruction at `pc` (whose condition
/// it checks itself) and returns the address of the next one.
pub(crate) type Fast = fn(&mut Cpu, &mut dyn Bus, &Op, u32) -> u32;

const SLOTS: usize = 2048;
/// Pages held at once, direct-mapped by physical page number and allocated
/// on first use, 64 KiB each (16 times the code they describe). 512 was
/// too few for the IC-705: its live code thrashed the map, and emptying a
/// page on every conflict cost more than the memo saved. At 4096 the 705
/// touches about 400 pages (26 MB) and no longer conflicts; a conflict only
/// costs redecoding, never correctness.
const PAGES: usize = 4096;

/// A memo page is for one physical page and one instruction set, so the
/// fetched bits alone say whether a slot holds the instruction: an empty
/// slot holds the decoded all-zero word of its instruction set, which is
/// exactly right if the code really is zero. That keeps the per-instruction
/// check to one comparison, with no valid or instruction-set flag.
pub(crate) struct Memo {
    tags: Vec<u32>,
    pages: Vec<Option<Box<[Op]>>>,
    zero: [Op; 2],
}

impl Memo {
    pub fn new() -> Self {
        Self { tags: Vec::new(), pages: Vec::new(), zero: [decode(false, 0), decode(true, 0)] }
    }

    /// The memo page for physical page `ppage` in one instruction set,
    /// emptied if it last held a different one.
    pub fn page(&mut self, ppage: u32, thumb: bool) -> *mut Op {
        if self.tags.is_empty() {
            self.tags.resize(PAGES, u32::MAX);
            self.pages.resize_with(PAGES, || None);
        }
        let key = ppage << 1 | thumb as u32;
        let i = key as usize & (PAGES - 1);
        let zero = self.zero[thumb as usize];
        let page = self.pages[i].get_or_insert_with(|| alloc::vec![zero; SLOTS].into_boxed_slice());
        if self.tags[i] != key {
            self.tags[i] = key;
            page.fill(zero);
        }
        page.as_mut_ptr()
    }
}

/// A memo slot's contents for `raw`: the decoded op, its A32 condition,
/// and the generic wrapper when the decoder chose no specialised handler.
#[cold]
fn decode(thumb: bool, raw: u32) -> Op {
    let mut d = if !thumb {
        let mut d = Cpu::decode_arm(raw);
        d.cond = crate::COND[(raw >> 28) as usize];
        d
    } else if raw >> 16 != 0 {
        Cpu::decode_t32(raw)
    } else {
        Cpu::decode_t16(raw)
    };
    if d.flags & FAST == 0 {
        d.fast = if thumb { generic_thumb } else { generic_arm };
    }
    d
}

/// The full per-instruction state the shared helpers expect, then the
/// decoded handler: what the plain interpreter does, minus the decode.
/// Never inlined: the specialised handlers fall back to it in tail
/// position, and inlined it made each of them save and restore four
/// registers on its fast path too.
#[inline(never)]
pub(crate) fn generic_arm(c: &mut Cpu, bus: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    c.cur = pc;
    c.next = pc.wrapping_add(4);
    c.r[15] = pc.wrapping_add(8);
    if d.cond & (1 << (c.nzcv >> 28)) != 0 {
        if let Err(a) = (d.run)(c, bus, d) {
            c.data_abort(a);
        }
    }
    c.next
}

/// As generic_arm, outside an IT block.
#[inline(never)]
pub(crate) fn generic_thumb(c: &mut Cpu, bus: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    c.cur = pc;
    c.next = pc.wrapping_add(d.len as u32);
    c.r[15] = pc.wrapping_add(4);
    c.exec_it = false;
    if let Err(a) = (d.run)(c, bus, d) {
        c.data_abort(a);
    }
    c.next
}

#[inline(always)]
fn passed(c: &Cpu, d: &Op) -> bool {
    d.cond & (1 << (c.nzcv >> 28)) != 0
}

/// Data processing with no PC operand or destination. `K`: 0 immediate,
/// 1 register, 2 register shifted by an immediate. Thumb forms only run
/// here outside IT blocks, so their implicit flag setting always applies.
fn dp<const OP: u32, const S: bool, const K: u8>(c: &mut Cpu, _: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    let next = pc.wrapping_add(d.len as u32);
    if !passed(c, d) {
        return next;
    }
    let (b, sc) = match K {
        0 => (d.imm, if d.flags & KEEP_C != 0 { c.carry() } else { d.flags & SET_C != 0 }),
        1 => (c.r[d.rm()], c.carry()),
        _ => shift_c(c.r[d.rm()], d.shift as u32, d.amount as u32, c.carry()),
    };
    let a = c.r[d.rn()];
    let cin = c.carry();
    // The adder with carry and overflow out (A2.2.1); the logical forms
    // keep V and take C from the shifter. Same results as Cpu::dp, without
    // its PC-destination path, which fast_dp has ruled out.
    let (r, arith) = match OP {
        alu::AND | alu::TST => (a & b, None),
        alu::EOR | alu::TEQ => (a ^ b, None),
        alu::SUB | alu::CMP => {
            let r = a.wrapping_sub(b);
            (r, Some((a >= b, ((a ^ b) & (a ^ r)) >> 31 != 0)))
        }
        alu::RSB => {
            let r = b.wrapping_sub(a);
            (r, Some((b >= a, ((a ^ b) & (b ^ r)) >> 31 != 0)))
        }
        alu::ADD | alu::CMN => {
            let (r, carry) = a.overflowing_add(b);
            (r, Some((carry, ((a ^ r) & (b ^ r)) >> 31 != 0)))
        }
        alu::ADC => { let (r, c, v) = alu::adc(a, b, cin); (r, Some((c, v))) }
        alu::SBC => { let (r, c, v) = alu::adc(a, !b, cin); (r, Some((c, v))) }
        alu::RSC => { let (r, c, v) = alu::adc(!a, b, cin); (r, Some((c, v))) }
        alu::ORR => (a | b, None),
        alu::MOV => (b, None),
        alu::BIC => (a & !b, None),
        alu::MVN => (!b, None),
        _ => (a | !b, None),
    };
    if S {
        c.nzcv = match arith {
            Some((carry, v)) => (r & 0x8000_0000) | ((r == 0) as u32) << 30 | (carry as u32) << 29 | (v as u32) << 28,
            None => (c.nzcv & 0x1000_0000) | (r & 0x8000_0000) | ((r == 0) as u32) << 30 | (sc as u32) << 29,
        };
    }
    if !(alu::TST..=alu::CMN).contains(&OP) {
        c.r[d.rd()] = r;
    }
    next
}

macro_rules! dp_row {
    ($s:expr, $k:expr) => {
        [
            dp::<0, $s, $k>, dp::<1, $s, $k>, dp::<2, $s, $k>, dp::<3, $s, $k>,
            dp::<4, $s, $k>, dp::<5, $s, $k>, dp::<6, $s, $k>, dp::<7, $s, $k>,
            dp::<8, $s, $k>, dp::<9, $s, $k>, dp::<10, $s, $k>, dp::<11, $s, $k>,
            dp::<12, $s, $k>, dp::<13, $s, $k>, dp::<14, $s, $k>, dp::<15, $s, $k>,
            dp::<16, $s, $k>,
        ]
    };
}

/// The specialised data-processing handler, unless a PC operand needs the
/// generic path (PC reads as an offset address; PC writes are branches or
/// exception returns).
pub(crate) fn fast_dp(op: u32, s: bool, kind: u32, rn: usize, rd: usize, rm: usize) -> Option<Fast> {
    const T: [[[Fast; 17]; 2]; 3] = [
        [dp_row!(false, 0), dp_row!(true, 0)],
        [dp_row!(false, 1), dp_row!(true, 1)],
        [dp_row!(false, 2), dp_row!(true, 2)],
    ];
    if rn == 15 || rd == 15 || (kind != 0 && rm == 15) || op > 16 {
        return None;
    }
    Some(T[kind as usize][s as usize][op as usize])
}

/// A32 B and BL. `d.imm` is the sign-extended byte offset from PC+8.
fn arm_b<const LINK: bool>(c: &mut Cpu, _: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    if !passed(c, d) {
        return pc.wrapping_add(4);
    }
    if LINK {
        c.r[14] = pc.wrapping_add(4);
    }
    pc.wrapping_add(8).wrapping_add(d.imm) & !3
}

pub(crate) fn fast_arm_b(link: bool) -> Fast {
    if link { arm_b::<true> } else { arm_b::<false> }
}

/// T1 B<cond> (conditions 0-13) and T2 B: `d.imm` is the offset from PC+4.
fn thumb_b<const COND: bool>(c: &mut Cpu, _: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    if COND && !c.passed((d.raw >> 8) & 15) {
        return pc.wrapping_add(2);
    }
    pc.wrapping_add(4).wrapping_add(d.imm) & !1
}

pub(crate) fn fast_thumb_b(conditional: bool) -> Fast {
    if conditional { thumb_b::<true> } else { thumb_b::<false> }
}

/// Single loads and stores' access kinds.
pub(crate) const WORD: u8 = 0;
pub(crate) const BYTE: u8 = 1;
pub(crate) const HALF: u8 = 2;
pub(crate) const SBYTE: u8 = 3;
pub(crate) const SHALF: u8 = 4;

/// A32 LDR/STR{,B,H}, LDRSB and LDRSH, offset, pre-indexed or post-indexed,
/// with an immediate (`d.imm`) or a register shifted by an immediate (`REG`)
/// offset. fast_arm_ls has already excluded the unprivileged forms, PC as
/// the data register and the writeback forms that are UNPREDICTABLE. Only
/// an aligned access inside one page that the TLB holds with permission,
/// backed by host memory and (for a store) not holding decoded code runs
/// here; anything else (devices, misses, faults, unaligned accesses) takes
/// the generic path, which makes the same access precisely and leaves the
/// registers alone until it has succeeded.
fn arm_ls<const LOAD: bool, const KIND: u8, const REG: bool>(c: &mut Cpu, bus: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    if !passed(c, d) {
        return pc.wrapping_add(4);
    }
    let i = d.raw;
    let (rn, rt) = (((i >> 16) & 15) as usize, ((i >> 12) & 15) as usize);
    let off = if REG { alu::shift(c.r[(i & 15) as usize], d.shift as u32, d.amount as u32, c.carry()) } else { d.imm };
    let base = if rn == 15 { pc.wrapping_add(8) & !3 } else { c.r[rn] };
    let offaddr = if i & (1 << 23) != 0 { base.wrapping_add(off) } else { base.wrapping_sub(off) };
    let pre = i & (1 << 24) != 0;
    let addr = if pre { offaddr } else { base };
    let size = match KIND { WORD => 4, HALF | SHALF => 2, _ => 1 };
    let need = match (LOAD, !c.privileged()) {
        (true, false) => mmu::PR,
        (true, true) => mmu::UR,
        (false, false) => mmu::PW,
        (false, true) => mmu::UW,
    };
    if addr & (size - 1) == 0 {
        if let Some(p) = c.host_span(addr, size, need) {
            unsafe {
                if LOAD {
                    c.r[rt] = match KIND {
                        WORD => u32::from_le((p as *const u32).read_unaligned()),
                        BYTE => *p as u32,
                        HALF => u16::from_le((p as *const u16).read_unaligned()) as u32,
                        SBYTE => *p as i8 as i32 as u32,
                        _ => u16::from_le((p as *const u16).read_unaligned()) as i16 as i32 as u32,
                    };
                } else {
                    let v = c.r[rt];
                    match KIND {
                        WORD => (p as *mut u32).write_unaligned(v.to_le()),
                        HALF => (p as *mut u16).write_unaligned((v as u16).to_le()),
                        _ => *p = v as u8,
                    }
                }
            }
            if !pre || i & (1 << 21) != 0 {
                c.r[rn] = offaddr;
            }
            return pc.wrapping_add(4);
        }
    }
    generic_arm(c, bus, d, pc)
}

macro_rules! ls_row {
    ($reg:expr) => {
        [
            [arm_ls::<false, WORD, $reg>, arm_ls::<false, BYTE, $reg>, arm_ls::<false, HALF, $reg>, arm_ls::<false, SBYTE, $reg>, arm_ls::<false, SHALF, $reg>],
            [arm_ls::<true, WORD, $reg>, arm_ls::<true, BYTE, $reg>, arm_ls::<true, HALF, $reg>, arm_ls::<true, SBYTE, $reg>, arm_ls::<true, SHALF, $reg>],
        ]
    };
}

/// The specialised single load or store for A32 encoding `i`, unless it
/// is an unprivileged form (LDRT and friends: post-indexed with W set),
/// transfers PC, or writes back to PC or to its own data register.
/// Stores of a signed kind do not exist and are never asked for.
pub(crate) fn fast_arm_ls(i: u32, kind: u8, reg: bool) -> Option<Fast> {
    const T: [[[Fast; 5]; 2]; 2] = [ls_row!(false), ls_row!(true)];
    let (pre, wback, load) = (i & (1 << 24) != 0, i & (1 << 21) != 0, i & (1 << 20) != 0);
    let (rn, rt, rm) = ((i >> 16) & 15, (i >> 12) & 15, i & 15);
    let writes_back = !pre || wback;
    if (!pre && wback) || rt == 15 || (reg && rm == 15) || (writes_back && (rn == 15 || rn == rt)) {
        return None;
    }
    Some(T[reg as usize][load as usize][kind as usize])
}

/// The permission a data access needs in the current mode.
#[inline(always)]
fn need(c: &Cpu, load: bool) -> u8 {
    match (load, !c.privileged()) {
        (true, false) => mmu::PR,
        (true, true) => mmu::UR,
        (false, false) => mmu::PW,
        (false, true) => mmu::UW,
    }
}

/// Addressing-mode bits in `Op::shift` for the Thumb single and block
/// transfers, whose generic handlers decode `raw` and leave the fields free.
pub(crate) const PRE: u8 = 1;
pub(crate) const ADD: u8 = 2;
pub(crate) const WBACK: u8 = 4;

/// The T16 and T32 single loads and stores: base `rn` (15: the aligned
/// PC, for a literal), data `rd`, offset `d.imm` or (`REG`) `rm` shifted
/// left by `d.amount`, addressing mode in `d.shift`. As arm_ls, only an
/// aligned host access runs here.
fn thumb_ls<const LOAD: bool, const KIND: u8, const REG: bool>(c: &mut Cpu, bus: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    let (rn, rt) = (d.rn(), d.rd());
    let off = if REG { c.r[d.rm()] << d.amount } else { d.imm };
    let base = if rn == 15 { pc.wrapping_add(4) & !3 } else { c.r[rn] };
    let offaddr = if d.shift & ADD != 0 { base.wrapping_add(off) } else { base.wrapping_sub(off) };
    let addr = if d.shift & PRE != 0 { offaddr } else { base };
    let size = match KIND { WORD => 4, HALF | SHALF => 2, _ => 1 };
    if addr & (size - 1) == 0 {
        if let Some(p) = c.host_span(addr, size, need(c, LOAD)) {
            unsafe {
                if LOAD {
                    c.r[rt] = match KIND {
                        WORD => u32::from_le((p as *const u32).read_unaligned()),
                        BYTE => *p as u32,
                        HALF => u16::from_le((p as *const u16).read_unaligned()) as u32,
                        SBYTE => *p as i8 as i32 as u32,
                        _ => u16::from_le((p as *const u16).read_unaligned()) as i16 as i32 as u32,
                    };
                } else {
                    let v = c.r[rt];
                    match KIND {
                        WORD => (p as *mut u32).write_unaligned(v.to_le()),
                        HALF => (p as *mut u16).write_unaligned((v as u16).to_le()),
                        _ => *p = v as u8,
                    }
                }
            }
            if d.shift & WBACK != 0 {
                c.r[rn] = offaddr;
            }
            return pc.wrapping_add(d.len as u32);
        }
    }
    generic_thumb(c, bus, d, pc)
}

macro_rules! thumb_ls_row {
    ($reg:expr) => {
        [
            [thumb_ls::<false, WORD, $reg>, thumb_ls::<false, BYTE, $reg>, thumb_ls::<false, HALF, $reg>, thumb_ls::<false, SBYTE, $reg>, thumb_ls::<false, SHALF, $reg>],
            [thumb_ls::<true, WORD, $reg>, thumb_ls::<true, BYTE, $reg>, thumb_ls::<true, HALF, $reg>, thumb_ls::<true, SBYTE, $reg>, thumb_ls::<true, SHALF, $reg>],
        ]
    };
}

/// Set `d` up for thumb_ls. The caller has ruled out PC as the data
/// register, the unprivileged and undefined forms, and stores of the
/// signed kinds; this rules out the UNPREDICTABLE writebacks.
pub(crate) fn fast_thumb_ls(d: &mut Op, load: bool, kind: u8, rn: usize, rt: usize, offset: Result<u32, (usize, u32)>, mode: u8) {
    const T: [[[Fast; 5]; 2]; 2] = [thumb_ls_row!(false), thumb_ls_row!(true)];
    if rt == 15 || (mode & WBACK != 0 && (rn == 15 || rn == rt)) {
        return;
    }
    let reg = match offset {
        Ok(imm) => {
            d.imm = imm;
            false
        }
        Err((rm, amount)) => {
            if rm == 15 || rm == 13 {
                return;
            }
            d.amount = amount as u8;
            d.regs = (d.regs & !0xf00) | (rm as u16) << 8;
            true
        }
    };
    d.regs = (d.regs & !0xff) | rn as u16 | (rt as u16) << 4;
    d.shift = mode;
    d.fast(Some(T[reg as usize][load as usize][kind as usize]));
}

/// LDM/STM in all three encodings, PUSH and POP: list in `d.imm`, base
/// `rn`, addressing mode in `d.shift`. Loads to PC interwork as the
/// generic path's do; the whole transfer must be one aligned host span.
fn block<const LOAD: bool, const THUMB: bool>(c: &mut Cpu, bus: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    let next = pc.wrapping_add(d.len as u32);
    if !THUMB && !passed(c, d) {
        return next;
    }
    let (list, rn) = (d.imm, d.rn());
    let bytes = 4 * list.count_ones();
    let base = c.r[rn];
    let start = match (d.shift & PRE != 0, d.shift & ADD != 0) {
        (false, true) => base,
        (true, true) => base.wrapping_add(4),
        (false, false) => base.wrapping_sub(bytes).wrapping_add(4),
        (true, false) => base.wrapping_sub(bytes),
    };
    let new_base = if d.shift & ADD != 0 { base.wrapping_add(bytes) } else { base.wrapping_sub(bytes) };
    if start & 3 == 0 {
        if let Some(p) = c.host_span(start, bytes, need(c, LOAD)) {
            let mut p = p as *mut u32;
            let mut l = list;
            if LOAD {
                // Writeback first: a base in the list takes the loaded value.
                if d.shift & WBACK != 0 && list & (1 << rn) == 0 {
                    c.r[rn] = new_base;
                }
                while l != 0 {
                    let r = l.trailing_zeros() as usize;
                    let v = unsafe { u32::from_le(p.read_unaligned()) };
                    p = unsafe { p.add(1) };
                    if r == 15 {
                        c.bx(v);
                        return c.next;
                    }
                    c.r[r] = v;
                    l &= l - 1;
                }
            } else {
                while l != 0 {
                    let r = l.trailing_zeros() as usize;
                    unsafe {
                        p.write_unaligned(c.r[r].to_le());
                        p = p.add(1);
                    }
                    l &= l - 1;
                }
                if d.shift & WBACK != 0 {
                    c.r[rn] = new_base;
                }
            }
            return next;
        }
    }
    if THUMB { generic_thumb(c, bus, d, pc) } else { generic_arm(c, bus, d, pc) }
}

/// Set `d` up for block, unless the transfer is empty, based on PC,
/// stores PC (whose value is PC-read-offset dependent), or writes back
/// a base that is also in the list of a store.
pub(crate) fn fast_block(d: &mut Op, thumb: bool, load: bool, rn: usize, list: u32, mode: u8) {
    if list == 0 || rn == 15 || (!load && list & 0x8000 != 0) || (!load && mode & WBACK != 0 && list & (1 << rn) != 0) {
        return;
    }
    d.imm = list;
    d.regs = (d.regs & !0xf) | rn as u16;
    d.shift = mode;
    d.fast(Some(match (thumb, load) {
        (false, false) => block::<false, false>,
        (false, true) => block::<true, false>,
        (true, false) => block::<false, true>,
        (true, true) => block::<true, true>,
    }));
}

/// A32 NOP, YIELD, SEV and DBG: no architectural effect with one core.
fn arm_nop(_: &mut Cpu, _: &mut dyn Bus, _: &Op, pc: u32) -> u32 {
    pc.wrapping_add(4)
}
pub(crate) const FAST_NOP: Fast = arm_nop;

/// A32 BX and BLX (register), Rm not PC.
fn arm_bx<const LINK: bool>(c: &mut Cpu, _: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    if !passed(c, d) {
        return pc.wrapping_add(4);
    }
    let v = c.r[(d.raw & 15) as usize];
    if LINK {
        c.r[14] = pc.wrapping_add(4);
    }
    c.bx(v);
    c.next
}
pub(crate) fn fast_arm_bx(link: bool) -> Fast {
    if link { arm_bx::<true> } else { arm_bx::<false> }
}

/// A32 MOVW and MOVT, Rd not PC: `d.imm` is the 16-bit value.
fn arm_movw<const TOP: bool>(c: &mut Cpu, _: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    if passed(c, d) {
        let r = &mut c.r[((d.raw >> 12) & 15) as usize];
        *r = if TOP { (*r & 0xffff) | d.imm << 16 } else { d.imm };
    }
    pc.wrapping_add(4)
}
pub(crate) fn fast_arm_movw(top: bool) -> Fast {
    if top { arm_movw::<true> } else { arm_movw::<false> }
}

/// T32 LSL/LSR/ASR/ROR (register), S as encoded (outside an IT block,
/// which is the only place fast handlers run, the 32-bit forms set flags
/// only when S says so).
fn t32_shift<const TY: u32>(c: &mut Cpu, _: &mut dyn Bus, d: &Op, pc: u32) -> u32 {
    let i = d.raw;
    let (rn, rd, rm) = (((i >> 16) & 15) as usize, ((i >> 8) & 15) as usize, (i & 15) as usize);
    let (v, carry) = shift_c(c.r[rn], TY, c.r[rm] & 0xff, c.carry());
    if i & (1 << 20) != 0 {
        c.nzcv = (c.nzcv & 0x1000_0000) | (v & 0x8000_0000) | ((v == 0) as u32) << 30 | (carry as u32) << 29;
    }
    c.r[rd] = v;
    pc.wrapping_add(4)
}
/// For `i` = 1111 1010 0 ty S Rn 1111 Rd 0000 Rm, none of them SP or PC.
pub(crate) fn fast_t32_shift(i: u32) -> Option<Fast> {
    const T: [Fast; 4] = [t32_shift::<0>, t32_shift::<1>, t32_shift::<2>, t32_shift::<3>];
    let bad = |r: u32| r == 13 || r == 15;
    if i & 0xff80_f0f0 != 0xfa00_f000 || bad((i >> 16) & 15) || bad((i >> 8) & 15) || bad(i & 15) {
        return None;
    }
    Some(T[((i >> 21) & 3) as usize])
}

impl Cpu {
    /// Run up to `budget` instructions through the memo, falling back to
    /// the precise path for a fetch through the bus or one that faults, an
    /// IT block, a misaligned ARM PC, or a wide Thumb instruction split
    /// across pages. Same contract as run_interpreted, which calls it.
    pub(crate) fn run_memo<B: Bus>(&mut self, bus: &mut B, budget: u32) -> u32 {
        let mut pc = self.r[15];
        let mut done = 0;
        while done < budget {
            if self.memo_ready(bus, pc) {
                let run = if self.t { Self::memo_page::<B, true> } else { Self::memo_page::<B, false> };
                (pc, done) = run(self, bus, pc, done, budget);
            } else {
                self.block_offset = done;
                done += 1;
                if self.t {
                    self.step_thumb(bus, pc);
                } else {
                    self.step_arm(bus, pc);
                }
                pc = self.next;
            }
            if self.block_exit {
                break;
            }
        }
        self.r[15] = pc;
        done
    }

    /// Whether the memo can run `pc`: its page is in the fetch cache,
    /// host-backed, and (Thumb) no IT block is active.
    #[inline(always)]
    fn memo_ready<B: Bus>(&mut self, bus: &mut B, pc: u32) -> bool {
        if (pc >> 12 != self.mmu.fpage || self.mmu.fthumb != self.t) && self.fetch_fill(bus, pc).is_err() {
            return false;
        }
        !self.mmu.fmemo.is_null() && !(self.t && (self.it & 0xf != 0 || pc & 0xfff == 0xffe)) && (self.t || pc & 3 == 0)
    }

    /// Run instructions while the memo can: across pages, until the budget,
    /// block_exit, an IT block, or a fetch the memo cannot serve. Every
    /// change of instruction set, mode or translation sets block_exit (a
    /// TLB flush included, see flush_tlb), so the fetch page, its memo and
    /// its watch flag are held in registers and only reloaded here when
    /// the PC leaves the page. Returns the next PC and the updated count.
    #[inline(never)]
    fn memo_page<B: Bus, const T: bool>(&mut self, bus: &mut B, mut pc: u32, mut done: u32, budget: u32) -> (u32, u32) {
        let mut page = self.mmu.fpage;
        let mut host = self.mmu.fhost;
        let mut memo = self.mmu.fmemo;
        let mut watch = self.mmu.fwatch;
        loop {
            let off = (pc & 0xfff) as usize;
            let slot = unsafe { &mut *memo.add(off >> 1) };
            let raw = if T {
                let hw = unsafe { u16::from_le((host.add(off) as *const u16).read_unaligned()) } as u32;
                if hw >= 0xe800 {
                    if off == 0xffe {
                        return (pc, done);
                    }
                    hw << 16 | unsafe { u16::from_le((host.add(off + 2) as *const u16).read_unaligned()) } as u32
                } else {
                    hw
                }
            } else {
                unsafe { u32::from_le((host.add(off) as *const u32).read_unaligned()) }
            };
            if slot.raw != raw {
                *slot = decode(T, raw);
            }
            if watch {
                self.check_watch(pc);
            }
            self.block_offset = done;
            done += 1;
            let op = unsafe { &*(slot as *const Op) };
            pc = (op.fast)(self, bus, op, pc);
            if self.block_exit || done >= budget || (T && self.it & 0xf != 0) {
                return (pc, done);
            }
            if pc >> 12 != page {
                // ARM PC writes all go through branch or bx, which align.
                if self.fetch_fill(bus, pc).is_err() || self.mmu.fmemo.is_null() || self.block_exit {
                    return (pc, done);
                }
                page = self.mmu.fpage;
                host = self.mmu.fhost;
                memo = self.mmu.fmemo;
                watch = self.mmu.fwatch;
            }
        }
    }
}
