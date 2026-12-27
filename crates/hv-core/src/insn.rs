//! Emulating the guest loads and stores a data abort gives no syndrome
//! for (ISV=0): LDM/STM and PUSH/POP, LDRD/STRD, and the single-register
//! forms with base write-back, in ARM and Thumb-2.
//!
//! The CPU describes a trapped single load or store in ESR_EL2, so most
//! MMIO needs no decoding. For these it does not, and the instruction has
//! to be fetched and carried out here: every register it names, every
//! address it touches (an LDM may run from RAM into a device or back), the
//! base write-back, and a load into the PC. Execution is in architectural
//! order (lowest register to lowest address), which is the order a device
//! sees the accesses in on the part.
//!
//! Decoding is pure and the effects go through two small traits, so it is
//! all tested on the build host with instruction words from the
//! assembler. What is refused (None from the decoders): anything that is
//! not a load or store, the LDM/STM forms with the S bit (user-bank
//! transfer, exception return), exclusives, and a Thumb-1 single
//! load/store, which always has a syndrome.
//!
//! The data abort itself says the instruction passed its condition, so
//! the condition field is not looked at.

/// The guest's registers as the instruction sees them, in its own mode.
pub trait Regs {
    /// R0-R14 of the current mode; R15 reads as the architecture's PC
    /// value for the instruction (its address + 8 in ARM, + 4 in Thumb).
    fn get(&self, r: u8) -> u32;
    /// R0-R14. A write to R15 is never made through this: see `Exec`.
    fn set(&mut self, r: u8, v: u32);
    /// APSR.C, for RRX.
    fn carry(&self) -> bool;
    fn thumb(&self) -> bool;
}

/// Guest memory by virtual address: RAM or a device.
pub trait Mem {
    fn load(&mut self, va: u32, size: u8) -> Result<u32, Fault>;
    fn store(&mut self, va: u32, size: u8, value: u32) -> Result<(), Fault>;
}

/// An access the caller could not complete (no translation, say). The
/// instruction is abandoned part-way; the caller reports and stops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    pub va: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shift {
    Lsl,
    Lsr,
    Asr,
    Ror,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Offset {
    Imm(u32),
    /// Rm shifted by an immediate (`amount` as encoded: LSR/ASR #0 mean
    /// 32, ROR #0 means RRX).
    Reg { rm: u8, shift: Shift, amount: u8 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// LDR/STR and friends, or LDRD/STRD when `rt2` is given.
    Single {
        load: bool,
        size: u8,
        signed: bool,
        rt: u8,
        rt2: Option<u8>,
        rn: u8,
        offset: Offset,
        /// U: the offset is added (else subtracted).
        add: bool,
        /// P: the access is at the offset address (else at Rn).
        index: bool,
        /// The offset address is written back to Rn.
        wback: bool,
    },
    /// LDM/STM: increment (after or before) or decrement (after or before).
    Multi { load: bool, rn: u8, list: u16, increment: bool, before: bool, wback: bool },
}

/// What happens after the instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exec {
    /// On to the next instruction.
    Next,
    /// The PC was loaded: go there, in Thumb state if `thumb` (an
    /// interworking load, as LDR PC and LDM with the PC do on ARMv7).
    Branch { pc: u32, thumb: bool },
}

const PC: u8 = 15;

fn bit(w: u32, n: u32) -> bool {
    w & (1 << n) != 0
}

fn shift_of(t: u32) -> Shift {
    match t & 3 {
        0 => Shift::Lsl,
        1 => Shift::Lsr,
        2 => Shift::Asr,
        _ => Shift::Ror,
    }
}

/// An A32 instruction word.
pub fn decode_arm(w: u32) -> Option<Op> {
    if w >> 28 == 0xf {
        return None; // the unconditional space: no loads or stores we take
    }
    let (p, u, wb, l) = (bit(w, 24), bit(w, 23), bit(w, 21), bit(w, 20));
    let rn = ((w >> 16) & 0xf) as u8;
    let rt = ((w >> 12) & 0xf) as u8;
    match (w >> 25) & 7 {
        0b100 => {
            if bit(w, 22) {
                return None; // S: user registers or exception return
            }
            Some(Op::Multi { load: l, rn, list: w as u16, increment: u, before: p, wback: wb })
        }
        0b010 | 0b011 => {
            let reg = bit(w, 25);
            if reg && bit(w, 4) {
                return None; // media instructions
            }
            let offset = if reg {
                Offset::Reg { rm: (w & 0xf) as u8, shift: shift_of(w >> 5), amount: ((w >> 7) & 0x1f) as u8 }
            } else {
                Offset::Imm(w & 0xfff)
            };
            let size = if bit(w, 22) { 1 } else { 4 };
            // P=0 with W=1 is LDRT/STRT: post-indexed like W=0, and the
            // unprivileged access makes no difference to a device.
            Some(Op::Single { load: l, size, signed: false, rt, rt2: None, rn, offset, add: u, index: p, wback: !p || wb })
        }
        // Extra loads and stores: halfword, signed, dual. P=0 W=1 (LDRHT
        // and friends) is post-indexed, as for LDRT.
        0b000 if bit(w, 7) && bit(w, 4) && (w >> 5) & 3 != 0 => {
            let offset = if bit(w, 22) {
                Offset::Imm(((w >> 4) & 0xf0) | (w & 0xf))
            } else {
                Offset::Reg { rm: (w & 0xf) as u8, shift: Shift::Lsl, amount: 0 }
            };
            let (load, size, signed, rt2) = match ((w >> 5) & 3, l) {
                (1, false) => (false, 2, false, None),
                (1, true) => (true, 2, false, None),
                (2, false) => (true, 4, false, Some(rt + 1)), // LDRD
                (2, true) => (true, 1, true, None),            // LDRSB
                (3, false) => (false, 4, false, Some(rt + 1)), // STRD
                (3, true) => (true, 2, true, None),            // LDRSH
                _ => return None,
            };
            if rt2.is_some() && rt & 1 != 0 {
                return None; // LDRD/STRD need an even first register
            }
            Some(Op::Single { load, size, signed, rt, rt2, rn, offset, add: u, index: p, wback: !p || wb })
        }
        _ => None,
    }
}

/// A Thumb instruction: `hw1` the first halfword, `hw2` the second (only
/// looked at for a 32-bit one). Returns the operation and its length.
pub fn decode_thumb(hw1: u16, hw2: u16) -> Option<(Op, u8)> {
    let (a, b) = (hw1 as u32, hw2 as u32);
    if a >> 11 < 0b11101 {
        // 16-bit.
        let list8 = a & 0xff;
        return match a >> 11 {
            // LDMIA/STMIA Rn!, write-back unless an LDM loads Rn itself.
            0b11000 | 0b11001 => {
                let load = bit(a, 11);
                let rn = ((a >> 8) & 7) as u8;
                let wback = !(load && bit(list8, rn as u32));
                Some((Op::Multi { load, rn, list: list8 as u16, increment: true, before: false, wback }, 2))
            }
            // PUSH (STMDB SP!) with LR, POP (LDMIA SP!) with PC.
            0b10110 | 0b10111 if (a >> 9) & 3 == 0b10 => {
                let load = bit(a, 11);
                let extra = if bit(a, 8) { if load { 1 << 15 } else { 1 << 14 } } else { 0 };
                let list = (list8 | extra) as u16;
                Some((Op::Multi { load, rn: 13, list, increment: load, before: !load, wback: true }, 2))
            }
            _ => None,
        };
    }
    let rn = (a & 0xf) as u8;
    let rt = ((b >> 12) & 0xf) as u8;
    match a >> 9 {
        // LDM/STM (T2): 1110 100 op 0 W L Rn; op 01 IA, 10 DB.
        0b1110100 if !bit(a, 6) => {
            let op = (a >> 7) & 3;
            if op != 0b01 && op != 0b10 {
                return None; // SRS, RFE
            }
            let (wback, load) = (bit(a, 5), bit(a, 4));
            Some((Op::Multi { load, rn, list: b as u16, increment: op == 0b01, before: op == 0b10, wback }, 4))
        }
        // LDRD/STRD (immediate): 1110 100 P U 1 W L Rn, Rt Rt2 imm8.
        0b1110100 if bit(a, 6) => {
            let (p, u, w, l) = (bit(a, 8), bit(a, 7), bit(a, 5), bit(a, 4));
            if !p && !w {
                return None; // the exclusive and table-branch space
            }
            let rt2 = ((b >> 8) & 0xf) as u8;
            let offset = Offset::Imm((b & 0xff) << 2);
            Some((Op::Single { load: l, size: 4, signed: false, rt, rt2: Some(rt2), rn, offset, add: u, index: p, wback: w }, 4))
        }
        // Single loads and stores: 1111 100 S x size L Rn.
        0b1111100 => {
            let (signed, l, size) = (bit(a, 8), bit(a, 4), 1u8 << ((a >> 5) & 3));
            if size == 8 || (signed && !l) || (signed && size == 4) || (l && rt == PC && size < 4) {
                return None; // undefined, or a preload hint
            }
            let with = |offset, add, index, wback| {
                Some((Op::Single { load: l, size, signed, rt, rt2: None, rn, offset, add, index, wback }, 4))
            };
            if rn == PC {
                // Literal: U in bit 7, a 12-bit offset from Align(PC, 4).
                return with(Offset::Imm(b & 0xfff), bit(a, 7), true, false);
            }
            if bit(a, 7) {
                return with(Offset::Imm(b & 0xfff), true, true, false);
            }
            if bit(b, 11) {
                // imm8 with P U W; P=1 U=1 W=0 is the unprivileged form.
                let (p, u, w) = (bit(b, 10), bit(b, 9), bit(b, 8));
                return with(Offset::Imm(b & 0xff), u, p, w);
            }
            if (b >> 6) & 0x3f == 0 {
                let rm = (b & 0xf) as u8;
                return with(Offset::Reg { rm, shift: Shift::Lsl, amount: ((b >> 4) & 3) as u8 }, true, true, false);
            }
            None
        }
        _ => None,
    }
}

fn shifted(regs: &dyn Regs, rm: u8, shift: Shift, amount: u8) -> u32 {
    let v = regs.get(rm);
    let n = amount as u32;
    match (shift, n) {
        (Shift::Lsl, _) => v << n,
        (Shift::Lsr, 0) => 0,
        (Shift::Lsr, _) => v >> n,
        (Shift::Asr, 0) => ((v as i32) >> 31) as u32,
        (Shift::Asr, _) => ((v as i32) >> n) as u32,
        (Shift::Ror, 0) => (v >> 1) | ((regs.carry() as u32) << 31),
        (Shift::Ror, _) => v.rotate_right(n),
    }
}

/// The value an instruction loads into the PC, as BXWritePC takes it.
fn branch(v: u32) -> Exec {
    if v & 1 != 0 { Exec::Branch { pc: v & !1, thumb: true } } else { Exec::Branch { pc: v & !3, thumb: false } }
}

fn extend(v: u32, size: u8, signed: bool) -> u32 {
    if !signed || size == 4 {
        return v;
    }
    let sh = 32 - 8 * size as u32;
    (((v << sh) as i32) >> sh) as u32
}

/// Carry out `op`. Registers are updated as the architecture says, the
/// base write-back last so that a fault part-way leaves Rn as it was.
pub fn execute(op: &Op, regs: &mut dyn Regs, mem: &mut dyn Mem) -> Result<Exec, Fault> {
    match *op {
        Op::Multi { load, rn, list, increment, before, wback } => {
            let n = list.count_ones();
            let base = regs.get(rn);
            let lowest = if increment { base } else { base.wrapping_sub(4 * n) };
            let mut addr = if increment == before { lowest.wrapping_add(4) } else { lowest };
            let mut next = Exec::Next;
            for r in 0..16u8 {
                if list & (1 << r) == 0 {
                    continue;
                }
                if load {
                    let v = mem.load(addr, 4)?;
                    if r == PC {
                        next = branch(v);
                    } else {
                        regs.set(r, v);
                    }
                } else {
                    // A stored Rn is its value before the write-back.
                    let v = if r == rn { base } else { regs.get(r) };
                    mem.store(addr, 4, v)?;
                }
                addr = addr.wrapping_add(4);
            }
            if wback && !(load && list & (1 << rn) != 0) {
                regs.set(rn, if increment { base.wrapping_add(4 * n) } else { base.wrapping_sub(4 * n) });
            }
            Ok(next)
        }
        Op::Single { load, size, signed, rt, rt2, rn, offset, add, index, wback } => {
            let mut base = regs.get(rn);
            if rn == PC && regs.thumb() {
                base &= !3; // literal loads use Align(PC, 4)
            }
            let off = match offset {
                Offset::Imm(i) => i,
                Offset::Reg { rm, shift, amount } => shifted(regs, rm, shift, amount),
            };
            let target = if add { base.wrapping_add(off) } else { base.wrapping_sub(off) };
            let addr = if index { target } else { base };
            let mut next = Exec::Next;
            if load {
                let v = extend(mem.load(addr, size)?, size, signed);
                let v2 = match rt2 {
                    Some(_) => Some(mem.load(addr.wrapping_add(4), 4)?),
                    None => None,
                };
                if wback && rn != PC {
                    regs.set(rn, target);
                }
                if rt == PC {
                    next = branch(v);
                } else {
                    regs.set(rt, v);
                }
                if let (Some(r2), Some(v2)) = (rt2, v2) {
                    regs.set(r2, v2);
                }
            } else {
                let v = regs.get(rt);
                mem.store(addr, size, if size < 4 { v & ((1 << (8 * size)) - 1) } else { v })?;
                if let Some(r2) = rt2 {
                    mem.store(addr.wrapping_add(4), 4, regs.get(r2))?;
                }
                if wback && rn != PC {
                    regs.set(rn, target);
                }
            }
            Ok(next)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    struct Cpu {
        r: [u32; 15],
        pc: u32,
        thumb: bool,
        c: bool,
    }
    impl Regs for Cpu {
        fn get(&self, r: u8) -> u32 {
            if r == 15 { self.pc + if self.thumb { 4 } else { 8 } } else { self.r[r as usize] }
        }
        fn set(&mut self, r: u8, v: u32) {
            assert!(r < 15);
            self.r[r as usize] = v;
        }
        fn carry(&self) -> bool {
            self.c
        }
        fn thumb(&self) -> bool {
            self.thumb
        }
    }

    /// Word-addressed memory that records every access in order.
    #[derive(Default)]
    struct Bus {
        words: BTreeMap<u32, u32>,
        log: Vec<(char, u32, u8, u32)>,
        fault_at: Option<u32>,
    }
    impl Mem for Bus {
        fn load(&mut self, va: u32, size: u8) -> Result<u32, Fault> {
            if self.fault_at == Some(va) {
                return Err(Fault { va });
            }
            let w = self.words.get(&(va & !3)).copied().unwrap_or(0);
            let v = (w >> (8 * (va & 3))) & if size == 4 { !0 } else { (1 << (8 * size)) - 1 };
            self.log.push(('R', va, size, v));
            Ok(v)
        }
        fn store(&mut self, va: u32, size: u8, value: u32) -> Result<(), Fault> {
            if self.fault_at == Some(va) {
                return Err(Fault { va });
            }
            self.log.push(('W', va, size, value));
            Ok(())
        }
    }

    fn cpu() -> Cpu {
        let mut r = [0; 15];
        for (i, v) in r.iter_mut().enumerate() {
            *v = 0x100 * i as u32;
        }
        Cpu { r, pc: 0x2000_0000, thumb: false, c: false }
    }

    fn run_arm(w: u32, c: &mut Cpu, m: &mut Bus) -> Exec {
        execute(&decode_arm(w).expect("decodes"), c, m).unwrap()
    }

    fn run_thumb(hw1: u16, hw2: u16, len: u8, c: &mut Cpu, m: &mut Bus) -> Exec {
        c.thumb = true;
        let (op, n) = decode_thumb(hw1, hw2).expect("decodes");
        assert_eq!(n, len);
        execute(&op, c, m).unwrap()
    }

    #[test]
    fn arm_ldm_reads_registers_in_ascending_order() {
        // ldm r1, {r2, r3}: the GIC set-up's register-pair reads.
        let (mut c, mut m) = (cpu(), Bus::default());
        c.r[1] = 0xe820_1100;
        m.words.insert(0xe820_1100, 0xaaaa);
        m.words.insert(0xe820_1104, 0xbbbb);
        assert_eq!(run_arm(0xe891_000c, &mut c, &mut m), Exec::Next);
        assert_eq!((c.r[2], c.r[3], c.r[1]), (0xaaaa, 0xbbbb, 0xe820_1100));
        assert_eq!(m.log, [('R', 0xe820_1100, 4, 0xaaaa), ('R', 0xe820_1104, 4, 0xbbbb)]);
    }

    #[test]
    fn arm_stmdb_with_writeback() {
        // stmdb r8!, {r0, r1, r2, r3, ip}: from RTX's context save.
        let (mut c, mut m) = (cpu(), Bus::default());
        c.r[8] = 0x1000;
        run_arm(0xe928_100f, &mut c, &mut m);
        let addrs: Vec<u32> = m.log.iter().map(|a| a.1).collect();
        assert_eq!(addrs, [0xfec, 0xff0, 0xff4, 0xff8, 0xffc]);
        assert_eq!(m.log[4].3, c.r[12]);
        assert_eq!(c.r[8], 0xfec);
    }

    #[test]
    fn arm_ldmib_into_the_pc_branches_with_interworking() {
        let (mut c, mut m) = (cpu(), Bus::default());
        c.r[0] = 0x100;
        m.words.insert(0x104, 4);
        m.words.insert(0x108, 5);
        m.words.insert(0x10c, 0x2000_8001);
        assert_eq!(run_arm(0xe9b0_8030, &mut c, &mut m), Exec::Branch { pc: 0x2000_8000, thumb: true });
        assert_eq!((c.r[4], c.r[5], c.r[0]), (4, 5, 0x10c));
    }

    #[test]
    fn arm_decrement_after_forms() {
        let (mut c, mut m) = (cpu(), Bus::default());
        c.r[2] = 0x200;
        run_arm(0xe802_0008, &mut c, &mut m); // stmda r2, {r3}
        assert_eq!(m.log, [('W', 0x200, 4, 0x300)]);
        assert_eq!(c.r[2], 0x200);
        run_arm(0xe832_0018, &mut c, &mut m); // ldmda r2!, {r3, r4}
        assert_eq!(m.log[1..].iter().map(|a| a.1).collect::<Vec<_>>(), [0x1fc, 0x200]);
        assert_eq!(c.r[2], 0x1f8);
    }

    #[test]
    fn s_bit_and_non_memory_words_are_refused() {
        assert_eq!(decode_arm(0xe8d0_0003), None, "ldm r0, {{r0, r1}}^");
        assert_eq!(decode_arm(0xe1a0_0001), None, "mov r0, r1");
        assert_eq!(decode_arm(0xf57f_f04f), None, "dsb sy");
        assert_eq!(decode_arm(0xe190_0f9f), None, "ldrex r0, [r0]");
        assert_eq!(decode_thumb(0x6808, 0), None, "ldr r0, [r1]: has a syndrome");
        assert_eq!(decode_thumb(0xe851, 0x0f00), None, "ldrex r0, [r1]");
        assert_eq!(decode_thumb(0xe8d0, 0xf000), None, "tbb [r0, r0]");
    }

    #[test]
    fn arm_single_registers_with_writeback() {
        let (mut c, mut m) = (cpu(), Bus::default());
        m.words.insert(0x118, 0x1234_5678);
        run_arm(0xe5b1_0018, &mut c, &mut m); // ldr r0, [r1, #24]!
        assert_eq!((c.r[0], c.r[1]), (0x1234_5678, 0x118));
        run_arm(0xe411_0008, &mut c, &mut m); // ldr r0, [r1], #-8
        assert_eq!(m.log[1].1, 0x118);
        assert_eq!(c.r[1], 0x110);
        run_arm(0xe7e3_2104, &mut c, &mut m); // strb r2, [r3, r4, lsl #2]!
        assert_eq!(m.log[2], ('W', 0x300 + 0x1000, 1, 0x00));
        assert_eq!(c.r[3], 0x1300);
        c.r[7] = 0x80;
        run_arm(0xe696_51c7, &mut c, &mut m); // ldr r5, [r6], r7, asr #3
        assert_eq!((m.log[3].1, c.r[6]), (0x600, 0x610));
    }

    #[test]
    fn arm_halfword_signed_and_dual() {
        let (mut c, mut m) = (cpu(), Bus::default());
        m.words.insert(0xf8, 0xfffe_0000);
        run_arm(0xe171_00b6, &mut c, &mut m); // ldrh r0, [r1, #-6]!
        assert_eq!((c.r[0], c.r[1]), (0xfffe, 0xfa));
        c.r[1] = 0xfb;
        run_arm(0xe0d1_00d1, &mut c, &mut m); // ldrsb r0, [r1], #1
        assert_eq!((c.r[0], c.r[1]), (0xffff_ffff, 0xfc));
        c.r[3] = 0x1fa;
        c.r[4] = 0x100;
        m.words.insert(0xf8, 0x8000_0000);
        run_arm(0xe133_20f4, &mut c, &mut m); // ldrsh r2, [r3, -r4]!
        assert_eq!((c.r[2], c.r[3]), (0xffff_8000, 0xfa));
        c.r[2] = 0xdead_beef;
        run_arm(0xe083_20b4, &mut c, &mut m); // strh r2, [r3], r4
        assert_eq!(m.log.last(), Some(&('W', 0xfa, 2, 0xbeef)));
        assert_eq!(c.r[3], 0x1fa);
        m.words.insert(0x608, 1);
        m.words.insert(0x60c, 2);
        run_arm(0xe1e6_40d8, &mut c, &mut m); // ldrd r4, [r6, #8]!
        assert_eq!((c.r[4], c.r[5], c.r[6]), (1, 2, 0x608));
        run_arm(0xe046_41f0, &mut c, &mut m); // strd r4, [r6], #-16
        assert_eq!(&m.log[m.log.len() - 2..], [('W', 0x608, 4, 1), ('W', 0x60c, 4, 2)]);
        assert_eq!(c.r[6], 0x5f8);
    }

    #[test]
    fn arm_register_offsets_including_rrx() {
        let (mut c, mut m) = (cpu(), Bus::default());
        run_arm(0xe791_0002, &mut c, &mut m); // ldr r0, [r1, r2]
        assert_eq!(m.log[0].1, 0x300);
        c.c = true;
        c.r[2] = 0x10;
        run_arm(0xe791_0062, &mut c, &mut m); // ldr r0, [r1, r2, rrx]
        assert_eq!(m.log[1].1, 0x100 + 0x8000_0008);
    }

    #[test]
    fn thumb_16_bit_multiples() {
        let (mut c, mut m) = (cpu(), Bus::default());
        run_thumb(0xc90c, 0, 2, &mut c, &mut m); // ldmia r1!, {r2, r3}
        assert_eq!(c.r[1], 0x108);
        run_thumb(0xc906, 0, 2, &mut c, &mut m); // ldmia r1, {r1, r2}: no write-back
        assert_eq!(c.r[1], 0);
        c.r[0] = 0x40;
        run_thumb(0xc082, 0, 2, &mut c, &mut m); // stmia r0!, {r1, r7}
        assert_eq!(&m.log[4..], [('W', 0x40, 4, 0), ('W', 0x44, 4, 0x700)]);
        assert_eq!(c.r[0], 0x48);
        c.r[13] = 0x800;
        run_thumb(0xb510, 0, 2, &mut c, &mut m); // push {r4, lr}
        assert_eq!(&m.log[6..], [('W', 0x7f8, 4, 0x400), ('W', 0x7fc, 4, 0xe00)]);
        assert_eq!(c.r[13], 0x7f8);
        m.words.insert(0x7fc, 0x2000_0101);
        assert_eq!(run_thumb(0xbd10, 0, 2, &mut c, &mut m), Exec::Branch { pc: 0x2000_0100, thumb: true });
        assert_eq!(c.r[13], 0x800);
    }

    #[test]
    fn thumb_32_bit_multiples_and_duals() {
        let (mut c, mut m) = (cpu(), Bus::default());
        run_thumb(0xe8b1, 0x010c, 4, &mut c, &mut m); // ldmia.w r1!, {r2, r3, r8}
        assert_eq!(c.r[1], 0x10c);
        run_thumb(0xe902, 0x0208, 4, &mut c, &mut m); // stmdb.w r2, {r3, r9}
        // r2 and r3 were just loaded (as 0): the base wraps below zero.
        assert_eq!(&m.log[3..], [('W', 0xfffffff8, 4, 0), ('W', 0xfffffffc, 4, 0x900)]);
        c.r[6] = 0x600;
        run_thumb(0xe976, 0x4502, 4, &mut c, &mut m); // ldrd r4, r5, [r6, #-8]!
        assert_eq!((m.log[5].1, m.log[6].1, c.r[6]), (0x5f8, 0x5fc, 0x5f8));
        run_thumb(0xe8e6, 0x4504, 4, &mut c, &mut m); // strd r4, r5, [r6], #16
        assert_eq!((m.log[7].1, c.r[6]), (0x5f8, 0x608));
        c.r[13] = 0x1000;
        m.words.insert(0x1020, 0x2000_4000);
        assert_eq!(run_thumb(0xe8bd, 0x8ff0, 4, &mut c, &mut m), Exec::Branch { pc: 0x2000_4000, thumb: false });
        assert_eq!(c.r[13], 0x1024);
    }

    #[test]
    fn thumb_32_bit_singles() {
        let (mut c, mut m) = (cpu(), Bus::default());
        run_thumb(0xf851, 0x0f04, 4, &mut c, &mut m); // ldr.w r0, [r1, #4]!
        assert_eq!((m.log[0].1, c.r[1]), (0x104, 0x104));
        m.words.insert(0x104, 0x80);
        run_thumb(0xf811, 0x0901, 4, &mut c, &mut m); // ldrb.w r0, [r1], #-1
        assert_eq!((c.r[0], c.r[1]), (0x80, 0x103));
        c.r[0] = 0x1_2345;
        run_thumb(0xf821, 0x0d02, 4, &mut c, &mut m); // strh.w r0, [r1, #-2]!
        assert_eq!((m.log[2], c.r[1]), (('W', 0x101, 2, 0x2345), 0x101));
        m.words.insert(0x100, 0x8000_0000);
        c.r[1] = 0x102;
        run_thumb(0xf931, 0x0b02, 4, &mut c, &mut m); // ldrsh.w r0, [r1], #2
        assert_eq!((c.r[0], c.r[1]), (0xffff_8000, 0x104));
        c.r[2] = 3;
        run_thumb(0xf851, 0x0022, 4, &mut c, &mut m); // ldr.w r0, [r1, r2, lsl #2]
        assert_eq!(m.log[4].1, 0x110);
    }

    #[test]
    fn a_fault_part_way_leaves_the_base_alone() {
        let (mut c, mut m) = (cpu(), Bus::default());
        c.r[8] = 0x1000;
        m.fault_at = Some(0xff4);
        let op = decode_arm(0xe928_100f).unwrap();
        assert_eq!(execute(&op, &mut c, &mut m), Err(Fault { va: 0xff4 }));
        assert_eq!(c.r[8], 0x1000);
    }
}
