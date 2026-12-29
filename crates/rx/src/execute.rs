use crate::{Bus, Cpu, Event, Exception, Instruction, Op, Operand, Size, psw};

impl<const CACHE: usize> Cpu<CACHE> {
    #[inline(always)]
    pub(crate) fn flag(&mut self, bit: u32, value: bool) {
        self.psw = (self.psw & !bit) | if value { bit } else { 0 };
    }
    #[inline(always)]
    pub(crate) fn zs(&mut self, value: u32) {
        self.flag(psw::Z, value == 0);
        self.flag(psw::S, value >> 31 != 0);
    }
    #[inline(always)]
    fn condition(&self, cond: u32) -> bool {
        let c = self.psw & psw::C != 0;
        let z = self.psw & psw::Z != 0;
        let s = self.psw & psw::S != 0;
        let o = self.psw & psw::O != 0;
        match cond {
            0 => z,
            1 => !z,
            2 => c,
            3 => !c,
            4 => c && !z,
            5 => !c || z,
            6 => !s,
            7 => s,
            8 => s == o,
            9 => s != o,
            10 => s == o && !z,
            11 => s != o || z,
            12 => o,
            13 => !o,
            14 => true,
            _ => false,
        }
    }
    fn control(&self, n: u8) -> u32 {
        match n {
            0 => self.psw,
            1 => self.pc,
            2 => self.usp(),
            3 if self.core.fpu => self.fpsw,
            8 => self.bpsw,
            9 => self.bpc,
            10 => self.isp(),
            11 => self.fintv,
            12 => self.intb,
            _ => 0,
        }
    }
    fn set_control(&mut self, n: u8, value: u32) {
        if self.psw & psw::PM != 0 && matches!(n, 8..=12) {
            return;
        }
        match n {
            0 => {
                let protected = if self.psw & psw::PM != 0 {
                    psw::IPL | psw::PM | psw::I | psw::U
                } else {
                    psw::PM
                };
                self.set_psw((value & !protected) | (self.psw & protected));
            }
            2 => self.set_usp(value),
            3 if self.core.fpu => {
                // Cause bits are write-zero-to-clear; FS is read-only.
                self.fpsw = (value & 0x7c00_7d03) | (self.fpsw & value & 0xfc);
                self.fp_summary();
            }
            8 => self.bpsw = value & self.core.psw_mask(),
            9 => self.bpc = value,
            10 => self.set_isp(value),
            11 => self.fintv = value,
            12 => self.intb = value,
            _ => {}
        }
    }
    #[inline(always)]
    fn address(&mut self, op: Operand) -> Option<(u32, Size)> {
        if let Operand::Mem {
            base,
            index,
            disp,
            size,
            update,
        } = op
        {
            if update < 0 {
                self.r[base as usize] = self.r[base as usize].wrapping_sub(size.bytes());
            }
            let index = if index < 16 {
                self.r[index as usize].wrapping_mul(size.bytes())
            } else {
                0
            };
            let addr = self.r[base as usize].wrapping_add(disp).wrapping_add(index);
            if update > 0 {
                self.r[base as usize] = self.r[base as usize].wrapping_add(size.bytes());
            }
            Some((addr, size))
        } else {
            None
        }
    }
    #[inline(always)]
    fn load<B: Bus>(bus: &mut B, addr: u32, size: Size) -> u32 {
        size.extend(match size {
            Size::B | Size::Ub => bus.read8(addr) as u32,
            Size::W | Size::Uw => bus.read16(addr) as u32,
            Size::L => bus.read32(addr),
        })
    }
    #[inline(always)]
    fn read<B: Bus>(&mut self, bus: &mut B, op: Operand) -> u32 {
        match op {
            Operand::Reg(n) => self.r[n as usize],
            Operand::Imm(v) => v,
            Operand::Control(n) => self.control(n),
            Operand::None => 0,
            Operand::Mem { .. } => {
                let (addr, size) = self.address(op).unwrap();
                Self::load(bus, addr, size)
            }
        }
    }
    #[inline(always)]
    fn write<B: Bus>(&mut self, bus: &mut B, op: Operand, value: u32) {
        match op {
            Operand::Reg(n) => self.r[n as usize] = value,
            Operand::Control(n) => self.set_control(n, value),
            Operand::Mem { .. } => {
                let (addr, size) = self.address(op).unwrap();
                self.store(bus, addr, value, size);
            }
            _ => {}
        }
    }
    #[inline(always)]
    fn arithmetic(&mut self, op: Op, src: u32, lhs: u32) -> u32 {
        let carry = u32::from(op == Op::Adc && self.psw & psw::C != 0);
        let borrow = u32::from(op == Op::Sbb && self.psw & psw::C == 0);
        let add = matches!(op, Op::Add | Op::Adc);
        let wide = if add {
            lhs as i64 + src as i64 + carry as i64
        } else {
            lhs as i64 - src as i64 - borrow as i64
        };
        let signed = if add {
            lhs as i32 as i64 + src as i32 as i64 + carry as i64
        } else {
            lhs as i32 as i64 - src as i32 as i64 - borrow as i64
        };
        self.flag(
            psw::C,
            if add {
                wide > u32::MAX as i64
            } else {
                wide >= 0
            },
        );
        self.flag(psw::O, signed < i32::MIN as i64 || signed > i32::MAX as i64);
        let v = wide as u32;
        self.zs(v);
        v
    }
    #[inline(always)]
    pub(crate) fn execute<B: Bus>(&mut self, bus: &mut B, inst: Instruction) -> (u32, Event) {
        use Op::*;
        let pc = self.pc;
        let next = pc.wrapping_add(inst.len as u32);
        let mut cycles = 1
            + u32::from(matches!(inst.a, Operand::Mem { .. }))
            + u32::from(matches!(inst.b, Operand::Mem { .. }));
        let mut event = Event::Instruction;
        let mut exception = None;
        if self.psw & psw::PM != 0
            && (matches!(inst.op, Rte | Rtfi | Wait) || (inst.op == Mvtipl && self.core.mvtipl))
        {
            self.exception(bus, Exception::Privileged);
            return (6, Event::Exception(Exception::Privileged));
        }
        // Keep self.pc at the instruction address while evaluating operands:
        // MVFC/PUSHC PC must read the current instruction, not its successor.
        let mut dest_pc = next;
        match inst.op {
            Undefined => exception = Some(Exception::Undefined),
            // MVTIPL is absent on RX610; RX210 implements it.
            Mvtipl if !self.core.mvtipl => exception = Some(Exception::Undefined),
            Mvtipl => {
                let level = self.read_imm(inst.a);
                self.psw = (self.psw & !psw::IPL) | (level << 24 & self.core.ipl_mask());
            }
            // A part without an FPU has no floating-point instructions.
            Fadd | Fcmp | Fdiv | Fmul | Fsub | Ftoi | Itof | Round if !self.core.fpu => {
                exception = Some(Exception::Undefined)
            }
            Nop => {}
            Mov | Mvtc | Stz | Stnz => {
                let execute =
                    !matches!(inst.op, Stz | Stnz) || (self.psw & psw::Z != 0) == (inst.op == Stz);
                if execute {
                    let mut v = self.read(bus, inst.a);
                    if inst.op == Mov {
                        if let Operand::Imm(width) = inst.c {
                            v = match width {
                                1 => v & 255,
                                2 => v & 65535,
                                0x101 => v as i8 as i32 as u32,
                                0x102 => v as i16 as i32 as u32,
                                _ => v,
                            };
                        }
                    }
                    self.write(bus, inst.b, v);
                }
            }
            Add | Adc | Sub | Sbb | Cmp => {
                let a = self.read(bus, inst.a);
                let b = self.read(bus, inst.c);
                let v = self.arithmetic(inst.op, a, b);
                if inst.op != Cmp {
                    self.write(bus, inst.b, v);
                }
            }
            And | Or | Xor | Tst | Not => {
                let a = self.read(bus, inst.a);
                let b = self.read(bus, inst.c);
                let v = match inst.op {
                    And | Tst => b & a,
                    Or => b | a,
                    Xor => b ^ a,
                    _ => !a,
                };
                self.zs(v);
                if inst.op != Tst {
                    self.write(bus, inst.b, v);
                }
            }
            Neg | Abs => {
                let a = self.read(bus, inst.a);
                let v = if inst.op == Neg || (a as i32) < 0 {
                    a.wrapping_neg()
                } else {
                    a
                };
                if inst.op == Neg {
                    self.flag(psw::C, a == 0);
                }
                self.zs(v);
                self.flag(psw::O, a == 0x8000_0000);
                self.write(bus, inst.b, v);
            }
            Max | Min => {
                let a = self.read(bus, inst.a) as i32;
                let b = self.read(bus, inst.b) as i32;
                self.write(
                    bus,
                    inst.b,
                    if inst.op == Max { a.max(b) } else { a.min(b) } as u32,
                );
            }
            Mul | Emul | Emulu => {
                let a = self.read(bus, inst.a);
                let b = self.read(bus, inst.c);
                let value = if inst.op == Emulu {
                    a as u64 * b as u64
                } else {
                    (a as i32 as i64 * b as i32 as i64) as u64
                };
                // ACC is architecturally undefined for these instructions.
                self.acc = value;
                self.write(bus, inst.b, value as u32);
                if matches!(inst.op, Emul | Emulu) {
                    if let Operand::Reg(n) = inst.b {
                        self.r[n as usize + 1] = (value >> 32) as u32;
                    }
                    cycles += 1;
                }
            }
            Div | Divu => {
                let a = self.read(bus, inst.a);
                let b = self.read(bus, inst.b);
                let overflow = a == 0 || (inst.op == Div && b == 0x8000_0000 && a == u32::MAX);
                self.flag(psw::O, overflow);
                if !overflow {
                    self.write(
                        bus,
                        inst.b,
                        if inst.op == Div {
                            ((b as i32) / (a as i32)) as u32
                        } else {
                            b / a
                        },
                    );
                }
                cycles = 16;
            }
            Bset | Bclr | Bnot | Btst | Bm => {
                let bit = self.read(bus, inst.a);
                let addr = self.address(inst.b);
                let old = if let Some((addr, size)) = addr {
                    Self::load(bus, addr, size)
                } else {
                    self.read(bus, inst.b)
                };
                let mask = 1 << (bit & if addr.is_some() { 7 } else { 31 });
                if inst.op == Btst {
                    self.flag(psw::C, old & mask != 0);
                    self.flag(psw::Z, old & mask == 0);
                } else {
                    let value = match inst.op {
                        Bset => old | mask,
                        Bclr => old & !mask,
                        Bnot => old ^ mask,
                        _ => {
                            if self.condition(self.read_imm(inst.c)) {
                                old | mask
                            } else {
                                old & !mask
                            }
                        }
                    };
                    if let Some((addr, size)) = addr {
                        self.store(bus, addr, value, size);
                    } else {
                        self.write(bus, inst.b, value);
                    }
                }
            }
            Sc => {
                let value = u32::from(self.condition(self.read_imm(inst.a)));
                self.write(bus, inst.b, value);
            }
            Shll | Shlr | Shar | Rotl | Rotr | Rolc | Rorc => {
                let a = self.read(bus, inst.a);
                let b = self.read(bus, inst.c);
                let n = a & 31;
                let old_c = u32::from(self.psw & psw::C != 0);
                let (v, c) = match inst.op {
                    Shll => (b.wrapping_shl(n), n != 0 && (b >> (32 - n)) & 1 != 0),
                    Shlr => (b >> n, n != 0 && (b >> (n - 1)) & 1 != 0),
                    Shar => (((b as i32) >> n) as u32, n != 0 && (b >> (n - 1)) & 1 != 0),
                    Rotl => {
                        let v = b.rotate_left(n);
                        (v, v & 1 != 0)
                    }
                    Rotr => {
                        let v = b.rotate_right(n);
                        (v, v >> 31 != 0)
                    }
                    Rolc => (a << 1 | old_c, a >> 31 != 0),
                    _ => (a >> 1 | old_c << 31, a & 1 != 0),
                };
                self.flag(psw::C, c);
                self.zs(v);
                if matches!(inst.op, Shll | Shlr | Shar) {
                    self.flag(
                        psw::O,
                        inst.op == Shll && ((b as i32 as i64) << n) != v as i32 as i64,
                    );
                }
                self.write(bus, inst.b, v);
            }
            Branch | Bsr | Jmp | Jsr => {
                let take = !matches!(inst.op, Branch) || self.condition(self.read_imm(inst.b));
                if take {
                    let a = self.read(bus, inst.a);
                    dest_pc = if matches!(inst.op, Branch | Bsr) {
                        pc.wrapping_add(a)
                    } else {
                        a
                    };
                    if matches!(inst.op, Bsr | Jsr) {
                        self.push(bus, next);
                        cycles = 3;
                    } else {
                        cycles = 2;
                    }
                }
            }
            Brk | Int => {
                let vector = if inst.op == Brk {
                    0
                } else {
                    self.read_imm(inst.a) as u8
                };
                let e = Exception::Trap(vector);
                self.enter(bus, e.vector(self.intb), next, None, false);
                return (6, Event::Exception(e));
            }
            Push | Pushc => {
                let mut v = self.read(bus, inst.a);
                if let Operand::Imm(width) = inst.c {
                    v = match width {
                        1 => v as i8 as i32 as u32,
                        2 => v as i16 as i32 as u32,
                        _ => v,
                    };
                }
                self.push(bus, v);
                cycles += 1;
            }
            Pop => {
                let v = self.pop(bus);
                self.write(bus, inst.b, v);
                cycles = 2;
            }
            Popc => {
                let v = self.pop(bus);
                self.write(bus, inst.a, v);
                cycles = 2;
            }
            Pushm | Popm => {
                if let (Operand::Reg(first), Operand::Reg(last)) = (inst.a, inst.b) {
                    if inst.op == Pushm {
                        for n in (first..=last).rev() {
                            self.push(bus, self.r[n as usize]);
                        }
                    } else {
                        for n in first..=last {
                            self.r[n as usize] = self.pop(bus);
                        }
                    }
                    cycles = 1 + (last - first + 1) as u32;
                }
            }
            Rts | Rtsd => {
                if inst.op == Rtsd {
                    let size = self.read_imm(inst.a);
                    if let (Operand::Reg(first), Operand::Reg(last)) = (inst.b, inst.c) {
                        self.r[0] = self.r[0]
                            .wrapping_add(size.wrapping_sub((last - first + 1) as u32 * 4));
                        for n in first..=last {
                            self.r[n as usize] = self.pop(bus);
                        }
                        cycles += (last - first + 1) as u32;
                    } else {
                        self.r[0] = self.r[0].wrapping_add(size);
                    }
                }
                dest_pc = self.pop(bus);
                cycles += 2;
            }
            Rte => {
                let return_pc = self.pop(bus);
                let psw = self.pop(bus);
                self.set_psw(psw);
                dest_pc = return_pc;
                cycles = 6;
            }
            Rtfi => {
                self.set_psw(self.bpsw);
                dest_pc = self.bpc;
                cycles = 3;
            }
            Setpsw | Clrpsw => {
                let mut mask = self.read_imm(inst.a);
                if self.psw & psw::PM != 0 {
                    mask &= !(psw::I | psw::U);
                }
                self.set_psw(if inst.op == Setpsw {
                    self.psw | mask
                } else {
                    self.psw & !mask
                });
            }
            Wait => {
                self.psw |= psw::I;
                self.waiting = true;
            }
            Xchg => {
                let addr = self.address(inst.a);
                let a = if let Some((addr, size)) = addr {
                    Self::load(bus, addr, size)
                } else {
                    self.read(bus, inst.a)
                };
                let b = self.read(bus, inst.b);
                if let Some((addr, size)) = addr {
                    self.store(bus, addr, b, size);
                } else {
                    self.write(bus, inst.a, b);
                }
                self.write(bus, inst.b, a);
            }
            Revl | Revw => {
                let a = self.read(bus, inst.a);
                self.write(
                    bus,
                    inst.b,
                    if inst.op == Revl {
                        a.swap_bytes()
                    } else {
                        ((a & 0x00ff_00ff) << 8) | ((a & 0xff00_ff00) >> 8)
                    },
                );
            }
            Sat => {
                if self.psw & psw::O != 0 {
                    self.write(
                        bus,
                        inst.b,
                        if self.psw & psw::S != 0 {
                            0x7fff_ffff
                        } else {
                            0x8000_0000
                        },
                    );
                }
            }
            Satr => {
                if self.psw & psw::O != 0 {
                    let negative = self.psw & psw::S != 0;
                    self.r[4] = if negative { 0 } else { u32::MAX };
                    self.r[5] = if negative { 0x8000_0000 } else { 0x7fff_ffff };
                    self.r[6] = if negative { u32::MAX } else { 0 };
                }
            }
            Mulhi | Mullo | Machi | Maclo => {
                let a = self.read(bus, inst.a);
                let b = self.read(bus, inst.b);
                let high = matches!(inst.op, Mulhi | Machi);
                let a = (if high { a >> 16 } else { a }) as i16 as i64;
                let b = (if high { b >> 16 } else { b }) as i16 as i64;
                let product = (a * b).wrapping_shl(16) as u64;
                self.acc = if matches!(inst.op, Machi | Maclo) {
                    self.acc.wrapping_add(product)
                } else {
                    product
                };
                cycles = 2;
            }
            Mvfachi => self.write(bus, inst.b, (self.acc >> 32) as u32),
            Mvfacmi => self.write(bus, inst.b, (self.acc >> 16) as u32),
            Mvtachi => {
                let v = self.read(bus, inst.a);
                self.acc = (self.acc & 0xffff_ffff) | (v as u64) << 32;
            }
            Mvtaclo => {
                let v = self.read(bus, inst.a);
                self.acc = (self.acc & 0xffff_ffff_0000_0000) | v as u64;
            }
            Racw => {
                let n = self.read_imm(inst.a);
                let tmp = (self.acc as i64).wrapping_shl(n).wrapping_add(0x8000_0000);
                self.acc =
                    tmp.clamp(-0x8000_0000_0000, 0x7fff_0000_0000) as u64 & 0xffff_ffff_0000_0000;
            }
            Smovb | Smovf | Smovu | Sstr | Scmpu | Suntil | Swhile | Rmpa => {
                let more = self.string(bus, inst.op, self.read_imm(inst.a));
                if more {
                    dest_pc = pc;
                    event = Event::StringIteration;
                }
                cycles = if inst.op == Rmpa { 4 } else { 3 };
            }
            Fadd | Fcmp | Fdiv | Fmul | Fsub | Ftoi | Itof | Round => {
                let a = self.read(bus, inst.a);
                let b = self.read(bus, inst.b);
                if let Some(v) = self.floating(inst.op, a, b) {
                    if inst.op != Fcmp {
                        self.write(bus, inst.b, v);
                    }
                } else {
                    exception = Some(Exception::FloatingPoint);
                }
                cycles = if inst.op == Fdiv { 16 } else { 4 };
            }
        }
        if let Some(e) = exception {
            self.exception(bus, e);
            (6, Event::Exception(e))
        } else {
            self.pc = dest_pc;
            (cycles, event)
        }
    }
    fn read_imm(&self, op: Operand) -> u32 {
        if let Operand::Imm(v) = op { v } else { 0 }
    }
    fn string<B: Bus>(&mut self, bus: &mut B, op: Op, width: u32) -> bool {
        if self.r[3] == 0 {
            return false;
        }
        let size = match width {
            2 => Size::Uw,
            4 => Size::L,
            _ => Size::Ub,
        };
        let mut stop = false;
        match op {
            Op::Smovb | Op::Smovf | Op::Smovu => {
                let v = bus.read8(self.r[2]);
                self.store(bus, self.r[1], v as u32, Size::B);
                let n = if op == Op::Smovb { u32::MAX } else { 1 };
                self.r[1] = self.r[1].wrapping_add(n);
                self.r[2] = self.r[2].wrapping_add(n);
                stop = op == Op::Smovu && v == 0;
            }
            Op::Sstr => {
                self.store(bus, self.r[1], self.r[2], size);
                self.r[1] = self.r[1].wrapping_add(size.bytes());
            }
            Op::Scmpu => {
                let a = bus.read8(self.r[1]);
                let b = bus.read8(self.r[2]);
                self.r[1] = self.r[1].wrapping_add(1);
                self.r[2] = self.r[2].wrapping_add(1);
                self.flag(psw::C, a >= b);
                self.flag(psw::Z, a == b);
                stop = a != b || a == 0;
            }
            Op::Suntil | Op::Swhile => {
                let v = Self::load(bus, self.r[1], size);
                self.r[1] = self.r[1].wrapping_add(size.bytes());
                self.flag(psw::C, v >= self.r[2]);
                self.flag(psw::Z, v == self.r[2]);
                stop = (v == self.r[2]) == (op == Op::Suntil);
            }
            Op::Rmpa => {
                let signed_size = match size {
                    Size::Ub => Size::B,
                    Size::Uw => Size::W,
                    _ => Size::L,
                };
                let a = Self::load(bus, self.r[1], signed_size) as i32 as i128;
                let b = Self::load(bus, self.r[2], signed_size) as i32 as i128;
                let old = ((self.r[6] as i16 as i128) << 64)
                    | (self.r[5] as i128) << 32
                    | self.r[4] as i128;
                let result = old + a * b;
                self.r[4] = result as u32;
                self.r[5] = (result >> 32) as u32;
                self.r[6] = (result >> 64) as i16 as i32 as u32;
                self.r[1] = self.r[1].wrapping_add(size.bytes());
                self.r[2] = self.r[2].wrapping_add(size.bytes());
                self.flag(psw::S, self.r[6] >> 31 != 0);
                self.flag(
                    psw::O,
                    result < i64::MIN as i128 || result > i64::MAX as i128,
                );
                self.acc = (a * b) as u64;
            }
            _ => {}
        }
        self.r[3] -= 1;
        self.r[3] != 0 && !stop
    }
}
