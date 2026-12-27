// Numeric helpers use no host state or firmware data. 40-bit SHARC floats
// have an IEEE single exponent and eight additional fraction bits.
fn unpack_float(v: u64) -> f64 {
    let sign = (v >> 39) << 63;
    let exp = (v >> 31) & 255;
    let frac = v & 0x7fff_ffff;
    if exp == 0 {
        return f64::from_bits(sign);
    }
    if exp == 255 {
        return f64::from_bits(sign | 0x7ff0_0000_0000_0000 | (frac << 21));
    }
    f64::from_bits(sign | ((exp + 896) << 52) | (frac << 21))
}
fn pack_float(v: f64, mode: u32) -> u64 {
    let bits = v.to_bits();
    let sign = (bits >> 63) << 39;
    let exp = ((bits >> 52) & 2047) as i32 - 1023;
    if exp > 127 {
        return sign | 0x7f80_0000_00 | if v.is_nan() { 0x4000_0000 } else { 0 };
    }
    if exp < -126 || v == 0.0 {
        return sign;
    }
    let drop = if mode & (1 << 16) != 0 { 29 } else { 21 };
    let sig = (bits & 0x000f_ffff_ffff_ffff) | (1 << 52);
    let mut rounded = sig >> drop;
    let rem = sig & ((1 << drop) - 1);
    let half = 1 << (drop - 1);
    if mode & (1 << 15) == 0 && (rem > half || (rem == half && rounded & 1 != 0)) {
        rounded += 1;
    }
    let mut exp = exp + 127;
    let width = 52 - drop;
    if rounded >= 1 << (width + 1) {
        rounded >>= 1;
        exp += 1;
    }
    if exp >= 255 {
        return sign | 0x7f80_0000_00;
    }
    sign | ((exp as u64) << 31) | ((rounded & ((1 << width) - 1)) << (31 - width))
}
fn pow2(exp: i32) -> f64 {
    if exp < -1022 {
        0.0
    } else if exp > 1023 {
        f64::INFINITY
    } else {
        f64::from_bits(((exp + 1023) as u64) << 52)
    }
}
fn round_integer(v: f64) -> f64 {
    if !v.is_finite() || v.abs() >= 4503599627370496.0 {
        return v;
    }
    let n = v as i64;
    let rem = v - n as f64;
    if rem.abs() > 0.5 || (rem.abs() == 0.5 && n & 1 != 0) {
        (n + if v < 0.0 { -1 } else { 1 }) as f64
    } else {
        n as f64
    }
}
impl Core {
    // ADI PRM rev. 2.4, 11-41..44, 3-37..38 and table A-7. These cases
    // bypass the seed ROM. Normal finite inputs still require its contents;
    // accuracy bounds and an index do not determine the table's output bits.
    fn seed(&mut self, op: u8, n: usize, x: usize, lane: usize) -> Result<(), Fault> {
        const AI: u32 = 1 << 5;
        const AUS: u32 = 1;
        const AVS: u32 = 1 << 1;
        const AIS: u32 = 1 << 5;
        let mask = if self.mode1 & (1 << 16) != 0 {
            0xffff_ffff_00
        } else {
            0xffff_ffff_ff
        };
        let input = self.data[lane][self.dbank(x)][x] & mask;
        let sign = input & (1 << 39);
        let exponent = (input >> 31) & 255;
        let fraction = input & 0x7fff_ffff;
        let sqrt = op == 0xc5;
        // Denormals are flushed to signed zero at the computation input.
        let zero = exponent == 0;
        let nan = exponent == 255 && fraction != 0;
        let invalid = nan || (sqrt && sign != 0 && !zero);
        let result = if invalid {
            mask // Canonical quiet NaN, not a host NaN or its payload.
        } else if zero {
            sign | 0x7f80_0000_00
        } else if (!sqrt && exponent > 252) || (sqrt && exponent == 255) {
            sign
        } else {
            return Err(Fault::MissingSeedRom);
        };
        let mut flags = AF;
        if result & 0x7fff_ffff_ff == 0 {
            flags |= AZ;
        }
        // RECIPS tests the input sign; RSQRTS sets AN only for -zero.
        if sign != 0 && (!sqrt || zero) {
            flags |= AN;
        }
        if zero {
            flags |= AV;
        }
        if invalid {
            flags |= AI;
        }
        let mut sticky = 0;
        if !sqrt && flags & AZ != 0 {
            sticky |= AUS;
        }
        if flags & AV != 0 {
            sticky |= AVS;
        }
        if flags & AI != 0 {
            sticky |= AIS;
        }
        self.data[lane][self.dbank(n)][n] = result;
        self.astat[lane] = (self.astat[lane] & !(0x3f | AF)) | flags;
        self.sticky[lane] |= sticky;
        Ok(())
    }
    fn put_float(&mut self, lane: usize, r: usize, v: f64) {
        let b = self.dbank(r);
        self.data[lane][b][r] = pack_float(v, self.mode1);
    }
    fn get_float(&self, lane: usize, r: usize) -> f64 {
        unpack_float(self.data[lane][self.dbank(r)][r])
    }
    fn alu(
        &mut self,
        op: u8,
        n: usize,
        x: u32,
        y: u32,
        fx: f64,
        fy: f64,
        lane: usize,
    ) -> Result<(), Fault> {
        let old = self.astat[lane];
        let carry = u32::from(old & AC != 0);
        let mut flags = 0;
        let mut write = true;
        let result = if op & 0x80 == 0 {
            let sx = i64::from(x as i32);
            let sy = i64::from(y as i32);
            let (signed, unsigned, arithmetic) = match op {
                0x01 => (sx + sy, u64::from(x) + u64::from(y), true),
                0x02 | 0x0a => (sx - sy, u64::from(x) + u64::from(!y) + 1, true),
                0x05 => (
                    sx + sy + i64::from(carry),
                    u64::from(x) + u64::from(y) + u64::from(carry),
                    true,
                ),
                0x06 => (
                    sx - sy + i64::from(carry) - 1,
                    u64::from(x) + u64::from(!y) + u64::from(carry),
                    true,
                ),
                0x09 => ((sx + sy) >> 1, (u64::from(x) + u64::from(y)) >> 1, true),
                0x0b => {
                    write = false;
                    flags |= if x < y { AN } else { 0 };
                    flags |= if x == y { AZ } else { 0 };
                    (0, 0, false)
                }
                0x21 => (sx, u64::from(x), false),
                0x22 => (-sx, u64::from(!x) + 1, true),
                0x25 => (sx + i64::from(carry), u64::from(x) + u64::from(carry), true),
                0x26 => (
                    sx + i64::from(carry) - 1,
                    u64::from(x) + u64::from(carry) + 0xffff_ffff,
                    true,
                ),
                0x29 => (sx + 1, u64::from(x) + 1, true),
                0x2a => (sx - 1, u64::from(x) + 0xffff_ffff, true),
                0x30 => {
                    if sx < 0 {
                        flags |= 1 << 4
                    }
                    (sx.abs(), u64::from(x), false)
                }
                0x40 => (i64::from(x & y), u64::from(x & y), false),
                0x41 => (i64::from(x | y), u64::from(x | y), false),
                0x42 => (i64::from(x ^ y), u64::from(x ^ y), false),
                0x43 => (i64::from(!x), u64::from(!x), false),
                0x61 => (sx.min(sy), 0, false),
                0x62 => (sx.max(sy), 0, false),
                0x63 => {
                    let limit = sy.abs();
                    (sx.clamp(-limit, limit), 0, false)
                }
                _ => return Err(Fault::UnsupportedCompute),
            };
            let overflow = signed > i64::from(i32::MAX) || signed < i64::from(i32::MIN);
            let mut v = signed as u32;
            if (arithmetic || op == 0x30)
                && overflow {
                flags |= AV;
                self.sticky[lane] |= 1 << 5;
                if self.mode1 & (1 << 13) != 0 {
                    v = if signed < 0 { 0x8000_0000 } else { 0x7fff_ffff };
                }
            }
            if arithmetic && unsigned >> 32 != 0 && op != 0x0a {
                flags |= AC;
            }
            if op != 0x0b {
                if v == 0 {
                    flags |= AZ;
                }
                if v & 0x8000_0000 != 0 {
                    flags |= AN;
                }
            }
            if matches!(op, 0x0a | 0x0b) {
                write = false;
                let comparison = if op == 0x0b {
                    x > y
                } else {
                    (x as i32) > (y as i32)
                };
                flags |= ((old >> 1) & 0x7f00_0000) | if comparison { 1 << 31 } else { 0 };
            }
            if write {
                self.set_r(lane, n, v);
            }
            v
        } else {
            flags |= AF;
            let mut integer = false;
            let mut integer_value = 0;
            let v = match op {
                0x81 => fx + fy,
                0x82 => fx - fy,
                0x91 => (fx + fy).abs(),
                0x92 => (fx - fy).abs(),
                0x89 => (fx + fy) * 0.5,
                0x8a => {
                    write = false;
                    fx - fy
                }
                0xa1 | 0xa5 => fx,
                0xa2 => -fx,
                0xb0 => {
                    if fx.is_sign_negative() {
                        flags |= 1 << 4;
                    }
                    fx.abs()
                }
                0xbd => fx * pow2((y as i32).clamp(-2048, 2048)),
                0xc9 | 0xcd | 0xd9 | 0xdd => {
                    integer = true;
                    let f = if op & 0x10 != 0 {
                        fx * pow2((y as i32).clamp(-2048, 2048))
                    } else {
                        fx
                    };
                    let f = if op & 4 != 0 || self.mode1 & (1 << 15) != 0 {
                        (f as i64) as f64
                    } else {
                        round_integer(f)
                    };
                    if !f.is_finite() || f > i32::MAX as f64 || f < i32::MIN as f64 {
                        flags |= 1 << 5;
                        integer_value = if self.mode1 & (1 << 13) != 0 {
                            if f < 0.0 {
                                i32::MIN as u32
                            } else {
                                i32::MAX as u32
                            }
                        } else {
                            0x8000_0000
                        };
                    } else {
                        integer_value = f as i32 as u32;
                    }
                    f
                }
                0xca => (x as i32) as f64,
                0xda => (x as i32) as f64 * pow2((y as i32).clamp(-2048, 2048)),
                0xad => {
                    integer = true;
                    integer_value = if fx == 0.0 {
                        0
                    } else if !fx.is_finite() {
                        u32::MAX
                    } else {
                        0x8000_0000 | ((pack_float(fx, 0) & 0x7fff_ffff) as u32)
                    };
                    if fx.is_sign_negative() {
                        flags |= 1 << 4;
                    }
                    if fx.is_infinite() {
                        flags |= AV;
                    }
                    0.0
                }
                0xc1 => {
                    integer = true;
                    integer_value = if fx == 0.0 {
                        i32::MIN as u32
                    } else {
                        (((fx.to_bits() >> 52) & 2047) as i32 - 1023) as u32
                    };
                    integer_value as i32 as f64
                }
                0xe0 => fx.copysign(fy),
                0xe1 => fx.min(fy),
                0xe2 => fx.max(fy),
                0xe3 => fx.max(-fy.abs()).min(fy.abs()),
                _ => return Err(Fault::UnsupportedCompute),
            };
            if v.is_nan() {
                flags |= 1 << 5;
                self.sticky[lane] |= 1 << 10;
            }
            let packed = pack_float(v, self.mode1);
            if if integer {
                integer_value == 0
            } else {
                packed & 0x7fff_ffff_ff == 0
            } {
                flags |= AZ;
            }
            if v < 0.0 {
                flags |= AN;
            }
            if v.is_infinite() && fx.is_finite() && fy.is_finite() {
                flags |= AV;
            }
            if op == 0x8a {
                flags |= ((old >> 1) & 0x7f00_0000) | if fx > fy { 1 << 31 } else { 0 };
            }
            if write {
                if integer {
                    self.set_r(lane, n, integer_value)
                } else {
                    self.put_float(lane, n, v)
                }
            }
            (packed >> 8) as u32
        };
        let _ = result;
        let mask = 0x3f
            | AF
            | if matches!(op, 0x0a | 0x0b | 0x8a) {
                0xff00_0000
            } else {
                0
            };
        self.astat[lane] = (old & !mask) | flags;
        Ok(())
    }
    fn shift(&mut self, op: u8, n: usize, x: u32, y: u32, lane: usize) -> Result<(), Fault> {
        let old = self.r(lane, n);
        let amount = y as i8 as i32;
        let mut write = true;
        let mut flags = if x & 0x8000_0000 != 0 { SS } else { 0 };
        let len = ((y >> 6) & 63).min(32);
        let bit = y & 63;
        let mask = if len == 32 {
            u32::MAX
        } else {
            (1u32 << len) - 1
        };
        let result = match op {
            0x00 | 0x20 => {
                let v = if amount >= 32 || amount <= -32 {
                    0
                } else if amount >= 0 {
                    x << amount
                } else {
                    x >> -amount
                };
                if amount > 0 && (amount >= 32 && x != 0 || amount < 32 && x >> (32 - amount) != 0)
                {
                    flags |= SV;
                }
                if op == 0x20 { v | old } else { v }
            }
            0x04 | 0x24 => {
                let v = if amount >= 32 {
                    0
                } else if amount <= -32 {
                    (x as i32 >> 31) as u32
                } else if amount >= 0 {
                    x << amount
                } else {
                    (x as i32 >> -amount) as u32
                };
                if op == 0x24 { v | old } else { v }
            }
            0x08 => x.rotate_left((amount & 31) as u32),
            0xc0 => {
                if y < 32 {
                    x | 1u32.wrapping_shl(y)
                } else {
                    flags |= SV;
                    x
                }
            }
            0xc4 => {
                if y < 32 {
                    x & !1u32.wrapping_shl(y)
                } else {
                    flags |= SV;
                    x
                }
            }
            0xc8 => {
                if y < 32 {
                    x ^ 1u32.wrapping_shl(y)
                } else {
                    flags |= SV;
                    x
                }
            }
            0xcc => {
                write = false;
                if y < 32 {
                    x & 1u32.wrapping_shl(y)
                } else {
                    flags |= SV;
                    0
                }
            }
            0x40 | 0x48 => {
                let v = if bit >= 32 { 0 } else { (x >> bit) & mask };
                let width = len.min(32u32.saturating_sub(bit));
                if op == 0x48 && width > 0 {
                    ((v << (32 - width)) as i32 >> (32 - width)) as u32
                } else {
                    v
                }
            }
            0x44 | 0x4c | 0x64 | 0x6c => {
                let value = if op & 8 != 0 && len > 0 && len < 32 {
                    (((x & mask) << (32 - len)) as i32 >> (32 - len)) as u32
                } else {
                    x & mask
                };
                let v = if bit >= 32 { 0 } else { value << bit };
                if op & 0x20 != 0 { v | old } else { v }
            }
            0x80 => {
                let zeros = if x & 0x8000_0000 != 0 {
                    (!x).leading_zeros()
                } else {
                    x.leading_zeros()
                };
                zeros.saturating_sub(1)
            }
            0x88 => x.leading_zeros(),
            0x8c => (!x).leading_zeros(),
            _ => return Err(Fault::UnsupportedCompute),
        };
        if result == 0 {
            flags |= SZ;
        }
        self.astat[lane] = (self.astat[lane] & !(SS | SV | SZ)) | flags;
        if write {
            self.set_r(lane, n, result);
        }
        Ok(())
    }
    fn multiply(
        &mut self,
        op: u8,
        n: usize,
        x: u32,
        y: u32,
        fx: f64,
        fy: f64,
        lane: usize,
    ) -> Result<(), Fault> {
        let old = self.astat[lane];
        let mut flags = 0;
        if op == 0x30 {
            let v = fx * fy;
            self.put_float(lane, n, v);
            if v < 0.0 {
                flags |= 1 << 6;
            }
            if v.is_infinite() && fx.is_finite() && fy.is_finite() {
                flags |= 1 << 7;
            }
            if v.is_nan() {
                flags |= 1 << 9;
            }
        } else if matches!(op, 0x14 | 0x16) {
            let bank = usize::from(op == 0x16) ^ usize::from(self.mode1 & 4 != 0);
            self.mr[lane][bank] = 0;
        } else if op >= 0x40 {
            let x = if op & 0x10 != 0 {
                i128::from(x as i32)
            } else {
                i128::from(x)
            };
            let y = if op & 0x20 != 0 {
                i128::from(y as i32)
            } else {
                i128::from(y)
            };
            let frac = op & 8 != 0;
            let product = (x * y) << u32::from(frac);
            let dest = (op >> 1) & 3;
            let bank = usize::from(dest & 1 != 0) ^ usize::from(self.mode1 & 4 != 0);
            let v = match op >> 6 {
                1 => product,
                2 => self.mr[lane][bank] + product,
                3 => self.mr[lane][bank] - product,
                _ => return Err(Fault::UnsupportedCompute),
            };
            let shift = if frac { 32 } else { 0 };
            let mut result = v >> shift;
            if op & 1 != 0 && frac {
                let rem = v & 0xffff_ffff;
                if rem > 0x8000_0000 || (rem == 0x8000_0000 && result & 1 != 0) {
                    result += 1;
                }
            }
            if result < 0 {
                flags |= 1 << 6;
            }
            if result < i128::from(i32::MIN) || result > i128::from(i32::MAX) {
                flags |= 1 << 7;
            }
            if dest < 2 {
                self.set_r(lane, n, result as u32);
            } else {
                self.mr[lane][bank] = (v << 48) >> 48;
            }
        } else {
            return Err(Fault::UnsupportedCompute);
        }
        self.astat[lane] = (old & !0x3c0) | flags;
        Ok(())
    }
    fn compute(&mut self, c: Compute, lane: usize) -> Result<(), Fault> {
        match c {
            Compute::Single {
                unit,
                opcode,
                result,
                x,
                y,
            } => {
                let a = self.r(lane, x as usize);
                let b = self.r(lane, y as usize);
                let fa = self.get_float(lane, x as usize);
                let fb = self.get_float(lane, y as usize);
                match unit {
                    Unit::Alu if matches!(opcode, 0xc4 | 0xc5) => {
                        self.seed(opcode, result as usize, x as usize, lane)
                    }
                    Unit::Alu => self.alu(opcode, result as usize, a, b, fa, fb, lane),
                    Unit::Multiplier => self.multiply(opcode, result as usize, a, b, fa, fb, lane),
                    Unit::Shifter => self.shift(opcode, result as usize, a, b, lane),
                    _ => Err(Fault::UnsupportedCompute),
                }
            }
            Compute::Short {
                opcode,
                result,
                input,
            } => {
                let n = result as usize;
                let x = input as usize;
                let (unit, op, first) = match opcode {
                    0 => (Unit::Alu, 1, n),
                    1 => (Unit::Alu, 2, n),
                    2 => (Unit::Alu, 0x21, x),
                    3 => (Unit::Alu, 0x0a, n),
                    4 => (Unit::Alu, 0x43, x),
                    5 => (Unit::Alu, 0x29, x),
                    6 => (Unit::Alu, 0x2a, x),
                    7 => (Unit::Multiplier, 0x70, n),
                    8 => (Unit::Alu, 0x81, n),
                    9 => (Unit::Alu, 0x82, n),
                    10 => (Unit::Alu, 0xca, x),
                    11 => (Unit::Alu, 0x8a, n),
                    12 => (Unit::Alu, 0x40, n),
                    13 => (Unit::Alu, 0x41, n),
                    14 => (Unit::Alu, 0x42, n),
                    15 => (Unit::Multiplier, 0x30, n),
                    _ => return Err(Fault::UnsupportedCompute),
                };
                self.compute(
                    Compute::Single {
                        unit,
                        opcode: op,
                        result,
                        x: first as u8,
                        y: input,
                    },
                    lane,
                )
            }
            Compute::ShiftImmediate {
                opcode,
                result,
                input,
                immediate,
            } => {
                let y = u32::from(immediate & 255) | ((u32::from(immediate >> 8) & 15) << 8);
                self.shift(
                    opcode << 2,
                    result as usize,
                    self.r(lane, input as usize),
                    y,
                    lane,
                )
            }
            Compute::DualAlu {
                float,
                add,
                subtract,
                x,
                y,
            } => {
                let a = self.r(lane, x as usize);
                let b = self.r(lane, y as usize);
                let fa = self.get_float(lane, x as usize);
                let fb = self.get_float(lane, y as usize);
                let base = if float { 0x80 } else { 0 };
                self.alu(base | 1, add as usize, a, b, fa, fb, lane)?;
                let flags = self.astat[lane];
                self.alu(base | 2, subtract as usize, a, b, fa, fb, lane)?;
                self.astat[lane] |= flags & (AZ | AV | AN);
                Ok(())
            }
            Compute::MrTransfer { encoded } => {
                let n = ((encoded >> 8) & 15) as usize;
                let mr = ((encoded >> 12) & 15) as usize;
                let bank = (mr >> 2) ^ usize::from(self.mode1 & 4 != 0);
                let part = mr & 3;
                if bank > 1 || part > 2 {
                    return Err(Fault::UnsupportedCompute);
                }
                let shift = part * 32;
                if encoded & (1 << 16) != 0 {
                    let mask = if part == 2 { 0xffff } else { 0xffff_ffff };
                    let value = i128::from(self.r(lane, n)) & mask;
                    self.mr[lane][bank] =
                        (self.mr[lane][bank] & !(mask << shift)) | (value << shift);
                    self.mr[lane][bank] = (self.mr[lane][bank] << 48) >> 48;
                } else {
                    self.set_r(lane, n, (self.mr[lane][bank] >> shift) as u32);
                }
                Ok(())
            }
            Compute::MultiplyAlu {
                opcode,
                multiply,
                alu,
                mx,
                my,
                ax,
                ay,
            } => {
                let x = self.r(lane, ax as usize);
                let y = self.r(lane, ay as usize);
                let fx = self.get_float(lane, ax as usize);
                let fy = self.get_float(lane, ay as usize);
                let (m, a) = match opcode {
                    4..=6 => (0x7f, [1, 2, 9][opcode as usize - 4]),
                    8..=10 => (0xbe, [1, 2, 9][opcode as usize - 8]),
                    12..=14 => (0xbd, [1, 2, 9][opcode as usize - 12]),
                    16..=18 => (0xfe, [1, 2, 9][opcode as usize - 16]),
                    20..=22 => (0xfd, [1, 2, 9][opcode as usize - 20]),
                    24..=31 => (
                        0x30,
                        [0x81, 0x82, 0xda, 0xd9, 0x89, 0xb0, 0xe2, 0xe1][opcode as usize - 24],
                    ),
                    _ => return Err(Fault::UnsupportedCompute),
                };
                self.compute(
                    Compute::Single {
                        unit: Unit::Multiplier,
                        opcode: m,
                        result: multiply,
                        x: mx,
                        y: my,
                    },
                    lane,
                )?;
                self.alu(a, alu as usize, x, y, fx, fy, lane)
            }
            Compute::MultiplyDualAlu {
                float,
                multiply,
                add,
                subtract,
                mx,
                my,
                ax,
                ay,
            } => {
                let a = self.r(lane, ax as usize);
                let b = self.r(lane, ay as usize);
                let fa = self.get_float(lane, ax as usize);
                let fb = self.get_float(lane, ay as usize);
                self.compute(
                    Compute::Single {
                        unit: Unit::Multiplier,
                        opcode: if float { 0x30 } else { 0x7f },
                        result: multiply,
                        x: mx,
                        y: my,
                    },
                    lane,
                )?;
                let base = if float { 0x80 } else { 0 };
                self.alu(base | 1, add as usize, a, b, fa, fb, lane)?;
                self.alu(base | 2, subtract as usize, a, b, fa, fb, lane)
            }
        }
    }
}
