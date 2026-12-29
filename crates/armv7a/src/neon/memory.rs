//! Element/structure transfers. An explicit alignment promise is checked even
//! when SCTLR.A is clear; ordinary elements retain the MMU's alignment policy.
use super::*;
impl Cpu {
    pub(crate) fn neon_ls<B: Bus>(&mut self, bus: &mut B, i: u32) -> Res<()> {
        if !self.neon_enabled() {
            self.undefined();
            return Ok(());
        }
        let d = (((i >> 18) & 16) | ((i >> 12) & 15)) as usize;
        let n = ((i >> 16) & 15) as usize;
        let m = (i & 15) as usize;
        let load = i & (1 << 21) != 0;
        let base = self.r[n];
        if n == 15 || i & (1 << 20) != 0 {
            self.undefined();
            return Ok(());
        }
        let offset = if m != 13 && m != 15 { self.r[m] } else { 0 };
        let user = !self.privileged();
        let mut address = base;
        if i & (1 << 23) == 0 {
            let typ = (i >> 8) & 15;
            let size = (i >> 6) & 3;
            let align = (i >> 4) & 3;
            let (structures, regs, inc) = match typ {
                7 => (1, 1, 1),
                10 => (1, 2, 1),
                6 => (1, 3, 1),
                2 => (1, 4, 1),
                8 => (2, 1, 1),
                9 => (2, 1, 2),
                3 => (2, 2, 2),
                4 => (3, 1, 1),
                5 => (3, 1, 2),
                0 => (4, 1, 1),
                1 => (4, 1, 2),
                _ => {
                    self.undefined();
                    return Ok(());
                }
            };
            if (size == 3 && structures != 1)
                || ((typ == 7 || typ == 6 || structures == 3) && align >= 2)
                || ((typ == 10 || typ == 8 || typ == 9) && align == 3)
                || d + (structures - 1) * inc + regs > 32
            {
                self.undefined();
                return Ok(());
            }
            self.align(base, if align == 0 { 1 } else { 4 << align }, !load)?;
            let bytes = 1 << size;
            for r in 0..regs {
                for e in 0..8 / bytes {
                    for s in 0..structures {
                        let reg = d + r + s * inc;
                        if bytes == 8 && self.cp15.sctlr & 2 != 0 {
                            self.align(address, 8, !load)?;
                        }
                        self.neon_element(bus, reg, e as usize, bytes, address, load, user)?;
                        address = address.wrapping_add(bytes);
                    }
                }
            }
        } else {
            let structures = ((i >> 8) & 3) as usize + 1;
            let size = (i >> 10) & 3;
            let ia = (i >> 4) & 15;
            if size == 3 {
                if !load {
                    self.undefined();
                    return Ok(());
                }
                let sz = (i >> 6) & 3;
                let t = (i >> 5) & 1;
                let a = i & 16 != 0;
                let inc = if structures == 1 { 1 } else { 1 + t as usize };
                let regs = if structures == 1 { 1 + t as usize } else { 1 };
                if (sz == 3 && (structures != 4 || !a))
                    || (structures == 1 && sz == 0 && a)
                    || (structures == 3 && a)
                    || d + (structures - 1) * inc + regs > 32
                {
                    self.undefined();
                    return Ok(());
                }
                let bytes = if sz == 3 { 4 } else { 1 << sz };
                let alignment = if !a {
                    1
                } else if structures == 4 && sz >= 2 {
                    if sz == 3 { 16 } else { 8 }
                } else {
                    structures as u32 * bytes
                };
                self.align(base, alignment, false)?;
                for s in 0..structures {
                    let v = self.rd(bus, address, bytes, user)?;
                    let mut repeated = 0;
                    for k in 0..8 / bytes {
                        repeated |= (v as u64) << (k * bytes * 8);
                    }
                    for r in 0..regs {
                        self.vfp.d[d + s * inc + r] = repeated;
                    }
                    address = address.wrapping_add(bytes);
                }
            } else {
                let bytes = 1 << size;
                let index = ia >> (size + 1);
                let inc = if size == 0 { 1 } else { 1 + ((ia >> size) & 1) as usize };
                let (alignment, invalid) = match (structures, size) {
                    (1, 0) => (1, ia & 1 != 0),
                    (1, 1) => (if ia & 1 != 0 { 2 } else { 1 }, ia & 2 != 0),
                    (1, 2) => (if ia & 3 != 0 { 4 } else { 1 }, ia & 4 != 0 || !matches!(ia & 3, 0 | 3)),
                    (2, _) => (if ia & 1 != 0 { 2 * bytes } else { 1 }, size == 2 && ia & 2 != 0),
                    (3, _) => (1, ia & if size == 2 { 3 } else { 1 } != 0),
                    (4, 0 | 1) => (if ia & 1 != 0 { 4 * bytes } else { 1 }, false),
                    (4, 2) => (if ia & 3 == 0 { 1 } else { 4 << (ia & 3) }, ia & 3 == 3),
                    _ => unreachable!(),
                };
                let inc = if structures == 1 { 1 } else { inc };
                if invalid || d + (structures - 1) * inc >= 32 {
                    self.undefined();
                    return Ok(());
                }
                self.align(base, alignment, !load)?;
                for s in 0..structures {
                    self.neon_element(bus, d + s * inc, index as usize, bytes, address, load, user)?;
                    address = address.wrapping_add(bytes);
                }
            }
        }
        if m != 15 {
            self.r[n] = if m == 13 { address } else { base.wrapping_add(offset) };
        }
        Ok(())
    }
    fn neon_element<B: Bus>(
        &mut self,
        bus: &mut B,
        reg: usize,
        index: usize,
        bytes: u32,
        address: u32,
        load: bool,
        user: bool,
    ) -> Res<()> {
        let shift = index as u32 * bytes * 8;
        if load {
            let lo = self.rd(bus, address, bytes.min(4), user)? as u64;
            let v = if bytes == 8 {
                lo | (self.rd(bus, address.wrapping_add(4), 4, user)? as u64) << 32
            } else {
                lo
            };
            let mask = mask(bytes * 8) << shift;
            self.vfp.d[reg] = (self.vfp.d[reg] & !mask) | v << shift;
        } else {
            let v = self.vfp.d[reg] >> shift;
            self.wr(bus, address, bytes.min(4), v as u32, user)?;
            if bytes == 8 {
                self.wr(bus, address.wrapping_add(4), 4, (v >> 32) as u32, user)?;
            }
        }
        Ok(())
    }
}
