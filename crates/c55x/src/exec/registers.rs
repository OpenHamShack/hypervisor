//! SPRU371F sections 2.2, 2.9, 2.10 and table 5-6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reg {
    Ac0,
    Ac1,
    Ac2,
    Ac3,
    T0,
    T1,
    T2,
    T3,
    Xar0,
    Xar1,
    Xar2,
    Xar3,
    Xar4,
    Xar5,
    Xar6,
    Xar7,
    Xsp,
    Xssp,
    Xdp,
    Xcdp,
    St0,
    St1,
    St2,
    St3,
    Brc0,
    Brc1,
    Brs1,
    Csr,
    Rptc,
    Rsa0,
    Rsa1,
    Rea0,
    Rea1,
    Bk03,
    Bk47,
    Bkc,
    Bsa01,
    Bsa23,
    Bsa45,
    Bsa67,
    Bsac,
    Trn0,
    Trn1,
    Ier0,
    Ier1,
    Ifr0,
    Ifr1,
    Ivpd,
    Ivph,
    Reta,
    Pdp,
    Cfct,
}
pub(crate) const COUNT: usize = Reg::Cfct as usize + 1;
pub(crate) const AC: [Reg; 4] = [Reg::Ac0, Reg::Ac1, Reg::Ac2, Reg::Ac3];
pub(crate) const TA: [Reg; 16] = [
    Reg::Ac0,
    Reg::Ac1,
    Reg::Ac2,
    Reg::Ac3,
    Reg::T0,
    Reg::T1,
    Reg::T2,
    Reg::T3,
    Reg::Xar0,
    Reg::Xar1,
    Reg::Xar2,
    Reg::Xar3,
    Reg::Xar4,
    Reg::Xar5,
    Reg::Xar6,
    Reg::Xar7,
];
pub(crate) const XA: [Reg; 16] = [
    Reg::Ac0,
    Reg::Ac1,
    Reg::Ac2,
    Reg::Ac3,
    Reg::Xsp,
    Reg::Xssp,
    Reg::Xdp,
    Reg::Xcdp,
    Reg::Xar0,
    Reg::Xar1,
    Reg::Xar2,
    Reg::Xar3,
    Reg::Xar4,
    Reg::Xar5,
    Reg::Xar6,
    Reg::Xar7,
];
pub(crate) const ST: [Reg; 4] = [Reg::St0, Reg::St1, Reg::St2, Reg::St3];

/// Values are normalized on writes. No Debug implementation: register dumps
/// may contain private image data. AC values are stored as 40 raw bits.
#[derive(Clone, PartialEq, Eq)]
pub struct Registers {
    pub(crate) values: [u64; COUNT],
}
impl Default for Registers {
    fn default() -> Self {
        let mut r = Self { values: [0; COUNT] };
        r.write(Reg::St0, 0x3800);
        r.write(Reg::St1, 0x2920);
        r.write(Reg::St2, 0x7000);
        r.write(Reg::St3, 0x1c00);
        r.write(Reg::Ivpd, 0xffff);
        r.write(Reg::Ivph, 0xffff);
        r
    }
}
impl Registers {
    pub fn read(&self, r: Reg) -> u64 {
        self.values[r as usize]
    }
    pub fn signed_ac(&self, index: usize) -> Option<i64> {
        AC.get(index).map(|r| ((self.read(*r) << 24) as i64) >> 24)
    }
    pub fn write(&mut self, r: Reg, v: u64) {
        use Reg::*;
        let mask = match r {
            Ac0 | Ac1 | Ac2 | Ac3 => 0xff_ffff_ffff,
            Xar0 | Xar1 | Xar2 | Xar3 | Xar4 | Xar5 | Xar6 | Xar7 | Xsp | Xssp | Xdp | Xcdp => {
                0x7f_ffff
            }
            Rsa0 | Rsa1 | Rea0 | Rea1 | Reta => 0xff_ffff,
            Cfct => 0xff,
            Pdp => 0x1ff,
            Ier1 | Ifr1 => 0x7ff,
            _ => 0xffff,
        };
        self.values[r as usize] = v & mask;
        // XSP and XSSP share SPH (SPRU371F 2.6.7).
        match r {
            Xsp => self.values[Xssp as usize] = (v & 0x7f0000) | (self.read(Xssp) & 0xffff),
            Xssp => self.values[Xsp as usize] = (v & 0x7f0000) | (self.read(Xsp) & 0xffff),
            Brc1 => self.values[Brs1 as usize] = v & 0xffff,
            _ => (),
        }
    }
    pub(crate) fn flag(&self, r: Reg, bit: u32) -> bool {
        self.read(r) & (1 << bit) != 0
    }
    pub(crate) fn mmr(address: u32) -> Option<(Reg, u32, u64)> {
        use Reg::*;
        Some(match address {
            0 => (Ier0, 0, 0xffff),
            1 => (Ifr0, 0, 0xffff),
            2 => (St0, 0, 0xffff),
            3 => (St1, 0, 0xffff),
            4 => (St3, 0, 0xffff),
            6 | 7 | 0x1d => return None, // Protected C54x aliases are unsupported.
            8..=10 => (
                Ac0,
                (address - 8) * 16,
                if address == 10 { 255 } else { 65535 },
            ),
            11..=13 => (
                Ac1,
                (address - 11) * 16,
                if address == 13 { 255 } else { 65535 },
            ),
            14 | 0x23 => (T3, 0, 0xffff),
            15 => (Trn0, 0, 0xffff),
            0x10..=0x17 => (TA[(address - 0x10 + 8) as usize], 0, 0xffff),
            0x18 | 0x4d => (Xsp, 0, 0xffff),
            0x19 => (Bk03, 0, 0xffff),
            0x1a => (Brc0, 0, 0xffff),
            0x1b | 0x3d => (Rsa0, 0, 0xffff),
            0x1c | 0x3f => (Rea0, 0, 0xffff),
            0x20..=0x22 => (TA[(address - 0x20 + 4) as usize], 0, 0xffff),
            0x24..=0x26 => (
                Ac2,
                (address - 0x24) * 16,
                if address == 0x26 { 255 } else { 65535 },
            ),
            0x27 => (Xcdp, 0, 0xffff),
            0x28..=0x2a => (
                Ac3,
                (address - 0x28) * 16,
                if address == 0x2a { 255 } else { 65535 },
            ),
            0x2b => (Xdp, 16, 127),
            0x2e => (Xdp, 0, 0xffff),
            0x2f => (Pdp, 0, 0x1ff),
            0x30 => (Bk47, 0, 0xffff),
            0x31 => (Bkc, 0, 0xffff),
            0x32 => (Bsa01, 0, 0xffff),
            0x33 => (Bsa23, 0, 0xffff),
            0x34 => (Bsa45, 0, 0xffff),
            0x35 => (Bsa67, 0, 0xffff),
            0x36 => (Bsac, 0, 0xffff),
            0x38 => (Trn1, 0, 0xffff),
            0x39 => (Brc1, 0, 0xffff),
            0x3a => (Brs1, 0, 0xffff),
            0x3b => (Csr, 0, 0xffff),
            0x3c => (Rsa0, 16, 255),
            0x3e => (Rea0, 16, 255),
            0x40 => (Rsa1, 16, 255),
            0x41 => (Rsa1, 0, 0xffff),
            0x42 => (Rea1, 16, 255),
            0x43 => (Rea1, 0, 0xffff),
            0x44 => (Rptc, 0, 0xffff),
            0x45 => (Ier1, 0, 0x7ff),
            0x46 => (Ifr1, 0, 0x7ff),
            0x49 => (Ivpd, 0, 0xffff),
            0x4a => (Ivph, 0, 0xffff),
            0x4b => (St2, 0, 0xffff),
            0x4c => (Xssp, 0, 0xffff),
            0x4e => (Xsp, 16, 127),
            0x4f => (Xcdp, 16, 127),
            _ => return None,
        })
    }
}
