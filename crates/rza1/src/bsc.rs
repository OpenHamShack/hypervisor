//! BSC configuration reached by the ARM memory-init helpers.
//! R01UH0403EJ0700 table 8.4, sections 8.4.1-10 and 8.5.5(11).
//! External memory is supplied by GuestMem. Bus wait/refresh timing is not
//! simulated; live refresh-counter/status observations deliberately fail.

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Bsc {
    common: u32,
    bus: [u32; 3], // CS1..3; SPI boot modes 3..5 reset (table 8.4 note 1).
    wait: [u32; 3],
    timeout: [u32; 3],
    sdcr: u32,
    refresh_control: u8,
    refresh_started: bool,
    refresh_count: u8,
    refresh_constant: u8,
    timeout_enable: u8,
    pub mode_writes: u32,
}
impl Bsc {
    pub const fn new() -> Self {
        Self {
            common: 0x1018,
            bus: [0x36db_0e00; 3],
            wait: [0x500; 3],
            timeout: [0; 3],
            sdcr: 0,
            refresh_control: 0,
            refresh_started: false,
            refresh_count: 0,
            refresh_constant: 0,
            timeout_enable: 0,
            mode_writes: 0,
        }
    }
    /// RTCSR has been given a refresh clock since reset: SDRAM is being
    /// refreshed (the IC-9700's cold-power retention model asks).
    pub fn refresh_running(&self) -> bool { self.refresh_started }
    pub fn read(&self, addr: u32, size: u8) -> Option<u32> {
        if size != 4 {
            return None;
        }
        Some(match addr.wrapping_sub(super::map::BSC_BASE) {
            0 => self.common,
            o @ (8 | 12 | 16) => self.bus[(o / 4 - 2) as usize],
            o @ (0x2c | 0x30 | 0x34) => self.wait[((o - 0x2c) / 4) as usize],
            0x4c => self.sdcr,
            0x50 if !self.refresh_started => u32::from(self.refresh_control),
            0x54 if !self.refresh_started => u32::from(self.refresh_count),
            0x58 => u32::from(self.refresh_constant),
            o @ (0x64 | 0x68 | 0x6c) => self.timeout[((o - 0x64) / 4) as usize],
            0x84 => u32::from(self.timeout_enable),
            _ => return None,
        })
    }
    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        // Table 8.15: CS3, 16-bit bus, CAS=2, sequential burst length 1.
        // The address supplies the SDRAM mode; write data is ignored.
        if addr == 0x3fff_e040 && size == 2 {
            if self.bus[2] & 0x7600 != 0x4400 {
                return false;
            }
            self.mode_writes += 1;
            return true;
        }
        if size != 4 {
            return false;
        }
        match addr.wrapping_sub(super::map::BSC_BASE) {
            0 => self.common = (value & 0x1100_0603) | 0x1018,
            o @ (8 | 12 | 16) => {
                let kind = (value >> 12) & 7;
                if !matches!(kind, 0 | 3 | 4) || (o == 8 && kind == 4) {
                    return false;
                }
                self.bus[(o / 4 - 2) as usize] = (value & 0x7fff_7600) | 0x800;
            }
            o @ (0x2c | 0x30 | 0x34) => {
                let n = ((o - 0x2c) / 4) as usize;
                let (mask, fixed) = if self.bus[n] & 0x7000 == 0x4000 {
                    if n == 1 { (0x180, 0x400) } else { (0x6d9b, 0) }
                } else if n == 0 {
                    (0x0017_1fc3, 0)
                } else {
                    (0x0010_07c0, 0)
                };
                self.wait[n] = (value & mask) | fixed;
            }
            0x4c => self.sdcr = value & 0x001b_2f1b,
            0x50 => {
                if value >> 16 == 0xa55a {
                    // Interval interrupt generation is outside this model.
                    if value & 0x40 != 0 {
                        return false;
                    }
                    self.refresh_control = value as u8 & 0x7f;
                    self.refresh_started |= value & 0x38 != 0;
                }
            }
            0x54 if value >> 16 == 0xa55a => self.refresh_count = value as u8,
            0x58 if value >> 16 == 0xa55a => self.refresh_constant = value as u8,
            0x54 | 0x58 => {} // Write protection ignores an incorrect key.
            o @ (0x64 | 0x68 | 0x6c) => self.timeout[((o - 0x64) / 4) as usize] = value & 0xffff,
            0x84 => self.timeout_enable = value as u8 & 0x3f,
            _ => return false,
        }
        true
    }
}
impl Default for Bsc {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const BASE: u32 = super::super::map::BSC_BASE;
    #[test]
    fn reset_masks_and_sdcr_read_modify_write() {
        let mut b = Bsc::new();
        assert_eq!(b.read(BASE, 4), Some(0x1018));
        assert!(b.write(BASE, 4, u32::MAX));
        assert_eq!(b.read(BASE, 4), Some(0x1100_161b));
        assert_eq!(b.read(BASE + 0x4c, 4), Some(0));
        assert!(b.write(BASE + 0x4c, 4, u32::MAX));
        assert_eq!(b.read(BASE + 0x4c, 4), Some(0x001b_2f1b));
        let geometry = 0x000a_0011;
        assert!(b.write(BASE + 0x4c, 4, geometry));
        let old = b.read(BASE + 0x4c, 4).unwrap();
        assert!(b.write(BASE + 0x4c, 4, (old & !0xc00) | 0xc00));
        assert_eq!(b.read(BASE + 0x4c, 4), Some(geometry | 0xc00));
        assert!(b.write(BASE + 0x84, 4, u32::MAX));
        assert_eq!(b.read(BASE + 0x84, 4), Some(0x3f));
    }
    #[test]
    fn keyed_refresh_configuration_never_fakes_running_observations() {
        let mut b = Bsc::new();
        assert!(b.write(BASE + 0x58, 4, 0x37));
        assert_eq!(b.read(BASE + 0x58, 4), Some(0));
        assert!(b.write(BASE + 0x58, 4, 0xa55a_0037));
        assert_eq!(b.read(BASE + 0x58, 4), Some(0x37));
        assert!(b.write(BASE + 0x50, 4, 0xa55a_0008));
        assert_eq!(b.read(BASE + 0x50, 4), None);
        assert_eq!(b.read(BASE + 0x54, 4), None);
        assert!(b.write(BASE + 0x50, 4, 0xa55a_0000));
        assert_eq!(
            b.read(BASE + 0x50, 4),
            None,
            "stopping does not invent the unknown match flag"
        );
        assert!(!b.write(BASE + 0x50, 4, 0xa55a_0048));
    }
    #[test]
    fn bus_type_masks_mrs_and_unimplemented_accesses() {
        let mut b = Bsc::new();
        assert_eq!(b.read(BASE + 8, 4), Some(0x36db_0e00));
        assert!(b.write(BASE + 0x10, 4, 0x4400));
        assert!(b.write(BASE + 0x34, 4, u32::MAX));
        assert_eq!(b.read(BASE + 0x34, 4), Some(0x6d9b));
        assert!(b.write(0x3fff_e040, 2, 0x1234));
        assert_eq!(b.mode_writes, 1);
        for (addr, size) in [
            (BASE + 4, 4),
            (BASE + 0x20, 4),
            (BASE + 0x4c, 2),
            (0x3fff_e040, 4),
        ] {
            assert_eq!(b.read(addr, size), None);
            assert!(!b.write(addr, size, 0));
        }
    }
}
