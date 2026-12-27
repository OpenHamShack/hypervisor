//! Functional C5517 devices from TI SPRUH16B chapters 1, 5, 9, 12 and 14.
//! No host I/O, network, radio or canned protocol replies. SPI master shifts
//! require an external target; no flash contents are supplied here. DMA,
//! I2S, watchdog and unimplemented modes return explicit errors.
use crate::exec::{Bus, BusError};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnknownAccess {
    pub port: u16,
    pub write: bool,
}

/// I2S configuration only (SPRUH16B 7.2.15, 7.3/7.4). Slave clocks and
/// audio data have no source here; no serializer interrupt is fabricated.
#[derive(Default)]
struct I2sConfig {
    control: u16,
    rate: u16,
    mask: u16,
}
impl I2sConfig {
    fn read(&self, offset: u16) -> Result<u16, BusError> {
        Ok(match offset {
            0 => self.control,
            4 => self.rate,
            0x14 => self.mask,
            // Reset flags stay clear without an external slave clock.
            0x10 => 0,
            _ => return Err(BusError::Unmapped),
        })
    }
    fn write(&mut self, offset: u16, value: u16) -> Result<(), BusError> {
        match offset {
            0 => {
                // Clock generation and digital loopback require a fuller model.
                if value & 0x8000 != 0 && value & 0x0802 != 0 {
                    return Err(BusError::Unsupported);
                }
                if (value >> 2) & 15 > 8 {
                    return Err(BusError::Unsupported);
                }
                self.control = value & 0x9fff;
            }
            4 => self.rate = value & 0x3f,
            0x14 => {
                // TI declares simultaneous mono/stereo masks undefined.
                if value & 0x30 == 0x30 || value & 0x0c == 0x0c {
                    return Err(BusError::Unsupported);
                }
                self.mask = value & 0x3f;
            }
            0x10 => return Err(BusError::ReadOnly),
            _ => return Err(BusError::Unmapped),
        }
        Ok(())
    }
}

/// Channel-zero, non-FIFO McSPI slave. Master clocks are supplied explicitly
/// one word at a time; a receiver read consumes the hardware holding register.
/// Payloads deliberately have no Debug implementation.
pub struct McSpi {
    sysconfig: u16,
    irq: u16,
    enable: u16,
    wake: u16,
    control: u16,
    conf: [u16; 2],
    channel: u16,
    tx: u32,
    rx: u32,
    rx_full: bool,
    tx_empty: bool,
    clock_stop: bool,
    clock_gated: bool,
}
impl Default for McSpi {
    fn default() -> Self {
        Self {
            sysconfig: 0,
            irq: 0,
            enable: 0,
            wake: 0,
            control: 4,
            conf: [0; 2],
            channel: 0,
            tx: 0,
            rx: 0,
            rx_full: false,
            tx_empty: true,
            clock_stop: false,
            clock_gated: false,
        }
    }
}
impl McSpi {
    pub fn ready(&self) -> bool {
        self.channel & 1 != 0 && self.control & 4 != 0 && !self.clock_stop && !self.clock_gated
    }
    pub fn rx_pending(&self) -> bool {
        self.rx_full
    }
    /// A firmware-written word is available in the transmit holding register.
    /// This is distinct from RX consumption partway through the link ISR.
    pub fn tx_pending(&self) -> bool {
        !self.tx_empty
    }
    /// SPI wire words are right-justified, 4..32 bits. This performs only the
    /// register-level transfer; firmware must parse requests and make replies.
    pub fn clock(&mut self, mosi: u32) -> Result<u32, BusError> {
        if !self.ready() {
            return Err(BusError::NotReady);
        }
        let bits = ((self.conf[0] >> 7) & 31) + 1;
        if bits < 4 || self.conf[0] & 0x3000 != 0 {
            return Err(BusError::Unsupported);
        }
        let mask = u32::MAX >> (32 - bits);
        let miso = self.tx & mask;
        if self.tx_empty {
            self.irq |= 2;
        }
        if self.rx_full {
            self.irq |= 8;
        }
        self.rx = mosi & mask;
        self.rx_full = true;
        self.tx_empty = true;
        self.irq |= 5;
        Ok(miso)
    }
    fn read(&mut self, p: u16) -> Result<u16, BusError> {
        Ok(match p {
            0x3500 => 0x2b,
            0x3510 => self.sysconfig,
            0x3514 => 1,
            0x3518 => self.irq,
            0x3519 => 0,
            0x351c => self.enable,
            0x351d => 0,
            0x3520 => self.wake,
            0x3528 => self.control,
            0x352c => self.conf[0],
            0x352d => self.conf[1],
            0x3530 => (self.rx_full as u16) | ((self.tx_empty as u16) << 1),
            0x3534 => self.channel,
            0x3538 => self.tx as u16,
            0x3539 => (self.tx >> 16) as u16,
            0x353c => {
                self.rx_full = false;
                self.rx as u16
            }
            0x353d => (self.rx >> 16) as u16,
            _ => return Err(BusError::Unmapped),
        })
    }
    fn write(&mut self, p: u16, v: u16) -> Result<(), BusError> {
        match p {
            0x3510 => {
                if v & 2 != 0 {
                    *self = Self::default();
                }
                self.sysconfig = v & !2;
            }
            0x3518 => self.irq &= !v,
            // SPRUH16B 9.6.5: upper status contains only EOW (bit 1),
            // write-one-to-clear. In the non-FIFO model it never asserts;
            // clearing an absent event is valid, including an all-ones mask.
            0x3519 => {}
            0x351d => {
                if v != 0 {
                    return Err(BusError::Unsupported);
                }
            }
            0x351c => {
                if v & !15 != 0 {
                    return Err(BusError::Unsupported);
                }
                self.enable = v;
            }
            0x3520 => self.wake = v & 1,
            0x3528 => {
                if v & !7 != 0 {
                    return Err(BusError::Unsupported);
                }
                self.control = v;
            }
            0x352c => self.conf[0] = v,
            0x352d => {
                if v & 0x1800 != 0 {
                    return Err(BusError::Unsupported);
                }
                self.conf[1] = v;
            }
            0x3534 => {
                self.channel = v & 0xff01;
                if self.channel & 1 != 0 && self.tx_empty {
                    self.irq |= 1;
                }
            }
            0x3538 => {
                self.tx = (self.tx & 0xffff0000) | u32::from(v);
                self.tx_empty = false;
            }
            0x3539 => self.tx = (self.tx & 0xffff) | (u32::from(v) << 16),
            0x3500 | 0x3514 | 0x3530 | 0x353c | 0x353d => return Err(BusError::ReadOnly),
            _ => return Err(BusError::Unmapped),
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct Timer {
    control: u16,
    period: u32,
    count: u32,
    prescale: u32,
}
impl Default for Timer {
    fn default() -> Self {
        Self {
            control: 0,
            period: u32::MAX,
            count: u32::MAX,
            prescale: 0,
        }
    }
}
impl Timer {
    fn tick(&mut self, cycles: u32) -> bool {
        if self.control & 0x8001 != 0x8001 {
            return false;
        }
        let divisor = 2u64 << ((self.control >> 2) & 15);
        let elapsed = u64::from(self.prescale) + u64::from(cycles);
        let mut clocks = elapsed / divisor;
        self.prescale = (elapsed % divisor) as u32;
        if clocks == 0 {
            return false;
        }
        // Zero periods are defined here as one prescaled tick; physical
        // synchronization latency and first-expiry latency are omitted.
        let remaining = u64::from(self.count).max(1);
        if clocks < remaining {
            self.count -= clocks as u32;
            return false;
        }
        clocks -= remaining;
        if self.control & 2 != 0 {
            let period = u64::from(self.period).max(1);
            self.count = (period - clocks % period) as u32;
        } else {
            self.count = 0;
            self.control &= !1;
        }
        true
    }
}

/// Bounded observation of rejected accesses. Device state/payloads are never
/// formatted. Clock ticks are functional packet ticks, not calibrated cycles.
pub struct C5517<const LOG: usize = 64> {
    system: [u16; 0x51],
    gpio: [u16; 12],
    timers: [Timer; 3],
    pub mcspi: McSpi,
    pub spi: crate::spi::Spi,
    unknown: [Option<UnknownAccess>; LOG],
    unknown_len: usize,
    unknown_dropped: u64,
    reset_ticks: u32,
    rtc_power: u16,
    ldo: u16,
    pub sar: crate::sar::Sar,
    i2s: [I2sConfig; 2],
    int0_high: bool,
    int0_edge: bool,
}
impl<const LOG: usize> Default for C5517<LOG> {
    fn default() -> Self {
        let mut system = [0; 0x51];
        system[0] = 0x103f; // EBSR, SPRUH16B figure 1-45.
        system[0x22] = 0xe000;
        system[0x24] = 0xb;
        Self {
            system,
            gpio: [0; 12],
            timers: [Timer::default(); 3],
            mcspi: McSpi::default(),
            spi: crate::spi::Spi::default(),
            unknown: [None; LOG],
            unknown_len: 0,
            unknown_dropped: 0,
            reset_ticks: 0,
            rtc_power: 0x10,
            ldo: 0,
            sar: crate::sar::Sar::default(),
            i2s: core::array::from_fn(|_| I2sConfig::default()),
            int0_high: true,
            int0_edge: false,
        }
    }
}
impl<const LOG: usize> C5517<LOG> {
    /// Drive one external GPIO input without disturbing the other pins.
    pub fn gpio_pin_input(&mut self, pin: usize, high: bool) -> Result<(), BusError> {
        if pin >= 32 {
            return Err(BusError::Unmapped);
        }
        let bank = pin / 16;
        let mask = 1 << (pin % 16);
        let value = (self.gpio[2 + bank] & !mask) | if high { mask } else { 0 };
        self.gpio_input(bank, value)
    }

    /// SPRUH16B 1.6.2: synchronous negative-edge detection on INT0.
    /// Presented for CPU IFR latching until the next functional bus tick.
    /// Pin pulse widths and synchronizer latency are not silicon timing.
    pub fn int0_input(&mut self, high: bool) {
        self.int0_edge |= self.int0_high && !high;
        self.int0_high = high;
    }
    pub fn unknown_accesses(&self) -> impl Iterator<Item = &UnknownAccess> {
        self.unknown[..self.unknown_len].iter().flatten()
    }
    pub fn unknown_dropped(&self) -> u64 {
        self.unknown_dropped
    }
    pub fn request(&self) -> bool {
        self.gpio[4] & 0x8000 != 0
    }
    /// Inputs are separate from output latches. Edge interrupt flags follow
    /// IODIR/IOINTEDG/IOINTEN; pin multiplexing is left to the board model.
    pub fn gpio_input(&mut self, bank: usize, value: u16) -> Result<(), BusError> {
        if bank > 1 {
            return Err(BusError::Unmapped);
        }
        let old = self.gpio[2 + bank];
        let falling = self.gpio[6 + bank];
        let edges = ((!old & value) & !falling) | ((old & !value) & falling);
        self.gpio[10 + bank] |= edges & !self.gpio[bank] & self.gpio[8 + bank];
        self.gpio[2 + bank] = value;
        Ok(())
    }
    fn unknown(&mut self, p: u16, write: bool) {
        if self.unknown_len < LOG {
            self.unknown[self.unknown_len] = Some(UnknownAccess { port: p, write });
            self.unknown_len += 1;
        } else {
            self.unknown_dropped = self.unknown_dropped.saturating_add(1);
        }
    }
    fn timer_port(p: u16) -> Option<(usize, u16)> {
        for (n, base) in [0x1800, 0x1840, 0x1880].into_iter().enumerate() {
            if p >= base && p < base + 0x40 {
                return Some((n, p - base));
            }
        }
        None
    }
    fn read_inner(&mut self, p: u16) -> Result<u16, BusError> {
        if let Some((n, offset)) = Self::i2s_port(p) {
            self.i2s_access(n)?;
            return self.i2s[n].read(offset);
        }
        if (0x7012..=0x701a).contains(&p) {
            if self.system[3] & 0x42 == 0x42 || self.system[5] & 4 != 0 {
                return Err(BusError::NotReady);
            }
            return self.sar.read(p);
        }
        if (0x3000..=0x3009).contains(&p) {
            return self.spi.read(p);
        }
        if (0x3500..=0x35a1).contains(&p) {
            return self.mcspi.read(p);
        }
        if let Some((n, off)) = Self::timer_port(p) {
            let t = &self.timers[n];
            return Ok(match off {
                0x10 => t.control,
                0x12 => t.period as u16,
                0x13 => (t.period >> 16) as u16,
                0x14 => t.count as u16,
                0x15 => (t.count >> 16) as u16,
                _ => return Err(BusError::Unmapped),
            });
        }
        if (0x1c06..=0x1c11).contains(&p) {
            let n = (p - 0x1c06) as usize;
            return Ok(if n == 2 || n == 3 {
                let bank = n - 2;
                let dir = self.gpio[bank];
                (self.gpio[n] & !dir) | (self.gpio[bank + 4] & dir)
            } else {
                self.gpio[n]
            });
        }
        Ok(match p {
            0x1930 => self.rtc_power,
            0x7004 => self.ldo,
            0x0001 | 0x0002 => self.system[(p - 1) as usize + 0x38],
            0x1c1f => {
                let select = self.system[0x1f] & 1;
                // CCR2 has no PLL lock bit. SYSCLKSRC reflects source selection.
                let active = select != 0 && self.system[0x22] & 0xe000 == 0;
                (self.system[0x1f] & 0xd) | ((active as u16) << 4)
            }
            0x1c00
            | 0x1c02..=0x1c05
            | 0x1c14
            | 0x1c15
            | 0x1c17
            | 0x1c18
            | 0x1c19
            | 0x1c20..=0x1c23
            | 0x1c24
            | 0x1c3a
            | 0x1c3b
            | 0x1c3c
            | 0x1c3d
            | 0x1c4c..=0x1c50 => self.system[(p - 0x1c00) as usize],
            _ => return Err(BusError::Unmapped),
        })
    }
    fn write_inner(&mut self, p: u16, v: u16) -> Result<(), BusError> {
        if let Some((n, offset)) = Self::i2s_port(p) {
            self.i2s_access(n)?;
            return self.i2s[n].write(offset, v);
        }
        if (0x7012..=0x701a).contains(&p) {
            if self.system[3] & 0x42 == 0x42 || self.system[5] & 4 != 0 {
                return Err(BusError::NotReady);
            }
            return self.sar.write(p, v);
        }
        if (0x3000..=0x3009).contains(&p) {
            return self.spi.write(p, v);
        }
        if (0x3500..=0x35a1).contains(&p) {
            return self.mcspi.write(p, v);
        }
        if let Some((n, off)) = Self::timer_port(p) {
            let t = &mut self.timers[n];
            match off {
                0x10 => {
                    if (v >> 2) & 15 > 12 {
                        return Err(BusError::Unsupported);
                    }
                    t.control = v & 0x803f;
                    if v & 1 != 0 {
                        t.count = t.period;
                        t.prescale = 0;
                    }
                }
                0x12 => t.period = (t.period & 0xffff0000) | u32::from(v),
                0x13 => t.period = (t.period & 0xffff) | (u32::from(v) << 16),
                0x14 => t.count = (t.count & 0xffff0000) | u32::from(v),
                0x15 => t.count = (t.count & 0xffff) | (u32::from(v) << 16),
                _ => return Err(BusError::Unmapped),
            }
            return Ok(());
        }
        if (0x1c06..=0x1c11).contains(&p) {
            let n = (p - 0x1c06) as usize;
            match n {
                2 | 3 => return Err(BusError::ReadOnly),
                10 | 11 => self.gpio[n] &= !v,
                _ => self.gpio[n] = v,
            }
            return Ok(());
        }
        match p {
            0x1930 => {
                self.rtc_power = v & 0x1f;
            }
            0x7004 => self.ldo = v & 3,
            0x0001 => self.system[0x38] = v & 0x3ff,
            0x0002 => return Err(BusError::ReadOnly),
            0x1c14 | 0x1c15 => self.system[(p - 0x1c00) as usize] &= !v,
            0x1c05 => {
                self.system[5] = (v & 0xff00) | ((self.system[5] | v) & 0xff);
                if v & 0x20 != 0 {
                    self.mcspi = McSpi::default();
                    self.i2s[0] = I2sConfig::default();
                }
                if v & 0x80 != 0 {
                    self.i2s[1] = I2sConfig::default();
                }
                if v & 4 != 0 {
                    self.sar = crate::sar::Sar::default();
                }
                self.reset_ticks = u32::from(self.system[4]).max(1);
            }
            0x1c1f => self.system[0x1f] = v & 9,
            0x1c22 => {
                self.system[0x22] = v & 0xe000;
                if v & 0x4000 != 0 {
                    self.system[0x20] = 0;
                    self.system[0x21] = 0;
                }
            }
            0x1c21 => self.system[0x21] = v & 0x803f,
            0x1c23 => self.system[0x23] = v & 0xf83f,
            0x1c24 => self.system[0x24] = v & 0x870f,
            0x1c03 => self.system[3] = v & 0xff,
            0x1c02 => {
                if v & 0x8000 != 0 {
                    return Err(BusError::Unsupported); // Requires external SYSCLK wakeup.
                }
                self.system[2] = v;
            }
            0x1c3a | 0x1c3b => {
                // SPRUH16B 1.5.3.2.2: ACK fields are read-only, never
                // copied from the write. Only reset-idle UART and the
                // implemented non-FIFO McSPI/atomic bridge are supported.
                if p == 0x1c3a && v & 0x445 != 0 {
                    return Err(BusError::Unsupported);
                }
                self.system[(p - 0x1c00) as usize] = v & if p == 0x1c3a { 0x10 } else { 9 };
            }
            0x1c00 | 0x1c04 | 0x1c17..=0x1c19 | 0x1c20 | 0x1c3c => {
                self.system[(p - 0x1c00) as usize] = v
            }
            0x1c3d => self.system[0x3d] = v & 3,
            0x1c4e => self.system[0x4e] = v & 4,
            0x1c4c | 0x1c4d | 0x1c4f | 0x1c50 => self.system[(p - 0x1c00) as usize] = v,
            _ => return Err(BusError::Unmapped),
        }
        Ok(())
    }
    fn i2s_port(p: u16) -> Option<(usize, u16)> {
        match p {
            0x2800..=0x282d => Some((0, p - 0x2800)),
            0x2a00..=0x2a2d => Some((1, p - 0x2a00)),
            _ => None,
        }
    }
    fn i2s_access(&self, n: usize) -> Result<(), BusError> {
        if self.system[5] & [0x20, 0x80][n] != 0 || self.system[2] & [0x100, 0x4000][n] != 0 {
            return Err(BusError::NotReady);
        }
        Ok(())
    }
    /// Read-only snapshot of one I2S port's three software-visible fields
    /// (control, rate divider, interrupt mask), for host observation only
    /// (c5517-usage-survey: whether anything reconfigures I2S0/I2S2 outside
    /// DV/DD). No sample data, serializer clock or host-side interconnect
    /// is read or implied; `n` is 0 for I2S0, 1 for I2S2, matching
    /// `i2s_port`'s own mapping.
    pub fn i2s_state(&self, n: usize) -> Option<(u16, u16, u16)> {
        self.i2s.get(n).map(|c| (c.control, c.rate, c.mask))
    }
}
impl<const LOG: usize> Bus for C5517<LOG> {
    fn idle(&mut self) -> bool {
        self.system[0x39] = self.system[0x38] & 0x3e1;
        self.system[0x38] & 1 != 0
    }
    fn read(&mut self, p: u16) -> Result<u16, BusError> {
        let r = self.read_inner(p);
        if let Ok(v) = r {
            crate::regcat::record(p, v, false);
        }
        if r.is_err() {
            self.unknown(p, false);
        }
        r
    }
    fn write(&mut self, p: u16, v: u16) -> Result<(), BusError> {
        // Recorded before the model masks it: the catalogue is what the
        // firmware asked for. A refused write is still recorded.
        crate::regcat::record(p, v, true);
        let r = self.write_inner(p, v);
        if r.is_err() {
            self.unknown(p, true);
        } else {
            self.mcspi.clock_stop = self.system[0x3b] & 9 != 0;
            self.mcspi.clock_gated = self.system[2] & 0x200 != 0 || self.system[3] & 0x80 != 0;
        }
        r
    }
    fn tick(&mut self, cycles: u32) {
        if cycles != 0 {
            self.int0_edge = false;
            // UART remains in reset/unused: every UART access is unmapped.
            // The bridge has no queued MMIO work. McSPI wire words are
            // atomic; conservatively wait for RX consumption before ACK.
            if self.system[0x3a] & 0x10 != 0 {
                self.system[0x3a] |= 0x20;
            }
            if self.system[0x3b] & 8 != 0 {
                self.system[0x3b] |= 0x10;
            }
            if self.system[0x3b] & 1 != 0 && !self.mcspi.rx_pending() {
                self.system[0x3b] |= 6;
            }
        }
        if self.reset_ticks > 0 {
            self.reset_ticks = self.reset_ticks.saturating_sub(cycles);
            if self.reset_ticks == 0 {
                let keep = (self.system[5] >> 8) & 0xff;
                self.system[5] &= 0xff00 | keep;
            }
        }
        let sar_clocks = if self.system[2] & 0x8000 == 0 && self.system[3] & 2 == 0 {
            cycles
        } else {
            0
        };
        self.sar.tick(sar_clocks);
        for (n, t) in self.timers.iter_mut().enumerate() {
            if self.system[2] & (0x8000 | (1 << [10, 12, 13][n])) == 0 && t.tick(cycles) {
                self.system[0x14] |= 1 << n;
            }
        }
        if self.mcspi.irq & self.mcspi.enable != 0 {
            self.system[0x15] |= 1;
        }
    }
    fn interrupts(&self) -> u32 {
        let mut bits = if self.int0_edge { 1 << 2 } else { 0 };
        if self.system[0x14] & 7 != 0 {
            bits |= 1 << 4;
        }
        if self.system[0x15] & self.system[0x3d] & 3 != 0 {
            bits |= 1 << 9;
        }
        if self.gpio[10] | self.gpio[11] != 0 {
            bits |= 1 << 21;
        }
        if self.sar.interrupt() {
            bits |= 1 << 13;
        }
        bits
    }
}
