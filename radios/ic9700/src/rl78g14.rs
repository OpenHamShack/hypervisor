//! DISPLAY IC501 peripherals used by E1.50. G14 R01UH0186EJ chapters
//! 3/4/6/9/12/14/29, front PCs in notes/ic9700-front-mcu.md.
//! Functional interrupt/device scheduling, not electrical timing qualification.
use rl78::{Bus, Cpu};

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Hardware {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    rom: &'static [u8; 32768],
    pub ram: [u8; 4096],
    pub sfr: [u8; 256],
    pub ext: [u8; 4096],
    pub flash: [u8; 4096],
    pub pins: [u8; 16],
    pub adc: [u16; 20],
    pub touch: Option<(u16, u16)>,
    pub now: u64,
    timer: [Option<u64>; 4],
    adc_due: Option<u64>,
    tx_due: Option<u64>,
    pub wire: [u8; 256],
    head: usize,
    count: usize,
    rx: [u8; 256],
    rx_head: usize,
    rx_count: usize,
    rx_due: u64,
    command: u8,
    clocks: u8,
    sample: u16,
    pub overflow: bool,
    pub bad_access: Option<u32>,
    pub flash_calls: u32,
}
impl Hardware {
    pub fn new(rom: &'static [u8; 32768], flash: [u8; 4096]) -> Self {
        let mut s = Self {
            rom,
            flash,
            ram: [0; 4096],
            sfr: [0; 256],
            ext: [0; 4096],
            pins: [255; 16],
            adc: [1023; 20],
            touch: None,
            now: 0,
            timer: [None; 4],
            adc_due: None,
            tx_due: None,
            wire: [0; 256],
            head: 0,
            count: 0,
            rx: [0; 256],
            rx_head: 0,
            rx_count: 0,
            rx_due: 0,
            command: 0,
            clocks: 0,
            sample: 0,
            overflow: false,
            bad_access: None,
            flash_calls: 0,
        };
        // G14 reset masks and port directions; output latches are independent.
        // IF=0, MK=FF, PR=FF (lowest priority); G14 §§21.3.1–21.3.3.
        s.sfr[0xe4..0xf0].fill(255);
        s.sfr[0x20..0x30].fill(255);
        // Active-high mic inputs and no panel contacts. SM10-17, PCs3081/30cc.
        s.pins[5] &= !0x30;
        s.pins[13] &= !0x80;
        s.pins[3] &= !2;
        s.adc[4] = 0;
        s.adc[5] = 0x80 * 4;
        s.adc[6] = 0;
        s.adc[7] = 0x80 * 4;
        s
    }
    fn word(&self, p: usize) -> u16 {
        self.ext[p] as u16 | (self.ext[p + 1] as u16) << 8
    }
    fn timer_period(&self, ch: usize) -> u64 {
        let p = if ch >= 2 {
            0x60 + 2 * ch
        } else {
            0x18 + 2 * ch
        };
        let tdr = self.sfr[p] as u16 | (self.sfr[p + 1] as u16) << 8;
        let tmr = self.word(0x190 + ch * 2);
        let clock = (tmr >> 14) & 3;
        let exponent = (self.word(0x1b6) >> (clock * 4)) & 15;
        ((tdr as u64 + 1) * (1u64 << exponent) * 1_000_000_000 / 32_000_000).max(125)
    }
    fn request(&mut self, byte: usize, bit: u8) {
        self.sfr[byte] |= 1 << bit;
    }
    pub fn receive(&mut self, byte: u8) {
        if self.rx_count == 256 {
            self.overflow = true;
            return;
        }
        self.rx[(self.rx_head + self.rx_count) % 256] = byte;
        self.rx_count += 1;
        if self.rx_count == 1 {
            self.rx_due = self.now + 260_000;
        }
    }
    pub fn take(&mut self) -> Option<u8> {
        if self.count == 0 {
            return None;
        }
        let b = self.wire[self.head];
        self.head = (self.head + 1) % 256;
        self.count -= 1;
        Some(b)
    }
    pub fn has_byte(&self) -> bool {
        self.count > 0
    }
    pub fn next_event(&self) -> Option<u64> {
        self.timer
            .iter()
            .copied()
            .chain([
                self.adc_due,
                self.tx_due,
                if self.rx_count > 0 {
                    Some(self.rx_due.max(self.now + 125))
                } else {
                    None
                },
            ])
            .flatten()
            .min()
    }
    pub fn tick(&mut self) {
        for ch in 0..4 {
            if self.timer[ch].is_some_and(|t| t <= self.now) {
                self.request(0xe2, 4 + ch as u8);
                self.timer[ch] = if ch == 3 {
                    None
                } else {
                    Some(self.now + self.timer_period(ch))
                };
            }
        }
        if self.tx_due.is_some_and(|t| t <= self.now) {
            self.tx_due = None;
            self.ext[0x100] &= !0x40;
            self.request(0xe1, 5);
        }
        if self.rx_count > 0
            && self.rx_due <= self.now
            && self.sfr[0xe1] & 0x40 == 0
            && self.ext[0x120] & 2 != 0
        {
            self.sfr[0x12] = self.rx[self.rx_head];
            self.rx_head = (self.rx_head + 1) % 256;
            self.rx_count -= 1;
            self.rx_due = self.now + 260_000;
            self.request(0xe1, 6);
        }
        if self.adc_due.is_some_and(|t| t <= self.now) {
            self.adc_due = None;
            self.sfr[0x30] &= !128;
            let value = self
                .adc
                .get(self.sfr[0x31] as usize)
                .copied()
                .unwrap_or(1023)
                .min(1023)
                << 6;
            self.sfr[0x1e] = value as u8;
            self.sfr[0x1f] = (value >> 8) as u8;
            self.request(0xe3, 0);
        }
    }
    fn pending(&self) -> Option<(u8, usize, u8, u8)> {
        // Programmable priority first, vector order for ties (G14 §21.4.1).
        let mut selected = None;
        for (v, p, b) in [
            (0x0a, 0xe0, 3),
            (0x0c, 0xe0, 4),
            (0x1e, 0xe1, 5),
            (0x20, 0xe1, 6),
            (0x22, 0xe1, 7),
            (0x2c, 0xe2, 4),
            (0x2e, 0xe2, 5),
            (0x30, 0xe2, 6),
            (0x34, 0xe3, 0),
        ] {
            if self.sfr[p] & !self.sfr[p + 4] & (1 << b) != 0 {
                let priority = ((self.sfr[p + 8] >> b) & 1) | (((self.sfr[p + 12] >> b) & 1) << 1);
                if selected.is_none_or(|(_, _, _, old)| priority < old) {
                    selected = Some((v, p, b, priority));
                }
            }
        }
        selected
    }
    fn port0(&mut self, old: u8, new: u8) {
        if new & 1 != 0 {
            self.clocks = 0;
            self.command = 0;
            return;
        }
        if old & 0x10 == 0 && new & 0x10 != 0 {
            self.clocks = self.clocks.saturating_add(1);
            if self.clocks <= 8 {
                self.command = (self.command << 1) | ((new >> 2) & 1);
            }
            if self.clocks == 8 {
                self.sample = match self.touch {
                    Some((x, y)) => {
                        if self.command & 0x40 != 0 {
                            x
                        } else {
                            y
                        }
                    }
                    None => 0,
                } & 4095;
            }
        }
    }
    /// Public mask/port boundary for encoder transitions (PC2beb/2c22/2d35).
    pub fn dial_edge(&mut self, positive: bool) {
        // Alternate INTP1/2 rising edges with matching phase polarity.
        self.pins[5] = (self.pins[5] & !12) | if positive { 4 } else { 12 };
        self.request(0xe0, 3);
    }
}
impl Bus for Hardware {
    fn read(&mut self, address: u32) -> u8 {
        let value = self.read_inner(address);
        // SFR (FFF00..FFFFF) and 2nd SFR (F0000..F07FF) only; the CPU keeps
        // its banks, SP, PSW, CS and ES itself and never reaches this bus.
        if matches!(address, 0xfff00..=0xfffff | 0xf0000..=0xf0fff) {
            crate::regcat::record(crate::regcat::Chip::Front, self.now, address, 1, value as u32, false);
        }
        value
    }
    fn write(&mut self, address: u32, value: u8) {
        if matches!(address, 0xfff00..=0xfffff | 0xf0000..=0xf0fff) {
            crate::regcat::record(crate::regcat::Chip::Front, self.now, address, 1, value as u32, true);
        }
        self.write_inner(address, value)
    }
}
impl Hardware {
    fn read_inner(&mut self, address: u32) -> u8 {
        match address {
            0..=0x7fff => self.rom[address as usize],
            0xf2000..=0xf7fff => self.rom[(address - 0xf0000) as usize],
            0xf1000..=0xf1fff => self.flash[(address - 0xf1000) as usize],
            0xfef00..=0xffeff => self.ram[(address - 0xfef00) as usize],
            0xfff00..=0xfff0f => {
                let p = (address & 15) as usize;
                let mut pins = self.pins[p];
                if p == 0 {
                    pins = (pins & !0x2a) | if self.touch.is_none() { 0x20 } else { 0 };
                    // UC6528 busy rises after command, falls on first read clock.
                    if self.clocks == 8 {
                        pins |= 2;
                    }
                    if (9..=20).contains(&self.clocks)
                        && self.sample & (1 << (20 - self.clocks)) != 0
                    {
                        pins |= 8;
                    }
                }
                let dir = self.sfr[0x20 + p];
                (pins & dir) | (self.sfr[p] & !dir)
            }
            0xfff00..=0xfffff => self.sfr[(address & 255) as usize],
            0xf0000..=0xf0fff => self.ext[(address & 4095) as usize],
            _ => {
                self.bad_access.get_or_insert(address);
                255
            }
        }
    }
    fn write_inner(&mut self, address: u32, value: u8) {
        match address {
            0xfef00..=0xffeff => self.ram[(address - 0xfef00) as usize] = value,
            0xfff00..=0xfffff => {
                let p = (address & 255) as usize;
                let old = self.sfr[p];
                self.sfr[p] = value;
                if p == 0 {
                    self.port0(old, value);
                }
                if p == 0x10 && self.ext[0x120] & 1 != 0 {
                    if self.count == 256 {
                        self.overflow = true;
                    } else {
                        self.wire[(self.head + self.count) % 256] = value;
                        self.count += 1;
                    }
                    self.ext[0x100] |= 0x40;
                    self.tx_due = Some(self.now + 260_000);
                }
                if p == 0x30 && value & 128 != 0 {
                    self.adc_due = Some(self.now + 10_000);
                }
            }
            0xf0000..=0xf0fff => {
                let p = (address & 4095) as usize;
                self.ext[p] = value;
                if p == 0x1b2 {
                    for ch in 0..4 {
                        if value & (1 << ch) != 0 {
                            self.timer[ch] = Some(self.now + self.timer_period(ch));
                        }
                    }
                }
                if p == 0x1b4 {
                    for ch in 0..4 {
                        if value & (1 << ch) != 0 {
                            self.timer[ch] = None;
                        }
                    }
                }
                if p == 0x122 {
                    self.ext[0x120] |= value;
                }
                if p == 0x124 {
                    self.ext[0x120] &= !value;
                }
            }
            // Code flash, mirror and data flash are never writable via stores.
            _ => {
                self.bad_access.get_or_insert(address);
            }
        }
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Machine {
    pub cpu: Cpu,
    pub hw: Hardware,
    pub refused_updates: u32,
}
impl Machine {
    /// Invert the stock calibration conversion for a host pixel gesture.
    /// This scratch CPU runs only the pure conversion functions43a3/4420;
    /// the live CPU still acquires, filters and publishes UC6528 samples.
    pub fn pixel_to_raw(&self, x: u16, y: u16) -> Option<(u16, u16)> {
        crate::regcat::mute(true);
        let raw = self.pixel_to_raw_scratch(x, y);
        crate::regcat::mute(false);
        raw
    }
    fn pixel_to_raw_scratch(&self, x: u16, y: u16) -> Option<(u16, u16)> {
        let mut scratch = self.clone();
        let mut raw = [2048u16; 2];
        for _ in 0..3 {
            for axis in 0..2 {
                let target = if axis == 0 { x.min(479) } else { y.min(271) };
                let mut low = 0u16;
                let mut high = 4095u16;
                while low < high {
                    let mid = low + (high - low) / 2;
                    scratch.cpu.psw &= !128;
                    scratch.cpu.sp = 0xfe00;
                    scratch.cpu.sleeping = false;
                    scratch.cpu.set_pair(0, mid);
                    scratch.cpu.push(&mut scratch.hw, raw[1 - axis] as u32, 2);
                    scratch.cpu.push(&mut scratch.hw, 0xfffff, 4);
                    scratch.cpu.pc = if axis == 0 { 0x43a3 } else { 0x4420 };
                    for _ in 0..100_000 {
                        if scratch.cpu.pc == 0xfffff || scratch.cpu.fault.is_some() {
                            break;
                        }
                        scratch.cpu.step(&mut scratch.hw);
                    }
                    if scratch.cpu.pc != 0xfffff
                        || scratch.cpu.fault.is_some()
                        || scratch.hw.bad_access.is_some()
                    {
                        return None;
                    }
                    if scratch.cpu.pair(1) > target {
                        low = mid + 1;
                    } else {
                        high = mid;
                    }
                }
                raw[axis] = low;
            }
        }
        Some((raw[0], raw[1]))
    }
    pub fn new(rom: &'static [u8; 32768], flash: [u8; 4096]) -> Self {
        let mut hw = Hardware::new(rom, flash);
        let mut cpu = Cpu::new();
        cpu.reset(&mut hw);
        Self {
            cpu,
            hw,
            refused_updates: 0,
        }
    }
    /// ROM data-flash services are outside the distributed application. Model
    /// their byte operations; do not replace application calibration routines.
    fn flash_service(&mut self) -> bool {
        let pc = self.cpu.pc;
        if !matches!(pc, 0xefff8 | 0xef004 | 0xef008) {
            return false;
        }
        self.hw.flash_calls += 1;
        let mut result = 0;
        if pc == 0xefff8 {
            let cmd = self.cpu.reg(2);
            let p = self.hw.word(0x800) as usize;
            let n = self.hw.word(0x806) as usize;
            let src = 0xf0000 | self.hw.word(0x804) as u32;
            if cmd != 0 {
                if p < 0x1000 || p + n > 0x2000 || n == 0 {
                    result = 0x1c;
                } else {
                    let offset = p - 0x1000;
                    match cmd {
                        3 => self.hw.flash[offset..offset + n].fill(255),
                        4 => {
                            for i in 0..n {
                                let v = self.cpu.read(&mut self.hw, src + i as u32);
                                self.hw.flash[offset + i] &= v;
                            }
                        }
                        6 => {
                            for i in 0..n {
                                if self.cpu.read(&mut self.hw, src + i as u32)
                                    != self.hw.flash[offset + i]
                                {
                                    result = 0x1b;
                                }
                            }
                        }
                        8 => {
                            if self.hw.flash[offset..offset + n].iter().any(|&b| b != 255) {
                                result = 0x1b;
                            }
                        }
                        _ => result = 0x1c,
                    }
                }
            }
        }
        self.cpu.set_reg(2, result);
        self.cpu.pc = self.cpu.pop(&mut self.hw, 4) & 0xfffff;
        true
    }
    pub fn step_instruction(&mut self) {
        self.hw.tick();
        if let Some((v, p, b, priority)) = self.hw.pending() {
            if self.cpu.interrupt(&mut self.hw, v, priority) {
                self.hw.sfr[p] &= !(1 << b);
            }
        }
        if !self.flash_service() {
            crate::regcat::instruction(crate::regcat::Chip::Front, self.cpu.pc);
            self.cpu.step(&mut self.hw);
        }
        self.hw.now += 125;
    }
    pub fn run_until(&mut self, now: u64) {
        while self.hw.now < now
            && self.cpu.fault.is_none()
            && self.hw.bad_access.is_none()
            && !self.hw.overflow
        {
            // Explicitly refuse the boot/update entry; code array stays immutable.
            if self.cpu.pc == 0x088a {
                self.refused_updates += 1;
                self.cpu.pc = self.cpu.pop(&mut self.hw, 4) & 0xfffff;
            }
            self.step_instruction();
            // A completed foreground pass has consumed all changed state.
            // Skip repeated polling until a device event (E1.50 main3dfd).
            if self.cpu.pc == 0x3dfd && self.cpu.psw & 128 != 0 && self.hw.pending().is_none() {
                if let Some(due) = self.hw.next_event() {
                    self.hw.now = now.min(due).max(self.hw.now);
                }
            }
        }
    }
    pub fn report(&self) -> [u8; 32] {
        self.hw.ram[0x3de..0x3fe].try_into().unwrap()
    }
    pub fn controls(&self) -> [u8; 32] {
        let mut out = [0; 32];
        out[..16].copy_from_slice(&self.hw.ram[0x3fe..0x40e]);
        out
    }
}
