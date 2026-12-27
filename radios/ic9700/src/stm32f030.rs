//! Register-level STM32F030 companion. RM0360 / PM0215, with board pins
//! supplied by the IC-9700. Unknown accesses are retained as bounded evidence.
use crate::armv6m::{Bus, Cpu};

pub const HZ: u64 = 48_000_000;
const GPIO: u32 = 0x48000000;
const DMA: u32 = 0x40020000;
const SPI: u32 = 0x40013000;
const USART: u32 = 0x40013800;
const TIM: u32 = 0x40002000;
const ADC: u32 = 0x40012400;
const RCC: u32 = 0x40021000;
const EXTI: u32 = 0x40010400;

#[derive(Clone, Copy, Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Access { pub address: u32, pub reads: u32, pub writes: u32, pub last: u32, pub modelled: bool }

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Hardware {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    rom: &'static [u8],
    pub ram: [u8; 4096],
    pub ticks: u64,
    pub epoch: u64,
    pub gpio: [[u32; 12]; 6],
    pub inputs: [u16; 6],
    dma: [u32; 40],
    dma_initial: [u32; 7],
    dma_index: [u32; 7],
    spi: [u32; 9],
    spi_rx: [u8; 4],
    spi_n: usize,
    spi_dr_read: bool,
    spi_ovr: bool,
    pub spi_clocks: u64,
    /// PB4 offer edges, including offers collected within one board step.
    pub reply_offers: u64,
    usart: [u32; 12],
    usart_due: Option<u64>,
    serial: [u8; 5],
    serial_n: usize,
    pub lo_records: u64,
    pub lo_hz: [Option<u64>; 2],
    pub lo_log: [[u8; 5]; 32],
    pub lo_log_n: usize,
    pub bad_lo: u32,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub pf0_high: u32,
    /// Raw requested outputs are diagnostic only. Effective PF TX pins = 0.
    pub pf_requested: u16,
    /// Cumulative requested levels, including pulses between observations.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub pf_requested_high: u16,
    pub latch_log: [(u64, u16); 32],
    pub latch_n: usize,
    rcc: [u32; 14],
    flash: [u32; 10],
    syscfg: [u32; 8],
    exti: [u32; 6],
    timer: [[u32; 21]; 3],
    timer_base: [u64; 3],
    timer_due: [Option<u64>; 3],
    adc: [u32; 17],
    adc_due: Option<u64>,
    pub adc_values: [u16; 19],
    systick: [u32; 4],
    systick_due: Option<u64>,
    systick_flag: bool,
    nvic_enable: u32,
    nvic_pending: u32,
    priorities: [u8; 32],
    sys_priorities: [u8; 12],
    sys_pending: u32,
    pub accesses: [Access; 192],
    pub accesses_n: usize,
    pub accesses_overflow: u32,
    pub bad_memory: Option<u32>,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub tx: tx_guard::GuestTxObserver,
}

impl Hardware {
    /// Read-only USART1 setup evidence: CR1/CR2/CR3/BRR, APB2ENR, NVIC ISER.
    pub fn usart_diagnostics(&self) -> [u32; 6] {
        [self.usart[0], self.usart[1], self.usart[2], self.usart[3], self.rcc[6], self.nvic_enable]
    }
    /// Read-only native replay evidence. Unlike MMIO reads, this cannot drain
    /// SPI RX or acknowledge OVR. Arrays are raw CR1/CR2, RX count/OVR,
    /// SPI SR, DMA ISR and channel 2/3 CCR/CNDTR, TIM14 CR1/DIER/SR/CNT/PSC/ARR.
    pub fn link_diagnostics(&self) -> ([u32; 5], [u32; 5], [u32; 6]) {
        ([self.spi[0], self.spi[1], self.spi_n as u32, self.spi_ovr as u32, self.spi_status()],
         [self.dma[0], self.dma[7], self.dma[8], self.dma[12], self.dma[13]],
         [self.timer[0][0], self.timer[0][3], self.timer[0][4],
          self.timer_count(0), self.timer[0][10], self.timer[0][11]])
    }
    /// Side-effect-free evidence for the native reply-stall experiments.
    /// IRQ priorities are the implemented two-bit values, not IPR byte lanes.
    pub fn irq_diagnostics(&self) -> (u32, u32, [u32; 6], [u8; 32], Option<u64>) {
        (self.nvic_enable, self.nvic_pending, self.exti,
         self.priorities.map(|p| p >> 6), self.timer_due[0])
    }
    /// Side-effect-free FIFO and DMA memory/index evidence for native replay.
    /// Only the first link_diagnostics().0[2] FIFO entries are occupied.
    pub fn link_buffers(&self) -> ([u8; 4], [u32; 4]) {
        (self.spi_rx, [self.dma[10], self.dma_index[1], self.dma[15], self.dma_index[2]])
    }
    /// Read-only ADC scan evidence; does not acknowledge EOC or DMA flags.
    pub fn adc_diagnostics(&self) -> ([u32; 9], [Option<u64>; 2]) {
        ([self.adc[0], self.adc[1], self.adc[2], self.adc[3], self.adc[10],
          self.dma[2], self.dma[3], self.dma[5], self.dma_index[0]],
         [self.adc_due, self.timer_due[2]])
    }
    fn spi_status(&self) -> u32 {
        2 | if self.spi_n > 0 { 1 | (self.spi_n as u32).min(3) << 9 } else { 0 }
          | if self.spi_ovr { 64 } else { 0 }
    }
    pub fn new(rom: &'static [u8]) -> Self {
        Self { rom, ram: [0; 4096], ticks: 0, epoch: 0, gpio: [[0; 12]; 6],
            inputs: [0xffff, 0xfffb, 0xffff, 0xffff, 0xffff, 0xffff],
            dma: [0; 40], dma_initial: [0; 7], dma_index: [0; 7],
            spi: [0; 9], spi_rx: [0; 4], spi_n: 0, spi_dr_read: false, spi_ovr: false,
            spi_clocks: 0, reply_offers: 0, usart: [0; 12], usart_due: None, serial: [0; 5], serial_n: 0,
            lo_records: 0, lo_hz: [None; 2], lo_log: [[0; 5]; 32], lo_log_n: 0,
            bad_lo: 0, pf0_high: 0, pf_requested: 0, pf_requested_high: 0, latch_log: [(0, 0); 32], latch_n: 0,
            rcc: [0; 14], flash: [0; 10], syscfg: [0; 8], exti: [0; 6],
            timer: [[0; 21]; 3], timer_base: [0; 3], timer_due: [None; 3], adc: [0; 17], adc_due: None,
            adc_values: [512; 19], systick: [0; 4], systick_due: None, systick_flag: false,
            nvic_enable: 0, nvic_pending: 0, priorities: [0; 32], sys_priorities: [0; 12],
            sys_pending: 0, accesses: [Access::default(); 192], accesses_n: 0,
            accesses_overflow: 0, bad_memory: None, tx: tx_guard::GuestTxObserver::new() }
    }
    fn evidence(&mut self, address: u32, value: u32, write: bool, modelled: bool) {
        let i = self.accesses[..self.accesses_n].iter().position(|a| a.address == address);
        let i = match i { Some(i) => i, None if self.accesses_n < self.accesses.len() => {
            let i = self.accesses_n; self.accesses_n += 1;
            self.accesses[i] = Access { address, modelled, ..Access::default() }; i
        }, _ => { self.accesses_overflow = self.accesses_overflow.saturating_add(1); return; } };
        let a = &mut self.accesses[i];
        if write { a.writes = a.writes.saturating_add(1); } else { a.reads = a.reads.saturating_add(1); }
        a.last = value;
    }
    pub fn pin(&mut self, port: usize, bit: u32, high: bool) {
        let old = self.inputs[port];
        let new = (old & !(1 << bit)) | (high as u16) << bit;
        self.inputs[port] = new;
        if new != old {
            self.epoch += 1;
            let selected = (self.syscfg[2 + bit as usize / 4] >> ((bit % 4) * 4)) & 15;
            if selected == port as u32 && ((high && self.exti[2] & (1 << bit) != 0)
                || (!high && self.exti[3] & (1 << bit) != 0)) { self.exti[5] |= 1 << bit; }
        }
    }
    pub fn output(&self, port: usize, bit: u32) -> bool { self.gpio[port][5] & (1 << bit) != 0 }
    fn gpio_output(&mut self, port: usize, requested: u32) {
        if port == 5 {
            self.pf_requested = requested as u16;
            self.pf_requested_high |= requested as u16;
            self.observe_pins(requested);
            // PF0 (SUB-CPU enable) and the band pins (bits 1/6/7) read back
            // low: the real SUB firmware's boot poll only reaches ready() when
            // these bits read 0, so reflecting the driven value stalls boot
            // (confirmed by subcpu-real). This is the silicon read-back, not a
            // TX gate -- nothing downstream actuates; observe_pins still counts.
            self.gpio[port][5] = requested & !0xc3;
        } else {
            if port == 1 && requested & 16 == 0 && self.gpio[port][5] & 16 != 0 {
                self.reply_offers = self.reply_offers.saturating_add(1);
            }
            if port == 1 && requested & 0xff00 != self.gpio[port][5] & 0xff00 && self.latch_n < self.latch_log.len() {
                self.latch_log[self.latch_n] = (self.ticks, requested as u16); self.latch_n += 1;
            }
            if port == 0 && requested & 0x400 != self.gpio[port][5] & 0x400 && requested & 0x400 != 0 {
                self.finish_lo();
            }
            self.gpio[port][5] = requested;
        }
    }
    /// Count PF enable/band drive requests. The read-back (above) masks these
    /// bits low to match silicon; this only records the request as a firmware
    /// test-bed signal, without blocking anything.
    fn observe_pins(&mut self, requested: u32) {
        if requested & 1 != 0 {
            self.pf0_high = self.pf0_high.saturating_add(1);
            self.tx.observe(tx_guard::GuestTxKind::SubCpuEnable, 1);
        }
        if requested & 0xc2 != 0 { self.tx.observe(tx_guard::GuestTxKind::SubCpuBand, 1); }
    }
    /// The only RF consumer: a complete receive USART record, on PA10 strobe.
    fn finish_lo(&mut self) {
        if self.serial_n != 5 { if self.serial_n != 0 { self.bad_lo += 1; } self.serial_n = 0; return; }
        self.serial_n = 0;
        self.lo_records += 1;
        #[cfg(any(feature = "fpga-trace", feature = "subcpu-trace", feature = "i2c-trace", feature = "ohs-store-log"))]
        crate::control_trace::emit("sub-lo", &self.serial);
        if self.lo_log_n < self.lo_log.len() { self.lo_log[self.lo_log_n] = self.serial; self.lo_log_n += 1; }
        // Byte 0 bit 7 marks a TX-side LO record. The real SUB firmware does
        // not retune the receiver on a TX LO record, so we count it and stop
        // before touching lo_hz -- matching silicon, not refusing anything.
        if self.serial[0] & 0x80 != 0 {
            self.tx.observe(tx_guard::GuestTxKind::SubCpuLo, 1);
            return;
        }
        let rx = ((self.serial[0] >> 6) & 1) as usize;
        let hz = u32::from_be_bytes(self.serial[1..5].try_into().unwrap()) as u64;
        // Model policy: a complete zero-Hz record withdraws this LO, matching
        // receiver_words' unavailable-frequency convention. This does not
        // establish a physical downstream disable command.
        self.lo_hz[rx] = (hz != 0).then_some(hz);
    }
    fn dma_move(&mut self, channel: usize, input: Option<u32>) -> Option<u32> {
        let base = 2 + channel * 5;
        let ccr = self.dma[base];
        if ccr & 1 == 0 || self.dma[base + 1] == 0 { return None; }
        let size = 1 << ((ccr >> 10) & 3);
        let memory = self.dma[base + 3] + if ccr & 128 != 0 { self.dma_index[channel] * size } else { 0 };
        let value = if let Some(b) = input { self.write(memory, size as u8, b); b } else { self.read(memory, size as u8) };
        self.dma_index[channel] += 1;
        self.dma[base + 1] -= 1;
        let shift = channel * 4;
        if self.dma[base + 1] == self.dma_initial[channel] / 2 { self.dma[0] |= 5 << shift; }
        if self.dma[base + 1] == 0 {
            self.dma[0] |= 3 << shift;
            if ccr & 32 != 0 { self.dma[base + 1] = self.dma_initial[channel]; self.dma_index[channel] = 0; }
        }
        Some(value)
    }
    fn drain_spi(&mut self) {
        while self.spi_n > 0 && self.spi[1] & 1 != 0 {
            let b = self.spi_rx[0];
            if self.dma_move(1, Some(b as u32)).is_none() { break; }
            self.spi_rx.copy_within(1..self.spi_n, 0); self.spi_n -= 1;
        }
    }
    /// Every master clock enters RX, even with no offer and during replies.
    pub fn spi_byte(&mut self, mosi: u8) -> u8 {
        self.spi_clocks += 1;
        if self.spi[0] & 64 == 0 { return 0xff; }
        let miso = if self.spi[1] & 2 != 0 { self.dma_move(2, None).unwrap_or(self.spi[3]) }
            else { self.spi[3] } as u8;
        if self.spi_n == self.spi_rx.len() { self.spi_ovr = true; }
        else { self.spi_rx[self.spi_n] = mosi; self.spi_n += 1; }
        self.drain_spi(); self.epoch += 1;
        miso
    }
    fn timer_schedule(&mut self, k: usize) {
        self.timer_base[k] = self.ticks;
        self.timer_due[k] = (self.timer[k][0] & 1 != 0).then(|| self.ticks
            + (self.timer[k][11].saturating_sub(self.timer[k][9]) as u64 + 1) * (self.timer[k][10] as u64 + 1));
    }
    fn timer_count(&self, k: usize) -> u32 {
        if self.timer[k][0] & 1 == 0 { self.timer[k][9] }
        else { (self.timer[k][9] as u64 + (self.ticks - self.timer_base[k]) / (self.timer[k][10] as u64 + 1)) as u32 }
    }
    fn timer_address(address: u32) -> (usize, usize) {
        let (k, base) = if address < 0x40014400 { (0, TIM) }
            else if address < 0x40014800 { (1, 0x40014400) } else { (2, 0x40014800) };
        (k, ((address - base) / 4) as usize)
    }
    pub fn advance(&mut self, ticks: u64) {
        self.ticks = ticks;
        if self.usart_due.is_some_and(|d| d <= ticks) { self.usart_due = None; self.usart[7] |= 0xc0; }
        if self.adc_due.is_some_and(|d| d <= ticks) {
            self.adc_due = None; self.adc[0] |= 0x0c;
            let channel = self.adc[10].trailing_zeros().min(18) as usize;
            self.adc[16] = self.adc_values[channel] as u32;
            if self.adc[3] & 1 != 0 {
                for ch in 0..19 { if self.adc[10] & (1 << ch) != 0 {
                    self.dma_move(0, Some(self.adc_values[ch] as u32));
                } }
                // A conversion pulses EOC; DMA's DR read clears its level.
                if self.adc[1] & 4 != 0 { self.nvic_pending |= 1 << 12; }
                self.adc[0] &= !4;
            }
            self.adc[2] &= !4;
        }
        if let Some(due) = self.systick_due { if due <= ticks {
            self.systick_flag = true;
            if self.systick[0] & 2 != 0 { self.sys_pending |= 1 << 15; }
            let period = (self.systick[1] as u64 + 1) * if self.systick[0] & 4 != 0 { 1 } else { 8 };
            self.systick_due = Some(due + ((ticks - due) / period + 1) * period);
        } }
        for k in 0..3 {
            if let Some(due) = self.timer_due[k] { if due <= ticks {
                self.timer[k][4] |= 1;
                self.timer[k][9] = 0;
                if self.timer[k][0] & 8 != 0 { self.timer[k][0] &= !1; self.timer_due[k] = None; }
                else {
                    let period = (self.timer[k][11] as u64 + 1) * (self.timer[k][10] as u64 + 1);
                    self.timer_base[k] = due;
                    self.timer_due[k] = Some(due + ((ticks - due) / period + 1) * period);
                }
            } }
        }
    }
    pub fn next_tick(&self) -> Option<u64> {
        [self.systick_due, self.usart_due, self.adc_due, self.timer_due[0], self.timer_due[1], self.timer_due[2]].into_iter().flatten().min()
    }
    fn priority(&self, exception: u32) -> u8 {
        if exception == 0 { 255 } else if exception < 4 { 0 }
        else if exception < 16 { self.sys_priorities[(exception - 4) as usize] >> 6 }
        else { self.priorities[(exception - 16) as usize] >> 6 }
    }
    pub fn interrupt(&mut self, active: u32, masked: bool) -> Option<u32> {
        let mut levels = 0u32;
        let exti = self.exti[0] & self.exti[5];
        if exti & 3 != 0 { levels |= 1 << 5; }
        if exti & 12 != 0 { levels |= 1 << 6; }
        if exti & 0xfff0 != 0 { levels |= 1 << 7; }
        for (k, irq) in [19, 21, 22].into_iter().enumerate() {
            if self.timer[k][3] & self.timer[k][4] & 1 != 0 { levels |= 1 << irq; }
        }
        if self.adc[0] & self.adc[1] & 0x1f != 0 { levels |= 1 << 12; }
        if self.usart[0] & 1 != 0 && self.usart[0] & self.usart[7] & 0xe0 != 0 {
            levels |= 1 << 27;
        }
        for ch in 0..7 {
            let flags = self.dma[0] >> (ch * 4); let ccr = self.dma[2 + ch * 5];
            if (flags & 2 != 0 && ccr & 2 != 0) || (flags & 4 != 0 && ccr & 4 != 0) {
                levels |= 1 << if ch == 0 { 9 } else if ch < 3 { 10 } else { 11 };
            }
        }
        self.nvic_pending |= levels & if active >= 16 { !(1 << (active - 16)) } else { u32::MAX };
        if masked { return None; }
        let mut pending = ((self.nvic_pending & self.nvic_enable) as u64) << 16
            | (self.sys_pending & 0xfff0) as u64;
        if pending == 0 { return None; }
        let mut best = None;
        let mut priority = self.priority(active);
        while pending != 0 {
            let e = pending.trailing_zeros();
            pending &= pending - 1;
            if self.priority(e) < priority { best = Some(e); priority = self.priority(e); }
        }
        if let Some(e) = best { if e < 16 { self.sys_pending &= !(1 << e); }
            else { self.nvic_pending &= !(1 << (e - 16)); } }
        best
    }
    fn read_word(&mut self, address: u32) -> (u32, bool) {
        let index = |base| ((address - base) / 4) as usize;
        match address {
            GPIO..=0x4800142c if (address - GPIO) % 0x400 < 48 => {
                let port = ((address - GPIO) / 0x400) as usize; let i = ((address - GPIO) % 0x400 / 4) as usize;
                if i == 4 {
                    let mut value = self.inputs[port] as u32;
                    for bit in 0..16 { if self.gpio[port][0] >> (bit * 2) & 3 == 1 {
                        value = (value & !(1 << bit)) | (self.gpio[port][5] & (1 << bit));
                    } }
                    (value, true)
                } else { (self.gpio[port][i], true) }
            }
            DMA..=0x4002009c => (self.dma[index(DMA)], true),
            SPI..=0x40013020 => (match index(SPI) {
                2 => { let v = self.spi_status();
                    if self.spi_dr_read { self.epoch += 1; self.spi_ovr = false; self.spi_dr_read = false; } v },
                3 => { self.epoch += 1; self.spi_dr_read = true; if self.spi_n == 0 { 0 } else {
                    let b = self.spi_rx[0]; self.spi_rx.copy_within(1..self.spi_n, 0); self.spi_n -= 1; b as u32 } },
                i => self.spi[i],
            }, true),
            USART..=0x4001382c => (if index(USART) == 7 { self.usart[7]
                | if self.usart_due.is_none() { 0xc0 } else { 0 }
                | if self.usart[0] & 8 != 0 { 1 << 21 } else { 0 }
                | if self.usart[0] & 4 != 0 { 1 << 22 } else { 0 }
            } else { self.usart[index(USART)] }, true),
            TIM..=0x40002050 | 0x40014400..=0x40014450 | 0x40014800..=0x40014850 => {
                let (k, i) = Self::timer_address(address);
                (if i == 9 { self.epoch += 1; self.timer_count(k) } else { self.timer[k][i] }, true)
            },
            ADC..=0x40012440 => {
                let value = self.adc[index(ADC)];
                if index(ADC) == 16 { self.epoch += 1; self.adc[0] &= !4; }
                (value, true)
            },
            RCC..=0x40021034 => (match index(RCC) {
                0 => self.rcc[0] | 3 | ((self.rcc[0] & (1 << 16)) << 1) | ((self.rcc[0] & (1 << 24)) << 1),
                1 => self.rcc[1] | ((self.rcc[1] & 3) << 2),
                i => self.rcc[i],
            }, true),
            0x40022000..=0x40022024 => (self.flash[index(0x40022000)], true),
            0x40010000..=0x4001001c => (self.syscfg[index(0x40010000)], true),
            EXTI..=0x40010414 => (self.exti[index(EXTI)], true),
            0xe000e010 => { self.epoch += 1; let v = self.systick[0] | (self.systick_flag as u32) << 16; self.systick_flag = false; (v, true) },
            0xe000e014 => (self.systick[1], true),
            0xe000e018 => { self.epoch += 1; (self.systick_due.map_or(0, |d| d.saturating_sub(self.ticks) as u32), true) },
            0xe000e01c => (6000, true),
            0xe000e100 | 0xe000e180 => (self.nvic_enable, true),
            0xe000e200 | 0xe000e280 => (self.nvic_pending, true),
            0xe000e400..=0xe000e41c => { let i = (address - 0xe000e400) as usize;
                (u32::from_le_bytes(self.priorities[i..i+4].try_into().unwrap()), true) },
            0xe000ed1c..=0xe000ed20 => { let i = (address - 0xe000ed18) as usize;
                (u32::from_le_bytes(self.sys_priorities[i..i+4].try_into().unwrap()), true) },
            0xe000ed00 => (0x410cc200, true),
            0xe000ed04 | 0xe000ed10 => (0, true),
            0xe000ed0c => (0xfa050000, true),
            0xe000ed14 => (0x200, true),
            0x1ffff7ac => (1500, true),
            _ => (0, false),
        }
    }
    fn write_word(&mut self, address: u32, value: u32) -> bool {
        let index = |base| ((address - base) / 4) as usize;
        match address {
            GPIO..=0x4800142c if (address - GPIO) % 0x400 < 48 => {
                let port = ((address - GPIO) / 0x400) as usize; let i = ((address - GPIO) % 0x400 / 4) as usize;
                match i { 5 => self.gpio_output(port, value),
                    6 => { let old = if port == 5 { self.pf_requested as u32 } else { self.gpio[port][5] };
                        self.gpio_output(port, (old & !(value >> 16)) | (value & 65535)); }
                    10 => self.gpio_output(port, self.gpio[port][5] & !value),
                    _ => self.gpio[port][i] = value,
                }
            }
            DMA..=0x4002009c => {
                let i = index(DMA);
                if i == 1 {
                    let mut clear = value;
                    for ch in 0..7 { if value & (1 << (ch * 4)) != 0 { clear |= 15 << (ch * 4); } }
                    self.dma[0] &= !clear;
                } else {
                    self.dma[i] = value;
                    if i >= 2 { let ch = (i - 2) / 5;
                        if (i - 2) % 5 == 1 { self.dma_initial[ch] = value; self.dma_index[ch] = 0; }
                    }
                }
                self.drain_spi();
            }
            SPI..=0x40013020 => { self.spi[index(SPI)] = value; self.drain_spi(); }
            USART..=0x4001382c => {
                let i = index(USART); self.usart[i] = value;
                if i == 0 && self.usart_due.is_none() { self.usart[7] |= 0xc0; }
                if i == 10 { // TDR
                    if self.serial_n < self.serial.len() { self.serial[self.serial_n] = value as u8; }
                    self.serial_n += 1;
                    self.usart[7] &= !0xc0;
                    self.usart_due = Some(self.ticks + self.usart[3].max(1) as u64 * 10);
                }
                if i == 8 { self.usart[7] &= !value; }
            }
            TIM..=0x40002050 | 0x40014400..=0x40014450 | 0x40014800..=0x40014850 => {
                let (k, i) = Self::timer_address(address);
                if i == 4 { self.timer[k][4] &= value; }
                else {
                    if i == 0 { self.timer[k][9] = self.timer_count(k); }
                    self.timer[k][i] = value;
                    if i == 5 && value & 1 != 0 { self.timer[k][9] = 0; self.timer[k][4] |= 1; }
                    if matches!(i, 0 | 5 | 9 | 10 | 11) { self.timer_schedule(k); }
                }
            }
            ADC..=0x40012440 => {
                let i = index(ADC);
                if i == 0 { self.adc[0] &= !value; }
                else { self.adc[i] = value;
                    if i == 2 {
                        self.adc[2] &= !(1 << 31); // calibration completes
                        if value & 1 != 0 { self.adc[0] |= 1; }
                        if value & 4 != 0 { self.adc_due = Some(self.ticks + 64); }
                    }
                }
            }
            RCC..=0x40021034 => {
                let i = index(RCC);
                self.rcc[i] = value;
                // The application deinitialises TIM14 between replies.
                // Reset must clear DIER/UIF as well as its stored count.
                for (k, reg, bit) in [(0, 4, 8), (1, 3, 17), (2, 3, 18)] {
                    if i == reg && value & (1 << bit) != 0 {
                        self.timer[k] = [0; 21]; self.timer[k][11] = 0xffff;
                        self.timer_base[k] = self.ticks; self.timer_due[k] = None;
                    }
                }
                if i == 3 && value & (1 << 12) != 0 {
                    self.spi = [0; 9]; self.spi_n = 0; self.spi_ovr = false;
                }
                if i == 3 && value & (1 << 14) != 0 { self.usart = [0; 12]; self.usart_due = None; }
                if i == 3 && value & (1 << 9) != 0 { self.adc = [0; 17]; self.adc_due = None; }
            },
            0x40022000..=0x40022024 => self.flash[index(0x40022000)] = value,
            0x40010000..=0x4001001c => self.syscfg[index(0x40010000)] = value,
            EXTI..=0x40010414 => { let i = index(EXTI);
                if i == 5 { self.exti[5] &= !value; } else if i == 4 { self.exti[5] |= value; } else { self.exti[i] = value; } }
            0xe000e010..=0xe000e018 => {
                let i = index(0xe000e010);
                self.systick[i] = if i == 0 { value & 7 } else if i == 1 { value & 0xffffff } else { 0 };
                if i == 2 { self.systick_flag = false; }
                if i == 0 || i == 2 { self.systick_due = (self.systick[0] & 1 != 0).then(|| self.ticks
                    + (self.systick[1] as u64 + 1) * if self.systick[0] & 4 != 0 { 1 } else { 8 }); }
            }
            0xe000e100 => self.nvic_enable |= value,
            0xe000e180 => self.nvic_enable &= !value,
            0xe000e200 => self.nvic_pending |= value,
            0xe000e280 => self.nvic_pending &= !value,
            0xe000e400..=0xe000e41c => { let i = (address - 0xe000e400) as usize; self.priorities[i..i+4].copy_from_slice(&value.to_le_bytes()); }
            0xe000ed1c..=0xe000ed20 => { let i = (address - 0xe000ed18) as usize; self.sys_priorities[i..i+4].copy_from_slice(&value.to_le_bytes()); }
            0xe000ed04 => { if value & (1 << 28) != 0 { self.sys_pending |= 1 << 14; }
                if value & (1 << 26) != 0 { self.sys_pending |= 1 << 15; } }
            0xe000ed0c | 0xe000ed10 | 0xe000ed14 => {},
            _ => return false,
        }
        true
    }
}

impl Bus for Hardware {
    fn read(&mut self, address: u32, size: u8) -> u32 {
        if address < self.rom.len() as u32 || address.wrapping_sub(0x08000000) < self.rom.len() as u32 {
            let offset = (address & 0x07ffffff) as usize;
            if offset + size as usize <= self.rom.len() {
                let mut v = 0; for i in 0..size as usize { v |= (self.rom[offset+i] as u32) << (i * 8); } return v;
            }
        }
        if let o @ 0..4096 = address.wrapping_sub(0x20000000) {
            if o + size as u32 <= 4096 { let mut v = 0;
                for i in 0..size as usize { v |= (self.ram[o as usize+i] as u32) << (i * 8); } return v; }
        }
        let (value, modelled) = self.read_word(address & !3);
        self.evidence(address & !3, value, false, modelled);
        crate::regcat::record(crate::regcat::Chip::Sub, self.ticks, address, size,
            (value >> ((address & 3) * 8)) & (u32::MAX >> ((4 - size) * 8)), false);
        if !modelled { self.epoch += 1; }
        if !modelled && address < 0x40000000 { self.bad_memory.get_or_insert(address); }
        (value >> ((address & 3) * 8)) & (u32::MAX >> ((4 - size) * 8))
    }
    fn write(&mut self, address: u32, size: u8, value: u32) {
        if let o @ 0..4096 = address.wrapping_sub(0x20000000) {
            if o + size as u32 <= 4096 {
                for i in 0..size as usize { let b = (value >> (i * 8)) as u8;
                    self.ram[o as usize+i] = b; }
                return;
            }
        }
        crate::regcat::record(crate::regcat::Chip::Sub, self.ticks, address, size, value, true);
        let aligned = address & !3;
        let v = if size == 4 { value } else {
            let shift = (address & 3) * 8; let mask = (u32::MAX >> ((4 - size) * 8)) << shift;
            // Storage lane merge only: no read side effects (SPI DR etc.).
            let old = match aligned { USART..=0x4001382c => self.usart[((aligned-USART)/4) as usize],
                SPI..=0x40013020 => self.spi[((aligned-SPI)/4) as usize],
                0xe000e400..=0xe000e41c => { let i = (aligned - 0xe000e400) as usize;
                    u32::from_le_bytes(self.priorities[i..i+4].try_into().unwrap()) },
                0xe000ed1c..=0xe000ed20 => { let i = (aligned - 0xe000ed18) as usize;
                    u32::from_le_bytes(self.sys_priorities[i..i+4].try_into().unwrap()) },
                _ => self.read_word(aligned).0 };
            (old & !mask) | ((value << shift) & mask)
        };
        let idempotent_gpio = matches!(aligned.wrapping_sub(GPIO), o if o < 0x1800 && matches!(o % 0x400, 0x14 | 0x18 | 0x28));
        let old_gpio = self.gpio;
        let old_lo = self.lo_records;
        let old_pf = self.pf_requested;
        let modelled = self.write_word(aligned, v);
        self.evidence(aligned, v, true, modelled);
        if !idempotent_gpio || self.gpio != old_gpio || self.lo_records != old_lo || self.pf_requested != old_pf
            || (aligned >= GPIO + 0x1400 && self.pf_requested & 0xc3 != 0) { self.epoch += 1; }
        if !modelled && address < 0x40000000 { self.bad_memory.get_or_insert(address); }
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Machine { pub cpu: Cpu, pub hw: Hardware, pub skipped: u64, pub foreground_pc: u32, idle: Option<Idle> }
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Idle { cpu: Cpu, ram: [u8; 4096], epoch: u64, began: u64 }
impl Machine {
    pub fn new(rom: &'static [u8]) -> Self {
        let mut hw = Hardware::new(rom); let mut cpu = Cpu::new(); cpu.reset(&mut hw);
        Self { cpu, hw, skipped: 0, foreground_pc: 0, idle: None }
    }
    /// Fresh CPU/SRAM/peripherals, preserving external stimuli and host-only
    /// evidence. No firmware entry shortcuts or downstream reset are implied.
    pub fn cold_reset(&mut self, ticks: u64) {
        let mut fresh = Self::new(self.hw.rom);
        fresh.hw.ticks = ticks;
        fresh.hw.inputs = self.hw.inputs;
        fresh.hw.adc_values = self.hw.adc_values;
        core::mem::swap(&mut fresh.hw.tx, &mut self.hw.tx);
        fresh.hw.pf0_high = self.hw.pf0_high;
        fresh.hw.pf_requested_high = self.hw.pf_requested_high;
        fresh.hw.lo_records = self.hw.lo_records;
        fresh.hw.lo_log = self.hw.lo_log;
        fresh.hw.lo_log_n = self.hw.lo_log_n;
        fresh.hw.bad_lo = self.hw.bad_lo;
        fresh.hw.accesses = self.hw.accesses;
        fresh.hw.accesses_n = self.hw.accesses_n;
        fresh.hw.accesses_overflow = self.hw.accesses_overflow;
        fresh.hw.reply_offers = self.hw.reply_offers;
        fresh.skipped = self.skipped;
        *self = fresh;
    }
    pub fn run_until(&mut self, ticks: u64) {
        // Skip only an exactly repeated architectural/RAM state with no
        // peripheral side effect, up to the next hardware event. No ROM
        // addresses or firmware patches are involved.
        while self.hw.ticks < ticks && self.cpu.fault.is_none() && self.hw.bad_memory.is_none() {
            if self.cpu.exception() == 0 { self.foreground_pc = self.cpu.r[15]; }
            if let Some(e) = self.hw.interrupt(self.cpu.exception(), self.cpu.primask) { self.cpu.enter(&mut self.hw, e); }
            if self.cpu.exception() == 0 && !self.cpu.sleeping {
                let idle = self.idle.get_or_insert_with(|| Idle { cpu: self.cpu.clone(), ram: self.hw.ram,
                    epoch: self.hw.epoch, began: self.hw.ticks });
                if self.hw.epoch != idle.epoch || self.hw.ticks - idle.began > 8192 {
                    idle.cpu = self.cpu.clone(); idle.ram = self.hw.ram;
                    idle.epoch = self.hw.epoch; idle.began = self.hw.ticks;
                } else if self.hw.ticks > idle.began && self.cpu.r[15] == idle.cpu.r[15]
                    && self.cpu.same_state(&idle.cpu) {
                    if self.hw.ram == idle.ram {
                        let period = self.hw.ticks - idle.began;
                        let until = self.hw.next_tick().unwrap_or(ticks).min(ticks);
                        let skip = until.saturating_sub(self.hw.ticks) / period * period;
                        self.skipped += skip; self.hw.advance(self.hw.ticks + skip);
                        idle.began = self.hw.ticks;
                        if skip != 0 { continue; }
                    } else {
                        // The first pass after an IRQ overwrites dead stack
                        // bytes. Learn the new state; still require a full
                        // exact RAM match on a later pass before skipping.
                        idle.ram = self.hw.ram; idle.began = self.hw.ticks;
                    }
                }
            }
            if self.cpu.sleeping {
                let next = self.hw.next_tick().unwrap_or(ticks).min(ticks).max(self.hw.ticks + 1);
                self.skipped += next - self.hw.ticks; self.hw.advance(next);
            } else {
                crate::regcat::instruction(crate::regcat::Chip::Sub, self.cpu.r[15]);
                self.cpu.step(&mut self.hw); self.hw.advance(self.hw.ticks + 1);
            }
        }
    }
}
