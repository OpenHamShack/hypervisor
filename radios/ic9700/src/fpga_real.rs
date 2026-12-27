//! Private FPGA soft CPUs. No device output is reachable from this bus.
//! The fixed memory map follows linked software addresses, not a claim to
//! emulate the complete Cyclone V fabric. Unmapped accesses fault closed.
use nios2::{Bus, Cpu, Fault};

static SYSTEM: &[u8] = include_bytes!(env!("ICOM_NIOS_SYSTEM_IMAGE"));
static DSP: &[u8] = include_bytes!(env!("ICOM_NIOS_DSP_IMAGE"));
const SYS_BASE: u32 = 0x01000000;
const DSP_BASE: u32 = 0x00120000;
const FABRIC_WORDS: usize = 32768;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum Register {
    Tuning { rx: u8, word: u8 }, Demod { rx: u8 }, Control { rx: u8 },
    Passband { rx: u8, offset: u16 }, Gain { rx: u8, offset: u16 },
    Receiver { rx: u8, offset: u16 }, Common(u32), TxRefused(u32), PortRefused(u32), Scope(u32),
}
pub fn register(address: u32) -> Register {
    match address {
        0x81500000..=0x8150ffff => {
            let rx = ((address >> 15) & 1) as u8;
            let off = (address & 0x7fff) as u16;
            match off {
                0 | 4 => Register::Tuning { rx, word: (off / 4) as u8 },
                8 => Register::Demod { rx }, 0x14 => Register::Control { rx },
                0x1868..=0x1fff => Register::Passband { rx, offset: off },
                0x1c | 0x6000..=0x7fff => Register::Gain { rx, offset: off },
                _ => Register::Receiver { rx, offset: off },
            }
        }
        0x81400000..=0x81404fff => Register::TxRefused(address),
        0x81300000..=0x81301fff => Register::Common(address),
        0x80080000..=0x8008ffff => Register::Scope(address),
        _ => Register::PortRefused(address),
    }
}
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct FabricWrite { pub register: Register, pub address: u32, pub size: u8, pub value: u32 }
impl FabricWrite {
    const EMPTY: Self = Self { register: Register::Common(0), address: 0, size: 0, value: 0 };
}

/// Materialized consumer of the ordered typed stream. All writes reach this
/// consumer, even when the bounded diagnostic history has wrapped.
#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct ReceiveRegisters {
    pub tuning: [u32; 2],
    pub demod: u8,
    pub control: u32,
    pub gain: u32,
    pub passband_writes: u64,
    pub gain_writes: u64,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Hardware {
    pub ram: [u8; 0x40000],
    base: u32,
    pub x: [u8; 0x400],
    pub r2: [u8; 0x800],
    pub fabric: [u32; FABRIC_WORDS],
    pub dsp_processing: [u32; 0x4000],
    pub written: [u32; FABRIC_WORDS / 32],
    pub io_written: [u32; 12],
    pub dsp_written: [u32; 512],
    pub stream: [FabricWrite; 256],
    pub stream_n: usize,
    pub stream_dropped: u64,
    pub writes: u64,
    pub ports_refused: u64,
    pub tx_refused: u64,
    pub input: [u32; 3],
    pub receive: [ReceiveRegisters; 2],
    pub peripherals: [u32; 256],
    pub timer_pending: bool,
    pub last_read: u32,
    pub last_write: u32,
}
impl Hardware {
    fn new(base: u32, image: &[u8]) -> Self {
        assert!(image.len() <= 0x40000);
        let mut h = Self { ram: [0; 0x40000], base, x: [0; 0x400], r2: [0; 0x800],
            fabric: [0; FABRIC_WORDS], dsp_processing: [0; 0x4000], written: [0; FABRIC_WORDS / 32], io_written: [0; 12], dsp_written: [0; 512],
            stream: [FabricWrite::EMPTY; 256], stream_n: 0, stream_dropped: 0,
            writes: 0, ports_refused: 0, tx_refused: 0, input: [0; 3], receive: [ReceiveRegisters::default(); 2],
            peripherals: [0; 256], timer_pending: false, last_read: 0, last_write: 0 };
        h.ram[..image.len()].copy_from_slice(image);
        h
    }
    pub fn clear_stream(&mut self) { self.stream_n = 0; }
    fn ram_size(&self) -> u32 { if self.base == DSP_BASE { 0x20000 } else { 0x40000 } }
    fn timer(&self) -> u32 { if self.base == DSP_BASE { 0x00141020 } else { 0x010c11a0 } }
    fn emit(&mut self, a: u32, n: u8, v: u32) {
        self.writes += 1;
        if let Some(i) = io_index(a & 0x7fffffff) { self.io_written[i / 32] |= 1 << (i % 32); }
        if (0x80080000..0x80090000).contains(&a) {
            let i = ((a - 0x80080000) / 4) as usize;
            self.dsp_written[i / 32] |= 1 << (i % 32);
        }
        let register = register(a & !3);
        match register {
            Register::TxRefused(_) => self.tx_refused += 1,
            Register::PortRefused(_) => self.ports_refused += 1,
            _ => (),
        }
        if self.stream_n < self.stream.len() {
            self.stream[self.stream_n] = FabricWrite { register, address: a, size: n, value: v };
            self.stream_n += 1;
        } else { self.stream_dropped += 1; }
    }
    pub fn fabric_word(&self, a: u32) -> u32 { fabric_index(a).map_or(0, |i| self.fabric[i]) }
    /// Complete address census, independent of the bounded event history.
    /// No values, coefficients, instruction bytes or private data are exported.
    pub fn visit_writes(&self, mut visit: impl FnMut(u32, Register)) {
        for range in [0x81300000..0x81302000, 0x81400000..0x81405000, 0x81500000..0x81510000] {
            for a in range.step_by(4) {
                let i = fabric_index(a).unwrap();
                if self.written[i / 32] & (1 << (i % 32)) != 0 { visit(a, register(a)); }
            }
        }
        for range in [0x010c1000..0x010c1400, 0x00261000..0x00261100, 0x00141000..0x00141100] {
            for a in range.step_by(4) {
                let i = io_index(a).unwrap();
                if self.io_written[i / 32] & (1 << (i % 32)) != 0 { visit(a, register(a)); }
            }
        }
        for i in 0..0x4000 {
            if self.dsp_written[i / 32] & (1 << (i % 32)) != 0 {
                let a = 0x80080000 + i as u32 * 4; visit(a, register(a));
            }
        }
    }
    fn consume(&mut self, register: Register, word: u32) {
        match register {
            Register::Tuning { rx, word: n } => self.receive[rx as usize].tuning[n as usize] = word,
            Register::Demod { rx } => self.receive[rx as usize].demod = word as u8,
            Register::Control { rx } => self.receive[rx as usize].control = word,
            Register::Passband { rx, .. } => self.receive[rx as usize].passband_writes += 1,
            Register::Gain { rx, offset } => {
                let r = &mut self.receive[rx as usize]; r.gain_writes += 1;
                if offset == 0x1c { r.gain = word; }
            }
            _ => (), // memory/diagnostics only, never an output sink
        }
    }
}
fn io_index(a: u32) -> Option<usize> {
    Some(match a {
        0x010c1000..=0x010c13ff => (a - 0x010c1000) / 4,
        0x00261000..=0x002610ff => 256 + (a - 0x00261000) / 4,
        0x00141000..=0x001410ff => 320 + (a - 0x00141000) / 4,
        _ => return None,
    } as usize)
}
fn fabric_index(a: u32) -> Option<usize> {
    Some(match a {
        0x81300000..=0x81301fff => (a - 0x81300000) / 4,
        0x81400000..=0x81404fff => (a - 0x81400000 + 0x2000) / 4,
        0x81500000..=0x8150ffff => (a - 0x81500000 + 0x8000) / 4,
        _ => return None,
    } as usize)
}
fn read_bytes(bytes: &[u8], at: usize, n: u8) -> u32 {
    let mut v = [0; 4]; v[..n as usize].copy_from_slice(&bytes[at..at + n as usize]); u32::from_le_bytes(v)
}
fn access(a: u32, n: u8) -> Result<(), Fault> {
    if !matches!(n, 1 | 2 | 4) { return Err(Fault::Bus(a)); }
    if a & (u32::from(n) - 1) != 0 { return Err(Fault::Alignment(a)); }
    Ok(())
}
fn merge_word(old: u32, a: u32, n: u8, v: u32) -> u32 {
    let shift = (a & 3) * 8;
    let mask = (u32::MAX >> (32 - n * 8)) << shift;
    (old & !mask) | ((v << shift) & mask)
}
impl Bus for Hardware {
    fn pending(&self) -> u32 { if self.timer_pending { if self.base == DSP_BASE { 2 } else { 4 } } else { 0 } }
    fn read(&mut self, a: u32, n: u8) -> Result<u32, Fault> {
        access(a, n)?;
        let p = a & 0x7fffffff;
        if p.wrapping_sub(self.base) <= self.ram_size() - u32::from(n) {
            self.last_read = a;
            return Ok(read_bytes(&self.ram, (p - self.base) as usize, n));
        }
        let value = self.read_io(a, n);
        if let Ok(v) = value { crate::regcat::record(self.chip(), u64::MAX, a, n, v, false); }
        value
    }
    fn write(&mut self, a: u32, n: u8, v: u32) -> Result<(), Fault> {
        access(a, n)?;
        let p = a & 0x7fffffff;
        if p.wrapping_sub(self.base) > self.ram_size() - u32::from(n) {
            crate::regcat::record(self.chip(), u64::MAX, a, n, v, true);
        }
        self.write_any(a, n, v)
    }
}
impl Hardware {
    fn chip(&self) -> crate::regcat::Chip {
        if self.base == DSP_BASE { crate::regcat::Chip::NiosDsp } else { crate::regcat::Chip::NiosSystem }
    }
    fn read_io(&mut self, a: u32, n: u8) -> Result<u32, Fault> {
        self.last_read = a;
        let p = a & 0x7fffffff;
        if (0x81180000..0x81180400).contains(&a) { return Ok(read_bytes(&self.x, (a - 0x81180000) as usize, n)); }
        if (0x800c0000..0x800c0800).contains(&a) { return Ok(read_bytes(&self.r2, (a - 0x800c0000) as usize, n)); }
        let word = if (self.timer()..self.timer() + 32).contains(&p) {
            if p & 31 == 0 { u32::from(self.timer_pending) } else { 0 }
        } else if (0x00141000..0x00141100).contains(&p) { if p & !3 == 0x0014105c { 0xffff0000 } else { 0 } }
        else if let Some(i) = fabric_index(a) { self.fabric[i] }
        else if (0x010c1000..0x010c1400).contains(&p) {
            // Avalon SPI: erased read-only flash/peripherals, always ready.
            match (p - 0x010c1000, p & 31) {
                (0xe0..=0x17f, 0) => 255, (0xe0..=0x17f, 8) => 0xe0,
                _ => self.peripherals[((p - 0x010c1000) / 4) as usize],
            }
        } else if (0x00261000..0x00261100).contains(&p) { 0 }
        else if (0x80000000..0x80000020).contains(&a) { 0 }
        else if (0x80000200..0x8000020c).contains(&a) { self.input[((a - 0x80000200) / 4) as usize] }
        else if (0x80040000..0x80042000).contains(&a) { 0 }
        else if a & !3 == 0x80080800 { 3 } // modeled engine: idle/complete, no queued sample jobs
        else if (0x80080000..0x80090000).contains(&a) { self.dsp_processing[((a - 0x80080000) / 4) as usize] }
        else { return Err(Fault::Bus(a)); };
        Ok((word >> ((a & 3) * 8)) & (u32::MAX >> (32 - n * 8)))
    }
    fn write_any(&mut self, a: u32, n: u8, v: u32) -> Result<(), Fault> {
        self.last_write = a;
        let p = a & 0x7fffffff;
        if p.wrapping_sub(self.base) <= self.ram_size() - u32::from(n) {
            self.ram[(p - self.base) as usize..(p - self.base) as usize + n as usize].copy_from_slice(&v.to_le_bytes()[..n as usize]);
            return Ok(());
        }
        if (0x81180000..0x81180400).contains(&a) {
            self.x[(a - 0x81180000) as usize..(a - 0x81180000) as usize + n as usize].copy_from_slice(&v.to_le_bytes()[..n as usize]);
            return Ok(());
        }
        if (0x800c0000..0x800c0800).contains(&a) {
            self.r2[(a - 0x800c0000) as usize..(a - 0x800c0000) as usize + n as usize].copy_from_slice(&v.to_le_bytes()[..n as usize]);
            return Ok(());
        }
        if (self.timer()..self.timer() + 32).contains(&p) {
            if p & 31 == 0 { self.timer_pending = false; }
        } else if let Some(i) = fabric_index(a) {
            self.fabric[i] = merge_word(self.fabric[i], a, n, v);
            self.written[i / 32] |= 1 << (i % 32);
            self.consume(register(a & !3), self.fabric[i]);
        } else if (0x010c1000..0x010c1400).contains(&p) {
            if p == 0x010c11a0 { self.timer_pending = false; }
            let word = &mut self.peripherals[((p - 0x010c1000) / 4) as usize];
            *word = merge_word(*word, a, n, v);
        } else if (0x80080000..0x80090000).contains(&a) {
            let word = &mut self.dsp_processing[((a - 0x80080000) / 4) as usize];
            *word = merge_word(*word, a, n, v);
        } else if !(0x00261000..0x00261100).contains(&p) && !(0x00141000..0x00141100).contains(&p) { return Err(Fault::Bus(a)); }
        self.emit(a, n, v);
        Ok(())
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Machine { pub cpu: Cpu, pub hw: Hardware, pub overruns: u64 }
impl Machine {
    pub fn system() -> Self { Self { cpu: Cpu::new(SYS_BASE, SYS_BASE + 32), hw: Hardware::new(SYS_BASE, SYSTEM), overruns: 0 } }
    pub fn dsp() -> Self { Self { cpu: Cpu::new(DSP_BASE, DSP_BASE + 32), hw: Hardware::new(DSP_BASE, DSP), overruns: 0 } }
    fn step(&mut self) -> Result<(), Fault> {
        crate::regcat::instruction(self.hw.chip(), self.cpu.pc);
        self.cpu.step(&mut self.hw)
    }
    pub fn system_tick(&mut self) { self.hw.timer_pending = true; self.until_idle(2_000_000); }
    pub fn until_idle(&mut self, budget: usize) {
        for _ in 0..budget {
            if self.step().is_err() { return; }
            if self.cpu.pc == 0x01001dec && !self.hw.timer_pending && self.hw.ram[0x23188] == 0 { return; }
        }
        self.overruns += 1;
    }
    pub fn run(&mut self, budget: usize) {
        for _ in 0..budget { if self.step().is_err() { break; } }
    }
    pub fn dsp_poll(&mut self) {
        for _ in 0..500_000 {
            if self.step().is_err() || self.cpu.pc == 0x00121f70 { return; }
        }
        self.overruns += 1;
    }
    pub fn dsp_tick(&mut self) {
        self.hw.timer_pending = true;
        self.dsp_poll(); // may return to the polling boundary from eret
        self.dsp_poll(); // execute one complete foreground pass
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Real {
    pub system: Machine,
    pub dsp: Machine,
    pub commits: u64,
    pub timeouts: u64,
    last_ns: u64,
    dirty: bool,
}
impl Real {
    pub fn new() -> Self {
        let mut r = Self { system: Machine::system(), dsp: Machine::dsp(), commits: 0, timeouts: 0, last_ns: 0, dirty: false };
        r.system.until_idle(4_000_000);
        r.dsp.dsp_poll();
        r
    }
    pub fn healthy(&self) -> bool {
        self.system.cpu.fault.is_none() && self.dsp.cpu.fault.is_none() && self.timeouts == 0
            && self.system.overruns == 0 && self.dsp.overruns == 0
    }
    pub fn ack(&self) -> u8 { self.system.hw.x[0x3e8] & 15 }
    /// Only sanitized ARM words enter the interpreter. TX requests remain in
    /// the existing ingress observer; forbidden values cannot reach a handler.
    pub fn write(&mut self, off: u32, value: u32, mask: u32) {
        if (0x400..0x800).contains(&off) {
            if (0x600..=0x648).contains(&off) || off == 0x704 { return; }
            let value = value & !match off {
                0x400 | 0x500 => 1 << 23, 0x404 | 0x504 => 1 << 15,
                0x688 | 0x68c | 0x6c8 | 0x6cc => 1 << 27, 0x738 => 0x202, _ => 0,
            };
            let at = (off - 0x400) as usize;
            let old = read_bytes(&self.system.hw.x, at, 4);
            self.system.hw.x[at..at + 4].copy_from_slice(&((old & !mask) | (value & mask)).to_le_bytes());
            let sequence = self.system.hw.x[0x33c] & 15;
            if off == 0x738 && old != read_bytes(&self.system.hw.x, at, 4) { self.dirty = true; }
            if off == 0x73c && self.ack() != sequence {
                for _ in 0..3 { self.system.system_tick(); if self.ack() == sequence { self.commits += 1; self.dirty = false; return; } }
                self.timeouts += 1;
            }
        } else if (0x800..0x810).contains(&off) || (0xc00..0xc10).contains(&off) {
            let at = (off - 0x800) as usize;
            let old = read_bytes(&self.dsp.hw.r2, at, 4);
            self.dsp.hw.r2[at..at + 4].copy_from_slice(&((old & !mask) | (value & mask)).to_le_bytes());
            if off & 15 == 12 { self.dsp.dsp_poll(); }
        }
    }
    pub fn read(&self, off: u32, size: u8) -> Option<u32> {
        if matches!(off & !3, 0x720 | 0x724) || (0x740..=0x7e8).contains(&(off & !3)) {
            Some(read_bytes(&self.system.hw.x, (off - 0x400) as usize, size))
        } else if matches!(off & !3, 0x810 | 0xc10) {
            Some(read_bytes(&self.dsp.hw.r2, (off - 0x800) as usize, size))
        } else { None }
    }
    pub fn inputs(&mut self, hz: [Option<u64>; 2]) {
        let mut changed = false;
        for (i, hz) in hz.into_iter().enumerate() {
            let next = hz.and_then(|h| u32::try_from(h).ok()).unwrap_or(0);
            changed |= next != self.system.hw.input[i];
            self.system.hw.input[i] = next;
        }
        // Board refreshes these inputs before ARM reads as well as RF ticks.
        // Service a changed source here so readback needs neither a scope/RF
        // feed nor a later virtual timer. Only the real foreground writer
        // produces X +320/+324 and the dependent receiver tuning stores.
        if changed {
            self.system.system_tick();
            self.system.system_tick();
        }
    }
    pub fn step(&mut self, ns: u64) {
        // Event-driven system service: with unchanged mailbox and hardware
        // inputs another periodic pass has no new source. Avoid spending an
        // emulated CPU's idle time on the host. DSP timer callbacks still run
        // on a bounded virtual tick; neither clock is a silicon cycle model.
        if ns.saturating_sub(self.last_ns) >= 10_000_000 {
            self.last_ns = ns;
            if self.dirty { self.system.system_tick(); self.system.system_tick(); self.dirty = false; }
            self.dsp.dsp_tick();
        }
    }
}

/// Same read-only software-produced R2 results for CPU and DMA.
pub fn read_r2(r2: &[u8; 0x800], off: u32, out: &mut [u8]) -> bool {
    let unit = if (0x840..0xa1c).contains(&off) { 0 } else if (0xc40..0xe1c).contains(&off) { 1 } else { return false; };
    let local = (off - 0x840 - unit * 0x400) as usize;
    if local + out.len() > 476 { return false; }
    let at = 0x40 + unit as usize * 0x400 + local;
    out.copy_from_slice(&r2[at..at + out.len()]);
    true
}
