//! Renesas RX210 (R5F52103BDFM: 64 KiB ROM, 12 KiB RAM, 64 pins), as the
//! IC-7610's Front CPU program uses it. Written from the public RX210 Group
//! User's Manual: Hardware, R01UH0037EJ0150 Rev.1.50 (October 2013); section
//! numbers below are that document's. notes/ic7610-front-cpu.md records which
//! peripherals the program actually touches and how that was established (by
//! running it and logging every access to a register this file does not
//! model), so the list here is the program's, not the chip's.
//!
//! Only what the program needs is behavioural: the clock tree's rates, the
//! ICU (IR/IER/IPR/IRQCR, FIR), CMT0..3, SCI1 in asynchronous mode, the
//! 12-bit ADC's single scan, MTU0..4 timing and phase counting (rx210_mtu.rs),
//! E2 DataFlash and the FCU that programs it (rx210_fcu.rs), and the ports.
//! Every other I/O register is plain storage that reads back what was
//! written, and the first access to each one is logged (`unmodelled`), so a program that
//! starts depending on one shows up instead of silently misbehaving.
//!
//! Time is ICLK cycles. The board asks `run_until(ns)`; the chip converts with
//! the current ICLK rate and steps the CPU up to the next peripheral deadline,
//! skipping straight to it while the CPU waits (WAIT). Bytes on TXD1 and pin
//! changes the board must see are queued with their guest-ns times.
//!
//! Host-only (std): the 9700 equivalent (rl78g14.rs) is compiled into the Pi
//! image, but this one exists for the PC emulator, so it uses Vec/Box freely.
extern crate std;
use rx::{Bus, CodeRange, Core, Cpu, Event, Interrupt};
use std::{boxed::Box, collections::VecDeque, vec, vec::Vec};

pub const ROM_BASE: u32 = 0xffff_0000;
pub const ROM_BYTES: usize = 0x1_0000;
pub const RAM_BYTES: usize = 0x3000;
/// E2 DataFlash, 8 KiB at 0010 0000h (section 4).
pub const DFLASH_BASE: u32 = 0x0010_0000;
pub const DFLASH_BYTES: usize = 0x2000;
/// Peripheral I/O registers, 0008 0000h..000F FFFFh and 007F C000h..007F FFFFh.
const IO_BASE: u32 = 0x0008_0000;
const IO_BYTES: usize = 0x8_0000;
const IO2_BASE: u32 = 0x007f_c000;
const IO2_BYTES: usize = 0x4000;
use crate::rx210_fcu::{FCU_FIRMWARE, FCU_RAM, FCU_RAM_BYTES};
const FCU_RAM_END: u32 = FCU_RAM + FCU_RAM_BYTES as u32;
const FCU_FIRMWARE_END: u32 = FCU_FIRMWARE + 0x2000;
/// FWEPROR (40.2.1) gates ROM P/E only, which is not modelled: storage.
const FWEPROR: u32 = 0x8_c296;
/// Ports 0..9, A..F, (G absent), H, J, K, L: register offset = index.
pub const PORTS: usize = 21;
pub const PORT_A: usize = 10;
pub const PORT_B: usize = 11;
pub const PORT_C: usize = 12;
pub const PORT_E: usize = 14;
pub const PORT_H: usize = 17;
/// LOCO, the clock after reset (section 9: 125 kHz).
const LOCO_HZ: u64 = 125_000;

/// What the board around the chip supplies: input pin levels (given the
/// chip's own output latches, for things like the analogue multiplexers'
/// select lines) and analogue inputs, and what it is told about outputs.
pub trait Pins {
    /// External level of each pin of `port` (1 = high). Pins the chip drives
    /// are taken from its own output latch instead, so these bits only matter
    /// for inputs.
    fn level(&mut self, port: usize, outputs: &[u8; PORTS]) -> u8;
    /// ANn's voltage as a 12-bit fraction of VREFH0 (0..=4095).
    fn analog(&mut self, channel: usize, outputs: &[u8; PORTS]) -> u16;
    /// Driven levels changed on `port` (bits in `changed`), at guest `ns`.
    fn output(&mut self, _port: usize, _levels: u8, _changed: u8, _ns: u64) {}
}

/// Pins that read high with no analogue signal: an unconnected board.
pub struct Floating;
impl Pins for Floating {
    fn level(&mut self, _: usize, _: &[u8; PORTS]) -> u8 {
        0xff
    }
    fn analog(&mut self, _: usize, _: &[u8; PORTS]) -> u16 {
        4095
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    pub addr: u32,
    pub pc: u32,
    pub write: bool,
    pub size: u8,
    pub value: u32,
}

/// IPR register number per vector (Table 14.3): vectors without an IPR of
/// their own share the one listed above them within their module.
const IPR_HEADS: &[(u8, u8)] = &[
    (16, 0), (21, 1), (23, 2), (27, 3), (28, 4), (29, 5), (30, 6), (31, 7),
    (32, 32), (33, 33), (34, 34), (44, 44), (57, 57), (58, 58), (59, 59),
    (63, 63), (64, 64), (65, 65), (66, 66), (67, 67), (68, 68), (69, 69),
    (70, 70), (71, 71), (88, 88), (89, 89), (92, 92), (93, 93), (102, 102),
    (103, 103), (106, 106), (107, 107), (114, 114), (118, 118), (121, 121),
    (123, 123), (125, 125), (127, 127), (129, 129), (133, 133), (134, 134),
    (138, 138), (139, 139), (142, 142), (146, 146), (147, 147), (149, 149),
    (151, 151), (153, 153), (155, 155), (159, 159), (160, 160), (162, 162),
    (164, 164), (166, 166), (170, 170), (171, 171), (174, 174), (177, 177),
    (180, 180), (183, 183), (186, 186), (190, 190), (194, 194), (198, 198),
    (199, 199), (200, 200), (201, 201), (206, 206), (210, 210), (214, 214),
    (218, 218), (222, 222), (226, 226), (230, 230), (234, 234), (238, 238),
    (242, 242), (243, 243), (244, 244), (245, 245), (246, 246), (247, 247),
    (248, 248), (249, 249), (250, 250),
];
fn ipr_of(vector: u8) -> Option<u8> {
    IPR_HEADS
        .iter()
        .rev()
        .find(|(v, _)| *v <= vector)
        .map(|(_, ipr)| *ipr)
}

pub mod vector {
    pub const CMI0: u8 = 28;
    pub const S12ADI0: u8 = 102;
    pub const TCIV1: u8 = 123;
    pub const TCIU1: u8 = 124;
    pub const TCIV2: u8 = 127;
    pub const TCIU2: u8 = 128;
    pub const ERI1: u8 = 218;
    pub const RXI1: u8 = 219;
    pub const TXI1: u8 = 220;
    pub const TEI1: u8 = 221;
    pub const FIFERR: u8 = 21;
    pub const FRDYI: u8 = 23;
}

/// Interrupt controller (section 14). Edge requests latch IR and are
/// cleared on acceptance; a request arriving while IR is still set is held
/// (one deep) and re-raises IR once it clears (29.11.1 describes this for
/// SCI; the ICU applies it to every edge source). Level requests follow
/// their source.
struct Icu {
    ir: [bool; 256],
    held: [bool; 256],
    level: [bool; 256],
    ier: [u8; 32],
    ipr: [u8; 256],
    irqcr: [u8; 8],
    fir: u16,
    /// A request changed since the run loop last looked.
    changed: bool,
}
impl Icu {
    fn new() -> Self {
        Self {
            ir: [false; 256],
            held: [false; 256],
            level: [false; 256],
            ier: [0; 32],
            ipr: [0; 256],
            irqcr: [0; 8],
            fir: 0,
            changed: false,
        }
    }
    fn is_level(v: u8) -> bool {
        matches!(
            v,
            16 | 21 | 32..=34 | 44 | 47 | 57 | 170 | 171 | 186 | 189 | 190 | 193 | 194 | 197
                | 206 | 209 | 210 | 213 | 214 | 217 | 218 | 221 | 222 | 225 | 226 | 229 | 230
                | 233 | 234 | 237 | 238 | 241..=246 | 249 | 250 | 253
        )
    }
    fn edge(&mut self, v: u8) {
        self.changed = true;
        let v = v as usize;
        if self.ir[v] {
            self.held[v] = true;
        } else {
            self.ir[v] = true;
        }
    }
    fn set_level(&mut self, v: u8, on: bool) {
        self.changed = true;
        self.level[v as usize] = on;
        self.ir[v as usize] = on;
    }
    fn clear(&mut self, v: usize) {
        self.ir[v] = core::mem::take(&mut self.held[v]);
    }
    fn accept(&mut self, v: u8) {
        // IRQ0..7 count as edges here: the program leaves the IRQ pins
        // unused (no IRQCR set-up, no IEN), so their level mode is not
        // modelled.
        if !Self::is_level(v) {
            self.clear(v as usize);
        }
    }
    fn best(&self, max: u8) -> Option<Interrupt> {
        let fast = (self.fir & 0x8000 != 0).then_some(self.fir as u8);
        let mut best: Option<(u8, u8)> = None;
        for v in 16..256usize {
            if !self.ir[v] || self.ier[v / 8] & (1 << (v % 8)) == 0 {
                continue;
            }
            let level = if fast == Some(v as u8) {
                max
            } else {
                ipr_of(v as u8).map_or(0, |i| self.ipr[i as usize] & 15)
            };
            if level == 0 {
                continue;
            }
            if best.is_none_or(|(l, _)| level > l) {
                best = Some((level, v as u8));
            }
        }
        best.map(|(level, vector)| Interrupt {
            vector,
            level,
            fast: fast == Some(vector),
        })
    }
}

/// One CMT channel (section 25): counts PCLK/8..512 up to CMCOR, then zero.
#[derive(Clone, Copy, Default)]
struct Cmt {
    cr: u16,
    cor: u16,
    cnt: u16,
    on: bool,
    /// ICLK cycle at which `cnt` was last brought up to date.
    at: u64,
    /// ICLK cycles of the last partial count not yet worth one count.
    rem: u64,
}

/// SCI1 in asynchronous mode (section 29).
struct Sci {
    smr: u8,
    brr: u8,
    scr: u8,
    ssr: u8,
    semr: u8,
    tdr: u8,
    tdr_full: bool,
    /// The byte in the shift register and the cycle it finishes.
    shifting: Option<(u8, u64)>,
    rdr: u8,
    rdr_full: bool,
    rx: VecDeque<(u64, u8)>,
    other: [u8; 16],
}

impl Sci {
    /// Register values after reset (29.2).
    fn new() -> Self {
        Self {
            smr: 0,
            brr: 0xff,
            scr: 0,
            ssr: 0x04,
            semr: 0,
            tdr: 0xff,
            tdr_full: false,
            shifting: None,
            rdr: 0,
            rdr_full: false,
            rx: VecDeque::new(),
            other: [0; 16],
        }
    }
}

/// S12AD single scan (section 32).
struct Adc {
    csr: u16,
    ansa: u16,
    cer: u16,
    data: [u16; 16],
    done_at: Option<u64>,
    other: [u8; 0x80],
}
impl Adc {
    fn new() -> Self {
        Self { csr: 0, ansa: 0, cer: 0, data: [0; 16], done_at: None, other: [0; 0x80] }
    }
}

pub struct Hw<P: Pins> {
    pub pins: P,
    rom: Box<[u8]>,
    ram: Box<[u8]>,
    /// E2 DataFlash and the FCU that programs it (rx210_fcu.rs).
    pub fcu: crate::rx210_fcu::Fcu,
    io: Box<[u8]>,
    io2: Box<[u8]>,
    icu: Icu,
    cmt: [Cmt; 4],
    sci: Sci,
    adc: Adc,
    mtu: crate::rx210_mtu::Mtu,
    pdr: [u8; PORTS],
    podr: [u8; PORTS],
    pmr: [u8; PORTS],
    driven: [u8; PORTS],
    /// ICLK cycles since reset, and the guest ns they correspond to at the
    /// last clock change.
    pub cycle: u64,
    base_cycle: u64,
    base_ns: u64,
    iclk_hz: u64,
    /// Bytes TXD1 finished sending, with the guest ns they completed.
    pub tx: VecDeque<(u64, u8)>,
    pc: u32,
    pub unmodelled: Vec<Access>,
    /// CPU reads of the E2 DataFlash area.
    pub dflash_reads: u64,
    seen: Box<[u64]>,
    pub dirty: bool,
}

const SCKCR: u32 = 0x8_0020;
const SCKCR3: u32 = 0x8_0026;
const HOCOCR2: u32 = 0x8_0037;
const CMT_BASE: u32 = 0x8_8000;
const ICU_IR: u32 = 0x8_7000;
const ICU_IER: u32 = 0x8_7200;
const ICU_FIR: u32 = 0x8_72f0;
const ICU_IPR: u32 = 0x8_7300;
const ICU_IRQCR: u32 = 0x8_7500;
pub(crate) const SCI1: u32 = 0x8_a020;
const ADC: u32 = 0x8_9000;
const PORT_PDR: u32 = 0x8_c000;
const PORT_PODR: u32 = 0x8_c020;
const PORT_PIDR: u32 = 0x8_c040;
const PORT_PMR: u32 = 0x8_c060;

impl<P: Pins> Hw<P> {
    fn new(pins: P, rom: &[u8]) -> Self {
        let mut r = vec![0xff; ROM_BYTES].into_boxed_slice();
        r[ROM_BYTES - rom.len().min(ROM_BYTES)..].copy_from_slice(&rom[..rom.len().min(ROM_BYTES)]);
        let mut hw = Self {
            pins,
            rom: r,
            ram: vec![0; RAM_BYTES].into_boxed_slice(),
            fcu: crate::rx210_fcu::Fcu::new(),
            io: vec![0; IO_BYTES].into_boxed_slice(),
            io2: vec![0; IO2_BYTES].into_boxed_slice(),
            icu: Icu::new(),
            // CMCOR resets to FFFFh (25.2.5).
            cmt: [Cmt { cor: 0xffff, ..Cmt::default() }; 4],
            sci: Sci::new(),
            adc: Adc::new(),
            mtu: crate::rx210_mtu::Mtu::new(),
            pdr: [0; PORTS],
            podr: [0; PORTS],
            pmr: [0; PORTS],
            driven: [0; PORTS],
            cycle: 0,
            base_cycle: 0,
            base_ns: 0,
            iclk_hz: LOCO_HZ,
            tx: VecDeque::new(),
            pc: 0,
            unmodelled: Vec::new(),
            dflash_reads: 0,
            seen: vec![0; (IO_BYTES + IO2_BYTES) / 64].into_boxed_slice(),
            dirty: true,
        };
        hw.reset_registers();
        hw
    }
    /// The chip comes out of reset at guest `ns` (RES# released, or power
    /// applied): every register back to its reset value, the clock back to
    /// LOCO, every pin an input again. ROM and E2 DataFlash keep their
    /// contents (they are flash); RAM is left as it was, which the program
    /// cannot tell from the undefined contents a power-on gives it.
    fn reset_at(&mut self, ns: u64) {
        self.io.fill(0);
        self.io2.fill(0);
        self.icu = Icu::new();
        self.cmt = [Cmt { cor: 0xffff, ..Cmt::default() }; 4];
        self.sci = Sci::new();
        self.adc = Adc::new();
        self.mtu = crate::rx210_mtu::Mtu::new();
        self.fcu.reset();
        self.pdr = [0; PORTS];
        self.podr = [0; PORTS];
        self.pmr = [0; PORTS];
        for port in 0..PORTS {
            let was = core::mem::take(&mut self.driven[port]);
            if was != 0 {
                self.pins.output(port, 0, was, ns);
            }
        }
        self.cycle = 0;
        self.base_cycle = 0;
        self.base_ns = ns;
        self.iclk_hz = LOCO_HZ;
        self.dirty = true;
        self.reset_registers();
    }
    fn reset_registers(&mut self) {
        // Section 9: after reset SCKCR is all zero (every clock x1) and
        // SCKCR3 selects LOCO.
        self.io[(SCKCR - IO_BASE) as usize..][..4].fill(0);
        self.io[(SCKCR3 - IO_BASE) as usize..][..2].fill(0);
        self.io[(HOCOCR2 - IO_BASE) as usize] = 0;
    }

    // ---- time ------------------------------------------------------------

    pub fn ns(&self) -> u64 {
        self.ns_at(self.cycle)
    }
    fn ns_at(&self, cycle: u64) -> u64 {
        self.base_ns + ((cycle - self.base_cycle) as u128 * 1_000_000_000 / self.iclk_hz as u128) as u64
    }
    /// The ICLK cycle at or after guest `ns`.
    pub fn cycle_at(&self, ns: u64) -> u64 {
        if ns <= self.base_ns {
            return self.base_cycle;
        }
        self.base_cycle
            + ((ns - self.base_ns) as u128 * self.iclk_hz as u128).div_ceil(1_000_000_000) as u64
    }
    fn reg32(&self, a: u32) -> u32 {
        let o = (a - IO_BASE) as usize;
        u32::from_le_bytes(self.io[o..o + 4].try_into().unwrap())
    }
    fn reg8(&self, a: u32) -> u8 {
        self.io[(a - IO_BASE) as usize]
    }
    /// The clock tree's source after SCKCR3.CKSEL (section 9.2.2): LOCO or
    /// HOCO at HOCOCR2's frequency. The board has no crystal (XTAL/EXTAL
    /// unconnected, service manual 10-1), so main/sub/PLL never run.
    fn source_hz(&self) -> u64 {
        match self.io[(SCKCR3 - IO_BASE + 1) as usize] & 7 {
            1 => [32_000_000, 36_864_000, 40_000_000, 50_000_000]
                [self.reg8(HOCOCR2) as usize & 3],
            _ => LOCO_HZ,
        }
    }
    fn divider(&self, shift: u32) -> u32 {
        1 << (self.reg32(SCKCR) >> shift & 15).min(6)
    }
    pub fn iclk_hz(&self) -> u64 {
        self.iclk_hz
    }
    /// ICLK cycles per PCLKB cycle (PCLKB is never faster than ICLK).
    fn pclkb_ratio(&self) -> u64 {
        (self.divider(8) / self.divider(24)).max(1) as u64
    }
    fn pclkd_ratio(&self) -> u64 {
        (self.divider(0) / self.divider(24)).max(1) as u64
    }
    fn clocks_changed(&mut self) {
        let hz = self.source_hz() / self.divider(24) as u64;
        if hz != self.iclk_hz {
            // Peripherals convert through the old rate first.
            self.sync_all();
            self.base_ns = self.ns();
            self.base_cycle = self.cycle;
            self.iclk_hz = hz;
        }
    }

    // ---- peripherals -----------------------------------------------------

    fn cmt_sync(&mut self, n: usize) {
        let now = self.cycle;
        let ratio = self.pclkb_ratio();
        let c = &mut self.cmt[n];
        if !c.on {
            c.at = now;
            return;
        }
        let per = ratio * [8, 32, 128, 512][c.cr as usize & 3];
        let total = now - c.at + c.rem;
        let counts = total / per;
        c.rem = total % per;
        c.at = now;
        let span = c.cor as u64 + 1;
        let before = c.cnt as u64;
        // Matches happen when CMCNT passes CMCOR; the counter then restarts.
        let reached = before + counts;
        if before <= c.cor as u64 && reached > c.cor as u64 {
            c.cnt = ((reached - before - (c.cor as u64 - before + 1)) % span) as u16;
            if c.cr & 0x40 != 0 {
                self.icu.edge(vector::CMI0 + n as u8);
                self.dirty = true;
            }
        } else {
            c.cnt = reached.min(0xffff) as u16;
        }
    }
    fn cmt_deadline(&self, n: usize) -> Option<u64> {
        let c = &self.cmt[n];
        if !c.on || c.cr & 0x40 == 0 {
            return None;
        }
        let per = self.pclkb_ratio() * [8, 32, 128, 512][c.cr as usize & 3];
        let left = (c.cor as u64 + 1).saturating_sub(c.cnt as u64).max(1);
        Some(c.at + left * per - c.rem.min(left * per - 1))
    }
    /// Bits per frame and the ICLK cycles one bit takes (29.2.9).
    fn sci_byte_cycles(&self) -> u64 {
        let s = &self.sci;
        let n = (s.smr & 3) as u32;
        // Base clock cycles per bit: 64 (ABCS=0, BGDM=0) halved by each.
        let mut base = 64u64;
        if s.semr & 0x10 != 0 {
            base /= 2;
        }
        if s.semr & 0x40 != 0 {
            base /= 2;
        }
        let bit = base / 2 * (1u64 << (2 * n)) * (s.brr as u64 + 1);
        let bits = 1 + if s.smr & 0x40 != 0 { 7 } else { 8 }
            + u64::from(s.smr & 0x20 != 0)
            + if s.smr & 0x08 != 0 { 2 } else { 1 };
        (bit * bits * self.pclkb_ratio()).max(1)
    }
    fn sci_sync(&mut self) {
        let now = self.cycle;
        // Transmit: finish the shifting byte, then load the next from TDR.
        while let Some((b, done)) = self.sci.shifting {
            if done > now {
                break;
            }
            let ns = self.ns_at(done);
            self.tx.push_back((ns, b));
            self.sci.shifting = None;
            if self.sci.tdr_full {
                self.sci_load(done);
            } else {
                self.sci.ssr |= 0x04;
            }
        }
        // Receive: deliver every byte that has arrived.
        while let Some(&(at, b)) = self.sci.rx.front() {
            if self.ns_at(now) < at {
                break;
            }
            self.sci.rx.pop_front();
            if self.sci.scr & 0x10 == 0 {
                continue;
            }
            if self.sci.rdr_full {
                self.sci.ssr |= 0x20;
            } else {
                self.sci.rdr = b;
                self.sci.rdr_full = true;
                if self.sci.scr & 0x40 != 0 {
                    self.icu.edge(vector::RXI1);
                }
            }
        }
        self.sci_levels();
    }
    fn sci_levels(&mut self) {
        let s = &self.sci;
        let eri = s.scr & 0x40 != 0 && s.ssr & 0x38 != 0;
        let tei = s.scr & 0x24 == 0x24 && s.ssr & 0x04 != 0;
        if self.icu.level[vector::ERI1 as usize] != eri || self.icu.level[vector::TEI1 as usize] != tei {
            self.icu.set_level(vector::ERI1, eri);
            self.icu.set_level(vector::TEI1, tei);
            self.dirty = true;
        }
    }
    fn sci_load(&mut self, at: u64) {
        let byte_cycles = self.sci_byte_cycles();
        self.sci.shifting = Some((self.sci.tdr, at + byte_cycles));
        self.sci.tdr_full = false;
        self.sci.ssr &= !0x04;
        if self.sci.scr & 0x80 != 0 {
            self.icu.edge(vector::TXI1);
        }
    }
    fn sci_deadline(&self) -> Option<u64> {
        let rx = self.sci.rx.front().map(|&(ns, _)| self.cycle_at(ns));
        [self.sci.shifting.map(|(_, t)| t), rx].into_iter().flatten().min()
    }
    pub fn sci_receive(&mut self, ns: u64, byte: u8) {
        self.sci.rx.push_back((ns, byte));
    }
    pub fn sci_byte_ns(&self) -> u64 {
        (self.sci_byte_cycles() as u128 * 1_000_000_000 / self.iclk_hz as u128) as u64
    }
    fn adc_sync(&mut self) {
        if self.adc.done_at.is_some_and(|t| t <= self.cycle) {
            self.adc.done_at = None;
            let out = self.outputs();
            for ch in 0..16 {
                if self.adc.ansa & (1 << ch) != 0 {
                    self.adc.data[ch] = self.pins.analog(ch, &out) & 0xfff;
                }
            }
            // Single scan ends: ADST clears and S12ADI0 is raised if ADIE.
            if self.adc.csr & 0x6000 == 0 {
                self.adc.csr &= !0x8000;
            } else {
                self.adc_start();
            }
            if self.adc.csr & 0x1000 != 0 {
                self.icu.edge(vector::S12ADI0);
                self.dirty = true;
            }
        }
    }
    fn adc_start(&mut self) {
        // Roughly 1 us per channel at PCLKD (section 32's conversion time is
        // about 50 ADCLK states); the program waits on the flag or the
        // interrupt, not on the exact figure.
        let channels = self.adc.ansa.count_ones().max(1) as u64;
        self.adc.done_at = Some(self.cycle + channels * 50 * self.pclkd_ratio());
    }
    fn sync_all(&mut self) {
        for n in 0..4 {
            self.cmt_sync(n);
        }
        self.sci_sync();
        self.adc_sync();
        self.mtu_sync();
        self.fcu_sync();
    }
    fn fcu_sync(&mut self) {
        let now = self.ns();
        if self.fcu.sync(now) {
            self.icu.edge(vector::FRDYI);
        }
        self.fcu_levels();
    }
    fn fcu_changed(&mut self) {
        self.fcu_levels();
        self.dirty = true;
    }
    fn fcu_levels(&mut self) {
        let on = self.fcu.fiferr();
        if self.icu.level[vector::FIFERR as usize] != on {
            self.icu.set_level(vector::FIFERR, on);
            self.dirty = true;
        }
    }
    pub fn deadline(&self) -> Option<u64> {
        (0..4)
            .filter_map(|n| self.cmt_deadline(n))
            .chain(self.sci_deadline())
            .chain(self.adc.done_at)
            .chain(self.mtu.deadline().map(|p| p * self.pclkb_ratio()))
            .chain(self.fcu.deadline().map(|ns| self.cycle_at(ns)))
            .min()
    }

    // ---- ports -------------------------------------------------------------

    pub fn outputs(&self) -> [u8; PORTS] {
        self.driven
    }
    /// Latch bits of pins set as general-purpose outputs; the rest read 0.
    fn update_outputs(&mut self, port: usize) {
        let new = self.podr[port] & self.pdr[port] & !self.pmr[port];
        let changed = self.driven[port] ^ new;
        self.driven[port] = new;
        if changed != 0 {
            let ns = self.ns();
            self.pins.output(port, new, changed, ns);
        }
    }
    fn pidr(&mut self, port: usize) -> u8 {
        let out = self.driven;
        let ext = self.pins.level(port, &out);
        let drive = self.pdr[port] & !self.pmr[port];
        (self.podr[port] & drive) | (ext & !drive)
    }
    /// The board changed an input. The MTU's external clock pins see it:
    /// MTCLKA..D on PA4, PA6, PA1, PA3, the only assignment the 64-pin
    /// package offers that the program selects (its PFS writes; the other
    /// MTCLK pin choices are not modelled).
    pub fn input_changed(&mut self) {
        let out = self.driven;
        let pa = self.pins.level(PORT_A, &out);
        let bit = |n: u32| pa >> n & 1 != 0;
        let now = [bit(4), bit(6), bit(1), bit(3)];
        let icu = &mut self.icu;
        self.mtu.clocks(now, &mut |v| icu.edge(v));
        self.dirty = true;
    }
    fn pclk_now(&self) -> u64 {
        self.cycle / self.pclkb_ratio()
    }
    fn mtu_sync(&mut self) {
        let now = self.pclk_now();
        let icu = &mut self.icu;
        self.mtu.sync_all(now, &mut |v| icu.edge(v));
    }

    // ---- register access ---------------------------------------------------

    fn note(&mut self, addr: u32, write: bool, size: u8, value: u32) {
        let i = if addr >= IO2_BASE {
            IO_BYTES + (addr - IO2_BASE) as usize
        } else {
            (addr - IO_BASE) as usize
        };
        let bit = 1u64 << (i % 64);
        if self.seen[i / 64] & bit == 0 && self.unmodelled.len() < 512 {
            self.seen[i / 64] |= bit;
            self.unmodelled.push(Access {
                addr,
                pc: self.pc,
                write,
                size,
                value,
            });
        }
    }
    fn store(&mut self, addr: u32) -> Option<&mut u8> {
        if (IO_BASE..IO_BASE + IO_BYTES as u32).contains(&addr) {
            Some(&mut self.io[(addr - IO_BASE) as usize])
        } else if (IO2_BASE..IO2_BASE + IO2_BYTES as u32).contains(&addr) {
            Some(&mut self.io2[(addr - IO2_BASE) as usize])
        } else {
            None
        }
    }
    /// Whether this file gives `addr` behaviour (rather than storage).
    /// Registers whose only effect the emulator can ignore, so plain storage
    /// is their whole model and logging them would bury the ones that
    /// matter: write protection (PRCR, PWPR), module stop (every module
    /// runs regardless), the oscillator controls and wait timers (the
    /// clock rate comes from SCKCR/SCKCR3/HOCOCR2 alone), operating power
    /// mode, and the pin drive settings - open drain, pull-ups, drive
    /// strength and pin function selection (the board supplies levels).
    /// Also the D/A converter (DADR0/1, DACR, DADPR: the two LED brightness
    /// outputs, which a board may read back from storage), MTU3's output
    /// set-up (the backlight PWM), and FWEPROR, which gates only ROM
    /// programming (not modelled; rx210_fcu.rs).
    fn storage(addr: u32) -> bool {
        matches!(addr,
            0x8_03fe..=0x8_03ff | 0x8_0010..=0x8_001b | 0x8_0028..=0x8_0037
            | 0x8_00a0..=0x8_00a9 | 0x8_c293..=0x8_c295
            | 0x8_c080..=0x8_c0ff | 0x8_c100..=0x8_c1ff
            | 0x8_80c0..=0x8_80c5 | 0x8_8604..=0x8_8607 | 0x8_860a
            | FWEPROR)
    }
    fn modelled(addr: u32) -> bool {
        Self::storage(addr) ||
        matches!(addr,
            SCKCR..=0x8_0023 | SCKCR3..=0x8_0027 | HOCOCR2
            | 0x8_8000..=0x8_801f
            | ICU_IR..=0x8_70ff | ICU_IER..=0x8_721f | ICU_FIR..=0x8_72f1
            | ICU_IPR..=0x8_73ff | ICU_IRQCR..=0x8_7507
            | SCI1..=0x8_a02f
            | ADC..=0x8_907f
            | PORT_PDR..=0x8_c074
            ) || crate::rx210_mtu::Mtu::owns(addr) || crate::rx210_fcu::Fcu::owns(addr)
    }
    fn io_read8(&mut self, addr: u32) -> u8 {
        match addr {
            ICU_IR..=0x8_70ff => self.icu.ir[(addr - ICU_IR) as usize] as u8,
            ICU_IER..=0x8_721f => self.icu.ier[(addr - ICU_IER) as usize],
            ICU_FIR => self.icu.fir as u8,
            0x8_72f1 => (self.icu.fir >> 8) as u8,
            ICU_IPR..=0x8_73ff => self.icu.ipr[(addr - ICU_IPR) as usize],
            ICU_IRQCR..=0x8_7507 => self.icu.irqcr[(addr - ICU_IRQCR) as usize],
            0x8_8000..=0x8_801f => self.cmt_read8(addr),
            SCI1..=0x8_a02f => self.sci_read(addr),
            ADC..=0x8_907f => self.adc_read8(addr),
            PORT_PDR..=0x8_c014 => self.pdr[(addr - PORT_PDR) as usize],
            PORT_PODR..=0x8_c034 => self.podr[(addr - PORT_PODR) as usize],
            PORT_PIDR..=0x8_c054 => self.pidr((addr - PORT_PIDR) as usize),
            PORT_PMR..=0x8_c074 => self.pmr[(addr - PORT_PMR) as usize],
            _ if crate::rx210_mtu::Mtu::owns(addr) => {
                let now = self.pclk_now();
                let icu = &mut self.icu;
                self.mtu.read(addr, now, &mut |v| icu.edge(v))
            }
            _ if crate::rx210_fcu::Fcu::owns(addr) => {
                let now = self.ns();
                self.fcu.read(addr, now)
            }
            _ => {
                if !Self::modelled(addr) {
                    self.note(addr, false, 1, 0);
                }
                self.store(addr).map_or(0, |b| *b)
            }
        }
    }
    fn io_write8(&mut self, addr: u32, v: u8) {
        if let Some(b) = self.store(addr) {
            *b = v;
        }
        match addr {
            SCKCR..=0x8_0023 | SCKCR3..=0x8_0027 | HOCOCR2 => self.clocks_changed(),
            ICU_IR..=0x8_70ff => {
                let i = (addr - ICU_IR) as usize;
                if v & 1 == 0 && !self.icu.level[i] {
                    self.icu.clear(i);
                }
            }
            ICU_IER..=0x8_721f => self.icu.ier[(addr - ICU_IER) as usize] = v,
            ICU_FIR => self.icu.fir = self.icu.fir & 0xff00 | v as u16,
            0x8_72f1 => self.icu.fir = self.icu.fir & 0xff | (v as u16) << 8,
            ICU_IPR..=0x8_73ff => self.icu.ipr[(addr - ICU_IPR) as usize] = v & 15,
            ICU_IRQCR..=0x8_7507 => self.icu.irqcr[(addr - ICU_IRQCR) as usize] = v & 0x0c,
            0x8_8000..=0x8_801f => self.cmt_write8(addr, v),
            SCI1..=0x8_a02f => self.sci_write(addr, v),
            ADC..=0x8_907f => self.adc_write8(addr, v),
            PORT_PDR..=0x8_c014 => {
                let p = (addr - PORT_PDR) as usize;
                self.pdr[p] = v;
                self.update_outputs(p);
            }
            PORT_PODR..=0x8_c034 => {
                let p = (addr - PORT_PODR) as usize;
                self.podr[p] = v;
                self.update_outputs(p);
            }
            PORT_PMR..=0x8_c074 => {
                let p = (addr - PORT_PMR) as usize;
                self.pmr[p] = v;
                self.update_outputs(p);
            }
            _ if crate::rx210_mtu::Mtu::owns(addr) => {
                let now = self.pclk_now();
                let icu = &mut self.icu;
                self.mtu.write(addr, v, now, &mut |x| icu.edge(x));
            }
            _ if crate::rx210_fcu::Fcu::owns(addr) => {
                let now = self.ns();
                self.fcu.write8(addr, v, now);
                self.fcu_levels();
            }
            _ => {
                if !Self::modelled(addr) {
                    self.note(addr, true, 1, v as u32);
                }
            }
        }
        self.dirty = true;
    }
    fn cmt_read8(&mut self, addr: u32) -> u8 {
        let (n, off) = match addr - CMT_BASE {
            o @ 0x02..=0x07 => (0, o - 2),
            o @ 0x08..=0x0d => (1, o - 8),
            o @ 0x12..=0x17 => (2, o - 0x12),
            o @ 0x18..=0x1d => (3, o - 0x18),
            0x00 => return self.cmt[0].on as u8 | (self.cmt[1].on as u8) << 1,
            0x10 => return self.cmt[2].on as u8 | (self.cmt[3].on as u8) << 1,
            _ => return 0,
        };
        self.cmt_sync(n);
        let c = &self.cmt[n];
        let w = [c.cr | 0x80, c.cnt, c.cor][off as usize / 2];
        (w >> (8 * (off & 1))) as u8
    }
    fn cmt_write8(&mut self, addr: u32, v: u8) {
        let (n, off) = match addr - CMT_BASE {
            o @ 0x02..=0x07 => (0, o - 2),
            o @ 0x08..=0x0d => (1, o - 8),
            o @ 0x12..=0x17 => (2, o - 0x12),
            o @ 0x18..=0x1d => (3, o - 0x18),
            o @ (0x00 | 0x10) => {
                let first = if o == 0 { 0 } else { 2 };
                for k in 0..2 {
                    self.cmt_sync(first + k);
                    self.cmt[first + k].on = v >> k & 1 != 0;
                    self.cmt[first + k].at = self.cycle;
                }
                return;
            }
            _ => return,
        };
        self.cmt_sync(n);
        let c = &mut self.cmt[n];
        let sh = 8 * (off & 1);
        let w = match off / 2 {
            0 => &mut c.cr,
            1 => &mut c.cnt,
            _ => &mut c.cor,
        };
        *w = *w & !(0xff << sh) | (v as u16) << sh;
        c.cr &= 0x43;
    }
    fn sci_read(&mut self, addr: u32) -> u8 {
        self.sci_sync();
        match addr - SCI1 {
            0 => self.sci.smr,
            1 => self.sci.brr,
            2 => self.sci.scr,
            3 => self.sci.tdr,
            4 => self.sci.ssr | 0xc0,
            5 => {
                self.sci.rdr_full = false;
                self.sci.rdr
            }
            7 => self.sci.semr,
            o => self.sci.other[o as usize],
        }
    }
    fn sci_write(&mut self, addr: u32, v: u8) {
        self.sci_sync();
        match addr - SCI1 {
            0 => self.sci.smr = v,
            1 => self.sci.brr = v,
            2 => {
                let old = self.sci.scr;
                self.sci.scr = v;
                if v & 0x20 == 0 {
                    self.sci.ssr |= 0x04;
                }
                // Setting TE and TIE together (or TE with TIE already set)
                // raises TXI for the empty TDR (29.11.2).
                if v & 0xa0 == 0xa0 && old & 0x20 == 0 && !self.sci.tdr_full {
                    self.icu.edge(vector::TXI1);
                }
                if v & 0x80 == 0 {
                    self.icu.held[vector::TXI1 as usize] = false;
                }
                if v & 0x40 == 0 {
                    self.icu.held[vector::RXI1 as usize] = false;
                }
            }
            3 => {
                self.sci.tdr = v;
                if self.sci.scr & 0x20 != 0 {
                    self.sci.tdr_full = true;
                    self.sci.ssr &= !0x04;
                    if self.sci.shifting.is_none() {
                        let now = self.cycle;
                        self.sci_load(now);
                    }
                }
            }
            4 => {
                // Error flags clear by writing 0; TEND and MPB are read-only.
                self.sci.ssr = self.sci.ssr & (v | 0xc7) & 0x3f | v & 1;
            }
            7 => self.sci.semr = v,
            o => self.sci.other[o as usize] = v,
        }
        self.sci_levels();
    }
    fn adc_read8(&mut self, addr: u32) -> u8 {
        self.adc_sync();
        let o = (addr - ADC) as usize;
        let w = match o & !1 {
            0x00 => self.adc.csr,
            0x04 => self.adc.ansa,
            0x0e => self.adc.cer,
            0x20..=0x3e => self.adc.data[(o - 0x20) / 2],
            _ => return self.adc.other[o],
        };
        (w >> (8 * (o & 1))) as u8
    }
    fn adc_write8(&mut self, addr: u32, v: u8) {
        self.adc_sync();
        let o = (addr - ADC) as usize;
        let sh = 8 * (o & 1);
        let w = match o & !1 {
            0x00 => &mut self.adc.csr,
            0x04 => &mut self.adc.ansa,
            0x0e => &mut self.adc.cer,
            0x20..=0x3e => return,
            _ => {
                self.adc.other[o] = v;
                return;
            }
        };
        let old = *w;
        *w = *w & !(0xff << sh) | (v as u16) << sh;
        if o & !1 == 0 {
            let csr = self.adc.csr;
            if csr & 0x8000 != 0 && old & 0x8000 == 0 {
                self.adc_start();
            } else if csr & 0x8000 == 0 {
                self.adc.done_at = None;
            }
        }
    }
}

impl<P: Pins> Hw<P> {
    /// How the program has configured the chip, for the probe and for test
    /// failure messages: pin functions, port directions, enabled interrupts
    /// and their levels, and the timer, serial and ADC set-up.
    pub fn describe(&self) -> std::string::String {
        use std::fmt::Write;
        let mut o = std::string::String::new();
        let names = "0123456789ABCDEF?HJKL";
        for p in 0..PORTS {
            let pfs: Vec<_> = (0..8)
                .filter_map(|b| {
                    let v = self.io[(0x8_c140 + 8 * p as u32 + b - IO_BASE) as usize];
                    (v != 0).then(|| std::format!("{b}:{v:#x}"))
                })
                .collect();
            if self.pdr[p] | self.pmr[p] | self.podr[p] != 0 || !pfs.is_empty() {
                let _ = writeln!(
                    o,
                    "P{} pdr {:08b} pmr {:08b} podr {:08b} pcr {:08b} pfs {:?}",
                    &names[p..p + 1],
                    self.pdr[p],
                    self.pmr[p],
                    self.podr[p],
                    self.io[(0x8_c0c0 + p as u32 - IO_BASE) as usize],
                    pfs
                );
            }
        }
        for v in 16..256usize {
            if self.icu.ier[v / 8] & (1 << (v % 8)) != 0 {
                let ipr = ipr_of(v as u8).map_or(0, |i| self.icu.ipr[i as usize]);
                let _ = writeln!(o, "vector {v} enabled, level {ipr}, ir {}", self.icu.ir[v] as u8);
            }
        }
        let _ = writeln!(o, "irqcr {:x?} fir {:#x}", self.icu.irqcr, self.icu.fir);
        for (n, c) in self.cmt.iter().enumerate() {
            if c.on || c.cr != 0 {
                let _ = writeln!(o, "CMT{n} on {} cr {:#x} cor {}", c.on, c.cr, c.cor);
            }
        }
        let _ = writeln!(o, "{}", self.mtu.describe());
        let s = &self.sci;
        let _ = writeln!(
            o,
            "SCI1 smr {:#x} brr {} scr {:#x} semr {:#x} byte {} ns",
            s.smr,
            s.brr,
            s.scr,
            s.semr,
            self.sci_byte_ns()
        );
        let _ = writeln!(o, "ADC csr {:#x} ansa {:#x} cer {:#x}", self.adc.csr, self.adc.ansa, self.adc.cer);
        o
    }
}

impl<P: Pins> Bus for Hw<P> {
    const LITTLE_ENDIAN: bool = true;
    fn read8(&mut self, addr: u32) -> u8 {
        match addr {
            0..0x3000 => self.ram[addr as usize],
            ROM_BASE.. => self.rom[(addr - ROM_BASE) as usize],
            DFLASH_BASE..0x0010_2000 => {
                self.dflash_reads += 1;
                let now = self.ns();
                let v = self.fcu.read_data((addr - DFLASH_BASE) as usize, now);
                self.fcu_levels();
                v
            }
            FCU_RAM..FCU_RAM_END => self.fcu.ram_read((addr - FCU_RAM) as usize),
            // Renesas's FCU firmware, which the program copies to FCU RAM;
            // the model behaves as the FCU directly and needs none of it.
            FCU_FIRMWARE..FCU_FIRMWARE_END => 0xff,
            IO_BASE..0x0010_0000 | IO2_BASE..0x0080_0000 => {
                let v = self.io_read8(addr);
                // A read can complete a peripheral's pending work (a byte
                // arriving, a scan ending) and so raise a request.
                if core::mem::take(&mut self.icu.changed) {
                    self.dirty = true;
                }
                v
            }
            _ => {
                self.note_bad(addr, false);
                0
            }
        }
    }
    fn write8(&mut self, addr: u32, value: u8) {
        match addr {
            0..0x3000 => self.ram[addr as usize] = value,
            IO_BASE..0x0010_0000 | IO2_BASE..0x0080_0000 => self.io_write8(addr, value),
            DFLASH_BASE..0x0010_2000 => {
                let now = self.ns();
                self.fcu.write_data8((addr - DFLASH_BASE) as usize, value, now);
                self.fcu_changed();
            }
            FCU_RAM..FCU_RAM_END => self.fcu.ram_write((addr - FCU_RAM) as usize, value),
            // ROM changes only through FCU commands at its P/E addresses
            // (00FF 0000h..), which are not modelled.
            _ => self.note_bad(addr, true),
        }
    }
    fn peek8(&self, addr: u32) -> Option<u8> {
        match addr {
            0..0x3000 => Some(self.ram[addr as usize]),
            ROM_BASE.. => Some(self.rom[(addr - ROM_BASE) as usize]),
            _ => None,
        }
    }
    fn read16(&mut self, addr: u32) -> u16 {
        u16::from_le_bytes([self.read8(addr), self.read8(addr.wrapping_add(1))])
    }
    fn write16(&mut self, addr: u32, value: u16) {
        // The FCU tells a word write from two byte writes: its keyed
        // registers take only words, and in the data area a word is a
        // data cycle where a byte is a command (41.6.4).
        let now = self.ns();
        if (DFLASH_BASE..0x0010_2000).contains(&addr) {
            self.fcu.write_data16((addr - DFLASH_BASE) as usize, value, now);
            return self.fcu_changed();
        }
        if crate::rx210_fcu::Fcu::owns(addr) {
            self.fcu.write16(addr, value, now);
            return self.fcu_changed();
        }
        // Byte lanes in address order: a register pair written as one
        // halfword sees its low byte first, as two byte writes would.
        let [lo, hi] = value.to_le_bytes();
        self.write8(addr, lo);
        self.write8(addr.wrapping_add(1), hi);
    }
}
impl<P: Pins> Hw<P> {
    fn note_bad(&mut self, addr: u32, write: bool) {
        if self.unmodelled.len() < 512 {
            self.unmodelled.push(Access {
                addr,
                pc: self.pc,
                write,
                size: 0,
                value: 0,
            });
        }
    }
}

/// The chip: CPU plus `Hw`.
pub struct Mcu<P: Pins> {
    pub cpu: Box<Cpu<1024>>,
    pub hw: Hw<P>,
    pub fault: Option<rx::Fault>,
}
impl<P: Pins> Mcu<P> {
    /// `rom` is the program as it sits at the top of the address space
    /// (its last byte at FFFF FFFFh); shorter images are padded erased below.
    pub fn new(pins: P, rom: &[u8]) -> Self {
        let mut m = Self {
            cpu: Box::new(Cpu::with_core(Core::RX210)),
            hw: Hw::new(pins, rom),
            fault: None,
        };
        m.cpu.code_ranges([
            CodeRange {
                start: ROM_BASE,
                end: u32::MAX,
            },
            CodeRange {
                start: 0,
                end: RAM_BYTES as u32 - 1,
            },
            CodeRange::EMPTY,
            CodeRange::EMPTY,
        ]);
        m.cpu.reset(&mut m.hw);
        m
    }
    /// Out of reset at guest `ns`: registers as `Hw::reset_at` leaves
    /// them, the CPU fetching the reset vector again. Bytes already sent
    /// stay in `hw.tx`.
    pub fn restart(&mut self, ns: u64) {
        self.hw.reset_at(ns);
        self.fault = None;
        self.cpu.reset(&mut self.hw);
    }
    /// E2 DataFlash contents, as the program reads them.
    pub fn data_flash(&self) -> &[u8] {
        &self.hw.fcu.data
    }
    /// Replace the E2 DataFlash contents (a saved image, say).
    pub fn load_data_flash(&mut self, image: &[u8]) {
        let n = image.len().min(DFLASH_BYTES);
        self.hw.fcu.data[..n].copy_from_slice(&image[..n]);
    }
    /// Run until guest `ns`. Bytes on TXD1 appear in `hw.tx`.
    ///
    /// Peripherals are brought up to date only at their next deadline, so
    /// the deadline is recomputed whenever anything could have moved it:
    /// every register write and every interrupt sets `dirty`. Waiting skips
    /// straight to the deadline.
    pub fn run_until(&mut self, ns: u64) {
        if self.fault.is_some() {
            return;
        }
        let mut stop = 0;
        // `ns` as a cycle, recomputed only when the clock base moves (a
        // clock switch or a reset): the u128 division it takes cost about
        // a fifth of this loop's time when it was done every instruction.
        let (mut base, mut target) = ((u64::MAX, 0, 0), 0);
        loop {
            let now = (self.hw.base_ns, self.hw.base_cycle, self.hw.iclk_hz);
            if now != base {
                (base, target) = (now, self.hw.cycle_at(ns));
            }
            if self.hw.cycle >= target {
                break;
            }
            if self.hw.dirty {
                self.hw.dirty = false;
                let best = self.hw.icu.best(self.cpu.core().max_level);
                self.cpu.interrupt(best);
                stop = self.hw.deadline().map_or(target, |d| d.min(target));
            }
            if self.hw.cycle >= stop {
                self.hw.sync_all();
                self.hw.dirty = true;
                continue;
            }
            self.hw.pc = self.cpu.pc;
            match self.cpu.step(&mut self.hw) {
                Ok(step) => {
                    self.hw.cycle += step.cycles as u64;
                    match step.event {
                        Event::Interrupt(irq) => {
                            self.hw.icu.accept(irq.vector);
                            self.hw.dirty = true;
                        }
                        Event::Waiting if !self.hw.dirty => {
                            self.hw.cycle = self.hw.cycle.max(stop);
                        }
                        _ => {}
                    }
                }
                Err(f) => {
                    self.fault = Some(f);
                    return;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    //! Invented programs and register sequences; nothing from a firmware.
    use super::*;

    /// A ROM whose reset vector points at `code`, placed at its start.
    fn rom(code: &[u8], isr: &[u8]) -> Vec<u8> {
        let mut r = vec![0xff; ROM_BYTES];
        r[..code.len()].copy_from_slice(code);
        r[0x100..0x100 + isr.len()].copy_from_slice(isr);
        r[ROM_BYTES - 4..].copy_from_slice(&ROM_BASE.to_le_bytes());
        r
    }
    /// mov.l #value,r1; mov.l #addr,r2; mov.b r1,[r2]
    fn store(addr: u32, value: u8) -> Vec<u8> {
        let mut v = vec![0xfb, 0x12];
        v.extend((value as u32).to_le_bytes());
        v.extend([0xfb, 0x22]);
        v.extend(addr.to_le_bytes());
        v.extend([0xc3, 0x21]);
        v
    }

    #[test]
    fn a_cmt_interrupt_wakes_wait_once_per_period() {
        // CMT0: PCLK/8, CMCOR 99, CMIE; ICU IEN28 and IPR004 = 1; start;
        // then WAIT forever. The ISR counts in RAM at 0x1000.
        let mut code = Vec::new();
        for (a, v) in [
            (0x8_8002, 0x40),
            (0x8_8006, 99),
            (0x8_8007, 0),
            (0x8_7203, 0x10),
            (0x8_7304, 1),
            (0x8_8000, 1),
        ] {
            code.extend(store(a, v));
        }
        code.extend([0x7f, 0x96, 0x2e, 0xfe]); // wait; bra.b -2
        // mov.l #0x1000,r3; mov.l [r3],r4; add #1,r4; mov.l r4,[r3]; rte
        let isr = [
            0xfb, 0x32, 0x00, 0x10, 0, 0, 0xec, 0x34, 0x62, 0x14, 0xe3, 0x34, 0x7f, 0x95,
        ];
        let mut m = Mcu::new(Floating, &rom(&code, &isr));
        m.cpu.intb = 0x2000;
        m.hw.write32(0x2000 + 28 * 4, ROM_BASE + 0x100);
        m.cpu.set_isp(0x2f00);
        m.cpu.set_psw(rx::psw::I);
        // LOCO (125 kHz) after reset: 800 cycles = 6.4 ms per match, the
        // first counted from the start a few instructions in.
        m.run_until(64_500_000);
        assert_eq!(m.fault, None);
        assert_eq!(m.hw.read32(0x1000), 10);
        // Waiting skips straight to each match instead of stepping.
        assert!(m.cpu.retired < 200, "{} instructions", m.cpu.retired);
    }

    /// Out of reset again: the clock back to LOCO, time continuing from
    /// the release, the program from its reset vector, data flash kept.
    #[test]
    fn a_restart_runs_the_program_again_from_reset() {
        let mut code = store(0x10, 0x5a);
        code.extend([0x2e, 0x00]); // bra .
        let mut m = Mcu::new(Floating, &rom(&code, &[]));
        m.hw.fcu.data[3] = 0x12;
        m.hw.write8(HOCOCR2, 3);
        m.hw.write16(SCKCR3, 1 << 8);
        m.run_until(1_000_000);
        assert_eq!(m.hw.ram[0x10], 0x5a);
        m.hw.ram[0x10] = 0;
        m.restart(5_000_000);
        assert_eq!(m.hw.iclk_hz(), LOCO_HZ);
        assert_eq!(m.cpu.pc, ROM_BASE);
        assert_eq!(m.hw.ns(), 5_000_000);
        m.run_until(6_000_000);
        assert_eq!(m.hw.ram[0x10], 0x5a);
        assert_eq!(m.data_flash()[3], 0x12);
    }

    #[test]
    fn hoco_and_sckcr_set_the_instruction_clock() {
        let mut m = Mcu::new(Floating, &rom(&[0x2e, 0x00], &[]));
        assert_eq!(m.hw.iclk_hz(), 125_000);
        // HOCO at 50 MHz (HCFRQ = 3), ICLK = HOCO/2, then CKSEL = HOCO.
        m.hw.write8(HOCOCR2, 3);
        m.hw.write32(SCKCR, 1 << 24);
        m.hw.write16(SCKCR3, 1 << 8);
        assert_eq!(m.hw.iclk_hz(), 25_000_000);
        // Time stays continuous across the switch.
        m.run_until(1_000);
        assert!((1_000..1_100).contains(&m.hw.ns()));
    }

    #[test]
    fn sci1_sends_and_receives_at_its_baud_rate() {
        let mut m = Mcu::new(Floating, &rom(&[0x2e, 0x00], &[]));
        let hw = &mut m.hw;
        // 8N1, BRR 0 at LOCO with ABCS: 125 kHz / 16 = 7812.5 bit/s,
        // 1280 us per ten-bit frame.
        hw.write8(SCI1 + 7, 0x10);
        hw.write8(SCI1 + 1, 0);
        hw.write8(SCI1 + 2, 0x70); // RIE, TE, RE
        hw.write8(0x8_721b, 1 << 3); // IEN219 (RXI1)
        assert_eq!(hw.sci_byte_ns(), 1_280_000);
        hw.write8(SCI1 + 3, 0x5a);
        assert_eq!(hw.read8(SCI1 + 4) & 0x04, 0, "TEND clear while sending");
        hw.cycle = hw.cycle_at(1_280_000);
        assert_ne!(hw.read8(SCI1 + 4) & 0x04, 0);
        assert_eq!(hw.tx.pop_front(), Some((1_280_000, 0x5a)));
        // A byte from Main lands in RDR and requests RXI1 at its stop bit.
        hw.sci_receive(2_000_000, 0xa5);
        hw.cycle = hw.cycle_at(1_990_000);
        hw.read8(SCI1 + 4);
        assert!(!hw.icu.ir[vector::RXI1 as usize]);
        hw.cycle = hw.cycle_at(2_000_000);
        hw.read8(SCI1 + 4);
        assert!(hw.icu.ir[vector::RXI1 as usize]);
        assert_eq!(hw.read8(SCI1 + 5), 0xa5);
        // A second byte before RDR is read overruns (ORER) and raises ERI1.
        hw.sci_receive(3_000_000, 1);
        hw.sci_receive(3_000_001, 2);
        hw.cycle = hw.cycle_at(3_000_001);
        assert_ne!(hw.read8(SCI1 + 4) & 0x20, 0);
        assert!(hw.icu.level[vector::ERI1 as usize]);
        hw.write8(SCI1 + 4, 0);
        assert!(!hw.icu.level[vector::ERI1 as usize]);
    }

    #[test]
    fn edge_requests_hold_one_more_while_ir_is_set() {
        let mut icu = Icu::new();
        icu.ier[28 / 8] = 1 << (28 % 8);
        icu.ipr[4] = 2;
        icu.edge(28);
        icu.edge(28);
        icu.edge(28);
        assert_eq!(icu.best(15).map(|i| (i.vector, i.level)), Some((28, 2)));
        icu.accept(28);
        assert!(icu.ir[28], "the held request re-raises IR");
        icu.accept(28);
        assert!(!icu.ir[28], "only one was held");
        // Equal levels: the lower vector wins; a higher level beats both.
        icu.ier[29 / 8] |= 1 << (29 % 8);
        icu.ier[30 / 8] |= 1 << (30 % 8);
        icu.ipr[5] = 2;
        icu.ipr[6] = 3;
        icu.edge(29);
        icu.edge(28);
        assert_eq!(icu.best(15).unwrap().vector, 28);
        icu.edge(30);
        assert_eq!(icu.best(15).unwrap().vector, 30);
    }

    #[test]
    fn ports_read_their_own_outputs_and_the_board_elsewhere() {
        struct Half;
        impl Pins for Half {
            fn level(&mut self, _: usize, _: &[u8; PORTS]) -> u8 {
                0x0f
            }
            fn analog(&mut self, ch: usize, out: &[u8; PORTS]) -> u16 {
                ch as u16 * 100 + out[PORT_C] as u16
            }
        }
        let mut m = Mcu::new(Half, &rom(&[0x2e, 0x00], &[]));
        let hw = &mut m.hw;
        hw.write8(PORT_PDR + PORT_C as u32, 0xf0);
        hw.write8(PORT_PODR + PORT_C as u32, 0xa5);
        assert_eq!(hw.read8(PORT_PIDR + PORT_C as u32), 0xaf);
        // The ADC samples AN000..AN002 with the outputs then driven.
        hw.write16(ADC + 4, 0b111);
        hw.write16(ADC, 0x8000 | 0x1000);
        hw.cycle += 1000;
        assert_eq!(hw.read16(ADC) & 0x8000, 0, "single scan finished");
        assert_eq!(hw.read16(ADC + 0x20 + 2 * 2), 200 + 0xa0);
        assert!(hw.icu.ir[vector::S12ADI0 as usize]);
    }
}
