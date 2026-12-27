//! The RZ/A1H ports, and the INTC's IRQ0-7 pin front end.
//!
//! Ported from icom-emu hw/rza1/gpio.c. Milestone 1 needed only storage
//! with PM reset to 0xffff (base.dat configures the SPI flash pins on port
//! 9 by read-modify-write); the main image needs the rest:
//!
//! - P, PM and PMC hold the output latch, direction and mode. PPR reads the
//!   pin levels the board drives (`set_pin`), not the latch: icom-emu has
//!   always answered PPR that way and the firmware reads its keys, ready
//!   lines and detectors there.
//! - PSR, PMSR and PMCSR are masked writes: the high half enables bits, the
//!   low half is their new value. icom-emu first read them as "low half
//!   sets, high half clears", which turned the firmware's "drive bit n
//!   high" (E = D = 1 << n) into a no-op; corrected 23 Sep 2026. Read back,
//!   they show the register they write. PNOT inverts P.
//! - Pins after reset read 0 unless the board lists them as pulled high
//!   (`set_idle_high`). 0 is wrong for any pin with a pull-up the firmware
//!   checks - a power-good detector, a ready line, an active-low key - so
//!   each radio lists its own; the SoC cannot know them.
//! - What a pin drives is reported as changes (`pop_change`), lowest bit
//!   first within one write, so board logic clocked from the port sees
//!   data before clock when one write moves both (the IC-7300's 74AHC595
//!   band-switch chain on port 2, fed by DMA into PSR2). A pin PM leaves
//!   as an input is released and reads high, as an open-drain line with a
//!   pull-up does: firmware that bit-bangs a bus that way switches PM.
//! - Clock pins: a free-running external clock as a square wave computed
//!   from guest time when PPR is read. The IC-7300's SSIF bring-up
//!   (FUN_200605fc) counts ten edges on each word-select pin (P2_9 and
//!   P3_5, the FPGA's 96 kHz frame clock) within 1 ms before it starts its
//!   audio; a timer toggling a pin at 192 kHz would be a wake-up per edge
//!   for something only read.
//!
//! PFC, PFCE, PFCAE, SNCR, PIBC, PBDC and PIPC are storage, but `pin_mode`
//! reads PMC, PFC, PFCE, PFCAE, PIPC and PM together as Table 54.3 and
//! Table 54.6 do, for a board that must know which function owns a pin
//! (the IC-9700's SUB link, whose P5_3 switches between port and TxD3).
//!
//! `ExtIrq` is the IRQ0-7 front end (ICR0, ICR1, IRQRR at 0xFCFEF800, not
//! the INTC base the Renesas sample headers give: the IC-7300's own PWRK
//! set-up uses these pointers). ICR1 has two sense bits per line (00 low
//! level, 01 falling, 10 rising, 11 both); a matching edge latches IRQRR
//! bit n, a low level holds it set even across a clearing write, and GIC
//! line 32 + n follows the flag as a level (the firmware leaves those
//! IDs level in GICD_ICFGR). The IC-7300's power key is IRQ7 (GIC 39,
//! falling edge, on press) and its CI-V busy line IRQ3 (GIC 35). Low-level
//! sense came from the IC-7610, which parks in software standby with its
//! key's IRQ5 armed that way; the key could be held before the line was
//! armed, so no edge ever came. `standby_wake` says whether any flag is
//! set: a pending IRQn ends software standby whether or not the GIC has
//! the line enabled.

use crate::map;
use hv_core::mmio::{Ctx, Device, Io};

pub const PORTS: usize = 12;

const P: u32 = 0x000;
const PSR: u32 = 0x100;
const PPR: u32 = 0x200;
pub const PM: u32 = 0x300;
/// The PM bits each port implements (manual 54.3, "PMn": PM1 and PM9
/// bits 7-0, PM5 bits 10-0, the rest 15-0); the others stay at their
/// reset 1. The IC-9700's census at the SD hook's hand-over (15 Dec 2026)
/// reads PM5 0xFF16 and PM9 0xFFFC after stock wrote 0x0716 and 0x00FC.
const PM_BITS: [u16; 12] = [0xffff, 0x00ff, 0xffff, 0xffff, 0xffff, 0x07ff, 0xffff, 0xffff, 0xffff, 0x00ff, 0xffff, 0xffff];
const PMC: u32 = 0x400;
const PNOT: u32 = 0x700;
const PMSR: u32 = 0x800;
const PMCSR: u32 = 0x900;

const PFC: u32 = 0x500;
const PFCE: u32 = 0x600;
const PFCAE: u32 = 0xa00;
const PIPC: u32 = 0x4200;

/// Who owns a pin, by PMC, PFC/PFCE/PFCAE, PIPC and PM (R01UH0403 54.2.1,
/// Tables 54.3 and 54.6).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PinMode {
    /// Port mode: the P latch drives it if `output` (PM 0).
    Port { output: bool },
    /// Alternative function `n` (1..=8: PFCAE, PFCE, PFC as a binary
    /// number, plus one). `direct`: PIPC 1, the function sets direction;
    /// otherwise PM does and `output` is PM 0.
    Alt { n: u8, direct: bool, output: bool },
}

/// One pin's new level, as `pop_change` reports it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct PinChange {
    pub port: u8,
    pub bit: u8,
    pub high: bool,
}

const QUEUE: usize = 64;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Gpio {
    p: [u16; PORTS],
    pm: [u16; PORTS],
    pmc: [u16; PORTS],
    /// External levels on the pins (PPR), from `set_pin` and the idle list.
    pin_level: [u16; PORTS],
    idle_high: [u16; PORTS],
    clock_mask: [u16; PORTS],
    clock_hz: u64,
    /// The level last reported on each pin.
    out_level: [u16; PORTS],
    queue: [PinChange; QUEUE],
    head: usize,
    len: usize,
    /// Changes lost because nobody drained the queue.
    pub dropped: u32,
    /// Everything else in the block, by offset.
    storage: [u8; map::GPIO_SIZE as usize],
}

impl Gpio {
    pub fn new() -> Gpio {
        Gpio {
            p: [0; PORTS],
            pm: [0xffff; PORTS],
            pmc: [0; PORTS],
            pin_level: [0; PORTS],
            idle_high: [0; PORTS],
            clock_mask: [0; PORTS],
            clock_hz: 0,
            // Every pin an input, so released: high, and not reported.
            out_level: [0xffff; PORTS],
            queue: [PinChange { port: 0, bit: 0, high: false }; QUEUE],
            head: 0,
            len: 0,
            dropped: 0,
            storage: [0; map::GPIO_SIZE as usize],
        }
    }

    /// The board's pull-ups: pins of `port` in `mask` read high until
    /// driven, and again after `reset`.
    pub fn set_idle_high(&mut self, port: usize, mask: u16) {
        self.idle_high[port] |= mask;
        self.pin_level[port] |= mask;
    }

    /// Pins of `port` in `mask` carry an external clock of `hz`.
    pub fn set_clock_pins(&mut self, port: usize, mask: u16, hz: u32) {
        self.clock_mask[port] |= mask;
        self.clock_hz = hz as u64;
    }

    /// An external driver's level on a pin, as PPR reads it.
    pub fn set_pin(&mut self, port: usize, bit: u32, high: bool) {
        if high {
            self.pin_level[port] |= 1 << bit;
        } else {
            self.pin_level[port] &= !(1 << bit);
        }
    }

    /// The level each pin of `port` drives: the latch where PM says output,
    /// high (released) where it says input.
    pub fn out_level(&self, port: usize) -> u16 {
        self.p[port] | self.pm[port]
    }

    /// Which function owns pin `bit` of `port` (see `PinMode`).
    pub fn pin_mode(&self, port: usize, bit: u32) -> PinMode {
        let output = self.pm[port] & (1 << bit) == 0;
        if self.pmc[port] & (1 << bit) == 0 {
            return PinMode::Port { output };
        }
        let sel = |base: u32| (self.storage16(base + 4 * port as u32) >> bit) & 1;
        let n = (sel(PFCAE) << 2 | sel(PFCE) << 1 | sel(PFC)) as u8 + 1;
        PinMode::Alt { n, direct: sel(PIPC) != 0, output }
    }

    fn storage16(&self, offset: u32) -> u16 {
        let o = offset as usize;
        u16::from_le_bytes([self.storage[o], self.storage[o + 1]])
    }

    /// The oldest pin change not yet taken. The glue drains this after
    /// every access that may have moved a pin.
    pub fn pop_change(&mut self) -> Option<PinChange> {
        if self.len == 0 {
            return None;
        }
        let c = self.queue[self.head];
        self.head = (self.head + 1) % QUEUE;
        self.len -= 1;
        Some(c)
    }

    /// A chip reset: registers to their reset values, pins to the board's
    /// idle levels. Board configuration is kept.
    pub fn reset(&mut self) {
        let (idle, clock, hz) = (self.idle_high, self.clock_mask, self.clock_hz);
        *self = Gpio::new();
        self.idle_high = idle;
        self.pin_level = idle;
        self.clock_mask = clock;
        self.clock_hz = hz;
    }

    fn push(&mut self, c: PinChange) {
        if self.len == QUEUE {
            self.head = (self.head + 1) % QUEUE;
            self.len -= 1;
            self.dropped += 1;
            // This used to be silent: the IC-9700's CPLD serial DAC (port
            // 10, DMA channel 10, `Mode::Paced` because GPIO is not a DMA
            // source) can move a burst longer than 64 edges in one
            // synchronous pass of `Dmac::transfer`, with no access or tick
            // boundary in between for `Board::pins` to drain this queue.
            // The ring wrapped, `dropped` climbed, and nothing read it: the
            // decoder resumed mid-burst and the board's own reference
            // (notes/ic9700-reference/cold-boot-values.md, G9's +67.6 ms
            // row) carried the resulting fragment as an unexplained "2-bit
            // word" for weeks. Whoever reaches this line now has a missing
            // drain to add (`Peers::wants_gpio_drain`), not a counter to
            // read later.
            debug_assert!(false, "gpio: pin-change queue overflow, dropping the oldest entry (dropped={})", self.dropped);
        }
        self.queue[(self.head + self.len) % QUEUE] = c;
        self.len += 1;
    }

    fn report(&mut self, port: usize) {
        let level = self.out_level(port);
        let mut changed = level ^ self.out_level[port];
        self.out_level[port] = level;
        while changed != 0 {
            let bit = changed.trailing_zeros() as u8;
            self.push(PinChange { port: port as u8, bit, high: level & (1 << bit) != 0 });
            changed &= changed - 1;
        }
    }

    /// P, PM and PMC of port `n` after `value` is written to the register
    /// group at `base`. Masked forms: the high half enables, the low half
    /// is the value.
    fn written(&self, base: u32, n: usize, value: u32) -> (u16, u16, u16) {
        let masked = |old: u16| {
            let en = (value >> 16) as u16;
            (old & !en) | (value as u16 & en)
        };
        let (mut p, mut pm, mut pmc) = (self.p[n], self.pm[n], self.pmc[n]);
        let v = value as u16;
        match base {
            P => p = v,
            PSR => p = masked(p),
            PNOT => p ^= v,
            PM => pm = v | !PM_BITS[n],
            PMSR => pm = masked(pm) | !PM_BITS[n],
            PMC => pmc = v,
            PMCSR => pmc = masked(pmc),
            _ => {}
        }
        (p, pm, pmc)
    }

    /// A port register's value, or None for the block's plain storage.
    /// `Device::read` is this for every port register, so the two cannot
    /// differ.
    pub fn fast_read(&self, offset: u32, now: u64) -> Option<u32> {
        Some(match decode(offset)? {
            (P | PSR, n) => self.p[n] as u32,
            (PM | PMSR, n) => self.pm[n] as u32,
            (PMC | PMCSR, n) => self.pmc[n] as u32,
            (PPR, n) => self.ppr(n, now) as u32,
            _ => 0,
        })
    }

    /// A write to one of `port`'s registers that moves no pin outside
    /// `pins`: done, and the pins it moved returned as a mask, instead of
    /// being queued for `pop_change`. The caller then does for each moved
    /// pin, lowest first, what it does for a change it pops, and the result
    /// is the same as `write` and a drain of the queue. None, with nothing
    /// changed, for any other write, or while changes are still queued
    /// (they must be taken first, in order).
    ///
    /// Why: a bit-banged bus is millions of these at boot (the IC-9700's
    /// EEPROM reads), and a queued change costs a push and a pop each.
    pub fn fast_write(&mut self, offset: u32, value: u32, port: usize, pins: u16) -> Option<u16> {
        let (base, n) = decode(offset)?;
        if n != port || self.len != 0 {
            return None;
        }
        if base == PPR {
            return Some(0);
        }
        let (p, pm, pmc) = self.written(base, n, value);
        let changed = (p | pm) ^ self.out_level[n];
        if changed & !pins != 0 {
            return None;
        }
        (self.p[n], self.pm[n], self.pmc[n]) = (p, pm, pmc);
        self.out_level[n] = p | pm;
        Some(changed)
    }

    /// PPR: what the pins read. A pin the port drives itself (port mode, PM
    /// output) reads the level it drives, as silicon's does; every other pin
    /// reads the board. Until 10 Dec 2026 every pin read the board only, so
    /// an output the firmware had set high read 0: the OHS M1 front link
    /// refused to attach on hv because P5_6 (FRES, driven high by the
    /// predecessor) read low, while the real radio read PPR5 = 0x01ff.
    fn ppr(&self, port: usize, now: u64) -> u16 {
        let driven = !self.pm[port] & !self.pmc[port];
        (self.p[port] & driven) | ((self.pin_level[port] | self.clock(port, now)) & !driven)
    }

    fn clock(&self, port: usize, now: u64) -> u16 {
        if self.clock_mask[port] == 0 || self.clock_hz == 0 {
            return 0;
        }
        let half_periods = now as u128 * 2 * self.clock_hz as u128 / 1_000_000_000;
        if half_periods & 1 != 0 { self.clock_mask[port] } else { 0 }
    }
}

/// Which port register an offset is: (group base, port), for the groups
/// with behaviour. Ports outside a group's range are storage.
fn decode(offset: u32) -> Option<(u32, usize)> {
    if offset >= 0x1000 || !offset.is_multiple_of(4) {
        return None;
    }
    let (base, n) = (offset & !0xff, (offset & 0xff) as usize / 4);
    let lo = match base {
        P | PSR | PM | PNOT | PMSR => 1,
        PPR | PMC | PMCSR => 0,
        _ => return None,
    };
    (lo..PORTS).contains(&n).then_some((base, n))
}

impl Default for Gpio {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Gpio {
    fn name(&self) -> &'static str {
        "gpio"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        match self.fast_read(offset, ctx.now_ns) {
            Some(v) => v,
            None => (0..size as usize)
                .filter(|i| offset as usize + i < self.storage.len())
                .fold(0, |v, i| v | (self.storage[offset as usize + i] as u32) << (8 * i)),
        }
    }

    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        let Some((base, n)) = decode(offset) else {
            for i in 0..size as usize {
                if let Some(b) = self.storage.get_mut(offset as usize + i) {
                    *b = (value >> (8 * i)) as u8;
                }
            }
            return;
        };
        if base == PPR {
            return; // read-only
        }
        (self.p[n], self.pm[n], self.pmc[n]) = self.written(base, n, value);
        self.report(n);
    }
}

/// The INTC's IRQ0-7 pin front end (see the module comment).
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct ExtIrq {
    icr0: u16,
    icr1: u16,
    irqrr: u8,
    /// Pin levels, bit n = IRQn, 1 = high (idle).
    pins: u8,
    /// GIC lines as last driven.
    lines: u8,
    dirty: bool,
}

impl ExtIrq {
    pub const fn new() -> ExtIrq {
        ExtIrq { icr0: 0, icr1: 0, irqrr: 0, pins: 0xff, lines: 0, dirty: false }
    }

    fn sense(&self, n: u32) -> u16 {
        (self.icr1 >> (2 * n)) & 3
    }

    /// Low-level lines latch again while their pin is low.
    fn relatch(&mut self) {
        for n in 0..8 {
            if self.sense(n) == 0 && self.pins & (1 << n) == 0 {
                self.irqrr |= 1 << n;
            }
        }
        self.dirty = true;
    }

    /// The board drives pin IRQn.
    pub fn set_pin(&mut self, n: u32, high: bool) {
        let was = self.pins & (1 << n) != 0;
        if high {
            self.pins |= 1 << n;
        } else {
            self.pins &= !(1 << n);
        }
        let edge = match self.sense(n) {
            1 => was && !high,
            2 => !was && high,
            3 => was != high,
            _ => false,
        };
        if edge {
            self.irqrr |= 1 << n;
        }
        self.relatch();
    }

    /// Whether a pending IRQn should end software standby.
    pub fn standby_wake(&self) -> bool {
        self.irqrr != 0
    }
}

impl Default for ExtIrq {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for ExtIrq {
    fn name(&self) -> &'static str {
        "extirq"
    }

    fn read(&mut self, _: &Ctx, offset: u32, _size: u8) -> u32 {
        match offset {
            0 => self.icr0 as u32,
            2 => self.icr1 as u32,
            4 => self.irqrr as u32,
            _ => 0,
        }
    }

    fn write(&mut self, _: &Ctx, offset: u32, _size: u8, value: u32) {
        match offset {
            0 => self.icr0 = value as u16,
            2 => self.icr1 = value as u16,
            // Write 0 to clear a flag; a 1 leaves it.
            4 => self.irqrr &= value as u8,
            _ => return,
        }
        self.relatch();
    }

    fn update(&mut self, _: &Ctx, io: &mut Io) {
        for n in 0..8 {
            let high = self.irqrr & (1 << n) != 0;
            if (self.lines & (1 << n) != 0) != high {
                io.irq.set_level(map::EXT_IRQ0_IRQ + n, high);
                self.lines ^= 1 << n;
            }
        }
        self.dirty = false;
    }

    /// Due at once after anything that may move a line: the pins and
    /// writes carry no time of their own here.
    fn next_event_ns(&self) -> Option<u64> {
        self.dirty.then_some(0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};
    const T: Ctx = Ctx { now_ns: 0 };

    #[test]
    fn pm_resets_to_input() {
        let mut g = Gpio::new();
        // The values base.dat reads in QEMU's trace: PM9 0xffff, PMC9 0.
        assert_eq!(g.read(&T, 0x324, 2), 0xffff);
        assert_eq!(g.read(&T, 0x424, 2), 0);
        g.write(&T, 0x424, 2, 0xfc);
        assert_eq!(g.read(&T, 0x424, 2), 0xfc);
        assert_eq!(g.read(&T, 0x4024, 2), 0, "PIBC9");
        g.write(&T, 0x4024, 2, 0x1234);
        assert_eq!(g.read(&T, 0x4024, 2), 0x1234, "PIBC is storage");
    }

    #[test]
    fn pin_mode_reads_pmc_the_function_selectors_and_pipc() {
        let mut g = Gpio::new();
        assert_eq!(g.pin_mode(5, 3), PinMode::Port { output: false }, "reset: port input");
        g.write(&T, PM + 0x14, 2, 0x0716); // stock E1.50's PM5
        assert_eq!(g.pin_mode(5, 3), PinMode::Port { output: true });
        // Only PMC: the 1st alternative (TXOUT2M on P5_3), not TxD3.
        g.write(&T, PMC + 0x14, 2, 0x0008);
        assert_eq!(g.pin_mode(5, 3), PinMode::Alt { n: 1, direct: false, output: true });
        // Stock's data mode: PMC5, PFCAE5 and PIPC5 bit 3 (0x031f/0x011f/0x031f).
        g.write(&T, PMC + 0x14, 2, 0x031f);
        g.write(&T, PFCAE + 0x14, 2, 0x011f);
        g.write(&T, PFC + 0x14, 2, 0x0300);
        g.write(&T, PIPC + 0x14, 2, 0x031f);
        assert_eq!(g.pin_mode(5, 3), PinMode::Alt { n: 5, direct: true, output: true });
        assert_eq!(g.pin_mode(5, 2), PinMode::Alt { n: 5, direct: true, output: false }, "SCK3: PM5 bit 2 is 1");
        assert_eq!(g.pin_mode(5, 8), PinMode::Alt { n: 6, direct: true, output: false }, "PFCAE and PFC");
        g.write(&T, PFCE + 0x14, 2, 0x0008);
        assert_eq!(g.pin_mode(5, 3), PinMode::Alt { n: 7, direct: true, output: true });
        // PMCSR's masked form moves PMC as well.
        g.write(&T, PMCSR + 0x14, 4, 0x0008_0000);
        assert_eq!(g.pin_mode(5, 3), PinMode::Port { output: true });
    }

    #[test]
    fn masked_set_reset_drives_a_bit_high() {
        let mut g = Gpio::new();
        g.write(&T, PM + 8, 2, 0x0000); // port 2 all outputs
        while g.pop_change().is_some() {}
        // "Drive bit 3 high": enable and data both 1 << 3.
        g.write(&T, PSR + 8, 4, 0x0008_0008);
        assert_eq!(g.read(&T, P + 8, 2), 0x0008);
        g.write(&T, PSR + 8, 4, 0x0009_0001); // bit 0 high, bit 3 low
        assert_eq!(g.read(&T, P + 8, 2), 0x0001);
        assert_eq!(g.read(&T, PSR + 8, 4), 0x0001, "PSR reads back P");
        g.write(&T, PNOT + 8, 2, 0x0003);
        assert_eq!(g.read(&T, P + 8, 2), 0x0002);
        g.write(&T, PMCSR + 8, 4, 0x0300_0100);
        assert_eq!(g.read(&T, PMC + 8, 2), 0x0100);
    }

    #[test]
    fn pin_changes_come_lowest_bit_first() {
        // A shift register on port 2: data on bit 0, clock on bit 1, both
        // moved by one write; the data must be seen first.
        let mut g = Gpio::new();
        g.write(&T, PM + 8, 2, 0xfffc);
        assert_eq!(g.pop_change(), Some(PinChange { port: 2, bit: 0, high: false }));
        assert_eq!(g.pop_change(), Some(PinChange { port: 2, bit: 1, high: false }));
        assert_eq!(g.pop_change(), None);
        g.write(&T, PSR + 8, 4, 0x0003_0003);
        assert_eq!(g.pop_change(), Some(PinChange { port: 2, bit: 0, high: true }));
        assert_eq!(g.pop_change(), Some(PinChange { port: 2, bit: 1, high: true }));
        // Back to input: released, reads high, so no change to report.
        g.write(&T, PM + 8, 2, 0xffff);
        assert_eq!(g.pop_change(), None);
        assert_eq!(g.out_level(2), 0xffff);
    }

    #[test]
    fn ppr_reads_a_driven_output_as_its_latch() {
        let mut g = Gpio::new();
        g.write(&T, PM + 0x14, 2, 0xffbf); // P5_6 an output
        g.write(&T, P + 0x14, 2, 0x0040);
        assert_eq!(g.read(&T, PPR + 0x14, 2) & 0x40, 0x40, "a driven-high output reads high");
        g.write(&T, P + 0x14, 2, 0);
        assert_eq!(g.read(&T, PPR + 0x14, 2) & 0x40, 0, "and low when driven low");
    }

    #[test]
    fn ppr_reads_the_board_not_the_latch() {
        let mut g = Gpio::new();
        g.set_idle_high(1, 1 << 7); // the 7300's PWRK, active low
        assert_eq!(g.read(&T, PPR + 4, 2), 0x80);
        g.set_pin(1, 7, false);
        assert_eq!(g.read(&T, PPR + 4, 2), 0);
        g.reset();
        assert_eq!(g.read(&T, PPR + 4, 2), 0x80, "idle level again after reset");
        // Word-select at 96 kHz on P2_9: ten edges well within 1 ms.
        g.set_clock_pins(2, 1 << 9, 96_000);
        let mut edges = 0;
        let mut last = g.read(&Ctx { now_ns: 0 }, PPR + 8, 2);
        for t in (0..200_000).step_by(1_000) {
            let v = g.read(&Ctx { now_ns: t }, PPR + 8, 2);
            edges += (v != last) as u32;
            last = v;
        }
        assert!(edges >= 10, "{edges} edges in 200 us");
    }

    /// `fast_write` against `write`: random writes to every register group
    /// of every port, each tried on the short path first (as a board does)
    /// on one copy and only through `write` on the other. Every pin change
    /// must come out the same, in the same order, and every register read
    /// the same afterwards.
    #[test]
    fn the_short_path_is_write_and_a_drained_queue() {
        extern crate std;
        use std::vec::Vec;
        let (mut slow, mut fast) = (Gpio::new(), Gpio::new());
        for g in [&mut slow, &mut fast] {
            g.set_idle_high(1, 0x23);
            g.set_clock_pins(2, 1 << 9, 96_000);
        }
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let groups = [P, PSR, PPR, PM, PMC, PNOT, PMSR, PMCSR];
        let (mut short, mut long) = (0, 0);
        for i in 0..200_000u64 {
            let r = rnd();
            // Mostly port 1 and its two low pins, as a bit-banged bus is.
            let port = if r & 3 != 0 { 1 } else { (r >> 2) as usize % PORTS };
            let base = groups[(r >> 8) as usize % groups.len()];
            let bits = if r & 0x30 != 0 { (r >> 16) as u32 & 3 } else { (r >> 16) as u32 & 0xffff };
            let value = if r & 0x40 != 0 { bits << 16 | ((r >> 40) as u32 & bits) } else { bits };
            let offset = base + 4 * port as u32;
            let now = Ctx { now_ns: i * 300 };

            slow.write(&now, offset, 4, value);
            let want: Vec<PinChange> = core::iter::from_fn(|| slow.pop_change()).collect();
            let got: Vec<PinChange> = match fast.fast_write(offset, value, 1, 3) {
                Some(mut m) => {
                    short += 1;
                    let level = fast.out_level(1);
                    let mut v = Vec::new();
                    while m != 0 {
                        let bit = m.trailing_zeros() as u8;
                        v.push(PinChange { port: 1, bit, high: level & (1 << bit) != 0 });
                        m &= m - 1;
                    }
                    v
                }
                None => {
                    long += 1;
                    fast.write(&now, offset, 4, value);
                    core::iter::from_fn(|| fast.pop_change()).collect()
                }
            };
            assert_eq!(got, want, "write {value:#x} to {offset:#x}, step {i}");
            for &b in &groups {
                for n in 0..PORTS as u32 {
                    let o = b + 4 * n;
                    assert_eq!(fast.read(&now, o, 2), slow.read(&now, o, 2), "{o:#x} after step {i}");
                    assert_eq!(fast.fast_read(o, now.now_ns), decode(o).is_some().then_some(slow.read(&now, o, 2)));
                }
            }
        }
        assert!(short > 100_000 && long > 10_000, "both paths exercised: {short} short, {long} long");
        // A change still queued goes first: the short path stands aside.
        fast.write(&T, PM + 4, 2, 0xfffc);
        let before = fast.out_level(1);
        assert_eq!(fast.fast_write(PSR + 4, 0x0003_0003, 1, 3), None);
        assert_eq!(fast.out_level(1), before, "nothing done");
    }

    /// `push`'s overflow branch must not pass unnoticed: see the comment
    /// there. `dropped` is still incremented first (a build without
    /// debug assertions, e.g. a release gate run, still has the counter),
    /// so this only has to prove the debug path raises its voice.
    #[test]
    #[should_panic(expected = "pin-change queue overflow")]
    fn overflow_is_not_silent() {
        let mut g = Gpio::new();
        g.write(&T, PM + 8, 2, 0); // port 2: every pin an output
        while g.pop_change().is_some() {}
        // One pin, toggled on every write and never drained: QUEUE pushes
        // fill the ring exactly; the next one must overflow it.
        for _ in 0..=QUEUE {
            g.write(&T, PNOT + 8, 2, 1);
        }
    }

    fn settle(e: &mut ExtIrq, irqs: &mut Irqs) {
        let mut ram = Ram::new(0, 4);
        if e.next_event_ns().is_some() {
            e.update(&T, &mut Io { irq: irqs, mem: &mut ram });
        }
    }

    #[test]
    fn pwrk_irq7_falling_edge_latches_until_cleared() {
        // pwrk_irq7_config_init: ICR1 IRQ7 sense 01, falling edge.
        let (mut e, mut irqs) = (ExtIrq::new(), Irqs::default());
        e.write(&T, 2, 2, 1 << 14);
        settle(&mut e, &mut irqs);
        e.set_pin(7, false); // pressed
        settle(&mut e, &mut irqs);
        assert!(irqs.high(39));
        assert!(e.standby_wake());
        e.set_pin(7, true); // released: the flag stays
        settle(&mut e, &mut irqs);
        assert!(irqs.high(39));
        e.write(&T, 4, 1, 0x7f); // the ISR clears IRQRR bit 7
        settle(&mut e, &mut irqs);
        assert!(!irqs.high(39));
        e.set_pin(7, true);
        settle(&mut e, &mut irqs);
        assert!(!irqs.high(39), "no edge, no interrupt");
    }

    #[test]
    fn low_level_holds_the_flag_while_the_pin_is_low() {
        // The IC-7610's IRQ5, sense 00, with the key already held.
        let (mut e, mut irqs) = (ExtIrq::new(), Irqs::default());
        e.write(&T, 2, 2, 0x5555 & !(3 << 10));
        e.set_pin(5, false);
        settle(&mut e, &mut irqs);
        assert!(irqs.high(37));
        e.write(&T, 4, 1, !(1u32 << 5));
        settle(&mut e, &mut irqs);
        assert!(irqs.high(37), "cleared with the pin still low: set again");
        e.set_pin(5, true);
        e.write(&T, 4, 1, !(1u32 << 5));
        settle(&mut e, &mut irqs);
        assert!(!irqs.high(37));
    }
}
