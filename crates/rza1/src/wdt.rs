//! WDT, the watchdog timer: the firmware's way of restarting the chip.
//!
//! Ported from icom-emu hw/rza1/wdt.c, added when the SD-card updater's
//! "will automatically restart" did not: the IC-7300 restarts by arming
//! the watchdog and spinning (FUN_20052bd0, notes/firmware-update-history.md
//! in icom-emu): WRCSR = 0x5a5f (RSTE), WTCNT = 0x5afe, WTCSR = 0xa57f
//! (watchdog mode, TME, CKS = /16384). Two counts later the chip resets.
//! No boot touches the WDT otherwise.
//!
//! Registers (manual chapter 12) are written as keyed 16-bit words -
//! 0xa5xx to WTCSR, 0x5axx to WTCNT, 0x5axx to WRCSR to set RSTE and
//! 0xa500 to clear WOVF - and read as bytes. WTCNT counts up at P0 >> CKS;
//! its overflow in watchdog mode sets WOVF and, with RSTE, resets the
//! chip. WRCSR survives that reset (only power-on clears it), so the
//! firmware can see WOVF afterwards; `reset` keeps it.
//!
//! The reset itself is the glue's: `take_reset_request` says when one is
//! due. Interval-timer mode keeps counting and sets IOVF, computed when
//! read; its interrupt is not wired, as in icom-emu, since nothing traced
//! uses it.
//!
//! icom-emu clocked this at 33.33 MHz (the reference board's P0) while
//! OSTM and MTU2 used the IC-7300's 32 MHz; here P0 is one constructor
//! argument like the others. Nothing measures the restart delay closely
//! enough to tell.

use hv_core::mmio::{Ctx, Device, Io};

pub const SIZE: u32 = 6;

const WTCSR: u32 = 0;
const WTCNT: u32 = 2;
const WRCSR: u32 = 4;

const WTCSR_IOVF: u8 = 1 << 7;
const WTCSR_WTIT: u8 = 1 << 6;
const WTCSR_TME: u8 = 1 << 5;
const WRCSR_WOVF: u8 = 1 << 7;
const WRCSR_RSTE: u8 = 1 << 6;

const CKS_SHIFT: [u32; 8] = [0, 6, 7, 8, 9, 10, 12, 14];

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Wdt {
    p0_hz: u64,
    wtcsr: u8,
    wrcsr: u8,
    /// WTCNT when the count last (re)started at `start_ns`.
    start_cnt: u8,
    start_ns: u64,
    /// Interval-mode wraps already flagged since `start_ns`.
    wraps: u64,
    reset_req: bool,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    wovf_read: bool,
}

impl Wdt {
    /// A register's value as a guest read would give it, without the read's
    /// side effects (hv's f9aleave hook: one snapshot must not disturb the run).
    /// WRCSR without noting WOVF as read (the read-before-clear).
    pub fn peek(&self, offset: u32, now: u64) -> Option<u32> {
        match offset {
            WTCSR => Some((self.wtcsr | 0x18) as u32),
            WTCNT => Some(self.count(now) as u32),
            WRCSR => Some((self.wrcsr | 0x1f) as u32),
            _ => None,
        }
    }

    pub const fn new(p0_hz: u32) -> Wdt {
        Wdt { p0_hz: p0_hz as u64, wtcsr: 0, wrcsr: 0, start_cnt: 0, start_ns: 0, wraps: 0, reset_req: false, wovf_read: false }
    }

    /// WRCSR as a guest `read` would give it right now, without the
    /// read's side effect (`wovf_read`, the read-before-clear): the
    /// RZ/A1H's reset-reason bits (manual 12.5.5) a hypervisor-level
    /// restart must reproduce for fidelity - WOVF (bit 7) says an
    /// overflow happened, RSTE (bit 6) says it was armed to reset the
    /// chip on one. `sync`'s overflow branch clears WTCSR itself (manual
    /// 12.3.2/3), so nothing past that point still has the counter's own
    /// configuration to report; WRCSR is what survives, and what callers
    /// report as the restart's cause.
    pub fn wrcsr(&self, now: u64) -> u8 {
        self.peek(WRCSR, now).unwrap() as u8
    }

    /// The chip reset (from the watchdog or otherwise): WRCSR is kept.
    pub fn reset(&mut self) {
        let wrcsr = self.wrcsr;
        *self = Wdt::new(self.p0_hz as u32);
        self.wrcsr = wrcsr;
    }

    /// Whether the watchdog has asked for a chip reset since the last call.
    pub fn take_reset_request(&mut self) -> bool {
        core::mem::take(&mut self.reset_req)
    }

    /// Nanoseconds per count, scaled by P0: a count is this / p0_hz ns.
    /// (P0 >> CKS would round 1953.125 Hz down to 1953.)
    fn ns_per_count_x_p0(&self) -> u128 {
        1_000_000_000u128 << CKS_SHIFT[(self.wtcsr & 7) as usize]
    }

    /// Counts since `start_ns`.
    fn elapsed(&self, now: u64) -> u64 {
        (now.saturating_sub(self.start_ns) as u128 * self.p0_hz as u128 / self.ns_per_count_x_p0()) as u64
    }

    fn overflow_ns(&self) -> u64 {
        let n = 256 - self.start_cnt as u128;
        self.start_ns + (n * self.ns_per_count_x_p0()).div_ceil(self.p0_hz as u128) as u64
    }

    /// Bring WTCNT and the flags up to `now`.
    fn sync(&mut self, now: u64) {
        if self.wtcsr & WTCSR_TME == 0 {
            self.start_ns = now;
            return;
        }
        let total = self.start_cnt as u64 + self.elapsed(now);
        if total < 256 {
            return;
        }
        if self.wtcsr & WTCSR_WTIT == 0 {
            // Interval mode: IOVF once per wrap, and counting on.
            let wraps = total / 256;
            if wraps > self.wraps {
                self.wtcsr |= WTCSR_IOVF;
                self.wraps = wraps;
            }
            return;
        }
        // Manual 12.5.5: a retained WOVF inhibits another internal reset.
        // Software must read and clear it before arming the next watchdog.
        let inhibited = self.wrcsr & WRCSR_WOVF != 0;
        self.wrcsr |= WRCSR_WOVF;
        self.start_cnt = 0;
        self.start_ns = now;
        self.wraps = 0;
        if self.wrcsr & WRCSR_RSTE != 0 && !inhibited {
            self.reset_req = true;
        }
        // 12.3.2/3: watchdog overflow resets WTCNT and WTCSR even
        // without RSTE. WRCSR is outside that reset domain.
        self.wtcsr = 0;
    }

    fn count(&self, now: u64) -> u8 {
        if self.wtcsr & WTCSR_TME == 0 {
            self.start_cnt
        } else {
            (self.start_cnt as u64 + self.elapsed(now)) as u8
        }
    }
}

impl Device for Wdt {
    fn name(&self) -> &'static str {
        "wdt"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, _size: u8) -> u32 {
        self.sync(ctx.now_ns);
        match offset {
            WTCSR => (self.wtcsr | 0x18) as u32,
            WTCNT => self.count(ctx.now_ns) as u32,
            WRCSR => {
                self.wovf_read = self.wrcsr & WRCSR_WOVF != 0;
                (self.wrcsr | 0x1f) as u32
            }
            _ => 0,
        }
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        // Only a keyed 16-bit write reaches a register, as on the part.
        if size != 2 {
            return;
        }
        let now = ctx.now_ns;
        self.sync(now);
        let (key, v) = ((value >> 8) as u8, value as u8);
        match (offset, key) {
            (WTCSR, 0xa5) => {
                self.start_cnt = self.count(now);
                // IOVF clears on a 0 write and cannot be set.
                self.wtcsr = (v & 0x67) | (self.wtcsr & v & WTCSR_IOVF);
                self.start_ns = now;
                self.wraps = 0;
            }
            (WTCNT, 0x5a) => {
                self.start_cnt = v;
                self.start_ns = now;
                self.wraps = 0;
            }
            (WRCSR, 0x5a) => self.wrcsr = (self.wrcsr & WRCSR_WOVF) | (v & WRCSR_RSTE),
            (WRCSR, 0xa5) if v & WRCSR_WOVF == 0 && self.wovf_read => {
                self.wrcsr &= !WRCSR_WOVF;
                self.wovf_read = false;
            }
            _ => {}
        }
    }

    fn update(&mut self, ctx: &Ctx, _io: &mut Io) {
        self.sync(ctx.now_ns);
    }

    /// Only a watchdog-mode overflow needs a wake-up: interval mode has no
    /// interrupt wired, and its flag is computed when read.
    fn next_event_ns(&self) -> Option<u64> {
        (self.wtcsr & (WTCSR_TME | WTCSR_WTIT) == WTCSR_TME | WTCSR_WTIT).then(|| self.overflow_ns())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map;
    use hv_core::mmio::testkit::{Irqs, Ram};

    fn at(ns: u64) -> Ctx {
        Ctx { now_ns: ns }
    }

    /// Power-on (`Wdt::new`, as `boot.s`'s unconditional `.bss` clear
    /// leaves it on every `_start`, cold boot or a host-level restart
    /// alike) must read as no reset at all: a hypervisor-level restart
    /// (panic, a hung-guest hold timing out, ZRST) that does not go
    /// through the in-place chip reset must never leave the guest able to
    /// read a watchdog reason for something the radio's own firmware
    /// never did.
    #[test]
    fn power_on_wrcsr_shows_no_reset_reason() {
        let w = Wdt::new(map::P0_HZ);
        assert_eq!(w.wrcsr(0), 0x1f, "no WOVF, no RSTE: reserved bits only");
    }

    #[test]
    fn wrcsr_accessor_matches_the_overflow_reset_reason_silicon_would_set() {
        let mut w = Wdt::new(map::P0_HZ);
        w.write(&at(0), WRCSR, 2, 0x5a5f);
        w.write(&at(0), WTCNT, 2, 0x5afe);
        w.write(&at(0), WTCSR, 2, 0xa57f);
        let due = w.next_event_ns().unwrap();
        let (mut irqs, mut ram) = (Irqs::default(), Ram::new(0, 4));
        w.update(&at(due), &mut Io { irq: &mut irqs, mem: &mut ram });
        assert!(w.take_reset_request());
        // The in-place restart reads this (fwup::restart) before calling
        // `reset()`, the same way the firmware's own read would: WOVF set
        // (an overflow happened), RSTE still set (it was armed to reset).
        assert_eq!(w.wrcsr(due), 0xdf);
        w.reset();
        assert_eq!(w.wrcsr(due), 0xdf, "reset() keeps WRCSR for the firmware to read after it");
    }

    #[test]
    fn firmware_restart_sequence_resets_two_counts_later() {
        let mut w = Wdt::new(map::P0_HZ);
        w.write(&at(0), WRCSR, 2, 0x5a5f);
        w.write(&at(0), WTCNT, 2, 0x5afe);
        w.write(&at(0), WTCSR, 2, 0xa57f);
        assert_eq!(w.read(&at(0), WTCSR, 1), 0x7f);
        // 32 MHz >> 14 = 1953.125 Hz: two counts are 1.024 ms.
        let due = w.next_event_ns().unwrap();
        assert_eq!(due, 1_024_000);
        assert_eq!(w.read(&at(600_000), WTCNT, 1), 0xff);
        assert!(!w.take_reset_request());
        let (mut irqs, mut ram) = (Irqs::default(), Ram::new(0, 4));
        w.update(&at(due), &mut Io { irq: &mut irqs, mem: &mut ram });
        assert!(w.take_reset_request());
        assert!(!w.take_reset_request(), "once");
        w.reset();
        assert_eq!(w.read(&at(due), WRCSR, 1) as u8 & WRCSR_WOVF, WRCSR_WOVF, "WOVF survives the reset");
        assert_eq!(w.read(&at(due), WTCSR, 1), 0x18);
        assert_eq!(w.next_event_ns(), None);
        w.write(&at(due), WRCSR, 2, 0xa500);
        assert_eq!(w.read(&at(due), WRCSR, 1), 0x5f, "WOVF cleared, RSTE kept");
    }

    #[test]
    fn unkeyed_or_byte_writes_are_ignored() {
        let mut w = Wdt::new(map::P0_HZ);
        w.write(&at(0), WTCSR, 1, 0x7f);
        w.write(&at(0), WTCSR, 2, 0x5a7f);
        assert_eq!(w.read(&at(0), WTCSR, 1), 0x18);
        assert_eq!(w.next_event_ns(), None);
    }

    #[test]
    fn retained_wovf_inhibits_repeated_resets_until_read_then_cleared() {
        let mut w = Wdt::new(map::P0_HZ);
        for attempt in 0..3 {
            let ns = attempt * 2_000_000;
            w.write(&at(ns), WRCSR, 2, 0x5a5f);
            w.write(&at(ns), WTCNT, 2, 0x5afe);
            w.write(&at(ns), WTCSR, 2, 0xa57f);
            w.read(&at(ns + 1_024_000), WTCSR, 1);
            assert_eq!(w.take_reset_request(), attempt != 1);
            assert_eq!(w.read(&at(ns + 1_024_000), WTCSR, 1), 0x18);
            w.reset();
            if attempt == 1 {
                w.write(&at(ns), WRCSR, 2, 0xa500);
                assert_ne!(w.read(&at(ns), WRCSR, 1) & 0x80, 0, "clear requires a read");
                w.write(&at(ns), WRCSR, 2, 0xa500);
                assert_eq!(w.read(&at(ns), WRCSR, 1) & 0x80, 0);
            }
        }
    }

    #[test]
    fn overflow_without_rste_resets_only_timer_registers() {
        let mut w = Wdt::new(map::P0_HZ);
        w.write(&at(0), WTCNT, 2, 0x5afe);
        w.write(&at(0), WTCSR, 2, 0xa57f);
        assert_eq!(w.read(&at(1_024_000), WTCSR, 1), 0x18);
        assert_eq!(w.read(&at(1_024_000), WTCNT, 1), 0);
        assert_eq!(w.read(&at(1_024_000), WRCSR, 1), 0x9f);
        assert!(!w.take_reset_request());
    }

    #[test]
    fn interval_mode_sets_iovf_and_keeps_counting() {
        let mut w = Wdt::new(map::P0_HZ);
        w.write(&at(0), WTCSR, 2, 0xa520); // TME, interval, P0/1
        assert_eq!(w.next_event_ns(), None, "no interrupt wired: no wake-ups");
        assert_eq!(w.read(&at(7_000), WTCNT, 1), 224);
        assert_eq!(w.read(&at(9_000), WTCNT, 1), 288 - 256);
        assert_eq!(w.read(&at(9_000), WTCSR, 1) as u8 & WTCSR_IOVF, WTCSR_IOVF);
        assert_eq!(w.read(&at(9_000), WTCNT, 1), 32, "a flag read does not move it");
        w.write(&at(9_000), WTCSR, 2, 0xa520);
        assert_eq!(w.read(&at(9_000), WTCSR, 1) as u8 & WTCSR_IOVF, 0);
    }
}
