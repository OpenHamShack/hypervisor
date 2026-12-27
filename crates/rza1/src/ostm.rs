//! OSTM, the OS timer: two channels, 0x400 apart, each a 32-bit counter
//! on P0 with a compare-match interrupt (OSTM0 is RTX's 1 ms tick, GIC
//! 134; OSTM1, GIC 135, is the firmware's busy-wait clock).
//!
//! Ported from icom-emu hw/rza1/ostm.c, keeping its hard-won rule for the
//! free-running mode: CNT is the count of P0 clocks (32 MHz on the
//! IC-7300: 48 MHz crystal, clock mode 1) since TS, unbounded by CMP. The
//! main image's very first act (FUN_2002b878, a GPIO settle delay) starts
//! OSTM1 free-running with CMP still 0 and polls CNT against a large
//! threshold; a counter that wrapped at CMP would hold it there for ever.
//!
//! The modes (CTL.MD1), from the RZ/A1H hardware manual:
//! - interval (MD1=0): CNT loads CMP and counts down; reaching 0 is a
//!   match, CNT reloads, and the period is CMP+1 counts. RTX programs
//!   OSTM0 this way, CMP 32000: 1 ms.
//! - free-running compare (MD1=1): CNT counts up from 0 and matches when
//!   it equals CMP, once per 2^32 counts. As in icom-emu, CMP 0 matches
//!   first at the wrap, not at the start.
//!
//! CTL.MD0 adds an interrupt at the start of counting.
//!
//! Where this differs from icom-emu's model, on purpose: there CNT counts
//! up in both modes (a separate ptimer makes the interrupt), so OSTM0's
//! CNT runs past CMP. The firmware reads OSTM0's CNT in one place
//! (0x200b93e4 in v1.42, RTX's os_tick_val), and silicon counts down, so
//! the down-count is what it was written for. QEMU traces will differ at
//! that one read.
//!
//! Nothing is ticked. CNT, and how many matches are due, are computed from
//! the guest time each access or wake-up carries; `next_event_ns` names
//! the next match so the hypervisor's timer wakes `update` to pulse the
//! line. Missed matches (a late wake-up) become one pulse, as the GIC
//! would latch them anyway.

use hv_core::mmio::{Ctx, Device, Io};

pub const CHANNEL_STRIDE: u32 = 0x400;
/// P0 clock, OSTM's count clock (see the module comment).
pub const FREQ_HZ: u64 = 32_000_000;

const CMP: u32 = 0x00;
const CNT: u32 = 0x04;
const TE: u32 = 0x10;
const TS: u32 = 0x14;
const TT: u32 = 0x18;
const CTL: u32 = 0x20;
const MD0: u32 = 1;
const MD1: u32 = 2;
const WRAP: u64 = 1 << 32;

// Counts per nanosecond as a reduced fraction (4/125 at 32 MHz), so a
// conversion is two multiplications by constants and a division by one,
// which the compiler turns into a multiply: no 128-bit arithmetic on a
// path every poll of CNT takes.
const fn gcd(a: u64, b: u64) -> u64 {
    if b == 0 { a } else { gcd(b, a % b) }
}
const G: u64 = gcd(FREQ_HZ, 1_000_000_000);
const NUM: u64 = FREQ_HZ / G;
const DEN: u64 = 1_000_000_000 / G;

/// Whole counts in `ns`.
fn counts(ns: u64) -> u64 {
    ns / DEN * NUM + ns % DEN * NUM / DEN
}

/// The first nanosecond at which `counts(ns) >= c`.
fn ns_for(c: u64) -> u64 {
    c / NUM * DEN + (c % NUM * DEN).div_ceil(NUM)
}

#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Channel {
    cmp: u32,
    ctl: u32,
    running: bool,
    start_ns: u64,
    /// Matches since TS already passed to the GIC.
    signalled: u64,
    /// A pulse to give at the next update: MD0's start interrupt, or
    /// matches that fell due before a write changed the schedule.
    owed: bool,
    /// CNT as TT left it.
    held: u32,
}

impl Channel {
    fn interval(&self) -> bool {
        self.ctl & MD1 == 0
    }

    fn elapsed(&self, now: u64) -> u64 {
        counts(now.saturating_sub(self.start_ns))
    }

    /// The count, from TS, at which match `k` (from 1) happens.
    fn match_at(&self, k: u64) -> u64 {
        if self.interval() {
            k * (self.cmp as u64 + 1)
        } else {
            let first = if self.cmp == 0 { WRAP } else { self.cmp as u64 };
            first + (k - 1) * WRAP
        }
    }

    /// Matches between TS and `now`.
    fn due(&self, now: u64) -> u64 {
        let e = self.elapsed(now);
        if self.interval() {
            e / (self.cmp as u64 + 1)
        } else {
            let first = self.match_at(1);
            if e < first { 0 } else { (e - first) / WRAP + 1 }
        }
    }

    fn cnt(&self, now: u64) -> u32 {
        if !self.running {
            return self.held;
        }
        let e = self.elapsed(now);
        if self.interval() { self.cmp - (e % (self.cmp as u64 + 1)) as u32 } else { e as u32 }
    }

    /// Settle what was due under the old schedule before changing it.
    fn settle(&mut self, now: u64) {
        if self.running && self.due(now) > self.signalled {
            self.owed = true;
        }
    }

    fn restart(&mut self, now: u64) {
        self.running = true;
        self.start_ns = now;
        self.signalled = 0;
        if self.ctl & MD0 != 0 {
            self.owed = true;
        }
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Ostm {
    ch: [Channel; 2],
    irq: [u32; 2],
}

impl Ostm {
    /// `irq`: each channel's GIC ID (the RZ/A1H's are 134 and 135).
    pub const fn new(irq: [u32; 2]) -> Ostm {
        let c = Channel { cmp: 0, ctl: 0, running: false, start_ns: 0, signalled: 0, owed: false, held: 0 };
        Ostm { ch: [c, c], irq }
    }
}

impl Device for Ostm {
    fn name(&self) -> &'static str {
        "ostm"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, _size: u8) -> u32 {
        let Some(c) = self.ch.get((offset / CHANNEL_STRIDE) as usize) else { return 0 };
        match offset % CHANNEL_STRIDE {
            CMP => c.cmp,
            CNT => c.cnt(ctx.now_ns),
            TE => c.running as u32,
            CTL => c.ctl,
            _ => 0, // TS and TT are write-only
        }
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, _size: u8, value: u32) {
        let now = ctx.now_ns;
        let Some(c) = self.ch.get_mut((offset / CHANNEL_STRIDE) as usize) else { return };
        match offset % CHANNEL_STRIDE {
            CMP => {
                c.settle(now);
                if c.running && c.interval() {
                    // Silicon reloads the new value at the next underflow;
                    // here the new period starts now. The firmware only
                    // writes CMP with the channel stopped.
                    c.start_ns = now;
                    c.signalled = 0;
                    c.cmp = value;
                } else {
                    c.cmp = value;
                    // Free-running: the count goes on, the next match moves.
                    c.signalled = c.due(now);
                }
            }
            // TS restarts an interval timer; a free-running one ignores it.
            TS if value & 1 != 0 && !(c.running && !c.interval()) => {
                c.settle(now);
                c.restart(now);
            }
            TT if value & 1 != 0 && c.running => {
                c.settle(now);
                c.held = c.cnt(now);
                c.running = false;
            }
            // CTL can only be written while the channel is stopped.
            CTL if !c.running => c.ctl = value & (MD0 | MD1),
            _ => {}
        }
    }

    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        for (c, &irq) in self.ch.iter_mut().zip(&self.irq) {
            let mut pulse = core::mem::take(&mut c.owed);
            if c.running {
                let due = c.due(ctx.now_ns);
                if due > c.signalled {
                    c.signalled = due;
                    pulse = true;
                }
            }
            if pulse {
                io.irq.pulse(irq);
            }
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.ch
            .iter()
            .filter(|c| c.running || c.owed)
            .map(|c| if c.owed { c.start_ns } else { c.start_ns + ns_for(c.match_at(c.signalled + 1)) })
            .min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};

    fn at(ns: u64) -> Ctx {
        Ctx { now_ns: ns }
    }

    /// Run `update` at `ns`, returning the pulses it gave.
    fn tick(o: &mut Ostm, ns: u64) -> Vec<u32> {
        let mut irqs = Irqs::default();
        let mut ram = Ram::new(0, 0);
        o.update(&at(ns), &mut Io { irq: &mut irqs, mem: &mut ram });
        irqs.pulses
    }

    #[test]
    fn conversions_round_the_right_way() {
        assert_eq!(counts(1_000_000), 32_000);
        assert_eq!(counts(31), 0);
        assert_eq!(counts(32), 1);
        assert_eq!(ns_for(1), 32, "31.25 ns is in the 32nd");
        assert_eq!(ns_for(32_000), 1_000_000);
        assert_eq!(counts(ns_for(12_345_678)), 12_345_678);
        assert_eq!(counts(ns_for(12_345_678) - 1), 12_345_677);
        // Ten years of guest time without overflow.
        let ten_years = 10 * 365 * 86_400 * 1_000_000_000u64;
        assert_eq!(counts(ten_years), ten_years / 125 * 4);
    }

    #[test]
    fn free_running_count_is_unbounded_by_cmp() {
        let mut o = Ostm::new([134, 135]);
        // The main image's sequence on OSTM1: TT, CTL=2, TS, then CNT polls.
        o.write(&at(0), 0x418, 1, 1);
        o.write(&at(0), 0x420, 1, 2);
        o.write(&at(1_000), 0x414, 1, 1);
        assert_eq!(o.read(&at(1_000), 0x410, 1), 1, "TE: running");
        assert_eq!(o.read(&at(1_000), 0x404, 4), 0);
        // 1 ms later: 32000 counts, though CMP is 0.
        assert_eq!(o.read(&at(1_001_000), 0x404, 4), 32_000);
        // The threshold the settle loop waits for, 0x0155cc00, is ~0.7 s.
        assert!(o.read(&at(700_001_000), 0x404, 4) >= 0x0155_cc00);
        assert_eq!(tick(&mut o, 700_001_000), vec![], "CMP 0: no match before the wrap");
        assert_eq!(o.next_event_ns(), Some(1_000 + ns_for(WRAP)));
        assert_eq!(o.read(&at(0), 0x004, 4), 0, "channel 0 never started");
        o.write(&at(800_000_000), 0x418, 1, 1);
        assert_eq!(o.read(&at(0), 0x410, 1), 0);
        assert_eq!(o.read(&at(0), 0x420, 1), 2);
        assert_eq!(o.read(&at(900_000_000), 0x404, 4), counts(800_000_000 - 1_000) as u32, "TT holds CNT");
        assert_eq!(o.next_event_ns(), None);
    }

    #[test]
    fn rtx_tick_is_an_interval_interrupt_every_millisecond() {
        let mut o = Ostm::new([134, 135]);
        // RTX's os_tick_init (0x200b93b0 in v1.42): TT, CTL=MD0, CMP=32000, TS.
        o.write(&at(0), 0x18, 1, 1);
        o.write(&at(0), 0x20, 1, 1);
        o.write(&at(0), 0x00, 4, 32_000);
        o.write(&at(5_000), 0x14, 1, 1);
        assert_eq!(tick(&mut o, 5_000), vec![134], "MD0: an interrupt as counting starts");
        assert_eq!(o.read(&at(5_000), 0x04, 4), 32_000, "counts down from CMP");
        assert_eq!(o.read(&at(5_000 + 500_000), 0x04, 4), 32_000 - 16_000);
        // The period is CMP+1 counts.
        let first = 5_000 + ns_for(32_001);
        assert_eq!(o.next_event_ns(), Some(first));
        assert_eq!(tick(&mut o, first - 1), vec![]);
        assert_eq!(o.read(&at(first - 1), 0x04, 4), 0);
        assert_eq!(tick(&mut o, first), vec![134]);
        assert_eq!(o.read(&at(first), 0x04, 4), 32_000, "reloaded");
        assert_eq!(o.next_event_ns(), Some(5_000 + ns_for(2 * 32_001)));
        // A late wake-up: three periods missed are one pulse.
        assert_eq!(tick(&mut o, 5_000 + ns_for(5 * 32_001)), vec![134]);
        assert_eq!(o.next_event_ns(), Some(5_000 + ns_for(6 * 32_001)));
    }

    #[test]
    fn stopping_and_restarting_the_tick() {
        let mut o = Ostm::new([134, 135]);
        o.write(&at(0), 0x00, 4, 31_999);
        o.write(&at(0), 0x14, 1, 1);
        // The tick fell due, but the stop came before any wake-up: the
        // match still happened, so it is still signalled.
        o.write(&at(1_500_000), 0x18, 1, 1);
        assert_eq!(o.next_event_ns(), Some(0), "owed now");
        assert_eq!(tick(&mut o, 1_500_000), vec![134]);
        assert_eq!(o.next_event_ns(), None);
        assert_eq!(o.read(&at(2_000_000), 0x04, 4), 31_999 - 16_000, "held where it stopped");
        assert_eq!(tick(&mut o, 9_000_000), vec![]);
        // FUN_20029360 restarts it: TS reloads and counts a fresh period.
        o.write(&at(10_000_000), 0x14, 1, 1);
        assert_eq!(o.next_event_ns(), Some(11_000_000));
        // CTL cannot change while counting.
        o.write(&at(10_000_000), 0x20, 1, 3);
        assert_eq!(o.read(&at(10_000_000), 0x20, 1), 0);
    }

    #[test]
    fn free_running_compare_matches_once_per_wrap() {
        let mut o = Ostm::new([134, 135]);
        o.write(&at(0), 0x420, 1, MD1);
        o.write(&at(0), 0x400, 4, 64);
        o.write(&at(0), 0x414, 1, 1);
        assert_eq!(o.next_event_ns(), Some(ns_for(64)));
        assert_eq!(tick(&mut o, ns_for(64)), vec![135]);
        assert_eq!(o.next_event_ns(), Some(ns_for(64 + WRAP)));
        // TS again while free-running changes nothing.
        o.write(&at(ns_for(100)), 0x414, 1, 1);
        assert_eq!(o.read(&at(ns_for(100)), 0x404, 4), 100);
        // Moving CMP ahead of the count: matches there, without a burst.
        o.write(&at(ns_for(100)), 0x400, 4, 200);
        assert_eq!(tick(&mut o, ns_for(100)), vec![]);
        assert_eq!(o.next_event_ns(), Some(ns_for(200)));
        assert_eq!(tick(&mut o, ns_for(200)), vec![135]);
    }
}
