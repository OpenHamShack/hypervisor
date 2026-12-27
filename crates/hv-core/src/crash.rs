//! Host-testable detection of a guest parked in its fault vectors or
//! silent after its first liveness interrupt. Activity and samples must
//! use the same clock, with `freq` giving that clock's ticks per second.
use crate::vcpu::mode;

/// One line every guest restart or reset prints (hv/src/main.rs's
/// `finish`/`halt` - the crash catcher notes/fwtry.md and tools/fw_try's
/// `landmarks()` already know by name - and hv/src/fwup.rs's `restart`):
/// the cause, the guest's uptime, and the RZ/A1H reset-reason (manual
/// R01UH0403 ch.12, WRCSR) the firmware would read right after it. Not
/// behind `pidebug` like `crashreport`'s binary dump: every build this
/// task cares about (ohs_qemu.sh's guest-ohs/qemu/net/pi400) restarts
/// without it.
///
/// On the in-place chip reset (a guest watchdog overflow, `fwup::restart`)
/// that is the watchdog's own WOVF/RSTE, preserved by `Wdt::reset` exactly
/// as silicon keeps it. On a hypervisor-level restart - a panic, a hung or
/// faulted guest's hold timing out, an operator's ZRST - there is no chip
/// reset to report: `boot.s` clears `.bss` unconditionally on every
/// `_start` and `Wdt::new`'s fields are all zero, so the next boot's WRCSR
/// reads 0x1f (no WOVF, no RSTE) whatever hv's own reason for restarting
/// was. Printing that value here, rather than assuming it, is what proves
/// the fidelity: a caller that passes anything else is reporting a real
/// chip-level event, not hv's own recovery.
pub struct ResetLine<'a> {
    pub cause: &'a str,
    pub uptime_s: u64,
    /// WRCSR as the guest's own next read would give it (already masked
    /// with the reserved-bit `1`s silicon sets, as `rza1::wdt::Wdt::wrcsr`
    /// or a fresh `Wdt::new()`'s equivalent 0x1f gives it).
    pub wrcsr: u8,
}
impl core::fmt::Display for ResetLine<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "icom-hv: reset-cause: {}; guest uptime {} s; guest WRCSR after this {:#04x} (WOVF={} RSTE={})",
            self.cause, self.uptime_s, self.wrcsr, self.wrcsr & 0x80 != 0, self.wrcsr & 0x40 != 0)
    }
}

#[derive(Default)]
pub struct Watch {
    last_activity: Option<u64>,
    fault_samples: u8,
    /// Something that is not the radio's firmware has taken the CPU (a
    /// chain loader handing over to its own image): the liveness interrupt
    /// is the firmware's, so its silence proves nothing until it comes back.
    away: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub enum Reason {
    Undefined,
    Abort,
    Silent,
}

impl Watch {
    pub fn activity(&mut self, now: u64) {
        self.last_activity = Some(now);
        self.away = false;
    }

    /// The caller has evidence the firmware gave the CPU away (see `away`).
    /// Silence is no longer a lock-up; the next liveness interrupt means the
    /// firmware has it back and the deadline applies again. Fault vectors
    /// are still watched: a crash in whatever runs now is still a crash.
    /// True if this is news (the firmware had the CPU until now).
    pub fn handed_away(&mut self) -> bool {
        !core::mem::replace(&mut self.away, true)
    }

    /// The firmware has put the CPU into software standby (a WFI with the
    /// SoC's standby bit set: the radio is off until POWER or another wake
    /// interrupt). Its liveness interrupt is stopped on purpose, so silence
    /// is suspended until it runs again, as for `handed_away`. True if this
    /// is news.
    pub fn standby(&mut self) -> bool {
        !core::mem::replace(&mut self.away, true)
    }

    /// Debugger pauses must not consume the liveness deadline.
    pub fn pause(&mut self, ticks: u64) {
        if let Some(t) = &mut self.last_activity {
            *t = t.wrapping_add(ticks);
        }
    }

    pub fn sample(&mut self, cpsr: u64, now: u64, freq: u64) -> Option<Reason> {
        let mode = cpsr & 0x1f;
        self.fault_samples = if mode == mode::ABT || mode == mode::UND {
            self.fault_samples.saturating_add(1)
        } else {
            0
        };
        if self.fault_samples >= 2 {
            return Some(if mode == mode::UND { Reason::Undefined } else { Reason::Abort });
        }
        if !self.away && self.last_activity.is_some_and(|t| now.wrapping_sub(t) > 3 * freq) {
            return Some(Reason::Silent);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reset_line_reports_watchdog_reset_reason_bits() {
        let line = ResetLine { cause: "watchdog timeout (MAIN RZ/A1H WDT)", uptime_s: 337, wrcsr: 0xdf }.to_string();
        assert_eq!(line, "icom-hv: reset-cause: watchdog timeout (MAIN RZ/A1H WDT); guest uptime 337 s; \
guest WRCSR after this 0xdf (WOVF=true RSTE=true)");
    }
    #[test]
    fn reset_line_reports_power_on_for_a_hypervisor_level_restart() {
        let line = ResetLine { cause: "hypervisor-detected fault (panic)", uptime_s: 6, wrcsr: 0x1f }.to_string();
        assert_eq!(line, "icom-hv: reset-cause: hypervisor-detected fault (panic); guest uptime 6 s; \
guest WRCSR after this 0x1f (WOVF=false RSTE=false)");
    }

    #[test]
    fn fault_requires_consecutive_samples_and_normal_mode_clears_it() {
        for (mode, reason) in [(mode::UND, Reason::Undefined), (mode::ABT, Reason::Abort)] {
            let mut w = Watch::default();
            assert_eq!(w.sample(mode, 100, 1000), None);
            assert_eq!(w.sample(mode::SVC, 200, 1000), None);
            assert_eq!(w.sample(mode, 300, 1000), None);
            assert_eq!(w.sample(mode, 400, 1000), Some(reason));
        }
    }

    #[test]
    fn silence_only_after_first_activity_and_more_than_three_seconds() {
        let mut w = Watch::default();
        assert_eq!(w.sample(mode::SVC, 100_000, 1000), None);
        w.activity(0);
        assert_eq!(w.sample(mode::SVC, 3000, 1000), None);
        assert_eq!(w.sample(mode::SVC, 3001, 1000), Some(Reason::Silent));
        w.activity(100_000);
        assert_eq!(w.sample(mode::SVC, 100_001, 1000), None);
    }

    #[test]
    fn standby_is_not_a_lock_up_and_the_wake_rearms_the_deadline() {
        let mut w = Watch::default();
        w.activity(0);
        assert!(w.standby());
        assert!(!w.standby(), "only the first is news");
        assert_eq!(w.sample(mode::SVC, 600_000, 1000), None, "off for ten minutes");
        w.activity(600_500);
        assert_eq!(w.sample(mode::SVC, 603_501, 1000), Some(Reason::Silent), "awake again: armed");
    }

    #[test]
    fn handed_away_suspends_silence_until_the_liveness_interrupt_returns() {
        let mut w = Watch::default();
        w.activity(0);
        w.handed_away();
        assert_eq!(w.sample(mode::SYS, 60_000, 1000), None, "a chain-loaded image has no UI tick");
        assert_eq!(w.sample(mode::UND, 60_100, 1000), None);
        assert_eq!(w.sample(mode::UND, 60_200, 1000), Some(Reason::Undefined), "faults still count");
        w.activity(70_000);
        assert_eq!(w.sample(mode::SVC, 73_001, 1000), Some(Reason::Silent), "the firmware came back: armed again");
    }

    #[test]
    fn debugger_pause_and_restart_do_not_look_like_crashes() {
        let mut w = Watch::default();
        w.activity(100);
        w.pause(10_000);
        assert_eq!(w.sample(mode::SVC, 10_200, 1000), None);
        w.sample(mode::UND, 10_300, 1000);
        w = Watch::default();
        assert_eq!(w.sample(mode::UND, 100_000, 1000), None);
        assert_eq!(w.sample(mode::SVC, 100_100, 1000), None);
    }
}
