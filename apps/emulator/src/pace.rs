//! Two clocks, not one engine setting: how fast the guest's instructions
//! are deemed to take (`instruction_ns`, armhost's model, never a
//! measurement - see notes/pc-rtf.md) and whether the loop paces itself to
//! real wall time. The 32 ns clock counts CPU work about 13x slower than
//! the real 400 MHz A9, so pacing *that* clock to 1x would make a 5 s boot
//! take about 28 s of wall time for no reason - it only ever runs unpaced.
//! The 2 ns clock (pc_run's `--instruction-ns 2`) lines up with the QEMU
//! reference closely enough to pace to wall time for a true 1x, but it is
//! also wanted unpaced: faster than real time on the clock whose timers and blink
//! rates are faithful, for testing, is a different thing from the 32 ns
//! clock's "as fast as the host can, with no fidelity claim at all".
use crate::radio::Model;
use std::time::Duration;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    /// No pacing: run as fast as the host can. Default. Guest time runs
    /// ahead of wall time (idle on the main screen was measured at 1.45x).
    Fastest,
    /// The radio-faithful clock, paced to wall time so timers, clocks and
    /// blink rates run at the rate a real IC-705 would show them.
    RealTime,
    /// The radio-faithful clock, unpaced: the same 2 ns/instruction model
    /// as `RealTime`, so every timer and blink rate is proportioned like
    /// the real radio's, but run as fast as the host can rather than held
    /// to wall time.
    Faithful,
}
impl Speed {
    /// The clock model for `model`. Fastest is per radio; the faithful
    /// clock is 2 ns for all three.
    pub fn instruction_ns(self, model: Model) -> u64 {
        match (self, model) {
            // All three share 32 ns. The 9700 used to need 3 ns here (its
            // LCD stayed black at 32 ns) until its board learned to scale
            // its periodic service to the CPU clock; the worker tells the
            // board the clock through Loaded::set_instruction_ns.
            (Speed::Fastest, _) => 32,
            // 2 ns boots the 9700 to its main screen too (pc_run
            // --instruction-ns 2, 20 guest s, armv7a, 28 Dec 2026), so
            // the faithful clock needs no exception.
            (Speed::RealTime | Speed::Faithful, _) => 2,
        }
    }
    pub fn paced(self) -> bool {
        matches!(self, Speed::RealTime)
    }
    pub fn key(self) -> &'static str {
        match self {
            Speed::Fastest => "fastest",
            Speed::RealTime => "realtime",
            Speed::Faithful => "faithful",
        }
    }
    pub fn parse(key: &str) -> Speed {
        match key {
            "realtime" => Speed::RealTime,
            "faithful" => Speed::Faithful,
            _ => Speed::Fastest,
        }
    }
}

/// How long to sleep so wall time catches up to guest time. Guest time
/// behind or level with wall time (not paced, or the host can't keep up)
/// needs no sleep at all - never a negative duration, which would just be
/// zero again.
pub fn sleep_for(guest_ns: u64, elapsed_wall_ns: u64) -> Duration {
    Duration::from_nanos(guest_ns).saturating_sub(Duration::from_nanos(elapsed_wall_ns))
}

/// The status line's real-time-factor figure, which must say plainly when
/// the host cannot keep the radio-faithful clock up to wall time rather
/// than letting a number like "0.8x" pass without comment.
pub fn status_text(speed: Speed, rtf: f64) -> String {
    if speed.paced() && rtf < 0.95 {
        format!("{rtf:.2}x (PC too slow for real time)")
    } else {
        format!("{rtf:.2}x")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sleeps_only_when_guest_time_is_ahead_of_wall_time() {
        assert_eq!(sleep_for(5_000_000_000, 2_000_000_000), Duration::from_secs(3));
        assert_eq!(sleep_for(1_000_000_000, 4_000_000_000), Duration::ZERO);
        assert_eq!(sleep_for(1_000_000_000, 1_000_000_000), Duration::ZERO);
    }

    #[test]
    fn the_two_clocks_have_the_published_instruction_times() {
        for m in Model::ALL {
            assert_eq!(Speed::Fastest.instruction_ns(m), 32);
        }
        for m in Model::ALL {
            assert_eq!(Speed::RealTime.instruction_ns(m), 2);
            // Faithful shares RealTime's clock model, just unpaced.
            assert_eq!(Speed::Faithful.instruction_ns(m), 2);
        }
        assert!(!Speed::Fastest.paced());
        assert!(Speed::RealTime.paced());
        assert!(!Speed::Faithful.paced());
    }

    #[test]
    fn round_trips_through_the_settings_file_key() {
        for s in [Speed::Fastest, Speed::RealTime, Speed::Faithful] {
            assert_eq!(Speed::parse(s.key()), s);
        }
        assert_eq!(Speed::parse("nonsense"), Speed::Fastest, "an unknown key is never real-time");
    }

    #[test]
    fn the_status_line_names_a_host_that_cannot_keep_up() {
        assert_eq!(status_text(Speed::RealTime, 0.82), "0.82x (PC too slow for real time)");
        assert_eq!(status_text(Speed::RealTime, 1.0), "1.00x");
        // Fastest and Faithful are never paced, so running ahead of the
        // clock is the point: no warning just because the number looks
        // unlike a real radio's.
        assert_eq!(status_text(Speed::Fastest, 2.9), "2.90x");
        assert_eq!(status_text(Speed::Faithful, 0.3), "0.30x");
    }
}
