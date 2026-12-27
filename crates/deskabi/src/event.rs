//! Events: what hv tells every reader of the window, in the event flight
//! ring. 32 bytes each:
//!
//! ```text
//! +0  time_ns u64   guest time
//! +8  seq u32       the record's number (the ring fills it in)
//! +12 kind u16
//! +14 flags u16     per kind
//! +16 a u64         per kind
//! +24 b u64         per kind
//! ```
//!
//! | kind | name | flags | a | b |
//! | --- | --- | --- | --- | --- |
//! | 1 | STOPPED | breakpoint or watchpoint number | stop reason (below) | PC; for a watchpoint the data address |
//! | 2 | STATE | 0 | new [`crate::State`] | old state |
//! | 3 | EEPROM_DIRTY | 0 | EEPROM generation | 0 |
//! | 4 | LEASE | 0 | new holder ([`crate::Lease`] as u32) | old holder |
//! | 5 | FAULT | 0 | fault kind (`header::fault`) | PC |
//! | 6 | GUEST_RESET | 0 | 0 chip reset, 1 watchdog, 2 other | PC it restarts at |
//!
//! Stop reasons: 1 PAUSE, 2 STEP (finished), 3 BREAKPOINT, 4 WATCHPOINT,
//! 5 FAULT, 6 BKPT (the guest's own BKPT instruction).
//!
//! The guest's own reset is an event of its own, not a STOPPED reason as
//! section 3's table has it, because the guest does not stop: the radio
//! reboots in place and carries on.
//!
//! A reader that does not know a kind skips it; a new kind is still an
//! ABI bump (lib.rs), because a reader may need it to keep its state right.

use crate::flight::Words;

pub mod kind {
    pub const STOPPED: u16 = 1;
    pub const STATE: u16 = 2;
    pub const EEPROM_DIRTY: u16 = 3;
    pub const LEASE: u16 = 4;
    pub const FAULT: u16 = 5;
    pub const GUEST_RESET: u16 = 6;
}

pub mod stop {
    pub const PAUSE: u64 = 1;
    pub const STEP: u64 = 2;
    pub const BREAKPOINT: u64 = 3;
    pub const WATCHPOINT: u64 = 4;
    pub const FAULT: u64 = 5;
    pub const BKPT: u64 = 6;
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Event {
    pub time_ns: u64,
    pub seq: u32,
    pub kind: u16,
    pub flags: u16,
    pub a: u64,
    pub b: u64,
}

impl Event {
    pub fn to_words(&self) -> Words {
        [self.time_ns, self.seq as u64 | (self.kind as u64) << 32 | (self.flags as u64) << 48, self.a, self.b]
    }

    pub fn from_words(w: &Words) -> Event {
        Event { time_ns: w[0], seq: w[1] as u32, kind: (w[1] >> 32) as u16, flags: (w[1] >> 48) as u16, a: w[2], b: w[3] }
    }

    /// The stop, if this is a STOPPED event.
    pub fn stop(&self) -> Option<StopReason> {
        (self.kind == kind::STOPPED).then(|| StopReason::from_event(self)).flatten()
    }
}

/// Why the guest stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StopReason {
    Pause { pc: u32 },
    Step { pc: u32 },
    Breakpoint { n: u8, pc: u32 },
    Watchpoint { n: u8, addr: u32 },
    Fault { pc: u32 },
    Bkpt { pc: u32 },
}

impl StopReason {
    /// (flags, a, b) of its STOPPED event.
    pub fn encode(&self) -> (u16, u64, u64) {
        match *self {
            StopReason::Pause { pc } => (0, stop::PAUSE, pc as u64),
            StopReason::Step { pc } => (0, stop::STEP, pc as u64),
            StopReason::Breakpoint { n, pc } => (n as u16, stop::BREAKPOINT, pc as u64),
            StopReason::Watchpoint { n, addr } => (n as u16, stop::WATCHPOINT, addr as u64),
            StopReason::Fault { pc } => (0, stop::FAULT, pc as u64),
            StopReason::Bkpt { pc } => (0, stop::BKPT, pc as u64),
        }
    }

    pub fn from_event(e: &Event) -> Option<StopReason> {
        let (n, v) = (e.flags as u8, e.b as u32);
        Some(match e.a {
            stop::PAUSE => StopReason::Pause { pc: v },
            stop::STEP => StopReason::Step { pc: v },
            stop::BREAKPOINT => StopReason::Breakpoint { n, pc: v },
            stop::WATCHPOINT => StopReason::Watchpoint { n, addr: v },
            stop::FAULT => StopReason::Fault { pc: v },
            stop::BKPT => StopReason::Bkpt { pc: v },
            _ => return None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn events_and_stops_survive_their_words() {
        for s in [
            StopReason::Pause { pc: 1 },
            StopReason::Step { pc: 2 },
            StopReason::Breakpoint { n: 5, pc: 0x2005_2e30 },
            StopReason::Watchpoint { n: 3, addr: 0x2000_0100 },
            StopReason::Fault { pc: 4 },
            StopReason::Bkpt { pc: 6 },
        ] {
            let (flags, a, b) = s.encode();
            let e = Event { time_ns: 99, seq: 7, kind: kind::STOPPED, flags, a, b };
            let back = Event::from_words(&e.to_words());
            assert_eq!(back, e);
            assert_eq!(back.stop(), Some(s));
        }
        let unknown = Event { kind: kind::STOPPED, a: 77, ..Event::default() };
        assert_eq!(unknown.stop(), None);
    }
}
