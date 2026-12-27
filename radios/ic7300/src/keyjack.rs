//! External closures on the IC-7300 KEY jack. No host Morse/keyer logic.
//! Deadlines use guest monotonic nanoseconds, obtained with `cw-jack status`.
use parts::fpctl::Error;

const CAPACITY: usize = 32;
const LEASE_NS: u64 = 250_000_000;
const HORIZON_NS: u64 = 1_000_000_000;
#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Edge {
    at: u64,
    tip: bool,
    ring: bool,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Jack {
    edges: [Edge; CAPACITY],
    len: usize,
    sequence: u64,
    lease: u64,
    network: [bool; 2],
    usb: [bool; 2],
    pub applied: u64,
    pub max_late_ns: u64,
    pub expired: u64,
}
impl Default for Jack {
    fn default() -> Self {
        Self {
            edges: [Edge::default(); CAPACITY],
            len: 0,
            sequence: 0,
            lease: 0,
            network: [false; 2],
            usb: [false; 2],
            applied: 0,
            max_late_ns: 0,
            expired: 0,
        }
    }
}
impl Jack {
    pub fn state(&self) -> [bool; 2] {
        [
            self.network[0] || self.usb[0],
            self.network[1] || self.usb[1],
        ]
    }
    pub fn queued(&self) -> usize {
        self.len
    }
    pub fn sequence(&self) -> u64 {
        self.sequence
    }
    /// A new TCP session cannot inherit closures or scheduled work.
    pub fn disconnect(&mut self) {
        self.release();
        self.sequence = 0;
    }
    pub fn release(&mut self) {
        self.len = 0;
        self.network = [false; 2];
        self.lease = 0;
    }
    /// USB lifecycle owns release on detach/error. This has no output callback.
    pub fn usb(&mut self, tip: bool, ring: bool) {
        self.usb = [tip, ring];
    }
    pub fn keepalive(&mut self, now: u64) {
        self.lease = now.saturating_add(LEASE_NS);
    }
    pub fn edge(
        &mut self,
        now: u64,
        seq: u64,
        at: u64,
        tip: bool,
        ring: bool,
    ) -> Result<(), Error> {
        self.advance(now);
        let at = if at == 0 { now } else { at };
        if seq <= self.sequence
            || at < now
            || at > now.saturating_add(HORIZON_NS)
            || self.len > 0 && at < self.edges[self.len - 1].at
        {
            return Err(Error::Range);
        }
        if self.len == CAPACITY {
            return Err(Error::Busy);
        }
        self.edges[self.len] = Edge { at, tip, ring };
        self.len += 1;
        self.sequence = seq;
        self.keepalive(now);
        self.advance(now);
        Ok(())
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        let edge = (self.len > 0).then(|| self.edges[0].at);
        let lease = (self.lease > 0).then_some(self.lease);
        [edge, lease].into_iter().flatten().min()
    }
    pub fn advance(&mut self, now: u64) {
        // A late scheduler must release, never replay a stale dit train.
        if self.lease > 0 && now >= self.lease {
            self.release();
            self.expired = self.expired.saturating_add(1);
            return;
        }
        while self.len > 0 && self.edges[0].at <= now {
            let e = self.edges[0];
            self.network = [e.tip, e.ring];
            self.max_late_ns = self.max_late_ns.max(now - e.at);
            self.applied = self.applied.saturating_add(1);
            self.edges.copy_within(1..self.len, 0);
            self.len -= 1;
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn twenty_wpm_edges_have_guest_deadlines_and_release_on_loss() {
        let mut j = Jack::default();
        // PARIS 20 wpm: dit 60 ms, dah 180 ms. Raw paddle closures;
        // firmware, rather than this transport, determines keying lengths.
        for (seq, at, tip, ring) in [
            (1, 1, true, false),
            (2, 60_000_001, false, false),
            (3, 120_000_001, false, true),
            (4, 300_000_001, false, false),
        ] {
            j.edge(0, seq, at, tip, ring).unwrap();
        }
        j.advance(1);
        assert_eq!(j.state(), [true, false]);
        j.advance(60_000_001);
        assert_eq!(j.state(), [false; 2]);
        j.keepalive(100_000_000);
        j.advance(120_000_001);
        assert_eq!(j.state(), [false, true]);
        j.advance(300_000_001);
        assert_eq!(j.state(), [false; 2]);
        assert_eq!(j.max_late_ns, 0);
        j.edge(300_000_002, 5, 0, true, true).unwrap();
        j.advance(550_000_002);
        assert_eq!(j.state(), [false; 2]);
        assert_eq!(j.expired, 1);
    }
    #[test]
    fn malformed_old_overfull_and_disconnected_streams_cannot_latch() {
        let mut j = Jack::default();
        assert!(j.edge(50, 1, 49, true, false).is_err());
        assert!(j.edge(0, 1, HORIZON_NS + 1, true, false).is_err());
        for n in 1..=CAPACITY {
            j.edge(0, n as u64, n as u64, true, false).unwrap();
        }
        assert!(j.edge(0, 33, 33, false, false).is_err());
        assert!(j.edge(0, 32, 32, false, false).is_err());
        j.usb(false, true);
        j.disconnect();
        assert_eq!(j.state(), [false, true]);
        j.usb(false, false);
        assert_eq!(j.state(), [false; 2]);
        j.edge(0, 1, 0, true, false).unwrap();
        j.advance(LEASE_NS);
        assert_eq!(j.state(), [false; 2]);
    }
}
