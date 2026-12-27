//! Settings write batching, in monotonic ticks supplied by the caller.
//! A burst settles for two seconds; sustained edits checkpoint by 30 seconds.
//! Successive submissions are separated by 30 seconds to bound card wear.
#[derive(Clone, Copy, Debug, Default)]
pub struct Batch {
    first: Option<u64>,
    last: u64,
    next: u64,
}
impl Batch {
    pub const fn new() -> Self {
        Self {
            first: None,
            last: 0,
            next: 0,
        }
    }
    pub fn dirty(&mut self, now: u64) {
        self.first.get_or_insert(now);
        self.last = now;
    }
    pub fn pending(&self) -> bool {
        self.first.is_some()
    }
    pub fn due(&self, now: u64, hz: u64) -> bool {
        self.first.is_some_and(|first| {
            now >= self.next
                && (now.saturating_sub(self.last) >= 2 * hz || now.saturating_sub(first) >= 30 * hz)
        })
    }
    /// Called only when the snapshot has been handed to the writer. The
    /// writer retains that snapshot until durable success; newer edits accrue
    /// separately here. A deliberate shutdown may submit before `due`.
    pub fn submitted(&mut self, now: u64, hz: u64) {
        self.first = None;
        self.next = now.saturating_add(30 * hz);
    }
}
/// A failed write must not spin the network loop or repeatedly wear the card.
/// The owner keeps its pending buffer until success, retrying at this gate.
#[derive(Clone, Copy, Debug, Default)]
pub struct Retry {
    next: u64,
}
impl Retry {
    pub const fn new() -> Self {
        Self { next: 0 }
    }
    pub fn ready(&self, now: u64) -> bool {
        now >= self.next
    }
    pub fn failed(&mut self, now: u64, hz: u64) {
        self.next = now.saturating_add(30 * hz);
    }
    pub fn succeeded(&mut self) {
        self.next = 0;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bursts_continuous_edits_and_shutdown_have_bounded_writes() {
        let mut b = Batch::new();
        b.dirty(0);
        b.dirty(1);
        assert!(!b.due(2, 1));
        assert!(b.due(3, 1));
        b.submitted(3, 1);
        b.dirty(4);
        assert!(!b.due(32, 1));
        assert!(b.due(33, 1));
        b.submitted(33, 1);
        for t in 34..64 {
            b.dirty(t);
            assert!(!b.due(t, 1));
        }
        b.dirty(64);
        assert!(b.due(64, 1));
        b.submitted(64, 1);
        b.dirty(65);
        assert!(b.pending());
        b.submitted(65, 1); // forced flush at shutdown
        assert!(!b.pending());
    }
    #[test]
    fn retry_is_delayed_even_when_the_network_polls_thousands_of_times() {
        let mut r = Retry::new();
        assert!(r.ready(0));
        r.failed(0, 1000);
        for t in 1..30_000 {
            assert!(!r.ready(t));
        }
        assert!(r.ready(30_000));
        r.succeeded();
        assert!(r.ready(30_001));
    }
}
