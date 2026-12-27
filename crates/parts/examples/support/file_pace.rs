//! QEMU-only file window. Credits count bytes parsed by hv, not TCP writes.
//! Guest time limits source progress; no wall-clock deadline can expire.
#[derive(Default)]
pub struct FilePace {
    pub sent: u64,
    pub consumed: u64,
    pub max_pending: u64,
    first_ns: Option<u64>,
    now_ns: u64,
}
pub const WINDOW: u64 = 16 * 1024;
pub const LOOKAHEAD_NS: u64 = 20_000_000;
impl FilePace {
    pub fn acknowledge(&mut self, consumed: u64, now_ns: u64) -> Result<(), &'static str> {
        if consumed < self.consumed || consumed > self.sent || now_ns < self.now_ns {
            return Err("RF pacing counters reset or invalid; reconnect the file source");
        }
        self.first_ns.get_or_insert(now_ns);
        self.consumed = consumed;
        self.now_ns = now_ns;
        Ok(())
    }
    pub fn time_ready(&self, source_ns: u64) -> bool {
        self.first_ns.is_some_and(|first| source_ns <= self.now_ns - first + LOOKAHEAD_NS)
    }
    pub fn room(&self, bytes: usize) -> bool {
        self.sent - self.consumed + bytes as u64 <= WINDOW
    }
    pub fn sent(&mut self, bytes: usize) {
        self.sent += bytes as u64;
        self.max_pending = self.max_pending.max(self.sent - self.consumed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn paused_or_slow_guest_bounds_both_backlog_and_file_progress() {
        let mut p = FilePace::default();
        assert!(!p.time_ready(0));
        p.acknowledge(0, 9_000_000_000).unwrap();
        assert!(p.time_ready(LOOKAHEAD_NS));
        assert!(!p.time_ready(LOOKAHEAD_NS + 1));
        p.sent(WINDOW as usize);
        assert!(!p.room(1));
        // Arbitrarily long wall-clock pauses do not release any credit.
        p.acknowledge(0, 9_000_000_000).unwrap();
        assert!(!p.room(1));
        assert!(!p.time_ready(LOOKAHEAD_NS + 1));
        p.acknowledge(4096, 9_010_000_000).unwrap();
        assert!(p.room(4096));
        assert!(!p.room(4097));
        assert!(p.time_ready(30_000_000));
        assert!(!p.time_ready(30_000_001));
        assert!(p.acknowledge(WINDOW + 1, 10_000_000_000).is_err());
        assert!(p.acknowledge(0, 10_000_000_000).is_err());
        assert!(p.acknowledge(4096, 1).is_err());
        assert_eq!(p.max_pending, WINDOW);
    }
}
