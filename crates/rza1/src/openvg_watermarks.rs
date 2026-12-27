//! Observed FIFO-threshold writes, identified in openvg.rs's clean-room
//! derivation and the ARM graphics init path. The public RZ/A1 manual does
//! not give these registers' resets, readback, masks or boundary IRQ rules.
//! Keep their full written values; reject reads and any use at a boundary.

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Watermarks {
    writes: [Option<u32>; 2],
}
impl Watermarks {
    pub const fn new() -> Self {
        Self { writes: [None; 2] }
    }
    pub fn configure(&mut self, addr: u32, size: u8, value: u32, depth: usize) -> bool {
        let n = match addr {
            0xe812_0064 => 0,
            0xe812_0068 => 1,
            _ => return false,
        };
        // Only the nonzero, greater-than-current-depth configuration is
        // supported. At equality or beyond, hardware status needs evidence.
        //
        // The margin is the depth a word would reach if queued right now
        // (`depth + 1`), not `depth` itself, because that is what
        // `allows_depth` checks for every word after this one. Guarding
        // only `depth` let a watermark of 1 (0 is neither at nor past 1)
        // through configure, while `allows_depth` computes `q_len + 1`
        // for the very next word: at least 1, so `1 < 1` was always
        // false and no word was ever admitted again - not this one, not
        // one queued after the FIFO had drained. Nothing on the guest
        // side retries that: `lib.rs` drops the write before it reaches
        // `OpenVg`, so `busy` never becomes true and the engine never
        // asks to be woken - a permanent stall regardless of what the
        // dropped word would have done, matching a `vg.bench` probe that
        // waited on INT0 forever with the FIFO never having taken a
        // single word.
        if size != 4 || value == 0 || depth as u64 + 1 >= u64::from(value) {
            return false;
        }
        self.writes[n] = Some(value);
        true
    }
    /// Readback of a configured watermark: the last value written. An
    /// ASSUMPTION, not a manual fact (13 Dec 2026): OHS reads these back
    /// for its diagnostics, and refusing the read made hv inject an
    /// external abort into a guest that silicon very likely serves. The
    /// last-written value is the least-invented answer; an unwritten
    /// register still has no modelled reset and stays refused.
    pub fn read(&self, addr: u32, size: u8) -> Option<u32> {
        let n = match addr {
            0xe812_0064 => 0,
            0xe812_0068 => 1,
            _ => return None,
        };
        if size != 4 { return None; }
        self.writes[n]
    }
    pub fn allows_depth(&self, depth: usize) -> bool {
        self.writes
            .iter()
            .flatten()
            .all(|&value| (depth as u64) < u64::from(value))
    }
}
impl Default for Watermarks {
    fn default() -> Self {
        Self::new()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stores_without_inventing_reset_or_readback_and_stops_before_a_boundary() {
        let mut w = Watermarks::new();
        assert!(w.configure(0xe812_0064, 4, 500, 0));
        assert!(w.configure(0xe812_0068, 4, 200, 0));
        assert!(w.allows_depth(199));
        assert!(!w.allows_depth(200));
        assert!(!w.configure(0xe812_0064, 4, 0, 0));
        assert!(!w.configure(0xe812_0064, 2, 500, 0));
        assert!(!w.configure(0xe812_0060, 4, 500, 0));
        assert!(!w.configure(0xe812_0068, 4, 100, 100));
        assert!(w.allows_depth(199), "rejected configuration has no effect");
    }
    #[test]
    fn reads_back_the_last_written_value_and_refuses_unwritten_or_narrow_reads() {
        let mut w = Watermarks::new();
        assert_eq!(w.read(0xe812_0064, 4), None, "no reset is modelled");
        assert!(w.configure(0xe812_0064, 4, 0x1ff, 0));
        assert!(w.configure(0xe812_0068, 4, 0xfb, 0));
        assert_eq!(w.read(0xe812_0064, 4), Some(0x1ff));
        assert_eq!(w.read(0xe812_0068, 4), Some(0xfb));
        assert_eq!(w.read(0xe812_0064, 2), None);
        assert!(!w.configure(0xe812_0064, 4, 0, 0), "a refused write");
        assert_eq!(w.read(0xe812_0064, 4), Some(0x1ff), "a refused write leaves the readback unchanged");
    }

    /// The lock-up `configure`'s comment describes: a watermark of 1 can
    /// never admit a word (every word's post-queue depth is at least 1),
    /// so it must be refused outright rather than accepted and left to
    /// starve the FIFO forever. The same holds generally at `depth + 1`,
    /// not only at the empty-queue case.
    #[test]
    fn a_watermark_that_could_never_admit_another_word_is_refused() {
        let mut w = Watermarks::new();
        assert!(!w.configure(0xe812_0064, 4, 1, 0), "would admit no word, ever, from an idle FIFO");
        assert!(w.allows_depth(0), "an unconfigured watermark still allows the first word");
        // At depth 5 (five words already queued), a watermark of 6 is
        // exactly as unsatisfiable: the sixth word (depth 6) is the best
        // any future word can do, and 6 < 6 is false.
        assert!(!w.configure(0xe812_0068, 4, 6, 5), "no future word reaches depth 5");
        // One more room than that still works, and still lets through
        // exactly the words it should.
        assert!(w.configure(0xe812_0068, 4, 7, 5));
        assert!(w.allows_depth(6));
        assert!(!w.allows_depth(7));
    }
}
