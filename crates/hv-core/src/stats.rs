//! Trap counters, by exception class, for the traps-per-second figure.

#[derive(Clone, Copy, Debug)]
pub struct Stats {
    /// Per ESR exception class (0-63).
    pub by_class: [u32; 64],
    pub irqs: u32,
    pub mmio_unknown: u32,
}

impl Stats {
    pub const fn new() -> Stats {
        Stats { by_class: [0; 64], irqs: 0, mmio_unknown: 0 }
    }

    pub fn count(&mut self, class: u32) {
        self.by_class[(class & 63) as usize] = self.by_class[(class & 63) as usize].wrapping_add(1);
    }

    pub fn total(&self) -> u64 {
        self.by_class.iter().map(|&n| n as u64).sum()
    }

    /// Traps per second over `ticks` of a `freq` Hz counter.
    pub fn rate(traps: u64, ticks: u64, freq: u64) -> u64 {
        if ticks == 0 { 0 } else { traps * freq / ticks }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_and_rates() {
        let mut s = Stats::new();
        s.count(0x24);
        s.count(0x24);
        s.count(0x03);
        assert_eq!(s.total(), 3);
        assert_eq!(s.by_class[0x24], 2);
        assert_eq!(Stats::rate(49, 19_200_000 / 10, 19_200_000), 490);
        assert_eq!(Stats::rate(5, 0, 1), 0);
    }
}

impl Default for Stats {
    fn default() -> Self {
        Self::new()
    }
}

/// The legacy per-device timing table, with an owner-local two-device hint.
/// Device names are static, as on the ordinary trap path. A miss preserves
/// the original first-empty / pointer-equal linear search and full-table rule.
pub fn account_device<const N: usize>(
    table: &mut [(&'static str, u64, u64); N],
    recent: &mut [usize; 2],
    name: &'static str,
    ticks: u64,
) {
    let matches = |i: usize| table.get(i).is_some_and(|e| e.1 != 0 && core::ptr::eq(e.0, name));
    let index = if matches(recent[0]) { Some(recent[0]) }
        else if matches(recent[1]) { Some(recent[1]) }
        else { table.iter().position(|e| e.1 == 0 || core::ptr::eq(e.0, name)) };
    if let Some(i) = index {
        if i != recent[0] { recent[1] = recent[0]; recent[0] = i; }
        let e = &mut table[i];
        *e = (name, e.1.wrapping_add(1), e.2.wrapping_add(ticks));
    }
}

#[cfg(test)]
mod device_tests {
    use super::*;
    #[test]
    fn last_device_hint_matches_linear_table_for_hits_misses_and_full_tables() {
        const NAMES: [&str; 5] = ["ostm", "gpio", "gic", "uart", "overflow"];
        let mut before = [("", 0u64, 0u64); 4];
        let mut after = before;
        let mut last = [usize::MAX; 2];
        let mut random = 12345u64;
        for i in 0..10_000 {
            random ^= random << 13; random ^= random >> 7; random ^= random << 17;
            let name = NAMES[random as usize % NAMES.len()];
            if let Some(e) = before.iter_mut().find(|e| e.1 == 0 || core::ptr::eq(e.0, name)) {
                *e = (name, e.1 + 1, e.2 + i);
            }
            account_device(&mut after, &mut last, name, i);
            assert_eq!(after, before);
        }
        let mut empty = [];
        account_device(&mut empty, &mut last, "none", 1);
    }
}
