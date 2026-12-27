//! Passive Main 1.45 paint-admission evidence. No guest flags are changed.
pub const GATE: u32 = 0x2020_14b8;
pub const PAINT: u32 = 0x0800_0a20;
pub const MAINTENANCE: u32 = 0x2005_b0bc;
pub const BUILDER_CLEAR: u32 = 0x2005_a940;

/// Completed RF inputs, consumed by Main before it exports a CS2 row.
pub const RF_READY: [u32; 2] = [0x2086_7103, 0x2086_73cb];
pub const SCOPE_READY: u32 = 0x0800_00b8;

/// Exact transitions, including handshakes completed between timer samples.
/// The caller supplies the owning CPU's radio time, never the wall clock.
#[derive(Default, Debug)]
pub struct ScopeTrace {
    pub imported: [u64; 2],
    pub dirty: u64,
    pub published: u64,
    pub consumed: u64,
    pub first_ns: Option<u64>,
    pub last_ns: u64,
    pub last_pc: u32,
}
impl ScopeTrace {
    pub fn store(&mut self, pc: u32, addr: u32, size: u8, old: u32, value: u32, ns: u64) {
        for target in [RF_READY[0], RF_READY[1], GATE, SCOPE_READY] {
            let offset = target.wrapping_sub(addr);
            if offset >= u32::from(size.min(4)) { continue; }
            let before = (old >> (8 * offset)) as u8;
            let after = (value >> (8 * offset)) as u8;
            match target {
                a if a == RF_READY[0] || a == RF_READY[1] => {
                    if before != 0 && after == 0 {
                        self.imported[usize::from(a == RF_READY[1])] += 1;
                    }
                }
                GATE => {
                    if before & 0x20 == 0 && after & 0x20 != 0 { self.dirty += 1; }
                }
                SCOPE_READY => {
                    if before == 0 && after == 1 { self.published += 1; }
                    else if before == 1 && after == 0 { self.consumed += 1; }
                    else { continue; }
                    self.first_ns.get_or_insert(ns);
                    self.last_ns = ns;
                    self.last_pc = pc;
                }
                _ => unreachable!(),
            }
        }
    }
}

#[derive(Default, Debug)]
pub struct Trace {
    pub stores: u64,
    pub gate_writes: u64,
    pub rises: u64,
    pub clears: u64,
    pub checks: u64,
    pub eligible: u64,
    pub waiting_paint: u64,
    pub paints: u64,
    pub acks: u64,
    pub last_set: u32,
    pub last_clear: u32,
    pub last_paint: u32,
    pub last_ack: u32,
}
impl Trace {
    /// An already decoded store, before committing its original value.
    /// Handle byte/halfword/word overlap; unrelated stores only count load.
    pub fn store(&mut self, pc: u32, addr: u32, size: u8, old: u32, value: u32, paint: u8) {
        self.stores += 1;
        for target in [GATE, PAINT] {
            let offset = target.wrapping_sub(addr);
            if offset >= u32::from(size.min(4)) { continue; }
            let before = (old >> (8 * offset)) as u8;
            let after = (value >> (8 * offset)) as u8;
            if target == GATE {
                self.gate_writes += 1;
                if before & 0x40 == 0 && after & 0x40 != 0 {
                    self.rises += 1;
                    self.last_set = pc;
                }
                if before & 0x40 != 0 && after & 0x40 == 0 {
                    self.clears += 1;
                    self.last_clear = pc;
                }
                if pc == MAINTENANCE {
                    self.checks += 1;
                    if after & 0x40 != 0 {
                        if paint == 0 { self.eligible += 1; }
                        else { self.waiting_paint += 1; }
                    }
                }
            } else {
                if after == 2 && before != 2 {
                    self.paints += 1;
                    self.last_paint = pc;
                }
                if before == 2 && after == 0 {
                    self.acks += 1;
                    self.last_ack = pc;
                }
            }
        }
    }
}

/// Preserve every neighboring mapping while protecting just the two data
/// pages. Main's normal profile already uses all four original L3 tables.
#[cfg(feature = "gate-trace")]
pub fn protect(t: &mut hv_core::stage2::Tables, cs2_pa: u64, gate_pa: Option<u64>) -> Result<(), &'static str> {
    use hv_core::stage2::{Attr, Mem};
    if let Some(pa) = gate_pa {
        t.split(0x2020_1000)?;
        t.map_page(0x2020_1000, pa, Attr { mem: Mem::Normal, write: false, no_exec: false })?;
    }
    t.map_page(0x0800_0000, cs2_pa, Attr { mem: Mem::Normal, write: false, no_exec: true })
}

#[cfg(feature = "gate-trace")]
pub fn protect_rf(t: &mut hv_core::stage2::Tables, pa: u64) -> Result<(), &'static str> {
    use hv_core::stage2::{Attr, Mem};
    // The font-metrics page already splits this 2 MiB block on Main.
    t.map_page(0x2086_7000, pa, Attr { mem: Mem::Normal, write: false, no_exec: false })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn scope_transitions_survive_complete_handshakes_between_samples() {
        let mut main = ScopeTrace::default();
        let mut sub = ScopeTrace::default();
        // Word stores may cover the flags; unrelated/initializing stores
        // must not count as an acquisition or a completed row.
        main.store(1, RF_READY[0] - 3, 4, 0x01000000, 0, 10);
        main.store(2, RF_READY[1], 1, 1, 0, 11);
        main.store(3, RF_READY[0], 1, 0, 0, 12);
        main.store(4, GATE, 1, 0x40, 0x60, 13);
        main.store(5, GATE, 1, 0x60, 0x60, 14);
        main.store(6, SCOPE_READY, 2, 0x100, 0x101, 20);
        sub.store(7, SCOPE_READY, 2, 0x101, 0, 21);
        sub.store(8, SCOPE_READY, 1, 0, 0, 22);
        assert_eq!(main.imported, [1, 1]);
        assert_eq!((main.dirty, main.published, sub.consumed), (1, 1, 1));
        assert_eq!((main.first_ns, sub.last_ns, sub.last_pc), (Some(20), 21, 7));
    }
    #[test]
    #[cfg(feature = "gate-trace")]
    fn main_profile_has_capacity_and_keeps_neighbors_mapped() {
        use hv_core::stage2::{Attr, Mem, Tables, PAGE};
        let mut t = std::boxed::Box::new(Tables::new());
        let rw = Attr { mem: Mem::Normal, write: true, no_exec: false };
        t.map(0x2000_0000, 0x4000_0000, 10 << 20, rw).unwrap();
        t.split(0x2000_5000).unwrap();
        t.split(0x2086_9000).unwrap();
        t.map_page(0xe820_2000, 0xff84_6000, rw).unwrap();
        for n in 0..16 { t.map_page(0x0800_0000+n*PAGE, 0x5000_0000+n*PAGE, rw).unwrap(); }
        protect(&mut t, 0x5000_0000, Some(0x4020_1000)).unwrap();
        protect_rf(&mut t, 0x4086_7000).unwrap();
        for addr in [0x2000_5000, 0x2020_0000, 0x2020_1000, 0x2020_2000, 0x203f_f000, 0x2086_9000] {
            assert_eq!(t.translate(addr), Some(addr + 0x2000_0000));
        }
        assert_eq!(t.translate(0x0800_1000), Some(0x5000_1000));
        assert_eq!(t.translate(0x0801_0000), None);
        let desc = |pa| *t.l3.iter().flatten().find(|&&d| d & 0x0000_ffff_ffff_f000 == pa).unwrap();
        assert_eq!((desc(0x4020_1000) >> 6) & 3, 1);
        assert_eq!((desc(0x4020_2000) >> 6) & 3, 3);
        assert_eq!((desc(0x5000_0000) >> 6) & 3, 1);
        assert_eq!((desc(0x5000_1000) >> 6) & 3, 3);
        assert_eq!((desc(0x4086_7000) >> 6) & 3, 1);
        assert_eq!((desc(0x4086_8000) >> 6) & 3, 3);
    }
    #[test]
    fn dirty_consumed_between_samples_and_peer_ack_are_retained() {
        let mut main = Trace::default();
        let mut sub = Trace::default();
        // A setter, a busy-paint poll, an eligible poll, and the native clear.
        main.store(0x2009_0b6c, GATE, 1, 0, 0x40, 2);
        main.store(MAINTENANCE, GATE, 1, 0x40, 0x50, 2);
        main.store(MAINTENANCE, GATE, 1, 0x50, 0x50, 0);
        main.store(BUILDER_CLEAR, GATE, 1, 0x50, 0x10, 0);
        main.store(0x2005_b030, PAINT, 1, 0, 2, 0);
        sub.store(0x2000_9bb0, PAINT, 1, 2, 0, 2);
        assert_eq!((main.rises, main.clears, main.checks, main.eligible, main.waiting_paint), (1, 1, 2, 1, 1));
        assert_eq!((main.paints, sub.acks), (1, 1));
        assert_eq!((main.last_set, main.last_clear, sub.last_ack), (0x2009_0b6c, BUILDER_CLEAR, 0x2000_9bb0));
    }
    #[test]
    fn overlapping_stores_and_unrelated_bits_do_not_invent_progress() {
        let mut t = Trace::default();
        t.store(1, GATE - 1, 4, 0, 0x4000, 0);
        t.store(2, GATE, 1, 0x40, 0x60, 0);
        t.store(3, GATE - 1, 1, 0, 0x40, 0);
        t.store(4, PAINT - 1, 2, 0, 0x200, 0);
        t.store(5, PAINT, 1, 2, 2, 2);
        assert_eq!((t.rises, t.clears, t.checks, t.paints), (1, 0, 0, 1));
    }
}
