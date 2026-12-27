//! Instruction fetches that see the guest's latest stores, while the
//! guest's own instruction cache is off.
//!
//! A Cortex-A9 with SCTLR.I=0 fetches every instruction from memory, so a
//! guest may copy code into RAM, `dsb` and branch to it with no
//! instruction-cache maintenance at all, and on silicon that is correct.
//! Under hv the guest runs natively on an A72 whose instruction cache is
//! always in use: with HCR_EL2.DC, stage 1 off makes the guest's fetches
//! Normal write-back as well as its data, and SCTLR.I does not change that.
//! A line fetched from an address before the guest rewrote it stays in the
//! A72's instruction cache and runs again. That is not hypothetical: the
//! OHS M1 image's snapshot loader copied new code to 0x0c7fe000 and branched
//! to it ~90 s after another image's trampoline had run there, and the A72
//! executed the trampoline (run 20261212-090855-ic9700-m1-ss-j1d-watch:
//! "data abort without a syndrome at PC 0x0c7fe008", where memory holds
//! `mov r9, r1`).
//!
//! What was not done, and why:
//!  - HCR_EL2.ID (non-cacheable stage-2 fetches) alone reads DRAM, but the
//!    guest's stores are write-back (HCR.DC, which the C library's
//!    LDREX/STREX needs) and sit dirty in the data cache, so it fetches
//!    stale memory instead of a stale line. Adding HCR.CD makes all guest
//!    data non-cacheable: the uncached cost model already charges for
//!    that slowness, so it would be paid twice, and exclusives on
//!    non-cacheable memory depend on a global monitor the BCM2711 does not
//!    promise.
//!  - Cleaning all of RAM and invalidating at every guest branch is not
//!    trappable.
//!
//! What is done: write-xor-execute per 4 KB page of guest RAM, at stage 2,
//! while the guest's SCTLR.I is 0. Only a page the guest has fetched from
//! can hold stale instruction lines, so a page is in one of two states:
//!  - written (stage 2 RW, XN): the guest's fetch from it faults; hv cleans
//!    the page to the point of unification, invalidates its instruction
//!    lines and makes it executable (`exec_fault`);
//!  - executed (stage 2 RO, X): the guest's store to it faults; hv makes it
//!    written again and retries the store (`write_fault`).
//!    No page is ever writable and executable at once, so no fetch can find
//!    a line older than the last store. Bus masters (the DMAC, E-DMAC, 2D
//!    engine models) write through hv, not stage 2: `GuestRam` publishes
//!    what they write into an executed page line by line (`bus_wrote`).
//!    With SCTLR.I=1 nothing here applies; the guest does its own
//!    maintenance, as on silicon.
//!
//! The state lives in a static rather than in hv's Vm so that `GuestRam`,
//! which the device models hold, can see it.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::Relaxed};

pub const PAGE: u32 = 4096;
/// Pages tracked at most: 32 MB (the IC-9700's 10 MB plus 8 MB of CS3).
pub const MAX_PAGES: usize = 8192;
const REGIONS: usize = 2;
const PINS: usize = 2;

pub struct FetchPages {
    active: AtomicBool,
    /// (first IPA, pages) per region; the bitmap holds them in order.
    regions: [(AtomicU32, AtomicU32); REGIONS],
    /// Pages left alone whatever the policy (a test's guard page).
    pinned: [AtomicU32; PINS],
    exec: [AtomicU64; MAX_PAGES / 64],
    /// Pages made executable after a fetch fault.
    pub exec_faults: AtomicU64,
    /// Executed pages made writable again after a store fault.
    pub write_faults: AtomicU64,
    /// Bus-master writes into an executed page published line by line.
    pub bus_syncs: AtomicU64,
    /// Stores whose own instruction shared the executed page they wrote,
    /// performed in hv and published rather than flipped (would livelock).
    pub self_page_stores: AtomicU64,
}

/// The one hv uses.
pub static PAGES: FetchPages = FetchPages::new();

impl FetchPages {
    pub const fn new() -> Self {
        Self {
            active: AtomicBool::new(false),
            regions: [const { (AtomicU32::new(0), AtomicU32::new(0)) }; REGIONS],
            pinned: [const { AtomicU32::new(u32::MAX) }; PINS],
            exec: [const { AtomicU64::new(0) }; MAX_PAGES / 64],
            exec_faults: AtomicU64::new(0),
            write_faults: AtomicU64::new(0),
            bus_syncs: AtomicU64::new(0),
            self_page_stores: AtomicU64::new(0),
        }
    }

    /// The guest RAM to track, as (IPA, bytes), each page-aligned.
    pub fn set_regions(&self, r: &[(u32, u32)]) -> Result<(), &'static str> {
        if r.len() > REGIONS {
            return Err("fetchcoh: too many regions");
        }
        let mut total = 0usize;
        for (n, slot) in self.regions.iter().enumerate() {
            let (ipa, len) = r.get(n).copied().unwrap_or((0, 0));
            if ipa % PAGE != 0 || len % PAGE != 0 {
                return Err("fetchcoh: region not page-aligned");
            }
            total += (len / PAGE) as usize;
            slot.0.store(ipa, Relaxed);
            slot.1.store(len / PAGE, Relaxed);
        }
        if total > MAX_PAGES {
            return Err("fetchcoh: more RAM than the bitmap covers");
        }
        Ok(())
    }

    /// Keep the page holding `ipa` out of the policy (its own stage-2
    /// attributes belong to somebody else).
    pub fn pin(&self, ipa: u32) -> Result<(), &'static str> {
        let page = ipa & !(PAGE - 1);
        for p in &self.pinned {
            if p.compare_exchange(u32::MAX, page, Relaxed, Relaxed).is_ok() {
                return Ok(());
            }
        }
        Err("fetchcoh: too many pinned pages")
    }

    fn index(&self, ipa: u32) -> Option<usize> {
        let page = ipa & !(PAGE - 1);
        if self.pinned.iter().any(|p| p.load(Relaxed) == page) {
            return None;
        }
        let mut first = 0;
        for (base, pages) in &self.regions {
            let (base, pages) = (base.load(Relaxed), pages.load(Relaxed));
            let n = ipa.wrapping_sub(base) / PAGE;
            if ipa >= base && n < pages {
                return Some(first + n as usize);
            }
            first += pages as usize;
        }
        None
    }

    fn bit(&self, i: usize) -> bool {
        self.exec[i / 64].load(Relaxed) & (1 << (i % 64)) != 0
    }

    fn set_bit(&self, i: usize, on: bool) {
        if on {
            self.exec[i / 64].fetch_or(1 << (i % 64), Relaxed);
        } else {
            self.exec[i / 64].fetch_and(!(1 << (i % 64)), Relaxed);
        }
    }

    pub fn active(&self) -> bool {
        self.active.load(Relaxed)
    }

    /// The guest fetches from memory from now on. Every tracked page starts
    /// written: the caller makes all of them RW/XN (`pages`, `attr`).
    pub fn activate(&self) {
        for w in &self.exec {
            w.store(0, Relaxed);
        }
        self.active.store(true, Relaxed);
    }

    /// The guest's instruction cache is on again, or it is rebooting:
    /// stage 2 goes back to whatever the caller decides.
    pub fn deactivate(&self) {
        self.active.store(false, Relaxed);
        for w in &self.exec {
            w.store(0, Relaxed);
        }
    }

    /// A stage-2 instruction abort at `ipa`. If it is a written page, it
    /// becomes executed and its page IPA is returned: the caller publishes
    /// it (clean to PoU, invalidate instruction lines) BEFORE making it
    /// RO/X, then retries the fetch. None: not ours.
    pub fn exec_fault(&self, ipa: u32) -> Option<u32> {
        if !self.active() {
            return None;
        }
        let i = self.index(ipa)?;
        if self.bit(i) {
            return None;
        }
        self.set_bit(i, true);
        self.exec_faults.fetch_add(1, Relaxed);
        Some(ipa & !(PAGE - 1))
    }

    /// A stage-2 write permission fault at `ipa`. If it is an executed
    /// page, it becomes written and its page IPA is returned: the caller
    /// makes it RW/XN and retries the store. None: not ours.
    pub fn write_fault(&self, ipa: u32) -> Option<u32> {
        if !self.active() {
            return None;
        }
        let i = self.index(ipa)?;
        if !self.bit(i) {
            return None;
        }
        self.set_bit(i, false);
        self.write_faults.fetch_add(1, Relaxed);
        Some(ipa & !(PAGE - 1))
    }

    /// Whether a write to `ipa` must be published to instruction fetches by
    /// the writer itself: the page is executable, so no fault will.
    pub fn executed(&self, ipa: u32) -> bool {
        self.active() && self.index(ipa).is_some_and(|i| self.bit(i))
    }

    /// Stage-2 (write, no_exec) for a tracked page under the current state.
    pub fn attr(&self, ipa: u32) -> (bool, bool) {
        match self.index(ipa) {
            Some(i) if self.active() => {
                let x = self.bit(i);
                (!x, !x)
            }
            _ => (true, false),
        }
    }

    /// Every tracked page's IPA, pinned pages left out.
    pub fn pages(&self) -> impl Iterator<Item = u32> + '_ {
        self.regions.iter().flat_map(move |(base, pages)| {
            let base = base.load(Relaxed);
            (0..pages.load(Relaxed)).map(move |n| base + n * PAGE)
        }).filter(move |&p| self.index(p).is_some())
    }

    /// Bus-master bytes `[ipa, ipa+len)` just landed: every part of them in
    /// an executed page has to reach instruction fetches now. `publish`
    /// gets each such (IPA, length) span, at most a page each.
    pub fn bus_wrote(&self, ipa: u32, len: usize, mut publish: impl FnMut(u32, usize)) {
        if !self.active() || len == 0 {
            return;
        }
        let end = ipa as u64 + len as u64;
        let mut at = ipa as u64;
        while at < end {
            let next = ((at | (PAGE as u64 - 1)) + 1).min(end);
            if self.executed(at as u32) {
                self.bus_syncs.fetch_add(1, Relaxed);
                publish(at as u32, (next - at) as usize);
            }
            at = next;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RAM: u32 = 0x2000_0000;
    const CS3: u32 = 0x0c00_0000;

    fn ic9700() -> FetchPages {
        let p = FetchPages::new();
        p.set_regions(&[(RAM, 10 << 20), (CS3, 8 << 20)]).unwrap();
        p
    }

    /// The failure this exists for, as a sequence: a page runs, the guest
    /// copies new code over it, then branches there. The copy has to
    /// fault (the page is executable), and the branch has to fault again
    /// (the page is now only writable) so hv publishes it first.
    #[test]
    fn code_rewritten_after_it_ran_is_published_before_it_runs_again() {
        let p = ic9700();
        p.activate();
        let code = 0x0c7f_e008;
        assert_eq!(p.attr(code), (true, true), "starts written: RW, XN");
        assert_eq!(p.exec_fault(code), Some(0x0c7f_e000), "first fetch publishes");
        assert_eq!(p.attr(code), (false, false), "then RO, executable");
        assert_eq!(p.exec_fault(code), None, "an executable page is not ours to fault");
        // ~90 s later: the memcpy of the next image's code.
        assert_eq!(p.write_fault(0x0c7f_e000), Some(0x0c7f_e000));
        assert_eq!(p.attr(code), (true, true));
        assert_eq!(p.write_fault(0x0c7f_e004), None, "already writable");
        // dsb; bx: published again before a single instruction runs.
        assert_eq!(p.exec_fault(code), Some(0x0c7f_e000));
        assert_eq!(p.exec_faults.load(Relaxed), 2);
        assert_eq!(p.write_faults.load(Relaxed), 1);
    }

    /// No page is ever both writable and executable while active.
    #[test]
    fn never_writable_and_executable_together() {
        let p = ic9700();
        p.activate();
        for ipa in [RAM, RAM + 0x5123, CS3 + (8 << 20) - 4] {
            for step in 0..4 {
                let (w, nx) = p.attr(ipa);
                assert!(!(w && !nx), "page {ipa:#x} RW+X after step {step}");
                if step % 2 == 0 { p.exec_fault(ipa); } else { p.write_fault(ipa); }
            }
        }
    }

    /// With the guest's instruction cache on (or before it is ever off),
    /// nothing is tracked: the guest maintains its own caches, as on an A9.
    #[test]
    fn inactive_tracks_nothing() {
        let p = ic9700();
        assert_eq!(p.exec_fault(RAM), None);
        assert_eq!(p.write_fault(RAM), None);
        assert_eq!(p.attr(RAM), (true, false));
        p.activate();
        p.exec_fault(RAM);
        p.deactivate();
        assert_eq!(p.attr(RAM), (true, false));
        assert!(!p.executed(RAM));
        // Reactivating forgets what ran before: the caller has just
        // published all of RAM and made every page XN again.
        p.activate();
        assert_eq!(p.attr(RAM), (true, true));
    }

    #[test]
    fn outside_ram_and_pinned_pages_are_not_ours() {
        let p = ic9700();
        p.pin(CS3 + 0x1234).unwrap();
        p.activate();
        assert_eq!(p.exec_fault(0x1800_0000), None, "flash");
        assert_eq!(p.exec_fault(RAM + (10 << 20)), None, "past RAM");
        assert_eq!(p.exec_fault(CS3 + 0x1ffc), None, "pinned");
        assert_eq!(p.pages().count(), (18 << 20) / PAGE as usize - 1);
        assert!(p.pages().all(|a| a != CS3 + 0x1000));
        assert_eq!(p.exec_fault(CS3 + 0x2000), Some(CS3 + 0x2000));
    }

    /// DMA into a page that is executing has no fault to catch it; the
    /// writer publishes exactly the parts of the transfer that land in
    /// executed pages, split at page boundaries.
    #[test]
    fn bus_writes_publish_only_executed_pages() {
        let p = ic9700();
        let mut seen = Vec::new();
        p.bus_wrote(RAM, 64, |a, n| seen.push((a, n)));
        assert!(seen.is_empty(), "inactive");
        p.activate();
        p.exec_fault(RAM + 0x1000);
        p.exec_fault(RAM + 0x3000);
        p.bus_wrote(RAM + 0xff0, 0x2020, |a, n| seen.push((a, n)));
        assert_eq!(seen, [(RAM + 0x1000, 0x1000), (RAM + 0x3000, 0x10)]);
        seen.clear();
        p.bus_wrote(RAM + 0x3ffc, 8, |a, n| seen.push((a, n)));
        assert_eq!(seen, [(RAM + 0x3ffc, 4)]);
        assert_eq!(p.bus_syncs.load(Relaxed), 3);
    }

    #[test]
    fn regions_are_checked() {
        let p = FetchPages::new();
        assert!(p.set_regions(&[(RAM + 1, 4096)]).is_err());
        assert!(p.set_regions(&[(RAM, 64 << 20)]).is_err());
        assert!(p.set_regions(&[(0, 4096), (4096, 4096), (8192, 4096)]).is_err());
    }
}
