//! Firmware-free diagnostic primitives. Single writer per ring; readers use
//! atomic records and bounded sequence retries, never hold the guest core.
use crate::vcpu::{Frame, x_index};
use core::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering::*};
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Record {
    pub ticks: u64,
    pub pc: u32,
    pub addr: u32,
    pub value: u32,
    pub extra: u32,
    pub kind: u8,
    pub guest: u8,
    pub core: u8,
    pub width: u8,
}
impl Record {
    pub const SIZE: usize = 32;
    pub fn encode(self, b: &mut [u8]) {
        b[..8].copy_from_slice(&self.ticks.to_le_bytes());
        b[8..12].copy_from_slice(&[self.guest, self.core, self.kind, self.width]);
        for (chunk, v) in b[12..32]
            .chunks_exact_mut(4)
            .zip([self.pc, self.addr, self.value, self.extra, 0])
        {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
    }
    fn words(self) -> [u64; 4] {
        [
            self.ticks,
            self.pc as u64
                | ((self.guest as u64
                    | ((self.core as u64) << 8)
                    | ((self.kind as u64) << 16)
                    | ((self.width as u64) << 24))
                    << 32),
            self.addr as u64 | ((self.value as u64) << 32),
            self.extra as u64,
        ]
    }
    fn from_words(w: [u64; 4]) -> Self {
        Self {
            ticks: w[0],
            pc: w[1] as u32,
            guest: (w[1] >> 32) as u8,
            core: (w[1] >> 40) as u8,
            kind: (w[1] >> 48) as u8,
            width: (w[1] >> 56) as u8,
            addr: w[2] as u32,
            value: (w[2] >> 32) as u32,
            extra: w[3] as u32,
        }
    }
}
struct Slot {
    seq: AtomicU64,
    words: [AtomicU64; 4],
}
impl Slot {
    const fn new() -> Self {
        Self {
            seq: AtomicU64::new(0),
            words: [const { AtomicU64::new(0) }; 4],
        }
    }
}
pub struct Ring<const N: usize> {
    head: AtomicU64,
    slots: [Slot; N],
}
impl<const N: usize> Ring<N> {
    pub const fn new() -> Self {
        assert!(N > 0);
        Self {
            head: AtomicU64::new(0),
            slots: [const { Slot::new() }; N],
        }
    }
    /// One owner core calls push. No locks, allocation, or cross-core waits.
    pub fn push(&self, r: Record) {
        let n = self.head.load(Relaxed);
        let s = &self.slots[n as usize % N];
        s.seq.store(n.wrapping_mul(2) | 1, SeqCst);
        for (a, w) in s.words.iter().zip(r.words()) {
            a.store(w, SeqCst);
        }
        s.seq.store(n.wrapping_mul(2).wrapping_add(2), SeqCst);
        self.head.store(n + 1, Release);
    }
    pub fn head(&self) -> u64 {
        self.head.load(Acquire)
    }
    pub fn get(&self, n: u64) -> Option<Record> {
        let s = &self.slots[n as usize % N];
        let expected = n.wrapping_mul(2).wrapping_add(2);
        if s.seq.load(SeqCst) != expected {
            return None;
        }
        let words = core::array::from_fn(|i| s.words[i].load(SeqCst));
        (s.seq.load(SeqCst) == expected).then(|| Record::from_words(words))
    }
}
impl<const N: usize> Default for Ring<N> {
    fn default() -> Self {
        Self::new()
    }
}
#[derive(Clone, Copy, Default, Debug)]
pub struct Snapshot {
    pub ticks: u64,
    pub r: [u32; 16],
    pub cpsr: u32,
    pub state: u32,
    pub trap: u32,
    pub exits: u64,
    pub injected: u64,
    pub stuck_pc: u32,
    pub stuck_ticks: u64,
}
pub struct Published {
    seq: AtomicU32,
    words: [AtomicU64; 16],
}
impl Published {
    pub const fn new() -> Self {
        Self {
            seq: AtomicU32::new(0),
            words: [const { AtomicU64::new(0) }; 16],
        }
    }
    pub fn store(&self, s: Snapshot) {
        let n = self.seq.load(Relaxed);
        self.seq.store(n.wrapping_add(1), SeqCst);
        let mut words = [0u64; 16];
        words[0] = s.ticks;
        for i in 0..8 {
            words[i + 1] = s.r[2 * i] as u64 | ((s.r[2 * i + 1] as u64) << 32);
        }
        words[9] = s.cpsr as u64 | ((s.state as u64) << 32);
        words[10] = s.trap as u64 | ((s.stuck_pc as u64) << 32);
        words[11] = s.exits;
        words[12] = s.injected;
        words[13] = s.stuck_ticks;
        for (a, w) in self.words.iter().zip(words) {
            a.store(w, SeqCst);
        }
        self.seq.store(n.wrapping_add(2), SeqCst);
    }
    pub fn load(&self) -> Option<Snapshot> {
        for _ in 0..3 {
            let n = self.seq.load(SeqCst);
            if n & 1 != 0 {
                continue;
            }
            let w: [u64; 16] = core::array::from_fn(|i| self.words[i].load(SeqCst));
            if self.seq.load(SeqCst) != n {
                continue;
            }
            return Some(Snapshot {
                ticks: w[0],
                r: core::array::from_fn(|i| (w[1 + i / 2] >> (32 * (i % 2))) as u32),
                cpsr: w[9] as u32,
                state: (w[9] >> 32) as u32,
                trap: w[10] as u32,
                stuck_pc: (w[10] >> 32) as u32,
                exits: w[11],
                injected: w[12],
                stuck_ticks: w[13],
            });
        }
        None
    }
}
impl Snapshot {
    pub fn frame(f: &Frame) -> Self {
        Self {
            r: core::array::from_fn(|i| {
                if i == 15 {
                    f.pc()
                } else {
                    f.x[x_index(f.spsr, i as u8)] as u32
                }
            }),
            cpsr: f.spsr as u32 & !((1<<21)|(1<<20)),
            ..Self::default()
        }
    }
}
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Filter {
    pub start: u32,
    pub len: u32,
}
impl Filter {
    pub fn contains(&self, addr: u32, width: u8) -> bool {
        self.len != 0
            && (addr as u64) < self.start as u64 + self.len as u64
            && (addr as u64 + width as u64) > self.start as u64
    }
}
/// Exact histogram of a caller-sorted work buffer, highest counts first.
pub fn histogram<const N: usize>(pcs: &mut [u32]) -> [(u32, u32); N] {
    pcs.sort_unstable();
    let mut top = [(0, 0); N];
    let mut at = 0;
    while at < pcs.len() {
        let pc = pcs[at];
        let begin = at;
        while at < pcs.len() && pcs[at] == pc {
            at += 1;
        }
        let count = (at - begin) as u32;
        if let Some(i) = top
            .iter()
            .position(|&(p, n)| count > n || (count == n && pc < p))
        {
            for k in (i + 1..N).rev() {
                top[k] = top[k - 1];
            }
            top[i] = (pc, count);
        }
    }
    top
}
#[derive(Default)]
pub struct Catcher {
    range: Option<(u32, u64)>,
    reported: bool,
    abort_mode: bool,
    leaf: bool,
}
impl Catcher {
    pub const fn new() -> Self {
        Self {
            range: None,
            reported: false,
            abort_mode: false,
            leaf: false,
        }
    }
    /// A range must have a continuous sequence of recent samples. Sleeping
    /// guests and sampling gaps do not count as firmware stalls.
    pub fn sample(
        &mut self,
        t: u64,
        pc: u32,
        window: u32,
        limit: u64,
        sleeping: bool,
        gap: bool,
    ) -> Option<&'static str> {
        if sleeping || gap || limit == 0 {
            self.range = None;
            self.reported = false;
            return None;
        }
        let base = pc & !(window.next_power_of_two().max(4) - 1);
        if self.range.is_none_or(|r| r.0 != base) {
            self.range = Some((base, t));
            self.reported = false;
        }
        if !self.reported && t.saturating_sub(self.range.unwrap().1) >= limit {
            self.reported = true;
            Some("stuck")
        } else {
            None
        }
    }
    pub fn range(&self, t: u64) -> (u32, u64) {
        self.range.map_or((0, 0), |(p, s)| (p, t.saturating_sub(s)))
    }
    pub fn fault(&mut self, cpsr: u32, pc: u32, leaf: u32) -> Option<&'static str> {
        let abort = cpsr & 31 == 0x17;
        let halt = leaf != 0 && pc & !1 == leaf & !1;
        let reason = if abort && !self.abort_mode {
            Some("abort")
        } else if halt && !self.leaf {
            Some("halt-leaf")
        } else {
            None
        };
        self.abort_mode = abort;
        self.leaf = halt;
        reason
    }
}
/// Optional GIC observer, installed once before either guest starts.
static IRQ_HOOK: AtomicUsize = AtomicUsize::new(0);
pub fn set_irq_hook(h: fn(u8, u32, u32)) {
    IRQ_HOOK.store(h as usize, Release);
}
pub fn irq_event(kind: u8, id: u32, value: u32) {
    let p = IRQ_HOOK.load(Relaxed);
    if p != 0 {
        let h: fn(u8, u32, u32) = unsafe { core::mem::transmute(p) };
        h(kind, id, value);
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rings_wrap_without_torn_or_stale_records() {
        let r = Ring::<3>::new();
        assert!(r.get(0).is_none());
        for i in 0..9 {
            r.push(Record {
                ticks: i,
                pc: i as u32,
                guest: 1,
                kind: 2,
                ..Record::default()
            });
        }
        assert!(r.get(5).is_none());
        for i in 6..9 {
            assert_eq!(r.get(i).unwrap().pc, i as u32);
        }
    }
    #[test]
    fn filter_intersections_are_half_open_and_do_not_wrap() {
        let f = Filter {
            start: 0xfffffff0,
            len: 16,
        };
        assert!(f.contains(0xfffffff0, 1));
        assert!(!f.contains(0, 4));
        let f = Filter { start: 100, len: 4 };
        assert!(f.contains(99, 2));
        assert!(!f.contains(104, 1));
    }
    #[test]
    fn histogram_is_exact_and_sorted() {
        assert_eq!(
            histogram::<3>(&mut [4, 8, 4, 8, 8, 12]),
            [(8, 3), (4, 2), (12, 1)]
        );
    }
    #[test]
    fn catcher_needs_continuity_and_fires_once() {
        let mut c = Catcher::default();
        assert_eq!(c.sample(0, 0x200abaa0, 256, 10, false, false), None);
        assert_eq!(
            c.sample(11, 0x200abaf0, 256, 10, false, false),
            Some("stuck")
        );
        assert_eq!(c.sample(12, 0x200abaa4, 256, 10, false, false), None);
        c.sample(13, 0, 256, 10, true, false);
        assert_eq!(c.sample(30, 0x200abaa0, 256, 10, false, false), None);
        assert_eq!(c.fault(0x17, 0, 0), Some("abort"));
        assert_eq!(c.fault(0x17, 0, 0), None);
        assert_eq!(c.fault(0x13, 0x20061268, 0x20061268), Some("halt-leaf"));
    }
    #[test]
    fn snapshot_keeps_banked_sp_and_lr() {
        let mut f = Frame::reset(7, 0x12);
        f.spsr |= (1<<21)|(1<<20);
        f.x[17] = 12;
        f.x[16] = 14;
        let p = Published::new();
        p.store(Snapshot::frame(&f));
        let s = p.load().unwrap();
        assert_eq!((s.r[13], s.r[14], s.r[15]), (12, 14, 7));
        assert_eq!(s.cpsr & ((1<<21)|(1<<20)),0);
    }
    #[test]
    fn simultaneous_readers_accept_only_complete_records_and_snapshots() {
        use std::{sync::{Arc,Barrier},thread};
        use core::sync::atomic::AtomicBool;
        let ring=Arc::new(Ring::<4>::new());let snapshot=Arc::new(Published::new());
        let done=Arc::new(AtomicBool::new(false));let barrier=Arc::new(Barrier::new(2));
        let (r,p,d,b)=(ring.clone(),snapshot.clone(),done.clone(),barrier.clone());
        let writer=thread::spawn(move || {b.wait();for n in 1..20000u64 {
            r.push(Record{ticks:n,pc:n as u32,addr:!(n as u32),value:n as u32^0xa5,..Record::default()});
            p.store(Snapshot{ticks:n,r:[n as u32;16],cpsr:n as u32^0xf000,..Snapshot::default()});
        }d.store(true,Release);});
        barrier.wait();loop {
            let end=ring.head();if end!=0 {if let Some(r)=ring.get(end-1) {
                assert_eq!((r.ticks,r.pc,r.addr,r.value),(end,end as u32,!(end as u32),end as u32^0xa5));
            }}
            if let Some(s)=snapshot.load(){if s.ticks!=0 {assert_eq!(s.r,[s.ticks as u32;16]);assert_eq!(s.cpsr,s.ticks as u32^0xf000);}}
            if done.load(Acquire){break;}
        }writer.join().unwrap();
    }

}
