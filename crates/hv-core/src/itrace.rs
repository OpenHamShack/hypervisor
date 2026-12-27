//! Bounded instruction windows, sharing pidebug's event encoding. One owner
//! writes; configuration/dump clients never touch the owner's cursor.
use crate::diagnostics::{Filter, Record, Ring};
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::*};

pub const HEADER: usize = 64;
pub const PC: u8 = 12;
pub const IRQ: u8 = 13;
pub const TIMER: u8 = 14;
pub const IDLE: u32 = 0;
const CONFIGURING: u32 = 1;
pub const ARMED: u32 = 2;
pub const ACTIVE: u32 = 3;
pub const DONE: u32 = 4;
const READING: u32 = 5;
pub const BOOT: u32 = 0;
pub const NOW: u32 = 1;
pub const ADDRESS: u32 = 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    pub instructions: u32,
    pub seconds: u32,
    pub trigger: u32,
    pub pc: u32,
    pub start: u32,
    pub len: u32,
}
#[derive(Default)]
pub struct Cursor {
    pending: Option<(u32, u32)>,
    count: u32,
    mode: u32,
}
impl Cursor {
    pub const fn new() -> Self {
        Self {
            pending: None,
            count: 0,
            mode: 0,
        }
    }
}
pub struct Trace<const N: usize> {
    state: AtomicU32,
    config: [AtomicU32; 6],
    first: AtomicU64,
    until: AtomicU64,
    reason: AtomicU32,
    instructions: AtomicU32,
    ring: Ring<N>,
}
pub struct Frozen<'a, const N: usize>(&'a Trace<N>);
impl<const N: usize> Drop for Frozen<'_, N> {
    fn drop(&mut self) {
        self.0.state.store(DONE, Release);
    }
}
impl<const N: usize> Trace<N> {
    pub const fn new() -> Self {
        Self {
            state: AtomicU32::new(IDLE),
            config: [const { AtomicU32::new(0) }; 6],
            first: AtomicU64::new(0),
            until: AtomicU64::new(0),
            reason: AtomicU32::new(0),
            instructions: AtomicU32::new(0),
            ring: Ring::new(),
        }
    }
    pub fn state(&self) -> u32 {
        self.state.load(Acquire)
    }
    pub fn freeze(&self) -> Result<Frozen<'_, N>, &'static str> {
        self.state
            .compare_exchange(DONE, READING, AcqRel, Acquire)
            .map(|_| Frozen(self))
            .map_err(|_| "instruction trace not stopped or reader busy")
    }
    pub fn config(&self) -> Config {
        let a = self.config.each_ref().map(|v| v.load(Relaxed));
        Config {
            instructions: a[0],
            seconds: a[1],
            trigger: a[2],
            pc: a[3],
            start: a[4],
            len: a[5],
        }
    }
    pub fn arm(&self, c: Config) -> Result<(), &'static str> {
        if c.instructions == 0
            || c.instructions as usize >= N
            || !(1..=3600).contains(&c.seconds)
            || c.trigger > ADDRESS
            || c.len == 0
            || c.start as u64 + c.len as u64 > 1 << 32
        {
            return Err("invalid instruction trace bounds");
        }
        let state = self.state();
        if !matches!(state, IDLE | DONE)
            || self
                .state
                .compare_exchange(state, CONFIGURING, AcqRel, Acquire)
                .is_err()
        {
            return Err("instruction trace busy; stop before rearming");
        }
        for (v, n) in
            self.config
                .iter()
                .zip([c.instructions, c.seconds, c.trigger, c.pc, c.start, c.len])
        {
            v.store(n, Relaxed);
        }
        self.first.store(self.ring.head(), Relaxed);
        self.reason.store(0, Relaxed);
        self.instructions.store(0, Relaxed);
        self.until.store(0, Relaxed);
        self.state.store(ARMED, Release);
        Ok(())
    }
    /// Owner only. Reasons: 1 instruction limit, 2 capacity, 3 deadline,
    /// 4 explicit stop, 5 debugger conflict. Retained prefix is never overwritten.
    pub fn stop(&self, reason: u32) {
        if matches!(self.state(), ARMED | ACTIVE) {
            self.reason.store(reason, Relaxed);
            self.state.store(DONE, Release);
        }
    }
    pub fn expired(&self, ticks: u64) -> bool {
        self.state() == ACTIVE && ticks >= self.until.load(Relaxed)
    }
    pub fn event(&self, r: Record) {
        if self.state() != ACTIVE {
            return;
        }
        if self.expired(r.ticks) {
            self.stop(3);
            return;
        }
        if matches!(r.kind, 1 | 2) {
            let c = self.config();
            if !(Filter {
                start: c.start,
                len: c.len,
            })
            .contains(r.addr, r.width)
            {
                return;
            }
        }
        if self.ring.head() - self.first.load(Relaxed) == N as u64 {
            self.stop(2);
        } else {
            self.ring.push(r);
        }
    }
    /// Before ERET. A PC is the next instruction to execute, with CPSR in
    /// value. Host IRQs and retrying faults do not duplicate that instruction;
    /// completed software-emulated instructions and self branches do count.
    pub fn resume(&self, cursor: &mut Cursor, mut r: Record, hz: u64, boot: bool) -> bool {
        if self.state() == ARMED {
            let c = self.config();
            if !(c.trigger == NOW
                || c.trigger == BOOT && boot
                || c.trigger == ADDRESS
                    && r.pc == c.pc & !1
                    && (r.value & 32 != 0) == (c.pc & 1 != 0))
            {
                return false;
            }
            *cursor = Cursor::default();
            self.until.store(
                r.ticks.saturating_add(hz.saturating_mul(c.seconds as u64)),
                Relaxed,
            );
            self.state.store(ACTIVE, Release);
        }
        if self.state() != ACTIVE {
            return false;
        }
        if self.expired(r.ticks) {
            self.stop(3);
            return false;
        }
        // Debug SS/IT flags change at exits; only address, T and mode identify
        // a pending instruction. Completion is signalled separately for STEP.
        let pending = (r.pc, r.value & 0x3f);
        if cursor.pending != Some(pending) {
            if cursor.count == self.config[0].load(Relaxed) {
                self.stop(1);
                return false;
            }
            let mode = r.value & 31;
            // The owner marks native vector PCs to detect nested entries that
            // remain in IRQ/FIQ mode. A window starting mid-handler is not an
            // interrupt taken during the window.
            if (cursor.count != 0 && cursor.mode != mode || r.kind == IRQ)
                && matches!(mode, 0x11 | 0x12)
            {
                self.event(Record {
                    kind: IRQ,
                    value: mode,
                    ..r
                });
            }
            cursor.mode = mode;
            r.kind = PC;
            // SS is a host debug mechanism, never a guest-visible comparison.
            r.value &= !(1 << 21);
            self.event(r);
            if self.state() != ACTIVE {
                return false;
            }
            cursor.count += 1;
            self.instructions.store(cursor.count, Relaxed);
            cursor.pending = Some(pending);
        }
        true
    }
    pub fn completed(cursor: &mut Cursor) {
        cursor.pending = None;
    }
    /// Frozen, per-guest binary prefix. A caller must serialize arm and dump
    /// through the control server (as other pidebug commands already do).
    pub fn header(&self, hz: u64) -> Result<[u8; HEADER], &'static str> {
        if !matches!(self.state(), DONE | READING) {
            return Err("instruction trace is not stopped");
        }
        let mut b = [0; HEADER];
        b[..8].copy_from_slice(b"IHVINS1\0");
        b[8..16].copy_from_slice(&hz.to_le_bytes());
        let c = self.config();
        let words = [
            (self.ring.head() - self.first.load(Relaxed)) as u32,
            32,
            self.reason.load(Relaxed),
            self.instructions.load(Relaxed),
            N as u32,
            c.instructions,
            c.trigger,
            c.pc,
            c.start,
            c.len,
            c.seconds,
            0,
        ];
        for (dst, v) in b[16..].chunks_exact_mut(4).zip(words) {
            dst.copy_from_slice(&v.to_le_bytes());
        }
        Ok(b)
    }
    pub fn record(&self, index: u64) -> Option<Record> {
        if !matches!(self.state(), DONE | READING) {
            return None;
        }
        let first = self.first.load(Relaxed);
        (index < self.ring.head() - first)
            .then(|| self.ring.get(first + index))
            .flatten()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn config() -> Config {
        Config {
            instructions: 3,
            seconds: 1,
            trigger: BOOT,
            pc: 0,
            start: 0x1000,
            len: 4,
        }
    }
    fn pc(ticks: u64, pc: u32) -> Record {
        Record {
            ticks,
            pc,
            value: 0x13,
            ..Record::default()
        }
    }
    #[test]
    fn exact_prefix_trigger_retries_self_branch_and_rearm() {
        let t = Trace::<8>::new();
        let mut cur = Cursor::default();
        t.arm(config()).unwrap();
        assert!(!t.resume(&mut cur, pc(0, 0), 100, false));
        assert!(t.resume(&mut cur, pc(1, 0), 100, true));
        assert!(t.resume(&mut cur, pc(2, 0), 100, false)); // host IRQ/retry
        Trace::<8>::completed(&mut cur);
        assert!(t.resume(&mut cur, pc(3, 0), 100, false)); // branch to self
        assert!(t.resume(&mut cur, pc(4, 4), 100, false)); // emulated access
        assert!(!t.resume(&mut cur, pc(5, 8), 100, false));
        assert_eq!(t.record(0).unwrap().pc, 0);
        assert_eq!(t.record(1).unwrap().pc, 0);
        assert_eq!(t.record(2).unwrap().pc, 4);
        assert!(t.record(3).is_none());
        assert_eq!(
            u32::from_le_bytes(t.header(100).unwrap()[24..28].try_into().unwrap()),
            1
        );
        t.arm(Config {
            trigger: ADDRESS,
            pc: 0x21,
            ..config()
        })
        .unwrap();
        assert!(!t.resume(&mut cur, pc(9, 0x20), 100, false)); // wrong ARM/Thumb
        assert!(t.resume(
            &mut cur,
            Record {
                value: 0x33,
                ..pc(10, 0x20)
            },
            100,
            false
        ));
        t.stop(4);
        assert!(t.record(1).is_none());
        let frozen = t.freeze().unwrap();
        assert!(t.arm(config()).is_err());
        assert!(t.freeze().is_err());
        assert!(t.header(100).is_ok());
        assert!(t.record(0).is_some());
        drop(frozen);
        t.arm(config()).unwrap();
    }
    #[test]
    fn values_filter_irq_entry_capacity_and_deadline_are_preserved() {
        let t = Trace::<4>::new();
        let mut cur = Cursor::default();
        t.arm(config()).unwrap();
        t.resume(&mut cur, pc(1, 0), 100, true);
        t.event(Record {
            ticks: 2,
            kind: 1,
            addr: 0x1004,
            width: 4,
            ..Record::default()
        });
        t.event(Record {
            ticks: 2,
            kind: 1,
            addr: 0x1000,
            width: 4,
            value: 123,
            ..Record::default()
        });
        t.resume(
            &mut cur,
            Record {
                value: 0x12,
                ..pc(3, 0x18)
            },
            100,
            false,
        );
        t.event(Record {
            ticks: 4,
            kind: 2,
            ..Record::default()
        });
        // Filtered writes do not consume space; a selected event stops a full trace.
        t.event(Record {
            ticks: 4,
            kind: 2,
            addr: 0x1000,
            width: 4,
            ..Record::default()
        });
        assert_eq!(t.state(), DONE);
        assert_eq!(t.record(1).unwrap().value, 123);
        assert_eq!(t.record(2).unwrap().kind, IRQ);
        assert_eq!(t.record(3).unwrap().kind, PC);
        t.arm(config()).unwrap();
        t.resume(&mut cur, pc(10, 0), 100, true);
        assert!(!t.resume(&mut cur, pc(110, 4), 100, false));
        assert_eq!(t.record(0).unwrap().pc, 0);
        assert!(t.record(1).is_none());
    }
    #[test]
    fn nested_vector_entries_and_starting_inside_a_handler() {
        let t = Trace::<16>::new();
        let mut cur = Cursor::default();
        t.arm(config()).unwrap();
        t.resume(
            &mut cur,
            Record {
                value: 0x12,
                ..pc(1, 0x80)
            },
            100,
            true,
        );
        t.resume(
            &mut cur,
            Record {
                value: 0x12,
                kind: IRQ,
                ..pc(2, 0x18)
            },
            100,
            false,
        );
        t.resume(
            &mut cur,
            Record {
                value: 0x12,
                ..pc(3, 0x80)
            },
            100,
            false,
        );
        t.stop(4);
        let kinds: Vec<_> = (0..4).map(|i| t.record(i).unwrap().kind).collect();
        assert_eq!(kinds, [PC, IRQ, PC, PC]);
    }
}
