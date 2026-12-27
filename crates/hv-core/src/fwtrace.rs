//! Bounded timer-PC sampling and a nonblocking core-3/core-0 command mailbox.
//! Only the timer core calls `service`/`sample`. Control clients serialize through
//! the mailbox, retaining a completed dump until the last byte is queued. All
//! shared storage is atomic: neither the guest nor a slow client can cause UB.
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicU64, AtomicUsize, Ordering::*};

pub const HEADER: usize = 64;
pub const RECORD: usize = 88;
pub const LABEL: usize = 64;
const IDLE: u32 = 0;
const WRITING: u32 = 1;
const PENDING: u32 = 2;
const WORKING: u32 = 3;
const READY: u32 = 4;
const CANCELLED: u32 = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    Start,
    Stop,
    Mark(&'a str),
    Dump,
}

fn valid_mark(s: &str) -> bool {
    !s.trim().is_empty() && s.len() <= LABEL && s.bytes().all(|b| (32..=126).contains(&b))
}

/// Shared with the control parser, so marks cannot be truncated or contain lines.
pub fn parse(line: &str) -> Result<Command<'_>, &'static str> {
    match line {
        "start" => Ok(Command::Start),
        "stop" => Ok(Command::Stop),
        "dump" => Ok(Command::Dump),
        _ => match line.strip_prefix("mark ") {
            Some(s) if valid_mark(s) => Ok(Command::Mark(s)),
            _ => Err("trace start|stop|mark TEXT (1..64 printable ASCII bytes)|dump"),
        },
    }
}

struct Entry {
    words: [AtomicU64; RECORD / 8],
}
impl Entry {
    const fn new() -> Self {
        Self {
            words: [const { AtomicU64::new(0) }; RECORD / 8],
        }
    }
}

pub struct Trace<const N: usize> {
    entries: [Entry; N],
    head: AtomicUsize,
    len: AtomicUsize,
    dropped: AtomicU64,
    freq: AtomicU64,
    period: AtomicU64,
    next: AtomicU64,
    started: AtomicU64,
    stopped: AtomicU64,
    running: AtomicBool,
    state: AtomicU32,
    action: AtomicU32,
    label: Entry,
    result: AtomicU32,
    mark_observer: AtomicPtr<()>,
}

impl<const N: usize> Default for Trace<N> {
    fn default() -> Self {
        Self::new()
    }
}
impl<const N: usize> Trace<N> {
    pub const fn new() -> Self {
        assert!(N > 0);
        Self {
            entries: [const { Entry::new() }; N],
            head: AtomicUsize::new(0),
            len: AtomicUsize::new(0),
            dropped: AtomicU64::new(0),
            freq: AtomicU64::new(0),
            period: AtomicU64::new(0),
            next: AtomicU64::new(0),
            started: AtomicU64::new(0),
            stopped: AtomicU64::new(0),
            running: AtomicBool::new(false),
            state: AtomicU32::new(IDLE),
            action: AtomicU32::new(0),
            label: Entry::new(),
            result: AtomicU32::new(0),
            mark_observer: AtomicPtr::new(core::ptr::null_mut()),
        }
    }

    /// Diagnostic only. Called on the owner core when a valid mark is applied,
    /// before the control client receives its acknowledgement. No guest state.
    pub fn observe_marks(&self, observer: fn(&str)) {
        self.mark_observer.store(observer as *mut (), Release);
    }

    /// Once before starting the network. Wall-counter ticks, at most 1000 samples/s;
    /// no additional interrupt is armed, and missed samples are never caught up.
    pub fn enable(&self, freq: u64) {
        self.enable_period(freq, freq.div_ceil(1000));
    }

    /// Owner only, before starting the network. Longer boot captures can use
    /// a lower sample rate; the dump records the actual minimum tick period.
    pub fn enable_period(&self, freq: u64, period: u64) {
        assert!(freq > 0);
        assert!(period >= freq.div_ceil(1000));
        self.period.store(period, Relaxed);
        self.freq.store(freq, Release);
    }

    pub fn request(&self, command: Command<'_>) -> Result<(), &'static str> {
        if self.freq.load(Acquire) == 0 {
            return Err("fwtrace guest is not running");
        }
        if let Command::Mark(s) = command {
            if !valid_mark(s) {
                return Err("invalid trace mark");
            }
        }
        self.state
            .compare_exchange(IDLE, WRITING, Acquire, Relaxed)
            .map_err(|_| "trace busy")?;
        let action = match command {
            Command::Start => 1,
            Command::Stop => 2,
            Command::Dump => 4,
            Command::Mark(s) => {
                let mut text = [0u8; RECORD];
                text[..s.len()].copy_from_slice(s.as_bytes());
                for (w, b) in self.label.words.iter().zip(text.chunks_exact(8)) {
                    w.store(u64::from_le_bytes(b.try_into().unwrap()), Relaxed);
                }
                0x100 | s.len() as u32
            }
        };
        self.action.store(action, Relaxed);
        self.state.store(PENDING, Release);
        Ok(())
    }

    /// A client disconnected: release an unread response or cancel its request.
    /// If core 0 already owns it, only core 0 releases it after finishing.
    pub fn cancel(&self) {
        let mut old = self.state.load(Acquire);
        loop {
            let new = match old {
                PENDING | READY => IDLE,
                WORKING => CANCELLED,
                _ => return,
            };
            match self.state.compare_exchange_weak(old, new, AcqRel, Acquire) {
                Ok(_) => return,
                Err(s) => old = s,
            }
        }
    }
    pub fn release(&self) {
        let _ = self.state.compare_exchange(READY, IDLE, Release, Relaxed);
    }

    /// None until core 0 has applied the command. A dump needs a stopped trace.
    pub fn response(&self) -> Option<Result<usize, &'static str>> {
        if self.state.load(Acquire) != READY {
            return None;
        }
        Some(match self.result.load(Relaxed) {
            1 => Err("trace already running"),
            2 => Err("trace is stopped"),
            3 => Err("stop trace before dump"),
            _ => Ok(if self.action.load(Relaxed) == 4 {
                HEADER + self.len.load(Relaxed) * RECORD
            } else {
                0
            }),
        })
    }

    /// Core 0, before sampling an existing timer exit.
    pub fn service(&self, ticks: u64) {
        if self.state.load(Acquire) != PENDING {
            return;
        }
        if self
            .state
            .compare_exchange(PENDING, WORKING, Acquire, Relaxed)
            .is_err()
        {
            return;
        }
        let action = self.action.load(Relaxed);
        let running = self.running.load(Relaxed);
        let result = match action {
            1 if running => 1,
            1 => {
                self.head.store(0, Relaxed);
                self.len.store(0, Relaxed);
                self.dropped.store(0, Relaxed);
                self.started.store(ticks, Relaxed);
                self.stopped.store(0, Relaxed);
                self.next.store(ticks, Relaxed);
                self.running.store(true, Relaxed);
                0
            }
            2 => {
                if running {
                    self.running.store(false, Relaxed);
                    self.stopped.store(ticks, Relaxed);
                }
                0
            }
            4 if running => 3,
            4 => 0,
            _ if !running => 2,
            _ => {
                let mut words = [0u64; RECORD / 8];
                words[0] = ticks;
                words[2] = 1 | ((action as u64 & 255) << 32);
                for (dst, src) in words[3..].iter_mut().zip(&self.label.words) {
                    *dst = src.load(Relaxed);
                }
                self.push(&words);
                let p = self.mark_observer.load(Acquire);
                if !p.is_null() {
                    let mut label = [0u8; LABEL];
                    for (dst, src) in label.chunks_exact_mut(8).zip(&self.label.words) {
                        dst.copy_from_slice(&src.load(Relaxed).to_le_bytes());
                    }
                    // request() accepted only ASCII with this length; install
                    // accepts exactly fn(&str). Callback runs on this core.
                    let observer: fn(&str) = unsafe { core::mem::transmute(p) };
                    observer(core::str::from_utf8(&label[..(action & 255) as usize]).unwrap());
                }
                0
            }
        };
        self.result.store(result, Relaxed);
        if self
            .state
            .compare_exchange(WORKING, READY, Release, Relaxed)
            .is_err()
        {
            self.state.store(IDLE, Release);
        }
    }

    pub fn sample(&self, ticks: u64, pc: u32, cpsr: u32) {
        if !self.running.load(Relaxed) || ticks < self.next.load(Relaxed) {
            return;
        }
        self.next
            .store(ticks.saturating_add(self.period.load(Relaxed)), Relaxed);
        self.push(&[ticks, pc as u64 | ((cpsr as u64) << 32), 0]);
    }
    fn push(&self, words: &[u64]) {
        let head = self.head.load(Relaxed);
        for (dst, &src) in self.entries[head].words.iter().zip(words) {
            dst.store(src, Relaxed);
        }
        self.head.store((head + 1) % N, Relaxed);
        let len = self.len.load(Relaxed);
        if len == N {
            self.dropped
                .store(self.dropped.load(Relaxed).saturating_add(1), Relaxed);
        } else {
            self.len.store(len + 1, Relaxed);
        }
    }

    /// Encode a chunk of a stopped, completed dump in chronological order.
    /// While READY, request() refuses all other clients, including Wi-Fi clients.
    pub fn read_dump(&self, offset: usize, out: &mut [u8]) -> usize {
        let Some(Ok(total)) = self.response() else {
            return 0;
        };
        if total == 0 || offset >= total {
            return 0;
        }
        let mut header = [0u8; HEADER];
        header[..8].copy_from_slice(b"IHVTRC1\0");
        for (at, value) in [
            (8, self.freq.load(Relaxed)),
            (16, self.period.load(Relaxed)),
            (24, self.dropped.load(Relaxed)),
            (40, self.started.load(Relaxed)),
            (48, self.stopped.load(Relaxed)),
            (56, 1),
        ] {
            header[at..at + 8].copy_from_slice(&value.to_le_bytes());
        }
        header[32..36].copy_from_slice(&(self.len.load(Relaxed) as u32).to_le_bytes());
        header[36..40].copy_from_slice(&(N as u32).to_le_bytes());
        let n = out.len().min(total - offset);
        let len = self.len.load(Relaxed);
        let oldest = (self.head.load(Relaxed) + N - len) % N;
        // Word copies also work for unaligned TCP chunks, without stale sample label bytes.
        let mut done = 0;
        while done < n {
            let at = offset + done;
            if at < HEADER {
                let k = (HEADER - at).min(n - done);
                out[done..done + k].copy_from_slice(&header[at..at + k]);
                done += k;
            } else {
                let at = at - HEADER;
                let e = &self.entries[(oldest + at / RECORD) % N];
                let word = at % RECORD / 8;
                let value = if word >= 3 && e.words[2].load(Relaxed) == 0 {
                    0
                } else {
                    e.words[word].load(Relaxed)
                };
                let bytes = value.to_le_bytes();
                let skip = at % 8;
                let k = (8 - skip).min(n - done);
                out[done..done + k].copy_from_slice(&bytes[skip..skip + k]);
                done += k;
            }
        }
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn observer_receives_only_applied_marks_before_ack() {
        static SEEN: AtomicUsize = AtomicUsize::new(0);
        let trace = Trace::<4>::new();
        trace.enable(1_000_000);
        trace.observe_marks(|label| {
            assert_eq!(label, "bandgate begin 2m-70cm");
            SEEN.fetch_add(1, Relaxed);
        });
        assert!(command(&trace, Command::Mark("bandgate begin 2m-70cm"), 1).is_err());
        assert_eq!(SEEN.load(Relaxed), 0);
        command(&trace, Command::Start, 2).unwrap();
        trace.request(Command::Mark("bandgate begin 2m-70cm")).unwrap();
        assert_eq!(SEEN.load(Relaxed), 0);
        trace.service(3);
        assert_eq!(trace.response(), Some(Ok(0)));
        assert_eq!(SEEN.load(Relaxed), 1);
    }

    fn command<const N: usize>(
        t: &Trace<N>,
        c: Command<'_>,
        now: u64,
    ) -> Result<usize, &'static str> {
        t.request(c).unwrap();
        assert!(t.response().is_none());
        t.service(now);
        let r = t.response().unwrap();
        if !matches!(c, Command::Dump) || r.is_err() {
            t.release();
        }
        r
    }
    fn dump<const N: usize>(t: &Trace<N>, now: u64) -> Vec<u8> {
        command(t, Command::Stop, now).unwrap();
        let size = command(t, Command::Dump, now).unwrap();
        let mut bytes = vec![0; size];
        // Deliberately split words, records and the header across socket writes.
        for offset in (0..size).step_by(13) {
            let end = size.min(offset + 13);
            assert_eq!(t.read_dump(offset, &mut bytes[offset..end]), end - offset);
        }
        t.release();
        bytes
    }
    fn u64at(b: &[u8], at: usize) -> u64 {
        u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
    }

    #[test]
    fn overflow_keeps_latest_records_in_order_with_loss_count() {
        let t = Trace::<3>::new();
        t.enable(1000);
        command(&t, Command::Start, 100).unwrap();
        for tick in 100..105 {
            t.sample(tick, tick as u32 * 4, 0x13);
        }
        let b = dump(&t, 105);
        assert_eq!(&b[..8], b"IHVTRC1\0");
        assert_eq!(u64at(&b, 24), 2);
        assert_eq!(b.len(), HEADER + 3 * RECORD);
        for i in 0..3 {
            assert_eq!(u64at(&b, HEADER + i * RECORD), 102 + i as u64);
        }
    }
    #[test]
    fn markers_share_chronology_and_samples_do_not_leak_old_labels() {
        let t = Trace::<2>::new();
        t.enable(1000);
        command(&t, Command::Start, 100).unwrap();
        command(&t, Command::Mark("MENU <ready>"), 100).unwrap();
        t.sample(100, 0x2000_0001, 0x33);
        let b = dump(&t, 101);
        assert_eq!(u64at(&b, HEADER + 16), 1 | (12 << 32));
        assert_eq!(&b[HEADER + 24..HEADER + 36], b"MENU <ready>");
        assert_eq!(u64at(&b, HEADER + RECORD + 8), 0x33_2000_0001);
        command(&t, Command::Start, 200).unwrap();
        t.sample(200, 4, 0x13);
        let b = dump(&t, 201);
        assert!(b[HEADER + 24..].iter().all(|b| *b == 0));
        assert_eq!(u64at(&b, 24), 0);
    }
    #[test]
    fn throttles_and_stays_idle_until_started() {
        let t = Trace::<8>::new();
        t.enable(1_000_000);
        t.sample(0, 4, 0);
        assert_eq!(t.len.load(Relaxed), 0);
        command(&t, Command::Start, 10).unwrap();
        for tick in [10, 11, 1009, 1010, 8000] {
            t.sample(tick, 4, 0);
        }
        assert_eq!(t.len.load(Relaxed), 3);
        assert_eq!(
            command(&t, Command::Dump, 8000),
            Err("stop trace before dump")
        );
        assert_eq!(
            command(&t, Command::Start, 8000),
            Err("trace already running")
        );
        command(&t, Command::Stop, 9000).unwrap();
        command(&t, Command::Stop, 9500).unwrap();
        assert_eq!(t.stopped.load(Relaxed), 9000);
        t.sample(10000, 4, 0);
        assert_eq!(t.len.load(Relaxed), 3);
        assert_eq!(
            command(&t, Command::Mark("late"), 10000),
            Err("trace is stopped")
        );
    }
    #[test]
    fn boot_period_is_recorded_and_throttles_samples() {
        let t = Trace::<8>::new();
        t.enable_period(1000, 100);
        command(&t, Command::Start, 10).unwrap();
        command(&t, Command::Mark("boot-start"), 10).unwrap();
        for tick in [10, 11, 109, 110, 500] {
            t.sample(tick, 4, 0x13);
        }
        let b = dump(&t, 600);
        assert_eq!(u64at(&b, 16), 100);
        assert_eq!(b.len(), HEADER + 4 * RECORD);
        assert_eq!(u64at(&b, 24), 0);
    }
    #[test]
    fn mailbox_serializes_clients_and_releases_abandoned_requests() {
        let t = Trace::<2>::new();
        assert!(t.request(Command::Start).is_err());
        t.enable(1000);
        t.request(Command::Start).unwrap();
        assert!(t.request(Command::Stop).is_err());
        t.cancel();
        t.service(1);
        assert!(!t.running.load(Relaxed));
        command(&t, Command::Start, 1).unwrap();
        command(&t, Command::Stop, 2).unwrap();
        command(&t, Command::Dump, 2).unwrap();
        assert!(t.request(Command::Start).is_err());
        t.cancel();
        command(&t, Command::Start, 3).unwrap();
        assert_eq!(t.len.load(Relaxed), 0);
    }
    #[test]
    fn parses_commands_and_preserves_marks_without_truncation() {
        assert_eq!(parse("start"), Ok(Command::Start));
        assert_eq!(parse("stop"), Ok(Command::Stop));
        assert_eq!(parse("dump"), Ok(Command::Dump));
        assert_eq!(parse("mark a b"), Ok(Command::Mark("a b")));
        let label = "x".repeat(64);
        assert_eq!(parse(&format!("mark {label}")), Ok(Command::Mark(&label)));
        for bad in [
            "start extra",
            "stop extra",
            "dump extra",
            "mark",
            "mark ",
            "mark a\nb",
            "mark é",
            &format!("mark {}", "x".repeat(65)),
        ] {
            assert!(parse(bad).is_err(), "{bad:?}");
        }
        let t = Trace::<1>::new();
        t.enable(1000);
        assert!(t.request(Command::Mark(&"x".repeat(65))).is_err());
    }
}
