//! Helper threads for a radio whose parts can run side by side.
//!
//! The IC-7610 is the reason: one host thread stepping its two Cortex-A9s,
//! its Front CPU (an RX210 with a program of its own) and the display
//! compositor ran it at about 0.67x real time on the Fastest clock, while
//! most PCs have cores sitting idle. Those parts meet only at a few narrow
//! links (notes/pc-rtf.md, "Several cores"), so each can run a window of
//! guest time on its own core and exchange what crossed the link at the
//! window's end.
//!
//! A [`Lane`] is one such thread. It is handed a part by value for one
//! window (`send`), runs it, and hands it back (`wait`): the part has one
//! owner at a time, so nothing is shared while it runs and no locking is
//! needed inside the radio's models. The hand-over is a short spin on an
//! atomic, because the windows are short (100 guest us, tens of wall us on
//! a fast host) and the other side is usually nearly done; past a few
//! microseconds either side parks and is unparked by the other. Spinning
//! longer was tried first (about 100 us, and the worker never parking):
//! on a host with as many busy threads as cores - two cores, or a loaded
//! machine - a spinning thread sat on the core the other side needed, and
//! the IC-7610 pinned to two cores ran at 0.2x where one thread made 0.67x.
//! A paced (Real time) run leaves its cores idle either way.
//!
//! [`Plan`] decides how many lanes a run gets from the host's cores, with
//! `OHS_EMU_THREADS` to override it (1 runs everything on the worker
//! thread, in the same windows, for the same result).
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle, Thread};

/// How a run spreads over the host's cores.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Threads the emulation may keep busy, the worker included.
    pub threads: usize,
}

impl Plan {
    /// `OHS_EMU_THREADS` if set to a number, else the cores the OS says
    /// this process may use.
    pub fn choose() -> Self {
        let cores = thread::available_parallelism().map_or(1, |n| n.get());
        Self::from(std::env::var("OHS_EMU_THREADS").ok().as_deref(), cores)
    }
    fn from(setting: Option<&str>, cores: usize) -> Self {
        let threads = setting.and_then(|s| s.trim().parse().ok()).unwrap_or(cores);
        Self { threads: threads.max(1) }
    }
    /// Whether a part ranked `rank` gets a lane of its own: there are more
    /// threads than that, the worker being one. The caller ranks a part by
    /// how many threads must be free before a lane for it pays (1: any
    /// spare thread; higher for a part that runs in lockstep).
    pub fn lane(&self, rank: usize) -> bool {
        self.threads > rank
    }
}

const IDLE: u8 = 0;
const GO: u8 = 1;
const DONE: u8 = 2;
const QUIT: u8 = 3;

/// Spins before a waiting side gives its core away: a few microseconds,
/// about the cost of being woken from a park.
const SPINS: u32 = 1 << 11;

/// Yields after the spins before parking: each is a system call of about
/// a quarter to a half microsecond when nothing else wants the core, so
/// this is a few hundred microseconds then; when something else does, it
/// runs instead, which is what spinning failed to allow.
const YIELDS: u32 = 1 << 10;

struct Inner<T> {
    state: AtomicU8,
    /// The part and the guest time to run it to, or the part and its
    /// result coming back; only touched by whichever side `state` says
    /// owns it, so the lock is never contended.
    slot: Mutex<Option<(Box<T>, u64, Result<(), String>)>>,
    /// The lane's thread is parked waiting for GO.
    parked: AtomicBool,
    /// The sending thread is parked waiting for DONE, and which it is.
    waiter_parked: AtomicBool,
    waiter: Mutex<Option<Thread>>,
    /// Wall nanoseconds spent running parts, for `OHS_EMU_PROFILE`.
    busy_ns: AtomicU64,
}

/// One helper thread that runs `T` to a guest time, one window at a time.
pub struct Lane<T: Send + 'static> {
    inner: Arc<Inner<T>>,
    worker: Thread,
    join: Option<JoinHandle<()>>,
}

impl<T: Send + 'static> Lane<T> {
    /// A thread named `name` that runs `run(part, until)` for each window.
    pub fn spawn(name: &str, mut run: impl FnMut(&mut T, u64) -> Result<(), String> + Send + 'static) -> Self {
        let inner = Arc::new(Inner {
            state: AtomicU8::new(IDLE),
            slot: Mutex::new(None),
            parked: AtomicBool::new(false),
            waiter_parked: AtomicBool::new(false),
            waiter: Mutex::new(None),
            busy_ns: AtomicU64::new(0),
        });
        let theirs = inner.clone();
        let join = thread::Builder::new()
            .name(name.into())
            .spawn(move || {
                loop {
                    if wait_for(&theirs.state, &theirs.parked, |s| s == GO || s == QUIT) == QUIT {
                        return;
                    }
                    let start = std::time::Instant::now();
                    let mut slot = theirs.slot.lock().unwrap();
                    let (part, until, result) = slot.as_mut().expect("a window with no part");
                    *result = run(part, *until);
                    drop(slot);
                    theirs.busy_ns.fetch_add(start.elapsed().as_nanos() as u64, Ordering::Relaxed);
                    theirs.state.store(DONE, Ordering::SeqCst);
                    if theirs.waiter_parked.swap(false, Ordering::SeqCst) {
                        if let Some(t) = theirs.waiter.lock().unwrap().as_ref() {
                            t.unpark();
                        }
                    }
                }
            })
            .expect("could not start a helper thread");
        Self { inner, worker: join.thread().clone(), join: Some(join) }
    }
    /// Run `part` to guest `until` on this lane; `wait` gets it back.
    pub fn send(&self, part: Box<T>, until: u64) {
        assert_eq!(self.inner.state.load(Ordering::Acquire), IDLE, "a lane runs one window at a time");
        let mut waiter = self.inner.waiter.lock().unwrap();
        if waiter.as_ref().is_none_or(|t| t.id() != thread::current().id()) {
            *waiter = Some(thread::current());
        }
        drop(waiter);
        *self.inner.slot.lock().unwrap() = Some((part, until, Ok(())));
        self.inner.state.store(GO, Ordering::SeqCst);
        if self.inner.parked.swap(false, Ordering::SeqCst) {
            self.worker.unpark();
        }
    }
    /// Wall time this lane has spent running parts.
    pub fn busy(&self) -> std::time::Duration {
        std::time::Duration::from_nanos(self.inner.busy_ns.load(Ordering::Relaxed))
    }
    /// The part back once its window has run, with what the run said.
    pub fn wait(&self) -> (Box<T>, Result<(), String>) {
        wait_for(&self.inner.state, &self.inner.waiter_parked, |s| s == DONE);
        let (part, _, result) = self.inner.slot.lock().unwrap().take().expect("a finished window with no part");
        self.inner.state.store(IDLE, Ordering::Release);
        (part, result)
    }
}

impl<T: Send + 'static> Drop for Lane<T> {
    fn drop(&mut self) {
        // Only ever dropped between windows (the run loop waits for every
        // window it sends), so the thread is waiting for GO, not running.
        self.inner.state.store(QUIT, Ordering::Release);
        self.inner.parked.store(false, Ordering::Release);
        self.worker.unpark();
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

/// Spin, then park (saying so in `parked`), until `state` satisfies
/// `ready`; returns it. Whoever changes `state` unparks us if `parked`.
fn wait_for(state: &AtomicU8, parked: &AtomicBool, ready: impl Fn(u8) -> bool) -> u8 {
    let mut spins = 0u32;
    loop {
        let s = state.load(Ordering::Acquire);
        if ready(s) {
            return s;
        }
        spins += 1;
        if spins < SPINS {
            std::hint::spin_loop();
            continue;
        }
        // Then offer the core to anything else runnable on it, for about
        // a window's length: the other side is usually that close, and a
        // wake from a park on a busy host took longer than the window
        // itself (the 7610's worker waited 35 us a window at Faithful).
        if spins < SPINS + YIELDS {
            thread::yield_now();
            continue;
        }
        // Say so before looking once more, so a change between the look
        // and the park either sees the flag and unparks (the token makes
        // the park return at once) or was already visible to the look.
        // Both sides' store-then-load must not be reordered, hence SeqCst
        // here and on the other side's state store and flag swap.
        parked.store(true, Ordering::SeqCst);
        let s = state.load(Ordering::SeqCst);
        if ready(s) {
            parked.store(false, Ordering::Release);
            return s;
        }
        thread::park_timeout(std::time::Duration::from_millis(50));
        spins = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_core_count_sets_the_plan_unless_the_setting_says_otherwise() {
        assert_eq!(Plan::from(None, 8).threads, 8);
        assert_eq!(Plan::from(Some("1"), 8).threads, 1);
        assert_eq!(Plan::from(Some(" 3 "), 2).threads, 3);
        assert_eq!(Plan::from(Some("0"), 4).threads, 1, "never fewer than the worker");
        assert_eq!(Plan::from(Some("lots"), 4).threads, 4, "nonsense falls back to the cores");
        let two = Plan::from(None, 2);
        assert!(two.lane(1) && !two.lane(2));
        assert!(!Plan::from(None, 1).lane(1));
    }

    /// A part goes out, is run on the lane's own thread to the window's
    /// end, and comes back with its result, window after window, also
    /// after the lane has parked for want of work.
    #[test]
    fn a_part_runs_each_window_on_the_lane_and_comes_back() {
        struct Part {
            ran_to: u64,
            on: Vec<String>,
        }
        let lane = Lane::spawn("test lane", |p: &mut Part, until| {
            p.ran_to = until;
            p.on.push(thread::current().name().unwrap_or("").into());
            if until == 3 { Err("third window".into()) } else { Ok(()) }
        });
        let mut part = Box::new(Part { ran_to: 0, on: Vec::new() });
        for until in 1..=4 {
            if until == 4 {
                // Long enough for the lane to stop spinning and park.
                thread::sleep(std::time::Duration::from_millis(30));
            }
            lane.send(part, until);
            let (back, result) = lane.wait();
            part = back;
            assert_eq!(part.ran_to, until);
            assert_eq!(result.is_err(), until == 3);
        }
        assert_eq!(part.on, ["test lane"; 4]);
    }
}
