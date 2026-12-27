//! Both sides of the window at once: the kernel formats a heap window, a
//! pretend hv (the fake radio and the server) runs on one thread, and
//! clients run on others, exactly as the radio core and Desk's cores
//! would share the carve-out.

extern crate std;

use crate::client::ClientError;
use crate::fake::{self, FakeRadio};
use crate::flight::Read;
use crate::header::{Config, GuestRegionDesc, State, fault, guest_region};
use crate::layout::{Layout, Link, Region, WINDOW_SIZE};
use crate::msg::{self, MAX_RESP, Request, Response, Status, op};
use crate::seqlock::{Lcd, Live, Panel, Stats, TRIES, Torn};
use crate::tlv::fields::{self, Value};
use crate::trace::{self, TraceFilter, TraceRecord};
use crate::server::RadioTarget;
use crate::{ABI_VERSION, AbiError, Client, Event, Init, Lease, Server, StopReason, Window, event};
use std::sync::atomic::{AtomicBool, Ordering::{Relaxed, SeqCst}};
use std::time::{Duration, Instant};
use std::vec::Vec;

/// Page-aligned, zeroed heap memory standing in for a carve-out.
struct Mem {
    ptr: *mut u8,
    layout: std::alloc::Layout,
}

impl Mem {
    fn new(len: usize) -> Mem {
        let layout = std::alloc::Layout::from_size_align(len, 4096).unwrap();
        let ptr = unsafe { std::alloc::alloc_zeroed(layout) };
        assert!(!ptr.is_null());
        Mem { ptr, layout }
    }
    fn addr(&self) -> usize {
        self.ptr as usize
    }
}

impl Drop for Mem {
    fn drop(&mut self) {
        unsafe { std::alloc::dealloc(self.ptr, self.layout) }
    }
}

const TRACE_RECS: u32 = 1 << 12;

fn config(trace_records: u32) -> Config {
    let mut c = Config {
        slot_base: 0x8000_0000,
        runs_s: 0,
        wall_ns: 1_795_000_000_000_000_000,
        wall_cnt: 0,
        cnt_hz: 54_000_000,
        trace_off: 0x300_0000,
        trace_records,
        ..Config::default()
    };
    c.regions[0] = GuestRegionDesc { kind: guest_region::FLASH, id: 0, off: 0x800_0000, len: 8 << 20 };
    c.regions[1] = GuestRegionDesc { kind: guest_region::EEPROM, id: 0, off: 0x8f0_0000, len: 128 << 10 };
    c
}

/// The kernel's part: a formatted window and its trace records.
struct Slot {
    win: Mem,
    trace: Mem,
}

impl Slot {
    fn new() -> Slot {
        let s = Slot { win: Mem::new(WINDOW_SIZE), trace: Mem::new(TRACE_RECS as usize * 32) };
        let init = Init { slot: 1, radio: "IC-FAKE", layout: Layout::standard(), config: config(TRACE_RECS) };
        unsafe { Window::format(s.win.ptr, WINDOW_SIZE, &init) }.unwrap();
        s
    }

    /// An app's (or the kernel's) handle.
    fn app(&self) -> Window {
        unsafe { Window::attach(self.win.ptr, WINDOW_SIZE).unwrap().with_trace(self.trace.ptr, self.trace.layout.size()) }
            .unwrap()
    }
}

/// The pretend hv: enter the window as hv does, then tick and serve until
/// STOP or `quit`, then park. Returns the radio for the test to inspect.
fn hv(win_addr: usize, trace_addr: usize, quit: &AtomicBool) -> FakeRadio {
    let win = unsafe { Window::hv_enter(win_addr as *mut u8, WINDOW_SIZE) }.unwrap();
    let win = unsafe { win.with_trace(trace_addr as *const u8, TRACE_RECS as usize * 32) }.unwrap();
    let mut radio = FakeRadio::new();
    let mut server = Server::new();
    while !quit.load(SeqCst) {
        radio.tick(&win);
        server.serve(&win, &mut radio, 32);
        if radio.stopping {
            win.header().set_state(State::Parked);
            break;
        }
        std::thread::yield_now();
    }
    radio
}

/// How long a host-test wait may run before it is called stuck, in real
/// time rather than a count of scheduler yields. A count is bounded in
/// iterations but not in time: under the load that caused this file's
/// hang (fixed in `with_radio`, above its real cause), a starved thread
/// burns a 20-million-yield budget far slower than on an idle machine, so
/// a bound sized for "fast enough on a quiet box" stops being a deadline
/// exactly when one is most needed. Measuring the wait in seconds instead
/// bounds it the same way regardless of how badly the scheduler behaves.
const PATIENCE: Duration = Duration::from_secs(30);

/// A wait with a deadline: panics with a clear reason instead of spinning
/// past it, so a real fault here fails the test rather than hanging it.
fn patient() -> impl FnMut() -> bool {
    let deadline = Instant::now() + PATIENCE;
    move || {
        std::thread::yield_now();
        assert!(Instant::now() < deadline, "patient() waited over {PATIENCE:?} for a condition that should have been quick: hv or a client is stuck");
        true
    }
}

/// Reads a seqlock view, retrying a `Torn` result on its own wall-clock
/// deadline rather than treating one as failure. `TRIES` (in `read`)
/// bounds a single attempt against catching hv mid-publish - a few
/// hundred stores - not against hv having been descheduled for a while,
/// which is ordinary and recoverable under the heavy host load these
/// tests are meant to survive, not corruption. `.unwrap()`ing a single
/// attempt instead fails the test on scheduler delay rather than on
/// anything wrong with the data it goes on to check.
fn view<T>(mut read: impl FnMut() -> Result<T, Torn>) -> T {
    let mut idle = patient();
    loop {
        match read() {
            Ok(v) => return v,
            Err(Torn) => assert!(idle(), "seqlock view stayed torn past {PATIENCE:?}"),
        }
    }
}

/// Tells hv to stop when dropped, including by an unwind. `thread::scope`
/// joins every spawned thread before letting a panic out of its closure,
/// so if `f` (or any `assert!` after it in a caller's own scope) panics
/// before `quit` is set, hv keeps spinning on a flag nothing will ever
/// set and the join - and the whole test - hangs instead of failing. That
/// is the hang this file shipped with: it needs heavy CPU load to make an
/// assertion fire early enough to hit the gap, which is why the test
/// passed every time it was run alone. Holding this guard for the whole
/// client body closes the gap: however the body ends, hv is told to stop
/// before anyone joins it.
struct StopHv<'a>(&'a AtomicBool);

impl Drop for StopHv<'_> {
    fn drop(&mut self) {
        self.0.store(true, SeqCst);
    }
}

/// Run `f` as a client on channel `ch` with hv on another thread.
fn with_radio(f: impl FnOnce(&Window, &mut Client) + Send) -> FakeRadio {
    let slot = Slot::new();
    let quit = AtomicBool::new(false);
    let (wa, ta) = (slot.win.addr(), slot.trace.addr());
    std::thread::scope(|s| {
        let h = s.spawn(|| hv(wa, ta, &quit));
        let stop = StopHv(&quit);
        let win = slot.app();
        let e = win.open_channel(2);
        let mut c = Client::new(&win, 2, e);
        f(&win, &mut c);
        drop(stop);
        h.join().expect("hv thread panicked")
    })
}

fn call<'b>(c: &mut Client, r: Request, out: &'b mut [u8; MAX_RESP]) -> Response<'b> {
    c.call(r, out, &mut patient()).unwrap()
}

/// Wait for an event matching `want`, reading from `cur`.
fn wait_event(win: &Window, cur: &mut u64, want: impl Fn(&Event) -> bool) -> Event {
    let mut idle = patient();
    loop {
        match win.events().read(cur) {
            Read::Record(w) => {
                let e = Event::from_words(&w);
                if want(&e) {
                    return e;
                }
            }
            Read::Overtaken { .. } => panic!("events overtaken"),
            Read::Empty => assert!(idle(), "no event"),
        }
    }
}

#[test]
fn the_kernel_formats_and_hv_attaches_with_the_same_view() {
    let slot = Slot::new();
    let w = unsafe { Window::hv_enter(slot.win.ptr, WINDOW_SIZE) }.unwrap();
    let h = w.header();
    assert_eq!((h.abi.load(Relaxed), h.hv_abi.load(Relaxed)), (ABI_VERSION, ABI_VERSION));
    assert_eq!(h.state(), Some(State::Loading));
    assert_eq!(crate::seqlock::name_str(&h.radio_name()), "IC-FAKE");
    assert_eq!(w.layout(), &Layout::standard());
    let c = h.config();
    assert_eq!(c, config(TRACE_RECS));
    assert_eq!(c.region(guest_region::EEPROM).unwrap().off, 0x8f0_0000);
    assert_eq!(c.region(guest_region::SD), None);
    assert_eq!(w.scratch_share(), 128 << 10);
}

#[test]
fn a_window_of_another_version_is_refused_and_hv_says_so() {
    let slot = Slot::new();
    let h = slot.app().header() as *const crate::Header;
    let h = unsafe { &*h };
    h.abi.store(ABI_VERSION + 1, Relaxed);
    assert_eq!(
        unsafe { Window::attach(slot.win.ptr, WINDOW_SIZE) }.err(),
        Some(AbiError::Version { found: ABI_VERSION + 1, want: ABI_VERSION })
    );
    // hv refuses too, and leaves the reason in the frozen fields where a
    // kernel of either version finds it.
    assert!(unsafe { Window::hv_enter(slot.win.ptr, WINDOW_SIZE) }.is_err());
    let raw = |off: usize| unsafe { (slot.win.ptr.add(off) as *const u32).read() };
    assert_eq!(raw(0x40), State::Faulted as u32);
    assert_eq!(raw(0x44), ABI_VERSION);
    assert_eq!(raw(0x50), fault::ABI);

    h.abi.store(ABI_VERSION, Relaxed);
    h.magic.store(0, Relaxed);
    assert_eq!(unsafe { Window::attach(slot.win.ptr, WINDOW_SIZE) }.err(), Some(AbiError::Magic));
}

#[test]
fn a_damaged_layout_is_refused_and_a_late_scribble_changes_nothing() {
    let slot = Slot::new();
    let w = slot.app();
    let h = w.header();
    // A reserved table row.
    h.table[15][0].store(1, Relaxed);
    assert!(matches!(unsafe { Window::attach(slot.win.ptr, WINDOW_SIZE) }, Err(AbiError::Layout(_))));
    h.table[15][0].store(0, Relaxed);
    // A ring pointed outside the window.
    h.table[Region::Log as usize][0].store(WINDOW_SIZE as u32, Relaxed);
    assert!(matches!(unsafe { Window::hv_enter(slot.win.ptr, WINDOW_SIZE) }, Err(AbiError::Layout(_))));
    assert_eq!(h.fault_kind.load(Relaxed), fault::LAYOUT);
    // A window shorter than the header says.
    assert_eq!(unsafe { Window::attach(slot.win.ptr, WINDOW_SIZE / 2) }.err(), Some(AbiError::Size));
    // A handle taken before the scribble keeps its own checked copy.
    w.log_str("still here");
    let mut b = [0u8; 16];
    assert_eq!(w.log().pop(&mut b), 10);
    // Trace records shorter than the config's count.
    assert_eq!(unsafe { w.with_trace(slot.trace.ptr, 1024) }.err(), Some(AbiError::Size));
}

#[test]
fn hello_checks_the_version_both_ways() {
    with_radio(|_, c| {
        assert_eq!(c.hello(&mut patient()), Ok(Ok(ABI_VERSION)));
        let mut out = [0u8; MAX_RESP];
        let r = call(c, Request::new(op::HELLO, [ABI_VERSION as u64 + 1, 0, 0, 0]), &mut out);
        assert_eq!((r.status, r.args), (Status::Version, [ABI_VERSION as u64, 2]));
    });
}

#[test]
fn run_control_registers_and_memory_over_the_rings() {
    let radio = with_radio(|win, c| {
        let mut out = [0u8; MAX_RESP];
        let mut cur = win.events().oldest_cursor();
        // Running: exact registers and writes are refused.
        assert_eq!(call(c, Request::new(op::GET_REGS, [0; 4]), &mut out).status, Status::BadState);
        assert_eq!(call(c, Request::new(op::STEP, [1, 0, 0, 0]), &mut out).status, Status::BadState);

        assert_eq!(call(c, Request::new(op::PAUSE, [0; 4]), &mut out).status, Status::Ok);
        let e = wait_event(win, &mut cur, |e| e.kind == event::kind::STOPPED);
        assert!(matches!(e.stop(), Some(StopReason::Pause { .. })));
        wait_event(win, &mut cur, |e| e.kind == event::kind::STATE && e.a == State::Paused as u64);
        assert_eq!(win.header().state(), Some(State::Paused));
        // The guest's clock stands still while paused.
        let t0 = view(|| Live::read(win.live(), TRIES)).guest_ns;

        let r = call(c, Request::new(op::GET_REGS, [0; 4]), &mut out);
        assert_eq!((r.status, r.data.len()), (Status::Ok, msg::REGS_SIZE));
        let mut regs = msg::Regs::decode(r.data).unwrap();
        let pc = regs.r[15];
        assert_eq!(pc % 4, 0);

        // STEP 10: the PC moves 40 bytes (mod the program), r0 by 10.
        let r0 = regs.r[0];
        assert_eq!(call(c, Request::new(op::STEP, [10, 0, 0, 0]), &mut out).status, Status::Ok);
        let e = wait_event(win, &mut cur, |e| e.kind == event::kind::STOPPED);
        assert_eq!(e.stop(), Some(StopReason::Step { pc: (pc + 40) % fake::PROGRAM_END }));
        let r = call(c, Request::new(op::GET_REGS, [0; 4]), &mut out);
        regs = msg::Regs::decode(r.data).unwrap();
        assert_eq!(regs.r[0], r0 + 10);

        // SET_REGS, read back.
        regs.r[3] = 0xdead_beef;
        let enc = regs.encode();
        let mut rq = Request::new(op::SET_REGS, [0; 4]);
        rq.payload = &enc;
        assert_eq!(call(c, rq, &mut out).status, Status::Ok);
        rq.payload = &enc[..100];
        assert_eq!(call(c, rq, &mut out).status, Status::BadRequest);
        let r = call(c, Request::new(op::GET_REGS, [0; 4]), &mut out);
        assert_eq!(msg::Regs::decode(r.data).unwrap().r[3], 0xdead_beef);

        // WRITE by VA, READ back by PA: the same RAM.
        let mut w = Request::new(op::WRITE, [0x2000, msg::Space::Va as u64, 0, 0]);
        w.payload = b"hello, radio";
        assert_eq!(call(c, w, &mut out).status, Status::Ok);
        let r = call(c, Request::new(op::READ, [fake::RAM_PA as u64 + 0x2000, 12, msg::Space::Pa as u64, 0]), &mut out);
        assert_eq!((r.status, r.data, r.args[0]), (Status::Ok, &b"hello, radio"[..], 12));
        // Unmapped.
        let r = call(c, Request::new(op::READ, [0x1000_0000, 4, 0, 0]), &mut out);
        assert_eq!(r.status, Status::Fault);

        // MMIO: only with the flag, and every read is the device's.
        let mmio = Request::new(op::READ, [fake::MMIO_PA as u64, 4, msg::Space::Mmio as u64, 0]);
        assert_eq!(call(c, mmio, &mut out).status, Status::BadState);
        let flagged = Request { flags: msg::F_MMIO, ..mmio };
        let r = call(c, flagged, &mut out);
        assert_eq!((r.status, r.data), (Status::Ok, &0u32.to_le_bytes()[..]));
        let r = call(c, flagged, &mut out);
        assert_eq!(r.data, &1u32.to_le_bytes()[..], "a read changed the device");
        // No MMIO writes, ever.
        let mut w = Request::new(op::WRITE, [fake::MMIO_PA as u64, msg::Space::Mmio as u64, 0, 0]);
        w.payload = &[0; 4];
        assert_eq!(call(c, w, &mut out).status, Status::BadArg);

        // TRANSLATE gives the attributes risk R2 needs.
        let r = call(c, Request::new(op::TRANSLATE, [0x10, 0, 0, 0]), &mut out);
        assert_eq!(r.args[0], fake::RAM_PA as u64 + 0x10);
        assert!(r.args[1] & msg::attr::CACHEABLE != 0);
        let r = call(c, Request::new(op::TRANSLATE, [fake::MMIO_VA, 0, 0, 0]), &mut out);
        assert!(r.args[1] & msg::attr::DEVICE != 0);

        assert_eq!(view(|| Live::read(win.live(), TRIES)).guest_ns, t0);
        assert_eq!(call(c, Request::new(op::RESUME, [0; 4]), &mut out).status, Status::Ok);
        wait_event(win, &mut cur, |e| e.kind == event::kind::STATE && e.a == State::Running as u64);

        // RESET: the guest's own reset is an event of its own.
        assert_eq!(call(c, Request::new(op::RESET, [0, 0, 0, 0]), &mut out).status, Status::Ok);
        let e = wait_event(win, &mut cur, |e| e.kind == event::kind::GUEST_RESET);
        assert_eq!(e.a, 0);
        assert_eq!(call(c, Request::new(op::RESET, [7, 0, 0, 0]), &mut out).status, Status::BadArg);

        // STOP: the EEPROM is saved (its generation in the header) and hv parks.
        assert_eq!(call(c, Request::new(op::STOP, [0; 4]), &mut out).status, Status::Ok);
        wait_event(win, &mut cur, |e| e.kind == event::kind::EEPROM_DIRTY && e.a == 1);
        let mut idle = patient();
        while win.header().state() != Some(State::Parked) {
            assert!(idle());
        }
        assert_eq!(win.header().eeprom_gen.load(Relaxed), 1);
    });
    assert!(radio.stopping);
    assert_eq!(radio.resets, 1);
}

#[test]
fn breakpoints_and_watchpoints_belong_to_one_lease_holder() {
    let slot = Slot::new();
    let quit = AtomicBool::new(false);
    let (wa, ta) = (slot.win.addr(), slot.trace.addr());
    std::thread::scope(|s| {
        let h = s.spawn(|| hv(wa, ta, &quit));
        let stop = StopHv(&quit);
        let win = slot.app();
        let (e0, e1) = (win.open_channel(0), win.open_channel(1));
        let mut a = Client::new(&win, 0, e0);
        let mut b = Client::new(&win, 1, e1);
        let mut out = [0u8; MAX_RESP];
        let mut cur = win.events().oldest_cursor();

        // Without the lease: refused, naming the holder (nobody).
        let r = call(&mut a, Request::new(op::SET_BP, [0, 0x100, 0, 0]), &mut out);
        assert_eq!((r.status, r.args[0]), (Status::NotOwner, 0));
        let r = call(&mut a, Request::new(op::LEASE, [1, 0, 0, 0]), &mut out);
        assert_eq!((r.status, r.args), (Status::Ok, [6, 4]));
        assert_eq!(Lease::from_u32(win.header().lease.load(Relaxed)), Lease::Channel(0));
        assert_eq!(win.header().debug_caps.load(Relaxed), 6 | 4 << 8);
        wait_event(&win, &mut cur, |e| e.kind == event::kind::LEASE && e.a == 1);
        // B cannot take it, nor use it.
        let r = call(&mut b, Request::new(op::LEASE, [1, 0, 0, 0]), &mut out);
        assert_eq!((r.status, r.args[0]), (Status::NotOwner, 1));
        assert_eq!(call(&mut b, Request::new(op::CLR_BP, [0, 0, 0, 0]), &mut out).status, Status::NotOwner);
        assert_eq!(call(&mut b, Request::new(op::LEASE, [0, 0, 0, 0]), &mut out).status, Status::NotOwner);

        // Numbers past what the core has, kinds and lengths it cannot do.
        assert_eq!(call(&mut a, Request::new(op::SET_BP, [6, 0x100, 0, 0]), &mut out).status, Status::BadArg);
        assert_eq!(call(&mut a, Request::new(op::SET_BP, [0, 0x100, 9, 0]), &mut out).status, Status::BadArg);
        assert_eq!(call(&mut a, Request::new(op::SET_WP, [0, 0x100, 3, 2]), &mut out).status, Status::BadArg);
        assert_eq!(call(&mut a, Request::new(op::SET_WP, [0, 0x100, 4, 0]), &mut out).status, Status::BadArg);

        // A breakpoint the running program reaches.
        assert_eq!(call(&mut a, Request::new(op::SET_BP, [2, 0x200, 0, 0]), &mut out).status, Status::Ok);
        let e = wait_event(&win, &mut cur, |e| e.kind == event::kind::STOPPED);
        assert_eq!(e.stop(), Some(StopReason::Breakpoint { n: 2, pc: 0x200 }));
        assert_eq!(view(|| Live::read(win.live(), TRIES)).pc(), 0x200);
        // Resuming steps off it; it hits again a lap later.
        assert_eq!(call(&mut a, Request::new(op::RESUME, [0; 4]), &mut out).status, Status::Ok);
        let e = wait_event(&win, &mut cur, |e| e.kind == event::kind::STOPPED);
        assert_eq!(e.stop(), Some(StopReason::Breakpoint { n: 2, pc: 0x200 }));
        assert_eq!(call(&mut a, Request::new(op::CLR_BP, [2, 0, 0, 0]), &mut out).status, Status::Ok);

        // A write watchpoint on the word the instruction at 0x40 stores to.
        assert_eq!(call(&mut a, Request::new(op::SET_WP, [1, 0x140, 4, 2]), &mut out).status, Status::Ok);
        assert_eq!(call(&mut a, Request::new(op::RESUME, [0; 4]), &mut out).status, Status::Ok);
        let e = wait_event(&win, &mut cur, |e| e.kind == event::kind::STOPPED);
        assert_eq!(e.stop(), Some(StopReason::Watchpoint { n: 1, addr: 0x140 }));

        // Set one more, then reopen A's channel as if its app died: the
        // lease is given back and what A set is cleared.
        assert_eq!(call(&mut a, Request::new(op::SET_BP, [0, 0x300, 1, 0]), &mut out).status, Status::Ok);
        let e0 = win.open_channel(0);
        let mut a2 = Client::new(&win, 0, e0);
        let mut idle = patient();
        while !a2.start() {
            assert!(idle());
        }
        assert_eq!(Lease::from_u32(win.header().lease.load(Relaxed)), Lease::Free);
        let r = call(&mut b, Request::new(op::LEASE, [1, 0, 0, 0]), &mut out);
        assert_eq!(r.status, Status::Ok);
        assert_eq!(call(&mut b, Request::new(op::RESUME, [0; 4]), &mut out).status, Status::Ok);
        // Nothing left armed: the guest runs a full lap and more.
        let start = view(|| Live::read(win.live(), TRIES)).r[0];
        let mut idle = patient();
        while view(|| Live::read(win.live(), TRIES)).r[0] < start + 3000 {
            assert!(idle());
        }
        assert_eq!(win.header().state(), Some(State::Running));
        assert_eq!(call(&mut b, Request::new(op::LEASE, [0, 0, 0, 0]), &mut out).status, Status::Ok);
        drop(stop);
        h.join().expect("hv thread panicked");
    });
}

#[test]
fn gdb_and_desk_take_the_lease_in_turn() {
    let slot = Slot::new();
    let w = unsafe { Window::hv_enter(slot.win.ptr, WINDOW_SIZE) }.unwrap();
    let mut radio = FakeRadio::new();
    let mut s = Server::new();
    assert!(s.gdb_lease(&w, &mut radio, true));
    assert!(s.gdb_lease(&w, &mut radio, true), "taking it twice is fine");
    assert_eq!(Lease::from_u32(w.header().lease.load(Relaxed)), Lease::Gdb);
    // A Desk app is told GDB holds it.
    let e = w.open_channel(0);
    s.serve(&w, &mut radio, 1);
    let mut c = Client::new(&w, 0, e);
    c.send(Request::new(op::LEASE, [1, 0, 0, 0])).unwrap();
    s.serve(&w, &mut radio, 1);
    let mut out = [0u8; MAX_RESP];
    let r = c.recv(&mut out).unwrap().unwrap();
    assert_eq!((r.status, Lease::from_u32(r.args[0] as u32)), (Status::NotOwner, Lease::Gdb));
    assert!(s.gdb_lease(&w, &mut radio, false));
    c.send(Request::new(op::LEASE, [1, 0, 0, 0])).unwrap();
    s.serve(&w, &mut radio, 1);
    assert_eq!(c.recv(&mut out).unwrap().unwrap().status, Status::Ok);
    assert!(!s.gdb_lease(&w, &mut radio, true), "GDB refused while Desk holds it");
}

#[test]
fn inspection_and_sysregs_inline_and_through_scratch() {
    with_radio(|_, c| {
        let mut out = [0u8; MAX_RESP];
        let r = call(c, Request::new(op::DEVICES, [0; 4]), &mut out);
        let devs: Vec<_> = fields::Reader::new(r.data).map(|f| f.unwrap()).map(|f| (f.name, f.value)).collect();
        assert_eq!(devs, [("timer", Value::U32(0)), ("uart", Value::U32(1))]);

        // INSPECT into scratch: the response carries only the length.
        let mut rq = Request::new(op::INSPECT, [0, 0, 0, 0]);
        rq.buf_off = 0x1000;
        rq.buf_len = 0x1000;
        let r = call(c, rq, &mut out);
        assert_eq!((r.status, r.data.len()), (Status::Ok, 0));
        assert!(r.flags & msg::R_SCRATCH != 0);
        let mut b = std::vec![0u8; r.args[0] as usize];
        assert!(c.get_scratch(0x1000, &mut b));
        let f: Vec<_> = fields::Reader::new(&b).map(|f| f.unwrap().name).collect();
        assert_eq!(f, ["ticks", "enabled", "regs", "CTRL", "READS", ""]);

        // Truncated output says so.
        rq.buf_len = 20;
        let r = call(c, rq, &mut out);
        assert!(r.flags & msg::R_TRUNCATED != 0);
        // A scratch range outside the channel's share.
        rq.buf_off = (128 << 10) - 8;
        rq.buf_len = 16;
        assert_eq!(call(c, rq, &mut out).status, Status::BadArg);
        assert_eq!(call(c, Request::new(op::INSPECT, [9, 0, 0, 0]), &mut out).status, Status::BadArg);
        assert_eq!(call(c, Request::new(op::INSPECT, [1 << 40, 0, 0, 0]), &mut out).status, Status::BadArg);

        // Sysregs only paused.
        assert_eq!(call(c, Request::new(op::GET_SYSREGS, [0; 4]), &mut out).status, Status::BadState);
        call(c, Request::new(op::PAUSE, [0; 4]), &mut out);
        let r = call(c, Request::new(op::GET_SYSREGS, [0; 4]), &mut out);
        assert!(fields::Reader::new(r.data).any(|f| f.unwrap() == fields::Field { name: "DACR", value: Value::Hex32(0x5555_5555) }));

        // A READ larger than the inline limit must use scratch, and then works.
        let big = Request::new(op::READ, [fake::RAM_PA as u64, 8192, msg::Space::Pa as u64, 0]);
        assert_eq!(call(c, big, &mut out).status, Status::TooBig);
        let r = call(c, Request { buf_off: 0, buf_len: 8192, ..big }, &mut out);
        assert_eq!((r.status, r.args[0]), (Status::Ok, 8192));
        // WRITE from scratch.
        assert!(c.put_scratch(0x4000, b"from scratch"));
        let w = Request { buf_off: 0x4000, buf_len: 12, ..Request::new(op::WRITE, [0x3000, msg::Space::Va as u64, 0, 0]) };
        assert_eq!(call(c, w, &mut out).status, Status::Ok);
        let r = call(c, Request::new(op::READ, [0x3000, 12, 0, 0]), &mut out);
        assert_eq!(r.data, b"from scratch");

        // Firmware ops, and the reserved snapshot ops.
        assert_eq!(call(c, Request::new(op::SD_INSERT, [0; 4]), &mut out).status, Status::Ok);
        assert_eq!(call(c, Request::new(op::SD_INSERT, [0; 4]), &mut out).status, Status::BadState);
        assert_eq!(call(c, Request::new(op::SD_EJECT, [0; 4]), &mut out).status, Status::Ok);
        let r = call(c, Request::new(op::EEPROM_SNAPSHOT, [0; 4]), &mut out);
        assert_eq!((r.status, r.args[0]), (Status::Ok, 1));
        assert_eq!(call(c, Request::new(op::SNAP_SAVE, [0; 4]), &mut out).status, Status::Unsupported);
        assert_eq!(call(c, Request::new(op::SNAP_RESTORE, [0; 4]), &mut out).status, Status::Unsupported);
        assert_eq!(call(c, Request::new(0x7777, [0; 4]), &mut out).status, Status::Unsupported);
    });
}

#[test]
fn a_filtered_trace_and_an_overtaken_reader() {
    with_radio(|win, c| {
        let mut out = [0u8; MAX_RESP];
        let t = win.trace().unwrap();
        // Off: nothing recorded.
        let before = t.head();
        let mut idle = patient();
        let tick = view(|| Live::read(win.live(), TRIES)).tick;
        while view(|| Live::read(win.live(), TRIES)).tick < tick + 5 {
            assert!(idle());
        }
        assert_eq!(t.head(), before);

        // IRQs only.
        let f = TraceFilter { classes: 1 << trace::kind::IRQ_RAISED, ..TraceFilter::OFF };
        let mut buf = [0u8; 64];
        let mut w = crate::tlv::Writer::new(&mut buf);
        f.encode(&mut w);
        let n = w.len();
        let mut rq = Request::new(op::TRACE_SET, [0; 4]);
        rq.payload = &buf[..n];
        assert_eq!(call(c, rq, &mut out).status, Status::Ok);
        let mut cur = t.tail_cursor();
        let mut got = 0;
        while got < 50 {
            match t.read(&mut cur) {
                Read::Record(w) => {
                    let r = TraceRecord::from_words(&w);
                    assert_eq!((r.kind, r.addr, r.pc % 40), (trace::kind::IRQ_RAISED, 42, 0));
                    got += 1;
                }
                Read::Empty => assert!(idle()),
                Read::Overtaken { .. } => {}
            }
        }
        // A mark, so two runs can be lined up.
        let all = TraceFilter::all();
        let mut buf2 = [0u8; 64];
        let mut w = crate::tlv::Writer::new(&mut buf2);
        all.encode(&mut w);
        let n = w.len();
        rq.payload = &buf2[..n];
        assert_eq!(call(c, rq, &mut out).status, Status::Ok);
        assert_eq!(call(c, Request::new(op::TRACE_MARK, [0x5eed, 0, 0, 0]), &mut out).status, Status::Ok);
        // Everything, 100 records a tick into a 4096-record ring: a reader
        // that waits is overtaken and told how much it lost.
        let mut slow = t.head();
        let target = slow + 3 * t.capacity();
        while t.head() < target {
            assert!(idle());
        }
        assert!(matches!(t.read(&mut slow), Read::Overtaken { lost } if lost > t.capacity()));
        // Malformed filters are refused, not half applied.
        rq.payload = &[1, 0, 9, 0];
        assert_eq!(call(c, rq, &mut out).status, Status::BadRequest);
    });
}

#[test]
fn links_echo_through_the_wrap_and_fpctl_drives_the_panel_view() {
    with_radio(|win, _| {
        let mut idle = patient();
        // fpctl: a key and a pot, a bad line, all tapped.
        while win.tap_named("fpctl").is_none() {
            assert!(idle());
        }
        let tap = win.tap_named("fpctl").unwrap();
        tap.set_listening(true);
        win.link_in(Link::Fpctl).push(b"key 3 1\npot 2 200\nfly away\n");
        let mut text = Vec::new();
        while text.len() < 8 {
            let mut b = [0u8; 64];
            let n = win.link_out(Link::Fpctl).pop(&mut b);
            text.extend_from_slice(&b[..n]);
            if n == 0 {
                assert!(idle());
            }
        }
        assert_eq!(text, b"ok\nok\n?\n");
        let mut p = view(|| Panel::read(win.panel(), TRIES));
        while !p.key_down(3) {
            assert!(idle());
            p = view(|| Panel::read(win.panel(), TRIES));
        }
        assert_eq!(p.pot(2), Some(200));
        let mut seen = Vec::new();
        while let Some(r) = tap.pop_tap() {
            if r.dir == 0 {
                seen.extend_from_slice(r.bytes());
            }
        }
        assert_eq!(seen, b"key 3 1\npot 2 200\nfly away\n");

        // CI-V: 1 MB through a 256 KB ring and a 64 KB one, many times
        // round both, in order.
        let (tx, rx) = (win.link_in(Link::Civ), win.link_out(Link::Civ));
        let total = 1 << 20;
        let (mut sent, mut recvd) = (0usize, 0usize);
        while recvd < total {
            if sent < total {
                let chunk: Vec<u8> = (sent..(sent + 3000).min(total)).map(|v| (v % 251) as u8).collect();
                sent += tx.push(&chunk);
            }
            let mut b = [0u8; 4096];
            let n = rx.pop(&mut b);
            for &x in &b[..n] {
                assert_eq!(x, (recvd % 251) as u8);
                recvd += 1;
            }
            if n == 0 {
                assert!(idle());
            }
        }
        // A new client's session starts clean.
        let gdb = win.link_in(Link::Gdb);
        gdb.push(b"stale half packet");
        gdb.new_session();
        gdb.push(b"$?#3f");
        // Waiting for 5 bytes, not for the right 5, let this read before
        // the echo had fully arrived: under load the first pop can return
        // a short chunk (some stale bytes, or only part of the new one),
        // reaching length 5 without yet ending in the new command. This
        // is the same check as the final assert below, just made to hold
        // until the data backs it up instead of at a length it could
        // reach too early.
        let mut got = Vec::new();
        while !got.ends_with(b"$?#3f") {
            let mut b = [0u8; 64];
            let n = win.link_out(Link::Gdb).pop(&mut b);
            got.extend_from_slice(&b[..n]);
            if n == 0 {
                assert!(idle());
            }
        }
        // The stale bytes may have been echoed before the session changed,
        // but never after: the new client's bytes end the stream.
        assert!(got.ends_with(b"$?#3f"));
    });
}

#[test]
fn the_views_speaker_and_log_reach_the_app() {
    with_radio(|win, _| {
        let mut idle = patient();
        let mut lcd = view(|| Lcd::read(win.lcd(), TRIES));
        while lcd.changes < 2 {
            assert!(idle());
            lcd = view(|| Lcd::read(win.lcd(), TRIES));
        }
        assert_eq!((lcd.width, lcd.height, lcd.count), (fake::LCD_W, fake::LCD_H, 1));
        assert_eq!(lcd.planes[0].pa, fake::RAM_PA + fake::LCD_OFF as u32);
        let mut st = view(|| Stats::read(win.stats(), TRIES));
        while st.period < 1 {
            assert!(idle());
            st = view(|| Stats::read(win.stats(), TRIES));
        }
        assert_eq!(st.get("ticks"), Some(1000));
        // Live ticks only go forward, read while hv publishes them.
        let mut last = 0;
        for _ in 0..1000 {
            let l = view(|| Live::read(win.live(), TRIES));
            assert!(l.valid && l.tick >= last);
            last = l.tick;
        }
        assert_eq!(win.speaker().pcm_format(), (48_000, 1));
        let mut s = [0i16; 96];
        let mut n = 0;
        while n < 96 {
            n += win.speaker().pop_pcm(&mut s[n..]);
            if n < 96 {
                assert!(idle());
            }
        }
        let mut log = [0u8; 64];
        let n = win.log().pop(&mut log);
        assert_eq!(&log[..n], b"fake: running\n");
        assert!(win.header().heartbeat.load(Relaxed) > 0);
    });
}

#[test]
fn malformed_requests_are_answered_not_trusted() {
    let slot = Slot::new();
    let w = unsafe { Window::hv_enter(slot.win.ptr, WINDOW_SIZE) }.unwrap();
    let mut radio = FakeRadio::new();
    let mut s = Server::new();
    let e = w.open_channel(5);
    s.serve(&w, &mut radio, 1);
    let mut c = Client::new(&w, 5, e);
    assert!(c.start());
    let rq = w.requests(5);
    let mut out = [0u8; MAX_RESP];

    // Framing that cannot be a message: the ring is dropped, seq 0.
    rq.push(&u32::MAX.to_le_bytes());
    rq.push(b"garbage");
    s.serve(&w, &mut radio, 4);
    let r = c.recv(&mut out).unwrap().unwrap();
    assert_eq!((r.seq, r.status), (0, Status::BadRequest));
    assert!(rq.is_empty());

    // Well framed, but shorter than a request head.
    assert!(rq.push_msg(&[7, 0, 0, 0, 1]));
    s.serve(&w, &mut radio, 4);
    let r = c.recv(&mut out).unwrap().unwrap();
    assert_eq!((r.seq, r.status), (7, Status::BadRequest));

    // A head whose payload length disagrees, and one with a reserved bit.
    let mut b = [0u8; 128];
    let n = Request { seq: 8, ..Request::new(op::PAUSE, [0; 4]) }.encode(&mut b).unwrap();
    b[48] = 3;
    assert!(rq.push_msg(&b[..n]));
    b[48] = 0;
    b[0] = 9;
    b[53] = 1;
    assert!(rq.push_msg(&b[..n]));
    s.serve(&w, &mut radio, 4);
    let r = c.recv(&mut out).unwrap().unwrap();
    assert_eq!((r.seq, r.op, r.status), (8, op::PAUSE, Status::BadRequest));
    let r = c.recv(&mut out).unwrap().unwrap();
    assert_eq!((r.seq, r.status), (9, Status::BadRequest));
    assert_eq!(radio.state(), State::Running, "nothing malformed was acted on");
    assert_eq!(s.counts().1, 4);

    // And the channel works afterwards.
    c.send(Request::new(op::HELLO, [ABI_VERSION as u64, 0, 0, 0])).unwrap();
    s.serve(&w, &mut radio, 4);
    assert_eq!(c.recv(&mut out).unwrap().unwrap().status, Status::Ok);
}

#[test]
fn a_client_that_stops_reading_stalls_only_its_own_channel() {
    let slot = Slot::new();
    let w = unsafe { Window::hv_enter(slot.win.ptr, WINDOW_SIZE) }.unwrap();
    let mut radio = FakeRadio::new();
    let mut s = Server::new();
    let (e0, e1) = (w.open_channel(0), w.open_channel(1));
    s.serve(&w, &mut radio, 1);
    let mut lazy = Client::new(&w, 0, e0);
    let mut busy = Client::new(&w, 1, e1);
    // Big responses (4 KB reads) fill a 64 KB response ring in 15.
    let rd = Request::new(op::READ, [fake::RAM_PA as u64, 4096, msg::Space::Pa as u64, 0]);
    let mut queued = 0;
    while lazy.send(rd).is_ok() {
        queued += 1;
        if queued == 40 {
            break;
        }
    }
    for _ in 0..10 {
        s.serve(&w, &mut radio, 64);
    }
    let served = s.counts().0 as usize;
    assert!(served < queued, "hv stopped taking requests it had no room to answer");
    assert!(!w.requests(0).is_empty());
    // Another channel is served meanwhile.
    busy.send(Request::new(op::HELLO, [ABI_VERSION as u64, 0, 0, 0])).unwrap();
    s.serve(&w, &mut radio, 64);
    let mut out = [0u8; MAX_RESP];
    assert_eq!(busy.recv(&mut out).unwrap().unwrap().status, Status::Ok);
    // The lazy client catches up and loses nothing, in order.
    let mut seqs = Vec::new();
    while seqs.len() < queued {
        s.serve(&w, &mut radio, 64);
        while let Some(r) = lazy.recv(&mut out).unwrap() {
            assert_eq!((r.status, r.data.len()), (Status::Ok, 4096));
            seqs.push(r.seq);
        }
    }
    assert_eq!(seqs, (1..=queued as u32).collect::<Vec<_>>());
    // 160 KB of answers through a 64 KB ring, in whole messages.
    assert_eq!(queued, 40);
}

#[test]
fn a_new_channel_owner_waits_for_hv_and_never_sees_old_answers() {
    let slot = Slot::new();
    let w = unsafe { Window::hv_enter(slot.win.ptr, WINDOW_SIZE) }.unwrap();
    let mut radio = FakeRadio::new();
    let mut s = Server::new();
    let e = w.open_channel(3);
    let mut old = Client::new(&w, 3, e);
    assert_eq!(old.send(Request::new(op::HELLO, [0; 4])), Err(ClientError::NotReady));
    s.serve(&w, &mut radio, 4);
    old.send(Request::new(op::HELLO, [ABI_VERSION as u64, 0, 0, 0])).unwrap();
    s.serve(&w, &mut radio, 4);
    // The old owner leaves a request and an unread answer behind.
    old.send(Request::new(op::PAUSE, [0; 4])).unwrap();
    let e2 = w.open_channel(3);
    let mut new = Client::new(&w, 3, e2);
    assert!(!new.start());
    s.serve(&w, &mut radio, 4);
    assert!(new.start());
    assert_eq!(radio.state(), State::Running, "the old owner's PAUSE was dropped");
    let mut out = [0u8; MAX_RESP];
    assert_eq!(new.recv(&mut out).unwrap(), None, "the old owner's answer was dropped");
}

#[test]
fn the_standard_layout_matches_its_documented_offsets() {
    // lib.rs's table, for an agent on the sibling kernel side with only the docs: checked here
    // as numbers the code produces, not as text.
    let l = Layout::standard();
    let want: [(Region, u32, u32, u32, u32); 13] = [
        (Region::Live, 0x1000, 0x1000, 1, 0),
        (Region::Stats, 0x2000, 0x1000, 1, 0),
        (Region::Lcd, 0x3000, 0x1000, 1, 0),
        (Region::Panel, 0x4000, 0x1000, 1, 0),
        (Region::Events, 0x5000, 0x21000, 1, 4096),
        (Region::Log, 0x26000, 0x11000, 1, 0x10000),
        (Region::CtlReq, 0x37000, 0x11000, 8, 0x10000),
        (Region::CtlResp, 0xbf000, 0x11000, 8, 0x10000),
        (Region::LinkIn, 0x147000, 0x41000, 4, 0x40000),
        (Region::LinkOut, 0x24b000, 0x11000, 4, 0x10000),
        (Region::Tap, 0x28f000, 0x41000, 8, 0x40000),
        (Region::Speaker, 0x497000, 0x21000, 1, 0x20000),
        (Region::Scratch, 0x4b8000, 0x100000, 1, 0x100000),
    ];
    for (r, off, stride, count, cap) in want {
        let d = l.get(r);
        assert_eq!((d.off, d.stride, d.count, d.cap), (off, stride, count, cap), "{:?}", r);
    }
    assert_eq!(l.end(), 0x5b8000);
}

#[test]
fn a_slot_the_park_never_gave_back_is_lost_with_what_hv_last_said() {
    let slot = Slot::new();
    let h = slot.app().header() as *const crate::Header;
    let h = unsafe { &*h };
    // hv said Parked, then the park's acknowledgement never came.
    h.set_state(State::Parked);
    h.set_lost();
    let raw = |off: usize| unsafe { (slot.win.ptr.add(off) as *const u32).read() };
    assert_eq!(raw(0x40), 6);
    assert_eq!(h.state(), Some(State::Lost));
    assert_eq!(raw(0x50), fault::NO_ACK);
    assert_eq!(h.fault_detail.load(Relaxed), State::Parked as u64);
}

#[test]
#[allow(clippy::assertions_on_constants)] // Layout invariants, pinned in a test so a failure names the test.
fn the_park_exit_codes_are_distinct_and_named() {
    use crate::park::exit;
    let codes = [exit::PARKED, exit::FAULTED, exit::REFUSED, exit::NOT_COHERENT];
    assert_eq!(codes, [0, 1, 2, 3]);
    for (i, &a) in codes.iter().enumerate() {
        assert_ne!(exit::name(a), "unknown exit code");
        for &b in &codes[i + 1..] {
            assert_ne!(exit::name(a), exit::name(b));
        }
    }
    assert_eq!(exit::name(4), "unknown exit code");
    // The ack waits are short against a person, long against hv's exit.
    assert!(crate::park::ACK_TIMEOUT_MS < crate::park::ENTRY_TIMEOUT_MS);
}
