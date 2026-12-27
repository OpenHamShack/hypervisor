//! A handle on one slot's shared window, for either side.
//!
//! The kernel [`Window::format`]s it before START; hv attaches with
//! [`Window::hv_enter`] at entry; an app (or the kernel again) with
//! [`Window::attach`]. Each keeps its own checked copy of the layout, so
//! nothing written to the header afterwards can send it outside the
//! window. The handle is two pointers and that copy: cheap to copy into
//! each thread that needs it.

use crate::flight::{Flight, FlightCtl, RECORD};
use crate::header::{AbiError, ChannelCtl, Config, Header, MAGIC, State, fault};
use crate::layout::{ALIGN, CHANNELS, HEADER_SIZE, Layout, Link, Region, TAPS};
use crate::ring::Ring;
use crate::seqlock::{LCD_W, LIVE_W, PANEL_W, STATS_W, Seq};
use crate::ABI_VERSION;
use core::sync::atomic::Ordering::{Acquire, Relaxed, Release};

#[derive(Clone, Copy)]
pub struct Window {
    base: *mut u8,
    len: usize,
    layout: Layout,
    trace: Option<(*const u8, u32)>,
}

// Everything reached through the handle is atomics or rings with their
// own single-producer, single-consumer discipline.
unsafe impl Send for Window {}
unsafe impl Sync for Window {}

/// What the kernel writes when it formats a window.
#[derive(Clone, Copy, Debug)]
pub struct Init<'a> {
    pub slot: u32,
    pub radio: &'a str,
    pub layout: Layout,
    pub config: Config,
}

impl Window {
    /// The kernel, before START: zero the window and write the header,
    /// the layout table and the config. The state is Loading. Magic and
    /// version go in last, so an hv that somehow looked early sees an
    /// unformatted window rather than half of one.
    ///
    /// # Safety
    /// `base` is `len` bytes, 4 KB aligned, that nothing else uses while
    /// this runs (hv is in the park).
    pub unsafe fn format(base: *mut u8, len: usize, init: &Init) -> Result<Window, AbiError> {
        if len < HEADER_SIZE || !(base as usize).is_multiple_of(4096) {
            return Err(AbiError::Size);
        }
        init.layout.check(len).map_err(AbiError::Layout)?;
        let c = &init.config;
        if c.trace_records != 0 && !c.trace_records.is_power_of_two() {
            return Err(AbiError::Size);
        }
        unsafe { core::ptr::write_bytes(base, 0, len) };
        let h = unsafe { &*(base as *const Header) };
        h.header_size.store(HEADER_SIZE as u32, Relaxed);
        h.window_size.store(len as u32, Relaxed);
        h.slot.store(init.slot, Relaxed);
        h.set_radio_name(init.radio);
        h.set_layout(&init.layout);
        h.set_config(c);
        let w = Window { base, len, layout: init.layout, trace: None };
        let ev = w.layout.get(Region::Events);
        w.flight_ctl(Region::Events).cap.store(ev.cap, Relaxed);
        h.set_state(State::Loading);
        h.abi.store(ABI_VERSION, Relaxed);
        h.magic.store(MAGIC, Release);
        Ok(w)
    }

    /// Any side: attach to a formatted window, refusing a wrong magic, a
    /// wrong ABI version or a bad layout.
    ///
    /// # Safety
    /// `base` is `len` bytes, mapped for as long as the handle is used.
    pub unsafe fn attach(base: *mut u8, len: usize) -> Result<Window, AbiError> {
        if len < HEADER_SIZE || !(base as usize).is_multiple_of(ALIGN) {
            return Err(AbiError::Size);
        }
        let h = unsafe { &*(base as *const Header) };
        if h.magic.load(Acquire) != MAGIC {
            return Err(AbiError::Magic);
        }
        let abi = h.abi.load(Relaxed);
        if abi != ABI_VERSION {
            return Err(AbiError::Version { found: abi, want: ABI_VERSION });
        }
        if h.header_size.load(Relaxed) as usize != HEADER_SIZE || (h.window_size.load(Relaxed) as usize) > len {
            return Err(AbiError::Size);
        }
        let layout = h.layout();
        if !h.table_tail_clear() {
            return Err(AbiError::Layout(crate::layout::LayoutError::Reserved));
        }
        layout.check(h.window_size.load(Relaxed) as usize).map_err(AbiError::Layout)?;
        Ok(Window { base, len, layout, trace: None })
    }

    /// hv, at entry: announce its version, then attach. On a refusal it
    /// writes the reason into the frozen fields (state Faulted, the fault
    /// kind) and the caller goes back to the park without touching
    /// anything else.
    ///
    /// # Safety
    /// As [`Window::attach`].
    pub unsafe fn hv_enter(base: *mut u8, len: usize) -> Result<Window, AbiError> {
        let h = unsafe { &*(base as *const Header) };
        h.hv_abi.store(ABI_VERSION, Release);
        let r = unsafe { Window::attach(base, len) };
        if let Err(e) = r {
            let kind = match e {
                AbiError::Version { .. } => fault::ABI,
                _ => fault::LAYOUT,
            };
            h.set_fault(kind, 0, 0);
        }
        r
    }

    /// Add the trace records, mapped wherever this side maps them (hv
    /// read-write, an app read-only), `len` bytes.
    ///
    /// # Safety
    /// `recs` is `len` bytes, 8-byte aligned, mapped while the handle is.
    pub unsafe fn with_trace(mut self, recs: *const u8, len: usize) -> Result<Window, AbiError> {
        let n = self.header().trace_records.load(Relaxed);
        if !n.is_power_of_two() || n as usize * RECORD > len || !(recs as usize).is_multiple_of(8) {
            return Err(AbiError::Size);
        }
        self.trace = Some((recs, n));
        Ok(self)
    }

    pub fn header(&self) -> &Header {
        unsafe { &*(self.base as *const Header) }
    }

    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn item(&self, r: Region, i: usize) -> *mut u8 {
        let d = self.layout.get(r);
        assert!(i < d.count as usize, "{:?} {} of {}", r, i, d.count);
        // Inside the window: the layout was checked.
        unsafe { self.base.add(d.item(i)) }
    }

    fn ring(&self, r: Region, i: usize) -> Ring<'_> {
        unsafe { Ring::at(self.item(r, i), self.layout.get(r).cap) }
    }

    /// hv's log text, to the kernel.
    pub fn log(&self) -> Ring<'_> {
        self.ring(Region::Log, 0)
    }

    /// hv: a line of log text. What does not fit is dropped and counted:
    /// hv never waits for the kernel.
    pub fn log_str(&self, s: &str) {
        let r = self.log();
        let n = r.push(s.as_bytes());
        if n < s.len() {
            r.count_dropped((s.len() - n) as u32);
        }
    }

    /// Channel `ch`'s requests (its app produces, hv consumes).
    pub fn requests(&self, ch: usize) -> Ring<'_> {
        self.ring(Region::CtlReq, ch)
    }

    /// Channel `ch`'s responses (hv produces, its app consumes).
    pub fn responses(&self, ch: usize) -> Ring<'_> {
        self.ring(Region::CtlResp, ch)
    }

    pub fn channel(&self, ch: usize) -> &ChannelCtl {
        &self.header().channels[ch]
    }

    /// The kernel: hand channel `ch` to a new owner (or take it back).
    /// Returns the epoch the new owner waits for (`Client::start`).
    pub fn open_channel(&self, ch: usize) -> u32 {
        let c = self.channel(ch);
        let e = c.epoch.load(Relaxed).wrapping_add(1);
        c.epoch.store(e, Release);
        e
    }

    /// Toward hv on `link` (the kernel or an app produces).
    pub fn link_in(&self, l: Link) -> Ring<'_> {
        self.ring(Region::LinkIn, l as usize)
    }

    /// From hv on `link`.
    pub fn link_out(&self, l: Link) -> Ring<'_> {
        self.ring(Region::LinkOut, l as usize)
    }

    pub fn tap(&self, i: usize) -> Ring<'_> {
        self.ring(Region::Tap, i)
    }

    /// The tap hv named `name`, if any.
    pub fn tap_named(&self, name: &str) -> Option<Ring<'_>> {
        (0..TAPS).find(|&i| crate::seqlock::name_str(&self.header().tap_name(i)) == name).map(|i| self.tap(i))
    }

    pub fn speaker(&self) -> Ring<'_> {
        self.ring(Region::Speaker, 0)
    }

    fn flight_ctl(&self, r: Region) -> &FlightCtl {
        unsafe { &*(self.item(r, 0) as *const FlightCtl) }
    }

    pub fn events(&self) -> Flight<'_> {
        let ctl = self.flight_ctl(Region::Events);
        let recs = unsafe { self.item(Region::Events, 0).add(crate::flight::FLIGHT_CTL) };
        unsafe { Flight::new(ctl, recs, self.layout.get(Region::Events).cap) }
    }

    /// The trace ring, once [`Window::with_trace`] has given its records.
    pub fn trace(&self) -> Option<Flight<'_>> {
        let (recs, n) = self.trace?;
        Some(unsafe { Flight::new(&self.header().trace, recs, n) })
    }

    fn seq<const W: usize>(&self, r: Region) -> &Seq<W> {
        unsafe { &*(self.item(r, 0) as *const Seq<W>) }
    }

    pub fn live(&self) -> &Seq<LIVE_W> {
        self.seq(Region::Live)
    }

    pub fn stats(&self) -> &Seq<STATS_W> {
        self.seq(Region::Stats)
    }

    pub fn lcd(&self) -> &Seq<LCD_W> {
        self.seq(Region::Lcd)
    }

    pub fn panel(&self) -> &Seq<PANEL_W> {
        self.seq(Region::Panel)
    }

    /// Bytes of scratch each channel owns: an equal share, cache-line
    /// aligned.
    pub fn scratch_share(&self) -> usize {
        (self.layout.get(Region::Scratch).cap as usize / CHANNELS) & !(ALIGN - 1)
    }

    /// Channel `ch`'s share of the scratch buffer: `(pointer, length)`.
    /// Offsets in a request's `buf_off` are from its start.
    pub fn scratch(&self, ch: usize) -> (*mut u8, usize) {
        assert!(ch < CHANNELS);
        let s = self.scratch_share();
        (unsafe { self.item(Region::Scratch, 0).add(ch * s) }, s)
    }
}
