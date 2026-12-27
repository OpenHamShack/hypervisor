//! The control protocol's server: parsing, checking and dispatch, generic
//! over the radio behind it.
//!
//! hv implements [`RadioTarget`] (work package A3) and calls
//! [`Server::serve`] from its housekeeping tick; `fake::FakeRadio`
//! implements it for host tests and for the sibling kernel's radiokit. Everything the
//! protocol promises that does not depend on the radio is enforced here,
//! once, and tested here: the paused-only ops, MMIO only on request, the
//! debug lease and its clean-up, scratch ranges inside the channel's
//! share, malformed messages answered rather than trusted, events and the
//! header's state kept in step with the target.
//!
//! **hv never waits.** The server takes a request only when the response
//! ring has room for the largest response, so a client that stops reading
//! stalls only its own channel. `budget` bounds the requests served per
//! call, so the time a tick spends here is bounded too.

use crate::event::{Event, StopReason, kind as ev};
use crate::header::State;
use crate::layout::CHANNELS;
use crate::msg::*;
use crate::tlv::fields;
use crate::trace::TraceFilter;
use crate::window::Window;
use crate::ABI_VERSION;
use core::sync::atomic::Ordering::{Acquire, Release};

/// What TRANSLATE answers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Translation {
    pub pa: u64,
    /// [`crate::msg::attr`] bits.
    pub attrs: u64,
}

/// Something the target has to tell the window's readers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetEvent {
    Stopped(StopReason),
    /// The guest reset itself: `how` 0 chip, 1 watchdog, 2 other; `pc`
    /// where it restarts.
    GuestReset { how: u64, pc: u32 },
    /// The EEPROM image in its region is now this generation.
    EepromDirty(u64),
}

/// The radio behind the protocol: gdbstub's `Target`, plus run control,
/// trace, inspection and firmware. Everything optional answers
/// UNSUPPORTED by default, so hv can implement it in the order the phases
/// need it.
///
/// The server has already checked what the protocol promises (state,
/// lease, ranges) before it calls; the target checks what only it can
/// (whether an address is mapped, whether a watchpoint length is one the
/// hardware can do).
pub trait RadioTarget {
    /// Running or Paused. (Parked, Loading, Stopping and Faulted belong
    /// to the run loop, not the protocol.)
    fn state(&self) -> State;
    /// Guest time, for event stamps.
    fn now_ns(&self) -> u64;

    fn pause(&mut self) -> Result<(), Status>;
    fn resume(&mut self) -> Result<(), Status>;
    /// Run `n` instructions, then report `Stopped(Step)`.
    fn step(&mut self, n: u64) -> Result<(), Status>;
    fn reset(&mut self, how: Reset) -> Result<(), Status>;
    /// Ask to stop: the run loop saves the EEPROM and parks after this
    /// call's response has gone.
    fn stop(&mut self) -> Result<(), Status>;

    fn regs(&mut self) -> Result<Regs, Status>;
    fn set_regs(&mut self, r: &Regs) -> Result<(), Status>;
    fn sysregs(&mut self, _out: &mut fields::Writer) -> Result<(), Status> {
        Err(Status::Unsupported)
    }

    /// All of `buf`, or an error: no partial reads.
    fn read_mem(&mut self, space: Space, addr: u64, buf: &mut [u8]) -> Result<(), Status>;
    /// `space` is Va or Pa, never Mmio.
    fn write_mem(&mut self, space: Space, addr: u64, data: &[u8]) -> Result<(), Status>;
    fn translate(&mut self, _va: u64) -> Result<Translation, Status> {
        Err(Status::Unsupported)
    }

    /// (breakpoints, watchpoints) the radio core has. 0 for none.
    fn debug_caps(&self) -> (u8, u8) {
        (0, 0)
    }
    fn set_bp(&mut self, _n: u8, _addr: u32, _kind: BpKind) -> Result<(), Status> {
        Err(Status::Unsupported)
    }
    fn clr_bp(&mut self, _n: u8) -> Result<(), Status> {
        Err(Status::Unsupported)
    }
    /// `access`: 1 read, 2 write, 3 both.
    fn set_wp(&mut self, _n: u8, _addr: u32, _len: u32, _access: u8) -> Result<(), Status> {
        Err(Status::Unsupported)
    }
    fn clr_wp(&mut self, _n: u8) -> Result<(), Status> {
        Err(Status::Unsupported)
    }

    fn trace_set(&mut self, _f: &TraceFilter) -> Result<(), Status> {
        Err(Status::Unsupported)
    }
    fn trace_mark(&mut self, _v: u64) -> Result<(), Status> {
        Err(Status::Unsupported)
    }

    fn devices(&mut self, _out: &mut fields::Writer) -> Result<(), Status> {
        Err(Status::Unsupported)
    }
    /// BAD_ARG for an id it does not have.
    fn inspect(&mut self, _id: u32, _out: &mut fields::Writer) -> Result<(), Status> {
        Err(Status::Unsupported)
    }

    fn sd_insert(&mut self) -> Result<(), Status> {
        Err(Status::Unsupported)
    }
    fn sd_eject(&mut self) -> Result<(), Status> {
        Err(Status::Unsupported)
    }
    /// Write the EEPROM back now; its new generation.
    fn eeprom_snapshot(&mut self) -> Result<u64, Status> {
        Err(Status::Unsupported)
    }

    /// The next thing to report, oldest first; the server drains these
    /// into the event ring at every `serve`.
    fn take_event(&mut self) -> Option<TargetEvent> {
        None
    }
}

/// The server's state: one per radio, in hv's statics. About 8.5 KB, all
/// of it the two message buffers, so that serving needs no stack beyond
/// a few words.
pub struct Server {
    core: Core,
    req: [u8; MAX_REQ],
    resp: [u8; MAX_RESP],
}

struct Core {
    epochs: [u32; CHANNELS],
    lease: Lease,
    /// Breakpoints and watchpoints set under the current lease, so giving
    /// it back clears exactly those.
    bps: u32,
    wps: u32,
    /// The state last published to the header.
    shown: Option<State>,
    next: usize,
    served: u64,
    malformed: u64,
}

impl Default for Server {
    fn default() -> Self {
        Self::new()
    }
}

/// Where an op's variable-length output goes.
#[derive(Clone, Copy)]
enum Sink {
    Inline,
    Scratch(*mut u8, usize),
}

/// What an op sets in its response besides the status.
#[derive(Default)]
struct Out {
    args: [u64; 2],
    flags: u32,
    /// Bytes of inline data.
    dlen: usize,
}

impl Sink {
    /// The buffer variable output goes to.
    fn buf(self, inline: &mut [u8]) -> &mut [u8] {
        match self {
            Sink::Inline => inline,
            // The client gave this range and does not touch it until the
            // response arrives (msg.rs, "Output").
            Sink::Scratch(p, l) => unsafe { core::slice::from_raw_parts_mut(p, l) },
        }
    }

    /// Record `n` bytes produced.
    fn produced(self, out: &mut Out, n: usize) {
        out.args[0] = n as u64;
        match self {
            Sink::Inline => out.dlen = n,
            Sink::Scratch(..) => out.flags |= R_SCRATCH,
        }
    }
}

impl Server {
    pub const fn new() -> Server {
        Server {
            core: Core {
                epochs: [0; CHANNELS],
                lease: Lease::Free,
                bps: 0,
                wps: 0,
                shown: None,
                next: 0,
                served: 0,
                malformed: 0,
            },
            req: [0; MAX_REQ],
            resp: [0; MAX_RESP],
        }
    }

    pub fn lease(&self) -> Lease {
        self.core.lease
    }

    /// Requests answered, and of them how many were refused as malformed.
    pub fn counts(&self) -> (u64, u64) {
        (self.core.served, self.core.malformed)
    }

    /// Serve up to `budget` requests across the channels, round robin
    /// from where the last call stopped, and publish the target's events
    /// and state. Returns how many were served.
    pub fn serve<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &mut T, budget: usize) -> usize {
        let caps = t.debug_caps();
        win.header().debug_caps.store(caps.0 as u32 | (caps.1 as u32) << 8, Release);
        self.core.pump(win, t);
        for ch in 0..CHANNELS {
            self.core.check_epoch(win, t, ch);
        }
        let mut done = 0;
        let mut idle = 0;
        while done < budget && idle < CHANNELS {
            let ch = self.core.next;
            self.core.next = (ch + 1) % CHANNELS;
            if self.serve_one(win, t, ch) {
                done += 1;
                idle = 0;
                self.core.pump(win, t);
            } else {
                idle += 1;
            }
        }
        done
    }

    fn serve_one<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &mut T, ch: usize) -> bool {
        let (rq, rs) = (win.requests(ch), win.responses(ch));
        if rq.is_empty() || !rs.fits_msg(MAX_RESP) {
            return false;
        }
        let len = match rq.pop_msg(&mut self.req) {
            Ok(Some(n)) => {
                self.core.served += 1;
                self.core.dispatch(win, t, ch, &self.req[..n], &mut self.resp)
            }
            Ok(None) => return false,
            Err(_) => {
                // The framing is gone and the ring has been dropped: say
                // so, with the only sequence number there can be.
                self.core.malformed += 1;
                Response::encode_head(&mut self.resp, 0, 0, Status::BadRequest, [0; 2], 0, 0)
            }
        };
        rs.push_msg(&self.resp[..len]);
        true
    }

    /// hv's GDB stub: take the debug registers on attach (false if a Desk
    /// app holds them: the stub tells GDB so) or give them back on
    /// detach. GDB's own breakpoints are the stub's to clear.
    pub fn gdb_lease<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &mut T, take: bool) -> bool {
        match (take, self.core.lease) {
            (true, Lease::Free) => {
                self.core.set_lease(win, t, Lease::Gdb);
                true
            }
            (true, l) => l == Lease::Gdb,
            (false, Lease::Gdb) => {
                self.core.set_lease(win, t, Lease::Free);
                true
            }
            (false, _) => false,
        }
    }

    /// Drain the target's events into the ring, and publish its state
    /// (with a STATE event) when it changed. Called by `serve`; hv may
    /// also call it straight after a breakpoint, so the stop is visible
    /// before the next tick.
    pub fn pump<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &mut T) {
        self.core.pump(win, t)
    }
}

impl Core {
    /// A channel handed to a new owner: drop what the old one left, give
    /// back its lease, and tell the new one it may start.
    fn check_epoch<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &mut T, ch: usize) {
        let c = win.channel(ch);
        let e = c.epoch.load(Acquire);
        if e == self.epochs[ch] {
            return;
        }
        win.requests(ch).clear();
        if self.lease == Lease::Channel(ch as u8) {
            self.release(win, t);
        }
        self.epochs[ch] = e;
        c.served.store(e, Release);
    }

    /// Decode a request, run it, and encode the response into `resp`;
    /// the response's length.
    fn dispatch<T: RadioTarget + ?Sized>(
        &mut self,
        win: &Window,
        t: &mut T,
        ch: usize,
        req: &[u8],
        resp: &mut [u8],
    ) -> usize {
        let rq = match Request::decode(req) {
            Ok(r) => r,
            Err(_) => {
                self.malformed += 1;
                let seq = if req.len() >= 4 { u32::from_le_bytes(req[..4].try_into().unwrap()) } else { 0 };
                let op = if req.len() >= 6 { u16::from_le_bytes([req[4], req[5]]) } else { 0 };
                return Response::encode_head(resp, seq, op, Status::BadRequest, [0; 2], 0, 0);
            }
        };
        let mut out = Out::default();
        let r = self.run(win, t, ch, &rq, &mut resp[RESP_HEAD..], &mut out);
        let status = match r {
            Ok(()) => Status::Ok,
            Err(e) => {
                // Partial output from a failed op is not sent; NOT_OWNER
                // and VERSION keep their args (the holder, hv's version).
                if e != Status::NotOwner && e != Status::Version {
                    out.args = [0; 2];
                }
                out.flags = 0;
                out.dlen = 0;
                e
            }
        };
        Response::encode_head(resp, rq.seq, rq.op, status, out.args, out.flags, out.dlen)
    }

    fn run<T: RadioTarget + ?Sized>(
        &mut self,
        win: &Window,
        t: &mut T,
        ch: usize,
        rq: &Request,
        inline: &mut [u8],
        out: &mut Out,
    ) -> Result<(), Status> {
        let paused = t.state() == State::Paused;
        let need_paused = || if paused { Ok(()) } else { Err(Status::BadState) };
        // Bulk data: a range of this channel's scratch share, or inline.
        let sink = || -> Result<Sink, Status> {
            let (base, share) = win.scratch(ch);
            if rq.buf_len == 0 {
                Ok(Sink::Inline)
            } else if rq.buf_off as u64 + rq.buf_len as u64 > share as u64 {
                Err(Status::BadArg)
            } else {
                Ok(Sink::Scratch(unsafe { base.add(rq.buf_off as usize) }, rq.buf_len as usize))
            }
        };
        let fields_out = |out: &mut Out,
                          inline: &mut [u8],
                          f: &mut dyn FnMut(&mut fields::Writer) -> Result<(), Status>|
         -> Result<(), Status> {
            let s = sink()?;
            let mut w = fields::Writer::new(s.buf(inline));
            f(&mut w)?;
            let (n, cut) = (w.len(), w.overflowed());
            s.produced(out, n);
            if cut {
                out.flags |= R_TRUNCATED;
            }
            Ok(())
        };
        let (bps, wps) = t.debug_caps();
        let me = Lease::Channel(ch as u8);

        match rq.op {
            op::HELLO => {
                out.args = [ABI_VERSION as u64, ch as u64];
                if rq.args[0] != ABI_VERSION as u64 {
                    return Err(Status::Version);
                }
                Ok(())
            }
            op::PAUSE => t.pause(),
            op::RESUME => t.resume(),
            op::STEP => {
                need_paused()?;
                if rq.args[0] == 0 {
                    return Err(Status::BadArg);
                }
                t.step(rq.args[0])
            }
            op::RESET => match rq.args[0] {
                0 => t.reset(Reset::Chip),
                1 => t.reset(Reset::Cold),
                _ => Err(Status::BadArg),
            },
            op::STOP => t.stop(),
            op::GET_REGS => {
                need_paused()?;
                let r = t.regs()?;
                inline[..REGS_SIZE].copy_from_slice(&r.encode());
                out.dlen = REGS_SIZE;
                Ok(())
            }
            op::SET_REGS => {
                need_paused()?;
                let r = Regs::decode(rq.payload).ok_or(Status::BadRequest)?;
                t.set_regs(&r)
            }
            op::GET_SYSREGS => {
                need_paused()?;
                fields_out(out, inline, &mut |w| t.sysregs(w))
            }
            op::READ => {
                let space = Space::from_u64(rq.args[2]).ok_or(Status::BadArg)?;
                if space == Space::Mmio && (!paused || rq.flags & F_MMIO == 0) {
                    return Err(Status::BadState);
                }
                let s = sink()?;
                let buf = s.buf(inline);
                if rq.args[1] > buf.len() as u64 {
                    return Err(Status::TooBig);
                }
                let n = rq.args[1] as usize;
                t.read_mem(space, rq.args[0], &mut buf[..n])?;
                s.produced(out, n);
                Ok(())
            }
            op::WRITE => {
                need_paused()?;
                let space = match Space::from_u64(rq.args[1]) {
                    Some(s @ (Space::Va | Space::Pa)) => s,
                    _ => return Err(Status::BadArg),
                };
                match sink()? {
                    Sink::Inline => t.write_mem(space, rq.args[0], rq.payload),
                    Sink::Scratch(p, l) => {
                        let data = unsafe { core::slice::from_raw_parts(p, l) };
                        t.write_mem(space, rq.args[0], data)
                    }
                }
            }
            op::TRANSLATE => {
                let tr = t.translate(rq.args[0])?;
                out.args = [tr.pa, tr.attrs];
                Ok(())
            }
            op::SET_BP | op::CLR_BP | op::SET_WP | op::CLR_WP => {
                if self.lease != me {
                    out.args[0] = self.lease.to_u32() as u64;
                    return Err(Status::NotOwner);
                }
                let is_bp = rq.op == op::SET_BP || rq.op == op::CLR_BP;
                if rq.args[0] >= (if is_bp { bps } else { wps }) as u64 {
                    return Err(Status::BadArg);
                }
                let k = rq.args[0] as u8;
                match rq.op {
                    op::SET_BP => {
                        let kind = match rq.args[2] {
                            0 => BpKind::Arm,
                            1 => BpKind::Thumb,
                            _ => return Err(Status::BadArg),
                        };
                        t.set_bp(k, rq.args[1] as u32, kind)?;
                        self.bps |= 1 << k;
                    }
                    op::CLR_BP => {
                        t.clr_bp(k)?;
                        self.bps &= !(1 << k);
                    }
                    op::SET_WP => {
                        if !(1..=3).contains(&rq.args[3]) || rq.args[2] == 0 || rq.args[2] > u32::MAX as u64 {
                            return Err(Status::BadArg);
                        }
                        t.set_wp(k, rq.args[1] as u32, rq.args[2] as u32, rq.args[3] as u8)?;
                        self.wps |= 1 << k;
                    }
                    _ => {
                        t.clr_wp(k)?;
                        self.wps &= !(1 << k);
                    }
                }
                Ok(())
            }
            op::LEASE => match rq.args[0] {
                1 => {
                    if self.lease != Lease::Free && self.lease != me {
                        out.args[0] = self.lease.to_u32() as u64;
                        return Err(Status::NotOwner);
                    }
                    self.set_lease(win, t, me);
                    out.args = [bps as u64, wps as u64];
                    Ok(())
                }
                0 => {
                    if self.lease != me {
                        out.args[0] = self.lease.to_u32() as u64;
                        return Err(Status::NotOwner);
                    }
                    self.release(win, t);
                    Ok(())
                }
                _ => Err(Status::BadArg),
            },
            op::TRACE_SET => {
                let f = TraceFilter::decode(rq.payload).ok_or(Status::BadRequest)?;
                t.trace_set(&f)
            }
            op::TRACE_MARK => t.trace_mark(rq.args[0]),
            op::DEVICES => fields_out(out, inline, &mut |w| t.devices(w)),
            op::INSPECT => {
                let id = u32::try_from(rq.args[0]).map_err(|_| Status::BadArg)?;
                fields_out(out, inline, &mut |w| t.inspect(id, w))
            }
            op::SD_INSERT => t.sd_insert(),
            op::SD_EJECT => t.sd_eject(),
            op::EEPROM_SNAPSHOT => {
                out.args[0] = t.eeprom_snapshot()?;
                Ok(())
            }
            // SNAP_SAVE, SNAP_RESTORE (reserved) and anything unknown.
            _ => Err(Status::Unsupported),
        }
    }

    fn emit(win: &Window, time_ns: u64, kind: u16, flags: u16, a: u64, b: u64) {
        win.events().push(Event { time_ns, seq: 0, kind, flags, a, b }.to_words());
    }

    fn set_lease<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &T, to: Lease) {
        if self.lease == to {
            return;
        }
        let old = self.lease;
        self.lease = to;
        win.header().lease.store(to.to_u32(), Release);
        Self::emit(win, t.now_ns(), ev::LEASE, 0, to.to_u32() as u64, old.to_u32() as u64);
    }

    /// Give the lease back: clear what its holder set, so the next holder
    /// starts from nothing and the probes can come back.
    fn release<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &mut T) {
        for k in 0..32 {
            if self.bps >> k & 1 != 0 {
                let _ = t.clr_bp(k);
            }
            if self.wps >> k & 1 != 0 {
                let _ = t.clr_wp(k);
            }
        }
        self.bps = 0;
        self.wps = 0;
        self.set_lease(win, t, Lease::Free);
    }

    /// Drain the target's events into the ring, and publish its state
    /// (with a STATE event) when it changed. Called by `serve`; hv may
    /// also call it straight after a breakpoint, so the stop is visible
    /// before the next tick.
    fn pump<T: RadioTarget + ?Sized>(&mut self, win: &Window, t: &mut T) {
        let h = win.header();
        while let Some(e) = t.take_event() {
            let now = t.now_ns();
            match e {
                TargetEvent::Stopped(s) => {
                    let (f, a, b) = s.encode();
                    Self::emit(win, now, ev::STOPPED, f, a, b);
                    if let StopReason::Fault { pc } = s {
                        Self::emit(win, now, ev::FAULT, 0, crate::header::fault::GUEST as u64, pc as u64);
                    }
                }
                TargetEvent::GuestReset { how, pc } => Self::emit(win, now, ev::GUEST_RESET, 0, how, pc as u64),
                TargetEvent::EepromDirty(g) => {
                    h.eeprom_gen.store(g, Release);
                    Self::emit(win, now, ev::EEPROM_DIRTY, 0, g, 0);
                }
            }
        }
        let s = t.state();
        if self.shown != Some(s) {
            let old = h.state().unwrap_or_default();
            h.set_state(s);
            Self::emit(win, t.now_ns(), ev::STATE, 0, s as u64, old as u64);
            self.shown = Some(s);
        }
    }
}
