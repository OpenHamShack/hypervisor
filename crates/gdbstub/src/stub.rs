//! The commands: one GDB session against a `Target`.
//!
//! All-stop with one thread per guest core. Thread IDs are guest ID + 1. The session only
//! answers packets and says what the caller must do next (`Action`): run,
//! step, let go. When the target stops, the caller says why with `report`,
//! which sends the stop reply. Everything that touches the guest goes
//! through `Target`, so this file is the protocol and nothing else.
//!
//! Supported:
//! - `?`, `g`, `G`, `p`, `P` (regs.rs has the numbering);
//! - `m`, `M`, `X` (addresses as the target takes them: see its `monitor
//!   addr`); a read that runs into unmapped memory answers the part before
//!   it, as GDB prefers to an error;
//! - `Z0`-`Z4`, `z0`-`z4` (the target decides what it can hold);
//! - `c`, `C`, `s`, `S` (an address resumes there; a signal is ignored:
//!   there is no way to deliver one to a bare-metal guest), `vCont` with
//!   `c`, `C`, `s`, `S` and `t`, the interrupt byte;
//! - `D`, `k`, `vKill`: the target is let go, never killed (the radio is
//!   not a process; it carries on);
//! - `qSupported`, `qXfer:features:read`, `qAttached`, `qC`,
//!   `qfThreadInfo`/`qsThreadInfo`, `qThreadExtraInfo`, `qSymbol`, `qRcmd`
//!   (`monitor`), `QStartNoAckMode`, `H`, `T`, `vMustReplyEmpty`.
//!
//! Anything else gets the empty reply, which GDB takes as "not supported".

use crate::hex;
use crate::packet::{self, Decoder, Event, MAX, Out, Writer};
use crate::regs::{self, Regs};
use core::fmt::Write;

/// Z/z types: 0 software breakpoint, 1 hardware, 2 write watchpoint,
/// 3 read, 4 access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Sw,
    Hw,
    Write,
    Read,
    Access,
}

impl Kind {
    fn from_digit(c: u8) -> Option<Kind> {
        Some(match c {
            b'0' => Kind::Sw,
            b'1' => Kind::Hw,
            b'2' => Kind::Write,
            b'3' => Kind::Read,
            b'4' => Kind::Access,
            _ => return None,
        })
    }
}

/// Why the target stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Stopped for the debugger: a client attached (SIGTRAP).
    Attached,
    /// The user's interrupt (SIGINT).
    Interrupt,
    /// A single step finished.
    Step,
    /// A breakpoint; `hw` if GDB asked for it as a hardware one (Z1).
    Break { hw: bool },
    /// A watchpoint: its kind and the address GDB gave it.
    Watch { kind: Kind, addr: u32 },
    /// A BKPT instruction in the guest's own code.
    Bkpt,
}

/// What the caller does after a byte.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    None,
    /// Per-thread actions, bit zero is guest 0. Unmentioned guests retain state.
    Run { run: u64, step: u64, halt: u64 },
    /// Run until something stops it; then `report`.
    Continue,
    /// One instruction; then `report(Stop::Step)`.
    Step,
    /// Stop the target, if it runs (the interrupt byte, `vCont;t`).
    Interrupt,
    /// Let go: every breakpoint and watchpoint out, the target running.
    /// `D` has been answered; `k` needs no answer.
    Detach,
}

pub trait Target {
    fn stopped(&self) -> bool { true }
    fn thread_count(&self) -> u32 { 1 }
    fn thread(&self) -> u32 { 1 }
    fn select_thread(&mut self, id: u32) -> Result<(), ()> { if id == 1 { Ok(()) } else { Err(()) } }
    fn resume_thread(&mut self, id: i64) -> Result<(), ()> { if id == -1 || id == 0 || id == 1 { Ok(()) } else { Err(()) } }
    fn resume_mask(&self, step: bool) -> u64 { if step { 1 << (self.thread() - 1) } else { (1 << self.thread_count()) - 1 } }
    fn thread_name(&self, id: u32) -> &'static str { if id == 1 { "Main" } else { "D2" } }

    /// A debugger can otherwise synthesize any TX request through RAM,
    /// CPU registers or MMIO. The default radio target is read-only.
    fn writable(&self) -> bool { tx_guard::refuse(tx_guard::Denial::DebugWrite) }
    fn regs(&mut self) -> Regs;
    fn set_regs(&mut self, r: &Regs);
    /// Fill `buf` from `addr`, or fail: no partial results here (the
    /// session narrows a failed read itself).
    fn read_mem(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), ()>;
    fn write_mem(&mut self, addr: u32, data: &[u8]) -> Result<(), ()>;
    /// `size` is the breakpoint kind for Z0/Z1 (2: 16-bit Thumb, 3: 32-bit
    /// Thumb, 4: ARM) and the length for a watchpoint.
    fn insert(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()>;
    fn remove(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()>;
    /// A `monitor` line; what it writes goes to GDB's console.
    fn monitor(&mut self, cmd: &str, out: &mut dyn Write);
}


pub struct Session {
    dec: Decoder,
    no_ack: bool,
    last: Stop,
    /// Packets taken, for the report.
    pub packets: u32,
}

impl Session {
    pub const fn new() -> Session {
        Session { dec: Decoder::new(), no_ack: false, last: Stop::Attached, packets: 0 }
    }

    /// A new client: acks back on, nothing half-received.
    pub fn reset(&mut self) {
        self.dec.reset();
        self.no_ack = false;
        self.last = Stop::Attached;
    }

    /// Remember why the target stopped without saying so: GDB asks with
    /// `?` when it connects.
    pub fn set_stop(&mut self, s: Stop) {
        self.last = s;
    }

    /// The target has stopped: the stop reply GDB is waiting for.
    pub fn report(&mut self, s: Stop, t: &mut dyn Target, out: &mut dyn Out) {
        self.last = s;
        stop_reply(s, t, out);
    }

    pub fn byte(&mut self, b: u8, t: &mut dyn Target, out: &mut dyn Out) -> Action {
        match self.dec.feed(b) {
            Some(Event::Packet) => {
                if !self.no_ack {
                    out.put(b"+");
                }
                self.packets += 1;
                let Session { dec, no_ack, last, .. } = self;
                command(dec.packet(), no_ack, *last, t, out)
            }
            Some(Event::BadChecksum) => {
                out.put(b"-");
                Action::None
            }
            Some(Event::TooLong) => {
                if !self.no_ack {
                    out.put(b"+");
                }
                packet::send(out, b"E01");
                Action::None
            }
            Some(Event::Interrupt) => Action::Interrupt,
            Some(Event::Ack | Event::Nack) | None => Action::None,
        }
    }
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}

fn stop_reply(s: Stop, t: &mut dyn Target, out: &mut dyn Out) {
    let r = t.regs();
    let mut w = Writer::new(out);
    let sig = if s == Stop::Interrupt { 2 } else { 5 };
    let _ = write!(w, "T{sig:02x}thread:{:x};", t.thread());
    // The registers GDB wants first at every stop, so it need not ask:
    // sp, lr, pc and cpsr.
    for n in [13, 14, regs::PC, regs::CPSR] {
        let _ = write!(w, "{n:02x}:");
        w.le(r.get(n).map_or(0, |v| v.0), 4);
        w.bytes(b";");
    }
    match s {
        Stop::Break { hw: false } => w.bytes(b"swbreak:;"),
        Stop::Break { hw: true } => w.bytes(b"hwbreak:;"),
        Stop::Watch { kind, addr } => {
            let name = match kind {
                Kind::Read => "rwatch",
                Kind::Access => "awatch",
                _ => "watch",
            };
            let _ = write!(w, "{name}:{addr:x};");
        }
        _ => {}
    }
    w.finish();
}

fn reply(out: &mut dyn Out, s: &[u8]) -> Action {
    packet::send(out, s);
    Action::None
}

fn ok_or_err(out: &mut dyn Out, r: Option<()>) -> Action {
    reply(out, if r.is_some() { b"OK" } else { b"E01" })
}

/// "addr,len" in hex.
fn addr_len(s: &[u8]) -> Option<(u32, u32)> {
    let comma = s.iter().position(|&c| c == b',')?;
    Some((hex::u32_be(&s[..comma])?, hex::u32_be(&s[comma + 1..])?))
}

fn split_at_byte(s: &[u8], c: u8) -> Option<(&[u8], &[u8])> {
    let i = s.iter().position(|&x| x == c)?;
    Some((&s[..i], &s[i + 1..]))
}

/// The optional resume address of `c`/`s`, or of `C sig;addr`/`S sig;addr`.
fn resume(rest: &[u8], with_signal: bool, t: &mut dyn Target) -> Option<()> {
    let addr = if with_signal { split_at_byte(rest, b';').map(|(_, a)| a) } else { Some(rest).filter(|a| !a.is_empty()) };
    if let Some(a) = addr {
        if !t.writable() { return None; }
        let mut r = t.regs();
        r.r[15] = hex::u32_be(a)?;
        t.set_regs(&r);
    }
    Some(())
}

fn command(p: &[u8], no_ack: &mut bool, last: Stop, t: &mut dyn Target, out: &mut dyn Out) -> Action {
    let Some((&c, rest)) = p.split_first() else { return reply(out, b"") };
    if matches!(c,b'g'|b'G'|b'p'|b'P'|b'm'|b'M'|b'X'|b'Z'|b'z') && !t.stopped() {return reply(out,b"E01");}
    if matches!(c, b'G' | b'P' | b'M' | b'X') && !t.writable() { return reply(out, b"E01"); }
    match c {
        b'?' => {
            stop_reply(last, t, out);
            Action::None
        }
        b'g' => {
            let r = t.regs();
            let mut w = Writer::new(out);
            r.write_g(&mut w);
            w.finish();
            Action::None
        }
        b'G' => {
            let mut r = t.regs();
            let ok = r.read_g(rest);
            if ok.is_some() {
                t.set_regs(&r);
            }
            ok_or_err(out, ok)
        }
        b'p' => {
            let v = hex::u32_be(rest).and_then(|n| t.regs().get(n));
            match v {
                Some((v, n)) => {
                    let mut w = Writer::new(out);
                    w.le(v, n);
                    w.finish();
                    Action::None
                }
                None => reply(out, b"E01"),
            }
        }
        b'P' => {
            let ok = (|| {
                let (n, v) = split_at_byte(rest, b'=')?;
                let n = hex::u32_be(n)?;
                let mut r = t.regs();
                let size = r.get(n)?.1;
                r.set(n, hex::le(v, size)?)?;
                t.set_regs(&r);
                Some(())
            })();
            ok_or_err(out, ok)
        }
        b'm' => {
            let Some((addr, len)) = addr_len(rest) else { return reply(out, b"E01") };
            let mut buf = [0u8; (MAX - 1) / 2];
            let len = (len as usize).min(buf.len());
            let got = read_what_can_be(t, addr, &mut buf[..len]);
            if got == 0 && len != 0 {
                return reply(out, b"E01");
            }
            let mut w = Writer::new(out);
            w.hex(&buf[..got]);
            w.finish();
            Action::None
        }
        b'M' => {
            let ok = (|| {
                let (al, data) = split_at_byte(rest, b':')?;
                let (addr, len) = addr_len(al)?;
                let mut buf = [0u8; MAX / 2];
                let n = hex::bytes(data, &mut buf)?;
                (n == len as usize).then_some(())?;
                t.write_mem(addr, &buf[..n]).ok()
            })();
            ok_or_err(out, ok)
        }
        b'X' => {
            let ok = (|| {
                let (al, data) = split_at_byte(rest, b':')?;
                let (addr, len) = addr_len(al)?;
                (data.len() == len as usize).then_some(())?;
                // A zero-length X is GDB asking whether X works at all.
                if data.is_empty() {
                    return Some(());
                }
                t.write_mem(addr, data).ok()
            })();
            ok_or_err(out, ok)
        }
        b'c' | b's' | b'C' | b'S' => {
            if resume(rest, c.is_ascii_uppercase(), t).is_none() {
                return reply(out, b"E01");
            }
            let step = c.eq_ignore_ascii_case(&b's');
            if t.thread_count() == 1 { if step { Action::Step } else { Action::Continue } }
            else { Action::Run { run: if step { 0 } else { t.resume_mask(false) }, step: if step { t.resume_mask(true) } else { 0 }, halt: 0 } }
        }
        b'D' => {
            packet::send(out, b"OK");
            Action::Detach
        }
        b'k' => Action::Detach,
        b'Z' | b'z' => {
            let ok = (|| {
                let rest = split_at_byte(rest, b';').map_or(rest, |(a, _)| a);
                let (ty, al) = split_at_byte(rest, b',')?;
                let kind = Kind::from_digit(*ty.first()?).filter(|_| ty.len() == 1)?;
                let (addr, size) = addr_len(al)?;
                if c == b'Z' { t.insert(kind, addr, size) } else { t.remove(kind, addr, size) }.ok()
            })();
            ok_or_err(out, ok)
        }
        b'H' => {
            let Some((&which, id)) = rest.split_first() else { return reply(out, b"E01"); };
            let Some(id) = thread_id(id) else { return reply(out, b"E01"); };
            let result = match which {
                b'g' => if id == 0 || id == -1 { Ok(()) } else { t.select_thread(id as u32) },
                b'c' => t.resume_thread(id),
                _ => Err(()),
            };
            ok_or_err(out, result.ok())
        }
        b'T' => ok_or_err(out, thread_id(rest).filter(|&id| id > 0 && id <= t.thread_count() as i64).map(|_| ())),
        b'q' => query(rest, t, out),
        b'Q' if rest == b"StartNoAckMode" => {
            packet::send(out, b"OK");
            *no_ack = true;
            Action::None
        }
        b'v' => v_packet(rest, t, out),
        _ => reply(out, b""),
    }
}

/// As much of `buf` as can be read from `addr` on, stopping at the first
/// byte that cannot: a read across the end of RAM answers what is before
/// it. Whole first; the narrowing is for the rare read that fails.
fn read_what_can_be(t: &mut dyn Target, addr: u32, buf: &mut [u8]) -> usize {
    if t.read_mem(addr, buf).is_ok() {
        return buf.len();
    }
    let mut n = 0;
    while n < buf.len() {
        // Up to the next 4 KB page, then a byte at a time inside it.
        let page_left = (0x1000 - (addr.wrapping_add(n as u32) & 0xfff)) as usize;
        let k = page_left.min(buf.len() - n);
        if t.read_mem(addr.wrapping_add(n as u32), &mut buf[n..n + k]).is_ok() {
            n += k;
            continue;
        }
        while n < buf.len() && t.read_mem(addr.wrapping_add(n as u32), &mut buf[n..n + 1]).is_ok() {
            n += 1;
        }
        break;
    }
    n
}

fn query(q: &[u8], t: &mut dyn Target, out: &mut dyn Out) -> Action {
    if q.starts_with(b"Supported") {
        let mut w = Writer::new(out);
        let _ = write!(w, "PacketSize={MAX:x};qXfer:features:read+;QStartNoAckMode+;swbreak+;hwbreak+;vContSupported+");
        w.finish();
        return Action::None;
    }
    if let Some(args) = q.strip_prefix(b"Xfer:features:read:") {
        let Some((annex, range)) = split_at_byte(args, b':') else { return reply(out, b"E01") };
        let Some((off, len)) = addr_len(range) else { return reply(out, b"E01") };
        if annex != b"target.xml" {
            return reply(out, b"E00");
        }
        let doc = regs::TARGET_XML.as_bytes();
        let start = (off as usize).min(doc.len());
        let end = start.saturating_add((len as usize).min(MAX - 1)).min(doc.len());
        let mut w = Writer::new(out);
        w.bytes(if end == doc.len() { b"l" } else { b"m" });
        w.bytes(&doc[start..end]);
        w.finish();
        return Action::None;
    }
    if let Some(h) = q.strip_prefix(b"Rcmd,") {
        let mut buf = [0u8; MAX / 2];
        let Some(n) = hex::bytes(h, &mut buf) else { return reply(out, b"E01") };
        let cmd = core::str::from_utf8(&buf[..n]).unwrap_or("").trim();
        let mut console = Console { out, buf: [0; 256], len: 0 };
        t.monitor(cmd, &mut console);
        console.flush();
        return reply(console.out, b"OK");
    }
    if let Some(id) = q.strip_prefix(b"ThreadExtraInfo,") {
        let Some(id) = thread_id(id).filter(|&n| n > 0 && n <= t.thread_count() as i64) else { return reply(out, b"E01"); };
        let mut w = Writer::new(out);
        w.hex(t.thread_name(id as u32).as_bytes()); w.finish(); return Action::None;
    }
    if q == b"C" || q == b"fThreadInfo" {
        let mut w = Writer::new(out);
        if q == b"C" { let _ = write!(w, "QC{:x}", t.thread()); }
        else {
            w.bytes(b"m");
            for id in 1..=t.thread_count() { let _ = write!(w, "{}{:x}", if id == 1 { "" } else { "," }, id); }
        }
        w.finish(); return Action::None;
    }
    let r: &[u8] = match q {
        b"Attached" => b"1",
        b"C" => b"QC1",
        b"fThreadInfo" => b"m1",
        b"sThreadInfo" => b"l",
        _ if q.starts_with(b"Symbol") => b"OK",
        _ => b"",
    };
    reply(out, r)
}

fn thread_id(s: &[u8]) -> Option<i64> {
    if s == b"-1" { Some(-1) } else { hex::u32_be(s).map(|v| v as i64) }
}

fn v_packet(v: &[u8], t: &mut dyn Target, out: &mut dyn Out) -> Action {
    if v == b"Cont?" { return reply(out, b"vCont;c;C;s;S;t"); }
    if let Some(actions) = v.strip_prefix(b"Cont;") {
        let (mut run, mut step, mut halt, mut assigned) = (0u64, 0u64, 0u64, 0u64);
        let all = (1u64 << t.thread_count()) - 1;
        for a in actions.split(|&c| c == b';') {
            let (verb, tid) = split_at_byte(a, b':').unwrap_or((a, b"-1"));
            let Some(id) = thread_id(tid) else { return reply(out, b"E01"); };
            let mask = if id == -1 || id == 0 { all & !assigned }
                       else if id > 0 && id <= t.thread_count() as i64 { 1 << (id - 1) }
                       else { continue; };
            // First applicable action wins, including a default action.
            let mask = mask & !assigned;
            match verb { b"c" => run |= mask, b"s" => step |= mask, b"t" => halt |= mask,
                _ if verb.len() == 3 && matches!(verb[0], b'C' | b'S') && hex::u32_be(&verb[1..]).is_some() => {
                    if verb[0] == b'C' { run |= mask; } else { step |= mask; }
                }
                _ => return reply(out, b"E01"),
            }
            assigned |= mask;
        }
        if assigned == 0 { return reply(out, b"E01"); }
        if t.thread_count() == 1 {
            return if step != 0 { Action::Step } else if run != 0 { Action::Continue } else { Action::Interrupt };
        }
        return Action::Run { run, step, halt };
    }
    if v.starts_with(b"Kill") { packet::send(out, b"OK"); return Action::Detach; }
    reply(out, b"")
}

/// `monitor` output as GDB console packets ("O" and hex), a line or so at
/// a time.
struct Console<'a> {
    out: &'a mut dyn Out,
    buf: [u8; 256],
    len: usize,
}

impl Console<'_> {
    fn flush(&mut self) {
        if self.len == 0 {
            return;
        }
        let mut w = Writer::new(self.out);
        w.bytes(b"O");
        w.hex(&self.buf[..self.len]);
        w.finish();
        self.len = 0;
    }
}

impl Write for Console<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &b in s.as_bytes() {
            if self.len == self.buf.len() {
                self.flush();
            }
            self.buf[self.len] = b;
            self.len += 1;
            if b == b'\n' && self.len > 128 {
                self.flush();
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::String;
    use std::vec::Vec;

    /// A guest of 64 KB of RAM at 0x2000_0000 and the hardware's limits:
    /// 6 breakpoints, 4 watchpoints.
    struct Fake {
        regs: Regs,
        ram: Vec<u8>,
        bps: Vec<(Kind, u32, u32)>,
        said: Vec<String>,
    }

    impl Fake {
        fn new() -> Fake {
            let mut regs = Regs::default();
            regs.r[15] = 0x2005_2e30;
            regs.r[13] = 0x2040_0000;
            regs.cpsr = 0x6000_0013;
            Fake { regs, ram: (0..0x10000u32).map(|i| i as u8).collect(), bps: Vec::new(), said: Vec::new() }
        }
        fn at(&self, addr: u32, n: usize) -> Option<std::ops::Range<usize>> {
            let off = addr.checked_sub(0x2000_0000)? as usize;
            (off + n <= self.ram.len()).then_some(off..off + n)
        }
    }

    impl Target for Fake {
        fn writable(&self) -> bool { true } // Test the generic protocol engine.
        fn regs(&mut self) -> Regs {
            self.regs
        }
        fn set_regs(&mut self, r: &Regs) {
            self.regs = *r;
        }
        fn read_mem(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), ()> {
            let r = self.at(addr, buf.len()).ok_or(())?;
            buf.copy_from_slice(&self.ram[r]);
            Ok(())
        }
        fn write_mem(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> {
            let r = self.at(addr, data.len()).ok_or(())?;
            self.ram[r].copy_from_slice(data);
            Ok(())
        }
        fn insert(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()> {
            let hw = matches!(kind, Kind::Sw | Kind::Hw);
            let used = self.bps.iter().filter(|b| matches!(b.0, Kind::Sw | Kind::Hw) == hw).count();
            if used == if hw { 6 } else { 4 } {
                return Err(());
            }
            self.bps.push((kind, addr, size));
            Ok(())
        }
        fn remove(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()> {
            let i = self.bps.iter().position(|&b| b == (kind, addr, size)).ok_or(())?;
            self.bps.remove(i);
            Ok(())
        }
        fn monitor(&mut self, cmd: &str, out: &mut dyn Write) {
            self.said.push(cmd.into());
            let _ = writeln!(out, "you said {cmd}");
        }
    }

    fn frame(p: &str) -> Vec<u8> {
        let mut v = Vec::new();
        packet::send(&mut v, p.as_bytes());
        v
    }

    /// Send `p` framed; the packets that came back (acks dropped) and the
    /// actions.
    fn talk(s: &mut Session, t: &mut dyn Target, p: &str) -> (Vec<String>, Vec<Action>) {
        let mut out = Vec::new();
        let mut actions = Vec::new();
        for b in frame(p) {
            let a = s.byte(b, t, &mut out);
            if a != Action::None {
                actions.push(a);
            }
        }
        (replies(&out), actions)
    }

    fn replies(wire: &[u8]) -> Vec<String> {
        let mut d = Decoder::new();
        wire.iter()
            .filter_map(|&b| (d.feed(b) == Some(Event::Packet)).then(|| String::from_utf8_lossy(d.packet()).into_owned()))
            .collect()
    }

    fn one(s: &mut Session, t: &mut dyn Target, p: &str) -> String {
        let (r, a) = talk(s, t, p);
        assert!(a.is_empty(), "{p}: {a:?}");
        assert_eq!(r.len(), 1, "{p}: {r:?}");
        r[0].clone()
    }

    /// The production default, with the same protocol engine as the
    /// unrestricted synthetic target above. No write callback may run.
    struct ReadOnly(Fake);
    impl Target for ReadOnly {
        fn regs(&mut self) -> Regs { self.0.regs() }
        fn set_regs(&mut self, _: &Regs) { panic!("register write bypassed guard") }
        fn read_mem(&mut self, a: u32, b: &mut [u8]) -> Result<(), ()> { self.0.read_mem(a, b) }
        fn write_mem(&mut self, _: u32, _: &[u8]) -> Result<(), ()> { panic!("memory/MMIO write bypassed guard") }
        fn insert(&mut self, k: Kind, a: u32, n: u32) -> Result<(), ()> { self.0.insert(k, a, n) }
        fn remove(&mut self, k: Kind, a: u32, n: u32) -> Result<(), ()> { self.0.remove(k, a, n) }
        fn monitor(&mut self, c: &str, w: &mut dyn Write) { self.0.monitor(c, w) }
    }

    #[test]
    fn production_policy_refuses_register_ram_mmio_and_resume_address_writes() {
        let (mut s, mut t) = (Session::new(), ReadOnly(Fake::new()));
        for request in ["G00", "P0=01000000", "Pf=00000020", "M20000000,1:01", "X20000000,1:a", "Mfcfe7200,1:01", "c20000000", "s20000000", "C05;20000000", "S05;20000000"] {
            assert_eq!(one(&mut s, &mut t, request), "E01", "{request}");
        }
        assert_eq!(one(&mut s, &mut t, "m20000000,1"), "00");
        assert_eq!(talk(&mut s, &mut t, "c").1, [Action::Continue]);
        assert_eq!(talk(&mut s, &mut t, "s").1, [Action::Step]);
    }

    #[test]
    fn a_connecting_gdb_is_told_what_there_is() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        let sup = one(&mut s, &mut t, "qSupported:multiprocess+;swbreak+;hwbreak+;xmlRegisters=i386");
        assert!(sup.starts_with("PacketSize=1000;"), "{sup}");
        assert!(sup.contains("qXfer:features:read+") && sup.contains("vContSupported+"));
        // The description in pieces, as GDB reads it.
        let mut doc = String::new();
        loop {
            let r = one(&mut s, &mut t, &std::format!("qXfer:features:read:target.xml:{:x},200", doc.len()));
            doc.push_str(&r[1..]);
            if r.starts_with('l') {
                break;
            }
            assert!(r.starts_with('m'));
        }
        assert_eq!(doc, regs::TARGET_XML);
        assert_eq!(one(&mut s, &mut t, "qXfer:features:read:other.xml:0,100"), "E00");
        assert_eq!(one(&mut s, &mut t, "qAttached"), "1");
        assert_eq!(one(&mut s, &mut t, "qfThreadInfo"), "m1");
        assert_eq!(one(&mut s, &mut t, "qsThreadInfo"), "l");
        assert_eq!(one(&mut s, &mut t, "Hg0"), "OK");
        assert_eq!(one(&mut s, &mut t, "vMustReplyEmpty"), "");
        assert_eq!(one(&mut s, &mut t, "qTStatus"), "");
        let stop = one(&mut s, &mut t, "?");
        assert_eq!(stop, "T05thread:1;0d:00004020;0e:00000000;0f:302e0520;19:13000060;");
    }

    #[test]
    fn acks_until_gdb_turns_them_off() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        let mut out = Vec::new();
        for b in frame("QStartNoAckMode") {
            s.byte(b, &mut t, &mut out);
        }
        assert_eq!(out, b"+$OK#9a");
        out.clear();
        for b in frame("qC") {
            s.byte(b, &mut t, &mut out);
        }
        assert_eq!(out, b"$QC1#c5", "no '+' once off");
        // A bad checksum is still refused.
        out.clear();
        for &b in b"$g#00" {
            s.byte(b, &mut t, &mut out);
        }
        assert_eq!(out, b"-");
        // A new client starts with acks again.
        s.reset();
        out.clear();
        for b in frame("qC") {
            s.byte(b, &mut t, &mut out);
        }
        assert_eq!(out[0], b'+');
    }

    #[test]
    fn registers_whole_and_one_at_a_time() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        let g = one(&mut s, &mut t, "g");
        assert_eq!(g.len(), regs::G_HEX);
        assert_eq!(&g[13 * 8..14 * 8], "00004020");
        assert_eq!(one(&mut s, &mut t, "pf"), "302e0520");
        assert_eq!(one(&mut s, &mut t, "p19"), "13000060");
        assert_eq!(one(&mut s, &mut t, "p1a"), "0000000000000000");
        assert_eq!(one(&mut s, &mut t, "p10"), "E01");
        assert_eq!(one(&mut s, &mut t, "P0=78563412"), "OK");
        assert_eq!(t.regs.r[0], 0x1234_5678);
        assert_eq!(one(&mut s, &mut t, "P1b=0100000000000040"), "OK");
        assert_eq!(t.regs.d[1], 0x4000_0000_0000_0001);
        assert_eq!(one(&mut s, &mut t, "P0=1234"), "E01", "wrong size");
        // G with one register changed.
        let mut g2 = g.into_bytes();
        g2[0..8].copy_from_slice(b"efbeadde");
        assert_eq!(one(&mut s, &mut t, &std::format!("G{}", std::str::from_utf8(&g2).unwrap())), "OK");
        assert_eq!(t.regs.r[0], 0xdead_beef);
    }

    #[test]
    fn memory_reads_and_writes() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        assert_eq!(one(&mut s, &mut t, "m20000010,4"), "10111213");
        assert_eq!(one(&mut s, &mut t, "m3000,4"), "E01");
        // Running off the end of RAM: the part before it.
        assert_eq!(one(&mut s, &mut t, "m2000fffe,8"), "feff");
        // Longer than a packet holds: what fits.
        assert_eq!(one(&mut s, &mut t, "m20000000,ffff").len(), 2 * ((MAX - 1) / 2));
        assert_eq!(one(&mut s, &mut t, "M20000100,3:aabbcc"), "OK");
        assert_eq!(&t.ram[0x100..0x103], &[0xaa, 0xbb, 0xcc]);
        assert_eq!(one(&mut s, &mut t, "M20000100,2:aabbcc"), "E01", "length disagrees");
        // X is binary, with the framing bytes escaped on the wire.
        assert_eq!(one(&mut s, &mut t, "X20000200,0:"), "OK");
        assert_eq!(one(&mut s, &mut t, "X20000200,4:#$}*"), "OK");
        assert_eq!(&t.ram[0x200..0x204], b"#$}*");
        assert_eq!(one(&mut s, &mut t, "X1000,1:a"), "E01");
    }

    #[test]
    fn breakpoints_and_watchpoints_go_to_the_target() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        assert_eq!(one(&mut s, &mut t, "Z0,20052e30,4"), "OK");
        assert_eq!(one(&mut s, &mut t, "Z1,20001002,2"), "OK");
        assert_eq!(one(&mut s, &mut t, "Z2,203deab0,4;X2,0a"), "OK", "a condition list is ignored");
        assert_eq!(t.bps, [(Kind::Sw, 0x2005_2e30, 4), (Kind::Hw, 0x2000_1002, 2), (Kind::Write, 0x203d_eab0, 4)]);
        for a in 0..4 {
            assert_eq!(one(&mut s, &mut t, &std::format!("Z0,2000000{a},4")), "OK");
        }
        assert_eq!(one(&mut s, &mut t, "Z0,20000010,4"), "E01", "a seventh");
        assert_eq!(one(&mut s, &mut t, "z0,20052e30,4"), "OK");
        assert_eq!(one(&mut s, &mut t, "z0,20052e30,4"), "E01");
        assert_eq!(one(&mut s, &mut t, "Z5,0,4"), "E01");
    }

    #[test]
    fn running_stepping_and_letting_go() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        assert_eq!(talk(&mut s, &mut t, "c"), (Vec::new(), std::vec![Action::Continue]));
        assert_eq!(talk(&mut s, &mut t, "s20001000").1, [Action::Step]);
        assert_eq!(t.regs.r[15], 0x2000_1000);
        assert_eq!(talk(&mut s, &mut t, "C02;20001004").1, [Action::Continue]);
        assert_eq!(t.regs.r[15], 0x2000_1004);
        assert_eq!(one(&mut s, &mut t, "vCont?"), "vCont;c;C;s;S;t");
        assert_eq!(talk(&mut s, &mut t, "vCont;s:1;c").1, [Action::Step]);
        assert_eq!(talk(&mut s, &mut t, "vCont;c").1, [Action::Continue]);
        assert_eq!(talk(&mut s, &mut t, "vCont;s:2;c:1").1, [Action::Continue], "not our thread");
        assert_eq!(talk(&mut s, &mut t, "D"), (std::vec!["OK".into()], std::vec![Action::Detach]));
        assert_eq!(talk(&mut s, &mut t, "k"), (Vec::new(), std::vec![Action::Detach]));
        let mut out = Vec::new();
        assert_eq!(s.byte(0x03, &mut t, &mut out), Action::Interrupt);
    }

    #[test]
    fn stop_replies_say_why() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        let mut stop = |st: Stop| {
            let mut out = Vec::new();
            s.report(st, &mut t, &mut out);
            replies(&out)[0].clone()
        };
        let tail = |r: String| r[r.find("19:").unwrap() + 12..].to_string();
        assert!(stop(Stop::Interrupt).starts_with("T02thread:1;"));
        assert_eq!(tail(stop(Stop::Break { hw: false })), "swbreak:;");
        assert_eq!(tail(stop(Stop::Break { hw: true })), "hwbreak:;");
        assert_eq!(tail(stop(Stop::Watch { kind: Kind::Write, addr: 0x203d_eab0 })), "watch:203deab0;");
        assert_eq!(tail(stop(Stop::Watch { kind: Kind::Access, addr: 4 })), "awatch:4;");
        assert_eq!(tail(stop(Stop::Step)), "");
        // `?` repeats the last.
        assert!(one(&mut s, &mut t, "?").starts_with("T05"));
    }

    #[test]
    fn monitor_output_reaches_the_console() {
        let (mut s, mut t) = (Session::new(), Fake::new());
        let mut hex = String::new();
        for b in b"gic" {
            hex.push_str(&std::format!("{b:02x}"));
        }
        let (r, _) = talk(&mut s, &mut t, &std::format!("qRcmd,{hex}"));
        assert_eq!(t.said, ["gic"]);
        assert_eq!(r.len(), 2);
        let mut text = [0u8; 64];
        let n = hex::bytes(r[0][1..].as_bytes(), &mut text).unwrap();
        assert_eq!(&text[..n], b"you said gic\n");
        assert_eq!(r[1], "OK");
    }
    struct Two { guests:[Fake;2], selected:usize, resume:i64, shared:[u8;16] }
    impl Target for Two {
        fn writable(&self) -> bool { true } // Generic multicore protocol test.
        fn thread_count(&self)->u32 {2}
        fn thread(&self)->u32 {self.selected as u32+1}
        fn select_thread(&mut self,id:u32)->Result<(),()> {if (1..=2).contains(&id) {self.selected=id as usize-1;Ok(())}else{Err(())}}
        fn resume_thread(&mut self,id:i64)->Result<(),()> {if (-1..=2).contains(&id){self.resume=id;Ok(())}else{Err(())}}
        fn resume_mask(&self,step:bool)->u64 {if self.resume>0 {1<<(self.resume-1)}else if step{1<<self.selected}else{3}}
        fn regs(&mut self)->Regs {self.guests[self.selected].regs()}
        fn set_regs(&mut self,r:&Regs){self.guests[self.selected].set_regs(r)}
        fn read_mem(&mut self,a:u32,b:&mut[u8])->Result<(),()> {if a==0x08000000 && b.len()<=16 {b.copy_from_slice(&self.shared[..b.len()]);Ok(())}else{self.guests[self.selected].read_mem(a,b)}}
        fn write_mem(&mut self,a:u32,b:&[u8])->Result<(),()> {if a==0x08000000 && b.len()<=16 {self.shared[..b.len()].copy_from_slice(b);Ok(())}else{self.guests[self.selected].write_mem(a,b)}}
        fn insert(&mut self,k:Kind,a:u32,n:u32)->Result<(),()> {self.guests[self.selected].insert(k,a,n)}
        fn remove(&mut self,k:Kind,a:u32,n:u32)->Result<(),()> {self.guests[self.selected].remove(k,a,n)}
        fn monitor(&mut self,c:&str,o:&mut dyn Write) {self.guests[self.selected].monitor(c,o)}
    }
    #[test]
    fn two_guests_have_independent_registers_memory_and_debug_slots() {
        let mut t=Two{guests:[Fake::new(),Fake::new()],selected:0,resume:-1,shared:[0;16]};let mut s=Session::new();
        assert_eq!(one(&mut s,&mut t,"qfThreadInfo"),"m1,2");
        assert_eq!(one(&mut s,&mut t,"Hg2"),"OK");
        assert_eq!(one(&mut s,&mut t,"qC"),"QC2");
        assert_eq!(one(&mut s,&mut t,"qThreadExtraInfo,2"),"4432");
        assert_eq!(one(&mut s,&mut t,"P0=efbeadde"),"OK");
        assert_eq!(one(&mut s,&mut t,"M20000000,1:aa"),"OK");
        assert_eq!(one(&mut s,&mut t,"Z2,20000100,1"),"OK");
        assert_eq!(one(&mut s,&mut t,"M8000000,1:bb"),"OK");
        assert_eq!(one(&mut s,&mut t,"Hg1"),"OK");
        assert_eq!(one(&mut s,&mut t,"p0"),"00000000");
        assert_eq!(one(&mut s,&mut t,"m20000000,1"),"00");
        assert_eq!(one(&mut s,&mut t,"m8000000,1"),"bb");
        assert_eq!(t.guests[0].bps.len(),0);assert_eq!(t.guests[1].bps.len(),1);
        assert_eq!(one(&mut s,&mut t,"Hg3"),"E01");assert_eq!(one(&mut s,&mut t,"Hc3"),"E01");
        assert_eq!(one(&mut s,&mut t,"T2"),"OK");assert_eq!(one(&mut s,&mut t,"T3"),"E01");
        assert_eq!(talk(&mut s,&mut t,"vCont;s:2;c:1").1,[Action::Run{run:1,step:2,halt:0}]);
        assert_eq!(talk(&mut s,&mut t,"vCont;t:2;c").1,[Action::Run{run:1,step:0,halt:2}]);
        assert_eq!(one(&mut s,&mut t,"Hc2"),"OK");
        assert_eq!(talk(&mut s,&mut t,"c").1,[Action::Run{run:2,step:0,halt:0}]);
        assert_eq!(one(&mut s,&mut t,"Hc-1"),"OK");
        assert_eq!(talk(&mut s,&mut t,"c").1,[Action::Run{run:3,step:0,halt:0}]);
        assert_eq!(one(&mut s,&mut t,"vCont;s:2;garbage:1"),"E01");
        assert_eq!(one(&mut s,&mut t,"Hg2"),"OK");
        let mut bytes=Vec::new();s.report(Stop::Step,&mut t,&mut bytes);
        assert!(replies(&bytes)[0].starts_with("T05thread:2;"));
    }

}
