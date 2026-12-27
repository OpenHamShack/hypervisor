//! The stub against a pretend guest on a host TCP port, to try a real
//! GDB (or Ghidra) against the protocol without a board:
//!
//!     cargo run -p gdbstub --example fake_target -- 127.0.0.1:7304
//!     gdb-multiarch -ex 'target remote 127.0.0.1:7304'
//!
//! The guest is 4 MB of RAM at 0x2000_0000 holding a counting pattern.
//! A step moves the PC on by 4 (2 in Thumb); a continue runs to the
//! lowest breakpoint above the PC, or to a watched address's "write" (the
//! PC then at 0x2000_0100, whose step writes 0x203deab0), or until GDB
//! interrupts.

use gdbstub::packet::Out;
use gdbstub::regs::Regs;
use gdbstub::stub::{Action, Kind, Session, Stop, Target};
use std::io::{Read, Write};
use std::net::TcpListener;

struct Fake {
    regs: Regs,
    ram: Vec<u8>,
    bps: Vec<(Kind, u32, u32)>,
}

impl Target for Fake {
    // Synthetic RAM only: exercise the generic protocol, never a radio target.
    fn writable(&self) -> bool { true }
    fn regs(&mut self) -> Regs {
        self.regs
    }
    fn set_regs(&mut self, r: &Regs) {
        self.regs = *r;
    }
    fn read_mem(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), ()> {
        let off = addr.checked_sub(0x2000_0000).ok_or(())? as usize;
        buf.copy_from_slice(self.ram.get(off..off + buf.len()).ok_or(())?);
        Ok(())
    }
    fn write_mem(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> {
        let off = addr.checked_sub(0x2000_0000).ok_or(())? as usize;
        self.ram.get_mut(off..off + data.len()).ok_or(())?.copy_from_slice(data);
        Ok(())
    }
    fn insert(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()> {
        eprintln!("insert {kind:?} {addr:#x} {size}");
        self.bps.push((kind, addr, size));
        Ok(())
    }
    fn remove(&mut self, kind: Kind, addr: u32, size: u32) -> Result<(), ()> {
        eprintln!("remove {kind:?} {addr:#x} {size}");
        let i = self.bps.iter().position(|&b| b == (kind, addr, size)).ok_or(())?;
        self.bps.remove(i);
        Ok(())
    }
    fn monitor(&mut self, cmd: &str, out: &mut dyn std::fmt::Write) {
        let _ = writeln!(out, "fake target: {cmd}");
    }
}

struct Sock<'a>(&'a mut std::net::TcpStream);
impl Out for Sock<'_> {
    fn put(&mut self, b: &[u8]) {
        let _ = self.0.write_all(b);
    }
}

fn main() {
    let addr = std::env::args().nth(1).unwrap_or_else(|| "127.0.0.1:7304".into());
    let l = TcpListener::bind(&addr).expect("bind");
    eprintln!("fake target on {addr}");
    for c in l.incoming() {
        let mut c = c.expect("accept");
        let mut t = Fake { regs: Regs::default(), ram: (0..4 << 20).map(|i: u32| i as u8).collect(), bps: Vec::new() };
        t.regs.r[15] = 0x2000_0000;
        t.regs.r[13] = 0x2008_0000;
        t.regs.cpsr = 0x1d3;
        let mut s = Session::new();
        let mut buf = [0u8; 4096];
        loop {
            let n = match c.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => n,
            };
            for &b in &buf[..n] {
                let mut out = c.try_clone().unwrap();
                match s.byte(b, &mut t, &mut Sock(&mut out)) {
                    Action::Step => {
                        // The "store" at 0x2000_0100 writes the watched
                        // word as it is stepped over, as GDB expects of
                        // a watchpoint that stops before the access.
                        if t.regs.r[15] == 0x2000_0100 {
                            t.ram[0x3deab0..0x3deab4].copy_from_slice(&7_074_000u32.to_le_bytes());
                        }
                        t.regs.r[15] += if t.regs.cpsr & 0x20 != 0 { 2 } else { 4 };
                        s.report(Stop::Step, &mut t, &mut Sock(&mut out));
                    }
                    Action::Continue => {
                        let pc = t.regs.r[15];
                        let next = t.bps.iter().filter(|b| matches!(b.0, Kind::Sw | Kind::Hw) && b.1 > pc).min_by_key(|b| b.1).copied();
                        let watch = t.bps.iter().find(|b| !matches!(b.0, Kind::Sw | Kind::Hw)).copied();
                        if let Some((k, a, _)) = next {
                            t.regs.r[15] = a;
                            s.report(Stop::Break { hw: k == Kind::Hw }, &mut t, &mut Sock(&mut out));
                        } else if let Some((k, a, _)) = watch {
                            t.regs.r[15] = 0x2000_0100;
                            s.report(Stop::Watch { kind: k, addr: a }, &mut t, &mut Sock(&mut out));
                        }
                    }
                    Action::Interrupt => s.report(Stop::Interrupt, &mut t, &mut Sock(&mut out)),
                    Action::Detach => eprintln!("detached"),
                    Action::None | Action::Run { .. } => {}
                }
            }
        }
        eprintln!("client gone");
    }
}
