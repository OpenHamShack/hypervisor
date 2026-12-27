//! Firmware-free, two-guest RSP fixture on TCP loopback. No MMIO backend.
use gdbstub::{
    packet::Out,
    regs::Regs,
    stub::{Action, Kind, Session, Stop, Target},
};
use std::{
    io::{Read, Write},
    net::TcpListener,
};
struct Fake {
    regs: [Regs; 2],
    ram: [[u8; 256]; 2],
    shared: [u8; 256],
    breaks: [Vec<(Kind, u32, u32)>; 2],
    selected: usize,
    resume: i64,
}
impl Target for Fake {
    // Synthetic RAM only: exercise the generic protocol, never a radio target.
    fn writable(&self) -> bool { true }
    fn thread_count(&self) -> u32 {
        2
    }
    fn thread(&self) -> u32 {
        self.selected as u32 + 1
    }
    fn select_thread(&mut self, id: u32) -> Result<(), ()> {
        if !(1..=2).contains(&id) {
            return Err(());
        }
        self.selected = id as usize - 1;
        Ok(())
    }
    fn resume_thread(&mut self, id: i64) -> Result<(), ()> {
        if !(-1..=2).contains(&id) {
            return Err(());
        }
        self.resume = id;
        Ok(())
    }
    fn resume_mask(&self, step: bool) -> u64 {
        if self.resume > 0 {
            1 << (self.resume - 1)
        } else if step {
            1 << self.selected
        } else {
            3
        }
    }
    fn regs(&mut self) -> Regs {
        self.regs[self.selected]
    }
    fn set_regs(&mut self, r: &Regs) {
        self.regs[self.selected] = *r;
    }
    fn read_mem(&mut self, a: u32, b: &mut [u8]) -> Result<(), ()> {
        let m = if (0x08000000..0x08000100).contains(&a) {
            &self.shared
        } else {
            &self.ram[self.selected]
        };
        let offset = (a & 255) as usize;
        if !(a.wrapping_sub(0x20000000) < 256 || a.wrapping_sub(0x08000000) < 256) {
            return Err(());
        }
        b.copy_from_slice(m.get(offset..offset + b.len()).ok_or(())?);
        Ok(())
    }
    fn write_mem(&mut self, a: u32, b: &[u8]) -> Result<(), ()> {
        if !(a.wrapping_sub(0x20000000) < 256 || a.wrapping_sub(0x08000000) < 256) {
            return Err(());
        }
        let m = if a < 0x10000000 {
            &mut self.shared
        } else {
            &mut self.ram[self.selected]
        };
        let offset = (a & 255) as usize;
        m.get_mut(offset..offset + b.len())
            .ok_or(())?
            .copy_from_slice(b);
        Ok(())
    }
    fn insert(&mut self, k: Kind, a: u32, n: u32) -> Result<(), ()> {
        self.breaks[self.selected].push((k, a, n));
        Ok(())
    }
    fn remove(&mut self, k: Kind, a: u32, n: u32) -> Result<(), ()> {
        let slots = &mut self.breaks[self.selected];
        let i = slots.iter().position(|s| *s == (k, a, n)).ok_or(())?;
        slots.remove(i);
        Ok(())
    }
    fn monitor(&mut self, c: &str, o: &mut dyn std::fmt::Write) {
        let _ = writeln!(o, "guest={} {c}", self.selected);
    }
}
struct Wire<'a>(&'a mut std::net::TcpStream);
impl Out for Wire<'_> {
    fn put(&mut self, b: &[u8]) {
        self.0.write_all(b).unwrap();
    }
}
fn main() {
    let addr = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "127.0.0.1:0".into());
    let listener = TcpListener::bind(addr).unwrap();
    println!("{}", listener.local_addr().unwrap());
    std::io::stdout().flush().unwrap();
    for stream in listener.incoming() {
        let mut stream = stream.unwrap();
        let mut s = Session::new();
        let mut target = Fake {
            regs: [Regs::default(); 2],
            ram: [[0; 256]; 2],
            shared: [0; 256],
            breaks: Default::default(),
            selected: 0,
            resume: -1,
        };
        target.regs[0].r[15] = 0x20000000;
        target.regs[1].r[15] = 0x20005000;
        let mut input = [0; 1024];
        loop {
            let n = stream.read(&mut input).unwrap();
            if n == 0 {
                break;
            }
            for &b in &input[..n] {
                let action = s.byte(b, &mut target, &mut Wire(&mut stream));
                match action {
                    Action::Run {
                        step,
                        run: _,
                        halt: _,
                    } if step != 0 => {
                        let id = step.trailing_zeros() as usize;
                        target.selected = id;
                        target.regs[id].r[15] += 4;
                        s.report(Stop::Step, &mut target, &mut Wire(&mut stream));
                    }
                    Action::Interrupt => {
                        s.report(Stop::Interrupt, &mut target, &mut Wire(&mut stream))
                    }
                    Action::Detach => {}
                    _ => {}
                }
            }
        }
    }
}
