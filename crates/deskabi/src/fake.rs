//! A pretend radio behind the protocol, so both sides of the window can
//! be tested on a build host: this crate's own tests, and the sibling
//! kernel's `user/radiokit` (its views and the Desk apps, before a Pi 400 is free).
//! gdbstub's `examples/fake_target.rs` split, applied to the whole window.
//!
//! What it does, all deterministic:
//! - **A CPU** that runs a fixed little program in the first 4 KB: each
//!   instruction adds 1 to r0, stores r0 at `0x100 + (pc & 0xfc)`, and
//!   moves the PC on 4, wrapping at 0x1000. 100 instructions a tick while
//!   running; the clock (1 ms a tick) stands still while paused.
//!   Breakpoints stop before the instruction at their address;
//!   watchpoints (write) after the store that hits them.
//! - **Memory**: 64 KB of RAM at PA 0x2000_0000, which VA 0 maps
//!   (cacheable); 16 device registers at PA 0xe800_0000, mapped at VA
//!   0xc000_0000 (device), where reading register 0 counts the reads: an
//!   MMIO read that changes the device, as a real FIFO read does.
//! - **The links**: fpctl understands `key N 0|1` and `pot N V` (setting
//!   the panel view) and answers `ok` or `?`; CI-V, RF and GDB echo
//!   what they get. Taps 0 ("fpctl") and 1 ("civ") record both ways.
//! - **Views** every tick: live registers, the panel, a scripted LCD (a
//!   32x16 RGB565 plane in its RAM whose pixels and change count move
//!   every 100 ticks), and stats once a second of guest time.
//! - **The speaker**: a 48 kHz sawtooth, 48 samples a tick.
//! - **The trace**: per instruction, a MMIO_WRITE record (device 0, the
//!   store's address and value) and, every tenth, an IRQ_RAISED (GIC 42),
//!   each if the filter wants it.

use crate::event::StopReason;
use crate::header::State;
use crate::layout::{LINKS, Link};
use crate::msg::{BpKind, Regs, Reset, Space, Status, attr};
use crate::seqlock::{Format, Lcd, Live, Panel, Plane, Stats};
use crate::server::{RadioTarget, TargetEvent, Translation};
use crate::tlv::fields;
use crate::trace::{self, TraceFilter, TraceRecord};
use crate::window::Window;

pub const RAM_PA: u32 = 0x2000_0000;
pub const RAM_SIZE: usize = 64 << 10;
pub const MMIO_PA: u32 = 0xe800_0000;
pub const MMIO_VA: u64 = 0xc000_0000;
pub const MMIO_REGS: usize = 16;
pub const PROGRAM_END: u32 = 0x1000;
pub const INSNS_PER_TICK: u32 = 100;
pub const TICK_NS: u64 = 1_000_000;
/// The scripted LCD plane, in RAM.
pub const LCD_OFF: usize = 0x8000;
pub const LCD_W: u16 = 32;
pub const LCD_H: u16 = 16;
const QUEUE: usize = 32;

pub struct FakeRadio {
    pub ram: [u8; RAM_SIZE],
    pub mmio: [u32; MMIO_REGS],
    pub regs: Regs,
    state: State,
    pub time_ns: u64,
    pub ticks: u64,
    bps: [Option<u32>; 6],
    wps: [Option<(u32, u32, u8)>; 4],
    /// Run the next instruction without checking breakpoints (resuming
    /// from one).
    skip_bp: bool,
    pub filter: TraceFilter,
    mark: Option<u64>,
    pub sd_inserted: bool,
    pub eeprom_gen: u64,
    /// STOP accepted: the test's run loop parks.
    pub stopping: bool,
    pub resets: u32,
    queue: [Option<TargetEvent>; QUEUE],
    q_head: usize,
    q_len: usize,
    sessions: [u32; LINKS],
    panel: Panel,
    lcd_changes: u64,
    line: [u8; 64],
    line_len: usize,
    stats: Stats,
}

impl Default for FakeRadio {
    fn default() -> Self {
        Self::new()
    }
}

impl FakeRadio {
    pub fn new() -> FakeRadio {
        FakeRadio {
            ram: [0; RAM_SIZE],
            mmio: [0; MMIO_REGS],
            regs: Regs { cpsr: 0x1d3, ..Regs::default() },
            state: State::Running,
            time_ns: 0,
            ticks: 0,
            bps: [None; 6],
            wps: [None; 4],
            skip_bp: false,
            filter: TraceFilter::OFF,
            mark: None,
            sd_inserted: false,
            eeprom_gen: 0,
            stopping: false,
            resets: 0,
            queue: [None; QUEUE],
            q_head: 0,
            q_len: 0,
            sessions: [0; LINKS],
            panel: Panel::default(),
            lcd_changes: 0,
            line: [0; 64],
            line_len: 0,
            stats: Stats::default(),
        }
    }

    fn post(&mut self, e: TargetEvent) {
        if self.q_len < QUEUE {
            self.queue[(self.q_head + self.q_len) % QUEUE] = Some(e);
            self.q_len += 1;
        }
    }

    fn pc(&self) -> u32 {
        self.regs.r[15]
    }

    /// One instruction; Some if it stopped the guest.
    fn exec(&mut self, win: &Window) -> Option<StopReason> {
        let pc = self.pc();
        if !self.skip_bp
            && let Some(n) = self.bps.iter().position(|b| *b == Some(pc)) {
                return Some(StopReason::Breakpoint { n: n as u8, pc });
            }
        self.skip_bp = false;
        self.regs.r[0] = self.regs.r[0].wrapping_add(1);
        let addr = 0x100 + (pc & 0xfc);
        self.ram[addr as usize..addr as usize + 4].copy_from_slice(&self.regs.r[0].to_le_bytes());
        self.trace(win, trace::kind::MMIO_WRITE, 0, RAM_PA + addr, self.regs.r[0], pc);
        if (pc / 4).is_multiple_of(10) {
            self.trace(win, trace::kind::IRQ_RAISED, trace::NO_DEVICE, 42, 0, pc);
        }
        self.regs.r[15] = (pc + 4) % PROGRAM_END;
        let hit = self.wps.iter().position(|w| {
            w.is_some_and(|(a, len, acc)| acc & 2 != 0 && addr < a.wrapping_add(len) && a < addr + 4)
        });
        hit.map(|n| StopReason::Watchpoint { n: n as u8, addr: self.wps[n].unwrap().0 })
    }

    fn trace(&self, win: &Window, kind: u8, device: u8, addr: u32, value: u32, pc: u32) {
        if !self.filter.wants(kind, device, addr, pc) {
            return;
        }
        if let Some(t) = win.trace() {
            let r = TraceRecord { time_ns: self.time_ns, pc, kind, size: 4, device, addr, value, ..Default::default() };
            t.push(r.to_words());
        }
    }

    fn stop_with(&mut self, s: StopReason) {
        self.state = State::Paused;
        self.post(TargetEvent::Stopped(s));
    }

    /// One housekeeping tick of the pretend hv: run the CPU, move the
    /// links, publish the views. The caller then serves the control
    /// rings (`Server::serve`), as hv's tick does.
    pub fn tick(&mut self, win: &Window) {
        let h = win.header();
        if self.ticks == 0 {
            win.speaker().set_pcm_format(48_000, 1);
            h.set_tap_name(0, "fpctl");
            h.set_tap_name(1, "civ");
            win.log_str("fake: running\n");
        }
        self.ticks += 1;
        h.beat();
        if self.state == State::Running && !self.stopping {
            self.time_ns += TICK_NS;
            for _ in 0..INSNS_PER_TICK {
                if let Some(s) = self.exec(win) {
                    self.stop_with(s);
                    break;
                }
            }
            let tone: [i16; 48] = core::array::from_fn(|k| (self.ticks as i16).wrapping_mul(48).wrapping_add(k as i16).wrapping_shl(6));
            win.speaker().push_pcm(&tone);
        }
        if let Some(v) = self.mark.take() {
            self.trace(win, trace::kind::MARK, trace::NO_DEVICE, 0, v as u32, self.pc());
        }
        self.links(win);
        self.views(win);
    }

    fn links(&mut self, win: &Window) {
        for (i, l) in [Link::Fpctl, Link::Civ, Link::Rf, Link::Gdb].into_iter().enumerate() {
            let (rx, tx) = (win.link_in(l), win.link_out(l));
            if rx.take_session(&mut self.sessions[i]) && l == Link::Fpctl {
                self.line_len = 0;
            }
            let mut buf = [0u8; 512];
            let n = rx.peek(&mut buf[..tx.free().min(512)]);
            if l != Link::Fpctl {
                rx.consume(n);
                tx.push(&buf[..n]);
                if l == Link::Civ && win.tap(1).listening() {
                    win.tap(1).push_tap(self.time_ns, 0, &buf[..n]);
                    win.tap(1).push_tap(self.time_ns, 1, &buf[..n]);
                }
                continue;
            }
            // fpctl: whole lines; at most 3 bytes of answer per line, so
            // take only lines whose answers fit.
            let mut took = 0;
            for &b in &buf[..n] {
                if tx.free() < 4 {
                    break;
                }
                took += 1;
                if b != b'\n' {
                    if self.line_len < self.line.len() {
                        self.line[self.line_len] = b;
                        self.line_len += 1;
                    }
                    continue;
                }
                let ok = self.fpctl();
                self.line_len = 0;
                let reply: &[u8] = if ok { b"ok\n" } else { b"?\n" };
                tx.push(reply);
                if win.tap(0).listening() {
                    win.tap(0).push_tap(self.time_ns, 1, reply);
                }
            }
            if win.tap(0).listening() {
                win.tap(0).push_tap(self.time_ns, 0, &buf[..took]);
            }
            rx.consume(took);
        }
    }

    fn fpctl(&mut self) -> bool {
        let Ok(line) = core::str::from_utf8(&self.line[..self.line_len]) else { return false };
        let mut w = line.split_ascii_whitespace();
        let verb = w.next();
        let a = w.next().and_then(|s| s.parse::<usize>().ok());
        let b = w.next().and_then(|s| s.parse::<u32>().ok());
        match (verb, a, b, w.next()) {
            (Some("key"), Some(id), Some(v @ 0..=1), None) if id < crate::seqlock::KEYS => {
                self.panel.set_key(id, v == 1);
                true
            }
            (Some("pot"), Some(id), Some(v @ 0..=255), None) if id < crate::seqlock::POTS => {
                self.panel.set_pot(id, v as u8);
                true
            }
            _ => false,
        }
    }

    fn views(&mut self, win: &Window) {
        Live {
            tick: self.ticks,
            guest_ns: self.time_ns,
            debt_ns: 0,
            cpsr: self.regs.cpsr,
            valid: true,
            r: self.regs.r,
        }
        .publish(win.live());
        self.panel.publish(win.panel());
        if self.ticks % 100 == 1 {
            self.lcd_changes += 1;
            let c = (self.lcd_changes as u16).wrapping_mul(0x0841);
            for px in self.ram[LCD_OFF..LCD_OFF + (LCD_W as usize * LCD_H as usize * 2)].chunks_mut(2) {
                px.copy_from_slice(&c.to_le_bytes());
            }
            let mut lcd = Lcd { changes: self.lcd_changes, width: LCD_W, height: LCD_H, count: 1, ..Lcd::default() };
            lcd.planes[0] = Plane {
                pa: RAM_PA + LCD_OFF as u32,
                stride: LCD_W as u32 * 2,
                w: LCD_W,
                h: LCD_H,
                format: Format::Rgb565,
                ..Plane::default()
            };
            lcd.publish(win.lcd());
        }
        if self.ticks.is_multiple_of(1000) {
            self.stats.period = self.ticks / 1000;
            self.stats.set("ticks", 1000);
            self.stats.set("insns", self.regs.r[0] as u64);
            self.stats.publish(win.stats());
        }
    }

    fn ram_range(&self, pa: u64, len: usize) -> Option<usize> {
        let off = pa.checked_sub(RAM_PA as u64)?;
        (off + len as u64 <= RAM_SIZE as u64).then_some(off as usize)
    }

    fn va_to_pa(&self, va: u64, len: usize) -> Result<u64, Status> {
        if va + len as u64 <= RAM_SIZE as u64 {
            Ok(RAM_PA as u64 + va)
        } else {
            Err(Status::Fault)
        }
    }
}

impl RadioTarget for FakeRadio {
    fn state(&self) -> State {
        self.state
    }

    fn now_ns(&self) -> u64 {
        self.time_ns
    }

    fn pause(&mut self) -> Result<(), Status> {
        if self.state == State::Running {
            let pc = self.pc();
            self.stop_with(StopReason::Pause { pc });
        }
        Ok(())
    }

    fn resume(&mut self) -> Result<(), Status> {
        if self.state == State::Paused {
            self.state = State::Running;
            self.skip_bp = true;
        }
        Ok(())
    }

    fn step(&mut self, n: u64) -> Result<(), Status> {
        // No window here, so no trace records for steps: a fake's
        // simplification.
        let mut stop = None;
        self.skip_bp = true;
        for _ in 0..n {
            let pc = self.pc();
            if !self.skip_bp && self.bps.contains(&Some(pc)) {
                stop = Some(StopReason::Breakpoint { n: self.bps.iter().position(|b| *b == Some(pc)).unwrap() as u8, pc });
                break;
            }
            self.skip_bp = false;
            self.regs.r[0] = self.regs.r[0].wrapping_add(1);
            let addr = 0x100 + (pc & 0xfc) as usize;
            self.ram[addr..addr + 4].copy_from_slice(&self.regs.r[0].to_le_bytes());
            self.regs.r[15] = (pc + 4) % PROGRAM_END;
        }
        let pc = self.pc();
        self.post(TargetEvent::Stopped(stop.unwrap_or(StopReason::Step { pc })));
        Ok(())
    }

    fn reset(&mut self, how: Reset) -> Result<(), Status> {
        self.regs = Regs { cpsr: 0x1d3, ..Regs::default() };
        if how == Reset::Cold {
            self.ram = [0; RAM_SIZE];
        }
        self.resets += 1;
        self.post(TargetEvent::GuestReset { how: how as u64, pc: 0 });
        Ok(())
    }

    fn stop(&mut self) -> Result<(), Status> {
        self.stopping = true;
        self.eeprom_gen += 1;
        self.post(TargetEvent::EepromDirty(self.eeprom_gen));
        Ok(())
    }

    fn regs(&mut self) -> Result<Regs, Status> {
        Ok(self.regs)
    }

    fn set_regs(&mut self, r: &Regs) -> Result<(), Status> {
        self.regs = *r;
        Ok(())
    }

    fn sysregs(&mut self, out: &mut fields::Writer) -> Result<(), Status> {
        out.begin("svc");
        out.hex32("SP", 0x2000_f000);
        out.hex32("LR", 0x0000_0100);
        out.hex32("SPSR", 0x1d3);
        out.end();
        out.hex32("SCTLR", 0x00c5_0879);
        out.hex32("TTBR0", RAM_PA + 0x4000);
        out.hex32("DACR", 0x5555_5555);
        out.hex32("VBAR", 0);
        out.hex32("FPEXC", 0x4000_0000);
        Ok(())
    }

    fn read_mem(&mut self, space: Space, addr: u64, buf: &mut [u8]) -> Result<(), Status> {
        let pa = match space {
            Space::Va => self.va_to_pa(addr, buf.len())?,
            Space::Pa => addr,
            Space::Mmio => {
                let off = addr.checked_sub(MMIO_PA as u64).ok_or(Status::Fault)?;
                if off % 4 != 0 || !buf.len().is_multiple_of(4) || off as usize + buf.len() > MMIO_REGS * 4 {
                    return Err(Status::Fault);
                }
                for (k, w) in buf.chunks_mut(4).enumerate() {
                    let i = off as usize / 4 + k;
                    w.copy_from_slice(&self.mmio[i].to_le_bytes());
                    if i == 0 {
                        self.mmio[0] += 1;
                    }
                }
                return Ok(());
            }
        };
        let off = self.ram_range(pa, buf.len()).ok_or(Status::Fault)?;
        buf.copy_from_slice(&self.ram[off..off + buf.len()]);
        Ok(())
    }

    fn write_mem(&mut self, space: Space, addr: u64, data: &[u8]) -> Result<(), Status> {
        let pa = match space {
            Space::Va => self.va_to_pa(addr, data.len())?,
            _ => addr,
        };
        let off = self.ram_range(pa, data.len()).ok_or(Status::Fault)?;
        self.ram[off..off + data.len()].copy_from_slice(data);
        Ok(())
    }

    fn translate(&mut self, va: u64) -> Result<Translation, Status> {
        if va < RAM_SIZE as u64 {
            Ok(Translation { pa: RAM_PA as u64 + va, attrs: attr::READ | attr::WRITE | attr::EXEC | attr::CACHEABLE })
        } else if (MMIO_VA..MMIO_VA + 0x1000).contains(&va) {
            Ok(Translation { pa: MMIO_PA as u64 + (va - MMIO_VA), attrs: attr::READ | attr::WRITE | attr::DEVICE })
        } else {
            Err(Status::Fault)
        }
    }

    fn debug_caps(&self) -> (u8, u8) {
        (6, 4)
    }

    fn set_bp(&mut self, n: u8, addr: u32, _kind: BpKind) -> Result<(), Status> {
        self.bps[n as usize] = Some(addr);
        Ok(())
    }

    fn clr_bp(&mut self, n: u8) -> Result<(), Status> {
        self.bps[n as usize] = None;
        Ok(())
    }

    fn set_wp(&mut self, n: u8, addr: u32, len: u32, access: u8) -> Result<(), Status> {
        // What the A72's byte-address-select can do without a mask.
        if !matches!(len, 1 | 2 | 4 | 8) {
            return Err(Status::BadArg);
        }
        self.wps[n as usize] = Some((addr, len, access));
        Ok(())
    }

    fn clr_wp(&mut self, n: u8) -> Result<(), Status> {
        self.wps[n as usize] = None;
        Ok(())
    }

    fn trace_set(&mut self, f: &TraceFilter) -> Result<(), Status> {
        self.filter = *f;
        Ok(())
    }

    fn trace_mark(&mut self, v: u64) -> Result<(), Status> {
        self.mark = Some(v);
        Ok(())
    }

    fn devices(&mut self, out: &mut fields::Writer) -> Result<(), Status> {
        out.u32("timer", 0);
        out.u32("uart", 1);
        Ok(())
    }

    fn inspect(&mut self, id: u32, out: &mut fields::Writer) -> Result<(), Status> {
        match id {
            0 => {
                out.u64("ticks", self.ticks);
                out.bool("enabled", self.state == State::Running);
                out.begin("regs");
                out.hex32("CTRL", self.mmio[1]);
                out.hex32("READS", self.mmio[0]);
                out.end();
            }
            1 => {
                out.str("mode", "8N1");
                out.bytes("line", &self.line[..self.line_len]);
            }
            _ => return Err(Status::BadArg),
        }
        Ok(())
    }

    fn sd_insert(&mut self) -> Result<(), Status> {
        if self.sd_inserted {
            return Err(Status::BadState);
        }
        self.sd_inserted = true;
        Ok(())
    }

    fn sd_eject(&mut self) -> Result<(), Status> {
        if !self.sd_inserted {
            return Err(Status::BadState);
        }
        self.sd_inserted = false;
        Ok(())
    }

    fn eeprom_snapshot(&mut self) -> Result<u64, Status> {
        self.eeprom_gen += 1;
        self.post(TargetEvent::EepromDirty(self.eeprom_gen));
        Ok(self.eeprom_gen)
    }

    fn take_event(&mut self) -> Option<TargetEvent> {
        if self.q_len == 0 {
            return None;
        }
        let e = self.queue[self.q_head].take();
        self.q_head = (self.q_head + 1) % QUEUE;
        self.q_len -= 1;
        e
    }
}
