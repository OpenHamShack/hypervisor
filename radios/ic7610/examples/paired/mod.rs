//! Host paired execution. Memory-map constants describe the board; every
//! firmware entry, watch and special RAM window is supplied by the caller.
use crate::host;
use armhost::{Engine, Exit, Machine, Runner, armv7a::Armv7a};
use serde_json::{Value, json};
use std::{collections::HashSet, ops::Range, path::Path, time::Instant};

pub const RAM: (u32, usize) = (0x2000_0000, 10 << 20);
pub const FLASH: (u32, usize) = (0x1800_0000, 16 << 20);
pub const EXT: (u32, usize) = (0x0c00_0000, 16 << 20);
pub const CS2: (u32, usize) = (0x0800_0000, 64 << 10);
pub const HIGH: (u32, usize) = (0xffff_0000, 64 << 10);

#[derive(Clone, Debug)]
pub struct Mark {
    pub pc: u32,
    pub name: String,
    pub fail: bool,
}

pub fn number(v: &str) -> Result<u32, String> {
    u32::from_str_radix(v.trim_start_matches("0x"), 16).map_err(|e| e.to_string())
}
pub fn mark(v: &str, fail: bool) -> Result<Mark, String> {
    let (pc, name) = v.split_once('=').ok_or("mark requires ADDR=name")?;
    Ok(Mark {
        pc: number(pc)?,
        name: name.into(),
        fail,
    })
}
pub fn read(path: &Path) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))
}

/// One application CPU on our armv7a interpreter, set up the way the paired
/// harness boots it: reset CPSR, the caller's VBAR and stack, and entry PC.
/// Anything left unmapped (device windows, the protected metrics page) is
/// the machine's, so only memory needs mapping.
pub struct CpuEngine(Armv7a);
impl CpuEngine {
    pub fn new(entry: u32, vbar: u32, sp: Option<u32>) -> Self {
        let mut c = Armv7a::new();
        c.set_cpsr(0xd3);
        c.cpu.cp15.vbar = vbar;
        if let Some(sp) = sp {
            c.cpu.r[13] = sp;
        }
        c.set_pc(entry);
        Self(c)
    }
    // SAFETY: Backing and the shared mailbox outlive both engines. Execution
    // is single-threaded; neither CPU runs while its peer accesses memory.
    pub unsafe fn map(&mut self, base: u32, ptr: *mut u8, len: usize) {
        if len != 0 {
            unsafe { self.0.map_memory(base, ptr, len) };
        }
    }
    pub fn watch(&mut self, m: &Mark) {
        self.0.mark(m.pc, m.fail);
    }
}
impl Engine for CpuEngine {
    fn run(&mut self, c: &mut armhost::Clock, m: &mut dyn Machine) -> Result<Exit, String> {
        self.0.run(c, m)
    }
    fn pc(&mut self) -> u32 {
        self.0.pc()
    }
    fn set_pc(&mut self, pc: u32) {
        self.0.set_pc(pc)
    }
    fn exception(&mut self, v: u32, m: u32, lr: u32) {
        self.0.exception(v, m, lr)
    }
    fn undefined_lr(&mut self, pc: u32) -> u32 {
        self.0.undefined_lr(pc)
    }
    fn marks_hit(&mut self) -> Vec<(u32, u64)> {
        self.0.marks_hit()
    }
}

pub struct Backing {
    pub ram: Box<[u8]>,
    pub flash: Box<[u8]>,
    pub ext: Box<[u8]>,
    pub high: Box<[u8]>,
}
impl Backing {
    pub fn new(image: &[u8]) -> Result<Self, String> {
        if image.len() > FLASH.1 {
            return Err("flash exceeds physical size".into());
        }
        let mut flash = vec![255; FLASH.1].into_boxed_slice();
        flash[..image.len()].copy_from_slice(image);
        Ok(Self {
            ram: vec![0; RAM.1].into_boxed_slice(),
            flash,
            ext: vec![0; EXT.1].into_boxed_slice(),
            high: vec![0; HIGH.1].into_boxed_slice(),
        })
    }
    pub fn load(&mut self, address: u32, program: &[u8]) -> Result<(), String> {
        let off = address.checked_sub(RAM.0).ok_or("SUB load outside RAM")? as usize;
        self.ram
            .get_mut(
                off..off
                    .checked_add(program.len())
                    .ok_or("SUB image too large")?,
            )
            .ok_or("SUB image outside RAM")?
            .copy_from_slice(program);
        Ok(())
    }
}

pub struct Radio {
    pub time: armhost::startup::DeviceTime,
    pub host: *mut host::Host,
    pub ram: *mut u8,
    pub metrics: Option<Range<u32>>,
}
impl Radio {
    pub fn new(
        b: &mut Backing,
        cs2: *mut u8,
        display: bool,
        metrics: Option<Range<u32>>,
        eeprom: &[u8],
    ) -> Self {
        let h = host::model_new(b.ram.as_mut_ptr(), b.flash.as_mut_ptr(), b.ext.as_mut_ptr());
        unsafe {
            host::model_shared(h, cs2, b.high.as_mut_ptr(), display);
            if !display {
                host::model_restore(h, eeprom.as_ptr(), eeprom.len());
            }
        }
        Self {
            host: h,
            time: armhost::startup::DeviceTime::default(),
            ram: b.ram.as_mut_ptr(),
            metrics,
        }
    }
    fn passthrough(&self, a: u32, size: u8) -> Option<usize> {
        let r = self.metrics.as_ref()?;
        let page = r.start & !4095;
        let end = a.checked_add(u32::from(size))?;
        ((page..page + 4096).contains(&a) && end <= page + 4096 && (end <= r.start || a >= r.end))
            .then_some(a.wrapping_sub(RAM.0) as usize)
    }
}
impl Drop for Radio {
    fn drop(&mut self) {
        unsafe { host::model_free(self.host) };
    }
}
impl Machine for Radio {
    fn read(&mut self, ns: u64, a: u32, size: u8) -> u32 {
        let ns = self.time.device_ns(ns);
        if let Some(off) = self.passthrough(a, size) {
            let mut b = [0; 4];
            unsafe {
                std::ptr::copy_nonoverlapping(self.ram.add(off), b.as_mut_ptr(), size as usize)
            };
            u32::from_le_bytes(b)
        } else {
            unsafe { host::model_read(self.host, ns, a, size) }
        }
    }
    fn write(&mut self, ns: u64, a: u32, size: u8, v: u32) {
        let ns = self.time.device_ns(ns);
        if let Some(off) = self.passthrough(a, size) {
            unsafe {
                std::ptr::copy_nonoverlapping(
                    v.to_le_bytes().as_ptr(),
                    self.ram.add(off),
                    size as usize,
                )
            };
        } else {
            unsafe { host::model_write(self.host, ns, a, size, v) }
        }
    }
    fn tick(&mut self, ns: u64) {
        let ns = self.time.device_ns(ns);
        unsafe { host::model_tick(self.host, ns) };
    }
    fn irq_line(&self) -> bool {
        unsafe { host::model_irq(self.host) }
    }
    fn next_event_ns(&self) -> u64 {
        self.time.deadline(unsafe { host::model_next(self.host) })
    }
}

pub struct Peer {
    pub cpu: CpuEngine,
    pub radio: Radio,
    pub mem: Backing,
    pub runner: Runner,
    pub idle: u32,
    pub sleeping: bool,
    pub marks: Vec<Mark>,
    pub records: Vec<Value>,
    pub counts: std::collections::BTreeMap<String, u64>,
    seen: HashSet<u32>,
    pub power_at: Option<(u64, bool)>,
    pub name: &'static str,
}
impl Peer {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        name: &'static str,
        mut mem: Backing,
        cs2: *mut u8,
        entry: u32,
        vbar: u32,
        sp: Option<u32>,
        idle: u32,
        metrics: Option<Range<u32>>,
        eeprom: &[u8],
        instruction_ns: u64,
        marks: Vec<Mark>,
    ) -> Result<Self, String> {
        if marks.len() > 32 {
            return Err("at most 32 marks per CPU".into());
        }
        let radio = Radio::new(&mut mem, cs2, name == "sub", metrics.clone(), eeprom);
        let mut cpu = CpuEngine::new(entry, vbar, sp);
        unsafe {
            if let Some(r) = metrics {
                // The metrics page stays unmapped, so every access to it
                // reaches `Radio`: RAM around the metrics window passes
                // through, the window itself goes to the Board.
                let page = r.start & !4095;
                let before = (page - RAM.0) as usize;
                cpu.map(RAM.0, mem.ram.as_mut_ptr(), before);
                cpu.map(
                    page + 4096,
                    mem.ram.as_mut_ptr().add(before + 4096),
                    RAM.1 - before - 4096,
                );
            } else {
                cpu.map(RAM.0, mem.ram.as_mut_ptr(), RAM.1);
            }
            cpu.map(FLASH.0, mem.flash.as_mut_ptr(), FLASH.1);
            cpu.map(EXT.0, mem.ext.as_mut_ptr(), EXT.1);
            cpu.map(HIGH.0, mem.high.as_mut_ptr(), HIGH.1);
            cpu.map(CS2.0, cs2, CS2.1);
        }
        for m in &marks {
            cpu.watch(m);
        }
        Ok(Self {
            cpu,
            radio,
            mem,
            runner: Runner::new(instruction_ns),
            idle,
            sleeping: false,
            marks,
            records: vec![],
            counts: Default::default(),
            seen: HashSet::new(),
            power_at: None,
            name,
        })
    }
    pub fn step(&mut self, ns: u64, quantum: u64, start: Instant) -> Result<(), String> {
        if let Some((at, pressed)) = self.power_at {
            if ns >= at {
                unsafe { host::model_power(self.radio.host, ns, pressed) };
                self.power_at = pressed.then_some((ns + 500_000_000, false));
            }
        }
        self.radio.tick(ns);
        if self.sleeping && !self.radio.irq_line() {
            return Ok(());
        }
        self.sleeping = false;
        self.runner.clock.ns = self.runner.clock.ns.max(ns);
        let (hits, waiting) =
            self.runner
                .step_cooperative(&mut self.cpu, &mut self.radio, quantum)?;
        self.sleeping = waiting && self.cpu.pc() == self.idle;
        for (pc, ns) in hits {
            let label = self.marks.iter().find(|m| m.pc == pc).unwrap().name.clone();
            *self.counts.entry(label.clone()).or_default() += 1;
            if self.seen.insert(pc) {
                let wall = start.elapsed().as_secs_f64();
                println!(
                    "[wall {wall:8.3}] {:10.6}s  {} {label}",
                    ns as f64 / 1e9,
                    self.name
                );
                self.records.push(
                    json!({"label":label, "pc":pc, "guest_s":ns as f64 / 1e9, "wall_s":wall}),
                );
                if label == "software-standby" {
                    self.power_at = Some((ns + 1_000_000, true));
                }
            }
        }
        Ok(())
    }
    pub fn summary(&mut self, guest: f64, wall: f64) -> Value {
        let c = &self.runner.clock;
        json!({"engine":"armv7a", "instructions":c.instructions, "irqs":c.irq_count,
            "mips":c.instructions as f64 / wall / 1e6,
            "irqs_per_guest_s":c.irq_count as f64 / guest, "irqs_per_wall_s":c.irq_count as f64 / wall,
            "pc":self.cpu.pc(), "landmarks":self.records, "counts":self.counts})
    }
}

/// Both parked CPUs may advance only to the earliest device/input deadline.
pub fn advance(
    ns: u64,
    quantum: u64,
    clocks: [u64; 2],
    parked: [bool; 2],
    deadlines: &[u64],
    end: u64,
) -> u64 {
    let ran_until = clocks
        .into_iter()
        .max()
        .unwrap()
        .max(ns.saturating_add(quantum));
    if parked.into_iter().all(|p| p) {
        ran_until.max(deadlines.iter().copied().min().unwrap_or(end).min(end))
    } else {
        ran_until
    }
    .min(end)
}

pub fn capture(peer: &Peer, path: &Path) -> Result<(), String> {
    let mut pixels = vec![0u16; 800 * 480];
    if !unsafe { host::model_composite(peer.radio.host, pixels.as_mut_ptr(), pixels.len()) } {
        return Err("SUB has no composited scanout".into());
    }
    let rgb: Vec<u8> = pixels
        .iter()
        .flat_map(|&v| {
            [
                ((v >> 11) as u32 * 255 / 31) as u8,
                (((v >> 5) & 63) as u32 * 255 / 63) as u8,
                ((v & 31) as u32 * 255 / 31) as u8,
            ]
        })
        .collect();
    let file = std::fs::File::create(path).map_err(|e| e.to_string())?;
    let mut png = png::Encoder::new(std::io::BufWriter::new(file), 800, 480);
    png.set_color(png::ColorType::Rgb);
    png.set_depth(png::BitDepth::Eight);
    png.write_header()
        .map_err(|e| e.to_string())?
        .write_image_data(&rgb)
        .map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_two_parked_cpus_skip_to_the_earliest_deadline() {
        assert_eq!(advance(10, 4, [14, 12], [true, false], &[100, 80], 200), 14);
        assert_eq!(advance(10, 4, [14, 12], [true, true], &[100, 80], 200), 80);
        assert_eq!(
            advance(10, 4, [14, 12], [true, true], &[100, 80, 30], 200),
            30
        );
        assert_eq!(advance(10, 4, [14, 12], [true, true], &[100, 80], 20), 20);
    }
}

#[cfg(test)]
mod shared_memory_tests {
    use super::*;
    #[test]
    fn two_rust_cpus_exchange_a_mailbox_without_copying() {
        let mut mailbox = vec![0u8; CS2.1].into_boxed_slice();
        let mut sender = Backing::new(&[]).unwrap();
        let mut receiver = Backing::new(&[]).unwrap();
        fn program(mem: &mut Backing, ops: &[u32]) {
            for (dst, op) in mem.ram.chunks_exact_mut(4).zip(ops) {
                dst.copy_from_slice(&op.to_le_bytes());
            }
        }
        // Original programs: send 7 to CS2; receive it and acknowledge with 8.
        program(
            &mut sender,
            &[0xe3a0_1302, 0xe3a0_0007, 0xe581_0000, 0xe320_f002],
        );
        program(
            &mut receiver,
            &[
                0xe3a0_1302,
                0xe591_0000,
                0xe280_0001,
                0xe581_0004,
                0xe320_f002,
            ],
        );
        let mut a = Peer::new(
            "main",
            sender,
            mailbox.as_mut_ptr(),
            RAM.0,
            0,
            None,
            RAM.0 + 16,
            None,
            &[],
            2,
            vec![],
        )
        .unwrap();
        let mut b = Peer::new(
            "sub",
            receiver,
            mailbox.as_mut_ptr(),
            RAM.0,
            0,
            None,
            RAM.0 + 20,
            None,
            &[],
            2,
            vec![],
        )
        .unwrap();
        let start = Instant::now();
        a.step(0, 4000, start).unwrap();
        b.step(0, 4000, start).unwrap();
        assert_eq!(&mailbox[..8], &[7, 0, 0, 0, 8, 0, 0, 0]);
        assert!(a.sleeping && b.sleeping);
        assert!(a.runner.clock.ns < 4000 && b.runner.clock.ns < 4000);
    }
}
