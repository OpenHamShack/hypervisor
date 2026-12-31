//! Boot one radio headless, the way the app's worker runs it, and print
//! what the guest did as hashes, so two ways of serving device accesses
//! can be shown to make the same radio, and timed.
//!
//! Why it exists: the engine skips work after some accesses on the
//! machine's word that nothing else moved (armhost's `read_quiet`,
//! `read_irq_only`, `write_irq_only`). If that word were ever wrong, an
//! event would be serviced late and the boot would quietly differ; no
//! test of one register would show it. This runs the real firmware for
//! as long as asked with the short paths offered (`--paths short`, what
//! the app does) or refused (`--paths full`, every access the old way)
//! and hashes every device access the CPU makes (its guest time, address,
//! size and value), each slice's instruction and interrupt counts, every
//! LCD frame, and RAM at the end. The two must print the same lines.
//!
//!   XDG_CONFIG_HOME=~/build/x/cfg cargo run --release -p emulator \
//!     --example mmio_trace -- --radio ic705 --firmware 705E141.zip \
//!     --seconds 30 --clock faithful --paths short [--mark 10,20]
//!
//! `--lcd-png FILE` keeps the last screen to look at. `--paths app` hands
//! the CPU the app's own Machine with no tracing layer between, for timing
//! only (no hashes). Each `--mark` and the end print wall and thread CPU
//! seconds so far. The worker's loop is
//! copied, not called (worker.rs owns its threads and locks): 16 ms
//! slices, the LCD captured, the speaker drained, POWER held once
//! if the radio comes up in standby (worker::SwitchOn), and no interfaces
//! or receiver. The update is imported into XDG_CONFIG_HOME's data folder
//! as the app would; the EEPROM there is read and never written back, so
//! every run starts from the same one.
use armhost::armv7a::Armv7a;
use armhost::{Engine, Machine, Runner};
use emulator::pace::Speed;
use emulator::radio::{Loaded, Model};
use emulator::worker::{PanelState, Scheduled, SwitchOn, switch_on};
use std::path::PathBuf;
use std::sync::atomic::AtomicU8;
use std::time::Instant;

const SLICE_NS: u64 = 16_000_000;
const LCD_EVERY: std::time::Duration = std::time::Duration::from_millis(33);

/// FNV-1a over 64-bit words: cheap, order-sensitive, and the same in any
/// build of this file (std's hasher makes no such promise across Rust
/// versions, and a hash printed today may be compared with one tomorrow).
#[derive(Clone, Copy)]
struct Fnv(u64);
impl Fnv {
    fn new() -> Self {
        Fnv(0xcbf2_9ce4_8422_2325)
    }
    fn word(&mut self, w: u64) {
        for b in w.to_le_bytes() {
            self.0 = (self.0 ^ b as u64).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
    fn bytes(&mut self, data: &[u8]) {
        for &b in data {
            self.0 = (self.0 ^ b as u64).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
}

/// The app's Machine with every access the CPU makes hashed. `short`
/// offers the radio's short paths; without it the engine sees a machine
/// that has none, which is what every access did before they existed.
struct Probe<'a> {
    radio: &'a mut Loaded,
    short: bool,
    hash: Fnv,
    accesses: u64,
    answered_short: u64,
}

impl Probe<'_> {
    fn note(&mut self, now: u64, kind: u64, addr: u32, size: u8, value: u32) {
        self.accesses += 1;
        self.hash.word(now);
        self.hash.word(kind << 40 | (size as u64) << 32 | addr as u64);
        self.hash.word(value as u64);
    }
}

impl Machine for Probe<'_> {
    fn read(&mut self, now_ns: u64, addr: u32, size: u8) -> u32 {
        let v = self.radio.read(now_ns, addr, size);
        self.note(now_ns, 0, addr, size, v);
        v
    }
    fn write(&mut self, now_ns: u64, addr: u32, size: u8, value: u32) {
        self.radio.write(now_ns, addr, size, value);
        self.note(now_ns, 1, addr, size, value);
    }
    // A short path's access is the same access to the guest, so it is
    // hashed exactly as the full one would be.
    fn read_quiet(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        let v = self.radio.read_quiet(now_ns, addr, size).filter(|_| self.short)?;
        self.answered_short += 1;
        self.note(now_ns, 0, addr, size, v);
        Some(v)
    }
    fn read_irq_only(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        if !self.short {
            return None;
        }
        let v = self.radio.read_irq_only(now_ns, addr, size)?;
        self.answered_short += 1;
        self.note(now_ns, 0, addr, size, v);
        Some(v)
    }
    fn write_irq_only(&mut self, now_ns: u64, addr: u32, size: u8, value: u32) -> bool {
        if !self.short || !self.radio.write_irq_only(now_ns, addr, size, value) {
            return false;
        }
        self.answered_short += 1;
        self.note(now_ns, 1, addr, size, value);
        true
    }
    fn tick(&mut self, now_ns: u64) {
        self.radio.tick(now_ns);
    }
    fn irq_line(&self) -> bool {
        self.radio.irq_line()
    }
    fn standby_wake(&self) -> bool {
        self.radio.standby_wake()
    }
    fn next_event_ns(&self) -> u64 {
        self.radio.next_event_ns()
    }
    fn fault(&self) -> Option<String> {
        self.radio.fault()
    }
}

fn thread_cpu_s() -> f64 {
    let mut t = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut t) };
    t.tv_sec as f64 + t.tv_nsec as f64 / 1e9
}

struct Args {
    model: Model,
    firmware: PathBuf,
    seconds: f64,
    speed: Speed,
    paths: String,
    marks: Vec<f64>,
    png: Option<PathBuf>,
}

fn args() -> Result<Args, String> {
    let mut a = Args { model: Model::Ic705, firmware: PathBuf::new(), seconds: 30.0, speed: Speed::Fastest, paths: "short".into(), marks: vec![], png: None };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut v = || it.next().ok_or(format!("{k} needs a value"));
        match k.as_str() {
            "--radio" => {
                let key = v()?;
                a.model = Model::ALL.into_iter().find(|m| m.key() == key).ok_or(format!("no radio {key}"))?;
            }
            "--firmware" => a.firmware = v()?.into(),
            "--seconds" => a.seconds = v()?.parse().map_err(|e| format!("--seconds: {e}"))?,
            "--clock" => {
                a.speed = match v()?.as_str() {
                    "fastest" => Speed::Fastest,
                    "faithful" => Speed::Faithful,
                    other => return Err(format!("--clock fastest|faithful, not {other}")),
                }
            }
            "--paths" => a.paths = v()?,
            "--lcd-png" => a.png = Some(v()?.into()),
            "--mark" => a.marks = v()?.split(',').map(|s| s.parse().map_err(|e| format!("--mark: {e}"))).collect::<Result<_, _>>()?,
            other => return Err(format!("unknown argument {other}")),
        }
    }
    if a.model.is_dual() {
        return Err("the IC-7610 runs two CPUs through emulator::ic7610, not one Loaded".into());
    }
    if !["short", "full", "app"].contains(&a.paths.as_str()) {
        return Err(format!("--paths short|full|app, not {}", a.paths));
    }
    Ok(a)
}

fn main() {
    let a = args().unwrap_or_else(|e| {
        eprintln!("mmio_trace: {e}");
        std::process::exit(2)
    });
    // Boards are large; the worker runs on a 64 MiB stack too.
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || run(a))
        .unwrap()
        .join()
        .unwrap();
}

fn run(a: Args) {
    let prepared = emulator::firmware::prepare(a.model, &a.firmware, &emulator::firmware::data_dir()).unwrap();
    let kept = prepared.kept_eeprom(a.model).unwrap().map(|(_, e)| e);
    let mut radio = Loaded::open(a.model, &prepared.flash, kept).unwrap();
    if let Some(release) = &prepared.release {
        radio.set_release_units(&release.units);
        if let Some(v) = release.wlan_versions {
            radio.set_wlan_versions(v);
        }
    }
    let (pc, cpsr) = radio.reset_state();
    let mut cpu = Armv7a::new();
    for (base, ptr, len) in radio.memories() {
        // Safety: `radio`'s memories are boxed slices that outlive `cpu`,
        // which is dropped first (declared after it).
        unsafe { cpu.map_memory(base, ptr, len) };
    }
    cpu.set_cpsr(cpsr);
    cpu.set_pc(pc);
    let mut runner = Runner::new(a.speed.instruction_ns(a.model));
    radio.set_instruction_ns(0, runner.clock.instruction_ns);

    let (mut slices, mut lcd) = (Fnv::new(), Fnv::new());
    let (mut accesses, mut short) = (Fnv::new(), (0u64, 0u64));
    let mut scheduled = Scheduled::default();
    let switch = SwitchOn::new(a.model);
    let state = AtomicU8::new(switch_on::WATCH);
    let mut pcm = vec![0i16; 4096];
    let mut lcd_last = None;
    let pots = a.model.tables().pots.len();
    let end = (a.seconds * 1e9) as u64;
    let mut marks = a.marks.iter().map(|s| (s * 1e9) as u64).peekable();
    let (wall, cpu0) = (Instant::now(), thread_cpu_s());
    let report = |what: &str, ns: u64| {
        println!("{what} at {:.3} guest s: {:.3} wall s, {:.3} thread CPU s", ns as f64 / 1e9, wall.elapsed().as_secs_f64(), thread_cpu_s() - cpu0);
    };
    while runner.clock.ns < end {
        switch.check(runner.clock.ns, &state, &mut scheduled, &mut radio);
        scheduled.due(runner.clock.ns, &mut radio);
        if a.paths == "app" {
            runner.step(&mut cpu, &mut radio, SLICE_NS).unwrap();
        } else {
            let mut probe = Probe { radio: &mut radio, short: a.paths == "short", hash: accesses, accesses: short.0, answered_short: short.1 };
            runner.step(&mut cpu, &mut probe, SLICE_NS).unwrap();
            (accesses, short) = (probe.hash, (probe.accesses, probe.answered_short));
        }
        let c = &runner.clock;
        slices.word(c.ns);
        slices.word(c.instructions);
        slices.word(c.irq_count);
        while radio.pcm(&mut pcm) > 0 {}
        // The worker captures the screen at most every 33 wall ms
        // (worker::LCD_EVERY), which `app` copies so its timings are the
        // app's. A trace captures every slice instead: a capture reads
        // device registers, so one taken on the wall clock would make
        // two runs of the same build differ.
        if a.paths != "app" {
            if let Some(frame) = radio.lcd_frame(c.ns).unwrap() {
                lcd.bytes(&frame);
            }
        } else if lcd_last.is_none_or(|t: Instant| t.elapsed() >= LCD_EVERY) {
            lcd_last = Some(Instant::now());
            let _ = radio.lcd_frame(c.ns).unwrap();
        }
        let _ = PanelState::read(&mut radio, pots);
        while marks.next_if(|&m| runner.clock.ns >= m).is_some() {
            report("mark", runner.clock.ns);
        }
    }
    report("end", runner.clock.ns);
    if let Some(path) = &a.png {
        let (w, h) = a.model.lcd_size();
        let frame = radio.lcd_frame(runner.clock.ns).unwrap().unwrap_or_else(|| vec![0; w * h * 4]);
        emulator::cli::write_png(path, w, h, &frame).unwrap();
    }
    let c = &runner.clock;
    println!("guest: {} ns, {} instructions, {} interrupts", c.ns, c.instructions, c.irq_count);
    println!("slices {:016x}", slices.0);
    if a.paths != "app" {
        let mut ram = Fnv::new();
        for (base, bytes) in radio.ram_regions() {
            ram.word(base as u64);
            ram.bytes(bytes);
        }
        let mut last = Fnv::new();
        last.bytes(&radio.lcd_frame(c.ns).unwrap().unwrap_or_default());
        println!("accesses {:016x} ({} of them)", accesses.0, short.0);
        println!("lcd frames {:016x}, last {:016x}", lcd.0, last.0);
        println!("ram {:016x}", ram.0);
        // Not part of the comparison: how many the short paths answered.
        eprintln!("short paths answered {} of {} accesses", short.1, short.0);
    }
}
