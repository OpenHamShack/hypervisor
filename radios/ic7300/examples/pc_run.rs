//! Boot IC-7300 firmware on a plain PC: armhost's Rust run loop, our own
//! armv7a CPU engine, and the production Board through firmware_host's Host.
//!
//! Reports wall and guest time for each landmark and the real-time factor,
//! the figures notes/pc-rtf.md publishes. Firmware addresses never live here:
//! `--mark ADDR=name` / `--fail ADDR=name` come from the caller, and the
//! built-in landmarks are ones the Board itself can see.
#[path = "firmware_host.rs"]
#[allow(dead_code, private_interfaces)]
mod host;


use armhost::startup::{DeviceTime, rtc_start};
use armhost::speaker;
use armhost::{Engine, Machine, Runner, armv7a::Armv7a};
use std::path::PathBuf;
use std::time::{Duration, Instant};

struct Radio(*mut host::Host, DeviceTime);

impl Machine for Radio {
    fn read(&mut self, now_ns: u64, addr: u32, size: u8) -> u32 {
        let now_ns = self.1.device_ns(now_ns);
        unsafe { host::model_read(self.0, now_ns, addr, size) }
    }
    fn read_quiet(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        unsafe { &mut *self.0 }.board.quiet_read(now_ns, addr, size)
    }
    fn write(&mut self, now_ns: u64, addr: u32, size: u8, value: u32) {
        let now_ns = self.1.device_ns(now_ns);
        unsafe { host::model_write(self.0, now_ns, addr, size, value) }
    }
    fn tick(&mut self, now_ns: u64) {
        let now_ns = self.1.device_ns(now_ns);
        unsafe { host::model_tick(self.0, now_ns) };
    }
    fn irq_line(&self) -> bool {
        unsafe { &*self.0 }.board.irq_line()
    }
    fn next_event_ns(&self) -> u64 {
        self.1.deadline(
            unsafe { &*self.0 }
                .board
                .next_event_ns()
                .unwrap_or(u64::MAX),
        )
    }
}

const RAM: (u32, usize) = (0x2000_0000, 10 << 20);
const FLASH: (u32, usize) = (0x1800_0000, 8 << 20);
/// The LCD controller's four planes, as tests/firmware_lcd.py reads them.
const LCD_PLANES: [u32; 4] = [0x200, 0x900, 0x300, 0x380];
const LCD_REGS: [u32; 8] = [4, 12, 16, 24, 28, 32, 36, 40];

fn number(s: &str) -> u32 {
    let s = s.trim_start_matches("0x");
    u32::from_str_radix(s, 16).unwrap_or_else(|_| panic!("bad hex address {s}"))
}

fn main() -> Result<(), String> {
    let mut speaker = speaker::Capture::args()?;
    let mut flash_path = None;
    let mut out: Option<PathBuf> = None;
    let mut seconds = 40.0f64;
    let mut instruction_ns = 32u64;
    let mut realtime = false;
    let mut rtc = None;
    let mut jitter_seed = None;
    let mut boot_trace = false;
    let mut next_pc_sample = 0;
    let mut marks: Vec<(u32, String, bool)> = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or(format!("{a} needs a value"));
        match a.as_str() {
            "--speaker-wav" | "--speaker-start" | "--speaker-seconds" => { value()?; },
            "--flash" => flash_path = Some(PathBuf::from(value()?)),
            "--out" => out = Some(PathBuf::from(value()?)),
            "--seconds" => seconds = value()?.parse().map_err(|e| format!("{e}"))?,
            "--instruction-ns" => instruction_ns = value()?.parse().map_err(|e| format!("{e}"))?,
            "--realtime" => realtime = true,
            "--rtc-start" => rtc = Some(rtc_start(&value()?)?),
            "--event-jitter-seed" => {
                jitter_seed = Some(value()?.parse::<u64>().map_err(|e| e.to_string())?)
            }
            "--boot-trace" => boot_trace = true,
            "--mark" | "--fail" => {
                let v = value()?;
                let (addr, name) = v.split_once('=').ok_or("--mark ADDR=name")?;
                marks.push((number(addr), name.into(), a == "--fail"));
            }
            _ => return Err(format!("unknown argument {a}")),
        }
    }
    if !seconds.is_finite() || seconds <= 0.0 || instruction_ns == 0 {
        return Err("seconds must be finite and positive; instruction-ns must be positive".into());
    }
    let flash_path =
        flash_path.ok_or("--flash PATH (the 8 MiB main flash; eeprom.img beside it)")?;
    let image = std::fs::read(&flash_path).map_err(|e| format!("{}: {e}", flash_path.display()))?;
    if image.len() != FLASH.1 {
        return Err("expected an 8 MiB flat main flash".into());
    }
    let eeprom_path = flash_path.with_file_name("eeprom.img");
    let eeprom =
        std::fs::read(&eeprom_path).map_err(|e| format!("{}: {e}", eeprom_path.display()))?;
    if eeprom.len() != ic7300::eeprom::SIZE {
        return Err("expected a 16 KiB physical EEPROM image".into());
    }

    let ram: &'static mut [u8] = Box::leak(vec![0u8; RAM.1].into_boxed_slice());
    let flash: &'static mut [u8] = Box::leak(image.into_boxed_slice());
    let model = host::new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), &eeprom);
    set_rtc_start(unsafe { &mut *model }.board.rtc(), rtc);
    let mut radio = Radio(model, DeviceTime::new(jitter_seed));

    // Reset: SVC mode, IRQ/FIQ masked, ARM state, at the loader.
    let mut cpu = Armv7a::new();
    unsafe {
        cpu.map_memory(FLASH.0, flash.as_mut_ptr(), FLASH.1);
        cpu.map_memory(RAM.0, ram.as_mut_ptr(), RAM.1);
    }
    for (pc, _, fail) in &marks {
        cpu.mark(*pc, *fail);
    }
    cpu.set_cpsr(0xd3);
    let mut cpu: Box<dyn Engine> = Box::new(cpu);
    cpu.set_pc(FLASH.0);

    let mut runner = Runner::new(instruction_ns);
    let start = Instant::now();
    let limit = (seconds * 1e9) as u64;
    let report = |label: &str, guest_ns: u64| {
        println!(
            "[wall {:8.3}] {:10.6}s  {label}",
            start.elapsed().as_secs_f64(),
            guest_ns as f64 / 1e9
        );
    };
    let mut seen = std::collections::HashSet::new();
    let (mut tuned, mut lcd) = (false, false);
    let mut window = (Instant::now(), 0u64);
    const SLICE_NS: u64 = 10_000_000;
    let result = loop {
        if runner.clock.ns >= limit {
            break Ok(());
        }
        let hits = match runner.step(&mut *cpu, &mut radio, SLICE_NS) {
            Ok(h) => h,
            Err(e) => break Err(e),
        };
        for (pc, ns) in hits {
            if seen.insert(pc) {
                let name = marks
                    .iter()
                    .find(|m| m.0 == pc)
                    .map_or("mark", |m| m.1.as_str());
                report(name, ns);
            }
        }
        if unsafe { &mut *model }.board.take_reset_request() {
            break Err("guest watchdog requested a reset".into());
        }
        let ns = runner.clock.ns;
        if let Some(capture) = &mut speaker {
            capture.poll(ns, |out| ic7300::pchost::pcm(unsafe { &mut *model }, out));
        }
        if boot_trace && ns >= next_pc_sample {
            println!("boot-pc guest_ns={ns} pc={:08x}", cpu.pc());
            next_pc_sample = ns.saturating_add(1_000_000_000);
        }
        if !lcd && unsafe { host::model_stat(model, 20) } >= 0x2000_0000 {
            lcd = true;
            report("LCD plane set up (board-visible)", ns);
        }
        if !tuned && unsafe { host::model_stat(model, 0) } > 0 {
            tuned = true;
            report("receiver first tuned (board-visible)", ns);
        }
        if ns - window.1 >= 5_000_000_000 {
            let wall = window.0.elapsed().as_secs_f64();
            report(
                &format!(
                    "last 5 guest s at {:.2}x real time",
                    (ns - window.1) as f64 / 1e9 / wall
                ),
                ns,
            );
            window = (Instant::now(), ns);
        }
        if realtime {
            let ahead = Duration::from_nanos(ns).saturating_sub(start.elapsed());
            std::thread::sleep(ahead);
        }
    };
    if let Some(capture) = speaker { capture.finish(runner.clock.ns)?; }
    let wall = start.elapsed().as_secs_f64();
    let c = &runner.clock;
    println!(
        "guest {:.3} s in {wall:.3} s wall = {:.2}x; {} instructions ({:.1} M/s), {} IRQs ({:.1}/guest s, {:.1}/wall s)",
        c.ns as f64 / 1e9,
        c.ns as f64 / 1e9 / wall,
        c.instructions,
        c.instructions as f64 / wall / 1e6,
        c.irq_count,
        c.irq_count as f64 / (c.ns as f64 / 1e9),
        c.irq_count as f64 / wall
    );
    if let Some(out) = out {
        std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
        std::fs::write(out.join("final.ram"), &*ram).map_err(|e| e.to_string())?;
        let mut json = String::from("{");
        for plane in LCD_PLANES {
            for r in LCD_REGS {
                let a = 0xfcff_7400 + plane + r;
                let v = unsafe { host::model_read(model, c.ns, a, 4) };
                json += &format!("{}\"{a}\": {v}", if json.len() > 1 { ", " } else { "" });
            }
        }
        std::fs::write(out.join("lcd-regs.json"), json + "}\n").map_err(|e| e.to_string())?;
    }
    println!("final PC {:08x}", cpu.pc());
    unsafe { host::model_free(model) };
    result
}

// Kept separate so the public option is tested through the actual RTC bus.
fn set_rtc_start(rtc: &mut parts::rx8803::Rx8803, unix: Option<i64>) {
    if let Some(unix) = unix {
        rtc.set_unix_time(0, unix);
    }
}

#[cfg(test)]
mod boot_options_tests {
    use super::*;
    #[test]
    fn rtc_option_changes_the_bus_calendar_and_default_preserves_it() {
        let mut rtc = parts::rx8803::Rx8803::new(0, 1_767_225_600);
        set_rtc_start(&mut rtc, None);
        assert_eq!(rtc.unix_time(0), 1_767_225_600);
        set_rtc_start(&mut rtc, Some(rtc_start("1767312000").unwrap()));
        rtc.start(0, false);
        rtc.write(0x04);
        rtc.start(0, true);
        assert_eq!(rtc.read(), 0x02); // January 2, rather than January 1.
        rtc.stop(0);
        assert_eq!(rtc.unix_time(2_000_000_000), 1_767_312_002);
    }
}
