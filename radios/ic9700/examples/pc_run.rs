//! Boot IC-9700 firmware on a plain PC: armhost's Rust run loop, our own
//! armv7a CPU engine, and the production Board through dsp_peer_host's Host.
//!
//! Reports wall and guest time for each landmark and the real-time factor,
//! the figures notes/pc-rtf.md publishes. Firmware addresses never live here:
//! `--mark ADDR=name` / `--fail ADDR=name` come from the caller, and the
//! built-in landmarks are ones the Board itself can see.
#[path = "dsp_peer_host.rs"]
#[allow(dead_code, private_interfaces)]
mod host;


use armhost::startup::{DeviceTime, rtc_start};
use armhost::speaker;
use armhost::{Engine, Machine, Runner, armv7a::Armv7a};
use std::path::PathBuf;
use std::time::{Duration, Instant};

#[derive(Default)]
struct Capture {
    events: Vec<(u64, bool, u32, u32)>,
    reads: std::collections::BTreeMap<(u32, u32), u64>,
    writes: std::collections::BTreeMap<(u32, u32), u64>,
}
struct Radio(*mut host::Host, Option<Capture>, DeviceTime);

impl Radio {
    fn snapshot(
        &mut self,
        ns: u64,
        pcs: &mut std::collections::BTreeMap<u32, u64>,
        file: &mut std::fs::File,
    ) {
        use hv_core::mmio::{Ctx, Device};
        use std::io::Write;
        let board = &mut unsafe { &mut *self.0 }.board;
        let ctx = Ctx { now_ns: ns };
        let vg = &mut board.soc.dev.openvg;
        let regs: Vec<_> = [0, 0x70, 0x98, 0x9c, 0xfc, 0x2000, 0x2014, 0x2018]
            .iter()
            .map(|&o| format!("[{},{}]", o, vg.read(&ctx, o, 4)))
            .collect();
        let gpu: Vec<_> = (0..0x9000)
            .step_by(4)
            .filter_map(|o| {
                vg.read_state(0xe812_0000 + o, 4)
                    .filter(|&v| v != 0)
                    .map(|v| format!("[{o},{v}]"))
            })
            .collect();
        let state = format!(
            "\"words\":{},\"ops\":{},\"kicks\":{},\"queued\":{},\"busy\":{},\"vg\":[{}],\"gpu\":[{}]",
            vg.words,
            vg.ops,
            vg.kicks,
            vg.queued(),
            vg.busy(),
            regs.join(","),
            gpu.join(",")
        );
        let pending: Vec<_> = (0..19)
            .map(|n| board.soc.gic.dist_read(0x200 + n * 4, 4).to_string())
            .collect();
        let active: Vec<_> = (0..19)
            .map(|n| board.soc.gic.dist_read(0x300 + n * 4, 4).to_string())
            .collect();
        let pc: Vec<_> = std::mem::take(pcs)
            .iter()
            .map(|(p, n)| format!("[{p},{n}]"))
            .collect();
        let cap = self.1.as_mut().unwrap();
        let mut entries = |write: bool| {
            let m = if write {
                &mut cap.writes
            } else {
                &mut cap.reads
            };
            std::mem::take(m)
                .iter()
                .map(|((a, v), n)| format!("[{a},{v},{n}]"))
                .collect::<Vec<_>>()
                .join(",")
        };
        let reads = entries(false);
        let writes = entries(true);
        let events: Vec<_> = std::mem::take(&mut cap.events)
            .iter()
            .map(|(t, w, a, v)| format!("[{t},{w},{a},{v}]"))
            .collect();
        writeln!(file, "{{\"ns\":{ns},{state},\"pending\":[{}],\"active\":[{}],\"pcs\":[{}],\"reads\":[{reads}],\"writes\":[{writes}],\"events\":[{}]}}", pending.join(","), active.join(","), pc.join(","), events.join(",")).unwrap();
    }
}

impl Machine for Radio {
    fn read(&mut self, now_ns: u64, addr: u32, size: u8) -> u32 {
        let now_ns = self.2.device_ns(now_ns);
        let v = unsafe { host::model_read(self.0, now_ns, addr, size) };
        if let Some(c) = &mut self.1 {
            *c.reads.entry((addr, v)).or_default() += 1;
            if (0xe810_2000..0xe810_4100).contains(&addr) {
                c.events.push((now_ns, false, addr, v));
            }
        }
        v
    }
    fn read_quiet(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        // A capture counts every read: it takes the full path.
        if self.1.is_some() {
            return None;
        }
        unsafe { &mut *self.0 }.board.quiet_read(now_ns, addr, size)
    }
    fn write(&mut self, now_ns: u64, addr: u32, size: u8, value: u32) {
        let now_ns = self.2.device_ns(now_ns);
        if let Some(c) = &mut self.1 {
            *c.writes.entry((addr, value)).or_default() += 1;
            if (0xe810_2000..0xe810_4100).contains(&addr) {
                c.events.push((now_ns, true, addr, value));
            }
        }
        unsafe { host::model_write(self.0, now_ns, addr, size, value) }
    }
    fn tick(&mut self, now_ns: u64) {
        let now_ns = self.2.device_ns(now_ns);
        unsafe { host::model_tick(self.0, now_ns) };
    }
    fn irq_line(&self) -> bool {
        unsafe { &*self.0 }.board.irq_line()
    }
    fn fault(&self) -> Option<String> {
        let fault = unsafe { host::model_fault(self.0) };
        (fault != 0).then(|| {
            format!(
                "unmodelled MMIO {} at {:08x}",
                if fault & (1 << 33) != 0 {
                    "write"
                } else {
                    "read"
                },
                fault as u32
            )
        })
    }
    fn next_event_ns(&self) -> u64 {
        self.2.deadline(
            unsafe { &*self.0 }
                .board
                .next_event_ns()
                .unwrap_or(u64::MAX),
        )
    }
}

const RAM: (u32, usize) = (0x2000_0000, 10 << 20);
const EXT_RAM: (u32, usize) = (0x0c00_0000, 8 << 20);
const FLASH: (u32, usize) = (0x1800_0000, 16 << 20);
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
    let mut eeprom_path: Option<PathBuf> = None;
    let mut seconds = 40.0f64;
    // The work-clock policy keeps the periodic service IRQ within its CPU
    // budget at the fast 32 ns clock. --instruction-ns 3 retains the old pixels.
    let mut instruction_ns = 32u64;
    let mut realtime = false;
    let mut rtc = None;
    let mut jitter_seed = None;
    let mut boot_trace = false;
    let mut next_pc_sample = 0;
    let mut diagnostic = false;
    let mut work_clock = true;
    let mut sample_ns = 10_000_000;
    let mut clock_at = None;
    let mut clock_changed = false;
    let mut marks: Vec<(u32, String, bool)> = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or(format!("{a} needs a value"));
        match a.as_str() {
            "--speaker-wav" | "--speaker-start" | "--speaker-seconds" => { value()?; },
            "--flash" => flash_path = Some(PathBuf::from(value()?)),
            "--eeprom" => eeprom_path = Some(PathBuf::from(value()?)),
            "--out" => out = Some(PathBuf::from(value()?)),
            "--seconds" => seconds = value()?.parse().map_err(|e| format!("{e}"))?,
            "--instruction-ns" => instruction_ns = value()?.parse().map_err(|e| format!("{e}"))?,
            "--realtime" => realtime = true,
            "--rtc-start" => rtc = Some(rtc_start(&value()?)?),
            "--event-jitter-seed" => {
                jitter_seed = Some(value()?.parse::<u64>().map_err(|e| e.to_string())?)
            }
            "--boot-trace" => boot_trace = true,
            "--diagnostic" => diagnostic = true,
            "--physical-service-clock" => work_clock = false,
            "--sample-ns" => sample_ns = value()?.parse().map_err(|e| format!("{e}"))?,
            "--clock-at" => {
                let v = value()?;
                let (seconds, ns) = v.split_once('=').ok_or("--clock-at SECONDS=NS")?;
                let seconds: f64 = seconds.parse().map_err(|e| format!("{e}"))?;
                let ns: u64 = ns.parse().map_err(|e| format!("{e}"))?;
                if !seconds.is_finite() || seconds <= 0.0 || ns == 0 {
                    return Err("--clock-at needs positive finite seconds and positive ns".into());
                }
                clock_at = Some(((seconds * 1e9) as u64, ns));
            }
            "--mark" | "--fail" => {
                let v = value()?;
                let (addr, name) = v.split_once('=').ok_or("--mark ADDR=name")?;
                marks.push((number(addr), name.into(), a == "--fail"));
            }
            _ => return Err(format!("unknown argument {a}")),
        }
    }
    if !seconds.is_finite() || seconds <= 0.0 || instruction_ns == 0 || sample_ns == 0 {
        return Err(
            "--seconds must be positive and finite; instruction and sample ns must be positive"
                .into(),
        );
    }
    if clock_at.is_some() && work_clock {
        return Err("--clock-at is a diagnostic control requiring --physical-service-clock".into());
    }
    let flash_path =
        flash_path.ok_or("--flash PATH (the 16 MiB main flash; eebackup/seed beside it)")?;
    let image = std::fs::read(&flash_path).map_err(|e| format!("{}: {e}", flash_path.display()))?;
    if image.len() != FLASH.1 {
        return Err("expected a 16 MiB flat main flash".into());
    }
    let mut settings = if let Some(path) = eeprom_path {
        std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?
    } else {
        let seed = flash_path.parent().unwrap().join("eebackup/seed");
        let mut settings = Vec::new();
        for n in 0..4 {
            let path = seed.join(format!("seed{n}.bin"));
            let half = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            if half.len() != ic9700::eeprom::HALF {
                return Err(format!("{}: expected a 64 KiB EEPROM half", path.display()));
            }
            settings.extend(half);
        }
        settings
    };
    if settings.len() != 4 * ic9700::eeprom::HALF {
        return Err("expected four raw EEPROM halves (256 KiB)".into());
    }
    // Same power-on fixture as c55x_arm_peer.py --was-on; private RAM only.
    let (half, offset, bit) = ic9700::eeprom::WAS_ON;
    settings[half * ic9700::eeprom::HALF + offset] |= bit;
    let ram: &'static mut [u8] = Box::leak(vec![0u8; RAM.1].into_boxed_slice());
    let flash: &'static mut [u8] = Box::leak(image.into_boxed_slice());
    let ext: &'static mut [u8] = Box::leak(vec![0u8; EXT_RAM.1].into_boxed_slice());
    let model = unsafe {
        host::model_new(
            ram.as_mut_ptr(),
            flash.as_mut_ptr(),
            ext.as_mut_ptr(),
            settings.as_ptr(),
            settings.len(),
        )
    };
    if work_clock {
        unsafe { &mut *model }.board.set_main_work_clock(
            0,
            instruction_ns
                .try_into()
                .map_err(|_| "instruction clock exceeds u32")?,
        );
    }
    set_rtc_start(unsafe { &mut *model }.board.rtc(), rtc);
    let mut radio = Radio(
        model,
        diagnostic.then(Capture::default),
        DeviceTime::new(jitter_seed),
    );
    let mut capture = if diagnostic {
        let dir = out.as_ref().ok_or("--diagnostic requires --out")?;
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        Some(std::fs::File::create(dir.join("diagnostic.jsonl")).map_err(|e| e.to_string())?)
    } else {
        None
    };
    let mut pcs = std::collections::BTreeMap::new();
    let mut next_capture = 1_000_000_000;

    // Reset: SVC mode, IRQ/FIQ masked, ARM state, at the loader.
    let mut cpu = Box::new(Armv7a::new());
    unsafe {
        cpu.map_memory(FLASH.0, flash.as_mut_ptr(), FLASH.1);
        cpu.map_memory(RAM.0, ram.as_mut_ptr(), RAM.1);
        cpu.map_memory(EXT_RAM.0, ext.as_mut_ptr(), EXT_RAM.1);
    }
    for (pc, _, fail) in &marks {
        cpu.mark(*pc, *fail);
    }
    cpu.set_cpsr(0xd3);
    // Kept for the final register dump; the Box stays put while `cpu` lives.
    let arm_cpu: *const Armv7a = &*cpu;
    let mut cpu: Box<dyn Engine> = cpu;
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
    let mut measurements = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let (mut tuned, mut lcd) = (false, false);
    let mut window = (Instant::now(), 0u64);
    // --sample-ns 97003 gives denser, non-periodic PC samples when needed.
    let slice_ns = sample_ns;
    let result = loop {
        if runner.clock.ns >= limit {
            break Ok(());
        }
        let hits = match runner.step(&mut *cpu, &mut radio, slice_ns) {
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
                measurements.push(format!(
                    "{{\"pc\": {pc}, \"guest_ns\": {ns}, \"wall_s\": {:.6}}}",
                    start.elapsed().as_secs_f64()
                ));
            }
        }
        let ns = runner.clock.ns;
        if let Some(capture) = &mut speaker {
            capture.poll(ns, |out| ic9700::pchost::pcm(unsafe { &mut *model }, out));
        }
        if boot_trace && ns >= next_pc_sample {
            println!("boot-pc guest_ns={ns} pc={:08x}", cpu.pc());
            next_pc_sample = ns.saturating_add(1_000_000_000);
        }
        if !clock_changed
            && let Some((at, next)) = clock_at
            && ns >= at
        {
            runner.clock.instruction_ns = next;
            clock_changed = true;
            report(&format!("diagnostic CPU clock changes to {next} ns"), ns);
        }
        if let Some(file) = &mut capture {
            *pcs.entry(cpu.pc()).or_default() += 1;
            if ns >= next_capture {
                radio.snapshot(ns, &mut pcs, file);
                next_capture += 1_000_000_000;
            }
        }
        if !lcd
            && unsafe { &*model }
                .board
                .soc
                .dev
                .vdc5
                .scanout()
                .layers
                .iter()
                .flatten()
                .any(|l| l.addr >= RAM.0)
        {
            lcd = true;
            report("LCD plane set up (board-visible)", ns);
        }
        if !tuned && unsafe { &*model }.board.parts.fpga.rf_tuned(0).is_some() {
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
        "guest {:.3} s in {wall:.3} s wall = {:.2}x; {} instructions ({:.1} M/s), {} IRQs",
        c.ns as f64 / 1e9,
        c.ns as f64 / 1e9 / wall,
        c.instructions,
        c.instructions as f64 / wall / 1e6,
        c.irq_count
    );
    if let Some(out) = out {
        std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
        let pc = cpu.pc();
        if let Some(file) = &mut capture {
            radio.snapshot(c.ns, &mut pcs, file);
        }
        {
            let cpu = &unsafe { &*arm_cpu }.cpu;
            std::fs::write(
                out.join("cpu.json"),
                format!("{{\"registers\":{:?},\"cpsr\":{}}}", cpu.r, cpu.cpsr()),
            )
            .map_err(|e| e.to_string())?;
        }
        let final_instruction_ns = c.instruction_ns;
        let summary = format!(
            "{{\"engine\":\"armv7a\", \"work_clock\":{work_clock}, \"clock_changed\":{clock_changed}, \"final_instruction_ns\":{final_instruction_ns}, \"sample_ns\":{sample_ns}, \"instruction_ns\": {instruction_ns}, \"guest_ns\": {}, \"wall_s\": {wall:.6}, \"instructions\": {}, \"irqs\": {}, \"pc\": {pc}, \"success\": {}, \"landmarks\": [{}]}}\n",
            c.ns,
            c.instructions,
            c.irq_count,
            result.is_ok(),
            measurements.join(",")
        );
        std::fs::write(out.join("summary.json"), summary).map_err(|e| e.to_string())?;
        std::fs::write(out.join("final.ext"), &*ext).map_err(|e| e.to_string())?;
        std::fs::write(out.join("final.ram"), &*ram).map_err(|e| e.to_string())?;
        let vg = &unsafe { &*model }.board.soc.dev.openvg;
        let gpu: Vec<_> = (0..0x9000)
            .step_by(4)
            .filter_map(|off| {
                vg.read_state(0xe812_0000 + off, 4)
                    .map(|v| format!("\"{off}\":{v}"))
            })
            .collect();
        std::fs::write(
            out.join("gpu-regs.json"),
            format!("{{{}}}\n", gpu.join(",")),
        )
        .map_err(|e| e.to_string())?;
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
    let vg = &unsafe { &*model }.board.soc.dev.openvg;
    println!(
        "OpenVG: {} words, {} ops, {} kicks",
        vg.words, vg.ops, vg.kicks
    );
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
