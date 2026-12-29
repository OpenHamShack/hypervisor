//! Both IC-7610 application CPUs on our Rust engine (armv7a). Input
//! preparation is separate from execution.
#[path = "firmware_host.rs"]
#[allow(dead_code, private_interfaces)]
mod host;
mod paired;


use armhost::speaker;
use armhost::{Engine, Machine, startup::DeviceTime};
use paired::*;
use serde_json::json;
use std::{path::PathBuf, time::Instant};

fn main() -> Result<(), String> {
    let mut speaker = speaker::Capture::args()?;
    let mut flash = None;
    let mut sub_program = None;
    let mut sub_flash = None;
    let mut eeprom = None;
    let mut out = None;
    let mut jitter_seed = None;
    let mut boot_trace = false;
    let mut seconds = 40.0f64;
    let mut instruction_ns = 2u64;
    let mut quantum = 4_000u64;
    let (mut load, mut entry, mut vbar, mut sp, mut metrics) = (None, None, None, None, None);
    let mut idle = [None, None];
    let mut marks = [vec![], vec![]];
    let mut expects: [Vec<(u32, Vec<u8>)>; 2] = [vec![], vec![]];
    let mut required: [Vec<String>; 2] = [vec![], vec![]];
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--boot-trace" {
            boot_trace = true;
            continue;
        }
        let v = args.next().ok_or(format!("{a} needs a value"))?;
        match a.as_str() {
            "--speaker-wav" | "--speaker-start" | "--speaker-seconds" => {},
            "--flash" => flash = Some(PathBuf::from(v)),
            "--sub-program" => sub_program = Some(PathBuf::from(v)),
            "--sub-flash" => sub_flash = Some(PathBuf::from(v)),
            "--eeprom" => eeprom = Some(PathBuf::from(v)),
            "--out" => out = Some(PathBuf::from(v)),
            "--event-jitter-seed" => {
                jitter_seed = Some(v.parse::<u64>().map_err(|e| e.to_string())?)
            }
            "--seconds" => seconds = v.parse::<f64>().map_err(|e| e.to_string())?,
            "--instruction-ns" => instruction_ns = v.parse::<u64>().map_err(|e| e.to_string())?,
            "--quantum-ns" => quantum = v.parse::<u64>().map_err(|e| e.to_string())?,
            "--sub-load" => load = Some(number(&v)?),
            "--sub-entry" => entry = Some(number(&v)?),
            "--sub-vbar" => vbar = Some(number(&v)?),
            "--sub-sp" => sp = Some(number(&v)?),
            "--main-idle" => idle[0] = Some(number(&v)?),
            "--sub-idle" => idle[1] = Some(number(&v)?),
            "--metrics" => {
                let (a, b) = v.split_once(':').ok_or("--metrics START:END")?;
                let (a, b) = (number(a)?, number(b)?);
                if a < RAM.0 || b <= a || b > RAM.0 + RAM.1 as u32 || a >> 12 != (b - 1) >> 12 {
                    return Err("metrics must fit in one RAM page".into());
                }
                metrics = Some(a..b);
            }
            "--mark" | "--fail" => marks[0].push(mark(&v, a == "--fail")?),
            "--sub-mark" | "--sub-fail" => marks[1].push(mark(&v, a == "--sub-fail")?),
            "--require-main" | "--require-sub" => {
                required[usize::from(a == "--require-sub")].push(v)
            }
            "--expect-main" | "--expect-sub" => {
                let (addr, hex) = v.split_once('=').ok_or("expect requires ADDR=HEXBYTES")?;
                if hex.is_empty() || hex.len() % 2 != 0 || !hex.is_ascii() {
                    return Err("invalid expected bytes".into());
                }
                let bytes = hex
                    .as_bytes()
                    .chunks_exact(2)
                    .map(|b| {
                        u8::from_str_radix(std::str::from_utf8(b).unwrap(), 16)
                            .map_err(|e| e.to_string())
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                expects[usize::from(a == "--expect-sub")].push((number(addr)?, bytes));
            }
            _ => return Err(format!("unknown argument {a}")),
        }
    }
    if !seconds.is_finite()
        || seconds <= 0.0
        || !(1..=1000).contains(&instruction_ns)
        || quantum == 0
        || quantum > 1_000_000
    {
        return Err(
            "positive finite seconds, instruction-ns 1..1000, quantum-ns 1..1000000 required"
                .into(),
        );
    }
    let image = read(&flash.ok_or("--flash required")?)?;
    if image.len() != FLASH.1 {
        return Err("Main flash must be 16 MiB".into());
    }
    let program = read(&sub_program.ok_or("--sub-program required")?)?;
    let resources = read(&sub_flash.ok_or("--sub-flash required")?)?;
    let eeprom = read(&eeprom.ok_or("--eeprom required")?)?;
    if eeprom.len() != 16384 {
        return Err("EEPROM must be 16 KiB".into());
    }
    let out = out.ok_or("--out required")?;
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let mut cs2 = vec![0; CS2.1].into_boxed_slice();
    let main_mem = Backing::new(&image)?;
    let mut sub_mem = Backing::new(&resources)?;
    sub_mem.load(load.ok_or("--sub-load required")?, &program)?;
    let mut main = Peer::new(
        "main",
        main_mem,
        cs2.as_mut_ptr(),
        FLASH.0,
        0,
        None,
        idle[0].ok_or("--main-idle required")?,
        Some(metrics.ok_or("--metrics required")?),
        &eeprom,
        instruction_ns,
        std::mem::take(&mut marks[0]),
    )?;
    let mut sub = Peer::new(
        "sub",
        sub_mem,
        cs2.as_mut_ptr(),
        entry.ok_or("--sub-entry required")?,
        vbar.ok_or("--sub-vbar required")?,
        Some(sp.ok_or("--sub-sp required")?),
        idle[1].ok_or("--sub-idle required")?,
        None,
        &[],
        instruction_ns,
        std::mem::take(&mut marks[1]),
    )?;
    main.radio.time = DeviceTime::new(jitter_seed);
    sub.radio.time = DeviceTime::new(jitter_seed.map(|s| s ^ 0x7610));
    let end = (seconds * 1e9) as u64;
    let mut ns = 0u64;
    let mut next_report = 1_000_000_000u64;
    let mut samples = vec![];
    let start = Instant::now();
    let result = (|| -> Result<(), String> {
        while ns < end {
            let q = quantum.min(end - ns);
            main.step(ns, q, start).map_err(|e| format!("Main: {e}"))?;
            sub.step(ns, q, start).map_err(|e| format!("SUB: {e}"))?;
            let power = main.power_at.map_or(u64::MAX, |p| p.0);
            ns = advance(
                ns,
                q,
                [main.runner.clock.ns, sub.runner.clock.ns],
                [
                    main.sleeping && !main.radio.irq_line(),
                    sub.sleeping && !sub.radio.irq_line(),
                ],
                &[
                    main.radio.next_event_ns(),
                    sub.radio.next_event_ns(),
                    next_report,
                    power,
                ],
                end,
            );
            if let Some(capture) = &mut speaker {
                capture.poll(ns, |out| unsafe {
                    host::model_speaker(main.radio.host, out.as_mut_ptr(), out.len())
                });
            }
            if ns >= next_report {
                if boot_trace {
                    println!(
                        "boot-pc guest_ns={ns} main={:08x} sub={:08x}",
                        main.cpu.pc(),
                        sub.cpu.pc()
                    );
                }
                let wall = start.elapsed().as_secs_f64();
                println!(
                    "{:.6}s wall={wall:.3} Main instructions={} IRQ={} SUB instructions={} IRQ={}",
                    ns as f64 / 1e9,
                    main.runner.clock.instructions,
                    main.runner.clock.irq_count,
                    sub.runner.clock.instructions,
                    sub.runner.clock.irq_count
                );
                samples.push(json!({"guest_s":ns as f64 / 1e9, "wall_s":wall,
                    "main_instructions":main.runner.clock.instructions, "sub_instructions":sub.runner.clock.instructions}));
                next_report += 1_000_000_000;
            }
        }
        Ok(())
    })();
    if let Some(capture) = speaker { capture.finish(ns)?; }
    let wall = start.elapsed().as_secs_f64();
    let guest = ns as f64 / 1e9;
    let idle_rtf = samples
        .iter()
        .find(|s| s["guest_s"].as_f64().unwrap() >= seconds - 10.0)
        .map(|s| (guest - s["guest_s"].as_f64().unwrap()) / (wall - s["wall_s"].as_f64().unwrap()));
    let result = result.and_then(|()| {
        for (i, peer) in [&main, &sub].iter().enumerate() {
            for label in &required[i] {
                if peer.counts.get(label).copied().unwrap_or(0) == 0 {
                    return Err(format!("{} did not reach {label}", peer.name));
                }
            }
            for (addr, bytes) in &expects[i] {
                let off = addr.checked_sub(RAM.0).ok_or("expected data outside RAM")? as usize;
                if peer.mem.ram.get(off..off + bytes.len()) != Some(bytes.as_slice()) {
                    return Err(format!(
                        "{} RAM expectation failed at {addr:08x}",
                        peer.name
                    ));
                }
            }
        }
        Ok(())
    });
    let metrics = json!({"guest_s":guest, "wall_s":wall, "rtf":guest / wall, "idle_rtf":idle_rtf,
        "instruction_ns":instruction_ns, "quantum_ns":quantum, "failed":result.is_err(), "error":result.as_ref().err(),
        "main":main.summary(guest, wall), "sub":sub.summary(guest, wall), "samples":samples});
    std::fs::write(
        out.join("metrics.json"),
        serde_json::to_vec_pretty(&metrics).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    println!(
        "guest {guest:.6} s in {wall:.6} wall = {:.6}x; Main {:.3} MIPS, SUB {:.3} MIPS",
        guest / wall,
        main.runner.clock.instructions as f64 / wall / 1e6,
        sub.runner.clock.instructions as f64 / wall / 1e6
    );
    for (name, data) in [
        ("main.ram", &*main.mem.ram),
        ("sub.ram", &*sub.mem.ram),
        ("cs2.bin", &*cs2),
    ] {
        std::fs::write(out.join(name), data).map_err(|e| e.to_string())?;
    }
    let captured = capture(&sub, &out.join("final.png"));
    result?;
    captured
}
