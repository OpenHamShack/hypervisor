//! Bounded host execution. Never writes firmware or logs instruction bytes.
#[path = "support/boot.rs"]
mod boot;
#[allow(dead_code)]
#[path = "support/capture.rs"]
mod capture;
#[allow(dead_code)]
#[path = "support/image.rs"]
mod image;
use c674x::machine::Range;
fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or(
        "usage: boot7300 RELEASE [--cycles=N] [--until=HEX] [--opaque=START:END] [--commands] [--seconds=N --core-hz=N] [--arm-capture=PRIVATE_PATH] [--oscillator-hz=N instead of --core-hz] [--millis=1..1000] [--audio-out=private/out/FILE.af]",
    )?;
    let mut limit = None;
    let mut until = boot::FOREGROUND_POLL;
    let mut opaque = Vec::new();
    let mut commands = false;
    let mut capture_path = None;
    let mut audio_out = None;
    let mut seconds = 0;
    let mut millis = None;
    let mut core_hz = None;
    let mut oscillator_hz = None;
    for arg in args {
        if let Some(path) = arg.strip_prefix("--audio-out=") {
            audio_out = Some(std::path::PathBuf::from(path));
        } else if let Some(path) = arg.strip_prefix("--arm-capture=") {
            capture_path = Some(std::path::PathBuf::from(path));
        } else if arg == "--commands" {
            commands = true;
        } else if let Some(n) = arg.strip_prefix("--millis=") {
            millis = Some(n.parse::<u32>().map_err(|_| "invalid milliseconds")?);
            seconds = 1; // Common validation/budget; actual interval below.
        } else if let Some(n) = arg.strip_prefix("--seconds=") {
            seconds = n.parse().map_err(|_| "invalid seconds")?;
        } else if let Some(n) = arg.strip_prefix("--oscillator-hz=") {
            oscillator_hz = Some(
                n.parse::<u32>()
                    .map_err(|_| "invalid oscillator frequency")?,
            );
        } else if let Some(n) = arg.strip_prefix("--core-hz=") {
            core_hz = Some(n.parse().map_err(|_| "invalid core frequency")?);
        } else if let Some(n) = arg.strip_prefix("--cycles=") {
            limit = Some(n.parse::<u64>().map_err(|_| "invalid cycle budget")?);
        } else if let Some(n) = arg.strip_prefix("--until=") {
            until = u32::from_str_radix(n.trim_start_matches("0x"), 16)
                .map_err(|_| "invalid target")?;
        } else if let Some(n) = arg.strip_prefix("--opaque=") {
            let (a, b) = n.split_once(':').ok_or("invalid opaque range")?;
            opaque.push(Range {
                start: u32::from_str_radix(a.trim_start_matches("0x"), 16)
                    .map_err(|_| "invalid opaque start")?,
                end: u32::from_str_radix(b.trim_start_matches("0x"), 16)
                    .map_err(|_| "invalid opaque end")?,
            });
        } else {
            return Err("unknown option".into());
        }
    }
    if (commands || seconds != 0) && until != boot::FOREGROUND_POLL {
        return Err("commands and steady processing require the foreground poll target".into());
    }
    if seconds != 0 && core_hz.is_none() && oscillator_hz.is_none() {
        return Err("--seconds requires an explicit --core-hz".into());
    }
    if let Some(hz) = core_hz {
        if seconds == 0 || c674x::ic7300::SampleClock::new(hz).is_none() {
            return Err("--core-hz requires a positive duration and a frequency at least twice the frame rate".into());
        }
    }
    if core_hz.is_some() && oscillator_hz.is_some() {
        return Err("select either an explicit core frequency or an AIS oscillator input".into());
    }
    if oscillator_hz.is_some() && seconds == 0 {
        return Err("--oscillator-hz requires --seconds".into());
    }
    let image = image::Image::read(std::path::Path::new(&path))?;
    if let Some(hz) = oscillator_hz {
        let derived = image::clock::core_hz(&image.rom_functions, hz)?;
        eprintln!("AIS ROM PLL: {hz} Hz oscillator -> {derived} Hz core");
        if c674x::ic7300::SampleClock::new(derived).is_none() {
            return Err("AIS core frequency below external slot rate".into());
        }
        core_hz = Some(derived);
    }
    // An application may increase PLLM after the ROM handoff. Budget for the
    // documented maximum multiplier; the measured interval uses the live clock.
    let budget_hz = oscillator_hz.map_or(core_hz.unwrap_or(0) as u64, |hz| hz as u64 * 32);
    let limit = limit.unwrap_or(boot::BOOT_CYCLES + seconds as u64 * budget_hz);
    if audio_out.is_some() && seconds == 0 {
        return Err("--audio-out requires --seconds".into());
    }
    if capture_path.is_some() && seconds == 0 {
        return Err("--arm-capture requires --seconds".into());
    }
    let replay = capture_path
        .as_ref()
        .map(|p| capture::read(p, std::path::Path::new(&path)))
        .transpose()?;
    if millis.is_some_and(|n| n == 0 || n > 1000) || (millis.is_some() && oscillator_hz.is_none()) {
        return Err("--millis requires 1..1000 and --oscillator-hz".into());
    }
    let report = if let Some(millis) = millis {
        boot::steady_millis_clocked(
            &image,
            limit,
            &opaque,
            millis,
            oscillator_hz.unwrap(),
            replay.as_deref().unwrap_or(&[]),
        )?
    } else if seconds != 0 {
        let core_hz = core_hz.ok_or("--seconds requires an explicit --core-hz")?;
        if let Some(oscillator) = oscillator_hz {
            boot::steady_clocked(
                &image,
                limit,
                &opaque,
                seconds,
                oscillator,
                replay.as_deref().unwrap_or(&[]),
            )?
        } else if let Some(replay) = &replay {
            boot::steady_capture(&image, limit, &opaque, seconds, core_hz, replay)?
        } else {
            boot::steady(&image, limit, &opaque, seconds, core_hz)?
        }
    } else if commands {
        if until != boot::FOREGROUND_POLL {
            return Err("--commands requires the foreground poll target".into());
        }
        boot::boot_commands(&image, limit, &opaque)?
    } else {
        boot::boot(&image, until, limit, &opaque)?
    };
    println!(
        "foreground target reached {} times; {} packets / {} cycles; FPGA configured {}",
        report.visits, report.packets, report.cycles, report.configured
    );
    println!(
        "{} McASP0 sample frames; processing/receive/returned blocks {}/{}/{}; final cycle {}",
        report.sample_frames,
        report.processing_blocks,
        report.receive_blocks,
        report.completed_blocks,
        report.final_cycles
    );
    println!(
        "{} live status entries populated by the guest",
        report.status_entries.count_ones()
    );
    if commands || seconds != 0 {
        println!(
            "{} identity queries answered through {} clocked reply frames",
            report.identity_queries, report.reply_frames
        );
    }
    if let Some(comparison) = &report.comparison {
        comparison.print();
        if let Some(path) = &audio_out {
            comparison.save(path)?;
        }
    }
    Ok(())
}
