//! Private inputs remain in memory. Diagnostics contain addresses, never words.
use super::image::Image;
#[path = "comparison.rs"]
mod comparison;
#[path = "mcasp0.rs"]
mod mcasp0;
use c674x::{
    execute::{Cpu, Fault},
    machine::{L1_BYTES, L2_BYTES, Machine, Range},
};
use mcasp0::BootBus;
/// Polling load, reached once per actual foreground iteration in this release.
pub const FOREGROUND_POLL: u32 = 0x11812688;
pub const BOOT_CYCLES: u64 = 150_000_000;
pub const IDLE_VISITS: u32 = 128;
pub struct BootReport {
    pub cycles: u64,
    pub packets: u64,
    pub visits: u32,
    pub configured: bool,
    pub identity_queries: u32,
    pub reply_frames: u32,
    pub sample_frames: u64,
    pub processing_blocks: u32,
    pub receive_blocks: u32,
    pub completed_blocks: u32,
    pub final_cycles: u64,
    pub status_entries: u16,
    pub comparison: Option<comparison::Report>,
    #[allow(dead_code)] // consumed by the radio crate's opt-in private test
    pub speech_samples: u32,
    #[allow(dead_code)]
    pub speech_frame_span: u64,
}
pub fn boot(
    image: &Image,
    until: u32,
    limit: u64,
    exclusions: &[Range],
) -> Result<BootReport, String> {
    run(image, until, limit, exclusions, false, None, &[], None, None)
}
/// Boot normally, then supply main-CPU identity commands over McASP1. All
/// replies come from the running guest via its IRQ, foreground queue and EDMA.
pub fn boot_commands(
    image: &Image,
    limit: u64,
    exclusions: &[Range],
) -> Result<BootReport, String> {
    run(
        image,
        FOREGROUND_POLL,
        limit,
        exclusions,
        true,
        None,
        &[],
        None,
        None,
    )
}
/// Continue the unmodified receive pipeline for a caller-selected cycle span.
pub fn steady(
    image: &Image,
    limit: u64,
    exclusions: &[Range],
    seconds: u32,
    core_hz: u32,
) -> Result<BootReport, String> {
    if seconds == 0 {
        return Err("duration must be positive".into());
    }
    run(
        image,
        FOREGROUND_POLL,
        limit,
        exclusions,
        true,
        Some((
            seconds.checked_mul(1000).ok_or("duration too long")?,
            core_hz,
        )),
        &[],
        None,
        None,
    )
}
/// Replay an ARM-produced receive capture through the unchanged DSP transport.
pub fn steady_capture(
    image: &Image,
    limit: u64,
    exclusions: &[Range],
    seconds: u32,
    core_hz: u32,
    capture: &[u32],
) -> Result<BootReport, String> {
    if seconds == 0 || capture.is_empty() {
        return Err("capture requires a positive duration and commands".into());
    }
    run(
        image,
        FOREGROUND_POLL,
        limit,
        exclusions,
        true,
        Some((
            seconds.checked_mul(1000).ok_or("duration too long")?,
            core_hz,
        )),
        capture,
        None,
        None,
    )
}

/// Follow the ROM and guest application PLL setup for a supplied board oscillator.
pub fn steady_clocked(
    image: &Image,
    limit: u64,
    exclusions: &[Range],
    seconds: u32,
    oscillator: u32,
    capture: &[u32],
) -> Result<BootReport, String> {
    let pll = super::image::clock::Clock::from_rom(&image.rom_functions, oscillator)?;
    let initial_hz = pll.frequency()?;
    run(
        image,
        FOREGROUND_POLL,
        limit,
        exclusions,
        true,
        Some((
            seconds.checked_mul(1000).ok_or("duration too long")?,
            initial_hz,
        )),
        capture,
        Some(pll),
        None,
    )
}

/// Short diagnostic interval, measured in milliseconds at the derived clock.
pub fn steady_millis_clocked(
    image: &Image,
    limit: u64,
    exclusions: &[Range],
    millis: u32,
    oscillator: u32,
    capture: &[u32],
) -> Result<BootReport, String> {
    let pll = super::image::clock::Clock::from_rom(&image.rom_functions, oscillator)?;
    let hz = pll.frequency()?;
    run(
        image,
        FOREGROUND_POLL,
        limit,
        exclusions,
        true,
        Some((millis, hz)),
        capture,
        Some(pll),
        None,
    )
}
/// Run the unchanged command handler, flash reader and inline decoder. The
/// caller supplies a short independent PCM oracle in memory; no audio is saved.
#[allow(dead_code)] // normal boot7300 CLI does not need a decoder oracle
pub fn boot_speech(image: &Image, limit: u64, expected: &[i16]) -> Result<BootReport, String> {
    if expected.len() < 16 || expected.len() > 128 {
        return Err("speech oracle needs 16..128 samples".into());
    }
    run(image, FOREGROUND_POLL, limit, &[], true, None, &[], None, Some(expected))
}

fn run(
    image: &Image,
    until: u32,
    limit: u64,
    exclusions: &[Range],
    commands: bool,
    steady: Option<(u32, u32)>,
    capture: &[u32],
    pll: Option<super::image::clock::Clock>,
    speech: Option<&[i16]>,
) -> Result<BootReport, String> {
    let mut l2 = vec![0; L2_BYTES];
    let mut l1p = vec![0; L1_BYTES];
    let mut l1d = vec![0; L1_BYTES];
    let mut bus =
        Machine::new(&mut l2, &mut l1p, &mut l1d).map_err(|e| format!("memory: {e:?}"))?;
    if let Some(flash) = &image.flash {
        bus.attach_spi_flash(0, 0, flash)
            .map_err(|e| format!("IC902: {e:?}"))?;
        if let Some(range) = &image.configuration {
            // Service manual MAIN-4/MAIN-6: IC901 pins 2/3/13 connect to
            // CFG/STAT/DONE. TI SPRS377F terminal-function tables give GP5[8]/[9]/[5].
            let pins = c674x::configuration::ConfigurationPins {
                nconfig: 5 * 16 + 8,
                nstatus: 5 * 16 + 9,
                done: 5 * 16 + 5,
            };
            bus.attach_fpga_configuration(pins, &flash[range.clone()])
                .map_err(|e| format!("configuration: {e:?}"))?;
        }
    }
    // Load only AIS sections. In particular, do not apply the static analyzer's
    // inferred COFF initializers: C runtime stores must be executed by the DSP.
    for section in &image.sections {
        bus.load_section(section.address, &section.data)
            .map_err(|e| format!("section: {e:?}"))?;
    }
    for range in exclusions {
        bus.exclude(*range)
            .map_err(|e| format!("exclusion: {e:?}"))?;
    }
    let stream = if image.configuration.is_some() {
        Some(
            c674x::ic7300::FpgaStream::new(identity_tags(image)?[1])
                .map_err(|e| format!("FPGA stream: {e:?}"))?,
        )
    } else {
        None
    };
    let mut bus = BootBus::new(
        bus,
        stream,
        steady.map_or(mcasp0::LEGACY_CORE_HZ, |(_, hz)| hz),
    )?;
    bus.pll = pll;
    let mut cpu = Cpu::<64>::new(image.entry);
    let mut progress = Progress::default();
    let mut visits = 0;
    while cpu.cycles < limit {
        if cpu.pc == until {
            visits += 1;
            if visits
                == if until == FOREGROUND_POLL {
                    IDLE_VISITS
                } else {
                    3
                }
            {
                let boot_cycles = cpu.cycles;
                let packets = progress.packets;
                let (identity_queries, reply_frames) = if commands {
                    identity_commands(image, &mut cpu, &mut bus, &mut progress, limit).map_err(|e| format!("foreground reached {visits} polls after {packets} packets / {boot_cycles} cycles; {e}"))?
                } else {
                    (0, 0)
                };
                // Functional spacing lets the real ISR/foreground consume each word.
                // It does not claim ARM wall-clock or serial-bit timing.
                let commands_before = progress.received;
                let dispatched_before = progress.dispatched;
                for &word in capture {
                    bus.machine
                        .receive_word(1, 2, word)
                        .map_err(|e| format!("ARM replay input: {e:?}"))?;
                    advance(&mut cpu, &mut bus, &mut progress, 100_000, limit)?;
                }
                if progress.received - commands_before != capture.len() as u32 {
                    return Err(format!(
                        "ARM replay consumed {} of {} captured words",
                        progress.received - commands_before,
                        capture.len()
                    ));
                }
                // Check operational shadows written by the guest handlers. Filters
                // can be parked/coalesced, so a queue-PC visit is not an RPC ack.
                for (op, address) in [
                    (0x00, 0x11817b20),
                    (0x22, 0x11817b38),
                    (0x23, 0x11817b3c),
                    (0x27, 0x11817b48),
                    (0x42, 0x11817b54),
                ] {
                    if let Some(word) = capture.iter().rev().find(|word| **word >> 24 == op) {
                        use c674x::execute::Bus;
                        let actual = bus
                            .machine
                            .load(address, 4)
                            .map_err(|e| format!("RX shadow: {e:?}"))?
                            as u32;
                        if actual & 0x00ff_ffff != word & 0x00ff_ffff {
                            return Err(format!(
                                "ARM replay RX shadow mismatch for opcode {op:#x} at {address:#x} (words withheld)"
                            ));
                        }
                    }
                }
                if !capture.is_empty() {
                    eprintln!(
                        "{} ARM-captured words consumed through McASP1, {} foreground dispatch visits; RX shadows match",
                        capture.len(),
                        progress.dispatched - dispatched_before
                    );
                }
                let comparison = if let Some((millis, _)) = steady {
                    let core_hz = bus.core_hz;
                    eprintln!(
                        "steady core frequency {core_hz} Hz (external frame rate supplied separately)"
                    );
                    // Keep both frame and candidate pair boundaries reproducible.
                    while !bus.at_frame_boundary() || bus.sample_frames & 1 != 0 {
                        step(&mut cpu, &mut bus, &mut progress)?;
                    }
                    bus.start_comparison(capture)?;
                    let first_frame = bus.sample_frames;
                    let first_completed = progress.completed;
                    let first_cycle = cpu.cycles;
                    let first_packet = progress.packets;
                    let wall = std::time::Instant::now();
                    let end = first_cycle
                        .checked_add(millis as u64 * core_hz as u64 / 1000)
                        .filter(|end| *end <= limit)
                        .ok_or("steady cycle budget exhausted")?;
                    let mut next_second = first_cycle + core_hz as u64;
                    let mut last_completed = first_completed;
                    while cpu.cycles < end {
                        step(&mut cpu, &mut bus, &mut progress)?;
                        if cpu.cycles >= next_second {
                            if progress.completed == last_completed {
                                return Err("one second without completed processing".into());
                            }
                            last_completed = progress.completed;
                            eprintln!(
                                "steady second {}: {} frames, {} completed blocks",
                                (next_second - first_cycle) / core_hz as u64,
                                bus.sample_frames - first_frame,
                                progress.completed - first_completed
                            );
                            next_second += core_hz as u64;
                        }
                    }
                    let frames = bus.sample_frames - first_frame;
                    if frames != millis as u64 * c674x::ic7300::FRAME_HZ as u64 / 1000 {
                        return Err("sample clock lost frames during steady processing".into());
                    }
                    if progress.completed <= first_completed {
                        return Err("steady processing stalled".into());
                    }
                    Some(bus.capture.as_ref().unwrap().report(
                        cpu.cycles - first_cycle,
                        frames,
                        progress.completed - first_completed,
                        progress.packets - first_packet,
                        wall.elapsed().as_secs_f64(),
                    ))
                } else {
                    None
                };
                if let Some(expected) = speech {
                    // Receive-only speaker settings, then variant 0 phrase 1
                    // at full announcer level. ISR/queue/flash/decode stay guest-owned.
                    for command in [0x420000ff, 0x00000400, 0x480001ff] {
                        if command >> 24 == 0x48 {
                            progress.speech = true;
                        }
                        bus.machine
                            .receive_word(1, 2, command)
                            .map_err(|e| format!("speech command: {e:?}"))?;
                        advance(&mut cpu, &mut bus, &mut progress, 4096, limit)?;
                    }
                    while bus.speech_samples.len() < expected.len() && cpu.cycles < limit {
                        step(&mut cpu, &mut bus, &mut progress)?;
                    }
                    if bus.speech_samples.len() < expected.len() {
                        return Err("speech decode cycle budget exhausted".into());
                    }
                    if &bus.speech_samples[..expected.len()] != expected {
                        return Err(
                            "guest speech PCM differs from the runtime decoder (samples withheld)"
                                .into(),
                        );
                    }
                }
                return Ok(BootReport {
                    cycles: boot_cycles,
                    packets,
                    visits,
                    configured: bus.machine.configuration_complete(),
                    identity_queries,
                    reply_frames,
                    sample_frames: bus.sample_frames,
                    processing_blocks: progress.processing,
                    receive_blocks: progress.receive,
                    completed_blocks: progress.completed,
                    final_cycles: cpu.cycles,
                    status_entries: bus.status_entries,
                    comparison,
                    speech_samples: bus.speech_samples.len() as u32,
                    speech_frame_span: bus
                        .speech_frames
                        .last()
                        .zip(bus.speech_frames.first())
                        .map_or(0, |(last, first)| last - first),
                });
            }
        }
        step(&mut cpu, &mut bus, &mut progress)?;
    }
    Err(format!(
        "cycle budget exhausted at {:#010x}; target visits {visits}; configuration complete {}",
        cpu.pc,
        bus.machine.configuration_complete()
    ))
}
fn diagnostic(cpu: &Cpu<64>, fault: Fault, packets: u64) -> String {
    let recent: Vec<_> = cpu
        .trace
        .entries()
        .collect::<Vec<_>>()
        .into_iter()
        .rev()
        .take(12)
        .map(|e| format!("{:#010x}:{:?}", e.pc, e.event))
        .collect();
    format!(
        "stopped after {packets} packets / {} cycles at {:#010x}: {:?}; recent PCs {}",
        cpu.cycles,
        fault.pc,
        fault,
        recent.join(" ")
    )
}

/// Find version bytes in the caller's erased flash layout; no release-specific
/// tag or reply value is a source fixture. Tag framing follows ref/firmware.md.
pub(super) fn identity_tags(image: &Image) -> Result<[[u8; 8]; 3], String> {
    let flash = image
        .flash
        .as_ref()
        .ok_or("identity checks require a release flash image")?;
    let mut tags = [[0; 8]; 3];
    for (index, start, end) in [(0, 0, 0x50000), (2, 0x50000, 0x100000)] {
        let part = &flash[start..end];
        let used = part
            .iter()
            .rposition(|b| *b != 0xff)
            .ok_or("empty component")?
            + 1;
        tags[index].copy_from_slice(
            part.get(used.checked_sub(8).ok_or("short tag")?..used)
                .ok_or("short tag")?,
        );
    }
    tags[1].copy_from_slice(&flash[0x100000..0x100008]);
    if !tags.iter().flatten().all(u8::is_ascii_digit) {
        return Err("nondecimal component tag".into());
    }
    Ok(tags)
}
pub(super) fn identity_reply(tag: &[u8; 8], half: usize) -> u32 {
    let t = &tag[half * 4..half * 4 + 4];
    0xf0000000
        | ((t[3] - b'0') as u32) << 24
        | (t[0] as u32) << 16
        | (t[1] as u32) << 8
        | t[2] as u32
}
#[derive(Default)]
struct Progress {
    dispatched: u32,
    received: u32,
    packets: u64,
    log_at: u64,
    processing: u32,
    receive: u32,
    completed: u32,
    speech: bool,
}
fn step(cpu: &mut Cpu<64>, bus: &mut BootBus<'_>, progress: &mut Progress) -> Result<(), String> {
    let pc = cpu.pc;
    if progress.speech && matches!(pc, 0x11810d80 | 0x1180fd18) {
        bus.speech_decode = true;
    }
    if let Some(trace) = &mut bus.capture {
        use c674x::execute::Bus;
        match pc {
            0x1180e918 => {
                trace.stages[0] += 1;
                let address = cpu.register(4).unwrap();
                for n in 0..8 {
                    let x = bus
                        .machine
                        .load(address + n * 4, 4)
                        .map_err(|e| format!("RX observation: {e:?}"))?
                        as u32 as i32
                        >> 8;
                    trace.input_peak = trace.input_peak.max(x.saturating_abs());
                }
            }
            0x1180e9b8 => trace.stages[1] += u64::from(cpu.register(0) == Some(1)),
            0x1180ea08 => trace.stages[2] += 1,
            0x1180ed24 => trace.stages[3] += 1,
            0x1180ee62 => trace.stages[4] += 1,
            0x11811884 => {
                let x = f32::from_bits(cpu.register(12).unwrap());
                trace.fmt_inputs += 1;
                trace.fmt_nonzero += u64::from(x != 0.);
                trace.fmt_peak = trace.fmt_peak.max(x.abs());
            }
            _ => {}
        }
    }
    cpu.step(bus)
        .map_err(|f| diagnostic(cpu, f, progress.packets))?;
    progress.packets += 1;
    if cpu.cycles >= progress.log_at {
        eprintln!(
            "DSP progress: {} cycles, {} sample frames, {} returned blocks",
            cpu.cycles, bus.sample_frames, progress.completed
        );
        progress.log_at = cpu.cycles
            + if cpu.cycles < BOOT_CYCLES {
                10_000_000
            } else {
                100_000_000
            };
    }
    // Count issued entry/return packets, not a PC held while draining an IRQ.
    if cpu.pc != pc {
        progress.dispatched += u32::from(pc == 0x118128e8);
        progress.received += u32::from(pc == 0x11812098);
        progress.processing += u32::from(pc == 0x118104c0);
        progress.receive += u32::from(pc == 0x1180e918);
        progress.completed += u32::from(pc == 0x118125f0);
    }
    Ok(())
}
fn advance(
    cpu: &mut Cpu<64>,
    bus: &mut BootBus<'_>,
    progress: &mut Progress,
    cycles: u64,
    limit: u64,
) -> Result<(u32, u32), String> {
    let end = cpu
        .cycles
        .checked_add(cycles)
        .filter(|end| *end <= limit)
        .ok_or("command/processing cycle budget exhausted")?;
    let mut visits = (0, 0);
    while cpu.cycles < end {
        visits.0 += u32::from(cpu.pc == 0x11811e78);
        visits.1 += u32::from(cpu.pc == 0x11804728);
        step(cpu, bus, progress)?;
    }
    Ok(visits)
}
fn identity_commands(
    image: &Image,
    cpu: &mut Cpu<64>,
    bus: &mut BootBus<'_>,
    progress: &mut Progress,
    limit: u64,
) -> Result<(u32, u32), String> {
    // Allow recurring live status to cross complete DMA blocks before querying
    // it, just as a CPU peer must wait for the configured FPGA application.
    advance(cpu, bus, progress, 131_072, limit)?;
    if bus.status_entries != u16::MAX {
        return Err(format!(
            "live FPGA status incomplete: {} entries populated by the guest",
            bus.status_entries.count_ones()
        ));
    }
    let tags = identity_tags(image)?;
    let mut frames = 0;
    let mut irq_visits = 0;
    let mut handler_visits = 0;
    // Read-only identity opcode documented by our existing IC-7300 protocol
    // model (radios/ic7300/src/dsp.rs). No operational/TX commands are sent.
    // The CPU checks the FPGA's version half; its other half is not asserted.
    for query in [0, 1, 2, 4, 5] {
        bus.machine
            .receive_word(1, 2, 0xe0000000 | query)
            .map_err(|e| format!("command input: {e:?}"))?;
        let visits = advance(cpu, bus, progress, 4096, limit)?;
        irq_visits += visits.0;
        handler_visits += visits.1;
        let expected = identity_reply(&tags[(query / 2) as usize], (query & 1) as usize);
        let mut answered = false;
        for frame in 0..20 {
            let slot = bus
                .machine
                .transmit_slot(1, true)
                .map_err(|e| format!("reply clock: {e:?}"))?;
            if slot.active.count_ones() != 1 {
                return Err("command reply requires one active serializer".into());
            }
            let word = slot.words[slot.active.trailing_zeros() as usize];
            frames += 1;
            let visits = advance(cpu, bus, progress, 4096, limit)?;
            irq_visits += visits.0;
            handler_visits += visits.1;
            // The main CPU discards two read frames after an identity command.
            if frame >= 2 && word >> 28 == 15 {
                if word != expected {
                    return Err(format!(
                        "identity query {query} returned a mismatching tag (bytes withheld)"
                    ));
                }
                answered = true;
                break;
            }
        }
        if !answered {
            return Err(format!(
                "identity query {query} timed out after 20 external read frames at {:#010x}; IRQ visits {irq_visits}, identity-handler visits {handler_visits}",
                cpu.pc
            ));
        }
    }
    if irq_visits < 5 || handler_visits != 5 {
        return Err(
            "identity replies require five actual guest handler visits and interrupt service"
                .into(),
        );
    }
    // Keep clocking receive-only silence through the guest's normal pipeline.
    let completed = progress.completed;
    advance(cpu, bus, progress, 524_288, limit)?;
    if progress.completed < completed + 4 || progress.receive < 4 {
        return Err("normal processing requires repeated receive blocks and returns".into());
    }
    Ok((5, frames))
}
