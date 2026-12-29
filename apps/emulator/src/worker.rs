//! The emulation thread: armhost's Rust run loop plus a CPU engine (each
//! radio's own `pc_run` path, radios/ic*/examples/pc_run.rs), driving the
//! production Board through that radio's `pchost` (via `radio::Loaded`).
//! Runs until told to stop; the UI thread only ever touches `Shared` and
//! `Sender<Input>`, never the engine or the Board directly.
//!
//! The engine is our own `armv7a` interpreter (crates/armv7a), MIT and
//! compiled in.
use crate::pace::{self, Speed};
use crate::radio::{Loaded, Model};
use armhost::{Engine, Runner, armv7a::Armv7a};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// One UI frame's worth of guest time between redraws and input checks.
const SLICE_NS: u64 = 16_000_000;

pub enum Input {
    Key(usize, bool),
    Turn(usize, i32),
    Touch(Option<(i32, i32)>),
    SetSpeed(Speed),
    Stop,
}

/// Everything the UI thread reads; the worker only writes.
#[derive(Default)]
pub struct Shared {
    pub pixels: Mutex<Option<Vec<u8>>>,
    pub audio: Arc<Mutex<crate::audio_buffer::Buffer>>,
    pub guest_ns: AtomicU64,
    pub rtf_millis: AtomicU64,
    pub running: AtomicBool,
    pub error: Mutex<Option<String>>,
}

/// Builds the CPU engine over the radio's memories, in its reset state.
///
/// # Safety
/// Every pointer `radio.memories()` yields must stay valid for as long as
/// the returned engine lives; they are `radio`'s own boxed slices, so the
/// caller keeps `radio` alive (and drops the engine first).
unsafe fn new_engine(radio: &mut Loaded) -> Result<Box<dyn Engine>, String> {
    let (pc, cpsr) = radio.reset_state();
    let mut cpu = Armv7a::new();
    for (base, ptr, len) in radio.memories() {
        unsafe { cpu.map_memory(base, ptr, len) };
    }
    cpu.set_cpsr(cpsr);
    cpu.set_pc(pc);
    Ok(Box::new(cpu))
}

/// Runs until `Input::Stop`, an engine error, or the input channel closes
/// (the UI window went away). Never returns early on its own: a cold boot
/// that never reaches the main screen is still "running", just idle, and
/// the status line is where that becomes visible, not a silent exit.
pub fn run<O>(
    model: Model,
    flash_path: PathBuf,
    initial_speed: Speed,
    input: Receiver<Input>,
    shared: Arc<Shared>,
    wake: impl Fn() + Send + 'static,
    open_output: impl Fn(Arc<Mutex<crate::audio_buffer::Buffer>>) -> Result<O, String>,
) {
    // The IC-7610 has two CPUs sharing a CS2 mailbox, not the one engine
    // this module's loop assumes; crate::ic7610 has its own loop for it,
    // and never touches radio::Loaded (see Model::is_dual's doc comment).
    let result = if model.is_dual() {
        crate::ic7610::run(flash_path, initial_speed, input, &shared, &wake)
    } else {
        run_inner(model, flash_path, initial_speed, input, &shared, &wake, open_output)
    };
    if let Err(e) = result {
        *shared.error.lock().unwrap() = Some(e);
    }
    shared.running.store(false, Ordering::Relaxed);
    wake();
}

fn run_inner<O>(
    model: Model,
    flash_path: PathBuf,
    mut speed: Speed,
    input: Receiver<Input>,
    shared: &Shared,
    wake: &impl Fn(),
    open_output: impl Fn(Arc<Mutex<crate::audio_buffer::Buffer>>) -> Result<O, String>,
) -> Result<(), String> {
    // Field order in Loaded puts the Board before the memory it points
    // into; declaring `radio` before `cpu` drops the engine first, so on
    // every exit the engine closes, then the Board, then the buffers.
    let mut radio = Loaded::open(model, &flash_path)?;
    // Safety: the engine is dropped before `radio` (reverse declaration
    // order), and `radio`'s memories are boxed slices that never move.
    let mut cpu = unsafe { new_engine(&mut radio)? };

    let mut runner = Runner::new(speed.instruction_ns(model));
    radio.set_instruction_ns(runner.clock.instruction_ns);
    shared.running.store(true, Ordering::Relaxed);
    let mut epoch = (Instant::now(), 0u64);
    let mut output = None;
    let mut pcm = [0i16; 2048];
    let mut window = (Instant::now(), 0u64);

    loop {
        loop {
            match input.try_recv() {
                Ok(Input::Stop) | Err(TryRecvError::Disconnected) => return Ok(()),
                Ok(Input::Key(id, down)) => radio.panel_key(runner.clock.ns, id, down),
                Ok(Input::Turn(id, n)) => radio.panel_turn(runner.clock.ns, id, n),
                Ok(Input::Touch(at)) => radio.panel_touch(runner.clock.ns, at),
                Ok(Input::SetSpeed(s)) => {
                    speed = s;
                    shared.audio.lock().unwrap().set_speed(s);
                    epoch = (Instant::now(), runner.clock.ns);
                    runner.clock.instruction_ns = speed.instruction_ns(model);
                    radio.set_instruction_ns(runner.clock.instruction_ns);
                }
                Err(TryRecvError::Empty) => break,
            }
        }

        // Device work stays on this thread. A failed device is retried only
        // after an explicit settings change, not once per guest slice.
        let (enabled, failed) = {
            let buffer = shared.audio.lock().unwrap();
            (buffer.enabled(), buffer.error.is_some())
        };
        if !enabled || failed {
            output = None;
        } else if output.is_none() {
            match open_output(shared.audio.clone()) {
                Ok(stream) => output = Some(stream),
                Err(error) => {
                    shared.audio.lock().unwrap().error = Some(format!("Speaker: {error}"))
                }
            }
        }

        runner
            .step(&mut *cpu, &mut radio, SLICE_NS)
            .map_err(|e| format!("engine: {e}"))?;

        // Always drain the production Board's speaker ring, even muted or
        // running Fastest; there must be no old PCM waiting on unmute.
        loop {
            let n = radio.pcm(&mut pcm);
            if n == 0 {
                break;
            }
            shared.audio.lock().unwrap().push(&pcm[..n]);
        }

        let ns = runner.clock.ns;
        shared.guest_ns.store(ns, Ordering::Relaxed);
        // Bounded by *wall* time, not guest time (notes/pc-rtf.md's "last 5
        // guest s" figures are the other way round, and that is exactly
        // what makes them misleading here): a smoke run once
        // showed "1.18x" on the status line while 37.6 guest s had elapsed
        // in about 15 wall s - a true 2.5x. A guest-time window can finish
        // almost instantly in wall time during a WFI-heavy stretch (the
        // idle jump in armhost's Runner costs the engine nothing), so the
        // figure it leaves behind can belong to a completely different,
        // much slower or much faster, part of the run and then sit there
        // through whatever comes next. Triggering on wall time instead
        // means the figure is always a reading of the last ~2 real
        // seconds, whatever the guest clock did in them.
        if window.0.elapsed() >= Duration::from_secs(2) {
            let wall = window.0.elapsed().as_secs_f64();
            let rtf = (ns - window.1) as f64 / 1e9 / wall;
            shared
                .rtf_millis
                .store((rtf * 1000.0) as u64, Ordering::Relaxed);
            window = (Instant::now(), ns);
        }

        if let Some(frame) = radio.lcd_frame(ns).map_err(|e| format!("LCD: {e}"))? {
            *shared.pixels.lock().unwrap() = Some(frame);
        }
        wake();

        if speed.paced() {
            std::thread::sleep(
                pace::sleep_for(ns - epoch.1, epoch.0.elapsed().as_nanos() as u64)
                    .min(std::time::Duration::from_millis(16)),
            );
        }
    }
}

/// The measured real-time factor for the status line, `None` until the
/// first window has completed.
pub fn rtf(shared: &Shared) -> Option<f64> {
    let m = shared.rtf_millis.load(Ordering::Relaxed);
    (m > 0).then_some(m as f64 / 1000.0)
}

#[cfg(all(test, target_os = "linux"))]
mod lifecycle_tests {
    use super::*;
    use std::time::Duration;

    fn rss() -> usize {
        let status = std::fs::read_to_string("/proc/self/status").unwrap();
        status
            .lines()
            .find_map(|line| line.strip_prefix("VmRSS:"))
            .unwrap()
            .split_whitespace()
            .next()
            .unwrap()
            .parse::<usize>()
            .unwrap()
            * 1024
    }

    // Uses caller-provided firmware and the real engine, never an audio device.
    // Run serially; RSS is process-wide. Reset is a Stop followed by Start.
    #[test]
    #[ignore = "requires ICOM705_FLASH; run with --test-threads=1"]
    fn twenty_stop_start_reset_cycles_release_sessions() {
        let flash = PathBuf::from(std::env::var_os("ICOM705_FLASH").expect("ICOM705_FLASH"));
        let once = || {
            let shared = Arc::new(Shared::default());
            let seen = shared.clone();
            let path = flash.clone();
            let (tx, rx) = std::sync::mpsc::channel();
            let worker = std::thread::Builder::new()
                .stack_size(64 << 20)
                .spawn(move || {
                    run(
                        Model::Ic705,
                        path,
                        Speed::Fastest,
                        rx,
                        seen,
                        || {},
                        |_| -> Result<(), String> {
                            panic!("muted tests must never open an audio device")
                        },
                    );
                })
                .unwrap();
            let start = Instant::now();
            while shared.guest_ns.load(Ordering::Relaxed) < 100_000_000 {
                if let Some(e) = shared.error.lock().unwrap().as_ref() {
                    panic!("{e}");
                }
                assert!(
                    start.elapsed() < Duration::from_secs(30),
                    "worker did not start"
                );
                std::thread::sleep(Duration::from_millis(5));
            }
            tx.send(Input::Stop).unwrap();
            worker.join().unwrap();
            assert!(!shared.running.load(Ordering::Relaxed));
            assert!(shared.error.lock().unwrap().is_none());
        };
        once(); // warm allocator and dynamic loader
        let baseline = rss();
        let mut peak = baseline;
        for _ in 0..20 {
            once(); // Start, then Stop
            once(); // Start again (Reset)
            peak = peak.max(rss());
        }
        eprintln!(
            "20 Stop/Start/Reset cycles: baseline RSS {baseline}, peak RSS {peak}, growth {}",
            peak.saturating_sub(baseline)
        );
        assert!(
            peak <= baseline + (32 << 20),
            "more than one run's buffers retained"
        );
    }
}
