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
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// One UI frame's worth of guest time between redraws and input checks.
const SLICE_NS: u64 = 16_000_000;

/// How often, in wall time, a run loop captures the radio's screen for the
/// window. It used to be every slice, which on Fastest is several times
/// the window's own repaint rate: on the operate screen that was 8-18% of
/// the worker's time on the 705/7300/9700 and over a quarter on the 7610,
/// all spent on frames nobody saw (rate-limiting it measured 1.07x on the
/// 705 and 1.26-1.54x on the 9700, 29 Dec 2026). Wall time rather than
/// guest time so a paced run still paints at the same rate. Only the
/// picture is sampled less often; the radio runs exactly as before.
pub(crate) const LCD_EVERY: Duration = Duration::from_millis(33);

#[derive(Debug)]
pub enum Input {
    Key(usize, bool),
    /// A key change at a guest time (--press scripts), applied by the
    /// worker at the first slice boundary at or after it.
    KeyAt { id: usize, down: bool, at_ns: u64 },
    Turn(usize, i32),
    Touch(Option<(i32, i32)>),
    /// Pot `id` to a value, 0..255 (the 3D panel's AF and RF/SQL knobs).
    Pot(usize, u8),
    /// A key down now and up `ms` guest milliseconds later: the 3D panel's
    /// short click, which the pointer gestures (crates/input) stretch to
    /// their floor so the firmware's key scan always sees it.
    Press { id: usize, ms: u32 },
    /// A touch at an LCD pixel, lifted `ms` guest milliseconds later.
    Tap { at: (i32, i32), ms: u32 },
    /// A tap at a guest time (--tap scripts), like `KeyAt`.
    TapAt { at: (i32, i32), at_ns: u64, ms: u32 },
    SetSpeed(Speed),
    Stop,
}

/// A radio's front panel as the worker drives it, so the one-CPU loop
/// here and the IC-7610's pair (crate::ic7610) take the window's input
/// through the same code rather than two copies of a match.
pub trait FrontPanel {
    fn key(&mut self, ns: u64, id: usize, down: bool);
    fn turn(&mut self, ns: u64, id: usize, n: i32);
    fn touch(&mut self, ns: u64, at: Option<(i32, i32)>);
    fn pot(&mut self, ns: u64, id: usize, value: u8);
    fn pot_value(&mut self, id: usize) -> Option<u8>;
    fn leds(&mut self) -> radio3d::leds::Leds;
    /// The radio is switched off and waiting for POWER: its main CPU has
    /// asked the RZ/A1's clock unit for software standby (STBCR1.STBY,
    /// `rza1::cpg::Cpg::software_standby`), which every radio here sets
    /// only in its power-off loop, just before the WFI that POWER's
    /// interrupt ends. Read from the hardware, not guessed from a dark
    /// screen: a screen is dark through every boot too. See `SwitchOn`.
    fn in_standby(&mut self) -> bool;
}

/// "Switch the radio on at start" (Settings::switch_on), as a person
/// would: POWER held once, on the guest clock, and only when the radio is
/// found in standby. The 7300, 9700 and 7610 come up switched off from a
/// new EEPROM, as new radios do (notes/emu-official-releases.md), and can
/// come up off from a kept one too; the 705 always switches itself on.
/// Holding POWER on a radio that is already on would switch it off, so
/// nothing is pressed unless the hardware says standby (`in_standby`), and
/// never twice: one attempt per Start, then this stands aside for good.
///
/// Stands aside, too, as soon as anyone else touches POWER - the window,
/// the body or a --press script - because two holds switch the radio on
/// and off again. (The app also leaves this off for a run whose script
/// presses POWER, so a script's timing never races this one.)
///
/// What was considered instead: a fixed press at a guest time, as the
/// scripts did (wrong for a radio that came up on, which it then switched
/// off); a dark screen after N seconds (every boot is dark for a while, and
/// how long depends on the release and the EEPROM); pre-setting the
/// 9700's "was on" EEPROM bit (`ic9700::pchost::power_on_settings`, which
/// the app still applies to a kept 9700 EEPROM; it is not a path a 7300
/// or 7610 has, and it is the radio's state written for it, not a key).
#[derive(Debug)]
pub struct SwitchOn {
    power: Option<usize>,
}

/// Where a run's `SwitchOn` has got to, in `Shared::switch_on`: the app
/// writes `WATCH` (or `OFF`) before the worker starts, the worker moves it
/// on, and the window says what happened.
pub mod switch_on {
    /// Not asked for, or gave up: someone else pressed POWER, or the radio
    /// was never in standby while watched (it came up on by itself).
    pub const OFF: u8 = 0;
    /// Asked for; watching for standby.
    pub const WATCH: u8 = 1;
    /// Found in standby, and POWER held for it.
    pub const PRESSED: u8 = 2;
}

impl SwitchOn {
    /// How long a POWER hold lasts: Icom's want about a second before they
    /// act (cli::Press); 1.5 s is what every script and test here held.
    pub const HOLD_NS: u64 = 1_500_000_000;
    /// How long to watch for standby before deciding the radio came up on.
    /// From blank each radio sets STBY within a few guest seconds of reset
    /// (the scripts pressed at 5 s); the window is wide so a slow kept-
    /// EEPROM path still counts, and closed so a radio switched off by CI-V
    /// minutes later is never switched back on.
    pub const WATCH_NS: u64 = 30_000_000_000;

    pub fn new(model: Model) -> Self {
        SwitchOn { power: model.tables().lookup(parts::fpctl::Kind::Key, "POWER") }
    }

    /// Every input on its way to the panel: POWER from anyone else ends the
    /// watch, so the two never add up to a radio switched off again.
    pub fn seen(&self, input: &Input, state: &AtomicU8) {
        let id = match *input {
            Input::Key(id, _) | Input::KeyAt { id, .. } | Input::Press { id, .. } => id,
            _ => return,
        };
        if Some(id) == self.power {
            let _ = state.compare_exchange(switch_on::WATCH, switch_on::OFF, Ordering::Relaxed, Ordering::Relaxed);
        }
    }

    /// Once per slice: POWER held if the radio is in standby now.
    pub fn check(&self, ns: u64, state: &AtomicU8, scheduled: &mut Scheduled, panel: &mut impl FrontPanel) {
        if state.load(Ordering::Relaxed) != switch_on::WATCH {
            return;
        }
        let Some(power) = self.power.filter(|_| ns < Self::WATCH_NS) else {
            state.store(switch_on::OFF, Ordering::Relaxed);
            return;
        };
        if panel.in_standby() {
            eprintln!("switching on: the radio is in standby at {:.1} guest s; POWER held", ns as f64 / 1e9);
            panel.key(ns, power, true);
            scheduled.keys.push(ns + Self::HOLD_NS, power, false);
            state.store(switch_on::PRESSED, Ordering::Relaxed);
        }
    }
}

/// The panel inputs that act later on the guest clock: scripted and
/// stretched key releases, and a tap's lift.
#[derive(Default)]
pub struct Scheduled {
    keys: Timeline,
    lift: Option<u64>,
    /// Scripted taps not yet due: where, when, and for how long.
    taps: Vec<((i32, i32), u64, u32)>,
}

impl Scheduled {
    /// Apply a panel input at guest time `ns`, or schedule it. Anything
    /// else (Stop, SetSpeed) is handed back for the loop to deal with.
    pub fn apply(&mut self, ns: u64, input: Input, panel: &mut impl FrontPanel) -> Option<Input> {
        match input {
            Input::Key(id, down) => panel.key(ns, id, down),
            Input::KeyAt { id, down, at_ns } => self.keys.push(at_ns, id, down),
            Input::Press { id, ms } => {
                panel.key(ns, id, true);
                self.keys.push(ns + ms as u64 * 1_000_000, id, false);
            }
            Input::Turn(id, n) => panel.turn(ns, id, n),
            Input::Touch(at) => {
                // A new touch takes over from a tap still waiting to lift.
                self.lift = None;
                panel.touch(ns, at);
            }
            Input::Tap { at, ms } => {
                panel.touch(ns, Some(at));
                self.lift = Some(ns + ms as u64 * 1_000_000);
            }
            Input::TapAt { at, at_ns, ms } => self.taps.push((at, at_ns, ms)),
            Input::Pot(id, value) => panel.pot(ns, id, value),
            other => return Some(other),
        }
        None
    }

    /// Whatever has come due by `ns`.
    pub fn due(&mut self, ns: u64, panel: &mut impl FrontPanel) {
        for (id, down) in self.keys.due(ns) {
            panel.key(ns, id, down);
        }
        if self.lift.is_some_and(|at| at <= ns) {
            self.lift = None;
            panel.touch(ns, None);
        }
        // Earliest first; one finger, so a tap that comes due takes over
        // from any still down, as the window's own taps do.
        self.taps.sort_by_key(|t| t.1);
        while self.taps.first().is_some_and(|t| t.1 <= ns) {
            let (at, _, ms) = self.taps.remove(0);
            panel.touch(ns, Some(at));
            self.lift = Some(ns + ms as u64 * 1_000_000);
        }
    }
}

/// What the radio shows of its panel, for the window to draw: pots where
/// the radio has them, and its lamps.
#[derive(Clone, Debug, Default)]
pub struct PanelState {
    pub pots: Vec<Option<u8>>,
    pub leds: radio3d::leds::Leds,
}

impl PanelState {
    pub fn read(panel: &mut impl FrontPanel, pots: usize) -> PanelState {
        PanelState { pots: (0..pots).map(|i| panel.pot_value(i)).collect(), leds: panel.leds() }
    }
}

/// Key changes waiting for their guest time (`Input::KeyAt`), in the
/// order they were sent, so a down and its up at the same instant stay a
/// press rather than a release that comes first.
#[derive(Default)]
pub struct Timeline(Vec<(u64, usize, bool)>);

impl Timeline {
    pub fn push(&mut self, at_ns: u64, id: usize, down: bool) {
        self.0.push((at_ns, id, down));
    }

    /// Every change due by `now_ns`, oldest first, removed.
    pub fn due(&mut self, now_ns: u64) -> Vec<(usize, bool)> {
        let mut out = Vec::new();
        self.0.retain(|&(at, id, down)| {
            let due = at <= now_ns;
            if due {
                out.push((at, id, down));
            }
            !due
        });
        out.sort_by_key(|c| c.0); // stable: send order breaks ties
        out.into_iter().map(|(_, id, down)| (id, down)).collect()
    }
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
    /// The official update being run, once it has been identified (and
    /// imported, the first time); `None` for a developer's flat flash.
    pub release: Mutex<Option<crate::firmware::Release>>,
    pub panel: Mutex<PanelState>,
    /// The window's CI-V and LAN transports (src/interfaces), set before
    /// the worker starts; none in tests and snapshot runs that want none.
    pub hub: Mutex<Option<Arc<crate::interfaces::Hub>>>,
    /// The Receiver panel's source (src/receiver), set before the worker
    /// starts, like `hub`; none in tests that want none.
    pub receiver: Mutex<Option<Arc<crate::receiver::Receiver>>>,
    /// The radio's speaker output as the worker drained it, the newest
    /// seconds, when Some: for a test (or a level check) to measure what
    /// the radio played without opening a sound device.
    pub speaker_tap: Mutex<Option<Vec<i16>>>,
    /// "Switch the radio on at start": `switch_on::WATCH` from the app
    /// before the worker starts if wanted, then where `SwitchOn` got to.
    pub switch_on: AtomicU8,
}

/// The PC's side of the radio's speaker for one run: the output device,
/// opened and closed as Mute and the Clock say, and the radio's PCM moved
/// to it once per slice. Shared by this loop and crate::ic7610's.
pub struct Speaker<O, F> {
    output: Option<O>,
    open: F,
    pcm: Box<[i16; 2048]>,
}

impl<O, F: Fn(Arc<Mutex<crate::audio_buffer::Buffer>>) -> Result<O, String>> Speaker<O, F> {
    pub fn new(open: F) -> Self {
        Speaker { output: None, open, pcm: Box::new([0; 2048]) }
    }

    /// Device work stays on this thread. A failed device is retried only
    /// after an explicit settings change, not once per guest slice.
    pub fn device(&mut self, shared: &Shared) {
        let (enabled, failed) = {
            let buffer = shared.audio.lock().unwrap();
            (buffer.enabled(), buffer.error.is_some())
        };
        if !enabled || failed {
            self.output = None;
        } else if self.output.is_none() {
            match (self.open)(shared.audio.clone()) {
                Ok(stream) => self.output = Some(stream),
                Err(error) => shared.audio.lock().unwrap().error = Some(format!("Speaker: {error}")),
            }
        }
    }

    /// Always drain the production Board's speaker ring, even muted or
    /// running Fastest; there must be no old PCM waiting on unmute.
    pub fn drain(&mut self, shared: &Shared, mut pull: impl FnMut(&mut [i16]) -> usize) {
        loop {
            let n = pull(&mut self.pcm[..]);
            if n == 0 {
                break;
            }
            shared.audio.lock().unwrap().push(&self.pcm[..n]);
            if let Some(tap) = shared.speaker_tap.lock().unwrap().as_mut() {
                tap.extend_from_slice(&self.pcm[..n]);
                let over = tap.len().saturating_sub(TAP_SAMPLES);
                tap.drain(..over);
            }
        }
    }
}

/// The newest speaker samples a tap keeps: ten seconds at 48 kHz.
const TAP_SAMPLES: usize = 480_000;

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
    // Importing an update decodes and writes ~25 MB the first time it is
    // seen, which is why it happens here and not on the UI thread.
    let result = crate::firmware::prepare(model, &flash_path, &crate::firmware::data_dir()).and_then(|prepared| {
        *shared.release.lock().unwrap() = prepared.release.clone();
        if model.is_dual() {
            crate::ic7610::run(prepared, initial_speed, input, &shared, &wake, open_output)
        } else {
            run_inner(model, prepared, initial_speed, input, &shared, &wake, open_output)
        }
    });
    if let Err(e) = result {
        *shared.error.lock().unwrap() = Some(e);
    }
    shared.running.store(false, Ordering::Relaxed);
    wake();
}

fn run_inner<O>(
    model: Model,
    prepared: crate::firmware::Prepared,
    speed: Speed,
    input: Receiver<Input>,
    shared: &Shared,
    wake: &impl Fn(),
    open_output: impl Fn(Arc<Mutex<crate::audio_buffer::Buffer>>) -> Result<O, String>,
) -> Result<(), String> {
    let kept = prepared.kept_eeprom(model)?;
    let mut radio = Loaded::open(model, &prepared.flash, kept.as_ref().map(|(_, e)| e.clone()))?;
    if let Some(release) = &prepared.release {
        radio.set_release_units(&release.units);
        if let Some(v) = release.wlan_versions {
            radio.set_wlan_versions(v);
        }
    }
    let mut keeper = kept.map(|(path, e)| crate::firmware::Keeper::new(path, e));
    // Whatever ends the run (Stop, a closed window, an engine error), the
    // settings the guest wrote are kept.
    let result = run_loop(model, &mut radio, speed, input, shared, wake, open_output, &mut keeper);
    if let Some(keeper) = &mut keeper {
        keeper.offer(radio.eeprom())?;
    }
    result
}

#[allow(clippy::too_many_arguments)]
fn run_loop<O>(
    model: Model,
    radio: &mut Loaded,
    mut speed: Speed,
    input: Receiver<Input>,
    shared: &Shared,
    wake: &impl Fn(),
    open_output: impl Fn(Arc<Mutex<crate::audio_buffer::Buffer>>) -> Result<O, String>,
    keeper: &mut Option<crate::firmware::Keeper>,
) -> Result<(), String> {
    // Field order in Loaded puts the Board before the memory it points
    // into, and `radio` outlives this function, so the engine closes
    // first on every exit, then the Board, then the buffers.
    // Safety: the engine is dropped before `radio` (reverse declaration
    // order), and `radio`'s memories are boxed slices that never move.
    let mut cpu = unsafe { new_engine(radio)? };

    let mut runner = Runner::new(speed.instruction_ns(model));
    radio.set_instruction_ns(runner.clock.ns, runner.clock.instruction_ns);
    shared.running.store(true, Ordering::Relaxed);
    let mut epoch = (Instant::now(), 0u64);
    let mut speaker = Speaker::new(open_output);
    let mut window = (Instant::now(), 0u64);
    let mut scheduled = Scheduled::default();
    let switch_on = SwitchOn::new(model);
    let hub = shared.hub.lock().unwrap().clone();
    if let Some(hub) = &hub {
        hub.begin_session();
    }
    let receiver = shared.receiver.lock().unwrap().clone();

    let mut lcd_last: Option<Instant> = None;
    loop {
        loop {
            let got = input.try_recv().map(|i| {
                switch_on.seen(&i, &shared.switch_on);
                scheduled.apply(runner.clock.ns, i, radio)
            });
            match got {
                Ok(None) => {}
                Ok(Some(Input::Stop)) | Err(TryRecvError::Disconnected) => return Ok(()),
                Ok(Some(Input::SetSpeed(s))) => {
                    speed = s;
                    shared.audio.lock().unwrap().set_speed(s);
                    epoch = (Instant::now(), runner.clock.ns);
                    runner.clock.instruction_ns = speed.instruction_ns(model);
                    radio.set_instruction_ns(runner.clock.ns, runner.clock.instruction_ns);
                }
                Ok(Some(_)) => {}
                Err(TryRecvError::Empty) => break,
            }
        }
        switch_on.check(runner.clock.ns, &shared.switch_on, &mut scheduled, radio);
        scheduled.due(runner.clock.ns, radio);

        speaker.device(shared);

        runner
            .step(&mut *cpu, radio, SLICE_NS)
            .map_err(|e| format!("engine: {e}"))?;
        // Once per slice, so the CPU loop never meets a lock per byte.
        if let Some(hub) = &hub {
            hub.service(radio, runner.clock.ns);
        }
        // After the hub: this slice's CI-V answers say where the radio is.
        if let Some(receiver) = &receiver {
            receiver.service(model, radio, hub.as_deref(), runner.clock.ns);
        }

        speaker.drain(shared, |out| radio.pcm(out));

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

        if lcd_last.is_none_or(|t| t.elapsed() >= LCD_EVERY) {
            lcd_last = Some(Instant::now());
            if let Some(frame) = radio.lcd_frame(ns).map_err(|e| format!("LCD: {e}"))? {
                *shared.pixels.lock().unwrap() = Some(frame);
            }
        }
        *shared.panel.lock().unwrap() = PanelState::read(radio, model.tables().pots.len());
        wake();
        if let Some(keeper) = keeper.as_mut().filter(|k| k.due()) {
            keeper.offer(radio.eeprom())?;
        }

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

#[cfg(test)]
mod tests {
    use super::{FrontPanel, Input, Scheduled, SwitchOn, Timeline, switch_on};

    /// Every call the scheduler makes, in order, with its guest time, and
    /// whether the radio says it is in standby.
    #[derive(Default)]
    struct Log(Vec<String>, bool);
    impl FrontPanel for Log {
        fn key(&mut self, ns: u64, id: usize, down: bool) {
            self.0.push(format!("{ns} key {id} {down}"));
        }
        fn turn(&mut self, ns: u64, id: usize, n: i32) {
            self.0.push(format!("{ns} turn {id} {n}"));
        }
        fn touch(&mut self, ns: u64, at: Option<(i32, i32)>) {
            self.0.push(format!("{ns} touch {at:?}"));
        }
        fn pot(&mut self, ns: u64, id: usize, value: u8) {
            self.0.push(format!("{ns} pot {id} {value}"));
        }
        fn pot_value(&mut self, _: usize) -> Option<u8> {
            None
        }
        fn leds(&mut self) -> radio3d::leds::Leds {
            radio3d::leds::Leds::UNKNOWN
        }
        fn in_standby(&mut self) -> bool {
            self.1
        }
    }

    #[test]
    fn a_click_and_a_tap_are_held_for_their_guest_time() {
        let (mut s, mut p) = (Scheduled::default(), Log::default());
        assert!(s.apply(1_000_000, Input::Press { id: 4, ms: 150 }, &mut p).is_none());
        assert!(s.apply(1_000_000, Input::Tap { at: (10, 20), ms: 150 }, &mut p).is_none());
        s.due(150_000_000, &mut p);
        assert_eq!(p.0, ["1000000 key 4 true", "1000000 touch Some((10, 20))"], "nothing lets go early");
        s.due(151_000_000, &mut p);
        assert_eq!(p.0[2..], ["151000000 key 4 false", "151000000 touch None"]);
        // A finger put down again before an earlier tap lifts is not
        // lifted by that tap's timer.
        s.apply(200_000_000, Input::Tap { at: (1, 2), ms: 150 }, &mut p);
        s.apply(210_000_000, Input::Touch(Some((3, 4))), &mut p);
        s.due(400_000_000, &mut p);
        assert_eq!(p.0.last().unwrap(), "210000000 touch Some((3, 4))");
        // Pots reach the panel; Stop is the loop's, not the panel's.
        s.apply(5, Input::Pot(1, 200), &mut p);
        assert_eq!(p.0.last().unwrap(), "5 pot 1 200");
        assert!(matches!(s.apply(5, Input::Stop, &mut p), Some(Input::Stop)));
    }

    /// POWER held once, for its whole hold, and only when the radio says
    /// standby; never a second time in the same run.
    #[test]
    fn a_radio_found_in_standby_gets_one_power_hold() {
        use std::sync::atomic::{AtomicU8, Ordering};
        let model = crate::radio::Model::Ic7300;
        let power = crate::cli::press_key(model.tables(), "POWER").unwrap();
        let (on, state) = (SwitchOn::new(model), AtomicU8::new(switch_on::WATCH));
        let (mut s, mut p) = (Scheduled::default(), Log::default());
        on.check(1_000_000_000, &state, &mut s, &mut p);
        assert!(p.0.is_empty(), "booting, not in standby: nothing pressed");
        p.1 = true;
        on.check(3_000_000_000, &state, &mut s, &mut p);
        assert_eq!(state.load(Ordering::Relaxed), switch_on::PRESSED);
        s.due(4_400_000_000, &mut p);
        assert_eq!(p.0, [format!("3000000000 key {power} true")], "held");
        s.due(4_500_000_000, &mut p);
        assert_eq!(p.0[1..], [format!("4500000000 key {power} false")]);
        // Still in standby (it is a while switching on): no second hold.
        on.check(5_000_000_000, &state, &mut s, &mut p);
        s.due(u64::MAX, &mut p);
        assert_eq!(p.0.len(), 2);
    }

    /// A radio that came up on is never touched, even if it goes to
    /// standby later (switched off by CI-V, say); nor is one whose POWER
    /// someone else pressed first; nor one nobody asked to switch on.
    #[test]
    fn power_is_left_alone_unless_standby_comes_first_and_alone() {
        use std::sync::atomic::{AtomicU8, Ordering};
        let model = crate::radio::Model::Ic9700;
        let power = crate::cli::press_key(model.tables(), "POWER").unwrap();
        let on = SwitchOn::new(model);
        let (mut s, mut p) = (Scheduled::default(), Log::default());

        let came_up_on = AtomicU8::new(switch_on::WATCH);
        on.check(SwitchOn::WATCH_NS - 1, &came_up_on, &mut s, &mut p);
        p.1 = true;
        on.check(SwitchOn::WATCH_NS, &came_up_on, &mut s, &mut p);
        on.check(SwitchOn::WATCH_NS + 60_000_000_000, &came_up_on, &mut s, &mut p);
        assert_eq!(came_up_on.load(Ordering::Relaxed), switch_on::OFF);

        let pressed_by_hand = AtomicU8::new(switch_on::WATCH);
        let other = (0..model.tables().keys.len()).find(|&k| k != power).unwrap();
        on.seen(&Input::Key(other, true), &pressed_by_hand);
        assert_eq!(pressed_by_hand.load(Ordering::Relaxed), switch_on::WATCH, "only POWER counts");
        on.seen(&Input::KeyAt { id: power, down: true, at_ns: 5_000_000_000 }, &pressed_by_hand);
        on.check(2_000_000_000, &pressed_by_hand, &mut s, &mut p);
        assert_eq!(pressed_by_hand.load(Ordering::Relaxed), switch_on::OFF);

        let not_asked = AtomicU8::new(switch_on::OFF);
        on.check(2_000_000_000, &not_asked, &mut s, &mut p);
        s.due(u64::MAX, &mut p);
        assert!(p.0.is_empty(), "{:?}", p.0);
    }

    #[test]
    fn scripted_taps_come_due_on_the_guest_clock_and_lift_after_their_hold() {
        let (mut s, mut p) = (Scheduled::default(), Log::default());
        s.apply(0, Input::TapAt { at: (5, 6), at_ns: 3_000_000_000, ms: 150 }, &mut p);
        s.apply(0, Input::TapAt { at: (1, 2), at_ns: 2_000_000_000, ms: 150 }, &mut p);
        s.due(1_999_999_999, &mut p);
        assert!(p.0.is_empty(), "nothing before its time");
        s.due(2_000_000_000, &mut p);
        s.due(2_149_999_999, &mut p);
        assert_eq!(p.0, ["2000000000 touch Some((1, 2))"], "the earlier one first, still down");
        s.due(2_150_000_000, &mut p);
        s.due(3_200_000_000, &mut p);
        s.due(u64::MAX, &mut p);
        assert_eq!(
            p.0[1..],
            ["2150000000 touch None", "3200000000 touch Some((5, 6))", &format!("{} touch None", u64::MAX)]
        );
    }

    #[test]
    fn scripted_keys_come_due_on_the_guest_clock_in_order() {
        let mut t = Timeline::default();
        t.push(20_000_000_000, 29, true);
        t.push(21_500_000_000, 29, false);
        t.push(5_000_000_000, 3, true);
        t.push(5_000_000_000, 3, false);
        assert!(t.due(4_999_999_999).is_empty());
        assert_eq!(t.due(5_000_000_000), [(3, true), (3, false)], "a tie keeps send order");
        assert_eq!(t.due(20_016_000_000), [(29, true)]);
        assert!(t.due(21_000_000_000).is_empty(), "held for its whole guest time");
        assert_eq!(t.due(u64::MAX), [(29, false)]);
        assert!(t.due(u64::MAX).is_empty());
    }
}
