//! The IC-7610: two Cortex-A9s (Main and SUB/display) sharing one CS2
//! mailbox, cooperatively stepped. Every other radio in this app is one
//! CPU on one Board, driven by `worker.rs`'s single `armhost::Runner`; the
//! 7610 needs two of each, so it gets its own small run loop here rather
//! than forcing `radio::Loaded` to pretend it has one engine. `radio::Model
//! ::is_dual` is how the worker tells the two paths apart.
//!
//! Firmware input: the user supplies, beside the Main flash they pick in
//! the window, `sub-program.bin` (SUB's own application image, loaded
//! straight into its RAM - it has no SPI flash of its own in this
//! harness), `sub-flash.bin` (SUB's flash-bus resources, graphics assets
//! and the like, up to 16 MiB), `eeprom.img` (Main's 16 KiB EEPROM),
//! `front-panel.bin` (the private Front CPU profile; see
//! apps/emulator/README.md for where that comes from) and an optional
//! `addresses.cfg` (text, `key=0xHEX` lines). SUB's load and vector-base
//! addresses need no such file: `ic7610::pchost`'s doc comment explains
//! why they are public structure, not firmware. Its *entry point* used to
//! be this release's own fact, required in `addresses.cfg` as
//! `sub-entry=0xHEX` - `sub_entry_from_vector_table` now reads it straight
//! out of `sub-program.bin`'s own reset vector instead (plain ARMv7-A
//! decoding, not a firmware-specific constant), so `addresses.cfg` need
//! not exist at all unless that decode fails for a given image or the
//! value should be overridden. The same file may optionally carry
//! `main-idle=0xHEX` and/or `sub-idle=0xHEX`: the guest program-counter
//! each CPU idles at, used only to let a parked CPU skip wall-clock time
//! rather than spin a wait loop. Without either, that CPU simply never
//! parks, which costs Fastest-clock speed and nothing else.
use armhost::{Engine, Machine, Runner, armv7a::Armv7a};
use ic7610::pchost;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::mpsc::{Receiver, TryRecvError};
use std::time::{Duration, Instant};

use crate::pace::{self, Speed};
use crate::worker::{Input, Shared};

fn read(path: &Path) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))
}

/// SUB's reset vector, decoded as plain ARMv7-A - not a firmware fact.
/// `pchost::SUB_VBAR == SUB_LOAD`, so `image`'s own first word (vector
/// table slot 0, Reset) is one of the two forms every Cortex-A startup
/// file uses: a relative branch (`B`/`BL`, encoding class `101`), or
/// `LDR PC, [PC, #imm12]` pointing at a literal pool slot holding the
/// absolute address (encoding class `01`, Rn=Rd=15, L=1, B=0 - the
/// classic GCC/armcc vector-table idiom of eight identical `ldr pc,
/// [pc, #0x18]` entries followed by eight literal addresses, confirmed
/// against this radio's own private SUB image: it decodes to exactly
/// the `sub-entry` this release's `addresses.cfg` already carried).
/// `None` if the first word is neither (so the caller falls back to
/// requiring `addresses.cfg`'s `sub-entry`).
fn sub_entry_from_vector_table(image: &[u8], vbar: u32) -> Option<u32> {
    let word = u32::from_le_bytes(image.get(0..4)?.try_into().ok()?);
    // ARM's PC reads as the instruction's own address + 8 (the pipeline
    // fetch/decode stages ahead of execute), for both forms below.
    let pc = vbar.wrapping_add(8);
    if (word >> 25) & 0b111 == 0b101 {
        // B/BL: sign-extend the 24-bit word offset, then scale to bytes.
        let imm24 = word & 0x00ff_ffff;
        let signed = ((imm24 << 8) as i32) >> 8;
        return Some(pc.wrapping_add((signed * 4) as u32));
    }
    let is_ldr_pc_imm =
        (word >> 26) & 0b11 == 0b01 && (word >> 25) & 1 == 0 && (word >> 16) & 0xf == 15
            && (word >> 12) & 0xf == 15 && (word >> 20) & 1 == 1 && (word >> 22) & 1 == 0;
    if is_ldr_pc_imm {
        let imm12 = word & 0xfff;
        let up = (word >> 23) & 1 == 1;
        let addr = if up { pc.wrapping_add(imm12) } else { pc.wrapping_sub(imm12) };
        let at = addr.wrapping_sub(vbar) as usize;
        return Some(u32::from_le_bytes(image.get(at..at + 4)?.try_into().ok()?));
    }
    None
}

/// `addresses.cfg` beside the flash: `key=0xHEX` lines, all optional
/// (`sub-entry` only when `sub_entry_from_vector_table` cannot derive
/// it). Anything else in the file (blank lines, a comment starting `#`)
/// is ignored. A missing file is the same as an empty one - every key
/// it could carry has another source or a documented default.
fn addresses(flash_path: &Path) -> Result<std::collections::HashMap<String, u32>, String> {
    let path = flash_path.with_file_name("addresses.cfg");
    let text = match std::fs::read_to_string(&path) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => String::new(),
        Err(e) => return Err(format!("{}: {e}", path.display())),
    };
    let mut out = std::collections::HashMap::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let (key, v) = line
            .split_once('=')
            .ok_or_else(|| format!("{}: expected key=0xHEX, got {line:?}", path.display()))?;
        let v = u32::from_str_radix(v.trim().trim_start_matches("0x"), 16)
            .map_err(|e| format!("{}: {key}: {e}", path.display()))?;
        out.insert(key.trim().to_string(), v);
    }
    Ok(out)
}

/// Everything beside the Main flash this radio needs that the other three
/// don't: SUB's own program and resources, Main's EEPROM, the Front CPU
/// profile, SUB's release-specific entry point, and the optional idle
/// addresses.
#[derive(Debug)]
pub struct Config {
    pub sub_program: Vec<u8>,
    pub sub_flash: Vec<u8>,
    pub eeprom: Vec<u8>,
    pub front_profile: Vec<u8>,
    pub sub_entry: u32,
    pub main_idle: Option<u32>,
    pub sub_idle: Option<u32>,
}
impl Config {
    pub fn open(flash_path: &Path) -> Result<Self, String> {
        let sub_program = read(&flash_path.with_file_name("sub-program.bin"))?;
        if sub_program.len() > pchost::RAM.1 {
            return Err("sub-program.bin is larger than SUB's RAM".into());
        }
        let sub_flash = read(&flash_path.with_file_name("sub-flash.bin"))?;
        if sub_flash.len() > pchost::FLASH.1 {
            return Err("sub-flash.bin is larger than the 16 MiB flash-bus window".into());
        }
        let eeprom = read(&flash_path.with_file_name("eeprom.img"))?;
        if eeprom.len() != pchost::EEPROM_BYTES {
            return Err(format!(
                "eeprom.img: expected a {} KiB physical EEPROM image",
                pchost::EEPROM_BYTES >> 10
            ));
        }
        let front_profile = read(&flash_path.with_file_name("front-panel.bin"))?;
        if front_profile.len() != pchost::FRONT_PROFILE_BYTES {
            return Err(format!(
                "front-panel.bin: expected the {}-byte Front CPU profile",
                pchost::FRONT_PROFILE_BYTES
            ));
        }
        let addresses = addresses(flash_path)?;
        // Prefer addresses.cfg's own sub-entry when present (an escape
        // hatch for a SUB image whose vector table this decode cannot
        // read, or that the user wants to override); otherwise derive it
        // from the image itself, and only fall back to requiring the
        // file when neither source has it.
        let sub_entry = match addresses.get("sub-entry").copied() {
            Some(v) => v,
            None => sub_entry_from_vector_table(&sub_program, pchost::SUB_VBAR).ok_or_else(|| {
                format!(
                    "{}: missing sub-entry=0xHEX, and sub-program.bin's first word is not a \
                     recognised ARM reset vector (B/BL or LDR PC,[PC,#imm]) to derive it from; \
                     see apps/emulator/README.md",
                    flash_path.with_file_name("addresses.cfg").display()
                )
            })?,
        };
        Ok(Self {
            sub_program,
            sub_flash,
            eeprom,
            front_profile,
            sub_entry,
            main_idle: addresses.get("main-idle").copied(),
            sub_idle: addresses.get("sub-idle").copied(),
        })
    }
}

/// One CPU's Board plus the backing memory `pchost::Host` only borrows a
/// pointer into. `cs2` is shared with the peer `Side`; everything else is
/// this side's own.
struct Side {
    host: pchost::Host,
    ram: Box<[u8]>,
    flash: Box<[u8]>,
    ext: Box<[u8]>,
    high: Box<[u8]>,
    /// Not owned here (the caller's `cs2` allocation outlives both `Side`s);
    /// kept only so `map` can give the engine the same fast direct access
    /// to it that `radios/ic7610/examples/paired/mod.rs`'s `cpu.map(CS2...)`
    /// does, rather than routing every mailbox byte through `Board::read`/
    /// `write`'s slower MMIO dispatch.
    cs2: *mut u8,
}
impl Side {
    fn new(
        display: bool,
        flash_image: &[u8],
        ram_image: Option<(u32, &[u8])>,
        eeprom: &[u8],
        front_profile: Option<&[u8]>,
        cs2: *mut u8,
    ) -> Result<Self, String> {
        let mut ram = vec![0u8; pchost::RAM.1].into_boxed_slice();
        if let Some((addr, data)) = ram_image {
            let off = addr.checked_sub(pchost::RAM.0).ok_or("SUB program outside RAM")? as usize;
            ram.get_mut(off..off + data.len())
                .ok_or("SUB program outside RAM")?
                .copy_from_slice(data);
        }
        let mut flash = vec![0xffu8; pchost::FLASH.1].into_boxed_slice();
        flash[..flash_image.len()].copy_from_slice(flash_image);
        let mut ext = vec![0u8; pchost::EXT.1].into_boxed_slice();
        let mut high = vec![0u8; pchost::HIGH.1].into_boxed_slice();
        let host = pchost::new_host(
            ram.as_mut_ptr(),
            flash.as_mut_ptr(),
            ext.as_mut_ptr(),
            cs2,
            high.as_mut_ptr(),
            display,
            eeprom,
            front_profile,
        );
        Ok(Self { host, ram, flash, ext, high, cs2 })
    }
    /// # Safety
    /// Every pointer stays valid for as long as `self` lives; the caller
    /// keeps `self` alive and drops the engine mapped over it first.
    unsafe fn map(&mut self, cpu: &mut Armv7a) {
        unsafe {
            cpu.map_memory(pchost::RAM.0, self.ram.as_mut_ptr(), self.ram.len());
            cpu.map_memory(pchost::FLASH.0, self.flash.as_mut_ptr(), self.flash.len());
            cpu.map_memory(pchost::EXT.0, self.ext.as_mut_ptr(), self.ext.len());
            cpu.map_memory(pchost::HIGH.0, self.high.as_mut_ptr(), self.high.len());
            cpu.map_memory(pchost::CS2.0, self.cs2, pchost::CS2.1);
        }
    }
}
impl Machine for Side {
    fn read(&mut self, now_ns: u64, addr: u32, size: u8) -> u32 {
        pchost::read(&mut self.host, now_ns, addr, size)
    }
    fn write(&mut self, now_ns: u64, addr: u32, size: u8, value: u32) {
        pchost::write(&mut self.host, now_ns, addr, size, value)
    }
    fn tick(&mut self, now_ns: u64) {
        pchost::tick(&mut self.host, now_ns);
    }
    fn irq_line(&self) -> bool {
        pchost::irq(&self.host)
    }
    fn next_event_ns(&self) -> u64 {
        pchost::next_event_ns(&self.host)
    }
    // `Machine::fault`'s default (never fatal) is left in place: this
    // radio's own pc_run harness does not stop on an unmodelled register
    // either (ic7610::pchost::fault's doc comment has the reasoning), so
    // this bridge does not report one through the path `armhost::Runner`
    // treats as a hard stop. `Loaded::lcd_frame` is where a transient
    // unmodelled access would actually be visible (a wrong or missing
    // frame), not a crash.
}

/// Both CPUs, their engines and the one CS2 allocation they share. Field
/// order is drop order: engines before the `Side`s they point into, the
/// shared `cs2` buffer outliving both.
pub struct Loaded {
    main_cpu: Armv7a,
    sub_cpu: Armv7a,
    main: Side,
    sub: Side,
    _cs2: Box<[u8]>,
}
impl Loaded {
    pub fn open(flash_path: &Path, config: &Config) -> Result<Self, String> {
        let flash = read(flash_path)?;
        if flash.len() != ic7610::pchost::FLASH.1 {
            return Err(format!(
                "{}: the IC-7610 needs a {} MiB flat Main flash, this is {} bytes",
                flash_path.display(),
                ic7610::pchost::FLASH.1 >> 20,
                flash.len()
            ));
        }
        let mut cs2 = vec![0u8; pchost::CS2.1].into_boxed_slice();
        let mut main = Side::new(false, &flash, None, &config.eeprom, Some(&config.front_profile), cs2.as_mut_ptr())?;
        let mut sub = Side::new(
            true,
            &config.sub_flash,
            Some((pchost::SUB_LOAD, &config.sub_program)),
            &[],
            None,
            cs2.as_mut_ptr(),
        )?;
        let mut main_cpu = Armv7a::new();
        main_cpu.set_cpsr(pchost::RESET_CPSR);
        main_cpu.cpu.cp15.vbar = 0;
        main_cpu.set_pc(pchost::MAIN_RESET_PC);
        unsafe { main.map(&mut main_cpu) };

        let mut sub_cpu = Armv7a::new();
        sub_cpu.set_cpsr(pchost::RESET_CPSR);
        sub_cpu.cpu.cp15.vbar = pchost::SUB_VBAR;
        sub_cpu.set_pc(config.sub_entry);
        sub_cpu.cpu.r[13] = pchost::SUB_SP;
        unsafe { sub.map(&mut sub_cpu) };

        Ok(Self { main_cpu, sub_cpu, main, sub, _cs2: cs2 })
    }
    pub fn lcd_frame(&mut self) -> Option<Vec<u8>> {
        let pixels = pchost::composite(&mut self.sub.host)?;
        Some(crate::lcd::rgb565_opaque_to_rgba(&pixels, (pchost::LCD_WIDTH, pchost::LCD_HEIGHT)))
    }
    pub fn panel_key(&mut self, ns: u64, id: usize, down: bool) {
        pchost::panel_key(&mut self.main.host, ns, id, down);
    }
    pub fn panel_turn(&mut self, ns: u64, id: usize, n: i32) {
        pchost::panel_turn(&mut self.main.host, ns, id, n);
    }
    pub fn panel_touch(&mut self, ns: u64, at: Option<(i32, i32)>) {
        pchost::panel_touch(&mut self.main.host, ns, at);
    }
}

/// Both parked CPUs may advance only to the earliest device/input
/// deadline; otherwise they run the whole quantum, as a single engine's
/// `Runner::step` would. Ported from `radios/ic7610/examples/paired/
/// mod.rs`'s `advance`, which has its own copy of this and its test - the
/// policy is simple and self-contained enough not to be worth sharing a
/// crate for, and keeping it here means `crates/armhost` stays untouched.
fn advance(ns: u64, quantum: u64, clocks: [u64; 2], parked: [bool; 2], deadlines: &[u64], end: u64) -> u64 {
    let ran_until = clocks.into_iter().max().unwrap().max(ns.saturating_add(quantum));
    if parked.into_iter().all(|p| p) {
        ran_until.max(deadlines.iter().copied().min().unwrap_or(end).min(end))
    } else {
        ran_until
    }
    .min(end)
}

/// Mirrors `worker::run_inner`'s loop, for two engines instead of one. No
/// audio: neither CPU's Board has a speaker sink wired up for this radio
/// yet, so it stays silent like the 7300 and 9700.
pub fn run(
    flash_path: PathBuf,
    mut speed: Speed,
    input: Receiver<Input>,
    shared: &Shared,
    wake: &impl Fn(),
) -> Result<(), String> {
    let config = Config::open(&flash_path)?;
    let mut instruction_ns = speed.instruction_ns(crate::radio::Model::Ic7610);
    let mut loaded = Loaded::open(&flash_path, &config)?;
    let mut main_runner = Runner::new(instruction_ns);
    let mut sub_runner = Runner::new(instruction_ns);
    shared.running.store(true, Ordering::Relaxed);
    let mut epoch = (Instant::now(), 0u64);
    let mut window = (Instant::now(), 0u64);
    // Guest instruction_ns is shared by both CPUs; SLICE_NS mirrors
    // worker::SLICE_NS exactly so the status line's wall-clock RTF window
    // behaves the same way for every radio. It is only the cadence at
    // which this loop drains input, refreshes the shared pixel buffer and
    // reports RTF - it is not the interleave step between Main and SUB
    // below (see STEP_QUANTUM_NS).
    const SLICE_NS: u64 = 16_000_000;
    // The actual per-CPU step_cooperative quantum: how far ahead of the
    // other CPU either one is allowed to run before they both get a
    // chance to react to what the other just did through CS2. Matches
    // `radios/ic7610/examples/pc_run.rs`'s own default `--quantum-ns`
    // (and that harness's `pc_run` rejects anything over 1_000_000 as
    // invalid). Using SLICE_NS (16 ms, ~8,000,000 instructions at the
    // qualified 2 ns clock) here instead - as an earlier version of this
    // loop did - let Main or SUB run an entire slice unanswered: the
    // display handoff never got a chance to run the same disciplined
    // back-and-forth pc_run (and this radio's own firmware) depend on,
    // so SUB painted once early and then never completed another
    // handshake, leaving the splash/first frame on screen forever. Kept
    // separate from SLICE_NS rather than shrinking SLICE_NS itself,
    // since SLICE_NS's cadence is shared with every other radio's worker
    // loop and unrelated to this one's two-CPU handshake.
    const STEP_QUANTUM_NS: u64 = 4_000;
    let mut ns = 0u64;

    loop {
        loop {
            match input.try_recv() {
                Ok(Input::Stop) | Err(TryRecvError::Disconnected) => return Ok(()),
                Ok(Input::Key(id, down)) => loaded.panel_key(ns, id, down),
                Ok(Input::Turn(id, n)) => loaded.panel_turn(ns, id, n),
                Ok(Input::Touch(at)) => loaded.panel_touch(ns, at),
                Ok(Input::SetSpeed(s)) => {
                    speed = s;
                    epoch = (Instant::now(), ns);
                    instruction_ns = speed.instruction_ns(crate::radio::Model::Ic7610);
                    main_runner.clock.instruction_ns = instruction_ns;
                    sub_runner.clock.instruction_ns = instruction_ns;
                }
                Err(TryRecvError::Empty) => break,
            }
        }

        let target = ns + SLICE_NS;
        while ns < target {
            let quantum = STEP_QUANTUM_NS.min(target - ns);
            // As `radios/ic7610/examples/paired/mod.rs`'s `Peer::step`
            // does: fire this CPU's due board events at the shared time
            // before stepping it, and pull its own clock forward to that
            // time first - it may have been parked behind while its peer
            // ran, and `advance` can jump `ns` straight to a deadline.
            loaded.main.tick(ns);
            main_runner.clock.ns = main_runner.clock.ns.max(ns);
            let (_, main_waiting) = main_runner
                .step_cooperative(&mut loaded.main_cpu, &mut loaded.main, quantum)
                .map_err(|e| format!("Main: {e}"))?;
            let main_parked =
                main_waiting && loaded.main_cpu.pc() == config.main_idle.unwrap_or(u32::MAX);

            loaded.sub.tick(ns);
            sub_runner.clock.ns = sub_runner.clock.ns.max(ns);
            let (_, sub_waiting) = sub_runner
                .step_cooperative(&mut loaded.sub_cpu, &mut loaded.sub, quantum)
                .map_err(|e| format!("SUB: {e}"))?;
            let sub_parked =
                sub_waiting && loaded.sub_cpu.pc() == config.sub_idle.unwrap_or(u32::MAX);

            ns = advance(
                ns,
                quantum,
                [main_runner.clock.ns, sub_runner.clock.ns],
                [main_parked, sub_parked],
                &[loaded.main.next_event_ns(), loaded.sub.next_event_ns()],
                target,
            );
        }

        shared.guest_ns.store(ns, Ordering::Relaxed);
        if window.0.elapsed() >= Duration::from_secs(2) {
            let wall = window.0.elapsed().as_secs_f64();
            let rtf = (ns - window.1) as f64 / 1e9 / wall;
            shared.rtf_millis.store((rtf * 1000.0) as u64, Ordering::Relaxed);
            window = (Instant::now(), ns);
        }
        if let Some(frame) = loaded.lcd_frame() {
            *shared.pixels.lock().unwrap() = Some(frame);
        }
        wake();

        if speed.paced() {
            std::thread::sleep(
                pace::sleep_for(ns - epoch.1, epoch.0.elapsed().as_nanos() as u64)
                    .min(Duration::from_millis(16)),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_two_parked_cpus_skip_to_the_earliest_deadline() {
        assert_eq!(advance(10, 4, [14, 12], [true, false], &[100, 80], 200), 14);
        assert_eq!(advance(10, 4, [14, 12], [true, true], &[100, 80], 200), 80);
        assert_eq!(advance(10, 4, [14, 12], [true, true], &[100, 80, 30], 200), 30);
        assert_eq!(advance(10, 4, [14, 12], [true, true], &[100, 80], 20), 20);
    }

    /// A synthetic screen, set up directly on SUB's Board the way its
    /// firmware would (VDC5's GR2 plane in SUB's own RAM): proves
    /// `Loaded::lcd_frame` reaches the composited picture through
    /// `pchost::composite` with no firmware involved. Flash, EEPROM and
    /// the Front profile are all zero/empty; Main never runs.
    #[test]
    fn decodes_a_synthetic_framebuffer_through_subs_board() {
        std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(|| {
                let mut cs2 = vec![0u8; pchost::CS2.1].into_boxed_slice();
                let mut sub = Side::new(true, &[], None, &[], None, cs2.as_mut_ptr()).unwrap();
                let (w, h) = (pchost::LCD_WIDTH, pchost::LCD_HEIGHT);
                let base = pchost::RAM.0 + 0x10_0000;
                let fb = &mut sub.ram[0x10_0000..][..w * h * 2];
                for y in 0..h {
                    for x in 0..w {
                        let px: u16 = if y == 0 { 0x07e0 } else if x < w / 2 { 0xf800 } else { 0x001f };
                        fb[(y * w + x) * 2..][..2].copy_from_slice(&px.to_le_bytes());
                    }
                }
                // GR2, set up the way `crates/rza1/src/vdc5_7610.rs`'s own
                // `scanout_describes_the_ic7300_ui_plane` test and
                // `crates/gfx3d/src/compose_7610.rs`'s `plane` helper do:
                // the 7610's VDC5 variant has no module-stop bit to clear
                // first, its channel is always live.
                let gr2 = rza1::map::VDC50_BASE + rza1::vdc5::PLANES[2];
                for (r, v) in [
                    (0x04, 1u32),                                     // FLM_RD: read on
                    (0x0c, base),                                     // FLM2: address
                    (0x10, ((w * 2) as u32) << 16),                   // FLM3: stride
                    (0x18, (h as u32 - 1) << 16),                     // FLM5: lines
                    (0x1c, ((w as u32 - 1) << 16) | (6 << 10)),       // FLM6: RGB565, width, swap
                    (0x20, 3),                                        // AB1: DISP_SEL = Blend (shown)
                ] {
                    pchost::write(&mut sub.host, 0, gr2 + r, 4, v);
                }
                assert_eq!(pchost::fault(&sub.host), 0, "SUB's Board refused a VDC5 write");
                let pixels = pchost::composite(&mut sub.host).expect("GR2 is enabled");
                let screen = crate::lcd::rgb565_opaque_to_rgba(&pixels, (w, h));
                assert_eq!(screen.len(), w * h * 4);
                let at = |x: usize, y: usize| &screen[(y * w + x) * 4..][..4];
                assert_eq!(at(0, 0), [0, 255, 0, 255], "top row");
                assert_eq!(at(w - 1, 0), [0, 255, 0, 255], "top row end");
                assert_eq!(at(3, 100), [255, 0, 0, 255], "left half");
                assert_eq!(at(w / 2, h - 1), [0, 0, 255, 255], "right half");
            })
            .unwrap()
            .join()
            .unwrap();
    }

    /// Companion files beside the flash are all required, and refused by
    /// name, before any Board is built; no firmware is involved.
    #[test]
    fn refuses_missing_companions_with_a_useful_message() {
        let dir = std::env::temp_dir().join(format!("ohs-ic7610-cfg-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let flash = dir.join("flash.bin");
        std::fs::write(&flash, vec![0u8; pchost::FLASH.1]).unwrap();
        assert!(Config::open(&flash).unwrap_err().contains("sub-program.bin"));
        std::fs::write(dir.join("sub-program.bin"), vec![0u8; 16]).unwrap();
        assert!(Config::open(&flash).unwrap_err().contains("sub-flash.bin"));
        std::fs::write(dir.join("sub-flash.bin"), vec![0u8; 16]).unwrap();
        assert!(Config::open(&flash).unwrap_err().contains("eeprom.img"));
        std::fs::write(dir.join("eeprom.img"), vec![0u8; 100]).unwrap();
        assert!(Config::open(&flash).unwrap_err().contains("16 KiB"));
        std::fs::write(dir.join("eeprom.img"), vec![0u8; pchost::EEPROM_BYTES]).unwrap();
        assert!(Config::open(&flash).unwrap_err().contains("front-panel.bin"));
        std::fs::write(dir.join("front-panel.bin"), vec![0u8; pchost::FRONT_PROFILE_BYTES]).unwrap();
        let err = Config::open(&flash).unwrap_err();
        assert!(err.contains("addresses.cfg"), "{err}");
        std::fs::write(dir.join("addresses.cfg"), "main-idle=0x20001000\n").unwrap();
        let err = Config::open(&flash).unwrap_err();
        assert!(err.contains("sub-entry"), "{err}");
        std::fs::write(dir.join("addresses.cfg"), "sub-entry=0x20005040\n").unwrap();
        let config = Config::open(&flash).unwrap();
        assert_eq!(config.sub_entry, 0x2000_5040);
        assert_eq!(config.main_idle, None);
        std::fs::write(
            dir.join("addresses.cfg"),
            "sub-entry=0x20005040\nmain-idle=0x20001000\nsub-idle=0x20002000\n",
        )
        .unwrap();
        let config = Config::open(&flash).unwrap();
        assert_eq!(config.main_idle, Some(0x2000_1000));
        assert_eq!(config.sub_idle, Some(0x2000_2000));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// `B`/`BL` and `LDR PC, [PC, #imm]` are the two forms every Cortex-A
    /// startup file's reset vector takes; both are plain ARMv7-A, not a
    /// fact about any particular firmware, so this checks the decoder
    /// against hand-built bytes rather than needing real firmware. The
    /// `LDR PC` case's constant matches this radio's own private SUB
    /// image exactly (confirmed separately against ICOM7610_FLASH).
    #[test]
    fn reads_the_reset_vector_in_both_forms_an_arm_startup_file_uses() {
        // `b 0x20005040` from vbar=0x20005000: ARM encodes a branch as
        // the signed word offset from (this instruction's address + 8).
        let offset_words = (0x2000_5040i64 - (0x2000_5000i64 + 8)) / 4;
        let b = 0xea00_0000u32 | (offset_words as u32 & 0x00ff_ffff);
        assert_eq!(
            sub_entry_from_vector_table(&b.to_le_bytes(), 0x2000_5000),
            Some(0x2000_5040)
        );
        // `ldr pc, [pc, #0x18]` followed by a literal pool: the exact
        // layout private/app-fw/sub-program.bin uses (eight such vectors,
        // then eight literals - only the Reset slot matters here).
        let mut image = vec![0u8; 0x24];
        image[0..4].copy_from_slice(&0xe59f_f018u32.to_le_bytes());
        image[0x20..0x24].copy_from_slice(&0x2000_5040u32.to_le_bytes());
        assert_eq!(sub_entry_from_vector_table(&image, 0x2000_5000), Some(0x2000_5040));
        // Neither form: a data-processing instruction (e.g. `mov r0, r0`)
        // at the vector slot, which cannot be a sane reset vector.
        assert_eq!(sub_entry_from_vector_table(&0xe1a0_0000u32.to_le_bytes(), 0x2000_5000), None);
    }

    /// `addresses.cfg` is unneeded end to end when the companion files are
    /// all present except it: a well-formed `LDR PC` vector lets
    /// `Config::open` derive `sub-entry` with no file at all.
    #[test]
    fn derives_sub_entry_without_an_addresses_file() {
        let dir = std::env::temp_dir().join(format!("ohs-ic7610-cfg-derived-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let flash = dir.join("flash.bin");
        std::fs::write(&flash, vec![0u8; pchost::FLASH.1]).unwrap();
        let mut sub_program = vec![0u8; 0x24];
        sub_program[0..4].copy_from_slice(&0xe59f_f018u32.to_le_bytes());
        sub_program[0x20..0x24].copy_from_slice(&0x2000_5040u32.to_le_bytes());
        std::fs::write(dir.join("sub-program.bin"), &sub_program).unwrap();
        std::fs::write(dir.join("sub-flash.bin"), vec![0u8; 16]).unwrap();
        std::fs::write(dir.join("eeprom.img"), vec![0u8; pchost::EEPROM_BYTES]).unwrap();
        std::fs::write(dir.join("front-panel.bin"), vec![0u8; pchost::FRONT_PROFILE_BYTES]).unwrap();
        // No addresses.cfg at all.
        let config = Config::open(&flash).unwrap();
        assert_eq!(config.sub_entry, 0x2000_5040);
        assert_eq!(config.main_idle, None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Uses caller-provided real firmware (`ICOM7610_FLASH`, a folder with
    /// every companion file this module's doc comment lists) to run the
    /// production `run()` loop for 40 guest seconds at `speed` - the
    /// window `tools/ic7610_pc_rtf.sh`'s `pc_run` reaches `operate` and
    /// `paint-completion` well inside, at its own default 2 ns - and check
    /// it never reports an error and the final LCD frame is not still all
    /// black (a cheap proxy for "reached a drawn screen": the splash and
    /// main screens are both mostly dark, but neither is *only* the
    /// background colour `lcd::rgb565_opaque_to_rgba` starts from before
    /// any plane is composited in). Mirrors `worker::lifecycle_tests`' use
    /// of `ICOM705_FLASH`. `wall_budget` bounds wall time, not guest time:
    /// `Speed::RealTime` is paced to roughly 1x, `Speed::Fastest`/
    /// `Speed::Faithful` are not.
    fn boot_to_40_guest_s(speed: Speed, wall_budget: Duration) {
        let flash = PathBuf::from(std::env::var_os("ICOM7610_FLASH").expect("ICOM7610_FLASH"));
        let shared = std::sync::Arc::new(Shared::default());
        let seen = shared.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        let worker = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                if let Err(e) = run(flash, speed, rx, &seen, &|| {}) {
                    *seen.error.lock().unwrap() = Some(e);
                }
                seen.running.store(false, Ordering::Relaxed);
            })
            .unwrap();
        let start = Instant::now();
        while shared.guest_ns.load(Ordering::Relaxed) < 40_000_000_000 {
            if let Some(e) = shared.error.lock().unwrap().as_ref() {
                panic!("{e}");
            }
            assert!(start.elapsed() < wall_budget, "worker did not reach 40 guest s");
            std::thread::sleep(Duration::from_millis(20));
        }
        let frame = shared.pixels.lock().unwrap().clone();
        tx.send(Input::Stop).unwrap();
        worker.join().unwrap();
        assert!(shared.error.lock().unwrap().is_none());
        let frame = frame.expect("a frame was drawn by 40 guest s");
        assert!(
            frame.chunks_exact(4).any(|px| px != [0, 0, 0, 255]),
            "LCD is still entirely black at 40 guest s"
        );
    }

    #[test]
    #[ignore = "requires ICOM7610_FLASH; run with --nocapture"]
    fn boots_to_the_main_screen_at_fastest() {
        boot_to_40_guest_s(Speed::Fastest, Duration::from_secs(60));
    }

    /// `Faithful` rather than `RealTime`: same 2 ns instruction clock
    /// `pc_run`'s own default uses, but unpaced, so this does not have to
    /// wait close to 40 real seconds to reach 40 guest seconds.
    #[test]
    #[ignore = "requires ICOM7610_FLASH; run with --nocapture"]
    fn boots_to_the_main_screen_at_the_qualified_clock() {
        boot_to_40_guest_s(Speed::Faithful, Duration::from_secs(240));
    }
}
