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
//! and the like, up to 16 MiB), `eeprom.img` (Main's 16 KiB EEPROM) and
//! an optional `addresses.cfg` (text, `key=0xHEX` lines). The front panel,
//! touch included, needs nothing extra: its own CPU's program sits in
//! Main's flash and runs on `ic7610::rx210` (see
//! notes/ic7610-front-cpu.md). SUB's load and vector-base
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
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::{Condvar, Mutex};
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
/// don't: SUB's own program and resources, Main's EEPROM, SUB's
/// release-specific entry point, the RF FPGA's version, and the optional
/// idle addresses.
#[derive(Debug)]
pub struct Config {
    pub sub_program: Vec<u8>,
    pub sub_flash: Vec<u8>,
    pub eeprom: Vec<u8>,
    pub sub_entry: u32,
    /// "d.dd", what the RF FPGA answers when Main asks its version at
    /// power-on. It is the release's own: Icom's update writes the FPGA's
    /// serial flash, which opens with this record, and repeats it as the
    /// header's fourth unit field (`crate::firmware::Release::units`). A
    /// flat flash gives it as `rf-version=0xDDD` in addresses.cfg. `None`
    /// leaves the FPGA answering erased digits, so Main shows its
    /// wrong-FPGA-version dialog, as a radio would with a mismatched
    /// FPGA; nothing of Icom's is built in to stand in for it. The RF
    /// flash's own record (`fpga-flash.bin`, from the update's third
    /// domain) wins over both.
    pub rf_version: Option<String>,
    pub main_idle: Option<u32>,
    pub sub_idle: Option<u32>,
}
impl Config {
    /// `eeprom`: the app's kept EEPROM for an imported update
    /// (crate::firmware); `None` reads `eeprom.img` beside the flash.
    /// `release`: an imported update's facts, `None` on the flat route.
    pub fn open(
        flash_path: &Path,
        eeprom: Option<Vec<u8>>,
        release: Option<&crate::firmware::Release>,
    ) -> Result<Self, String> {
        let sub_program = read(&flash_path.with_file_name("sub-program.bin"))?;
        if sub_program.len() > pchost::RAM.1 {
            return Err("sub-program.bin is larger than SUB's RAM".into());
        }
        let sub_flash = read(&flash_path.with_file_name("sub-flash.bin"))?;
        if sub_flash.len() > pchost::FLASH.1 {
            return Err("sub-flash.bin is larger than the 16 MiB flash-bus window".into());
        }
        let eeprom = match eeprom {
            Some(kept) => kept,
            None => read(&flash_path.with_file_name("eeprom.img"))?,
        };
        if eeprom.len() != pchost::EEPROM_BYTES {
            return Err(format!(
                "eeprom.img: expected a {} KiB physical EEPROM image",
                pchost::EEPROM_BYTES >> 10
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
        // The FPGA's own flash first, as on the radio: icomfw decodes it
        // from the update (fpga-flash.bin) in every release held, 1.03 to
        // 1.45. A folder imported before it did has none, and the header
        // field, which repeats the record wherever both are known, stands
        // in for it.
        let from_flash = std::fs::read(flash_path.with_file_name("fpga-flash.bin"))
            .ok()
            .and_then(|f| f.get(..3).filter(|d| d.iter().all(u8::is_ascii_digit)).map(<[u8]>::to_vec))
            .map(|d| format!("{}.{}{}", d[0] as char, d[1] as char, d[2] as char));
        let rf_version = match (release, addresses.get("rf-version")) {
            _ if from_flash.is_some() => from_flash,
            (Some(r), _) => r.units.get(3).filter(|v| !v.is_empty()).cloned(),
            // 0x338 is "3.38": three hex digits read as the three decimal
            // ones, so the file keeps its one key=0xHEX form.
            (None, Some(&v)) if v <= 0xfff && (0..3).all(|i| (v >> (4 * i)) & 0xf <= 9) => {
                Some(format!("{}.{}{}", v >> 8, (v >> 4) & 0xf, v & 0xf))
            }
            (None, Some(v)) => {
                return Err(format!("addresses.cfg: rf-version={v:#x} is not three decimal digits, e.g. 0x338"));
            }
            (None, None) => None,
        };
        Ok(Self {
            sub_program,
            sub_flash,
            eeprom,
            sub_entry,
            rf_version,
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
    /// SUB/display, whose CS2 is all mailbox (`pchost::cs2_direct`).
    display: bool,
}
impl Side {
    fn new(
        display: bool,
        flash_image: &[u8],
        ram_image: Option<(u32, &[u8])>,
        eeprom: &[u8],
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
        );
        Ok(Self { host, ram, flash, ext, high, cs2, display })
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
            for &(off, bytes) in pchost::cs2_direct(self.display) {
                cpu.map_memory(pchost::CS2.0 + off as u32, self.cs2.add(off), bytes);
            }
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
    fn standby_wake(&self) -> bool {
        pchost::standby_wake(&self.host)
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
    /// Main's virtual cable and router (DHCP, ARP), one per power-on like
    /// the Boards, as the 9700's is in radio.rs.
    cable: Box<ic7610::lan::Cable>,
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
        // The front panel is the Front CPU's own program, which lives in
        // Main's flash; a flash without it (not a 7610 dump, or a damaged
        // one) would leave every key dead and Main complaining about its
        // Front CPU, so say so now rather than boot to that.
        if ic7610::lzss::front_program(&flash).is_err() {
            return Err(format!(
                "{}: no Front CPU program found in this flash image",
                flash_path.display()
            ));
        }
        let mut main = Side::new(
            false,
            &flash,
            None,
            &config.eeprom,
            cs2.as_mut_ptr(),
        )?;
        let mut sub = Side::new(
            true,
            &config.sub_flash,
            Some((pchost::SUB_LOAD, &config.sub_program)),
            &[],
            cs2.as_mut_ptr(),
        )?;
        if let Some(version) = &config.rf_version {
            if !pchost::set_rf_version(&mut main.host, version) {
                return Err(format!("the release's RF FPGA version {version:?} is not d.dd"));
            }
        }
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

        Ok(Self { main_cpu, sub_cpu, main, sub, _cs2: cs2, cable: Box::default() })
    }
    /// The CPU clock, at guest time `ns`: Main's service tick takes its
    /// work budget from it, as the 9700's does (radio::Loaded::
    /// set_instruction_ns), once the firmware's network stack is up.
    /// Without it Network Control's link poller never ran at the Fastest
    /// clock and the LAN never answered.
    pub fn set_instruction_ns(&mut self, ns: u64, instruction_ns: u64) {
        pchost::set_instruction_ns(&mut self.main.host, ns, instruction_ns);
    }
    /// Main's EEPROM as the guest has left it, for the app to keep.
    pub fn eeprom(&self) -> Vec<u8> {
        pchost::eeprom(&self.main.host).to_vec()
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

/// Main runs the receiver (receive::Link); SUB only draws what it sends.
impl crate::receiver::Ears for Loaded {
    fn rf_iq(&mut self, slice: &parts::iq::Slice, iq: &[[i16; 2]]) {
        pchost::rf_iq(&mut self.main.host, slice, iq);
    }
    fn rf_spectrum(&mut self, ns: u64, start_hz: f64, bin_hz: f64, floor_dbm10: i32, dbm10: &[i16]) {
        pchost::rf_spectrum(&mut self.main.host, ns, start_hz, bin_hz, floor_dbm10, dbm10);
    }
    fn rf_off(&mut self) {
        pchost::rf_off(&mut self.main.host);
    }
}

/// Main owns the panel (the Front CPU's SCI); the display side has none.
/// Main owns both CI-V UARTs; SUB is the display.
impl crate::interfaces::Wires for Loaded {
    fn civ_feed(&mut self, wire: crate::interfaces::Wire, data: &[u8]) -> usize {
        match wire {
            crate::interfaces::Wire::Remote => pchost::civ_feed(&mut self.main.host, data),
            crate::interfaces::Wire::Usb => pchost::usb_civ_feed(&mut self.main.host, data),
        }
    }
    fn civ_take(&mut self, wire: crate::interfaces::Wire) -> Option<u8> {
        match wire {
            crate::interfaces::Wire::Remote => pchost::civ_take(&mut self.main.host),
            crate::interfaces::Wire::Usb => pchost::usb_civ_take(&mut self.main.host),
        }
    }
    fn net(&mut self, _ns: u64, rings: &crate::interfaces::udp::Rings, up: bool) {
        // The 9700's budget (radio.rs): RS-BA1 needs far less per slice.
        const BUDGET: usize = 64;
        pchost::lan_service(&mut self.main.host, &mut self.cable, up, &rings.from_guest, &rings.to_guest, BUDGET);
    }
}

impl crate::worker::FrontPanel for Loaded {
    fn key(&mut self, ns: u64, id: usize, down: bool) {
        self.panel_key(ns, id, down);
    }
    fn turn(&mut self, ns: u64, id: usize, n: i32) {
        self.panel_turn(ns, id, n);
    }
    fn touch(&mut self, ns: u64, at: Option<(i32, i32)>) {
        self.panel_touch(ns, at);
    }
    fn pot(&mut self, ns: u64, id: usize, value: u8) {
        pchost::panel_pot(&mut self.main.host, ns, id, value);
    }
    fn pot_value(&mut self, id: usize) -> Option<u8> {
        pchost::panel_pot_value(&mut self.main.host, id)
    }
    fn leds(&mut self) -> radio3d::leds::Leds {
        pchost::panel_leds(&mut self.main.host)
    }
    /// Main's: it owns POWER (PWRK, IRQ6) and sleeps in software standby
    /// when off, as `pchost::standby_wake` models; SUB is only the display.
    fn in_standby(&mut self) -> bool {
        self.main.host.board.soc.dev.cpg.software_standby()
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

/// Mirrors `worker::run_inner`'s loop, for two engines instead of one.
/// The speaker is Main's (its Board's audio mix, which the Receiver feeds).
pub fn run<O>(
    prepared: crate::firmware::Prepared,
    speed: Speed,
    input: Receiver<Input>,
    shared: &Shared,
    wake: &impl Fn(),
    open_output: impl Fn(std::sync::Arc<std::sync::Mutex<crate::audio_buffer::Buffer>>) -> Result<O, String>,
) -> Result<(), String> {
    let kept = prepared.kept_eeprom(crate::radio::Model::Ic7610)?;
    let config =
        Config::open(&prepared.flash, kept.as_ref().map(|(_, e)| e.clone()), prepared.release.as_ref())?;
    let mut loaded = Loaded::open(&prepared.flash, &config)?;
    let mut keeper = kept.map(|(path, e)| crate::firmware::Keeper::new(path, e));
    // As worker::run_inner: whatever ends the run, the settings are kept.
    let result = run_loop(&mut loaded, &config, speed, input, shared, wake, open_output, &mut keeper);
    if let Some(keeper) = &mut keeper {
        keeper.offer(loaded.eeprom())?;
    }
    result
}

#[allow(clippy::too_many_arguments)]
fn run_loop<O>(
    loaded: &mut Loaded,
    config: &Config,
    mut speed: Speed,
    input: Receiver<Input>,
    shared: &Shared,
    wake: &impl Fn(),
    open_output: impl Fn(std::sync::Arc<std::sync::Mutex<crate::audio_buffer::Buffer>>) -> Result<O, String>,
    keeper: &mut Option<crate::firmware::Keeper>,
) -> Result<(), String> {
    let mut speaker = crate::worker::Speaker::new(open_output);
    let mut instruction_ns = speed.instruction_ns(crate::radio::Model::Ic7610);
    let mut cpus = Cpus { main: Runner::new(instruction_ns), sub: Runner::new(instruction_ns), sub_time: Duration::ZERO };
    loaded.set_instruction_ns(0, instruction_ns);
    shared.running.store(true, Ordering::Relaxed);
    let mut epoch = (Instant::now(), 0u64);
    let mut window = (Instant::now(), 0u64);
    // Guest instruction_ns is shared by both CPUs; SLICE_NS mirrors
    // worker::SLICE_NS exactly so the status line's wall-clock RTF window
    // behaves the same way for every radio. It is only the cadence at
    // which this loop drains input, refreshes the shared pixel buffer and
    // reports RTF - it is not the interleave step between Main and SUB
    // (Cpus::run's STEP_QUANTUM_NS) nor the Front CPU's window.
    const SLICE_NS: u64 = 16_000_000;
    let mut ns = 0u64;
    let mut scheduled = crate::worker::Scheduled::default();
    let switch_on = crate::worker::SwitchOn::new(crate::radio::Model::Ic7610);
    let hub = shared.hub.lock().unwrap().clone();
    if let Some(hub) = &hub {
        hub.begin_session();
    }
    let receiver = shared.receiver.lock().unwrap().clone();
    // The parts that may run beside Main and SUB (notes/pc-rtf.md,
    // "Several cores"). The display compositor (over a quarter of the
    // time) gets the first spare thread and the Front CPU (about a third)
    // one only once there are four, although the Front CPU costs more: the compositor never
    // holds the radio up - starved, it only paints less often - where the
    // Front CPU runs in lockstep, every window needing both its thread and
    // the worker on a core at once. On two or three cores also busy with
    // the window, the GPU driver and anything else, that lockstep made the
    // Front CPU lane slower than no lane at all (pinned to three cores of a
    // test host, 0.44-0.72x with it against 0.87-1.06x without), so it waits
    // for a fourth thread, leaving one for everything else.
    let plan = crate::lanes::Plan::choose();
    let front_lane = plan.lane(3).then(|| {
        crate::lanes::Lane::spawn("IC-7610 Front CPU", |cpu: &mut ic7610::frontcpu::FrontCpu, until| {
            cpu.run_until(until);
            Ok(())
        })
    });

    let frames = (Mutex::new(Frames { spare: Some(Box::default()), ..Frames::default() }), Condvar::new());
    let mut profile = Profile::new(&plan);
    std::thread::scope(|scope| {
        let mut lcd = Lcd::new(plan.lane(1).then(|| Compositor::start(scope, &frames, shared)));
        loop {
            loop {
                let got = input.try_recv().map(|i| {
                    switch_on.seen(&i, &shared.switch_on);
                    scheduled.apply(ns, i, loaded)
                });
                match got {
                    Ok(None) => {}
                    Ok(Some(Input::Stop)) | Err(TryRecvError::Disconnected) => return Ok(()),
                    Ok(Some(Input::SetSpeed(s))) => {
                        speed = s;
                        shared.audio.lock().unwrap().set_speed(s);
                        epoch = (Instant::now(), ns);
                        instruction_ns = speed.instruction_ns(crate::radio::Model::Ic7610);
                        cpus.main.clock.instruction_ns = instruction_ns;
                        cpus.sub.clock.instruction_ns = instruction_ns;
                        loaded.set_instruction_ns(ns, instruction_ns);
                    }
                    Ok(Some(_)) => {}
                    Err(TryRecvError::Empty) => break,
                }
            }
            switch_on.check(ns, &shared.switch_on, &mut scheduled, loaded);
            scheduled.due(ns, loaded);
            speaker.device(shared);

            let target = ns + SLICE_NS;
            while ns < target {
                let end = (ns + FRONT_WINDOW_NS).min(target);
                // The Front CPU runs this window beside Main and SUB, on
                // its lane if it has one, else after them on this thread:
                // the same window either way, so the same run.
                let front = pchost::lend_front(&mut loaded.main.host, ns);
                let (sent, local) = match (front, &front_lane) {
                    (Some(cpu), Some(lane)) => {
                        lane.send(cpu, end);
                        (true, None)
                    }
                    (front, _) => (false, front),
                };
                let t = Instant::now();
                let ran = cpus.run(loaded, config, ns, end);
                profile.main_sub += t.elapsed();
                let t = Instant::now();
                let back = match (sent, local) {
                    (true, _) => front_lane.as_ref().map(|lane| lane.wait().0),
                    (false, Some(mut cpu)) => {
                        cpu.run_until(end);
                        Some(cpu)
                    }
                    (false, None) => None,
                };
                profile.front_here += t.elapsed();
                if let Some(cpu) = back {
                    pchost::take_back_front(&mut loaded.main.host, cpu, end);
                }
                ran?;
                ns = end;
            }

            // Once per slice, as worker::run_loop: Main's UARTs, between quanta.
            let t = Instant::now();
            if let Some(hub) = &hub {
                hub.service(loaded, ns);
            }
            if let Some(receiver) = &receiver {
                receiver.service(crate::radio::Model::Ic7610, loaded, hub.as_deref(), ns);
            }
            speaker.drain(shared, |out| pchost::pcm(&mut loaded.main.host, out));
            profile.services += t.elapsed();
            shared.guest_ns.store(ns, Ordering::Relaxed);
            if window.0.elapsed() >= Duration::from_secs(2) {
                let wall = window.0.elapsed().as_secs_f64();
                let rtf = (ns - window.1) as f64 / 1e9 / wall;
                shared.rtf_millis.store((rtf * 1000.0) as u64, Ordering::Relaxed);
                window = (Instant::now(), ns);
            }
            let t = Instant::now();
            lcd.frame(loaded, shared);
            profile.display_here += t.elapsed();
            profile.sub += std::mem::take(&mut cpus.sub_time);
            profile.report(ns, front_lane.as_ref().map(|l| l.busy()), frames.0.lock().unwrap().busy);
            *shared.panel.lock().unwrap() = crate::worker::PanelState::read(loaded, ic7610::fpctl::TABLES.pots.len());
            wake();
            if let Some(keeper) = keeper.as_mut().filter(|k| k.due()) {
                keeper.offer(loaded.eeprom())?;
            }

            if speed.paced() {
                std::thread::sleep(
                    pace::sleep_for(ns - epoch.1, epoch.0.elapsed().as_nanos() as u64)
                        .min(Duration::from_millis(16)),
                );
            }
        }
    })
}

/// `OHS_EMU_PROFILE` set: where the run's wall time goes, by part, on
/// stderr every ten guest seconds. The figures notes/pc-rtf.md's
/// "Several cores" split the radio by came from this; it costs two clock
/// reads a window, so it is always counted and only printed when asked.
struct Profile {
    print: bool,
    threads: usize,
    since: (Instant, u64),
    /// Main and SUB (with Main's Board: FPGA, receive link, UARTs), and
    /// SUB's share of that.
    main_sub: Duration,
    sub: Duration,
    /// The Front CPU run here, or waiting here for its lane.
    front_here: Duration,
    /// Hub, receiver and speaker, once a slice.
    services: Duration,
    /// Compositing here, or copying the planes for the display thread.
    display_here: Duration,
    /// The lanes' own running totals at the last report.
    lanes_seen: (Duration, Duration),
}

impl Profile {
    fn new(plan: &crate::lanes::Plan) -> Self {
        Self {
            print: std::env::var_os("OHS_EMU_PROFILE").is_some(),
            threads: plan.threads,
            since: (Instant::now(), 0),
            main_sub: Duration::ZERO,
            sub: Duration::ZERO,
            front_here: Duration::ZERO,
            services: Duration::ZERO,
            display_here: Duration::ZERO,
            lanes_seen: (Duration::ZERO, Duration::ZERO),
        }
    }
    fn report(&mut self, ns: u64, front_lane: Option<Duration>, display_lane: Duration) {
        if !self.print || ns < self.since.1 + 10_000_000_000 {
            return;
        }
        let s = |d: Duration| d.as_secs_f64();
        let wall = s(self.since.0.elapsed());
        let guest = (ns - self.since.1) as f64 / 1e9;
        eprintln!(
            "profile: {guest:.1} guest s in {wall:.1} wall s ({:.2}x), {} threads; worker: Main+SUB {:.1} s (SUB {:.1} s), Front {} {:.1} s, \
             services {:.1} s, display {:.1} s; Front lane {:.1} s; display thread {:.1} s",
            guest / wall,
            self.threads,
            s(self.main_sub),
            s(self.sub),
            if front_lane.is_some() { "wait" } else { "run" },
            s(self.front_here),
            s(self.services),
            s(self.display_here),
            s(front_lane.unwrap_or_default() - self.lanes_seen.0),
            s(display_lane - self.lanes_seen.1),
        );
        *self = Self {
            lanes_seen: (front_lane.unwrap_or_default(), display_lane),
            since: (Instant::now(), ns),
            ..Self::new(&crate::lanes::Plan { threads: self.threads })
        };
    }
}

/// The Front CPU's window: how long it runs on its own before it and Main
/// exchange what crossed the wire between them (`frontcpu::Link`). Under
/// the link's byte time (260 us at 38,400 bit/s), so a byte from Main is
/// never late; long enough that the hand-over, a few hundred host
/// nanoseconds, is lost in the work either side does meanwhile.
const FRONT_WINDOW_NS: u64 = 100_000;

/// Main's and SUB's run loops, stepped in turn as their own pc_run does.
struct Cpus {
    main: Runner,
    sub: Runner,
    /// Wall time in SUB's turns, for `OHS_EMU_PROFILE`.
    sub_time: Duration,
}

impl Cpus {
    /// Both CPUs from `ns` to `end`, in small turns.
    fn run(&mut self, loaded: &mut Loaded, config: &Config, mut ns: u64, end: u64) -> Result<(), String> {
        // How far ahead of the other CPU either one may run before both
        // get a chance to react to what the other just did through CS2.
        // Matches `radios/ic7610/examples/pc_run.rs`'s own default
        // `--quantum-ns` (and that harness's `pc_run` rejects anything
        // over 1_000_000 as invalid). Using a 16 ms slice (~8,000,000
        // instructions at the qualified 2 ns clock) here instead - as an
        // earlier version of this loop did - let Main or SUB run an
        // entire slice unanswered: the display handoff never got a chance
        // to run the same disciplined back-and-forth pc_run (and this
        // radio's own firmware) depend on, so SUB painted once early and
        // then never completed another handshake, leaving the splash/
        // first frame on screen forever.
        const STEP_QUANTUM_NS: u64 = 4_000;
        while ns < end {
            let quantum = STEP_QUANTUM_NS.min(end - ns);
            // As `radios/ic7610/examples/paired/mod.rs`'s `Peer::step`
            // does: fire this CPU's due board events at the shared time
            // before stepping it, and pull its own clock forward to that
            // time first - it may have been parked behind while its peer
            // ran, and `advance` can jump `ns` straight to a deadline.
            loaded.main.tick(ns);
            self.main.clock.ns = self.main.clock.ns.max(ns);
            let (_, main_waiting) = self
                .main
                .step_cooperative(&mut loaded.main_cpu, &mut loaded.main, quantum)
                .map_err(|e| format!("Main: {e}"))?;
            let main_parked = main_waiting && loaded.main_cpu.pc() == config.main_idle.unwrap_or(u32::MAX);

            let t = Instant::now();
            loaded.sub.tick(ns);
            self.sub.clock.ns = self.sub.clock.ns.max(ns);
            let (_, sub_waiting) = self
                .sub
                .step_cooperative(&mut loaded.sub_cpu, &mut loaded.sub, quantum)
                .map_err(|e| format!("SUB: {e}"))?;
            self.sub_time += t.elapsed();
            let sub_parked = sub_waiting && loaded.sub_cpu.pc() == config.sub_idle.unwrap_or(u32::MAX);

            ns = advance(
                ns,
                quantum,
                [self.main.clock.ns, self.sub.clock.ns],
                [main_parked, sub_parked],
                &[loaded.main.next_event_ns(), loaded.sub.next_event_ns()],
                end,
            );
        }
        Ok(())
    }
}

/// SUB's display, composited for the window once a slice. Compositing
/// the 800 x 480 plane stack took over a quarter of the worker thread's
/// time, so with a core to spare it happens on a thread of its own from a
/// copy of the planes (`Compositor`); without one, here, but no more often
/// than a screen could show it.
struct Lcd<'s> {
    compositor: Option<Compositor<'s>>,
    last: Option<Instant>,
}

impl<'s> Lcd<'s> {
    fn new(compositor: Option<Compositor<'s>>) -> Self {
        Self { compositor, last: None }
    }
    /// At worker::LCD_EVERY, as the other radios: a frame here costs as
    /// much as the guest work of a slice, and on its own thread it would
    /// otherwise take most of a core that the Front CPU's lane could use.
    fn frame(&mut self, loaded: &mut Loaded, shared: &Shared) {
        if self.last.is_some_and(|t| t.elapsed() < crate::worker::LCD_EVERY) {
            return;
        }
        if let Some(compositor) = &self.compositor {
            // Busy with the last one: try again next slice.
            if compositor.offer(&mut loaded.sub.host) {
                self.last = Some(Instant::now());
            }
            return;
        }
        self.last = Some(Instant::now());
        if let Some(frame) = loaded.lcd_frame() {
            *shared.pixels.lock().unwrap() = Some(frame);
        }
    }
}

/// A thread that composites SUB's planes into the window's pixels while
/// the CPUs run on. It holds at most one frame: the run loop copies the
/// planes only when the last copy has been composited, so a slow host
/// shows fewer frames rather than falling behind.
struct Compositor<'s> {
    state: &'s (Mutex<Frames>, Condvar),
}

#[derive(Default)]
struct Frames {
    /// Planes waiting to be composited.
    job: Option<Box<pchost::Planes>>,
    /// The buffer to copy the next frame into, when the thread is free.
    spare: Option<Box<pchost::Planes>>,
    quit: bool,
    /// Wall time spent compositing, for `OHS_EMU_PROFILE`.
    busy: Duration,
}

impl<'s> Compositor<'s> {
    fn start<'e>(scope: &'s std::thread::Scope<'s, 'e>, state: &'s (Mutex<Frames>, Condvar), shared: &'s Shared) -> Self {
        std::thread::Builder::new()
            .name("IC-7610 display".into())
            .spawn_scoped(scope, move || {
                let (lock, cv) = state;
                loop {
                    let planes = {
                        let mut frames = cv.wait_while(lock.lock().unwrap(), |f| f.job.is_none() && !f.quit).unwrap();
                        if frames.quit {
                            return;
                        }
                        frames.job.take().unwrap()
                    };
                    let start = Instant::now();
                    if let Some(pixels) = pchost::compose_planes(&planes) {
                        let frame = crate::lcd::rgb565_opaque_to_rgba(&pixels, (pchost::LCD_WIDTH, pchost::LCD_HEIGHT));
                        *shared.pixels.lock().unwrap() = Some(frame);
                    }
                    let mut frames = lock.lock().unwrap();
                    frames.spare = Some(planes);
                    frames.busy += start.elapsed();
                }
            })
            .expect("could not start the display thread");
        Self { state }
    }
    /// Copy SUB's planes for the thread if it is free.
    /// Whether the thread was free to take this frame.
    fn offer(&self, sub: &mut pchost::Host) -> bool {
        let (lock, cv) = self.state;
        let Some(mut planes) = lock.lock().unwrap().spare.take() else { return false };
        pchost::copy_planes(sub, &mut planes);
        lock.lock().unwrap().job = Some(planes);
        cv.notify_one();
        true
    }
}

impl Drop for Compositor<'_> {
    fn drop(&mut self) {
        let (lock, cv) = self.state;
        lock.lock().unwrap().quit = true;
        cv.notify_one();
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

    /// Main's CPU reads the version diodes' row register through the
    /// engine, not the shared mailbox memory under it: the page is left
    /// out of Main's direct mapping (`pchost::cs2_direct`). A new radio's
    /// diodes are a European radio's; the row register's other bits, and
    /// the column register beside it in the same word, read what the
    /// memory holds. A five-instruction program, no firmware.
    #[test]
    fn mains_cpu_reads_a_new_radios_version_diodes() {
        std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(|| {
                let mut cs2 = vec![0u8; pchost::CS2.1].into_boxed_slice();
                cs2[0x2000..0x2002].copy_from_slice(&0x1230u16.to_le_bytes());
                let blank = vec![0xffu8; pchost::EEPROM_BYTES];
                let mut main = Side::new(false, &[], None, &blank, cs2.as_mut_ptr()).unwrap();
                let column = |main: &mut Side, column: u32| {
                    let program = [
                        0xe59f_0010u32,      // ldr r0, [pc, #16]  (the literal below)
                        0xe3a0_1000 | column, // mov r1, #column
                        0xe1c0_10b2,         // strh r1, [r0, #2]  (drive the column)
                        0xe590_2000,         // ldr r2, [r0]       (read the rows)
                        0xe1a0_0000,         // nop
                        0xeaff_fffe,         // b .
                        ic7610::board::VERSION_STRAP_ROWS,
                    ];
                    for (i, word) in program.iter().enumerate() {
                        main.ram[i * 4..][..4].copy_from_slice(&word.to_le_bytes());
                    }
                    let mut cpu = Armv7a::new();
                    cpu.set_cpsr(pchost::RESET_CPSR);
                    cpu.set_pc(pchost::RAM.0);
                    unsafe { main.map(&mut cpu) };
                    let mut clock = armhost::Clock { instruction_ns: 1, next_ns: u64::MAX, slice_end_ns: 100, ..Default::default() };
                    cpu.run(&mut clock, main).unwrap();
                    cpu.cpu.r[2]
                };
                // EUR's rows 0xca, 0xf4, 0xc0: column 2 meets row 1 only,
                // column 3 row 0 only, column 7 rows 0, 1 and 2.
                assert_eq!(column(&mut main, 1 << 2), 0x0004_1232);
                assert_eq!(column(&mut main, 1 << 3), 0x0008_1231);
                assert_eq!(column(&mut main, 1 << 7), 0x0080_1237);
            })
            .unwrap()
            .join()
            .unwrap();
    }

    /// A synthetic screen, set up directly on SUB's Board the way its
    /// firmware would (VDC5's GR2 plane in SUB's own RAM): proves
    /// `Loaded::lcd_frame` reaches the composited picture through
    /// `pchost::composite` with no firmware involved. Flash and EEPROM are
    /// empty; Main never runs.
    #[test]
    fn decodes_a_synthetic_framebuffer_through_subs_board() {
        std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(|| {
                let mut cs2 = vec![0u8; pchost::CS2.1].into_boxed_slice();
                let mut sub = Side::new(true, &[], None, &[], cs2.as_mut_ptr()).unwrap();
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

    /// Companion files beside the flash are required, and refused by name,
    /// before any Board is built. No firmware is involved.
    #[test]
    fn refuses_missing_companions_with_a_useful_message() {
        let dir = std::env::temp_dir().join(format!("ohs-ic7610-cfg-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let flash = dir.join("flash.bin");
        std::fs::write(&flash, vec![0u8; pchost::FLASH.1]).unwrap();
        assert!(Config::open(&flash, None, None).unwrap_err().contains("sub-program.bin"));
        std::fs::write(dir.join("sub-program.bin"), vec![0u8; 16]).unwrap();
        assert!(Config::open(&flash, None, None).unwrap_err().contains("sub-flash.bin"));
        std::fs::write(dir.join("sub-flash.bin"), vec![0u8; 16]).unwrap();
        assert!(Config::open(&flash, None, None).unwrap_err().contains("eeprom.img"));
        std::fs::write(dir.join("eeprom.img"), vec![0u8; 100]).unwrap();
        assert!(Config::open(&flash, None, None).unwrap_err().contains("16 KiB"));
        std::fs::write(dir.join("eeprom.img"), vec![0u8; pchost::EEPROM_BYTES]).unwrap();
        let err = Config::open(&flash, None, None).unwrap_err();
        assert!(err.contains("addresses.cfg"), "{err}");
        std::fs::write(dir.join("addresses.cfg"), "main-idle=0x20001000\n").unwrap();
        let err = Config::open(&flash, None, None).unwrap_err();
        assert!(err.contains("sub-entry"), "{err}");
        std::fs::write(dir.join("addresses.cfg"), "sub-entry=0x20005040\n").unwrap();
        let config = Config::open(&flash, None, None).unwrap();
        assert_eq!(config.sub_entry, 0x2000_5040);
        assert_eq!(config.main_idle, None);
        std::fs::write(
            dir.join("addresses.cfg"),
            "sub-entry=0x20005040\nmain-idle=0x20001000\nsub-idle=0x20002000\n",
        )
        .unwrap();
        let config = Config::open(&flash, None, None).unwrap();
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
        // No addresses.cfg at all.
        let config = Config::open(&flash, None, None).unwrap();
        assert_eq!(config.sub_entry, 0x2000_5040);
        assert_eq!(config.main_idle, None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The RF FPGA answers with the release's own version: its decoded
    /// flash's record, else an imported update's fourth unit field, or a
    /// flat flash's `rf-version`, and
    /// with nothing of Icom's when neither says. Synthetic files only.
    #[test]
    fn the_rf_fpga_version_comes_from_the_release() {
        let dir = std::env::temp_dir().join(format!("ohs-ic7610-cfg-rf-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let flash = dir.join("flash.bin");
        std::fs::write(&flash, vec![0u8; pchost::FLASH.1]).unwrap();
        std::fs::write(dir.join("sub-program.bin"), vec![0u8; 16]).unwrap();
        std::fs::write(dir.join("sub-flash.bin"), vec![0u8; 16]).unwrap();
        std::fs::write(dir.join("eeprom.img"), vec![0u8; pchost::EEPROM_BYTES]).unwrap();
        let cfg = |text: &str| {
            std::fs::write(dir.join("addresses.cfg"), format!("sub-entry=0x20005040\n{text}")).unwrap();
        };
        let release = |units: &[&str]| crate::firmware::Release {
            md5: String::new(),
            version: "9.99".into(),
            region: String::new(),
            units: units.iter().map(|u| u.to_string()).collect(),
            wlan_versions: None,
        };
        cfg("");
        assert_eq!(Config::open(&flash, None, None).unwrap().rf_version, None);
        let r = release(&["1.00-000", "2.00-000", "3.00", "4.56"]);
        assert_eq!(Config::open(&flash, None, Some(&r)).unwrap().rf_version.as_deref(), Some("4.56"));
        // An imported release that says nothing is not given one either,
        // and the release wins over a stray addresses.cfg line.
        cfg("rf-version=0x123\n");
        assert_eq!(Config::open(&flash, None, Some(&r)).unwrap().rf_version.as_deref(), Some("4.56"));
        let r = release(&["1.00-000", "2.00-000", "3.00", ""]);
        assert_eq!(Config::open(&flash, None, Some(&r)).unwrap().rf_version, None);
        assert_eq!(Config::open(&flash, None, None).unwrap().rf_version.as_deref(), Some("1.23"));
        cfg("rf-version=0x1a3\n");
        assert!(Config::open(&flash, None, None).unwrap_err().contains("rf-version"));
        cfg("rf-version=0x1234\n");
        assert!(Config::open(&flash, None, None).unwrap_err().contains("rf-version"));
        // The RF flash's own record wins; an erased one says nothing.
        cfg("rf-version=0x123\n");
        std::fs::write(dir.join("fpga-flash.bin"), b"31301050\xff\xff").unwrap();
        let r = release(&["1.00-000", "2.00-000", "3.00", "4.56"]);
        assert_eq!(Config::open(&flash, None, Some(&r)).unwrap().rf_version.as_deref(), Some("3.13"));
        assert_eq!(Config::open(&flash, None, None).unwrap().rf_version.as_deref(), Some("3.13"));
        std::fs::write(dir.join("fpga-flash.bin"), [0xffu8; 16]).unwrap();
        assert_eq!(Config::open(&flash, None, Some(&r)).unwrap().rf_version.as_deref(), Some("4.56"));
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
        let flash = crate::firmware::Prepared::flat(std::env::var_os("ICOM7610_FLASH").expect("ICOM7610_FLASH").into());
        let shared = std::sync::Arc::new(Shared::default());
        let seen = shared.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        let worker = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                if let Err(e) = run(flash, speed, rx, &seen, &|| {}, |_| -> Result<(), String> { panic!("a muted test never opens an audio device") }) {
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

    /// The production loop under test, for the panel tests below: a worker
    /// running `run` on `ICOM7610_FLASH` at Fastest, which the test feeds
    /// panel input and watches through `Shared`.
    struct Session {
        shared: std::sync::Arc<Shared>,
        tx: std::sync::mpsc::Sender<Input>,
        worker: Option<std::thread::JoinHandle<()>>,
    }
    impl Session {
        fn start() -> Self {
            let flash = crate::firmware::Prepared::flat(std::env::var_os("ICOM7610_FLASH").expect("ICOM7610_FLASH").into());
            let shared = std::sync::Arc::new(Shared::default());
            let seen = shared.clone();
            let (tx, rx) = std::sync::mpsc::channel();
            let worker = std::thread::Builder::new()
                .stack_size(64 << 20)
                .spawn(move || {
                    if let Err(e) = run(flash, Speed::Fastest, rx, &seen, &|| {}, |_| -> Result<(), String> { panic!("a muted test never opens an audio device") }) {
                        *seen.error.lock().unwrap() = Some(e);
                    }
                    seen.running.store(false, Ordering::Relaxed);
                })
                .unwrap();
            Self { shared, tx, worker: Some(worker) }
        }
        /// Runs on for `seconds` of guest time from now.
        fn wait(&self, seconds: f64) {
            let until = self.shared.guest_ns.load(Ordering::Relaxed) + (seconds * 1e9) as u64;
            let start = Instant::now();
            while self.shared.guest_ns.load(Ordering::Relaxed) < until {
                if let Some(e) = self.shared.error.lock().unwrap().as_ref() {
                    panic!("{e}");
                }
                assert!(start.elapsed() < Duration::from_secs(300), "worker stalled");
                std::thread::sleep(Duration::from_millis(20));
            }
        }
        /// MAIN's frequency readout, the big digits on the left half of
        /// the operate screen. Compared, never read: equal crops are the
        /// same frequency, so no OCR (and no firmware knowledge) is needed.
        fn frequency(&self) -> Vec<u8> {
            self.crop(100..380, 185..238)
        }
        /// A key held for `seconds`, as for FILTER's one-second hold.
        fn hold(&self, name: &str, seconds: f64) {
            let id = ic7610::fpctl::TABLES.lookup(parts::fpctl::Kind::Key, name).unwrap();
            self.tx.send(Input::Key(id, true)).unwrap();
            self.wait(seconds);
            self.tx.send(Input::Key(id, false)).unwrap();
            self.wait(1.5);
        }
        fn key(&self, name: &str) {
            let id = ic7610::fpctl::TABLES.lookup(parts::fpctl::Kind::Key, name).unwrap();
            self.tx.send(Input::Key(id, true)).unwrap();
            self.wait(0.2);
            self.tx.send(Input::Key(id, false)).unwrap();
            self.wait(1.5);
        }
        /// A finger on screen pixel (x, y) for 0.3 s, then lifted.
        fn tap(&self, x: i32, y: i32) {
            self.tx.send(Input::Touch(Some((x, y)))).unwrap();
            self.wait(0.3);
            self.tx.send(Input::Touch(None)).unwrap();
            self.wait(1.5);
        }
        /// One rectangle of the current frame, for comparing.
        fn crop(&self, x: std::ops::Range<usize>, y: std::ops::Range<usize>) -> Vec<u8> {
            let frame = self.shared.pixels.lock().unwrap().clone().expect("a frame");
            let w = pchost::LCD_WIDTH;
            y.flat_map(|y| frame[(y * w + x.start) * 4..(y * w + x.end) * 4].to_vec()).collect()
        }
        fn turn(&self, name: &str, n: i32) {
            let id = ic7610::fpctl::TABLES.lookup(parts::fpctl::Kind::Encoder, name).unwrap();
            self.tx.send(Input::Turn(id, n)).unwrap();
            self.wait(1.5);
        }
    }
    impl Drop for Session {
        fn drop(&mut self) {
            let _ = self.tx.send(Input::Stop);
            let _ = self.worker.take().map(|w| w.join());
        }
    }

    /// The real Front CPU program, running on the RX210 model, is the
    /// whole panel: it boots Main to the operate screen with no
    /// front-panel.bin, a dial step changes MAIN's frequency and the same
    /// number of steps back restores it, and a band key changes band and
    /// its partner key returns. Left alone, the readout does not move -
    /// a wrong mux select order or encoder wiring would show as phantom
    /// presses or a drifting dial here. The PBT rings must move PBT1
    /// (inner) and PBT2 (outer) as the FILTER screen shows them, up for
    /// a positive turn. Give it a folder with no
    /// front-panel.bin to prove the profile is not involved.
    #[test]
    #[ignore = "requires ICOM7610_FLASH; run with --nocapture"]
    fn the_front_cpu_program_drives_the_dial_and_keys() {
        let s = Session::start();
        s.wait(40.0);
        let home = s.frequency();
        s.wait(3.0);
        assert!(s.frequency() == home, "frequency moved with no input");
        s.turn("MAIN_DIAL", 5);
        let turned = s.frequency();
        assert!(turned != home, "five dial detents did not change the frequency");
        s.turn("MAIN_DIAL", -5);
        assert!(s.frequency() == home, "five detents back did not restore it");
        s.key("BAND_7");
        assert!(s.frequency() != home, "the 7 MHz band key did nothing");
        s.key("BAND_14");
        assert!(s.frequency() == home, "the 14 MHz band key did not return");
        // MENU (the end of KI1's resistor chain) opens the menu screen
        // over the operate screen; EXIT closes it again.
        let screen = s.crop(0..800, 0..480);
        s.key("MENU");
        assert!(s.crop(0..800, 0..480) != screen, "MENU did nothing");
        s.key("EXIT");
        assert!(s.crop(0..800, 0..480) == screen, "EXIT did not close the menu");
        // TWIN PBT (Basic Manual 4-3): the inner ring is PBT1, the outer
        // PBT2. Holding FILTER opens the FILTER screen, which draws a bar
        // for each, PBT1's row above PBT2's, so which ring moves which PBT
        // is read off the radio's own screen; a bar moving right is that
        // edge moving up (SFT goes positive, BW narrows).
        let bar = |y: usize| {
            let row = s.crop(153..438, y..y + 1);
            let lit: Vec<usize> = (0..row.len() / 4).filter(|&x| row[x * 4..x * 4 + 3] != [0, 0, 0]).collect();
            lit.iter().sum::<usize>() as f64 / lit.len().max(1) as f64
        };
        let (pbt1, pbt2) = (|| bar(430), || bar(449));
        s.hold("FILTER", 1.5);
        let (one, two) = (pbt1(), pbt2());
        s.turn("PBT_IN", 5);
        assert!(pbt1() > one, "the inner ring turned up did not move PBT1 up");
        assert!(pbt2() == two, "the inner ring moved PBT2");
        s.turn("PBT_IN", -5);
        assert!(pbt1() == one, "the inner ring back did not restore PBT1");
        s.turn("PBT_OUT", 5);
        assert!(pbt2() > two, "the outer ring turned up did not move PBT2 up");
        assert!(pbt1() == one, "the outer ring moved PBT1");
        // One spin through the centre stops there: Main (or the Front
        // CPU program) holds PBT at centre for the rest of a continuous
        // turn, observed on 1.45, so going past it takes two turns.
        s.turn("PBT_OUT", -10);
        assert!(pbt2() == two, "a spin from +5 to -5 did not stop at the centre");
        s.turn("PBT_OUT", -5);
        assert!(pbt2() < two, "the outer ring turned down did not move PBT2 down");
        s.turn("PBT_OUT", 5);
        assert!(pbt2() == two, "PBT2 not back at centre");
        s.key("EXIT");
        assert!(s.crop(0..800, 0..480) == screen, "EXIT did not close the FILTER screen");
    }

    /// Touch goes through the Front CPU program too: it reads IC251 (the
    /// UC6528 model) and reports the position to Main, which hit-tests it.
    /// ATT and AGC are soft keys in the operate screen's left-hand column
    /// (see a snapshot); tapping ATT twice must change its
    /// key both times (it steps through its settings), tapping AGC must
    /// change AGC's and leave ATT's alone, and none of it may move the
    /// frequency. Pixels are compared, not read. No front-panel.bin is
    /// involved: the app no longer reads one.
    #[test]
    #[ignore = "requires ICOM7610_FLASH; run with --nocapture"]
    fn a_tap_reaches_main_through_the_front_cpu() {
        let s = Session::start();
        s.wait(40.0);
        let att = || s.crop(4..82, 132..188);
        let agc = || s.crop(4..82, 256..312);
        let (home, att0, agc0) = (s.frequency(), att(), agc());
        s.tap(40, 160);
        let att1 = att();
        assert!(att1 != att0, "tapping ATT did not change it");
        s.tap(40, 160);
        assert!(att() != att1 && att() != att0, "a second ATT tap did not step it again");
        let att2 = att();
        s.tap(40, 284);
        assert!(agc() != agc0, "tapping AGC did not change it");
        assert!(att() == att2, "tapping AGC changed ATT");
        assert!(s.frequency() == home, "taps moved the frequency");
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
