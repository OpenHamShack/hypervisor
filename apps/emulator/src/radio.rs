//! Which radio the window runs, and everything that differs between them.
//!
//! The user picks the radio; the app never guesses it from the file. The
//! only structural fact a flat dump offers is its size, and the IC-705 and
//! IC-9700 both have 16 MiB main flashes, so telling them apart would mean
//! looking for something of Icom's inside the image - exactly what a
//! bring-your-own-firmware app must not carry. Size is still used, but only
//! to word a refusal helpfully ("8 MiB is the IC-7300's size").
//!
//! Every per-radio fact - memory map, reset state, which files sit beside
//! the flash, the front-panel tables, the LCD size - comes from that
//! radio's own crate (its `pchost` module and `fpctl` tables), never from
//! another radio's. The app adds only policy: file names and messages.
use parts::fpctl::{Kind, Tables};
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    Ic705,
    Ic7300,
    Ic9700,
    /// Two Cortex-A9s (Main and SUB/display), cooperatively stepped; never
    /// reaches `Loaded` below, which assumes one CPU. The worker runs it
    /// through `crate::ic7610` instead - see that module's doc comment.
    Ic7610,
}

impl Model {
    pub const ALL: [Model; 4] = [Model::Ic705, Model::Ic7300, Model::Ic9700, Model::Ic7610];

    /// The settings file's spelling.
    pub fn key(self) -> &'static str {
        match self {
            Model::Ic705 => "ic705",
            Model::Ic7300 => "ic7300",
            Model::Ic9700 => "ic9700",
            Model::Ic7610 => "ic7610",
        }
    }
    /// A settings file from before the selector existed only ever ran the
    /// IC-705, so a missing or unknown key means that, not "none".
    pub fn parse(key: &str) -> Model {
        Model::ALL
            .into_iter()
            .find(|m| m.key() == key)
            .unwrap_or(Model::Ic705)
    }
    pub fn label(self) -> &'static str {
        match self {
            Model::Ic705 => "IC-705",
            Model::Ic7300 => "IC-7300",
            Model::Ic9700 => "IC-9700",
            Model::Ic7610 => "IC-7610",
        }
    }
    /// The radio's default CI-V address, which the emulator's own reads
    /// (interfaces::ask) are sent to. A user who changes it in the radio's
    /// menu loses the Receiver's tuning until it is changed back.
    pub fn civ(self) -> u8 {
        match self {
            Model::Ic705 => 0xa4,
            Model::Ic7300 => 0x94,
            Model::Ic9700 => 0xa2,
            Model::Ic7610 => 0x98,
        }
    }
    /// Whether the worker must step two CPUs cooperatively (`crate::ic7610`)
    /// rather than one (`Loaded`/`new_engine` below).
    pub fn is_dual(self) -> bool {
        matches!(self, Model::Ic7610)
    }

    /// The radio's own front-panel control table (`parts::fpctl`), as the
    /// Pi's control socket serves it: key, encoder and pot ids and names.
    pub fn tables(self) -> &'static Tables {
        match self {
            Model::Ic705 => &ic705::fpctl::TABLES,
            Model::Ic7300 => &ic7300::fpctl::TABLES,
            Model::Ic9700 => &ic9700::fpctl::TABLES,
            Model::Ic7610 => &ic7610::fpctl::TABLES,
        }
    }
    /// The main tuning dial's encoder id. Every radio here names it
    /// MAIN_DIAL; how many board counts one turn makes is the radio's own
    /// business (the 9700's panel scales a count to a detent).
    pub fn main_dial(self) -> usize {
        self.tables()
            .lookup(Kind::Encoder, "MAIN_DIAL")
            .expect("every radio has a MAIN_DIAL")
    }
    /// The panel the firmware drives, in pixels.
    pub fn lcd_size(self) -> (usize, usize) {
        let (w, h) = match self {
            Model::Ic705 => (ic705::LCD_WIDTH, ic705::LCD_HEIGHT),
            Model::Ic7300 => (ic7300::LCD_WIDTH, ic7300::LCD_HEIGHT),
            Model::Ic9700 => (ic9700::LCD_WIDTH, ic9700::LCD_HEIGHT),
            Model::Ic7610 => (ic7610::pchost::LCD_WIDTH as u32, ic7610::pchost::LCD_HEIGHT as u32),
        };
        (w as usize, h as usize)
    }
    /// The main flash's exact size, from the radio's pchost memory map.
    pub fn flash_bytes(self) -> usize {
        match self {
            Model::Ic705 => ic705::pchost::FLASH.1,
            Model::Ic7300 => ic7300::pchost::FLASH.1,
            Model::Ic9700 => ic9700::pchost::FLASH.1,
            Model::Ic7610 => ic7610::pchost::FLASH.1,
        }
    }
    /// What to tell a user the first time a new radio comes up, about
    /// getting its scope on screen; None where nothing needs saying.
    ///
    /// Both radios here start with no scope, and that is the firmware's
    /// own choice, not the emulator's: checked 30 Dec 2026, not guessed.
    /// - The IC-7610 (1.45) keeps its scope switch off from blank, and its
    ///   own SET > Others > Reset > All Reset - "returns all settings to
    ///   their factory defaults", says Icom's manual - writes off too: the
    ///   EEPROM after an All Reset holds the same scope byte as a blank
    ///   radio's first start, whether the scope was on before it or not.
    /// - The IC-9700 (E1.50) starts in Dualwatch (both bands shown), and
    ///   Icom's manual says the mini scope "cannot be used when the
    ///   Dualwatch function is ON", so a short M.SCOPE push does nothing,
    ///   as on the radio. Ended Dualwatch (hold the lower AF knob), the
    ///   same push draws the mini scope. A hold opens the full scope
    ///   either way; how long a hold is depends on the clock (under 0.8 s
    ///   on Faithful, about 2 s on Fastest), so the words say "until".
    /// The IC-705 and IC-7300 were not checked, so they say nothing.
    pub fn new_radio_scope_tip(self) -> Option<&'static str> {
        match self {
            Model::Ic7610 => Some(
                "A new IC-7610 starts with its scope switched off, as Icom's factory reset leaves it: \
                 push M.SCOPE (or press S) to show it. The radio remembers.",
            ),
            Model::Ic9700 => Some(
                "A new IC-9700 shows both bands (Dualwatch), and then has no mini scope: hold M.SCOPE \
                 (or S) until the spectrum scope opens. For the mini scope, end Dualwatch by holding \
                 the lower AF knob, then push M.SCOPE.",
            ),
            Model::Ic705 | Model::Ic7300 => None,
        }
    }
    /// What the firmware field asks for: Icom's update as downloaded. The
    /// developer route (a flat flash and its companions,
    /// apps/emulator/README.md) is still accepted but not advertised here.
    pub fn flash_hint(self) -> &'static str {
        match self {
            Model::Ic705 => "Icom's IC-705 firmware update: the .zip, or the .dat inside it",
            Model::Ic7300 => "Icom's IC-7300 firmware update: the .zip, or the .dat inside it",
            Model::Ic9700 => "Icom's IC-9700 firmware update: the .zip, or the .dat inside it",
            Model::Ic7610 => "Icom's IC-7610 firmware update: the .zip, or the .dat inside it",
        }
    }
}

/// One loaded radio: the radio's own pchost `Host` and the memory it and
/// the CPU engine share. Field order is drop order: the Host (and the
/// Board's raw pointers into the memory) goes before the memory does.
pub struct Loaded {
    pub model: Model,
    host: Host,
    /// (guest base, bytes) for every span the CPU engine maps directly.
    /// Boxed slices: their addresses stay put however `Loaded` moves.
    memories: Vec<(u32, Box<[u8]>)>,
    /// The IC-705's FPGA flash; the Board borrows it for its lifetime.
    _aux: Option<Box<[u8]>>,
    /// The IC-9700's virtual cable and router (DHCP, ARP) on its Ethernet
    /// port, one per power-on like the Board.
    cable: Box<ic9700::lan::Cable>,
}

enum Host {
    Ic705(Box<ic705::pchost::Host>),
    Ic7300(Box<ic7300::pchost::Host>),
    Ic9700(Box<ic9700::pchost::Host>),
}

fn read(path: &Path) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))
}

/// Which radios use a flash of this size, for a refusal that says what the
/// file probably is. Structural only: nothing inside the file is read.
fn sized_for(len: usize) -> String {
    let fits: Vec<_> = Model::ALL
        .into_iter()
        .filter(|m| m.flash_bytes() == len)
        .map(Model::label)
        .collect();
    if fits.is_empty() {
        String::new()
    } else {
        format!(" (that is the {} flash size)", fits.join("/"))
    }
}

impl Loaded {
    /// Read the flash and whatever the radio needs beside it, and build the
    /// production Board over the result. Every input is the user's own; a
    /// missing or wrong-sized one is refused with what was expected.
    /// `eeprom`: the app's kept EEPROM for an imported update
    /// (crate::firmware), already the radio's size; `None` reads the
    /// developer layout's file beside the flash instead.
    pub fn open(model: Model, flash_path: &Path, eeprom: Option<Vec<u8>>) -> Result<Loaded, String> {
        let image = read(flash_path)?;
        if image.len() != model.flash_bytes() {
            return Err(format!(
                "{}: the {} needs a {} MiB flat main flash, this is {} bytes{}",
                flash_path.display(),
                model.label(),
                model.flash_bytes() >> 20,
                image.len(),
                sized_for(image.len())
            ));
        }
        let companion = match (model, eeprom) {
            (Model::Ic705, kept) => {
                let aux_path = flash_path.with_file_name("fpga-flash.bin");
                let aux = read(&aux_path)?;
                if aux.len() > ic705::pchost::AUX_BYTES {
                    return Err("FPGA flash is larger than 2 MiB".into());
                }
                return Ok(Loaded::build(model, image.into_boxed_slice(), &aux, &kept.unwrap_or_default()));
            }
            (Model::Ic7300 | Model::Ic9700, Some(kept)) => {
                let mut kept = kept;
                if model == Model::Ic9700 {
                    // As below: come up operating. An erased EEPROM already
                    // has the bit set; this only matters after the user
                    // switched the radio off in the window.
                    ic9700::pchost::power_on_settings(&mut kept);
                }
                kept
            }
            (Model::Ic7300, None) => {
                let eeprom_path = flash_path.with_file_name("eeprom.img");
                let eeprom = read(&eeprom_path)?;
                if eeprom.len() != ic7300::pchost::EEPROM_BYTES {
                    return Err(format!(
                        "{}: expected a {} KiB physical EEPROM image",
                        eeprom_path.display(),
                        ic7300::pchost::EEPROM_BYTES >> 10
                    ));
                }
                eeprom
            }
            (Model::Ic9700, None) => {
                let mut settings = ic9700_settings(flash_path)?;
                // As pc_run does: come up operating, not in standby. The
                // user's file on disk is never written.
                ic9700::pchost::power_on_settings(&mut settings);
                settings
            }
            (Model::Ic7610, _) => {
                unreachable!("the IC-7610 runs through crate::ic7610, never radio::Loaded")
            }
        };
        Ok(Loaded::build(model, image.into_boxed_slice(), &companion, &[]))
    }

    /// The production Board over an already-validated flash and the one
    /// companion each radio takes: the IC-705's FPGA flash contents, or the
    /// IC-7300's / IC-9700's raw EEPROM image. `eeprom_705`: the IC-705's
    /// EEPROM, which is not its companion (empty: the Board's blank parts).
    fn build(model: Model, mut flash: Box<[u8]>, companion: &[u8], eeprom_705: &[u8]) -> Loaded {
        match model {
            Model::Ic705 => {
                use ic705::pchost as p;
                let mut aux = vec![0u8; p::AUX_BYTES].into_boxed_slice();
                aux[..companion.len()].copy_from_slice(companion);
                let mut ram = vec![0u8; p::RAM.1].into_boxed_slice();
                let host = p::new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), aux.as_mut_ptr(), eeprom_705);
                Loaded {
                    model,
                    host: Host::Ic705(Box::new(host)),
                    memories: vec![(p::FLASH.0, flash), (p::RAM.0, ram)],
                    _aux: Some(aux),
                    cable: Box::default(),
                }
            }
            Model::Ic7300 => {
                use ic7300::pchost as p;
                let mut ram = vec![0u8; p::RAM.1].into_boxed_slice();
                let host = p::new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), companion);
                Loaded {
                    model,
                    host: Host::Ic7300(Box::new(host)),
                    memories: vec![(p::FLASH.0, flash), (p::RAM.0, ram)],
                    _aux: None,
                    cable: Box::default(),
                }
            }
            Model::Ic9700 => {
                use ic9700::pchost as p;
                let mut ram = vec![0u8; p::RAM.1].into_boxed_slice();
                let mut ext = vec![0u8; p::EXT_RAM.1].into_boxed_slice();
                let host = p::new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), ext.as_mut_ptr(), companion);
                Loaded {
                    model,
                    host: Host::Ic9700(Box::new(host)),
                    memories: vec![(p::FLASH.0, flash), (p::RAM.0, ram), (p::EXT_RAM.0, ext)],
                    _aux: None,
                    cable: Box::default(),
                }
            }
            Model::Ic7610 => {
                unreachable!("the IC-7610 runs through crate::ic7610, never radio::Loaded")
            }
        }
    }

    /// The EEPROM as the guest has left it, raw, for the app to keep
    /// (crate::firmware): the same form and size `open` takes.
    pub fn eeprom(&self) -> Vec<u8> {
        match &self.host {
            Host::Ic705(h) => {
                let mut out = vec![0; ic705::board::EEPROM_BYTES];
                ic705::pchost::eeprom(h, &mut out);
                out
            }
            Host::Ic7300(h) => ic7300::pchost::eeprom(h).to_vec(),
            Host::Ic9700(h) => ic9700::pchost::eeprom(h),
        }
    }

    /// The unit versions a release's main program checks at power-up,
    /// from its update header (crate::firmware::Release::units, in header
    /// order). Each radio's models default to one late release's units;
    /// without these an older release finds a newer unit than it was
    /// built with and puts up "... firmware is wrong version" over the
    /// operate screen. The header layouts (icomfw's container.rs):
    /// - IC-705: the main program's own version and region ("4.52-E00"),
    ///   a field this ignores, the sub CPU's ("1.20-E00", empty in Japanese
    ///   builds, which carry no sub CPU image: the sub CPU then reports the
    ///   region from the first field), the DV DSP's, and the IF DSP's
    ///   identity records 0, 2 and 1 (J1.08, the one release whose last
    ///   two differ, wants them that way round).
    /// - IC-7300: DSP Program, DSP Data, FPGA.
    /// - IC-9700: a field this ignores, the SUB CPU's version and region
    ///   ("2.10-E00", empty in Japanese builds), the DV DSP's, the FPGA's.
    /// The IC-705 WLAN module's firmware, PHY and NWP versions the
    /// release's main program expects (firmware::Release::wlan_versions).
    /// Other radios have no such module here and ignore it.
    pub fn set_wlan_versions(&mut self, versions: [u8; 12]) {
        if let Host::Ic705(h) = &mut self.host {
            ic705::pchost::set_wlan_versions(h, versions);
        }
    }

    pub fn set_release_units(&mut self, units: &[String]) {
        match (&mut self.host, units) {
            (Host::Ic705(h), [main, _, sub, dv, if0, if1, if2, ..]) => {
                let region = main.as_bytes().get(5).copied().filter(|r| r.is_ascii_uppercase());
                ic705::pchost::set_release_units(h, sub, region, dv, [if0, if2, if1]);
            }
            (Host::Ic7300(h), [program, data, fpga, ..]) => {
                ic7300::pchost::set_release_units(h, program, data, fpga);
            }
            (Host::Ic9700(h), [_, region, dsp, fpga, ..]) => {
                let sub = if region.is_empty() { "2.10-J00" } else { region.as_str() };
                ic9700::pchost::set_release_units(h, &format!("{dsp}-000"), fpga, sub);
            }
            _ => {}
        }
    }

    /// Guest RAM span `base..` for a test to fill, as the CPU would.
    #[cfg(test)]
    fn ram_mut(&mut self, base: u32) -> &mut [u8] {
        &mut self.memories.iter_mut().find(|(b, _)| *b == base).expect("a RAM span").1
    }

    /// Every span the CPU engine maps as plain memory: (base, pointer,
    /// bytes). The pointers stay valid for as long as `self` lives.
    pub fn memories(&mut self) -> impl Iterator<Item = (u32, *mut u8, usize)> + '_ {
        self.memories
            .iter_mut()
            .map(|(base, m)| (*base, m.as_mut_ptr(), m.len()))
    }
    /// Guest-visible RAM spans, for decoding the LCD planes out of them.
    pub fn ram_regions(&self) -> Vec<(u32, &[u8])> {
        let flash = match self.model {
            Model::Ic705 => ic705::pchost::FLASH.0,
            Model::Ic7300 => ic7300::pchost::FLASH.0,
            Model::Ic9700 => ic9700::pchost::FLASH.0,
            Model::Ic7610 => unreachable!("the IC-7610 runs through crate::ic7610, never radio::Loaded"),
        };
        self.memories
            .iter()
            .filter(|(base, _)| *base != flash)
            .map(|(base, m)| (*base, &m[..]))
            .collect()
    }
    pub fn reset_state(&self) -> (u32, u32) {
        match self.model {
            Model::Ic705 => (ic705::pchost::RESET_PC, ic705::pchost::RESET_CPSR),
            Model::Ic7300 => (ic7300::pchost::RESET_PC, ic7300::pchost::RESET_CPSR),
            Model::Ic9700 => (ic9700::pchost::RESET_PC, ic9700::pchost::RESET_CPSR),
            Model::Ic7610 => unreachable!("the IC-7610 runs through crate::ic7610, never radio::Loaded"),
        }
    }
    /// Tell the board the guest clock it is being run at. Only the 9700
    /// needs it: at slow clocks its 250 us MTU service interrupt starves the
    /// UI (notes/pc-rtf.md, "IC-9700 fast-clock fix"), so the board scales
    /// that service to the CPU work actually done. Call it again, with the
    /// guest time `now_ns`, whenever the clock changes, or a speed switch
    /// would leave the old budget in place.
    pub fn set_instruction_ns(&mut self, now_ns: u64, ns: u64) {
        if let Host::Ic9700(h) = &mut self.host {
            h.board.set_main_work_clock(now_ns, ns.clamp(1, u32::MAX as u64) as u32);
        }
    }
    pub fn panel_key(&mut self, ns: u64, id: usize, down: bool) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::panel_key(h, ns, id, down),
            Host::Ic7300(h) => ic7300::pchost::panel_key(h, ns, id, down),
            Host::Ic9700(h) => ic9700::pchost::panel_key(h, ns, id, down),
        }
    }
    pub fn panel_turn(&mut self, ns: u64, id: usize, n: i32) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::panel_turn(h, ns, id, n),
            Host::Ic7300(h) => ic7300::pchost::panel_turn(h, ns, id, n),
            Host::Ic9700(h) => ic9700::pchost::panel_turn(h, ns, id, n),
        }
    }
    pub fn panel_touch(&mut self, ns: u64, at: Option<(i32, i32)>) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::panel_touch(h, ns, at),
            Host::Ic7300(h) => ic7300::pchost::panel_touch(h, ns, at),
            Host::Ic9700(h) => ic9700::pchost::panel_touch(h, ns, at),
        }
    }
    pub fn panel_pot(&mut self, ns: u64, id: usize, value: u8) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::panel_pot(h, ns, id, value),
            Host::Ic7300(h) => ic7300::pchost::panel_pot(h, ns, id, value),
            Host::Ic9700(h) => ic9700::pchost::panel_pot(h, ns, id, value),
        }
    }
    pub fn panel_pot_value(&mut self, id: usize) -> Option<u8> {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::panel_pot_value(h, id),
            Host::Ic7300(h) => ic7300::pchost::panel_pot_value(h, id),
            Host::Ic9700(h) => ic9700::pchost::panel_pot_value(h, id),
        }
    }
    pub fn panel_leds(&mut self) -> radio3d::leds::Leds {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::panel_leds(h),
            Host::Ic7300(h) => ic7300::pchost::panel_leds(h),
            Host::Ic9700(h) => ic9700::pchost::panel_leds(h),
        }
    }
    /// Speaker PCM since the last call. Only the IC-705's Board has a host
    /// speaker sink so far; the other two simply have none to drain.
    pub fn pcm(&mut self, out: &mut [i16]) -> usize {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::pcm(h, out),
            Host::Ic7300(h) => ic7300::pchost::pcm(h, out),
            Host::Ic9700(h) => ic9700::pchost::pcm(h, out),
        }
    }
    /// One VDC5 scanout register, read through the radio's Board.
    pub fn lcd_register(&mut self, ns: u64, addr: u32) -> u32 {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::lcd_register(h, ns, addr),
            Host::Ic7300(h) => ic7300::pchost::lcd_register(h, ns, addr),
            Host::Ic9700(h) => ic9700::pchost::lcd_register(h, ns, addr),
        }
    }
    /// Read every scanout register `lcd::capture` needs and decode the
    /// screen; `None` while no plane is enabled yet.
    pub fn lcd_frame(&mut self, ns: u64) -> Result<Option<Vec<u8>>, String> {
        let values: Vec<u32> = crate::lcd::register_addresses()
            .map(|a| self.lcd_register(ns, a))
            .collect();
        let size = self.model.lcd_size();
        crate::lcd::capture(&values, &self.ram_regions(), size)
    }
}

/// The 9700's two EEPROMs as four raw 64 KiB halves: `eeprom.img` beside
/// the flash if there is one (all four in device order), else the layout
/// tools/ic9700_pc_rtf.sh's pc_run reads, `eebackup/seed/seed{0..3}.bin`.
fn ic9700_settings(flash_path: &Path) -> Result<Vec<u8>, String> {
    let whole = flash_path.with_file_name("eeprom.img");
    let settings = if whole.exists() {
        read(&whole)?
    } else {
        let seed = flash_path
            .parent()
            .unwrap_or(Path::new("."))
            .join("eebackup/seed");
        let mut settings = Vec::new();
        for n in 0..4 {
            let path = seed.join(format!("seed{n}.bin"));
            let half = read(&path).map_err(|e| {
                format!("{e} (the IC-9700 needs eeprom.img or eebackup/seed/ beside its flash)")
            })?;
            if half.len() != ic9700::eeprom::HALF {
                return Err(format!("{}: expected a 64 KiB EEPROM half", path.display()));
            }
            settings.extend(half);
        }
        settings
    };
    if settings.len() != ic9700::pchost::EEPROM_BYTES {
        return Err(format!(
            "{}: expected four raw EEPROM halves ({} KiB)",
            whole.display(),
            ic9700::pchost::EEPROM_BYTES >> 10
        ));
    }
    Ok(settings)
}

impl armhost::Machine for Loaded {
    fn read(&mut self, now_ns: u64, addr: u32, size: u8) -> u32 {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::read(h, now_ns, addr, size),
            Host::Ic7300(h) => ic7300::pchost::read(h, now_ns, addr, size),
            Host::Ic9700(h) => ic9700::pchost::read(h, now_ns, addr, size),
        }
    }
    /// The boot's busy-wait polls of OSTM, answered without the full read
    /// or reading back the line and the next event (`rza1::Soc::
    /// quiet_read` says why that is the same read). pc_run always had
    /// this; the app did not until 29 Dec 2026, and its boots and the 2 ns
    /// clocks paid for it: 9 to 13% of the worker's time over the first
    /// guest seconds, where most of these reads fall (notes/pc-rtf.md).
    /// Nothing changes on the operate screen, which polls no timer.
    fn read_quiet(&mut self, now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        match &mut self.host {
            Host::Ic705(h) => h.board.quiet_read(now_ns, addr, size),
            Host::Ic7300(h) => h.board.quiet_read(now_ns, addr, size),
            Host::Ic9700(h) => h.board.quiet_read(now_ns, addr, size),
        }
    }
    /// The GIC's registers, straight to the controller: each interrupt is
    /// an IAR read, an RPR read and an EOIR write, and every priority-mask
    /// write is read back, which made them 25-37% of every device access
    /// on the operate screen (notes/pc-rtf.md). Each Board says why its
    /// own `read` does nothing more for them (`gic_read`).
    fn read_irq_only(&mut self, _now_ns: u64, addr: u32, size: u8) -> Option<u32> {
        match &mut self.host {
            Host::Ic705(h) => h.board.gic_read(addr, size),
            Host::Ic7300(h) => h.board.gic_read(addr, size),
            Host::Ic9700(h) => h.board.gic_read(addr, size),
        }
    }
    fn write_irq_only(&mut self, _now_ns: u64, addr: u32, size: u8, value: u32) -> bool {
        match &mut self.host {
            Host::Ic705(h) => h.board.gic_write(addr, size, value),
            Host::Ic7300(h) => h.board.gic_write(addr, size, value),
            Host::Ic9700(h) => h.board.gic_write(addr, size, value),
        }
    }
    fn write(&mut self, now_ns: u64, addr: u32, size: u8, value: u32) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::write(h, now_ns, addr, size, value),
            Host::Ic7300(h) => ic7300::pchost::write(h, now_ns, addr, size, value),
            Host::Ic9700(h) => ic9700::pchost::write(h, now_ns, addr, size, value),
        }
    }
    fn tick(&mut self, now_ns: u64) {
        match &mut self.host {
            Host::Ic705(h) => {
                ic705::pchost::tick(h, now_ns);
            }
            Host::Ic7300(h) => {
                ic7300::pchost::tick(h, now_ns);
            }
            Host::Ic9700(h) => {
                ic9700::pchost::tick(h, now_ns);
            }
        }
    }
    fn irq_line(&self) -> bool {
        match &self.host {
            Host::Ic705(h) => ic705::pchost::irq(h),
            Host::Ic7300(h) => ic7300::pchost::irq(h),
            Host::Ic9700(h) => ic9700::pchost::irq(h),
        }
    }
    fn next_event_ns(&self) -> u64 {
        match &self.host {
            Host::Ic705(h) => ic705::pchost::next_event_ns(h),
            Host::Ic7300(h) => ic7300::pchost::next_event_ns(h),
            Host::Ic9700(h) => ic9700::pchost::next_event_ns(h),
        }
    }
    /// The 9700's Board latches the first access it has no model for, and
    /// pc_run stops there; so does the app, with the same wording, rather
    /// than running on into a radio that is no longer the real one.
    fn fault(&self) -> Option<String> {
        let Host::Ic9700(h) = &self.host else { return None };
        let fault = ic9700::pchost::fault(h);
        (fault != 0).then(|| {
            format!(
                "unmodelled MMIO {} at {:08x}",
                if fault & (1 << 33) != 0 { "write" } else { "read" },
                fault as u32
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every key a tip tells the user to press is one the radio has, and
    /// is on the keyboard key the tip names.
    #[test]
    fn a_scope_tip_names_keys_the_radio_has() {
        use crate::keyboard::{Key, panel};
        for m in Model::ALL {
            let Some(tip) = m.new_radio_scope_tip() else { continue };
            let scope = m.tables().lookup(Kind::Key, "M_SCOPE").expect("a radio with a scope tip has M.SCOPE");
            assert!(tip.contains("M.SCOPE") && (tip.contains("(or press S)") || tip.contains("(or S)")), "{tip}");
            assert_eq!(panel(m.tables(), Key::S), Some(scope), "{}: S is M.SCOPE", m.label());
            if tip.contains("lower AF knob") {
                assert!(m.tables().lookup(Kind::Key, "SUB_PUSH").is_some(), "{}", m.label());
            }
        }
        assert!(Model::Ic7610.new_radio_scope_tip().is_some() && Model::Ic9700.new_radio_scope_tip().is_some());
    }

    #[test]
    fn every_radio_round_trips_through_its_settings_key() {
        for m in Model::ALL {
            assert_eq!(Model::parse(m.key()), m);
        }
        // A pre-selector settings file only ever ran the 705.
        assert_eq!(Model::parse(""), Model::Ic705);
        assert_eq!(Model::parse("nonsense"), Model::Ic705);
    }

    #[test]
    fn every_radio_has_a_main_dial_encoder_and_its_own_tables() {
        let mut names = std::collections::HashSet::new();
        for m in Model::ALL {
            let t = m.tables();
            assert!(names.insert(t.radio), "{} shares another radio's tables", m.label());
            assert!(m.main_dial() < t.encoders.len());
            assert_eq!(t.encoders[m.main_dial()], "MAIN_DIAL");
        }
    }

    /// Models `Loaded` (this module) can build: one CPU engine, one Board.
    /// The IC-7610's two CPUs are built and run through `crate::ic7610`
    /// instead (see `Model::is_dual`), so the tests below that exercise
    /// `Loaded` directly stick to these three; `crate::ic7610` has its own
    /// equivalents for the fourth.
    const SINGLE_CPU: [Model; 3] = [Model::Ic705, Model::Ic7300, Model::Ic9700];

    /// Every on-screen panel button is one of the radio's real keys, with
    /// its own id, and no two buttons share an id or a name.
    #[test]
    fn every_panel_button_is_a_distinct_valid_key_for_every_radio() {
        for m in Model::ALL {
            let t = m.tables();
            let mut seen = std::collections::HashSet::new();
            for (id, name) in t.keys.iter().enumerate() {
                assert_eq!(t.lookup(Kind::Key, name), Some(id), "{} {name}", m.label());
                assert!(seen.insert(*name), "{} lists {name} twice", m.label());
            }
            assert!(!t.keys.is_empty());
        }
    }

    /// An IC-705 header's unit fields reach the models that report them:
    /// the sub CPU's version, or only the region where a Japanese header
    /// leaves it empty; the DV DSP's; and the IF DSP's three records,
    /// whose last two the header lists the other way round (J1.08, the one
    /// release whose two differ, boots clean only with them swapped).
    #[test]
    fn an_ic705_release_names_the_units_its_main_program_checks() {
        use rza1::spi::SpiTarget;
        fn units(fields: [&str; 7]) -> Vec<String> {
            fields.iter().map(|f| f.to_string()).collect()
        }
        fn reported(radio: &mut Loaded) -> (Vec<u8>, Vec<u8>, Vec<[u8; 3]>) {
            let Host::Ic705(h) = &mut radio.host else { unreachable!() };
            let parts = &mut h.board.parts;
            let sub = parts.sub.status[3..9].to_vec();
            parts.dv.step(ic705::dvdsp::REPORT_AT_NS);
            parts.dv.select(0, 0);
            let n = parts.dv.transfer(0, 0xff) as usize;
            let report: Vec<u8> = (0..n).map(|_| parts.dv.transfer(0, 0xff)).collect();
            parts.dv.deselect(0);
            let mut word = |t: u64, w: u32| {
                let d = &mut parts.ifdsp;
                d.enable(t, true);
                let mut r = [0u8; 4];
                for (k, b) in w.to_be_bytes().into_iter().enumerate() {
                    d.select(t, 0);
                    r[k] = d.transfer(t, b);
                    d.deselect(t);
                }
                d.enable(t, false);
                u32::from_be_bytes(r)
            };
            let records = (0..3u32)
                .map(|rec| {
                    let t = u64::from(rec) * 1_000_000;
                    word(t, 0xe000_0000 | rec << 1);
                    let [_, a, b, c] = word(t + 500_000, 0xffff_ffff).to_be_bytes();
                    [a, b, c]
                })
                .collect();
            (sub, report[9..13].to_vec(), records)
        }
        std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(|| {
                let flash = || vec![0u8; Model::Ic705.flash_bytes()].into_boxed_slice();
                let mut e = Loaded::build(Model::Ic705, flash(), &[], &[]);
                e.set_release_units(&units(["9.87-E00", "1.00-000", "1.19-E00", "1.29", "1.11", "0.10", "1.01"]));
                assert_eq!(reported(&mut e), (b"119E00".to_vec(), b"1.29".to_vec(), vec![*b"111", *b"101", *b"010"]));
                let mut j = Loaded::build(Model::Ic705, flash(), &[], &[]);
                let before = reported(&mut Loaded::build(Model::Ic705, flash(), &[], &[])).0;
                j.set_release_units(&units(["9.87-J00", "1.00-000", "", "1.29", "1.11", "0.10", "1.01"]));
                let sub = reported(&mut j).0;
                assert_eq!((sub[3], &sub[..3], &sub[4..]), (b'J', &before[..3], &before[4..]));
            })
            .unwrap()
            .join()
            .unwrap();
    }

    /// For each radio, a synthetic screen set up the way firmware would:
    /// VDC5 plane registers written through that radio's own Board (with
    /// the module clock started, which the 9700 enforces), an RGB565
    /// framebuffer filled in guest RAM, and the frame decoded by the same
    /// path the window uses. The flash and EEPROM are all zeros: no
    /// firmware is involved, only the Board's register file and the app's
    /// decoder. The IC-9700's plane sits in its SDRAM, the region only it
    /// has, to prove the decoder looks where that radio's memory is.
    #[test]
    fn each_radio_decodes_a_synthetic_framebuffer_through_its_own_board() {
        use armhost::Machine;
        // Boards are large; build them off the 2 MiB test-thread stack, as
        // the app's worker does.
        std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(|| {
                for model in SINGLE_CPU {
                    let companion = match model {
                        Model::Ic705 => vec![],
                        Model::Ic7300 => vec![0; ic7300::pchost::EEPROM_BYTES],
                        Model::Ic9700 => vec![0; ic9700::pchost::EEPROM_BYTES],
                        Model::Ic7610 => unreachable!("not in SINGLE_CPU"),
                    };
                    let flash = vec![0u8; model.flash_bytes()].into_boxed_slice();
                    let mut radio = Loaded::build(model, flash, &companion, &[]);
                    let (w, h) = model.lcd_size();
                    let (base, origin) = match model {
                        Model::Ic705 => (ic705::pchost::RAM.0 + 0x10_0000, ic705::LCD_ORIGIN),
                        Model::Ic7300 => (ic7300::pchost::RAM.0 + 0x10_0000, ic7300::LCD_ORIGIN),
                        Model::Ic9700 => (ic9700::pchost::EXT_RAM.0 + 0x10_0000, ic9700::LCD_ORIGIN),
                        Model::Ic7610 => unreachable!("not in SINGLE_CPU"),
                    };
                    // Left half red, right half blue, top row green.
                    let span = radio
                        .memories
                        .iter()
                        .map(|(b, _)| *b)
                        .filter(|&b| b <= base)
                        .max()
                        .unwrap();
                    let fb = &mut radio.ram_mut(span)[(base - span) as usize..][..w * h * 2];
                    for y in 0..h {
                        for x in 0..w {
                            let px: u16 = if y == 0 { 0x07e0 } else if x < w / 2 { 0xf800 } else { 0x001f };
                            fb[(y * w + x) * 2..][..2].copy_from_slice(&px.to_le_bytes());
                        }
                    }
                    // CPG STBCR9 bit 1 (MSTP91), the CPG's VDC5 channel-0
                    // module-stop bit: inlined rather than read from
                    // `rza1::vdc5` because this crate's `vdc5` module path
                    // is swapped for the IC-7610's own variant (no module-
                    // stop bit at all) by its `ic7610-display` feature,
                    // which this workspace build also turns on - via
                    // `ic7610`'s `pchost` feature, a normal dependency of
                    // this app - so `rza1::vdc5::STBCR9` is not reliably
                    // this constant here. The CPG's own layout (unlike
                    // VDC5's registers) does not depend on which channel
                    // variant is built.
                    const CPG_STBCR9: u32 = 0x438;
                    const STBCR9_VDC50: u8 = 1 << 1;
                    let cpg = rza1::map::CPG_BASE + CPG_STBCR9;
                    radio.write(0, cpg, 1, u32::from(!STBCR9_VDC50));
                    // GR2 (the plane each radio's firmware scans out), the
                    // registers lcd::capture reads, in its order.
                    let gr2 = crate::lcd::BASE + 0x300;
                    for (r, v) in [
                        (4, 1),
                        (12, base),
                        (16, ((w * 2) as u32) << 16),
                        (24, (h as u32 - 1) << 16),
                        (28, (6 << 10) | ((w as u32 - 1) << 16)),
                        (32, 2),
                        (36, origin.1 << 16),
                        (40, origin.0 << 16),
                    ] {
                        radio.write(0, gr2 + r, 4, v);
                    }
                    assert_eq!(radio.fault(), None, "{} refused a VDC5 write", model.label());
                    let screen = radio.lcd_frame(1000).unwrap().expect("GR2 is enabled");
                    assert_eq!(screen.len(), w * h * 4);
                    let at = |x: usize, y: usize| &screen[(y * w + x) * 4..][..4];
                    let name = model.label();
                    assert_eq!(at(0, 0), [0, 255, 0, 255], "{name} top row");
                    assert_eq!(at(w - 1, 0), [0, 255, 0, 255], "{name} top row end");
                    assert_eq!(at(3, 100), [255, 0, 0, 255], "{name} left half");
                    assert_eq!(at(w / 2 - 1, h - 1), [255, 0, 0, 255], "{name} left edge");
                    assert_eq!(at(w / 2, h - 1), [0, 0, 255, 255], "{name} right half");
                    assert_eq!(at(w - 1, 200), [0, 0, 255, 255], "{name} right edge");
                }
            })
            .unwrap()
            .join()
            .unwrap();
    }

    /// The engine's short paths (`read_quiet`, `read_irq_only`,
    /// `write_irq_only`) against the full `read` and `write` on a twin of
    /// each radio's Board, access for access: the same value, the same IRQ
    /// line and the same next event after each, and the line and event are
    /// what the engine keeps instead of reading them back. A short path
    /// that stood aside from everything would pass the comparison, so each
    /// must also have answered.
    #[test]
    fn the_short_paths_give_what_the_full_paths_give_on_every_radio() {
        use armhost::Machine;
        use hv_core::vgic::reg::*;
        std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(|| {
                for model in SINGLE_CPU {
                    let companion = match model {
                        Model::Ic705 => vec![],
                        Model::Ic7300 => vec![0; ic7300::pchost::EEPROM_BYTES],
                        Model::Ic9700 => vec![0; ic9700::pchost::EEPROM_BYTES],
                        Model::Ic7610 => unreachable!("not in SINGLE_CPU"),
                    };
                    let build = || Loaded::build(model, vec![0u8; model.flash_bytes()].into_boxed_slice(), &companion, &[]);
                    let (mut short, mut full) = (build(), build());
                    let name = model.label();
                    let same = |short: &Loaded, full: &Loaded, what: &str| {
                        assert_eq!(short.irq_line(), full.irq_line(), "{name}: IRQ line after {what}");
                        assert_eq!(short.next_event_ns(), full.next_event_ns(), "{name}: next event after {what}");
                    };
                    let (dist, cpu) = (rza1::map::GIC_DIST_BASE, rza1::map::GIC_CPU_BASE);
                    let ostm1 = rza1::map::OSTM0_BASE + rza1::ostm::CHANNEL_STRIDE;
                    let cpg = rza1::map::CPG_BASE;
                    // Every module out of standby; OSTM1 free-running,
                    // matching 1000 counts in, its interrupt enabled at the
                    // distributor, and SGI 3 raised by software. All of it
                    // the full way on both, so the twins start equal.
                    let mut setup = vec![];
                    setup.extend((2..14).map(|n| (cpg + rza1::mstp::stbcr(n), 1, 0)));
                    setup.extend([(ostm1 + 0x20, 4, 2), (ostm1, 4, 1000), (ostm1 + 0x14, 4, 1)]);
                    setup.extend([(dist + ICDDCR, 4, 1), (cpu + ICCICR, 4, 1), (cpu + ICCPMR, 4, 0xf8)]);
                    setup.extend([(dist + ICDISER, 4, 0xffff), (dist + ICDISER + 4, 4, !0), (dist + ICDISER + 8, 4, !0)]);
                    for &(addr, size, value) in &setup {
                        short.write(0, addr, size, value);
                        full.write(0, addr, size, value);
                    }
                    same(&short, &full, "setup");
                    // The interrupt round the firmware makes for each one,
                    // a mask written and read back, and its timer polled,
                    // moved on 97 ns a step past OSTM1's match.
                    let (mut quiet, mut gic) = (0, 0);
                    let mut now = 0;
                    for round in 0..40u32 {
                        let sgi = (2 << 24) | (round % 16);
                        let steps: [(u32, u8, Option<u32>); 8] = [
                            (dist + ICDSGIR, 4, Some(sgi)),
                            (cpu + ICCHPIR, 4, None),
                            (cpu + ICCIAR, 4, None),
                            (cpu + ICCRPR, 4, None),
                            (cpu + ICCPMR, 4, Some(0x80 + (round & 7) * 8)),
                            (cpu + ICCPMR, 4, None),
                            (cpu + ICCEOIR, 4, Some(round % 16)),
                            (ostm1 + 4, 4, None),
                        ];
                        for (addr, size, write) in steps {
                            now += 97;
                            let what = format!("{addr:#x} at {now} ns");
                            match write {
                                Some(v) => {
                                    if short.write_irq_only(now, addr, size, v) {
                                        gic += 1;
                                    } else {
                                        short.write(now, addr, size, v);
                                    }
                                    full.write(now, addr, size, v);
                                }
                                None => {
                                    let v = if let Some(v) = short.read_quiet(now, addr, size) {
                                        quiet += 1;
                                        v
                                    } else if let Some(v) = short.read_irq_only(now, addr, size) {
                                        gic += 1;
                                        v
                                    } else {
                                        short.read(now, addr, size)
                                    };
                                    assert_eq!(v, full.read(now, addr, size), "{name}: {what}");
                                }
                            }
                            same(&short, &full, &what);
                        }
                    }
                    assert_eq!(short.fault(), None, "{name}");
                    assert!(quiet > 0, "{name}: no OSTM poll was answered quietly");
                    assert_eq!(gic, 40 * 7, "{name}: every GIC access on the short path");
                    for addr in [ostm1 + 4, rza1::map::SCIF0_BASE] {
                        assert_eq!(short.read_irq_only(now, addr, 4), None, "{name}: {addr:#x} is not the GIC's");
                    }
                }
            })
            .unwrap()
            .join()
            .unwrap();
    }

    struct Dir(std::path::PathBuf);
    impl Dir {
        fn new(tag: &str) -> Self {
            let d = std::env::temp_dir().join(format!("ohs-radio-{tag}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&d);
            std::fs::create_dir_all(&d).unwrap();
            Self(d)
        }
    }
    impl Drop for Dir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }
    fn open_err(m: Model, p: &Path) -> String {
        match Loaded::open(m, p, None) {
            Ok(_) => panic!("{} accepted {}", m.label(), p.display()),
            Err(e) => e,
        }
    }

    /// Wrong sizes and missing companion files are refused with what was
    /// wanted, before any Board is built. The files are zero-filled, so no
    /// firmware is involved.
    #[test]
    fn refuses_wrong_sizes_and_missing_companions_with_a_useful_message() {
        let dir = Dir::new("refuse");
        let small = dir.0.join("small.bin");
        std::fs::write(&small, vec![0u8; ic7300::pchost::FLASH.1]).unwrap();
        let e = open_err(Model::Ic705, &small);
        assert!(e.contains("16 MiB") && e.contains("IC-7300 flash size"), "{e}");
        // Right size for the 7300, but no eeprom.img beside it.
        assert!(open_err(Model::Ic7300, &small).contains("eeprom.img"));
        let big = dir.0.join("big.bin");
        std::fs::write(&big, vec![0u8; ic9700::pchost::FLASH.1]).unwrap();
        let e = open_err(Model::Ic7300, &big);
        assert!(e.contains("IC-705/IC-9700"), "{e}");
        assert!(open_err(Model::Ic705, &big).contains("fpga-flash.bin"));
        assert!(open_err(Model::Ic9700, &big).contains("eebackup/seed"));
        std::fs::write(dir.0.join("eeprom.img"), vec![0u8; 100]).unwrap();
        assert!(open_err(Model::Ic9700, &big).contains("256 KiB"));
        assert!(open_err(Model::Ic7300, &small).contains("16 KiB"));
    }
}

/// Each radio's USB CI-V port, and the network of the two that have one.
/// The Receiver panel's samples into the radio's own receive path.
impl crate::receiver::Ears for Loaded {
    fn rf_iq(&mut self, slice: &parts::iq::Slice, iq: &[[i16; 2]]) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::rf_iq(h, slice, iq),
            Host::Ic7300(h) => ic7300::pchost::rf_iq(h, slice, iq),
            Host::Ic9700(h) => ic9700::pchost::rf_iq(h, slice, iq),
        }
    }
    fn rf_spectrum(&mut self, ns: u64, start_hz: f64, bin_hz: f64, floor_dbm10: i32, dbm10: &[i16]) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::rf_spectrum(h, ns, start_hz, bin_hz, floor_dbm10, dbm10),
            Host::Ic7300(h) => ic7300::pchost::rf_spectrum(h, ns, start_hz, bin_hz, floor_dbm10, dbm10),
            Host::Ic9700(h) => ic9700::pchost::rf_spectrum(h, ns, start_hz, bin_hz, floor_dbm10, dbm10),
        }
    }
    fn rf_off(&mut self) {
        match &mut self.host {
            Host::Ic705(h) => ic705::pchost::rf_off(h),
            Host::Ic7300(h) => ic7300::pchost::rf_off(h),
            Host::Ic9700(h) => ic9700::pchost::rf_off(h),
        }
    }
}

impl crate::interfaces::Wires for Loaded {
    fn civ_feed(&mut self, wire: crate::interfaces::Wire, data: &[u8]) -> usize {
        match (&mut self.host, wire) {
            (Host::Ic705(h), crate::interfaces::Wire::Usb) => ic705::pchost::civ_feed(h, data),
            (Host::Ic7300(h), crate::interfaces::Wire::Usb) => ic7300::pchost::usb_civ_feed(h, data),
            (Host::Ic9700(h), crate::interfaces::Wire::Usb) => ic9700::pchost::civ_feed(h, data),
            // No such wire on this radio: nothing is listening.
            _ => data.len(),
        }
    }
    fn civ_take(&mut self, wire: crate::interfaces::Wire) -> Option<u8> {
        match (&mut self.host, wire) {
            (Host::Ic705(h), crate::interfaces::Wire::Usb) => ic705::pchost::civ_take(h),
            (Host::Ic7300(h), crate::interfaces::Wire::Usb) => ic7300::pchost::usb_civ_take(h),
            (Host::Ic9700(h), crate::interfaces::Wire::Usb) => ic9700::pchost::civ_take(h),
            _ => None,
        }
    }
    fn net(&mut self, ns: u64, rings: &crate::interfaces::udp::Rings, up: bool) {
        // As often as the Pi's 1 ms service would in this slice, near
        // enough: RS-BA1 audio is about 50 datagrams a second each way.
        const BUDGET: usize = 64;
        match &mut self.host {
            Host::Ic705(h) => {
                let due = rings.config_due.swap(false, std::sync::atomic::Ordering::Relaxed);
                let config = due.then_some(if up { crate::interfaces::udp::STATION } else { [0; 16] });
                ic705::pchost::udp_service(h, ns, config.as_ref(), &rings.from_guest, &rings.to_guest, BUDGET);
            }
            Host::Ic9700(h) => {
                ic9700::pchost::lan_service(h, &mut self.cable, up, &rings.from_guest, &rings.to_guest, BUDGET)
            }
            Host::Ic7300(_) => {}
        }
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
        self.panel_pot(ns, id, value);
    }
    fn pot_value(&mut self, id: usize) -> Option<u8> {
        self.panel_pot_value(id)
    }
    fn leds(&mut self) -> radio3d::leds::Leds {
        self.panel_leds()
    }
    fn in_standby(&mut self) -> bool {
        let soc = match &self.host {
            Host::Ic705(h) => &h.board.soc,
            Host::Ic7300(h) => &h.board.soc,
            Host::Ic9700(h) => &h.board.soc,
        };
        soc.dev.cpg.software_standby()
    }
}
