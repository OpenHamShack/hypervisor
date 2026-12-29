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
    /// What the firmware field asks for.
    pub fn flash_hint(self) -> &'static str {
        match self {
            Model::Ic705 => "16 MiB flat main flash, fpga-flash.bin beside it",
            Model::Ic7300 => "8 MiB flat main flash, eeprom.img (16 KiB) beside it",
            Model::Ic9700 => {
                "16 MiB flat main flash, eeprom.img (256 KiB) or eebackup/seed/ beside it"
            }
            Model::Ic7610 => {
                "16 MiB flat Main flash, with sub-program.bin, sub-flash.bin, \
                 eeprom.img (16 KiB), front-panel.bin and addresses.cfg beside it"
            }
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
    pub fn open(model: Model, flash_path: &Path) -> Result<Loaded, String> {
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
        let companion = match model {
            Model::Ic705 => {
                let aux_path = flash_path.with_file_name("fpga-flash.bin");
                let aux = read(&aux_path)?;
                if aux.len() > ic705::pchost::AUX_BYTES {
                    return Err("FPGA flash is larger than 2 MiB".into());
                }
                aux
            }
            Model::Ic7300 => {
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
            Model::Ic9700 => {
                let mut settings = ic9700_settings(flash_path)?;
                // As pc_run does: come up operating, not in standby. The
                // user's file on disk is never written.
                ic9700::pchost::power_on_settings(&mut settings);
                settings
            }
            Model::Ic7610 => {
                unreachable!("the IC-7610 runs through crate::ic7610, never radio::Loaded")
            }
        };
        Ok(Loaded::build(model, image.into_boxed_slice(), &companion))
    }

    /// The production Board over an already-validated flash and the one
    /// companion each radio takes: the IC-705's FPGA flash contents, or the
    /// IC-7300's / IC-9700's raw EEPROM image.
    fn build(model: Model, mut flash: Box<[u8]>, companion: &[u8]) -> Loaded {
        match model {
            Model::Ic705 => {
                use ic705::pchost as p;
                let mut aux = vec![0u8; p::AUX_BYTES].into_boxed_slice();
                aux[..companion.len()].copy_from_slice(companion);
                let mut ram = vec![0u8; p::RAM.1].into_boxed_slice();
                let host = p::new_host(ram.as_mut_ptr(), flash.as_mut_ptr(), aux.as_mut_ptr(), &[]);
                Loaded {
                    model,
                    host: Host::Ic705(Box::new(host)),
                    memories: vec![(p::FLASH.0, flash), (p::RAM.0, ram)],
                    _aux: Some(aux),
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
                }
            }
            Model::Ic7610 => {
                unreachable!("the IC-7610 runs through crate::ic7610, never radio::Loaded")
            }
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
    /// that service to the CPU work actually done. Call it again whenever the
    /// clock changes, or a speed switch would leave the old budget in place.
    pub fn set_instruction_ns(&mut self, ns: u64) {
        if let Host::Ic9700(h) = &mut self.host {
            h.board.set_main_work_clock(ns.clamp(1, u32::MAX as u64) as u32);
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
                    let mut radio = Loaded::build(model, flash, &companion);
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
        match Loaded::open(m, p) {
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
