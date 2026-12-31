//! Main-CPU board, ported from icom-emu's MIT IC-7610 board models.
//! Main and SUB have independent instances; only CS2 is shared.
use crate::companion::{SCI_BASE, Sci};
use hv_core::i2c::I2cTarget;
#[cfg(feature = "ethernet")]
use hv_core::mdio::MdioTarget;
use hv_core::mmio::{Ctx, Device, GuestMem, IrqSink};
#[cfg(feature = "ethernet")]
use parts::lan8710::{self, Lan8710};
#[cfg(feature = "ethernet")]
use parts::smi::Phy;
use parts::eeprom24::Eeprom24;
use rza1::{spi::SpiTarget, Peers, Soc};
use crate::serial::{Port, Serial};

pub const CS1_BASE: u32 = 0x0400_0000;
pub const CS2_BASE: u32 = 0x0800_0000;
pub const CS2_SIZE: usize = 0x10000;
pub const FONT_BASE: u32 = 0x2086_9c58;
pub const FONT_SIZE: u32 = 0x204;
/// Main's RSPI3, the RF FPGA's control and scope port (rf_scope.rs).
const RF_RSPI: usize = 3;
/// P5_4 selects which receiver an RSPI3 selection is for.
const RF_RECEIVER: (usize, u16) = (5, 1 << 4);
pub const ADC_IRQ: u32 = 170;
const PEER_NS: u64 = 100_000;
/// Main's port pins to the Front CPU (SM 11-8): FPWS, the DISPLAY unit's
/// supply enable, and FRES, its RES#. See `Board::front_lines`.
const FPWS: (u8, u8) = (5, 10);
const FRES: (u8, u8) = (1, 5);
/// Where the RF FPGA's serial flash starts in AUXF slot 1 (`Board::new`).
pub const RF_FLASH_IN_AUX1: usize = 12 << 20;
/// POWER (S501 on the DISPLAY unit, to ground: SM p. 81) reaches Main as
/// PWRK, IC4001 ball A17, which is P1_6 (SM p. 88); the RZ/A1H's pin
/// table (R01UH0403 Table 54.13) gives that pin IRQ6 as its fourth
/// alternative function, the one Main selects before it sleeps. So POWER
/// is P1_6 and IRQ6, active low. IRQ5 was tried here once and is wrong:
/// that line is P2_0's, PDV below, and a press on it woke Main from
/// software standby with no handler armed, so the key did nothing.
const PWRK: (u8, u8) = (1, 6);
const PWRK_IRQ: u32 = 6;
/// PDV, IC4361's detector on the HV supply (SM p. 77), is P2_0, ball L21,
/// with a 47 k pull-down (SM p. 88), and IRQ5 as its sixth alternative
/// function (Table 54.15). High while DC is present, which in this model
/// is always: it is in `Board::new`'s idle-high list, and nothing drives
/// it low. Main reads it before it accepts a press, and after losing DC
/// while on it arms IRQ5 so that the supply's return switches it back on.
const PDV: (u8, u8) = (2, 0);
/// The mailbox byte Main sets after each command word for SUB, and SUB
/// clears once it has taken it; and SUB's IRQ line that follows it.
const COMMAND_FLAG: u32 = 0x4b;
const RZD_IRQI: u32 = 2;
/// P4_11 (CRXD/CBSY) is the [REMOTE] jack's CI-V bus-busy sense. Main
/// 1.45's SCIF3 send path (0x200177cc) re-arms on its backoff and never
/// transmits unless this pin reads 1, so with it at its reset 0 the radio
/// took every command and answered none, not even the first byte. A cross
/// check against another emulator's working 7610 CI-V (25 Dec) found the
/// pin high there. The board-side circuit (jack wiring, any inverting
/// stage, whether incoming data pulls it low) is unconfirmed, so only the
/// certain part is modelled: it reads 1 while nothing drives it.
const CRXD_SENSE: (usize, u16) = (4, 1 << 11);
// Main 1.45: REMOTE is SCIF3; CP2102 CI-V is SCIF6 (unlinked).
// See notes/ic7610-serial.md for the firmware trace and physical link switch.
pub const CIV_SCIF: usize = 3;
pub const CIV_BASE: u32 = 0xe800_8800;
pub const CIV_ADDRESS: u8 = 0x98;
pub const CIV_BYTES: usize = crate::serial::BYTES;

/// The version diodes: which of Icom's versions (Japan, USA, EUR,
/// general export, ...) a radio is, set at the factory by diodes on the
/// main unit, not by the firmware or the EEPROM. The COMM FPGA IC5001
/// scans them as a matrix: Main drives one column at a time, one-hot, in
/// the low byte of `CS2+0x2002`, and reads three rows back in bits 0-2 of
/// `CS2+0x2000` (icom-docs ic7610/hardware.md, "Region versions"). Here a
/// radio's diodes are three row bytes, bit `c` of row `r` set where
/// column `c` meets row `r`.
///
/// Main keeps a copy in its EEPROM, a row per byte from
/// `VERSION_STRAPS_IN_EEPROM` and a zero fourth byte, rewritten when it
/// differs from the diodes, and a new radio's defaults follow the
/// version, the menu language among them. Until 30 Dec 2026 this board
/// had no diodes (every row read 0), which every release takes for a
/// Japanese radio: a new IC-7610 showed SET in Japanese. Run from blank
/// with each version's row-0 pattern, 1.45 gave Japanese menus for two
/// and English for the other three (notes/ic7610.md, "Version diodes").
pub const VERSION_STRAP_ROWS: u32 = CS2_BASE + 0x2000;
pub const VERSION_STRAP_COLUMN: u32 = CS2_BASE + 0x2002;
pub const VERSION_STRAPS_IN_EEPROM: usize = 0x3dc4;
/// A European IC-7610's diodes (EUR, #13 in the service manual): the copy
/// in a real radio's settings file (SET > SD Card > Save Setting carries
/// the EEPROM's copy), from an owner's radio. Of the three English
/// versions, its is the only one whose transmit edges include 135.7 kHz,
/// which the service manual gives EUR alone. Chosen as every new radio's because it is the
/// one whole set of diodes seen on a real radio, and English: Icom's
/// IC-7610 update is one file for every version, so nothing a user
/// imports says which version they have. A radio's later choice of
/// language is its own: SET > Display > Display Language.
pub const EUR_VERSION_STRAPS: [u8; 3] = [0xca, 0xf4, 0xc0];

/// The diodes for the radio whose Main EEPROM is `eeprom`. A new radio
/// (an EEPROM the firmware has not written: erased, every byte the same)
/// is `EUR_VERSION_STRAPS`. A radio in use keeps the diodes its firmware
/// recorded, whatever they are, so a version never changes under its
/// settings: Main would take the change for a different radio and redo
/// its defaults. That is what keeps every IC-7610 started before these
/// diodes existed Japanese, as its owner has been using it.
pub fn version_straps_for(eeprom: &[u8]) -> [u8; 3] {
    let erased = eeprom.iter().all(|&b| Some(&b) == eeprom.first());
    match eeprom.get(VERSION_STRAPS_IN_EEPROM..VERSION_STRAPS_IN_EEPROM + 4) {
        Some(&[a, b, c, 0]) if !erased => [a, b, c],
        _ => EUR_VERSION_STRAPS,
    }
}

/// What `Board::new` returns: a box on the PC host, where a Board must
/// not travel by value (see `Board::new`), and the Board itself on the
/// Pi, which has no allocator.
#[cfg(feature = "pchost")]
pub type Made<T> = alloc::boxed::Box<T>;
#[cfg(not(feature = "pchost"))]
pub type Made<T> = T;
/// `Box::new(literal)` only where `Made` is a box, so the literal is
/// still written straight into the allocation there.
#[cfg(feature = "pchost")]
macro_rules! made { ($e:expr) => { alloc::boxed::Box::new($e) } }
#[cfg(not(feature = "pchost"))]
macro_rules! made { ($e:expr) => { $e } }

/// Main's IC4211, a 16 KiB 24C128 on RIIC0.
/// EEPROM serial/address behaviour comes from the shared 24Cxx part.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Eeprom {
    chip: Eeprom24<16384>,
}
impl Eeprom {
    fn new(image: &[u8]) -> Self {
        let mut chip = Eeprom24::new(0x50, 64, 0);
        // Blank means blank. Picked images carry a private, firmware-generated
        // factory EEPR record. Saved EEPROMs always take precedence in picker.
        chip.load(image);
        Self { chip }
    }
    pub fn contents(&self) -> &[u8] {
        self.chip.contents()
    }
    pub fn take_dirty(&mut self) -> bool {
        self.chip.take_dirty()
    }
}
impl I2cTarget for Eeprom {
    fn start(&mut self, ns: u64, addr: u8, read: bool) -> bool {
        if addr != 0x50 {
            return false;
        }
        self.chip.start(ns, 0x50, read)
    }
    fn write(&mut self, b: u8) -> bool {
        self.chip.write(b)
    }
    fn read(&mut self, ack: bool) -> u8 {
        self.chip.read(ack)
    }
    fn stop(&mut self, ns: u64) {
        self.chip.stop(ns);
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Parts {
    pub eeprom: Eeprom,
    pub power: bool,
    pub audio: crate::audio::Audio,
    pub rf_version: crate::rf_version::RfVersion,
    pub rf_scope: crate::rf_scope::RfScope,
    main: bool,
    /// Main's Ethernet PHY on the controller's MDIO pins, strapped as the
    /// IC-9700's is (MODE 111, PHYAD 0). Only with `ethernet`: the boot
    /// every release has been checked against has none, and hv's image has
    /// nothing to carry frames further.
    #[cfg(feature = "ethernet")]
    pub phy: Phy<Lan8710>,
}
impl Peers for Parts {
    fn spi(&mut self, ch: usize) -> Option<&mut dyn SpiTarget> {
        (self.main && ch == RF_RSPI).then_some(&mut self.rf_scope as &mut dyn SpiTarget)
    }
    fn ssif(&mut self) -> Option<&mut dyn rza1::ssif::SsifPeer> { Some(&mut self.audio) }
    fn i2c(&mut self, channel: usize) -> Option<&mut dyn I2cTarget> {
        (self.main && channel == 0).then_some(&mut self.eeprom as &mut dyn I2cTarget)
    }
    // SUB's controller is never brought up, so only Main's reaches a PHY.
    #[cfg(feature = "ethernet")]
    fn mdio(&mut self) -> Option<&mut dyn MdioTarget> { self.main.then_some(&mut self.phy as &mut dyn MdioTarget) }
}

#[derive(Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct LinkStats {
    pub cs2_ready_reads: u64,
    pub cs2_handshake_writes: u64,
    pub paint_requests: u64,
    pub civ_to_cpu: u64,
    pub civ_from_cpu: u64,
    pub civ_lost: u64,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 8))]
pub struct Board {
    pub soc: Soc,
    pub parts: Parts,
    pub stats: LinkStats,
    /// Capture the Main's exports even though the standalone peer reads
    /// as ready/empty, matching cs2_fpga.c. This is not a second CPU.
    pub mailbox: [u8; CS2_SIZE],
    sci: Sci,
    rf: crate::receive::Link,
    rf_disconnected: bool,
    rf_connected: bool,
    cs1_pos: usize,
    peer_due: u64,
    applied_power: bool,
    serial: [Serial; 2],
    serial_levels: [bool; 2],
    speaker: crate::receive::Speaker,
    display: bool,
    shared_cs2: bool,
    command_tick: Option<u64>,
    /// RZD_IRQI as last driven (display only; see `display_command`).
    rzd_irqi: bool,
    /// Main's version diodes (`VERSION_STRAP_ROWS`).
    version_straps: [u8; 3],
    /// The CPU clock the host runs Main at (`set_main_work_clock`), 0
    /// (physical) until it says; and whether the firmware's Ethernet
    /// receiver was on when the service tick was last timed to it.
    main_instruction_ns: u32,
    main_tick_stretched: bool,
}

impl Board {
    #[cfg(feature = "snapshot")]
    pub fn snapshot_ready(&self) -> Result<(), &'static str> {
        if self.parts.power || !self.sci.snapshot_ready() {
            return Err("snapshot requires released panel controls");
        }
        if self.soc.dev.sdhi0.snapshot_has_card() {
            return Err("snapshot does not support attached guest SD media");
        }
        Ok(())
    }

    /// Returns a `Box` because a `Board` is about 1.4 MiB (`rza1::Soc`
    /// 1.07 MiB, `receive::Link` 220 KiB, the CS2 mailbox 64 KiB) and
    /// rustc copies a struct that size on every by-value move: a
    /// `-> Self` constructor's result, an `if` arm, a `Box::new(..)`
    /// argument. Built this way, `pchost::new_host`'s release frame held
    /// three of them (4.2 MiB, read from its stack probe) and overflowed
    /// the 2 MiB stack of a spawned thread, so only the main thread and
    /// 64 MiB worker threads could create a Board. `Box::new(Self {..})`
    /// is lowered to allocate-then-write, so the Board is never on the
    /// stack; the large temporaries left are the `Soc` on its way in
    /// (`Soc::new`, shared with every radio) and nothing of this crate's.
    ///
    /// Only where there is an allocator: the Pi build (no `pchost`) has
    /// none and keeps the Board in a static `Vm`, written in place by
    /// hv's own `ptr::write`, so there `Made` is the Board itself.
    pub fn new(image: &[u8], _unix: i64, aux: &[&'static [u8]]) -> Made<Self> {
        let mut soc = Soc::new(crate::SOC);
        for (port, mask) in [(0, 0x90), (1, 0xc0), (PDV.0 as usize, 1 << PDV.1), CRXD_SENSE] {
            soc.dev.gpio.set_idle_high(port, mask);
        }
        // SCIF0/1 are clocked command handshakes, not CI-V in this model.
        for ch in [0, 1] {
            soc.dev.scif[ch].set_external_clock_hz(1_000_000);
        }
        soc.dev.scif[1].set_sync_rx_waits_for_data(true);
        soc.dev.scif[CIV_SCIF].set_echo(true);
        soc.dev.gpio.set_clock_pins(4, 1 << 5, crate::SOC.ssif_frame_hz);
        let mut sci = Sci::new();
        if let Some(profile) = aux.get(1).and_then(|data| data.get(8 << 20..(8 << 20) + crate::frontpanel::PROFILE_BYTES)) {
            sci.panel.configure(profile);
        }
        let mut rf_version = crate::rf_version::RfVersion::default();
        // The Pi has two AUXF slots and the 7610 more flashes than that,
        // so the RF FPGA's serial flash rides in slot 1 past the DISPLAY's
        // 8 MiB and the Front CPU profile (tools/pack_image.py --rf-flash).
        // Only its version record is modelled; with none Main says its
        // FPGA is the wrong version, as it would on a radio.
        if let Some(head) = aux.get(1).and_then(|data| data.get(RF_FLASH_IN_AUX1..)) {
            rf_version.set_flash(head);
        }
        made!(Self {
            soc,
            parts: Parts {
                eeprom: Eeprom::new(image),
                power: false,
                audio: crate::audio::Audio::new(),
                rf_version,
                rf_scope: Default::default(),
                main: true,
                #[cfg(feature = "ethernet")]
                phy: Lan8710::phy(lan8710::Straps::default()),
            },
            stats: LinkStats::default(),
            mailbox: [0; CS2_SIZE],
            sci,
            rf: crate::receive::Link::new(),
            rf_disconnected: false,
            rf_connected: false,
            cs1_pos: 0,
            peer_due: PEER_NS,
            applied_power: false,
            serial: core::array::from_fn(|_| Serial::new()),
            serial_levels: [true; 2],
            speaker: crate::receive::Speaker::new(),
            display: false,
            shared_cs2: false,
            command_tick: None,
            rzd_irqi: false,
            version_straps: version_straps_for(image),
            main_instruction_ns: 0,
            main_tick_stretched: false,
        })
    }

    /// SUB owns its SoC, local timers, VDC5 and CS3. Main's provisional
    /// serial/settings/RAM companions must never run against SUB memory.
    pub fn new_display() -> Made<Self> {
        let mut b = Self::new(&[], 0, &[]);
        b.display = true;
        b.parts.main = false;
        b.shared_cs2 = true;
        // Unconnected transverter input is released. D2 1.45 0x20009e7c
        // exports P3_12 at CS2+0x60; Main 0x200a4584 treats a low level
        // as TRV active, adding the transverter offset to both LCD VFOs.
        b.soc.dev.gpio.set_idle_high(3, 1 << 12);
        // RZD_IRQI idles low: SUB senses its rising edge.
        b.soc.dev.extirq.set_pin(RZD_IRQI, false);
        b
    }

    pub fn use_shared_cs2(&mut self) {
        self.shared_cs2 = true;
        self.rf.scope.native = true;
    }

    /// Fit other version diodes (`VERSION_STRAP_ROWS`); `Board::new`
    /// chooses them with `version_straps_for`.
    pub fn set_version_straps(&mut self, rows: [u8; 3]) {
        self.version_straps = rows;
    }

    pub fn version_straps(&self) -> [u8; 3] {
        self.version_straps
    }

    /// The row bits Main reads with `column` driven: a diode joins a
    /// driven column to its row.
    fn strap_rows(&self, column: u8) -> u32 {
        (0..3).filter(|&r| self.version_straps[r] & column != 0).map(|r| 1 << r).sum()
    }

    pub fn is_display(&self) -> bool {
        self.display
    }

    /// Tell Main's board the CPU clock it is run at (guest ns per
    /// instruction), at guest time `now_ns`; safe at any time, running or
    /// not. Main's 250 us service tick is MTU2 channel 3's TGRA, as on the
    /// IC-9700, and it starves the CPU the same way at slow clocks: its
    /// task (priority above the network's) wakes the Network Control
    /// manager every tenth tick, the manager wakes each RS-BA1 server, and
    /// at the PC emulator's 32 ns clock that work alone outruns 250 us.
    /// Nothing then reaches idle priority, which is where Main's Ethernet
    /// link poller runs (a 20 ms BMSR read): auto-negotiation is started
    /// and never looked at again, the link never comes up and UDP 50001
    /// never answers. With Network Control off the same poller had idle
    /// time to spare and found the link within 600 ms.
    ///
    /// Measured on 1.45 with Network Control on, the tick unscaled: the
    /// link poller runs at 8, 12 and 16 ns and never at 24 or 32. So, as
    /// on the 9700, the tick is given the CPU work of the 8 ns clock
    /// between ticks (`max(ns, 8) : 8`, about 31,000 instructions), and
    /// everything faster keeps the physical 250 us. Only this channel:
    /// OSTM (the OS clock), the other timers, SSIF and the peers keep
    /// guest time, so protocol timeouts and audio are unchanged (the
    /// speaker still gets 48,000 samples a guest second at 32 ns). SUB's
    /// board is left as it is: it was not starved, so it keeps real time.
    ///
    /// The stretch waits for the network stack (`follow_network`): boot
    /// counts its own delays in these ticks, so stretching them from
    /// reset made a fresh radio at 32 ns reach its operate screen 6-10
    /// guest seconds later (1.45: by 14 s unstretched, between 20 and
    /// 30 s stretched).
    pub fn set_main_work_clock(&mut self, now_ns: u64, instruction_ns: u32) {
        if self.display {
            return;
        }
        self.main_instruction_ns = instruction_ns;
        self.retime_main_tick(now_ns);
    }

    /// Stretch Main's service tick (`set_main_work_clock`) while the
    /// firmware has its Ethernet receiver on (ECMR.RE), and keep it
    /// physical otherwise. Every release does that once its network task
    /// starts, Network Control on or off (1.03, 1.30 and 1.45: 11.4-11.6
    /// guest s into a fresh boot at 32 ns, 8.7 s on one whose settings
    /// were kept), and the link poller that starved exists only from then
    /// on, so nothing that needs the stretch comes before it. Boot's own
    /// tick-counted delays are over by then: unstretched or stretched from
    /// here, 1.45 shows its operate screen by 14 s. It is a hardware
    /// fact, not anything in the firmware's code, so no release's
    /// addresses are involved; ARSTR or EDMR's reset clears RE and the
    /// tick goes back with it, so a restarted stack is stretched again
    /// only once it is up. Not used: following the app's LAN tick in its
    /// Interfaces panel, which would still have slowed every boot of a
    /// radio with the LAN on, and a "boot done" signal, which the
    /// hardware does not give.
    fn follow_network(&mut self, now_ns: u64) {
        if self.soc.dev.ether.receiver_on() != self.main_tick_stretched {
            self.retime_main_tick(now_ns);
        }
    }

    fn retime_main_tick(&mut self, now_ns: u64) {
        self.main_tick_stretched = self.soc.dev.ether.receiver_on();
        let guest_ns = if self.main_tick_stretched { self.main_instruction_ns.max(8) } else { 8 };
        self.soc.dev.mtu2.retime_work_clock(now_ns, 3, guest_ns, 8);
    }

    /// Diagnostic A/B mode used by icom-emu's display machine. The real
    /// scheduler source remains this board's OSTM0, SPI 134. Never enable
    /// an interrupt on the firmware's behalf or change the CS2 strobe.
    pub fn set_command_tick(&mut self, enabled: bool, now_ns: u64) {
        self.command_tick = (enabled && self.display).then_some(now_ns + 1_000_000);
    }

    fn display_command(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        // D2's IRQ497 handler (0x2000b504) reads +4c, clears +4d,
        // and dispatches commands 1/2. Main owns the command/strobe.
        let mut strobe = [0];
        let _ = mem.read(CS2_BASE + 0x4d, &mut strobe);
        self.soc.gic.set_level(497, strobe[0] != 0);
        // RZD_IRQI, the mailbox FPGA's other line to this CPU (P1_2,
        // IRQ2: SM p. 90 ball B18, R01UH0403 Table 54.13), follows the
        // flag Main raises with each command word. Nothing else can be
        // what it signals: SUB arms it, rising edge, only in its
        // power-off sleep, and Main's power-on, which must wake it, does
        // nothing but write the command word and that flag (no port pin,
        // no other mailbox byte) before it waits for SUB to clear the
        // flag. Without it SUB slept through every power-on but the
        // first and Main waited for it for ever. Sampled, like the strobe
        // above, at each SUB access and mailbox poll (at most 100 us
        // apart): both CPUs reach CS2 as plain memory on the PC, so no
        // write passes through here. A clear and a new post inside one
        // poll would merge into one edge; SUB only listens for one while
        // it sleeps, seconds after it took the power-off command.
        let mut posted = [0];
        let _ = mem.read(CS2_BASE + COMMAND_FLAG, &mut posted);
        let posted = posted[0] != 0;
        if posted != self.rzd_irqi {
            self.rzd_irqi = posted;
            self.soc.dev.extirq.set_pin(RZD_IRQI, posted);
            self.soc.touch(rza1::map::INTC_EXT_BASE, ctx, mem, &mut self.parts);
        }
    }

    fn adc_irq(&mut self, ctx: &Ctx) {
        // D2 1.45 installs ADI 170 at 0x2005e8c0 and starts a scan
        // with ADCSR=0x60af. Its ISR 0x2005e724 imports the samples,
        // clears ADF and lets the foreground start the next conversion.
        // The shared ADC already completes conversions; this board must
        // connect ADF && ADIE to the interrupt controller as well.
        let csr = self.soc.dev.adc.read(ctx, 0x60, 2);
        self.soc.gic.set_level(ADC_IRQ, csr & 0xc000 == 0xc000);
    }

    /// Seed the read-only metrics backing for hosts that map RAM directly.
    /// The host must trap writes to this page and route them through Board.
    pub fn init_ram(mem: &mut dyn GuestMem) {
        for off in (0..FONT_SIZE).step_by(4) {
            let _ = mem.write(FONT_BASE + off, &font_read(off, 4).to_le_bytes());
        }
    }

    pub fn read(
        &mut self,
        ctx: &Ctx,
        addr: u32,
        size: u8,
        mem: &mut dyn GuestMem,
    ) -> Option<(u32, &'static str)> {
        if !self.display && addr == VERSION_STRAP_ROWS {
            // The rest of the word is whatever the mailbox holds there, as
            // it was before the diodes were modelled; only the rows are
            // the FPGA's. The column is the low byte Main last wrote.
            let mut word = [0; 4];
            let mut column = [0];
            if self.shared_cs2 {
                mem.read(addr, &mut word[..size.min(4) as usize]).ok()?;
                mem.read(VERSION_STRAP_COLUMN, &mut column).ok()?;
            } else {
                column[0] = self.mailbox[(VERSION_STRAP_COLUMN - CS2_BASE) as usize];
            }
            let rows = self.strap_rows(column[0]);
            return Some(((u32::from_le_bytes(word) & !7) | rows, "version-straps"));
        }
        if self.shared_cs2 && addr.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            let mut bytes = [0; 4];
            mem.read(addr, &mut bytes[..size.min(4) as usize]).ok()?;
            return Some((u32::from_le_bytes(bytes), "cs2-shared"));
        }
        if self.display {
            self.display_command(ctx, mem);
            return self.soc.read(ctx, addr, size, mem, &mut self.parts);
        }
        let off = addr.wrapping_sub(CS1_BASE);
        if off < 0x1000 {
            let v = match off {
                0x82 => u32::from(self.cs1_pos < 103),
                0x80 if self.cs1_pos < 103 => {
                    let hi = panel_byte(self.cs1_pos);
                    let lo = panel_byte(self.cs1_pos + 1);
                    self.cs1_pos += 2;
                    ((hi as u32) << 8) | lo as u32
                }
                _ => 0,
            };
            return Some((v, "cs1-subcpu"));
        }
        if addr.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            if addr == CS2_BASE + 0x54 {
                self.stats.cs2_ready_reads += 1;
                return Some((2, "cs2-peer"));
            }
            return Some((0, "cs2-peer"));
        }
        if addr.wrapping_sub(FONT_BASE) < FONT_SIZE {
            return Some((font_read(addr - FONT_BASE, size), "font-metrics"));
        }
        if addr.wrapping_sub(SCI_BASE) < 8 {
            return Some((
                self.sci.read(addr - SCI_BASE, ctx.now_ns, &mut self.soc.gic),
                "companion-sci",
            ));
        }
        let r = self.soc.read(ctx, addr, size, mem, &mut self.parts);
        self.serial(ctx, mem);
        r
    }

    pub fn write(
        &mut self,
        ctx: &Ctx,
        addr: u32,
        size: u8,
        value: u32,
        mem: &mut dyn GuestMem,
    ) -> Option<&'static str> {
        if self.shared_cs2 && addr.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            mem.write(addr, &value.to_le_bytes()[..size.min(4) as usize])
                .ok()?;
            return Some("cs2-shared");
        }
        if self.display {
            self.display_command(ctx, mem);
            let r = self.soc.write(ctx, addr, size, value, mem, &mut self.parts);
            if addr.wrapping_sub(rza1::map::ADC_BASE + 0x60) < 2 { self.adc_irq(ctx); }
            return r;
        }
        if addr.wrapping_sub(CS1_BASE) < 0x1000 {
            if addr == CS1_BASE + 0xa {
                self.cs1_pos = 0;
            }
            return Some("cs1-subcpu");
        }
        let off = addr.wrapping_sub(CS2_BASE) as usize;
        if off < CS2_SIZE {
            for i in 0..size.min(4) as usize {
                if off + i < CS2_SIZE {
                    self.mailbox[off + i] = (value >> (8 * i)) as u8;
                }
            }
            if off == 0x48 || off == 0x54 {
                self.stats.cs2_handshake_writes += 1;
            }
            if off == 0xa20 && value != 0 {
                self.stats.paint_requests += 1;
            }
            return Some("cs2-peer");
        }
        // A host can protect the whole page while allowing its ordinary RAM
        // writes to continue. Only the reference's exact metric span is RO.
        if addr & !0xfff == FONT_BASE & !0xfff {
            for i in 0..size.min(4) {
                let a = addr + i as u32;
                if a.wrapping_sub(FONT_BASE) >= FONT_SIZE {
                    let _ = mem.write(a, &[(value >> (8 * i)) as u8]);
                }
            }
            return Some("font-metrics-page");
        }
        if addr.wrapping_sub(SCI_BASE) < 8 {
            self.sci
                .write(addr - SCI_BASE, value as u8, ctx.now_ns, &mut self.soc.gic);
            return Some("companion-sci");
        }
        let r = self.soc.write(ctx, addr, size, value, mem, &mut self.parts);
        if addr.wrapping_sub(rza1::map::ETHER_BASE) < rza1::ether::SIZE {
            self.follow_network(ctx.now_ns);
        }
        if addr.wrapping_sub(rza1::map::ADC_BASE + 0x60) < 2 { self.adc_irq(ctx); }
        if addr.wrapping_sub(rza1::map::GPIO_BASE) < rza1::map::GPIO_SIZE {
            let (port, bit) = RF_RECEIVER;
            self.parts.rf_scope.set_receiver(usize::from(self.soc.dev.gpio.out_level(port) & bit != 0));
        }
        self.serial(ctx, mem);
        r
    }

    fn serial(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        let linked = self.usb_linked();
        let dev = &mut self.soc.dev;
        while let Some(byte) = dev.scif[CIV_SCIF].tx_take(ctx.now_ns) {
            self.stats.civ_from_cpu += 1;
            self.serial[0].capture(byte);
            if linked { self.serial[1].capture(byte); }
        }
        while let Some(byte) = dev.scif[Port::Usb.scif()].tx_take(ctx.now_ns) {
            if !linked { self.serial[1].capture(byte); }
        }
        let usb_active = self.serial[1].receiving();
        let (remote_pushed, remote_byte) = self.serial[0].step(
            &mut dev.scif[CIV_SCIF], ctx.now_ns, !linked || !usb_active);
        let remote_active = self.serial[0].receiving();
        let usb_scif = if linked { CIV_SCIF } else { Port::Usb.scif() };
        let (usb_pushed, usb_byte) = self.serial[1].step(
            &mut dev.scif[usb_scif], ctx.now_ns, !linked || !remote_active);
        if linked {
            if let Some(b) = remote_byte { self.serial[1].capture(b); }
            if let Some(b) = usb_byte { self.serial[0].capture(b); self.serial[1].capture(b); }
        }
        let mut edges = false;
        for port in Port::ALL {
            let high = if linked { self.serial[0].high && self.serial[1].high }
                else { self.serial[port.index()].high };
            if self.serial_levels[port.index()] != high {
                self.serial_levels[port.index()] = high;
                dev.gpio.set_pin(port.busy_port(), 7, high);
                dev.extirq.set_pin(port.irq(), high);
                edges = true;
            }
        }
        self.stats.civ_to_cpu += u64::from(remote_pushed) + u64::from(usb_pushed && linked);
        self.stats.civ_lost = self.serial[0].lost;
        for (channel, pushed) in [(CIV_SCIF, remote_pushed), (usb_scif, usb_pushed)] {
            if pushed { self.soc.touch(rza1::map::SCIF0_BASE + channel as u32 * rza1::map::SCIF_STRIDE,
                ctx, mem, &mut self.parts); }
        }
        if edges { self.soc.update_all(ctx, mem, &mut self.parts); }
        // SCIF0/1 stay RF companion command links. SCI serves the Front CPU.
        while self.soc.dev.scif[0].tx_take(ctx.now_ns).is_some() {}
        while let Some(b) = self.soc.dev.scif[1].tx_take(ctx.now_ns) {
            self.parts.rf_version.transmit(b);
        }
        let mut front_lines = false;
        while let Some(pin) = self.soc.dev.gpio.pop_change() {
            front_lines |= matches!((pin.port, pin.bit), FPWS | FRES);
            if let Some(bytes) = self.parts.rf_version.pin(pin.port, pin.bit, pin.high) {
                // Main clocks both RF receivers with SCIF1's dummy TX.
                // P2_8 selects SCIF1 RX; P2_10 selects SCIF0 RX, whose
                // external SCK must follow that transmitter, not an
                // independent 1 MHz clock. Main polls a word after 16 us
                // (BRR=7); at 1 MHz only two bytes arrived before it stopped
                // RX and discarded the short frame, leaving RF work busy.
                let channel = if pin.bit == 8 { 1 } else { 0 };
                if channel == 0 {
                    let byte_ns = self.soc.dev.scif[1].byte_time_ns();
                    self.soc.dev.scif[0].set_external_clock_hz(
                        (8_000_000_000 / byte_ns).min(u32::MAX as u64) as u32,
                    );
                }
                let rx = &mut self.soc.dev.scif[channel];
                rx.rx_discard(); // the FPGA reloads its shift register at sync
                for b in bytes { rx.rx_push(ctx.now_ns, b); }
            }
        }
        #[cfg(feature = "pchost")]
        if front_lines {
            self.front_lines(ctx.now_ns);
        }
        #[cfg(not(feature = "pchost"))]
        let _ = front_lines;
    }

    /// Main's two lines to the Front CPU (SM 11-8, Main's P5_10 and P1_5),
    /// as the DISPLAY unit sees them: FPWS enables its 3.3 V regulator,
    /// whose enable is pulled down, so the board is unpowered until Main
    /// drives it high; FRES is RES#, pulled up on the DISPLAY unit, so it
    /// is released unless Main drives it low.
    #[cfg(feature = "pchost")]
    fn front_lines(&mut self, now: u64) {
        let gpio = &self.soc.dev.gpio;
        let driven = |(port, bit): (u8, u8)| match gpio.pin_mode(port as usize, bit as u32) {
            rza1::gpio::PinMode::Port { output: true } => Some(gpio.out_level(port as usize) >> bit & 1 != 0),
            _ => None,
        };
        let powered = driven(FPWS).unwrap_or(false);
        let released = driven(FRES).unwrap_or(true);
        if let Some(link) = self.sci.link.as_mut() {
            link.lines(now, powered, released);
        }
    }

    pub fn run_due(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        self.soc.run_due(ctx, mem, &mut self.parts);
        if self.display {
            self.display_command(ctx, mem);
            if self.command_tick.is_some_and(|due| due <= ctx.now_ns) {
                // Set pending as ICDISPR would, not as a device pulse: the
                // GIC drops a pulse on an input the firmware left
                // level-sensitive, and this diagnostic stands in for
                // icom-emu's injected tick whatever D2 configured.
                self.soc.gic.dist_write(0x200 + 497 / 32 * 4, 4, 1 << (497 % 32));
                self.command_tick = Some(ctx.now_ns + 1_000_000);
            }
            if ctx.now_ns >= self.peer_due {
                self.peer_due = ctx.now_ns + 100_000;
            }
            // display_command drives the GIC directly; no peripheral was
            // changed behind Soc's back. run_due above already settled all
            // due devices. A full sweep here needlessly runs every device
            // at the 100 us mailbox polling rate, starving native D2 work.
            return;
        }
        self.sci.run_due(ctx.now_ns, &mut self.soc.gic);
        self.serial(ctx, mem);
        if ctx.now_ns >= self.peer_due {
            // Only the polling deadline: Main's RAM is the firmware's own.
            // Until 29 Dec 2026 this also set bits at three fixed 1.45 RAM
            // addresses every 100 us, stand-ins from before the Front CPU
            // and SUB ran their own programs. In any other release those
            // addresses hold other variables: in 1.30 one is the RTOS's
            // "initialised" flag, so its kernel skipped building its task
            // pools, created no first task, and Main stopped at the end of
            // its startup with the screen dark. Nothing here may know where
            // a release keeps anything.
            self.peer_due = ctx.now_ns + PEER_NS;
        }
        // Board code above only changes SCIF0/1 replies outside Soc. Other devices were settled by run_due;
        // repeating their work at every serial-byte deadline can keep EL2
        // busy before Main even finishes its trap benchmark under QEMU.
        for ch in [0, 1] {
            self.soc.touch(
                rza1::map::SCIF0_BASE + ch * rza1::map::SCIF_STRIDE,
                ctx,
                mem,
                &mut self.parts,
            );
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        if self.display {
            return Some(
                self.soc
                    .next_event_ns()
                    .unwrap_or(u64::MAX)
                    .min(self.peer_due)
                    .min(self.command_tick.unwrap_or(u64::MAX)),
            );
        }
        [
            self.soc.next_event_ns(),
            self.sci.next_event_ns(),
            Some(self.peer_due),
            self.serial[0].next_event_ns(),
            self.serial[1].next_event_ns(),
        ]
        .into_iter()
        .flatten()
        .min()
    }
    pub fn irq_line(&self) -> bool {
        self.soc.irq_line()
    }
    pub fn take_reset_request(&mut self) -> bool {
        self.soc.dev.wdt.take_reset_request()
    }
    pub const FAST_ACCESS: bool = false;
    pub fn fast_candidate(_: u32) -> bool {
        false
    }
    pub fn fast_access(&mut self, _: u64, _: u32, _: bool, _: u32) -> Option<u32> {
        None
    }
    pub fn panel(&mut self) -> crate::fpctl::Panel<'_> {
        crate::fpctl::Panel {
            front: &mut self.sci,
            power: &mut self.parts.power,
            main: !self.display,
        }
    }
    /// Private host profile; rejected profiles leave the previous panel intact.
    pub fn configure_front_panel(&mut self, profile: &[u8]) -> bool {
        !self.display && self.sci.panel.configure(profile)
    }
    pub fn front_panel_configured(&self) -> bool { !self.display && self.sci.panel.profile().is_some() }
    /// Run the Front CPU's own program (`lzss::front_program`) behind
    /// Main's SCI instead of the behavioural imitation. A profile, if also
    /// configured, then only supplies touch (see companion.rs).
    #[cfg(feature = "pchost")]
    pub fn attach_front_cpu(&mut self, program: &[u8]) {
        if !self.display {
            self.sci.link = Some(std::boxed::Box::new(crate::frontcpu::Link::new(program)));
        }
    }
    #[cfg(feature = "pchost")]
    pub fn front_cpu(&self) -> Option<&crate::frontcpu::Link> {
        self.sci.link.as_deref()
    }
    /// Lend the Front CPU out for a window (frontcpu::Link::lend); `None`
    /// when Main's flash carried no program for it.
    #[cfg(feature = "pchost")]
    pub fn lend_front_cpu(&mut self, now: u64) -> Option<std::boxed::Box<crate::frontcpu::FrontCpu>> {
        self.sci.link.as_mut().map(|link| link.lend(now))
    }
    #[cfg(feature = "pchost")]
    pub fn take_back_front_cpu(&mut self, cpu: std::boxed::Box<crate::frontcpu::FrontCpu>, at: u64) {
        self.sci.link.as_mut().expect("no Front CPU link to give it back to").take_back(cpu, at);
    }
    pub fn apply_lines(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        if self.applied_power != self.parts.power {
            self.applied_power = self.parts.power;
            self.soc.dev.gpio.set_pin(PWRK.0 as usize, PWRK.1 as u32, !self.parts.power);
            self.soc.dev.extirq.set_pin(PWRK_IRQ, !self.parts.power);
            self.soc.update_all(ctx, mem, &mut self.parts);
        }
    }
    /// P8_10 high physically links the USB bridge onto the REMOTE bus.
    pub fn usb_linked(&self) -> bool { self.soc.dev.gpio.out_level(8) & (1 << 10) != 0 }
    pub fn serial_room(&self, port: Port) -> usize { self.serial[port.index()].room() }
    pub fn serial_feed(&mut self, port: Port, data: &[u8]) -> usize {
        self.serial[port.index()].feed(data)
    }
    pub fn serial_take(&mut self, port: Port) -> Option<u8> { self.serial[port.index()].take() }
    pub fn serial_session(&mut self, port: Port) { self.serial[port.index()].session(); }
    pub fn civ_room(&self) -> usize { self.serial_room(Port::Remote) }
    pub fn civ_feed(&mut self, data: &[u8]) -> usize { self.serial_feed(Port::Remote, data) }
    pub fn civ_take(&mut self) -> Option<u8> { self.serial_take(Port::Remote) }
    /// Post-mix speaker PCM at 48 kHz, on the owning guest core. A future
    /// SSIF/DSP peer feeds this same sink, rather than a second LAN producer.
    pub fn speaker_pcm(&mut self, pcm: &[i16]) {
        self.speaker.pcm(pcm);
    }
    /// Opt-in shared-chain adapter. Main-only boot never publishes invented
    /// scope rows; a live producer must own/acknowledge this mailbox itself.
    pub fn receive_adapter(
        &mut self,
        metadata: crate::receive::Metadata,
    ) -> crate::receive::legacy::Receive<'_> {
        crate::receive::legacy::Receive {
            mailbox: &mut self.mailbox,
            metadata,
            audio: &mut self.speaker,
        }
    }
    pub fn set_speaker(&mut self, sink: &'static dyn hv_core::pcm::PcmSink) { self.parts.audio.set_speaker(sink); self.speaker.set_sink(sink); }
    #[cfg(feature = "pchost")]
    pub fn set_host_speaker(&mut self, sink: std::sync::Arc<dyn hv_core::pcm::PcmSink + Send>) {
        self.speaker.set_host_speaker(sink);
    }
    /// Interleaved 48 kHz stereo USB AF, before speaker AF controls.
    pub fn set_usb_af(&mut self, sink: &'static dyn hv_core::pcm::PcmSink) { self.parts.audio.set_usb_af(sink); }
    pub fn listening(&self) -> bool { self.parts.audio.listening() }
    pub fn rf_connected(&self) -> bool { self.rf_connected }
    pub fn rf_connect(&mut self) {
        self.rf_connected = true;
        // A replacement can arrive before the deferred disconnect has
        // guest memory. Finish that cleanup before opening its new session.
        if !self.rf_disconnected { self.rf.connect(); }
    }
    pub fn rf_disconnect(&mut self) {
        // Disconnect cannot borrow guest memory through this endpoint;
        // clear the transport on the next tick on the owning core.
        self.parts.audio.off();
        self.rf_connected = false;
        self.rf_disconnected = true;
    }
    fn rf_reset(&mut self, mem: &mut dyn GuestMem) {
        if self.rf_disconnected {
            self.rf.disconnect(mem, &mut self.parts.audio);
            if self.rf_connected { self.rf.connect(); }
            self.rf_disconnected = false;
        }
    }
    pub fn rf_feed(&mut self, ctx: &Ctx, data: &[u8], mem: &mut dyn GuestMem) {
        self.rf_reset(mem);
        self.rf.refresh(mem, &mut self.parts.audio);
        self.rf.feed(ctx.now_ns, data, mem, &mut self.parts.audio);
        self.parts.rf_version.set_levels(self.rf.levels());
        self.rf_sweeps_to_fpga();
    }
    /// With Main and SUB both running (`native`), a finished sweep goes to
    /// the RF FPGA's scope port for Main to ask for (rf_scope.rs).
    fn rf_sweeps_to_fpga(&mut self) {
        for rx in 0..2 {
            self.rf.set_window(rx, self.parts.rf_scope.window(rx));
            if let Some(row) = self.rf.scope.take(rx) {
                self.parts.rf_scope.offer(rx, row);
            }
        }
    }
    pub fn rf_tick(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, listening: bool) {
        self.rf_reset(mem);
        self.rf.tick(ctx.now_ns, mem, &mut self.parts.audio, listening);
        self.parts.rf_version.set_levels(self.rf.levels());
        self.rf_sweeps_to_fpga();
    }
    pub fn rf_out_take(&mut self) -> Option<u8> { self.rf.out_take() }
    /// The source's full scale in dBm x 10, when it knows it
    /// (receive::Link::set_full_scale).
    pub fn rf_full_scale(&mut self, dbm10: Option<i32>) { self.rf.set_full_scale(dbm10); }
    /// The radio's dial and mode as its CI-V reports them (receive::Link::set_dial).
    pub fn rf_dial(&mut self, dial: Option<(i64, parts::iq::Mode)>) { self.rf.set_dial(dial); }
    /// Whether the receiver's I/Q draws the scope (receive::Link::set_sweeps).
    pub fn rf_sweeps(&mut self, on: bool) { self.rf.set_sweeps(on); }
    pub fn rf_diagnostic(&self) -> crate::receive::Diagnostic { self.rf.diagnostic() }

}

// The LAN cable (src/lan.rs) lends only frames and a link partner; IP and
// the RS-BA1 server stay in Main's own firmware, as on the IC-9700, whose
// block this is. Main's Ethernet controller is already in rza1's device
// table, so the board's MMIO dispatch needs nothing more.
#[cfg(feature = "ethernet")]
impl Board {
    pub fn lan_link(&mut self, up: bool) {
        self.parts.phy.regs.set_partner(up.then_some(0x01e1));
    }
    pub fn lan_feed(&mut self, frame: &[u8], mem: &mut dyn GuestMem) -> bool {
        self.soc.dev.ether.receive_frame(frame, &mut hv_core::mmio::Io { mem, irq: &mut self.soc.gic })
    }
    pub fn lan_take(&mut self, out: &mut [u8]) -> usize {
        self.soc.dev.ether.take_frame(out)
    }
}

fn panel_byte(i: usize) -> u8 {
    match i {
        0 => 0xfe,
        1 | 103.. => 0,
        102 => 0xfd,
        3 => 0x29,
        5 => 1,
        _ => ((i - 2) * 7 + 3) as u8,
    }
}
pub fn font_read(off: u32, size: u8) -> u32 {
    let byte = |o| {
        if o < 0x200 && o & 1 == 0 {
            10
        } else if o == 0x202 {
            0x40
        } else {
            0
        }
    };
    (0..size.min(4)).fold(0, |v, i| v | byte(off + i as u32) << (8 * i))
}

#[cfg(all(test, feature = "snapshot"))]
mod tests {
    use super::*;
    use hv_core::snapshot::{Result, State, Write};

    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, b: &[u8]) -> Result<()> { self.0.extend_from_slice(b); Ok(()) }
    }

    /// The snapshot derive once sat above an unrelated type alias, so
    /// `Parts` could not derive `State` and the feature did not build.
    /// The EEPROM is the one part of `Parts` whose contents a restore
    /// must not lose: it holds the radio's settings.
    #[test]
    fn eeprom_contents_survive_a_snapshot() {
        let mut image = vec![0xffu8; 16384];
        image[..4].copy_from_slice(b"EEPR");
        image[16383] = 0x5a;
        let a = Eeprom::new(&image);
        let mut saved = Bytes(Vec::new());
        a.save(&mut saved).unwrap();
        let mut b = Eeprom::new(&[]);
        b.load(&mut &saved.0[..]).unwrap();
        assert_eq!(b.contents(), &image[..]);
    }
}
